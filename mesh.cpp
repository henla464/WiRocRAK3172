/*
 * mesh.cpp
 *
 *  LoRa mesh mode for WiRocRAK3172.
 *
 *  Persistent mesh configuration (enabled / role / own address) held in the
 *  RUI user flash partition. Mesh is disabled by default so existing P2P
 *  behaviour is unchanged until it is explicitly enabled.
 *
 *  M0: configuration + AT accessors.
 *  M1: bit-packed frame RX (validate + dedup) and a timer-drained TX queue.
 *  M2: join / automatic address assignment (JOIN_REQ / ADDR_ASSIGN / ADDR_TABLE).
 */

#include <Arduino.h>
#include <string.h>
#include "service_lora_p2p.h"   /* service_lora_p2p_get_sf()/..._get_bandwidth() */
#include "lbt.h"                /* listen before talk */
#include "mesh.h"
#include "app.h"
#include "mesh_alloc.h"
#include "mesh_route.h"
#include "MessageQueue.h"

#define MESH_FLAG_ENABLED       0x01
#define MESH_FLAG_ROOT        0x02
#define MESH_FLAG_STANDBY       0x04    /* passive observer (M7); not the root  */

/* ======================================================================= */
/*  Persistent configuration                                              */
/* ======================================================================= */

/* Persistent layout: magic, version, flags, address, boot counter, device id. */
struct __attribute__((packed)) mesh_flash_config_t {
    uint8_t  magic;
    uint8_t  version;
    uint8_t  flags;      /* MESH_FLAG_* */
    uint8_t  address;    /* own 4-bit address, MESH_ADDR_NONE when unassigned */
    uint16_t boot_count; /* root boot counter: bumped each boot, used as the
                          * beacon epoch so nodes detect a root restart */
    uint8_t  device_id[MESH_NODE_DEVICE_ID_LEN]; /* host-provisioned device id */
};

static mesh_flash_config_t s_cfg;

static void mesh_config_defaults(void)
{
    s_cfg.magic      = MESH_FLASH_MAGIC;
    s_cfg.version    = MESH_FLASH_VERSION;
    s_cfg.flags      = 0;               /* meshing disabled, not root */
    s_cfg.address    = MESH_ADDR_NONE;
    s_cfg.boot_count = 0;
    memset(s_cfg.device_id, 0, MESH_NODE_DEVICE_ID_LEN);
}

static bool mesh_config_load(void)
{
    mesh_flash_config_t tmp;

    if (!api.system.flash.get(MESH_FLASH_OFFSET, (uint8_t *)&tmp, sizeof(tmp))) {
        return false;
    }
    if (tmp.magic != MESH_FLASH_MAGIC || tmp.version != MESH_FLASH_VERSION) {
        return false;
    }
    if (tmp.address > MESH_ADDR_MAX) {
        return false;
    }
    s_cfg = tmp;
    return true;
}

bool mesh_config_save(void)
{
    s_cfg.magic   = MESH_FLASH_MAGIC;
    s_cfg.version = MESH_FLASH_VERSION;
    return api.system.flash.set(MESH_FLASH_OFFSET, (uint8_t *)&s_cfg, sizeof(s_cfg));
}

/* Ask for a save instead of performing one, for the paths that run in the
 * SUBGHZ interrupt.  mesh_handle_rx() is called straight out of the radio ISR
 * (RadioIrqProcess() invokes the P2P receive callback inline), and
 * api.system.flash.set() is a read-modify-write of a whole flash page: it
 * blocks for milliseconds with the flash bus stalled.  Doing that inside the
 * radio interrupt blows every timing budget around it -- the host's reply
 * window included -- so the RX handlers set this flag and mesh_timer_cb()
 * performs the write from the main loop.
 *
 * The drain writes s_cfg as it stands then, not as it stood at the request, so
 * several changes in one tick collapse into one page write.  The cost is up to
 * one MESH_TIMER_PERIOD_MS of exposure to a power cut: a node that loses power
 * in that window boots on its old address and re-joins, which is a path it
 * already has to handle. */
static bool s_cfg_save_due;

static void mesh_config_save_deferred(void)
{
    s_cfg_save_due = true;
}

/* ======================================================================= */
/*  TX queue (drained by the mesh timer)                                  */
/* ======================================================================= */

typedef struct {
    uint8_t len;
    uint8_t buf[MESH_MAX_FRAME];
    bool ack;                           /* a mesh ACK: no jitter */
    bool cancelled;                     /* became redundant before it went out */
} mesh_frame_t;

static mesh_frame_t s_txq[MESH_TX_QUEUE_SIZE];
static uint8_t s_txq_head;
static uint8_t s_txq_tail;
static uint8_t s_txq_count;

/* ======================================================================= */
/*  (type,src,seq) duplicate cache                                        */
/* ======================================================================= */

/* The type is part of the key: control frames and data frames cycle their
 * own 5-bit sequence counters (s_bcast_seq / s_data_seq) independently, so
 * keying on (src,seq) alone makes a claim and a rootward frame of the same seq
 * collide and silently drops the rootward frame.
 *
 * The age bound is what keeps a rebooted sender working: its counters restart
 * at 0, and without expiry the receiver's ring would still hold the previous
 * boot's (type,src,seq) triples and discard the new frames as duplicates.
 *
 * Data and link-ack frames use a much shorter bound.  Their duplicates are all
 * immediate -- a MAC retransmit a fraction of a second later, or a flood echo
 * a few hops away -- never 30 s late.  A 5-bit seq wraps every 32 frames, so
 * the 30 s window made a steady 1 frame/s stream (32 frames per 32 s) collide
 * with its own previous wrap as soon as one retry pushed it past ~1.07
 * frames/s: the receiver dropped a new frame as a duplicate of the one sent 32
 * frames earlier, and the host's retries kept the rate over the line.  5 s
 * leaves room for ~6 frames/s on one key. */
#define MESH_DEDUP_MS       10000
#define MESH_DEDUP_DATA_MS  5000

typedef struct {
    uint8_t  type;
    uint8_t  src;
    uint8_t  dst;
    uint8_t  seq;
    uint32_t at;
    bool     valid;
} mesh_dedup_entry_t;

static mesh_dedup_entry_t s_dedup[MESH_DEDUP_SIZE];
static uint8_t s_dedup_idx;

/* ======================================================================= */
/*  Join / address-assignment state                                       */
/* ======================================================================= */

static mesh_state_t s_state;                    /* this node's join state     */
static uint8_t  s_bcast_seq;                    /* rotating broadcast seq     */
static uint32_t s_join_next_ms;                 /* next JOIN_REQ tx time      */
static uint32_t s_join_interval_ms;             /* JOIN_REQ backoff interval  */
static uint32_t s_table_next_ms;                /* next ADDR_TABLE flood (mst)*/
static uint16_t s_table_ver_seen;               /* alloc version last flooded   */
static bool     s_table_dirty;                  /* table changed, flood pending*/
static uint32_t s_table_dirty_ms;               /* when the change was noticed */
static uint8_t  s_table_miss;                   /* consecutive table misses   */

/* ======================================================================= */
/*  M3: neighbour table + convergecast routing                            */
/* ======================================================================= */

static mesh_route_neighbor_t s_neigh[MESH_NEIGHBOR_MAX];
static mesh_route_t s_route;                    /* our route to the root    */
static uint32_t s_beacon_next_ms;               /* next beacon transmission   */
static uint32_t s_beacon_interval_ms;           /* adaptive beacon interval   */
static uint32_t s_relay_last_ms;                /* last forward for a child    */
static uint8_t  s_data_seq;                     /* rotating seq, data frames  */
static int16_t  s_rx_rssi;                      /* last received radio metrics*/
static int8_t   s_rx_snr;
static uint32_t s_rx_gap_ms;                    /* ms since the previous frame
                                                  * of any type (0 = unknown,
                                                  * nothing received yet) */

/* --- Radio parameters (read from the P2P driver, used for airtime maths) --- */
static uint8_t  s_sf;                           /* active spreading factor    */
static uint8_t  s_bw;                           /* active bandwidth index     */
static uint8_t  s_cr;                           /* coding rate index (1..4)   */
static uint16_t s_ppl;                          /* preamble length            */
static bool     s_lde;                          /* low-datarate optimize (DE) */

/* Control-plane overhead accounting (TX airtime, ms).  s_air_ctrl counts every
 * non-data frame we transmit; s_air_data counts the data frames. */
static uint32_t s_air_ctrl;
static uint32_t s_air_data;

/* Transmit/receive counters, reported by ATC+MESHSTATE.  They separate the
 * three ways a frame can silently fail to arrive: never transmitted (tx_busy),
 * never heard (rx_assign), or heard and then not adopted (rx_assign - adopt). */
static uint16_t s_tx_ok;                        /* psend accepted              */
static uint16_t s_tx_busy;                      /* refused: radio busy or LBT  */
static uint8_t  s_tx_refuse_reason;             /* last refusal: 3=LBT 4=psend */

/* Auto-ACK diagnostic: the last DATA_ROOTWARD ack attempt's origin and why the
 * ack was not sent.  reason: 0=ack sent, 1=wiroc_ack_requested() false,
 * 2=dst<2, 3=LBT busy, 4=psend refused. */
static uint8_t s_ack_diag_src;
static uint8_t s_ack_diag_reason;
static bool    s_ack_diag_have;
static uint16_t s_tx_assign;                    /* ADDR_ASSIGN queued for TX   */
static uint16_t s_rx_any;                        /* frames decoded off the air  */
static uint16_t s_rx_assign;                    /* ADDR_ASSIGN decoded         */
static uint16_t s_adopt;                        /* ADDR_ASSIGN assigned to us  */
static uint16_t s_tx_host;                      /* host rootward frames handed to radio */
static uint16_t s_rx_downlink;                  /* DATA_NODEWARD delivered to host */
static uint8_t  s_last_type;                    /* wire type of the last frame */

/* --- Channel access (listen before talk) -------------------------------- */
/* After a busy channel the queue drain holds off until s_tx_next_ms, drawing a
 * fresh random window from s_tx_backoff_ms (which doubles per busy attempt). */
static uint32_t s_tx_next_ms;                   /* earliest next drain attempt */
static uint32_t s_tx_backoff_ms;                /* current backoff window      */
static uint32_t s_rand_state;                   /* xorshift PRNG state         */
static bool     s_tx_fast_armed;                /* fast-drain one-shot is armed */

/* Last unicast frame awaiting a hop ACK (M4).  One slot per direction: a relay
 * in the middle of the tree can have a rootward and a nodeward frame in flight
 * at the same time. */
enum { MESH_PEND_UP = 0, MESH_PEND_DOWN, MESH_PEND_N };
typedef struct {
    bool     active;
    uint8_t  frame[MESH_MAX_FRAME];
    uint8_t  len;
    uint8_t  src;                   /* origin address of the awaited frame    */
    uint8_t  seq;                   /* seq of the awaited frame               */
    uint8_t  next_hop;              /* neighbour this hop is unicast to, for
                                      * the LBT link-quality sample on retry   */
    uint8_t  retries;
    uint32_t next_ms;
} mesh_pending_t;
static mesh_pending_t s_pending[MESH_PEND_N];

/* --- M5: recovery / robustness ----------------------------------------- */
static uint16_t s_boot_epoch;       /* root: this boot's epoch              */
static uint16_t s_root_epoch;     /* node: last epoch heard (0 = unknown)   */
static bool     s_epoch_valid;      /* node: s_root_epoch is meaningful      */
static bool     s_claim_due;        /* node: an ADDR_CLAIM is pending (event)  */
static uint32_t s_alive_next_ms;    /* node: next periodic liveness aggregate  */
static uint32_t s_reclaim_next_ms;  /* node: next claim while we have no route */
static uint32_t s_reclaim_interval_ms; /* node: current routeless claim period,
                                        * backs off MESH_JOIN_INTERVAL_MAX_MS ->
                                        * MESH_RECLAIM_MAX_MS while unattached */
static uint32_t s_claim_repeat_ms;  /* node: deferred duplicate of an event claim
                                     * (0 = none); claims are unacked end to end */
static bool     s_had_parent;       /* node: had a parent on the previous tick*/
static uint32_t s_boot_ms;          /* root: uptime reference for RECOVER   */
static uint32_t s_heard_ms[MESH_ADDR_MAX + 1]; /* root: last frame per addr  */
/* Root: a duplicate-address claim (unknown device id asking for an address
 * another device id already holds) is deferred for one sighting; only its
 * *repeat* forces a fresh allocation, so a single garbled claim cannot latch
 * a phantom node for a full MESH_EVICT_MS (see mesh_root_apply_claim). */
static uint8_t  s_dup_devid[MESH_NODE_DEVICE_ID_LEN];
static uint8_t  s_dup_addr;
static bool     s_dup_pending;
/* TEMP diagnostic: most recent JOIN_REQ / ADDR_CLAIM the root saw for a device
 * id not in its table -- lets the host identify which node (last_hop) sent a
 * corrupted id.  Remove once the ghost source is found. */
static uint8_t  s_unk_type;             /* MESH_TYPE_JOIN_REQ / ADDR_CLAIM   */
static uint8_t  s_unk_src;              /* header src (origin address)        */
static uint8_t  s_unk_plen;             /* received payload length            */
static uint8_t  s_unk_devid[MESH_NODE_DEVICE_ID_LEN];
static uint8_t  s_unk_last_hop;
static int16_t  s_unk_rssi;
static int8_t   s_unk_snr;
static uint32_t s_unk_ms;               /* 0 = none seen yet                 */
/* Step-2/3 liveness aggregation: per-child subtree bitmap (bit a = "address a
 * is alive in that child's subtree"), when that bitmap was last received, and
 * the last time we heard the child at all.  A child is current while
 * s_child_heard_ms[addr] is within MESH_ALIVE_CHILD_HOLD_MS; its bitmap is
 * trusted only while s_child_bm_ms[addr] is too -- otherwise it is reported as
 * just itself, because a child that stopped sending aggregates may have become
 * a leaf (its subtree gone).  heard_ms == 0 means "not a child".  Indexed by
 * address (2..15). */
static uint16_t s_child_bm[MESH_ADDR_MAX + 1];       /* last subtree bitmap      */
static uint32_t s_child_bm_ms[MESH_ADDR_MAX + 1];    /* when that bitmap arrived */
static uint32_t s_child_heard_ms[MESH_ADDR_MAX + 1]; /* last heard as our child  */
/* Per-address, set only by direct proof -- data traffic actually observed
 * via last_hop, or a child's own single-hop ADDR_ALIVE, both via
 * mesh_note_relay(direct=true) -- never by an ADDR_ALIVE aggregate's
 * *reported* bits, which are only ever a periodic snapshot of a child's own
 * possibly-stale belief.  Protects a just-proven path for
 * MESH_DIRECT_CLAIM_HOLD_MS so a stale aggregate arriving moments later
 * cannot reassign it before an in-flight ack has had a chance to retrace
 * it back to the sender. */
static uint8_t  s_direct_owner[MESH_ADDR_MAX + 1];
static uint32_t s_direct_claim_ms[MESH_ADDR_MAX + 1];
/* Root only (Step 3): the direct child whose liveness aggregate last covered
 * each address (0 = none).  A dead direct child takes its whole covered set with
 * it -- subtree-scoped eviction. */
static uint8_t  s_cover[MESH_ADDR_MAX + 1];

/* M6 topology map (root only): each node reports its parent and the
 * neighbours it hears, rootward along the tree, so the root can stitch the
 * whole graph together.  A node with no report yet (age 0) is absent from the
 * map; a row older than MESH_TOPO_HOLD_MS is dropped.  The root's own row
 * (addr 1) comes from its live neighbour table, not from a report. */
#define MESH_TOPO_NO_LINK   0xFF                    /* s_topo_cost: no link */
static uint8_t  s_topo_parent[MESH_ADDR_MAX + 1];   /* reported parent (0=none) */
static uint32_t s_topo_age_ms[MESH_ADDR_MAX + 1];   /* when the report arrived */
static uint16_t s_topo_link[MESH_ADDR_MAX + 1];     /* bit b = "hears addr b"   */
static uint8_t  s_topo_cost[MESH_ADDR_MAX + 1][MESH_ADDR_MAX + 1];     /* effective cost */
static uint8_t  s_topo_raw_cost[MESH_ADDR_MAX + 1][MESH_ADDR_MAX + 1]; /* raw (forward-only) cost */

/* Node only (M6): a topology report is pending (parent / neighbour change) and
 * the next backstop time. */
static bool     s_topo_due;
static uint32_t s_topo_next_ms;

/* While now < this deadline, mesh_apply_topology() asserts the host IRQ on
 * every absorbed TOPOLOGY report, not just a changed one -- armed for
 * MESH_TOPO_FORCE_NOTIFY_MS from a mesh-wide topology trigger (sent or
 * received; see mesh_apply_trigger_mask()), so the host watching for the
 * refresh it asked for sees the reports actually arrive, even from a
 * neighbour whose membership/cost happens not to have changed. 0 = not
 * armed (millis() is never behind 0, so the deadline check is false by
 * default). */
static uint32_t s_topo_force_notify_until_ms;

/* --- M7: standby root (silent shadow root) --------------------------- */
/* A standby transmits nothing (single silence gate in mesh_tx_radio_send).  It
 * otherwise mirrors the root: it shadows the address <-> device-id map and
 * topology from the rootward control frames it overhears, mirrors rootward frames
 * to its host, and -- if the active root stops answering -- promotes itself (see the
 * M7 section).  s_root_alive_ms is refreshed by every frame from the root and
 * drives the backstop; the probe tracks one overheard rootward frame at a time,
 * expecting the application ACK (a nodeward frame back to the origin) within
 * PROBE_MS. */
static bool     s_root_seen;      /* a root frame has been heard (gates probe)*/
static uint32_t s_root_alive_ms;  /* last frame heard from the root         */
static bool     s_probe_active;     /* a rootward-frame probe is in flight      */
static uint8_t  s_probe_src;        /* the probed rootward frame's origin       */
static uint32_t s_probe_deadline;   /* when an unconfirmed probe becomes a miss  */
static uint8_t  s_probe_miss;       /* consecutive unacked probes               */
static uint32_t s_probe_first_ms;   /* when the current miss run started        */
/* Node only (Step 4) liveness monitor, armed at depth >= 2: we overhear our
 * parent's outgoing ADDR_ALIVE aggregate (a unicast to our grandparent, which
 * LoRa's shared medium lets us see) to confirm it still carries our bit
 * upstream.  s_parent_alive_ms = 0 means "no aggregate overheard yet". */
static uint8_t  s_mon_parent;       /* parent whose aggregate we are watching  */
static uint32_t s_mon_parent_ms;    /* when we adopted that parent             */
static uint32_t s_parent_alive_ms;  /* last parent aggregate overheard (0=none)*/
static uint32_t s_mon_claim_ms;     /* last monitor-triggered re-claim (0=none)*/

/* --- M8: root conflict (lowest device id wins) ----------------------- */
/* A (re)booted root does not serve until it has proven it is alone (or the
 * senior of the two): it starts "contending", broadcasting ROOT_QUERY and
 * listening for a rival before it beacons/answers joins.  s_root_serving is
 * false while contending; s_contend_until_ms == 0 means "not yet armed". */
static bool     s_root_serving;       /* root passed the solo check          */
static uint32_t s_contend_until_ms;     /* probation deadline (0 = not armed)     */
static uint32_t s_contend_next_ms;      /* next ROOT_QUERY retry                */

/* Defined in the M3 section below; used by the timer. */
static void mesh_emit_beacon(void);
static void mesh_check_parent_staleness(uint32_t now);
static void mesh_deliver_to_host(const uint8_t *payload, uint8_t len, uint8_t src, uint8_t status);
static void mesh_pending_tick(uint32_t now);

/* Defined in the M2 section below; used by the timer. */
static bool mesh_send_broadcast(uint8_t type, uint8_t hops,
                                const uint8_t *payload, uint8_t plen);

/* Defined in the M5 section below; used by the timer. */
static void mesh_send_claim(void);
static void mesh_reclaim_backoff(void);
static void mesh_send_alive(void);
static void mesh_send_topology(void);
static void mesh_monitor_tick(uint32_t now);
static void mesh_topo_notify_host(void);
static void mesh_topo_clear_dangling_parent(uint8_t freed_addr);
static void mesh_apply_trigger_mask(uint8_t mask);

/* Defined in the M7 section below; used by the timer. */
static void mesh_standby_tick(uint32_t now);
static void mesh_standby_takeover(void);

/* Defined in the M8 section below; used by the timer / RX. */
static void mesh_root_contend_tick(uint32_t now);
static void mesh_rx_root_query(const mesh_header_t *h, const uint8_t *payload, uint8_t plen);
static void mesh_rx_root_announce(const mesh_header_t *h, const uint8_t *payload, uint8_t plen);
static void mesh_root_demote_to_standby(void);
static void mesh_root_announce_send(void);

/* Fast forward path: a point-to-point frame is drained by a one-shot timer
 * rather than waiting for the next housekeeping tick (see mesh_tx_schedule). */
static void mesh_tx_schedule(void);
static void mesh_tx_fast_cb(void *);

/* Receive hand-off: the ISR queues, this drains it in main-loop context. */
static void mesh_rx_drain_cb(void *);
static void mesh_handle_rx(const uint8_t *buf, uint16_t len, int16_t rssi,
                           int8_t snr, bool crc_ok);

/* Radio/beacon helpers defined further down; used by the timer. */
static void mesh_refresh_radio_params(void);
static uint32_t mesh_frame_airtime_ms(uint8_t len);
static uint32_t mesh_link_ack_timeout_for(uint8_t len);
static void mesh_beacon_fast(void);
static bool mesh_is_relay(void);

/* Recompute the join FSM state from the current role / address / device id. */
static void mesh_update_state(void)
{
    if (!mesh_is_enabled() || !mesh_has_node_device_id() ||
        (s_cfg.flags & MESH_FLAG_STANDBY)) {
        /* Without a host-provisioned node device id the mesh does not run: no
         * beacons and no join attempt.  It is how the root identifies us.
         * A standby root (M7) is an observer, not a member of the tree. */
        s_state = MESH_STATE_UNASSIGNED;
    } else if (mesh_is_root() || mesh_get_address() != MESH_ADDR_NONE) {
        s_state = MESH_STATE_JOINED;
    } else {
        s_state = MESH_STATE_JOINING;
    }
}

static void mesh_state_clear(void)
{
    s_txq_head = s_txq_tail = s_txq_count = 0;
    memset(s_dedup, 0, sizeof(s_dedup));
    s_dedup_idx = 0;

    s_bcast_seq        = 0;
    s_join_next_ms     = 0;
    s_join_interval_ms = MESH_JOIN_INTERVAL_MS;
    s_table_next_ms    = 0;
    s_table_miss       = 0;

    memset(s_neigh, 0, sizeof(s_neigh));
    memset(&s_route, 0, sizeof(s_route));
    s_route.parent_addr = MESH_ADDR_NONE;
    s_beacon_next_ms = 0;
    s_beacon_interval_ms = MESH_BEACON_FAST_MS;  /* start fast, back off */
    s_relay_last_ms  = millis() - MESH_RELAY_HOLD_MS;  /* a fresh node is a leaf */
    s_data_seq       = 0;
    s_rx_rssi        = 0;
    s_rx_snr         = 0;
    s_air_ctrl       = 0;
    s_air_data       = 0;
    s_tx_ok          = 0;
    s_tx_busy        = 0;
    s_tx_assign      = 0;
    s_rx_any         = 0;
    s_rx_assign      = 0;
    s_adopt          = 0;
    s_tx_host        = 0;
    s_rx_downlink    = 0;
    s_last_type      = 0xFF;
    s_tx_next_ms     = 0;
    s_tx_backoff_ms  = MESH_TX_BACKOFF_MIN_MS;
    s_tx_fast_armed  = false;
    s_rand_state     = 0x9E3779B9u ^ millis();  /* per-node, non-zero */
    if (s_rand_state == 0) {
        s_rand_state = 0x1234567u;
    }
    memset(s_pending, 0, sizeof(s_pending));

    mesh_refresh_radio_params();

    /* M5 recovery state.  s_boot_epoch is *not* reset here: it is owned by
     * mesh_apply_role() and must survive an enable/disable cycle. */
    s_root_epoch   = 0;
    s_epoch_valid    = false;
    s_claim_due      = false;
    s_alive_next_ms  = 0;
    s_reclaim_next_ms = 0;
    s_reclaim_interval_ms = MESH_JOIN_INTERVAL_MAX_MS;
    s_claim_repeat_ms = 0;
    s_had_parent     = false;
    s_boot_ms        = millis();
    memset(s_heard_ms, 0, sizeof(s_heard_ms));
    s_dup_pending = false;
    memset(s_child_bm, 0, sizeof(s_child_bm));
    memset(s_child_bm_ms, 0, sizeof(s_child_bm_ms));
    memset(s_child_heard_ms, 0, sizeof(s_child_heard_ms));
    memset(s_direct_owner, 0, sizeof(s_direct_owner));
    memset(s_direct_claim_ms, 0, sizeof(s_direct_claim_ms));
    memset(s_cover, 0, sizeof(s_cover));
    memset(s_topo_parent, 0, sizeof(s_topo_parent));
    memset(s_topo_age_ms, 0, sizeof(s_topo_age_ms));
    memset(s_topo_link, 0, sizeof(s_topo_link));
    memset(s_topo_cost, MESH_TOPO_NO_LINK, sizeof(s_topo_cost));
    memset(s_topo_raw_cost, MESH_TOPO_NO_LINK, sizeof(s_topo_raw_cost));
    s_topo_due        = false;
    s_topo_next_ms    = 0;
    s_topo_force_notify_until_ms = 0;

    /* M7 standby state.  s_root_alive_ms starts at the boot reference so the
     * backstop also fires for a standby that boots into a dead network. */
    s_root_seen     = false;
    s_root_alive_ms = millis();
    s_probe_active    = false;
    s_probe_src       = MESH_ADDR_NONE;
    s_probe_deadline  = 0;
    s_probe_miss      = 0;
    s_probe_first_ms  = 0;

    s_mon_parent      = MESH_ADDR_NONE;
    s_mon_parent_ms   = 0;
    s_parent_alive_ms = 0;
    s_mon_claim_ms    = 0;

    /* M8 root conflict.  A root (re)enters its solo check on every fresh
     * start; a non-root never runs it (guarded by mesh_is_root()). */
    s_root_serving  = false;
    s_contend_until_ms = 0;
    s_contend_next_ms  = 0;

    mesh_alloc_reset();
    s_table_ver_seen = mesh_alloc_version();    /* no pending flood after reset */
    s_table_dirty    = false;
    s_table_dirty_ms = 0;
    mesh_update_state();
}

/* Returns true when (type,src,dst,seq) was already seen (drop as duplicate).
 * `dst` separates the streams one node multiplexes onto one seq counter -- the
 * root's nodeward frames to different children, a relay's link acks to different
 * parents -- which otherwise suppress each other. */
static bool mesh_dedup_check(uint8_t type, uint8_t src, uint8_t dst, uint8_t seq)
{
    uint32_t now = millis();
    uint32_t window = MESH_DEDUP_MS;

    if (type == MESH_TYPE_DATA_ROOTWARD || type == MESH_TYPE_DATA_NODEWARD ||
        type == MESH_TYPE_LINK_ACK) {
        window = MESH_DEDUP_DATA_MS;
    }

    for (uint8_t i = 0; i < MESH_DEDUP_SIZE; i++) {
        if (s_dedup[i].valid && s_dedup[i].type == type &&
            s_dedup[i].src == src && s_dedup[i].dst == dst &&
            s_dedup[i].seq == seq &&
            (uint32_t)(now - s_dedup[i].at) < window) {
            return true;
        }
    }
    s_dedup[s_dedup_idx].type  = type;
    s_dedup[s_dedup_idx].src   = src;
    s_dedup[s_dedup_idx].dst   = dst;
    s_dedup[s_dedup_idx].seq   = seq;
    s_dedup[s_dedup_idx].at    = now;
    s_dedup[s_dedup_idx].valid = true;
    s_dedup_idx = (uint8_t)((s_dedup_idx + 1) % MESH_DEDUP_SIZE);
    return false;
}

/* ======================================================================= */
/*  Timer-driven housekeeping                                             */
/* ======================================================================= */

/* Small xorshift PRNG: makes the retry backoff random per node so units that
 * collided do not retry in lockstep. */
static uint32_t mesh_rand(void)
{
    uint32_t x = s_rand_state;
    x ^= x << 13;
    x ^= x >> 17;
    x ^= x << 5;
    s_rand_state = x;
    return x;
}

/* Draw a delay in [window/2, window] ms from the current backoff window. */
static uint32_t mesh_tx_backoff_draw(void)
{
    uint32_t half = s_tx_backoff_ms / 2;
    return half + (mesh_rand() % (half + 1));
}

/* Transmit one frame *now*.  Listen before talk is an RSSI check here, not a
 * blocking CAD inside psend (which would blow the WiRoc host's ~100 ms reply
 * window).  Returns false when the radio is busy; the caller decides whether
 * to back off (queued mesh traffic) or report busy to the host (host-originated
 * traffic, which owns the retry). */
static bool mesh_tx_radio_send(const uint8_t *frame, uint8_t len, bool skip_lbt)
{
    mesh_header_t h;
    uint32_t air;

    /* THE silence guarantee: a passive standby never puts anything on air.
     * Every transmit path funnels through here (the only api.lora.psend caller),
     * so this single gate is what makes the observer silent -- regardless of
     * which RX handlers or housekeeping it runs. */
    if (mesh_is_standby()) {
        return false;
    }
    if (!skip_lbt && lbt_channel_busy()) {
        s_tx_busy++;
        s_tx_refuse_reason = 3;
        return false;
    }
    if (!api.lora.psend(len, (uint8_t *)frame, false)) {
        s_tx_busy++;
        s_tx_refuse_reason = 4;
        return false;
    }
    s_tx_refuse_reason = 0;
    s_tx_ok++;
    /* The red LED reflects host-originated ATC+SEND only; light it here too so
     * a relay/beacon/claim/ACK hop is visible.  send_cb() clears it on TxDone. */
    digitalWrite(LED_RED_TRANSMIT, LOW);
    /* Overhead accounting: bucket the frame's airtime as data or control. */
    mesh_wire_decode(frame, &h);
    air = mesh_frame_airtime_ms(len);
    if (h.type == MESH_TYPE_DATA_ROOTWARD || h.type == MESH_TYPE_DATA_NODEWARD) {
        s_air_data += air;
    } else {
        s_air_ctrl += air;
    }
    return true;
}

/* Mark a still-queued DATA_ROOTWARD for (src, seq) as cancelled, so the drain
 * drops it instead of putting it on air.  Used when the root is already known
 * to hold that frame, which makes our forward pure airtime -- see
 * mesh_rx_data_nodeward().  Only the queue is touched; the caller owns the
 * pending slot. */
static void mesh_tx_cancel_rootward(uint8_t src, uint8_t seq)
{
    for (uint8_t i = 0, idx = s_txq_head; i < s_txq_count; i++) {
        mesh_header_t h;

        if (s_txq[idx].len >= MESH_HEADER_SIZE) {
            mesh_wire_decode(s_txq[idx].buf, &h);
            if (h.type == MESH_TYPE_DATA_ROOTWARD && h.src == src && h.seq == seq) {
                s_txq[idx].cancelled = true;
            }
        }
        idx = (uint8_t)((idx + 1) % MESH_TX_QUEUE_SIZE);
    }
}

static void mesh_tx_drain(void)
{
    uint32_t now;

    /* A frame that became redundant while it waited is dropped rather than
     * transmitted -- see mesh_tx_cancel_rootward().  No backoff and no radio
     * access, so the next frame gets its turn on this same tick.  This loop's
     * own count test also covers the empty queue, so there is no separate
     * early return before it. */
    while (s_txq_count > 0 && s_txq[s_txq_head].cancelled) {
        s_txq_head = (uint8_t)((s_txq_head + 1) % MESH_TX_QUEUE_SIZE);
        s_txq_count--;
    }
    if (s_txq_count == 0) {
        return;
    }
    now = millis();
    if ((int32_t)(now - s_tx_next_ms) < 0) {
        return;                             /* still in the post-busy backoff */
    }
    /* A queued frame is tried as soon as the backoff has elapsed. */
    if (mesh_tx_radio_send(s_txq[s_txq_head].buf, s_txq[s_txq_head].len, false)) {
        s_txq_head = (uint8_t)((s_txq_head + 1) % MESH_TX_QUEUE_SIZE);
        s_txq_count--;
        s_tx_backoff_ms = MESH_TX_BACKOFF_MIN_MS;   /* reset after a clean send */
        return;
    }
    /* Radio refused (busy): wait a randomised window (doubling per consecutive
     * busy attempt) before trying the same frame again. */
    s_tx_next_ms = now + mesh_tx_backoff_draw();
    if (s_tx_backoff_ms < MESH_TX_BACKOFF_MAX_MS) {
        s_tx_backoff_ms *= 2;
        if (s_tx_backoff_ms > MESH_TX_BACKOFF_MAX_MS) {
            s_tx_backoff_ms = MESH_TX_BACKOFF_MAX_MS;
        }
    }
}

/* Arm the fast-drain one-shot when there is queued point-to-point work.  Called
 * when such a frame is queued, and again after every fast drain (to send the
 * rest of the queue, or to wait out a busy backoff).  Broadcasts never reach
 * here -- they stay on the periodic tick, whose per-node phase spreads the
 * relays.  Arming is idempotent: a second queued frame does not push the
 * already-scheduled drain further out. */
static void mesh_tx_schedule(void)
{
    uint32_t now, delay;

    if (s_tx_fast_armed || !mesh_is_enabled() || s_txq_count == 0) {
        return;
    }
    now = millis();
    if ((int32_t)(now - s_tx_next_ms) < 0) {
        delay = (uint32_t)(s_tx_next_ms - now);   /* hold off: channel was busy */
    } else {
        delay = MESH_TX_FAST_MS;
        if (!s_txq[s_txq_head].ack) {
            delay += mesh_rand() % MESH_TX_FAST_JITTER_MS;
        }
    }
    /* No create() here -- RAK_TIMER_3 is created once in mesh_init().
     * UTIL_TIMER_Create() blanks the object's Next instead of unlinking it, so
     * creating a timer that is still linked truncates the global timer list and
     * silently kills every timer behind it.  It is also the one timer call with
     * no critical section of its own, while stop() and start() each have one
     * (stm32_timer.c).  This function runs in both contexts -- the SUBGHZ
     * interrupt via mesh_tx_enqueue(), and the main loop via mesh_tx_fast_cb()
     * -- and stop-then-create is not atomic as a pair: the ISR could arm
     * between our stop and our create, and the create would then blank the
     * object it had just linked.  With create() hoisted out, the surviving
     * stop/start pair is safe from either context. */
    api.system.timer.stop(RAK_TIMER_3);
    if (api.system.timer.start(RAK_TIMER_3, delay, NULL)) {
        s_tx_fast_armed = true;
    }
}

static void mesh_tx_fast_cb(void *)
{
    s_tx_fast_armed = false;
    mesh_tx_drain();            /* one frame, or a fresh busy backoff          */
    mesh_tx_schedule();         /* more queued, or the backoff to wait out     */
}

static void mesh_timer_cb(void *)
{
    uint32_t now;

    if (!mesh_is_enabled() || !mesh_has_node_device_id()) {
        return;                         /* every mesh device carries a device id */
    }
    /* Perform any save an RX handler asked for -- here, in the main loop,
     * never in the radio ISR (see mesh_config_save_deferred).  Before the
     * standby / contending-root branch below, both of which can return. */
    if (s_cfg_save_due) {
        s_cfg_save_due = false;
        mesh_config_save();
    }
    mesh_refresh_radio_params();
    mesh_tx_drain();

    now = millis();

    /* Standby root (M7): a silent shadow root.  Run its liveness detector,
     * then fall through the common flow -- a standby is not the root, so it
     * skips the root-only housekeeping below; anything it would transmit is
     * dropped by the silence gate. */
    if (mesh_is_standby()) {
        mesh_standby_tick(now);
    }
    /* Deliberately not an `else if`: mesh_standby_tick() can promote us
     * (mesh_standby_takeover -> mesh_set_root), and an else would then skip
     * the check below on the very tick of the promotion -- mesh_state_clear()
     * leaves s_root_serving false and s_beacon_next_ms 0, so the fresh root
     * would beacon, sweep evictions and flood an ADDR_TABLE before its M8
     * solo check had even been armed.  Re-testing here puts it straight into
     * contention instead.  A standby that did not promote is not the root, so
     * this is false for it exactly as the else-if was. */
    if (mesh_is_root() && !s_root_serving) {
        /* A root that has not yet passed its solo check (M8) serves nothing:
         * it only probes for a rival, then asserts or stands down. */
        mesh_root_contend_tick(now);
        return;
    }

    /* Beacons: the root and every routable node advertise periodically so
     * neighbours can pick parents and detect a node going down.  The interval
     * backs off toward MESH_BEACON_MAX_MS while stable, and is reset fast on
     * any topology change (join, re-attach, epoch change). */
    if ((int32_t)(now - s_beacon_next_ms) >= 0) {
        bool recovering = mesh_is_root() &&
                          (uint32_t)(now - s_boot_ms) < MESH_RECOVER_MS;
        uint32_t interval;

        if (recovering) {
            interval = MESH_BEACON_FAST_MS;
        } else {
            interval = s_beacon_interval_ms;
            /* A leaf (no children) is on nobody's path: it only needs to
             * advertise itself as a potential parent occasionally. */
            if (!mesh_is_root() && !mesh_is_relay()) {
                interval *= MESH_BEACON_LEAF_MULT;
            }
        }

        mesh_emit_beacon();
        /* Jitter the next beacon so nodes that started (or reset) together do
         * not key up in lockstep -- their only other decorrelation is the
         * housekeeping tick phase. */
        s_beacon_next_ms = now + interval +
                           mesh_rand() % (interval * MESH_BEACON_JITTER_PCT / 100 + 1);

        if (!recovering && s_beacon_interval_ms < MESH_BEACON_MAX_MS) {
            s_beacon_interval_ms *= 2;
            if (s_beacon_interval_ms > MESH_BEACON_MAX_MS) {
                s_beacon_interval_ms = MESH_BEACON_MAX_MS;
            }
        }
    }
    mesh_check_parent_staleness(now);
    mesh_monitor_tick(now);
    mesh_pending_tick(now);

    if (mesh_is_root()) {
        /* Subtree-scoped eviction: a known direct child whose liveness aggregate
         * has been silent for MESH_EVICT_MS takes its whole covered subtree with
         * it, so a dead branch expires as one coherent event rather than as N
         * independent per-address timers.  s_child_heard_ms is refreshed by the
         * child's aggregates and by its beacons (mesh_rx_alive / mesh_rx_beacon),
         * so a child that merely stopped being a relay -- and went quiet on the
         * aggregate timer -- is not mistaken for a dead one. */
        for (uint8_t c = MESH_FIRST_NONROOT_ADDR; c <= MESH_ADDR_MAX; c++) {
            if (s_child_heard_ms[c] == 0 ||
                (uint32_t)(now - s_child_heard_ms[c]) <= MESH_EVICT_MS) {
                continue;
            }
            for (uint8_t a = MESH_FIRST_NONROOT_ADDR; a <= MESH_ADDR_MAX; a++) {
                if (s_cover[a] == c) {
                    mesh_alloc_free(a);
                    s_cover[a]        = MESH_ADDR_NONE;
                    s_direct_owner[a] = MESH_ADDR_NONE; /* no claim to protect once freed */
                    s_heard_ms[a]     = now;    /* neutral until re-allocated */
                    mesh_topo_clear_dangling_parent(a);
                }
            }
            s_child_heard_ms[c] = 0;
            s_child_bm[c]       = 0;
            s_child_bm_ms[c]    = 0;
        }
        /* Backstop: any still-allocated address that has itself been silent (a
         * leaf directly under the root node has no covering direct child). */
        for (uint8_t a = MESH_FIRST_NONROOT_ADDR; a <= MESH_ADDR_MAX; a++) {
            if (mesh_alloc_occupies(a) &&
                (uint32_t)(now - s_heard_ms[a]) > MESH_EVICT_MS) {
                mesh_alloc_free(a);
                s_cover[a]        = MESH_ADDR_NONE;
                s_direct_owner[a] = MESH_ADDR_NONE; /* no claim to protect once freed */
                s_heard_ms[a]     = now;        /* neutral until re-allocated */
                mesh_topo_clear_dangling_parent(a);
            }
        }
        /* Flood the occupied bitmap when the table actually changed (an address
         * was allocated, claimed or recycled), coalescing a burst of changes
         * into one flood, and otherwise only on the slow backstop timer. */
        {
            uint16_t ver = mesh_alloc_version();
            if (ver != s_table_ver_seen && !s_table_dirty) {
                s_table_dirty    = true;    /* start the coalescing window */
                s_table_dirty_ms = now;
            }
            if ((int32_t)(now - s_table_next_ms) >= 0 ||
                (s_table_dirty &&
                 (uint32_t)(now - s_table_dirty_ms) >= MESH_TABLE_DEBOUNCE_MS)) {
                uint8_t bm[2];
                mesh_alloc_bitmap(bm);
                mesh_send_broadcast(MESH_TYPE_ADDR_TABLE, MESH_DEFAULT_TTL, bm, 2);
                s_table_ver_seen = ver;
                s_table_dirty    = false;
                s_table_next_ms  = now + MESH_TABLE_INTERVAL_MS;
            }
        }
    } else {
        if (s_state == MESH_STATE_JOINING) {
            /* Ask the root for an address, backing off between attempts. */
            if ((int32_t)(now - s_join_next_ms) >= 0) {
                mesh_send_broadcast(MESH_TYPE_JOIN_REQ, MESH_DEFAULT_TTL,
                                    s_cfg.device_id, MESH_NODE_DEVICE_ID_LEN);
                if (s_join_interval_ms < MESH_RECLAIM_MAX_MS) {
                    s_join_interval_ms += MESH_JOIN_INTERVAL_MS;
                    if (s_join_interval_ms > MESH_RECLAIM_MAX_MS) {
                        s_join_interval_ms = MESH_RECLAIM_MAX_MS;
                    }
                }
                s_join_next_ms = now + s_join_interval_ms;
            }
        } else if (s_state == MESH_STATE_JOINED &&
                   mesh_get_address() != MESH_ADDR_NONE) {
            /* Claim: (re)bind our address to our device id so a restarted root
             * can rebuild its RAM-only table.  An event (epoch change, boot,
             * re-attach) makes it immediate; the slow backstop catches a claim
             * that was lost -- the root was still booting when it went out, and
             * a lost claim never comes back, because nothing else tells the
             * root we exist.  It would then hand our address to the next node
             * that joins.  Claims are hop-by-hop unicast, so the backstop is a
             * couple of frames per node every MESH_ALIVE_INTERVAL_MS. */
            bool     routeless  = (s_route.parent_addr == MESH_ADDR_NONE);
            uint32_t next_claim = routeless ? s_reclaim_interval_ms
                                            : MESH_ALIVE_INTERVAL_MS;
            if (s_claim_due) {
                mesh_send_claim();
                s_claim_due       = false;
                s_reclaim_next_ms = now + next_claim;
                /* Nothing acks a claim end to end, so repeat the event-driven
                 * one once (the periodic backstop covers the rest).  A flood
                 * needs no repeat: it already repeats every next_claim. */
                s_claim_repeat_ms = routeless ? 0 : now + MESH_CLAIM_REPEAT_MS;
                if (routeless) {
                    mesh_reclaim_backoff();
                }
            } else if ((int32_t)(now - s_reclaim_next_ms) >= 0) {
                /* No route: we lost our parent, or booted on the address in
                 * flash.  Every other transmit path is gated on a parent and
                 * emitting a beacon needs one, so without this the node goes
                 * silent for good: the root never sees it, and a radio that has
                 * just refused a frame (busy) stays in standby with receive
                 * disarmed until its next transmit.  Claiming re-binds us at the
                 * root and re-arms the receiver, so the next beacon gives us a
                 * parent.  That is why the interval starts shorter than
                 * MESH_ALIVE_INTERVAL_MS without a route -- and why it still
                 * backs off (MESH_JOIN_INTERVAL_MAX_MS -> MESH_RECLAIM_MAX_MS)
                 * rather than flooding at that short rate forever when nobody
                 * is in range to answer it. */
                mesh_send_claim();
                s_reclaim_next_ms = now + next_claim;
                if (routeless) {
                    mesh_reclaim_backoff();
                }
            }
            /* Deferred duplicate of an event-driven claim (see above). */
            if (s_claim_repeat_ms != 0 && (int32_t)(now - s_claim_repeat_ms) >= 0) {
                s_claim_repeat_ms = 0;
                mesh_send_claim();
            }
            /* Periodic liveness: a subtree aggregate a deep idle node would
             * otherwise never get to the root (its beacon is link-local).
             * Rate is set by MESH_ALIVE_INTERVAL_MS, which the eviction window
             * (MESH_EVICT_MS) must stay comfortably above. */
            if ((int32_t)(now - s_alive_next_ms) >= 0) {
                mesh_send_alive();
            }
            /* Topology report: event-driven (attach / parent change) and a
             * slow backstop, so the root's node/link map stays current. */
            if (s_topo_due || (int32_t)(now - s_topo_next_ms) >= 0) {
                mesh_send_topology();
                s_topo_due = false;
            }
        }
    }
}

/* Bind the mesh timer ids to their handlers, once, from mesh_init().  Both ids
 * keep the same handler and mode for the life of the program, so the arming
 * paths below only ever stop() and start() -- see mesh_tx_schedule() for why
 * create() must not sit in a path the radio ISR can reach. */
static bool mesh_timers_create(void)
{
    bool ok = true;

    ok &= api.system.timer.create(RAK_TIMER_2, mesh_timer_cb, RAK_TIMER_PERIODIC);
    ok &= api.system.timer.create(RAK_TIMER_3, mesh_tx_fast_cb, RAK_TIMER_ONESHOT);
    ok &= api.system.timer.create(RAK_TIMER_1, mesh_rx_drain_cb, RAK_TIMER_ONESHOT);
    return ok;
}

static void mesh_timer_start(void)
{
    api.system.timer.stop(RAK_TIMER_2);
    api.system.timer.start(RAK_TIMER_2, MESH_TIMER_PERIOD_MS, NULL);
}

static void mesh_timer_stop(void)
{
    api.system.timer.stop(RAK_TIMER_2);
    if (s_tx_fast_armed) {
        api.system.timer.stop(RAK_TIMER_3);
        s_tx_fast_armed = false;
    }
}

/* ======================================================================= */
/*  Lifecycle + accessors                                                 */
/* ======================================================================= */

/* --- Radio parameters + LoRa airtime ------------------------------------ */

/* Bandwidth enum index (RAK) to Hz.  7 == 31.25 kHz ("32 kHz" narrowband). */
static uint32_t mesh_bw_hz(uint8_t idx)
{
    switch (idx) {
    case 0: return 125000;  case 1: return 250000;  case 2: return 500000;
    case 3: return 7800;    case 4: return 10400;   case 5: return 15600;
    case 6: return 20800;   case 7: return 31250;   case 8: return 41700;
    case 9: return 62500;   default: return 125000;
    }
}

static void mesh_refresh_radio_params(void)
{
    s_sf  = service_lora_p2p_get_sf();
    s_bw  = (uint8_t)service_lora_p2p_get_bandwidth();
    s_cr  = service_lora_p2p_get_codingrate();
    s_ppl = service_lora_p2p_get_preamlen();
    s_lde = service_lora_p2p_get_low_datarate_optimize();
}

/* LoRa frame airtime in ms (CR 4/(4+cr), CRC on), from the active radio params.
 * Tsym = 2^SF / BW; n = 8 + max(ceil((8L - 4SF + 28 + 16)/(4(SF - 2DE))),0)*(4+CR),
 * where 28 = 8 + 20 header bits for SF7+ but 20 for SF5/SF6 (SX126x 6.1.4). */
static uint32_t mesh_frame_airtime_ms(uint8_t len)
{
    uint32_t bw = mesh_bw_hz(s_bw);
    uint32_t sf = (s_sf >= 5) ? s_sf : 7;
    uint32_t cr = (s_cr >= 1 && s_cr <= 4) ? s_cr : 1;
    uint64_t tsym_ns = ((uint64_t)1 << sf) * 1000000000ull / bw;
    uint8_t  de = (s_lde || tsym_ns > 16000000ull) ? 1u : 0u;
    /* SF7+: +8 term and 20 header bits; SF5/SF6 drop the +8 (SX126x 6.1.4) */
    int32_t  num = 8 * (int32_t)len - 4 * (int32_t)sf + 20 + 16 + (sf <= 6 ? 0 : 8); /* CRC on */
    uint32_t den = 4 * (sf - 2 * de);
    int32_t  pl = (num > 0 && den > 0) ? (num + (int32_t)den - 1) / (int32_t)den : 0;
    uint32_t n_payload = 8 + (uint32_t)pl * (cr + 4);
    /* preamble + hdr: 6.25 symbols for SF5/SF6, 4.25 for the rest (SX126x 6.1.4) */
    uint32_t n_total   = (s_ppl >= 5 ? s_ppl : 8) + (sf <= 6 ? 6u : 4u);

    return (uint32_t)(((uint64_t)(n_total + n_payload) * tsym_ns) / 1000000ull + 1u);
}

/* Implicit-ACK wait for a frame of `len` bytes: ~2x its airtime plus
 * MESH_LINK_ACK_MARGIN_MS, floored so very fast datarates still leave room
 * for a reply. */
static uint32_t mesh_link_ack_timeout_for(uint8_t len)
{
    uint32_t t = 2 * mesh_frame_airtime_ms(len) + MESH_LINK_ACK_MARGIN_MS;
    return (t < MESH_LINK_ACK_MIN_MS) ? MESH_LINK_ACK_MIN_MS : t;
}

uint32_t mesh_get_link_ack_timeout_ms(void)
{
    return mesh_link_ack_timeout_for((uint8_t)(MESH_HEADER_SIZE + 32));
}

void mesh_get_counters(mesh_counters_t *out)
{
    out->tx_ok     = s_tx_ok;
    out->tx_busy   = s_tx_busy;
    out->tx_assign = s_tx_assign;
    out->rx_any    = s_rx_any;
    out->rx_assign = s_rx_assign;
    out->adopt     = s_adopt;
    out->tx_host   = s_tx_host;
    out->rx_downlink = s_rx_downlink;
    out->last_type = s_last_type;
}

uint16_t mesh_get_overhead_pct(void)
{
    uint64_t total = (uint64_t)s_air_ctrl + s_air_data;

    if (total == 0) {
        return 0;
    }
    return (uint16_t)((uint64_t)s_air_ctrl * 100u / total);
}

/* Reset the adaptive beacon to the fast interval (emit on the next tick). */
static void mesh_beacon_fast(void)
{
    s_beacon_interval_ms = MESH_BEACON_FAST_MS;
    s_beacon_next_ms     = 0;
}

/* A node is a relay while a child has recently declared itself to us: a
 * rootward unicast (DATA_ROOTWARD or claim) addressed to us, a periodic ADDR_ALIVE
 * aggregate addressed to us, or a beacon from a child we already know.  Only a
 * node that selected us as its parent ever does that.  A childless node is a
 * leaf and beacons more slowly. */
static bool mesh_is_relay(void)
{
    return (uint32_t)(millis() - s_relay_last_ms) < MESH_RELAY_HOLD_MS;
}

/* Which of `bits` are currently protected under some owner other than
 * `owner` -- proven directly via mesh_note_relay(direct=true) (data
 * traffic's own last_hop, or a child's single-hop ADDR_ALIVE) within the
 * last MESH_DIRECT_CLAIM_HOLD_MS, and therefore not up for grabs by a
 * merely periodic ADDR_ALIVE snapshot's reported bits. */
static uint16_t mesh_bm_protected_elsewhere(uint8_t owner, uint16_t bits)
{
    uint32_t now = millis();
    uint16_t protected_mask = 0;

    for (uint8_t a = MESH_FIRST_NONROOT_ADDR; a <= MESH_ADDR_MAX; a++) {
        uint16_t bit = (uint16_t)(1u << a);

        if ((bits & bit) && s_direct_owner[a] != MESH_ADDR_NONE &&
            s_direct_owner[a] != owner &&
            (uint32_t)(now - s_direct_claim_ms[a]) < MESH_DIRECT_CLAIM_HOLD_MS) {
            protected_mask |= bit;
        }
    }
    return protected_mask;
}

/* A bit just confirmed under `owner` cannot still be valid under any other
 * child's bitmap -- clear it everywhere else immediately, rather than
 * waiting for that other child's own next (rebuilt-from-scratch) report to
 * quietly drop it.  Keeps at most one child claiming any given address at
 * a time.
 *
 * `authoritative` distinguishes direct proof (data traffic's own last_hop,
 * or a child's own single-hop ADDR_ALIVE) from that *same* ADDR_ALIVE's
 * *reported* bits about its subtree, which are only a snapshot of a child's
 * own possibly-stale belief.  A non-authoritative claim never overrides a still-fresh
 * authoritative one for the same address -- otherwise a stale aggregate
 * landing moments after we just proved the real path from live traffic
 * could reassign it before an in-flight ack has a chance to retrace that
 * same path back to the sender. An authoritative claim always wins and
 * resets the protection window. */
static void mesh_child_bm_claim(uint8_t owner, uint16_t bits, bool authoritative)
{
    uint16_t effective;

    /* `owner` must be a real child address.  With owner out of range -- 0 for
     * MESH_ADDR_NONE, or 1 for the root -- the loop below matches no `c` at
     * all, so instead of moving the bits to their owner it clears them from
     * every child, and the authoritative branch then stamps
     * s_direct_owner[] with MESH_ADDR_NONE, which reads back as "unprotected"
     * in mesh_bm_protected_elsewhere().  One bad address therefore erases a
     * live subtree bit everywhere and drops its protection with it. */
    if (owner < MESH_FIRST_NONROOT_ADDR || owner > MESH_ADDR_MAX) {
        return;
    }
    effective = authoritative ? bits
                        : (uint16_t)(bits & ~mesh_bm_protected_elsewhere(owner, bits));

    for (uint8_t c = MESH_FIRST_NONROOT_ADDR; c <= MESH_ADDR_MAX; c++) {
        if (c != owner) {
            s_child_bm[c] = (uint16_t)(s_child_bm[c] & ~effective);
        }
    }
    if (authoritative) {
        uint32_t now = millis();
        for (uint8_t a = MESH_FIRST_NONROOT_ADDR; a <= MESH_ADDR_MAX; a++) {
            if (bits & (uint16_t)(1u << a)) {
                s_direct_owner[a]    = owner;
                s_direct_claim_ms[a] = now;
            }
        }
    }
}

/* Root: directly assert that `owner` covers `addr` -- used by every
 * authoritative source (a beacon depth-match confirming a direct child, or
 * a DATA_ROOTWARD/claim/topology report's last_hop).  Shares the same protection
 * record as mesh_child_bm_claim, so a periodic ADDR_ALIVE snapshot cannot
 * immediately override this with a staler belief about the same address;
 * see mesh_rx_alive's use of mesh_bm_protected_elsewhere for the other
 * side of that guard. A node is never both applying this and
 * mesh_child_bm_claim's protection at once -- root and non-root branches
 * are mutually exclusive -- so sharing s_direct_owner/s_direct_claim_ms
 * between the two is safe. */
static void mesh_cover_claim(uint8_t addr, uint8_t owner)
{
    if (addr < MESH_FIRST_NONROOT_ADDR || addr > MESH_ADDR_MAX) {
        return;
    }
    s_cover[addr]        = owner;
    s_direct_owner[addr] = owner;
    s_direct_claim_ms[addr] = millis();
}

/* Record that a child just routed through us: refresh its liveness entry and
 * our relay status.  `child` is the header `src` of the rootward unicast or
 * liveness aggregate it sent us -- trustworthy as "my direct child" only
 * when `direct` is true.  A liveness aggregate is single-hop by design, so
 * it is always direct; a forwarded DATA_ROOTWARD/claim preserves the *original*
 * sender's address through every hop, so for those `direct` must reflect
 * whether this copy has actually traveled zero hops yet (h->hops ==
 * MESH_DEFAULT_TTL) -- otherwise `child` may be a deeper descendant reached
 * through some other child of ours, not a one-hop neighbour.
 *
 * On the leaf->relay transition, reset the beacon to the normal rate so the
 * new child can track us promptly, and fire a liveness aggregate at once (we
 * now have a subtree to publish). */
static void mesh_note_relay(uint8_t child, bool direct)
{
    bool was = mesh_is_relay();

    s_relay_last_ms = millis();
    if (direct && child >= MESH_FIRST_NONROOT_ADDR && child <= MESH_ADDR_MAX) {
        if (s_child_heard_ms[child] == 0) {
            s_child_bm[child]    = (uint16_t)(1u << child); /* at least itself */
            s_child_bm_ms[child] = 0;                       /* no subtree yet  */
            mesh_child_bm_claim(child, (uint16_t)(1u << child), true);
            if (was) {
                /* A new child under an existing relay: publish the updated
                 * subtree promptly, so the root (liveness) and our parent
                 * (nodeward-frame steering) can reach it without waiting a whole
                 * aggregate interval. */
                s_alive_next_ms = 0;
            }
        }
        s_child_heard_ms[child] = millis();
    }
    if (!was) {
        mesh_beacon_fast();
        s_alive_next_ms = 0;            /* publish the new subtree promptly */
    }
}

/* The root always owns MESH_ROOT_ADDR; a demoted root must rejoin. */
static void mesh_apply_role(void)
{
    if (mesh_is_root()) {
        if (mesh_get_address() != MESH_ROOT_ADDR) {
            mesh_set_address(MESH_ROOT_ADDR);
            mesh_config_save();
        }
        /* A node promoted to root keeps whatever route it had as a node; drop
         * it, so the root reports cost 0 / no parent from the first frame. */
        memset(&s_route, 0, sizeof(s_route));
        s_route.parent_addr = MESH_ADDR_NONE;
        /* Give this root run a fresh epoch so nodes detect the restart and
         * re-announce their flash-stored addresses. */
        if (s_boot_epoch == 0) {
            s_cfg.boot_count = (uint16_t)(s_cfg.boot_count + 1);
            if (s_cfg.boot_count == 0) {
                s_cfg.boot_count = 1;   /* wrap past the "unknown" value */
            }
            s_boot_epoch = s_cfg.boot_count;
            mesh_config_save();
        }
    } else if (mesh_get_address() == MESH_ROOT_ADDR) {
        mesh_set_address(MESH_ADDR_NONE);
        mesh_config_save();
    }
}

bool mesh_init(void)
{
    if (!mesh_config_load()) {
        /* Virgin device (or incompatible version): use defaults in RAM only.
         * We don't force a flash write here; it happens on the first change. */
        mesh_config_defaults();
    }
    /* Report a timer-create failure through the return value rather than
     * bailing out: the rest of the init still has to run, or the module is
     * left half-configured for a caller that ignores the result. */
    bool ok = mesh_timers_create();

    mesh_state_clear();
    mesh_apply_role();
    mesh_update_state();
    if (mesh_is_enabled()) {
        mesh_timer_start();
    }
    return ok;
}

bool mesh_is_enabled(void)
{
    return (s_cfg.flags & MESH_FLAG_ENABLED) != 0;
}

void mesh_set_enabled(bool enabled)
{
    bool was = mesh_is_enabled();

    if (enabled) {
        s_cfg.flags |= MESH_FLAG_ENABLED;
    } else {
        s_cfg.flags &= (uint8_t)~MESH_FLAG_ENABLED;
    }

    if (enabled && !was) {
        mesh_apply_role();
        mesh_state_clear();
        mesh_timer_start();
    } else if (!enabled && was) {
        mesh_timer_stop();
        mesh_state_clear();
        MessageQueue_setTopoDirty(false); /* nothing left to notify the host about */
    }
}

bool mesh_is_root(void)
{
    return (s_cfg.flags & MESH_FLAG_ROOT) != 0;
}

void mesh_set_root(bool root)
{
    bool was = mesh_is_root();

    if (root) {
        s_cfg.flags |= MESH_FLAG_ROOT;
        s_cfg.flags &= (uint8_t)~MESH_FLAG_STANDBY; /* roles are exclusive */
    } else {
        s_cfg.flags &= (uint8_t)~MESH_FLAG_ROOT;
    }
    if (root != was) {
        /* A role change restarts the solo check: a fresh root must re-prove
         * it is alone before it serves. */
        s_root_serving   = false;
        s_contend_until_ms = 0;
    }
    mesh_apply_role();
    mesh_update_state();
}

bool mesh_is_standby(void)
{
    return (s_cfg.flags & MESH_FLAG_STANDBY) != 0;
}

void mesh_set_standby(bool standby)
{
    if (standby) {
        s_cfg.flags |= MESH_FLAG_STANDBY;
        s_cfg.flags &= (uint8_t)~MESH_FLAG_ROOT;  /* roles are exclusive */
        /* An observer holds no address and is not a tree member. */
        s_cfg.address = MESH_ADDR_NONE;
        s_root_serving = false;       /* no longer a serving root         */
        mesh_state_clear();
    } else {
        s_cfg.flags &= (uint8_t)~MESH_FLAG_STANDBY;
    }
    mesh_update_state();
}

uint8_t mesh_get_address(void)
{
    return (uint8_t)(s_cfg.address & MESH_ADDR_MASK);
}

void mesh_set_address(uint8_t address)
{
    s_cfg.address = (uint8_t)(address & MESH_ADDR_MASK);
}

/* The active root and a passive standby both maintain the root-owned tables
 * (address <-> device-id map, topology, liveness): a standby is a "shadow root"
 * that mirrors the root's state without transmitting (mesh_tx_radio_send drops
 * every frame it would send). */
static bool mesh_at_root(void)
{
    return mesh_is_root() || mesh_is_standby();
}

/* True when a frame's header `dst` addresses this node.  A standby additionally
 * treats the root's well-known address as its own, so it absorbs the rootward
 * traffic that reaches the root on its final hop (claims, liveness aggregates,
 * topology reports) even though it holds no address of its own. */
static bool mesh_addressed_to_me(uint8_t dst)
{
    return dst != MESH_ADDR_NONE &&
           (dst == mesh_get_address() ||
            (mesh_is_standby() && dst == MESH_ROOT_ADDR));
}

bool mesh_has_node_device_id(void)
{
    for (uint8_t i = 0; i < MESH_NODE_DEVICE_ID_LEN; i++) {
        if (s_cfg.device_id[i] != 0) {
            return true;
        }
    }
    return false;
}

void mesh_set_node_device_id(const uint8_t *device_id)
{
    if (device_id != NULL) {
        memcpy(s_cfg.device_id, device_id, MESH_NODE_DEVICE_ID_LEN);
    } else {
        memset(s_cfg.device_id, 0, MESH_NODE_DEVICE_ID_LEN);
    }
    /* A node device id appearing can start the join; losing it stops the mesh. */
    mesh_update_state();
}

void mesh_get_node_device_id(uint8_t out[MESH_NODE_DEVICE_ID_LEN])
{
    memcpy(out, s_cfg.device_id, MESH_NODE_DEVICE_ID_LEN);
}

bool mesh_lookup_device_id(uint8_t addr, uint8_t out[MESH_NODE_DEVICE_ID_LEN])
{
    if (addr == MESH_ADDR_NONE) {
        return false;
    }
    /* A node always knows its own device id (its own address is its own row). */
    if (addr == mesh_get_address()) {
        if (!mesh_has_node_device_id()) {
            return false;
        }
        mesh_get_node_device_id(out);
        return true;
    }
    /* The active root holds the full map; a standby holds a best-effort shadow
     * of it (learned from overheard ADDR_ASSIGN / ADDR_CLAIM frames). */
    if (!mesh_at_root()) {
        return false;
    }
    return mesh_alloc_device_id(addr, out);
}

/* ======================================================================= */
/*  RX / TX plumbing                                                      */
/* ======================================================================= */

static bool mesh_tx_enqueue(const uint8_t *frame, uint8_t len, bool ack)
{
    mesh_header_t h;

    if (mesh_is_standby()) {
        return false;                   /* an observer enqueues nothing (never transmits) */
    }
    if (!mesh_is_enabled() || len == 0 || len > MESH_MAX_FRAME) {
        return false;
    }
    if (s_txq_count >= MESH_TX_QUEUE_SIZE) {
        return false;
    }
    s_txq[s_txq_tail].len = len;
    s_txq[s_txq_tail].ack = ack;
    s_txq[s_txq_tail].cancelled = false;
    memcpy(s_txq[s_txq_tail].buf, frame, len);
    s_txq_tail = (uint8_t)((s_txq_tail + 1) % MESH_TX_QUEUE_SIZE);
    s_txq_count++;

    /* A point-to-point frame (dst set: data, link-ack, claim, topology) skips
     * the housekeeping tick and is drained by a one-shot timer a few ms from
     * now.  Broadcasts / floods (dst = NONE) stay on the tick -- its per-node
     * phase is what spreads their forwarders, and control latency does not
     * matter. */
    mesh_wire_decode(frame, &h);
    if (h.dst != MESH_ADDR_NONE) {
        mesh_tx_schedule();
    }
    return true;
}

bool mesh_send_frame(const uint8_t *frame, uint8_t len)
{
    return mesh_tx_enqueue(frame, len, false);
}

uint8_t mesh_tx_queue_count(void)
{
    return s_txq_count;
}

mesh_state_t mesh_get_state(void)
{
    return s_state;
}

bool mesh_is_attached(void)
{
    /* The root is always "attached": it delivers its own host's messages
     * locally.  A node is attached once it holds an address and knows a parent
     * to route through -- without one there is no transmit path at all. */
    return mesh_is_root() ||
           (s_state == MESH_STATE_JOINED && s_route.parent_addr != MESH_ADDR_NONE);
}

uint8_t mesh_root_alloc_count(void)
{
    return mesh_alloc_count();
}

uint16_t mesh_root_alloc_version(void)
{
    return mesh_alloc_version();
}

/* ======================================================================= */
/*  M2: join / address assignment                                         */
/* ======================================================================= */

/* Build a frame (header + optional control payload) into out; return length. */
static uint8_t mesh_build_frame(uint8_t *out, uint8_t type,
                                uint8_t src, uint8_t dst, uint8_t hops, uint8_t seq,
                                const uint8_t *payload, uint8_t plen)
{
    mesh_header_t h;

    h.last_hop = mesh_get_address();
    h.type     = type;
    h.src     = src;
    h.dst     = dst;
    h.hops    = hops;
    h.seq     = seq;

    mesh_wire_encode(out, &h);
    if (plen > 0 && payload != NULL) {
        memcpy(out + MESH_HEADER_SIZE, payload, plen);
    }
    return (uint8_t)(MESH_HEADER_SIZE + plen);
}

/* Broadcast a control frame (dst = NONE) with an auto-incremented seq.
 * `hops` is the beacon hop-count, or the TTL for flooded control frames. */
static uint8_t mesh_node_device_id_hash8(const uint8_t device_id[MESH_NODE_DEVICE_ID_LEN]);
static void mesh_mark_seen(uint8_t type, uint8_t src, uint8_t dst, uint8_t seq,
                           const uint8_t *payload);

/* Flood a control frame with an explicit dst (ADDR_ASSIGN carries the assigned
 * address in the header dst; everything else uses MESH_ADDR_NONE). */
static bool mesh_send_flood(uint8_t type, uint8_t dst, uint8_t hops,
                            const uint8_t *payload, uint8_t plen)
{
    uint8_t frame[MESH_MAX_FRAME];
    uint8_t seq = s_bcast_seq;
    uint8_t len;

    s_bcast_seq = (uint8_t)((s_bcast_seq + 1) & 0x1F);
    len = mesh_build_frame(frame, type, mesh_get_address(), dst, hops, seq,
                           payload, plen);
    mesh_mark_seen(type, mesh_get_address(), dst, seq, payload);
    return mesh_send_frame(frame, len);
}

static bool mesh_send_broadcast(uint8_t type, uint8_t hops,
                                const uint8_t *payload, uint8_t plen)
{
    return mesh_send_flood(type, MESH_ADDR_NONE, hops, payload, plen);
}

/* Rewrite a flooded frame to travel one hop further out, into `frame`; false
 * when the TTL is spent and there is nothing left to relay. */
static bool mesh_relay_frame(const mesh_header_t *h, const uint8_t *payload, uint8_t plen,
                             uint8_t frame[MESH_MAX_FRAME], uint8_t *flen)
{
    if (h->hops <= 1) {
        return false;
    }
    *flen = mesh_build_frame(frame, h->type, h->src, h->dst,
                             (uint8_t)(h->hops - 1), h->seq, payload, plen);
    return true;
}

/* Re-broadcast a flooded control frame once, decrementing the TTL. */
static void mesh_relay_flood(const mesh_header_t *h, const uint8_t *payload, uint8_t plen)
{
    uint8_t frame[MESH_MAX_FRAME];
    uint8_t flen;

    if (!mesh_relay_frame(h, payload, plen, frame, &flen)) {
        return;                         /* TTL exhausted */
    }
    mesh_mark_seen(h->type, h->src, h->dst, h->seq, payload);
    mesh_send_frame(frame, flen);
}

/* Re-broadcast a flooded frame only if we are not a leaf.  A leaf has no
 * downstream node, so its re-broadcast reaches nobody that has not already seen
 * the frame; the routing tree guarantees every attached node still receives the
 * flood from its own parent (a parent is never a leaf -- it forwarded a rootward
 * unicast from the child that chose it).  Only used for floods whose recipients
 * are all attached (ADDR_TABLE, DATA_NODEWARD); joins/assigns, which must reach
 * unattached nodes, are relayed by every *attached* node (an unattached one has
 * no route to contribute -- see mesh_rx_join_req). */
static void mesh_relay_flood_gated(const mesh_header_t *h,
                                   const uint8_t *payload, uint8_t plen)
{
    if (mesh_is_relay()) {
        mesh_relay_flood(h, payload, plen);
    }
}

/* 8-bit hash of a node device id, used to dedup JOIN_REQ (whose src is 0). */
static uint8_t mesh_node_device_id_hash8(const uint8_t device_id[MESH_NODE_DEVICE_ID_LEN])
{
    uint32_t h = 2166136261u;           /* FNV-1a 32-bit offset basis */
    for (uint8_t i = 0; i < MESH_NODE_DEVICE_ID_LEN; i++) {
        h ^= device_id[i];
        h *= 16777619u;
    }
    return (uint8_t)(h & 0xFF);
}

/* Record a frame we are about to transmit as "seen", so copies relayed back
 * to us (floods echo) are ignored and cannot loop. */
/* Frames that travel exactly one hop are never deduped: a beacon by
 * definition, ROOT_QUERY / ROOT_ANNOUNCE because they go out at TTL 1 and
 * neither handler relays them, so no echo of them can ever come back for a
 * dedup entry to suppress.
 *
 * For the two root-conflict types the entry was worse than useless.  Both
 * rival roots transmit as src = MESH_ROOT_ADDR and both start s_bcast_seq at
 * 0, so the key each root recorded for its *own* query via mesh_mark_seen()
 * was byte-for-byte the key of the rival's query -- and dropped it, for the
 * full MESH_DEDUP_MS, which dwarfs the MESH_ROOT_QUERY_WINDOW_MS the
 * handshake has to complete in.  The two roots could not hear each other
 * during exactly the probe that exists to make them hear each other.
 *
 * Both handlers are idempotent (compare device ids, then stand down or assert
 * and answer), so re-processing a retry is free -- and on a lossy link it is
 * the point. */
static bool mesh_type_is_link_local(uint8_t type)
{
    return type == MESH_TYPE_BEACON ||
           type == MESH_TYPE_ROOT_QUERY ||
           type == MESH_TYPE_ROOT_ANNOUNCE;
}

static void mesh_mark_seen(uint8_t type, uint8_t src, uint8_t dst, uint8_t seq,
                           const uint8_t *payload)
{
    if (type == MESH_TYPE_JOIN_REQ) {
        if (payload != NULL) {
            (void)mesh_dedup_check(type, mesh_node_device_id_hash8(payload), dst, seq);
        }
    } else if (!mesh_type_is_link_local(type)) {
        (void)mesh_dedup_check(type, src, dst, seq);
    }
}

/* Flood ADDR_ASSIGN{ devid } so the requesting node learns its address.  The
 * assigned address rides in the header `dst`, so no address byte is needed. */
static void mesh_send_addr_assign(const uint8_t device_id[MESH_NODE_DEVICE_ID_LEN], uint8_t addr)
{
    s_tx_assign++;
    mesh_send_flood(MESH_TYPE_ADDR_ASSIGN, (uint8_t)(addr & MESH_ADDR_MASK),
                    MESH_DEFAULT_TTL, device_id, MESH_NODE_DEVICE_ID_LEN);
}

/* TEMP diagnostic: remember the latest unknown-device-id frame so the host can
 * read it back via MESHSTATE and identify which node (last_hop/src) sent a
 * corrupted device id.  Remove once the ghost source is found. */
static void mesh_note_unknown_devid(const mesh_header_t *h, uint8_t plen,
                                    const uint8_t *devid)
{
    s_unk_type     = h->type;
    s_unk_src      = h->src;
    s_unk_plen     = plen;
    s_unk_last_hop = h->last_hop;
    s_unk_rssi     = s_rx_rssi;
    s_unk_snr      = s_rx_snr;
    memcpy(s_unk_devid, devid, MESH_NODE_DEVICE_ID_LEN);
    s_unk_ms       = millis();
}

/* TEMP diagnostic accessor (remove with the above).  False when no
 * unknown-device-id frame has been seen. */
bool mesh_unknown_devid_report(uint8_t *type, uint8_t *src, uint8_t *plen,
                               uint8_t devid[MESH_NODE_DEVICE_ID_LEN],
                               uint8_t *last_hop, int16_t *rssi, int8_t *snr,
                               uint32_t *age_ms)
{
    if (s_unk_ms == 0) {
        return false;
    }
    *type     = s_unk_type;
    *src      = s_unk_src;
    *plen     = s_unk_plen;
    *last_hop = s_unk_last_hop;
    *rssi     = s_unk_rssi;
    *snr      = s_unk_snr;
    memcpy(devid, s_unk_devid, MESH_NODE_DEVICE_ID_LEN);
    *age_ms   = (uint32_t)(millis() - s_unk_ms);
    return true;
}

/* A joining node asks for an address (payload = devid, flooded).  The root
 * allocates and floods ADDR_ASSIGN; every node relays the request onward. */
static void mesh_rx_join_req(const mesh_header_t *h, const uint8_t *payload, uint8_t plen)
{
    if (plen < MESH_NODE_DEVICE_ID_LEN) {
        return;
    }
    if (mesh_is_root()) {
        /* After a restart the table is empty; give nodes a moment to re-claim
         * their flash addresses before handing addresses to fresh joiners. */
        if ((uint32_t)(millis() - s_boot_ms) >= MESH_RECOVER_MS) {
            uint8_t addr = mesh_alloc_lookup(payload);
            bool is_new   = (addr == MESH_ADDR_NONE);

            if (is_new) {
                mesh_note_unknown_devid(h, plen, payload);
                addr = mesh_alloc_assign(payload);
            }
            if (addr != MESH_ADDR_NONE) {
                if (is_new) {
                    /* A fresh address has no traffic yet; stamp it now or the
                     * eviction backstop frees it on the very next tick whenever
                     * this root's uptime already exceeds MESH_EVICT_MS.  Only a
                     * *new* binding starts its liveness clock: a repeated
                     * JOIN_REQ from an already-known device id must not re-stamp
                     * it, or a node that keeps joining but never attaches would
                     * hold its address forever instead of evicting. */
                    s_heard_ms[addr] = millis();
                }
                mesh_send_addr_assign(payload, addr);
            }
        }
        return;                         /* the root terminates the join flood */
    }
    if (mesh_get_address() != MESH_ADDR_NONE) {
        /* Only an attached node extends the flood.  An unattached one has no
         * route to contribute, and re-broadcasting the echo of its own request
         * makes it transmit over the very tick the root answers on -- which is
         * how a joiner ends up never hearing its ADDR_ASSIGN. */
        mesh_relay_flood(h, payload, plen);
    }
}

/* Node: adopt an address the root assigned to our node device id (flooded). */
static void mesh_rx_addr_assign(const mesh_header_t *h, const uint8_t *payload, uint8_t plen)
{
    bool attached = mesh_get_address() != MESH_ADDR_NONE;
    uint8_t addr;

    if (plen < MESH_NODE_DEVICE_ID_LEN) {
        return;
    }
    addr = (uint8_t)(h->dst & MESH_ADDR_MASK);
    if (mesh_is_standby()) {
        /* Shadow root: learn the root's address <-> device-id binding from the
         * assignment it overhears (payload = device id, header dst = address).
         * Record only -- never transmit, so the flood is not relayed. */
        if (addr >= MESH_FIRST_NONROOT_ADDR && addr <= MESH_ADDR_MAX) {
            mesh_alloc_claim(payload, addr);
        }
        return;
    }
    if (!mesh_is_root()) {
        if (memcmp(payload, s_cfg.device_id, MESH_NODE_DEVICE_ID_LEN) == 0) {
            if (addr >= MESH_FIRST_NONROOT_ADDR) {
                if (mesh_get_address() != addr) {
                    mesh_set_address(addr);
                    mesh_config_save_deferred();
                    s_adopt++;
                }
                mesh_update_state();
                mesh_beacon_fast();     /* announce the new attachment quickly */
            }
        } else if (addr >= MESH_FIRST_NONROOT_ADDR && addr == mesh_get_address()) {
            /* Our address was handed to a different node: relinquish it and
             * re-join so no duplicate address can persist (safety net). */
            mesh_set_address(MESH_ADDR_NONE);
            mesh_config_save_deferred();
            mesh_update_state();
            mesh_beacon_fast();
        }
    }
    if (attached) {
        /* Only a node that was already attached extends the flood: the adopter
         * needs nothing further, and an unattached eavesdropper has nothing to
         * route (same reasoning as the JOIN_REQ relay gate). */
        mesh_relay_flood(h, payload, plen);
    }
}

/* Node: reconcile our address with the root's occupied bitmap (flooded). */
static void mesh_rx_addr_table(const mesh_header_t *h, const uint8_t *payload, uint8_t plen)
{
    uint8_t addr = mesh_get_address();

    if (plen < 2) {
        return;
    }
    if (!mesh_is_root() && addr != MESH_ADDR_NONE) {
        if (payload[addr >> 3] & (uint8_t)(1u << (addr & 7))) {
            s_table_miss = 0;           /* root still knows us */
        } else if (++s_table_miss >= MESH_TABLE_MISS_LIMIT) {
            /* Our address vanished from the root's table.  A single lost
             * flood is normal, so only relinquish after several misses
             * (M5 will refine this with an explicit grace policy). */
            s_table_miss = 0;
            mesh_set_address(MESH_ADDR_NONE);
            mesh_config_save_deferred();
            mesh_update_state();
            mesh_beacon_fast();
        }
    }
    mesh_relay_flood_gated(h, payload, plen);
}

/* Host-requested mesh-wide beacon/claim/topology-report (see
 * mesh_request_all()). Same audience and relay discipline as ADDR_TABLE:
 * every attached node acts on it, a relay re-floods it, a leaf does not
 * (nothing downstream to reach). */
static void mesh_rx_trigger(const mesh_header_t *h, const uint8_t *payload, uint8_t plen)
{
    if (plen < 1) {
        return;
    }
    mesh_apply_trigger_mask(payload[0]);
    mesh_relay_flood_gated(h, payload, plen);
}

/* ======================================================================= */
/*  M3: neighbour table, parent selection and convergecast rootward routing */
/* ======================================================================= */

/* Map a smoothed SNR (0.1 dB units) to a small integer link cost.  Prefers
 * an extra reliable hop over a weak direct link (see the design notes). */
static uint8_t mesh_link_cost(int16_t snr_x10)
{
    return mesh_route_link_cost(snr_x10, s_sf);
}

/* Blend one SNR/RSSI sample (dB / dBm) into a neighbour's link averages.  Fed
 * by the peer's beacons and by any other frame it sends: a beacon-only average
 * samples too slowly to follow a link that changed while traffic flows (a
 * leaf beacons every ~270 s at the backoff ceiling).  Only the beacon path
 * updates `last_ms` / `ivl_ms` -- that is the peer's beacon pace, which the
 * staleness rule and this reseed test are defined against. */
static void mesh_note_link_quality(mesh_route_neighbor_t *n, int8_t snr,
                                   int16_t rssi, uint32_t now)
{
    int16_t sample = (int16_t)snr * 10;

    if (n->last_ms == 0) {
        n->snr_x10 = sample;                    /* first sample */
        n->rssi    = rssi;
    } else if (n->ivl_ms != 0 &&
               (uint32_t)(now - n->last_ms) > 4u * n->ivl_ms) {
        /* Far later than this peer's own pace (it moved or was off the air):
         * a different link than the history describes.  Reseed, so a good
         * link re-judges in one frame instead of four. */
        n->snr_x10 = sample;
        n->rssi    = rssi;
    } else {
        n->snr_x10 = (int16_t)((n->snr_x10 * 3 + sample) / 4);  /* EWMA */
        n->rssi    = (int16_t)((n->rssi * 3 + rssi) / 4);
    }
    n->link_cost = mesh_link_cost(n->snr_x10);
}

static mesh_route_neighbor_t *mesh_neighbor_find(uint8_t addr)
{
    /* MESH_ADDR_NONE is how a slot says "empty", so searching for it would
     * match the first free slot and hand the caller a phantom neighbour to
     * write link quality into -- which the next real neighbour then inherits
     * as its own history (mesh_note_link_quality sees a non-zero last_ms and
     * skips its first-sample branch).  Address 0 is never a sender. */
    if (addr == MESH_ADDR_NONE) {
        return NULL;
    }
    for (uint8_t i = 0; i < MESH_NEIGHBOR_MAX; i++) {
        if (s_neigh[i].addr == addr) {
            return &s_neigh[i];
        }
    }
    return NULL;
}

/* Find a slot for `addr`, evicting the oldest neighbour when full. */
static mesh_route_neighbor_t *mesh_neighbor_obtain(uint8_t addr)
{
    mesh_route_neighbor_t *n;
    mesh_route_neighbor_t *oldest = &s_neigh[0];
    uint8_t i;

    /* No slot is ever claimed for MESH_ADDR_NONE: that is the empty marker, so
     * such an entry stays invisible to every consumer (routing, the neighbour
     * count, the staleness sweep) while still holding live timestamps -- it
     * would be handed straight back out as "free" and corrupt whichever real
     * neighbour landed on it next. */
    if (addr == MESH_ADDR_NONE) {
        return NULL;
    }
    n = mesh_neighbor_find(addr);
    if (n != NULL) {
        return n;
    }
    for (i = 0; i < MESH_NEIGHBOR_MAX; i++) {
        if (s_neigh[i].addr == MESH_ADDR_NONE) {
            return &s_neigh[i];
        }
    }
    for (i = 1; i < MESH_NEIGHBOR_MAX; i++) {
        if ((int32_t)(s_neigh[i].last_ms - oldest->last_ms) < 0) {
            oldest = &s_neigh[i];
        }
    }
    memset(oldest, 0, sizeof(*oldest));
    return oldest;
}

uint8_t mesh_get_neighbor_count(void)
{
    uint8_t n = 0;
    for (uint8_t i = 0; i < MESH_NEIGHBOR_MAX; i++) {
        if (s_neigh[i].addr != MESH_ADDR_NONE) {
            n++;
        }
    }
    return n;
}

/* --- M6: topology map accessors ----------------------------------------- *
 * Every node keeps a partial map: its own row (fed live from the neighbour
 * table) plus a row for each node whose report has passed through it, i.e. its
 * descendants -- the part of the tree it is on the path for.  The root node
 * is on the path for every report (and also absorbs the flooded fallback and
 * the tree edge carried by claims), so it sees the whole graph. */

/* A row exists for our own address (live) and for any node whose report has
 * not aged out.  On the root, an address it has allocated but that never
 * reported in also gets a row -- parentless, no links: it shows a node that
 * holds an address but has not attached the tree yet, which is otherwise
 * invisible (alloc is a count, not a name). */
static bool mesh_topo_row_valid(uint8_t addr, uint32_t now)
{
    if (addr == mesh_get_address()) {
        return true;                    /* our own row is always present */
    }
    if (mesh_alloc_occupies(addr)) {
        return true;
    }
    return s_topo_age_ms[addr] != 0 &&
           (uint32_t)(now - s_topo_age_ms[addr]) <= MESH_TOPO_HOLD_MS;
}

uint8_t mesh_topo_row_count(void)
{
    uint32_t now = millis();
    uint8_t  n = 0;

    for (uint8_t a = MESH_ROOT_ADDR; a <= MESH_ADDR_MAX; a++) {
        if (mesh_topo_row_valid(a, now)) {
            n++;
        }
    }
    return n;
}

bool mesh_topo_row(uint8_t index, mesh_topo_row_t *out)
{
    uint32_t now;
    uint8_t  seen = 0;

    if (out == NULL) {
        return false;
    }
    now = millis();
    for (uint8_t a = MESH_ROOT_ADDR; a <= MESH_ADDR_MAX; a++) {
        if (!mesh_topo_row_valid(a, now)) {
            continue;
        }
        if (seen++ < index) {
            continue;
        }
        memset(out, 0, sizeof(*out));
        out->addr = a;
        if (a == mesh_get_address()) {
            /* Our own row: live parent and links from the neighbour table,
             * so it is always current. */
            out->age_ms = 0;
            out->parent = (a == MESH_ROOT_ADDR) ? MESH_ADDR_NONE
                                                  : mesh_get_parent();
            for (uint8_t i = 0; i < MESH_NEIGHBOR_MAX; i++) {
                if (s_neigh[i].addr == MESH_ADDR_NONE || s_neigh[i].addr == a) {
                    continue;
                }
                out->neighbor[out->count]  = s_neigh[i].addr;
                out->cost[out->count]      = mesh_route_effective_cost(&s_neigh[i]);
                out->raw_cost[out->count]  = s_neigh[i].link_cost;
                out->count++;
            }
        } else {
            /* Merely-allocated, never-reported address: no age to report. */
            out->age_ms = (s_topo_age_ms[a] != 0) ? (now - s_topo_age_ms[a])
                                                   : UINT32_MAX;
            out->parent = s_topo_parent[a];
            /* From MESH_ROOT_ADDR, matching mesh_apply_topology() and the
             * own-row branch above -- both of which count the root as a
             * neighbour.  Worst case is 8 reported links plus the parent, so
             * the MESH_TOPO_MAX_NEIGH + 1 row arrays still fit. */
            for (uint8_t b = MESH_ROOT_ADDR;
                 b <= MESH_ADDR_MAX && out->count <= MESH_TOPO_MAX_NEIGH; b++) {
                if (!(s_topo_link[a] & (uint16_t)(1u << b))) {
                    continue;
                }
                /* A link bit with no cost behind it is not reportable: 0xFF is
                 * the "no cost recorded" sentinel, not a cost, and emitting it
                 * puts a value outside what mesh_route_link_cost() can return
                 * into the host's map.  The parent re-add in mesh_apply_topology()
                 * is the one path that can set a bit without a cost, so drop
                 * the link rather than report a number that cannot be a cost.
                 *
                 * This also makes the firmware's output provable: every cost it
                 * emits is now one that mesh_route_link_cost() can return, so
                 * an out-of-range cost seen downstream is the host's, not
                 * ours. */
                if (s_topo_cost[a][b] == MESH_TOPO_NO_LINK) {
                    continue;
                }
                out->neighbor[out->count] = b;
                out->cost[out->count]     = s_topo_cost[a][b];
                out->raw_cost[out->count] = s_topo_raw_cost[a][b];
                out->count++;
            }
        }
        return true;
    }
    return false;
}

/* Recompute the best parent from the neighbour table (with hysteresis). */
static void mesh_select_parent(void)
{
    mesh_route_t out;

    /* The root node is the root of the tree: it is at cost 0 by definition and
     * has no parent, whatever the beacons around it advertise.  Without this it
     * adopts a neighbour as its parent and reports that node's cost and hop
     * count for itself. */
    if (mesh_is_root()) {
        return;
    }
    mesh_route_select(s_neigh, MESH_NEIGHBOR_MAX, &s_route, mesh_get_address(),
                      MESH_PARENT_HYSTERESIS, &out);
    s_route = out;
}

static void mesh_check_parent_staleness(uint32_t now)
{
    uint8_t i;
    bool    parent_evicted = false;

    /* Drop neighbours that have gone quiet.  The bound follows the pace each
     * neighbour actually beacons at, never our own: our own interval restarts
     * at MESH_BEACON_FAST_MS every time we re-attach, while a root we attached
     * to may have backed off to MESH_BEACON_MAX_MS -- judging it by our fresh
     * pace drops a perfectly healthy parent within seconds.
     *
     * The bound is sized to tolerate two missed beacons -- but predicted
     * forward from the neighbour's last observed gap, not multiplied off it:
     * while a neighbour is still backing off (each gap double the last), a
     * bound built from the *last* gap already under-counts a single loss, so
     * it could trip before the very next beacon was even due. Projecting the
     * next two gaps (capped at the backoff ceiling, same as the sender's own
     * cap) tracks what two actual misses look like at any point in that
     * ramp, not just once it is fully backed off.  That ceiling is the LEAF
     * one, not the relay one: we cannot tell a leaf neighbour from a relay
     * neighbour in advance, and a leaf's own interval legitimately runs up
     * to MESH_BEACON_LEAF_MAX_MS -- capping at the relay ceiling instead
     * would make a leaf's perfectly on-time beacon indistinguishable from a
     * real loss. */
    for (i = 0; i < MESH_NEIGHBOR_MAX; i++) {
        mesh_route_neighbor_t *n = &s_neigh[i];
        uint32_t next1, next2, stale;

        if (n->addr == MESH_ADDR_NONE) {
            continue;
        }
        next1 = (n->ivl_ms != 0) ? n->ivl_ms * 2 : MESH_BEACON_LEAF_MAX_MS;
        if (next1 > MESH_BEACON_LEAF_MAX_MS) {
            next1 = MESH_BEACON_LEAF_MAX_MS;
        }
        next2 = next1 * 2;
        if (next2 > MESH_BEACON_LEAF_MAX_MS) {
            next2 = MESH_BEACON_LEAF_MAX_MS;
        }
        /* Each gap is itself jittered up to MESH_BEACON_JITTER_PCT by the
         * sender (mesh_emit_beacon's scheduling), so a beacon that is not
         * lost at all can still legitimately land that much later than the
         * bare prediction above.  Padding by exactly that percentage still
         * sizes the budget to the precise worst case of just the one known
         * source -- our own 200ms housekeeping tick, radio/SPI scheduling,
         * etc. all eat into it too, unquantified.  50% leaves real headroom
         * above the 25% jitter instead of sitting flush against it; revisit
         * if field logs show it still trips on a live link. */
        stale = (next1 + next2) * 150u / 100u;
        if ((uint32_t)(now - n->last_ms) > stale) {
            if (n->addr == s_route.parent_addr) {
                parent_evicted = true;
            }
            memset(n, 0, sizeof(*n));
            s_topo_due = true;          /* membership change, as on gaining one */
            continue;
        }
        /* Silence itself is bad news, not neutral: a link_cost last updated
         * from an actually-received frame stays frozen at whatever it was,
         * however long ago that was -- there is no "sample" to average in
         * while nothing arrives, so a degrading-to-out-of-range neighbour
         * keeps reporting its last-known-good cost right up until the
         * eviction cliff above deletes it outright. Once it has missed its
         * very next expected beacon, treat it as suspect: clamp to the worst
         * band so routing and topology reports both reflect "unconfirmed",
         * instead of silently trusting a stale good reading for the whole
         * remaining ~1.5x gap to outright eviction.
         *
         * `next1` itself is only the bare prediction -- pad it by the same
         * jitter percentage as `stale` above, or a single on-time beacon
         * that simply lands on the late side of its jitter window (nothing
         * actually lost) trips this every time, producing a cost-9 blip
         * that self-corrects on the very next beacon. */
        if ((uint32_t)(now - n->last_ms) >
            next1 * (100u + MESH_BEACON_JITTER_PCT) / 100u) {
            n->link_cost = MESH_LINK_COST_WORST;
        }
    }

    if (!parent_evicted) {
        return;
    }

    /* Our parent just missed its second beacon in a row.  Try a same-tick
     * hand-off to another known neighbour before giving up the route --
     * mesh_select_parent() already excludes it (its slot is gone from
     * s_neigh[] above) and picks the next best candidate, or clears the
     * route itself if none is eligible. */
    mesh_select_parent();
    if (s_route.parent_addr != MESH_ADDR_NONE) {
        /* Smooth hand-off: we were never without a route, so announce the
         * new edge the same way a beacon-driven switch would, without the
         * re-attach bookkeeping below. */
        if (!mesh_is_root() && mesh_get_address() != MESH_ADDR_NONE) {
            s_claim_due = true;
            s_topo_due  = true;
        }
        mesh_beacon_fast();
    } else {
        /* No replacement known: this is a real detach. */
        s_had_parent          = false;  /* claim again when we re-attach */
        s_reclaim_next_ms     = 0;      /* and claim right away */
        s_reclaim_interval_ms = MESH_JOIN_INTERVAL_MAX_MS; /* fresh backoff ramp */
    }
}

/* Emit this node's beacon: only routable nodes (root, or a node with a
 * parent) advertise, so advertised costs are always meaningful.  The 1-byte
 * payload packs the root epoch (3 bits) over the path cost's low 5 bits;
 * cost's 6th bit rides in the header's `dst`, which a broadcast beacon never
 * otherwise uses (nothing reads `h->dst` for a MESH_TYPE_BEACON frame) --
 * free extra headroom with no payload growth, no extra airtime. */
static void mesh_emit_beacon(void)
{
    uint8_t payload[MESH_BEACON_LEN];

    if (mesh_is_root()) {
        payload[0] = (uint8_t)((s_boot_epoch & 0x07) << 5);     /* cost 0 */
        mesh_send_flood(MESH_TYPE_BEACON, 0, 0, payload, MESH_BEACON_LEN);
        return;
    }
    /* Having a parent is not enough: we must also have an address to beacon
     * under.  A node still in MESH_STATE_JOINING can hold a parent --
     * mesh_route_select() only rejects a candidate equal to our own address,
     * which is 0 while we are unassigned -- and would then advertise itself as
     * a parent candidate with src = 0, i.e. MESH_ADDR_NONE.  Nothing can route
     * through that, and on every listener it lands in a slot that reads as
     * empty (see mesh_neighbor_obtain). */
    if (s_route.parent_addr != MESH_ADDR_NONE &&
        mesh_get_address() != MESH_ADDR_NONE) {
        uint8_t cost_hi = (uint8_t)((s_route.self_cost >> 5) & 0x01);

        payload[0] = (uint8_t)(((s_root_epoch & 0x07) << 5) |
                               (s_route.self_cost & 0x1F));
        mesh_send_flood(MESH_TYPE_BEACON, cost_hi, s_route.self_hops, payload,
                        MESH_BEACON_LEN);
    }
}

/* Track the root's boot epoch.  A change (or the first one seen while we
 * already hold an address) means the root restarted, so schedule a claim. */
static void mesh_note_epoch(uint16_t epoch)
{
    bool announce = false;

    if (mesh_is_root()) {
        return;
    }
    if (!s_epoch_valid) {
        s_epoch_valid  = true;
        s_root_epoch = epoch;
        announce = (mesh_get_address() != MESH_ADDR_NONE);
    } else if (epoch != s_root_epoch) {
        s_root_epoch = epoch;
        announce = true;
    }
    if (announce && mesh_get_address() != MESH_ADDR_NONE) {
        s_claim_due = true;             /* re-announce on the next timer tick */
        mesh_beacon_fast();
    }
}

static void mesh_rx_beacon(const mesh_header_t *h, const uint8_t *payload, uint8_t plen)
{
    mesh_route_neighbor_t *n;
    uint32_t now = millis();
    uint8_t  old_parent = s_route.parent_addr;
    uint8_t  epoch;

    if (h->src == mesh_get_address() || plen < MESH_BEACON_LEN) {
        return;
    }
    epoch = (uint8_t)((payload[0] >> 5) & 0x07);    /* 3-bit root epoch */
    n = mesh_neighbor_obtain(h->src);
    if (n == NULL) {
        return;
    }
    if (n->addr == MESH_ADDR_NONE) {
        n->addr = h->src;
        n->reverse_cost = MESH_ROUTE_REVERSE_UNKNOWN;
        /* A link appearing is the most interesting thing the topology map can
         * report, and it was previously invisible to the root until the
         * MESH_TOPO_INTERVAL_MS backstop -- up to 5 minutes, which makes the
         * map misleading rather than merely late.  Membership change only: a
         * same-neighbour cost drift must not schedule anything, since every
         * periodic report nudges cost with SNR (same reasoning as the
         * cost-drift exclusion in mesh_apply_topology). */
        s_topo_due = true;
    }
    mesh_note_link_quality(n, s_rx_snr, s_rx_rssi, now);
    /* Low 5 bits from the payload, 6th bit smuggled in the otherwise-unused
     * header `dst` -- see mesh_emit_beacon(). */
    n->cost      = (uint8_t)((payload[0] & 0x1F) | ((h->dst & 0x01) << 5));
    n->hops      = h->hops;
    if (n->last_ms != 0) {
        uint32_t delta = now - n->last_ms;

        if (delta > MESH_BEACON_LEAF_MAX_MS) {
            delta = MESH_BEACON_LEAF_MAX_MS;
        }
        /* Jump straight to a slower spacing, decay slowly: a burst right after
         * a topology change must not shrink the silence we allow this peer. */
        n->ivl_ms = (delta > n->ivl_ms) ? delta : (n->ivl_ms * 15 + delta) / 16;
    }
    n->last_ms   = now;

    /* A beacon from a child we already know proves it is still alive and still
     * routing through us, so refresh its liveness/relay timestamps.  Set
     * s_relay_last_ms directly (not via mesh_note_relay) so a periodic child
     * beacon never resets our own beacon back-off.  A node below us is exactly
     * one hop deeper, so any other depth proves it re-parented: drop the stale
     * child edge and map row, or we keep relaying a duplicate hop for every
     * nodeward frame addressed to it.  (Its claim/aggregate re-adds it if we are
     * wrong.) */
    if (h->src >= MESH_FIRST_NONROOT_ADDR && s_child_heard_ms[h->src] != 0) {
        if (h->hops == (uint8_t)(mesh_get_hops() + 1)) {
            s_child_heard_ms[h->src] = now;
            s_relay_last_ms          = now;
            /* It is confirmed as OUR direct child right now, so that is who
             * covers it -- overwrite any stale s_cover[] left over from a
             * time it routed through a sibling.  A leaf never publishes its
             * own ADDR_ALIVE to correct that itself (mesh.cpp:1992-2004's
             * mesh_child_bitmap would never be asked about a leaf), so
             * without this a long-settled direct child can still be swept
             * away if that old sibling eventually goes silent. */
            if (mesh_at_root()) {
                mesh_cover_claim(h->src, h->src);
            }
            /* Same reasoning for the topology map's own tree edge: its
             * parent is confirmed as US right now, so re-assert that too --
             * otherwise only a fresh claim/topology report (event-driven
             * once, then a 5-minute backstop, with no retry of either) can
             * ever repair a row the else-branch below just wiped, even
             * though the live beacon link was never actually the problem. */
            if (s_topo_parent[h->src] != mesh_get_address()) {
                mesh_topo_notify_host();
            }
            s_topo_parent[h->src] = mesh_get_address();
            s_topo_age_ms[h->src] = now;
        } else {
            s_child_heard_ms[h->src] = 0;
            s_child_bm[h->src]       = 0;
            s_child_bm_ms[h->src]    = 0;
            if (s_topo_parent[h->src] != MESH_ADDR_NONE) {
                mesh_topo_notify_host();
            }
            s_topo_parent[h->src]    = MESH_ADDR_NONE;
            s_topo_age_ms[h->src]    = 0;
            /* Mirror of the mesh_cover_claim self-assertion above: we are no
             * longer covering it ourselves, so release that claim too --
             * otherwise it is a stale self-reference the eviction sweep can
             * never reach (it only revisits a *tracked* child's covered
             * set, and s_child_heard_ms[h->src] was just zeroed above, so
             * h->src drops out of that sweep's own candidate list). */
            if (mesh_at_root()) {
                s_cover[h->src]        = MESH_ADDR_NONE;
                s_direct_owner[h->src] = MESH_ADDR_NONE;
            }
            /* We just stopped covering it, but whoever sits above us still
             * holds our last (stale, still-including-it) aggregate -- the
             * mirror of mesh_note_relay's prompt publish on *gaining* a
             * child. Without this, a nodeward frame to the departed address can
             * get steered down our now-wrong branch for up to a full
             * MESH_ALIVE_INTERVAL_MS before our next aggregate corrects it. */
            s_alive_next_ms = 0;
        }
    }

    mesh_check_parent_staleness(now);
    mesh_select_parent();

    /* A parent change (or a fresh attachment) resets the beacon to fast. */
    if (s_route.parent_addr != old_parent) {
        mesh_beacon_fast();
    }

    /* Any (re)attachment -- a fresh one or a switch to a better parent --
     * re-announces our address so the root re-binds us and learns our new
     * parent, and queues a topology report so the map follows the move. */
    if (!mesh_is_root() && s_route.parent_addr != MESH_ADDR_NONE &&
        mesh_get_address() != MESH_ADDR_NONE) {
        if (!s_had_parent || s_route.parent_addr != old_parent) {
            s_claim_due = true;
            s_topo_due  = true;
        }
        s_had_parent = true;
    }
    mesh_note_epoch(epoch);
}

/* --- M4: implicit link ACK + bounded retries ---------------------------- */

/* Remember a unicast frame so the timer can retransmit it if the next hop
 * does not visibly forward it (implicit ACK) within the timeout.  `next_hop`
 * is the neighbour this copy is actually addressed to over the air (our
 * parent for a rootward frame, the covering child for a nodeward one) -- kept
 * so a retry can sample that specific neighbour's link quality for LBT,
 * rather than whichever frame happened to be overheard last. */
static void mesh_set_pending(uint8_t slot, const uint8_t *frame, uint8_t len,
                             uint8_t src, uint8_t seq, uint8_t next_hop)
{
    mesh_pending_t *p = &s_pending[slot];

    memcpy(p->frame, frame, len);
    p->len      = len;
    p->src      = src;
    p->seq      = seq;
    p->next_hop = next_hop;
    p->retries  = 0;
    p->active   = true;
    p->next_ms  = millis() + mesh_link_ack_timeout_for(len);
}

static void mesh_pending_tick(uint32_t now)
{
    for (uint8_t slot = 0; slot < MESH_PEND_N; slot++) {
        mesh_pending_t *p = &s_pending[slot];
        const mesh_route_neighbor_t *n;
        bool have_quality;

        if (!p->active || (int32_t)(now - p->next_ms) < 0) {
            continue;
        }
        /* An ACK timeout is evidence against *this* neighbour's link, not
         * against whichever frame the radio last happened to overhear -- see
         * lbt_adapt_threshold()'s link_good parameter. */
        n = mesh_neighbor_find(p->next_hop);
        have_quality = (n != NULL);
        if (p->retries >= MESH_LINK_RETRIES) {
            p->active = false;          /* give up; the app-layer ACK covers it */
            lbt_note_retx(have_quality, have_quality ? n->rssi : 0,
                          have_quality ? (int8_t)(n->snr_x10 / 10) : 0);
            continue;
        }
        mesh_send_frame(p->frame, p->len);
        p->retries++;
        lbt_note_retx(have_quality, have_quality ? n->rssi : 0,
                      have_quality ? (int8_t)(n->snr_x10 / 10) : 0);
        p->next_ms = now + mesh_link_ack_timeout_for(p->len);
    }
}

bool mesh_send_rootward(const uint8_t *payload, uint8_t len)
{
    uint8_t frame[MESH_MAX_FRAME];
    uint8_t flen;
    uint8_t seq;

    if (len > MESH_MAX_FRAME - MESH_HEADER_SIZE) {
        return false;
    }
    if (mesh_is_root()) {
        /* The root's own message is delivered straight to its host. */
        mesh_deliver_to_host(payload, len, MESH_ROOT_ADDR, 0);
        return true;
    }
    if (!mesh_is_attached()) {
        return false;                   /* no route yet */
    }
    seq = s_data_seq;
    s_data_seq = (uint8_t)((s_data_seq + 1) & 0x1F);
    flen = mesh_build_frame(frame, MESH_TYPE_DATA_ROOTWARD,
                            mesh_get_address(), s_route.parent_addr,
                            MESH_DEFAULT_TTL, seq, payload, len);

    /* Host message: one immediate attempt.  If the channel is busy we return
     * false so the host backs off and resends -- the module does not queue or
     * retry it. */
    if (!mesh_tx_radio_send(frame, flen, false)) {
        return false;
    }
    s_tx_host++;
    /* Arm the pending entry so a lost hop is still retried by the mesh MAC
     * (implicit link ACK), independent of the host.  A direct child of the
     * root is the exception: its parent is the root, which does not forward,
     * so there is no forward to overhear and the root sends it no LINK_ACK.
     * Its single hop is instead confirmed by the application-layer ACK, so it
     * arms nothing here and the mesh MAC does not retransmit. */
    if (s_route.parent_addr != MESH_ROOT_ADDR) {
        mesh_set_pending(MESH_PEND_UP, frame, flen, mesh_get_address(), seq,
                         s_route.parent_addr);
    }
    return true;
}

static void mesh_deliver_to_host(const uint8_t *payload, uint8_t len, uint8_t src,
                                uint8_t status)
{
    LoraMeessage_t msg;

    if (len > sizeof(LoraMeessage_t::Buffer) || MessageQueue_isFull(&incomingMessageQueue)) {
        return;
    }
    msg.BufferSize = len;
    memcpy(msg.Buffer, payload, len);
    msg.Rssi       = s_rx_rssi;
    msg.Snr        = s_rx_snr;
    msg.Status     = status;
    msg.SourceAddr = src;
    MessageQueue_enQueue(&incomingMessageQueue, &msg);
}

/* Explicit link ACK: the target of a DATA_NODEWARD has no next hop to forward
 * to, so it acks the frame it just delivered by (origin,seq); relays clear
 * their pending on the same key. The acked origin rides in the header `dst`,
 * so the payload is just the seq. */
static void mesh_send_link_ack(uint8_t acked_src, uint8_t acked_seq)
{
    uint8_t frame[MESH_MAX_FRAME];
    uint8_t payload[1];
    uint8_t flen;

    payload[0] = acked_seq;
    flen = mesh_build_frame(frame, MESH_TYPE_LINK_ACK, mesh_get_address(),
                            acked_src, 0, 0, payload, 1);
    /* Immediate, and no LBT gate: this answers the frame just received, so the
     * channel's residual RSSI is that frame -- a busy read would suppress the
     * ACK for the very hop it confirms.  A refused send is dropped: the hop is
     * still covered by the app-layer ACK and the sender's own retries. */
    (void)mesh_tx_radio_send(frame, flen, true);
}

static void mesh_rx_data_rootward(const mesh_header_t *h, const uint8_t *payload, uint8_t plen)
{
    uint8_t frame[MESH_MAX_FRAME];
    uint8_t flen;

    if (mesh_is_standby()) {
        /* Passive observer (M7): mirror the rootward frame to our own host
         * exactly as the root delivers the rootward frames it receives, then
         * probe for the root's application ACK.  Only one probe is in flight
         * at a time, so a node's two quick rootward frames are not counted as
         * two independent trials. */
        mesh_deliver_to_host(payload, plen, h->src, 0);
        if (!s_probe_active && s_root_seen &&
            s_rx_snr >= MESH_STANDBY_MIN_SNR) {
            s_probe_active   = true;
            s_probe_src      = h->src;
            s_probe_deadline = millis() + MESH_STANDBY_PROBE_MS;
        }
        return;                         /* never forward / ack: an observer is silent */
    }
    if (mesh_is_root()) {
        /* A rootward frame we were not the dst of is one we overheard on its way to
         * somebody else's parent -- the shared medium, not a hop of ours.  We
         * still deliver and ack it (it reached the root, a hop early, which is
         * worth having), but it must not feed the tree:
         *
         * last_hop is "whichever of our own direct children handed us this
         * frame" only when the frame was addressed to us.  On an overheard
         * copy it is the origin itself, so cover-claiming would record a node
         * that routes through a relay as our own direct child -- and stamp the
         * MESH_DIRECT_CLAIM_HOLD_MS protection, which then makes the real
         * relay's ADDR_ALIVE aggregate lose to it for 15 s and misroutes every
         * nodeward frame to that node. */
        bool addressed = (h->dst == mesh_get_address());

        if (addressed) {
            mesh_cover_claim(h->src, h->last_hop);
        }
        /* Module-sent application ACK, mirroring the plain-P2P auto-ACK: the
         * same 0x85 + hash x3 frame, so the host skips its own AckData when
         * bit 0x80 is set on the delivered message.  This goes out
         * immediately -- mesh_send_nodeward() calls mesh_tx_radio_send()
         * directly rather than queueing -- which is what the relay uses as its
         * cue to drop its own now-redundant forward (mesh_rx_data_nodeward). */
        uint8_t ackHash[2];
        uint8_t status = 0;
        if (service_lora_p2p_get_sendack() &&
            wiroc_ack_requested(payload, plen, 0, ackHash)) {
            uint8_t ack[WIROC_ACK_LEN];
            wiroc_build_ack(ack, ackHash);
            if (mesh_send_nodeward(h->src, ack, sizeof(ack), true)) {
                status = 0x80;
                s_ack_diag_reason = 0;
            } else if (h->src < MESH_FIRST_NONROOT_ADDR) {
                s_ack_diag_reason = 2;
            } else {
                s_ack_diag_reason = s_tx_refuse_reason;  /* 3 = LBT, 4 = psend */
            }
        } else {
            s_ack_diag_reason = 1;
        }
        s_ack_diag_src  = h->src;
        s_ack_diag_have = true;
        mesh_deliver_to_host(payload, plen, h->src, status);
        if (!addressed) {
            /* Record the key the relay's own forward will carry, so that copy
             * is dropped as a duplicate before it reaches this handler again.
             * Without it the two copies differ in dst -- which is part of the
             * dedup key -- and the punch is delivered to the host twice, acked
             * twice, and given a LINK_ACK it never needed.  The relay normally
             * cancels that forward, so this only has to cover the case where
             * our ACK did not reach it. */
            (void)mesh_dedup_check(MESH_TYPE_DATA_ROOTWARD, h->src,
                                   mesh_get_address(), h->seq);
            return;                     /* the acked origin's own hop, not ours */
        }
        /* No LINK_ACK here: a relay that handed us this frame clears its
         * pending by overhearing the application-layer ACK (the 0x85 nodeward
         * frame we send below, hash-matched in mesh_ack_matches_pending_up).  A data
         * frame that asks for no application ACK therefore gets no last-hop
         * confirmation and relies on the relay's own retries -- accepted, since
         * WiRoc data frames are app-acked (by the module or the host). */
        return;
    }
    if (h->dst != mesh_get_address()) {
        return;                         /* not addressed to us */
    }
    /* last_hop is always our true one-hop neighbour here (whoever actually
     * transmitted this copy to us), unlike h->src which stays the frame's
     * logical origin through every relay. */
    mesh_note_relay(h->last_hop, true);
    if (h->last_hop != h->src &&
        h->src >= MESH_FIRST_NONROOT_ADDR && h->src <= MESH_ADDR_MAX &&
        h->last_hop >= MESH_FIRST_NONROOT_ADDR && h->last_hop <= MESH_ADDR_MAX) {
        /* This frame also proves h->src is currently reachable via
         * last_hop -- learn that immediately from ordinary data traffic,
         * instead of waiting for last_hop's own next ADDR_ALIVE aggregate.
         * last_hop is range-checked for the same reason mesh_note_relay()
         * above checks its own: only a non-root node address indexes these
         * per-child tables meaningfully. */
        s_child_bm[h->last_hop]   |= (uint16_t)(1u << h->src);
        s_child_bm_ms[h->last_hop] = millis();
        mesh_child_bm_claim(h->last_hop, (uint16_t)(1u << h->src), true);
    }
    if (h->hops <= 1 || s_route.parent_addr == MESH_ADDR_NONE) {
        return;                         /* TTL exhausted / no route */
    }
    flen = mesh_build_frame(frame, MESH_TYPE_DATA_ROOTWARD, h->src,
                            s_route.parent_addr, (uint8_t)(h->hops - 1), h->seq,
                            payload, plen);
    if (mesh_send_frame(frame, flen)) {
        /* Wait for our parent to forward it (implicit ACK); retry otherwise. */
        mesh_set_pending(MESH_PEND_UP, frame, flen, h->src, h->seq,
                         s_route.parent_addr);
    }
}

/* --- Nodeward routing (M4) ----------------------------------------------- *
 * The tree the liveness plane already maintains is also a routing table: each
 * node holds, per child, the bitmap of the addresses alive in that child's
 * subtree (s_child_bm, refreshed by ADDR_ALIVE).  A nodeward frame can
 * therefore be steered one hop down the branch that contains its target instead of being
 * flooded: only the node whose child's bitmap covers the target re-broadcasts,
 * so a delivery costs depth(target) transmissions, not one per relay node.
 * The liveness invariants make the lookup exact -- a relay always publishes an
 * aggregate (so its parent's bitmap of it stays fresh), while a leaf's subtree
 * is just itself -- so the bits partition the tree with no ambiguity. */

/* The bitmap of a current child's subtree (0 when `a` is not our child).  The
 * child's own bitmap is trusted only while it is fresh; once stale the child is
 * reported as just itself, because it may have become a leaf (subtree gone). */
static uint16_t mesh_child_bitmap(uint8_t a, uint32_t now)
{
    if (a < MESH_FIRST_NONROOT_ADDR || a > MESH_ADDR_MAX ||
        a == mesh_get_address() || s_child_heard_ms[a] == 0 ||
        (uint32_t)(now - s_child_heard_ms[a]) > MESH_ALIVE_CHILD_HOLD_MS) {
        return 0;
    }
    if (s_child_bm_ms[a] != 0 &&
        (uint32_t)(now - s_child_bm_ms[a]) <= MESH_ALIVE_CHILD_HOLD_MS) {
        return s_child_bm[a];
    }
    return (uint16_t)(1u << a);
}

/* The child whose subtree contains `dst`, or MESH_ADDR_NONE.  A direct child
 * covers itself (its seeded bitmap has its own bit set). */
static uint8_t mesh_child_for(uint8_t dst)
{
    uint32_t now = millis();

    if (dst < MESH_FIRST_NONROOT_ADDR || dst > MESH_ADDR_MAX ||
        dst == mesh_get_address()) {
        return MESH_ADDR_NONE;
    }
    for (uint8_t c = MESH_FIRST_NONROOT_ADDR; c <= MESH_ADDR_MAX; c++) {
        if (mesh_child_bitmap(c, now) & (uint16_t)(1u << dst)) {
            return c;
        }
    }
    return MESH_ADDR_NONE;
}

/* Root: send a payload down to a specific node.  Steered hop by hop via the
 * subtree bitmaps, so the frame is on air once per hop instead of once per
 * relay node. */
bool mesh_send_nodeward(uint8_t dst, const uint8_t *payload, uint8_t len, bool skip_lbt)
{
    uint8_t frame[MESH_MAX_FRAME];
    uint8_t flen;
    uint8_t seq;

    if (!mesh_is_root() || dst < MESH_FIRST_NONROOT_ADDR) {
        return false;
    }
    if (len > MESH_MAX_FRAME - MESH_HEADER_SIZE) {
        return false;
    }
    seq = s_data_seq;
    s_data_seq = (uint8_t)((s_data_seq + 1) & 0x1F);
    flen = mesh_build_frame(frame, MESH_TYPE_DATA_NODEWARD, mesh_get_address(),
                            dst, MESH_DEFAULT_TTL, seq, payload, len);
    mesh_mark_seen(MESH_TYPE_DATA_NODEWARD, mesh_get_address(), dst, seq, payload);

    /* Host-originated: one immediate attempt; a busy channel goes back to the
     * host as a busy status (it owns the backoff / resend). */
    if (!mesh_tx_radio_send(frame, flen, skip_lbt)) {
        return false;
    }
    /* Arm the hop ACK so a lost hop is retried by the mesh MAC (implicit link
     * ACK), the mirror of mesh_send_rootward.  A direct child is the exception:
     * that link is a single hop, so losing it costs the same to retry end to
     * end, and the target sends no LINK_ACK for it (see mesh_rx_data_nodeward);
     * arming here would only spend MESH_LINK_RETRIES retransmissions that
     * nothing can confirm. */
    {
        uint8_t child = mesh_child_for(dst);

        if (child != dst) {
            mesh_set_pending(MESH_PEND_DOWN, frame, flen, mesh_get_address(),
                             seq, child);
        }
    }
    return true;
}

/* Node: a nodeward frame is steered down the tree.  The target delivers it to
 * its host; every other node relays it one hop further only when a child's
 * subtree bitmap covers the target, i.e. only the branch that leads to the
 * target ever re-broadcasts.  A node off that branch stays silent, so the
 * frame follows a single path of length depth(target) instead of flooding.
 * Every hop of that path is then retried on its own: a relay clears its
 * pending by overhearing the next hop's forward, and the target -- which has
 * no next hop -- clears its parent's with an explicit LINK_ACK.  That
 * recovers a lost hop with one retransmission instead of the origin's whole
 * rootward-and-nodeward round trip, which is what the application-layer ACK
 * would otherwise take. */
/* True when `payload` is the application ACK for the very punch sitting in
 * MESH_PEND_UP -- not merely an ACK to the same node.
 *
 * The distinction is load-bearing.  There is one MESH_PEND_UP slot, so a node
 * that sends punch A and then punch B before A is acked has the slot holding B.
 * Matching on the origin alone would let A's ACK retire B, and B would be
 * dropped with nothing left to retry it.  The hash makes it exact.
 *
 * The ACK frame is 0x85 followed by the 2-byte punch hash repeated three times;
 * it is built in send_ack() (custom_at.cpp, plain P2P, where a drf1268ds compat
 * channel byte may precede it) and in mesh_rx_data_rootward()'s root branch
 * below.  Keep the three in step.  wiroc_ack_requested() recomputes the hash the
 * ACK must echo from the punch itself, and returns false for a payload that is
 * not an ACK-requesting punch -- in which case the root would not have acked it
 * either, so refusing to match is correct. */
static bool mesh_ack_matches_pending_up(const uint8_t *payload, uint8_t plen)
{
    const mesh_pending_t *p = &s_pending[MESH_PEND_UP];
    uint8_t want[2];

    if (!wiroc_is_ack_shape(payload, plen)) {
        return false;                   /* not the ACK frame shape */
    }
    if (!p->active || p->len <= MESH_HEADER_SIZE) {
        return false;
    }
    if (!wiroc_ack_requested(p->frame + MESH_HEADER_SIZE,
                             (uint16_t)(p->len - MESH_HEADER_SIZE), 0, want)) {
        return false;                   /* what we hold does not ask for an ACK */
    }
    return want[0] == payload[1] && want[1] == payload[2];
}

static void mesh_rx_data_nodeward(const mesh_header_t *h, const uint8_t *payload, uint8_t plen)
{
    uint8_t frame[MESH_MAX_FRAME];
    uint8_t flen;

    if (mesh_is_standby()) {
        /* The application ACK we are waiting for is a nodeward frame from the
         * root back to the origin of the probed rootward frame: a live,
         * responsive root.  Confirm the probe and reset the consecutive-miss
         * run. */
        if (s_probe_active && h->src == MESH_ROOT_ADDR && h->dst == s_probe_src) {
            s_probe_active = false;
            s_probe_miss   = 0;
        }
        return;                         /* never relay: an observer is not in the tree */
    }
    if (h->dst == mesh_get_address()) {
        s_rx_downlink++;
        /* The end-to-end ACK for the punch we are still holding proves that
         * rootward frame arrived, so stop retrying its hop -- the same reasoning that
         * lets a direct child of the root arm no pending at all.  This is the
         * only thing that retires our pending once a relay's forward has been
         * cancelled (there is then no forward left for us to overhear), and it
         * is additional to the implicit ACK in mesh_handle_rx(), never a
         * replacement for it. */
        if (mesh_ack_matches_pending_up(payload, plen)) {
            s_pending[MESH_PEND_UP].active = false;
        }
        mesh_deliver_to_host(payload, plen, h->src, 0);
        /* The path ends here, so there is no next hop whose forward our parent
         * could overhear; we ack the final hop ourselves.  A direct child of
         * the root sees the full TTL (no relay touched the frame) and is
         * skipped: that hop is the root's own and it did not arm it
         * (mesh_send_nodeward). */
        if (h->hops < MESH_DEFAULT_TTL) {
            mesh_send_link_ack(h->src, h->seq);
        }
        return;
    }
    if (mesh_is_root()) {
        return;                         /* the root originates nodeward frames */
    }
    /* The root is acking a node we are still holding a rootward frame for, and
     * the hash says it is that exact punch: it is already home, so our
     * forward would be pure airtime -- and airtime that collides, because the
     * root sends this ACK within a millisecond of overhearing the rootward frame while our
     * forward is still waiting out MESH_TX_FAST_MS plus jitter.  Drop the
     * queued frame and retire the pending; the ACK we are about to relay is
     * what tells the origin its punch arrived. */
    if (h->src == MESH_ROOT_ADDR && s_pending[MESH_PEND_UP].active &&
        s_pending[MESH_PEND_UP].src == h->dst &&
        mesh_ack_matches_pending_up(payload, plen)) {
        mesh_tx_cancel_rootward(s_pending[MESH_PEND_UP].src,
                              s_pending[MESH_PEND_UP].seq);
        s_pending[MESH_PEND_UP].active = false;
    }
    {
        uint8_t child = mesh_child_for(h->dst);

        if (child != MESH_ADDR_NONE &&
            mesh_relay_frame(h, payload, plen, frame, &flen)) {
            mesh_mark_seen(h->type, h->src, h->dst, h->seq, payload);
            if (mesh_send_frame(frame, flen)) {
                /* Wait for the next hop to carry it on (implicit ACK) -- or,
                 * when the next hop *is* the target, for the target's LINK_ACK. */
                mesh_set_pending(MESH_PEND_DOWN, frame, flen, h->src, h->seq,
                                 child);
            }
        }
    }
}

/* ======================================================================= */
/*  M5: recovery / robustness                                             */
/* ======================================================================= */

/* Raise the host topology-changed IRQ -- but only while mesh is actually
 * enabled.  mesh_handle_rx() has no mesh_is_enabled() gate of its own (so a
 * frame already in flight when the host disables mesh can still land and
 * mutate s_topo_parent[]/s_topo_link[]), and a disabled node's host has no
 * reason to be woken for a map it did not ask to keep using. */
static void mesh_topo_notify_host(void)
{
    if (mesh_is_enabled()) {
        MessageQueue_setTopoDirty(true);
    }
}

/* An address just got freed (evicted or recycled): any OTHER node's topology
 * row that still names it as a parent is now a dangling reference -- clear
 * it rather than let the map show a freed address as still being someone's
 * parent.  Display-only: a node's own live route is independent of root's
 * topology snapshot, so this does not touch actual routing. */
static void mesh_topo_clear_dangling_parent(uint8_t freed_addr)
{
    for (uint8_t c = MESH_FIRST_NONROOT_ADDR; c <= MESH_ADDR_MAX; c++) {
        if (s_topo_parent[c] == freed_addr) {
            s_topo_parent[c] = MESH_ADDR_NONE;
            mesh_topo_notify_host();
        }
    }
}

/* Record one node's reported parent (the tree edge).  Shared by the root (a
 * claim it absorbs) and by any relay on a claim's rootward path, so every node
 * learns its descendants' tree edges, not just the root. */
static void mesh_topo_note_parent(uint8_t addr, uint8_t parent)
{
    if (addr < MESH_FIRST_NONROOT_ADDR || addr > MESH_ADDR_MAX) {
        return;
    }
    parent = (uint8_t)(parent & MESH_ADDR_MASK);
    if (parent == addr) {
        parent = MESH_ADDR_NONE;        /* a node is never its own parent */
    }
    if (s_topo_parent[addr] != parent) {
        mesh_topo_notify_host();
    }
    s_topo_parent[addr] = parent;
    s_topo_age_ms[addr] = millis();
}

/* Root: apply a node's claim to the RAM-only table.  Adopt the claimed
 * address when it is free, re-assert our existing assignment when the node device
 * id is already known, and drop the claim outright when the claimed address is
 * already held by a different device id.  Shared by the unicast and flooded
 * claim paths. */
static void mesh_root_apply_claim(const mesh_header_t *h, const uint8_t *payload, uint8_t plen)
{
    uint8_t want = (uint8_t)(h->src & MESH_ADDR_MASK);  /* node's own address */
    uint8_t have;
    uint8_t addr;    /* whichever address this claim actually ends up bound to */

    if (want < MESH_FIRST_NONROOT_ADDR || want > MESH_ADDR_MAX) {
        return;
    }
    have = mesh_alloc_lookup(payload);
    if (have == MESH_ADDR_NONE) {
        mesh_note_unknown_devid(h, plen, payload);
    }
    if (have == want) {
        addr = want;                        /* already known -- nothing to do */
    } else if (have != MESH_ADDR_NONE) {
        /* node device id known under another address: re-assert ours */
        mesh_send_addr_assign(payload, have);
        addr = have;
    } else if (mesh_alloc_claim(payload, want)) {
        addr = want;
    } else {
        /* An unknown device id claiming an address another device id already
         * holds. Two live nodes can end up holding one address when a stale
         * flash allocation survives a root restart; the loser then re-claims
         * that address forever and the ADDR_TABLE bitmap cannot correct it --
         * the bit is set, by the winner, so the loser keeps believing the root
         * still knows it.
         *
         * A single garbled claim must not consume an address (a phantom node
         * held for a full MESH_EVICT_MS), so defer the first sighting and only
         * force a fresh allocation when the *same* (device id, address)
         * repeats: a genuinely stuck node re-claims every
         * MESH_ALIVE_INTERVAL_MS -- plus its MESH_CLAIM_REPEAT_MS duplicate --
         * while a corrupted id does not repeat itself. */
        if (s_dup_pending &&
            s_dup_addr == want &&
            memcmp(s_dup_devid, payload, MESH_NODE_DEVICE_ID_LEN) == 0) {
            s_dup_pending = false;
            addr = mesh_alloc_assign(payload);
            if (addr == MESH_ADDR_NONE) {
                return;                 /* pool exhausted: nothing to hand out */
            }
            s_heard_ms[addr] = millis(); /* fresh address: not silent, just new */
            mesh_send_addr_assign(payload, addr);
        } else {
            memcpy(s_dup_devid, payload, MESH_NODE_DEVICE_ID_LEN);
            s_dup_addr    = want;
            s_dup_pending = true;
            return;                     /* first sighting: defer, spend nothing */
        }
    }
    /* Only now that we know which address this claim actually resolved to do
     * we touch cover and topology state. Applying these to `want` before the
     * collision check above would stomp on the cover/topology state of
     * whoever actually already holds `want`. last_hop is whichever of our own
     * direct children actually handed us this claim -- same reasoning as
     * mesh_rx_data_rootward's root branch. */
    mesh_cover_claim(addr, h->last_hop);
    if (plen >= MESH_NODE_DEVICE_ID_LEN + 1) {
        mesh_topo_note_parent(addr, payload[MESH_NODE_DEVICE_ID_LEN]);
    }
}

/* Node: re-announce our flash-stored address so a restarted root can rebuild
 * its RAM-only table.  Our address is already in the header `src`; the payload
 * is just our node device id.
 *
 * This is a rootward message: it only has to reach the root, so we send it
 * hop-by-hop toward our parent (same discipline as DATA_ROOTWARD) rather than
 * flooding -- the network-wide cost is O(hops) per claim instead of O(N).  When
 * we have no route yet (just booted, or just lost our parent) we fall back to a
 * flood so a route-less node is still discoverable.  Best-effort either way.
 *
 * Claims are event-driven (boot, epoch change, re-attach) and repeated once
 * MESH_CLAIM_REPEAT_MS later (nothing acks a claim end to end); the recurring
 * rootward traffic is the far cheaper single-hop ADDR_ALIVE aggregate
 * (mesh_send_alive). */
static void mesh_send_claim(void)
{
    uint8_t frame[MESH_MAX_FRAME];
    uint8_t claim[MESH_NODE_DEVICE_ID_LEN + 1];
    uint8_t flen;
    uint8_t seq;

    if (mesh_is_root() || mesh_get_address() == MESH_ADDR_NONE) {
        return;
    }
    /* Payload is our device id plus our current parent, so the root learns
     * both the address binding and the tree edge (its topology map) in one
     * message.  Parent 0 when we have no route yet. */
    memcpy(claim, s_cfg.device_id, MESH_NODE_DEVICE_ID_LEN);
    claim[MESH_NODE_DEVICE_ID_LEN] = s_route.parent_addr;
    if (s_state != MESH_STATE_JOINED || s_route.parent_addr == MESH_ADDR_NONE) {
        /* No route: flood so the root can still find us. */
        mesh_send_broadcast(MESH_TYPE_ADDR_CLAIM, MESH_DEFAULT_TTL,
                            claim, sizeof(claim));
    } else {
        /* Rootward unicast to the parent. */
        seq = s_bcast_seq;
        s_bcast_seq = (uint8_t)((s_bcast_seq + 1) & 0x1F);
        flen = mesh_build_frame(frame, MESH_TYPE_ADDR_CLAIM,
                                mesh_get_address(), s_route.parent_addr,
                                MESH_DEFAULT_TTL, seq, claim, sizeof(claim));
        mesh_send_frame(frame, flen);
    }
    /* The claim is itself a liveness signal; don't follow it immediately with
     * a redundant aggregate. */
    s_alive_next_ms = millis() + MESH_ALIVE_INTERVAL_MS;
}

/* Double the routeless reclaim period, capped at MESH_RECLAIM_MAX_MS.  Called
 * once per routeless claim actually sent, so a node with nobody in range
 * tapers off instead of flooding at the same flat rate forever. */
static void mesh_reclaim_backoff(void)
{
    if (s_reclaim_interval_ms < MESH_RECLAIM_MAX_MS) {
        s_reclaim_interval_ms *= 2;
        if (s_reclaim_interval_ms > MESH_RECLAIM_MAX_MS) {
            s_reclaim_interval_ms = MESH_RECLAIM_MAX_MS;
        }
    }
}

/* TOPOLOGY payload neighbour entries are packed as a contiguous nibble
 * stream, not byte-per-field: addr, raw cost, and effective cost are each
 * only 4 bits, so padding every entry to a byte boundary would waste a
 * nibble per neighbour for nothing.  Neighbour i's three fields sit at
 * nibbles 3i/3i+1/3i+2.  This is the single place that layout is defined;
 * every packer/parser below goes through these instead of hand-rolling
 * nibble arithmetic of its own. */
static void mesh_nibble_write(uint8_t *buf, uint8_t idx, uint8_t val)
{
    if (idx & 1) {
        buf[idx / 2] = (uint8_t)((buf[idx / 2] & 0xF0) | (val & 0x0F));
    } else {
        buf[idx / 2] = (uint8_t)((val & 0x0F) << 4);   /* starts a fresh byte, zeroing its low nibble */
    }
}

static uint8_t mesh_nibble_read(const uint8_t *buf, uint8_t idx)
{
    return (idx & 1) ? (uint8_t)(buf[idx / 2] & 0x0F)
                      : (uint8_t)((buf[idx / 2] >> 4) & 0x0F);
}

/* `buf` is the neighbour-list portion of a TOPOLOGY payload (i.e. starting
 * right after parent[1]|count[1]).  Write only in ascending `i` order. */
static void mesh_topo_pack_entry(uint8_t *buf, uint8_t i, uint8_t addr,
                                 uint8_t raw, uint8_t eff)
{
    mesh_nibble_write(buf, (uint8_t)(3 * i),     addr);
    mesh_nibble_write(buf, (uint8_t)(3 * i + 1), raw);
    mesh_nibble_write(buf, (uint8_t)(3 * i + 2), eff);
}

static void mesh_topo_unpack_entry(const uint8_t *buf, uint8_t i, uint8_t *addr,
                                   uint8_t *raw, uint8_t *eff)
{
    *addr = mesh_nibble_read(buf, (uint8_t)(3 * i));
    *raw  = mesh_nibble_read(buf, (uint8_t)(3 * i + 1));
    *eff  = mesh_nibble_read(buf, (uint8_t)(3 * i + 2));
}

/* Bytes the neighbour-list portion occupies for `count` entries -- wraps
 * the same MESH_TOPO_ENTRY_BYTES() macro mesh.h uses for compile-time
 * array sizing, so there is exactly one formula either way. */
static uint8_t mesh_topo_entry_bytes(uint8_t count)
{
    return (uint8_t)MESH_TOPO_ENTRY_BYTES(count);
}

/* Node: topology report.  Rootward (to the root) it carries our current
 * parent and every neighbour we hear, with its link cost, so the root can
 * assemble the whole node/link graph.  The header `src` is our address, so
 * the payload is `parent(1) | count(1) | {addr, raw cost, effective cost}*`
 * (see mesh_topo_pack_entry()) -- raw is our own forward-only measurement,
 * effective is the worse of forward/reverse (mesh_route_effective_cost()),
 * i.e. what we actually use for routing; a listener overhearing this report
 * reads the raw figure as the reverse-direction cost for *its* link to us
 * (see mesh_note_reverse_cost()), so reporting the already-blended
 * effective value there would conflate two different link pairs.  The
 * count rides inside the (CRC'd) payload, not in the receive length, so a
 * corrupted receive length cannot inflate it.  Event-driven (attach, parent
 * change) plus a slow backstop; sent only once we hold a parent, so it is an
 * O(hops) rootward unicast, never a flood.  Best-effort -- the backstop
 * recovers a lost report. */
static void mesh_send_topology(void)
{
    uint8_t frame[MESH_MAX_FRAME];
    uint8_t payload[2 + MESH_TOPO_ENTRY_BYTES(MESH_NEIGHBOR_MAX)];
    uint8_t flen;
    uint8_t count = 0;
    uint8_t seq;

    s_topo_next_ms = millis() + MESH_TOPO_INTERVAL_MS;

    if (mesh_is_root() || mesh_get_address() == MESH_ADDR_NONE) {
        return;
    }
    if (s_state != MESH_STATE_JOINED || s_route.parent_addr == MESH_ADDR_NONE) {
        return;                         /* no route yet: the claim flood covers us */
    }
    payload[0] = s_route.parent_addr;
    for (uint8_t i = 0; i < MESH_NEIGHBOR_MAX; i++) {
        if (s_neigh[i].addr == MESH_ADDR_NONE || s_neigh[i].addr == mesh_get_address()) {
            continue;
        }
        mesh_topo_pack_entry(payload + 2, count, s_neigh[i].addr,
                             s_neigh[i].link_cost,
                             mesh_route_effective_cost(&s_neigh[i]));
        count++;
    }
    payload[1] = count;
    seq = s_bcast_seq;
    s_bcast_seq = (uint8_t)((s_bcast_seq + 1) & 0x1F);
    flen = mesh_build_frame(frame, MESH_TYPE_TOPOLOGY, mesh_get_address(),
                            s_route.parent_addr, MESH_DEFAULT_TTL, seq,
                            payload, (uint8_t)(2 + mesh_topo_entry_bytes(count)));
    mesh_send_frame(frame, flen);
}

/* Host-triggered: force an immediate address claim (already addressed) or
 * join request (not yet addressed), instead of waiting for the normal
 * event/backstop schedule -- the same thing an attach or parent change
 * already triggers (see mesh_rx_beacon), just requested on demand. False
 * when this node is root/standby (neither claims nor joins) or mesh is not
 * running at all. */
bool mesh_request_claim(void)
{
    if (!mesh_is_enabled() || !mesh_has_node_device_id() ||
        mesh_is_root() || mesh_is_standby()) {
        return false;
    }
    if (s_state == MESH_STATE_JOINED && mesh_get_address() != MESH_ADDR_NONE) {
        s_claim_due = true;
    } else if (s_state == MESH_STATE_JOINING) {
        s_join_next_ms = 0;             /* fire on the next housekeeping tick */
    } else {
        return false;
    }
    return true;
}

/* Host-triggered: force an immediate topology report, instead of waiting for
 * the next attach/parent-change event or the slow backstop. False when this
 * node is root/standby (neither sends one), has no parent yet, or mesh is
 * not running at all. */
bool mesh_request_topology_report(void)
{
    if (!mesh_is_enabled() || !mesh_has_node_device_id() ||
        mesh_is_root() || mesh_is_standby() ||
        s_state != MESH_STATE_JOINED || s_route.parent_addr == MESH_ADDR_NONE) {
        return false;
    }
    s_topo_due = true;
    return true;
}

/* Host-triggered: force an immediate beacon instead of waiting for the
 * adaptive schedule, mirroring mesh_emit_beacon()'s own eligibility (root
 * always beacons; a node needs an address and a parent) so this truthfully
 * reports false rather than silently doing nothing. */
bool mesh_request_beacon(void)
{
    if (!mesh_is_enabled() || !mesh_has_node_device_id() || mesh_is_standby()) {
        return false;
    }
    if (!mesh_is_root() &&
        (s_route.parent_addr == MESH_ADDR_NONE || mesh_get_address() == MESH_ADDR_NONE)) {
        return false;                   /* nothing to advertise yet */
    }
    s_beacon_next_ms = 0;               /* fire on the next housekeeping tick */
    return true;
}

/* Apply whichever MESH_TRIGGER_* bits in `mask` apply to this node, silently
 * skipping ones that don't (e.g. CLAIM on a root) -- the three per-action
 * functions above already self-guard by role/state. Shared by the
 * originating node and every node a MESH_TYPE_TRIGGER flood reaches. */
static void mesh_apply_trigger_mask(uint8_t mask)
{
    if (mask & MESH_TRIGGER_BEACON)   { (void)mesh_request_beacon(); }
    if (mask & MESH_TRIGGER_CLAIM)    { (void)mesh_request_claim(); }
    if (mask & MESH_TRIGGER_TOPOLOGY) {
        (void)mesh_request_topology_report();
        /* Unconditional, even on a role that cannot send a report itself
         * (root/standby): this is the node most likely to be the one a host
         * is actually watching for the refresh it asked for. */
        s_topo_force_notify_until_ms = millis() + MESH_TOPO_FORCE_NOTIFY_MS;
    }
}

bool mesh_request_all(uint8_t mask)
{
    uint8_t payload = mask;

    if (mask == 0) {
        return false;
    }
    if (!mesh_is_root() && mesh_get_address() == MESH_ADDR_NONE) {
        return false;                   /* nothing to flood under yet */
    }
    mesh_apply_trigger_mask(mask);
    return mesh_send_broadcast(MESH_TYPE_TRIGGER, MESH_DEFAULT_TTL, &payload, 1);
}

/* Node: periodic liveness **aggregate**.  A single-hop unicast to our parent
 * carrying a 2-byte subtree bitmap (bit a = "address a is alive in our
 * subtree").  We set our own bit and OR in the bitmap reported by every current
 * child, so one frame covers the whole subtree -- the parent absorbs it (never
 * forwards it), and the union of the root's direct children therefore covers
 * every non-root node each round.
 *
 * Only a **relay** (a node with children) sends one: a leaf sends nothing, so
 * the steady-state cost is (relays) single-hop frames per round, not N.  A leaf
 * is covered by its parent, which learns it when it joins / re-attaches (the
 * child's event-driven ADDR_CLAIM is addressed to and forwarded by that parent)
 * and keeps it fresh from its link-local beacon (mesh_rx_beacon).  If that early
 * claim is lost, the leaf's bit simply stays clear and the ADDR_TABLE miss path
 * makes it re-join and re-claim -- the outer backstop.
 *
 * A child is "current" while we heard it within MESH_ALIVE_CHILD_HOLD_MS.  A
 * child's *bitmap* is trusted only while s_child_bm_ms is fresh too; when it
 * goes stale (the child stopped sending aggregates -- it may have become a leaf
 * whose subtree is gone) we report the child as just itself, so a vanished
 * subtree clears instead of lingering.  Only sent once we hold a parent -- a
 * route-less node re-attaches (and re-claims) instead. */
static void mesh_send_alive(void)
{
    uint8_t  frame[MESH_MAX_FRAME];
    uint8_t  flen;
    uint8_t  seq;
    uint8_t  payload[2];
    uint16_t bm;
    uint32_t now = millis();

    s_alive_next_ms = now + MESH_ALIVE_INTERVAL_MS;

    if (mesh_is_root() || mesh_get_address() == MESH_ADDR_NONE) {
        return;
    }
    if (s_state != MESH_STATE_JOINED || s_route.parent_addr == MESH_ADDR_NONE) {
        return;                         /* re-attaching: the claim path covers us */
    }
    if (!mesh_is_relay()) {
        return;                         /* leaf: our parent covers us */
    }
    bm = (uint16_t)(1u << mesh_get_address());
    for (uint8_t a = MESH_FIRST_NONROOT_ADDR; a <= MESH_ADDR_MAX; a++) {
        bm |= mesh_child_bitmap(a, now); /* self, plus each current child's subtree */
    }
    payload[0] = (uint8_t)(bm & 0xFF);
    payload[1] = (uint8_t)(bm >> 8);
    seq = s_bcast_seq;
    s_bcast_seq = (uint8_t)((s_bcast_seq + 1) & 0x1F);
    flen = mesh_build_frame(frame, MESH_TYPE_ADDR_ALIVE,
                            mesh_get_address(), s_route.parent_addr,
                            MESH_DEFAULT_TTL, seq, payload, 2);
    mesh_send_frame(frame, flen);
}

/* Forward a rootward message one hop toward our parent (or convert it to a
 * flood if we have lost our parent).  Used by ADDR_CLAIM only: an ADDR_ALIVE is
 * a single-hop subtree aggregate consumed by the parent, never forwarded. */
static void mesh_forward_rootward(const mesh_header_t *h,
                                  const uint8_t *payload, uint8_t plen)
{
    uint8_t frame[MESH_MAX_FRAME];
    uint8_t flen;

    /* last_hop is always our true one-hop neighbour here, the same as in
     * mesh_rx_data_rootward -- h->src stays the frame's logical origin
     * through every relay, but last_hop is set fresh at each one. */
    mesh_note_relay(h->last_hop, true);
    if (h->last_hop != h->src &&
        h->src >= MESH_FIRST_NONROOT_ADDR && h->src <= MESH_ADDR_MAX &&
        h->last_hop >= MESH_FIRST_NONROOT_ADDR && h->last_hop <= MESH_ADDR_MAX) {
        /* This claim/topology report also proves h->src is currently
         * reachable via last_hop -- same reasoning as the rootward-frame case. */
        s_child_bm[h->last_hop]   |= (uint16_t)(1u << h->src);
        s_child_bm_ms[h->last_hop] = millis();
        mesh_child_bm_claim(h->last_hop, (uint16_t)(1u << h->src), true);
    }
    if (h->hops <= 1) {
        return;                         /* TTL exhausted */
    }
    if (s_route.parent_addr == MESH_ADDR_NONE) {
        /* We cannot forward rootward right now: fall back to a flood (origin's
         * src preserved, dst cleared) so the message can still reach the root
         * via another path. */
        flen = mesh_build_frame(frame, h->type, h->src,
                                MESH_ADDR_NONE, (uint8_t)(h->hops - 1), h->seq,
                                payload, plen);
        mesh_send_frame(frame, flen);
        return;
    }
    flen = mesh_build_frame(frame, h->type, h->src,
                            s_route.parent_addr, (uint8_t)(h->hops - 1), h->seq,
                            payload, plen);
    mesh_send_frame(frame, flen);       /* best effort; no pending retry */
}

/* Handle an incoming ADDR_CLAIM.  The root applies it to its table; a standby
 * records the binding (shadow root); an intermediate node forwards a rootward
 * unicast one hop toward its parent (or converts it to a flood if it has lost its
 * own parent); the flooded fallback is relayed by everyone. */
static void mesh_rx_addr_claim(const mesh_header_t *h, const uint8_t *payload, uint8_t plen)
{
    if (plen < MESH_NODE_DEVICE_ID_LEN) {
        return;
    }

    if (mesh_is_standby()) {
        /* Shadow root: learn the address <-> device-id binding (device id in the
         * payload, the node's own address in header `src`) and the tree edge,
         * without allocating or responding -- that is the active root's job. */
        uint8_t addr = (uint8_t)(h->src & MESH_ADDR_MASK);
        if (addr >= MESH_FIRST_NONROOT_ADDR && addr <= MESH_ADDR_MAX) {
            mesh_alloc_claim(payload, addr);
            if (plen >= MESH_NODE_DEVICE_ID_LEN + 1) {
                mesh_topo_note_parent(addr, payload[MESH_NODE_DEVICE_ID_LEN]);
            }
        }
        return;
    }

    /* Flooded fallback (sent by a node that has no route yet): everyone relays
     * and the root rebuilds. */
    if (h->dst == MESH_ADDR_NONE) {
        if (mesh_is_root()) {
            mesh_root_apply_claim(h, payload, plen);
        }
        /* Probe reaction: the sender is routeless and otherwise relies purely
         * on overhearing a candidate's own beacon -- which, for a quiet leaf,
         * may be backed off to its slowest pace.  Any routable listener in
         * range can shorten that wait by fast-forwarding its own next
         * beacon.  Debounced (skip once already at the fast floor) so a
         * lone node with nobody in range, retrying forever, cannot keep a
         * listener pinned there indefinitely. */
        if (mesh_is_attached() && s_beacon_interval_ms > MESH_BEACON_FAST_MS) {
            mesh_beacon_fast();
        }
        mesh_relay_flood(h, payload, plen);
        return;
    }

    /* Rootward unicast: only the addressed next hop acts. */
    if (!mesh_addressed_to_me(h->dst)) {
        return;                         /* not addressed to us */
    }
    if (mesh_is_root()) {
        mesh_root_apply_claim(h, payload, plen);
        return;
    }
    /* We are on the claim's rootward path: record its tree edge, then forward. */
    if (plen >= MESH_NODE_DEVICE_ID_LEN + 1) {
        mesh_topo_note_parent(h->src, payload[MESH_NODE_DEVICE_ID_LEN]);
    }
    mesh_forward_rootward(h, payload, plen);
}

/* --- topology diagnostic ------------------------------------------------ *
 * Captures the last topology frame that did not parse cleanly, so the host
 * can poll ATC+MESHTOPODIAG? and read the raw bytes that arrived.  Nothing is
 * written to the serial from here -- the AT handler reads this back. */
static mesh_topo_diag_t s_topo_diag;
static bool             s_topo_diag_have;

/* A cost outside what mesh_route_link_cost() can actually return -- 0..6, or
 * exactly MESH_LINK_COST_WORST (9); 7 and 8 are gaps no well-behaved sender
 * ever emits -- cannot have been written by one, so it means these bytes are
 * not the sender's (a frame clobbered by the continuous-RX FIFO race). Shared
 * by the two validity checks below so they cannot silently drift apart. */
static bool mesh_topo_cost_valid(uint8_t c)
{
    return c <= 6 || c == MESH_LINK_COST_WORST;
}

static void mesh_topo_diag_capture(uint8_t src, const uint8_t *payload,
                                   uint8_t plen)
{
    uint8_t cnt = (plen >= 2) ? payload[1] : 0;
    bool    bad = (plen < 2) || (cnt > MESH_TOPO_MAX_NEIGH) ||
                  (plen != (uint8_t)(2 + mesh_topo_entry_bytes(cnt)));

    if (!bad) {
        for (uint8_t i = 0; i < cnt; i++) {
            uint8_t a, raw, eff;

            mesh_topo_unpack_entry(payload + 2, i, &a, &raw, &eff);
            (void)a;
            if (!mesh_topo_cost_valid(raw) || !mesh_topo_cost_valid(eff)) {
                bad = true;
                break;
            }
        }
    }
    if (!bad) {
        return;
    }
    s_topo_diag.src         = src;
    s_topo_diag.plen        = plen;
    s_topo_diag.count       = cnt;
    s_topo_diag.rssi        = s_rx_rssi;
    s_topo_diag.snr         = s_rx_snr;
    s_topo_diag.gap_ms      = s_rx_gap_ms;
    s_topo_diag.payload_len = (plen <= sizeof(s_topo_diag.payload))
                                  ? plen : (uint8_t)sizeof(s_topo_diag.payload);
    memcpy(s_topo_diag.payload, payload, s_topo_diag.payload_len);
    s_topo_diag_have = true;
}

bool mesh_topo_diag_take(mesh_topo_diag_t *out)
{
    if (out == NULL || !s_topo_diag_have) {
        return false;
    }
    *out = s_topo_diag;
    s_topo_diag_have = false;
    return true;
}

bool mesh_ack_diag_take(uint8_t *src, uint8_t *reason)
{
    if (src == NULL || reason == NULL || !s_ack_diag_have) {
        return false;
    }
    *src    = s_ack_diag_src;
    *reason = s_ack_diag_reason;
    s_ack_diag_have = false;
    return true;
}

/* Absorb one node's topology report -- its parent plus the neighbours it hears
 * and their link costs.  A report replaces that node's whole row.  Called by
 * any node on the reporter's rootward path: the root node (which sees every
 * report) and each relay ancestor (which sees its own descendants). */
static void mesh_apply_topology(uint8_t src, const uint8_t *payload, uint8_t plen)
{
    uint8_t  n;
    uint16_t old_link;
    uint8_t  old_cost[MESH_ADDR_MAX + 1];
    uint8_t  old_raw_cost[MESH_ADDR_MAX + 1];

    mesh_topo_diag_capture(src, payload, plen);
    if (src < MESH_FIRST_NONROOT_ADDR || src > MESH_ADDR_MAX || plen < 2) {
        return;
    }
    mesh_topo_note_parent(src, payload[0]);
    old_link = s_topo_link[src];
    memcpy(old_cost, s_topo_cost[src], sizeof(old_cost));
    memcpy(old_raw_cost, s_topo_raw_cost[src], sizeof(old_raw_cost));
    s_topo_link[src] = 0;
    memset(s_topo_cost[src], MESH_TOPO_NO_LINK, sizeof(s_topo_cost[src]));
    memset(s_topo_raw_cost[src], MESH_TOPO_NO_LINK, sizeof(s_topo_raw_cost[src]));

    /* The neighbour count rides inside the (CRC'd) payload, not in the receive
     * length: an over-reported receive length would otherwise inflate n and
     * make this loop walk past the sender's real data.  plen is only a
     * copy-out bound here -- it can shrink n, never grow it. */
    n = payload[1];
    if (n > MESH_TOPO_MAX_NEIGH) {
        n = MESH_TOPO_MAX_NEIGH;
    }
    while (n > 0 && mesh_topo_entry_bytes(n) > (uint8_t)(plen - 2)) {
        n--;
    }
    for (uint8_t i = 0; i < n; i++) {
        uint8_t a, raw, eff;

        mesh_topo_unpack_entry(payload + 2, i, &a, &raw, &eff);

        /* Bounded by MESH_ROOT_ADDR, not MESH_FIRST_NONROOT_ADDR: that one is
         * the lowest *allocatable* address, which is the right bound for the
         * allocator but not for a neighbour.  The root is a neighbour like any
         * other -- and for most nodes it is the parent -- so excluding it threw
         * away the reported cost to the parent on every depth-1 node. */
        /* See mesh_topo_cost_valid(): an impossible cost means these bytes are
         * not the sender's.  break rather than continue: the corruption is
         * trailing, so the first impossible cost marks the end of the
         * trustworthy list; skipping would admit the pairs after it. */
        if (!mesh_topo_cost_valid(raw) || !mesh_topo_cost_valid(eff)) {
            break;
        }
        if (a < MESH_ROOT_ADDR || a > MESH_ADDR_MAX || a == src) {
            continue;
        }
        s_topo_link[src]       |= (uint16_t)(1u << a);
        s_topo_cost[src][a]     = eff;
        s_topo_raw_cost[src][a] = raw;
    }
    /* A parent is by definition a neighbour: make sure the tree edge shows up
     * even if the neighbour list was truncated.  Same bound as above, so a
     * root parent is re-added too.  No cost is invented here: if the parent was
     * in the reported list the loop already recorded the real one, and if it
     * was not we do not have it, so s_topo_cost stays MESH_TOPO_NO_LINK and the
     * row reports 255 -- unambiguous against MESH_LINK_COST_WORST (9).  That
     * cannot currently arise: MESH_TOPO_MAX_NEIGH equals MESH_NEIGHBOR_MAX, so
     * the sender's list never exceeds what `n` above accepts. */
    if (s_topo_parent[src] >= MESH_ROOT_ADDR &&
        s_topo_parent[src] <= MESH_ADDR_MAX) {
        s_topo_link[src] |= (uint16_t)(1u << s_topo_parent[src]);
    }
    /* Dirty on membership change or a reported cost change (either the
     * effective or the raw figure -- a raw-only change is still a real,
     * diagnostically meaningful change even when the effective value
     * happens not to move) -- a TOPOLOGY report is itself only sent on a
     * membership change or a slow backstop (see mesh_rx_beacon()'s
     * s_topo_due), never on cost drift alone, so this cannot flap on every
     * report the way it would if costs were compared on the sender's own
     * much more frequent per-frame samples. Also dirty, unconditionally,
     * for MESH_TOPO_FORCE_NOTIFY_MS after a mesh-wide topology trigger (see
     * mesh_apply_trigger_mask()) -- a host that just asked every node to
     * report wants to see the reports actually arrive, including ones whose
     * content happens not to have changed. */
    if (s_topo_link[src] != old_link ||
        memcmp(old_cost, s_topo_cost[src], sizeof(old_cost)) != 0 ||
        memcmp(old_raw_cost, s_topo_raw_cost[src], sizeof(old_raw_cost)) != 0 ||
        (int32_t)(millis() - s_topo_force_notify_until_ms) < 0) {
        mesh_topo_notify_host();
    }
}

/* LoRa is a shared medium -- we heard this transmission regardless of its
 * `dst`. If the reporter is a neighbour of ours and its report happens to
 * mention our own address, that is the reverse-direction cost for our link
 * to it (how well *it* hears *us*) -- real data we could not get any other
 * way without a new round trip (see mesh_route_effective_cost()). We read
 * the *raw* figure specifically, never the effective one: the reporter's
 * effective cost may already be blended with reverse data of its own, and
 * reading that back would conflate two unrelated link pairs. */
static void mesh_note_reverse_cost(uint8_t src, const uint8_t *payload, uint8_t plen)
{
    mesh_route_neighbor_t *n = mesh_neighbor_find(src);
    uint8_t count;

    if (n == NULL || plen < 2) {
        return;
    }
    count = payload[1];
    if (count > MESH_TOPO_MAX_NEIGH) {
        count = MESH_TOPO_MAX_NEIGH;
    }
    while (count > 0 && mesh_topo_entry_bytes(count) > (uint8_t)(plen - 2)) {
        count--;
    }
    for (uint8_t i = 0; i < count; i++) {
        uint8_t a, raw, eff;

        mesh_topo_unpack_entry(payload + 2, i, &a, &raw, &eff);
        if (!mesh_topo_cost_valid(raw) || !mesh_topo_cost_valid(eff)) {
            break;                      /* trailing corruption -- same rule mesh_apply_topology() uses */
        }
        if (a == mesh_get_address()) {
            n->reverse_cost = raw;
            return;
        }
    }
}

/* Handle an incoming topology report.  Every node the report passes through on
 * its rootward path absorbs it -- so the root node learns the whole graph and
 * a relay learns its own subtree -- and a non-root forwards it one hop toward
 * its parent.  The flooded fallback (a relay that lost its own parent) is
 * absorbed only by a root (everyone else would pollute its map with nodes
 * that are not its descendants) and relayed by everyone. */
static void mesh_rx_topology(const mesh_header_t *h, const uint8_t *payload, uint8_t plen)
{
    if (plen < 1) {
        return;
    }
    if (h->dst == MESH_ADDR_NONE) {
        if (mesh_at_root()) {
            mesh_apply_topology(h->src, payload, plen);
            /* Being addressed to us is not the test mesh_note_reverse_cost()
             * uses -- it only needs src to already be a neighbour of ours
             * (mesh_neighbor_find()), which this flooded fallback can satisfy
             * just as well as an ordinary overheard report. */
            mesh_note_reverse_cost(h->src, payload, plen);
            /* last_hop is whichever of our own direct children actually
             * handed us this report -- same reasoning as mesh_root_apply_claim. */
            mesh_cover_claim(h->src, h->last_hop);
        }
        mesh_relay_flood(h, payload, plen);
        return;
    }
    if (!mesh_addressed_to_me(h->dst)) {
        mesh_note_reverse_cost(h->src, payload, plen);
        return;                         /* not addressed to us (or our shadow root) */
    }
    /* We are a hop on the reporter's rootward path: absorb its row. Also
     * feed it through mesh_note_reverse_cost() -- being the addressee rather
     * than a bystander doesn't change whether src's own report of hearing us
     * is real reverse-direction data; without this, a direct child's cost to
     * us would never refresh after it stopped being merely overheard. */
    mesh_apply_topology(h->src, payload, plen);
    mesh_note_reverse_cost(h->src, payload, plen);
    if (mesh_at_root()) {
        mesh_cover_claim(h->src, h->last_hop);
        return;                         /* the root does not forward; a standby is silent */
    }
    mesh_forward_rootward(h, payload, plen);
}

/* --- Node liveness monitor (Step 4) -------------------------------------- *
 * A node at depth >= 2 cannot observe the root directly, and under
 * relay-only liveness a *leaf* sends no aggregate of its own, so its only
 * upstream proof of life is its parent's aggregate carrying its bit.  The
 * monitor watches that aggregate -- a single-hop unicast to the grandparent,
 * which LoRa's shared medium lets us overhear -- and re-claims when the proof
 * disappears: either the parent stops aggregating altogether (it rebooted and
 * lost its RAM-only child table, so it is no longer a relay), or it keeps
 * aggregating but has dropped our bit.  A claim re-registers us at every hop
 * (mesh_forward_rootward -> mesh_note_relay) and re-adopts our address at the
 * root, so it is safe even if the eviction timer has already fired.  Steady
 * state costs nothing; only a node that has actually lost coverage emits. */

/* Fire a re-claim, rate-limited to one per liveness interval so a broken or
 * marginal parent link cannot turn into a claim storm. */
static void mesh_monitor_trigger(uint32_t now)
{
    if (s_mon_claim_ms != 0 &&
        (uint32_t)(now - s_mon_claim_ms) < MESH_ALIVE_INTERVAL_MS) {
        return;
    }
    s_mon_claim_ms = now;
    s_claim_due    = true;              /* re-claim on the next timer tick */
}

/* Per-tick: (re)arm for the current parent, and fire if its aggregate has gone
 * missing for too long.  A parent that rebooted and forgot its children stops
 * aggregating entirely, so we never overhear one and the watchdog catches it. */
static void mesh_monitor_tick(uint32_t now)
{
    uint8_t  parent = s_route.parent_addr;
    uint32_t last;

    if (mesh_is_root() || s_state != MESH_STATE_JOINED ||
        parent < MESH_FIRST_NONROOT_ADDR || parent > MESH_ADDR_MAX) {
        s_mon_parent = MESH_ADDR_NONE;  /* parent is the root / none: exempt */
        return;
    }
    if (parent != s_mon_parent) {
        s_mon_parent      = parent;     /* adopted a parent: restart the watch */
        s_mon_parent_ms   = now;
        s_parent_alive_ms = 0;
        return;
    }
    last = (s_parent_alive_ms != 0) ? s_parent_alive_ms : s_mon_parent_ms;
    if ((uint32_t)(now - last) > MESH_MONITOR_TIMEOUT_MS) {
        mesh_monitor_trigger(now);      /* parent went quiet */
    }
}

/* We overheard our parent's aggregate (addressed to our grandparent): refresh
 * the watch, and react if our own bit is missing from it. */
static void mesh_monitor_alive(const mesh_header_t *h,
                               const uint8_t *payload, uint8_t plen)
{
    uint16_t bm;
    uint8_t  me  = mesh_get_address();
    uint32_t now = millis();

    if (plen < 2 || me == MESH_ADDR_NONE ||
        s_route.parent_addr < MESH_FIRST_NONROOT_ADDR ||
        s_route.parent_addr > MESH_ADDR_MAX ||
        h->src != s_route.parent_addr) {
        return;
    }
    if (s_mon_parent != h->src) {       /* first aggregate from a new parent */
        s_mon_parent    = h->src;
        s_mon_parent_ms = now;
    }
    s_parent_alive_ms = now;            /* parent is still aggregating */
    bm = (uint16_t)(payload[0] | ((uint16_t)payload[1] << 8));
    if (bm & (uint16_t)(1u << me)) {
        return;                         /* still covered */
    }
    /* Our bit is missing.  Allow one full interval after (re)attaching so our
     * own claim can land before we react. */
    if ((uint32_t)(now - s_mon_parent_ms) > MESH_ALIVE_INTERVAL_MS) {
        mesh_monitor_trigger(now);
    }
}

/* Handle an incoming ADDR_ALIVE: a single-hop subtree-liveness aggregate
 * addressed to us (its parent).  We never forward it.
 *   - root (the root, or a standby shadowing it): book liveness for every
 *     address the child reported alive (so the eviction loop sees the whole
 *     subtree refreshed, not just the header src), record the sender as a known
 *     direct child, and remember which direct child covers each address (s_cover)
 *     for subtree-scoped eviction.
 *   - relay: remember this child's subtree bitmap for our own next aggregate. */
static void mesh_rx_alive(const mesh_header_t *h, const uint8_t *payload, uint8_t plen)
{
    uint16_t bm;
    uint8_t  c;

    if (!mesh_addressed_to_me(h->dst)) {
        /* Not addressed to us.  If it is our parent's own aggregate (a unicast
         * to our grandparent) we overhear it to monitor whether we are still
         * covered upstream (see mesh_monitor_alive). */
        if (!mesh_at_root() && h->src == s_route.parent_addr) {
            mesh_monitor_alive(h, payload, plen);
        }
        return;                         /* single-hop aggregate: only the parent acts */
    }
    if (plen < 2) {
        return;
    }
    bm = (uint16_t)(payload[0] | ((uint16_t)payload[1] << 8));
    c  = h->src;

    if (mesh_at_root()) {
        uint32_t now = millis();
        uint16_t protected_mask;

        if (c < MESH_FIRST_NONROOT_ADDR || c > MESH_ADDR_MAX) {
            return;
        }
        s_child_heard_ms[c] = now;      /* c is a known direct child */
        /* A periodic snapshot's own reported bits never get to override a
         * still-fresh, directly-proven cover claim for the same address --
         * see mesh_cover_claim / mesh_bm_protected_elsewhere. */
        protected_mask = mesh_bm_protected_elsewhere(c, bm);
        for (uint8_t a = MESH_FIRST_NONROOT_ADDR; a <= MESH_ADDR_MAX; a++) {
            uint16_t bit = (uint16_t)(1u << a);

            if (!(bm & bit)) {
                continue;
            }
            s_heard_ms[a] = now;         /* alive regardless of which branch */
            if (!(protected_mask & bit)) {
                s_cover[a] = c;          /* a is covered by branch c */
            }
        }
        return;
    }
    if (c >= MESH_FIRST_NONROOT_ADDR && c <= MESH_ADDR_MAX) {
        mesh_note_relay(c, true);       /* refresh child + our relay status;
                                          * single-hop aggregate, always direct */
        /* Adopt the richer subtree bitmap -- except any bit a fresher,
         * directly-proven claim elsewhere still protects; a periodic
         * snapshot does not get to re-litigate that. */
        s_child_bm[c]    = (uint16_t)(bm & ~mesh_bm_protected_elsewhere(c, bm));
        s_child_bm_ms[c] = millis();
        /* Every other address c just vouched for is now exclusively
         * covered by c -- drop it from any other child's bitmap immediately. */
        mesh_child_bm_claim(c, bm, false);
    }
}

/* ======================================================================= */
/*  M7: standby root (passive observer)                                 */
/* ======================================================================= */

/* Per-tick liveness check for the standby.  Two independent ways to declare the
 * active root dead:
 *   - the application-ACK probe: a rootward frame we probed got no nodeward
 *     frame back to its origin within MESH_STANDBY_PROBE_MS -> a miss.  MESH_STANDBY_MISS_LIMIT
 *     misses in a row, spread over at least MESH_STANDBY_MIN_WINDOW_MS (so a
 *     reboot shorter than that window does not promote), is "dead".
 *   - the backstop: no frame from the root for MESH_STANDBY_BACKSTOP_MS (covers
 *     an idle network and a standby that boots into a dead one -- the clock runs
 *     from boot until the first root frame, because s_root_alive_ms starts
 *     there). */
static void mesh_standby_tick(uint32_t now)
{
    if (s_probe_active && (int32_t)(now - s_probe_deadline) >= 0) {
        s_probe_active = false;         /* expired unconfirmed: a miss */
        s_probe_miss++;
        if (s_probe_miss == 1) {
            s_probe_first_ms = now;
        }
        if (s_probe_miss >= MESH_STANDBY_MISS_LIMIT &&
            (uint32_t)(now - s_probe_first_ms) >= MESH_STANDBY_MIN_WINDOW_MS) {
            mesh_standby_takeover();
            return;
        }
    }
    if ((uint32_t)(now - s_root_alive_ms) >= MESH_STANDBY_BACKSTOP_MS) {
        mesh_standby_takeover();
    }
}

/* Promote the standby to root.  Clearing the standby role stops the observer
 * paths; mesh_set_root(true) gives us address 1 and -- via mesh_apply_role --
 * a fresh boot epoch, so every node sees the restart, re-adopts its address and
 * re-claims (the root's table is RAM-only).  mesh_state_clear() drops the
 * observer state and schedules the first beacon / ADDR_TABLE immediately, and
 * the save persists the promotion across a power-cycle. */
static void mesh_standby_takeover(void)
{
    s_cfg.flags &= (uint8_t)~MESH_FLAG_STANDBY;
    /* Force a fresh epoch even if this device was an active root earlier in the
     * power cycle (mesh_apply_role only bumps while s_boot_epoch is still 0), so
     * the nodes always see a change and re-claim. */
    s_boot_epoch = 0;
    mesh_set_root(true);
    mesh_state_clear();
    mesh_update_state();
    mesh_config_save();
}

/* ======================================================================= */
/*  M8: root conflict (lowest device id wins)                            */
/* ======================================================================= */

/* Total order on two device ids: -1 if a < b, +1 if a > b, 0 if equal.  Both
 * roots compute it identically, so exactly one steps down and the result is
 * stable -- no tie-break, no oscillation. */
static int mesh_devid_cmp(const uint8_t *a, const uint8_t *b)
{
    int c = memcmp(a, b, MESH_NODE_DEVICE_ID_LEN);
    return (c < 0) ? -1 : (c > 0) ? 1 : 0;
}

/* Advertise our identity so a rival root can compare device ids. */
static void mesh_root_announce_send(void)
{
    uint8_t own[MESH_NODE_DEVICE_ID_LEN];

    mesh_get_node_device_id(own);
    mesh_send_broadcast(MESH_TYPE_ROOT_ANNOUNCE, 1, own, sizeof(own));
}

/* A root with a lower device id exists: stand down and observe it.  We become
 * a standby (M7) -- silent, shadowing, and able to take over again if that root
 * later dies -- and arm its heartbeat (we have just heard a root). */
static void mesh_root_demote_to_standby(void)
{
    mesh_set_standby(true);             /* clears root + address, resets state */
    s_root_seen     = true;
    s_root_alive_ms = millis();
    mesh_config_save_deferred();        /* persist the role across a reboot      */
}

/* A rival asked "who is root?".  Lowest device id wins: if we are junior we
 * stand down; if we are senior we stop contending and answer. */
static void mesh_rx_root_query(const mesh_header_t *h, const uint8_t *payload, uint8_t plen)
{
    uint8_t own[MESH_NODE_DEVICE_ID_LEN];

    if (!mesh_is_root() || h->src != MESH_ROOT_ADDR ||
        plen < MESH_NODE_DEVICE_ID_LEN) {
        return;                         /* a query is for roots only */
    }
    mesh_get_node_device_id(own);
    if (mesh_devid_cmp(payload, own) < 0) {
        mesh_root_demote_to_standby();
        return;
    }
    s_root_serving   = true;          /* we are senior: assert and reply */
    s_contend_until_ms = 0;
    mesh_root_announce_send();
}

/* A rival stated its identity.  If it is senior, stand down; else it is the one
 * that yields (it will hear our announce / query in turn). */
static void mesh_rx_root_announce(const mesh_header_t *h, const uint8_t *payload, uint8_t plen)
{
    uint8_t own[MESH_NODE_DEVICE_ID_LEN];

    if (!mesh_is_root() || h->src != MESH_ROOT_ADDR ||
        plen < MESH_NODE_DEVICE_ID_LEN) {
        return;
    }
    mesh_get_node_device_id(own);
    if (mesh_devid_cmp(payload, own) < 0) {
        mesh_root_demote_to_standby();
    }
}

/* Tick for a root that has not yet proven it is alone: broadcast the query so
 * a rival answers, then assert if nothing senior turns up within the window. */
static void mesh_root_contend_tick(uint32_t now)
{
    uint8_t own[MESH_NODE_DEVICE_ID_LEN];

    if (s_contend_until_ms == 0) {      /* arm on the first tick */
        s_contend_until_ms = now + MESH_ROOT_QUERY_WINDOW_MS;
        /* Jitter the first query so two roots booting together do not answer
         * each other in lockstep. */
        s_contend_next_ms  = now + (mesh_rand() % MESH_ROOT_QUERY_RETRY_MS);
        return;
    }
    if ((int32_t)(now - s_contend_next_ms) >= 0) {
        mesh_get_node_device_id(own);
        mesh_send_broadcast(MESH_TYPE_ROOT_QUERY, 1, own, sizeof(own));
        s_contend_next_ms = now + MESH_ROOT_QUERY_RETRY_MS;
    }
    if ((int32_t)(now - s_contend_until_ms) >= 0) {
        s_root_serving   = true;      /* nobody senior answered: we are root */
        s_contend_until_ms = 0;
    }
}

uint16_t mesh_get_epoch(void)
{
    /* Report what is actually on the wire: the beacon carries 3 bits
     * (mesh_emit_beacon), so a node only ever holds those, while the root's
     * s_boot_epoch is the full 16-bit flash boot counter.  Reporting them
     * unmasked made a root and its own nodes disagree about the same epoch --
     * boot 9 showed as 9 on the root and 1 on every node -- which defeats the
     * point of a diagnostic whose whole use is comparing two units.  Mask
     * here only; s_boot_epoch stays full width internally, where
     * mesh_apply_role() uses 0 as its "unset" marker. */
    return (uint16_t)((mesh_is_root() ? s_boot_epoch : s_root_epoch) & 0x07);
}

uint8_t mesh_get_parent(void)
{
    return s_route.parent_addr;
}

uint8_t mesh_get_hops(void)
{
    return s_route.self_hops;
}

uint8_t mesh_get_path_cost(void)
{
    return s_route.self_cost;
}

int16_t mesh_get_demod_floor_x10(void)
{
    return mesh_route_snr_floor_x10(s_sf);
}

int16_t mesh_get_parent_snr_x10(void)
{
    const mesh_route_neighbor_t *p = mesh_neighbor_find(s_route.parent_addr);

    return (p != NULL) ? p->snr_x10 : 0;
}

static void mesh_handle_rx(const uint8_t *buf, uint16_t len, int16_t rssi,
                           int8_t snr, bool crc_ok)
{
    mesh_header_t h;
    const uint8_t *payload;
    uint8_t plen;

    /* Both bounds matter.  The lower one is the header itself; the upper one is
     * what every relay path downstream assumes: mesh_build_frame() memcpys the
     * payload into a MESH_MAX_FRAME stack buffer, and mesh_set_pending() into
     * one in .bss, neither of which checks.  The radio hands us whatever length
     * the PHY reported -- up to 255 bytes, and any frame on our channel and
     * syncword will do, a plain-P2P station's long message included --
     * so without this an oversized frame whose header happens to decode as a
     * relayable type overruns those buffers by up to ~190 bytes.  One gate at
     * the single entry point, rather than a check in each relay path. */
    if (len < MESH_HEADER_SIZE || len > MESH_MAX_FRAME) {
        return;
    }
    mesh_wire_decode(buf, &h);
    if (h.type >= MESH_TYPE_COUNT) {
        return;
    }
    s_rx_rssi = rssi;
    s_rx_snr  = snr;

    /* Gap since the previous frame of any type (good or bad), cached for
     * mesh_topo_diag_capture(): a malformed frame preceded by an unusually
     * short gap is the signature of two receptions landing close enough
     * together to suspect the continuous-RX buffer race rather than
     * ordinary noise. */
    {
        static uint32_t s_prev_rx_ms;
        uint32_t now_ms = millis();

        s_rx_gap_ms = (s_prev_rx_ms == 0) ? 0 : (uint32_t)(now_ms - s_prev_rx_ms);
        s_prev_rx_ms = now_ms;
    }

    /* A frame that failed the PHY CRC reaches us for exactly one reason: so the
     * host can run its own Reed-Solomon ECC over a data payload the hardware
     * would otherwise have thrown away.  Nothing about such a frame is
     * cryptographically trustworthy -- its header failed the same check its
     * payload did -- so delivery to our own host, below, still treats it that
     * way: it feeds no state (neighbour table, link cost, liveness, pendings)
     * beyond what the untrusted header already drives.
     *
     * Delivery still consults the untrusted header for addressing, because the
     * alternative is worse: handing the host every corrupt frame we overhear
     * would have each relay deliver copies of other nodes' punches.  A
     * mis-addressed frame therefore costs the host one failed ECC attempt,
     * which is the whole point of forwarding it in the first place.
     *
     * When the frame is not ours to deliver, it gets one more chance before
     * being dropped: a cheap plausibility filter (not a cryptographic one --
     * no hash is computed or checked here) on the header and payload shape.
     * A corrupted frame that happens to produce a plausible header (a known
     * neighbour as last_hop, in-range hops/src) and the right payload length
     * can still be relayed with corrupted content -- an accepted trade for
     * giving a frame corrupted two or more hops out a chance to recover,
     * instead of only ever getting ECC'd on its last hop. */
    if (!crc_ok) {
        bool for_us = (h.type == MESH_TYPE_DATA_ROOTWARD)
                          ? mesh_at_root()  /* root delivers, standby mirrors */
                          : (h.type == MESH_TYPE_DATA_NODEWARD &&
                             !mesh_is_standby() &&
                             h.dst == mesh_get_address());

        if (for_us) {
            mesh_deliver_to_host(buf + MESH_HEADER_SIZE,
                                 (uint8_t)(len - MESH_HEADER_SIZE),
                                 h.src, MESH_HOST_STATUS_CRC_ERROR);
        } else if (h.type == MESH_TYPE_DATA_ROOTWARD &&
                   h.dst == mesh_get_address() &&
                   h.hops > 1 && h.hops <= MESH_DEFAULT_TTL &&
                   h.src >= MESH_FIRST_NONROOT_ADDR && h.src <= MESH_ADDR_MAX &&
                   mesh_neighbor_find(h.last_hop) != NULL &&
                   s_route.parent_addr != MESH_ADDR_NONE &&
                   wiroc_payload_length_ok(buf + MESH_HEADER_SIZE,
                                           (uint8_t)(len - MESH_HEADER_SIZE), 0) &&
                   !mesh_dedup_check(MESH_TYPE_DATA_ROOTWARD, h.src, h.dst, h.seq)) {
            /* for_us == false here already guarantees !mesh_is_root() &&
             * !mesh_is_standby() (for_us = mesh_at_root() for this type). */
            uint8_t frame[MESH_MAX_FRAME];
            uint8_t flen = mesh_build_frame(frame, MESH_TYPE_DATA_ROOTWARD, h.src,
                                            s_route.parent_addr,
                                            (uint8_t)(h.hops - 1), h.seq,
                                            buf + MESH_HEADER_SIZE,
                                            (uint8_t)(len - MESH_HEADER_SIZE));
            if (mesh_send_frame(frame, flen)) {
                mesh_set_pending(MESH_PEND_UP, frame, flen, h.src, h.seq,
                                 s_route.parent_addr);
            }
        } else if (h.type == MESH_TYPE_DATA_NODEWARD &&
                   !mesh_is_root() && !mesh_is_standby() &&
                   h.src == MESH_ROOT_ADDR &&
                   h.hops <= MESH_DEFAULT_TTL &&
                   mesh_neighbor_find(h.last_hop) != NULL &&
                   (len - MESH_HEADER_SIZE) == WIROC_ACK_LEN) {
            uint8_t child = mesh_child_for(h.dst);
            uint8_t frame[MESH_MAX_FRAME];
            uint8_t flen;

            if (child != MESH_ADDR_NONE &&
                !mesh_dedup_check(MESH_TYPE_DATA_NODEWARD, h.src, h.dst, h.seq) &&
                mesh_relay_frame(&h, buf + MESH_HEADER_SIZE,
                                 (uint8_t)(len - MESH_HEADER_SIZE), frame, &flen) &&
                mesh_send_frame(frame, flen)) {
                mesh_set_pending(MESH_PEND_DOWN, frame, flen, h.src, h.seq, child);
            }
        }
        return;
    }
    s_rx_any++;
    s_last_type = h.type;
    if (h.type == MESH_TYPE_ADDR_ASSIGN) {
        s_rx_assign++;                  /* decoded off the air; dedup below */
    }

    /* Every decoded frame from a tracked neighbour is a link sample, so the
     * cost follows the link while it carries traffic; a beacon-only average
     * would take minutes to react.  Beacons feed it in their handler (which
     * also owns the entries and their pacing), and only existing entries are
     * refreshed here -- a data frame must not create a parent candidate. */
    if (h.type != MESH_TYPE_BEACON) {
        mesh_route_neighbor_t *n = mesh_neighbor_find(h.src);

        if (n != NULL) {
            mesh_note_link_quality(n, snr, rssi, millis());
        }
    }

    /* Root liveness bookkeeping: refresh the last-heard time for a node as
     * long as it sends anything (beacon, rootward frame, claim or liveness aggregate);
     * mesh_rx_alive additionally refreshes every bit of a child's aggregate. */
    if (mesh_is_root() && h.src >= MESH_FIRST_NONROOT_ADDR && h.src <= MESH_ADDR_MAX) {
        s_heard_ms[h.src] = millis();
        /* A rootward unicast addressed to us that arrives at the full TTL never
         * touched a relay, so its source is a direct child -- learn it the way a
         * relay does in mesh_note_relay(), instead of waiting up to
         * MESH_ALIVE_INTERVAL_MS for the next aggregate.  Otherwise the root's
         * child table is empty after a restart, mesh_send_nodeward arms a hop
         * ACK no direct child ever sends, and every nodeward frame goes out twice. */
        if (h.dst == mesh_get_address() && h.hops == MESH_DEFAULT_TTL &&
            (h.type == MESH_TYPE_DATA_ROOTWARD || h.type == MESH_TYPE_ADDR_CLAIM ||
             h.type == MESH_TYPE_TOPOLOGY)) {
            s_child_heard_ms[h.src] = millis();
        }
    }
    /* Standby root (M7): any frame from the root (beacon, nodeward frame, ACK,
     * table) refreshes the backstop heartbeat. */
    if (mesh_is_standby() && h.src == MESH_ROOT_ADDR) {
        s_root_alive_ms = millis();
        s_root_seen     = true;
    }

    payload = buf + MESH_HEADER_SIZE;
    plen    = (uint8_t)(len - MESH_HEADER_SIZE);

    /* Link ACK (checked before dedup): clear an in-flight frame when we hear it
     * carried on, or -- when it has no next hop left to be carried to --
     * explicitly acked by whoever terminates it.  Both directions ack alike (see
     * mesh_wire_ack_key); a pending is matched on the origin it is keyed to, so
     * a rootward frame's ACK can never clear a nodeward frame's pending or vice versa. */
    for (uint8_t slot = 0; slot < MESH_PEND_N; slot++) {
        mesh_pending_t *pend = &s_pending[slot];
        uint8_t ack_src, ack_seq;

        if (pend->active &&
            mesh_wire_ack_key(&h, payload, plen, mesh_get_address(), &ack_src, &ack_seq) &&
            ack_src == pend->src && ack_seq == pend->seq) {
            pend->active = false;
            /* A rootward-frame ack proves our parent itself just forwarded for us --
             * stronger liveness evidence than a beacon, and one beacons alone
             * can miss (they are unacknowledged, unlike this retried hop).
             * Refresh its staleness clock so a run of lost beacons on an
             * otherwise-working link does not drop a live parent. */
            if (slot == MESH_PEND_UP && s_route.parent_addr != MESH_ADDR_NONE) {
                mesh_route_neighbor_t *pn = mesh_neighbor_find(s_route.parent_addr);
                if (pn != NULL) {
                    pn->last_ms = millis();
                }
            }
        }
    }

    /* Dedup flooded frames on (src,seq).  JOIN_REQ carries src=0 (unassigned)
     * so it is keyed on a hash of its node device id instead; the link-local
     * types are never deduped (see mesh_type_is_link_local). */
    if (h.type == MESH_TYPE_JOIN_REQ) {
        if (plen < MESH_NODE_DEVICE_ID_LEN || mesh_dedup_check(h.type, mesh_node_device_id_hash8(payload), h.dst, h.seq)) {
            return;                     /* too short or duplicate */
        }
    } else if (!mesh_type_is_link_local(h.type)) {
        if (mesh_dedup_check(h.type, h.src, h.dst, h.seq)) {
            return;                     /* duplicate */
        }
    }

    /* A root that has not yet passed its solo check (M8) serves nothing: it
     * handles only the conflict handshake, so a booting root cannot hand out
     * addresses or relay while it is still undecided. */
    if (mesh_is_root() && !s_root_serving &&
        h.type != MESH_TYPE_ROOT_QUERY &&
        h.type != MESH_TYPE_ROOT_ANNOUNCE) {
        return;
    }

    /* A frame sourced from address 1 that we did not send (a node never hears
     * its own frames) proves a rival root exists.  A serving root answers a
     * rival's beacon with its identity (M8) so the two can compare and the
     * junior one stand down; a contending root waits for the handshake above. */
    if (mesh_is_root() && s_root_serving && h.src == MESH_ROOT_ADDR &&
        h.type == MESH_TYPE_BEACON) {
        mesh_root_announce_send();
    }

    /* A standby root (M7) is a silent shadow root, not a routing node: it
     * skips the join / neighbour / routing control types entirely and only
     * observes -- it delivers data and absorbs the rootward control frames that
     * reach the root (ADDR_ASSIGN / ADDR_CLAIM / ALIVE / TOPOLOGY, handled via
     * mesh_addressed_to_me / mesh_at_root inside the handlers). */
    if (mesh_is_standby() &&
        (h.type == MESH_TYPE_BEACON ||
         h.type == MESH_TYPE_JOIN_REQ ||
         h.type == MESH_TYPE_ADDR_TABLE ||
         h.type == MESH_TYPE_TRIGGER)) {
        return;
    }

    switch (h.type) {
    case MESH_TYPE_BEACON:        mesh_rx_beacon(&h, payload, plen);       break;
    case MESH_TYPE_JOIN_REQ:      mesh_rx_join_req(&h, payload, plen);     break;
    case MESH_TYPE_ADDR_ASSIGN:   mesh_rx_addr_assign(&h, payload, plen);  break;
    case MESH_TYPE_ADDR_TABLE:    mesh_rx_addr_table(&h, payload, plen);   break;
    case MESH_TYPE_DATA_ROOTWARD:   mesh_rx_data_rootward(&h, payload, plen);  break;
    case MESH_TYPE_DATA_NODEWARD: mesh_rx_data_nodeward(&h, payload, plen);break;
    case MESH_TYPE_LINK_ACK:      /* cleared the pending above; nothing else */ break;
    case MESH_TYPE_ADDR_CLAIM:    mesh_rx_addr_claim(&h, payload, plen);   break;
    case MESH_TYPE_ADDR_ALIVE:    mesh_rx_alive(&h, payload, plen);        break;
    case MESH_TYPE_TOPOLOGY:      mesh_rx_topology(&h, payload, plen);     break;
    case MESH_TYPE_ROOT_QUERY:  mesh_rx_root_query(&h, payload, plen);    break;
    case MESH_TYPE_ROOT_ANNOUNCE: mesh_rx_root_announce(&h, payload, plen);break;
    case MESH_TYPE_TRIGGER:       mesh_rx_trigger(&h, payload, plen);      break;
    default:                                                               break;
    }
}

/* ======================================================================= */
/*  Receive hand-off: SUBGHZ interrupt -> main loop                       */
/* ======================================================================= */

/* Everything above runs in timer (main-loop) context: the housekeeping tick,
 * the TX drains, the AT handlers.  The radio receive callback does not --
 * RadioOnDioIrq() calls RADIO_IRQ_PROCESS() -> RadioIrqProcess() -> OnRxDone()
 * inline, and OnRxDone() invokes the P2P receive callback directly, so it runs
 * in the SUBGHZ interrupt.  Parsing a frame there meant the ISR and the main
 * loop mutated the same state with nothing between them: s_neigh, s_route,
 * s_pending, s_txq, s_dedup, s_child_*, s_topo_*, the beacon and claim timers,
 * the sequence counters, the allocator table -- effectively every variable in
 * the module.  Guarding each one would have meant wrapping almost every
 * function in a critical section, and the long interrupts-off windows that
 * implies (the eviction sweep, for one) cost received frames.
 *
 * So the frame is copied here and parsed later instead, which removes the
 * second context rather than synchronising it.  The queue is a true
 * single-producer / single-consumer ring -- only the ISR writes `tail`, only
 * the drain writes `head` -- so byte-wide volatile loads and stores make it
 * safe with no critical section at all.  (The transmit queue cannot use the
 * same trick: both contexts enqueue to it.)
 *
 * Only start() is called on the timer, never stop() first: UTIL_TIMER_Start()
 * is a no-op on an already-running timer, so a second frame arriving before
 * the drain fires simply rides along on the pending one -- the drain empties
 * the whole ring.  Stopping first would risk cancelling a drain that was
 * already scheduled and stranding a frame until the next one arrived, which is
 * also why this must not be routed through custom_at.cpp's arm_one_shot().
 *
 * The ring is deliberately not cleared by mesh_state_clear(): clearing it
 * would mean writing `head` from a path the ISR can reach
 * (mesh_root_demote_to_standby -> mesh_set_standby), breaking the
 * single-writer rule for the sake of discarding a frame at most a millisecond
 * old. */

typedef struct {
    uint8_t  buf[MESH_MAX_FRAME];
    uint8_t  len;
    int16_t  rssi;
    int8_t   snr;
    bool     crc_ok;
} mesh_rx_slot_t;

static mesh_rx_slot_t s_rxq[MESH_RX_QUEUE_SIZE];
/* volatile because the two contexts observe each other's index through them;
 * byte-wide, so each load and store is atomic on this core and no critical
 * section is needed on top. */
static volatile uint8_t s_rxq_head;     /* written by the drain only */
static volatile uint8_t s_rxq_tail;     /* written by the ISR only   */
/* Frames dropped because the ring was full.  Not surfaced by ATC+MESHSTATE
 * yet -- adding a counter field there collides with the in-flight diagnostic
 * work on that command; wire it up once that lands. */
static uint16_t s_rx_drop;

bool mesh_rx_post(const uint8_t *buf, uint16_t len, int16_t rssi, int8_t snr,
                  bool crc_ok)
{
    uint8_t next = (uint8_t)((s_rxq_tail + 1) % MESH_RX_QUEUE_SIZE);
    mesh_rx_slot_t *slot;

    /* Bound the length before the copy, not after: the slot is MESH_MAX_FRAME
     * and the radio reports whatever the PHY received.  mesh_handle_rx()
     * checks the same bounds again -- it costs nothing and keeps that function
     * correct on its own terms. */
    if (len < MESH_HEADER_SIZE || len > MESH_MAX_FRAME) {
        return false;
    }
    if (next == s_rxq_head) {
        s_rx_drop++;
        return false;                   /* ring full: drop the newest frame */
    }

    slot = &s_rxq[s_rxq_tail];
    memcpy(slot->buf, buf, len);
    slot->len    = (uint8_t)len;
    slot->rssi   = rssi;
    slot->snr    = snr;
    slot->crc_ok = crc_ok;

    /* Publish the slot only once it is fully written. */
    s_rxq_tail = next;

    (void)api.system.timer.start(RAK_TIMER_1, MESH_RX_DRAIN_MS, NULL);
    return true;
}

static void mesh_rx_drain_cb(void *)
{
    while (s_rxq_head != s_rxq_tail) {
        mesh_rx_slot_t *slot = &s_rxq[s_rxq_head];

        mesh_handle_rx(slot->buf, slot->len, slot->rssi, slot->snr,
                       slot->crc_ok);
        /* Release the slot only after the handler is done with it, so a frame
         * arriving mid-parse cannot overwrite the one being parsed. */
        s_rxq_head = (uint8_t)((s_rxq_head + 1) % MESH_RX_QUEUE_SIZE);
    }
}
