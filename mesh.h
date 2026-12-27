/*
 * mesh.h
 *
 *  LoRa mesh mode for WiRocRAK3172.
 *
 *  Convergecast tree rooted at a single root (gateway). 4-bit addresses are
 *  assigned by the root; all nodes route their messages toward the root.
 *
 *  The flash-persisted configuration holds mesh enabled / role / own address
 *  and the host-provisioned 6-byte device id; the accessors here are used
 *  by the custom AT commands.
 */

#ifndef INC_MESH_H_
#define INC_MESH_H_

#include <stdint.h>
#include <stdbool.h>
#include "mesh_wire.h"

/* --- Address space (4 bits, values 0..15) ------------------------------- */
#define MESH_ADDR_BITS          4
#define MESH_ADDR_MASK          0x0F
#define MESH_ADDR_MAX           0x0F

#define MESH_ADDR_NONE          0x00    /* unassigned / "default: send to root" */
#define MESH_ROOT_ADDR          0x01    /* well-known root (gateway) address    */
#define MESH_FIRST_NONROOT_ADDR 0x02    /* first auto-assigned non-root address */
#define MESH_MAX_NONROOT_NODES  (MESH_ADDR_MAX - MESH_FIRST_NONROOT_ADDR + 1) /* 14 */

/* Broadcast is expressed as a message type, not as an address. */

/* Node device id length (bytes). Provisioned by the host from the host's own
 * Bluetooth address, so it is unique per node, and persisted in flash; it rides
 * only the JOIN/ASSIGN/CLAIM control frames, never the data frames. */
#define MESH_NODE_DEVICE_ID_LEN          6

/* --- Join / allocator state --------------------------------------------- */
/* Join FSM (see "Join / address assignment" in the design). */
typedef enum {
    MESH_STATE_UNASSIGNED = 0,  /* mesh disabled                                   */
    MESH_STATE_JOINING,         /* enabled, no address yet: broadcasting JOIN_REQ  */
    MESH_STATE_JOINED           /* has an address (or is the root)               */
} mesh_state_t;

/* --- Persistent (flash) configuration ----------------------------------- */
/* User flash partition: offset + length must stay below 0x7800 on STM32WLE. */
#define MESH_FLASH_OFFSET       0x0100
#define MESH_FLASH_MAGIC        0xA5
#define MESH_FLASH_VERSION      0x03

/* --- Lifecycle ---------------------------------------------------------- */
/* Load persisted config (or defaults: disabled, not root, unassigned). */
bool mesh_init(void);

/* --- Configuration accessors -------------------------------------------- */
bool    mesh_is_enabled(void);
void    mesh_set_enabled(bool enabled);

bool    mesh_is_root(void);
void    mesh_set_root(bool root);

/* A standby root is a passive observer (see "M7 standby root" below).  It is
 * mutually exclusive with the root role: setting one clears the other. */
bool    mesh_is_standby(void);
void    mesh_set_standby(bool standby);

uint8_t mesh_get_address(void);
void    mesh_set_address(uint8_t address);

/* Node device id (MESH_NODE_DEVICE_ID_LEN bytes), provisioned by the host from
 * its Bluetooth address.  A device without one never starts the mesh / never joins. */
bool    mesh_has_node_device_id(void);
void    mesh_set_node_device_id(const uint8_t *device_id);   /* NULL clears it */
void    mesh_get_node_device_id(uint8_t out[MESH_NODE_DEVICE_ID_LEN]);

/* Full 6-byte device id for a mesh address, for ATC+REC / ATC+MESHTOPO to report
 * a node's origin.  Every node resolves its **own** address from its own device
 * id; the **root node** additionally resolves every other address from its
 * address <-> device-id map, and a **standby root** resolves the best-effort
 * shadow of that map it learns from overheard ADDR_ASSIGN / ADDR_CLAIM frames.
 * Returns false (leaving `out` untouched) for an address it cannot resolve, so
 * the caller emits six zero bytes. */
bool    mesh_lookup_device_id(uint8_t addr, uint8_t out[MESH_NODE_DEVICE_ID_LEN]);

/* Persist the current configuration to flash. */
bool    mesh_config_save(void);

/* --- M1 plumbing -------------------------------------------------------- */
#define MESH_TX_QUEUE_SIZE      8       /* queued outgoing mesh frames        */
/* Received frames waiting to be parsed in main-loop context (mesh_rx_post).
 * The drain runs ~1 ms after a frame lands, and the shortest mesh frame's
 * airtime on this narrowband datarate is tens of ms, so two frames cannot
 * arrive inside one drain latency; the depth is headroom for a main loop that
 * is busy in a long housekeeping tick, not for a burst. */
#define MESH_RX_QUEUE_SIZE      4
/* Delay before the queued frames are parsed.  The RTC backing UTIL_TIMER runs
 * at the full LSE rate on this part (RTC_N_PREDIV_S 15, AsynchPrediv 0: ~30 us
 * per tick) and its MIN_ALARM_DELAY is 3 ticks, so ~92 us is the floor and 1 ms
 * is honoured rather than clamped. */
#define MESH_RX_DRAIN_MS        1
#define MESH_MAX_FRAME          64      /* header + path + payload, in bytes  */
#define MESH_DEDUP_SIZE         32      /* (src,seq) duplicate cache depth    */
#define MESH_TIMER_PERIOD_MS    200     /* mesh housekeeping period           */

/* --- M2 join / address assignment --------------------------------------- */
#define MESH_JOIN_INTERVAL_MS   3000    /* initial JOIN_REQ period            */
/* NOT the JOIN_REQ ramp's own plateau -- that ramp (s_join_interval_ms) climbs
 * linearly from MESH_JOIN_INTERVAL_MS straight to MESH_RECLAIM_MAX_MS and
 * never reads this constant.  This is the starting interval a *different*
 * ramp restarts from instead: the routeless ADDR_CLAIM backoff
 * (s_reclaim_interval_ms), which doubles from here up to MESH_RECLAIM_MAX_MS
 * rather than repeating forever at this rate. */
#define MESH_JOIN_INTERVAL_MAX_MS 15000
#define MESH_TABLE_INTERVAL_MS  300000  /* root ADDR_TABLE backstop period   */
#define MESH_TABLE_DEBOUNCE_MS  500     /* coalesce table changes into a flood */
#define MESH_TABLE_MISS_LIMIT   3       /* misses before a node re-joins      */
/* A claim is unacked end to end (the root has no next hop to forward to and
 * sends no LINK_ACK for it), so an event-driven claim is repeated once after
 * this delay -- a drop at any hop is then covered without waiting for the
 * MESH_ALIVE_INTERVAL_MS backstop. */
#define MESH_CLAIM_REPEAT_MS    10000
/* Shared backoff ceiling for a node with nobody in range: both the JOIN_REQ
 * ramp (no address yet) and the routeless ADDR_CLAIM backoff (has an
 * address, no parent) climb past MESH_JOIN_INTERVAL_MAX_MS up to this cap
 * instead of repeating forever at that flat rate -- which, for ADDR_CLAIM,
 * would also keep re-triggering any in-range listener's beacon-acceleration
 * probe reaction forever. */
#define MESH_RECLAIM_MAX_MS     60000

/* --- M3 tree / rootward routing ------------------------------------------ */
#define MESH_BEACON_MAX_MS      90000   /* adaptive beacon back-off ceiling    */
/* A *leaf* -- a joined node that no other node routes through -- is on nobody's
 * path, so it only needs to advertise itself as a *potential* parent: it beacons
 * at LEAF_MULT x the normal back-off.  A node counts as a *relay* while a child
 * has recently declared itself to it (a rootward unicast -- DATA_ROOTWARD / claim --
 * addressed to it, a liveness aggregate, or a known child's beacon), which is
 * the only signal that another node has selected it as its parent. */
#define MESH_BEACON_LEAF_MULT   3       /* leaf beacon interval multiplier     */
/* The real worst-case gap between two beacons from ANY neighbour -- a leaf's,
 * not just a relay's.  Observed-gap tracking and the staleness bound both
 * need this, not MESH_BEACON_MAX_MS alone: capping either at the relay-only
 * ceiling makes a leaf's own, perfectly on-time (and then jittered) beacon
 * indistinguishable from a real loss, since its true period already runs up
 * to this multiple of that ceiling. */
#define MESH_BEACON_LEAF_MAX_MS (MESH_BEACON_MAX_MS * MESH_BEACON_LEAF_MULT)
#define MESH_RELAY_HOLD_MS      400000  /* "recently forwarded for a child"    */
/* How long a directly-proven path (data traffic's own last_hop, or a
 * child's own single-hop ADDR_ALIVE) outweighs that same aggregate's
 * reported bits about someone else's subtree, which would otherwise
 * reassign the same address.  Sized for a worst-case
 * MESH_DEFAULT_TTL-hop round trip with the per-hop MESH_LINK_RETRIES retry
 * -- generous headroom, not a derived bound; revisit if it ever proves too
 * short (a real nodeward-frame ack still misses its path) or too long (it visibly
 * delays a genuine re-parent settling in). */
#define MESH_DIRECT_CLAIM_HOLD_MS 15000
#define MESH_NEIGHBOR_MAX       8       /* tracked neighbours per node        */
#define MESH_DEFAULT_TTL        4       /* mesh-wide hop limit (max 4)        */
#define MESH_PARENT_HYSTERESIS  1       /* cost margin required to switch     */

/* Join state of this node (UNASSIGNED / JOINING / JOINED). */
mesh_state_t mesh_get_state(void);

/* True when the mesh can take a payload from the host: this is the root (it
 * delivers locally) or an attached node (address + parent).  False while the
 * node is still joining or has lost its parent. */
bool    mesh_is_attached(void);

/* Host-triggered: force an immediate address claim (already addressed) or
 * join request (not yet addressed) instead of waiting for the normal
 * event/backstop schedule. False when not applicable: root, standby, or
 * mesh not running. */
bool    mesh_request_claim(void);

/* Host-triggered: force an immediate topology report instead of waiting for
 * the next attach/parent-change event or the slow backstop. False when not
 * applicable: root, standby, no parent yet, or mesh not running. */
bool    mesh_request_topology_report(void);

/* Host-triggered: force an immediate beacon instead of waiting for the
 * adaptive schedule (which can be backed off as far as MESH_BEACON_MAX_MS).
 * Valid on the root too (it beacons every round). False when not
 * applicable: standby (never beacons), a non-root node with no
 * address/parent yet, or mesh not running. */
bool    mesh_request_beacon(void);

/* Action bits for mesh_request_all()'s mesh-wide flood (MESH_TYPE_TRIGGER). */
#define MESH_TRIGGER_BEACON      0x01
#define MESH_TRIGGER_CLAIM       0x02
#define MESH_TRIGGER_TOPOLOGY    0x04

/* Host-triggered: apply the requested MESH_TRIGGER_* action(s) (any
 * combination) to this node, then flood the request so every other attached
 * node applies them too -- the mesh-wide version of mesh_request_beacon() /
 * _claim() / _topology_report(). Each node silently skips whichever bits
 * don't apply to its own role/state, exactly as calling that action locally
 * already would. False when `mask` is empty or this node has no address to
 * flood under yet (and is not root). */
bool    mesh_request_all(uint8_t mask);

/* Number of addresses currently allocated by the root (diagnostics). */
uint8_t mesh_root_alloc_count(void);

/* Monotonic counter bumped on every real change to the root's allocation
 * table (diagnostics, reported by ATC+MESHSTATE). Two polls of MESHSTATE and
 * MESHTOPO taken moments apart can legitimately disagree on counts if the
 * table changed between them; a differing version number says that is why,
 * rather than looking like a bug. */
uint16_t mesh_root_alloc_version(void);

/* TEMP diagnostic: report the most recent JOIN_REQ / ADDR_CLAIM the root saw
 * for a device id not in its table -- type, src, payload length, device id,
 * last_hop, rssi, snr and age in ms.  False when none seen yet.  Remove once
 * the ghost source is found. */
bool mesh_unknown_devid_report(uint8_t *type, uint8_t *src, uint8_t *plen,
                               uint8_t devid[MESH_NODE_DEVICE_ID_LEN],
                               uint8_t *last_hop, int16_t *rssi, int8_t *snr,
                               uint32_t *age_ms);

/* Routing diagnostics. */
uint8_t mesh_get_parent(void);          /* current parent address (0 = none)  */
uint8_t mesh_get_hops(void);            /* hop-count to the root            */
uint8_t mesh_get_path_cost(void);       /* cost to the root                 */
uint8_t mesh_get_neighbor_count(void);  /* live neighbours                    */

/* The demodulation floor (0.1 dB units) for the currently active spreading
 * factor -- the reference the parent-link SNR below is a margin over. */
int16_t mesh_get_demod_floor_x10(void);

/* Smoothed SNR (0.1 dB units) of the link to the current parent -- the same
 * value mesh_route_link_cost() was last called with to produce the cost
 * reported above. 0 when there is no parent or no matching neighbour entry. */
int16_t mesh_get_parent_snr_x10(void);

/* Running control-plane share of the transmitted airtime since enable, in
 * percent (0..100).  Diagnostic for the narrowband (31.25 kHz) 10% budget. */
uint16_t mesh_get_overhead_pct(void);

/* Transmit/receive counters since enable (diagnostics, reported by
 * ATC+MESHSTATE).  They separate the three ways a frame can fail to arrive:
 * not transmitted (tx_busy), not heard (rx_assign), or heard but not adopted
 * (rx_assign - adopt). */
typedef struct {
    uint16_t tx_ok;         /* frames handed to the radio                  */
    uint16_t tx_busy;       /* refused: radio busy or LBT says busy         */
    uint16_t tx_assign;     /* ADDR_ASSIGN frames queued for transmission   */
    uint16_t rx_any;        /* frames decoded off the air                  */
    uint16_t rx_assign;     /* ADDR_ASSIGN frames decoded off the air       */
    uint16_t adopt;         /* ADDR_ASSIGN frames that assigned us an addr  */
    uint16_t tx_host;       /* host rootward frames handed to the radio     */
    uint16_t rx_downlink;   /* DATA_NODEWARD frames delivered to the host   */
    uint8_t  last_type;     /* wire type of the last decoded frame (0xFF none) */
} mesh_counters_t;

void mesh_get_counters(mesh_counters_t *out);

/* Enqueue a WiRoc payload toward the root (non-root) or to the local host
 * (root). Returns false when there is no route / the frame is too large. */
bool    mesh_send_rootward(const uint8_t *payload, uint8_t len);

/* --- M4 MAC / link reliability ------------------------------------------- */
#define MESH_LINK_RETRIES        1      /* retransmits before giving up       */

/* Implicit-ACK wait margin, on top of 2x the frame's own airtime: covers the
 * next hop's own fast-forward dispatch delay (MESH_TX_FAST_MS +
 * MESH_TX_FAST_JITTER_MS, up to 40 ms below) plus radio/ISR turnaround slack
 * -- not the MESH_TIMER_PERIOD_MS housekeeping tick, which this is
 * deliberately independent of. */
#define MESH_LINK_ACK_MARGIN_MS  100
/* Floor on the implicit-ACK wait so a very fast datarate still leaves the
 * next hop room to actually reply. */
#define MESH_LINK_ACK_MIN_MS     400

/* Channel access: no CAD (a blocking CAD inside psend would blow the host's
 * reply window); listen before talk is the RSSI check in lbt.h instead.  When
 * that check says busy -- or the radio refuses the frame -- a *queued* frame is
 * retried after a randomised backoff window that doubles per consecutive busy
 * attempt.  Host messages are not queued: they are tried once and the host owns
 * the backoff/resend. */
#define MESH_TX_BACKOFF_MIN_MS   40     /* smallest randomised window (ms)    */
#define MESH_TX_BACKOFF_MAX_MS   1280   /* ceiling of the doubling backoff    */

/* Fast forward path: a point-to-point frame (data, link-ack, claim, topology)
 * is drained by a one-shot timer a few ms after it is queued, rather than
 * waiting up to one MESH_TIMER_PERIOD_MS housekeeping tick.  This removes most
 * of the per-hop store-and-forward latency from the data path (see "Realistic
 * throughput" in the design).  A small random jitter keeps two nodes that heard
 * the same frame from keying up together.  Broadcasts / floods (dst = NONE)
 * stay on the periodic tick, whose distinct per-node phase spreads their
 * forwarders -- that decorrelation is worth more than the latency there. */
#define MESH_TX_FAST_MS          10     /* base delay before an immediate drain */
#define MESH_TX_FAST_JITTER_MS   30     /* random extra, decorrelates forwarders; ACKs skip it */

/* Root only: flood a payload down to a specific node (0 on failure).
 * `skip_lbt` bypasses the listen-before-talk gate -- used only for the
 * auto-ACK, whose reply would otherwise be suppressed by the residual RSSI of
 * the frame it is answering. */
bool    mesh_send_nodeward(uint8_t dst, const uint8_t *payload, uint8_t len, bool skip_lbt);

/* Derived per-hop ACK timeout (ms) for the current datarate: ~2x the airtime
 * of a maximum-length data frame. Reported by ATC+MESHSTATE. */
uint32_t mesh_get_link_ack_timeout_ms(void);

/* --- M5 recovery / robustness ------------------------------------------- */
#define MESH_BEACON_LEN          1      /* epoch[3] | cost[5]                 */
#define MESH_BEACON_FAST_MS      2000   /* beacon period while (re)attaching  */
#define MESH_BEACON_JITTER_PCT   25     /* random extra delay, % of interval  */
#define MESH_ALIVE_INTERVAL_MS   300000 /* relay liveness aggregate period    */
#define MESH_ALIVE_CHILD_HOLD_MS 610000 /* drop a silent child from our agg   */
#define MESH_EVICT_MS            610000 /* root frees a silent node's addr  */
#define MESH_RECOVER_MS          10000  /* root defers new allocs after boot*/
/* Node liveness monitor (a node at depth >= 2): re-claim if our parent's
 * liveness aggregate has not carried us for this long.  1.5x the aggregate
 * interval absorbs normal jitter while still beating the 610 s eviction
 * window (a full missed aggregate is not distinguishable from a lost parent at
 * this cadence, and a stray re-claim is harmless and rate-limited). */
#define MESH_MONITOR_TIMEOUT_MS  (MESH_ALIVE_INTERVAL_MS + \
                                  MESH_ALIVE_INTERVAL_MS / 2)

/* --- M6 topology map ---------------------------------------------------- */
#define MESH_TOPO_INTERVAL_MS   300000  /* topology-report backstop period     */
#define MESH_TOPO_HOLD_MS       900000  /* drop a node's map row when this old */
#define MESH_TOPO_FORCE_NOTIFY_MS  20000 /* IRQ on every TOPOLOGY after a mesh-wide trigger, sent or received */
#define MESH_TOPO_MAX_NEIGH     MESH_NEIGHBOR_MAX

/* Bytes a TOPOLOGY payload's neighbour-list portion occupies for `n`
 * entries, each packed as 3 nibbles (addr, raw cost, effective cost) --
 * see mesh_topo_pack_entry()/mesh_topo_unpack_entry() in mesh.cpp, the only
 * place the 1.5-byte-per-entry layout itself is defined. Usable at compile
 * time (array sizing) and wrapped by the runtime mesh_topo_entry_bytes()
 * for a variable count, so there is exactly one formula. */
#define MESH_TOPO_ENTRY_BYTES(n)   (((n) * 3 + 1) / 2)

/* One row of the topology map: a node, its reported parent, the neighbours
 * it reported hearing with their link costs (0 = none) -- both the raw cost
 * (that neighbour's own forward measurement) and the effective cost
 * (worse of forward/reverse, what is actually used for routing; see
 * mesh_route_effective_cost()) -- and how long ago this row was last
 * refreshed (0 for our own row, always live; UINT32_MAX when the address is
 * merely allocated and has never reported in at all). */
typedef struct {
    uint8_t  addr;
    uint8_t  parent;
    uint8_t  count;
    uint8_t  neighbor[MESH_TOPO_MAX_NEIGH + 1];  /* +1: parent may not be listed */
    uint8_t  cost[MESH_TOPO_MAX_NEIGH + 1];      /* effective */
    uint8_t  raw_cost[MESH_TOPO_MAX_NEIGH + 1];  /* raw (forward-only)        */
    uint32_t age_ms;
} mesh_topo_row_t;

/* Topology map: number of rows available and the row at `index` (0-based).
 * Returns false when `index` is out of range.  Every node serves what it knows:
 * its own row (live from the neighbour table) plus a row for each descendant
 * whose report it has passed rootward -- the root node, being the root, sees
 * every report and so covers the whole network; any other node sees only the
 * part of the tree it is on the path for.  Rows age out after MESH_TOPO_HOLD_MS. */
uint8_t mesh_topo_row_count(void);
bool    mesh_topo_row(uint8_t index, mesh_topo_row_t *out);

/* A topology frame that failed to parse cleanly, captured for
 * ATC+MESHTOPODIAG?.  The received length (`plen`) disagrees with the
 * in-payload neighbour count (`count`), or a link cost sits outside what
 * mesh_route_link_cost() can return (0..6, or MESH_LINK_COST_WORST) -- neither
 * of which a well-behaved sender can produce, so the length or bytes arrived
 * corrupted.  `payload` holds the raw
 * received bytes (`payload_len` of them).  `rssi`/`snr` are this frame's own
 * radio metrics and `gap_ms` is how long since the previous frame of any
 * type -- together they let the host tell weak-signal noise apart from two
 * receptions landing close enough together to suspect the continuous-RX
 * buffer race (0 = no previous frame seen yet since boot). */
typedef struct {
    uint8_t  src;
    uint8_t  plen;
    uint8_t  count;
    uint8_t  payload[2 + MESH_TOPO_ENTRY_BYTES(MESH_TOPO_MAX_NEIGH)];
    uint8_t  payload_len;
    int16_t  rssi;
    int8_t   snr;
    uint32_t gap_ms;
} mesh_topo_diag_t;

/* Copy out the last captured bad topology frame and clear it.  Returns false
 * when none has been captured since the previous take. */
bool mesh_topo_diag_take(mesh_topo_diag_t *out);

/* Auto-ACK diagnostic: the last DATA_ROOTWARD ack attempt's punch origin and why
 * the ack was not sent (0 = ack sent, 1 = wiroc_ack_requested() false,
 * 2 = dst < 2, 3 = LBT busy, 4 = psend refused).  Clears on take; returns
 * false when no ack attempt has been seen since the previous take. */
bool mesh_ack_diag_take(uint8_t *src, uint8_t *reason);

/* --- M7 standby root -------------------------------------------------- */
/* A standby root is a "shadow root" placed within earshot of the active
 * root and of the root's direct children.  It transmits nothing -- every
 * transmit path funnels through a single silence gate -- but otherwise mirrors
 * the root: it absorbs the rootward control frames that reach the root on
 * their final hop (ADDR_ASSIGN / ADDR_CLAIM / ADDR_ALIVE / TOPOLOGY) to shadow
 * the root's address <-> device-id map and topology, and it mirrors the rootward
 * payloads it overhears to its host (ATC+REC) exactly as the root delivers the
 * rootward frames it receives.  If the root stops answering it promotes itself to
 * root (address 1, fresh boot epoch), after which the nodes re-claim and
 * rebuild the tree.
 *
 * Liveness is probed on the application-layer ACK only.  After overhearing a
 * rootward frame the standby expects a DATA_NODEWARD addressed back to that
 * rootward frame's origin within MESH_STANDBY_PROBE_MS; a LINK_ACK does not
 * count (a direct child of the root gets none).  That ack is normally sent by
 * the root's own firmware (mesh_rx_data_rootward's auto-ack, independent of
 * its host), so this probe reflects the root's mesh firmware being alive, not
 * its host -- a hung host is not caught by this alone.  Only rootward frames
 * heard at >= MESH_STANDBY_MIN_SNR are probed, one probe is in flight at a
 * time (so a node's two quick rootward frames are not two independent
 * trials), and the misses must span MESH_STANDBY_MIN_WINDOW_MS
 * (longer than a normal reboot) before the takeover fires.  Any frame from the
 * root refreshes the backstop; MESH_STANDBY_BACKSTOP_MS of silence also
 * promotes (this covers an idle network and a standby booting into a dead one). */
#define MESH_STANDBY_PROBE_MS        5000    /* wait for the app ACK after a rootward frame */
#define MESH_STANDBY_MISS_LIMIT      2       /* consecutive unacked rootward frames -> dead */
#define MESH_STANDBY_MIN_WINDOW_MS   70000   /* misses must span at least this long  */
#define MESH_STANDBY_BACKSTOP_MS     270000  /* no root frame -> dead (3x beacon)  */
#define MESH_STANDBY_MIN_SNR         (-6)    /* only probe rootward frames heard at
                                              * least this well (dB) */

/* --- M8 root conflict (lowest device id wins) ------------------------- */
/* A root that (re)boots does not serve immediately: it broadcasts a
 * ROOT_QUERY carrying its device id and listens for MESH_ROOT_QUERY_WINDOW_MS
 * for a rival root.  A rival answers with ROOT_ANNOUNCE (its id), or stands
 * down if it is junior (higher id).  "Lowest device id wins" is a total order
 * every node computes identically, so exactly one root survives and no
 * tie-break is needed -- this turns the old "two roots coexist until a manual
 * fix" split-brain into an automatic, bounded resolution. */
#define MESH_ROOT_QUERY_WINDOW_MS  1000   /* booting root listens this long  */
#define MESH_ROOT_QUERY_RETRY_MS   300    /* ... re-broadcasting the query every */
                                            /*     this long while contending     */

/* Root boot epoch last heard (0 while unknown). */
uint16_t mesh_get_epoch(void);

/* Bit in a delivered message's Status byte marking a payload whose PHY CRC
 * failed: the bytes are unverified and only worth the host's own ECC attempt.
 * (0x80 in the same byte means the module already sent the application ACK.)
 * The host masks the bits it knows, so this is additive. */
#define MESH_HOST_STATUS_CRC_ERROR  0x40

/* Hand an incoming mesh frame to the mesh (already gated on mesh_is_enabled()
 * by the caller).  Safe to call from the SUBGHZ interrupt, and that is the
 * point: it only copies the frame into a short queue and schedules the drain,
 * so all of the actual parsing -- M1 validate + dedup, M2 join/assign/table,
 * M3 beacon + rootward routing, M4 link reliability + implicit link-ACK retries, M5 epoch/claim
 * recovery -- happens afterwards in timer (main-loop) context, where the rest
 * of the mesh already runs.  That is what keeps the module's state single
 * threaded; see the comment on mesh_rx_post() in the implementation.
 *
 * `crc_ok` false means the PHY CRC failed and only the raw payload of a data
 * frame addressed to us is passed to the host -- see the comment above
 * mesh_handle_rx() in the implementation for why such a frame feeds no state
 * and is never relayed.
 *
 * Returns false when the queue was full and the frame was dropped. */
bool    mesh_rx_post(const uint8_t *buf, uint16_t len, int16_t rssi, int8_t snr,
                     bool crc_ok);

/* Enqueue a fully-built mesh frame for transmission (drained by the timer). */
bool    mesh_send_frame(const uint8_t *frame, uint8_t len);

/* Number of frames currently queued for transmission (diagnostics). */
uint8_t mesh_tx_queue_count(void);

#endif /* INC_MESH_H_ */
