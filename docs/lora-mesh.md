# LoRa mesh mode

WiRocRAK3172 normally runs as a **P2P** LoRa modem driven by the WiRoc host over
AT commands: every node broadcasts, and a node only reaches the host if it is in
direct radio range. This document describes the optional **mesh mode**, which adds
automatic multi-hop routing so that distant nodes can still reach the gateway.

Mesh mode is **opt-in** and off by default: with it disabled the firmware behaves
exactly as before (P2P mode), so existing deployments are unaffected.

## Model

* **Exactly one root node** (gateway), designated by configuration -- there is no
  election. The root node is the network's sink: the only node that feeds
  **rootward frames** to its host. (A node that is the target of a nodeward
  frame feeds that payload to its host too, and a standby root mirrors the
  rootward frames it overhears.)
* **4-bit addresses (0-15)** assigned automatically by the root node; the root node
  itself always owns address `1`, all other nodes use `2`-`15` (14 nodes max).
* **Convergecast** routing: every node forwards toward the root node, multi-hop
  (up to `4` hops).
* Each node has a **host-provisioned 6-byte node device id** used to claim an
  address; a node with no node device id never starts the mesh.
* The root node can send a payload **down** to a specific node (needed for
  application-layer ACKs).

```
            (root node, addr 1)
                 /        \
        (addr 4)      (addr 5)
             |
        (addr 7)   <-- out of the root node's range: reaches it via addr 4
```

## Enabling

| Command | Meaning |
|---------|---------|
| `ATC+MESH=<0\|1>` | Enable / disable mesh mode (persisted). `ATC+MESH?` reads it. |
| `ATC+ACTIVEROOT=<0\|1>` | Designate this node as the active root node / gateway (persisted). `ATC+ACTIVEROOT?` reads it. |
| `ATC+STANDBYROOT=<0\|1>` | Designate this node as a passive standby root (persisted). `ATC+STANDBYROOT?` reads it. |
| `ATC+MESHNODEDEVICEID=<12 hex>` | Set the 6-byte node device id (persisted). `ATC+MESHNODEDEVICEID?` reads it back. |
| `ATC+LBT=<dBm\|0>[:<delta_min>]` | Listen-before-talk RSSI threshold (persisted). The channel is busy when the sampled RSSI reads above this (negative) value; `0` selects the adaptive threshold, which starts from the noise floor measured at boot and then steps inside `[noise + delta_min, -70 dBm]`. `delta_min` (1..40 dB, default 3, persisted) is how close it may come to the floor. `ATC+LBT?` returns `<threshold>:<instantaneous RSSI>:<noise floor>:<delta_min>`. |
| `ATC+MESHSTATE=?` | Diagnostics (see below). |
| `ATC+MESHTOPO=?` | Dump the topology map this node knows, one line with rows separated by `\|` (see below). |
| `ATC+MESHTOPODIAG=?` | **(temporary)** Read back the last topology frame that arrived malformed -- a length/count mismatch or an out-of-range link cost -- as `<src>:<plen>:<count>:<rssi>:<snr>:<gap_ms>:<raw payload hex>`; `gap_ms` is how long since the previous frame of any type arrived (0 = none since boot). Empty when none since the last read. |
| `ATC+MESHACKDIAG=?` | **(temporary)** Read back why the last `DATA_ROOTWARD` auto-ACK was or was not sent, as `<src>:<reason>` (`0` = ack sent, `1` = `wiroc_ack_requested()` false, `2` = `dst < 2`, `3` = LBT busy, `4` = `psend` refused); empty when none since the last read. |
| `ATC+MESHBEACON[=meshwide]` | Force an immediate beacon instead of waiting for the adaptive schedule (which can back off as far as `MESH_BEACON_MAX_MS`). Valid on the root node too; `AT_PARAM_ERROR` when not applicable (standby, a non-root node with no address/parent yet, or mesh not running). With `=meshwide`, every other attached node is asked to do the same (flooded; see `TRIGGER` below). |
| `ATC+MESHCLAIM[=meshwide]` | Force an immediate address claim (already addressed) or join request (not yet addressed) instead of waiting for the normal event/backstop schedule. `AT_PARAM_ERROR` when not applicable (root/standby, or mesh not running). `=meshwide` floods the same request to every other attached node. |
| `ATC+MESHTOPOSEND[=meshwide]` | Force an immediate topology report instead of waiting for the next attach/parent-change event or the slow backstop. `AT_PARAM_ERROR` when not applicable (root/standby, no parent yet, or mesh not running). With `=meshwide`, every other attached node is asked to do the same, and every node -- including this one -- asserts `LORA_IRQ` on every `TOPOLOGY` report it absorbs for the next `MESH_TOPO_FORCE_NOTIFY_MS` (20 s), so the refresh is visibly confirmed on `ATC+MESHTOPO` even where nothing actually changed. |
| `ATC+P2PM=<runcfg>:...,[:<mesh>:<root>:<standby>:<deviceid>]` | Mesh-aware P2P config: mesh flags and node device id as trailing params. |
| `ATC+P2P=<...>` | Original P2P config command, kept for old hosts (see below). |
| `ATC+FWVERSION=?` | Report this WiRocRAK3172 build's own firmware version (`WIROC_FW_VERSION`, `app.h`), bumped on any change to this firmware at all, not just a host-visible one. Distinct from `api.system.firmwareVer.get()` (the underlying RUI3 SDK/base build, reported by `ATC+STATUS`), which does not change when this repo's own firmware does -- a host comparing both can tell a build change from an SDK change. |

> **`ATC+P2P` vs `ATC+P2PM`.** The mesh-aware config command is `ATC+P2PM`, whose
> layout is **not** compatible with the original `ATC+P2P` (it adds a mandatory
> leading runtime selector and an optional mesh tail). The original `ATC+P2P`
> command is still registered for pre-mesh hosts; it has the original layout and
> **forces mesh mode off** (persisted), so `ATC+SEND`/`ATC+REC` keep their plain
> P2P semantics. Old hosts therefore cannot enable the mesh or supply a node
> device id, and using `ATC+P2P` on a mesh-configured device disables the mesh.

A device only joins the network once mesh mode is enabled **and** it has a node
device id and it is not the root node. A node with **no node device id** neither
beacons nor joins (the mesh does not start). Enabling/disabling takes effect
immediately (no reboot required).

**Node device id.** The node device id is a 6-byte (12 hex chars) identifier
provisioned by the host from the host's own Bluetooth address, so it is unique
per node. It rides only the `JOIN_REQ` / `ADDR_ASSIGN` / `ADDR_CLAIM` control
frames, never the data frames.

**`ATC+P2PM` layout.** The runtime-config selector is the **first parameter and
is mandatory**; the 12 radio parameters follow, then the optional mesh tail.
`ATC+P2PM=?` returns the same layout -- its first field is the active selector --
so the query output can be fed straight back as a set command.

| argc | params |
|------|--------|
| 13 | `<runcfg>` + 12 radio params |
| 17 | `<runcfg>` + 12 radio params + `<mesh>:<root>:<standby>:<deviceid>` |

with fields:

* `<runcfg>` -- runtime-config selector, a single digit at `argv[0]`: `0` = use the
  flash-stored config, `1` = use the runtime config.
* 12 radio params -- unchanged from `ATC+P2P`.
* `<mesh>` -- mesh enable flag (`0`/`1`).
* `<root>` -- active root node / gateway flag (`0`/`1`).
* `<standby>` -- passive standby root flag (`0`/`1`).
* `<deviceid>` -- 6-byte node device id (12 hex chars); the **last** parameter.

`<root>` and `<standby>` are **mutually exclusive** (sending both as 1 is rejected
with `AT_PARAM_ERROR`). Any other argument count is rejected. (Mesh can also be
enabled and its roles/id set with the standalone `ATC+MESH` / `ATC+ACTIVEROOT` /
`ATC+STANDBYROOT` / `ATC+MESHNODEDEVICEID` commands, which is how a node changes
one field without resending the whole P2P config.)

`ATC+MESHSTATE=?` returns

```
MESHSTATE=<enabled>:<is root>:<own addr>:<txq>:<state>:<alloc>:<alloc ver>:<parent addr>:<hops>:<path cost>:<demod floor x10>:<parent snr x10>:<neighbour-count>:<epoch>:<overhead%>:<ackms>:<standby>:<tx ok>:<tx busy>:<tx assign>:<rx any>:<rx assign>:<adopt>:<tx host>:<rx downlink>:<last type>:<btaddr>:<unk type>:<unk src>:<unk plen>:<unk btaddr>:<unk last_hop>:<unk rssi>:<unk snr>:<unk age ms>
```

with fields:

* `<enabled>` -- `1` when mesh mode is on.
* `<is root>` -- `1` on the gateway.
* `<own addr>` -- this node's mesh address (`0` = unassigned).
* `<txq>` -- mesh **transmit-queue depth**: module-generated frames still queued for
  the radio, `0..8` (`0` = idle; `8` = full, so new frames are dropped).
* `<state>` -- `0`=unassigned, `1`=joining, `2`=joined.
* `<alloc>` -- number of addresses the root node has handed out.
* `<alloc ver>` -- bumped on every real change to the root node's allocation
  table. Two polls of `MESHSTATE` and `MESHTOPO` taken moments apart can
  legitimately disagree on counts if the table changed between them; a differing
  version says that is why, rather than looking like a bug.
* `<parent addr>` -- current next hop (`0`=none).
* `<hops>` / `<path cost>` -- route to the root node.
* `<demod floor x10>` -- LoRa demodulation floor for the active spreading factor,
  0.1 dB units (negative) -- the reference `<parent snr x10>` is a margin over
  (see `mesh_route_link_cost()`, *Routing and the link-quality metric*).
* `<parent snr x10>` -- smoothed SNR of the link to the current parent, 0.1 dB
  units -- the value `<path cost>` was last computed from; `0` when there is no
  parent.
* `<neighbour-count>` -- live neighbour count.
* `<epoch>` -- root node's **boot number** (a counter the root node increments on
  every boot; only its low 3 bits are advertised, see *Recovery*) as last seen by this node.
* `<overhead%>` -- control-plane share of the airtime this node has transmitted,
  `0`-`100` (beacons, liveness, table floods, claims and link ACKs vs. data
  frames). `100` means it has sent no data frames at all, which is the normal
  reading on an idle node.
* `<ackms>` -- derived per-hop ACK timeout for the current datarate.
* `<standby>` -- `1` when this node is a passive standby root (see *Standby root* below).
* **Counters since the mesh was last enabled.** They separate the three ways a
  frame can silently fail to arrive -- never transmitted, never heard, or heard
  and then not adopted:
  * `<tx ok>` / `<tx busy>` -- frames handed to the radio / refused by it (radio
    busy, or listen-before-talk said busy).
  * `<tx assign>` -- `ADDR_ASSIGN` frames queued for transmission (root node).
  * `<rx any>` / `<rx assign>` -- frames decoded off the air / of those, how many
    were `ADDR_ASSIGN`.
  * `<adopt>` -- `ADDR_ASSIGN` frames that assigned **us** an address.
  * `<tx host>` -- host rootward frames handed to the radio.
  * `<rx downlink>` -- `DATA_NODEWARD` frames delivered to this host.
  * `<last type>` -- wire type of the last decoded frame (`255` = none yet).
* `<btaddr>` -- this node's own 6-byte node device id (12 hex chars), so a
  `MESHSTATE` poll self-identifies without a second command.
* **`<unk ...>` -- temporary diagnostic.** The most recent `JOIN_REQ` /
  `ADDR_CLAIM` the root node saw carrying a device id that is **not** in its
  table, as `<unk type>:<unk src>:<unk plen>:<unk btaddr>:<unk last_hop>:<unk
  rssi>:<unk snr>:<unk age ms>` -- wire type, header `src`, received payload
  length, the device id itself, the `last_hop` that handed it over, its RSSI/SNR,
  and how long ago in ms. All zeros (with a zero `btaddr`) when none has been
  seen. It exists to identify which node is emitting a corrupted device id and
  **will be removed** once that is found, so do not build a host on it.

`ATC+MESHTOPO=?` returns the topology map **this node** knows, as a single line
with one entry per known node, entries separated by `|`:

```
ATC+MESHTOPO=<node addr>:<parent addr>:<btaddr>:<age ms>[:<neighbour addr>=<effective cost>/<raw cost>,...]|<node addr>:<parent addr>:<btaddr>:<age ms>[:...]|...
```

with fields:

* `<node addr>` -- the node the entry describes (the device's own address for its own
  row, a descendant's for a row it passed rootward).
* `<parent addr>` -- that node's parent address (`0` = none).
* `<btaddr>` -- that node's full 48-bit device id (12 hex chars, MSB first): a node
  always resolves its own, and the **root node** resolves every address from its
  address <-> device-id map, so on any other node only its own row carries a non-zero `btaddr`.
* `<age ms>` -- how long ago this row was last refreshed by a claim, topology
  report or beacon depth-match; `0` for the node's own row (always live);
  `4294967295` (`UINT32_MAX`) for an address that is allocated but has never
  reported in.
* trailing list -- the neighbours this node hears, each as
  `<neighbour addr>=<effective cost>/<raw cost>` (omitted when none).
  `<effective cost>` is `max(link_cost, reverse_cost)` -- what is actually
  used for routing; `<raw cost>` is this node's own one-directional
  (forward) measurement alone, included for diagnosing asymmetric links
  (see *Routing and the link-quality metric*).

A node serves its **own** row (live from its neighbour table) once it has an
address -- the root always does, and any other node only once it has attached
to the tree -- plus a row for each **descendant** whose report it has passed
rootward, so the root node -- being the root -- covers the whole network while
any other node sees only the part of the tree it is on the path for. A node
with no address yet and no descendants to report knows no rows and returns the
empty reply `ATC+MESHTOPO=`. On the root node an address it has **allocated but
that has not reported in yet** also gets a row -- `<parent addr>` `0` and no
neighbours -- so a node that holds an address without being attached to the tree
is visible by name rather than only in the `alloc` count. See *Topology map*
below.

## Host interface changes

Addresses travel in the AT interface, so the host is updated in lock-step:

* **`ATC+SEND=<dest>:<hexpayload>`** -- optional leading destination address.
  `dest=0` means "the root node / default" and is what P2P mode and every
  non-root mesh node use. A non-zero `dest` is honoured **only by the root node**
  as a nodeward frame to that node; on a non-root it is ignored and the payload goes
  to the root node anyway. The legacy single-parameter form `ATC+SEND=<hexpayload>`
  stays valid (`dest=0`). The payload is capped at **61 bytes** (122 hex chars)
  -- `MESH_MAX_FRAME - MESH_HEADER_SIZE`, the mesh path's own limit -- so the AT
  layer refuses anything the mesh path would refuse anyway, instead of
  accepting it and bouncing it one layer down. Anything longer is `AT_PARAM_ERROR`.
  In **both** modes a send the radio refuses (busy) is reported back as
  `AT_BUSY_ERROR`; the host backs off and resends (see "Channel access"). In mesh
  mode a node that cannot hand a payload to the mesh at all -- no address, or an
  address but no parent to route through -- answers `NN` (the
  `AT_NO_NETWORK_JOINED` code, shortened in the AT layer like `BU`) instead, so an
  unattached node is not mistaken for a busy radio.
* **`ATC+REC`** appends a **source address** and the origin's **6-byte Bluetooth
  address** to both response forms:

  ```
  hex:    OK:<hex>:<rssi>:<snr>:<status>:<srcaddr>:<btaddr>
  binary: OK + data + rssiH + rssiL + snr + status + srcaddr + btaddr(6)
  ```

  with fields:

  * `status` -- a **bitfield**, not just the RX result. The low bits carry the
    radio status in plain P2P (`0`=RxDone, `1`=RxTimeout, `2`=RxError); bit 7
    (`0x80`) means **the module already sent the application ACK**, so the host
    skips its own; and bit 6 (`0x40`, `MESH_HOST_STATUS_CRC_ERROR`) means the
    **PHY CRC failed** -- see *CRC-failed frames* below. The host masks the bits
    it knows, so the set is additive. In mesh mode the low bits are always `0`:
    the CRC verdict travels in bit 6 instead.
  * `srcaddr` -- mesh source of the delivered frame (the node that injected it);
    `0` in P2P mode.
  * `btaddr` -- the **source node's** (`srcaddr`'s) full 48-bit device id (12
    hex chars, MSB first). **Only a root node can resolve it for another
    address** -- the active root
    holds the authoritative address <-> device-id map, and a **standby root**
    holds a best-effort shadow of it (see *Standby root*); both resolve via
    `mesh_lookup_device_id`. On any other node (and in P2P mode) it is six zero
    bytes. The root node uses `srcaddr` to learn which node to ACK.

### CRC-failed frames

With the PHY CRC enabled, a radio normally throws away a frame that fails it.
This firmware instead hands such a frame up anyway, for exactly one reason: so
the WiRoc host can run its own Reed-Solomon ECC over a data payload the
hardware would otherwise have discarded. This is not new to mesh mode -- plain
P2P already forwards an `RXERROR` frame that carries bytes the same way (see
`receive_cb()`); mesh mode's own contribution is narrowing what actually gets
through. Nothing about such a frame is *cryptographically* trustworthy -- its
header failed the same check its payload did -- so in mesh mode it is treated
as data and nothing else:

* it **feeds no state** beyond what drives delivery/relay below: no neighbour
  table entry, no link-cost sample, no liveness or cover bookkeeping, no
  pending ACK match;
* of every mesh frame type, only a **data frame addressed to us** is delivered
  at all -- a rootward frame if we are the root node or a standby, a nodeward
  frame whose `dst` matches our address; every other type is silently dropped. The raw
  payload reaches the host with `MESH_HOST_STATUS_CRC_ERROR` (`0x40`) set in
  the `ATC+REC` status byte.

Delivery still consults the untrusted header -- `type` included -- because the
alternative is worse, and it checks `dst` differently depending on which data
type the (possibly corrupted) `type` field claims to be:

* a **rootward frame** is delivered whenever we are the root or a standby --
  `dst` is not even checked, since its destination is always the root
  regardless of which next hop it was nominally addressed to. Without this
  role check, every relay the frame passed through on its way up would also
  hand its host a copy of a punch that was never addressed to it.
* a **nodeward frame** is delivered only when its `dst` literally matches our
  own address, since it is steered to one specific descendant and a relay
  overhearing it must not mistake it for its own.

Either way, trusting a header that failed the same CRC as the payload can
produce a false match on `type`, `dst`, or both -- but that costs the host one
failed ECC attempt at worst, which is the whole point of forwarding the frame
in the first place. A real data frame whose `type` gets corrupted into
something else is simply dropped -- a missed recovery, not a wrong delivery.

**Relaying a frame that is not addressed to us.** Without this, ECC recovery
only ever gets a chance on the *last* hop before the final destination -- a
punch corrupted two or more hops out would be lost outright. So a frame that
is not ours to deliver gets one more chance before being dropped: a cheap
*plausibility* filter, not a cryptographic one -- no hash is computed or
checked here, unlike the hash-backed application ACK match described under
*MAC / link reliability*. It requires the header to look individually
plausible and the payload length to match a known shape:

* `last_hop` must be a neighbour we have actually heard from (tracked in our
  neighbour table), not whatever an arbitrary bit flip produced;
* `hops` must be in range (at most the hop limit, and -- for a rootward frame
  -- more than one, since a frame with none left has nowhere further to go);
* `src` must be sane for the direction: a valid non-root node for a rootward
  frame (ruling out `src == root`, since the root never originates one), or
  exactly the root for a nodeward frame (the only node `mesh_send_nodeward()`
  ever sends one from);
* the payload length must match one of the known WiRoc message lengths (for a
  rootward frame) or the module's fixed 7-byte ACK length (for a nodeward
  frame) -- see the application message-type table below.

A rootward frame that passes is rebuilt toward our own parent exactly like an
ordinary rootward relay, and a nodeward frame that passes is forwarded one hop
down the covering child's branch exactly like an ordinary nodeward relay --
each checked against (and recorded into) dedup first, and each arming the
same implicit-ACK retry the CRC-passing path uses: the one deliberate
exception to "feeds no state" above, needed so the same corrupted-but-passing
frame is not redundantly re-relayed if retransmitted. This is a deliberate,
accepted trade: a corrupted frame that happens to produce a plausible header
and the right payload length can still be relayed with corrupted content, in
exchange for giving a frame corrupted two or more hops out a chance to
recover instead of none at all.

### Application message-type dependency reference

Every WiRoc application message type's code, on-air length, and (for
punches) byte layout lives in one dedicated file pair, `wiroc_msg.h` /
`wiroc_msg.cpp`, instead of being hard-coded at each call site -- including
the module's own synthesized ACK frame, which gets its own `MSG_TYPE_ACK`
type code (`0x05`) for consistency with the five WiRoc-originated types,
rather than a bare `0x85` literal:

| Type | Code | Length constant | On-air length | Table/switch (`wiroc_msg.cpp`) |
|---|---|---|---|---|
| Punch | `MSG_TYPE_PUNCH` (0x07) | `WIROC_PUNCH_LEN` | 14 B (hdr 1 + payload 7 + ECC 4 + hash 2) | `k_air_punch[]`, `wiroc_ack_requested()`, `wiroc_payload_length_ok()` |
| Punch, subsecond | `MSG_TYPE_PUNCH_SUBSECOND` (0x0B) | `WIROC_PUNCH_SUBSECOND_LEN` | 15 B (1+8+4+2) | `k_air_punch_subsecond[]`, same two switches |
| Punch, double | `MSG_TYPE_PUNCH_DOUBLE` (0x08) | `WIROC_PUNCH_DOUBLE_LEN` | 25 B (1+14+8+2) | `k_air_punch_double[]`, same two switches |
| Punch, double subsecond | `MSG_TYPE_PUNCH_DOUBLE_SUBSECOND` (0x0C) | `WIROC_PUNCH_DOUBLE_SUBSECOND_LEN` | 27 B (1+16+8+2) | `k_air_punch_double_subsecond[]`, same two switches |
| Status | `MSG_TYPE_STATUS` (0x0A) | `WIROC_STATUS_LEN` | 16 B (1+11+4, hash computed over bytes 1..15 directly, no trailing hash pair) | `wiroc_ack_requested()`, `wiroc_payload_length_ok()` (no table -- not interleaved) |
| Module ACK | `MSG_TYPE_ACK` (0x05); header byte `WIROC_ACK_HEADER` = `0x80\|MSG_TYPE_ACK` = `0x85` | `WIROC_ACK_LEN` | 7 B: header + 2-byte hash x3 | `wiroc_build_ack()`, `wiroc_is_ack_shape()` |

Everything in the table above lives in `wiroc_msg.h`/`wiroc_msg.cpp`. What's
left outside it is just the call sites that *use* the module-ACK helpers:
`mesh_rx_data_rootward()` (builds one) and `mesh_ack_matches_pending_up()`
(matches one) in `mesh.cpp`, the CRC-failed-frame nodeward relay path in
`mesh.cpp` (a length-only check against `WIROC_ACK_LEN`, deliberately not
the full `wiroc_is_ack_shape()`), and `send_ack()` in `custom_at.cpp` (plain
P2P's own auto-ACK).

Checklist for changing or adding a type -- almost everything is now in
`wiroc_msg.h`/`wiroc_msg.cpp`:

1. Add/update the `MSG_TYPE_*` and its length constant in `wiroc_msg.h`.
2. For a punch-family type: add/update its `k_air_*` interleave table in
   `wiroc_msg.cpp`.
3. Add/update the switch case in `wiroc_ack_requested()` and
   `wiroc_payload_length_ok()` (both in `wiroc_msg.cpp`, next to each other).
4. If instead the module's own ACK frame shape changes: update
   `wiroc_build_ack()`/`wiroc_is_ack_shape()` in `wiroc_msg.cpp`, plus the
   length-only check in `mesh.cpp`'s CRC-relay path (the one call site that
   intentionally doesn't go through `wiroc_is_ack_shape()`).

## Wire format

Mesh mode is exclusive: with it enabled **every** on-air frame is a mesh frame, so
no magic bytes are needed (the LoRa PHY CRC plus the packed version/type fields act
as the sanity gate). The header is **3 bytes** (24 bits, no waste), MSB-first:

| bits | field | notes |
|------|-------|-------|
| 4 | type | message type, `0`-`11` (see **Message types** below) |
| 4 | last_hop | whoever physically **transmitted this copy** -- the sender's own address, set fresh at every hop, unlike `src` |
| 4 | src | source address (0-15; the frame's logical **origin**, preserved unchanged through every relay) |
| 4 | dst | destination (0-15; also carries the assigned address / acked origin). A beacon is always a broadcast and never uses `dst`, so it repurposes **bit 0** as the 6th bit of its payload-carried path cost |
| 3 | hops | beacon: hop-count to the root node; data: TTL (max 4) |
| 5 | seq | dedup key `(type,src,dst,seq)`, 32-value window |

```
byte0 = type<<4     | last_hop
byte1 = src<<4      | dst
byte2 = hops<<5     | seq
```

`type` and `last_hop` share the **first byte**, and `src` and `dst` the **second**,
so each address field sits on a nibble boundary. There is no protocol version
field; `last_hop` lets a relay learn its true one-hop neighbour no matter how many hops `src` is
actually from it (the liveness and cover bookkeeping, and the link-quality
sample, are all keyed on `last_hop`, never on `src`). There is no "ack requested"
flag. A `DATA_NODEWARD`'s target normally answers it with an explicit `LINK_ACK`,
since it has no next hop whose forward it could overhear the way a relay node
does -- except when the target is a **direct child** of the root: that hop has
no relay on it, so retrying it end to end costs exactly what a per-hop retry
would anyway, and neither side spends a `LINK_ACK` frame on it. A rootward frame
never gets a `LINK_ACK` either way: the **root** is the only node that ever sends an
application-layer ACK, and that is what retires the last relay's rootward
pending.

The WiRoc payload follows verbatim and is stripped of the header before delivery to
the host. Control beacons carry a **1-byte** control payload after the header:
`epoch[3]` (bits 7-5) packed over `path cost[5]` (bits 4-0). The 3-bit `epoch` is
the low bits of the root node's **boot number** -- incremented by the root node on each
boot -- so nodes spot a restart when it changes.

### Duplicate suppression (dedup)

A flooded or multi-hop frame can reach the same node more than once -- a relay
loop, two paths through the mesh, or a retransmit -- so every receiver drops a
frame it has already seen. The key is the `(type, src, dst, seq)` quadruple: the
wire type, the origin's address, the destination's address, and a 5-bit sequence
number the origin allocates per frame. Relays copy all four fields unchanged, so
every copy of a frame carries the same key. The type is part of the key because
the origin runs **separate sequence counters** for control frames and for data
frames; keying on `(src, seq)` alone made a claim and a rootward frame with the
same seq collide, and the rootward frame was dropped as a duplicate. `dst`
separates the streams one node multiplexes onto a single sequence counter --
the root node's nodeward frames to different children, a relay node's link
acks to different parents -- which would otherwise suppress each other.

The cache is a fixed **32-entry ring** (`MESH_DEDUP_SIZE`). On receive the node
scans it; if the key is present and younger than the age bound it drops the
frame, otherwise it records the key (evicting the oldest entry) and accepts the
frame. The age bound is `MESH_DEDUP_MS` (**10 s**) for control frames and
`MESH_DEDUP_DATA_MS` (**5 s**) for `DATA_ROOTWARD`, `DATA_NODEWARD` and
`LINK_ACK`: their duplicates are all immediate -- a MAC retransmit or a flood
echo a few hops away -- and never 10 s late.

The age bound is what lets a **rebooted** origin -- whose counters restart at
0 -- be heard again instead of being deduped against its previous boot's frames.
It also bounds the wrap collision: `seq` wraps at 32 (`2^5`), so a stream on one
key must stay under `32 / age bound` frames per second or a frame is dropped as
a duplicate of the one sent 32 frames earlier. With a 10 s bound that breakpoint
is 3.2 frames/s; the 5 s data bound allows ~6 frames/s.

Two frames key differently:

* `JOIN_REQ` is flooded by nodes that have **no address yet**, so its header
  `src` is `0` for all of them. It is deduped on an 8-bit hash of the node device
  id instead of `(src, seq)`, so two distinct joiners are not mistaken for each
  other.
* `BEACON`, `ROOT_QUERY` and `ROOT_ANNOUNCE` are **not deduped at all**. All
  three travel exactly one hop -- a beacon by definition, the two root-conflict
  types because they go out at TTL 1 and neither handler relays them -- so no
  echo of them can return for a dedup entry to suppress. For the root-conflict
  pair the entry was actively harmful: both rival roots transmit as `src` 1 and
  both start their sequence counter at 0, so the key each root recorded for its
  **own** query matched the rival's identically-numbered one and dropped it, for
  the full `MESH_DEDUP_MS` -- during exactly the probe that exists to make the two
  roots hear each other.

A node also records its own outbound floods as "seen" the moment it transmits, so
the copies echoed back to it are ignored and cannot start a loop.

### Message types

The 4-bit `type` field carries one of the following values. `MESH_NODE_DEVICE_ID_LEN`
= 6 (the host-provisioned node device id); the value itself is part of the wire
format and must not change without a version bump. An address that is already in the
header is **not** repeated in the payload (header-field reuse).

| id | type | on-air size (bytes) | delivery | payload | purpose |
|----|------|-----------------|----------|---------|---------|
| 0 | `BEACON` | 4 | link-local, not relayed, not deduped | `epoch[3]\|cost[5]` (1 byte); header `hops` = hop-count to the root node | Liveness and routing advertisement. Emitted on an adaptive interval by the root node and by any node that has **both a parent and an address** -- a node still joining can already have selected a parent, and beaconing then would advertise it as a parent candidate under `src` 0, which nothing can route through. Neighbours use it to select a parent and to detect a node going quiet. |
| 1 | `JOIN_REQ` | 9 | flooded | `devid[6]`; `src` = 0 | An unassigned node asks the root node for an address, retrying with backoff until assigned. Because `src` is 0, it is deduped on its node device id instead of `(src,seq)`. |
| 2 | `ADDR_ASSIGN` | 9 | flooded | `devid[6]`; **assigned address in header `dst`** | The root node's answer to a `JOIN_REQ` (and its re-assertion after an `ADDR_CLAIM`). The node whose node device id matches adopts and persists the address. A node that sees its own address given to a *different* node device id relinquishes it. |
| 3 | `ADDR_TABLE` | 5 | flooded (relayed by relay nodes only) | `occupied_bitmap[2]` (16-bit; the root-node bit is always set) | The root node floods its occupied-address bitmap whenever the table **changes** (debounced) and as a slow periodic backstop, so nodes can reconcile. A node that sees its own bit clear for `MESH_TABLE_MISS_LIMIT` intervals relinquishes its address and re-joins. A leaf node does not relay it (see "Flood relay"). |
| 4 | `DATA_ROOTWARD` | 3 + N | unicast hop-by-hop (`src` = origin, `dst` = parent) | WiRoc payload (N bytes) | A WiRoc payload travelling toward the root node. Each relay node dedups `(type,src,dst,seq)`, decrements the TTL and forwards to its parent. |
| 5 | `DATA_NODEWARD` | 3 + N | steered hop-by-hop down the tree (`dst` = target) | WiRoc payload (N bytes) | A WiRoc payload from the root node to one specific node. The target delivers it to its host; any other node re-broadcasts it one hop further **only when one of its children's subtree bitmaps covers the target**, so the frame follows the single branch that leads to the target (`depth(target)` transmissions) instead of flooding the tree. Each hop of that path is retried on its own (`MESH_LINK_RETRIES` times): a relay node clears its pending by overhearing the next hop carry the frame on, and the target -- which has no next hop -- answers with a `LINK_ACK` of its own (see *MAC / link reliability*). |
| 6 | `LINK_ACK` | 4 | single hop, never relayed (`dst` = the acked origin, used as the match key) | `acked_seq[1]`; **acked origin in header `dst`** | Explicit per-hop ACK, emitted only by the **target** of a `DATA_NODEWARD`, since that node has no next hop whose forward it could overhear. (The root never LINK_ACKs a rootward frame it terminates: the relay's rootward pending is instead retired by the application-layer ACK.) It names the origin of the frame it acks in the header `dst` -- which is what the origin's pending is keyed to. It is skipped for a frame that crossed no relay (**a direct child of the root node**, the only frame that arrives at the full TTL): that single hop is confirmed by the application-layer ACK instead. Relay nodes use the implicit ACK. |
| 7 | `ADDR_CLAIM` | 10 | rootward unicast (flood fallback) | `devid[6]\|parent[1]`; **own address already in header `src`** | A node (re)announces its flash-stored address and binds it to its node device id, so a restarted root node can rebuild its RAM-only table; the trailing byte reports its **current parent** (`0`=none), so a claim doubles as a parent report for the topology map. **Event-driven** -- sent on a new boot epoch, on boot, on re-attach, on a parent change, and when the depth >= 2 liveness watchdog sees our parent stop covering us -- and re-sent every `MESH_ALIVE_INTERVAL_MS` as a backstop while it has a parent. Rootward hop-by-hop toward the parent; a node with no route yet -- or a relay node that has lost its own parent -- floods it instead, and repeats that flood from `MESH_JOIN_INTERVAL_MAX_MS`, doubling up to `MESH_RECLAIM_MAX_MS`, until a parent is back. |
| 8 | `ADDR_ALIVE` | 5 | single hop to the parent (absorbed, never forwarded) | `subtree_bitmap[2]` (16-bit; bit `a` = "address `a` is alive in my subtree") | Periodic liveness **aggregate**, so the root node does not evict a deep idle node (whose beacon is link-local and never reaches it). Each node sets its own bit and ORs in the bitmap last reported by each of its children, so **one frame covers a whole subtree**; the parent absorbs the frame it receives into that stored state and never relays the frame itself onward -- the bits instead ride further up only inside the parent's own next periodic aggregate -- so the union of the root node's direct children's bitmaps covers every non-root node each round. **Only a relay node sends one** (a leaf is covered by its parent from its beacon); the root node refreshes last-heard for **every** set bit. Sent while the node holds a parent. |
| 9 | `TOPOLOGY` | 2 + ceil(3K/2) | rootward unicast (`dst` = parent) | `parent[1]\|count[1]\|{addr, raw cost, effective cost}*` (K neighbours, 3 nibbles each -- 1.5 bytes, not byte-aligned per entry; see `mesh_topo_pack_entry()`) | The reporting node's view of the graph: its current parent and the neighbours it hears, each with two costs -- its own raw (forward-only) measurement, and the effective cost (worse of forward/reverse) it actually routes on. Any node that is already a radio neighbour of the reporter reads its own address out of the list, if present, as the reverse-direction cost for its link to the reporter -- whether it absorbs the report as a hop on the reporter's path (addressed to it) or merely overhears it off that path (LoRa is a shared medium, so the frame reaches it regardless of `dst`) (see *Routing and the link-quality metric*, "Bidirectional cost"). **Event-driven** -- attach, re-parent, and any change to the *membership* of the neighbour set (a link appearing or a neighbour being evicted) -- plus a slow backstop; **best-effort** (the backstop recovers a loss). Every node on its rootward path absorbs it, so the root node sees the whole network and a relay node sees its own subtree; a relay node also forwards it one hop rootward. Read the local view with `ATC+MESHTOPO?`. Absorbing a report asserts the host `LORA_IRQ` when the neighbour set's *membership* changes or a neighbour's *reported cost* changes (not on every periodic report, which would otherwise keep the pin asserted almost continuously as cost nudges with SNR) -- and unconditionally, for `MESH_TOPO_FORCE_NOTIFY_MS` (20 s) after a mesh-wide `ATC+MESHTOPOSEND=meshwide` trigger (sent or received), so a host that just asked for a refresh sees every report actually arrive, including ones whose content didn't change. |
| 10 | `ROOT_QUERY` | 9 | broadcast (single hop, not relayed) | `devid[6]`; `src` = 1 | A (re)booting root asks "is another root already here?" -- see **Root conflict** below. |
| 11 | `ROOT_ANNOUNCE` | 9 | broadcast (single hop, not relayed) | `devid[6]`; `src` = 1 | A root stating its identity so two roots can compare device ids and the junior one stand down. |
| 12 | `TRIGGER` | 4 | flooded (relayed by relay nodes only) | `action_mask[1]` (bit 0 = beacon, bit 1 = claim/join, bit 2 = topology report; any combination) | Host-requested mesh-wide beacon/claim/topology-report, via `ATC+MESHBEACON`/`MESHCLAIM`/`MESHTOPOSEND` with `=meshwide`. Every node that receives it applies whichever bits apply to its own role/state (the same thing calling that command locally already does, silently skipping what doesn't apply) and, if it is a relay, re-floods it -- same audience and relay discipline as `ADDR_TABLE`. |

All sizes include the fixed 3-byte header. The control types (0, 1, 2, 3, 6, 7, 8, 10, 11, 12) have
a fixed length; the two data types (4, 5) are `3 + N`, where `N` is the verbatim
WiRoc payload (WiRoc punch payloads are typically 15 or 27 bytes, giving 18 or 30
bytes on air), and `TOPOLOGY` (9) is `5 + ceil(3K/2)` for `K` neighbours (each
packed as 3 nibbles, not a whole byte -- address, raw cost, and effective cost
all fit in 4 bits). A frame cannot
exceed `MESH_MAX_FRAME` = 64 bytes, so `N` <= 61 for
data frames (and the control payloads above are well within that).

`MESH_TYPE_COUNT` (= 13) is not a wire value: the 4-bit field encodes only `0`-`12`,
so it is used as the "invalid / out of range" bound when validating a frame.

## Join / address assignment

1. A node with no stored address enters **JOINING** and floods
   `JOIN_REQ{ devid[6] }` from the mesh timer, starting at
   `MESH_JOIN_INTERVAL_MS` (3 s) and adding that much per attempt, linearly, up
   to the `MESH_RECLAIM_MAX_MS` (60 s) ceiling: a node with nobody in range has
   to taper off rather than flood at a flat rate forever.
   The `devid` is the **6-byte host-provisioned node device id** (see
   `ATC+MESHNODEDEVICEID`), used to correlate an assignment back to the
   requester. A node with no node device id set never enters JOINING.
2. The root node keeps a RAM-only node-device-id->address table, allocates the
   lowest free address in 2-15 and floods `ADDR_ASSIGN{ devid }` (the address is
   the header `dst`).
3. The matching node adopts and **persists** the address (flash), emits
   `ADDR_CLAIM`, resets its beacon to fast, and becomes **JOINED**.
4. The root node floods `ADDR_TABLE{ occupied_bitmap[2] }` **whenever the table
   changes** (debounced), with a slow periodic backstop; a node whose own bit is
   cleared for several intervals relinquishes its address and re-joins.

The root node owns address `1`. Its table is **RAM-only**; nodes are the source of
truth for their own address via flash (see *Recovery*).

## Routing and the link-quality metric

All routable nodes -- the root node, and any node holding both an address and a
parent -- emit a **beacon** advertising
`path cost = effective_cost(self,parent) + 1 + parent.path_cost` (the `+1` is a flat
per-hop charge on top of the link's own SNR-based cost, so a path is never free
just because every link on it is excellent) and their hop-count (a
leaf node advertises at a reduced rate -- see "Adaptive beacon" below). A
node picks as parent the neighbour minimising `effective_cost + 1 + n.path_cost`. A
neighbour already at the hop limit is never a candidate: attaching to it would put
this node past the limit, where its rootward frames could no longer reach the root.

**SNR is preferred to RSSI** (RSSI saturates and is dominated by the noise floor;
SNR reflects the demodulation margin). Per-neighbour SNR is smoothed with an
**EWMA** -- an *exponentially weighted moving average*, `new = 0.75*old + 0.25*sample`
(here the integer form `(old*3 + sample)/4`). Each fresh sample counts a quarter and
older ones fade out, so it damps single-reading noise over a ~4-sample window while
still following a genuine change within a few samples. A sample is **any decoded
frame from that peer, not only its beacons**: beacons back off to 90 s (270 s for a
leaf), which is far too slow for the metric to follow a link that is moved while
traffic flows, and a data frame measures the same link. Only an already-tracked
neighbour is refreshed -- a data frame never creates a parent candidate.
One exception keeps the window from becoming a lag: if a sample arrives more than 4x
later than the peer's own beacon pace (it moved, or was off the air), the history
describes a different link and the sample **reseeds** the average instead of
blending into it.
The link cost is a **margin over the current spreading factor's LoRa demodulation
floor** (which depends on SF, not bandwidth), so the metric stays meaningful when
the datarate is retuned:

| margin over the floor | cost |
|---|---|
| >= 8.0 dB, **or** SNR >= +7 dB * | 0 (good) |
| >= 6.0 dB | 1 |
| >= 4.5 dB | 2 |
| >= 3.5 dB | 3 |
| >= 2.5 dB | 4 |
| >= 1.5 dB | 5 |
| >= 0.5 dB | 6 |
| below that | `MESH_LINK_COST_WORST` = **9** (avoid) |

with the floor per spreading factor:

| SF | 5 | 6 | 7 | 8 | other |
|----|---|---|---|---|-------|
| demod floor | -2.5 dB | -5.0 dB | -7.5 dB | -10.0 dB | treated as SF7 |

\* The SX1268's SNR report was **field-observed to saturate near +7 dB**, below
the chip's nominal ~+8 dB ceiling. At every SF this mesh runs at, though, the
margin test alone already resolves the top band before the override could ever
matter: 8.0 dB margin added to the SF5 floor (the least negative one) is only
+5.5 dB, comfortably under the +7 dB ceiling. The clause is kept for robustness
against a future floor or threshold change that could make it bind again, not
because it currently decides anything. The jump from 6 to 9 is deliberate -- a
link below the usable range should lose to two good hops, not merely rank after
them.

The cost bands are coarse by design (down to ~1 dB wide), so two links with
different smoothed SNR readily land in the same band. The per-neighbour
**RSSI** is smoothed the same way and used as the **final tie-break**: at equal
cost and hop count, the *stronger* (higher) RSSI wins. That only decides an initial pick
(join, parent loss) -- hysteresis already keeps an exact tie from moving an
established parent -- and RSSI never enters the cost itself.

Because the metric is a summed cost, a **2-hop all-good path (cost 2) beats a weak
direct link (cost 7)**: the node deliberately chooses the extra reliable hop.
Parent switching requires a hysteresis margin to avoid flapping, and a stale
parent is dropped immediately -- as is one that has become ineligible by reaching
the hop limit, which the margin does not protect. **Staleness is measured against
the neighbour's own pace, never ours**: our interval restarts at
`MESH_BEACON_FAST_MS` every time we re-attach, while the node we attached to may
have backed off to `MESH_BEACON_MAX_MS`, so judging it by our fresh pace would
drop a healthy parent within seconds. The bound tolerates two missed beacons, but
*projected forward* rather than multiplied off the last gap: while a neighbour is
still backing off each gap is double the last, so a bound built from the previous
one would trip before the next beacon was even due. The node predicts the next
two gaps, caps each at `MESH_BEACON_LEAF_MAX_MS` (the **leaf** ceiling, since a
leaf neighbour cannot be told from a relay in advance), sums them and pads 50% for
the sender's own jitter. One beacon past the first predicted gap -- well before
eviction -- the neighbour's `link_cost` is also clamped to the worst band: silence
is bad news rather than neutral, and a cost that was last sampled from an actually
received frame otherwise stays frozen at its last-known-good value right up to the
eviction cliff.

**Bidirectional cost.** Everything above is `link_cost`: the SNR *this* node
measures hearing a neighbour -- one direction only. A LoRa link can be
asymmetric, so a neighbour that sounds excellent can still have a poor
reverse link, meaning this node's own uplink traffic to it (claims, rootward
data) struggles even though nothing in what it hears would suggest that.
Getting the reverse figure before ever attaching to a candidate would need a
new probe/handshake -- not done, since it adds wire traffic and latency to
every attach for what is likely a smaller effect than ordinary distance/
multipath asymmetry, which `link_cost` already captures reasonably well.
Instead, real reverse-direction data is read for free out of something
already on the air: every node's own `TOPOLOGY` report already lists the
cost it measured for each of its neighbours -- exactly the reverse-direction
figure a listener needs for its link to that reporter. `TOPOLOGY` is a
mesh-logical unicast (`dst` = the reporter's own parent), but LoRa is a
shared medium, so anyone in range physically hears it regardless of `dst` --
including the addressee itself. Any node that is a genuine radio neighbour
of the reporter (has it in its own neighbour table) checks whether its own
address appears in the reported neighbour list, whether it is absorbing the
report as the addressed parent or merely overhearing it off-path, and if so
records the cost reported there as that neighbour's `reverse_cost`.
**`effective_cost = max(link_cost, reverse_cost)`** (reverse unknown until a
report has been overheard) is what actually feeds the `path cost` formula
above and every parent-selection decision -- a link is only as good as its
weaker direction. `reverse_cost` needs no staleness logic of its own: it
lives on the same neighbour-table entry the ordinary staleness sweep already
clears wholesale once that neighbour itself goes stale.

Each `TOPOLOGY` entry therefore carries **two** costs per neighbour, not
one: the reporter's raw, one-directional measurement (what an overhearing
node must read as *its own* reverse cost) and the reporter's own effective
cost (for diagnostics -- what it is actually using for its own routing).
Carrying only the effective figure would be wrong, not just less useful: an
overhearing node extracting "the reverse cost this reporter measured for
me" would then be reading a value already blended with whatever *that*
reporter itself learned from someone else's report, conflating two
unrelated link pairs. `ATC+MESHTOPO` surfaces both for every row as
`addr=<effective>/<raw>` (see `ATC+MESHTOPO` under *Enabling* above).

### Rootward

The origin builds `DATA_ROOTWARD{ src, dst=parent, ttl, payload }` and unicasts it
to its parent; each relay node dedups `(type,src,dst,seq)` and forwards to its own parent
(TTL - 1). The root node queues the payload to its host with `srcaddr` = the origin.
A rootward frame is acknowledged by the application-layer ACK (the root sends no
`LINK_ACK` for it; the last relay's pending is retired by overhearing that ACK),
so a node neither receives nor expects a link-layer ACK for its rootward frame
(see *MAC / link reliability*).

**Opportunistic reception, and suppressing the forward it makes redundant.** On a
shared medium the root often hears a rootward frame that was addressed to
somebody else's parent -- a node one hop away whose route happens to run
through a relay. The root **does** deliver and ack such a copy: it arrived, a
hop early, which is worth having. But it must not be mistaken for a hop of its
own, and the relay's forward of the same frame is then pure airtime:

* The root cover-claims `last_hop` only for a rootward frame actually addressed
  to it. On an overheard copy `last_hop` is the origin itself, so claiming it
  would record a relayed node as a direct child and stamp the
  `MESH_DIRECT_CLAIM_HOLD_MS` protection, making the real relay's `ADDR_ALIVE`
  aggregate lose to it and misrouting every nodeward frame to that node.
* Having delivered an overheard copy the root records the dedup key the relay's
  forward will carry, so that copy is dropped as a duplicate. The two differ
  only in `dst`, which is part of the key, so without this the punch reaches the
  host twice and is acked twice.
* The relay drops its own queued forward when it sees the root's application ACK
  for the exact punch it is holding -- matched on the ACK's hash, not merely on
  the origin (see *MAC / link reliability*). The root's ACK goes out within a
  millisecond of overhearing the rootward frame, while the forward is still
  waiting out `MESH_TX_FAST_MS` plus jitter, so the forward would otherwise
  contend with an ACK already occupying the channel for the length of a whole
  frame -- the relay defers, doubles its backoff, and can miss the origin's ACK
  timeout entirely.

### Nodeward

The root node sends `DATA_NODEWARD{ src=root, dst=target, ttl }`; the node whose
address matches delivers it to its host, and any other node relays it one hop further
**only when one of its children's subtree bitmaps contains the target** (bounded by TTL
and dedup). The subtree bitmaps carried by the `ADDR_ALIVE` aggregates therefore double
as a routing table: at each hop exactly one node -- the one on the branch that leads to
the target -- re-broadcasts, so the frame travels a single path of `depth(target)` hops
instead of flooding. A relay node re-publishes its aggregate promptly when a **new**
child appears (not just on the periodic interval), so a freshly attached node becomes
routable without waiting a whole interval. Each hop of the path is retried on its own
(`MESH_LINK_RETRIES` times, on the same per-hop timeout the rootward frame uses): a
relay node clears its pending when it overhears the next hop carry the frame on, and
the **target**, having no next hop to overhear, sends the `LINK_ACK` that releases its
parent. So a lost hop costs one retransmission rather than the origin's whole
rootward-and-nodeward round trip -- which is what waiting for the application-layer
ACK would cost. A target that is a **direct child** of the root node is the
exception: that path is a single hop with no relay in it, so retrying it end to
end costs the same, and neither the root nor the
target spends a frame on it (see *MAC / link reliability*).

## Channel access (RSSI listen before talk)

No path runs a **CAD** (channel activity detection): every `api.lora.psend` call
passes `cad = false`, and `ATC+P2P` / `ATC+P2PM` persist `AT+CAD=0`. A CAD runs
synchronously inside `psend()`, and at the mesh datarate it blocks for longer
than the WiRoc host's ~100 ms reply window -- the frame would reach the air but
the host would time the command out and report it unsent.

Listen before talk is instead an **RSSI threshold, measured on the spot**: the
device is deployed in unknown and moving locations, so there is no per-site
constant to configure and no host involvement.

* **Noise floor at boot.** After the radio is put in permanent RX, `lbt_init()`
  waits 200 ms so the receiver settles, then takes 32 RSSI samples spread over
  ~2 s (about 2.2 s in total), sorts them and averages the quietest 75 % --
  dropping the loudest quarter rejects a transient interferer or an actual
  packet. The samples are spread out, not a tight burst, because a single
  frame's airtime at this datarate can run past 100 ms -- long enough that a
  tight spacing could fit all 32 samples inside one ongoing transmission,
  leaving nothing for the trim step to discard as a minority outlier. Reads
  of `-128` ("no measurement") are discarded; if nothing usable is left the floor
  falls back to -100 dBm. The sample count, trim fraction, spacing and settle
  time are the `LBT_NOISE_*` macros in `lbt.h`.
* **Noise floor keeps refreshing after boot.** A dedicated re-measurement would
  have to block the radio the same ~2 s all over again, repeatedly, so
  instead every `lbt_channel_busy()` call that finds the channel **clear**
  donates its already-computed RSSI reading to a running 32-sample population
  -- a busy reading is excluded, since it is signal/interference rather than
  ambient floor, and folding it in would bias the estimate upward exactly when
  the channel is already busy most of the time. Once 32 clear samples have
  accumulated, the same trimmed-mean as boot recomputes the floor, and the
  *current* threshold is re-clamped into the refreshed `[noise + delta_min, -70 dBm]`
  bounds -- not reset to a fresh starting value -- so whatever the adaptive
  step has already learned survives the refresh. This is what lets the device
  track a site that has gotten quieter or noisier since boot without a reboot;
  refresh cadence follows how often the node actually attempts to transmit,
  which is also when an up-to-date floor matters most.
* **Starting threshold.** `noise + 8 dB`, clamped to
  `[noise + delta_min, -70 dBm]` (`LBT_DELTA_START_DB`, `LBT_THRESHOLD_MAX_DBM`).
  `delta_min` is how close the threshold may ever come to the measured floor --
  3 dB by default, settable at runtime with `ATC+LBT=<dBm|0>:<dB>` and persisted
  (1..40 dB). If the site is louder than -70 dBm the noise-relative lower bound
  wins and the threshold sits at `noise + delta_min`.
* **Before every transmission** -- a queued mesh frame or a P2P-mode
  `ATC+SEND` -- three back-to-back `SUBGRF_GetRssiInst()` reads are
  averaged and the channel counts as busy when that average is *above* the
  threshold. The module's two reply frames -- the punch/status auto-ACK and the
  nodeward-frame `LINK_ACK` -- are **not** gated by this check (see below).
* **Slow adaptation**, one step of 1 dB after each window of at least 32 LBT
  decisions (`LBT_ADAPT_WINDOW`, `LBT_ADAPT_STEP_DB`) -- see below for why
  "at least". Two rates are tracked over that window, and they measure
  different things, over different denominators:
  * `busy_pct` ("deferred") -- of the window's LBT checks (every attempt to
    transmit, deferred or not), what fraction saw RSSI above the threshold and
    held off sending at all. This is purely this node's own caution; it says
    nothing about whether holding off was actually necessary.
  * `retx_pct` ("retried") -- MAC-level retry events per 100 frames actually
    **sent** this window (checks minus deferrals), each one a hop that *did*
    go out but got no ACK in time (`lbt_note_retx()`, called from
    `mesh_pending_tick()`'s ACK-timeout timer -- not from the LBT check
    itself, so no single retry ties back to a single check; the two event
    streams are only compared over the same window). Counting against sent
    frames rather than against every decision matters most exactly when
    `busy_pct` is high -- precisely the case the **raise** rule below needs
    `retx_pct` to still mean something, since a channel judged busy most of
    the time leaves few actual sends to have failed in the first place.

    Note it counts retry *events*, not failed frames: `mesh_pending_tick()`
    reports one when it resends and another when it finally gives up, so at
    `MESH_LINK_RETRIES` = 1 a hop that recovers on its retry contributes 1
    and a hop that fails outright contributes 2. A `retx_pct` of 15 therefore
    means roughly 7.5-15 % of sent frames ran into trouble, depending how
    many of them recovered.

    Below `LBT_RETX_MIN_SENT` (8) sent frames the ratio is too noisy to trust
    -- one stray retry would swing it wildly -- so the window holds open past
    `LBT_ADAPT_WINDOW` decisions (accumulating `busy_pct` right along with it,
    which only makes that estimate more stable) until enough frames have
    actually gone out to compute a meaningful `retx_pct`.

  `busy_pct` alone can't tell whether LBT is helping: deferring often is only
  wasteful if nothing would have failed anyway, and `retx_pct` supplies that
  missing half -- the real outcome LBT exists to prevent. The three rules:
  * deferred in ≥ 50 % of the window and retried in < 15 % -> **raise**: the
    threshold is biting on energy that is not actually causing failures
    (ordinary ambient RSSI, other legitimate traffic), so it is needlessly
    conservative. Raising it buys back airtime without costing reliability,
    since the low retry rate shows reliability was not at risk;
  * deferred in < 50 % and retried in ≥ 15 % and that hop's own neighbour has
    a good link (RSSI ≥ -105 dBm, SNR ≥ -6 dB) -> **lower**: the channel reads
    clear most of the time, yet hops keep failing, and the neighbour's own
    link is fine -- so the likely cause is interference landing in the gap
    the current threshold is too lax to catch. Lowering it makes LBT defer to
    that energy instead of transmitting into it;
  * retried in ≥ 15 % but that neighbour's link looks bad -> **freeze**: the
    evidence points at a fundamentally marginal link (distance, obstruction,
    fading), not at interference LBT could have caught. Moving the threshold
    either way does not fix a weak link -- it only trades one failure mode
    for another -- so the controller deliberately does nothing. (If both
    rates are high and the link reads good, none of the three conditions
    match either: the evidence is ambiguous, so it also holds.)

  The asymmetry between 50 % and 15 % matches the asymmetry in cost: a
  deferral is cheap (try again shortly), so it takes a *majority* of attempts
  deferring before calling it excessive, while a failed hop costs a full
  ACK-timeout round trip, so a much lower bar is enough to call that a real
  problem. Beyond that, the specific numbers (50 %, 15 %, the 32-decision
  window, the 1 dB step, -105 dBm, -6 dB) are not derived from a formula --
  they are tuning judgment calls, kept safe by the loop being slow and
  self-correcting rather than a one-shot decision that has to be exactly
  right: every step is clamped to `[noise + delta_min, -70 dBm]`, so a bad
  call can only run for one window before the next one re-evaluates it.

  **Whose link quality "that hop's neighbour" means.** Each pending hop
  (`mesh_pending_t`) remembers `next_hop`: the neighbour it is actually
  unicast to over the air (the parent, for a rootward frame; the child
  whose subtree covers the target, for a nodeward one). On a
  retry or a give-up, `mesh_pending_tick()` looks that neighbour up in the
  mesh's own per-neighbour table (`mesh_neighbor_find()`) and passes its
  smoothed RSSI/SNR (continuously updated from every frame heard from that
  specific neighbour, not just its beacons) into `lbt_note_retx()`. Sourcing
  the gate from the specific neighbour a retry concerns, rather than from
  whichever frame the radio most recently decoded from anyone, keeps it
  relevant (the overheard frame could be in transit between two unrelated
  nodes, nowhere near the link actually being judged) and fresh (that
  neighbour table has its own freshness handling, rather than a single
  sample that only updates when a frame happens to arrive).

`ATC+LBT=<dBm>[:<delta_min>]`'s first value selects the mode: a negative
`dBm` sets a **fixed** threshold there and turns adaptation off --
`lbt_adapt()` is not called and its input counters are not updated while
fixed; `0`, the default, selects the **adaptive** threshold instead. The
optional second value sets `delta_min` in dB -- the closest the *adaptive*
threshold may come to the measured noise floor, so it only has an effect in
adaptive mode. It can be set in the same command either way, including while
staying adaptive (`ATC+LBT=0:6`) or alongside a fixed `dBm`, where it is
simply stored, inert, until adaptation is turned back on.

Whether the threshold is fixed (and at what dBm) and `delta_min` are both
written to a flash record, so that choice survives a reboot. When fixed, that
dBm value *is* the threshold -- there is nothing else to compute or store.
When adaptive, the flash record remembers only the choice of adaptive mode,
not a value: the threshold the control loop is actually using is recomputed
from the measured noise floor at every boot, which is what makes the device
relocatable. `ATC+P2P` and `ATC+P2PM` also
return to adaptive: a fresh config means the node may be somewhere else, so a
fixed threshold does not outlive it.
`ATC+LBT?` reports `<threshold>:<instantaneous RSSI>:<noise floor>:<delta_min>`.

A busy channel is treated exactly like a refused send (below): a queued frame
is retried after the backoff, a host send reports busy/unanswered and the sender
retries.

A send can also be refused outright: the radio is busy with a transmission, or
a frame is mid-reception.

Collision avoidance beyond that is the per-node jitter and busy backoff below
plus the implicit link ACK / MAC retries. How a refused send is handled depends
on who wants the transmission:

* **Module-generated traffic** (beacons, joins, claims, table floods, relay forwards,
  and link retransmits) is queued and drained by the mesh TX queue. A
  **point-to-point** frame (data, claim, topology) is drained by a **fast
  one-shot timer** -- `MESH_TX_FAST_MS` (10 ms) + up to `MESH_TX_FAST_JITTER_MS`
  (30 ms) after it is queued -- so a hop forwards
  almost immediately instead of
  waiting for the housekeeping tick; a **broadcast/flood** frame (dst = NONE) waits
  for the next `MESH_TIMER_PERIOD_MS` (200 ms) tick, whose distinct per-node phase
  spreads competing relay forwarders (that decorrelation is worth more than the
  latency there). After a refused send the drain holds off for a **randomised backoff**:
  the backoff *window* starts at `MESH_TX_BACKOFF_MIN_MS` and **doubles per consecutive
  busy attempt** up to `MESH_TX_BACKOFF_MAX_MS`, resetting after a clean send, and the
  delay actually waited is drawn from the window's **upper half** -- 20-40 ms on the
  first attempt, widening to 640-1280 ms at the cap. The random draw stops
  nodes that just collided from retrying in lockstep; it comes from a per-node
  **xorshift PRNG** -- a *pseudo-random number generator*, a tiny deterministic
  shift-and-XOR routine seeded per node from its boot time.
* **Host-originated traffic** (`ATC+SEND`, i.e. a rootward frame or a root-node
  nodeward frame) is
  **not queued**. The frame is tried **once, immediately**: if the radio refuses it
  the AT handler returns `AT_BUSY_ERROR` and the **host owns the backoff and
  resend**, exactly like P2P mode. If the frame does go out, it is still
  armed in the pending slot, so a lost *hop* is retried by the mesh MAC (below)
  independently of the host.

The P2P-mode `ATC+SEND` runs without CAD too (see above); `ATC+P2P` /
`ATC+P2PM` persist `AT+CAD=0` on every config. It still takes the RSSI check:
`ATC+SEND` answers `AT_BUSY_ERROR`, so a host send never transmits into a channel
the limit calls busy.

The punch/status **auto-ACK** and the nodeward-frame **`LINK_ACK`** deliberately skip
the RSSI check. Both answer a frame the node just received, so the channel's
residual RSSI is that very frame -- a busy read would suppress the reply for the
hop it is confirming. They are still refused if the radio is busy mid-receive or
transmitting, in which case they are dropped (the app-layer ACK and the sender's
own retries cover the loss).

## Receive path

The radio receive callback runs **inside the SUBGHZ interrupt**: the RUI driver
calls it inline from its IRQ handler, not from a deferred task. Everything else
in the mesh -- the housekeeping tick, the transmit drains, the AT handlers --
runs in main-loop context, because RUI's timer dispatcher and AT parser both hand
their work to the main event queue.

So a frame is **not** parsed where it arrives. `mesh_rx_post()` copies it into a
short ring (`MESH_RX_QUEUE_SIZE`) and arms a one-shot timer; the drain parses it
`MESH_RX_DRAIN_MS` later, in the same context as everything else. That is what
makes the module's state single-threaded: without it the interrupt and the main
loop both mutated the neighbour table, the route, the pending slots, the transmit
queue, the dedup ring, the liveness and topology tables, the sequence counters and
the allocator, with nothing between them.

The ring is a single-producer / single-consumer queue -- only the interrupt writes
the tail, only the drain writes the head -- so it needs no critical section. A
frame dropped because the ring was full is counted internally; the ring cannot
realistically fill, since the shortest mesh frame's airtime at this datarate is
tens of milliseconds and the drain runs within one.

Two things follow from this that are worth knowing. The cost is ~1 ms of extra
receive latency, which is nothing against a 400 ms link-ACK floor. And the root
node's application ACK -- which runs `psend()` with no LBT gate -- now goes
out from the main loop rather than from inside the receive interrupt, as the
plain-P2P punch auto-ACK already did.

## MAC / link reliability

Every mesh unicast is remembered until the next hop is seen to carry it on. A node holds
**one pending slot per direction** (a relay node in the middle of the tree can have a
rootward and a nodeward frame in flight at once). A relay node clears a pending frame when it
**overhears the next hop forward the same `(origin,seq)`** -- an implicit ACK -- and
otherwise retransmits up to `MESH_LINK_RETRIES` times at the per-hop ACK timeout, then
gives up and leaves the rest to the application-layer ACK.

A node the frame **terminates** at has no next hop to overhear and so answers explicitly:
it emits a `LINK_ACK` (acked origin in the header `dst`, acked seq in the payload) naming
the origin of the frame it acks, which is what a relay node's pending is keyed to. That is
the **target** for a `DATA_NODEWARD`. A rootward frame is not `LINK_ACK`ed at all: the
root retires the last relay's rootward pending by sending the application-layer ACK, which
that relay overhears and hash-matches against its pending (`mesh_ack_matches_pending_up`).

The exception is a frame that crossed **no relay at all** -- a
**direct child of the root node**, the only frame that arrives at the full TTL. That path
is a single hop, so there is no chain to shortcut: retrying it end to end costs exactly
what a per-hop retry would, and the mesh MAC does **not** retransmit it in either
direction. Its single hop is confirmed by the **application-layer ACK**, at a latency the
single hop makes negligible. This trades the per-hop `LINK_ACK` frames for relying on the
app ACK.

The timeout is **derived from the datarate**: it is
`~2x` the airtime of the frame being sent plus `MESH_LINK_ACK_MARGIN_MS`, floored
at `MESH_LINK_ACK_MIN_MS` (400 ms) (reported as `ackms` by `ATC+MESHSTATE?`).

**The application ACK retires the hop ACK.** A `DATA_NODEWARD` addressed to this
node that carries the application ACK for the punch currently in its rootward
pending slot clears that pending: the end-to-end ACK proves the rootward frame
arrived, so retrying the hop is pointless. This is the same reasoning that lets a direct
child of the root arm no pending at all, and it is what retires the pending once
a relay's forward has been suppressed -- there is then no forward left to
overhear. It is **additional** to the implicit ACK: when the relay does forward,
the origin still clears its pending by overhearing that forward exactly as
before.

Both that rule and the relay's forward suppression match on the **ACK's hash**,
recomputed from the punch in the pending slot, not on the origin address alone.
There is one rootward pending slot, so a node that sends punch A and then punch B
before A is acked has the slot holding B; matching on the origin would let A's
ACK retire B, and B would be dropped with nothing left to retry it.

Per-hop ACKs are *not* a liveness mechanism (a quiet node is indistinguishable from
a dead one); liveness is beacon-driven, and the end-to-end WiRoc ACK is
application-layer (the RAK does not fabricate it in mesh mode).

## Recovery

**Node / link down.** A node that stops hearing its parent invalidates it and
re-attaches to the best remaining neighbour, then re-announces its address. If it
has no neighbour at all it keeps listening until beacons return.

**Root node restart.** The root node's table is RAM-only. To recover it:

* The root node persists a **boot counter** and advertises its low **3 bits** as the
  beacon **epoch**, beacons fast for `MESH_RECOVER_MS` after boot, and defers new
  allocations during that window so returning nodes win back their own addresses
  first. The 3-bit epoch is enough because its only job is *fast* reboot detection;
  a rare miss (the root node rebooting a multiple of 8 times while a node was deaf)
  is caught instead by the `ADDR_TABLE` bitmap -- the rebooted root forgets the
  node, its bit stays clear for `MESH_TABLE_MISS_LIMIT` floods, and the node
  relinquishes its address and re-joins.
* A node (re)binds its flash-stored address with an `ADDR_CLAIM{ devid, parent }`
  (its own address is already in the header `src`) when it sees a new epoch (fast
  path), on its first beacon after boot, and after re-attaching a lost parent (and
  on switching to a better parent).
  Claims are **event-driven, with a slow backstop**. The claim is a **rootward
  unicast**: it travels hop-by-hop toward the parent (like a rootward frame), so the
  network-wide cost is `O(hops)` per claim rather than the `O(N)` of a flood.
  Nothing acks a claim end to end -- the root has no next hop to forward to, so
  there is no implicit ACK either, and it sends no `LINK_ACK` for a claim -- so
  each event-driven claim is **repeated once** after `MESH_CLAIM_REPEAT_MS`
  (10 s), which covers a drop at any hop without waiting for the backstop. A
  claim re-sent every `MESH_ALIVE_INTERVAL_MS` while the node has a parent covers
  the one that cannot be recovered any other way: a claim sent while the root was
  still booting is lost, and nothing else tells the root that address is taken --
  it would hand it out again. Only a node with
  no route yet (just booted / parent lost), or a relay node that has lost its own
  parent, falls back to flooding it.  While a node holds an address but has **no
  route**, that flood repeats from `MESH_JOIN_INTERVAL_MAX_MS` and **doubles up to
  `MESH_RECLAIM_MAX_MS`** until a parent is back -- it cannot stay at the short
  rate, because a routeless claim also re-triggers every in-range listener's
  beacon-acceleration reaction, and a lone node retrying forever would pin them
  all at the fast interval indefinitely.  It has to repeat at all because: with no parent it emits no beacon, no aggregate and no
  topology report, and a radio that has just refused a frame (busy) is left in
  standby with receive disarmed -- so a node that simply waited would be silent
  and deaf for good.
* **Liveness is a separate, cheaper message, and it is aggregated.** A deep idle
  node's beacon is link-local, so it would otherwise go unheard at the root node;
  the node instead sends an `ADDR_ALIVE` **subtree aggregate** to its parent every
  `MESH_ALIVE_INTERVAL_MS` (300 s). The 2-byte payload is a bitmap of the
  addresses alive in that node's subtree: the node sets its own bit and ORs in the
  bitmap each child reported. The parent **absorbs** the frame (it is a single
  hop, never forwarded) and folds it into its own next aggregate; the root node
  refreshes last-heard for **every** set bit. So one frame covers a whole subtree
  and the liveness plane costs `O(relays)` single-hop frames per round --
  independent of tree depth and node count.
  **Only relay nodes send one:** a leaf sends nothing and is covered by its parent,
  which learns it when it joins / re-attaches (the child's event-driven
  `ADDR_CLAIM` is addressed to and forwarded by that parent) and keeps it fresh
  from its link-local beacon. If that early claim is lost the leaf's bit stays
  clear and the `ADDR_TABLE` miss path makes it re-join and re-claim. (Splitting
  liveness from the claim is what lets the claim be event-driven and the liveness
  be aggregated.)
* **A node at depth >= 2 watches its own coverage, so relay-only liveness cannot
  strand it.** A deep node (one whose parent is not the root node) **overhears its
  parent's `ADDR_ALIVE` aggregate** -- a single-hop unicast to the grandparent, which
  the shared medium lets it see -- and checks whether its own bit is still set. If the
  parent stops aggregating altogether (it rebooted and lost its RAM-only relay role) or
  keeps aggregating but drops the bit, the node re-claims. A claim re-registers it at
  every hop (`mesh_note_relay`) *and* re-adopts its address at the root node, so the
  watchdog is safe even if eviction has already fired. Steady state costs nothing; a
  parent aggregate has to be missing for `MESH_MONITOR_TIMEOUT_MS` (1.5x the aggregate
  interval), and each re-claim is rate-limited to one per interval so a marginal link
  cannot storm. A depth-1 node is exempt: the root node hears its beacon directly.
* The root node rebuilds its table from the claims: it adopts the claimed address
  when free, and re-asserts its own assignment when the node device id is already
  known. An **unknown** device id claiming an address another device id already
  holds is **deferred for one sighting** and only forced onto a fresh address when
  the *same* (device id, address) pair repeats. Both outcomes are real: two live
  nodes can end up on one address when a stale flash allocation survives a root
  restart, and the loser would otherwise re-claim forever -- the `ADDR_TABLE`
  bitmap cannot correct it, because the bit *is* set, by the winner. But a single
  garbled device id must not consume an address either, since that latches a
  phantom node for a full `MESH_EVICT_MS`. A genuinely stuck node re-claims every
  `MESH_ALIVE_INTERVAL_MS` plus its `MESH_CLAIM_REPEAT_MS` duplicate, so it
  repeats; a corruption does not.
* Routing rebuilds on its own: the root node is beaconing again within one interval and
  routing state is node-side.

**Eviction / recycling.** A node is refreshed well inside the `MESH_EVICT_MS` (610 s)
window either by a frame carrying its own `src`, or by any ancestor's `ADDR_ALIVE`
aggregate (every `MESH_ALIVE_INTERVAL_MS`, 300 s) that carries its bit -- so an
idle-but-alive node is never dropped and even a single missed aggregate is tolerated.
A relay node drops a child that has been silent for `MESH_ALIVE_CHILD_HOLD_MS` (610 s)
from its own aggregate, so a dead node's bit stops being reported and its ancestors'
coverage shrinks toward the root node. Eviction is then **subtree-scoped**: the
root node records which **direct child** covered each address (`s_cover`), so when a
direct child's aggregates have been silent for `MESH_EVICT_MS` it frees that child **and
its whole covered subtree at once** -- one coherent event per branch -- with a
per-address timer as the backstop for a leaf sitting directly under the root node.
A relay's bitmap is trusted only while it keeps being refreshed (`s_child_bm_ms`), so a
child that has stopped aggregating -- because it *became* a leaf -- is reported as just
itself instead of a stale subtree. A child that **re-parents** is dropped from the old
parent immediately: its beacon carries its hop-count to the root node, and a node below
us is exactly one hop deeper, so any other depth proves it left (its next claim or
aggregate re-adds it if that was wrong). Without that check the old parent would keep
relaying a duplicate hop for every nodeward frame addressed to the node, and the topology map
would keep the stale edge for `MESH_TOPO_HOLD_MS`.

**Relay-only liveness, and its watchdog.** Because a leaf sends no liveness of its own,
its place in the tree rests on its event-driven `ADDR_CLAIM` plus the parent's
beacon-driven refresh of it. A relay that reboots while its children are all *quiet
leaves* would otherwise make its whole branch invisible to the root node until the
eviction timer (610 s) plus three `ADDR_TABLE` misses pushed the children to re-join.
The depth >= 2 watchdog (above) closes that window: a node notices within
`MESH_MONITOR_TIMEOUT_MS` (450 s) -- before eviction -- and re-claims, and the claim also
re-registers it with its parent, so the parent becomes a relay again and re-covers the
branch. The `ADDR_TABLE` miss path stays as the outer backstop (a lost initial claim, or
a node too far from its parent to overhear the aggregate).

**Duplicate addresses.** If a node hears its own address handed to a different node
device id it relinquishes it and re-joins, so no duplicate address can persist.

## Topology map

The node/link map is assembled from two reports, both travelling **rootward**
toward the root node:

* every `ADDR_CLAIM` (sent when a node (re)attaches or re-parents) carries the
  sender's **parent**, so a tree edge is learned the moment a node attaches; and
* a dedicated rootward `TOPOLOGY` frame carries the sender's **parent and the
  neighbours it hears** (with link costs), so the off-tree links are learned too.

The map has one row per node: its reported parent (`0`=none) and the set of
neighbours it hears, each with the link cost that node measured. A report
**replaces** that node's whole row; a row is dropped after `MESH_TOPO_HOLD_MS`
without a report (`MESH_TOPO_INTERVAL_MS` is the backstop; a re-parent **or a
link appearing or disappearing** reports immediately). Without that last trigger
the root's view of a node's links lagged by up to a whole backstop period, which
made the map actively misleading rather than merely late: a node could show a
neighbour its own row had been carrying for minutes.

Both report types are hop-by-hop **unicasts along the tree**, so each is
**absorbed into the map** only by a node on the reporter's rootward path --
the reporter's parent, grandparent, and so on up to the root node. It
follows that **each node's map covers the part of the tree it is on the
path for**: its own row (live) plus a row for every **descendant** (whose
reports pass through it). The **root node**, being the root, is on every
report's path and so covers the whole network. Read the local view with
`ATC+MESHTOPO?` on any node.

`TOPOLOGY` specifically is also *read* for its own address by every genuine
radio neighbour of the reporter, not just whoever absorbs it into the map:
the addressed parent checks for it while absorbing the report, and anyone
else in range (LoRa is a shared medium) checks for it too, off the
reporter's path and without absorbing anything into the map. Either way, a
hit is read as the reverse-direction cost for that node's own link to the
reporter -- see *Routing and the link-quality metric*, "Bidirectional cost".
That reverse cost **does** feed real routing
decisions (`effective_cost = max(link_cost, reverse_cost)`, used for parent
selection) -- the map itself remains a best-effort diagnostic (a missed
report is recovered by the backstop, and nothing in the routing path
depends on the *map* being complete), but the cost figures behind it are no
longer purely diagnostic once a reverse measurement exists.

## Standby root

A **standby root** is a node configured with `ATC+STANDBYROOT=1` that acts as a
shadow gateway: it **transmits nothing**, mirrors the rootward frames it overhears
to its own host over `ATC+REC` (exactly the payloads an active root would
deliver from the rootward frames it receives), and **auto-promotes** itself to
active root if the
active root stops answering. The standby role and the active-root role are
mutually exclusive (`ATC+ACTIVEROOT=1` clears standby and vice-versa).

**Shadow state.** Apart from staying silent, the standby runs the same root-side
logic as the active root. Because every rootward flow converges on the root,
a standby placed in earshot of the root overhears the **final hop** of each one
and absorbs it, shadowing the root's state:

* `ADDR_ASSIGN` and `ADDR_CLAIM` -- the address <-> device-id bindings, so its
  `ATC+REC` / `ATC+MESHTOPO` report the origin's `btaddr` like the root's; and
* `TOPOLOGY` and `ADDR_ALIVE` -- the node/link graph and liveness aggregates.

Silence is enforced at a single gate (the only radio-send call site), so this
costs **no channel load** and needs no per-path checks. The shadow map is
best-effort: a standby only learns the bindings it overhears while running, so a
node that attached before the standby booted shows a zero `btaddr` until it
re-claims (which it does on the next root restart or epoch change).

**Placement.** Put the standby within earshot of the active root *and* of the
root's direct children -- there it hears every rootward frame as it converges on the
root, plus the root's own responses. The forwarding, the shadow state, and the
failure detection all depend on that: a standby that can hear rootward frames but not the
root's nodeward frames cannot distinguish "the root is dead" from "I am out of
range".

**Liveness probe.** The standby judges the root alive on the **application-layer
ACK only** -- the nodeward frame sent back to a rootward frame's origin
(`DATA_NODEWARD` with `src` = root and `dst` = the rootward frame's source). A
`LINK_ACK` does **not** count: the root sends no rootward-frame `LINK_ACK` at
all, so the standby never sees one (a direct child's single hop is confirmed
by the app ACK instead).

That app ACK is usually sent by the **root's own firmware**, not its host: for
a WiRoc punch, `mesh_rx_data_rootward()` auto-acks from a hash check on the raw
payload the moment it decodes a valid frame (`wiroc_ack_requested()`, gated on
`service_lora_p2p_get_sendack()`), mirroring the plain-P2P auto-ack -- the host
is only handed the payload afterward, and is not involved in the ack decision
at all. So **this probe does not by itself catch a hung host**: as long as the
root's mesh firmware keeps running, it keeps auto-acking valid punches
whether or not the attached host is still processing them, since host and
module are separate failure domains (the host is a separate device talking to
this module over serial AT commands). The probe does catch a root whose
*firmware* has wedged while its radio still beacons, and a genuinely dead
radio (no beacon at all) trips the traffic-independent backstop below
regardless. With `service_lora_p2p_get_sendack()` disabled the module sends no
auto-ack at all, so an app ACK can then only come from the host explicitly
sending one -- the one configuration where this probe could incidentally also
depend on host liveness, though that is outside what this module controls.

For each rootward frame it overhears (deduplicated to one per `(type,src,dst,seq)`):

* only rootward frames heard at an SNR of at least `MESH_STANDBY_MIN_SNR` are probed, so a
  marginal reception does not read as a missed ACK;
* only **one probe is in flight at a time**, so one node's two quick rootward
  frames are not counted as two independent trials; and
* the app ACK must arrive within `MESH_STANDBY_PROBE_MS`, else the probe is a
  **miss**.

The standby promotes itself after `MESH_STANDBY_MISS_LIMIT` consecutive misses
**spread over at least `MESH_STANDBY_MIN_WINDOW_MS`** (70 s). The window is longer
than a normal root reboot, so a reboot resets the run and does **not** cause a
takeover.

Because this probe is driven by rootward frames it has two blind spots: an **idle network** --
one where no node is sending rootward frames (no punches or status messages, both
auto-acked the same way) -- gives it nothing to probe,
and a standby that **boots into an already-dead network** never hears the root and so
never arms a probe. A separate, traffic-independent
**backstop** covers both: it promotes after `MESH_STANDBY_BACKSTOP_MS` with *no*
frame from the root of any kind (beacon, nodeward frame, ACK or table). That window is
3x the root's slowest beacon interval (`MESH_BEACON_MAX_MS`), and a live root
always beacons within that interval, so it can never trip the backstop -- 270 s of
silence therefore honestly means the root is gone.

The standby never beacons or joins, and it is not a member of the tree. Because it transmits
nothing it adds **no channel load**: the control-plane occupancy and punch
throughput figures elsewhere in this document are unchanged by its presence.

**Takeover.** Promotion bumps the boot epoch (exactly like a root restart), so
every node detects the change, re-adopts its address and re-claims -- the new root
rebuilds its RAM-only allocator from those claims, then routes and delivers
rootward frames as any root does. The promotion is persisted, so it survives a power
cycle. The `ATC+MESHSTATE` field `standby` reports the role.

### Root conflict

If the old root is powered back on after a takeover it comes up believing it is
the root too -- two nodes both claiming address 1. This is resolved automatically,
by a rule every root computes identically: **the lowest node device id wins.**

A root does not serve the instant it boots. It first runs a **solo check**:
it stays silent (no beacon, no joins, no table) and broadcasts a `ROOT_QUERY`
carrying its device id, listening for `MESH_ROOT_QUERY_WINDOW_MS`. A rival root
answers:

* a **junior** root (higher device id) hears the query, sees a senior rival, and
  **demotes itself to standby** (it clears address 1, becomes the silent shadow
  root of M7, and can take over again if that root later dies);
* a **senior** root answers with `ROOT_ANNOUNCE` (its device id), so the
  booting root compares, finds the rival senior, and demotes.

If no rival answers within the window, the booting root asserts and serves. The
same comparison runs continuously, but a single rival beacon does not by itself
demote anything -- hearing one only triggers *announcing*, not the decision:

* a **serving** root that hears a **beacon** sourced from address 1 that it did
  not send (it never hears its own frames) reacts by broadcasting its own
  `ROOT_ANNOUNCE` (`mesh_root_announce_send()`) -- nothing is compared yet, this
  is just "someone else claims to be root, so let me state who I am";
* the actual decision happens only when a root *receives* a `ROOT_ANNOUNCE`
  (`mesh_rx_root_announce()`): it compares device ids and demotes **only if the
  sender's id is lower** (senior); if the sender is junior it does nothing at
  all, not even a reply -- the junior side finds out when it, symmetrically,
  receives *this* root's own announce.

So two roots that were booted apart and only later came into range resolve as
soon as each has heard the other's periodic beacon (which makes each announce)
and then each other's announce (which makes the junior one demote) -- at least
two frames exchanged, not a response to a single beacon. The `ROOT_ANNOUNCE`
comparison itself has **no debounce or repeat-count**, unlike the standby's
liveness probe: a single valid announce with a lower device id demotes
immediately. That is deliberate, not an oversight -- "lowest device id wins" is
a total order, so there is no ambiguous case to debounce against; the only way
the decision could be wrong is if the frame itself were wrong, and this code
path only runs on frames that already passed the PHY CRC. Because the rule is a
total order, exactly one root survives -- there is no tie-break and no flapping.

The check only matters while a rival is actually present: a lone root reboot pays
at most `MESH_ROOT_QUERY_WINDOW_MS` (1 s) before it serves, and a settled network
carries no `ROOT_QUERY`/`ROOT_ANNOUNCE` traffic at all.

## Tunables

All intervals live in `mesh.h` and can be adjusted without touching logic:

| Constant | Default | Purpose |
|----------|---------|---------|
| `MESH_BEACON_FAST_MS` | 2000 | fast beacon interval (start / after any topology change / root node recovering) |
| `MESH_BEACON_MAX_MS` | 90000 | adaptive beacon back-off ceiling (interval doubles while stable) |
| `MESH_BEACON_LEAF_MULT` | 3 | a leaf node beacons at this multiple of its back-off interval |
| `MESH_RELAY_HOLD_MS` | 400000 | a node counts as a relay node while a child declared itself to it within this window (>= `MESH_ALIVE_INTERVAL_MS` so liveness aggregates keep it refreshed) |
| `MESH_JOIN_INTERVAL_MS` / `MESH_JOIN_INTERVAL_MAX_MS` | 3000 / 15000 | two different ramps' starting points: the `JOIN_REQ` ramp's linear step size, and the routeless `ADDR_CLAIM` backoff's (doubling) starting interval -- neither is the other's ceiling, see `MESH_RECLAIM_MAX_MS` |
| `MESH_RECLAIM_MAX_MS` | 60000 | ceiling shared by the `JOIN_REQ` ramp and the routeless `ADDR_CLAIM` backoff, for a node with nobody in range |
| `MESH_DIRECT_CLAIM_HOLD_MS` | 15000 | how long a directly-proven path (data traffic's own `last_hop`, or a child's single-hop `ADDR_ALIVE`) outranks a periodic aggregate's *reported* bits about the same address |
| `MESH_BEACON_LEAF_MAX_MS` | derived (270000) | `MESH_BEACON_MAX_MS` x `MESH_BEACON_LEAF_MULT`: the real worst-case gap between beacons from **any** neighbour, which both the staleness bound and observed-gap tracking are sized against |
| `MESH_RX_QUEUE_SIZE` / `MESH_RX_DRAIN_MS` | 4 / 1 | received frames queued for parsing, and the delay before the drain runs (see *Receive path*) |
| `MESH_TABLE_INTERVAL_MS` | 300000 | ADDR_TABLE flood backstop period (a table change also triggers an immediate flood) |
| `MESH_TABLE_DEBOUNCE_MS` | 500 | window that coalesces table changes into one ADDR_TABLE flood |
| `MESH_CLAIM_REPEAT_MS` | 10000 | an event-driven ADDR_CLAIM is repeated once after this delay (claims are unacked end to end) |
| `MESH_ALIVE_INTERVAL_MS` | 300000 | **relay** liveness **aggregate** period (must stay well under `MESH_EVICT_MS`) |
| `MESH_ALIVE_CHILD_HOLD_MS` | 610000 | a relay node drops a child from its aggregate after this long without hearing it |
| `MESH_EVICT_MS` | 610000 | root-node eviction grace |
| `MESH_MONITOR_TIMEOUT_MS` | 450000 | depth >= 2 node: no parent aggregate for this long -> re-claim (1.5x `MESH_ALIVE_INTERVAL_MS`; must stay under `MESH_EVICT_MS`) |
| `MESH_RECOVER_MS` | 10000 | root-node post-boot recovery window |
| `MESH_LINK_RETRIES` | 1 | link retransmits (timeout is derived, see MAC) |
| `MESH_LINK_ACK_MARGIN_MS` | 100 | implicit-ACK timeout margin on top of `2x` a frame's own airtime; independent of `MESH_TIMER_PERIOD_MS` |
| `MESH_LINK_ACK_MIN_MS` | 400 | floor on that implicit-ACK timeout, so a very fast datarate still leaves the next hop room to reply |
| `MESH_TX_BACKOFF_MIN_MS` / `MESH_TX_BACKOFF_MAX_MS` | 40 / 1280 | queued-frame backoff after a refused send (window bounds, doubles per attempt; the delay waited is drawn from the window's upper half, so 20-40 ms at first) |
| `MESH_TX_FAST_MS` / `MESH_TX_FAST_JITTER_MS` | 10 / 30 | fast drain delay for a point-to-point frame (base + random jitter) before it is sent, instead of waiting for the 200 ms housekeeping tick |
| `MESH_DEFAULT_TTL` | 4 | max hops: frame TTL, and the tree depth a node will attach at |
| `MESH_NEIGHBOR_MAX` | 8 | tracked neighbours per node |
| `MESH_PARENT_HYSTERESIS` | 1 | cost margin required to switch parent |
| `MESH_TOPO_INTERVAL_MS` | 300000 | topology-report backstop period (a re-parent, or a neighbour appearing/being evicted, also triggers an immediate report) |
| `MESH_TOPO_HOLD_MS` | 900000 | the root node drops a node's map row after this long without a report |
| `MESH_TOPO_MAX_NEIGH` | 8 | max neighbours carried in one `TOPOLOGY` report (= `MESH_NEIGHBOR_MAX`) |
| `MESH_STANDBY_PROBE_MS` | 5000 | standby root: how long to wait for the app ACK after a rootward frame |
| `MESH_STANDBY_MISS_LIMIT` | 2 | standby root: consecutive unacked rootward frames before the root is deemed dead |
| `MESH_STANDBY_MIN_WINDOW_MS` | 70000 | standby root: the misses must span at least this long (a shorter reboot does not promote) |
| `MESH_STANDBY_BACKSTOP_MS` | 270000 | standby root: no frame from the root for this long -> promote (3x `MESH_BEACON_MAX_MS`) |
| `MESH_STANDBY_MIN_SNR` | -6 | standby root: only rootward frames heard at least this well (dB) are probed |
| `MESH_ROOT_QUERY_WINDOW_MS` | 1000 | booting root: listen for a rival root this long before serving |
| `MESH_ROOT_QUERY_RETRY_MS` | 300 | booting root: re-broadcast the `ROOT_QUERY` this often while listening |

**Adaptive beacon.** Each node's beacon interval starts at `MESH_BEACON_FAST_MS`
and **doubles per stable interval** up to `MESH_BEACON_MAX_MS`, and is **reset to
fast** on join, re-attach, parent change, epoch change or when a better candidate
appears. Parent staleness is measured from the *neighbour's* observed pace, not
ours (see *Routing and the link-quality metric*). The root node keeps its
`MESH_RECOVER_MS` fast window after boot, then backs off too. Trade-off (accepted):
failure detection slows down once backed off.

**Leaf suppression.** A **leaf node** -- a joined node that no other node routes
through -- is on nobody's path, so it only needs to advertise itself as a
*potential* parent rather than maintain a live route. It therefore beacons at
`MESH_BEACON_LEAF_MULT` x its back-off interval (3x, so ~270 s in steady state),
cutting the dominant control-plane term (most nodes in a convergecast tree are
leaf nodes). A node is a **relay node** while a child declared itself to it **addressed
to it** within `MESH_RELAY_HOLD_MS` -- via a rootward unicast (`DATA_ROOTWARD` or `ADDR_CLAIM`), a
liveness aggregate, or that child's own beacon (the only signal that another node has
selected it as its parent); relay nodes and the
root node beacon at the full `MESH_BEACON_MAX_MS` rate. On the leaf-node -> relay-node
transition the beacon resets to fast so the new child can track us promptly.
Trade-off (accepted): discovering a leaf node as a parent takes up to one leaf-node
interval, so re-parenting onto a former leaf node is slower (its parent-side liveness
is unaffected -- the leaf node's own `ADDR_ALIVE` aggregate keeps it alive at the relay
node within one interval, and at the root node -- via that relay node -- regardless).

**Flood relay.** A flood is re-broadcast once per receiving node (deduped on
`(src,seq)`), so one flood costs one transmission per relay node. Floods whose
recipients are all **attached** nodes -- `ADDR_TABLE` -- are
relayed only by **relay nodes** (not leaf nodes, the same signal as leaf suppression): a
node with no children has no downstream node, so its re-broadcast reaches nobody
that has not already seen the frame, while the routing tree guarantees every
attached node still receives the flood from its own parent. `DATA_NODEWARD` is not a
flood at all: it is **steered** down the tree, re-broadcast only by the node whose
child's subtree bitmap contains the target (see the message table and "Downlink").
Floods that must
reach an **unattached** node -- `JOIN_REQ`, `ADDR_ASSIGN` and the flooded
`ADDR_CLAIM` fallback -- are relayed by **every attached node**, because the target may
not yet have a parent whose forward it could rely on. **Unattached nodes relay
nothing**, and the root node terminates a `JOIN_REQ` instead of extending it: a
joiner's re-broadcast of the echo of its own request adds no coverage it does not
already have, and it puts that node on the air exactly while the root node is
answering -- which costs the joiner the `ADDR_ASSIGN` it is waiting for.

## Narrowband operation

The mesh is designed to run at **31.25 kHz bandwidth** (the RAK bandwidth *enum*
index `7`; "32 kHz" is really 31.25 kHz) with SF5-SF8, or at **10.4 kHz**
(index `4`) with SF5-SF6. Set it with
`ATC+P2PM=0:<freq>:<sf>:<bw idx>:<cr>:...` (the leading `0` is the mandatory
runtime-config selector) -- `service_lora_p2p_set_bandwidth()` takes the raw
index, so `7` or `4` passes straight through.

The firmware computes airtimes from the live radio parameters
(`service_lora_p2p_get_sf()/_get_bandwidth()`) using
`Tsym = 2^SF / BW` and
`n = 8 + max(ceil((8L - 4SF + 28 + 16)/(4(SF - 2DE))), 0) * (CR + 4)`.
At **SF5 and SF6** the SX126x drops the `+8` from that numerator (20 header bits,
not 28) and the preamble carries 6.25 rather than 4.25 extra symbols; the
implementation special-cases both, so the figures below hold across the range.
For the frame sizes (CR 4/5, preamble 8, CRC on), computed airtimes are (10.4 kHz
costs roughly 3x as long on air as 31.25 kHz at the same SF, since
`Tsym = 2^SF / BW` scales inversely with bandwidth; 10.4 kHz only runs SF5-SF6):

| on-air frame | bytes | 31.25 kHz SF5 | 31.25 kHz SF6 | 31.25 kHz SF7 | 31.25 kHz SF8 | 10.4 kHz SF5 | 10.4 kHz SF6 |
|---|---|---|---|---|---|---|---|
| BEACON | 4 | 38 ms | 66 ms | 123 ms | 246 ms | 114 ms | 197 ms |
| LINK_ACK | 4 | 38 ms | 66 ms | 123 ms | 246 ms | 114 ms | 197 ms |
| ADDR_TABLE | 5 | 38 ms | 76 ms | 123 ms | 246 ms | 114 ms | 228 ms |
| ADDR_ALIVE | 5 | 38 ms | 76 ms | 123 ms | 246 ms | 114 ms | 228 ms |
| JOIN_REQ / ADDR_ASSIGN | 9 | 49 ms | 87 ms | 164 ms | 287 ms | 145 ms | 259 ms |
| ADDR_CLAIM | 10 | 49 ms | 87 ms | 164 ms | 287 ms | 145 ms | 259 ms |
| TOPOLOGY (8 neighbours, worst case) | 20 | 69 ms | 127 ms | 226 ms | 410 ms | 207 ms | 382 ms |
| DATA (15-byte payload) | 18 | 64 ms | 117 ms | 205 ms | 369 ms | 191 ms | 351 ms |
| DATA (7-byte payload) | 10 | 49 ms | 87 ms | 164 ms | 287 ms | 145 ms | 259 ms |
| DATA (27-byte payload) | 30 | 90 ms | 158 ms | 287 ms | 492 ms | 268 ms | 474 ms |

(BEACON and ADDR_ALIVE/ADDR_TABLE cross LoRa's per-symbol payload-count boundary
differently at SF5/SF6 despite being only 1 byte apart, so their airtimes genuinely
diverge there -- it is not a rounding artifact.)

**Effective per-hop ACK timeout (`ackms`).** `ATC+MESHSTATE?` reports
`mesh_link_ack_timeout_for()`'s result for a representative 35-byte frame
(`MESH_HEADER_SIZE + 32`) -- `~2x` that frame's airtime plus
`MESH_LINK_ACK_MARGIN_MS` (100 ms -- covers the next hop's own fast-forward
dispatch delay, `MESH_TX_FAST_MS` + `MESH_TX_FAST_JITTER_MS`, plus radio/ISR
turnaround slack; deliberately independent of the `MESH_TIMER_PERIOD_MS`
housekeeping tick), floored at `MESH_LINK_ACK_MIN_MS` (400 ms) (see *MAC /
link reliability*):

| | SF5 | SF6 | SF7 | SF8 |
|---|---|---|---|---|
| 31.25 kHz | **400 ms** (floored) | 458 ms | 716 ms | 1248 ms |
| 10.4 kHz | 696 ms | 1170 ms | -- | -- |

This is a representative figure, not a single value applied everywhere: the
real per-hop timeout is computed per frame from that frame's own length, so a
short control frame (a 4-byte `LINK_ACK` or `BEACON`) gets a noticeably
shorter window than 35 bytes implies -- e.g. at 31.25 kHz/SF8 a 4-byte frame's
raw timeout is `2x246 + 100 = 592 ms`, well under the 1248 ms above.

Two structural facts matter: the **fixed per-frame cost** (preamble + header symbols
= 12.25 symbols) is large -- at SF7 a 4-byte ACK spends ~40% of its airtime on the
preamble, so *fewer, larger frames beat many small frames* -- and the **proportional**
terms (the 3-byte header and the per-hop ACK) never amortise, while only the
**fixed-rate** control terms do.

The overhead budget is `[header + per-hop ACK + beacons + liveness + table] / data
airtime`. The design cuts it several ways: **4-bit addresses (14 non-root nodes max)** roughly
halve the beacon term, the **adaptive beacon** back-off plus **leaf suppression**
(only relay nodes and the root node beacon at the full rate) cut the steady-state beacon
term by the interval ratio, **frame slimming** (1-byte beacons, 2-byte ADDR_TABLE,
header-field reuse) shrinks every control frame, the **rootward `ADDR_CLAIM`** reaches
the root node hop-by-hop (flooding only when a node is route-less) instead of the
`O(N)` of a flood, and the **aggregated `ADDR_ALIVE`** collapses per-node liveness into
one single-hop subtree bitmap per **relay** node (a leaf sends nothing), so the liveness
plane is `O(F)` transmissions per round independent of tree depth. The host can
**measure** the resulting ratio live via `ATC+MESHSTATE?` (`overhead%`, reported as
the control share of the airtime this node transmitted, `0`-`100`). The per-hop
ACKs are a proportional control term (up to two per exchange, one per leg), so
they keep that share above zero however much data flows.

### Control-plane occupancy

The tables above are **per-frame costs in milliseconds**; this section measures how
much of the channel the **module-generated** control plane occupies by itself (no data
traffic), as a percentage of wall-clock time -- i.e. the fraction of the time the single
channel is busy with mesh housekeeping. The figures count **beacons, `ADDR_ALIVE`
aggregates and the `ADDR_TABLE` flood**, and exclude `LINK_ACK` (which only exists
alongside a nodeward frame) and application data. `ADDR_CLAIM`s and `TOPOLOGY` reports are
event-driven (plus a slow backstop) and contribute negligibly in steady state, so they
are not counted. Everything is derived from the airtimes above and the
live tunables: relay nodes and the root node beacon every `MESH_BEACON_MAX_MS` (90 s),
a leaf node every `3x` that (270 s); every **relay** node sends a single-hop `ADDR_ALIVE`
aggregate (5 bytes) once per `MESH_ALIVE_INTERVAL_MS` (300 s) -- **one frame per relay node,
independent of depth** -- while a leaf node is covered by its parent; the root node
floods `ADDR_TABLE` on the
`MESH_TABLE_INTERVAL_MS` backstop (300 s), relayed by non-leaf nodes only. `<nodes>` is
`N` (non-root nodes); the tree is rooted at the root node with depth `<= 4`.

With `B4` = airtime of a 4-byte beacon, `A5` = airtime of a 5-byte `ADDR_ALIVE`,
`T5` = airtime of a 5-byte `ADDR_TABLE`, and `F` / `L` the non-leaf / leaf counts:

```
beacon%   = F*B4/900  + L*B4/2700
liveness% = (F-1)*A5/3000        (one single-hop aggregate per non-root relay;
                                  the root node does not send one)
table%    = F*T5/3000            (root flood + one relay per non-leaf node)
```

`SD` below is the sum of node depths (the rootward hop-cost); liveness does not scale
with it.

| topology | F = non-leaf nodes (incl. root node) | L = leaf nodes | SD = sum of node depths |
|---|---|---|---|
| deep tree (max rootward hops -- fewest relay nodes) | 4 | N-3 | 4N-6 |
| average 1.5 hops (2-level: floor(N/2) at depth 1, the rest at depth 2) | 1+floor(N/2) | ceil(N/2) | ~1.5N |
| average 2 hops (balanced 3-level) | ~1+2N/3 | ~N/3 | ~2N |

**Control-plane occupancy, % of wall-clock time (LINK_ACK and data excluded)**

| topology | nodes (non-root) | 31.25 kHz SF5 | 31.25 kHz SF6 | 31.25 kHz SF7 | 31.25 kHz SF8 | 10.4 kHz SF5 | 10.4 kHz SF6 |
|---|---|---|---|---|---|---|---|
| **deep tree**              | 4  | 0.3% | 0.5% | 0.9% | 1.8% | 0.8% | 1.5% |
|                           | 9  | 0.3% | 0.6% | 1.1% | 2.2% | 1.0% | 1.8% |
|                           | 14 | 0.4% | 0.7% | 1.3% | 2.7% | 1.2% | 2.2% |
| **average 1.5 hops**       | 4  | 0.2% | 0.4% | 0.7% | 1.4% | 0.7% | 1.2% |
|                           | 9  | 0.4% | 0.7% | 1.3% | 2.6% | 1.2% | 2.1% |
|                           | 14 | 0.6% | 1.1% | 2.0% | 4.1% | 1.9% | 3.4% |
| **average 2 hops**         | 4  | 0.3% | 0.5% | 0.8% | 1.6% | 0.8% | 1.4% |
|                           | 9  | 0.5% | 0.9% | 1.6% | 3.3% | 1.5% | 2.7% |
|                           | 14 | 0.8% | 1.4% | 2.4% | 4.9% | 2.3% | 4.1% |

The idle control plane stays within a few percent even at the slowest datarates. The
worst cell -- the average-2-hop 14-node tree at **31.25 kHz/SF8** -- reaches 4.9%,
**beacon-dominated** (beacons 3.2%, table 0.8%, liveness 0.8%); 10.4 kHz's own worst
cell (the same topology at SF6) reaches 4.1%, still below it, since 10.4 kHz tops out
at SF6 rather than SF8. The aggregated liveness term is `O(F)` (relay count) and
depth-free, and only relay nodes send one, so the adaptive/leaf beacon back-off is the
remaining lever on the worst case. Churn adds
change-triggered `ADDR_TABLE` floods on top of the backstop counted here.

**Control-plane target.** The design goal is that this module-generated traffic
(beacons, liveness aggregates and the table flood -- everything counted here) stays
**under 10%
of total wall-clock time**. `LINK_ACK` is deliberately excluded from both the
target and the table: it is a per-hop cost that scales with data traffic, not a
fixed control-plane load. At the 300 s liveness-aggregate interval the target holds for
**every
topology up to 14 nodes across every datarate this mesh runs at -- 31.25 kHz/SF5-SF8
and 10.4 kHz/SF5-SF6** (worst cell: the average-2-hop 14-node tree at 31.25 kHz/SF8, 4.9%).

### Punch throughput

A WiRoc *punch* round trip costs: one **rootward** `DATA` (15-byte payload -> 18-byte
frame) over `d_avg` hops; one **nodeward** ACK `DATA` (7-byte payload
-> 10-byte frame) **steered back down the tree**, so it also costs `d_avg` hops rather than one
transmission per relay node (a relay's rootward pending is retired by overhearing this
application ACK, so the root spends no separate LINK_ACK on the rootward frame); and one
**`LINK_ACK`** from that nodeward frame's target -- its last hop terminates at a node
with no forward left to overhear. (Here `airN` is the airtime of an N-byte frame, so
`air4` is a 4-byte `LINK_ACK`, `air10` a 10-byte nodeward frame and `air18` an
18-byte rootward frame.) One exchange is therefore `d_avg*(air18 + air10) + air4`
of airtime when the origin is not a direct child, and `d_avg*(air18 + air10)` (no LINK_ACK)
when it is: a punch from a **direct child** of the root node crosses no relay,
so both of its single hops are left to the application-layer ACK. The network-wide rate
(one exchange at a time, error-free channel, no
retransmits) is `60 / exchange` punches per minute. Retries, busy backoff and per-hop
implicit-ACK waits make these figures upper bounds. They are also **airtime only** --
the store-and-forward wait between hops is quantified under *Realistic throughput* below.

**Punches per minute, network-wide** (15-byte rootward frame / 7-byte nodeward frame;
the `LINK_ACK` term is included for every origin, so a punch from a direct child is
slightly faster than shown).

`nodes` is the number of **non-root nodes** (the root node, address 1, is not
counted); `d_avg` is the **mean hop count** from a node to the root node (the
rootward frame's hop cost, and -- since the ACK is steered back down the same
tree -- the nodeward frame's too); and the remaining columns are **punches per
minute** at that bandwidth and spreading factor.

| topology | nodes (non-root) | `d_avg` (mean hops to root) | 31.25 kHz SF5 | 31.25 kHz SF6 | 31.25 kHz SF7 | 31.25 kHz SF8 | 10.4 kHz SF5 | 10.4 kHz SF6 |
|---|---|---|---|---|---|---|---|---|
| **deep tree**              | 4  | 2.5  | 187 | 104 | 57 | 32 | 63 | 35 |
|                           | 9  | 3.3  | 146 | 81 | 45 | 25 | 49 | 27 |
|                           | 14 | 3.6  | 135 | 75 | 41 | 23 | 45 | 25 |
| **average 1.5 hops**       | 4  | 1.5  | 289 | 161 | 89 | 49 | 97 | 54 |
|                           | 9  | 1.6  | 274 | 153 | 84 | 46 | 92 | 51 |
|                           | 14 | 1.5  | 289 | 161 | 89 | 49 | 97 | 54 |
| **average 2 hops**         | 4  | 2.0  | 227 | 127 | 70 | 39 | 76 | 42 |
|                           | 9  | 2.0  | 227 | 127 | 70 | 39 | 76 | 42 |
|                           | 14 | 2.1  | 218 | 121 | 67 | 37 | 73 | 41 |

Because the ACK is steered, the **exchange cost depends only on the hop count
`d_avg`**, not on the number of relay nodes (see below).

### Why the balanced trees win

Both legs are **unicasts of `d_avg` hops**, so the exchange cost tracks the hop count
and nothing else. A balanced tree puts most nodes one or two hops
from the root node, so both the rootward frame and the steered ACK are short. The three N=14
shapes (`r` = relay node, `l` = leaf node):

deep tree (max rootward hops):

```
       M r
       |
       a r
       |
       b r
       |
       c r
  +-+-+-+-+-+-+-+-+-+-+
  l l l l l l l l l l l   (11 leaf nodes)
relay nodes = 4 (M,a,b,c)   d_avg = 3.6
```

average 1.5 hops:

```
          M r
  +-+-+-+-+-+-+-+
  a b c d e f g         (7 relay nodes at depth 1)
  | | | | | | |
  l l l l l l l         (7 leaf nodes at depth 2)
relay nodes = 8 (M + 7)   d_avg = 1.5
```

average 2 hops:

```
            M r
  +-+-+-+-+
  a b c d               (4 relay nodes at depth 1)
  | | | | \
  e f g h  i            (5 relay nodes at depth 2)
  | | | |  |
  l l l l  l            (5 leaf nodes at depth 3)
relay nodes = 10 (M + 4 + 5)   d_avg = 2.1
```

Worked out at **31.25 kHz/SF8** -- the slowest, most airtime-expensive config this mesh
runs at, so the hop-count effect the three shapes illustrate is the most pronounced
(`air18` = 369 ms, `air10` = 287 ms, `air4` = 246 ms; see the airtime table above):

| tree | rootward unicast `d_avg x 369 ms` | `LINK_ACK` (target) | steered ACK unicast `d_avg x 287 ms` | exchange | punches/min |
|---|---|---|---|---|---|
| deep tree | 1328 ms | 1 x 246 = 246 ms | **3.6 x 287 = 1033 ms** | 2607 ms | 23 |
| average 1.5 hops | 554 ms | 1 x 246 = 246 ms | **1.5 x 287 = 431 ms** | 1231 ms | **49** |
| average 2 hops | 775 ms | 1 x 246 = 246 ms | **2.1 x 287 = 603 ms** | 1624 ms | 37 |

(`LINK_ACK` is a 4-byte frame -- 246 ms at SF8 -- sent only by the nodeward frame's
target for the last hop of the return leg; it is absent for a punch whose origin is a direct
child.)

So the **average 1.5-hop tree** is the best case: it has the shortest rootward frames *and* the
shortest steered ACK. The deep tree is the worst case for throughput (longest paths
on both legs), even though it stays the best for the idle control plane, where the
relay-count terms (beacons, aggregates, table flood) dominate -- the two optima differ.
Steering the ACK along the subtree bitmaps costs no extra wire: the bitmaps are already
on air in the `ADDR_ALIVE` aggregates, so no reverse source-route is needed.

### Realistic throughput (store-and-forward included)

The tables above count **on-air airtime only** -- an exchange is the frames packed
edge-to-edge, `d_avg*(air18+air10)+air4` (the same formula as *Punch throughput*
above), as if a relay forwarded the instant it
heard a frame. In practice each hop also pays a **store-and-forward wait**: every
transmission is queued and drained later, so the gap between hearing a frame and
forwarding it is dead air. That wait is set by whichever drains the queue first:

* the **fast forward path** -- a point-to-point frame (data, claim,
  topology) arms a one-shot timer that drains it `MESH_TX_FAST_MS` (10 ms) plus a
  random jitter of up to `MESH_TX_FAST_JITTER_MS` (30 ms) later; and
* the **housekeeping tick** -- a broadcast/flood frame (dst = NONE) waits for the
  next `MESH_TIMER_PERIOD_MS` (200 ms) tick, whose per-node phase is what spreads
  competing flood relays.

The punch exchange is point-to-point, so its relayed hops -- and the nodeward frame's
`LINK_ACK` -- ride the fast path (the origin's rootward frame and the root's
nodeward-frame first hop are host-originated and sent immediately). **Every relayed
hop waits on average 25 ms** (`10 + 30/2`), uniformly 10-40 ms, instead of half a
tick. The exchange has about `d_avg` hops on the rootward leg and `d_avg` on the
steered-ACK leg, so add roughly

```
T_real  ~=  d_avg*(air18 + air10) + air4  +  2*d_avg*25 ms
             \_____ airtime (as tabulated) ____/   \_ fast store-and-forward, mean _/
```

Because the fixed per-hop term is small (25 ms), it is **not SF-scaling-dominated**:
it is a modest, roughly constant penalty that the long SF8 frames already dwarf.
The result is a **practical upper bound**:

| topology | nodes (non-root) | 31.25 kHz SF5 | 31.25 kHz SF6 | 31.25 kHz SF7 | 31.25 kHz SF8 | 10.4 kHz SF5 | 10.4 kHz SF6 |
|---|---|---|---|---|---|---|---|
| **deep tree**              | 4  | 135 | 86 | 51 | 30 | 56 | 32 |
|                           | 9  | 104 | 66 | 40 | 23 | 43 | 25 |
|                           | 14 | 96 | 61 | 37 | 22 | 40 | 23 |
| **average 1.5 hops**       | 4  | 212 | 134 | 80 | 46 | 87 | 51 |
|                           | 9  | 201 | 127 | 76 | 44 | 82 | 48 |
|                           | 14 | 212 | 134 | 80 | 46 | 87 | 51 |
| **average 2 hops**         | 4  | 165 | 105 | 62 | 36 | 68 | 40 |
|                           | 9  | 165 | 105 | 62 | 36 | 68 | 40 |
|                           | 14 | 158 | 100 | 60 | 35 | 65 | 38 |

Like the tables above these are **punches per minute** for a single closed-loop flow
(the host sends the next punch only after the previous ACK). The per-hop term is a
**mean**: a hop that is retried (implicit-ACK timeout `2*airtime + 100 ms`, up to
`MESH_LINK_RETRIES` times) adds more, and a refused send (randomised
backoff drawn from a doubling window, 20-40 ms at first) adds more again. The
channel is also shared: per-node backoff serializes competitors,
so a busy network lands below these figures. In short, a half-duplex store-and-forward
mesh can **never fill the air** -- a relay must finish receiving before it can transmit
-- so treat these as the practical ceiling, not a guarantee.

## Files

| File | Role |
|------|------|
| `mesh.h` / `mesh.cpp` | mesh engine: config, join, routing, MAC, recovery, topology map, standby root |
| `mesh_wire.h` / `mesh_wire.cpp` | pure 3-byte header codec (host-tested) |
| `mesh_alloc.h` / `mesh_alloc.cpp` | pure root-node address allocator (host-tested) |
| `mesh_route.h` / `mesh_route.cpp` | pure link metric + parent selection (host-tested) |
| `lbt.h` / `lbt.cpp` | listen-before-talk: noise-floor estimate (boot, then refreshed), adaptive threshold (the step function is host-tested) |
| `wiroc_msg.h` / `wiroc_msg.cpp` | pure WiRoc application message types: codes, lengths, interleaving, the ACK hash and frame shape (see *Application message-type dependency reference* above) |
| `custom_at.cpp` | AT integration (`MESH`/`ACTIVEROOT`/`STANDBYROOT`/`MESHSTATE`/`MESHTOPO`, `SEND`/`REC`) |
| `MessageQueue.h` | `SourceAddr` carried from RX to `ATC+REC` |
| `test/` | host `g++` unit tests for the pure modules |

## Testing

* **Host unit tests** (no target needed):
  `g++ -std=c++17 -Wall -Wextra -I. test/mesh_wire_test.cpp mesh_wire.cpp -o /tmp/t && /tmp/t`
  (same for `mesh_alloc_test`, `mesh_route_test`, `lbt_adapt_test`).
* **Build check** against the real target flags:
  `arduino-cli compile -b rak_rui_wiroc:stm32:WisDuoRAK3172TBoard .`
* **Lab, 2 devices**: set a node device id on each (`ATC+MESHNODEDEVICEID=<12 hex>`), enable mesh,
  designate one as the root node -> the other node joins and is assigned an address; its
  `ATC+SEND` arrives at the root node's `ATC+REC` with `srcaddr` = its own address; an
  app-level ACK sent back with `ATC+SEND=<addr>:...` reaches it.
* **Narrowband**: run two devices at `ATC+P2PM=0:<freq>:<sf>:7:<cr>:...` (31.25 kHz) for SF5
  and SF8, and at `ATC+P2PM=0:<freq>:<sf>:4:<cr>:...` (10.4 kHz) for SF5 and SF6; verify
  join, rootward traffic, nodeward traffic, and that `ATC+MESHSTATE?`
  reports the derived `ackms` and the measured `overhead%`.
* **Lab, multi-hop**: three nodes in a line with the far one out of the root node's
  range -> it reaches the root node through the middle relay node; perturb SNR and confirm
  the cost-based parent choice and hysteresis.
* **Topology map**: confirm `ATC+MESHTOPO?` on the root node lists every attached
  node with its parent and heard neighbours; force a node to re-parent (move it or
  perturb SNR) and confirm its row's parent updates within one report (immediately,
  via the re-claim), and that a powered-off node's row disappears after
  `MESH_TOPO_HOLD_MS`. On a non-root node `ATC+MESHTOPO?` shows its own row plus
  its descendants' rows and nothing outside its subtree; on the root node it shows
  every node.
* **Failure / recovery**: power off a relay node -> its children re-attach; reboot the
  root node -> nodes re-claim on the new epoch and are back within one or two beacon
  intervals. Reboot a non-root node -> it keeps / re-joins its address.
* **Standby root**: set `ATC+STANDBYROOT=1` on a node placed near the root node
  and confirm (a) it forwards the rootward traffic to its own `ATC+REC`, (b) it emits
  nothing (sniff; no beacon/join), (c) `ATC+MESHSTATE?` reports `standby=1` while
  `ACTIVEROOT`/address are 0, and (d) it does **not** promote while the root node
  answers. Power off the root node: confirm it keeps forwarding for
  `MESH_STANDBY_MIN_WINDOW_MS` and then promotes (epoch bump), and the other nodes
  re-claim and re-attach to it. Power-cycle the root node (a reboot shorter than the
  window): confirm **no** promotion. Also confirm a reboot of the root node's **host**
  (radio still up) eventually promotes -- the app-ACK probe, not the beacon, is what
  detects it.
* **Root conflict**: after a standby has promoted, power the old root back on.
  Confirm it does **not** immediately beacon (listen for `MESH_ROOT_QUERY_WINDOW_MS`),
  that exactly one of the two keeps address 1 (the one with the lower device id, per
  `ATC+MESHNODEDEVICEID?`), and that the other reports `standby=1`. Confirm nodes do
  not churn (no repeated re-claims) once the conflict resolves, and that a lone root
  reboot is back to serving within ~1 s.
* **Flood pruning / change-triggered table**: add a node and confirm the root node
  emits an `ADDR_TABLE` within ~`MESH_TABLE_DEBOUNCE_MS` (sniff, or watch the new
  node's fast adoption) rather than waiting for the backstop; confirm a fresh
  multi-hop node keeps reconciling (no rising table-miss / no spurious re-join),
  i.e. its parent still relays the table. Confirm a leaf node does not re-broadcast
  `ADDR_TABLE` while a relay node does, and that a `DATA_NODEWARD` is re-broadcast only
  by the branch whose subtree bitmap contains the target (a relay node off that branch
  stays silent).
* **Channel access (backoff, LBT)**: confirm no path runs a CAD (nothing blocks
  the host's reply window, the ACK follows its frame promptly), and that a queued
  module frame refused by a busy radio keeps retrying after the randomised
  backoff once the radio frees up. Hold the channel busy with a second
  transmitter and confirm a mesh still converges without listen-before-talk.
  On a quiet site `ATC+LBT?` with no `ATC+LBT` typed must report an adaptive
  threshold about 8 dB above the reported noise floor (`<threshold>:<RSSI>:<noise>`,
  e.g. `-92:-101:-100:3`), and it must differ between a quiet and a noisy room --
  the same firmware, no configuration. Set `ATC+LBT=0:10` and confirm the reported
  threshold moves to about `noise + 10` and the last field reads `10`, also
  after a reboot. Then fix it (`ATC+LBT=-100`, persisted
  across a reboot -- read it back with `ATC+LBT?`), hold the channel busy at
  above-threshold power, and confirm `ATC+SEND` returns `AT_BUSY_ERROR`, the punch
  gets no ACK, and the queued mesh traffic resumes once the interferer stops.
  Then send a fresh `ATC+P2P`/`ATC+P2PM` and confirm `ATC+LBT?` is adaptive
  again (a typed `ATC+LBT=0` does the same).
* **Regression**: with mesh disabled the P2P punch / double-punch ACK+hash path is
  unchanged (and no `srcaddr` byte is added).

## Limitations

* The active root node is a single point of failure unless a **standby root** is
  deployed. The standby makes the recovery automatic but is itself constrained: it
  must be placed where it hears both the rootward frames and the root's nodeward frames, and its
  probe is blind to traffic that is legitimately never acknowledged at the
  application layer (such traffic is read as a missed ACK). An old root that
  reappears after a takeover is resolved automatically by the **root conflict**
  rule (lowest device id wins, see above), but note the choice is by device id, not
  by "who was there first": the node with the lower device id keeps address 1, which
  may be the *promoted* node rather than the returning one, so the active gateway can
  change. Recovery from a genuinely deaf or wedged side is still manual. Two
  roots that are RF-isolated from each other (out of range, obstructed, or
  just deployed far apart) never learn the other exists: the root-conflict
  rule only runs because both roots directly exchange
  `ROOT_QUERY`/`ROOT_ANNOUNCE` or overhear each other's beacon, so without that
  contact both keep serving their own side indefinitely, with nothing at the
  protocol level to detect or resolve it -- a person has to notice two active
  roots and power one down. And while the standby's app-ACK probe does catch a
  root whose mesh *firmware* has wedged while its radio still beacons (see
  *Liveness probe* above), it does **not** by itself catch a **hung host**: the
  ack it watches for is normally generated by the root's own firmware, not its
  host, so the root keeps looking alive to the rest of the mesh however
  unresponsive its attached host actually is -- the module and the host are
  separate failure domains, and this protocol has no visibility into the
  host's own liveness. Recovering from a hung host, specifically, needs a
  watchdog on the host side; the mesh layer cannot detect or promote around it
  at all.
* A **direct child** of the root node gets no `LINK_ACK` in either direction, so neither
  its rootward frame nor a nodeward frame to it is retransmitted at the mesh layer -- both rely entirely
  on the application-layer ACK (and retry). This is safe only because WiRoc's protocol
  acknowledges its messages; a direct child whose traffic is *not* acknowledged at the
  application layer has no link-layer retry (a deeper node still does, via the implicit
  ACK).
* The 4-bit space caps the network at 14 non-root nodes; addresses are recycled on eviction.
* `hops` is 3 bits (max 7 hops, we cap at 4) and `seq` is 5 bits (32-value dedup
  window, matching `MESH_DEDUP_SIZE`).
* The beacon `cost` is **6 bits** -- the low 5 in the payload byte plus a 6th
  smuggled into the header `dst`, which a broadcast beacon never otherwise uses --
  so the path cost must stay `<= 63`. With `hops <= 4` and a worst per-hop charge of
  `MESH_LINK_COST_WORST + 1` (10, the "+1 per hop" folded in) the ceiling is 40,
  which fits with headroom. The 5-bit payload field alone would not: it was the
  arrival of the cost-9 "avoid" band that forced the 6th bit.
* The beacon epoch is 3 bits, so a root-node reboot that is a multiple of 8 while a
  node was deaf is caught by the `ADDR_TABLE` bitmap miss (the node sees its bit clear
  for `MESH_TABLE_MISS_LIMIT` floods and re-joins), not by a periodic claim.
* A nodeward frame is steered along the tree by the `ADDR_ALIVE` subtree bitmaps rather
  than a recorded reverse source-route. The steer is
  best-effort: it needs the bitmaps to be current, so a node whose parent has not yet
  reported it -- e.g. a relay node that just rebooted and has not heard a silent leaf
  child re-claim -- is unreachable by a nodeward frame until the next aggregate or
  re-join; the application-layer ACK / retry is the backstop.
* The topology **map itself** is **diagnostic only** and, on a non-root node,
  **partial**: a node learns its own row plus its descendants' rows (the
  reports it forwards rootward), while the root node -- being on every
  report's path -- sees the whole graph. It is built from best-effort
  reports, each link is reported from one measuring side at a time (so the
  graph is directed), and only a node's own row is live -- every other row
  is as fresh as that node's last report (until `MESH_TOPO_HOLD_MS`).
  Nothing in the routing path depends on the *map* being complete or
  current. The underlying costs are a different matter, though: a node
  overhearing a nearby `TOPOLOGY` report (whether or not it is on that
  report's path) does feed the reverse-direction figure it carries into its
  own `effective_cost` for that link, which *does* drive parent selection
  (see *Routing and the link-quality metric*, "Bidirectional cost") -- it is
  specifically the stored, displayed map that stays a side effect, not the
  routing-relevant data itself.
* Mesh and P2P mode must not share a channel at the same time (mode is exclusive,
  and no magic byte distinguishes the two framings).
