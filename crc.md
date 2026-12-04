# Plan: deliver data to the host on a CRC error (hardware CRC kept on)

## Context

Mesh modes now run with hardware CRC enabled (`crcon=1` via `ATC+P2PM`),
which fixed a real bug: corrupted `ADDR_CLAIM`/beacon/topology frames were
reaching `mesh_handle_rx()` and polluting root's allocation table with
garbled device_ids (the "ghost allocation" mystery this session spent a
long time chasing). CRC protects the mesh control plane correctly, because
those frame types have no equivalent application-layer error correction to
fall back on.

But CRC is a single, per-channel hardware setting -- the radio can't enforce
it for one message type and not another, because it doesn't know what kind
of frame it is until software decodes the header, which only happens *after*
the hardware has already accepted or rejected the frame. The collateral
damage: a `DATA_UPLINK`/`DATA_DOWNLINK` frame carrying a punch payload that
fails the LoRa PHY's CRC is now *also* dropped at the hardware level, even
though the host's own Reed-Solomon ECC (`LoraRadioMessagePunchReDCoSRS` and
friends) could sometimes still recover it. Traced `radio.c`: `IRQ_CRC_ERROR`
never calls `SUBGRF_GetPayload()` at all, so the corrupted bytes aren't just
discarded by software -- they're never even read out of the radio chip's
FIFO. The host never gets a chance.

Chosen direction: keep hardware CRC **on** (still protects the control
plane), but make the driver read the FIFO and deliver the bytes to the
application on a CRC failure too, with the CRC verdict attached as metadata
instead of a hard gate. `mesh.cpp` then enforces CRC in software *only* for
control-plane frame types, and lets data frames through regardless so the
host gets its shot at ECC.

This session also confirmed the ACK-ordering risk raised earlier is already
mitigated for recognized punch shapes: `mesh_rx_data_uplink`'s root branch
only sends the module-level ACK back to the originating node if
`wiroc_ack_requested()`'s embedded SHAKE128 hash matches -- a corrupted frame
would need to also coincidentally pass that hash check to get a false ACK.
That gate needs to cover the two sub-second punch types too (Part B) for the
same safety to apply to them.

---

## Part A: RAK-STM32-RUI driver change -- return data on a CRC error

### A1. `radio.c`: read the FIFO on `IRQ_CRC_ERROR` too

File: `cores/STM32WLE/external/STM32CubeWL/Middlewares/Third_Party/SubGHz_Phy/stm32_radio_driver/radio.c`

The current `case IRQ_CRC_ERROR:` (~line 1737) goes straight to
`RadioEvents->RxError()` -- no `SUBGRF_GetPayload()` call, unlike
`IRQ_RX_DONE` (~line 1640). Add the same payload/packet-status read the
`RX_DONE` case already does, so the bytes get read out regardless of the
CRC verdict.

### A2. Don't change `RxError`'s existing signature -- add a new, additive callback

File: `.../SubGHz_Phy/radio.h` (the `RadioEvents_t` struct)

`RxError` is `void (*)(void)` today -- no parameters at all. It's registered
in **three** places: `service_lora_p2p.c` (ours), `service_lora_test.c`, and
`LoRaMac.c` (the actual LoRaWAN MAC stack). Changing its signature would
force updating all three, including the shared LoRaWAN implementation --
disproportionate risk for a WiRoc-only need.

Instead, add a new, optional callback that defaults to `NULL`:

```c
void (*RxErrorWithData)(uint8_t *payload, uint16_t size, int16_t rssi, int8_t snr);
```

In the `IRQ_CRC_ERROR` handler, prefer it when set, falling back to the
existing bare `RxError` otherwise:

```c
if (RadioEvents->RxErrorWithData != NULL) {
    RadioEvents->RxErrorWithData(RadioBuffer, size, rssi, snr);
} else if (RadioEvents->RxError != NULL) {
    RadioEvents->RxError();
}
```

`LoRaMac.c` and `service_lora_test.c` keep working completely unmodified --
they never set `RxErrorWithData`, so they keep getting the old bare call.
Only `service_lora_p2p.c` opts in.

### A3. `service_lora_p2p.c`: register `RxErrorWithData`, populate `recv_data_pkg`

File: `cores/STM32WLE/component/service/lora/service_lora_p2p.c`

Add `OnRxErrorWithData(uint8_t *payload, uint16_t size, int16_t rssi, int8_t snr)`,
modeled on `OnRxDone()`:
- Copy `payload`/`size` into `recv_data_pkg.Buffer`/`BufferSize`.
- Decide on crypto: `OnRxDone()` decrypts when `service_lora_p2p_get_crypto_enable()`
  is set; a CRC-failed ciphertext will decrypt to garbage, so either skip
  decryption and deliver raw bytes when crypto is on, or don't support this
  combination yet -- call it out explicitly rather than silently mis-decrypting.
- Set `recv_data_pkg.Status = LORA_P2P_RXERROR`, RSSI/SNR fields.
- Same as `OnRxDone()`: restart continuous Rx for `isContinue_compatible_tx`
  mode (`Radio.Standby()` + `Radio.Rx(0)`/`RxBoosted(0)`) -- this needs its
  own copy of that restore, same shape as the `OnTxTimeout()` fix made
  earlier this session.

Register: `RadioEvents.RxErrorWithData = OnRxErrorWithData;` alongside the
existing `RadioEvents.RxError = OnRxError;` (leave the old registration in
place -- harmless, and a smaller diff than removing it).

### A4. `custom_at.cpp`: `receive_cb` needs a second branch

The guard added this session (`if (recv_data_pkg.Status == LORA_P2P_RXDONE)`)
currently drops anything else silently. Add handling for
`LORA_P2P_RXERROR` carrying real data: route it to the new mesh entry point
(A5) instead of dropping it.

### A5. `mesh.cpp`: thread a CRC-verdict flag through frame dispatch

`mesh_handle_rx()` currently assumes every frame it sees is CRC-good. Add a
`bool crc_ok` parameter (or a thin wrapper, e.g. `mesh_handle_rx_unverified()`)
threaded down to the type dispatch:

- **Control-plane types** (`BEACON`, `JOIN_REQ`, `ADDR_ASSIGN`, `ADDR_TABLE`,
  `LINK_ACK`, `ADDR_CLAIM`, `ADDR_ALIVE`, `TOPOLOGY`, `ROOT_QUERY`,
  `ROOT_ANNOUNCE`): if `!crc_ok`, drop immediately -- same as today's
  hardware-gated behavior. These have no application-layer ECC and are
  exactly what caused the ghost-allocation bug CRC was enabled to fix.
- **`DATA_UPLINK`/`DATA_DOWNLINK`**: proceed even if `!crc_ok`, but carry the
  verdict through to `mesh_deliver_to_host()` so the host's `Status` byte
  reflects it (the host already ignores status values it doesn't recognize,
  confirmed this session -- this is additive, not breaking).
- A `!crc_ok` data frame's *header fields* (src, hops, seq) should not feed
  anything persistent -- neighbour table, link cost, allocation state stay
  gated on `crc_ok` even though the raw payload bytes get forwarded to the
  host. Relaying/dedup can still happen on an unverified frame (no worse than
  today's blind trust of a CRC-good frame being semantically valid); only
  state that depends on trusting the *header* should require `crc_ok`.

### A6. ACK-ordering already safe for recognized punch shapes (no fix needed here)

Confirmed this session: the module-level ACK sent back to the originating
node (`wiroc_ack_requested()` + `mesh_send_downlink` in `mesh_rx_data_uplink`'s
root branch) is already gated on a SHAKE128 hash match, not on CRC/delivery
alone. This only covers the two punch types `wiroc_ack_requested` already
recognizes -- see Part B for the two it doesn't.

---

## Part B: extend `wiroc_ack_requested` for the two sub-second punch types

### B1. Confirmed facts (from the WiRoc-Python-2 source)

- Message type codes (from `LoraMessageTypes.py`):
  `MessageTypeSIPunchSubSecond = 11` (0x0B),
  `MessageTypeSIPunchDoubleSubSecond = 12` (0x0C).
  No firmware-side `MSG_TYPE_*` constants exist yet for these -- `app.h` only
  has `MSG_TYPE_PUNCH 0x07` / `MSG_TYPE_PUNCH_DOUBLE 0x08`. Add
  `MSG_TYPE_PUNCH_SUBSECOND 0x0B` / `MSG_TYPE_PUNCH_DOUBLE_SUBSECOND 0x0C`.
- Structure (`LoraRadioMessageRS.py`): `LoraRadioMessagePunchSubSecondRS`'s
  `InterleavingInAirOrder` (line 551) is the regular punch's table (line 215)
  with exactly one field (`TSS`, the sub-second byte) inserted right after
  `TL` and before `ECC0` -- every other field keeps its relative place.
  `NoOfECCBytes`/`NoOfCRCBytes` are identical to the non-subsecond classes
  (4/2 for single, 8/2 for double), consistent with "same structure plus
  inserted field(s)," not a different encoding.
- Because the insertion is in the *middle* of the table, `CRC1` stays at
  air-position 1 and `CRC0` stays at the *last* air-position in both tables
  -- matching the firmware's existing extraction (`d[14] = buf[off+1]` for
  `CRC1`; the last `d[]` assignment reads `buf[off+<final position>]` for
  `CRC0`). The new hash checks likely need the same "air-position 1 and
  air-position last" extraction, just with the middle of the table shifted
  to account for the inserted `TSS` byte(s).

### B2. What needs precise verification before writing code -- do not guess these

- **Exact firmware-side frame length** for each new type (the `len == X + off`
  check). The regular punch/punch-double firmware lengths (15, 27) do **not**
  cleanly equal `LoraRadioMessageRS.MessageLengths`' entries for the same
  types (14, 25) -- there's a reconciling offset between the two codebases'
  length conventions that wasn't fully pinned down this session (possibly a
  header byte counted on one side and not the other, possibly something
  else). Don't assume the sub-second lengths are `MessageLengths[11]`/`[12]`
  (15, 27) directly carried over -- re-derive the firmware-side constant the
  same way the existing 15/27 values must have originally been derived.
- **The complete byte-shuffle table** (the `d[i] = buf[off+N]` assignments)
  for both new types, read directly from `LoraRadioMessagePunchSubSecondRS`
  and `LoraRadioMessagePunchDoubleSubSecondRS`'s `InterleavingInAirOrder`
  arrays in `LoraRadioMessageRS.py` -- the double variant's table was not
  read this session; read it with the same method used for the single
  variant (B1) before writing the C table.

### B3. `custom_at.cpp`: extend `wiroc_ack_requested()`

File: `custom_at.cpp`, `wiroc_ack_requested()` (~line 1624)

Add two new `if (len == <length> + off && (header & 0x1F) == MSG_TYPE_PUNCH_SUBSECOND)`
/ `MSG_TYPE_PUNCH_DOUBLE_SUBSECOND` blocks, each with its own `d[]` shuffle
table per B2, then the same `shake128_2byte` + trailing-two-byte comparison
as the existing two blocks.

No `mesh.cpp` change needed beyond this -- `mesh_rx_data_uplink`'s root
branch already calls `wiroc_ack_requested()` generically, so the ACK path
(A6) extends to the new types automatically once the function recognizes
them.

---

## Verification

- **Part A**: no host-buildable unit test exists for the radio driver or
  `mesh_handle_rx`'s RX path (Arduino/RUI-dependent). Verify in the field by
  forcing a marginal link (e.g. increased distance/attenuation) and
  confirming: (a) a garbled mesh control frame still gets dropped -- the
  ghost-allocation symptom should not reappear; (b) a punch sent under
  marginal conditions that would have hard-failed before now sometimes
  arrives at the host with `Status` reflecting the CRC verdict, and the
  host's RS correction recovers it.
- **Part B**: check whether `shake128_2byte` is host-includable without the
  Arduino SDK; if so, a small standalone test mirroring the existing
  `wiroc_ack_requested` logic for the two new types would validate the B2
  byte tables before ever touching firmware.
- Re-run the existing `mesh_route_test`/`mesh_wire_test`/`mesh_alloc_test`
  host tests after any mesh.cpp change here -- this work shouldn't touch
  their assumptions (it's additive), but confirm.
