/*
 * mesh_wire.h
 *
 *  Bit-packed mesh frame header. Pure code (stdint only, no Arduino/RUI
 *  dependency) so it can be round-trip unit-tested on the host.
 *
 *  Fixed header: 3 bytes (24 bits), written MSB-first.
 *
 *   bits  field      meaning
 *   ----  ---------  --------------------------------------------------
 *     4   type       MESH_TYPE_* (see below)
 *     4   last_hop   whoever physically transmitted THIS copy -- always
 *                     the sender's own address, set fresh at every hop,
 *                     unlike `src` (the frame's logical origin, preserved
 *                     unchanged through every relay). Lets a relay learn
 *                     its true one-hop neighbour regardless of how many
 *                     hops `src` is actually from it.
 *     4   src        source 4-bit address (logical origin, see above)
 *     4   dst        destination 4-bit address; a beacon is always a
 *                     broadcast and never uses this, so it repurposes bit 0
 *                     as the 6th bit of its payload-carried path cost
 *                     (see mesh_emit_beacon()/mesh_rx_beacon() in mesh.cpp)
 *     3   hops       beacon: hop-count to root; data: TTL
 *     5   seq        dedup key (src,seq)
 *
 *   byte0 = type<<4     | last_hop
 *   byte1 = src<<4      | dst
 *   byte2 = hops<<5     | seq
 */

#ifndef INC_MESH_WIRE_H_
#define INC_MESH_WIRE_H_

#include <stdint.h>
#include <stdbool.h>

#define MESH_HEADER_SIZE    3

/* Message type (4 bits). Includes the count so it doubles as "invalid" bound. */
typedef enum {
    MESH_TYPE_BEACON = 0,
    MESH_TYPE_JOIN_REQ,
    MESH_TYPE_ADDR_ASSIGN,
    MESH_TYPE_ADDR_TABLE,
    MESH_TYPE_DATA_ROOTWARD,
    MESH_TYPE_DATA_NODEWARD,
    MESH_TYPE_LINK_ACK,
    MESH_TYPE_ADDR_CLAIM,       /* rootward: { devid, parent }, bind addr<->devid */
    MESH_TYPE_ADDR_ALIVE,       /* single hop: { subtree_bitmap }, liveness      */
    MESH_TYPE_TOPOLOGY,         /* rootward: { parent, count, {addr,cost}* }   */
    MESH_TYPE_ROOT_QUERY,     /* broadcast: { devid }, "who is root?", see M8 */
    MESH_TYPE_ROOT_ANNOUNCE,  /* broadcast: { devid }, a root states its id  */
    MESH_TYPE_TRIGGER,        /* flood, attached-only: { action_mask }, host-requested beacon/claim/topology-report -- see MESH_TRIGGER_* */
    MESH_TYPE_COUNT
} mesh_type_t;

typedef struct {
    uint8_t type;       /* 4 bits */
    uint8_t last_hop;   /* 4 bits -- direct sender of this copy, see above */
    uint8_t src;        /* 4 bits */
    uint8_t dst;        /* 4 bits */
    uint8_t hops;       /* 3 bits */
    uint8_t seq;        /* 5 bits */
} mesh_header_t;

/* Encode a header into MESH_HEADER_SIZE bytes. */
void mesh_wire_encode(uint8_t out[MESH_HEADER_SIZE], const mesh_header_t *h);

/* Decode MESH_HEADER_SIZE bytes into a header. */
void mesh_wire_decode(const uint8_t in[MESH_HEADER_SIZE], mesh_header_t *h);

/* The frame's hop-level acknowledgement, if it carries one: write the (origin,
 * seq) it confirms to `ack_src`/`ack_seq` and return true, else return false.
 *
 * A data frame is confirmed by the next hop carrying it on, which is heard as
 * the same origin and seq addressed somewhere else; our own copy (addressed to
 * us) is not a forward.  A LINK_ACK is confirmed by whoever the path ends at:
 * it names the origin of the frame it acks in the header dst and carries that
 * frame's seq as its only payload byte, so it counts even when addressed to us.
 */
bool mesh_wire_ack_key(const mesh_header_t *h, const uint8_t *payload, uint8_t plen,
                       uint8_t self_addr, uint8_t *ack_src, uint8_t *ack_seq);

#endif /* INC_MESH_WIRE_H_ */
