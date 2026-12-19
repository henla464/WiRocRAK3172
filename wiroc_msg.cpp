/*
 * wiroc_msg.cpp - see wiroc_msg.h.
 */

#include <stddef.h>
#include "wiroc_msg.h"
extern "C" {
#include "sha3.h"
}

static void shake128_2byte(uint8_t out[2], const uint8_t *msg, size_t len)
{
    sha3_ctx_t ctx;

    shake128_init(&ctx);
    shake_update(&ctx, msg, len);
    shake_xof(&ctx);
    shake_out(&ctx, out, 2);
}

/* De-interleave maps for the punch types that carry an ACK-request hash.
 *
 * Entry i is the air position holding logical byte i, i.e. the inverse of
 * WiRoc-Python-2's LoraRadioMessageRS.py `InterleavingInAirOrder` (which maps
 * air position -> logical index).  Logical order is what the host hashes over:
 * LoraRadioMessageReDCoSRS.GenerateAndGetCRC() hashes payloadData + rsCodeData,
 * i.e. logical bytes 1..n-3, and GetByteArray() lays the message out as
 * header | payload | RS | CRC0 | CRC1 -- so the last two logical bytes are the
 * hash to compare against and the header is excluded. */
static const uint8_t k_air_punch[WIROC_PUNCH_LEN] = {       /* payload 7 + ECC 4 */
    0, 4, 2, 3, 5, 10, 6, 7, 8, 9, 11, 12, 13, 1
};
static const uint8_t k_air_punch_subsecond[WIROC_PUNCH_SUBSECOND_LEN] = {
                                                              /* payload 8 + ECC 4 */
    0, 4, 2, 3, 5, 11, 6, 7, 8, 9, 10, 12, 13, 14, 1
};
static const uint8_t k_air_punch_double[WIROC_PUNCH_DOUBLE_LEN] = {
                                                              /* payload 14 + ECC 8 */
    0, 5, 2, 3, 4, 13, 6, 7, 17, 8, 9, 10, 23, 11, 12,
    14, 15, 16, 18, 19, 20, 21, 22, 1, 24
};
static const uint8_t k_air_punch_double_subsecond[WIROC_PUNCH_DOUBLE_SUBSECOND_LEN] = {
                                                              /* payload 16 + ECC 8 */
    0, 5, 2, 3, 4, 14, 6, 7, 9, 19, 8, 10, 11, 25, 12, 13, 17,
    15, 16, 18, 20, 21, 22, 23, 24, 1, 26
};

/* De-interleave `n` bytes per `air`, then check the trailing two logical bytes
 * against a SHAKE128 hash of everything between the header and them. */
static bool wiroc_punch_hash_ok(const uint8_t *buf, uint16_t off,
                                const uint8_t *air, uint8_t n, uint8_t hash[2])
{
    uint8_t d[WIROC_PUNCH_DOUBLE_SUBSECOND_LEN];
    uint8_t i;

    for (i = 0; i < n; i++) {
        d[i] = buf[off + air[i]];
    }
    shake128_2byte(hash, d + 1, (size_t)(n - 3));   /* header and the 2 hash bytes excluded */
    return (hash[0] == d[n - 2]) && (hash[1] == d[n - 1]);
}

bool wiroc_ack_requested(const uint8_t *buf, uint16_t len, uint16_t off, uint8_t hash[2])
{
    const uint8_t *air;
    uint8_t  n;
    uint8_t  header;

    if (len <= off)
        return false;
    header = buf[off];
    if (!(header & 0x80) || (header & 0x20))
        return false;

    switch (header & 0x1F) {
    case MSG_TYPE_PUNCH:
        air = k_air_punch;                      n = WIROC_PUNCH_LEN;                      break;
    case MSG_TYPE_PUNCH_SUBSECOND:
        air = k_air_punch_subsecond;            n = WIROC_PUNCH_SUBSECOND_LEN;            break;
    case MSG_TYPE_PUNCH_DOUBLE:
        air = k_air_punch_double;               n = WIROC_PUNCH_DOUBLE_LEN;               break;
    case MSG_TYPE_PUNCH_DOUBLE_SUBSECOND:
        air = k_air_punch_double_subsecond;     n = WIROC_PUNCH_DOUBLE_SUBSECOND_LEN;     break;
    case MSG_TYPE_STATUS:
        /* header(1) + payload(11) + RS(4), in logical (not air) order with no
         * trailing hash bytes to verify against -- the ACK hash is SHAKE128
         * over payload+RS, i.e. logical bytes 1..15. */
        if (len != (uint16_t)(WIROC_STATUS_LEN + off))
            return false;
        shake128_2byte(hash, buf + off + 1, WIROC_STATUS_LEN - 1);
        return true;
    default:
        return false;
    }
    if (len != (uint16_t)(n + off))
        return false;
    return wiroc_punch_hash_ok(buf, off, air, n, hash);
}

bool wiroc_payload_length_ok(const uint8_t *buf, uint16_t len, uint16_t off)
{
    uint8_t header;

    if (len <= off)
        return false;
    header = buf[off];
    if (!(header & 0x80) || (header & 0x20))
        return false;
    switch (header & 0x1F) {
    case MSG_TYPE_PUNCH:
        return len == (uint16_t)(WIROC_PUNCH_LEN + off);
    case MSG_TYPE_PUNCH_SUBSECOND:
        return len == (uint16_t)(WIROC_PUNCH_SUBSECOND_LEN + off);
    case MSG_TYPE_PUNCH_DOUBLE:
        return len == (uint16_t)(WIROC_PUNCH_DOUBLE_LEN + off);
    case MSG_TYPE_PUNCH_DOUBLE_SUBSECOND:
        return len == (uint16_t)(WIROC_PUNCH_DOUBLE_SUBSECOND_LEN + off);
    case MSG_TYPE_STATUS:
        return len == (uint16_t)(WIROC_STATUS_LEN + off);
    default:
        return false;
    }
}

void wiroc_build_ack(uint8_t *out, const uint8_t hash[2])
{
    out[0] = WIROC_ACK_HEADER;
    out[1] = hash[0]; out[2] = hash[1];
    out[3] = hash[0]; out[4] = hash[1];
    out[5] = hash[0]; out[6] = hash[1];
}

bool wiroc_is_ack_shape(const uint8_t *payload, uint8_t plen)
{
    return plen == WIROC_ACK_LEN && payload[0] == WIROC_ACK_HEADER &&
           payload[1] == payload[3] && payload[3] == payload[5] &&
           payload[2] == payload[4] && payload[4] == payload[6];
}
