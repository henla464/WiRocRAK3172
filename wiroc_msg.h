/*
 * wiroc_msg.h
 *
 * Everything that depends on a WiRoc application message's type code,
 * on-air length, or byte layout: the five WiRoc message types the host can
 * send (punch variants, status) and the module's own synthesized ACK frame.
 * One place to change per type -- see docs/lora-mesh.md, "Application
 * message-type dependency reference".
 */

#ifndef INC_WIROC_MSG_H_
#define INC_WIROC_MSG_H_

#include <stdint.h>
#include <stdbool.h>

/* WiRoc message type codes: the low 5 bits of a message's header byte (bit
 * 0x80 means "ACK requested", bit 0x20 is unused/reserved). */
#define MSG_TYPE_PUNCH                  0x07
#define MSG_TYPE_PUNCH_DOUBLE           0x08
#define MSG_TYPE_STATUS                 0x0A
#define MSG_TYPE_PUNCH_SUBSECOND        0x0B
#define MSG_TYPE_PUNCH_DOUBLE_SUBSECOND 0x0C
/* Not a message the host sends -- the module's own auto-ACK reply -- but its
 * header byte follows the same bit-0x80-plus-5-bit-type scheme, so it gets a
 * type code here too instead of staying a bare 0x85 literal at every call
 * site. 0x05 is otherwise unused. */
#define MSG_TYPE_ACK                     0x05

/* On-air length in bytes (header + payload + ECC [+ trailing 2-byte hash]). */
#define WIROC_PUNCH_LEN                  14
#define WIROC_PUNCH_SUBSECOND_LEN        15
#define WIROC_PUNCH_DOUBLE_LEN           25
#define WIROC_PUNCH_DOUBLE_SUBSECOND_LEN 27
#define WIROC_STATUS_LEN                 16
#define WIROC_ACK_LEN                     7

/* The module's synthesized ACK frame's header byte: 0x85. */
#define WIROC_ACK_HEADER        (0x80 | MSG_TYPE_ACK)

/* True when buf/len is a WiRoc message that requests an ACK and whose hash
 * validates; hash receives the two bytes the ACK must echo. `off` skips the
 * drf1268ds compat channel byte. Shared by the plain-P2P auto-ACK and the
 * mesh root's auto-ACK (mesh payloads carry no compat byte, off = 0). */
bool wiroc_ack_requested(const uint8_t *buf, uint16_t len, uint16_t off, uint8_t hash[2]);

/* Same message-shape/length check as wiroc_ack_requested(), minus the hash:
 * used only to sanity-check a frame whose PHY CRC already failed, where a
 * length match is a cheap plausibility signal, not proof of integrity. */
bool wiroc_payload_length_ok(const uint8_t *buf, uint16_t len, uint16_t off);

/* Write the WIROC_ACK_LEN-byte application-ACK frame (WIROC_ACK_HEADER
 * followed by the 2-byte hash repeated three times) into `out`, which must
 * hold at least WIROC_ACK_LEN bytes. */
void wiroc_build_ack(uint8_t *out, const uint8_t hash[2]);

/* True when payload/plen is shaped like the application-ACK frame
 * (WIROC_ACK_LEN bytes, WIROC_ACK_HEADER, hash repeated three times). */
bool wiroc_is_ack_shape(const uint8_t *payload, uint8_t plen);

#endif /* INC_WIROC_MSG_H_ */
