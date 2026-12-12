#include <Arduino.h>
#include "mesh.h"
#include "lbt.h"

#define LED_RED_TRANSMIT PIN_LED1
#define LED_BLUE_RECEIVE PIN_LED2
#define LORA_AUX PB5
#define LORA_IRQ PA8 /* HIGH: a host message (ATC+REC) or a topology change (ATC+MESHTOPO) is unread -- see MessageQueue_setTopoDirty */
#define MSG_TYPE_PUNCH  0x07
#define MSG_TYPE_PUNCH_DOUBLE  0x08
#define MSG_TYPE_STATUS  0x0A
#define MSG_TYPE_PUNCH_SUBSECOND  0x0B
#define MSG_TYPE_PUNCH_DOUBLE_SUBSECOND  0x0C

// Forward declarations
bool wiroc_ack_requested(const uint8_t *buf, uint16_t len, uint16_t off, uint8_t hash[2]);
bool init_status_at(void);
bool init_send_at(void);
bool init_config_at(void);
bool init_receive_at(void);
bool init_mesh_at(void);