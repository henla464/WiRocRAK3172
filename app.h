#include <Arduino.h>
#include "mesh.h"
#include "lbt.h"
#include "wiroc_msg.h"

#define LED_RED_TRANSMIT PIN_LED1
#define LED_BLUE_RECEIVE PIN_LED2
#define LORA_AUX PB5
#define LORA_IRQ PA8 /* HIGH: a host message (ATC+REC) or a topology change (ATC+MESHTOPO) is unread -- see MessageQueue_setTopoDirty */

// Forward declarations
bool init_status_at(void);
bool init_send_at(void);
bool init_config_at(void);
bool init_receive_at(void);
bool init_mesh_at(void);