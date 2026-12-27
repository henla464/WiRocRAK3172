#include <Arduino.h>
#include "mesh.h"
#include "lbt.h"
#include "wiroc_msg.h"

#define LED_RED_TRANSMIT PIN_LED1
#define LED_BLUE_RECEIVE PIN_LED2
#define LORA_AUX PB5
#define LORA_IRQ PA8 /* HIGH: a host message (ATC+REC) or a topology change (ATC+MESHTOPO) is unread -- see MessageQueue_setTopoDirty */

/* This WiRocRAK3172 build's own firmware version (ATC+FWVERSION) -- distinct
 * from api.system.firmwareVer.get() (the RUI3 SDK/base build, ATC+STATUS),
 * which does not change when this repo's own firmware does. Bump on any
 * change to this firmware at all, not just a host-visible one -- simplest
 * for a host to just always know which exact build it is talking to, rather
 * than trying to track which specific changes might matter to it (see the
 * ATC+MESHSTATE field-order change this was added after). */
#define WIROC_FW_VERSION 2

// Forward declarations
bool init_status_at(void);
bool init_send_at(void);
bool init_config_at(void);
bool init_receive_at(void);
bool init_mesh_at(void);