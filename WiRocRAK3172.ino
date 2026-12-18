#include <Arduino.h>
#include "app.h"

void setup() {
    Serial1.begin(115200, RAK_AT_MODE);
    Serial.begin(115200, RAK_AT_MODE);
        
    // Set the syncword to private if it is not already set
    if (api.lora.syncword.get() != LORA_MAC_PRIVATE_SYNCWORD)
    {
        api.lora.syncword.set(LORA_MAC_PRIVATE_SYNCWORD);
        api.system.reboot();
    }

    // Set the IQ inversion to 0 if it is not already set
    if (api.lora.iqInver.get() != 0)
    {
        api.lora.iqInver.set(0);
        api.system.reboot();
    }

    // Set to P2P mode
    if(api.lora.nwm.get() != 0)
    {
        api.lora.nwm.set();
        api.system.reboot();
    }

    // Initialize the mesh subsystem (loads persisted config; disabled by default)
    mesh_init();

    //o_drf1268dscompatmode = service_lora_p2p_get_drf1268dscompatmode();
    //o_sendack = service_lora_p2p_get_sendack();


    // nothing being sent
    pinMode(LORA_AUX, OUTPUT);
    digitalWrite(LORA_AUX, HIGH);
    // nothing in receive queue
    pinMode(LORA_IRQ, OUTPUT);
    digitalWrite(LORA_IRQ, LOW);

    // Register the custom AT command to get device status
	if (!init_status_at())
	{
		Serial.printf("SETUP Add custom AT command STATUS fail\r\n");
	} else {
        Serial.printf("SETUP Custom AT command STATUS initialized\r\n");
    }
    
    if (!init_config_at())
	{
		Serial.printf("SETUP Add custom AT command P2P/P2PM Config fail\r\n");
	} else {
        Serial.printf("SETUP Custom AT command P2P/P2PM Config initialized\r\n");
    }

    if (!init_send_at())
	{
		Serial.printf("SETUP Add custom AT command SEND fail\r\n");
	} else {
        Serial.printf("SETUP Custom AT command SEND initialized\r\n");
    }

    if (!init_receive_at())
	{
		Serial.printf("SETUP Add custom AT command REC fail\r\n");
	} else {
        Serial.printf("SETUP Custom AT command REC initialized\r\n");
    }

    if (!init_mesh_at())
	{
		Serial.printf("SETUP Add custom AT command MESH fail\r\n");
	} else {
        Serial.printf("SETUP Custom AT command MESH initialized\r\n");
    }



    // Enable RX permanent with TX possible
    // Never pair this with api.lora.symbolTimeout.set(<non-zero>): 65533 leaves
    // isContinue_compatible_tx set, and a non-zero symbol timeout makes the
    // driver's SetRxConfig non-continuous, so radio.c takes the receiver to
    // standby after each frame and nothing re-arms it -- the node goes deaf
    // until its next send.  The value persists in NVM and only values above
    // SYMBTIMEOUT_MAX are clamped back to 0, so an in-range one survives
    // reboots with nothing healing it.  Zero symbol timeout is the default.
	api.lora.precv(65533);

    // Listen before talk: loads the pin and estimates the noise floor, so it
    // needs the radio already listening.  Blocks for about 2.2 s (spread out
    // so one frame's airtime cannot read as "quiet" in every sample).
    lbt_init();

    pinMode(LED_RED_TRANSMIT, OUTPUT);
	digitalWrite(LED_RED_TRANSMIT, LOW);
	pinMode(LED_BLUE_RECEIVE, OUTPUT);
	digitalWrite(LED_BLUE_RECEIVE, LOW);
    // Delay for 4 seconds to give the chance for AT+BOOT
	delay(4000);
	digitalWrite(LED_RED_TRANSMIT, HIGH);
	digitalWrite(LED_BLUE_RECEIVE, HIGH);

	// Enable low power mode
	api.system.lpm.set(1);
    // can't select level 2 because level 2 doesn't
    // support wakeing up for UART1 AT command
    api.system.lpmlvl.set(1);   
}

void loop() {
    //Serial.println("Hello from RAK3172!");
    //delay(1000);
    api.system.scheduler.task.destroy();
}


