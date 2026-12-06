/*
 * MessageQueue.h
 *
 *  Created on: May 27, 2023
 *      Author: henla464
 */

#ifndef INC_MESSAGEQUEUE_H_
#define INC_MESSAGEQUEUE_H_
#include <stdio.h>
#include <stdbool.h>
#include "service_lora_p2p.h"

#define MESSAGEQUEUE_SIZE 10
#define QUEUEISFULL 1
#define ENQUEUESUCCESS 0


typedef struct LoraMessage
{
    uint8_t BufferSize;
    uint8_t Buffer[30];
    int16_t Rssi;
    int8_t Snr;
    int8_t Status; //0:RxDone; 1:RxTimeout, 2:RxError
    uint8_t SourceAddr; // mesh source address of the message (0 = unknown / P2P)
} LoraMeessage_t;

struct MessageQueue {
	LoraMeessage_t MessageQueue_items[MESSAGEQUEUE_SIZE];
	/* volatile: these two are how one context tells another the queue is
	 * non-empty, and in plain-P2P mode the producer is the SUBGHZ interrupt
	 * (receive_cb) while the consumer is the ATC+REC handler in the main loop.
	 * int8_t, so each load and store is atomic on this core. */
	volatile int8_t MessageQueue_front;
	volatile int8_t MessageQueue_rear;
};


extern struct MessageQueue incomingMessageQueue;

uint8_t MessageQueue_getNoOfItems(struct MessageQueue * queue);
bool MessageQueue_isFull(struct MessageQueue * queue);
bool MessageQueue_isEmpty(struct MessageQueue * queue);
bool MessageQueue_isSameMessage(struct LoraMessage * msg1, volatile struct LoraMessage * msg2);
uint8_t MessageQueue_enQueue(struct MessageQueue * queue, LoraMeessage_t * msg);
bool MessageQueue_deQueue(struct MessageQueue * queue, LoraMeessage_t * msg);
bool MessageQueue_peek(struct MessageQueue * queue, LoraMeessage_t * msg);
bool MessageQueue_pop(struct MessageQueue * queue);

/* LORA_IRQ also reports "a fresh/changed topology row exists for the host" --
 * set true by mesh.cpp whenever its served topology map changes, cleared by
 * the ATC+MESHTOPO handler once the host has read it.  The pin stays HIGH
 * while either this or the message queue is non-empty. */
void MessageQueue_setTopoDirty(bool dirty);

#endif /* INC_MessageQueue_H_ */
