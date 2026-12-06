/*
 * MessageQueue.c
 *
 *  Created on: May 27, 2023
 *      Author: henla464
 */

#include "MessageQueue.h"
#include "app.h"


struct MessageQueue incomingMessageQueue = { .MessageQueue_front = -1, .MessageQueue_rear = -1 };
struct LoraMessage lastMessage;
static volatile bool s_topoDirty = false;

/* LORA_IRQ is shared: HIGH while a host message is queued OR a topology
 * change is unread, LOW only once both are clear. */
static void MessageQueue_updateIrq(struct MessageQueue * queue)
{
	digitalWrite(LORA_IRQ, (!MessageQueue_isEmpty(queue) || s_topoDirty) ? HIGH : LOW);
}

void MessageQueue_setTopoDirty(bool dirty)
{
	s_topoDirty = dirty;
	MessageQueue_updateIrq(&incomingMessageQueue);
}
// Check if the queue is full
uint8_t MessageQueue_getNoOfItems(struct MessageQueue * queue)
{
	if (queue->MessageQueue_front == -1)
	{
		return 0;
	}
	if (queue->MessageQueue_rear < queue->MessageQueue_front)
	{
		return MESSAGEQUEUE_SIZE - (queue->MessageQueue_front - queue->MessageQueue_rear) + 1;
	}
	else
	{
		return queue->MessageQueue_rear - queue->MessageQueue_front + 1;
	}
}

// Check if the queue is full
bool MessageQueue_isFull(struct MessageQueue * queue)
{
	if ((queue->MessageQueue_front == queue->MessageQueue_rear + 1)
		  ||
		  (queue->MessageQueue_front == 0 && queue->MessageQueue_rear == MESSAGEQUEUE_SIZE - 1))
	{
		return true;
	}
	return false;
}

// Check if the queue is empty
bool MessageQueue_isEmpty(struct MessageQueue * queue)
{
	if (queue->MessageQueue_front == -1)
	{
		return true;
	}
	return false;
}

bool MessageQueue_isSameMessage(struct LoraMessage * msg1, volatile struct LoraMessage * msg2)
{
	if (msg1->BufferSize != msg2->BufferSize)
	{
		return false;
	}
	for (uint8_t i = 0; i < msg1->BufferSize; i++)
	{
		if (msg1->Buffer[i] != msg2->Buffer[i]) {
			return false;
		}
	}
	return true;
}

uint8_t MessageQueue_enQueue(struct MessageQueue * queue, LoraMeessage_t * msg)
{
	if (MessageQueue_isFull(queue))
	{
		return QUEUEISFULL;
	}
	else
	{
		// If same message is sent twice, then we want to get ack twice.
		// filtering them away here is confusing.
		//if (MessageQueue_isSameMessage(msg, &lastMessage))
		//{
			// Same message as last received
		//	return SAMEMESSAGE;
		//}
		/* Fill the slot before publishing it.  The indices are what a
		 * consumer reads to decide the queue is non-empty, so advancing them
		 * first left a window in which it saw a slot that was still being
		 * copied into -- a 38-byte struct assignment, and the queue is written
		 * from the SUBGHZ interrupt in plain-P2P mode while ATC+REC dequeues
		 * in the main loop.  The empty queue was the reachable case: front and
		 * rear both moved off -1 before any of the message had been written.
		 *
		 * Publish rear first and front last: a consumer that sees the old
		 * front == -1 simply reads the queue as empty and comes back, which
		 * the IRQ pin raised below tells it to do. */
		int8_t slot = (int8_t)((queue->MessageQueue_rear + 1) % MESSAGEQUEUE_SIZE);

		queue->MessageQueue_items[slot] = *msg;
		lastMessage = *msg;
		queue->MessageQueue_rear = slot;
		if (queue->MessageQueue_front == -1)
		{
			queue->MessageQueue_front = 0;
		}
		MessageQueue_updateIrq(queue);
		return ENQUEUESUCCESS;
	}
}

bool MessageQueue_deQueue(struct MessageQueue * queue, LoraMeessage_t * msg)
{
	if (MessageQueue_isEmpty(queue))
	{
		return false;
	}
	else
	{
		*msg = queue->MessageQueue_items[queue->MessageQueue_front];
		if (queue->MessageQueue_front == queue->MessageQueue_rear) {
			queue->MessageQueue_front = -1;
			queue->MessageQueue_rear = -1;
			MessageQueue_updateIrq(queue);
		}
		else
		{
			queue->MessageQueue_front = (queue->MessageQueue_front + 1) % MESSAGEQUEUE_SIZE;
		}
		return true;
	}
}

bool MessageQueue_peek(struct MessageQueue * queue, LoraMeessage_t * msg)
{
	if (MessageQueue_isEmpty(queue))
	{
		return false;
	}
	else
	{
		*msg = queue->MessageQueue_items[queue->MessageQueue_front];
		return true;
	}
}

bool MessageQueue_pop(struct MessageQueue * queue)
{
	if (MessageQueue_isEmpty(queue))
	{
		return false;
	}
	else
	{
		if (queue->MessageQueue_front == queue->MessageQueue_rear) {
			queue->MessageQueue_front = -1;
			queue->MessageQueue_rear = -1;
			MessageQueue_updateIrq(queue);
		}
		else
		{
			queue->MessageQueue_front = (queue->MessageQueue_front + 1) % MESSAGEQUEUE_SIZE;
		}
		return true;
	}
}

