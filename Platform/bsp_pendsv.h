#pragma once

/*
 * Software-IRQ (PendSV) hook.
 *
 * A device ISR raises PendSV and the registered callback runs in the
 * software-IRQ context, so deferred work stays out of the hard IRQ while the
 * real-time ISRs above PendSV still preempt it. One handler slot: the last
 * registration wins and any second consumer needs a dispatcher or its own IRQ.
 * API for Devices/App callers.
 */

typedef void (*BspPendSvHandlerFn)(void);

void Bsp_PendSV_Init(void);
void Bsp_PendSV_Register(BspPendSvHandlerFn fn);
void Bsp_PendSV_Unregister(void);
void Bsp_PendSV_Trigger(void);
