#include "bsp_pendsv.h"

#include "stm32h7xx_hal.h"

/* Below the real-time ISRs that pend the work (audio DMA, USART2/I2C3) and
 * above the lower-priority housekeeping (I2C1/TIM6, USART1 logging), so the
 * deferred handler runs in the gaps those leave and cannot starve them. */
#define BSP_PENDSV_PRIORITY 6u

static BspPendSvHandlerFn s_pendsv_fn;

void Bsp_PendSV_Init(void) {
    HAL_NVIC_SetPriority(PendSV_IRQn, BSP_PENDSV_PRIORITY, 0u);
}

void Bsp_PendSV_Register(BspPendSvHandlerFn fn) {
    s_pendsv_fn = fn;
}

void Bsp_PendSV_Unregister(void) {
    s_pendsv_fn = 0;
}

void Bsp_PendSV_Trigger(void) {
    SCB->ICSR = SCB_ICSR_PENDSVSET_Msk;
    __DSB();
    __ISB();
}

/*
 * Deferred-work hook currently used by the spectral noise reduction, so its FFT
 * work runs outside the audio ISR but can still be preempted by the real-time
 * ISRs. The startup file declares a weak PendSV_Handler; this definition
 * overrides it. If CubeMX regenerates the .ioc and restores the handler in
 * Core/, the duplicate strong symbol must be resolved by removing it from Core/.
 */
void PendSV_Handler(void) {
    if (s_pendsv_fn != 0) {
        s_pendsv_fn();
    }
}
