/* Host stand-in for Platform/bsp_irq.h: the TX DSP sources run single-threaded
 * in the test, so the critical sections are empty. */
#pragma once
#include <stdint.h>
static inline uint32_t Bsp_Irq_Save(void) { return 0u; }
static inline void Bsp_Irq_Restore(uint32_t k) { (void)k; }
static inline uint32_t Bsp_Irq_SaveLow(void) { return 0u; }
static inline void Bsp_Irq_RestoreLow(uint32_t k) { (void)k; }
