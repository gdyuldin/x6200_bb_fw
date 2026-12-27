#pragma once
#include <stdint.h>
static inline uint32_t Bsp_Irq_SaveLow(void) { return 0u; }
static inline void Bsp_Irq_RestoreLow(uint32_t basepri) { (void)basepri; }
