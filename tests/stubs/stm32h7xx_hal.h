#pragma once

#include <stdint.h>

#define __STATIC_FORCEINLINE static inline

typedef struct {
    volatile uint32_t CYCCNT;
} DWT_Type;

extern DWT_Type *DWT;
