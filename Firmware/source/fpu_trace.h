#ifndef RING_FPU_TRACE_H
#define RING_FPU_TRACE_H

#ifdef DEBUG
#include "nrf.h"
void ring_fpu_fault(const char *stage, unsigned flags, int value);
/* Read sticky IOC/DZC/OFC only. Leave FPSCR intact for the SDK assertion. */
#define FPU_TRACE(stage, value) do { \
    unsigned ring_flags = __get_FPSCR() & 7U; \
    if (ring_flags) ring_fpu_fault(stage, ring_flags, (int)(value)); \
} while (0)
#else
#define FPU_TRACE(stage, value) ((void)0)
#endif
#endif
