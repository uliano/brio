/*
 * nvic.hpp
 *
 * Interrupt control on the STM32H5: the critical section a program or a
 * driver opens around a decision (`brio::InterruptGuard guard;` masks
 * every interrupt until the scope ends, nests, and may be opened from any
 * context), enable_interrupts() once in main() before the kernel runs,
 * and the Nvic resource that enables, pends and reads a peripheral's line
 * by its IRQn. InterruptGuard, the enable/disable/readback verbs, the Nvic
 * resource and irq_priority_levels are the Cortex-M's and not ST's, so
 * they live in cortexm/nvic.hpp, the core stratum's file
 * (docs/cortexm/README.md); this header is the STM32H5's include of it,
 * after "stm32h5xx.h" has declared the IRQn enumerators (131 positions on
 * the STM32H562) and the priority width (__NVIC_PRIO_BITS = 4: sixteen
 * levels) the core file is written against. The NVIC, PRIMASK and the
 * priority registers of the Cortex-M33 have the programmer's model of the
 * other Cortex-M cores there (PM0264 4.2).
 *
 * What the M33 adds and this stratum does not use: BASEPRI (a mask "at or
 * below priority N") and, with TrustZone, the Secure/Non-secure split of
 * the interrupt lines (NVIC_ITNS) - TrustZone is disabled in the bench
 * parts' option bytes and every line is the Non-secure core's. brio's
 * kernel promise (docs/design/kernel.md, section 11) is that no interrupt
 * nests over another, kept here as on every Cortex-M family: every NVIC
 * line at the same priority (the reset value, 0), PRIMASK the one mask,
 * `Nvic::priority()` the one door and no driver opens it.
 *
 * It sits at the bottom of the stm32h5/ stratum: ticker.hpp and
 * platform.hpp both need the guard. Not here: VTOR (the crt's, which
 * leaves it at its reset value), the fault configuration and the software
 * reset (the reset chapter's, which this stratum does not have yet:
 * docs/stm32h5/platform.md, "Not covered yet").
 */
#pragma once

#include "stm32h5xx.h"

#include "cortexm/nvic.hpp"
