/*
 * nvic.hpp
 *
 * Interrupt control on the STM32G4: the critical section a program or a
 * driver opens around a decision (`brio::InterruptGuard guard;` masks
 * every interrupt until the scope ends, nests, and may be opened from any
 * context), enable_interrupts() once in main() before the kernel runs,
 * and the Nvic resource that enables, pends and reads a peripheral's line
 * by its IRQn. The device header comes first, then the core stratum:
 * InterruptGuard, the enable/disable/readback verbs, the Nvic resource
 * and irq_priority_levels are the Cortex-M's and not ST's, so they live
 * in cortexm/nvic.hpp, written against the IRQn enumerators and the
 * priority width (four bits on this family: sixteen levels, the device
 * header's __NVIC_PRIO_BITS) that "stm32g4xx.h" declares.
 *
 * What ARMv7-M adds and this stratum does not use: BASEPRI, the mask
 * "everything at or below priority N" (PM0214 2.1.3). brio's kernel
 * promise (docs/design/kernel.md, section 11) is that no interrupt nests
 * over another, and this family keeps it with every NVIC line at the
 * same priority (the reset value, 0) and PRIMASK the one mask;
 * `Nvic::priority()` is the one door and no driver opens it.
 *
 * Not here: VTOR (the crt's), the fault configuration and the software
 * reset - no reset header exists on this stratum yet
 * (docs/stm32g4/README.md, "What is not in this stratum, and why").
 */
#pragma once

#include "stm32g4xx.h"

#include "cortexm/nvic.hpp"
