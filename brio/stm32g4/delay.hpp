/*
 * delay.hpp
 *
 * Microsecond busy-waits for the STM32G4 stratum: a short wait inside a
 * dispatch or a driver's setup, `if (!brio::delay_us(clock, 20)) { ... }`,
 * for at least that many microseconds - or none, with false, when it
 * cannot. It spins on SysTick's VAL: it needs the counter running
 * (Ticker::init() or SysTickCounter::start()), never its interrupt, so it
 * is correct inside a masked window too; it waits, by design, and is
 * capped below one SysTick period - a millisecond or more is a TimeEvent
 * and is refused with false. The code and the reasoning are
 * cortexm/delay.hpp's `delay_us` / `delay_rate` / `DelayRate`
 * (docs/cortexm/README.md).
 *
 * What holds on this silicon: VAL is 5.9 ns of resolution at 170 MHz; a
 * counted loop would be poorly deterministic behind the flash's wait
 * states, its prefetch and its instruction cache (stm32g4/flash.hpp), so
 * the wait reads a counter instead.
 */

#pragma once

#include "stm32g4xx.h"

#include "cortexm/delay.hpp"
