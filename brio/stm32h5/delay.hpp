/*
 * delay.hpp
 *
 * Microsecond busy-waits for the STM32H5 stratum: a short wait inside a
 * dispatch or a driver's setup, `if (!brio::delay_us(clock, 20)) { ... }`,
 * for at least that many microseconds - or none, with false, when it
 * cannot. It spins on SysTick's VAL: it needs the counter running
 * (Ticker::init() or SysTickCounter::start()), never its interrupt, so it
 * is correct inside a masked window too; it waits, by design, and is
 * capped below one SysTick period - a millisecond or more is a TimeEvent
 * and is refused with false. The code and the reasoning are
 * cortexm/delay.hpp's `delay_us` / `delay_rate` / `DelayRate`, the
 * core-stratum file (docs/cortexm/README.md).
 *
 * What is the STM32H5's here is what holds on it: VAL is 4 ns of
 * resolution at 250 MHz; a counted loop would be poorly deterministic
 * behind the instruction cache and up to five flash wait states
 * (stm32h5/flash.hpp, stm32h5/icache.hpp), which is why the wait reads a
 * counter instead; and nothing here survives a Stop, where SysTick stops
 * with HCLK. The at-least contract is the core file's; its numbers on
 * this silicon are the platform suite's to measure
 * (docs/stm32h5/platform.md).
 */

#pragma once

#include "stm32h5xx.h"

#include "cortexm/delay.hpp"
