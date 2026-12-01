/*
 * dwt.hpp
 *
 * The cycle counter of this family's Cortex-M33, for a program or a suite
 * that times a span in core cycles: init() once (false where the unit has
 * no counter), then a difference of two now() reads, each one load and
 * legal from any context. The device header comes first, then the core
 * stratum's CycleCounter (cortexm/dwt.hpp), whose contract and reasoning
 * live there. What is the STM32H5's here is what holds on it:
 *
 *  - The unit is there: the Cortex-M33's DWT with its cycle counter
 *    (RM0481 66.6), so init() answering false would be a finding, not a
 *    variant.
 *  - It counts HCLK, 4 ns a count at 250 MHz; a difference of two reads
 *    stays exact for about 17 s at the ceiling.
 *  - It is the ruler the platform suite times everything with, the
 *    clock's rate against the LSE included (docs/stm32h5/platform.md).
 *  - Stop stops it, with every clock of the core domain (RM0481 10.8.5):
 *    a span across a Stop reads the awake cycles alone.
 */

#pragma once

#include "stm32h5xx.h"

#include "cortexm/dwt.hpp"
