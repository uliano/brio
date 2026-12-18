/*
 * dwt.hpp
 *
 * The cycle counter of this family's Cortex-M4, for a program or a suite
 * that times a span in core cycles: init() once (false where the unit
 * has no counter), then a difference of two now() reads, each one load
 * and legal from any context. The device header comes first, then the
 * core stratum's CycleCounter (cortexm/dwt.hpp), whose contract and
 * reasoning live there. What holds on the STM32G4:
 *
 *  - The unit is there: RM0440 47.13 gives this family's DWT its four
 *    comparators and its clock cycle counter, so init() answering false
 *    would be a finding.
 *  - It counts HCLK, 5.9 ns a count at 170 MHz; a difference of two reads
 *    stays exact for about 25 s at the family's ceiling.
 *  - Stop stops it, as it stops every clock of the core domain (RM0440
 *    6.3.6, 6.3.7): a span across a Stop reads the awake cycles alone.
 */

#pragma once

#include "stm32g4xx.h"

#include "cortexm/dwt.hpp"
