/*
 * crs.hpp (stm32h5)
 *
 * The STM32H5's clock recovery system (RM0481 ch. 12), which trims the HSI48
 * against a reference. The block is version 1 of ST's design, and its driver
 * is brio/st/crs_v1.hpp: read its opening comment for the smallest use, every
 * rule of calling and the numbers. This file states what the STM32H5 decides
 * around the block and gives the driver the names a program uses:
 *
 *   Crs             the block
 *   CrsConfig       what Crs::start() takes; the defaults are the USB's frames
 *   crs_usb_felim   the tolerance limit against them, 90 ticks on this family
 *
 * The USB device driver (stm32h5/usb.hpp) starts the loop in its init() on the
 * HSI48 and stops it in its release(): a program that runs the USB there never
 * calls Crs itself, and reads it only to see the loop work. With the USB on a
 * PLL output that driver leaves the CRS alone, and a program may run it for
 * another user of the HSI48 (the RNG, against the LSE).
 *
 * The family's facts (docs/stm32h5/crs.md):
 *
 *  - TRIM has six bits, 32 out of reset.
 *  - The oscillator is calibrated to +-1 % at 30 C and wanders a further -4.5
 *    to +4 % over temperature; a step of TRIM is 0.175 %, 0.250 % at most
 *    (DS14258 table 44, DS14540 table 42). The loop's limit is a data-sheet
 *    figure, so the CRS is known only where that data sheet was read - the
 *    STM32H562, the H563 and the H523 (stm32h5/device_tables.hpp's crs_known)
 *    - and start() is refused by name elsewhere.
 *  - A Stop clears HSI48ON (11.4.9): after one the caller starts the HSI48
 *    again.
 *
 * ES0565 Rev 9 lists no CRS erratum for the STM32H562/H563, nor ES0621
 * Rev 3 for the STM32H523.
 */

#pragma once

#include <stdint.h>

#include "stm32h5xx.h"

#include "st/crs_v1.hpp"
#include "st/regs/crs_v1t6.hpp"
#include "stm32h5/chip.hpp"
#include "stm32h5/clock.hpp"
#include "stm32h5/device_tables.hpp"

namespace brio {

/// The STM32H5's block (CrsV1Chip).
struct Stm32h5Crs : Stm32h5Chip {
    using Regs = CrsV1t6Regs;
    [[gnu::always_inline]] static Regs::Block<Word>& regs() { return block_at<Regs::Block<Word>>(CRS_BASE); }

    /// RCC_APB1LENR.CRSEN and RCC_APB1LRSTR.CRSRST (11.8.29, 11.8.22).
    static void bus_clock(bool on) { Rcc::apb1l_clock(RCC_APB1LENR_CRSEN, on); }
    static bool bus_clock() { return Rcc::apb1l_clock(RCC_APB1LENR_CRSEN); }
    static void reset() { Rcc::apb1l_reset(RCC_APB1LRSTR_CRSRST); }

    static bool oscillator_ready() { return Rcc::hsi48_ready(); }
    static constexpr uint32_t trim_step_max_ppm = hsi48_trim_step_max_ppm;
};

static_assert(CrsV1Chip<Stm32h5Crs>);

/// The tolerance limit against the USB's frames.
inline constexpr uint8_t crs_usb_felim = crs_usb_felim_for(hsi48_trim_step_max_ppm);
static_assert(!crs_known || crs_usb_felim + crs_usb_frame_ticks < crs_usb_limit_ticks);

using CrsConfig = CrsV1<Stm32h5Crs>::Config;

/**
 * The block. A class template only so that the verbs that set the loop going
 * and stop it are refused on use where the manual or the data sheet was not
 * read (device_tables.hpp's crs_known); programs name it `Crs`.
 */
template <bool known = crs_known>
struct CrsOn : CrsV1<Stm32h5Crs> {
    CrsOn() = delete;

    static bool start(const CrsConfig& c) {
        static_assert(known, "brio Crs: the CRS is RM0481 ch. 12's and its tolerance limit the HSI48 trimming "
                             "step of the part's data sheet (DS14258, DS14540); on this part one of the two "
                             "was not read");
        return CrsV1<Stm32h5Crs>::start(c);
    }
    static void stop() {
        static_assert(known, "brio Crs: the CRS is refused on this part (start())");
        CrsV1<Stm32h5Crs>::stop();
    }
};

using Crs = CrsOn<>;

} // namespace brio
