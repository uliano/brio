/*
 * otg_v1_desk_stm32f4.hpp
 *
 * The desk of the OTG core's suite (otg_v1_suite.hpp) on an STM32F4, over the
 * family's own (desk_stm32f4.hpp): the core whose pads go to the board's USB
 * connector, a clock whose PLL gives it 48 MHz, a load for the letter that
 * wants one, and the processor's sleep for the letter that takes it. The boards, and where their connectors go, are
 * docs/boards/: the F411CE's and the STM32F469I-DISCO's to the OTG_FS on PA11
 * and PA12, the 32F429IDISCOVERY's to the OTG_HS on PB14 and PB15. The
 * NUCLEO-F446RE has none.
 */

#pragma once

#include <stdint.h>

#include <utility>

#include "desk_stm32f4.hpp"
#include "usb_host.hpp"

#include "stm32f4/dma.hpp"
#include "stm32f4/usb.hpp"

namespace brio {

struct Stm32f4OtgParts : Stm32f4DeskParts {
    // The fastest rates whose VCO divides to 48 MHz: 96 MHz on the F411, 168
    // on the others, which stop at 180.
#if defined(STM32F411xE)
    using Clock = brio::Clock<ClockSource::pll_hse, 96'000'000, 25'000'000>;
#else
    using Clock = brio::Clock<ClockSource::pll_hse, 168'000'000, 8'000'000>;
#endif
#if defined(STM32F429xx)
    static constexpr OtgCore core = OtgCore::hs;
#else
    static constexpr OtgCore core = OtgCore::fs;
#endif
};

struct Stm32f4OtgDesk : StDesk<Stm32f4OtgParts> {
    using Chip = Stm32f4Otg<Stm32f4OtgParts::core>;
    using Host = UsbHostOnConsole<Console>;

    /// The load: four streams of DMA2 copying 2 KB from SRAM to SRAM at the
    /// highest level, each begun again at a turn of the suite's waits: the
    /// vector's accesses to the SRAM wait behind them.
    static bool load(bool on) {
        loaded_ = on;
        if (on) {
            for (uint32_t i = 0; i < words; ++i) {
                from_[i] = i * 0x9E37'79B9UL;
            }
            arm(Streams{});
            return true;
        }
        // A block is 512 words, two accesses each, four streams on one
        // SRAM: a millisecond is a bound with room to spare.
        const uint32_t t0 = cycles();
        while (busy(Streams{}) && cycles() - t0 < Clock::hz / 1'000u) {
        }
        bool sound = !busy(Streams{});
        for (uint32_t s = 0; s < streams; ++s) {
            for (uint32_t i = 0; i < words; ++i) {
                sound = sound && to_[s][i] == from_[i];
            }
        }
        return sound;
    }
    static uint32_t load_blocks() { return blocks_; }
    static void idle() {
        if (loaded_) {
            pump(Streams{});
        }
    }

    /// Sleep, as the kernel's idle enters it (stm32f4/platform.hpp): an
    /// interrupt pending ends it though masked. The cycle counter stands still
    /// meanwhile.
    static void sleep() {
        __DSB();
        __WFI();
    }

private:
    static constexpr uint32_t streams = 4;
    static constexpr uint32_t words = 512;
    using Streams = std::make_integer_sequence<uint8_t, streams>;

    template <uint8_t... s>
    static bool busy(std::integer_sequence<uint8_t, s...>) {
        return (DmaCopyEngine<2, s>::busy() || ...);
    }
    template <uint8_t... s>
    static void arm(std::integer_sequence<uint8_t, s...>) {
        (DmaCopyEngine<2, s>::arm(DmaPriority::very_high), ...);
        blocks_ = 0;
    }
    template <uint8_t... s>
    static void pump(std::integer_sequence<uint8_t, s...>) {
        ((!DmaCopyEngine<2, s>::busy() && DmaCopyEngine<2, s>::copy(to_[s], from_, words) ? void(++blocks_) : void()), ...);
    }
    static inline bool loaded_ = false;
    static inline uint32_t blocks_ = 0;
    static inline uint32_t from_[words];
    static inline uint32_t to_[streams][words];
};

} // namespace brio
