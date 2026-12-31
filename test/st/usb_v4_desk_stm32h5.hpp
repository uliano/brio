/*
 * usb_v4_desk_stm32h5.hpp
 *
 * The desk of the USB suite (usb_v4_suite.hpp) on an STM32H5, over the
 * family's own (desk_stm32h5.hpp): the block's table, the source of its
 * 48 MHz, the clock that source asks for, and a load for the letter that
 * wants one. Three programs share it, one a source: test_st_usb_v4 (the
 * HSI48 trimmed by the CRS), test_st_usb_v4_pll1 and test_st_usb_v4_pll3.
 */

#pragma once

#include <type_traits>

#include "desk_stm32h5.hpp"
#include "usb_v4_host.hpp"

#include "stm32h5/dma.hpp"
#include "stm32h5/usb.hpp"

namespace brio {

/// The program's clock for a source of the USB's 48 MHz: the board's, 250 MHz,
/// for the HSI48; the same with PLL3's Q at 48 MHz; and for PLL1's Q, which
/// shares its VCO with the system clock, 240 MHz, the nearest to 250 whose VCO
/// (480 MHz) divides to 48.
template <UsbKernel kernel>
using Stm32h5UsbClock = std::conditional_t<
    kernel == UsbKernel::hsi48, board::Clock,
    std::conditional_t<kernel == UsbKernel::pll3_q,
                       Clock<ClockSource::pll_hse, 250'000'000, board::hse_hz, HseMode::crystal, PllOutputs{.pll3_q = 48'000'000}>,
                       Clock<ClockSource::pll_hse, 240'000'000, board::hse_hz, HseMode::crystal, PllOutputs{.pll1_q = 48'000'000}>>>;

template <UsbKernel kernel>
struct Stm32h5UsbParts : Stm32h5DeskParts {
    using Clock = Stm32h5UsbClock<kernel>;
};

template <UsbKernel kernel>
struct Stm32h5UsbDesk : StDesk<Stm32h5UsbParts<kernel>> {
    using Chip = Stm32h5Usb<>;
    static constexpr UsbKernel source = kernel;
    using Host = UsbHostOnConsole<typename StDesk<Stm32h5UsbParts<kernel>>::Console>;

    /// The load: the eight channels of GPDMA1 copying 2 KB from SRAM to SRAM
    /// at the arbiter's highest level, each begun again at a turn of the
    /// suite's waits.
    static bool load(bool on) {
        if (on) {
            for (uint32_t i = 0; i < words; ++i) {
                from_[i] = i * 0x9E37'79B9UL;
            }
        }
        loaded_ = on;
        bool sound = true;
        if (!on) {
            // A block is 512 words, two accesses each; eight share the SRAMs
            // with the core: a millisecond is a bound with room to spare.
            const uint32_t t0 = StDesk<Stm32h5UsbParts<kernel>>::cycles();
            while (busy(Channels{}) && StDesk<Stm32h5UsbParts<kernel>>::cycles() - t0 < Stm32h5UsbClock<kernel>::hz / 1'000u) {
            }
            sound = !busy(Channels{});
            for (uint32_t c = 0; c < channels; ++c) {
                for (uint32_t i = 0; i < words; ++i) {
                    sound = sound && to_[c][i] == from_[i];
                }
            }
        } else {
            arm(Channels{});
        }
        return sound;
    }
    static uint32_t load_blocks() { return blocks_; }
    static void idle() {
        if (loaded_) {
            pump(Channels{});
        }
    }

private:
    static constexpr uint32_t channels = 8;
    static constexpr uint32_t words = 512;
    using Channels = std::make_integer_sequence<uint8_t, channels>;

    template <uint8_t... c>
    static bool busy(std::integer_sequence<uint8_t, c...>) {
        return (DmaCopyEngine<1, c>::busy() || ...);
    }
    template <uint8_t... c>
    static void arm(std::integer_sequence<uint8_t, c...>) {
        (DmaCopyEngine<1, c>::arm(DmaPriority::high), ...);
        blocks_ = 0;
    }
    template <uint8_t... c>
    static void pump(std::integer_sequence<uint8_t, c...>) {
        ((!DmaCopyEngine<1, c>::busy() && DmaCopyEngine<1, c>::copy(to_[c], from_, words) ? void(++blocks_) : void()), ...);
    }
    static inline bool loaded_ = false;
    static inline uint32_t blocks_ = 0;
    static inline uint32_t from_[words];
    static inline uint32_t to_[channels][words];
};

} // namespace brio
