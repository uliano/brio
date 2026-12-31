// The partner's chip itself, an RP2350B with clk_sys at 150 MHz: brio's
// drivers (brio/rp2350/) under the names partner/nets.hpp asks for. The
// clock, the three blocks out of reset (Pio<n>::reset()) and the DMA
// (Dma::init()) are the program's to start, before Nets<Rp2350>::open().

#pragma once

#include <stdint.h>

#include "nets.hpp"
#include "rp2350/dma.hpp"
#include "rp2350/pin.hpp"
#include "rp2350/pio.hpp"

namespace partner {

struct Rp2350 {
    Rp2350() = delete;
    static constexpr uint32_t sys_hz = 150'000'000;

    template <uint8_t n>
    using Block = brio::Pio<n>;
    template <uint8_t n, uint8_t sm>
    using Sm = brio::PioSm<n, sm>;

    /// Words between memory and a FIFO, paced by the FIFO's request. High
    /// priority: the recorder's words cannot wait for a longer block.
    template <uint8_t ch>
    struct Dma {
        Dma() = delete;
        using Channel = brio::DmaChannel<ch>;

        template <typename S>
        static void feed(const uint32_t* from, uint32_t words) {
            send<S>(from, words, brio::DmaStep::forward);
        }
        template <typename S>
        static void repeat(const uint32_t* from, uint32_t words) {
            send<S>(from, words, brio::DmaStep::fixed);
        }
        template <typename S>
        static void send(const uint32_t* from, uint32_t words, brio::DmaStep step) {
            start({.read = from,
                   .write = S::tx_address(),
                   .count = words,
                   .config = {.size = brio::DmaSize::word,
                              .read_step = step,
                              .write_step = brio::DmaStep::fixed,
                              .treq = S::dreq_tx,
                              .high_priority = true}});
        }
        template <typename S>
        static void collect(uint32_t* to, uint32_t words) {
            start({.read = S::rx_address(),
                   .write = to,
                   .count = words,
                   .config = {.size = brio::DmaSize::word,
                              .read_step = brio::DmaStep::fixed,
                              .treq = S::dreq_rx,
                              .high_priority = true}});
        }
        /// Words still to move; the last one counts until it landed.
        static uint32_t left() {
            const uint32_t n = Channel::count();
            return n != 0u ? n : (Channel::busy() ? 1u : 0u);
        }
        static void stop() { Channel::stop(); }

    private:
        static void start(const brio::DmaTransfer& t) {
            Channel::stop();
            Channel::clear_credits();   // a FIFO that was drained by hand left requests no word answers
            (void)Channel::load(t);
        }
    };

    static void hand(uint8_t gpio, uint8_t block) {
        (void)brio::Gpio::function(gpio, block == 0u   ? brio::PinFunction::pio0
                                         : block == 1u ? brio::PinFunction::pio1
                                                       : brio::PinFunction::pio2);
    }
    /// The bank's low half: every net is under GPIO32.
    static void drive(uint8_t gpio, bool level) {
        const uint32_t mask = 1UL << gpio;
        if (level) { brio::Gpio::out_set(mask); } else { brio::Gpio::out_clear(mask); }
        brio::Gpio::oe_set(mask);
        (void)brio::Gpio::function(gpio, brio::PinFunction::sio);
    }
    static void input(uint8_t gpio, Pull pull) {
        brio::Gpio::oe_clear(1UL << gpio);
        (void)brio::Gpio::function(gpio, brio::PinFunction::sio,
                                   {.pull = pull == Pull::up     ? brio::PinPull::up
                                            : pull == Pull::down ? brio::PinPull::down
                                                                 : brio::PinPull::none});
    }
    static bool read(uint8_t gpio) { return ((brio::Gpio::in() >> gpio) & 1u) != 0u; }
};
static_assert(Chip<Rp2350>);

} // namespace partner
