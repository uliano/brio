// The partner's chip on a PC: the model of the RP2350's PIO
// (brio/host/sim_pio.hpp) under the names partner/nets.hpp asks for.

#pragma once

#include <stdint.h>

#include "host/sim_pio.hpp"
#include "nets.hpp"

namespace partner {

struct SimBoard {
    SimBoard() = delete;
    static constexpr uint32_t sys_hz = 150'000'000;

    template <uint8_t n>
    using Block = brio::SimPioBlock<n>;
    template <uint8_t n, uint8_t sm>
    using Sm = brio::SimPioSm<n, sm>;
    template <uint8_t ch>
    using Dma = brio::SimPioDma<ch>;

    static void hand(uint8_t gpio, uint8_t block) { brio::SimPioPads::function(gpio, block); }
    static void drive(uint8_t gpio, bool level) { brio::SimPioPads::drive(gpio, level); }
    static void input(uint8_t gpio, Pull pull) {
        brio::SimPioPads::input(gpio, pull == Pull::up     ? brio::SimPull::up
                                      : pull == Pull::down ? brio::SimPull::down
                                                           : brio::SimPull::none);
    }
    static bool read(uint8_t gpio) { return brio::SimPioPads::read(gpio); }
};
static_assert(Chip<SimBoard>);

} // namespace partner
