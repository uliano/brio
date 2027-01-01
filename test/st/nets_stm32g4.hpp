/*
 * nets_stm32g4.hpp
 *
 * The wires of the STM32G4 board under test: the table test/st/harness.hpp
 * describes. The alternate functions of these pads are DS12288's table 13; each
 * program states those it uses.
 */

#pragma once

#include "stm32g4/device_tables.hpp"
#include "stm32g4/pin.hpp"

#include "harness.hpp"

namespace brio {

#if defined(STM32G474xx)

/// The board with an STM32G474 in the package of 48 pads: thirteen jumpers, on
/// eight of the nets and a wire for the timers. PB13 is both the clock of SPI2
/// and the clear-to-send of USART3, and the board has no pad else for either,
/// so `sck` and `cts_rts` are one wire.
///
/// The converters and the DAC need wires that would join two nets if they
/// stayed: PA4 and PA5, the DAC's pads, are on `nss` and on the timers' wire,
/// and the only pads ADC1 and ADC2 share with them free are PA0 and PA1, on
/// `tx_rx` and `mosi`. They are put in for the two suites that want them, and last in a
/// session: the two of the ADC and the one of the comparator, when every suite
/// that runs on the standing wires has run.
struct G474Nets {
    static constexpr const char* board = "the STM32G474 board";
    static constexpr std::array<HarnessNet, partner::net_count> nets{{
        net_of(Net::sck, {'C', 10}, {'B', 13}),
        net_of(Net::miso, {'C', 11}, {'A', 10}),
        net_of(Net::mosi, {'B', 5}, {'B', 15}, {'A', 1}),
        net_of(Net::nss, {'A', 4}, {'B', 12}),
        no_net(Net::rdy, "the SPI of this chip has no ready line"),
        net_of(Net::scl, {'A', 15}, {'C', 4}),
        net_of(Net::sda, {'B', 9}, {'A', 8}),
        net_of(Net::tx_rx, {'B', 10}, {'B', 7}, {'B', 4}, {'A', 0}),
        net_of(Net::rx_tx, {'B', 11}, {'B', 6}),
        joined_to(Net::sck, net_of(Net::cts_rts, {'B', 13}, {'B', 14})),
    }};
    static constexpr std::array<HarnessWire, 4> own{{
        {.name = "wave", .suite = "the timers", .pads = {{{'A', 6}, {'A', 5}}}, .standing = true},
        {.name = "first output", .suite = "the ADC", .pads = {{{'A', 4}, {'A', 0}}}},
        {.name = "second output", .suite = "the ADC", .pads = {{{'A', 5}, {'A', 1}}}},
        {.name = "plus input", .suite = "the comparator", .pads = {{{'A', 4}, {'A', 1}}}},
    }};
    static constexpr std::array<HarnessBare, 6> bare{{
        {{'A', 7}, "the QUADSPI's IO2; COMP2; GPIO"},
        {{'A', 9}, "the meter's third input; GPIO"},
        {{'B', 0}, "the SPI's D/C line; the QUADSPI's IO1; COMP4; GPIO, the set"},
        {{'B', 1}, "the QUADSPI's IO0; GPIO, the set"},
        {{'B', 2}, "LPTIM1's output; RTC_OUT2; GPIO, the set"},
        {{'B', 3}, "the FDCAN's receive pad; GPIO, the pad a letter freezes"},
    }};
    static constexpr std::array<HarnessFixed, 14> fixed{{
        {{'A', 2}, "the console"},
        {{'A', 3}, "the console"},
        {{'A', 11}, "the USB connector"},
        {{'A', 12}, "the USB connector"},
        {{'A', 13}, "the debug port"},
        {{'A', 14}, "the debug port"},
        {{'B', 8}, "the boot key, 10 kOhm to ground"},
        {{'C', 6}, "the LED"},
        {{'C', 13}, "the key"},
        {{'C', 14}, "the slow crystal"},
        {{'C', 15}, "the slow crystal"},
        {{'F', 0}, "the fast crystal"},
        {{'F', 1}, "the fast crystal"},
        {{'G', 10}, "the reset"},
    }};
};

using Nets = Harness<G474Nets, Stm32g4Gpio>;

#else
#error "nets_stm32g4.hpp: a board with no table of wires"
#endif

} // namespace brio
