/*
 * nets_stm32h5.hpp
 *
 * The wires of the STM32H5 boards under test: the tables test/st/harness.hpp
 * describes. The alternate functions of these pads are DS14258's tables 15
 * and 16 (STM32H562) and DS14540's tables 14 and 15 (STM32H523); each program
 * states those it uses.
 */

#pragma once

#include <type_traits>

#include "board.hpp"
#include "stm32h5/pin.hpp"

#include "harness.hpp"

namespace brio {

/// The two boards with an STM32H562, LQFP64 and LQFP100: the same pads.
/// Ten jumpers. PB12 is the select of SPI2 and the data line of I2C2, so
/// `nss` and `sda` are one wire of three pads, which rests high where the bus
/// has its pull-up: nothing here drives it high but a select.
struct H562Nets {
    static constexpr const char* board = "the STM32H562 board";
    static constexpr std::array<HarnessNet, partner::net_count> nets{{
        net_of(Net::sck, {'B', 3}, {'B', 13}),
        net_of(Net::miso, {'B', 4}, {'B', 14}),
        net_of(Net::mosi, {'B', 5}, {'B', 15}),
        net_of(Net::nss, {'A', 15}, {'B', 12}),
        // 10 kOhm to the memory card's detect contacts, which hold it low.
        pulled_by_board(BoardPull::down, net_of(Net::rdy, {'A', 8}, {'C', 0})),
        net_of(Net::scl, {'B', 6}, {'B', 10}),
        joined_to(Net::nss, net_of(Net::sda, {'B', 7}, {'B', 12})),
        net_of(Net::tx_rx, {'A', 2}, {'C', 7}),
        net_of(Net::rx_tx, {'A', 3}, {'C', 6}),
        net_of(Net::cts_rts, {'A', 0}, {'A', 1}),
    }};
    static constexpr std::array<HarnessWire, 0> own{};
    static constexpr std::array<HarnessBare, 10> bare{{
        {{'A', 4}, "the DAC's first output and a converter's input; USART2's CK"},
        {{'A', 5}, "the DAC's second output and a converter's input; the SCK of the SPI that times a letter"},
        {{'B', 0}, "the SPI's D/C line; the meter's third input"},
        {{'B', 1}, "GPIO"},
        {{'B', 8}, "the FDCAN's receive pad; GPIO"},
        {{'C', 1}, "GPIO, the set"},
        {{'C', 2}, "GPIO, the set"},
        {{'C', 3}, "GPIO, the set"},
        {{'C', 4}, "GPIO, the set; LPTIM2's ETR"},
        {{'C', 5}, "GPIO, the pad a letter freezes"},
    }};
    static constexpr std::array<HarnessFixed, 18> fixed{{
        {{'A', 9}, "the console"},
        {{'A', 10}, "the console"},
        {{'A', 11}, "the USB connector"},
        {{'A', 12}, "the USB connector"},
        {{'A', 13}, "the debug port"},
        {{'A', 14}, "the debug port"},
        {{'B', 2}, "the LED"},
        {{'C', 8}, "the microSD socket"},
        {{'C', 9}, "the microSD socket"},
        {{'C', 10}, "the microSD socket"},
        {{'C', 11}, "the microSD socket"},
        {{'C', 12}, "the microSD socket"},
        {{'C', 13}, "the key"},
        {{'C', 14}, "the slow crystal"},
        {{'C', 15}, "the slow crystal"},
        {{'D', 2}, "the microSD socket"},
        {{'H', 0}, "the fast crystal"},
        {{'H', 1}, "the fast crystal"},
    }};
};

/// The board with an STM32H523 in the LQFP48: six jumpers, those of the
/// STM32H562 whose pads the package bonds.
struct H523Nets {
    static constexpr const char* board = "the STM32H523 board";
    static constexpr const char* no_port_c = "the LQFP48 bonds no PC0 to PC12, where the far ends are";
    static constexpr std::array<HarnessNet, partner::net_count> nets{{
        net_of(Net::sck, {'B', 3}, {'B', 13}),
        net_of(Net::miso, {'B', 4}, {'B', 14}),
        net_of(Net::mosi, {'B', 5}, {'B', 15}),
        net_of(Net::nss, {'A', 15}, {'B', 12}),
        no_net(Net::rdy, no_port_c),
        net_of(Net::scl, {'B', 6}, {'B', 10}),
        joined_to(Net::nss, net_of(Net::sda, {'B', 7}, {'B', 12})),
        no_net(Net::tx_rx, no_port_c),
        no_net(Net::rx_tx, no_port_c),
        no_net(Net::cts_rts, "PA0 is the key"),
    }};
    static constexpr std::array<HarnessWire, 0> own{};
    static constexpr std::array<HarnessBare, 7> bare{{
        {{'A', 1}, "LPTIM1's first input"},
        {{'A', 2}, "LPTIM1's second input"},
        {{'A', 4}, "the DAC's first output and a converter's input"},
        {{'A', 5}, "the DAC's second output and a converter's input"},
        {{'A', 8}, "SPI1's RDY: its far end is not bonded, and the pad's own pull is the client"},
        {{'B', 0}, "the SPI's D/C line"},
        {{'B', 8}, "the FDCAN's receive pad"},
    }};
    static constexpr std::array<HarnessFixed, 12> fixed{{
        {{'A', 0}, "the key"},
        {{'A', 9}, "the console"},
        {{'A', 10}, "the console"},
        {{'A', 11}, "the USB connector"},
        {{'A', 12}, "the USB connector"},
        {{'A', 13}, "the debug port"},
        {{'A', 14}, "the debug port"},
        {{'C', 13}, "the LED"},
        {{'C', 14}, "the slow crystal"},
        {{'C', 15}, "the slow crystal"},
        {{'H', 0}, "the fast crystal"},
        {{'H', 1}, "the fast crystal"},
    }};
};

static_assert(board::is("h562rg") || board::is("h562vg") || board::is("h523ce"),
              "nets_stm32h5.hpp: a board with no table of wires");

using Nets = Harness<std::conditional_t<board::is("h523ce"), H523Nets, H562Nets>, Stm32h5Gpio>;

} // namespace brio
