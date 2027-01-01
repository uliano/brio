/*
 * nets_stm32g0.hpp
 *
 * The wires of the STM32G0 boards under test: the tables test/st/harness.hpp
 * describes. The alternate functions of these pads are DS13560's tables 13 to
 * 24 (STM32G0B1) and DS12232's tables 13 to 17 (STM32G071); each program
 * states those it uses.
 */

#pragma once

#include "stm32g0/device_tables.hpp"
#include "stm32g0/pin.hpp"

#include "harness.hpp"

namespace brio {

#if defined(STM32G0B1xx)

/// The boards with an STM32G0B1, in the LQFP48 and, on a Nucleo, in the
/// LQFP64: the same pads. Fourteen jumpers on nine nets. The pads past the
/// second are the timers', and on `nss` the comparator's, which the DAC reaches
/// through PA4.
template <bool lqfp64>
struct G0b1Nets {
    static constexpr const char* board = "the STM32G0B1 board";
    static constexpr std::array<HarnessNet, partner::net_count> nets{{
        net_of(Net::sck, {'B', 3}, {'B', 13}),
        net_of(Net::miso, {'B', 4}, {'B', 14}, {'C', 7}),
        net_of(Net::mosi, {'B', 5}, {'B', 15}),
        net_of(Net::nss, {'A', 4}, {'B', 12}, {'A', 1}),
        no_net(Net::rdy, "the SPI of this chip has no ready line"),
        net_of(Net::scl, {'B', 8}, {'A', 9}),
        net_of(Net::sda, {'B', 9}, {'A', 10}),
        net_of(Net::tx_rx, {'B', 10}, {'B', 7}, {'A', 7}, {'A', 8}),
        net_of(Net::rx_tx, {'B', 11}, {'B', 6}),
        net_of(Net::cts_rts, {'A', 6}, {'D', 2}, {'A', 0}),
    }};
    static constexpr std::array<HarnessWire, 0> own{};
    static constexpr std::array<HarnessBare, lqfp64 ? 9 : 8> bare = [] {
        std::array<HarnessBare, lqfp64 ? 9 : 8> b{{
            {{'A', 5}, "the DAC's second output and a converter's input; GPIO", lqfp64},   // the Nucleo's LED
            {{'A', 15}, "GPIO"},
            {{'B', 0}, "the SPI's D/C line; the meter's third input; LPTIM1's output; COMP3; GPIO, the set"},
            {{'B', 1}, "USART3's CK; GPIO, the set"},
            {{'B', 2}, "GPIO, the set"},
            {{'D', 0}, "the FDCAN's receive pad"},
            {{'D', 1}, "the FDCAN's transmit pad"},
            {{'D', 3}, "GPIO, the pad a letter freezes"},
        }};
        if constexpr (lqfp64) b[8] = {{'C', 9}, "the DAC's trigger on EXTI line 9"};
        return b;
    }();
    static constexpr std::array<HarnessFixed, 12> fixed{{
        {{'A', 2}, "the console"},
        {{'A', 3}, "the console"},
        {{'A', 11}, "the USB connector"},
        {{'A', 12}, "the USB connector"},
        {{'A', 13}, "the debug port"},
        {{'A', 14}, "the debug port"},
        {{'C', 6}, "the LED of the LQFP48's board"},
        {{'C', 13}, "the key"},
        {{'C', 14}, "the slow crystal"},
        {{'C', 15}, "the slow crystal"},
        {{'F', 0}, "the fast crystal"},
        {{'F', 1}, "the fast crystal"},
    }};
};

using Nets = Harness<G0b1Nets<package == Package::lqfp64>, Stm32g0Gpio>;

#elif defined(STM32G071xx)

/// The Nucleo with an STM32G071: seven jumpers on six nets. Its I2C2 is not on
/// the STM32G0B1's pads, and the suites of the serial nets are not built for
/// it.
struct G071Nets {
    static constexpr const char* board = "the STM32G071 board";
    static constexpr const char* no_serial = "USART3 is a basic one on this chip, and no suite joins it to another";
    static constexpr std::array<HarnessNet, partner::net_count> nets{{
        net_of(Net::sck, {'B', 3}, {'B', 13}),
        net_of(Net::miso, {'B', 4}, {'B', 14}),
        net_of(Net::mosi, {'B', 5}, {'B', 15}),
        net_of(Net::nss, {'A', 4}, {'B', 12}, {'A', 1}),
        no_net(Net::rdy, "the SPI of this chip has no ready line"),
        net_of(Net::scl, {'B', 8}, {'B', 10}),
        net_of(Net::sda, {'B', 9}, {'B', 11}),
        no_net(Net::tx_rx, no_serial),
        no_net(Net::rx_tx, no_serial),
        no_net(Net::cts_rts, no_serial),
    }};
    static constexpr std::array<HarnessWire, 0> own{};
    static constexpr std::array<HarnessBare, 6> bare{{
        {{'A', 0}, "COMP1's output"},
        {{'A', 5}, "the DAC's second output", true},   // the board's LED
        {{'B', 0}, "the SPI's D/C line; LPTIM1's output"},
        {{'B', 6}, "the DMA's requester; LPTIM1's ETR"},
        {{'B', 7}, "LPTIM1's second input"},
        {{'C', 9}, "the DAC's trigger on EXTI line 9"},
    }};
    static constexpr std::array<HarnessFixed, 7> fixed{{
        {{'A', 2}, "the console"},
        {{'A', 3}, "the console"},
        {{'A', 13}, "the debug port"},
        {{'A', 14}, "the debug port"},
        {{'C', 13}, "the key"},
        {{'C', 14}, "the slow crystal"},
        {{'C', 15}, "the slow crystal"},
    }};
};

using Nets = Harness<G071Nets, Stm32g0Gpio>;

#else
#error "nets_stm32g0.hpp: a board with no table of wires"
#endif

} // namespace brio
