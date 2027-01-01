/*
 * nets_stm32f4.hpp
 *
 * The wires of the STM32F4 boards under test: the tables test/st/harness.hpp
 * describes, one a board, chosen by the chip the program is built for. The
 * alternate functions of these pads are those of the data sheets' tables
 * (DS10693 table 11, DS10314 table 9); each program states those it uses.
 */

#pragma once

#include "stm32f4/device_tables.hpp"
#include "stm32f4/pin.hpp"

#include "harness.hpp"

namespace brio {

#if defined(STM32F446xx)

/// The Nucleo board with an STM32F446: twelve jumpers, on nine of the nets and
/// a wire for the ADC. SPI2's select is on PB9 and not on PB12, which is the
/// second CAN's receive pad and wants nothing on it.
struct F446Nets {
    static constexpr const char* board = "the STM32F446 Nucleo";
    static constexpr std::array<HarnessNet, partner::net_count> nets{{
        net_of(Net::sck, {'B', 3}, {'B', 13}),
        net_of(Net::miso, {'B', 4}, {'B', 14}),
        net_of(Net::mosi, {'B', 5}, {'B', 15}),
        net_of(Net::nss, {'A', 15}, {'B', 9}),
        no_net(Net::rdy, "the SPI of this chip has no ready line"),
        net_of(Net::scl, {'B', 6}, {'B', 10}, {'C', 6}),
        net_of(Net::sda, {'B', 7}, {'C', 12}, {'C', 7}),
        net_of(Net::tx_rx, {'A', 9}, {'C', 11}),
        net_of(Net::rx_tx, {'A', 10}, {'C', 10}),
        net_of(Net::cts_rts, {'A', 11}, {'A', 12}),
    }};
    static constexpr std::array<HarnessWire, 3> own{{
        {.name = "first output", .suite = "the ADC", .pads = {{{'A', 4}, {'C', 0}}}, .standing = true},
        {.name = "alert", .suite = "the I2C", .pads = {{{'B', 5}, {'B', 12}}}},
        {.name = "bus", .suite = "the CAN", .pads = {{{'B', 8}, {'B', 9}, {'B', 12}, {'B', 13}}}},
    }};
    static constexpr std::array<HarnessBare, 12> bare{{
        {{'A', 5}, "the DAC's second output, with the LED", true},
        {{'A', 8}, "the USART's CK"},
        {{'B', 0}, "the SPI's D/C line"},
        {{'B', 8}, "the first CAN's receive pad"},
        {{'B', 12}, "the second CAN's receive pad"},
        {{'C', 1}, "GPIO, the set"},
        {{'C', 2}, "GPIO, the set"},
        {{'C', 3}, "GPIO, the set"},
        {{'C', 4}, "GPIO"},
        {{'C', 5}, "GPIO, the pad a letter freezes"},
        {{'C', 8}, "GPIO"},
        {{'C', 9}, "the DAC's trigger from EXTI line 9"},
    }};
    static constexpr std::array<HarnessFixed, 10> fixed{{
        {{'A', 2}, "the console"},
        {{'A', 3}, "the console"},
        {{'A', 13}, "the debug port"},
        {{'A', 14}, "the debug port"},
        {{'B', 2}, "the boot pin BOOT1"},
        {{'C', 13}, "the button"},
        {{'C', 14}, "the slow crystal"},
        {{'C', 15}, "the slow crystal"},
        {{'H', 0}, "the fast clock"},
        {{'H', 1}, "the fast clock"},
    }};
};
using Nets = Harness<F446Nets, Stm32f4Gpio>;

#elif defined(STM32F411xE)

/// The board with an STM32F411 in the package of 48 pads: twelve jumpers, on
/// seven of the nets.
///
/// The chip has three USARTs: the first is the console's, and the third has
/// PA11 and PA12 alone, which are the USB connector's. So `tx_rx` and `rx_tx`
/// have one pad each, for the harness, `cts_rts` serves the timers, and the
/// USART's suite brings its three wires with it.
struct F411Nets {
    static constexpr const char* board = "the STM32F411 board";
    static constexpr std::array<HarnessNet, partner::net_count> nets{{
        net_of(Net::sck, {'B', 3}, {'B', 13}),
        net_of(Net::miso, {'B', 4}, {'B', 14}, {'A', 5}),
        net_of(Net::mosi, {'B', 5}, {'B', 15}, {'A', 8}, {'A', 1}),
        net_of(Net::nss, {'A', 4}, {'B', 12}),
        no_net(Net::rdy, "the SPI of this chip has no ready line"),
        net_of(Net::scl, {'B', 6}, {'B', 10}),
        net_of(Net::sda, {'B', 7}, {'B', 9}),
        net_of(Net::tx_rx, {'A', 2}),
        net_of(Net::rx_tx, {'A', 3}),
        net_of(Net::cts_rts, {'B', 1}, {'A', 7}, {'A', 6}, {'A', 15}),
    }};
    static constexpr std::array<HarnessWire, 4> own{{
        {.name = "near to far", .suite = "the USART", .pads = {{{'A', 2}, {'A', 12}}}},
        {.name = "far to near", .suite = "the USART", .pads = {{{'A', 3}, {'A', 11}}}},
        {.name = "flow control", .suite = "the USART", .pads = {{{'A', 0}, {'A', 1}}}},
        {.name = "alert", .suite = "the I2C", .pads = {{{'B', 5}, {'B', 12}}}},
    }};
    static constexpr std::array<HarnessBare, 2> bare{{
        {{'B', 0}, "the SPI's D/C line; GPIO"},
        {{'B', 8}, "GPIO"},
    }};
    static constexpr std::array<HarnessFixed, 13> fixed{{
        {{'A', 0}, "the key"},
        {{'A', 9}, "the console"},
        {{'A', 10}, "the console"},
        {{'A', 11}, "the USB connector"},
        {{'A', 12}, "the USB connector"},
        {{'A', 13}, "the debug port"},
        {{'A', 14}, "the debug port"},
        {{'B', 2}, "the boot pin BOOT1"},
        {{'C', 13}, "the LED"},
        {{'C', 14}, "the slow crystal"},
        {{'C', 15}, "the slow crystal"},
        {{'H', 0}, "the fast crystal"},
        {{'H', 1}, "the fast crystal"},
    }};
};
using Nets = Harness<F411Nets, Stm32f4Gpio>;

#elif defined(STM32F469xx)

/// The 32F469IDISCOVERY: two jumpers, for the I2C. The bus is the touch
/// controller's too, with 1.5 kOhm of the board's on each line, and PC9 is a
/// data line of the microSD socket, which must be empty. No other suite of
/// this board wants a wire.
struct F469Nets {
    static constexpr const char* unused = "no suite of this board wants it";
    static constexpr const char* board = "the STM32F469 Discovery";
    static constexpr std::array<HarnessNet, partner::net_count> nets{{
        no_net(Net::sck, unused),
        no_net(Net::miso, unused),
        no_net(Net::mosi, unused),
        no_net(Net::nss, unused),
        no_net(Net::rdy, "the SPI of this chip has no ready line"),
        pulled_by_board(BoardPull::up, net_of(Net::scl, {'B', 8}, {'A', 8})),
        pulled_by_board(BoardPull::up, net_of(Net::sda, {'B', 9}, {'C', 9})),
        no_net(Net::tx_rx, unused),
        no_net(Net::rx_tx, unused),
        no_net(Net::cts_rts, unused),
    }};
    static constexpr std::array<HarnessWire, 0> own{};
    static constexpr std::array<HarnessBare, 5> bare{{
        {{'A', 4}, "the DAC's first output"},
        {{'A', 5}, "the DAC's second output"},
        {{'B', 5}, "the second CAN's receive pad"},
        {{'D', 0}, "the first CAN's receive pad, and the SDRAM's D2, its controller off"},
        {{'G', 14}, "the DMA's requester, a USART in single-wire mode"},
    }};
    static constexpr std::array<HarnessFixed, 15> fixed{{
        {{'A', 0}, "the button"},
        {{'A', 9}, "the USB connector"},
        {{'A', 10}, "the USB connector"},
        {{'A', 11}, "the USB connector"},
        {{'A', 12}, "the USB connector"},
        {{'A', 13}, "the debug port"},
        {{'A', 14}, "the debug port"},
        {{'B', 2}, "the USB's power switch"},
        {{'B', 6}, "the serial flash"},
        {{'B', 7}, "the USB's over-current flag"},
        {{'B', 10}, "the console"},
        {{'B', 11}, "the console"},
        {{'D', 4}, "an LED"},
        {{'D', 5}, "an LED"},
        {{'G', 6}, "an LED"},
    }};
};
using Nets = Harness<F469Nets, Stm32f4Gpio>;

#elif defined(STM32F429xx)

/// The STM32F429I-DISC1: none of the ten stands. The pads the I2C and the
/// USART use are inputs of the display too, and one lights an LED, so each
/// suite puts its wires in and takes them out.
struct F429Nets {
    static constexpr const char* unused = "no suite of this board wants it";
    static constexpr const char* apart = "the board's own parts share its pads: see the jumpers of one suite";
    static constexpr const char* board = "the STM32F429 Discovery";
    static constexpr std::array<HarnessNet, partner::net_count> nets{{
        no_net(Net::sck, unused),
        no_net(Net::miso, unused),
        no_net(Net::mosi, unused),
        no_net(Net::nss, unused),
        no_net(Net::rdy, "the SPI of this chip has no ready line"),
        no_net(Net::scl, apart),
        no_net(Net::sda, apart),
        no_net(Net::tx_rx, apart),
        no_net(Net::rx_tx, apart),
        no_net(Net::cts_rts, apart),
    }};
    static constexpr std::array<HarnessWire, 5> own{{
        {.name = "clock", .suite = "the I2C", .pads = {{{'B', 8}, {'B', 10}}}},
        {.name = "data", .suite = "the I2C", .pads = {{{'B', 9}, {'B', 11}}}},
        {.name = "near to far", .suite = "the USART", .pads = {{{'D', 5}, {'G', 9}}}},
        {.name = "far to near", .suite = "the USART", .pads = {{{'D', 6}, {'G', 14}}}},
        {.name = "flow control", .suite = "the USART", .pads = {{{'D', 3}, {'D', 4}}}},
    }};
    static constexpr std::array<HarnessBare, 4> bare{{
        {{'A', 4}, "the DAC's first output, with the display's VSYNC", true},
        {{'A', 5}, "the DAC's second output"},
        {{'D', 5}, "the DMA's requester, a USART in single-wire mode"},
        {{'D', 7}, "the USART's CK"},
    }};
    static constexpr std::array<HarnessFixed, 9> fixed{{
        {{'A', 0}, "the button"},
        {{'A', 9}, "the console"},
        {{'A', 10}, "the console"},
        {{'A', 13}, "the debug port"},
        {{'A', 14}, "the debug port"},
        {{'B', 14}, "the USB connector"},
        {{'B', 15}, "the USB connector"},
        {{'G', 13}, "an LED"},
        {{'G', 14}, "an LED"},
    }};
};
using Nets = Harness<F429Nets, Stm32f4Gpio>;

#else
#error "nets_stm32f4.hpp: a board with no table of wires"
#endif

} // namespace brio
