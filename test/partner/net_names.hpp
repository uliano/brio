// The ten nets of the harness by name, and the partner's pad on each: all that
// a program without the partner's drivers knows of it, a suite on the board
// under test (test/st/partner_link.hpp) among them.

#pragma once

#include <stdint.h>

#include <array>

namespace partner {

/// The nets in the order of the partner's pads, so that one IN of ten pins
/// reads them all: an SPI's five wires, an I2C's two (pulled up on the
/// harness), a USART's three. `tx_rx` runs from the first instance's
/// transmitter to the second's receiver, `rx_tx` back.
enum class Net : uint8_t { sck, miso, mosi, nss, rdy, scl, sda, tx_rx, rx_tx, cts_rts };

inline constexpr uint8_t net_count = 10;
/// GP2 is the first of the ten.
inline constexpr uint8_t first_pad = 2;
/// Kept for the board under test, and touched by nothing here: its console
/// (UART0 on GP12 and GP13), its reset line, its supply on an input of the
/// converter.
inline constexpr uint8_t console_tx_pad = 12;
inline constexpr uint8_t console_rx_pad = 13;
inline constexpr uint8_t nrst_pad = 14;
inline constexpr uint8_t supply_pad = 40;

constexpr uint8_t number(Net n) { return static_cast<uint8_t>(n); }
constexpr uint8_t pad_of(Net n) { return static_cast<uint8_t>(first_pad + number(n)); }
constexpr uint16_t bit_of(Net n) { return static_cast<uint16_t>(1u << number(n)); }
/// The nets whose outputs only pull low, a pull-up of the harness raising them.
inline constexpr uint16_t open_drain_nets = static_cast<uint16_t>(bit_of(Net::scl) | bit_of(Net::sda));
constexpr const char* name_of(Net n) {
    constexpr std::array<const char*, net_count> names{"sck", "miso", "mosi", "nss",   "rdy",
                                                       "scl", "sda",  "tx_rx", "rx_tx", "cts_rts"};
    return names[number(n)];
}

struct Edge {
    Net net = Net::sck;
    bool rising = true;
};

} // namespace partner
