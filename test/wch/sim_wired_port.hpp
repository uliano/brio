/*
 * sim_wired_port.hpp
 *
 * The requester of the DMA's suites on a PC chip with no request multiplexer
 * (brio/host/sim_dma_wch.hpp): the peripheral of test/st/sim_echo.hpp, whose
 * transmitter comes back on its receiver, its two requests wired to channel 3
 * and channel 2 of the first controller, where a CH32 has SPI1's, and its data
 * register a half-word wide, as SPI1's is.
 */

#pragma once

#include <stdint.h>

#include "../st/sim_echo.hpp"

namespace brio {

template <typename Chip>
struct SimWiredPort {
    static constexpr uint32_t shortest_bit = 16;
    static constexpr uint8_t register_bytes = 2;
    static constexpr uint8_t tx_channel = 3;
    static constexpr uint8_t rx_channel = 2;

    /// After Chip::reset(): the device on the bus, its requests wired.
    static void attach() {
        echo_.half_word = true;
        echo_.power_on(10u * shortest_bit);
        SimBus::attach(echo_, &echo_.block, sizeof echo_.block);
        Chip::wire(tx_channel, &SimEcho::asks_tx, &echo_);
        Chip::wire(rx_channel, &SimEcho::asks_rx, &echo_);
    }

    static bool open(uint32_t bit) {
        echo_.power_on(10u * bit);
        return true;
    }
    static void close() { echo_.block.CR = 0; }
    static volatile void* tx() { return &echo_.block.DR; }
    static volatile void* rx() { return &echo_.block.DR; }
    static constexpr uint8_t rx_request() { return 0; }
    static constexpr uint8_t tx_request() { return 0; }
    static void ask_tx(bool on) { ask(SimEcho::dmat, on); }
    static void ask_rx(bool on) { ask(SimEcho::dmar, on); }
    static bool sent() { return (echo_.block.SR & SimEcho::tc) != 0u; }
    static bool overrun() { return (echo_.block.SR & SimEcho::ore) != 0u; }
    static void drain() {
        (void)static_cast<uint32_t>(echo_.block.DR);
        echo_.block.SR = 0;
    }

private:
    static void ask(uint32_t bit, bool on) {
        echo_.block.CR = on ? (echo_.block.CR | bit) : (echo_.block.CR & ~bit);
    }
    static inline SimEcho echo_{};
};

} // namespace brio
