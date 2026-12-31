/*
 * sim_echo.hpp
 *
 * The requester of the DMA's suites on a PC, SimEcho (sim_echo_device.hpp: a
 * transmitter whose frames come back on its own receiver), as the suites ask
 * a requester to be (the Port of test/st/bdma_v1_suite.hpp), on requests 17
 * and 18 of SimDmaChip's multiplexer.
 */

#pragma once

#include <stdint.h>

#include "host/sim_bus.hpp"
#include "host/sim_dmamux_v1.hpp"

#include "sim_echo_device.hpp"

namespace brio {

struct SimEchoPort {
    static constexpr uint32_t shortest_bit = 16;
    static constexpr uint8_t register_bytes = 4;

    /// After SimDmaChip::reset(): the device on the bus, its requests wired.
    static void attach() {
        echo_.power_on(10u * shortest_bit);
        SimBus::attach(echo_, &echo_.block, sizeof echo_.block);
        SimDmaChip::mux().source(rx_request(), &SimEcho::asks_rx, nullptr, &echo_);
        SimDmaChip::mux().source(tx_request(), &SimEcho::asks_tx, nullptr, &echo_);
    }

    static bool open(uint32_t bit) {
        echo_.power_on(10u * bit);
        return true;
    }
    static void close() { echo_.block.CR = 0; }
    static volatile void* tx() { return &echo_.block.DR; }
    static volatile void* rx() { return &echo_.block.DR; }
    static constexpr uint8_t rx_request() { return 17; }
    static constexpr uint8_t tx_request() { return 18; }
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
