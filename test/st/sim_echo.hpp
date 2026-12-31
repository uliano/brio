/*
 * sim_echo.hpp
 *
 * The requester of the DMA's suites on a PC: a peripheral with one data
 * register each way whose transmitter comes back on its receiver, as a USART
 * has with its two lines joined. It is a stand-in and no model of a USART:
 * a data register and a shift register to send with, a data register and an
 * overrun flag to receive in, and the two DMA requests, each a LEVEL its flag
 * holds (RM0444 10.4.3).
 *
 * SimEchoPort is it as the suites ask a requester to be (the Port of
 * test/st/bdma_v1_suite.hpp), on requests 17 and 18 of SimDmaChip's
 * multiplexer.
 */

#pragma once

#include <stdint.h>

#include "host/sim_bus.hpp"
#include "host/sim_dmamux_v1.hpp"

namespace brio {

class SimEcho {
public:
    struct Block {
        SimWord DR;    ///< a write to send, a read to take
        SimWord CR;    ///< dmat, dmar
        SimWord SR;    ///< txe, tc, rxne, ore; a write clears ore
    };
    Block block;

    static constexpr uint32_t dmat = 1u << 0;
    static constexpr uint32_t dmar = 1u << 1;
    static constexpr uint32_t txe = 1u << 0;
    static constexpr uint32_t tc = 1u << 1;
    static constexpr uint32_t rxne = 1u << 2;
    static constexpr uint32_t ore = 1u << 3;

    void power_on(uint32_t frame) {
        frame_ = frame;
        control_ = 0;
        full_ = waiting_ = overrun_ = false;
        ends_ = SimBus::never;
    }

    uint32_t read(uint32_t offset, uint8_t) {
        if (offset == 0u) {
            waiting_ = false;
            return received_;
        }
        if (offset == 4u) {
            return control_;
        }
        return (full_ ? 0u : txe) | (!full_ && ends_ == SimBus::never ? tc : 0u) | (waiting_ ? rxne : 0u) |
               (overrun_ ? ore : 0u);
    }
    void write(uint32_t offset, uint32_t value, uint8_t) {
        if (offset == 0u) {
            held_ = static_cast<uint8_t>(value);
            full_ = true;
            load();
        } else if (offset == 4u) {
            control_ = value;
        } else {
            overrun_ = false;
        }
    }
    uint64_t next() const { return ends_; }
    void run() {
        ends_ = SimBus::never;
        if (waiting_) {
            overrun_ = true;   // the frame is lost, the one before it kept
        } else {
            received_ = shifted_;
            waiting_ = true;
        }
        load();
    }

    static bool asks_tx(const void* p) {
        const SimEcho& e = *static_cast<const SimEcho*>(p);
        return (e.control_ & dmat) != 0u && !e.full_;
    }
    static bool asks_rx(const void* p) {
        const SimEcho& e = *static_cast<const SimEcho*>(p);
        return (e.control_ & dmar) != 0u && e.waiting_;
    }

private:
    void load() {
        if (full_ && ends_ == SimBus::never) {
            shifted_ = held_;
            full_ = false;
            ends_ = SimBus::now() + frame_;
        }
    }

    uint32_t frame_ = 160;
    uint32_t control_ = 0;
    uint8_t held_ = 0;
    uint8_t shifted_ = 0;
    uint8_t received_ = 0;
    bool full_ = false;
    bool waiting_ = false;
    bool overrun_ = false;
    uint64_t ends_ = SimBus::never;
};

struct SimEchoPort {
    static constexpr uint32_t shortest_bit = 16;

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
