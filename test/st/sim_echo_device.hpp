/*
 * sim_echo_device.hpp
 *
 * The requester of the DMA's suites on a PC: a peripheral with one data
 * register each way whose transmitter comes back on its receiver, as a USART
 * has with its two lines joined. It is a stand-in and no model of a USART:
 * a data register and a shift register to send with, a data register and an
 * overrun flag to receive in, and the two DMA requests, each a LEVEL its flag
 * holds - but with the overrun flag up nothing received asks, as a USART of
 * the STM32H562RG does (docs/st/gpdma_v1.md): a letter that starts a receive
 * run on a receiver left overrun fails here too. A program joins asks_tx() and asks_rx() to its model's request lines
 * (sim_echo.hpp does it for the chip with a request multiplexer).
 */

#pragma once

#include <stdint.h>

#include "host/sim_bus.hpp"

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

    /// The data register is a half-word wide: a word read finds the frame in
    /// both its halves.
    bool half_word = false;

    void power_on(uint32_t frame) {
        frame_ = frame;
        control_ = 0;
        full_ = waiting_ = overrun_ = false;
        ends_ = SimBus::never;
    }

    uint32_t read(uint32_t offset, uint8_t bytes) {
        if (offset == 0u) {
            waiting_ = false;
            return half_word && bytes > 2u ? received_ * 0x1'0001u : received_;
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
        return (e.control_ & dmar) != 0u && e.waiting_ && !e.overrun_;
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

} // namespace brio
