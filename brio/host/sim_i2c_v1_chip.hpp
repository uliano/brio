/*
 * sim_i2c_v1_chip.hpp
 *
 * The simulated chip that puts the driver of brio/st/i2c_v1.hpp on a PC: three
 * instances of the block made of RAM (brio/host/sim_i2c_v1.hpp), their pads and
 * interrupt lines, and the streams of brio/host/sim_dma_v2.hpp.
 *
 * The static state of SimI2cV1Chip is one machine; reset() first in every
 * test.
 */

#pragma once

#include <stdint.h>

#include <array>
#include <span>

#include "host/sim_bus.hpp"
#include "host/sim_chip.hpp"
#include "host/sim_dma.hpp"
#include "host/sim_dma_v2.hpp"
#include "host/sim_i2c_v1.hpp"
#include "host/sim_pads.hpp"
#include "st/i2c_v1.hpp"

namespace brio {

/**
 * The simulated chip's table for the block (I2cV1Chip): three instances on a
 * bus clock `divider` times slower than the core, an event line and an error
 * line each, the noise filters there or not. Every signal is on alternate
 * function 4 of the pads route() names; the DMA requests are wired to the
 * cells of cell(), as a controller of version 2 has them.
 */
template <uint32_t divider = 4, bool with_filter = true>
struct SimI2cV1Chip : SimDmaV2Chip {
    using Regs = I2cV1Regs;
    using PinPull = SimPull;

    static constexpr uint8_t instances = 3;
    static constexpr bool has_filter = with_filter;

    template <uint8_t n>
    static SimI2cV1& model() {
        static_assert(n >= 1u && n <= instances);
        return models_[n - 1u];
    }
    template <uint8_t n>
    static constexpr bool present() {
        return n >= 1u && n <= instances;
    }
    template <uint8_t n>
    static Regs::Block<SimWord>& regs() {
        return model<n>().block;
    }
    template <uint8_t n>
    static constexpr uint8_t event_irq() {
        return n == 3u ? uint8_t{72} : static_cast<uint8_t>(29u + 2u * n);
    }
    template <uint8_t n>
    static constexpr uint8_t error_irq() {
        return static_cast<uint8_t>(event_irq<n>() + 1u);
    }
    template <uint8_t n>
    static void bus_clock(bool on) {
        SimBus::idle();
        model<n>().bus_clock(on);
    }
    template <uint8_t n>
    static bool bus_clock() {
        SimBus::idle();
        return model<n>().bus_clock();
    }
    template <uint8_t n>
    static void reset() {
        SimBus::idle();
        model<n>().reset();
    }
    static constexpr uint32_t bus_hz(uint32_t hz) { return hz / divider; }

    static constexpr bool pad_carries(uint8_t, I2cV1Signal, const SimPinSel& p) { return p.valid(); }

    // ---- the DMA: a request is a wire to one stream and channel ------------------

    struct Cell {
        uint8_t stream;
        uint8_t channel;
    };
    /// On controller 1, one cell a direction.
    static constexpr Cell cell(uint8_t n, bool transmit) {
        constexpr Cell tx[]{{6, 1}, {7, 7}, {4, 3}};
        constexpr Cell rx[]{{0, 1}, {2, 7}, {1, 1}};
        return transmit ? tx[n - 1u] : rx[n - 1u];
    }
    template <uint8_t>
    static constexpr uint8_t dma_rx_request() {
        return 0;
    }
    template <uint8_t>
    static constexpr uint8_t dma_tx_request() {
        return 0;
    }
    template <uint8_t n, typename Engine, bool transmit>
    static constexpr bool engine_carries() {
        constexpr Cell at = cell(n, transmit);
        return sizeof(typename Engine::element) == 1u && Engine::controller == 1u && Engine::stream == at.stream &&
               Engine::channel == at.channel;
    }
    template <typename Tx>
    static void engine_start(std::span<const uint8_t> run) {
        Tx::mark_busy();
        (void)Tx::start_claimed(run);
    }

    /// The machine at time zero, the three instances on its bus, its pads,
    /// its interrupt lines and its DMA.
    static void reset(const SimPace& pace = {}, const SimDmaPace& dma = {}) {
        SimDmaV2Chip::reset(pace, dma);
        join<1>({'B', 6}, {'B', 7}, {'B', 5});
        join<2>({'B', 10}, {'B', 12}, {'B', 11});
        join<3>({'A', 8}, {'C', 9}, {'A', 9});
    }

private:
    template <uint8_t n>
    static void join(SimPadName scl, SimPadName sda, SimPadName smba) {
        SimI2cV1& m = model<n>();
        SimPads::route(scl, 4, m.scl);
        SimPads::route(sda, 4, m.sda);
        SimPads::route(smba, 4, m.smba);
        m.power_on(divider, with_filter);
        SimBus::attach(m, &m.block, sizeof m.block);
        SimBus::wire(event_irq<n>(), [](const void* self) { return static_cast<const SimI2cV1*>(self)->events(); }, &m);
        SimBus::wire(error_irq<n>(), [](const void* self) { return static_cast<const SimI2cV1*>(self)->errors(); }, &m);
        constexpr Cell tx = cell(n, true);
        constexpr Cell rx = cell(n, false);
        SimDmaV2Chip::model<1>().request(
            tx.stream, tx.channel, {[](const void* self) { return static_cast<const SimI2cV1*>(self)->dma_tx(); }, nullptr, &m});
        SimDmaV2Chip::model<1>().request(
            rx.stream, rx.channel,
            {[](const void* self) { return static_cast<const SimI2cV1*>(self)->dma_rx(); },
             [](void* self) {
                 static_cast<SimI2cV1*>(self)->dma_took(SimDmaV2Chip::model<1>().left(cell(n, false).stream));
             },
             &m});
    }

    static inline std::array<SimI2cV1, instances> models_{{{"I2C1", 5}, {"I2C2", 13}, {"I2C3", 9}}};
};

static_assert(I2cV1Chip<SimI2cV1Chip<>> && I2cV1Chip<SimI2cV1Chip<1, false>>);

} // namespace brio
