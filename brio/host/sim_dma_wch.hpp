/*
 * sim_dma_wch.hpp
 *
 * A chip on a PC whose DMA is laid out as on WCH's CH32: ST's basic
 * controller (sim_bdma_v1.hpp) with each channel wired to its requests and no
 * multiplexer, every channel on an interrupt line of its own, and no reset
 * bit. In two sizes, SimWchDmaChip<false> as a CH32V003 or a CH32V006 is - one
 * controller of seven channels - and SimWchDmaChip<true> as a CH32V303 is: the
 * same first controller, its address counters wrapping at 64 KB, a second of
 * eleven channels, the last four at a place of their own
 * (wch/regs/bdma_v1_extend.hpp), and a table that is told which channels run.
 * The CH32V203 and the CH32X035, one controller of eight channels each, are
 * between the two.
 *
 *     using Chip = brio::SimWchDmaChip<true>;
 *     Chip::reset({.access = 2}, {.beat = 6});
 *     Chip::wire(3, level, &peripheral);            // what reaches DMA1's channel 3
 *
 * WHAT IT REPORTS as a breach beside the model's own: a channel enabled whose
 * running the table was not told of first, and one told as put down while its
 * EN still stands (BdmaV1Book's dma_tells_running).
 *
 * dma_told<n, ch>() is what the driver last told.
 */

#pragma once

#include <stddef.h>
#include <stdint.h>

#include <array>
#include <string>

#include "host/sim_bdma_v1.hpp"
#include "host/sim_chip.hpp"
#include "st/bdma_v1.hpp"
#include "wch/dma_engines.hpp"
#include "wch/regs/bdma_v1_extend.hpp"

namespace brio {

/// The second place of a controller's last channels, as a device of the bus.
class SimBdmaV1Extend {
    using R = BdmaV1ExtendRegs;

public:
    explicit SimBdmaV1Extend(SimBdmaV1& dma) : dma_(&dma) {}

    R::Block<SimWord> block;

    uint32_t read(uint32_t offset, uint8_t bytes) {
        if (offset == R::Isr::reg.offset) {
            return dma_->flags_beyond(bytes);
        }
        return offset < R::Isr::reg.offset ? dma_->read_beyond(channel(offset), which(offset), bytes) : 0u;
    }
    void write(uint32_t offset, uint32_t value, uint8_t bytes) {
        if (offset == R::Ifcr::reg.offset) {
            dma_->clear_beyond(value, bytes);
        } else if (offset < R::Isr::reg.offset) {
            dma_->write_beyond(channel(offset), which(offset), value, bytes);
        }
    }
    uint64_t next() const { return SimBus::never; }
    void run() {}

private:
    static uint8_t channel(uint32_t offset) { return static_cast<uint8_t>(offset / R::per_channel.stride); }
    static uint8_t which(uint32_t offset) { return static_cast<uint8_t>(offset % R::per_channel.stride / 4u); }

    SimBdmaV1* dma_;
};

template <bool large>
struct SimWchDmaChip : SimChip, BdmaV1Book {
    static constexpr uint8_t dma1_channels = 7;
    static constexpr uint8_t dma2_channels = large ? 11 : 0;
    static constexpr uint8_t first_line = 32;
    static constexpr uint32_t page = 0x1'0000;

    template <uint8_t n>
    static SimBdmaV1& model() {
        static_assert(n == 1u || (n == 2u && large));
        if constexpr (n == 1u) {
            return dma1_;
        } else {
            return dma2_;
        }
    }

    // ---- BdmaV1Chip ---------------------------------------------------------------

    template <uint8_t n>
    static constexpr uint8_t dma_channels() {
        return n == 1u ? dma1_channels : n == 2u ? dma2_channels : uint8_t{0};
    }
    template <uint8_t n>
    static BdmaV1Regs::Block<SimWord>& dma_regs() {
        return model<n>().block;
    }
    template <uint8_t n>
    static void dma_clock(bool on) {
        SimBus::idle();
        model<n>().bus_clock(on);
    }
    template <uint8_t n>
    static bool dma_clock() {
        SimBus::idle();
        return model<n>().bus_clock();
    }
    template <uint8_t n>
    static void dma_reset() {
        constexpr uint8_t beyond = n == 2u ? BdmaV1ExtendRegs::channels : uint8_t{0};
        dma_block_reset(dma_regs<n>(), static_cast<uint8_t>(dma_channels<n>() - beyond));
        if constexpr (beyond != 0u) {
            dma_block_reset(extend_.block, beyond);
        }
        for (uint8_t ch = 1; ch <= dma_channels<n>(); ++ch) {
            told_[at(n, ch)] = false;
        }
    }
    template <uint8_t n>
    static constexpr uint8_t dma_irq(uint8_t ch) {
        return static_cast<uint8_t>(first_line + at(n, ch));
    }
    template <uint8_t n, uint8_t ch>
    static void dma_route(uint8_t) {}
    static uint32_t dma_address(const volatile void* p) { return SimAddresses::give(p); }

    // ---- BdmaV1Book's, answered otherwise -------------------------------------------

    static constexpr bool dma_copies_give_way = false;
    static constexpr bool dma_error_holds = false;
    static constexpr uint32_t dma_held_fields =
        BdmaV1Regs::Ccr::dir | BdmaV1Regs::Ccr::circ | BdmaV1Regs::Ccr::pinc | BdmaV1Regs::Ccr::minc;
    static constexpr bool dma_holds_addresses = true;
    template <uint8_t n, uint8_t ch>
    static constexpr bool dma_apart() {
        return n == 2u && ch >= BdmaV1ExtendRegs::first;
    }
    template <uint8_t n, uint8_t ch>
    struct DmaApart {
        static BdmaV1ExtendRegs::Channel<SimWord>& regs() { return extend_.block.channel[ch - BdmaV1ExtendRegs::first]; }
        static uint32_t status() { return extend_.block.ISR; }
        static void clear(uint32_t word) { extend_.block.IFCR = word; }
        static constexpr uint32_t shift = BdmaV1Regs::flags_each * (ch - BdmaV1ExtendRegs::first);
    };
    template <uint8_t n>
    static constexpr uint32_t dma_page_bytes() {
        return large && n == 1u ? page : 0u;
    }
    static constexpr bool dma_tells_running = large;
    template <uint8_t n, uint8_t ch>
    static void dma_running(bool on) {
        if (!on && model<n>().running(ch)) {
            SimBus::breach("channel " + std::to_string(ch) + " told as put down with EN still set");
        }
        told_[at(n, ch)] = on;
    }
    template <uint8_t n, uint8_t ch>
    static bool dma_told() {
        return told_[at(n, ch)];
    }

    /// The wait of the circular source, which the larger parts alone have.
    static void dma_pause()
        requires large
    {
        SimBus::idle();
    }

    // ---- the machine ------------------------------------------------------------------

    /// The machine at time zero, the blocks on its bus and its lines.
    static void reset(const SimPace& pace = {}, const SimDmaPace& dma = {}) {
        SimChip::reset(pace);
        SimAddresses::reset();
        told_.fill(false);
        join<1>(dma);
        if constexpr (large) {
            join<2>(dma);
            SimBus::attach(extend_, &extend_.block, sizeof extend_.block);
        }
    }
    /// What asks on channel `ch` of the first controller, and what is told that
    /// one of its transfers was served.
    static void wire(uint8_t ch, SimBdmaV1::Level level, void* self, SimBdmaV1::Served served = nullptr) {
        Wire& w = wires_[at(1, ch)];
        w.level = level;
        w.served = served;
        w.self = self;
    }

private:
    static constexpr uint8_t at(uint8_t n, uint8_t ch) {
        return static_cast<uint8_t>((n == 2u ? dma1_channels : 0u) + ch - 1u);
    }
    /// One channel seen from outside the controller: its request, its line, and
    /// whether the table knew of its start.
    struct Wire {
        SimBdmaV1::Level level = nullptr;
        void* self = nullptr;
        const SimBdmaV1* dma = nullptr;
        uint8_t channel = 0;
        SimBdmaV1::Served served = nullptr;

        static bool asks(const void* p) {
            const Wire& w = *static_cast<const Wire*>(p);
            return w.level != nullptr && w.level(w.self);
        }
        static void taken(void* p) {
            const Wire& w = *static_cast<const Wire*>(p);
            if (w.served != nullptr) {
                w.served(w.self);
            }
        }
        static bool raised(const void* p) {
            const Wire& w = *static_cast<const Wire*>(p);
            return w.dma->raised(w.channel);
        }
        static void active(void* p, bool on) {
            const Wire& w = *static_cast<const Wire*>(p);
            if (dma_tells_running && on && !told_[static_cast<size_t>(&w - wires_.data())]) {
                SimBus::breach("channel " + std::to_string(w.channel) + " enabled and the table not told");
            }
        }
    };
    template <uint8_t n>
    static void join(const SimDmaPace& pace) {
        SimBdmaV1& m = model<n>();
        m.power_on(pace);
        SimBus::attach(m, &m.block, sizeof m.block);
        for (uint8_t ch = 1; ch <= m.channels(); ++ch) {
            Wire& w = wires_[at(n, ch)];
            w = {nullptr, nullptr, &m, ch};
            m.request(ch, &Wire::asks, &Wire::taken, &w, &Wire::active);
            SimBus::wire(dma_irq<n>(ch), &Wire::raised, &w);
        }
    }

    static inline SimBdmaV1 dma1_{"DMA1", dma1_channels,
                                  {.copies_give_way = false, .error_holds = false, .held = dma_held_fields,
                                   .holds_addresses = true, .page = large ? page : 0u}};
    static inline SimBdmaV1 dma2_{"DMA2", 11,
                                  {.copies_give_way = false, .error_holds = false, .held = dma_held_fields,
                                   .holds_addresses = true, .apart = BdmaV1ExtendRegs::channels}};
    static inline SimBdmaV1Extend extend_{dma2_};
    static inline std::array<bool, dma1_channels + 11> told_{};
    static inline std::array<Wire, dma1_channels + 11> wires_{};
};

static_assert(BdmaV1Chip<SimWchDmaChip<false>> && BdmaV1Chip<SimWchDmaChip<true>>);

} // namespace brio
