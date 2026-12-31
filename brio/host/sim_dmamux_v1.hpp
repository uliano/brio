/*
 * sim_dmamux_v1.hpp
 *
 * A model of ST's DMA request multiplexer, version 1, written from the
 * manual (RM0444 chapter 11, whose section numbers are used here; RM0440
 * chapter 13 is the same text): what the driver of brio/st/dmamux_v1.hpp
 * runs against on a PC. And, at the end, SimDmaChip: the table of a chip
 * that has the multiplexer in front of two controllers of the model beside
 * this one (sim_bdma_v1.hpp).
 *
 *     using Chip = brio::SimDmaChip;
 *     Chip::reset({.access = 2, .jitter = 3}, {.beat = 4});
 *     Chip::mux().source(17, level, nullptr, &peripheral);     // a peripheral's request 17
 *     Chip::mux().input(5, true);                              // a level on trigger input 5
 *
 * WHAT IT KEEPS. A channel's output is the request DMAREQ_ID selects
 * (11.4.4). Under SE it is connected at the selected edge of the selected
 * input, if the request is pending then, and disconnected when NBREQ + 1
 * of them have been served; an edge that finds none pending is discarded,
 * and one that comes before the count has run out raises SOFx. Under EGE the
 * counter's reload sends an event, and the events of channels 0 to 3 are
 * inputs 16 to 19. A generator's edge raises GNBREQ + 1 requests, one after
 * the other as each is served, and an edge before the last is served raises
 * OFx (11.4.5). An edge is not seen in the three cycles after a write to the
 * channel's or the generator's register, nor when the level it leads to lasts
 * two cycles or less: one that lasts is acted on at its third.
 *
 * WHAT IT REPORTS as a breach (sim_bus.hpp), beyond the description's own
 * locks: a request no source is known for, or an input past the last one;
 * one request on two channels whose DMA channels are enabled together
 * (11.4.4's caution); a channel's request changed while its DMA channel is
 * enabled (11.4.3's order); SPOL without SE, the state the errata's
 * workaround forbids (ES0548 2.5.4); a register touched with the clock gate
 * closed.
 *
 * WHERE THE MANUAL IS SILENT: a generator disabled in the middle of a batch
 * drops the rest of it.
 *
 * WHERE IT CONTRADICTS ITSELF: an event is a pulse of one cycle, and an edge
 * is said to be seen only when the level after it lasts more than two (11.4.4,
 * 11.4.5); yet the events are wired as inputs 16 to 19, for this use. A
 * generator does take an event's rising edge: measured on an STM32G0B1
 * (docs/st/dmamux_v1.md). So the events are let through, both edges.
 * Whether a SYNCHRONIZED CHANNEL takes one was never measured:
 * events_synchronize(false) is the block in which it does not.
 */

#pragma once

#include <stdint.h>

#include <algorithm>
#include <array>
#include <map>
#include <string>
#include <utility>

#include "host/sim_bdma_v1.hpp"
#include "host/sim_bus.hpp"
#include "host/sim_chip.hpp"
#include "host/sim_registers.hpp"
#include "st/bdma_v1.hpp"
#include "st/dmamux_v1.hpp"
#include "st/regs/dmamux_v1.hpp"

namespace brio {

class SimDmamuxV1 {
    using R = DmamuxV1Regs;
    using Ccr = R::Ccr;
    using Rgcr = R::Rgcr;

public:
    using Level = bool (*)(const void*);
    using Served = void (*)(void*);

    /// `present` has a bit for each register x of CxCR the part has, `inputs`
    /// how many trigger and synchronization inputs it wires.
    SimDmamuxV1(std::string name, uint32_t present, uint8_t inputs)
        : present_(present), wired_(inputs), inputs_(inputs), regs_(R::block, std::move(name)) {}

    R::Block<SimWord> block;

    void power_on() {
        gate_ = false;
        sources_.clear();
        level_ = 0;
        channel_ = {};
        inputs_ = wired_;
        events_synchronize_ = true;
        reset();
    }
    void reset() {
        regs_.reset();
        for (Channel& c : channel_) {
            const bool enabled = c.enabled;
            c = Channel{};
            c.enabled = enabled;
        }
        generator_ = {};
        change_ = {};
        overrun_ = 0;
        trigger_overrun_ = 0;
    }
    /// Another part's: fewer inputs wired, until the next power_on().
    void inputs(uint8_t count) { inputs_ = count; }
    /// Whether a channel's event reaches a synchronized channel (above),
    /// until the next power_on().
    void events_synchronize(bool on) { events_synchronize_ = on; }
    void bus_clock(bool on) { gate_ = on; }
    bool bus_clock() const { return gate_; }

    /// The peripheral behind a request number: its level and, for one whose
    /// request falls at the acknowledge and not at an access, that.
    void source(uint8_t id, Level level, Served served, void* self) { sources_[id] = {level, served, self}; }

    /// A level on a trigger and synchronization input.
    void input(uint8_t i, bool up) {
        const uint32_t bit = 1u << i;
        const bool was = (level_ & bit) != 0u;
        level_ = up ? level_ | bit : level_ & ~bit;
        if (was != up) {
            // The edge before, had it not lasted, goes with this one.
            change_[i] = {gate_, SimBus::now()};
        }
    }

    bool raised() const {
        for (uint8_t x = 0; x < R::channels_most; ++x) {
            if ((overrun_ & (1u << x)) != 0u && regs_.has(Ccr::reg, Ccr::soie, x)) {
                return true;
            }
        }
        for (uint8_t g = 0; g < R::generators; ++g) {
            if ((trigger_overrun_ & (1u << g)) != 0u && regs_.has(Rgcr::reg, Rgcr::oie, g)) {
                return true;
            }
        }
        return false;
    }

    // ---- the DMA channels' side ------------------------------------------------

    /// The wire between channel register `x` and its DMA channel.
    struct Port {
        SimDmamuxV1* mux = nullptr;
        uint8_t x = 0;

        static bool level(const void* p) {
            const Port& port = *static_cast<const Port*>(p);
            return port.mux->output(port.x);
        }
        static void served(void* p) {
            Port& port = *static_cast<Port*>(p);
            port.mux->serve(port.x);
        }
        static void active(void* p, bool on) {
            Port& port = *static_cast<Port*>(p);
            port.mux->channel_[port.x].enabled = on;
            if (on) {
                port.mux->alone(port.x);
            }
        }
    };

    // ---- the bus's side ----------------------------------------------------------

    uint32_t read(uint32_t offset, uint8_t bytes) {
        (void)bytes;   // "may be accessed per byte, half-word, or word" (11.6)
        if (!touched("read", offset)) {
            return 0;
        }
        if (offset == R::Csr::reg.offset) {
            return overrun_;
        }
        if (offset == R::Rgsr::reg.offset) {
            return trigger_overrun_;
        }
        return regs_.software_read(offset);
    }
    void write(uint32_t offset, uint32_t value, uint8_t bytes) {
        if (!touched("written", offset)) {
            return;
        }
        if (offset == R::Cfr::reg.offset) {
            if ((value & ~present_) != 0u) {
                regs_.breach("CFR written for a channel the part has not");
            }
            overrun_ &= ~value;
            return;
        }
        if (offset == R::Rgcfr::reg.offset) {
            regs_.software_write(offset, value, bytes);
            trigger_overrun_ &= ~value;
            return;
        }
        if (offset < R::Csr::reg.offset) {
            configure(static_cast<uint8_t>(offset / R::per_channel.stride), offset, value, bytes);
        } else {
            configure_generator(static_cast<uint8_t>((offset - Rgcr::reg.offset) / R::per_generator.stride), offset,
                                value, bytes);
        }
    }
    uint64_t next() const {
        uint64_t first = SimBus::never;
        for (const Change& c : change_) {
            if (c.waiting) {
                first = std::min(first, c.at + held_cycles);
            }
        }
        return first;
    }
    void run() {
        for (uint8_t i = 0; i < change_.size(); ++i) {
            if (change_[i].waiting && change_[i].at + held_cycles <= SimBus::now()) {
                change_[i].waiting = false;
                edge(i, (level_ & (1u << i)) != 0u, change_[i].at, false);
            }
        }
    }

private:
    /// "The synchronization events are masked during three AHB clock cycles"
    /// after a write (11.4.4), and the trigger events the same (11.4.5).
    static constexpr uint64_t masked_cycles = 3;
    /// "Stable for more than two AHB clock cycles" (11.4.4, 11.4.5).
    static constexpr uint64_t held_cycles = 3;
    static constexpr uint8_t first_event = 16;

    struct Source {
        Level level = nullptr;
        Served served = nullptr;
        void* self = nullptr;
    };
    struct Channel {
        bool enabled = false;      ///< its DMA channel
        bool connected = false;    ///< under SE: between the edge and the count's end
        uint8_t left = 0;          ///< the request counter
        uint64_t from = 0;         ///< events seen from here on
    };
    /// The last change of an input's level, until it has lasted.
    struct Change {
        bool waiting = false;
        uint64_t at = 0;
    };
    struct Generator {
        bool active = false;
        uint8_t left = 0;
        uint64_t from = 0;
    };

    bool touched(const char* how, uint32_t offset) const {
        if (!gate_) {
            regs_.breach(std::string(how) + " with its clock gate closed");
            return false;
        }
        if (offset < R::Csr::reg.offset && (present_ & (1u << (offset / 4u))) == 0u) {
            regs_.breach(std::string(how) + " at a channel the part has not");
            return false;
        }
        return true;
    }

    // ---- the requests ----------------------------------------------------------------

    uint8_t selected(uint8_t x) const { return static_cast<uint8_t>(regs_.get(Ccr::reg, Ccr::dmareq_id, x)); }
    bool pending(uint8_t id) const {
        if (id >= 1u && id <= R::generators) {
            return generator_[id - 1u].active;
        }
        const auto s = sources_.find(id);
        return s != sources_.end() && s->second.level(s->second.self);
    }
    bool output(uint8_t x) const {
        return (!regs_.has(Ccr::reg, Ccr::se, x) || channel_[x].connected) && pending(selected(x));
    }

    /// A request of channel x's was served: the source is told, then the
    /// channel's counter.
    void serve(uint8_t x) {
        const uint8_t id = selected(x);
        if (id >= 1u && id <= R::generators) {
            Generator& g = generator_[id - 1u];
            if (g.left == 0u) {
                g.active = false;
            } else {
                --g.left;
            }
        } else if (const auto s = sources_.find(id); s != sources_.end() && s->second.served != nullptr) {
            s->second.served(s->second.self);
        }
        const uint32_t ccr = regs_.get(Ccr::reg, x);
        if ((ccr & (Ccr::se | Ccr::ege)) == 0u) {
            return;
        }
        Channel& c = channel_[x];
        if (c.left != 0u) {
            --c.left;
            return;
        }
        c.left = static_cast<uint8_t>(Ccr::nbreq.in(ccr));
        c.connected = false;
        if ((ccr & Ccr::ege) != 0u && x < R::generators) {
            edge(static_cast<uint8_t>(first_event + x), true, SimBus::now(), true);   // a pulse: up, and down again
            edge(static_cast<uint8_t>(first_event + x), false, SimBus::now(), true);
        }
    }

    // ---- the edges ----------------------------------------------------------------------

    static bool wants(uint32_t polarity, bool up) { return (polarity & (up ? 1u : 2u)) != 0u; }

    /// Input `i` moved at the time `at`; `event`, by a channel's event.
    void edge(uint8_t i, bool up, uint64_t at, bool event) {
        for (uint8_t x = 0; x < R::channels_most && (!event || events_synchronize_); ++x) {
            const uint32_t ccr = regs_.get(Ccr::reg, x);
            Channel& c = channel_[x];
            if ((ccr & Ccr::se) == 0u || Ccr::sync_id.in(ccr) != i || !wants(Ccr::spol.in(ccr), up) ||
                at < c.from) {
                continue;
            }
            if (c.connected) {
                overrun_ |= 1u << x;
            } else {
                c.connected = pending(selected(x));   // discarded when none is
            }
        }
        for (uint8_t n = 0; n < R::generators; ++n) {
            const uint32_t rgcr = regs_.get(Rgcr::reg, n);
            Generator& g = generator_[n];
            if ((rgcr & Rgcr::ge) == 0u || Rgcr::sig_id.in(rgcr) != i || !wants(Rgcr::gpol.in(rgcr), up) ||
                at < g.from) {
                continue;
            }
            if (g.active) {
                trigger_overrun_ |= 1u << n;
            } else {
                g.active = true;
                g.left = static_cast<uint8_t>(Rgcr::gnbreq.in(rgcr));
            }
        }
    }

    // ---- the registers' writes --------------------------------------------------------------

    void configure(uint8_t x, uint32_t offset, uint32_t value, uint8_t bytes) {
        const uint32_t held = regs_.get(Ccr::reg, x);
        regs_.software_write(offset, value, bytes);
        const uint32_t ccr = regs_.get(Ccr::reg, x);
        Channel& c = channel_[x];
        c.from = SimBus::now() + masked_cycles;
        if ((held & (Ccr::se | Ccr::ege)) == 0u) {
            c.left = static_cast<uint8_t>(Ccr::nbreq.in(ccr));
        }
        if ((ccr & Ccr::se) == 0u) {
            c.connected = false;
            if (Ccr::spol.in(ccr) != 0u) {
                say(x, "left with SPOL set and SE clear (ES0548 2.5.4)");
            }
        } else if (Ccr::sync_id.in(ccr) >= inputs_) {
            say(x, "synchronized on an input the part does not wire");
        }
        const uint8_t id = selected(x);
        if (id > R::generators && sources_.find(id) == sources_.end()) {
            say(x, "routes a request nothing makes");
        }
        if (id != Ccr::dmareq_id.in(held) && c.enabled) {
            say(x, "given another request with its DMA channel enabled");
        }
    }
    void configure_generator(uint8_t n, uint32_t offset, uint32_t value, uint8_t bytes) {
        regs_.software_write(offset, value, bytes);
        const uint32_t rgcr = regs_.get(Rgcr::reg, n);
        Generator& g = generator_[n];
        g.from = SimBus::now() + masked_cycles;
        if ((rgcr & Rgcr::ge) == 0u) {
            g.active = false;
        } else if (Rgcr::sig_id.in(rgcr) >= inputs_) {
            regs_.breach("generator " + std::to_string(n) + " triggered by an input the part does not wire");
        }
    }
    void alone(uint8_t x) const {
        const uint8_t id = selected(x);
        for (uint8_t y = 0; y < R::channels_most; ++y) {
            if (id != 0u && y != x && channel_[y].enabled && selected(y) == id) {
                say(x, "enabled with its request on another enabled channel");
            }
        }
    }
    void say(uint8_t x, const char* what) const { regs_.breach("channel " + std::to_string(x) + " " + what); }

    uint32_t present_;
    uint8_t wired_;
    uint8_t inputs_;
    bool events_synchronize_ = true;
    SimRegisters regs_;
    std::map<uint8_t, Source> sources_{};
    std::array<Channel, R::channels_most> channel_{};
    std::array<Generator, R::generators> generator_{};
    std::array<Change, 32> change_{};
    uint32_t overrun_ = 0;
    uint32_t trigger_overrun_ = 0;
    uint32_t level_ = 0;
    bool gate_ = false;
};

namespace sim_detail {

/// One DMA channel's interrupt output, as a source of a line.
struct DmaLine {
    const SimBdmaV1* dma = nullptr;
    uint8_t channel = 0;
    static bool raised(const void* l) {
        const DmaLine& line = *static_cast<const DmaLine*>(l);
        return line.dma->raised(line.channel);
    }
};

} // namespace sim_detail

/**
 * A chip with the two blocks: DMA1 of eight channels and DMA2 of four, one
 * multiplexer whose channels 0 to 7 are DMA1's and 8 to 11 DMA2's, these last
 * at registers 10 to 13, a hole of two before them (as RM0440 13.6.1 has one
 * on some parts). Three interrupt lines, as on the STM32G0: DMA1's channel 1
 * alone, its 2 and 3, and one for the rest, DMA2 and the overruns. The
 * multiplexer has a clock gate of its own, opened with either controller's.
 *
 * Request numbers 1 to 4 are the generators'; a test gives the others their
 * sources.
 */
struct SimDmaChip : SimChip, BdmaV1Book {
    static constexpr uint8_t dma1_channels = 8;
    static constexpr uint8_t dma2_channels = 4;
    static constexpr uint8_t line_first = 9;
    static constexpr uint8_t line_pair = 10;
    static constexpr uint8_t line_rest = 11;

    static SimDmamuxV1& mux() { return mux_; }
    template <uint8_t n>
    static SimBdmaV1& model() {
        static_assert(n == 1u || n == 2u);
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
        mux_.bus_clock(dma1_.bus_clock() || dma2_.bus_clock());
    }
    template <uint8_t n>
    static bool dma_clock() {
        SimBus::idle();
        return model<n>().bus_clock();
    }
    template <uint8_t n>
    static void dma_reset() {
        SimBus::idle();
        model<n>().reset();
    }
    template <uint8_t n>
    static constexpr uint8_t dma_irq(uint8_t ch) {
        return n == 1u && ch == 1u ? line_first : n == 1u && ch <= 3u ? line_pair : line_rest;
    }
    template <uint8_t n, uint8_t ch>
    static void dma_route(uint8_t request) {
        (void)DmamuxV1<SimDmaChip>::request(mux_channel<n, ch>(), request);
    }
    static uint32_t dma_address(const volatile void* at) { return SimAddresses::give(at); }

    // ---- DmamuxV1Chip -------------------------------------------------------------

    template <uint8_t n, uint8_t ch>
    static constexpr uint8_t mux_channel() {
        return static_cast<uint8_t>(n == 1u ? ch - 1u : dma1_channels + ch - 1u);
    }
    static DmamuxV1Regs::Block<SimWord>& dmamux_regs() { return mux_.block; }
    static constexpr uint8_t dmamux_channel_count = dma1_channels + dma2_channels;
    static constexpr uint8_t dmamux_input_count = 23;
    static constexpr uint8_t dmamux_register(uint8_t channel) {
        return channel < dma1_channels ? channel : static_cast<uint8_t>(channel + 2u);
    }

    /// The machine at time zero, the blocks on its bus and its lines.
    static void reset(const SimPace& pace = {}, const SimDmaPace& dma = {}) {
        SimChip::reset(pace);
        SimAddresses::reset();
        mux_.power_on();
        SimBus::attach(mux_, &mux_.block, sizeof mux_.block);
        join<1>(dma);
        join<2>(dma);
        SimBus::wire(line_rest, [](const void* self) { return static_cast<const SimDmamuxV1*>(self)->raised(); }, &mux_);
    }
    /// Another pace of the two controllers from here on.
    static void dma_pace(const SimDmaPace& pace) {
        dma1_.pace(pace);
        dma2_.pace(pace);
    }

private:
    template <uint8_t n>
    static void join(const SimDmaPace& pace) {
        SimBdmaV1& m = model<n>();
        m.power_on(pace);
        SimBus::attach(m, &m.block, sizeof m.block);
        for (uint8_t ch = 1; ch <= m.channels(); ++ch) {
            const size_t at = (n - 1u) * dma1_channels + ch - 1u;
            ports_[at] = {&mux_, dmamux_register(static_cast<uint8_t>(at))};
            using Port = SimDmamuxV1::Port;
            m.request(ch, &Port::level, &Port::served, &ports_[at], &Port::active);
            lines_[at] = {&m, ch};
            SimBus::wire(dma_irq<n>(ch), &sim_detail::DmaLine::raised, &lines_[at]);
        }
    }

    static inline SimBdmaV1 dma1_{"DMA1", dma1_channels};
    static inline SimBdmaV1 dma2_{"DMA2", dma2_channels};
    static inline SimDmamuxV1 mux_{"DMAMUX", 0x3CFFu, dmamux_input_count};
    static inline std::array<SimDmamuxV1::Port, dma1_channels + dma2_channels> ports_{};
    static inline std::array<sim_detail::DmaLine, dma1_channels + dma2_channels> lines_{};
};

static_assert(BdmaV1Chip<SimDmaChip> && DmamuxV1Chip<SimDmaChip>);

} // namespace brio
