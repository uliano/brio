/*
 * sim_gpdma_v1.hpp
 *
 * ST's GPDMA, version 1, made of RAM: the block brio/st/gpdma_v1.hpp drives,
 * written from the same manual (RM0481 ch. 16, whose section numbers these
 * are) and from the same description of its registers
 * (brio/st/regs/gpdma_v1.hpp). The real driver runs on it unchanged, and
 * the PC's own memory is the memory its channels read and write.
 *
 *     using Copier = brio::GpdmaV1CopyEngine<brio::SimGpdma, 1, 4>;
 *     brio::SimGpdma::reset({.access = 8, .jitter = 3});      // time zero: bus, both controllers
 *     Copier::arm();
 *     (void)Copier::copy(to, from, 256u);                     // two arrays of the test's
 *     while (Copier::busy()) { }                              // each look lets time pass
 *     CHECK(brio::SimBus::breaches().empty());
 *
 * WHAT IS MODELLED. Eight channels a controller, each with its register file,
 * its FIFO, its flags and its interrupt line. A block as the two pipelined
 * halves of 16.4.10: source bursts into the FIFO over one port and
 * destination bursts out of it over the other or the same, each cut at half
 * the FIFO, at sixteen beats, at a 1-Kbyte boundary and at the block's end;
 * the data handling of table 148 (reordering, padding, truncation, packing).
 * What paces it: the software request, a peripheral's request by number, a
 * request a burst or a block, at the source or at the destination, the
 * first memory read of a block held until the destination asks (16.4.11).
 * The arbiter of figure 92 at each port, which decides again after every
 * single or burst. The linked list (16.4.5 to 16.4.9): the reload of each
 * register from memory, the size restored, the endless last item, one item
 * an enable. The events at the four levels of TCEM, the half block. The
 * suspension, the reset, and the three errors with their conditions
 * (16.4.17).
 *
 * WHAT IS NOT, and is reported as a breach when a driver asks for it: the
 * triggers, the second dimension of channels 6 and 7, the peripheral's early
 * termination. The security attributes are registers and no more.
 *
 * TIME is the block's clock, which is the core's (sim_bus.hpp): a burst
 * takes SimGpdmaPace::grant cycles from its grant to its first beat and
 * `beat` more for each, and up to `jitter` more drawn. The accesses happen at
 * its end. These are not a chip's figures; a verdict may not rest on them.
 *
 * ADDRESSES. The registers hold 32 bits and a PC's pointer has more.
 * SimGpdmaMap gives every part of the PC's memory a program hands to the
 * driver a place in a 32-bit map, its low sixteen bits unchanged, and finds
 * the memory again when a channel puts the address on the bus. It also knows
 * which addresses are a peripheral's registers, and which are answered by
 * nothing.
 *
 * What is a breach, beyond the description's own rules
 * (sim_registers.hpp): an access with the clock gate closed; a reset of a
 * channel neither suspended nor idle, which the hardware ignores (16.8.9);
 * a channel enabled after a data transfer error with no reset between, or
 * after a reset or a link error with a register not written again that the
 * manual wants written (16.4.4, 16.4.17); a suspension taken back before
 * SUSPF said it had come (16.4.3); one request selected by two enabled
 * channels, which the hardware does not report (16.8.11); a list that
 * leaves its 64 Kbytes (16.4.5).
 */

#pragma once

#include <stddef.h>
#include <stdint.h>

#include <algorithm>
#include <array>
#include <cstring>
#include <deque>
#include <map>
#include <string>
#include <vector>

#include "host/sim_bus.hpp"
#include "host/sim_chip.hpp"
#include "host/sim_registers.hpp"
#include "st/gpdma_v1.hpp"
#include "st/regs/gpdma_v1.hpp"

namespace brio {

/// The words an engine is armed with, spelled as an STM32H5 spells them
/// (stm32h5/dma_engine.hpp): CxCR.PRIO's codes, and which events interrupt.
enum class SimGpdmaPriority : uint8_t { low_weight_low, low_weight_mid, low_weight_high, high };
enum class SimGpdmaIrq : uint8_t { complete_and_error, error_only, none };

struct SimGpdmaPace {
    uint32_t grant = 2;    ///< cycles from a burst's grant to its first beat
    uint32_t beat = 1;     ///< cycles a beat
    uint32_t jitter = 0;   ///< up to this many more, drawn at each burst
    uint32_t settle = 3;   ///< cycles from a channel's ports at rest to SUSPF
    /// How full a source burst may find the FIFO. 16.4.10 prints the condition
    /// with half the FIFO's size, which leaves the two halves of a transfer
    /// little overlap, and calls them "pipelined" in the same section: false
    /// is the printed condition, true lets a burst in wherever it fits. Under
    /// the printed one a source burst is cut to the room it finds, or a burst
    /// of three bytes would leave a destination burst of sixteen waiting for
    /// ever, against the section's "without any user constraint". A driver has
    /// to stand on both.
    bool deep = true;
};

// ---- addresses ----------------------------------------------------------------------

struct SimGpdmaMap {
    SimGpdmaMap() = delete;

    enum class Kind : uint8_t { memory, peripheral, nothing };
    struct Place {
        uint8_t* at = nullptr;
        Kind kind = Kind::nothing;
    };

    /// The windows forgotten; an address once given stays the same.
    static void reset() { windows_.clear(); }

    /// `bytes` from `at` are a peripheral's registers, reached through SimBus.
    static void peripheral(const volatile void* at, size_t bytes) { windows_.push_back({raw(at), bytes, Kind::peripheral, false}); }
    /// Nothing answers there.
    static void nothing(const volatile void* at, size_t bytes) { windows_.push_back({raw(at), bytes, Kind::nothing, false}); }
    /// They are on another slave of the bus matrix than the rest.
    static void far(const volatile void* at, size_t bytes) { windows_.push_back({raw(at), bytes, Kind::memory, true}); }

    /// The address a master puts on the bus for a place in the PC's memory.
    static uint32_t address(const volatile void* at) {
        const uintptr_t p = raw(at);
        for (const Region& r : regions_) {
            if (p - r.host < region_bytes) {
                return r.bus + static_cast<uint32_t>(p - r.host);
            }
        }
        const Region fresh{(p & ~uintptr_t{0xFFFF}) - region_bytes / 2u,
                           0x2000'0000u + static_cast<uint32_t>(regions_.size()) * region_bytes};
        regions_.push_back(fresh);
        return fresh.bus + static_cast<uint32_t>(p - fresh.host);
    }
    /// What answers at an address of the bus.
    static Place place(uint32_t bus) {
        for (const Region& r : regions_) {
            if (bus - r.bus < region_bytes) {
                const uintptr_t p = r.host + (bus - r.bus);
                const Window* w = window(p);
                return {reinterpret_cast<uint8_t*>(p), w == nullptr ? Kind::memory : w->kind};
            }
        }
        return {};
    }
    static bool one_slave(uint32_t a, uint32_t b) { return is_far(a) == is_far(b); }

private:
    static constexpr uint32_t region_bytes = 0x0400'0000;
    struct Region {
        uintptr_t host;
        uint32_t bus;
    };
    struct Window {
        uintptr_t at;
        size_t bytes;
        Kind kind;
        bool far;
    };
    static uintptr_t raw(const volatile void* at) { return reinterpret_cast<uintptr_t>(at); }
    static const Window* window(uintptr_t p) {
        for (const Window& w : windows_) {
            if (p - w.at < w.bytes) {
                return &w;
            }
        }
        return nullptr;
    }
    static bool is_far(uint32_t bus) {
        const Window* w = window(raw(place(bus).at));
        return w != nullptr && w->far;
    }

    static inline std::vector<Region> regions_{};
    static inline std::vector<Window> windows_{};
};

// ---- a controller -------------------------------------------------------------------

class SimGpdmaV1 {
public:
    using Regs = GpdmaV1Regs;
    static constexpr uint8_t channels = Regs::channels;

    /// One burst as it went over a port, for a test that judges the shape of
    /// what a driver asked for (log()).
    struct Burst {
        enum class Kind : uint8_t { read, write, link };
        uint8_t channel;
        Kind kind;
        uint8_t port;
        uint8_t width;
        uint8_t beats;
        uint32_t address;
    };

    explicit SimGpdmaV1(std::string instance) : regs_(Regs::block, std::move(instance)) {}

    Regs::Block<SimWord> block{};

    // ---- the chip's side -------------------------------------------------------

    void power_on(const SimGpdmaPace& pace) {
        pace_ = pace;
        gate_ = false;
        log_.clear();
        reset();
    }
    void bus_clock(bool on) { gate_ = on; }
    bool bus_clock() const { return gate_; }
    /// The RCC's pulse.
    void reset() {
        regs_.reset();
        channel_ = {};
        port_ = {};
    }

    /// A channel's interrupt output (16.7).
    bool raised(uint8_t x) const { return (flags(x) & regs_.get(Ccr::reg, x) & events) != 0u; }

    /// Whether channel x would take a request `id` now: enabled and paced by
    /// it.
    bool selects(uint8_t x, uint8_t id) const {
        const uint32_t tr2 = regs_.get(Ctr2::reg, x);
        return enabled(x) && (tr2 & Ctr2::swreq.mask) == 0u && Ctr2::reqsel.in(tr2) == id;
    }

    const std::vector<Burst>& log() const { return log_; }
    void clear_log() { log_.clear(); }
    const SimGpdmaPace& pace() const { return pace_; }

    // ---- SimBus's device ---------------------------------------------------------

    uint32_t read(uint32_t offset, uint8_t bytes);
    void write(uint32_t offset, uint32_t value, uint8_t bytes);
    uint64_t next() const;
    void run();

private:
    using Clbar = Regs::Clbar;
    using Cfcr = Regs::Cfcr;
    using Csr = Regs::Csr;
    using Ccr = Regs::Ccr;
    using Ctr1 = Regs::Ctr1;
    using Ctr2 = Regs::Ctr2;
    using Csar = Regs::Csar;
    using Cdar = Regs::Cdar;
    using Kind = Burst::Kind;

    static constexpr uint32_t events = Csr::tcf.mask | Csr::htf.mask | Csr::dtef.mask | Csr::ulef.mask |
                                       Csr::usef.mask | Csr::suspf.mask | Csr::tof.mask;

    /// The registers a channel's list may hold, in the order an item has
    /// them, a bit each in a mask of our own.
    enum Member : uint8_t { tr1, tr2, br1, sar, dar, tr3, br2, llr, members };
    static constexpr uint8_t bit(Member m) { return static_cast<uint8_t>(1u << m); }

    struct Channel {
        std::deque<uint8_t> fifo{};
        uint32_t size = 0;          ///< BNDT as programmed: what an item with no UB1 restores
        uint32_t to_write = 0;      ///< the block's destination beats still to write
        uint32_t landed = 0;        ///< the block's source bytes that reached the destination
        uint32_t read_left = 0;     ///< beats left of a programmed source burst that was cut
        uint32_t write_left = 0;    ///< and of a destination one
        uint8_t link = 0;           ///< the members of the next item still to read
        uint32_t link_at = 0;       ///< where the next of them is
        uint8_t in_flight = 0;      ///< its bursts on the two ports
        bool half = false;          ///< the half event of this block is past
        bool asked = false;         ///< the block's first request has come
        bool suspended = false;
        uint64_t settle_at = SimBus::never;
        uint8_t stale = 0;          ///< the members to write again before an enable
        bool unclean = false;       ///< a data error, and no reset since
        bool null_item = false;     ///< a list item has loaded a size of nothing (16.4.17)
    };

    struct Port {
        bool busy = false;
        uint64_t at = 0;
        Burst burst{};
        std::array<uint8_t, 4> last{{channels - 1u, channels - 1u, channels - 1u, channels - 1u}};
        uint8_t queue = 2;          ///< the low queue granted last
    };

    // ---- a channel's registers ---------------------------------------------------

    static const Register& reg(Member m, uint8_t x) {
        const bool two = x >= Regs::first_2d;
        switch (m) {
            case tr1: return Regs::Ctr1::reg;
            case tr2: return Regs::Ctr2::reg;
            case br1: return two ? Regs::Cbr1Two::reg : Regs::Cbr1::reg;
            case sar: return Regs::Csar::reg;
            case dar: return Regs::Cdar::reg;
            case tr3: return Regs::Ctr3::reg;
            case br2: return Regs::Cbr2::reg;
            default: return two ? Regs::CllrTwo::reg : Regs::Cllr::reg;
        }
    }
    /// Which copy of that register is channel x's.
    static uint8_t copy(Member m, uint8_t x) { return static_cast<uint8_t>(x - reg(m, x).repeat.first); }
    uint32_t get(Member m, uint8_t x) const { return regs_.get(reg(m, x), copy(m, x)); }
    void put(Member m, uint8_t x, uint32_t value) { regs_.put(reg(m, x), value, copy(m, x)); }

    uint32_t bndt(uint8_t x) const { return get(br1, x) & 0xFFFFu; }
    void bndt(uint8_t x, uint32_t bytes) { put(br1, x, (get(br1, x) & 0xFFFF'0000u) | bytes); }

    bool enabled(uint8_t x) const { return regs_.has(Ccr::reg, Ccr::en, x); }
    uint32_t flags(uint8_t x) const { return regs_.get(Csr::reg, x) & events; }
    void raise(uint8_t x, const Field& f) { regs_.set(Csr::reg, f, 1, x); }
    /// 16.8.8: idle in the disabled and in the suspended state.
    bool idle(uint8_t x) const { return !enabled(x) || channel_[x].suspended; }

    static uint32_t fifo_bytes(uint8_t x) { return x < 4u ? 8u : 32u; }   // table 140

    // ---- the shape of a block ------------------------------------------------------

    uint32_t source_width(uint8_t x) const { return 1u << Ctr1::sdw_log2.in(get(tr1, x)); }
    uint32_t destination_width(uint8_t x) const { return 1u << Ctr1::ddw_log2.in(get(tr1, x)); }
    bool packs(uint8_t x) const { return source_width(x) == destination_width(x) || (Ctr1::pam.in(get(tr1, x)) & 2u) != 0u; }
    /// The source bytes one destination beat is made of.
    uint32_t unit(uint8_t x) const { return packs(x) ? destination_width(x) : source_width(x); }

    bool setting_error(uint8_t x) const {
        const uint32_t sw = Ctr1::sdw_log2.in(get(tr1, x));
        const uint32_t dw = Ctr1::ddw_log2.in(get(tr1, x));
        const uint32_t size = bndt(x);
        const bool ub1 = Regs::Cllr::ub1.in(get(llr, x)) != 0u;
        return sw == 3u || dw == 3u || (size == 0u && (!ub1 || channel_[x].null_item)) || size % source_width(x) != 0u ||
               (packs(x) && size % destination_width(x) != 0u) || get(sar, x) % source_width(x) != 0u ||
               get(dar, x) % destination_width(x) != 0u;
    }

    static uint32_t to_boundary(uint32_t address, uint32_t width) { return (1024u - (address & 1023u)) / width; }

    /// The beats of the next source burst.
    uint32_t source_beats(uint8_t x) const {
        const uint32_t w = source_width(x);
        const uint32_t programmed = channel_[x].read_left != 0u ? channel_[x].read_left : Ctr1::sbl_1.in(get(tr1, x)) + 1u;
        uint32_t beats = std::min({programmed, bndt(x) / w, fifo_bytes(x) / 2u / w, uint32_t{16}});
        if (regs_.has(Ctr1::reg, Ctr1::sinc, x)) {
            beats = std::min(beats, to_boundary(get(sar, x), w));
        }
        if (!pace_.deep) {
            const uint32_t half = fifo_bytes(x) / 2u;
            const uint32_t level = static_cast<uint32_t>(channel_[x].fifo.size());
            beats = std::min(beats, level < half ? (half - level) / w : 0u);
        }
        return beats;
    }
    uint32_t destination_beats(uint8_t x) const {
        const uint32_t w = destination_width(x);
        const uint32_t programmed = channel_[x].write_left != 0u ? channel_[x].write_left : Ctr1::dbl_1.in(get(tr1, x)) + 1u;
        const uint32_t half = fifo_bytes(x) / 2u;
        uint32_t beats = std::min({programmed, channel_[x].to_write, half / std::max(w, unit(x)), uint32_t{16}});
        if (regs_.has(Ctr1::reg, Ctr1::dinc, x)) {
            beats = std::min(beats, to_boundary(get(dar, x), w));
        }
        return beats;
    }

    // ---- what a channel asks of a port ----------------------------------------------

    bool on_port(uint8_t x, Kind kind) const {
        for (const Port& p : port_) {
            if (p.busy && p.burst.channel == x && p.burst.kind == kind) {
                return true;
            }
        }
        return false;
    }
    bool moving(uint8_t x) const { return enabled(x) && !regs_.has(Ccr::reg, Ccr::susp, x) && !channel_[x].suspended; }
    bool asked(uint8_t x, bool last) const;

    bool wants_read(uint8_t x) const {
        const Channel& c = channel_[x];
        if (!moving(x) || c.link != 0u || bndt(x) == 0u || on_port(x, Kind::read)) {
            return false;
        }
        const uint32_t bytes = source_beats(x) * source_width(x);
        if (bytes == 0u || c.fifo.size() + bytes > fifo_bytes(x)) {
            return false;
        }
        const uint32_t t2 = get(tr2, x);
        if ((t2 & Ctr2::swreq.mask) != 0u) {
            return true;
        }
        const bool a_block = (t2 & Ctr2::breq.mask) != 0u;
        if ((t2 & Ctr2::dreq.mask) != 0u || a_block) {
            return c.asked || asked(x, false);   // the first read alone waits for the request
        }
        return c.read_left != 0u || asked(x, bndt(x) == bytes);
    }
    bool wants_write(uint8_t x) const {
        const Channel& c = channel_[x];
        if (!moving(x) || c.link != 0u || c.to_write == 0u || on_port(x, Kind::write)) {
            return false;
        }
        const uint32_t beats = destination_beats(x);
        if (c.fifo.size() < beats * unit(x)) {
            return false;
        }
        const uint32_t t2 = get(tr2, x);
        const bool by_burst = (t2 & (Ctr2::swreq.mask | Ctr2::breq.mask)) == 0u && (t2 & Ctr2::dreq.mask) != 0u;
        return !by_burst || c.write_left != 0u || asked(x, c.to_write == beats);
    }
    bool wants_link(uint8_t x) const { return moving(x) && channel_[x].link != 0u && !on_port(x, Kind::link); }

    /// What channel x asks of port p, in the order it would be served: the
    /// list first, then what empties the FIFO, then what fills it.
    bool wanted(uint8_t x, uint8_t p, Kind& kind) const {
        const uint32_t t1 = get(tr1, x);
        if (Ccr::lap.in(regs_.get(Ccr::reg, x)) == p && wants_link(x)) {
            kind = Kind::link;
            return true;
        }
        if (Ctr1::dap.in(t1) == p && wants_write(x)) {
            kind = Kind::write;
            return true;
        }
        if (Ctr1::sap.in(t1) == p && wants_read(x)) {
            kind = Kind::read;
            return true;
        }
        return false;
    }

    /// Figure 92: queue 3 ahead of all, by turns inside it; the three low
    /// queues by turns, a channel of level p in queues 0 to p, by turns
    /// inside each.
    bool arbitrate(uint8_t p, uint8_t& granted, Kind& kind, uint8_t& queue) const {
        std::array<bool, channels> asks{};
        std::array<Kind, channels> what{};
        bool any = false;
        for (uint8_t x = 0; x < channels; ++x) {
            asks[x] = wanted(x, p, what[x]);
            any = any || asks[x];
        }
        if (!any) {
            return false;
        }
        const Port& port = port_[p];
        const auto turn = [&](uint8_t q, auto&& in_queue) {
            for (uint8_t i = 1; i <= channels; ++i) {
                const uint8_t x = static_cast<uint8_t>((port.last[q] + i) % channels);
                if (asks[x] && in_queue(regs_.get(Ccr::reg, Ccr::prio, x))) {
                    granted = x;
                    kind = what[x];
                    queue = q;
                    return true;
                }
            }
            return false;
        };
        if (turn(3, [](uint32_t level) { return level == 3u; })) {
            return true;
        }
        for (uint8_t i = 1; i <= 3u; ++i) {
            const uint8_t q = static_cast<uint8_t>((port.queue + i) % 3u);
            if (turn(q, [q](uint32_t level) { return level >= q; })) {
                return true;
            }
        }
        return false;
    }

    // ---- what happens -----------------------------------------------------------------

    void grant(uint8_t p, uint8_t x, Kind kind, uint8_t queue);
    void finish(uint8_t p);
    bool read_burst(const Burst& b);
    bool write_burst(const Burst& b);
    bool link_word(const Burst& b);

    void control(uint8_t x, uint32_t value, uint32_t before);
    void enable(uint8_t x);
    void begin_block(uint8_t x);
    void end_block(uint8_t x);
    void disable(uint8_t x) {
        regs_.set(Ccr::reg, Ccr::en, 0, x);
        channel_[x].settle_at = SimBus::never;
        channel_[x].suspended = false;
        channel_[x].link = 0;
    }
    void fail(uint8_t x, const Field& f) {
        raise(x, f);
        disable(x);
        for (Port& p : port_) {   // what it had on the other port is lost
            if (p.busy && p.burst.channel == x) {
                p.busy = false;
            }
        }
        channel_[x].in_flight = 0;
    }
    void maybe_settle(uint8_t x) {
        Channel& c = channel_[x];
        if (enabled(x) && regs_.has(Ccr::reg, Ccr::susp, x) && !c.suspended && c.in_flight == 0u) {
            c.settle_at = SimBus::now() + pace_.settle;
        }
    }
    void breach(uint8_t x, const std::string& what) const { regs_.breach("channel " + std::to_string(x) + " " + what); }

    static uint32_t reorder(uint32_t value, bool swap_middle) {
        return swap_middle ? (value & 0xFF00'00FFu) | ((value & 0x0000'FF00u) << 8) | ((value & 0x00FF'0000u) >> 8) : value;
    }
    uint32_t converted(uint8_t x, const std::array<uint8_t, 4>& in) const;

    SimRegisters regs_;
    SimGpdmaPace pace_{};
    bool gate_ = false;
    std::array<Channel, channels> channel_{};
    std::array<Port, 2> port_{};
    std::vector<Burst> log_{};
};

// ---- the two controllers as a chip's table --------------------------------------------

/**
 * SimGpdma: GpdmaV1Chip for the PC, GPDMA1 and GPDMA2 with the channels of
 * table 140, one interrupt line a channel, and the peripherals' requests by
 * number, seen by both controllers.
 */
struct SimGpdma : SimChip {
    using DmaPriority = SimGpdmaPriority;
    using DmaIrq = SimGpdmaIrq;
    static constexpr DmaPriority dma_level_loses = DmaPriority::high;
    static constexpr DmaPriority dma_level_waits = DmaPriority::low_weight_high;
    static constexpr DmaPriority dma_level_copy = DmaPriority::low_weight_low;
    static constexpr DmaIrq dma_irq_end = DmaIrq::complete_and_error;
    static constexpr DmaIrq dma_irq_error = DmaIrq::error_only;
    template <typename Engine>
    static void arm_engine(volatile void* data, uint8_t request, DmaPriority level, DmaIrq irq) {
        Engine::arm(data, request, level, irq);
    }

    static constexpr uint8_t controllers = 2;
    static SimGpdmaV1& model(uint8_t n) { return models_[n - 1u]; }

    template <uint8_t n>
    static constexpr bool present() {
        return n >= 1u && n <= controllers;
    }
    template <uint8_t n>
    static GpdmaV1Regs::Block<SimWord>& regs() {
        return model(n).block;
    }
    static constexpr uint8_t line(uint8_t n, uint8_t ch) { return static_cast<uint8_t>(32u + 8u * (n - 1u) + ch); }
    template <uint8_t n, uint8_t ch>
    static constexpr uint8_t irq() {
        return line(n, ch);
    }
    template <uint8_t n>
    static void bus_clock(bool on) {
        SimBus::idle();
        model(n).bus_clock(on);
    }
    template <uint8_t n>
    static bool bus_clock() {
        SimBus::idle();
        return model(n).bus_clock();
    }
    template <uint8_t n>
    static void reset() {
        SimBus::idle();
        model(n).reset();
    }
    template <uint8_t, uint8_t ch>
    static constexpr uint8_t fifo_bytes() {
        return ch < 4u ? 8u : 32u;
    }
    template <uint8_t, uint8_t ch>
    static constexpr bool two_d() {
        return ch >= 6u;
    }
    static uint32_t address(const volatile void* at) { return SimGpdmaMap::address(at); }
    static bool one_slave(uint32_t a, uint32_t b) { return SimGpdmaMap::one_slave(a, b); }

    // ---- the requests -----------------------------------------------------------------

    using Level = bool (*)(const void*);
    using Served = void (*)(void*);

    /// The peripheral behind a request number of table 142: whether it asks,
    /// and, where it asks once for each occasion, what it is told when a
    /// channel takes the request.
    static void request(uint8_t id, Level level, void* self, Served served = nullptr) {
        requests_[id] = {level, served, self};
    }
    static bool asked(uint8_t id, bool last) {
        const auto r = requests_.find(id);
        return r != requests_.end() && SimBus::asked(r->second.level, r->second.self, last);
    }
    static void served(uint8_t id) {
        const auto r = requests_.find(id);
        if (r != requests_.end() && r->second.served != nullptr) {
            r->second.served(r->second.self);
        }
    }
    /// How many enabled channels of either controller are paced by it.
    static uint8_t selected(uint8_t id) {
        uint8_t n = 0;
        for (const SimGpdmaV1& m : models_) {
            for (uint8_t x = 0; x < SimGpdmaV1::channels; ++x) {
                n = static_cast<uint8_t>(n + (m.selects(x, id) ? 1u : 0u));
            }
        }
        return n;
    }

    /// The machine at time zero, both controllers on its bus and its
    /// interrupt lines, no peripheral behind any request.
    static void reset(const SimPace& pace = {}, const SimGpdmaPace& dma = {}) {
        SimChip::reset(pace);
        SimGpdmaMap::reset();
        requests_.clear();
        for (uint8_t n = 1; n <= controllers; ++n) {
            SimGpdmaV1& m = model(n);
            m.power_on(dma);
            SimBus::attach(m, &m.block, sizeof m.block);
            for (uint8_t ch = 0; ch < SimGpdmaV1::channels; ++ch) {
                outputs_[line(n, ch) - line(1, 0)] = {&m, ch};
                SimBus::wire(line(n, ch), [](const void* o) {
                    const Output& out = *static_cast<const Output*>(o);
                    return out.model->raised(out.channel);
                }, &outputs_[line(n, ch) - line(1, 0)]);
            }
        }
    }

private:
    struct Output {
        const SimGpdmaV1* model;
        uint8_t channel;
    };
    static inline std::array<SimGpdmaV1, controllers> models_{{SimGpdmaV1{"GPDMA1"}, SimGpdmaV1{"GPDMA2"}}};
    static inline std::array<Output, controllers * SimGpdmaV1::channels> outputs_{};
    struct Requester {
        Level level = nullptr;
        Served served = nullptr;
        void* self = nullptr;
    };
    static inline std::map<uint8_t, Requester> requests_{};
};

static_assert(GpdmaV1Chip<SimGpdma>);

// ---- a peripheral to pour into and to fill from ----------------------------------------

/**
 * SimDmaLoop: a peripheral with two data registers and two requests, whose
 * output is its input. What is written to `out` waits there until the
 * shifter is free, takes `frame` cycles, and arrives in `in`: a serial port
 * whose two pads are one wire. Each asks when its request is enabled, as an
 * STM32H562RG's USART was measured to:
 *
 *   - `out` ONCE for each time it empties, and once at the start. A channel
 *     that takes the request and writes elsewhere gets no second one until
 *     somebody writes `out` and it empties again.
 *   - `in` once for each byte that lands in it. A frame that arrives over one
 *     not read yet is lost and leaves the OVERRUN up, and while that stands
 *     no byte asks: one that had asked before is still taken, what lands
 *     after it waits for ever. forgive() takes the overrun back, flush()
 *     empties `in`.
 *
 * A register takes accesses of one, two or
 * four bytes and passes on what it was given.
 */
class SimDmaLoop {
public:
    struct Block {
        SimWord out;
        SimWord in;
    };
    Block block{};

    void configure(uint32_t frame, bool out_asks, bool in_asks) {
        *this_state() = State{};
        s_.frame = frame;
        s_.out_asks = out_asks;
        s_.in_asks = in_asks;
        s_.out_asked = true;
        s_.on = true;
    }
    void off() { *this_state() = State{}; }

    bool out_request() const { return s_.on && s_.out_asks && s_.out_asked; }
    bool in_request() const { return s_.on && s_.in_asks && s_.in_asked; }
    /// A channel has taken the output's request.
    void out_served() { s_.out_asked = false; }
    bool out_empty() const { return s_.on && !s_.out_full; }
    bool overrun() const { return s_.overrun; }
    void forgive() { s_.overrun = false; }
    void flush() {
        s_.in_full = false;
        s_.in_asked = false;
    }
    /// Beats told "this is the block's last" (sim_bus.hpp's last_beat()).
    uint32_t lasts() const { return s_.lasts; }

    uint32_t read(uint32_t offset, uint8_t) {
        if (offset != 4u) {
            return 0;
        }
        if (!s_.in_full) {
            SimBus::breach("SimDmaLoop: its input read with nothing in it");
        }
        flush();
        s_.lasts += SimBus::last_beat() ? 1u : 0u;
        return s_.in;
    }
    void write(uint32_t offset, uint32_t value, uint8_t) {
        if (offset != 0u || !s_.on) {
            SimBus::breach("SimDmaLoop: a write to its input, or with the peripheral off");
            return;
        }
        if (s_.out_full) {
            SimBus::breach("SimDmaLoop: its output written while full");
        }
        s_.lasts += SimBus::last_beat() ? 1u : 0u;
        s_.out = value;
        s_.out_full = true;
        s_.out_asked = false;
        shift();
    }
    uint64_t next() const { return s_.shifting ? s_.at : SimBus::never; }
    void run() {
        s_.shifting = false;
        if (s_.in_full) {
            s_.overrun = true;
        } else {
            s_.in = s_.shifter;
            s_.in_full = true;
            s_.in_asked = !s_.overrun;
        }
        shift();
    }

private:
    struct State {
        bool on = false;
        bool out_asks = false;
        bool in_asks = false;
        bool out_full = false;
        bool in_full = false;
        bool out_asked = false;
        bool in_asked = false;
        bool overrun = false;
        bool shifting = false;
        uint32_t frame = 1;
        uint32_t out = 0;
        uint32_t shifter = 0;
        uint32_t in = 0;
        uint32_t lasts = 0;
        uint64_t at = 0;
    };
    State* this_state() { return &s_; }
    void shift() {
        if (s_.out_full && !s_.shifting) {
            s_.shifter = s_.out;
            s_.out_full = false;
            s_.out_asked = true;
            s_.shifting = true;
            s_.at = SimBus::now() + s_.frame;
        }
    }
    State s_{};
};

// =============================================================================
// The controller's workings
// =============================================================================

inline bool SimGpdmaV1::asked(uint8_t x, bool last) const {
    return SimGpdma::asked(static_cast<uint8_t>(Ctr2::reqsel.in(get(tr2, x))), last);
}

inline uint32_t SimGpdmaV1::read(uint32_t offset, uint8_t bytes) {
    if (!gate_) {
        regs_.breach("read with its clock gate closed");
        return 0;
    }
    if (bytes != 4u) {
        regs_.breach("read " + std::to_string(bytes) + " bytes wide: 16.8 wants aligned words");
    }
    if (offset == Regs::Misr::reg.offset) {
        uint32_t m = 0;
        for (uint8_t x = 0; x < channels; ++x) {
            m |= raised(x) ? 1u << x : 0u;
        }
        return m;
    }
    if (offset >= Regs::first_channel && (offset - Regs::first_channel) % Regs::channel_stride ==
                                             static_cast<uint32_t>(Csr::reg.offset - Regs::first_channel)) {
        const uint8_t x = static_cast<uint8_t>((offset - Regs::first_channel) / Regs::channel_stride);
        const uint32_t level = static_cast<uint32_t>(channel_[x].fifo.size()) / unit(x);
        return flags(x) | (idle(x) ? Csr::idlef.mask : 0u) | Csr::fifol.of(level);
    }
    return regs_.software_read(offset);
}

inline void SimGpdmaV1::write(uint32_t offset, uint32_t value, uint8_t bytes) {
    if (!gate_) {
        regs_.breach("written with its clock gate closed");
        return;
    }
    if (offset < Regs::first_channel) {
        regs_.software_write(offset, value, bytes);
        return;
    }
    const uint8_t x = static_cast<uint8_t>((offset - Regs::first_channel) / Regs::channel_stride);
    const uint32_t at = offset - x * uint32_t{Regs::channel_stride};
    const bool was_on = enabled(x);
    if (at == Ccr::reg.offset) {
        const uint32_t before = regs_.get(Ccr::reg, x);
        regs_.software_write(offset, value, bytes);
        control(x, value, before);
        return;
    }
    if (at == Cfcr::reg.offset) {
        regs_.software_write(offset, value, bytes);
        regs_.put(Cfcr::reg, 0, x);
        regs_.put(Csr::reg, regs_.get(Csr::reg, x) & ~(value & events), x);
        return;
    }
    const uint32_t held = regs_.software_read(offset);
    regs_.software_write(offset, value, bytes);
    for (uint8_t m = 0; m < members; ++m) {
        const Member member = static_cast<Member>(m);
        if ((member == tr3 || member == br2) && x < Regs::first_2d) {
            continue;
        }
        if (reg(member, x).offset + copy(member, x) * uint32_t{Regs::channel_stride} == offset) {
            channel_[x].stale = static_cast<uint8_t>(channel_[x].stale & ~bit(member));
            channel_[x].null_item = channel_[x].null_item && member != br1;
            if (was_on) {
                put(member, x, held);   // "read-only when EN = 1"
            }
        }
    }
    if (was_on && at == Clbar::reg.offset) {
        regs_.put(Clbar::reg, held, x);
    }
}

/// A write of CxCR (16.8.9), the register's own bits already stored.
inline void SimGpdmaV1::control(uint8_t x, uint32_t value, uint32_t before) {
    Channel& c = channel_[x];
    const bool was_on = (before & Ccr::en.mask) != 0u;
    constexpr uint32_t frozen = Ccr::lsm.mask | Ccr::lap.mask | Ccr::prio.mask;
    uint32_t now = regs_.get(Ccr::reg, x) & ~Ccr::reset.mask;
    if (was_on) {
        now = (now & ~frozen) | (before & frozen);
    }
    regs_.put(Ccr::reg, now, x);
    if ((value & Ccr::reset.mask) != 0u) {
        constexpr uint32_t both = Ccr::en.mask | Ccr::susp.mask;
        if (was_on && !c.suspended) {
            breach(x, "reset while neither suspended nor idle: ignored (16.8.9)");
            regs_.put(Ccr::reg, (now & ~both) | (before & both), x);
            return;
        }
        regs_.put(Ccr::reg, now & ~both, x);
        const uint8_t owed = c.stale;   // a link error's stay owed: no reset writes them
        c = Channel{};
        c.stale = static_cast<uint8_t>(owed | bit(br1) | bit(sar) | bit(dar));
        return;
    }
    const bool susp = (now & Ccr::susp.mask) != 0u;
    if (was_on) {
        if (susp && (before & Ccr::susp.mask) == 0u) {
            maybe_settle(x);
        } else if (!susp && (before & Ccr::susp.mask) != 0u) {
            if (!c.suspended) {
                breach(x, "resumed before its suspension was complete (16.4.3)");
            }
            c.suspended = false;
            c.settle_at = SimBus::never;
        }
    } else if ((now & Ccr::en.mask) != 0u) {
        enable(x);
    }
}

inline void SimGpdmaV1::enable(uint8_t x) {
    Channel& c = channel_[x];
    if (c.unclean) {
        breach(x, "enabled after a data transfer error with no reset (16.4.17)");
    }
    if (c.stale != 0u) {
        breach(x, "enabled with registers not written again after a reset or a link error (16.4.4, 16.4.17)");
    }
    const uint32_t t2 = get(tr2, x);
    const uint32_t polarity = Ctr2::trigpol.in(t2);
    const uint32_t two = x >= Regs::first_2d ? get(br1, x) >> 16 : 0u;
    if (polarity == 1u || polarity == 2u || two != 0u || ((t2 & Ctr2::pfreq.mask) != 0u && (t2 & Ctr2::swreq.mask) == 0u)) {
        breach(x, "asked for a trigger, a second dimension or an early termination: not modelled");
    }
    if ((t2 & Ctr2::swreq.mask) == 0u && SimGpdma::selected(static_cast<uint8_t>(Ctr2::reqsel.in(t2))) > 1u) {
        breach(x, "enabled on a request another enabled channel selects (16.8.11)");
    }
    c.fifo.clear();
    c.suspended = false;
    begin_block(x);
    maybe_settle(x);
}

/// The register file as it stands becomes the block to run (16.4.6).
inline void SimGpdmaV1::begin_block(uint8_t x) {
    Channel& c = channel_[x];
    if (setting_error(x)) {
        fail(x, Csr::usef);
        return;
    }
    c.size = bndt(x);
    c.to_write = c.size / unit(x);
    c.landed = 0;
    c.read_left = 0;
    c.write_left = 0;
    c.half = false;
    c.asked = false;
    if (c.size == 0u) {
        end_block(x);   // a first item with no data: its list says the rest (16.4.6)
    }
}

/// The block's last beat has reached the destination.
inline void SimGpdmaV1::end_block(uint8_t x) {
    Channel& c = channel_[x];
    const uint32_t next_item = get(llr, x);
    const uint32_t level = Ctr2::tcem.in(get(tr2, x));
    const uint32_t la = next_item & 0xFFFCu;
    uint8_t wanted_members = 0;
    using L = Regs::CllrTwo;   // channels 0 to 5 have the same bits, but for the two they lack
    wanted_members |= (next_item & L::ut1.mask) != 0u ? bit(tr1) : uint8_t{0};
    wanted_members |= (next_item & L::ut2.mask) != 0u ? bit(tr2) : uint8_t{0};
    wanted_members |= (next_item & L::ub1.mask) != 0u ? bit(br1) : uint8_t{0};
    wanted_members |= (next_item & L::usa.mask) != 0u ? bit(sar) : uint8_t{0};
    wanted_members |= (next_item & L::uda.mask) != 0u ? bit(dar) : uint8_t{0};
    wanted_members |= (next_item & L::ut3.mask) != 0u ? bit(tr3) : uint8_t{0};
    wanted_members |= (next_item & L::ub2.mask) != 0u ? bit(br2) : uint8_t{0};
    wanted_members |= (next_item & L::ull.mask) != 0u ? bit(llr) : uint8_t{0};

    const bool last = next_item == 0u;
    if (c.size != 0u && (level <= 1u || (level == 2u && wanted_members == 0u) || (level == 3u && last))) {
        raise(x, Csr::tcf);
    }
    if (last) {
        disable(x);
        return;
    }
    if (wanted_members != 0u) {
        c.link = wanted_members;
        c.link_at = regs_.get(Clbar::reg, x) + la;
        return;
    }
    // No register to load and an address that is not null: the item runs
    // again and again (16.8.12).
    if (regs_.has(Ccr::reg, Ccr::lsm, x)) {
        disable(x);
        return;
    }
    bndt(x, c.size);
    begin_block(x);
}

inline uint64_t SimGpdmaV1::next() const {
    if (!gate_) {
        return SimBus::never;
    }
    uint64_t t = SimBus::never;
    bool any = false;
    for (uint8_t x = 0; x < channels; ++x) {
        if (enabled(x)) {
            any = true;
            t = std::min(t, channel_[x].settle_at);
        }
    }
    if (!any) {
        return t;
    }
    for (uint8_t p = 0; p < 2u; ++p) {
        if (port_[p].busy) {
            t = std::min(t, port_[p].at);
            continue;
        }
        for (uint8_t x = 0; x < channels; ++x) {
            Kind kind{};
            if (wanted(x, p, kind)) {
                return SimBus::now();
            }
        }
    }
    return t;
}

inline void SimGpdmaV1::run() {
    const uint64_t now = SimBus::now();
    for (uint8_t x = 0; x < channels; ++x) {
        Channel& c = channel_[x];
        if (c.settle_at <= now) {
            c.settle_at = SimBus::never;
            c.suspended = true;
            raise(x, Csr::suspf);
        }
    }
    for (uint8_t p = 0; p < 2u; ++p) {
        if (port_[p].busy && port_[p].at <= now) {
            finish(p);
        }
    }
    for (uint8_t p = 0; p < 2u; ++p) {
        uint8_t x = 0;
        uint8_t queue = 0;
        Kind kind{};
        if (!port_[p].busy && arbitrate(p, x, kind, queue)) {
            grant(p, x, kind, queue);
        }
    }
}

inline void SimGpdmaV1::grant(uint8_t p, uint8_t x, Kind kind, uint8_t queue) {
    Channel& c = channel_[x];
    Port& port = port_[p];
    port.last[queue] = x;
    port.queue = queue == 3u ? port.queue : queue;
    Burst b{x, kind, p, 4, 1, c.link_at};
    const uint32_t t2 = get(tr2, x);
    const bool paced = (t2 & Ctr2::swreq.mask) == 0u;
    const uint8_t request = static_cast<uint8_t>(Ctr2::reqsel.in(t2));
    if (kind == Kind::read) {
        b.width = static_cast<uint8_t>(source_width(x));
        b.beats = static_cast<uint8_t>(source_beats(x));
        b.address = get(sar, x);
        const bool first = c.read_left == 0u;
        if (first) {
            c.read_left = std::min(Ctr1::sbl_1.in(get(tr1, x)) + 1u, bndt(x) / b.width);
        }
        // A request at the source is taken by the burst it starts, one that
        // stands for a block by the block's first read.
        const bool a_block = (t2 & Ctr2::breq.mask) != 0u;
        if (paced && (a_block ? !c.asked : first && (t2 & Ctr2::dreq.mask) == 0u)) {
            SimGpdma::served(request);
        }
        c.asked = c.asked || (t2 & (Ctr2::dreq.mask | Ctr2::breq.mask)) != 0u;
    } else if (kind == Kind::write) {
        b.width = static_cast<uint8_t>(destination_width(x));
        b.beats = static_cast<uint8_t>(destination_beats(x));
        b.address = get(dar, x);
        if (c.write_left == 0u) {
            c.write_left = std::min(Ctr1::dbl_1.in(get(tr1, x)) + 1u, c.to_write);
            if (paced && (t2 & Ctr2::breq.mask) == 0u && (t2 & Ctr2::dreq.mask) != 0u) {
                SimGpdma::served(request);   // one at the destination, by the burst that answers it
            }
        }
    }
    port.busy = true;
    port.burst = b;
    port.at = SimBus::now() + pace_.grant + uint64_t{b.beats} * pace_.beat + SimBus::draw(pace_.jitter);
    ++c.in_flight;
    if (log_.size() < 100'000u) {
        log_.push_back(b);
    }
}

inline void SimGpdmaV1::finish(uint8_t p) {
    const Burst b = port_[p].burst;
    const uint8_t x = b.channel;
    Channel& c = channel_[x];
    port_[p].busy = false;
    --c.in_flight;
    switch (b.kind) {
        case Kind::read:
            if (!read_burst(b)) {
                fail(x, Csr::dtef);
                c.unclean = true;
                return;
            }
            break;
        case Kind::write:
            if (!write_burst(b)) {
                fail(x, Csr::dtef);
                c.unclean = true;
                return;
            }
            if (c.to_write == 0u) {
                end_block(x);
            }
            break;
        case Kind::link:
            if (!link_word(b)) {
                fail(x, Csr::ulef);
                c.stale = bit(tr1) | bit(tr2) | bit(br1) | bit(sar) | bit(dar) | bit(llr) |
                          (x >= Regs::first_2d ? bit(tr3) | bit(br2) : 0u);
                return;
            }
            break;
    }
    maybe_settle(x);
}

inline bool SimGpdmaV1::read_burst(const Burst& b) {
    const uint8_t x = b.channel;
    Channel& c = channel_[x];
    const bool steps = regs_.has(Ctr1::reg, Ctr1::sinc, x);
    const bool swap = regs_.has(Ctr1::reg, Ctr1::sbx, x) && b.width == 4u;
    for (uint8_t i = 0; i < b.beats; ++i) {
        const SimGpdmaMap::Place from = SimGpdmaMap::place(b.address + (steps ? uint32_t{i} * b.width : 0u));
        if (from.kind == SimGpdmaMap::Kind::nothing) {
            return false;
        }
        uint32_t value = 0;
        if (from.kind == SimGpdmaMap::Kind::peripheral) {
            value = SimBus::dma_read(from.at, b.width, bndt(x) == uint32_t{b.width});
        } else {
            std::memcpy(&value, from.at, b.width);
        }
        value = reorder(value, swap);
        for (uint8_t k = 0; k < b.width; ++k) {
            c.fifo.push_back(static_cast<uint8_t>(value >> (8u * k)));
        }
        bndt(x, bndt(x) - b.width);
    }
    if (steps) {
        put(sar, x, b.address + uint32_t{b.beats} * b.width);
    }
    c.read_left -= b.beats;
    return true;
}

/// One destination beat out of the source bytes it is made of (table 148).
inline uint32_t SimGpdmaV1::converted(uint8_t x, const std::array<uint8_t, 4>& in) const {
    const uint32_t from = unit(x);
    const uint32_t to = destination_width(x);
    uint32_t value = 0;
    for (uint32_t k = 0; k < from; ++k) {
        value |= static_cast<uint32_t>(in[k]) << (8u * k);
    }
    const bool second = Ctr1::pam.in(get(tr1, x)) == 1u;
    if (to > from && second && ((value >> (8u * from - 1u)) & 1u) != 0u) {
        value |= ~uint32_t{0} << (8u * from);            // the sign up to the destination's width
    } else if (to < from && second) {
        value >>= 8u * (from - to);                      // left aligned, the right cut off
    }
    if (to >= 2u && regs_.has(Ctr1::reg, Ctr1::dbx, x)) {
        value = ((value & 0x00FF'00FFu) << 8) | ((value >> 8) & 0x00FF'00FFu);
    }
    if (to == 4u && regs_.has(Ctr1::reg, Ctr1::dhx, x)) {
        value = (value << 16) | (value >> 16);
    }
    return value;
}

inline bool SimGpdmaV1::write_burst(const Burst& b) {
    const uint8_t x = b.channel;
    Channel& c = channel_[x];
    const bool steps = regs_.has(Ctr1::reg, Ctr1::dinc, x);
    const uint32_t from = unit(x);
    for (uint8_t i = 0; i < b.beats; ++i) {
        const SimGpdmaMap::Place to = SimGpdmaMap::place(b.address + (steps ? uint32_t{i} * b.width : 0u));
        if (to.kind == SimGpdmaMap::Kind::nothing) {
            return false;
        }
        std::array<uint8_t, 4> in{};
        for (uint32_t k = 0; k < from; ++k) {
            in[k] = c.fifo.front();
            c.fifo.pop_front();
        }
        const uint32_t value = converted(x, in);
        if (to.kind == SimGpdmaMap::Kind::peripheral) {
            SimBus::dma_write(to.at, value, b.width, c.to_write == 1u);
        } else {
            std::memcpy(to.at, &value, b.width);
        }
        --c.to_write;
        c.landed += from;
    }
    if (steps) {
        put(dar, x, b.address + uint32_t{b.beats} * b.width);   // 16.8.15: "after each completed destination burst"
    }
    c.write_left -= b.beats;
    const uint32_t level = Ctr2::tcem.in(get(tr2, x));
    if (!c.half && c.landed >= (c.size + 1u) / 2u) {
        c.half = true;
        if (level != 3u || get(llr, x) == 0u) {
            raise(x, Csr::htf);
        }
    }
    return true;
}

/// One register of the next item (16.4.5).
inline bool SimGpdmaV1::link_word(const Burst& b) {
    const uint8_t x = b.channel;
    Channel& c = channel_[x];
    if ((b.address >> 16) != (regs_.get(Clbar::reg, x) >> 16)) {
        breach(x, "follows a list out of the 64 Kbytes of its base (16.4.5)");
    }
    const SimGpdmaMap::Place from = SimGpdmaMap::place(b.address);
    if (from.kind != SimGpdmaMap::Kind::memory) {
        return false;
    }
    uint32_t value = 0;
    std::memcpy(&value, from.at, 4);
    Member m = tr1;
    while ((c.link & bit(m)) == 0u) {
        m = static_cast<Member>(m + 1u);
    }
    if ((value & ~reg(m, x).defined()) != 0u) {
        breach(x, std::string(reg(m, x).name) + " loaded from a list with a reserved bit set");
    }
    const bool restored = m != br1 && c.size != 0u && bndt(x) == 0u &&
                          Regs::Cllr::ub1.in(get(llr, x)) == 0u;
    if (restored) {
        bndt(x, c.size);
    }
    put(m, x, value);
    c.null_item = m == br1 ? bndt(x) == 0u : c.null_item;
    c.link = static_cast<uint8_t>(c.link & ~bit(m));
    c.link_at += 4u;
    if (c.link != 0u) {
        return true;
    }
    if (Ctr2::tcem.in(get(tr2, x)) == 2u) {
        raise(x, Csr::tcf);
    }
    if (regs_.has(Ccr::reg, Ccr::lsm, x)) {
        disable(x);
        return true;
    }
    begin_block(x);
    return true;
}

} // namespace brio
