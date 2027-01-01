/*
 * sim_bdma_v1.hpp
 *
 * A model of ST's basic DMA controller, version 1, written from the manual
 * (RM0444 chapter 10, whose section numbers are used here; RM0440 chapter
 * 12 is the same text): what the driver of brio/st/bdma_v1.hpp runs against
 * on a PC. The memory it moves is the PC's, and a register it moves to or
 * from is another model's, so a program's buffers and peripherals are the
 * ones the driver was given.
 *
 *     brio::SimBdmaV1 dma{"DMA1", 7};               // seven channels
 *     dma.power_on(pace);
 *     SimBus::attach(dma, &dma.block, sizeof dma.block);
 *     dma.request(2, level, served, &peripheral);   // what reaches channel 2
 *
 * WHAT IT KEEPS. A channel's configuration, count and addresses frozen while
 * EN stands (10.6.3 to 10.6.6); one single transfer, a read and a write, at
 * a time on the controller, SimDmaPace's cycles after the request is seen
 * (10.4.3); the arbiter asked again after each of them, the level first and
 * the lower channel between equals, a memory-to-memory channel giving way to
 * any other that asks (10.4.4); the widths of table 51, both ways; the count
 * going down after the write; the end of a block, with CIRC and without
 * (10.4.5); a transfer error that clears EN and holds it down until its flag
 * is cleared (10.4.7); the flags and their clears, the global one with them
 * (10.6.1, 10.6.2).
 *
 * WHAT IT REPORTS as a breach (sim_bus.hpp), beyond the description's own
 * locks: a channel enabled with CIRC and MEM2MEM together, with the reserved
 * width, with an address not aligned to its width (10.4.3's note, "must be
 * aligned"), or again after a stop in mid-block with no new count (10.4.5,
 * "suspend and resume", not supported); a register touched with the clock
 * gate closed.
 *
 * WHERE THE MANUAL LEAVES A CHOICE the model takes the one that is hardest
 * on a driver, or draws it. A write that lowers EN does not carry its
 * read-only fields with it (10.4.5 asks for separate writes). A channel
 * disabled while its transfer is on the bus finishes it or not, by the
 * bus's seeded draw (10.4.5: the count "may not correctly reflect the
 * remaining data transfers"). The half flag of an odd count is not
 * documented: it is raised here when no more than half is left.
 *
 * WHERE A PART DIFFERS from the manual's controller, SimBdmaKind says how:
 * WCH's CH32 parts, by what was measured on them (docs/st/bdma_v1.md, "On a
 * CH32"). A second controller of theirs has channels past the eighth, whose
 * registers and flags are elsewhere: this model has them all in one arbiter
 * and leaves the second place to the chip's (sim_dma_wch.hpp).
 *
 * AN ADDRESS IS 32 BITS and a PC's pointer is not. SimAddresses keeps the
 * pointer behind each number the driver wrote; a number it never gave, or
 * one in the range of `hole`, is a reserved address, whose access is a
 * transfer error.
 */

#pragma once

#include <stddef.h>
#include <stdint.h>

#include <array>
#include <cstring>
#include <map>
#include <stdexcept>
#include <string>
#include <utility>

#include "host/sim_bus.hpp"
#include "host/sim_dma.hpp"
#include "host/sim_registers.hpp"
#include "st/regs/bdma_v1.hpp"

namespace brio {

/// The pointers behind the 32-bit addresses a driver gave.
struct SimAddresses {
    SimAddresses() = delete;

    /// No memory sits here: an access from `hole` on for `hole_bytes` is a
    /// bus error.
    static constexpr uintptr_t hole = 0x3000'0000u;
    static constexpr uintptr_t hole_bytes = 0x1000'0000u;
    /// Nor here, but nobody says so: zeros read, a write lost, no error. The
    /// holes of a CH32's map are so (docs/st/bdma_v1.md).
    static constexpr uintptr_t silence = 0x5000'0000u;

    static void reset() { known_.clear(); }

    static uint32_t give(const volatile void* at) {
        const uintptr_t full = reinterpret_cast<uintptr_t>(at);
        const uint32_t low = static_cast<uint32_t>(full);
        const auto [entry, fresh] = known_.try_emplace(low, full);
        if (!fresh && entry->second != full) {
            throw std::logic_error("SimAddresses: two pointers with one 32-bit address");
        }
        return low;
    }
    /// The pointer behind an address, 0 for one never given.
    static uintptr_t behind(uint32_t address) {
        const auto entry = known_.find(address);
        return entry == known_.end() ? 0u : entry->second;
    }
    static bool reserved(uintptr_t at) { return at < 0x1000u || at - hole < hole_bytes; }
    static bool silent(uintptr_t at) { return at - silence < hole_bytes; }

private:
    static inline std::map<uint32_t, uintptr_t> known_{};
};

/// What a part's controller does otherwise than the manual says of ST's.
struct SimBdmaKind {
    /// A memory-to-memory channel that was served gives way to any other that
    /// asks (10.4.4). Where it does not, the order of level and number is all.
    bool copies_give_way = true;
    /// EN cannot be set again while the error's flag stands (10.4.7).
    bool error_holds = true;
    /// The fields of CCR a write leaves as they were while EN is set
    /// (10.6.3). A write that tries to change another of its configuration
    /// lands, and is a breach all the same: nobody says what the block under
    /// way makes of it.
    uint32_t held = BdmaV1Regs::Ccr::dir | BdmaV1Regs::Ccr::pinc | BdmaV1Regs::Ccr::minc | BdmaV1Regs::Ccr::psize |
                    BdmaV1Regs::Ccr::msize | BdmaV1Regs::Ccr::pl | BdmaV1Regs::Ccr::mem2mem;
    /// CPAR and CMAR are left as they were too (10.6.5, 10.6.6: no more than
    /// forbidden).
    bool holds_addresses = false;
    /// A power of two of bytes the address counters wrap in, 0 for counters
    /// that do not. A block that runs into the wrap is a breach.
    uint32_t page = 0;
    /// How many of the channels, the last ones, are not in the map of
    /// st/regs/bdma_v1.hpp: read_beyond() and its fellows reach them.
    uint8_t apart = 0;
};

class SimBdmaV1 {
    using R = BdmaV1Regs;
    /// The storage: the description's channel registers, for as many channels
    /// as a controller here can have, twelve.
    struct Wide {
        static constexpr uint8_t most = 12;
        static constexpr Repeat each{most, R::per_channel.stride, 1};
        static constexpr Register ccr{"CCR", R::Ccr::reg.offset, 0, R::Ccr::fields, each};
        static constexpr Register cndtr{"CNDTR", R::Cndtr::reg.offset, 0, R::Cndtr::fields, each};
        static constexpr Register cpar{"CPAR", R::Cpar::reg.offset, 0, R::Cpar::fields, each};
        static constexpr Register cmar{"CMAR", R::Cmar::reg.offset, 0, R::Cmar::fields, each};
        static constexpr Register registers[]{R::Isr::reg, R::Ifcr::reg, ccr, cndtr, cpar, cmar};
        static constexpr RegisterBlock block{"bdma_v1", R::Ccr::reg.offset + most * R::per_channel.stride, registers};
    };
    struct Ccr : R::Ccr {
        static constexpr const Register& reg = Wide::ccr;
    };
    struct Cndtr : R::Cndtr {
        static constexpr const Register& reg = Wide::cndtr;
    };
    struct Cpar : R::Cpar {
        static constexpr const Register& reg = Wide::cpar;
    };
    struct Cmar : R::Cmar {
        static constexpr const Register& reg = Wide::cmar;
    };

public:
    using Level = bool (*)(const void*);
    using Served = void (*)(void*);
    using Active = void (*)(void*, bool);

    SimBdmaV1(std::string name, uint8_t channels, const SimBdmaKind& kind = {})
        : count_(channels), kind_(kind), regs_(Wide::block, std::move(name)) {}

    R::Block<SimWord> block;

    /// Out of nothing: the gate closed, the registers at their reset values,
    /// no request wired.
    void power_on(const SimDmaPace& pace = {}) {
        gate_ = false;
        pace_ = pace;
        for (Channel& c : channel_) {
            c.wire = {};
        }
        reset();
    }
    void pace(const SimDmaPace& pace) { pace_ = pace; }
    /// RCC's reset bit.
    void reset() {
        for (uint8_t i = 0; i < count_; ++i) {
            Wire w = channel_[i].wire;
            stop(i);
            channel_[i] = Channel{};
            channel_[i].wire = w;
        }
        last_ = none;
        due_ = SimBus::never;
        regs_.reset();
    }
    void bus_clock(bool on) { gate_ = on; }
    bool bus_clock() const { return gate_; }
    uint8_t channels() const { return count_; }

    /// What reaches channel `ch` (from 1): the request's level, asked before
    /// each transfer; the acknowledge that one was served; and, for who has to
    /// know it, the channel enabled or not.
    void request(uint8_t ch, Level level, Served served, void* self, Active active = nullptr) {
        channel_[ch - 1u].wire = {level, served, active, self};
    }

    /// The channel's interrupt output.
    bool raised(uint8_t ch) const {
        const uint32_t armed = regs_.get(Ccr::reg, static_cast<uint8_t>(ch - 1u));
        return (group(static_cast<uint8_t>(ch - 1u)) & armed &
                (Ccr::tcie | Ccr::htie | Ccr::teie)) != 0u;   // each enable sits at its flag's place
    }

    // ---- what a test reads ---------------------------------------------------

    /// Single transfers of a channel since power_on() or reset().
    uint64_t beats(uint8_t ch) const { return channel_[ch - 1u].beats; }
    /// The transfers a channel has still to make, the one under way included.
    uint32_t left(uint8_t ch) const { return channel_[ch - 1u].left; }
    /// The transfer of a channel that comes after `good` more meets a bus error at its
    /// store, whatever the address: its item has been read, and CNDTR keeps it.
    void fail_after(uint8_t ch, uint32_t good) { channel_[ch - 1u].fails_in = good + 1u; }
    bool running(uint8_t ch) const { return regs_.has(Ccr::reg, Ccr::en, static_cast<uint8_t>(ch - 1u)); }

    // ---- the bus's side --------------------------------------------------------

    uint32_t read(uint32_t offset, uint8_t bytes) {
        if (!touched("read", offset, bytes)) {
            return 0;
        }
        if (offset == R::Isr::reg.offset) {
            return groups(0, mapped());
        }
        return value_at(offset);
    }

    void write(uint32_t offset, uint32_t value, uint8_t bytes) {
        if (!touched("written", offset, bytes)) {
            return;
        }
        if (offset == R::Ifcr::reg.offset) {
            clear(0, mapped(), value);
            return;
        }
        put_at(offset, value, bytes);
    }

    /// The channels that are not in the map, for the second place that has
    /// them: register `which` of the first's four (CCR, CNDTR, CPAR, CMAR) of
    /// channel mapped() + `i` + 1, and their flags, the first one's lowest.
    uint32_t read_beyond(uint8_t i, uint8_t which, uint8_t bytes) {
        return touched("read", bytes) ? value_at(place(mapped() + i, which)) : 0u;
    }
    void write_beyond(uint8_t i, uint8_t which, uint32_t value, uint8_t bytes) {
        if (touched("written", bytes)) {
            put_at(place(mapped() + i, which), value, bytes);
        }
    }
    uint32_t flags_beyond(uint8_t bytes) { return touched("read", bytes) ? groups(mapped(), count_) : 0u; }
    void clear_beyond(uint32_t value, uint8_t bytes) {
        if (touched("written", bytes)) {
            clear(mapped(), count_, value);
        }
    }

    uint64_t next() const {
        if (!gate_ || first_ready() == none) {
            due_ = SimBus::never;
        } else if (due_ == SimBus::never) {
            due_ = SimBus::now() + pace_.beat + SimBus::draw(pace_.jitter);
        }
        return due_;
    }
    void run() {
        due_ = SimBus::never;
        const uint8_t i = first_ready();
        if (i != none) {
            transfer(i);
            last_ = kind_.copies_give_way && regs_.has(Ccr::reg, Ccr::mem2mem, i) ? i : none;
        }
    }

private:
    static constexpr uint8_t none = 0xFF;

    struct Wire {
        Level level = nullptr;
        Served served = nullptr;
        Active active = nullptr;
        void* self = nullptr;
    };
    struct Channel {
        Wire wire{};
        uint16_t left = 0;       ///< CNDTR as it runs
        uintptr_t peripheral = 0;
        uintptr_t memory = 0;    ///< the two internal current addresses
        uint32_t flags = 0;      ///< tcif, htif, teif as they stand
        bool stale = false;      ///< stopped in mid-block, no count written since
        uint64_t beats = 0;
        uint32_t fails_in = 0;   ///< fail_after(): transfers to the bad one, 0 for none
    };

    static bool is(uint32_t offset, const Register& r) {
        return offset >= r.offset && (offset - r.offset) % r.repeat.stride == 0u;
    }
    static uint8_t channel_of(uint32_t offset) {
        return static_cast<uint8_t>((offset - Ccr::reg.offset) / R::per_channel.stride);
    }
    bool touched(const char* how, uint8_t bytes) const {
        if (!gate_) {
            regs_.breach(std::string(how) + " with its clock gate closed");
            return false;
        }
        if (bytes != 4u) {
            regs_.breach(std::string(how) + " by less than a word (10.6)");
        }
        return true;
    }
    bool touched(const char* how, uint32_t offset, uint8_t bytes) const {
        if (!touched(how, bytes)) {
            return false;
        }
        if (offset >= Ccr::reg.offset && channel_of(offset) >= mapped()) {
            regs_.breach(std::string(how) + " at a channel the controller has not");
            return false;
        }
        return true;
    }

    /// The channels st/regs/bdma_v1.hpp's map has.
    uint8_t mapped() const { return static_cast<uint8_t>(count_ - kind_.apart); }
    static uint32_t place(uint32_t copy, uint8_t which) {
        return R::Ccr::reg.offset + copy * R::per_channel.stride + 4u * which;
    }
    uint32_t value_at(uint32_t offset) const {
        return is(offset, Cndtr::reg) ? channel_[channel_of(offset)].left : regs_.software_read(offset);
    }
    void put_at(uint32_t offset, uint32_t value, uint8_t bytes) {
        if (is(offset, Ccr::reg)) {
            control(channel_of(offset), offset, value);
            return;
        }
        const uint8_t i = channel_of(offset);
        const bool on = regs_.has(Ccr::reg, Ccr::en, i);
        const uint32_t held = regs_.get(Cndtr::reg, i);
        const uint32_t before = regs_.software_read(offset);
        regs_.software_write(offset, value, bytes);
        if (on && kind_.holds_addresses && !is(offset, Cndtr::reg)) {
            regs_.put(is(offset, Cpar::reg) ? Cpar::reg : Cmar::reg, before, i);
            return;
        }
        if (is(offset, Cndtr::reg)) {
            if (on) {
                regs_.put(Cndtr::reg, held, i);   // read-only while the channel is enabled
                return;
            }
            channel_[i].left = static_cast<uint16_t>(value);
            channel_[i].stale = false;
        }
    }

    /// The groups of channels `from` to before `to`, the first lowest.
    uint32_t groups(uint8_t from, uint8_t to) const {
        uint32_t word = 0;
        for (uint8_t i = from; i < to; ++i) {
            word |= group(i) << (R::flags_each * (i - from));
        }
        return word;
    }
    void clear(uint8_t from, uint8_t to, uint32_t value) {
        for (uint8_t i = from; i < to; ++i) {
            const uint32_t bits = value & 0xFu;
            value >>= R::flags_each;
            channel_[i].flags &= ~((bits & R::Isr::gif) != 0u ? 0xFu : bits);
        }
        if (value != 0u) {
            regs_.breach("IFCR written for a channel the controller has not");
        }
    }

    uint32_t group(uint8_t i) const {
        const uint32_t g = channel_[i].flags & (DmaRaised::any);
        return g != 0u ? g | R::Isr::gif : 0u;
    }
    struct DmaRaised {
        static constexpr uint32_t any = R::Isr::tcif | R::Isr::htif | R::Isr::teif;
    };
    void raise(uint8_t i, uint32_t flag) { channel_[i].flags |= flag; }

    // ---- EN and the configuration ------------------------------------------------

    void control(uint8_t i, uint32_t offset, uint32_t value) {
        const uint32_t held = regs_.get(Ccr::reg, i);
        const bool was = (held & Ccr::en) != 0u;
        const bool wanted = (value & Ccr::en) != 0u;
        if (was && wanted) {
            regs_.software_write(offset, value, 4);   // each lock it breaks is a breach
            regs_.put(Ccr::reg, (regs_.get(Ccr::reg, i) & ~kind_.held) | (held & kind_.held), i);
            return;
        }
        if (was) {
            if (in_flight(i) && SimBus::draw(1) != 0u) {
                transfer(i);
            }
            stop(i);
            regs_.software_write(offset, (value & ~kind_.held) | (held & kind_.held), 4);
            return;
        }
        if (wanted && kind_.error_holds && (channel_[i].flags & R::Isr::teif) != 0u) {
            regs_.software_write(offset, value & ~Ccr::en, 4);   // 10.4.7: EN stays down
            return;
        }
        regs_.software_write(offset, value, 4);
        if (wanted) {
            start(i);
        }
    }

    void start(uint8_t i) {
        Channel& c = channel_[i];
        const uint32_t ccr = regs_.get(Ccr::reg, i);
        if ((ccr & Ccr::circ) != 0u && (ccr & Ccr::mem2mem) != 0u) {
            say(i, "enabled with CIRC and MEM2MEM together");
        }
        if (Ccr::psize.in(ccr) == 3u || Ccr::msize.in(ccr) == 3u) {
            say(i, "enabled with the reserved width");
        }
        if (c.stale) {
            say(i, "enabled again after a stop in mid-block, its count not written");
        }
        const uint32_t cpar = regs_.get(Cpar::reg, i);
        const uint32_t cmar = regs_.get(Cmar::reg, i);
        if (cpar % width(Ccr::psize.in(ccr)) != 0u || cmar % width(Ccr::msize.in(ccr)) != 0u) {
            say(i, "enabled with an address not aligned to its width");
        }
        regs_.put(Cndtr::reg, c.left, i);   // what a circular channel reloads
        c.peripheral = SimAddresses::behind(cpar);
        c.memory = SimAddresses::behind(cmar);
        if (c.wire.active != nullptr) {
            c.wire.active(c.wire.self, true);
        }
    }
    void stop(uint8_t i) {
        Channel& c = channel_[i];
        if (!regs_.has(Ccr::reg, Ccr::en, i)) {
            return;
        }
        regs_.set(Ccr::reg, Ccr::en, 0, i);
        c.stale = c.left != 0u;
        if (c.wire.active != nullptr) {
            c.wire.active(c.wire.self, false);
        }
        due_ = SimBus::never;
    }
    void say(uint8_t i, const char* what) const {
        regs_.breach("channel " + std::to_string(i + 1u) + " " + what);
    }

    // ---- the transfers -------------------------------------------------------------

    static constexpr uint8_t width(uint32_t code) { return static_cast<uint8_t>(1u << (code & 3u)); }

    bool asks(uint8_t i) const {
        const Channel& c = channel_[i];
        const uint32_t ccr = regs_.get(Ccr::reg, i);
        if ((ccr & Ccr::en) == 0u || c.left == 0u) {
            return false;
        }
        return (ccr & Ccr::mem2mem) != 0u ||
               (c.wire.level != nullptr && SimBus::asked(c.wire.level, c.wire.self, c.left == 1u));
    }
    uint8_t first_ready() const {
        uint8_t best = none;
        for (uint8_t i = 0; i < count_; ++i) {
            if (i != last_ && asks(i) &&
                (best == none || Ccr::pl.in(regs_.get(Ccr::reg, i)) > Ccr::pl.in(regs_.get(Ccr::reg, best)))) {
                best = i;
            }
        }
        return best == none && last_ != none && asks(last_) ? last_ : best;
    }
    bool in_flight(uint8_t i) const { return due_ != SimBus::never && first_ready() == i; }

    /// One single transfer: a read, a write, the count, the flags.
    void transfer(uint8_t i) {
        Channel& c = channel_[i];
        const uint32_t ccr = regs_.get(Ccr::reg, i);
        const uint8_t psize = width(Ccr::psize.in(ccr));
        const uint8_t msize = width(Ccr::msize.in(ccr));
        const bool from_memory = (ccr & Ccr::dir) != 0u;
        const uintptr_t source = from_memory ? c.memory : c.peripheral;
        const uintptr_t target = from_memory ? c.peripheral : c.memory;
        const uint8_t wide = from_memory ? msize : psize;
        const bool last = c.left == 1u;
        uint32_t value = 0;
        const bool read = load(source, wide, last, value);
        const bool fails = c.fails_in != 0u && --c.fails_in == 0u;
        if (!read || fails || !store(target, from_memory ? psize : msize, last, value)) {
            raise(i, R::Isr::teif);
            stop(i);
            return;
        }
        ++c.beats;
        if ((ccr & Ccr::mem2mem) == 0u && c.wire.served != nullptr) {
            c.wire.served(c.wire.self);
        }
        const uintptr_t peripheral = moved(c.peripheral, (ccr & Ccr::pinc) != 0u ? psize : 0u);
        const uintptr_t memory = moved(c.memory, (ccr & Ccr::minc) != 0u ? msize : 0u);
        if (!last && (peripheral < c.peripheral || memory < c.memory)) {
            say(i, "ran across a page its address counters wrap in");
        }
        c.peripheral = peripheral;
        c.memory = memory;
        const uint16_t whole = static_cast<uint16_t>(regs_.get(Cndtr::reg, i));
        --c.left;
        if (c.left == whole / 2u) {
            raise(i, R::Isr::htif);
        }
        if (c.left == 0u) {
            raise(i, R::Isr::tcif);
            if ((ccr & Ccr::circ) != 0u) {
                c.left = whole;
                c.peripheral = SimAddresses::behind(regs_.get(Cpar::reg, i));
                c.memory = SimAddresses::behind(regs_.get(Cmar::reg, i));
            }
        }
    }
    /// An address counted on, within its page where the counters wrap.
    uintptr_t moved(uintptr_t at, uint8_t by) const {
        const uintptr_t within = kind_.page - 1u;
        return kind_.page == 0u ? at + by : (at & ~within) | ((at + by) & within);
    }
    static bool load(uintptr_t at, uint8_t bytes, bool last, uint32_t& value) {
        if (SimAddresses::reserved(at)) {
            return false;
        }
        if (SimAddresses::silent(at)) {
            value = 0;
            return true;
        }
        const void* const from = reinterpret_cast<const void*>(at & ~static_cast<uintptr_t>(bytes - 1u));
        if (SimBus::mapped(from)) {
            value = SimBus::dma_read(from, bytes, last);
        } else {
            std::memcpy(&value, from, bytes);
        }
        return true;
    }
    /// A narrow item widens with zeros and a wide one loses its upper bytes
    /// (table 51): the bus is little-endian, as the PC is.
    static bool store(uintptr_t at, uint8_t bytes, bool last, uint32_t value) {
        if (SimAddresses::reserved(at)) {
            return false;
        }
        if (SimAddresses::silent(at)) {
            return true;
        }
        void* const to = reinterpret_cast<void*>(at & ~static_cast<uintptr_t>(bytes - 1u));
        if (SimBus::mapped(to)) {
            SimBus::dma_write(to, bytes == 4u ? value : value & ((1u << (8u * bytes)) - 1u), bytes, last);
        } else {
            std::memcpy(to, &value, bytes);
        }
        return true;
    }

    uint8_t count_;
    SimBdmaKind kind_;
    SimRegisters regs_;
    std::array<Channel, Wide::most> channel_{};
    uint8_t last_ = none;    ///< the memory-to-memory channel served last
    bool gate_ = false;
    SimDmaPace pace_{};
    mutable uint64_t due_ = SimBus::never;
};

} // namespace brio
