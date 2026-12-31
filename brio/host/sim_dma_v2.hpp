/*
 * sim_dma_v2.hpp
 *
 * A model of ST's DMA controller, version 2, written from the manual (RM0090
 * chapter 10, whose section numbers are used here): what the driver of
 * brio/st/dma_v2.hpp runs against on a PC. The memory it moves is the PC's,
 * and a register it moves to or from is another model's, so a program's
 * buffers and peripherals are the ones the driver was given.
 *
 *     brio::SimDmaV2 dma{"DMA2", true};             // this one copies memory to memory
 *     dma.power_on(pace);
 *     SimBus::attach(dma, &dma.block, sizeof dma.block);
 *     dma.request(7, 4, {level, served, &peripheral});   // stream 7's channel 4
 *
 * WHAT IT KEEPS. Two bus ports a controller, each doing one access or one
 * burst at a time for the stream its own arbiter picks, the level first and
 * the lower number between equals (10.3.4); the FIFO of four words between
 * them, drained at its threshold towards memory and refilled at it towards a
 * peripheral, the direct mode that moves one item and preloads one, the
 * packing between two widths (10.3.6, 10.3.10 to 10.3.12); the single beats
 * that end a block a burst does not divide (10.3.12); the count in items of
 * the peripheral port, its reload and the two memories' swap (10.3.8,
 * 10.3.9, 10.5.6); a peripheral that says when the block ends (10.3.15);
 * what the hardware forces as a stream is enabled (10.5.5, 10.5.10), and
 * PBURST held at 0 in direct mode whether it is enabled or not (10.5.5 puts
 * no condition on it); a stop
 * that ends the access in progress, flushes the FIFO into memory, raises the
 * completion flag and only then lets EN read 0 (10.3.12 to 10.3.14); the
 * errors, those that stop the stream and those that do not (10.3.18).
 *
 * WHAT IT REPORTS as a breach (sim_bus.hpp), beyond the description's own
 * locks: a stream enabled with a flag standing (10.5.5's note), with a mode
 * table 50 forbids, a reserved code, an address not aligned on its width, a
 * count tables 48 or the note of 10.3.8 refuse, or again after a stop in
 * mid-block with no count written (10.3.14); a memory address written under
 * a running stream that has no double buffer (10.3.9); a burst across a
 * 1 Kbyte boundary, which the silicon does not report (10.3.11); a register
 * touched with the clock gate closed. One more comes from the bench and not
 * from the manual: SxCR read by the first access after the store that set EN
 * (docs/stm32f4/dma.md, "Bench findings"), which reads EN as 0 here as it
 * does there.
 *
 * WHERE THE MANUAL LEAVES A CHOICE. The last word in memory, the count, EN
 * and the flag of one end do not come at one instant: each follows the one
 * before it by up to `apart` cycles, a distance the model draws. At a stop
 * the flag comes and then EN ("now 0 to confirm the stream interruption",
 * 10.3.14). Between a lap's flag and the count's reload the manual gives no
 * order, and either comes first.
 *
 * ONE ORDER IS THIS MODEL'S ASSUMPTION. At a block's own end EN goes down and
 * the flag comes after it. The manual says that both happen (10.3.13) and
 * not which is first, and the other order is never staged here. The engines
 * rest on it: a block started from the completion's handler is refused while
 * EN still reads 1. So what this model proves of that chaining holds as far
 * as the assumption does, and what tests it on silicon is the suite's letter
 * j, "EN reads 0 in the handler of an end".
 *
 * An address is 32 bits and a PC's pointer is not: SimAddresses
 * (sim_bdma_v1.hpp) keeps the pointer behind each number the driver wrote.
 */

#pragma once

#include <stddef.h>
#include <stdint.h>

#include <algorithm>
#include <array>
#include <cstring>
#include <deque>
#include <string>
#include <utility>

#include "host/sim_bdma_v1.hpp"
#include "host/sim_bus.hpp"
#include "host/sim_chip.hpp"
#include "host/sim_dma.hpp"
#include "host/sim_registers.hpp"
#include "st/dma_v2.hpp"
#include "st/regs/dma_v2.hpp"

namespace brio {

class SimDmaV2 {
    using R = DmaV2Regs;
    using Cr = R::Cr;
    using Fcr = R::Fcr;
    static constexpr uint32_t protected_cr = Cr::pfctrl | Cr::dir | Cr::pinc | Cr::minc | Cr::psize | Cr::msize |
                                             Cr::pincos | Cr::pl | Cr::dbm | Cr::ct | Cr::pburst | Cr::mburst |
                                             Cr::chsel;
    static constexpr uint32_t cr_enables = Cr::dmeie | Cr::teie | Cr::htie | Cr::tcie;
    static constexpr uint8_t fifo_bytes = 16;
    static constexpr uint8_t none = 0xFF;

public:
    /// What drives one request line. `level` is asked before each access;
    /// `served` is the acknowledge; `active` tells who has to know it that a
    /// stream listening to this line was enabled or stopped; `final`, for a
    /// peripheral that is the flow controller, answers whether the item just
    /// served was its last.
    struct Wire {
        bool (*level)(const void*) = nullptr;
        void (*served)(void*) = nullptr;
        void* self = nullptr;
        void (*active)(void*, bool) = nullptr;
        bool (*final)(const void*) = nullptr;
    };

    SimDmaV2(std::string name, bool memory_to_memory)
        : reaches_memory_(memory_to_memory), regs_(R::block, std::move(name)) {}

    R::Block<SimWord> block;

    /// The most cycles between one thing an end does and the next.
    static constexpr uint32_t apart = 2;

    /// Out of nothing: the gate closed, the registers at their reset values,
    /// no request wired.
    void power_on(const SimDmaPace& pace = {}) {
        gate_ = false;
        pace_ = pace;
        wire_ = {};
        fails_in_ = {};
        reset();
    }
    /// Test support: the access of stream `s`'s memory port that comes after
    /// `good` more is a bus error, whatever its address. In direct mode SxNDTR
    /// falls after the store in memory (10.3.2); whether it does after one that
    /// failed the manual does not say, and `counted` is the answer.
    void fail_after(uint8_t s, uint32_t good, bool counted = false) {
        fails_in_[s] = good + 1u;
        fail_counted_[s] = counted;
    }
    void pace(const SimDmaPace& pace) { pace_ = pace; }
    /// RCC's reset bit.
    void reset() {
        for (uint8_t i = 0; i < R::stream_count; ++i) {
            tell(i, false);
            const uint64_t items = stream_[i].items;
            stream_[i] = Stream{};
            stream_[i].items = items;
        }
        port_ = {};
        regs_.reset();
        enabled_at_ = none_access;
    }
    void bus_clock(bool on) {
        gate_ = on;
        enabled_at_ = none_access;   // the clock controller's register was read and written in between
    }
    bool bus_clock() const { return gate_; }

    void request(uint8_t s, uint8_t channel, const Wire& wire) { wire_[s][channel] = wire; }

    /// The stream's interrupt output (table 51).
    bool raised(uint8_t s) const {
        const uint32_t on = regs_.get(Cr::reg, s) & cr_enables;
        const uint32_t armed = (on << 1u) | (regs_.has(Fcr::reg, Fcr::feie, s) ? feif : 0u);
        return (stream_[s].flags & armed) != 0u;   // each enable of SxCR sits one below its flag
    }

    // ---- what a test reads ---------------------------------------------------

    /// Items a stream's peripheral port has moved since power_on().
    uint64_t items(uint8_t s) const { return stream_[s].items; }
    bool running(uint8_t s) const { return regs_.has(Cr::reg, Cr::en, s); }
    /// Items a stream's peripheral port has still to move: what the wires that
    /// tell a peripheral of its block's last beat, and of the one before it,
    /// are worked out from (RM0090 27.3.8's EOT and EOT_1).
    uint16_t left(uint8_t s) const { return stream_[s].to_ask; }
    /// The single accesses and the bursts of each port, since the stream was
    /// last enabled.
    struct Accesses {
        uint32_t peripheral_singles = 0, peripheral_bursts = 0, memory_singles = 0, memory_bursts = 0;
    };
    const Accesses& accesses(uint8_t s) const { return stream_[s].accesses; }

    // ---- the bus's side --------------------------------------------------------

    uint32_t read(uint32_t offset, uint8_t bytes) {
        if (!touched("read", bytes)) {
            return 0;
        }
        if (offset == R::Lisr::reg.offset || offset == R::Hisr::reg.offset) {
            const uint8_t first = offset == R::Lisr::reg.offset ? 0 : 4;
            uint32_t word = 0;
            for (uint8_t i = 0; i < 4u; ++i) {
                word |= stream_[first + i].flags << R::flags_at(i);
            }
            return word;
        }
        if (is(offset, R::Ndtr::reg)) {
            return stream_[stream_of(offset)].count;
        }
        if (is(offset, Fcr::reg)) {
            const uint8_t i = stream_of(offset);
            regs_.set(Fcr::reg, Fcr::fs, status(i), i);
        }
        if (is(offset, Cr::reg) && SimBus::accesses() == enabled_at_ + 1u && SimBus::now() - enabled_when_ <= at_once &&
            stream_of(offset) == enabled_stream_) {
            say(enabled_stream_, "SxCR read by the first access after the store that set EN");
            return regs_.software_read(offset) & ~Cr::en;
        }
        return regs_.software_read(offset);
    }

    void write(uint32_t offset, uint32_t value, uint8_t bytes) {
        if (!touched("written", bytes)) {
            return;
        }
        if (offset == R::Lifcr::reg.offset || offset == R::Hifcr::reg.offset) {
            regs_.software_write(offset, value, bytes);   // judges the reserved bits
            const uint8_t first = offset == R::Lifcr::reg.offset ? 0 : 4;
            for (uint8_t i = 0; i < 4u; ++i) {
                stream_[first + i].flags &= ~(value >> R::flags_at(i));
            }
            return;
        }
        if (offset < Cr::reg.offset) {
            regs_.breach("a status register written");
            return;
        }
        const uint8_t i = stream_of(offset);
        if (is(offset, Cr::reg)) {
            control(i, offset, value);
            return;
        }
        const bool on = running(i);
        if (is(offset, R::M0ar::reg) || is(offset, R::M1ar::reg)) {
            memory_address(i, offset, value, on, is(offset, R::M1ar::reg));
            return;
        }
        if (is(offset, Fcr::reg)) {
            const uint32_t held = regs_.get(Fcr::reg, i);
            regs_.software_write(offset, value, bytes);
            if (on) {   // the threshold and the mode are write-protected
                constexpr uint32_t kept = Fcr::fth | Fcr::dmdis;
                regs_.put(Fcr::reg, (regs_.get(Fcr::reg, i) & ~kept) | (held & kept), i);
            }
            hold_pburst(i);
            return;
        }
        const Register& r = is(offset, R::Ndtr::reg) ? R::Ndtr::reg : R::Par::reg;
        const uint32_t held = regs_.get(r, i);
        regs_.software_write(offset, value, bytes);
        if (on) {
            regs_.put(r, held, i);
        } else if (&r == &R::Ndtr::reg) {
            stream_[i].count = static_cast<uint16_t>(value);
            stream_[i].stale = false;
        }
    }

    uint64_t next() const {
        uint64_t at = SimBus::never;
        if (!gate_) {
            return at;
        }
        for (const Stream& s : stream_) {
            if (!s.later.empty()) {
                at = std::min(at, s.later.front().at);
            }
        }
        for (uint8_t p = 0; p < 2u; ++p) {
            Port& port = port_[p];
            if (port.stream == none) {
                port.stream = best(p);
                if (port.stream != none) {
                    const uint32_t beats = p == memory ? memory_beats(port.stream) : peripheral_beats(port.stream);
                    port.due = SimBus::now() + static_cast<uint64_t>(pace_.beat) * beats + SimBus::draw(pace_.jitter);
                }
            }
            if (port.stream != none) {
                at = std::min(at, port.due);
            }
        }
        return at;
    }

    void run() {
        const uint64_t now = SimBus::now();
        for (uint8_t i = 0; i < R::stream_count; ++i) {
            while (!stream_[i].later.empty() && stream_[i].later.front().at <= now) {
                const Later l = stream_[i].later.front();
                stream_[i].later.pop_front();
                happen(i, l);
            }
        }
        for (uint8_t p = 0; p < 2u; ++p) {
            if (port_[p].stream == none || port_[p].due > now) {
                continue;
            }
            const uint8_t i = port_[p].stream;
            // A request may have been withdrawn while the port was won.
            if (p == memory) {
                if (wants_memory(i)) {
                    memory_access(i);
                }
            } else if (stream_[i].stopping || wants_peripheral(i)) {
                peripheral_access(i);
            }
            port_[p] = Port{};
            settle(i);
        }
    }

private:
    static constexpr uint32_t feif = R::Lisr::feif;
    static constexpr uint32_t dmeif = R::Lisr::dmeif;
    static constexpr uint32_t teif = R::Lisr::teif;
    static constexpr uint32_t htif = R::Lisr::htif;
    static constexpr uint32_t tcif = R::Lisr::tcif;
    static constexpr uint8_t memory = 0;       ///< the two AHB ports
    static constexpr uint8_t peripheral = 1;
    static constexpr uint64_t none_access = ~uint64_t{0} - 1u;
    /// The load after the store that set EN, and not one a wait came before.
    static constexpr uint64_t at_once = 12;

    enum class What : uint8_t { count, reload, swap, flag, disable };
    struct Later {
        uint64_t at;
        What what;
        uint32_t value;
    };
    struct Port {
        uint8_t stream = none;
        uint64_t due = SimBus::never;
    };
    struct Stream {
        // The two sides of the block, in what each still has to do.
        uint16_t to_ask = 0;       ///< items the peripheral port has still to move in this lap
        uint32_t to_move = 0;      ///< bytes the memory port has still to move in this lap
        uint32_t delivered = 0;    ///< bytes of this lap written to the destination
        uint16_t whole = 0;        ///< the count at the enable, what a lap reloads
        uintptr_t peripheral_at = 0;
        uintptr_t memory_at = 0;
        std::deque<uint8_t> fifo{};
        bool draining = false;     ///< towards memory: the threshold was reached
        bool filling = false;      ///< from memory: refilling up to full
        bool active = false;       ///< transfers go on (EN set, no end reached, no stop asked)
        bool stopping = false;     ///< software cleared EN, which still reads 1
        bool second = false;       ///< the double buffer's memory in use
        // What software reads.
        uint16_t count = 0;        ///< SxNDTR
        uint32_t flags = 0;
        bool stale = false;        ///< stopped in mid-block, no count written since
        std::deque<Later> later{};
        Accesses accesses{};
        uint64_t items = 0;
    };

    static bool is(uint32_t offset, const Register& r) {
        return offset >= r.offset && (offset - r.offset) % r.repeat.stride == 0u;
    }
    static uint8_t stream_of(uint32_t offset) {
        return static_cast<uint8_t>((offset - Cr::reg.offset) / R::per_stream.stride);
    }
    bool touched(const char* how, uint8_t bytes) const {
        if (!gate_) {
            regs_.breach(std::string(how) + " with its clock gate closed");
            return false;
        }
        if (bytes != 4u) {
            regs_.breach(std::string(how) + " by less than a word (10.5)");
        }
        return true;
    }
    void say(uint8_t i, const std::string& what) const {
        regs_.breach("stream " + std::to_string(i) + ": " + what);
    }

    // ---- the configuration as the stream uses it ----------------------------------

    uint32_t cr(uint8_t i) const { return regs_.get(Cr::reg, i); }
    static constexpr uint8_t width(uint32_t code) { return static_cast<uint8_t>(1u << (code & 3u)); }
    uint8_t psize(uint8_t i) const { return width(Cr::psize.in(cr(i))); }
    uint8_t msize(uint8_t i) const { return width(Cr::msize.in(cr(i))); }
    static constexpr uint8_t beats(uint32_t code) { return code == 0u ? uint8_t{1} : static_cast<uint8_t>(2u << code); }
    bool direct(uint8_t i) const { return !regs_.has(Fcr::reg, Fcr::dmdis, i); }
    bool circular(uint8_t i) const { return (cr(i) & Cr::circ) != 0u; }
    bool flow_controlled(uint8_t i) const { return (cr(i) & Cr::pfctrl) != 0u; }
    bool to_memory(uint8_t i) const { return Cr::dir.in(cr(i)) != 1u; }
    bool memory_to_memory(uint8_t i) const { return Cr::dir.in(cr(i)) == 2u; }
    uint8_t threshold(uint8_t i) const { return static_cast<uint8_t>(4u * (regs_.get(Fcr::reg, Fcr::fth, i) + 1u)); }
    /// Direct mode uses the FIFO's four words for items, one a word.
    uint32_t room(uint8_t i) const {
        const uint32_t whole = direct(i) ? 4u * psize(i) : fifo_bytes;
        return whole - static_cast<uint32_t>(stream_[i].fifo.size());
    }
    const Wire& wire(uint8_t i) const { return wire_[i][Cr::chsel.in(cr(i))]; }
    void tell(uint8_t i, bool on) {
        const Wire& w = wire(i);
        if (w.active != nullptr && !memory_to_memory(i)) {
            w.active(w.self, on);
        }
    }
    uint32_t status(uint8_t i) const {
        const size_t n = stream_[i].fifo.size();
        return n == 0u ? 4u : n >= fifo_bytes ? 5u : static_cast<uint32_t>(n / 4u);
    }

    // ---- EN ------------------------------------------------------------------------

    void control(uint8_t i, uint32_t offset, uint32_t value) {
        Stream& s = stream_[i];
        const uint32_t held = cr(i);
        const bool wanted = (value & Cr::en) != 0u;
        if ((held & Cr::en) == 0u) {
            regs_.software_write(offset, value, 4);
            hold_pburst(i);
            if (wanted) {
                start(i);
            }
            return;
        }
        if (wanted) {
            if (s.stopping) {
                say(i, "EN set again before it read 0 (10.3.17)");
            }
            regs_.software_write(offset, value, 4);   // each lock it breaks is a breach
            regs_.put(Cr::reg, (cr(i) & ~protected_cr) | (held & protected_cr), i);
            return;
        }
        // The one write a running stream takes: EN cleared, and with it the
        // interrupt enables, which no sentence protects.
        if (((value ^ held) & protected_cr) != 0u) {
            say(i, "a protected field changed by the store that clears EN");
        }
        if ((value & ~Cr::reg.defined()) != 0u) {
            say(i, "SxCR written with a reserved bit moved from its reset value");
        }
        regs_.put(Cr::reg, (held & (protected_cr | Cr::en)) | (value & (cr_enables | Cr::circ)), i);
        if (!s.stopping && !ending(i)) {   // else EN is on its way down already
            s.active = false;
            s.stopping = true;
            settle(i);
        }
    }
    /// "In direct mode, these bits are forced to 0x0 by hardware" (10.5.5):
    /// unlike MBURST's and MSIZE's, the sentence does not wait for EN.
    void hold_pburst(uint8_t i) {
        if (direct(i)) {
            regs_.set(Cr::reg, Cr::pburst, 0, i);
        }
    }
    bool ending(uint8_t i) const {
        return std::any_of(stream_[i].later.begin(), stream_[i].later.end(),
                           [](const Later& l) { return l.what == What::disable; });
    }

    void start(uint8_t i) {
        Stream& s = stream_[i];
        if (s.count == 0u) {
            s.count = static_cast<uint16_t>(regs_.get(R::Ndtr::reg, i));   // reloaded as EN is set (10.5.6)
        }
        judge(i);
        force(i);
        s.accesses = {};
        s.fifo.clear();
        s.draining = false;
        s.stopping = false;
        enabled_at_ = SimBus::accesses();
        enabled_when_ = SimBus::now();
        enabled_stream_ = i;
        const uint32_t mburst = beats(Cr::mburst.in(cr(i))) * msize(i);
        if (!direct(i) && Cr::mburst.in(cr(i)) != 0u && (mburst > fifo_bytes || threshold(i) % mburst != 0u)) {
            soon(i, What::disable);
            soon(i, What::flag, feif);
            return;
        }
        if (flow_controlled(i)) {
            s.count = 0xFFFFu;
        }
        s.whole = s.count;
        s.second = (cr(i) & Cr::ct) != 0u;
        lap(i);
        s.active = s.whole != 0u;   // a zero count: enabled, and nothing served (10.5.6)
        tell(i, true);
    }

    /// A lap's two sides, from its first item.
    void lap(uint8_t i) {
        Stream& s = stream_[i];
        s.to_ask = s.whole;
        s.peripheral_at = SimAddresses::behind(regs_.get(R::Par::reg, i));
        s.to_move = static_cast<uint32_t>(s.whole) * psize(i);
        s.delivered = 0;
        s.filling = true;
        s.memory_at = SimAddresses::behind(regs_.get(s.second ? R::M1ar::reg : R::M0ar::reg, i));
    }

    /// What the manual forbids to enable.
    void judge(uint8_t i) {
        Stream& s = stream_[i];
        const uint32_t c = cr(i);
        const bool fifo = !direct(i);
        if (s.flags != 0u) {
            say(i, "enabled with a flag standing (10.5.5)");
        }
        if (s.stale && !flow_controlled(i)) {
            say(i, "enabled again after a stop in mid-block, its count not written (10.3.14)");
        }
        if (Cr::psize.in(c) == 3u || Cr::msize.in(c) == 3u || Cr::dir.in(c) == 3u) {
            say(i, "enabled with a reserved code");
        }
        if (memory_to_memory(i) && ((c & (Cr::circ | Cr::dbm)) != 0u || !fifo)) {
            say(i, "memory to memory in circular or direct mode (10.3.6)");
        }
        if (!memory_to_memory(i) && flow_controlled(i) && (c & (Cr::circ | Cr::dbm)) != 0u) {
            say(i, "the peripheral's flow control in circular mode (10.3.15)");
        }
        const uint32_t p = psize(i);
        const uint32_t m = fifo ? msize(i) : p;
        if (!fifo && Cr::psize.in(c) != Cr::msize.in(c)) {
            say(i, "two widths in direct mode (10.3.10)");
        }
        if (regs_.get(R::Par::reg, i) % p != 0u || regs_.get(R::M0ar::reg, i) % m != 0u ||
            ((c & Cr::dbm) != 0u && regs_.get(R::M1ar::reg, i) % m != 0u)) {
            say(i, "an address not aligned on its width (10.3.6)");
        }
        const uint32_t n = s.count;
        if (!flow_controlled(i) && m > p && n % (m / p) != 0u) {
            say(i, "a count table 48 refuses");
        }
        const uint32_t pburst = fifo ? beats(Cr::pburst.in(c)) : 1u;
        const uint32_t mburst = fifo ? beats(Cr::mburst.in(c)) : 1u;
        if ((c & (Cr::circ | Cr::dbm)) != 0u && (n * p % (mburst * m) != 0u || (pburst > 1u && n % (pburst * p) != 0u))) {
            say(i, "a circular count that breaks a port's burst rule (10.3.8)");
        }
        if (pburst > 1u && (pburst * p > fifo_bytes || (pburst * p == fifo_bytes && threshold(i) == 12u))) {
            say(i, "a peripheral burst the FIFO has no room for (10.3.12)");
        }
    }

    /// What the hardware writes into the two registers as EN is set.
    void force(uint8_t i) {
        uint32_t c = cr(i);
        if (memory_to_memory(i)) {
            c &= ~static_cast<uint32_t>(Cr::pfctrl);
            regs_.set(Fcr::reg, Fcr::dmdis, 1, i);
        }
        if ((c & Cr::pfctrl) != 0u) {
            c &= ~static_cast<uint32_t>(Cr::circ);
        } else if ((c & Cr::dbm) != 0u) {
            c |= Cr::circ;
        }
        if (direct(i)) {
            c &= ~(Cr::mburst | Cr::pburst | Cr::pincos | Cr::msize);
            c |= Cr::msize.of(Cr::psize.in(c));
        } else if ((c & Cr::pburst) != 0u) {
            c &= ~static_cast<uint32_t>(Cr::pincos);
        }
        regs_.put(Cr::reg, c, i);
    }

    void memory_address(uint8_t i, uint32_t offset, uint32_t value, bool on, bool second) {
        if (on && (cr(i) & Cr::dbm) == 0u) {
            say(i, "a memory address written under EN, with no double buffer (10.3.9)");
            return;
        }
        if (on && second == ((cr(i) & Cr::ct) != 0u)) {
            fail(i);   // the memory in use: TEIF, and the stream stops itself
            return;
        }
        regs_.software_write(offset, value, 4);
    }

    // ---- what an end does, one thing after the other ---------------------------------

    void soon(uint8_t i, What what, uint32_t value = 0) {
        Stream& s = stream_[i];
        const uint64_t from = s.later.empty() ? SimBus::now() : s.later.back().at;
        s.later.push_back({from + SimBus::draw(apart), what, value});
    }
    void happen(uint8_t i, const Later& l) {
        Stream& s = stream_[i];
        switch (l.what) {
            case What::count: s.count = static_cast<uint16_t>(s.count - 1u); break;
            case What::reload: s.count = s.whole; break;
            case What::swap: regs_.set(Cr::reg, Cr::ct, l.value, i); break;
            case What::flag: s.flags |= l.value; break;
            case What::disable:
                regs_.set(Cr::reg, Cr::en, 0, i);
                s.stopping = false;
                s.active = false;
                s.stale = s.count != 0u;
                tell(i, false);
                break;
        }
    }

    /// A bus error, or the wrong memory address written: the stream stops
    /// itself, what its FIFO holds lost.
    void fail(uint8_t i) {
        Stream& s = stream_[i];
        s.active = false;
        s.stopping = false;
        s.fifo.clear();
        for (Port& p : port_) {
            if (p.stream == i) {
                p = Port{};
            }
        }
        soon(i, What::disable);
        soon(i, What::flag, teif);
    }

    /// After an access: has a stop nothing left to wait for?
    void settle(uint8_t i) {
        Stream& s = stream_[i];
        if (!s.stopping || ending(i) || port_[memory].stream == i || port_[peripheral].stream == i) {
            return;
        }
        if (to_memory(i) && !s.fifo.empty()) {
            return;   // the flush is the memory port's
        }
        s.fifo.clear();   // towards a peripheral, what was loaded ahead is dropped
        soon(i, What::flag, tcif);
        soon(i, What::disable);
    }

    /// The last byte of a lap has reached its destination.
    void ended(uint8_t i) {
        Stream& s = stream_[i];
        if (!circular(i)) {
            s.active = false;
            s.stopping = false;
            soon(i, What::disable);
            soon(i, What::flag, tcif);
            return;
        }
        if ((cr(i) & Cr::dbm) != 0u) {
            s.second = !s.second;
            soon(i, What::swap, s.second ? 1u : 0u);
        }
        const bool reload_first = SimBus::draw(1) != 0u;
        if (reload_first) {
            soon(i, What::reload);
        }
        soon(i, What::flag, tcif);
        if (!reload_first) {
            soon(i, What::reload);
        }
        s.draining = false;
        lap(i);
    }

    // ---- the ports -------------------------------------------------------------------

    bool asked(uint8_t i) const {
        const Wire& w = wire(i);
        return memory_to_memory(i) || (w.level != nullptr && SimBus::asked(w.level, w.self, stream_[i].to_ask == 1u));
    }
    uint32_t peripheral_beats(uint8_t i) const {
        const uint32_t n = beats(Cr::pburst.in(cr(i)));
        return stream_[i].to_ask >= n ? n : 1u;
    }
    bool wants_peripheral(uint8_t i) const {
        const Stream& s = stream_[i];
        if (!s.active || s.to_ask == 0u) {
            return false;
        }
        const uint32_t bytes = peripheral_beats(i) * psize(i);
        return (to_memory(i) ? room(i) >= bytes : s.fifo.size() >= bytes) && asked(i);
    }

    /// The bytes the memory port moves next: a burst while there is a whole
    /// one, single beats for what a burst does not divide and for a flush.
    uint32_t memory_beats(uint8_t i) const {
        const Stream& s = stream_[i];
        const uint32_t n = beats(Cr::mburst.in(cr(i)));
        const uint32_t there = to_memory(i) ? static_cast<uint32_t>(s.fifo.size()) : s.to_move;
        return !s.stopping && there >= n * msize(i) ? n : 1u;
    }
    bool wants_memory(uint8_t i) const {
        const Stream& s = stream_[i];
        if (to_memory(i)) {
            const bool flush = s.stopping || (s.active && s.to_ask == 0u);
            // A short last access is the flush's alone, once nothing more can come.
            const bool last = s.stopping && s.fifo.size() < msize(i) && port_[peripheral].stream == i;
            return (s.active || s.stopping) && !s.fifo.empty() && !last && (direct(i) || s.draining || flush);
        }
        return s.active && s.to_move != 0u &&
               (direct(i) ? s.fifo.empty() : s.filling && room(i) >= memory_beats(i) * msize(i));
    }

    uint8_t best(uint8_t p) const {
        uint8_t found = none;
        for (uint8_t i = 0; i < R::stream_count; ++i) {
            if ((p == memory ? wants_memory(i) : wants_peripheral(i)) &&
                (found == none || Cr::pl.in(cr(i)) > Cr::pl.in(cr(found)))) {
                found = i;
            }
        }
        return found;
    }

    void peripheral_access(uint8_t i) {
        Stream& s = stream_[i];
        const uint32_t n = peripheral_beats(i);
        const uint8_t bytes = psize(i);
        count_burst(i, s.peripheral_at, n, bytes, s.accesses.peripheral_singles, s.accesses.peripheral_bursts);
        for (uint32_t k = 0; k < n && s.to_ask != 0u; ++k) {
            uint32_t value = 0;
            const bool last = s.to_ask == 1u;
            // Figures 33 and 34, note 1: only one controller's port reaches the memories.
            const bool there = reaches_memory_ || SimBus::mapped(reinterpret_cast<const void*>(s.peripheral_at));
            bool ok = there;
            if (to_memory(i)) {
                ok = ok && load(s.peripheral_at, bytes, last, value);
                for (uint8_t b = 0; b < bytes; ++b) {
                    s.fifo.push_back(static_cast<uint8_t>(value >> (8u * b)));
                }
            } else {
                for (uint8_t b = 0; b < bytes && !s.fifo.empty(); ++b) {
                    value |= static_cast<uint32_t>(s.fifo.front()) << (8u * b);
                    s.fifo.pop_front();
                }
                ok = ok && store(s.peripheral_at, bytes, last, value);
            }
            if (!ok) {
                fail(i);
                return;
            }
            ++s.items;
            --s.to_ask;
            if (!(to_memory(i) && direct(i))) {
                soon(i, What::count);
            }
            if ((cr(i) & Cr::pinc) != 0u) {
                s.peripheral_at += (cr(i) & Cr::pincos) != 0u ? 4u : bytes;
            }
            if (!to_memory(i)) {
                deliver(i, bytes);
            }
        }
        if (!memory_to_memory(i)) {
            const Wire& w = wire(i);
            if (w.served != nullptr) {
                w.served(w.self);
            }
            if (flow_controlled(i) && w.final != nullptr && w.final(w.self)) {
                last_signalled(i);
            }
        }
        if (to_memory(i) && s.fifo.size() >= threshold(i)) {
            s.draining = true;
        }
        if (!to_memory(i) && s.active && s.fifo.size() <= threshold(i)) {
            s.filling = true;
        }
    }

    /// 10.3.15: the peripheral was served its last item. What the FIFO holds
    /// still goes to memory; towards the peripheral it is dropped.
    void last_signalled(uint8_t i) {
        Stream& s = stream_[i];
        if (!s.active) {
            return;
        }
        s.to_ask = 0;
        if (!to_memory(i) || s.fifo.empty()) {
            s.fifo.clear();
            ended(i);
        }
    }

    void memory_access(uint8_t i) {
        Stream& s = stream_[i];
        if (s.active && !memory_to_memory(i) && s.to_ask != 0u && asked(i)) {
            const bool starved = to_memory(i) ? room(i) < psize(i) : s.fifo.empty();
            if (starved) {
                s.flags |= feif;   // a request that came first: it waits, and the flag tells (10.3.18)
            }
            if (to_memory(i) && direct(i) && (cr(i) & Cr::minc) == 0u) {
                s.flags |= dmeif;
            }
        }
        const uint32_t n = memory_beats(i);
        const uint8_t bytes = msize(i);
        count_burst(i, s.memory_at, n, bytes, s.accesses.memory_singles, s.accesses.memory_bursts);
        for (uint32_t k = 0; k < n; ++k) {
            uint32_t value = 0;
            if (to_memory(i)) {
                // Fewer bytes than MSIZE, a flush only: the memory is written
                // "with an undesired value" (10.3.12).
                const uint32_t good = std::min<uint32_t>(bytes, static_cast<uint32_t>(s.fifo.size()));
                for (uint8_t b = 0; b < bytes; ++b) {
                    uint8_t one = 0xA5;
                    if (b < good) {
                        one = s.fifo.front();
                        s.fifo.pop_front();
                    }
                    value |= static_cast<uint32_t>(one) << (8u * b);
                }
                if (fails_now(i) || !store(s.memory_at, bytes, false, value)) {
                    fail(i);
                    return;
                }
                if (direct(i)) {
                    soon(i, What::count);   // the last of a transfer's three operations (10.3.2)
                }
                advance_memory(i, bytes);
                deliver(i, good);
            } else {
                if (fails_now(i) || !load(s.memory_at, bytes, false, value)) {
                    fail(i);
                    return;
                }
                for (uint8_t b = 0; b < bytes; ++b) {
                    s.fifo.push_back(static_cast<uint8_t>(value >> (8u * b)));
                }
                s.to_move -= std::min<uint32_t>(s.to_move, bytes);
                advance_memory(i, bytes);
            }
        }
        if (to_memory(i)) {
            if (s.fifo.size() < static_cast<size_t>(beats(Cr::mburst.in(cr(i)))) * bytes) {
                s.draining = false;
            }
        } else if (s.to_move == 0u || room(i) < memory_beats(i) * bytes) {
            s.filling = false;
        }
    }
    bool fails_now(uint8_t i) {
        if (fails_in_[i] == 0u || --fails_in_[i] != 0u) {
            return false;
        }
        if (fail_counted_[i] && to_memory(i) && direct(i)) {
            soon(i, What::count);
        }
        return true;
    }
    void advance_memory(uint8_t i, uint8_t bytes) {
        if ((cr(i) & Cr::minc) != 0u) {
            stream_[i].memory_at += bytes;
        }
    }

    /// Bytes that have reached the destination: the half flag and the end.
    void deliver(uint8_t i, uint32_t bytes) {
        Stream& s = stream_[i];
        const uint32_t whole = static_cast<uint32_t>(s.whole) * psize(i);
        const uint32_t before = s.delivered;
        s.delivered += bytes;
        if (s.stopping) {
            return;
        }
        if (!flow_controlled(i) && 2u * before < whole && 2u * s.delivered >= whole) {
            soon(i, What::flag, htif);
        }
        const bool all = s.delivered >= whole || (flow_controlled(i) && s.to_ask == 0u && s.fifo.empty());
        if (all && s.active) {
            ended(i);
        }
    }

    void count_burst(uint8_t i, uintptr_t at, uint32_t n, uint8_t bytes, uint32_t& singles, uint32_t& bursts) {
        if (n == 1u) {
            ++singles;
            return;
        }
        ++bursts;
        if (at / 1024u != (at + n * bytes - 1u) / 1024u) {
            say(i, "a burst across a 1 Kbyte boundary (10.3.11)");
        }
    }

    static bool load(uintptr_t at, uint8_t bytes, bool last, uint32_t& value) {
        if (SimAddresses::reserved(at)) {
            return false;
        }
        const void* const from = reinterpret_cast<const void*>(at & ~static_cast<uintptr_t>(bytes - 1u));
        if (SimBus::mapped(from)) {
            value = SimBus::dma_read(from, bytes, last);
        } else {
            std::memcpy(&value, from, bytes);
        }
        return true;
    }
    static bool store(uintptr_t at, uint8_t bytes, bool last, uint32_t value) {
        if (SimAddresses::reserved(at)) {
            return false;
        }
        void* const to = reinterpret_cast<void*>(at & ~static_cast<uintptr_t>(bytes - 1u));
        if (SimBus::mapped(to)) {
            SimBus::dma_write(to, value, bytes, last);
        } else {
            std::memcpy(to, &value, bytes);
        }
        return true;
    }

    bool reaches_memory_;
    SimRegisters regs_;
    std::array<Stream, R::stream_count> stream_{};
    std::array<std::array<Wire, 8>, R::stream_count> wire_{};
    mutable std::array<Port, 2> port_{};
    std::array<uint32_t, R::stream_count> fails_in_{};   ///< fail_after(): accesses to the bad one, 0 for none
    std::array<bool, R::stream_count> fail_counted_{};
    uint64_t enabled_at_ = none_access;     ///< the last enable: the access, the instant and the stream
    uint64_t enabled_when_ = 0;
    uint8_t enabled_stream_ = 0;
    bool gate_ = false;
    SimDmaPace pace_{};
};

/// What an engine of the version raises an interrupt for: the three choices
/// of a family that lets a program poll.
enum class SimDmaV2Irq : uint8_t { completion, errors_only, none };

namespace sim_detail {
struct DmaV2Line {
    const SimDmaV2* dma = nullptr;
    uint8_t stream = 0;
    static bool raised(const void* self) {
        const DmaV2Line* const l = static_cast<const DmaV2Line*>(self);
        return l->dma->raised(l->stream);
    }
};
} // namespace sim_detail

/**
 * SimDmaV2Chip: a chip with two controllers of the version, the second one
 * alone moving memory to memory, every stream on a line of its own: 40 to 47
 * and 48 to 55.
 */
struct SimDmaV2Chip : SimChip {
    using DmaIrq = SimDmaV2Irq;
    static constexpr DmaIrq dma_irq_end = DmaIrq::completion;
    static constexpr DmaIrq dma_irq_error = DmaIrq::errors_only;
    template <typename Engine, typename Owner>
    static consteval bool engine_claimed() {
        if constexpr (Engine::present) {
            return dma_claim<DmaSlotId<Engine::controller, Engine::stream>, Owner>;
        } else {
            return true;
        }
    }
    template <typename Engine>
    static void arm_engine(volatile void* data, uint8_t, DmaPriority level, DmaIrq irq) {
        Engine::arm(data, level, irq);
    }

    template <uint8_t n>
    static SimDmaV2& model() {
        static_assert(n == 1u || n == 2u);
        if constexpr (n == 1u) {
            return dma1_;
        } else {
            return dma2_;
        }
    }

    // ---- DmaV2Chip ----------------------------------------------------------------

    template <uint8_t n>
    static constexpr bool dma_present() {
        return n == 1u || n == 2u;
    }
    template <uint8_t n>
    static DmaV2Regs::Block<SimWord>& dma_regs() {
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
        SimBus::idle();
        model<n>().reset();
    }
    template <uint8_t n>
    static constexpr uint8_t dma_irq(uint8_t s) {
        return static_cast<uint8_t>(40u + 8u * (n - 1u) + s);
    }
    template <uint8_t n>
    static constexpr bool dma_memory_to_memory() {
        return n == 2u;
    }
    static uint32_t dma_address(const volatile void* at) { return SimAddresses::give(at); }

    /// The machine at time zero, the controllers on its bus and its lines.
    static void reset(const SimPace& pace = {}, const SimDmaPace& dma = {}) {
        SimChip::reset(pace);
        SimAddresses::reset();
        join<1>(dma);
        join<2>(dma);
    }
    static void dma_pace(const SimDmaPace& pace) {
        dma1_.pace(pace);
        dma2_.pace(pace);
    }

private:
    template <uint8_t n>
    static void join(const SimDmaPace& pace) {
        SimDmaV2& m = model<n>();
        m.power_on(pace);
        SimBus::attach(m, &m.block, sizeof m.block);
        for (uint8_t s = 0; s < DmaV2Regs::stream_count; ++s) {
            sim_detail::DmaV2Line& line = lines_[(n - 1u) * DmaV2Regs::stream_count + s];
            line = {&m, s};
            SimBus::wire(dma_irq<n>(s), &sim_detail::DmaV2Line::raised, &line);
        }
    }

    static inline SimDmaV2 dma1_{"DMA1", false};
    static inline SimDmaV2 dma2_{"DMA2", true};
    static inline std::array<sim_detail::DmaV2Line, 2u * DmaV2Regs::stream_count> lines_{};
};

static_assert(DmaV2Chip<SimDmaV2Chip>);

} // namespace brio
