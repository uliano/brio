/*
 * sim_pio.hpp
 *
 * The RP2350's programmable I/O as a model on a PC: the three blocks, their
 * twelve state machines and a DMA beside them, running the same instruction
 * words as the chip (brio/rp2350/pio_program.hpp) on the wires of
 * brio/host/sim_pads.hpp. A program that is to judge or to disturb a wire
 * is itself judged here first, cycle by cycle, and against the models of
 * the peripherals it will meet.
 *
 *     brio::SimBus::reset();
 *     brio::SimPads::reset();
 *     ...                                   // the other models, attached here
 *     brio::SimPio::reset({.sys_hz = 150'000'000, .bus_hz = 64'000'000});   // last of them
 *     const auto at = brio::SimPioBlock<0>::add(program);
 *     brio::SimPioPads::function(2, 0);     // GPIO2 handed to PIO0
 *     brio::SimPioSm<0, 1>::init(program, *at, config);
 *     brio::SimPioSm<0, 1>::enable(true);
 *     brio::SimBus::advance(1000);          // cycles of the BUS, not of this block
 *
 * SimPioBlock<n> and SimPioSm<n, sm> carry the names and the meaning of
 * Pio<n> and PioSm<n, sm> (brio/rp2350/pio.hpp), so a program's user written
 * over the two types runs on both. A verb that is a register access on the
 * chip lets at least one cycle of clk_sys pass, as a bus access does.
 *
 * TWO CLOCKS. SimBus counts the cycles of another chip's core; the blocks
 * run on their own clk_sys, at SimPioPace::sys_hz against bus_hz, off by
 * `off_ppm` when the two crystals are to differ. The edges of clk_sys fall
 * where they fall between two cycles of the bus: an edge sees every change
 * the bus made up to that instant, and what a machine writes reaches the
 * other chip at the first of its cycles not earlier than the write.
 *
 * WHAT AN EDGE OF clk_sys DOES. Every machine whose divider gives it the
 * edge executes one instruction on the pins as the synchronizer shows them
 * and on the flags as the previous edge left them; then the outputs, the
 * flags and the synchronizer's flip-flops move together. So an input is two
 * edges old when a machine reads it (9.4 of the data sheet names the
 * synchronizer, 11.5.6.3 its two cycles), and one machine's flag is seen by
 * another on the next edge.
 *
 * THE PADS' DELAY is one figure, SimPioPace::pads_ps, on the outputs: what
 * a level written by a machine takes to be seen at the far end PLUS what
 * the far end's answer takes to come back, because a loop through a partner
 * always crosses both. The data sheet gives no figure for it;
 * `sim_pio_measured_pads_ps` is the one that makes a PIO SPI client fail
 * where it was measured to fail (docs/rp2040/spi.md, docs/rp2350/spi.md). At
 * its default of nothing a program's cycles are read off the wire as they
 * are.
 *
 * STRICT. What silicon would do in silence is a breach of the bus here
 * (SimBus::breaches()), and the model goes on: a machine enabled, or
 * running, over an address nothing was loaded at; a FIFO written when full
 * or read when empty; the processor at a FIFO a DMA channel serves; two
 * outputs that disagree on a wire (SimPads' own); an autopush or a PUSH with
 * the receive FIFO given up for registers, which the data sheet leaves
 * undefined.
 *
 * NOT HERE: the interrupt lines, the neighbour masks of CTRL, the errata.
 * Sections cited are the RP2350 data sheet's.
 */

#pragma once

#include <stddef.h>
#include <stdint.h>

#include <algorithm>
#include <array>
#include <deque>
#include <optional>
#include <stdexcept>
#include <string>
#include <utility>

#include "host/sim_bus.hpp"
#include "host/sim_pads.hpp"
#include "rp2350/pio_program.hpp"

namespace brio {

/// The pads and wires of a loop through the partner, in picoseconds: with
/// it a PIO SPI client whose answer leaves three to four of its cycles after
/// the clock's edge is exact at a half period of 46.7 ns and not at 40 ns
/// with clk_sys at 125 MHz, sometimes exact at 40 ns and never at 32 ns with
/// clk_sys at 150 MHz, which are the four things measured on silicon.
/// 13 ns agrees as well, 12 and 14.5 do not; and other wires have another
/// time, so a program's ceiling on the model is not a figure to rest on.
inline constexpr uint32_t sim_pio_measured_pads_ps = 14'000;

/// The two clocks, and the wires' delay.
struct SimPioPace {
    uint32_t sys_hz = 150'000'000;   ///< clk_sys of the block
    uint32_t bus_hz = 150'000'000;   ///< what one cycle of SimBus is
    int32_t off_ppm = 0;             ///< clk_sys's crystal against the bus's, parts per million
    uint32_t phase = 0;              ///< the first edge, in 1/256 of a bus cycle after SimPio::reset()
    uint32_t pads_ps = 0;            ///< the pads and wires, there and back
};

namespace sim_detail {

/// One FIFO of a machine. Its depth is 4, 8 when it took the other's half,
/// 0 when the other took its (11.5.3).
struct PioFifo {
    std::deque<uint32_t> words{};
    std::deque<uint64_t> since{};   ///< the clk_sys edge each word came in at
    uint8_t depth = pio_fifo_depth;

    // 11.7, SHIFTCTRL.FJOIN_RX: the joined-away FIFO "always reads as both
    // full and empty".
    bool full() const { return words.size() >= depth; }
    bool empty() const { return words.empty(); }
    void push(uint32_t word, uint64_t edge) {
        words.push_back(word);
        since.push_back(edge);
    }
    uint32_t pop() {
        const uint32_t word = words.front();
        words.pop_front();
        since.pop_front();
        return word;
    }
    void clear() {
        words.clear();
        since.clear();
    }
};

/// One state machine: its four configuration registers, decoded as they are
/// written, and its state.
struct PioMachine {
    // CLKDIV
    uint32_t div_int = 1;
    uint8_t div_frac = 0;
    uint32_t div_left = 1;
    uint32_t div_carry = 0;
    // EXECCTRL, SHIFTCTRL, PINCTRL as written
    uint32_t execctrl = 0;
    uint32_t shiftctrl = 0;
    uint32_t pinctrl = 0;
    PioSmConfig c{};
    bool put = false;                ///< FJOIN_RX_PUT
    bool get = false;                ///< FJOIN_RX_GET

    bool enabled = false;
    uint8_t pc = 0;
    uint32_t x = 0;
    uint32_t y = 0;
    uint32_t isr = 0;
    uint32_t osr = 0;
    uint8_t isr_count = 0;           ///< bits shifted in
    uint8_t osr_count = 32;          ///< bits shifted out: 32 is empty
    uint8_t delay = 0;
    bool irq_waits = false;          ///< an IRQ WAIT has raised its flag and waits for its fall
    bool in_waits = false;           ///< an IN has shifted and waits for room to push
    bool stalled = false;            ///< the program's instruction began on an earlier cycle
    bool forced_stalled = false;     ///< the forced one did
    std::optional<PioInstr> latched{};   ///< from OUT EXEC or MOV EXEC, for the next cycle
    std::optional<PioInstr> forced{};    ///< from SMx_INSTR
    // OUT_STICKY: the last OUT or SET write, held
    uint32_t sticky_mask = 0;
    uint32_t sticky_data = 0;
    bool sticky_dirs = false;

    PioFifo tx{};
    PioFifo rx{};
    std::array<uint32_t, 4> cell{};  ///< the receive FIFO as registers (PUT, GET)
    bool tx_served = false;          ///< a DMA channel feeds it
    bool rx_served = false;
    bool lost = false;               ///< its fetch of an unloaded address was told
};

struct PioBlock {
    std::array<PioInstr, pio_instruction_count> memory{};
    uint32_t loaded = 0;             ///< a bit per slot written
    uint32_t used = 0;               ///< the resource map of load() and unload()
    std::array<PioMachine, pio_sm_count> sm{};
    uint32_t out = 0;
    uint32_t oe = 0;
    uint8_t flags = 0;
    uint8_t raise = 0;               ///< this edge's
    uint8_t lower = 0;
    uint32_t bypass = 0;
    uint8_t gpio_base = 0;
    uint32_t debug = 0;              ///< FDEBUG
};

/// A block's two output registers, and the same from an instant on.
struct PioLevel {
    uint32_t out = 0;
    uint32_t oe = 0;
};
struct PioDrive {
    uint64_t due = 0;
    uint8_t block = 0;
    uint8_t base = 0;                ///< the block's GPIOBASE then
    PioLevel level{};

    bool drives(uint8_t gpio) const { return gpio >= base && gpio - base < 32 && ((level.oe >> (gpio - base)) & 1u) != 0u; }
    bool up(uint8_t gpio) const { return gpio >= base && gpio - base < 32 && ((level.out >> (gpio - base)) & 1u) != 0u; }
};

struct PioChannel {
    bool active = false;
    bool feeds = false;              ///< memory to a transmit FIFO; else a receive FIFO to memory
    bool stands = false;             ///< it reads one word over and over
    uint8_t block = 0;
    uint8_t sm = 0;
    const uint32_t* from = nullptr;
    uint32_t* to = nullptr;
    uint32_t left = 0;
    std::deque<std::pair<uint64_t, uint32_t>> flying{};   ///< the edge a word lands at, the word
};

} // namespace sim_detail

/// The three blocks, their clock and their DMA. One of each on the PC, as
/// on the chip; everything static.
struct SimPio {
    SimPio() = delete;

    static constexpr uint8_t gpio_count = 48;
    static constexpr uint8_t dma_channels = 16;

    /// The clk_sys cycles from a word's arrival in a receive FIFO to its
    /// leaving through a DMA channel, and from a transmit FIFO's room to the
    /// word that fills it: the request's edge, the arbiter, the address, the
    /// data. 12.6.4.2 gives the steps and no total; the figure bounds how
    /// late a word may be, not how many pass, which is one per cycle.
    static constexpr uint32_t dma_latency = 4;

    /// The blocks as reset leaves them, their wires on SimPads, their clock
    /// running from now on. Call it after SimBus::reset() and
    /// SimPads::reset() and after every other model is attached: an edge of
    /// clk_sys then sees what they did at the same instant, and what a
    /// machine wrote is on the wire before they look at it.
    static void reset(const SimPioPace& pace = {}) {
        for (Block& b : block_) {
            b = Block{};
        }
        for (Channel& ch : channel_) {
            ch = Channel{};
        }
        turn_ = 0;
        edges_ = 0;
        first_ = second_ = 0;
        used_pads_ = 0;
        owner_.fill(none);
        for (auto& row : fine_) {
            row = {};
        }
        soon_.clear();
        late_.clear();
        // Bus cycles per clk_sys cycle, 32 bits of fraction: over the 2^32
        // cycles a run may last the rounding is under a cycle.
        const double ratio = static_cast<double>(pace.bus_hz) / static_cast<double>(pace.sys_hz) /
                             (1.0 + static_cast<double>(pace.off_ppm) * 1e-6);
        period_ = static_cast<uint64_t>(ratio * 4294967296.0 + 0.5);
        delay_ = static_cast<uint64_t>(static_cast<double>(pace.pads_ps) * 1e-12 * static_cast<double>(pace.bus_hz) *
                                       4294967296.0);
        for (uint8_t b = 0; b < pio_block_count; ++b) {
            for (uint8_t gpio = 0; gpio < gpio_count; ++gpio) {
                signal_[b][gpio] = SimSignal{.name = "PIO"};
                SimPads::route(pad(gpio), static_cast<uint8_t>(6u + b), signal_[b][gpio]);
            }
        }
        edge_at_ = (SimBus::now() << 32) + (static_cast<uint64_t>(pace.phase) << 24);
        SimBus::attach(wires_, nullptr, 0, true);
        SimBus::attach(clock_);
    }

    /// Where the wires know GPIO `gpio`: ports 'N', 'O' and 'P', which no
    /// ST chip of the tree has.
    static constexpr SimPadName pad(uint8_t gpio) {
        return {static_cast<char>('N' + gpio / 16u), static_cast<uint8_t>(gpio % 16u)};
    }

    /// Edges of clk_sys since reset().
    static uint64_t edges() { return edges_; }
    /// Let `cycles` of clk_sys pass.
    static void run(uint64_t cycles) {
        const uint64_t until = edges_ + cycles;
        uint64_t turns = 0;
        while (edges_ < until) {
            SimBus::advance(1);
            if (++turns > (cycles + 1u) * 100'000u) {
                throw std::logic_error("SimPio: the clock does not run (reset() it after SimBus::reset())");
            }
        }
    }

    /// The model's insides, for a test that reads a register no bus shows.
    static const sim_detail::PioMachine& machine(uint8_t block, uint8_t sm) { return block_[block].sm[sm]; }

private:
    template <uint8_t n>
    friend struct SimPioBlock;
    template <uint8_t n, uint8_t sm>
    friend struct SimPioSm;
    template <uint8_t ch>
    friend struct SimPioDma;
    friend struct SimPioPads;

    using Fifo = sim_detail::PioFifo;
    using Machine = sim_detail::PioMachine;
    using Block = sim_detail::PioBlock;
    using Channel = sim_detail::PioChannel;

    static constexpr uint8_t none = 0xFFu;

    using Drive = sim_detail::PioDrive;
    using Level = sim_detail::PioLevel;

    /// Puts what the machines wrote on the wires of SimPads, each write at
    /// the first bus cycle not before it.
    struct Wires {
        uint32_t read(uint32_t, uint8_t) { return 0; }
        void write(uint32_t, uint32_t, uint8_t) {}
        uint64_t next() const { return late_.empty() ? SimBus::never : up(late_.front().due); }
        void run() {
            while (!late_.empty() && up(late_.front().due) <= SimBus::now()) {
                const Drive d = late_.front();
                late_.pop_front();
                show(d);
            }
        }
    };
    struct Clock {
        uint32_t read(uint32_t, uint8_t) { return 0; }
        void write(uint32_t, uint32_t, uint8_t) {}
        uint64_t next() const { return edge_at_ >> 32; }
        void run() {
            while ((edge_at_ >> 32) <= SimBus::now()) {
                edge();
                edge_at_ += period_;
                wires_.run();
            }
        }
    };

    static uint64_t up(uint64_t fine) { return (fine + 0xFFFF'FFFFu) >> 32; }

    /// The block's two output registers on their way to the pads.
    static void send(uint8_t n) {
        const Drive d{edge_at_ + delay_, n, block_[n].gpio_base, {block_[n].out, block_[n].oe}};
        soon_.push_back(d);
        late_.push_back(d);
    }
    static void show(const Drive& d) {
        for (uint8_t gpio = 0; gpio < gpio_count; ++gpio) {
            SimSignal& s = signal_[d.block][gpio];
            if (s.drives != d.drives(gpio) || s.level != d.up(gpio)) {
                SimPads::update(s, d.drives(gpio), d.up(gpio));
            }
        }
    }

    /// The pads' levels at this edge: what a block of this chip drives on
    /// the pad, to the edge; otherwise the wire's.
    static uint64_t sample() {
        while (!soon_.empty() && soon_.front().due <= edge_at_) {
            fine_[soon_.front().block] = soon_.front();
            soon_.pop_front();
        }
        uint64_t levels = 0;
        for (uint64_t left = used_pads_; left != 0u; left &= left - 1u) {
            const uint8_t gpio = static_cast<uint8_t>(__builtin_ctzll(left));
            bool up = false;
            const uint8_t o = owner_[gpio];
            if (o != none && fine_[o].drives(gpio)) {
                up = fine_[o].up(gpio);
            } else {
                up = SimPads::level(pad(gpio));
            }
            levels |= static_cast<uint64_t>(up) << gpio;
        }
        return levels;
    }

    /// One rising edge of clk_sys.
    static void edge() {
        const uint64_t raw = sample();
        // 11.5.6.3: "each GPIO input [has] a standard 2-flipflop
        // synchroniser. This adds two cycles of latency".
        const uint64_t synced = second_;
        for (uint8_t n = 0; n < pio_block_count; ++n) {
            Block& b = block_[n];
            const uint32_t pins = (static_cast<uint32_t>(synced >> b.gpio_base) & ~b.bypass) |
                                  (static_cast<uint32_t>(raw >> b.gpio_base) & b.bypass);
            Level writes{b.out, b.oe};
            for (uint8_t i = 0; i < pio_sm_count; ++i) {
                // 11.5.6.1: "the highest-numbered state machine's write
                // takes precedence": the last to write wins.
                cycle(n, i, pins, writes);
            }
            if (writes.out != b.out || writes.oe != b.oe) {
                b.out = writes.out;
                b.oe = writes.oe;
                send(n);
            }
        }
        for (Block& b : block_) {
            b.flags = static_cast<uint8_t>((b.flags & ~b.lower) | b.raise);
            b.raise = b.lower = 0;
        }
        second_ = first_;
        first_ = raw;
        serve();
        ++edges_;
    }

    /// 11.5.5: "The clock divider repeatedly counts down from n, and emits
    /// an enable pulse when it reaches 1"; it "maintains a running total of
    /// the fractional value from each division period, and every time this
    /// value wraps through 1, the integer divisor is increased by one for
    /// the next division period". It runs whether the machine is enabled or
    /// not.
    static bool pulse(Machine& m) {
        if (m.div_left > 1u) {
            --m.div_left;
            return false;
        }
        m.div_carry += m.div_frac;
        m.div_left = m.div_int + (m.div_carry >> 8);
        m.div_carry &= 0xFFu;
        return true;
    }

    /// One edge of clk_sys for one machine.
    static void cycle(uint8_t n, uint8_t i, uint32_t pins, Level& writes) {
        Machine& m = block_[n].sm[i];
        const bool enable = pulse(m);
        if (m.sticky_mask != 0u && m.c.out_sticky) {
            assert_pins(writes, m.sticky_dirs, m.sticky_mask, m.sticky_data);
        }
        if (m.forced) {
            // 11.5.7: the machine "immediately decodes and executes that
            // instruction, rather than the instruction it would have
            // fetched"; "delay cycles are ignored", and so is the divider.
            const PioInstr instr = *m.forced;
            jumped_ = false;
            if (execute(n, i, instr, pins, writes, m.forced_stalled)) {
                m.forced.reset();
                // Taken out of a stall by a jump or by an EXEC, the machine is
                // at the first cycle of another instruction, whose side-set is
                // yet to come (11.2.5).
                if (jumped_ || hands_over(instr)) {
                    m.stalled = false;
                }
            }
            return;
        }
        if (!m.enabled || !enable) {
            return;
        }
        if (m.delay != 0u) {
            --m.delay;
            refill(n, i);
            return;
        }
        if (m.latched) {
            const PioInstr instr = *m.latched;
            m.latched.reset();
            if (execute(n, i, instr, pins, writes, m.stalled)) {
                if (!hands_over(instr)) {
                    m.delay = delay_of(m, instr);
                }
            } else {
                m.latched = instr;
            }
            return;
        }
        const Block& b = block_[n];
        if (((b.loaded >> m.pc) & 1u) == 0u && !m.lost) {
            m.lost = true;
            SimBus::breach(name(n, i) + " runs address " + std::to_string(m.pc) + ", where nothing was loaded");
        }
        const PioInstr instr = b.memory[m.pc];
        const uint8_t from = m.pc;
        jumped_ = false;
        if (!execute(n, i, instr, pins, writes, m.stalled)) {
            return;
        }
        // 11.4.5, 11.4.10: a delay on the OUT EXEC or MOV EXEC itself is
        // ignored, the executee's holds.
        m.delay = hands_over(instr) ? uint8_t{0} : delay_of(m, instr);
        if (!jumped_) {
            // 11.5.2: a wrap costs no cycle, and a jump taken at the wrap's
            // top goes where it says.
            m.pc = from == m.c.wrap_top ? m.c.wrap_bottom : static_cast<uint8_t>((from + 1u) & 31u);
        }
    }

    static bool hands_over(PioInstr i) {
        const uint8_t to = static_cast<uint8_t>((i >> 5) & 7u);
        return (i >> 13) == 3u ? to == static_cast<uint8_t>(PioOut::exec)
                               : (i >> 13) == 5u && to == static_cast<uint8_t>(PioMovTo::exec);
    }
    static uint8_t delay_of(const Machine& m, PioInstr i) {
        return static_cast<uint8_t>((i >> 8) & ((1u << (5u - m.c.side.count)) - 1u));
    }

    static uint32_t ones(uint8_t count) { return count >= 32u ? 0xFFFF'FFFFu : (1u << count) - 1u; }
    static uint32_t turn_left(uint32_t v, uint8_t by) { return by == 0u ? v : (v << by) | (v >> (32u - by)); }

    static void assert_pins(Level& writes, bool dirs, uint32_t mask, uint32_t data) {
        uint32_t& word = dirs ? writes.oe : writes.out;
        word = (word & ~mask) | (data & mask);
    }
    /// 11.5.6: `count` bits from `base` on, "wrapping after GPIO31".
    static void drive(Machine& m, Level& writes, bool dirs, uint8_t base, uint8_t count, uint32_t data, bool keeps) {
        const uint32_t mask = turn_left(ones(count), base);
        const uint32_t turned = turn_left(data & ones(count), base);
        assert_pins(writes, dirs, mask, turned);
        if (keeps) {
            m.sticky_mask = mask;
            m.sticky_data = turned;
            m.sticky_dirs = dirs;
        }
    }

    /// 11.5.4.2, on a cycle that is no OUT's.
    static void refill(uint8_t n, uint8_t i) {
        Machine& m = block_[n].sm[i];
        if (m.c.autopull && m.osr_count >= m.c.pull_threshold && !m.tx.empty()) {
            m.osr = m.tx.pop();
            m.osr_count = 0;
        }
    }

    static bool push(uint8_t n, uint8_t i) {
        Machine& m = block_[n].sm[i];
        if (m.put || m.get) {
            SimBus::breach(name(n, i) + " pushes while its receive FIFO is registers (undefined, 11.4.6)");
        }
        if (m.rx.full()) {
            block_[n].debug |= 1u << i;   // FDEBUG.RXSTALL
            return false;
        }
        m.rx.push(m.isr, edges_);
        m.isr = 0;
        m.isr_count = 0;
        return true;
    }

    static uint8_t flag_block(uint8_t n, PioIrqScope scope) {
        return scope == PioIrqScope::prev   ? static_cast<uint8_t>((n + pio_block_count - 1u) % pio_block_count)
               : scope == PioIrqScope::next ? static_cast<uint8_t>((n + 1u) % pio_block_count)
                                            : n;
    }

    /// One instruction on this cycle; true when it completed, false when it
    /// stalls and is to be tried again. `stalled` says it began on an
    /// earlier cycle, and is kept for the next.
    static bool execute(uint8_t n, uint8_t i, PioInstr instr, uint32_t pins, Level& writes, bool& stalled) {
        Block& b = block_[n];
        Machine& m = b.sm[i];
        const uint8_t field = static_cast<uint8_t>((instr >> 5) & 7u);
        const uint8_t low = static_cast<uint8_t>(instr & 31u);
        const uint8_t bits = low == 0u ? uint8_t{32} : low;
        const uint32_t in_pins = turn_left(pins, static_cast<uint8_t>((32u - m.c.in_base) & 31u)) & ones(m.c.in_count);
        bool done = true;
        bool out = false;

        switch (instr >> 13) {
        case 0: {   // JMP, 11.4.2
            bool taken = false;
            switch (static_cast<PioJmp>(field)) {
            case PioJmp::always: taken = true; break;
            case PioJmp::x_zero: taken = m.x == 0u; break;
            case PioJmp::x_dec: taken = m.x-- != 0u; break;   // "always decrements"; the prior value decides
            case PioJmp::y_zero: taken = m.y == 0u; break;
            case PioJmp::y_dec: taken = m.y-- != 0u; break;
            case PioJmp::x_ne_y: taken = m.x != m.y; break;
            case PioJmp::pin: taken = ((pins >> m.c.jmp_pin) & 1u) != 0u; break;
            case PioJmp::osr_not_empty: taken = m.osr_count < m.c.pull_threshold; break;
            }
            if (taken) {
                m.pc = low;
                jumped_ = true;
            }
            break;
        }
        case 1: {   // WAIT, 11.4.3
            const bool polarity = (instr & 0x80u) != 0u;
            bool level = false;
            switch (static_cast<PioWaitOn>(field & 3u)) {
            case PioWaitOn::gpio: level = ((pins >> low) & 1u) != 0u; break;
            case PioWaitOn::pin: level = ((in_pins >> low) & 1u) != 0u; break;
            case PioWaitOn::jmppin: level = ((pins >> ((m.c.jmp_pin + (low & 3u)) & 31u)) & 1u) != 0u; break;
            case PioWaitOn::irq: {
                const auto [at, flag] = flag_of(n, i, low);
                level = ((block_[at].flags >> flag) & 1u) != 0u;
                if (polarity && level) {
                    block_[at].lower |= static_cast<uint8_t>(1u << flag);   // "cleared by the state machine upon the wait condition being met"
                }
                break;
            }
            }
            done = level == polarity;
            break;
        }
        case 2: {   // IN, 11.4.4 and 11.5.4.1
            if (!m.in_waits) {
                uint32_t data = 0;
                switch (static_cast<PioIn>(field)) {
                case PioIn::pins: data = in_pins; break;
                case PioIn::x: data = m.x; break;
                case PioIn::y: data = m.y; break;
                case PioIn::null: data = 0; break;
                case PioIn::isr: data = m.isr; break;
                case PioIn::osr: data = m.osr; break;
                default: undefined(n, i, instr); break;
                }
                data &= ones(bits);
                if (bits == 32u) {
                    m.isr = data;
                } else if (m.c.in_shift_right) {
                    m.isr = (m.isr >> bits) | (data << (32u - bits));
                } else {
                    m.isr = (m.isr << bits) | data;
                }
                m.isr_count = static_cast<uint8_t>(std::min(32u, static_cast<uint32_t>(m.isr_count) + bits));
            }
            m.in_waits = m.c.autopush && m.isr_count >= m.c.push_threshold && !push(n, i);
            done = !m.in_waits;
            break;
        }
        case 3: {   // OUT, 11.4.5 and 11.5.4.2
            out = true;
            if (m.c.autopull && m.osr_count >= m.c.pull_threshold) {
                // "it cannot fill an empty OSR and OUT it on the same cycle"
                if (m.tx.empty()) {
                    b.debug |= 1u << (24u + i);   // FDEBUG.TXSTALL
                }
                refill(n, i);
                done = false;
                break;
            }
            uint32_t data = 0;
            if (bits == 32u) {
                data = std::exchange(m.osr, 0u);
            } else if (m.c.out_shift_right) {
                data = m.osr & ones(bits);
                m.osr >>= bits;
            } else {
                data = m.osr >> (32u - bits);
                m.osr <<= bits;
            }
            m.osr_count = static_cast<uint8_t>(std::min(32u, static_cast<uint32_t>(m.osr_count) + bits));
            switch (static_cast<PioOut>(field)) {
            case PioOut::pins:
            case PioOut::pindirs:
                if (!m.c.inline_out_enable || ((data >> m.c.out_enable_bit) & 1u) != 0u) {
                    drive(m, writes, static_cast<PioOut>(field) == PioOut::pindirs, m.c.out_base, m.c.out_count, data, true);
                } else {
                    m.sticky_mask = 0;   // 11.7: "writes with an enable of 0 will deassert the latest pin write"
                }
                break;
            case PioOut::x: m.x = data; break;
            case PioOut::y: m.y = data; break;
            case PioOut::null: break;
            case PioOut::pc:
                m.pc = static_cast<uint8_t>(data & 31u);
                jumped_ = true;
                break;
            case PioOut::isr:
                m.isr = data;
                m.isr_count = bits;
                break;
            case PioOut::exec: m.latched = static_cast<PioInstr>(data); break;
            }
            refill(n, i);   // "capable of refilling the OSR simultaneously with shifting out the last of the shift data"
            break;
        }
        case 4: done = fifo(n, i, instr); break;
        case 5: {   // MOV, 11.4.10
            uint32_t data = 0;
            switch (static_cast<PioMovFrom>(low & 7u)) {
            case PioMovFrom::pins: data = in_pins; break;
            case PioMovFrom::x: data = m.x; break;
            case PioMovFrom::y: data = m.y; break;
            case PioMovFrom::null: data = 0; break;
            case PioMovFrom::status: data = status(n, i) ? 0xFFFF'FFFFu : 0u; break;
            case PioMovFrom::isr: data = m.isr; break;
            case PioMovFrom::osr: data = m.osr; break;
            default: undefined(n, i, instr); break;
            }
            switch (static_cast<PioMovOp>((low >> 3) & 3u)) {
            case PioMovOp::none: break;
            case PioMovOp::invert: data = ~data; break;
            case PioMovOp::reverse: data = mirror(data); break;
            default: undefined(n, i, instr); break;
            }
            switch (static_cast<PioMovTo>(field)) {
            case PioMovTo::pins: drive(m, writes, false, m.c.out_base, m.c.out_count, data, true); break;
            case PioMovTo::pindirs: drive(m, writes, true, m.c.out_base, m.c.out_count, data, true); break;
            case PioMovTo::x: m.x = data; break;
            case PioMovTo::y: m.y = data; break;
            case PioMovTo::exec: m.latched = static_cast<PioInstr>(data); break;
            case PioMovTo::pc:
                m.pc = static_cast<uint8_t>(data & 31u);
                jumped_ = true;
                break;
            case PioMovTo::isr:   // "Input shift counter is reset to 0 by this operation, i.e. empty"
                m.isr = data;
                m.isr_count = 0;
                break;
            case PioMovTo::osr:   // "Output shift counter is reset to 0 by this operation, i.e. full"
                m.osr = data;
                m.osr_count = 0;
                break;
            }
            break;
        }
        case 6: {   // IRQ, 11.4.11
            const auto [at, flag] = flag_of(n, i, low);
            const uint8_t mask = static_cast<uint8_t>(1u << flag);
            if ((instr & 0x40u) != 0u) {
                block_[at].lower |= mask;
            } else if (!m.irq_waits) {
                block_[at].raise |= mask;
                m.irq_waits = (instr & 0x20u) != 0u;
                done = !m.irq_waits;
            } else {
                m.irq_waits = (block_[at].flags & mask) != 0u;
                done = !m.irq_waits;
            }
            break;
        }
        default:   // SET, 11.4.12
            switch (static_cast<PioSetTo>(field)) {
            case PioSetTo::pins: drive(m, writes, false, m.c.set_base, m.c.set_count, low, true); break;
            case PioSetTo::pindirs: drive(m, writes, true, m.c.set_base, m.c.set_count, low, true); break;
            case PioSetTo::x: m.x = low; break;
            case PioSetTo::y: m.y = low; break;
            default: undefined(n, i, instr); break;
            }
            break;
        }
        // 11.2.5: the side-set "is not affected by stalls, and always takes
        // place on the first cycle of the attached instruction"; it beats
        // the machine's own OUT or SET (11.5.6.1).
        const PioSideSet& s = m.c.side;
        if (s.count != 0u && !stalled) {
            const uint8_t value = static_cast<uint8_t>(((instr >> 8) & 31u) >> (5u - s.count));
            const uint8_t width = s.data_bits();
            if (!s.optional || ((value >> width) & 1u) != 0u) {
                drive(m, writes, s.pindirs, m.c.sideset_base, width, value, false);
            }
        }
        if (!out) {
            refill(n, i);
        }
        stalled = !done;
        return done;
    }

    /// PUSH, PULL, PUT and GET (11.4.6 to 11.4.9).
    static bool fifo(uint8_t n, uint8_t i, PioInstr instr) {
        Block& b = block_[n];
        Machine& m = b.sm[i];
        const bool pulls = (instr & 0x80u) != 0u;
        const bool block = (instr & 0x20u) != 0u;
        if ((instr & 0x10u) != 0u) {
            const uint8_t entry = static_cast<uint8_t>(((instr & 8u) != 0u ? instr : m.y) & 3u);
            if (pulls ? !m.get : !m.put) {
                SimBus::breach(name(n, i) + (pulls ? " GETs without FJOIN_RX_GET" : " PUTs without FJOIN_RX_PUT"));
            }
            if (pulls) {
                m.osr = m.cell[entry];
                m.osr_count = 0;
            } else {
                m.cell[entry] = m.isr;
                m.isr = 0;
                m.isr_count = 0;
            }
            return true;
        }
        if (!pulls) {
            if ((instr & 0x40u) != 0u && m.isr_count < m.c.push_threshold) {
                return true;   // IFFULL
            }
            if (push(n, i)) {
                return true;
            }
            if (!block) {   // 11.4.6.2: the word is dropped and the ISR cleared all the same
                m.isr = 0;
                m.isr_count = 0;
            }
            return !block;
        }
        if ((instr & 0x40u) != 0u && m.osr_count < m.c.pull_threshold) {
            return true;   // IFEMPTY
        }
        if (m.c.autopull && m.osr_count == 0u) {
            return true;   // "a no-op when the OSR is full"
        }
        if (!m.tx.empty()) {
            m.osr = m.tx.pop();
            m.osr_count = 0;
            return true;
        }
        if (block) {
            b.debug |= 1u << (24u + i);   // FDEBUG.TXSTALL
            return false;
        }
        m.osr = m.x;   // "has the same effect as MOV OSR, X"
        m.osr_count = 0;
        return true;
    }

    struct Flag {
        uint8_t block;
        uint8_t flag;
    };
    static Flag flag_of(uint8_t n, uint8_t i, uint8_t index) {
        const PioIrqScope scope = static_cast<PioIrqScope>((index >> 3) & 3u);
        uint8_t flag = index & 7u;
        if (scope == PioIrqScope::relative) {   // "Bit 2 (the third LSB) is unaffected by this addition"
            flag = static_cast<uint8_t>((flag & 4u) | ((flag + i) & 3u));
        }
        return {flag_block(n, scope), flag};
    }

    /// EXECCTRL.STATUS_SEL and STATUS_N (11.7).
    static bool status(uint8_t n, uint8_t i) {
        const Machine& m = block_[n].sm[i];
        switch (m.c.status_select) {
        case PioStatus::tx_level: return m.tx.words.size() < m.c.status_n;
        case PioStatus::rx_level: return m.rx.words.size() < m.c.status_n;
        case PioStatus::irq_flag: break;
        }
        // Not the instructions' index modes: 0x08 is the previous block and
        // 0x10 the next.
        const uint8_t where = m.c.status_n & 0x18u;
        const uint8_t at = flag_block(n, where == static_cast<uint8_t>(PioStatusIrq::prev)   ? PioIrqScope::prev
                                         : where == static_cast<uint8_t>(PioStatusIrq::next) ? PioIrqScope::next
                                                                                             : PioIrqScope::here);
        return ((block_[at].flags >> (m.c.status_n & 7u)) & 1u) != 0u;
    }
    static uint32_t mirror(uint32_t v) {
        uint32_t r = 0;
        for (uint8_t i = 0; i < 32u; ++i) {
            r = (r << 1) | ((v >> i) & 1u);
        }
        return r;
    }

    /// The DMA at this edge: one word read and one written, at most, for
    /// all the channels together (12.6: "one read access and one write
    /// access ... every clock cycle"), a word landing dma_latency edges
    /// after its request.
    static void serve() {
        for (Channel& ch : channel_) {
            while (!ch.flying.empty() && ch.flying.front().first <= edges_) {
                block_[ch.block].sm[ch.sm].tx.push(ch.flying.front().second, edges_);
                ch.flying.pop_front();
            }
        }
        for (uint8_t k = 0; k < dma_channels; ++k) {
            const uint8_t at = static_cast<uint8_t>((turn_ + k) % dma_channels);
            Channel& ch = channel_[at];
            if (!ch.active || ch.left == 0u) {
                continue;
            }
            Machine& m = block_[ch.block].sm[ch.sm];
            if (ch.feeds) {
                if (m.tx.words.size() + ch.flying.size() >= m.tx.depth) {
                    continue;
                }
                ch.flying.emplace_back(edges_ + dma_latency, *ch.from);
                ch.from += ch.stands ? 0 : 1;
            } else {
                if (m.rx.empty() || edges_ < m.rx.since.front() + dma_latency) {
                    continue;
                }
                *ch.to++ = m.rx.pop();
            }
            --ch.left;
            turn_ = static_cast<uint8_t>(at + 1u);
            return;
        }
    }

    static std::string name(uint8_t n, uint8_t i) {
        return "PIO" + std::to_string(n) + " machine " + std::to_string(i);
    }
    static void undefined(uint8_t n, uint8_t i, PioInstr instr) {
        SimBus::breach(name(n, i) + " runs a reserved encoding, " + std::to_string(instr));
    }

    /// A register access: at least one edge of clk_sys passes.
    static void spend() { run(1); }

    static void decode_exec(Machine& m) {
        const uint32_t w = m.execctrl;
        m.c.side.optional = (w & pio_field::execctrl_side_en_bits) != 0u;
        m.c.side.pindirs = (w & pio_field::execctrl_side_pindir_bits) != 0u;
        m.c.jmp_pin = five(w, pio_field::execctrl_jmp_pin_lsb);
        m.c.out_enable_bit = five(w, pio_field::execctrl_out_en_sel_lsb);
        m.c.inline_out_enable = (w & pio_field::execctrl_inline_out_en_bits) != 0u;
        m.c.out_sticky = (w & pio_field::execctrl_out_sticky_bits) != 0u;
        m.c.wrap_top = five(w, pio_field::execctrl_wrap_top_lsb);
        m.c.wrap_bottom = five(w, pio_field::execctrl_wrap_bottom_lsb);
        m.c.status_select = static_cast<PioStatus>((w >> pio_field::execctrl_status_sel_lsb) & 3u);
        m.c.status_n = five(w, pio_field::execctrl_status_n_lsb);
    }
    static void decode_shift(Machine& m, uint32_t before) {
        const uint32_t w = m.shiftctrl;
        constexpr uint32_t joins = pio_field::shiftctrl_fjoin_rx_bits | pio_field::shiftctrl_fjoin_tx_bits |
                                   pio_field::shiftctrl_fjoin_rx_put_bits | pio_field::shiftctrl_fjoin_rx_get_bits;
        m.put = (w & pio_field::shiftctrl_fjoin_rx_put_bits) != 0u;
        m.get = (w & pio_field::shiftctrl_fjoin_rx_get_bits) != 0u;
        const bool rx = (w & pio_field::shiftctrl_fjoin_rx_bits) != 0u;
        const bool tx = (w & pio_field::shiftctrl_fjoin_tx_bits) != 0u;
        if (((w ^ before) & joins) != 0u) {   // "FIFOs are flushed when this bit is changed"
            m.tx.clear();
            m.rx.clear();
        }
        const uint8_t twice = 2u * pio_fifo_depth;
        m.tx.depth = rx ? uint8_t{0} : tx ? twice : pio_fifo_depth;
        m.rx.depth = tx || m.put || m.get ? uint8_t{0} : rx ? twice : pio_fifo_depth;
        m.c.pull_threshold = whole(five(w, pio_field::shiftctrl_pull_thresh_lsb));
        m.c.push_threshold = whole(five(w, pio_field::shiftctrl_push_thresh_lsb));
        m.c.out_shift_right = (w & pio_field::shiftctrl_out_shiftdir_bits) != 0u;
        m.c.in_shift_right = (w & pio_field::shiftctrl_in_shiftdir_bits) != 0u;
        m.c.autopull = (w & pio_field::shiftctrl_autopull_bits) != 0u;
        m.c.autopush = (w & pio_field::shiftctrl_autopush_bits) != 0u;
        m.c.in_count = whole(five(w, pio_field::shiftctrl_in_count_lsb));
        if (m.c.autopush && (m.put || m.get)) {
            SimBus::breach("autopush with FJOIN_RX_PUT or FJOIN_RX_GET (undefined, 11.5.4.1)");
        }
    }
    static void decode_pins(Machine& m) {
        const uint32_t w = m.pinctrl;
        m.c.side.count = static_cast<uint8_t>((w >> pio_field::pinctrl_sideset_count_lsb) & 7u);
        m.c.set_count = static_cast<uint8_t>((w >> pio_field::pinctrl_set_count_lsb) & 7u);
        m.c.out_count = static_cast<uint8_t>((w >> pio_field::pinctrl_out_count_lsb) & 63u);
        m.c.in_base = five(w, pio_field::pinctrl_in_base_lsb);
        m.c.sideset_base = five(w, pio_field::pinctrl_sideset_base_lsb);
        m.c.set_base = five(w, pio_field::pinctrl_set_base_lsb);
        m.c.out_base = five(w, pio_field::pinctrl_out_base_lsb);
    }
    static uint8_t five(uint32_t word, uint8_t lsb) { return static_cast<uint8_t>((word >> lsb) & 31u); }
    static uint8_t whole(uint8_t field) { return field == 0u ? uint8_t{32} : field; }   // "a value of 0 is 32"

    static inline std::array<Block, pio_block_count> block_{};
    static inline std::array<Channel, dma_channels> channel_{};
    static inline uint8_t turn_ = 0;
    static inline std::array<std::array<SimSignal, gpio_count>, pio_block_count> signal_{};
    static inline std::array<uint8_t, gpio_count> owner_{};
    static inline uint64_t used_pads_ = 0;
    static inline std::array<Drive, pio_block_count> fine_{};
    static inline std::deque<Drive> soon_{};   ///< for the machines' own view of the pads
    static inline std::deque<Drive> late_{};   ///< for the wires
    static inline uint64_t first_ = 0;         ///< the synchronizers' flip-flops
    static inline uint64_t second_ = 0;
    static inline uint64_t period_ = 0;        ///< clk_sys in bus cycles, 32 bits of fraction
    static inline uint64_t delay_ = 0;
    static inline uint64_t edge_at_ = 0;       ///< the next edge
    static inline uint64_t edges_ = 0;
    static inline bool jumped_ = false;
    static inline Wires wires_{};
    static inline Clock clock_{};
};

/// The chip's pads as a program's user sees them: handed to a block, or
/// held by hand. Every one is high impedance and unread until asked.
struct SimPioPads {
    SimPioPads() = delete;

    /// The pad an input and, when block `block` drives it, its output.
    static void function(uint8_t gpio, uint8_t block, SimPull pull = SimPull::none) {
        SimPio::spend();
        SimPio::owner_[gpio] = block;
        SimPio::used_pads_ |= uint64_t{1} << gpio;
        SimPads::configure(SimPio::pad(gpio), SimPadMode::function, pull, false, static_cast<uint8_t>(6u + block));
    }
    /// The pad an output of the processor's, at a level.
    static void drive(uint8_t gpio, bool level) {
        SimPio::spend();
        SimPio::owner_[gpio] = SimPio::none;
        SimPio::used_pads_ |= uint64_t{1} << gpio;
        SimPads::output_level(SimPio::pad(gpio), level);
        SimPads::configure(SimPio::pad(gpio), SimPadMode::output, SimPull::none, false, 0);
    }
    /// The pad an input, pulled or not.
    static void input(uint8_t gpio, SimPull pull = SimPull::none) {
        SimPio::spend();
        SimPio::owner_[gpio] = SimPio::none;
        SimPio::used_pads_ |= uint64_t{1} << gpio;
        SimPads::configure(SimPio::pad(gpio), SimPadMode::input, pull, false, 0);
    }
    static bool read(uint8_t gpio) {
        SimPio::spend();
        return ((SimPio::used_pads_ >> gpio) & 1u) != 0u && SimPads::level(SimPio::pad(gpio));
    }
};

/// One block, with the names of brio/rp2350/pio.hpp's Pio<n>.
template <uint8_t n>
struct SimPioBlock {
    static_assert(n < pio_block_count, "the RP2350 has PIO0, PIO1 and PIO2");
    SimPioBlock() = delete;

    static constexpr uint8_t index = n;
    static constexpr uint8_t gpio_window = 32;

    static bool reset() {
        SimPio::spend();
        me() = sim_detail::PioBlock{};
        SimPio::send(n);                 // no output enabled: the wires are let go of
        return true;
    }
    static uint8_t gpio_base() { return me().gpio_base; }
    static bool gpio_base(uint8_t base) {
        if (base != 0u && base != 16u) {
            return false;
        }
        SimPio::spend();
        me().gpio_base = base;
        SimPio::send(n);                 // the outputs move with the window
        return true;
    }
    static std::optional<uint8_t> pin_index(uint8_t gpio) {
        const uint8_t b = gpio_base();
        if (gpio >= SimPio::gpio_count || gpio < b || gpio >= b + gpio_window) {
            return {};
        }
        return static_cast<uint8_t>(gpio - b);
    }

    template <uint8_t N>
    static bool load(const PioProgram<N>& program, uint8_t offset) {
        if (!program.valid() || offset + N > pio_instruction_count || (me().used & slots(offset, N)) != 0u) {
            return false;
        }
        for (uint8_t i = 0; i < N; ++i) {
            SimPio::spend();
            me().memory[offset + i] = pio_relocate(program.code[i], offset);
        }
        me().used |= slots(offset, N);
        me().loaded |= slots(offset, N);
        return true;
    }
    template <uint8_t N>
    static std::optional<uint8_t> place(const PioProgram<N>&) {
        for (uint8_t offset = 0; offset + N <= pio_instruction_count; ++offset) {
            if ((me().used & slots(offset, N)) == 0u) {
                return offset;
            }
        }
        return {};
    }
    template <uint8_t N>
    static std::optional<uint8_t> add(const PioProgram<N>& program) {
        const auto at = place(program);
        if (!at || !load(program, *at)) {
            return {};
        }
        return at;
    }
    static void unload(uint8_t offset, uint8_t length) {
        me().used &= ~slots(offset, length);
        me().loaded &= ~slots(offset, length);
    }
    static uint32_t used_slots() { return me().used; }

    static void enable(uint8_t mask) {
        SimPio::spend();
        for (uint8_t i = 0; i < pio_sm_count; ++i) {
            sim_detail::PioMachine& m = me().sm[i];
            if (((mask >> i) & 1u) == 0u || m.enabled) {
                continue;
            }
            m.enabled = true;
            m.lost = false;
            const uint32_t span = m.c.wrap_top >= m.c.wrap_bottom
                                      ? slots(m.c.wrap_bottom, static_cast<uint8_t>(m.c.wrap_top - m.c.wrap_bottom + 1u))
                                      : 0u;
            if ((me().loaded & span) != span || ((me().loaded >> m.pc) & 1u) == 0u) {
                SimBus::breach(SimPio::name(n, i) + " enabled with its program not loaded");
            }
        }
    }
    static void disable(uint8_t mask) {
        SimPio::spend();
        for (uint8_t i = 0; i < pio_sm_count; ++i) {
            if (((mask >> i) & 1u) != 0u) {
                me().sm[i].enabled = false;
            }
        }
    }
    static uint8_t enabled() {
        SimPio::spend();
        uint8_t mask = 0;
        for (uint8_t i = 0; i < pio_sm_count; ++i) {
            mask = static_cast<uint8_t>(mask | (me().sm[i].enabled ? 1u << i : 0u));
        }
        return mask;
    }
    /// 11.7, CTRL.SM_RESTART: the counters, the ISR, the delay, the wait on
    /// a flag, a stalled forced or executed instruction, a sticky write; the
    /// OSR, X, Y, the program counter and the FIFOs stay.
    static void restart(uint8_t mask) {
        SimPio::spend();
        for (uint8_t i = 0; i < pio_sm_count; ++i) {
            if (((mask >> i) & 1u) == 0u) {
                continue;
            }
            sim_detail::PioMachine& m = me().sm[i];
            m.isr = 0;
            m.isr_count = 0;
            m.osr_count = 32;
            m.delay = 0;
            m.irq_waits = false;
            m.in_waits = false;
            m.stalled = false;
            m.forced_stalled = false;
            m.latched.reset();
            m.forced.reset();
            m.sticky_mask = 0;
        }
    }
    static void restart_clocks(uint8_t mask) {
        SimPio::spend();
        for (uint8_t i = 0; i < pio_sm_count; ++i) {
            if (((mask >> i) & 1u) != 0u) {
                me().sm[i].div_left = me().sm[i].div_int;
                me().sm[i].div_carry = 0;
            }
        }
    }

    static uint32_t fifo_status() {
        SimPio::spend();
        uint32_t w = 0;
        for (uint8_t i = 0; i < pio_sm_count; ++i) {
            const sim_detail::PioMachine& m = me().sm[i];
            w |= (m.rx.full() ? 1u : 0u) << i | (m.rx.empty() ? 1u : 0u) << (8u + i) |
                 (m.tx.full() ? 1u : 0u) << (16u + i) | (m.tx.empty() ? 1u : 0u) << (24u + i);
        }
        return w;
    }
    static uint32_t fifo_debug() {
        SimPio::spend();
        return me().debug;
    }
    static void clear_fifo_debug(uint32_t mask) {
        SimPio::spend();
        me().debug &= ~mask;
    }
    static uint32_t fifo_levels() {
        SimPio::spend();
        uint32_t w = 0;
        for (uint8_t i = 0; i < pio_sm_count; ++i) {
            w |= static_cast<uint32_t>(me().sm[i].tx.words.size()) << (8u * i);
            w |= static_cast<uint32_t>(me().sm[i].rx.words.size()) << (8u * i + 4u);
        }
        return w;
    }
    static uint32_t pad_out() { return me().out; }
    static uint32_t pad_oe() { return me().oe; }
    static void sync_bypass(uint32_t mask) {
        SimPio::spend();
        me().bypass = mask;
    }

    static uint8_t flags() {
        SimPio::spend();
        return me().flags;
    }
    static bool flag(uint8_t f) { return (flags() & (1u << (f & 7u))) != 0u; }
    static void clear_flags(uint8_t mask) {
        SimPio::spend();
        me().flags = static_cast<uint8_t>(me().flags & ~mask);
    }
    static void raise_flags(uint8_t mask) {
        SimPio::spend();
        me().flags |= mask;
    }

private:
    template <uint8_t, uint8_t>
    friend struct SimPioSm;

    static sim_detail::PioBlock& me() { return SimPio::block_[n]; }
    static uint32_t slots(uint8_t offset, uint8_t length) {
        return static_cast<uint32_t>(((1ULL << length) - 1u) << offset);
    }
};

/// One machine, with the names of brio/rp2350/pio.hpp's PioSm<n, sm>.
template <uint8_t n, uint8_t sm>
struct SimPioSm {
    static_assert(sm < pio_sm_count, "a PIO block has four state machines, 0..3");
    SimPioSm() = delete;

    using Block = SimPioBlock<n>;
    static constexpr uint8_t block = n;
    static constexpr uint8_t index = sm;
    static constexpr uint8_t bit = static_cast<uint8_t>(1u << sm);

    static bool configure(const PioSmConfig& c) {
        if (!pio_sm_config_valid(c)) {
            return false;
        }
        Block::disable(bit);
        clock(c.clock);
        execctrl(pio_execctrl_of(c));
        shiftctrl(pio_shiftctrl_of(c));
        pinctrl(pio_pinctrl_of(c));
        return true;
    }
    template <uint8_t N>
    static bool init(const PioProgram<N>& program, uint8_t offset, PioSmConfig c) {
        c.wrap_bottom = static_cast<uint8_t>(offset + program.wrap_bottom);
        c.wrap_top = static_cast<uint8_t>(offset + program.wrap_top);
        c.side = program.side;
        if (!configure(c)) {
            return false;
        }
        Block::restart(bit);
        Block::restart_clocks(bit);
        drain_tx();
        drain_rx();
        return exec(pio_jmp(PioJmp::always, offset));
    }
    static void enable(bool on) {
        if (on) { Block::enable(bit); } else { Block::disable(bit); }
    }
    static bool enabled() { return (Block::enabled() & bit) != 0u; }
    static void restart() { Block::restart(bit); }
    static void clock(PioClockDiv d) {
        SimPio::spend();
        me().div_int = d.integer == 0u ? 65536u : d.integer;
        me().div_frac = d.frac;
    }

    static bool exec(PioInstr i) {
        if (exec_stalled()) {
            return false;
        }
        SimPio::spend();
        me().forced = i;
        return true;
    }
    static bool exec_wait(PioInstr i, uint32_t spins = 100'000u) {
        if (!exec(i)) {
            return false;
        }
        while (exec_stalled() && spins-- != 0u) {
        }
        return !exec_stalled();
    }
    static bool exec_stalled() {
        SimPio::spend();
        return me().forced.has_value();
    }
    static uint8_t address() {
        SimPio::spend();
        return me().pc;
    }

    static void pin_directions(uint8_t base, uint8_t count, bool output) {
        set_range(base, count, PioSetTo::pindirs, output ? 0x1Fu : 0u);
    }
    static void pin_levels(uint8_t base, uint8_t count, bool high) {
        set_range(base, count, PioSetTo::pins, high ? 0x1Fu : 0u);
    }

    static bool tx_full() { return (Block::fifo_status() & (1u << (16u + sm))) != 0u; }
    static bool tx_empty() { return (Block::fifo_status() & (1u << (24u + sm))) != 0u; }
    static bool rx_full() { return (Block::fifo_status() & (1u << sm)) != 0u; }
    static bool rx_empty() { return (Block::fifo_status() & (1u << (8u + sm))) != 0u; }
    static uint8_t tx_level() { return static_cast<uint8_t>((Block::fifo_levels() >> (8u * sm)) & 0xFu); }
    static uint8_t rx_level() { return static_cast<uint8_t>((Block::fifo_levels() >> (8u * sm + 4u)) & 0xFu); }
    static void push(uint32_t word) {
        SimPio::spend();
        if (me().tx_served) {
            SimBus::breach(SimPio::name(n, sm) + ": the processor writes a FIFO a DMA channel feeds");
        }
        if (me().tx.full()) {
            Block::me().debug |= 1u << (16u + sm);   // TXOVER, the word lost
            SimBus::breach(SimPio::name(n, sm) + ": its transmit FIFO written when full");
            return;
        }
        me().tx.push(word, SimPio::edges_);
    }
    static uint32_t pop() {
        SimPio::spend();
        if (me().rx_served) {
            SimBus::breach(SimPio::name(n, sm) + ": the processor reads a FIFO a DMA channel empties");
        }
        if (me().rx.empty()) {
            Block::me().debug |= 1u << (8u + sm);   // RXUNDER
            SimBus::breach(SimPio::name(n, sm) + ": its receive FIFO read when empty");
            return 0;
        }
        return me().rx.pop();
    }
    static bool push_wait(uint32_t word, uint32_t spins = 1'000'000u) {
        while (tx_full()) {
            if (spins-- == 0u) {
                return false;
            }
        }
        push(word);
        return true;
    }
    static std::optional<uint32_t> pop_wait(uint32_t spins = 1'000'000u) {
        while (rx_empty()) {
            if (spins-- == 0u) {
                return {};
            }
        }
        return pop();
    }
    static void drain_rx() {
        while (!rx_empty()) {
            (void)pop();
        }
    }
    static void drain_tx() {
        const bool was = enabled();
        Block::disable(bit);
        const PioInstr eat = me().c.autopull ? pio_out(PioOut::null, 32) : pio_pull(false, false);
        for (uint8_t spins = 0; !tx_empty() && spins < 64u; ++spins) {
            (void)exec_wait(eat, 1000);
        }
        if (was) {
            Block::enable(bit);
        }
    }
    static bool tx_stalled() { return (Block::fifo_debug() & (1u << (24u + sm))) != 0u; }
    static bool tx_overflowed() { return (Block::fifo_debug() & (1u << (16u + sm))) != 0u; }
    static bool rx_underflowed() { return (Block::fifo_debug() & (1u << (8u + sm))) != 0u; }
    static bool rx_stalled() { return (Block::fifo_debug() & (1u << sm)) != 0u; }
    static void clear_fifo_debug() {
        Block::clear_fifo_debug((1u << (24u + sm)) | (1u << (16u + sm)) | (1u << (8u + sm)) | (1u << sm));
    }

    /// The receive FIFO's cells as the system reaches them (11.4.8,
    /// 11.4.9): read under FJOIN_RX_PUT, written under FJOIN_RX_GET.
    static uint32_t cell(uint8_t entry) {
        SimPio::spend();
        if (!me().put || me().get) {
            SimBus::breach(SimPio::name(n, sm) + ": a cell read without FJOIN_RX_PUT alone");
        }
        return me().cell[entry & 3u];
    }
    static void cell(uint8_t entry, uint32_t word) {
        SimPio::spend();
        if (me().put || !me().get) {
            SimBus::breach(SimPio::name(n, sm) + ": a cell written without FJOIN_RX_GET alone");
        }
        me().cell[entry & 3u] = word;
    }

private:
    static sim_detail::PioMachine& me() { return SimPio::block_[n].sm[sm]; }
    static void execctrl(uint32_t word) {
        SimPio::spend();
        me().execctrl = word;
        SimPio::decode_exec(me());
    }
    static void shiftctrl(uint32_t word) {
        SimPio::spend();
        const uint32_t before = std::exchange(me().shiftctrl, word);
        SimPio::decode_shift(me(), before);
    }
    static void pinctrl(uint32_t word) {
        SimPio::spend();
        me().pinctrl = word;
        SimPio::decode_pins(me());
    }
    static void set_range(uint8_t base, uint8_t count, PioSetTo what, uint8_t value) {
        const uint32_t saved = me().pinctrl;
        while (count > 0u) {
            const uint8_t now = count > 5u ? uint8_t{5} : count;
            pinctrl((static_cast<uint32_t>(now) << pio_field::pinctrl_set_count_lsb) |
                    (static_cast<uint32_t>(base & 31u) << pio_field::pinctrl_set_base_lsb));
            (void)exec_wait(pio_set(what, value));
            base = static_cast<uint8_t>(base + now);
            count = static_cast<uint8_t>(count - now);
        }
        pinctrl(saved);
    }
};

/// One DMA channel, words of 32 bits between memory and one machine's
/// FIFO, paced by its request (12.6.4.1).
template <uint8_t ch>
struct SimPioDma {
    static_assert(ch < SimPio::dma_channels, "the RP2350 has sixteen DMA channels");
    SimPioDma() = delete;

    template <typename Sm>
    static void feed(const uint32_t* from, uint32_t words) {
        begin<Sm>(true, words);
        me().from = from;
    }
    /// The one word at `from`, `words` times: a read address that does not
    /// step (12.6.2.1).
    template <typename Sm>
    static void repeat(const uint32_t* from, uint32_t words) {
        feed<Sm>(from, words);
        me().stands = true;
    }
    template <typename Sm>
    static void collect(uint32_t* to, uint32_t words) {
        begin<Sm>(false, words);
        me().to = to;
    }
    /// Words still to move.
    static uint32_t left() {
        SimPio::spend();
        return me().left + static_cast<uint32_t>(me().flying.size());
    }
    static void stop() {
        SimPio::spend();
        if (me().active) {
            sim_detail::PioMachine& m = SimPio::block_[me().block].sm[me().sm];
            (me().feeds ? m.tx_served : m.rx_served) = false;
        }
        me() = sim_detail::PioChannel{};
    }

private:
    static sim_detail::PioChannel& me() { return SimPio::channel_[ch]; }
    template <typename Sm>
    static void begin(bool feeds, uint32_t words) {
        stop();
        sim_detail::PioMachine& m = SimPio::block_[Sm::block].sm[Sm::index];
        bool& served = feeds ? m.tx_served : m.rx_served;
        if (served) {
            SimBus::breach("two DMA channels on one request (12.6.4.2 forbids it)");
        }
        served = true;
        me().active = true;
        me().feeds = feeds;
        me().block = Sm::block;
        me().sm = Sm::index;
        me().left = words;
    }
};

} // namespace brio
