/*
 * sim_fmc_v1.hpp
 *
 * ST's flexible memory controller, versions 1 and 2, made of RAM: the block
 * brio/st/fmc_v1.hpp drives, with its registers, its refresh timer, its
 * command register and its windows, and a memory chip behind each SDRAM bank
 * that has one (brio/host/sim_sdram.hpp). Beside it SimFmc, the chip's table
 * that puts the driver on it.
 *
 *     using Table = brio::SimFmc<brio::FmcV1Regs>;
 *     using Sdram = brio::FmcV1Sdram<Table, 2>;
 *     static brio::SimSdram chip{};
 *     Table::reset_machine({.access = 2}, 180'000'000, nullptr, &chip);
 *     Sdram::initialize(clock, geometry, timing, boot);         // the driver, unchanged
 *     Table::store(0xD000'0000, 0x1234, 2);                     // a program's access
 *
 * Written from RM0090 Rev 22 chapter 37 and, for version 2, RM0386 Rev 6
 * chapter 12; section numbers below are RM0090's. Where the manual does not
 * say when a thing happens it happens late.
 *
 * TIME. The bus counts cycles of HCLK, and the memory clock is HCLK over two or
 * three (SDCR1's SDCLK); every command goes out on an edge of it. An access
 * waits for what is ahead of it, a command or a refresh; opens the row if it
 * is not the open one of its internal bank, closing that one first (TWR after a
 * write, TRP, TRCD); then takes CAS + 1 cycles and RPIPE's of HCLK for a read, one
 * for a write, and a cycle more for each further beat of a word wider than the
 * memory (37.7.3). A command holds BUSY for its own delay: TRP, NRFS + 1 times
 * TRC, TMRD, TRAS after a self-refresh, TXSR on the way out of it. The refresh
 * timer counts COUNT cycles of the memory clock from each write of SDRTR and
 * from each pulse; a refresh closes every row and takes TRC; a pulse that comes
 * with the one before it still waiting sets RE.
 *
 * Table::load() and store() are a program's accesses: the core stands still
 * until the memory has answered. beside_load() and beside_store() are another
 * bus master's.
 *
 * WHAT IT REPORTS as a breach, beside what the registers' description forbids
 * (brio/host/sim_registers.hpp) and what the memory does (sim_sdram.hpp):
 *   - a register written with the clock gate closed, or a window touched with it
 *     closed;
 *   - an SDRAM bank touched before the memory behind it is initialized, which
 *     stops the machine (ES0206 2.3.3); touched past what its configuration
 *     says it holds, or written while protected: a bus error (37.3);
 *   - SDCMR written while BUSY, with no target bank, with a reserved code, or
 *     with the memory clock off; in version 2, a PALL or an auto-refresh sent to
 *     one of two memories (RM0386 12.8.5);
 *   - a reserved code in SDCRx, BCRx or BTRx; SDCLK or RPIPE written in SDCR2,
 *     where they are read-only;
 *   - RBURST, RPIPE or SDCLK changed with a row open, so with no PALL ahead
 *     (37.7.5's note);
 *   - COUNT below 41, or equal to TWR + TRP + TRC + TRCD + 4 (37.7.5);
 *   - the write FIFO of version 2 turned off (ES0321 Rev 14 2.3.4);
 *   - an access to a static bank: nothing is modelled behind one.
 *
 * WHAT IT DOES NOT DO: the read FIFO, so a sequential read costs what any
 * read of an open row does; the write FIFO, so a store holds the core until it
 * is in the memory; the NAND and PC Card banks, whose registers only store.
 */

#pragma once

#include <stddef.h>
#include <stdint.h>

#include <algorithm>
#include <array>
#include <string>

#include "host/sim_bus.hpp"
#include "host/sim_chip.hpp"
#include "host/sim_registers.hpp"
#include "host/sim_sdram.hpp"
#include "st/fmc_v1.hpp"

namespace brio {

template <typename R>
class SimFmcV1 {
public:
    using Regs = R;
    using Bcr1 = typename Regs::Bcr1;
    using Bcr = typename Regs::Bcr;
    using Btr = typename Regs::Btr;
    using Bwtr = typename Regs::Bwtr;
    using Sdcr = typename Regs::Sdcr;
    using Sdtr = typename Regs::Sdtr;
    using Sdcmr = typename Regs::Sdcmr;
    using Sdrtr = typename Regs::Sdrtr;
    using Sdsr = typename Regs::Sdsr;

    SimFmcV1() : regs_(Regs::block, "FMC") {}
    SimFmcV1(const SimFmcV1&) = delete;
    SimFmcV1& operator=(const SimFmcV1&) = delete;

    /// The registers as the driver sees them.
    typename Regs::template Block<SimWord> block{};

    /// Power on, the gate closed, with a memory on either SDRAM bank or none.
    void power(uint32_t hz, SimSdram* bank1, SimSdram* bank2) {
        chip_ = {bank1, bank2};
        for (SimSdram* c : chip_) {
            if (c != nullptr) {
                c->power(hz);
            }
        }
        gate_ = false;
        reset();
        errors_ = 0;
    }

    /// The RCC's reset line; the gate stays as it is. The memory loses its clock.
    void reset() {
        regs_.reset();
        clock_stops();
        busy_until_ = free_at_ = 0;
        timer_at_ = SimBus::never;
        refresh_from_ = 0;
        mode_ = {};
        written_ = {};
    }

    void bus_clock(bool on) { gate_ = on; }
    bool bus_clock() const { return gate_; }

    /// The interrupt output: the SDRAM's refresh error alone.
    bool raised() const { return regs_.has(Sdsr::reg, Sdsr::re) && regs_.has(Sdrtr::reg, Sdrtr::reie); }
    /// How many refresh errors there were.
    uint32_t errors() const { return errors_; }
    /// Whether the memory clock runs, and its level as a look from outside
    /// catches it: either, for a look has no phase.
    bool clock_level() const { return divider() != 0u && gate_ && SimBus::draw(1) != 0u; }
    const SimRegisters& registers() const { return regs_; }

    // ---- SimDevice ------------------------------------------------------------------

    uint32_t read(uint32_t offset, uint8_t) {
        if (!gate_) {
            return 0;
        }
        if (offset == Sdsr::reg.offset) {
            regs_.set(Sdsr::reg, Sdsr::busy, SimBus::now() < busy_until_ ? 1u : 0u);
            regs_.set(Sdsr::reg, Sdsr::modes1, static_cast<uint32_t>(mode_[0]));
            regs_.set(Sdsr::reg, Sdsr::modes2, static_cast<uint32_t>(mode_[1]));
        }
        return regs_.software_read(offset);
    }

    void write(uint32_t offset, uint32_t value, uint8_t bytes) {
        if (!gate_) {
            regs_.breach("a register written with the clock gate closed");
            return;
        }
        for (uint8_t b = 0; b < 2u; ++b) {
            if (offset == Sdcr::reg.offset + 4u * b) {
                control(b, value, bytes);
                return;
            }
        }
        if (offset == Sdrtr::reg.offset) {
            timer(value, bytes);
            return;
        }
        regs_.software_write(offset, value, bytes);
        if (offset == Sdcmr::reg.offset) {
            command(value);
        }
        judge_static(offset, value);
    }

    uint64_t next() const { return timer_at_; }

    /// The refresh timer at zero.
    void run() {
        const uint64_t at = timer_at_;
        timer_at_ = at + count() * divider();
        if (at < refresh_from_) {
            // The refresh asked for before has not begun.
            regs_.set(Sdsr::reg, Sdsr::re, 1);
            ++errors_;
            return;
        }
        uint64_t t = edge(std::max(at, free_at_));
        refresh_from_ = t;
        bool any = false;
        for (uint8_t b = 0; b < 2u; ++b) {
            if (!refreshed_by_us(b)) {
                continue;
            }
            any = true;
            t = precharge(b, t);
        }
        if (!any) {
            return;
        }
        for (uint8_t b = 0; b < 2u; ++b) {
            if (refreshed_by_us(b)) {
                chip_[b]->refresh(t);
            }
        }
        free_at_ = t + field(Sdtr::trc, 0);
    }

    // ---- the windows ----------------------------------------------------------------

    /// One access of `bytes` to SDRAM bank `b` (0 or 1), whose data come back;
    /// `done` is when the bus is free again.
    uint32_t access(uint8_t b, uint32_t address, uint32_t value, uint8_t bytes, bool store, uint64_t& done) {
        done = SimBus::now();
        const uint32_t cr = regs_.get(Sdcr::reg, b);
        const uint32_t lanes = 1u << Sdcr::mwid.in(cr);
        const uint8_t nc = static_cast<uint8_t>(8u + Sdcr::nc.in(cr));
        const uint8_t nr = static_cast<uint8_t>(11u + Sdcr::nr.in(cr));
        const uint8_t nb = static_cast<uint8_t>(1u + Sdcr::nb.in(cr));
        if (!gate_) {
            regs_.breach("a window touched with the clock gate closed");
            return 0;
        }
        if (chip_[b] == nullptr || !chip_[b]->ready() || divider() == 0u) {
            regs_.breach("an SDRAM bank touched before it is initialized: the machine stops");
            return 0;
        }
        if ((uint64_t{address} + bytes) > (uint64_t{lanes} << (nc + nr + nb))) {
            regs_.breach("an access past what the SDRAM holds: a bus error");
            return 0;
        }
        if (store && (cr & Sdcr::wp) != 0u) {
            regs_.breach("a store to a protected SDRAM bank: a bus error");
            return 0;
        }
        SimSdram& chip = *chip_[b];
        uint64_t t = edge(std::max(SimBus::now(), free_at_));
        t = wake(b, t);
        uint32_t result = 0;
        const uint32_t first = address & (lanes - 1u);   // the byte lane the access begins on
        for (uint32_t i = 0; i < bytes;) {
            const uint32_t cell = (address + i) / lanes;
            const uint32_t column = cell & ((1u << nc) - 1u);
            const uint32_t row = (cell >> nc) & ((1u << nr) - 1u);
            const uint8_t bank = static_cast<uint8_t>((cell >> (nc + nr)) & ((1u << nb) - 1u));
            if (chip.open_row(bank) != row) {
                if (chip.open_row(bank) != SimSdram::none) {
                    t = std::max(t, written_[b][bank] + field(Sdtr::twr, b));
                    chip.precharge(t, bank);
                    t += field(Sdtr::trp, 0);
                }
                chip.activate(t, bank, row);
                t += field(Sdtr::trcd, b);
            }
            const uint32_t lane = i == 0u ? first : 0u;
            const uint32_t some = std::min<uint32_t>(lanes - lane, bytes - i);
            const uint32_t mask = some == 4u ? 0xFFFF'FFFFu : (1u << (8u * some)) - 1u;
            if (store) {
                chip.write(t, bank, column, ((value >> (8u * i)) & mask) << (8u * lane),
                           static_cast<uint8_t>(((1u << some) - 1u) << lane));
                written_[b][bank] = t;
            } else {
                result |= ((chip.read(t, bank, column, static_cast<uint8_t>(Sdcr::cas.in(cr))) >> (8u * lane)) & mask)
                          << (8u * i);
            }
            t += divider();
            i += some;
        }
        if (!store) {
            t += Sdcr::cas.in(cr) * divider() + Sdcr::rpipe.in(regs_.get(Sdcr::reg));
        }
        free_at_ = done = t;
        return result;
    }

private:
    enum class Mode : uint8_t { normal, self_refresh, power_down };

    uint32_t divider() const {
        const uint32_t code = regs_.get(Sdcr::reg, Sdcr::sdclk);
        return code < 2u ? 0u : code;
    }
    /// A timing's field in cycles of HCLK, out of SDTR1 or SDTR2.
    uint64_t field(const Field& f, uint8_t copy) const {
        return uint64_t{regs_.get(Sdtr::reg, f, copy) + 1u} * divider();
    }
    uint32_t count() const { return regs_.get(Sdrtr::reg, Sdrtr::count); }
    /// The next edge of the memory clock.
    uint64_t edge(uint64_t t) const { return divider() == 0u ? t : (t + divider() - 1u) / divider() * divider(); }

    bool any_open() const {
        return std::any_of(chip_.begin(), chip_.end(), [](const SimSdram* c) { return c != nullptr && c->any_open(); });
    }
    /// A bank the controller refreshes: its memory initialized and not doing it
    /// alone.
    bool refreshed_by_us(uint8_t b) const { return chip_[b] != nullptr && chip_[b]->ready() && !chip_[b]->asleep(); }

    void clock_stops() {
        for (SimSdram* c : chip_) {
            if (c != nullptr) {
                c->clock_gone();
            }
        }
    }

    /// Every row of one memory closed, at the earliest from `t`: when it is done.
    uint64_t precharge(uint8_t b, uint64_t t) {
        if (chip_[b]->any_open()) {
            for (const uint64_t w : written_[b]) {
                t = std::max(t, w + field(Sdtr::twr, b));
            }
            chip_[b]->precharge_all(t);
            t += field(Sdtr::trp, 0);
        }
        return t;
    }

    /// "As soon as an SDRAM device is selected" it leaves its low-power mode
    /// (37.7.4).
    uint64_t wake(uint8_t b, uint64_t t) {
        if (mode_[b] == Mode::self_refresh) {
            chip_[b]->wake(t);
            t += field(Sdtr::txsr, b);
            if (count() != 0u && timer_at_ == SimBus::never) {
                timer_at_ = t + count() * divider();
            }
        } else if (mode_[b] == Mode::power_down) {
            t += divider();
        }
        mode_[b] = Mode::normal;
        return t;
    }

    void control(uint8_t b, uint32_t value, uint8_t bytes) {
        const uint32_t was = regs_.get(Sdcr::reg);
        if (Sdcr::nr.in(value) == 3u || Sdcr::mwid.in(value) == 3u || Sdcr::cas.in(value) == 0u ||
            Sdcr::sdclk.in(value) == 1u || Sdcr::rpipe.in(value) == 3u) {
            regs_.breach("a reserved code in SDCR");
        }
        if (b == 1u) {
            if ((value & (Sdcr::sdclk | Sdcr::rpipe)) != 0u) {
                regs_.breach("SDCLK or RPIPE written in SDCR2, where they are read-only");
            }
            regs_.software_write(Sdcr::reg.offset + 4u, value & ~(Sdcr::sdclk | Sdcr::rpipe), bytes);
            return;
        }
        if (((value ^ was) & (Sdcr::sdclk | Sdcr::rburst | Sdcr::rpipe)) != 0u && any_open()) {
            regs_.breach("SDCLK, RBURST or RPIPE changed with a row open: no PALL ahead of it");
        }
        regs_.software_write(Sdcr::reg.offset, value, bytes);
        if (((value ^ was) & Sdcr::sdclk) != 0u) {
            clock_stops();   // "the SDRAM must be re-initialized"
            timer_at_ = divider() == 0u || count() == 0u ? SimBus::never : SimBus::now() + count() * divider();
        }
    }

    void timer(uint32_t value, uint8_t bytes) {
        regs_.software_write(Sdrtr::reg.offset, value, bytes);
        if ((value & Sdrtr::cre) != 0u) {
            regs_.set(Sdsr::reg, Sdsr::re, 0);
            regs_.set(Sdrtr::reg, Sdrtr::cre, 0);
        }
        const uint32_t n = count();
        if (n != 0u && n < 41u) {
            regs_.breach("COUNT below 41");
        }
        for (uint8_t b = 0; b < 2u; ++b) {
            if (chip_[b] != nullptr && chip_[b]->ready() && divider() != 0u &&
                n * uint64_t{divider()} == field(Sdtr::twr, b) + field(Sdtr::trp, 0) + field(Sdtr::trc, 0) +
                                               field(Sdtr::trcd, b) + 4u * uint64_t{divider()}) {
                regs_.breach("COUNT equal to TWR + TRP + TRC + TRCD + 4");
            }
        }
        // "As soon as the FMC_SDRTR register is programmed, the timer starts
        // counting. If the value programmed is 0, no refresh is carried out."
        timer_at_ = n == 0u || divider() == 0u ? SimBus::never : SimBus::now() + n * divider();
    }

    void command(uint32_t value) {
        const uint32_t mode = Sdcmr::mode.in(value);
        const std::array<bool, 2> to{(value & Sdcmr::ctb1) != 0u, (value & Sdcmr::ctb2) != 0u};
        if (SimBus::now() < busy_until_) {
            regs_.breach("SDCMR written while BUSY");
            return;
        }
        if (!to[0] && !to[1]) {
            regs_.breach("a command with no target bank");
            return;
        }
        if (mode == 7u || (mode == 3u && Sdcmr::nrfs.in(value) + 1u > Regs::most_refreshes)) {
            regs_.breach("a reserved code in SDCMR");
            return;
        }
        if (divider() == 0u) {
            regs_.breach("a command with the memory clock off");
            return;
        }
        if constexpr (requires { Bcr1::wfdis; }) {   // version 2's manual alone says so
            if (chip_[0] != nullptr && chip_[1] != nullptr && (mode == 2u || mode == 3u) && to[0] != to[1]) {
                regs_.breach("PALL or auto-refresh sent to one of two memories, which ignores it");
                return;
            }
        }
        // With both memories addressed, or the first, the times are SDTR1's.
        const uint8_t times = to[0] ? 0u : 1u;
        uint64_t t = edge(std::max(SimBus::now(), free_at_));
        uint64_t end = t + divider();
        for (uint8_t b = 0; b < 2u; ++b) {
            if (!to[b]) {
                continue;
            }
            if (chip_[b] == nullptr) {
                regs_.breach("a command to a bank with no memory");
                continue;
            }
            SimSdram& chip = *chip_[b];
            switch (mode) {
                case 0:   // normal
                    end = wake(b, t) + divider();
                    break;
                case 1:
                    chip.clock_enable(t);
                    break;
                case 2:
                    for (const uint64_t w : written_[b]) {
                        t = std::max(t, w + field(Sdtr::twr, b));
                    }
                    chip.precharge_all(t);
                    end = t + field(Sdtr::trp, 0);
                    break;
                case 3:
                    for (uint32_t i = 0; i <= Sdcmr::nrfs.in(value); ++i) {
                        chip.refresh(t + i * field(Sdtr::trc, 0));
                    }
                    end = t + (Sdcmr::nrfs.in(value) + 1u) * field(Sdtr::trc, 0);
                    break;
                case 4:
                    chip.load_mode(t, static_cast<uint16_t>(Sdcmr::mrd.in(value)));
                    end = t + field(Sdtr::tmrd, times);
                    break;
                case 5: {   // "the SDRAM controller automatically issues a PALL"
                    if (!chip.ready()) {
                        regs_.breach("self-refresh asked of a memory not initialized");
                        break;
                    }
                    if (mode_[b] == Mode::self_refresh) {
                        break;
                    }
                    const uint64_t in = precharge(b, t);
                    chip.self_refresh(in);
                    mode_[b] = Mode::self_refresh;
                    end = in + field(Sdtr::tras, times);
                    break;
                }
                default:
                    if (mode_[b] == Mode::self_refresh) {
                        regs_.breach("power-down asked of a memory in self-refresh");
                        break;
                    }
                    mode_[b] = Mode::power_down;
                    break;
            }
        }
        // The refresh timer rests once no memory needs it (37.7.4).
        if (!refreshed_by_us(0) && !refreshed_by_us(1) && mode == 5u) {
            timer_at_ = SimBus::never;
        }
        busy_until_ = free_at_ = end;
    }

    void judge_static(uint32_t offset, uint32_t value) {
        if (offset >= sizeof(uint32_t) * 8u) {
            return;
        }
        if ((offset & 4u) == 0u) {
            const uint32_t type = Bcr1::mtyp.in(value);
            if (type == 3u || Bcr1::mwid.in(value) == 3u || Bcr1::cpsize.in(value) > 4u) {
                regs_.breach("a reserved code in BCR");
            }
            if ((value & Bcr1::muxen) != 0u && type == 0u) {
                regs_.breach("MUXEN set for an SRAM (37.5.6)");
            }
            if constexpr (requires { Bcr1::wfdis; }) {
                if (offset == 0u && (value & Bcr1::wfdis) != 0u) {
                    regs_.breach("the write FIFO turned off (ES0321 2.3.4)");
                }
            }
        } else if (Btr::addhld.in(value) == 0u || Btr::datast.in(value) == 0u || Btr::clkdiv.in(value) == 0u) {
            regs_.breach("a reserved code in BTR");
        }
    }

    SimRegisters regs_;
    std::array<SimSdram*, 2> chip_{};
    std::array<Mode, 2> mode_{};
    std::array<std::array<uint64_t, 4>, 2> written_{};
    bool gate_ = false;
    uint64_t busy_until_ = 0;     ///< the command register's
    uint64_t free_at_ = 0;        ///< the memory bus's
    uint64_t timer_at_ = SimBus::never;
    uint64_t refresh_from_ = 0;   ///< when the last refresh asked for begins
    uint32_t errors_ = 0;
};

// =============================================================================
// The chip's table
// =============================================================================

/// The windows are at the addresses of the STM32F4's map: no memory of the
/// host's is there, and none is touched, for a program's access goes through
/// load() and store().
template <typename R>
struct SimFmc : SimChip {
    using Regs = R;
    using Model = SimFmcV1<R>;

    static constexpr bool present = true;
    static constexpr uint8_t line = 48;

    static typename Regs::template Block<SimWord>& regs() { return model.block; }
    static constexpr uint8_t irq() { return line; }
    static void clock(bool on) {
        SimBus::idle();
        model.bus_clock(on);
    }
    static bool clock() {
        SimBus::idle();
        return model.bus_clock();
    }
    static void reset() {
        SimBus::idle();
        model.reset();
    }
    static constexpr uint32_t static_window(uint8_t bank) {
        return bank >= 1u && bank <= 4u ? 0x6000'0000u + 0x0400'0000u * (bank - 1u) : 0u;
    }
    static constexpr uint32_t sdram_window(uint8_t bank) {
        return bank >= 1u && bank <= 2u ? 0xC000'0000u + 0x1000'0000u * (bank - 1u) : 0u;
    }
    static constexpr uint32_t nand_window(uint8_t bank) {
        return bank >= Regs::first_nand_bank && bank < Regs::first_nand_bank + Regs::nand_banks
                   ? 0x7000'0000u + 0x1000'0000u * (bank - 2u)
                   : 0u;
    }
    static constexpr uint32_t pc_card_window() { return Regs::has_pc_card ? 0x9000'0000u : 0u; }
    static void spin_at_least(uint32_t cycles) { SimBus::advance(cycles); }

    /// The machine at time zero, HCLK at `hz`.
    static void reset_machine(const SimPace& pace, uint32_t hz, SimSdram* bank1, SimSdram* bank2) {
        SimChip::reset(pace);
        model.power(hz, bank1, bank2);
        SimBus::attach(model, &model.block, sizeof model.block);
        SimBus::attach(one_, at(sdram_window(1)), fmc_sdram_window_bytes);
        SimBus::attach(two_, at(sdram_window(2)), fmc_sdram_window_bytes);
        SimBus::attach(static_, at(static_window(1)), size_t{fmc_static_window_bytes} * 4u);
        SimBus::wire(line, [](const void* m) { return static_cast<const Model*>(m)->raised(); }, &model);
    }

    /// The core's accesses, and what they hold it for.
    static uint32_t load(const volatile void* from, uint8_t bytes) {
        const uint32_t v = SimBus::read(from, bytes);
        hold();
        return v;
    }
    static void store(volatile void* to, uint32_t value, uint8_t bytes) {
        SimBus::write(to, value, bytes);
        hold();
    }
    /// Another master's: the bus's time, not the core's.
    static uint32_t beside_load(const volatile void* from, uint8_t bytes) {
        const uint32_t v = SimBus::dma_read(from, bytes, false);
        hold();
        return v;
    }
    static void beside_store(volatile void* to, uint32_t value, uint8_t bytes) {
        SimBus::dma_write(to, value, bytes, false);
        hold();
    }

    static inline Model model{};

private:
    static void* at(uint32_t address) { return reinterpret_cast<void*>(uintptr_t{address}); }
    static void hold() {
        if (done_ > SimBus::now()) {
            SimBus::advance(done_ - SimBus::now());
        }
    }

    template <uint8_t b>
    struct Window {
        uint32_t read(uint32_t offset, uint8_t bytes) { return model.access(b, offset, 0, bytes, false, done_); }
        void write(uint32_t offset, uint32_t value, uint8_t bytes) { model.access(b, offset, value, bytes, true, done_); }
        uint64_t next() const { return SimBus::never; }
        void run() {}
    };
    struct Static {
        uint32_t read(uint32_t, uint8_t) {
            SimBus::breach("FMC: a static bank read, with no memory modelled there");
            return 0;
        }
        void write(uint32_t, uint32_t, uint8_t) {
            SimBus::breach("FMC: a static bank written, with no memory modelled there");
        }
        uint64_t next() const { return SimBus::never; }
        void run() {}
    };
    static inline uint64_t done_ = 0;
    static inline Window<0> one_{};
    static inline Window<1> two_{};
    static inline Static static_{};
};

static_assert(FmcV1Chip<SimFmc<FmcV1Regs>>);
static_assert(FmcV1Chip<SimFmc<FmcV2Regs>>);

} // namespace brio
