/*
 * sim_quadspi_v1.hpp
 *
 * ST's Quad-SPI memory interface, version 1, made of RAM: the block that
 * brio/st/quadspi_v1.hpp drives, putting every command bit by bit on six
 * simulated pads (brio/host/sim_pads.hpp), so that whatever sits on the
 * wires - the serial flash of brio/host/sim_serial_nor.hpp, a pull, nothing -
 * is what the driver talks to. Beside it SimQuadspi, the chip's table that
 * puts the driver on it.
 *
 *     using Quad = brio::QuadspiV1<brio::SimQuadspi<brio::QuadspiV1Regs>>;
 *     brio::SimQuadspi<brio::QuadspiV1Regs>::reset_machine({.access = 2});
 *     Quad::init(cfg);                                  // the driver, unchanged
 *     Quad::read(read_id, 0, id, sizeof id);
 *
 * It is a template over the register description, because the block comes
 * with a FIFO of 32 bytes (QuadspiV1Regs) or of 16 (QuadspiV1G4Regs).
 *
 * Written from RM0440 Rev 9 chapter 20 and RM0386 Rev 6 chapter 13, which are
 * one text but for the FIFO; section numbers below are RM0440's. Where the
 * manual does not say when a thing happens it happens late, and two things
 * the manual does not order never happen in one instant.
 *
 * TIME. CLK is the core's clock divided by PRESCALER + 1, "low one cycle
 * longer than it stays high" for an odd divisor (20.5.1). One CLK cycle
 * carries, on the lines a phase uses, one bit a line, or two in DDR mode
 * outside the instruction. A bit goes out after a falling edge and is
 * sampled at the rising one; in DDR mode after each edge and at the next
 * (20.3.4). SSHIFT moves the sampling by half a cycle (20.3.9). NCS falls one
 * CLK cycle before the first rising edge and rises one after the last
 * (20.3.15), and stays high for at least CSHT + 1 cycles (20.5.2). With the
 * FIFO full in a read, or empty in a write, CLK stays low (20.3.15); a read
 * goes on when four bytes are free (RM0386 13.3.5, which alone says so).
 *
 * WHAT IT REPORTS as a breach, beside what the registers' description
 * forbids (brio/host/sim_registers.hpp):
 *   - a register written with the clock gate closed, the gate closed under a
 *     command;
 *   - a command written to a disabled block; AR written while BUSY, which is
 *     ignored (20.5.7);
 *   - DR written in a mode that sends nothing, read in one that receives
 *     nothing, or read with the FIFO empty and nothing on the way;
 *   - DDR with SSHIFT set or PRESCALER 0 (20.3.9, 20.3.10); data received on
 *     two or four lines with no dummy cycle (20.3.3); more than four bytes
 *     asked of a status poll (20.5.5); no phase at all (20.3.3);
 *   - a load from the window with the block disabled, in another mode or past
 *     the flash's size: a bus error (20.3.13);
 *   - what the errata of the STM32F469 rule out (ES0321 Rev 14): an indirect
 *     write with dummy cycles (2.4.2), memory-mapped mode entered with AR's
 *     two low bits both set (2.4.3), the time-out counter (2.4.4), a load from
 *     the window in indirect mode (2.4.5).
 * `stalls()` counts the accesses to DR that stopped the bus for want of room
 * or of data, which the manual allows (20.5.9).
 *
 * WHAT A TEST MAY CHOOSE, where the silicon has a fault or the manual no
 * word: `extra_byte`, one byte more in the FIFO at the end of a read (ES0321
 * 2.4.1); `error_idles`, whether BUSY is down after a transfer error or stays
 * up until the abort.
 *
 * WHAT IT DOES NOT DO: the second flash (DFM, FSEL), the DMA requests, the
 * time-out counter - each a breach when asked for.
 */

#pragma once

#include <stddef.h>
#include <stdint.h>

#include <array>
#include <deque>
#include <string>
#include <vector>

#include "host/sim_bus.hpp"
#include "host/sim_chip.hpp"
#include "host/sim_pads.hpp"
#include "host/sim_registers.hpp"
#include "st/quadspi_v1.hpp"

namespace brio {

template <typename R>
class SimQuadspiV1 {
public:
    using Regs = R;
    using Cr = typename Regs::Cr;
    using Dcr = typename Regs::Dcr;
    using Sr = typename Regs::Sr;
    using Fcr = typename Regs::Fcr;
    using Dlr = typename Regs::Dlr;
    using Ccr = typename Regs::Ccr;
    using Ar = typename Regs::Ar;
    using Abr = typename Regs::Abr;
    using Dr = typename Regs::Dr;

    SimQuadspiV1() : regs_(Regs::block, "QUADSPI") {
        clk.name = "CLK";
        ncs.name = "NCS";
        for (SimSignal& s : io) {
            s.name = "IO";
        }
    }
    SimQuadspiV1(const SimQuadspiV1&) = delete;
    SimQuadspiV1& operator=(const SimQuadspiV1&) = delete;

    /// The registers as the driver sees them.
    typename Regs::template Block<SimWord> block{};
    SimSignal clk, ncs;
    std::array<SimSignal, 4> io{};

    bool extra_byte = false;
    bool error_idles = false;

    /// The RCC's reset line; the gate stays as it is.
    void reset() {
        regs_.reset();
        fifo_.clear();
        phases_.clear();
        stage_ = Stage::idle;
        step_at_ = never;
        abort_at_ = never;
        poll_fresh_ = received_all_ = instruction_sent_ = false;
        poll_data_ = 0;
        clock_level_ = false;
        lines_idle();
    }
    void power() {
        reset();
        gate_ = false;
        extra_byte = error_idles = false;
        stalls_ = commands_ = 0;
        rose_at_ = 0;
        rested_ = true;
    }

    void bus_clock(bool on) {
        if (!on && regs_.has(Sr::reg, Sr::busy)) {
            regs_.breach("the clock gate closed under a command");
        }
        gate_ = on;
    }
    bool bus_clock() const { return gate_; }

    /// The interrupt output (20.4).
    bool raised() const {
        const uint32_t sr = status();
        const auto on = [&](const Field& f, const Field& e) { return (sr & f.mask) != 0u && regs_.has(Cr::reg, e); };
        return on(Sr::tef, Cr::teie) || on(Sr::tcf, Cr::tcie) || on(Sr::ftf, Cr::ftie) || on(Sr::smf, Cr::smie) ||
               on(Sr::tof, Cr::toie);
    }

    uint32_t stalls() const { return stalls_; }
    /// How many times NCS fell.
    uint32_t commands() const { return commands_; }
    const SimRegisters& registers() const { return regs_; }

    // ---- SimDevice ------------------------------------------------------------------

    uint32_t read(uint32_t offset, uint8_t bytes) {
        if (!gate_) {
            return 0;
        }
        if (offset == Dr::reg.offset) {
            return data_read(bytes);
        }
        if (offset == Sr::reg.offset) {
            return status();
        }
        return regs_.software_read(offset);
    }

    void write(uint32_t offset, uint32_t value, uint8_t bytes) {
        if (!gate_) {
            regs_.breach("a register written with the clock gate closed");
            return;
        }
        if (offset == Dr::reg.offset) {
            data_write(value, bytes);
            return;
        }
        if (offset == Fcr::reg.offset) {
            regs_.software_write(offset, value, bytes);
            // Each bit at its flag's place in SR (20.5.4).
            regs_.put(Sr::reg, regs_.get(Sr::reg) & ~(value & Fcr::reg.defined()));
            regs_.put(Fcr::reg, 0);
            return;
        }
        if (offset == Ar::reg.offset) {
            // "Writes to this bitfield are ignored when BUSY = 1 or when
            // FMODE = 11" (20.5.7).
            if (busy()) {
                regs_.breach("AR written while BUSY, which ignores it");
                return;
            }
            if (mode() == Ccr::memory_mapped) {
                return;
            }
            regs_.software_write(offset, value, bytes);
            if (regs_.get(Ccr::reg, Ccr::admode) != 0u && !sends_data()) {
                start(value);
            }
            return;
        }
        const bool was_enabled = regs_.has(Cr::reg, Cr::en);
        regs_.software_write(offset, value, bytes);
        if (offset == Cr::reg.offset) {
            control_written(was_enabled);
        } else if (offset == Ccr::reg.offset) {
            instruction_sent_ = false;
            if (!regs_.has(Cr::reg, Cr::en)) {
                regs_.breach("a command written to a disabled block");
            }
            if (mode() == Ccr::memory_mapped && (regs_.get(Ar::reg) & 3u) == 3u) {
                regs_.breach("memory-mapped mode entered with AR's two low bits set (ES0321 2.4.3)");
            }
            if (mode() != Ccr::memory_mapped && regs_.get(Ccr::reg, Ccr::admode) == 0u && !sends_data()) {
                start(0);
            }
        } else if (offset == Dcr::reg.offset) {
            lines_idle();   // CKMODE's level
        }
    }

    uint64_t next() const { return abort_at_ < step_at_ ? abort_at_ : step_at_; }
    void run() {
        if (abort_at_ <= step_at_) {
            abort_step();
        } else {
            step();
        }
    }

    // ---- the window --------------------------------------------------------------------

    /// A load from the window, `at` bytes into it. AR follows the bus, as the
    /// STM32F469's was seen to do (docs/st/quadspi_v1.md); the manual does not
    /// say what it holds in this mode.
    uint32_t mapped_read(uint32_t at, uint8_t bytes) {
        if (!gate_ || !regs_.has(Cr::reg, Cr::en) || mode() != Ccr::memory_mapped) {
            regs_.breach("a load from the window outside memory-mapped mode: a bus error");
            return 0;
        }
        if (static_cast<uint64_t>(at) + bytes > size()) {
            regs_.breach("a load from the window past the flash's size: a bus error");
            return 0;
        }
        if (!busy() || at != mapped_next_) {
            if (busy()) {
                leave_wires();
                clock_level_ = mode3();
                drive_clock();
            }
            fifo_.clear();
            mapped_next_ = at;
            start(at);
        }
        regs_.put(Ar::reg, at);
        hold_bus([&] { return fifo_.size() >= bytes; });
        mapped_next_ += bytes;
        return take(bytes);
    }

private:
    static constexpr uint64_t never = SimBus::never;

    /// Where the command stands on the wires.
    enum class Stage : uint8_t {
        idle,
        select,     ///< NCS still high, waiting its time
        lead,       ///< NCS low, CLK still high in mode 3
        rise,       ///< CLK low, its rising edge due
        fall,       ///< CLK high, its falling edge due
        stalled,    ///< CLK low, the FIFO full or empty
        deselect,   ///< the last edge gone, NCS about to rise
        flag,       ///< NCS high: the end told, a step after
        rest,       ///< BUSY about to fall
        drain,      ///< everything received, the FIFO not empty
        pause,      ///< between two status polls
        settle,     ///< CLK about to rise to mode 3's level
        failed,     ///< a transfer error, BUSY up until the abort
    };
    enum class Kind : uint8_t { out, dummy, data_out, data_in };
    struct Phase {
        Kind kind;
        uint8_t lines;      ///< 1, 2 or 4
        uint64_t units;     ///< cycles, or half cycles in DDR mode
        uint32_t value;
        uint8_t bits;
        bool ddr;
    };

    uint32_t period() const { return regs_.get(Cr::reg, Cr::prescaler) + 1u; }
    uint32_t high() const { return period() / 2u; }
    uint32_t low() const { return period() - high(); }
    uint64_t size() const { return uint64_t{1} << (regs_.get(Dcr::reg, Dcr::fsize) + 1u); }
    uint32_t mode() const { return regs_.get(Ccr::reg, Ccr::fmode); }
    bool busy() const { return regs_.has(Sr::reg, Sr::busy); }
    bool mode3() const { return regs_.has(Dcr::reg, Dcr::ckmode); }
    /// "if data needs to be provided by the firmware (when FMODE = 00 and
    /// DMODE != 00)" (20.3.5).
    bool sends_data() const {
        return mode() == Ccr::indirect_write && regs_.get(Ccr::reg, Ccr::dmode) != 0u;
    }
    uint64_t length() const {
        const uint32_t dl = regs_.get(Dlr::reg);
        return mode() == Ccr::status_polling ? (dl & 3u) + 1u : static_cast<uint64_t>(dl) + 1u;
    }
    static uint8_t lines_of(uint32_t code) { return code == 3u ? 4u : static_cast<uint8_t>(code); }

    // ---- the status ------------------------------------------------------------------------

    uint32_t status() const {
        uint32_t sr = regs_.get(Sr::reg);
        const bool indirect = mode() == Ccr::indirect_write || mode() == Ccr::indirect_read;
        const size_t count = indirect ? fifo_.size() : 0u;   // "FLEVEL is zero" in the other modes (20.5.3)
        sr |= Sr::flevel.of(static_cast<uint32_t>(count));
        const uint32_t threshold = regs_.get(Cr::reg, Cr::fthres) + 1u;
        bool ftf = false;
        switch (mode()) {
            case Ccr::indirect_write:
                ftf = regs_.has(Cr::reg, Cr::en) && sends_data() && Regs::fifo_bytes - count >= threshold;
                break;
            case Ccr::indirect_read:
                ftf = count >= threshold || (received_all_ && count != 0u);
                break;
            case Ccr::status_polling:
                ftf = poll_fresh_;
                break;
            default:
                break;
        }
        return ftf ? sr | Sr::ftf.mask : sr;
    }
    void raise(const Field& f) { regs_.set(Sr::reg, f, 1); }

    void control_written(bool was_enabled) {
        if (regs_.has(Cr::reg, Cr::dmaen) || regs_.has(Cr::reg, Cr::dfm) || regs_.has(Cr::reg, Cr::fsel)) {
            regs_.breach("the DMA or the second flash asked for, which this model has not");
        }
        if (regs_.has(Cr::reg, Cr::tcen)) {
            regs_.breach("the time-out counter enabled (ES0321 2.4.4)");
        }
        if (was_enabled && !regs_.has(Cr::reg, Cr::en) && busy()) {
            // A command ends here too (20.5.1, APMS), but it is of the abort
            // alone that 20.3.14 says it empties the FIFO.
            halt();
            regs_.set(Sr::reg, Sr::busy, 0);
        }
        if (regs_.has(Cr::reg, Cr::abort) && abort_at_ == never) {
            aborting_ = Abort::wires;
            abort_at_ = SimBus::now() + 1u;
        }
    }

    // ---- the abort -----------------------------------------------------------------------------

    enum class Abort : uint8_t { wires, flags, done };

    /// "Once the abort is completed, BUSY and ABORT are automatically reset,
    /// and the FIFO is flushed" (20.3.14); TCF "in any mode when the transfer
    /// is aborted" (20.5.3).
    void abort_step() {
        switch (aborting_) {
            case Abort::wires:
                was_busy_ = busy();
                stop();
                aborting_ = Abort::flags;
                abort_at_ = SimBus::now() + period();
                break;
            case Abort::flags:
                if (was_busy_) {
                    raise(Sr::tcf);
                }
                clock_level_ = mode3();
                drive_clock();
                regs_.set(Sr::reg, Sr::busy, 0);
                aborting_ = Abort::done;
                abort_at_ = SimBus::now() + 2u;
                break;
            case Abort::done:
                regs_.set(Cr::reg, Cr::abort, 0);
                abort_at_ = never;
                break;
        }
    }
    void halt() {
        leave_wires();
        stage_ = Stage::idle;
        step_at_ = never;
        received_all_ = false;
    }
    void stop() {
        halt();
        fifo_.clear();
    }

    // ---- the data register -----------------------------------------------------------------------

    /// The bus held by the block until `ready`, no interrupt taken inside the
    /// access; false when it can never be.
    template <typename Ready>
    void hold_bus(Ready ready) {
        if (ready()) {
            return;
        }
        ++stalls_;
        ++HostPlatform::CriticalSection::depth;
        while (!ready()) {
            const uint64_t at = next();
            if (at == never) {
                regs_.breach("the bus held for ever: nothing is on its way");
                break;
            }
            SimBus::advance(at > SimBus::now() ? at - SimBus::now() : 0u);
        }
        --HostPlatform::CriticalSection::depth;
    }

    uint32_t take(uint8_t bytes) {
        uint32_t v = 0;
        for (uint8_t i = 0; i < bytes && !fifo_.empty(); ++i) {
            v |= static_cast<uint32_t>(fifo_.front()) << (8u * i);
            fifo_.pop_front();
        }
        fifo_moved();
        return v;
    }

    uint32_t data_read(uint8_t bytes) {
        switch (mode()) {
            case Ccr::memory_mapped:
                return 0;   // "Any access to QUADSPI_DR in this mode returns zero" (20.3.11)
            case Ccr::status_polling:
                poll_fresh_ = false;
                return bytes == 4u ? poll_data_ : poll_data_ & ((1u << (8u * bytes)) - 1u);
            case Ccr::indirect_read:
                break;
            default:
                regs_.breach("DR read in indirect-write mode");
                return 0;
        }
        // "the read operation is stalled until enough data is present or until
        // the transfer is complete, whichever happens first" (20.5.9)
        if (fifo_.size() < bytes && receiving()) {
            hold_bus([&] { return fifo_.size() >= bytes || !receiving(); });
        }
        if (fifo_.size() < bytes) {
            regs_.breach("DR read for more bytes than the FIFO holds or will hold");
        }
        return take(bytes);
    }
    bool receiving() const {
        return stage_ != Stage::idle && stage_ != Stage::failed && stage_ != Stage::drain && !received_all_;
    }

    void data_write(uint32_t value, uint8_t bytes) {
        if (!sends_data() || !regs_.has(Cr::reg, Cr::en)) {
            regs_.breach("DR written while no command sends data");
            return;
        }
        // "If the FIFO is too full, a write operation is stalled until the
        // FIFO has enough space" (20.5.9)
        hold_bus([&] { return fifo_.size() + bytes <= Regs::fifo_bytes; });
        for (uint8_t i = 0; i < bytes; ++i) {
            fifo_.push_back(static_cast<uint8_t>(value >> (8u * i)));
        }
        if (!busy()) {
            start(regs_.get(Ar::reg));
        } else {
            fifo_moved();
        }
    }

    /// Room made, or bytes given, under a stalled command; the last byte taken
    /// after one that is over.
    void fifo_moved() {
        if (stage_ == Stage::stalled && can_go_on()) {
            stage_ = Stage::rise;
            present();
            step_at_ = SimBus::now() + low();
        } else if (stage_ == Stage::drain && fifo_.empty()) {
            stage_ = Stage::rest;
            step_at_ = SimBus::now() + 1u;
        }
    }

    // ---- a command ------------------------------------------------------------------------------

    void start(uint32_t address) {
        if (!regs_.has(Cr::reg, Cr::en)) {
            return;
        }
        judge();
        regs_.set(Sr::reg, Sr::busy, 1);   // "BUSY is automatically set" "as soon as a command is started" (20.3.5)
        received_all_ = false;
        const bool has_address = regs_.get(Ccr::reg, Ccr::admode) != 0u;
        const bool has_data = regs_.get(Ccr::reg, Ccr::dmode) != 0u;
        // "In indirect mode or automatic status-polling mode when a wrong
        // address is programmed ... TEF is set ... Also in indirect mode, if
        // the address plus the data length exceeds the flash memory size, TEF
        // is set as soon as the access is triggered" (20.3.13)
        const bool indirect = mode() == Ccr::indirect_write || mode() == Ccr::indirect_read;
        const uint64_t end = address + (indirect && has_data && regs_.get(Dlr::reg) != ~0u ? length() : 1u);
        if (has_address && mode() != Ccr::memory_mapped && end > size()) {
            raise(Sr::tef);
            fifo_.clear();
            stage_ = Stage::failed;
            step_at_ = error_idles ? SimBus::now() + 1u : never;
            return;
        }
        address_ = address;
        queue_phases();
        stage_ = Stage::select;
        const uint64_t rested = rested_ ? 0u : rose_at_ + static_cast<uint64_t>(regs_.get(Dcr::reg, Dcr::csht) + 1u) * period();
        step_at_ = std::max(SimBus::now() + 1u, rested);
    }

    void judge() const {
        const uint32_t ccr = regs_.get(Ccr::reg);
        const uint32_t data = Ccr::dmode.in(ccr);
        const bool ddr = (ccr & Ccr::ddrm) != 0u;
        if ((ccr & (Ccr::imode.mask | Ccr::admode.mask | Ccr::abmode.mask | Ccr::dmode.mask)) == 0u) {
            regs_.breach("a command of no phase at all");
        }
        if (ddr && regs_.has(Cr::reg, Cr::sshift)) {
            regs_.breach("DDR mode with SSHIFT set");
        }
        if ((ddr || (ccr & Ccr::dhhc) != 0u) && period() == 1u) {
            regs_.breach("DDR mode, or its hold, with the prescaler at 0");
        }
        if (mode() != Ccr::indirect_write && data >= 2u && Ccr::dcyc.in(ccr) == 0u) {
            regs_.breach("data received on two or four lines with no dummy cycle");
        }
        if (mode() != Ccr::indirect_write && data == 0u) {
            regs_.breach("a read with no data phase");
        }
        if (sends_data() && Ccr::dcyc.in(ccr) != 0u) {
            regs_.breach("an indirect write with dummy cycles (ES0321 2.4.2)");
        }
        if (mode() == Ccr::status_polling && regs_.get(Dlr::reg) > 3u) {
            regs_.breach("a status poll of more than four bytes");
        }
    }

    void queue_phases() {
        const uint32_t ccr = regs_.get(Ccr::reg);
        const bool ddr = (ccr & Ccr::ddrm) != 0u;
        phases_.clear();
        const auto out = [&](uint32_t code, uint32_t value, uint8_t bits, bool both) {
            if (code != 0u) {
                const uint8_t lines = lines_of(code);
                phases_.push_back({Kind::out, lines, bits / uint32_t{lines}, value, bits, both});
            }
        };
        // "the instruction is sent only for the first command following a
        // write to QUADSPI_CCR" with SIOO (20.3.12), and never in DDR (20.3.4).
        if (!(instruction_sent_ && (ccr & Ccr::sioo) != 0u)) {
            out(Ccr::imode.in(ccr), Ccr::instruction.in(ccr), 8, false);
        }
        instruction_sent_ = true;
        out(Ccr::admode.in(ccr), address_, static_cast<uint8_t>(8u * (Ccr::adsize.in(ccr) + 1u)), ddr);
        out(Ccr::abmode.in(ccr), regs_.get(Abr::reg), static_cast<uint8_t>(8u * (Ccr::absize.in(ccr) + 1u)), ddr);
        const uint32_t data = Ccr::dmode.in(ccr);
        if (Ccr::dcyc.in(ccr) != 0u) {
            phases_.push_back({Kind::dummy, lines_of(data), Ccr::dcyc.in(ccr), 0, 0, false});
        }
        if (data != 0u) {
            const uint8_t lines = lines_of(data);
            const uint64_t bytes = mode() == Ccr::memory_mapped || regs_.get(Dlr::reg) == ~0u ? size() - address_ : length();
            phases_.push_back({sends_data() ? Kind::data_out : Kind::data_in, lines, bytes * (8u / lines), 0, 8, ddr});
        }
        bits_ = 0;
        shift_ = 0;
        poll_shift_ = 0;
        poll_count_ = 0;
    }

    // ---- the wires ------------------------------------------------------------------------------------

    void step() {
        switch (stage_) {
            case Stage::select:
                ++commands_;
                SimPads::update(ncs, true, false);
                if (mode3()) {
                    stage_ = Stage::lead;
                    step_at_ += high();
                } else {
                    stage_ = Stage::rise;
                    present();
                    step_at_ += period();
                }
                break;
            case Stage::lead:
                clock_level_ = false;
                drive_clock();
                present();
                stage_ = Stage::rise;
                step_at_ += low();
                break;
            case Stage::rise:
                rising();
                break;
            case Stage::fall:
                falling();
                break;
            case Stage::deselect:
                leave_wires();
                stage_ = Stage::flag;
                step_at_ += 1u;
                if (extra_byte && mode() == Ccr::indirect_read) {
                    fifo_.push_back(0xEE);
                }
                break;
            case Stage::flag:
                finished();
                break;
            case Stage::rest:
                regs_.set(Sr::reg, Sr::busy, 0);
                stage_ = Stage::idle;
                step_at_ = never;
                break;
            case Stage::pause:
                address_ = regs_.get(Ar::reg);
                queue_phases();
                stage_ = Stage::select;
                break;
            case Stage::failed:
                regs_.set(Sr::reg, Sr::busy, 0);
                step_at_ = never;
                stage_ = Stage::idle;
                break;
            default:
                step_at_ = never;
                break;
        }
    }

    void rising() {
        const Phase& p = phases_.front();
        const bool shifted = regs_.has(Cr::reg, Cr::sshift);
        if (p.kind == Kind::data_in && (p.ddr || !shifted)) {
            sample();
        }
        clock_level_ = true;
        drive_clock();
        stage_ = Stage::fall;
        step_at_ += high();
        if (p.ddr) {
            unit_done();
            present();
        }
    }
    void falling() {
        const Phase p = phases_.front();
        if (p.kind == Kind::data_in && (p.ddr || regs_.has(Cr::reg, Cr::sshift))) {
            sample();
        }
        const bool last = phases_.size() == 1u && p.units == 1u;
        if (!(last && mode3() && !p.ddr)) {   // mode 3 in SDR ends on its rising edge (20.3.15)
            clock_level_ = false;
            drive_clock();
        }
        unit_done();
        step_at_ += low();
        if (phases_.empty()) {
            received_all_ = p.kind == Kind::data_in;
            stage_ = Stage::deselect;
            return;
        }
        if (can_go_on()) {
            stage_ = Stage::rise;
            present();
        } else {
            stage_ = Stage::stalled;
            stalled_full_ = true;
            float_lines();
            step_at_ = never;
        }
    }

    /// Whether the next unit may go: a byte about to begin wants room, or
    /// wants to be there.
    bool can_go_on() {
        const Phase& p = phases_.front();
        if (bits_ != 0u) {
            return true;
        }
        if (p.kind == Kind::data_out) {
            return !fifo_.empty();
        }
        if (p.kind == Kind::data_in && mode() != Ccr::status_polling) {
            const size_t room = Regs::fifo_bytes - fifo_.size();
            const bool go = room >= (stage_ == Stage::stalled && stalled_full_ ? 4u : 1u);
            stalled_full_ = stalled_full_ && !go;
            return go;
        }
        return true;
    }

    /// The lines as the next unit wants them (20.3.4): one line - IO0 out, IO1
    /// in, IO2 low, IO3 high; two - IO0 and IO1, the other two the same; four -
    /// all; an input, and the dummy cycles of one, left to float.
    void present() {
        if (phases_.empty()) {
            return;
        }
        const Phase& p = phases_.front();
        uint8_t value = 0;
        if (p.kind == Kind::out) {
            value = nibble(p.value >> (p.units * p.lines - p.lines), p.lines);
        } else if (p.kind == Kind::data_out) {
            if (bits_ == 0u) {
                shift_ = fifo_.front();
                fifo_.pop_front();
            }
            value = nibble(shift_ >> (8u - bits_ - p.lines), p.lines);
        } else {
            float_lines();
            return;
        }
        if (p.lines == 4u) {
            for (uint8_t i = 0; i < 4u; ++i) {
                SimPads::update(io[i], true, ((value >> i) & 1u) != 0u);
            }
            return;
        }
        SimPads::update(io[0], true, (value & 1u) != 0u);
        SimPads::update(io[1], p.lines == 2u, (value & 2u) != 0u);
        SimPads::update(io[2], true, false);
        SimPads::update(io[3], true, true);
    }
    void float_lines() {
        const Phase& p = phases_.front();
        if (p.kind == Kind::data_out) {
            return;   // an empty FIFO: the lines keep the last bit
        }
        const uint8_t lines = p.lines;
        SimPads::update(io[0], lines < 2u, io[0].level);
        SimPads::update(io[1], false, false);
        SimPads::update(io[2], lines < 4u, false);
        SimPads::update(io[3], lines < 4u, lines < 4u);
    }
    static uint8_t nibble(uint32_t v, uint8_t lines) { return static_cast<uint8_t>(v & ((1u << lines) - 1u)); }

    void sample() {
        const uint8_t lines = phases_.front().lines;
        uint8_t v = 0;
        if (lines == 1u) {
            v = io[1].seen ? 1u : 0u;
        } else {
            for (uint8_t i = 0; i < lines; ++i) {
                v = static_cast<uint8_t>(v | (io[i].seen ? 1u << i : 0u));
            }
        }
        shift_ = static_cast<uint8_t>((shift_ << lines) | v);
    }
    void unit_done() {
        Phase& p = phases_.front();
        if (p.kind == Kind::data_out || p.kind == Kind::data_in) {
            bits_ = static_cast<uint8_t>((bits_ + p.lines) % 8u);
            if (bits_ == 0u && p.kind == Kind::data_in) {
                if (mode() == Ccr::status_polling) {
                    poll_shift_ |= static_cast<uint32_t>(shift_) << (8u * poll_count_);
                    ++poll_count_;
                } else {
                    fifo_.push_back(shift_);
                }
            }
        }
        if (--p.units == 0u) {
            phases_.pop_front();
        }
    }

    /// NCS up, and what it tells.
    void finished() {
        if (mode3() && !clock_level_) {
            clock_level_ = true;   // after a DDR command "CLK rises back up" (20.3.15)
            drive_clock();
        }
        if (mode() == Ccr::status_polling) {
            if (!poll_told_) {
                poll_data_ = poll_shift_;
                poll_fresh_ = true;
                poll_told_ = true;
                step_at_ += 1u;
                return;
            }
            poll_told_ = false;
            const uint32_t mask = regs_.get(Regs::Psmkr::reg);
            const uint32_t same = ~(poll_data_ ^ regs_.get(Regs::Psmar::reg)) & mask;
            // AND: "a match on all of the unmasked bits"; OR: "on any of the
            // unmasked bits" (20.3.6)
            const bool match = regs_.has(Cr::reg, Cr::pmm) ? same != 0u : same == mask;
            if (match) {
                raise(Sr::smf);
                if (regs_.has(Cr::reg, Cr::apms)) {
                    stage_ = Stage::rest;
                    step_at_ += period();
                    return;
                }
            }
            stage_ = Stage::pause;
            const uint32_t interval = std::max(regs_.get(Regs::Pir::reg), regs_.get(Dcr::reg, Dcr::csht) + 1u);
            step_at_ = std::max(SimBus::now() + 1u, rose_at_ + static_cast<uint64_t>(interval) * period());
            return;
        }
        if (mode() == Ccr::memory_mapped) {
            stage_ = Stage::drain;   // the end of the flash reached: the FIFO is all there is
            step_at_ = never;
            return;
        }
        raise(Sr::tcf);
        if (mode() == Ccr::indirect_write) {
            fifo_.clear();   // "the extra bytes are flushed from the FIFO at the end of the write" (20.3.5)
        }
        // "BUSY is reset once the QUADSPI has completed the requested command
        // sequence, and the FIFO is empty" (20.3.14)
        stage_ = fifo_.empty() ? Stage::rest : Stage::drain;
        step_at_ = fifo_.empty() ? step_at_ + 1u : never;
    }

    void drive_clock() { SimPads::update(clk, true, clock_level_); }
    void leave_wires() {
        if (ncs.drives && !ncs.level) {
            rose_at_ = SimBus::now();
            rested_ = false;
        }
        phases_.clear();
        for (SimSignal& s : io) {
            SimPads::update(s, false, false);
        }
        SimPads::update(ncs, true, true);
    }
    void lines_idle() {
        clock_level_ = mode3();
        drive_clock();
        leave_wires();
    }

    SimRegisters regs_;
    std::deque<uint8_t> fifo_{};
    std::deque<Phase> phases_{};
    Stage stage_ = Stage::idle;
    uint64_t step_at_ = never;
    uint64_t abort_at_ = never;
    Abort aborting_ = Abort::done;
    bool was_busy_ = false;
    bool gate_ = false;
    bool clock_level_ = false;
    bool received_all_ = false;
    bool instruction_sent_ = false;
    bool stalled_full_ = false;
    bool rested_ = true;
    uint64_t rose_at_ = 0;
    uint32_t address_ = 0;
    uint32_t mapped_next_ = 0;
    uint8_t shift_ = 0;
    uint8_t bits_ = 0;
    uint32_t poll_data_ = 0;
    uint32_t poll_shift_ = 0;
    uint8_t poll_count_ = 0;
    bool poll_fresh_ = false;
    bool poll_told_ = false;
    uint32_t stalls_ = 0;
    uint32_t commands_ = 0;
};

// =============================================================================
// The chip's table
// =============================================================================

struct SimQuadspiWindowFacts {
    bool known = true;
    uint32_t bytes = 0;
};

/// The pads the block's signals are routed to, all at alternate function 1:
/// PA0 CLK, PA1 NCS, PA2 to PA5 IO0 to IO3. The window is `window_bytes` of
/// the host's address space, whose memory is never read: a load goes
/// through SimBus::read().
template <typename R>
struct SimQuadspi : SimChip {
    using Regs = R;
    using Model = SimQuadspiV1<R>;

    static constexpr bool present = true;
    static constexpr uint8_t line = 71;
    static constexpr uint32_t window_bytes = 2u << 20;
    static constexpr SimQuadspiWindowFacts window_facts{.known = true, .bytes = window_bytes};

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
    static const volatile uint8_t* window() { return space_.data(); }

    /// The machine at time zero, the block's signals on their pads.
    static void reset_machine(const SimPace& pace = {}) {
        SimChip::reset(pace);
        SimPads::route({'A', 0}, 1, model.clk);
        SimPads::route({'A', 1}, 1, model.ncs);
        for (uint8_t i = 0; i < 4u; ++i) {
            SimPads::route({'A', static_cast<uint8_t>(2u + i)}, 1, model.io[i]);
        }
        model.power();
        SimBus::attach(model, &model.block, sizeof model.block);
        SimBus::attach(loads_, space_.data(), space_.size());
        SimBus::wire(line, [](const void* m) { return static_cast<const Model*>(m)->raised(); }, &model);
    }

    static inline Model model{};

private:
    struct Loads {
        uint32_t read(uint32_t offset, uint8_t bytes) { return model.mapped_read(offset, bytes); }
        void write(uint32_t, uint32_t, uint8_t) { SimBus::breach("QUADSPI: a store into the window"); }
        uint64_t next() const { return SimBus::never; }
        void run() {}
    };
    static inline Loads loads_{};
    static inline std::array<uint8_t, window_bytes> space_{};
};

static_assert(QuadspiV1Chip<SimQuadspi<QuadspiV1Regs>>);
static_assert(QuadspiV1Chip<SimQuadspi<QuadspiV1G4Regs>>);

} // namespace brio
