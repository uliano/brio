/*
 * sim_spi_v5.hpp
 *
 * ST's SPI, version 5, made of RAM: the peripheral that
 * brio/st/spi_v5.hpp drives, shifting real frames bit by bit over the
 * simulated pads (brio/host/sim_pads.hpp), so that two instances joined by
 * jumpers talk to each other on a PC as two do on a bench. Beside it
 * SimSpi5, the chip's table that puts the driver on four such instances,
 * two of each class.
 *
 *     using Clock = brio::SimClock<64'000'000>;
 *     using Host = brio::SpiV5Host<brio::SimSpi5, 1, host_pins>;
 *     brio::SimSpi5::reset({.access = 2});              // the machine at time zero
 *     brio::SimPads::join({'A', 5}, {'B', 13});         // SCK, and so on
 *     Host::init(Clock{}, 1'000'000);                   // the driver, unchanged
 *
 * The model is written from the manual (RM0481 Rev 5 chapter 58) over the
 * register description the driver uses, and from what was measured on
 * silicon where the manual is silent (docs/st/spi_v5.md). It is meant to be
 * no kinder than the silicon: where neither says when something happens, it
 * happens at the worst moment.
 *
 * TIME. The shifter runs on the kernel clock, which is not the core's: the
 * table's selector says how many core cycles a kernel cycle lasts, and half
 * an SCK period is that many times the division, halved. A frame of n bits
 * is 2n half periods numbered from 0: half period 2k begins with bit k put
 * on the wire, 2k + 1 with bit k sampled. With CPHA = 0 the SCK edges are at
 * 1 to 2n, with CPHA = 1 at 0 to 2n - 1. The frame is in with its last
 * sample, at 2n - 1, and so is EOT, half a period before the last edge where
 * CPHA = 0 (measured). A run begins five SCK periods after CSTART, the
 * hardware select four periods after it (measured).
 *
 * THE HOST'S OWN CLOCK COMES BACK THROUGH THE PAD. What a host sends leaves
 * by the kernel clock; what it receives, and the end of its run, go by the
 * SCK its pad reads. With no pad handed to SCK the transmit FIFO drains, no
 * frame comes in, CTSIZE stops at 1 and EOT never rises (measured).
 *
 * WHAT IT REPORTS as a breach, beside what the registers' description
 * forbids (brio/host/sim_registers.hpp): an access with the clock gate
 * closed; the data registers touched with SPE down, written past the FIFO's
 * room, or by a width less than a frame; SPE raised over a configuration
 * the chapter forbids; CSTART with SPE down; CFG2 written under IOLOCK; the
 * block disabled between a run's EOT and its last edge, where CPHA = 0
 * puts one after the other (58.4.13, ES0565 2.18.2). A write to a field SPE protects is a breach and is then ignored,
 * as the silicon ignores it (measured).
 *
 * WHAT IT CHOOSES where the sources are silent, each time against the
 * driver: a client takes its next frame from the transmit FIFO at the last
 * sample of the one before, so an answer written after that is a frame
 * late; a select lost inside a frame throws away the frame and its answer;
 * the accidental frame of an under-run is a pattern nobody sent; RDY falls
 * with room for two frames left on either side (measured on one), and a
 * host that reads it stops at the next edge.
 *
 * WHAT IT DOES NOT DO: the I2S; DRDS, whose bit an instance without it
 * drops and one with it only keeps; the silicon's own errata, but for the
 * breach above; a pad's slew.
 *
 * The static state of SimSpi5 is one machine; reset() first in every test.
 */

#pragma once

#include <stddef.h>
#include <stdint.h>

#include <algorithm>
#include <array>
#include <bit>
#include <string>

#include "host/sim_bus.hpp"
#include "host/sim_chip.hpp"
#include "host/sim_dma.hpp"
#include "host/sim_pads.hpp"
#include "host/sim_registers.hpp"
#include "st/regs/spi_v5.hpp"
#include "st/spi_v5.hpp"

namespace brio {

/// One of the block's two FIFOs: whole frames, as many as its bytes hold.
struct SimSpiV5Fifo {
    std::array<uint32_t, 16> data{};
    uint8_t count = 0;

    void push(uint32_t v) { data[count++] = v; }
    uint32_t pop() {
        const uint32_t v = data[0];
        std::shift_left(data.begin(), data.end(), 1);
        --count;
        return v;
    }
};

class SimSpiV5 {
public:
    using Regs = SpiV5Regs;
    using Cr1 = Regs::Cr1;
    using Cr2 = Regs::Cr2;
    using Cfg1 = Regs::Cfg1;
    using Cfg2 = Regs::Cfg2;
    using Ier = Regs::Ier;
    using Sr = Regs::Sr;
    using Ifcr = Regs::Ifcr;

    SimSpiV5(const char* name, SpiV5Class columns) : columns_(columns), regs_(Regs::block, name) {
        sck.name = "SCK";
        miso.name = "MISO";
        mosi.name = "MOSI";
        nss.name = "NSS";
        rdy.name = "RDY";
        sck.self = nss.self = rdy.self = this;
        sck.moved = [](void* self) { static_cast<SimSpiV5*>(self)->sck_moved(); };
        nss.moved = [](void* self) { static_cast<SimSpiV5*>(self)->select_moved(); };
        rdy.moved = [](void* self) { static_cast<SimSpiV5*>(self)->ready_moved(); };
    }
    SimSpiV5(const SimSpiV5&) = delete;
    SimSpiV5& operator=(const SimSpiV5&) = delete;

    /// The registers as the driver sees them.
    Regs::Block<SimWord> block{};

    /// The pads' ends.
    SimSignal sck, miso, mosi, nss, rdy;

    /// Whether a client's CTSIZE counts a frame at its first bit and not at
    /// its last sample: 58.11.6 does not say which, so a test asks for both.
    bool counts_early = false;

    // ---- what a test may ask -------------------------------------------------

    struct Counts {
        uint32_t frames = 0;      ///< data frames shifted whole
        uint32_t lost = 0;        ///< frames an overrun threw away
        uint32_t stale = 0;       ///< frames a client sent with nothing to send
        uint32_t broken = 0;      ///< frames a select or an NSS pulse cut
        uint32_t cut = 0;         ///< frames a disable cut on the wire
        uint32_t past = 0;        ///< frames written past the run or under TXTF, discarded
        uint32_t empty_reads = 0; ///< frames read from an empty receive FIFO
        uint32_t held = 0;        ///< times a host stopped its clock for RDY
    };
    const Counts& counts() const { return counts_; }

    // ---- the RCC's side --------------------------------------------------------

    void bus_clock(bool on) {
        gate_ = on;
        outputs();
    }
    bool bus_clock() const { return gate_; }
    /// The kernel clock: core cycles to one of its own, 0 for a clock that
    /// stands still.
    void kernel(uint32_t core_cycles) {
        ratio_ = core_cycles;
        if (ratio_ == 0u) {
            due_ = SimBus::never;
        } else {
            resume();
        }
    }
    /// Out of nothing: the clock gate closed, the counts at zero.
    void power_on() {
        gate_ = false;
        reset();
        counts_ = {};
    }
    /// The peripheral's reset line pulsed.
    void reset() {
        regs_.reset();
        eot_ = txtf_ = overrun_ = underrun_ = crc_error_ = frame_error_ = mode_fault_ = suspended_ = false;
        fault_due_ = SimBus::never;
        sck_level_ = false;
        machine_down();
        outputs();
    }

    // ---- the lines out ----------------------------------------------------------

    /// The interrupt output (58.7, table 649): with SPE down the mode fault
    /// alone gets through.
    bool raised() const {
        const uint32_t ier = regs_.get(Ier::reg);
        const uint32_t sr = status();
        uint32_t up = sr & ier & Ier::reg.defined();
        if ((ier & Ier::eotie) != 0u) {
            up |= sr & (Sr::susp | Sr::txc);
        }
        return (enabled() ? up : up & Sr::modf) != 0u;
    }
    /// No request while TXTF stands (measured: a channel armed under the last
    /// run's TXTF waits until it is cleared, and loses no frame).
    bool dma_tx() const {
        return live() && regs_.has(Cfg1::reg, Cfg1::txdmaen) && !txtf_ && packet_wanted();
    }
    /// At the run's end what is left is asked for though it is no packet
    /// (58.4.14); after an overrun the frames that were lost as well, which
    /// read as zero: a receive block completes all the same (measured).
    bool dma_rx() const {
        return live() && regs_.has(Cfg1::reg, Cfg1::rxdmaen) &&
               (packet_ready() || (eot_ && (rx_.count != 0u || overrun_)));
    }

    // ---- the bus's side -----------------------------------------------------------

    uint32_t read(uint32_t offset, uint8_t bytes) {
        if (!gate_) {
            regs_.breach("read with its clock gate closed");
            return 0;
        }
        if (offset == Regs::Rxdr::reg.offset) {
            return read_data(bytes);
        }
        if (offset == Regs::Txdr::reg.offset) {
            return 0;
        }
        if (offset == Sr::reg.offset) {
            return status();
        }
        if (offset == Regs::Txcrc::reg.offset) {
            return tx_crc_;
        }
        if (offset == Regs::Rxcrc::reg.offset) {
            return rx_crc_;
        }
        return regs_.software_read(offset);
    }

    void write(uint32_t offset, uint32_t value, uint8_t bytes) {
        if (!gate_) {
            regs_.breach("written with its clock gate closed");
            return;
        }
        if (offset == Regs::Txdr::reg.offset) {
            write_data(value, bytes);
            return;
        }
        if (offset == Cr1::reg.offset) {
            write_control(value, bytes);
        } else if (offset == Ifcr::reg.offset) {
            clear_flags(value);
        } else if (offset == Cr2::reg.offset) {
            // "When the SPI must be disabled" (58.11.2); the silicon takes the
            // write all the same (measured), and counts by it from the next run.
            regs_.software_write(offset, value, bytes);
        } else {
            configure(offset, value, bytes);
        }
        judge_select();
        outputs();
        kick();
    }

    uint64_t next() const { return std::min({due_, release_, fault_due_}); }
    void run() {
        if (fault_due_ <= SimBus::now()) {
            fault_due_ = SimBus::never;
            if (faulty()) {
                raise_fault();
            }
        }
        if (release_ <= SimBus::now()) {
            release_ = SimBus::never;
            data_held_ = false;
            outputs();
        }
        if (due_ <= SimBus::now()) {
            master_step();
        }
    }

private:
    // ---- the configuration, read as the engine needs it ---------------------------

    bool enabled() const { return regs_.has(Cr1::reg, Cr1::spe); }
    bool live() const { return gate_ && enabled(); }
    bool master() const { return regs_.has(Cfg2::reg, Cfg2::master); }
    bool started() const { return regs_.has(Cr1::reg, Cr1::cstart); }
    bool ti() const { return regs_.get(Cfg2::reg, Cfg2::sp) == 1u; }
    bool cpol() const { return !ti() && regs_.has(Cfg2::reg, Cfg2::cpol); }
    bool cpha() const { return ti() || regs_.has(Cfg2::reg, Cfg2::cpha); }
    bool lsb_first() const { return !ti() && regs_.has(Cfg2::reg, Cfg2::lsbfrst); }
    int bits() const { return static_cast<int>(regs_.get(Cfg1::reg, Cfg1::dsize)) + 1; }
    uint32_t mask() const { return bits() == 32 ? ~uint32_t{0} : (uint32_t{1} << bits()) - 1u; }
    uint8_t frame_bytes() const { return static_cast<uint8_t>((bits() + 7) / 8); }
    uint8_t depth() const { return static_cast<uint8_t>(columns_.fifo_bytes / frame_bytes()); }
    uint8_t packet() const { return static_cast<uint8_t>(regs_.get(Cfg1::reg, Cfg1::fthlv) + 1u); }
    uint32_t size() const { return regs_.get(Cr2::reg, Cr2::tsize); }
    uint32_t comm() const { return regs_.get(Cfg2::reg, Cfg2::comm); }
    bool one_line() const { return comm() == 3u; }
    bool sends() const { return comm() <= 1u || (one_line() && regs_.has(Cr1::reg, Cr1::hddir)); }
    bool receives() const { return comm() == 0u || comm() == 2u || (one_line() && !regs_.has(Cr1::reg, Cr1::hddir)); }
    bool summing() const { return regs_.has(Cfg1::reg, Cfg1::crcen); }

    /// Half an SCK period in core cycles.
    uint32_t half() const {
        return std::max(1u, period() / 2u);
    }
    /// An SCK period in core cycles.
    uint32_t period() const {
        return (regs_.has(Cfg1::reg, Cfg1::bpass) ? 1u : 2u << regs_.get(Cfg1::reg, Cfg1::mbr)) * ratio_;
    }
    bool nss_output() const {
        return !ti() && !regs_.has(Cfg2::reg, Cfg2::ssm) && regs_.has(Cfg2::reg, Cfg2::ssoe);
    }
    int gap() const { return ti() ? 0 : static_cast<int>(regs_.get(Cfg2::reg, Cfg2::midi)); }
    bool pulses() const { return nss_output() && regs_.has(Cfg2::reg, Cfg2::ssom) && gap() > 1; }
    int lead() const { return nss_output() ? static_cast<int>(regs_.get(Cfg2::reg, Cfg2::mssi)) : 0; }
    /// The internal select, active when it equals SSIOP: the pad or SSI
    /// (58.4.7).
    bool selected() const {
        const bool level = regs_.has(Cfg2::reg, Cfg2::ssm) ? regs_.has(Cr1::reg, Cr1::ssi) : nss.seen;
        return level == regs_.has(Cfg2::reg, Cfg2::ssiop);
    }
    /// A client hears the wire: selected, and under the hardware select only
    /// from an edge of it on (58.4.7's note).
    bool listening() const { return selected() && (regs_.has(Cfg2::reg, Cfg2::ssm) || joined_); }

    // ---- the status register, computed -------------------------------------------

    /// Room for one packet, or for what is left of the run while something is.
    /// With the run written whole it is room for a packet again: TXTF does not
    /// bring TXP down (measured).
    bool packet_wanted() const {
        if (!enabled()) {
            return true;   // "TXP is set despite SPI TxFIFO becomes inaccessible" (58.11.6)
        }
        if (!sends()) {
            return false;
        }
        const uint32_t room = depth() - taken();
        const uint32_t left = size() > written_ ? std::min<uint32_t>(packet(), size() - written_) : packet();
        return room >= left;
    }
    /// The places taken in the transmit FIFO. A client's next answer stands at
    /// its shifter already and keeps its place until the frame begins: sixteen
    /// bytes fill the FIFO, selected or not (measured).
    uint32_t taken() const { return tx_.count + (!master() && fresh_ && !frame_is_crc_ ? 1u : 0u); }
    bool packet_ready() const { return rx_.count >= packet(); }
    uint32_t status() const {
        uint32_t sr = 0;
        const bool in = packet_ready();
        const bool out = packet_wanted();
        sr |= Sr::rxp.of(in);
        sr |= Sr::txp.of(out);
        sr |= Sr::dxp.of(in && out);
        sr |= Sr::eot.of(eot_);
        sr |= Sr::txtf.of(txtf_);
        sr |= Sr::udr.of(underrun_);
        sr |= Sr::ovr.of(overrun_);
        sr |= Sr::crce.of(crc_error_);
        sr |= Sr::tifre.of(frame_error_);
        sr |= Sr::modf.of(mode_fault_);
        sr |= Sr::susp.of(suspended_);
        sr |= Sr::txc.of(!enabled() || (size() != 0u ? eot_ : tx_.count == 0u && !running_ && !begun_));
        const uint32_t held = static_cast<uint32_t>(rx_.count) * frame_bytes();
        sr |= Sr::rxwne.of(held >= 4u);
        sr |= Sr::rxplvl.of(bits() > 16 ? 0u : rx_.count % (4u / frame_bytes()));
        sr |= Sr::ctsize.of(left_ - ahead_);
        return sr;
    }

    // ---- the data registers ---------------------------------------------------------

    /// How many frames an access carries, 0 for one narrower than a frame.
    uint8_t carried(uint8_t bytes) const {
        const uint8_t alone = static_cast<uint8_t>(std::bit_ceil(frame_bytes()));
        return static_cast<uint8_t>(bytes / alone);
    }
    uint32_t read_data(uint8_t bytes) {
        if (!enabled()) {
            regs_.breach("RXDR read with SPE down");
            return 0;
        }
        const uint8_t n = carried(bytes);
        if (n == 0u) {
            regs_.breach("RXDR read by less than a frame");
            return 0;
        }
        uint32_t v = 0;
        for (uint8_t i = 0; i < n; ++i) {
            if (rx_.count == 0u) {
                ++counts_.empty_reads;   // "the redundant data are read as zero"
                continue;
            }
            v |= rx_.pop() << (i * 8u * (bytes / n));
        }
        outputs();   // RDY
        return v;
    }
    void write_data(uint32_t value, uint8_t bytes) {
        if (!enabled()) {
            regs_.breach("TXDR written with SPE down");
            return;
        }
        const uint8_t n = carried(bytes);
        if (n == 0u) {
            regs_.breach("TXDR written by less than a frame");
            return;
        }
        for (uint8_t i = 0; i < n; ++i) {
            // Past the run, or with the TXTF of the run before still standing:
            // the write goes nowhere, and clearing TXTF after it does not bring
            // the frame back (both measured).
            if (txtf_ || (size() != 0u && written_ == size())) {
                ++counts_.past;
                continue;
            }
            if (taken() == depth()) {
                regs_.breach("TXDR written with no room in the transmit FIFO");
                return;
            }
            tx_.push((value >> (i * 8u * (bytes / n))) & mask());
            ++written_;
            if (size() != 0u && written_ == size()) {
                txtf_ = true;
                regs_.set(Ier::reg, Ier::txpie, 0);   // 58.11.5
                regs_.set(Ier::reg, Ier::dxpie, 0);
            }
        }
        load_slave();
        outputs();
        kick();
    }

    // ---- control ----------------------------------------------------------------------

    void write_control(uint32_t value, uint8_t bytes) {
        const uint32_t before = regs_.get(Cr1::reg);
        if (mode_fault_) {
            value &= ~Cr1::spe;   // "blocked until MODF is cleared"
        }
        if ((value & Cr1::cstart & ~before) != 0u && !enabled()) {
            regs_.breach("CSTART set with SPE down");
            value &= ~Cr1::cstart;
        }
        if ((value & Cr1::iolock & ~before) != 0u && enabled()) {
            regs_.breach("IOLOCK set with SPE set");
            value &= ~Cr1::iolock;
        }
        regs_.software_write(Cr1::reg.offset, value, bytes);
        const bool suspend = regs_.has(Cr1::reg, Cr1::csusp);
        regs_.set(Cr1::reg, Cr1::csusp, 0);
        const uint32_t now = regs_.get(Cr1::reg);
        if ((now & ~before & Cr1::spe) != 0u) {
            power_up();
        }
        if ((before & ~now & Cr1::spe) != 0u) {
            if (running_ && half_ >= 0) {
                if (eot_) {
                    if (!cpha()) {
                        regs_.breach("disabled between EOT and the last edge: the last clock pulse is cut");
                    }
                } else {
                    ++counts_.cut;
                }
            }
            machine_down();
        }
        if (suspend && live() && master() && started()) {
            stopping_ = true;
            if (!running_) {
                suspended();
            }
        }
        if (((now ^ before) & Cr1::ssi) != 0u) {
            select_moved();
        }
    }
    /// SPE rises: the last run's flags go, the count is the register's, and
    /// the configuration is judged whole.
    void power_up() {
        eot_ = overrun_ = underrun_ = crc_error_ = false;
        machine_down();
        left_ = size();
        ahead_ = 0;
        const auto forbids = [this](bool wrong, const char* what) {
            if (wrong) {
                regs_.breach(std::string("SPE set over ") + what);
            }
        };
        forbids(bits() < 4, "a frame of less than four bits");
        forbids(packet() * frame_bytes() > columns_.fifo_bytes / 2u, "a packet of more than half the FIFO");
        forbids(regs_.has(Cfg2::reg, Cfg2::afcntr) && !master(), "AFCNTR in a client");
        forbids(regs_.has(Cfg2::reg, Cfg2::ssoe) && !master(), "SSOE in a client");
        forbids(regs_.has(Cfg2::reg, Cfg2::rdiom) && bits() < 8, "RDIOM with frames under 8 bits");
        forbids(master() && period() == 1u, "a clock faster than this model's core can follow");
        if (summing()) {
            forbids((crc_bits() % bits()) != 0 || crc_bits() > columns_.max_bits, "a CRCSIZE that is no multiple of DSIZE");
            forbids(size() == 0xFFFFu, "TSIZE 0xFFFF with the CRC on");
            forbids(!regs_.has(Cr1::reg, Cr1::crc33_17) && degree() < bits(), "a polynomial no longer than the frame");
        }
        load_slave();
    }
    /// SPE down, or the state machine started again: the FIFOs flushed, the
    /// checksums at their patterns.
    void machine_down() {
        tx_ = rx_ = {};
        running_ = stopping_ = frozen_ = false;
        regs_.set(Cr1::reg, Cr1::cstart, 0);
        due_ = release_ = SimBus::never;
        fresh_ = begun_ = armed_ = joined_ = data_held_ = false;
        count_ = 0;
        written_ = left_ = ahead_ = 0;
        crc_left_ = 0;
        crc_in_ = 0;
        frame_is_crc_ = false;
        under_way_ = false;
        late_ = -1;
        last_in_ = 0;
        tx_crc_ = regs_.has(Cr1::reg, Cr1::tcrcini) ? crc_mask() : 0u;
        rx_crc_ = regs_.has(Cr1::reg, Cr1::rcrcini) ? crc_mask() : 0u;
        select_level_ = false;
        sck_level_ = cpol();
    }
    /// CFG1, CFG2, IER, CRCPOLY, UDRDR and the I2S's: what SPE or IOLOCK
    /// protects is told and not taken.
    void configure(uint32_t offset, uint32_t value, uint8_t bytes) {
        const bool frozen = (enabled() && offset != Ier::reg.offset) ||
                            (offset == Cfg2::reg.offset && regs_.has(Cr1::reg, Cr1::iolock));
        if (frozen) {
            if (value != regs_.software_read(offset)) {
                regs_.breach(std::string(name_of(offset)) + (enabled() ? " written with SPE set" : " written with IOLOCK set"));
            }
            return;
        }
        if (columns_.max_bits == 16u) {   // what the smaller class has not got reads as zero
            if (offset == Cfg1::reg.offset) {
                value &= ~(Cfg1::dsize.of(16) | Cfg1::crcsize.of(16));
            } else if (offset == Regs::Crcpoly::reg.offset || offset == Regs::Udrdr::reg.offset) {
                value &= 0xFFFFu;
            }
        }
        if (offset == Cfg1::reg.offset && !columns_.sampling_delay) {
            value &= ~Cfg1::drds;
        }
        regs_.software_write(offset, value, bytes);
        sck_level_ = cpol();
    }
    static const char* name_of(uint32_t offset) {
        for (uint8_t i = 0; i < Regs::block.register_count; ++i) {
            if (Regs::block.registers[i].offset == offset) {
                return Regs::block.registers[i].name;
            }
        }
        return "an address with no register";
    }
    void clear_flags(uint32_t v) {
        eot_ = eot_ && (v & Ifcr::eotc) == 0u;
        txtf_ = txtf_ && (v & Ifcr::txtfc) == 0u;
        underrun_ = underrun_ && (v & Ifcr::udrc) == 0u;
        overrun_ = overrun_ && (v & Ifcr::ovrc) == 0u;
        crc_error_ = crc_error_ && (v & Ifcr::crcec) == 0u;
        frame_error_ = frame_error_ && (v & Ifcr::tifrec) == 0u;
        mode_fault_ = mode_fault_ && (v & Ifcr::modfc) == 0u;
        suspended_ = suspended_ && (v & Ifcr::suspc) == 0u;
        load_slave();   // the answers go on once UDR is down (58.5.2)
        if ((v & ~Ifcr::reg.defined()) != 0u) {
            regs_.breach("IFCR written with a reserved bit set");
        }
    }

    // ---- the select and the mode fault ----------------------------------------------------

    void select_moved() {
        judge_select();
        if (!live() || master()) {
            return;
        }
        if (selected()) {
            joined_ = true;
        } else if (!ti() && (count_ != 0 || begun_)) {
            ++counts_.broken;
            count_ = 0;
            begun_ = fresh_ = false;
            load_slave();
        }
        if (!ti() && !cpha() && count_ == 0 && fresh_) {
            put_bit(0);
        }
        outputs();
    }
    /// 58.5.2, and measured: a master whose select input stands active faults
    /// as soon as it is configured, SPE or not.
    bool faulty() const { return gate_ && master() && !ti() && !nss_output() && selected(); }
    void judge_select() {
        fault_due_ = !faulty() ? SimBus::never : std::min(fault_due_, SimBus::now() + fault_delay);
    }
    void raise_fault() {
        mode_fault_ = true;
        machine_down();
        regs_.set(Cr1::reg, Cr1::spe, 0);
        regs_.set(Cr1::reg, Cr1::iolock, 0);
        regs_.set(Cfg2::reg, Cfg2::master, 0);
        outputs();
    }

    void outputs() {
        const bool m = master();
        const bool on = gate_ && (enabled() || (m && regs_.has(Cfg2::reg, Cfg2::afcntr)));
        const bool swap = regs_.has(Cfg2::reg, Cfg2::ioswp);
        const bool active = regs_.has(Cfg2::reg, Cfg2::ssiop);
        const bool answers = live() && !m && sends() && (ti() ? data_held_ : listening());
        const bool out = m ? on && sends() : answers;
        // One data line driven, the other left to the far end.
        SimSignal& mine = m != swap ? mosi : miso;
        SimSignal& theirs = m != swap ? miso : mosi;
        SimPads::update(theirs, false, theirs.level);
        SimPads::update(nss, on && m && (ti() || nss_output()), ti() ? select_level_ : select_level_ == active);
        SimPads::update(mine, out, data_level_);
        SimPads::update(rdy, live() && !m && regs_.has(Cfg2::reg, Cfg2::rdiom),
                        ready() != regs_.has(Cfg2::reg, Cfg2::rdiop));
        SimPads::update(sck, on && m, sck_level_);
    }

    // ---- RDY (58.4.8) -------------------------------------------------------------------------

    /// The room in frames at which a client says it is not ready, on either
    /// FIFO: "nearly empty", "nearly full".
    static constexpr uint32_t pessimism = 2;

    bool ready() const {
        const bool counted = size() != 0u;
        const bool fed = !sends() || (counted && written_ == size()) || tx_.count > pessimism;
        const uint32_t room = depth() - rx_.count;
        const bool roomy = !receives() || (counted && left_ <= room) || room > pessimism;
        return fed && roomy;
    }
    bool held_off() const {
        return regs_.has(Cfg2::reg, Cfg2::rdiom) && rdy.seen == regs_.has(Cfg2::reg, Cfg2::rdiop);
    }
    void ready_moved() { resume(); }
    void resume() {
        if (frozen_ && ratio_ != 0u && !held_off()) {
            frozen_ = false;
            due_ = SimBus::now() + half();
        } else if (running_ && due_ == SimBus::never && ratio_ != 0u && !frozen_) {
            due_ = SimBus::now() + half();
        }
        kick();
    }

    // ---- bits -----------------------------------------------------------------------------

    int place(int k) const { return lsb_first() && !frame_is_crc_ ? k : bits() - 1 - k; }
    void put_bit(int k) { data_level_ = ((shift_out_ >> place(k)) & 1u) != 0u; }
    bool wire_in() const {
        const bool own = one_line();
        const bool on_mosi = (master() == own) != regs_.has(Cfg2::reg, Cfg2::ioswp);
        return on_mosi ? mosi.seen : miso.seen;
    }
    void sample(int k) {
        if (k == 0) {
            shift_in_ = 0;
        }
        shift_in_ |= wire_in() ? uint32_t{1} << place(k) : 0u;
    }

    // ---- frames ------------------------------------------------------------------------------

    bool run_over() const { return size() != 0u && left_ == 0u; }
    /// Whether there is a frame to shift next: the checksum's, or a datum of
    /// the run.
    bool has_frame() const {
        if (crc_left_ != 0u) {
            return true;
        }
        return !run_over() && (!sends() || tx_.count != 0u);
    }
    /// The next frame into the shifter.
    void take_frame() {
        frame_is_crc_ = crc_left_ != 0u;
        if (frame_is_crc_) {
            // The most significant bits first (58.5.3).
            --crc_left_;
            shift_out_ = (crc_framed(tx_crc_) >> (static_cast<int>(crc_left_) * bits())) & mask();
        } else if (sends()) {
            shift_out_ = tx_.pop();
        }
    }
    /// The last bit sampled: the frame counted, checked and kept.
    void frame_in() {
        const uint32_t frame = shift_in_;
        if (frame_is_crc_) {
            crc_in_ = crc_in_ << bits() | frame;
            if (crc_left_ == 0u) {
                crc_error_ = crc_error_ || (receives() && (crc_in_ & low_bits(crc_bits())) != crc_framed(rx_crc_));
                eot_ = true;
            }
            return;
        }
        ++counts_.frames;
        last_in_ = receives() ? frame : 0u;
        if (summing()) {
            tx_crc_ = crc_of(tx_crc_, shift_out_);
            rx_crc_ = crc_of(rx_crc_, frame);
        }
        if (receives()) {
            if (overrun_ || rx_.count == depth()) {
                overrun_ = true;
                ++counts_.lost;
            } else {
                rx_.push(frame);
            }
        }
        ahead_ = 0;
        if (size() != 0u && --left_ == 0u) {
            if (summing()) {
                crc_left_ = static_cast<uint8_t>(crc_bits() / bits());
                crc_in_ = 0;
            } else {
                eot_ = true;
            }
        }
    }

    // ---- the checksum (58.5.3) -----------------------------------------------------------------

    static constexpr uint64_t low_bits(int n) { return (uint64_t{1} << n) - 1u; }
    int crc_bits() const { return static_cast<int>(regs_.get(Cfg1::reg, Cfg1::crcsize)) + 1; }
    /// The polynomial's degree, which is the calculators' width.
    int degree() const {
        if (regs_.has(Cr1::reg, Cr1::crc33_17)) {
            return columns_.max_bits;
        }
        const uint32_t polynomial = regs_.get(Regs::Crcpoly::reg);
        return polynomial == 0u ? 0 : 31 - std::countl_zero(polynomial);
    }
    uint32_t crc_mask() const { return static_cast<uint32_t>(low_bits(degree())); }
    /// A checksum as its CRCSIZE bits on the wire: its top ones, or itself
    /// with zeros after it.
    uint64_t crc_framed(uint32_t crc) const {
        const int spare = crc_bits() - degree();
        return spare >= 0 ? uint64_t{crc} << spare : uint64_t{crc} >> -spare;
    }
    uint32_t crc_of(uint32_t crc, uint32_t frame) const {
        const int width = degree();
        const uint32_t polynomial = regs_.get(Regs::Crcpoly::reg) & crc_mask();
        for (int k = 0; k < bits(); ++k) {
            const int at = lsb_first() ? k : bits() - 1 - k;
            const bool in = ((frame >> at) & 1u) != 0u;
            const bool out = ((crc >> (width - 1)) & 1u) != 0u;
            crc = ((crc << 1) ^ (in != out ? polynomial : 0u)) & crc_mask();
        }
        return crc;
    }

    // ---- the master's engine ------------------------------------------------------------------------

    /// The first edge is lead() + 1 SCK periods after the select (figure 822;
    /// measured), half a period less with CPHA = 1.
    int select_at() const { return -2 * lead() - 1; }
    /// The half period a run begins with: the select, or where it would be,
    /// four SCK periods after CSTART.
    int run_from() const { return ti() ? -2 : select_at() - 8; }

    void kick() {
        if (!live() || !master() || !started() || running_ || ratio_ == 0u || stopping_) {
            return;
        }
        if (suspended_ || !has_frame() || (full() && masrx())) {
            return;
        }
        running_ = true;
        half_ = under_way_ ? (ti() ? -2 : -1) : run_from();
        under_way_ = true;
        due_ = SimBus::now() + half();
    }
    bool masrx() const { return receives() && regs_.has(Cr1::reg, Cr1::masrx); }
    bool full() const { return rx_.count == depth(); }

    void master_bit(int k) {
        if (sck.pads.empty()) {   // no clock comes back: sent, and nothing received or ended
            if (k == bits() - 1 && left_ > 1u) {
                --left_;
            }
            return;
        }
        sample(k);
        if (k == bits() - 1) {
            frame_in();
            if (eot_) {
                regs_.set(Cr1::reg, Cr1::cstart, 0);
            }
        }
    }
    void master_step() {
        const int n = bits();
        // DRDS (58.11.3): the bit is taken half a period after its edge, "just
        // at the end of the bit validity interval", so ahead of what the next
        // edge moves; the frame and its checksum come as late.
        if (late_ >= 0) {
            master_bit(std::exchange(late_, -1));
        }
        if (half_ >= 0 && half_ < 2 * n - 1 && held_off()) {
            frozen_ = true;
            due_ = SimBus::never;
            ++counts_.held;
            return;
        }
        const int end = 2 * n + (run_over() && crc_left_ == 0u ? 0 : 2 * gap());
        if (half_ == end) {
            end_frame();
            return;
        }
        if (half_ < 0) {
            if (ti()) {   // the pulse, one clock period before the first bit
                select_level_ = true;
                sck_level_ = half_ == -2;
            } else if (half_ == select_at() || half_ == -1) {
                select_level_ = nss_output();
            }
        } else if (half_ < 2 * n) {
            const int k = half_ / 2;
            if (half_ == 0) {
                take_frame();
            }
            if (half_ % 2 == 0) {
                put_bit(k);
                sck_level_ = cpol() != cpha();
                if (ti()) {
                    select_level_ = k == n - 1 && another();
                }
            } else {
                if (regs_.has(Cfg1::reg, Cfg1::drds)) {
                    late_ = k;
                } else {
                    master_bit(k);
                }
                sck_level_ = cpol() == cpha();
            }
        } else {
            sck_level_ = cpol();
            // SSOM: inactive for MIDI - 1 periods between two frames.
            if (pulses() && half_ == 2 * n + 1) {
                select_level_ = false;
            }
            if (pulses() && half_ == end - 1) {
                select_level_ = true;
            }
        }
        ++half_;
        due_ += half();
        outputs();
    }
    /// Whether another frame follows the one that is ending, with no pause.
    bool another() const {
        const bool last = size() != 0u && left_ == 1u && !frame_is_crc_;
        if (stopping_ || (frame_is_crc_ && crc_left_ == 0u)) {
            return false;
        }
        return last ? summing() : has_frame();
    }
    void end_frame() {
        sck_level_ = cpol();
        if (eot_ || stopping_ || !has_frame() || (full() && masrx())) {
            running_ = false;
            due_ = SimBus::never;
            if (stopping_) {
                suspended();
            } else if (eot_) {
                select_level_ = false;
            } else if (full() && masrx()) {
                suspended_ = true;   // CSTART stays: "temporary suspended by automatic suspend"
            }
        } else {
            half_ = 0;   // the next frame's first half period is this instant
        }
        outputs();
    }
    void suspended() {
        stopping_ = false;
        suspended_ = true;
        select_level_ = false;
        regs_.set(Cr1::reg, Cr1::cstart, 0);
        outputs();
    }

    // ---- the slave's engine ---------------------------------------------------------------------------

    /// A frame out of the FIFO into an idle shifter: at a write, at the
    /// enable, at the last sample of the frame before.
    void load_slave() {
        if (!live() || master() || fresh_ || begun_ || underrun_) {
            return;
        }
        if (crc_left_ == 0u && (run_over() || !sends() || tx_.count == 0u)) {
            return;
        }
        take_frame();
        fresh_ = true;
        if (!ti() && !cpha() && sck.seen == cpol()) {
            put_bit(0);
        }
    }

    void sck_moved() {
        if (!live() || master()) {
            return;
        }
        if (ti()) {
            ti_edge(sck.seen);
            outputs();
            return;
        }
        if (!listening()) {
            return;
        }
        const bool leading = sck.seen != cpol();
        if (leading == cpha()) {                    // the edge that puts a bit out
            if (cpha() && count_ == 0) {
                begin_slave();
            }
            if (cpha() || count_ != 0) {
                put_bit(count_);
            } else if (fresh_) {
                put_bit(0);
            }
        } else {
            if (count_ == 0) {
                begin_slave();
            }
            sample(count_);
            if (++count_ == bits()) {
                end_slave();
            }
        }
        outputs();
    }
    /// A frame begins: with an answer, or with what the under-run puts there
    /// (58.5.2, figure 826).
    void begin_slave() {
        if (begun_) {
            return;
        }
        begun_ = true;
        if (counts_early && ahead_ < left_) {
            ++ahead_;
        }
        if (fresh_ || run_over()) {
            return;
        }
        frame_is_crc_ = false;
        if (!sends()) {
            return;
        }
        ++counts_.stale;
        shift_out_ = stand_in();
        underrun_ = true;
        if (!cpha()) {
            put_bit(0);
        }
    }
    void end_slave() {
        const bool told = !run_over() || frame_is_crc_;
        count_ = 0;
        begun_ = fresh_ = false;
        if (told) {
            frame_in();
        }
        load_slave();
        if (!fresh_ && !ti() && !cpha() && sends() && !run_over()) {
            // What the next frame will begin with stands on the wire already.
            shift_out_ = stand_in();
            put_bit(0);
        }
    }
    /// What goes out for a frame nobody wrote (58.5.2, figure 826): the last
    /// frame received, or the pattern, which one accidental frame precedes.
    uint32_t stand_in() const {
        if (regs_.has(Cfg1::reg, Cfg1::udrcfg)) {
            return last_in_;
        }
        return (underrun_ ? regs_.get(Regs::Udrdr::reg) : accident) & mask();
    }

    /// The TI protocol at a client: a frame follows the clock period in which
    /// NSS was high, and a pulse inside a frame is an error (58.5.2).
    void ti_edge(bool rising) {
        if (rising) {
            if (armed_) {
                armed_ = false;
                count_ = 0;
                begin_slave();
                release_ = SimBus::never;
                data_held_ = true;
            }
            if (begun_) {
                put_bit(count_);
            }
            return;
        }
        const bool pulse = nss.seen;
        if (begun_) {
            sample(count_);
            if (++count_ == bits()) {
                end_slave();
                // 58.5.1: half a period of this end's own baud rate and two to
                // four kernel cycles.
                release_ = SimBus::now() + half() + 4u * ratio_;
            } else if (pulse) {
                frame_error_ = true;
                ++counts_.broken;
                begun_ = fresh_ = false;
                count_ = 0;
                load_slave();
                return;   // the pulse is ignored, the next one waited for
            }
        }
        armed_ = armed_ || pulse;
    }

    /// The accidental frame of an under-run (figure 826), in whose place an
    /// STM32H562 was seen to send zeros: nothing a program may count on.
    static constexpr uint32_t accident = 0x9D6B'35A7;
    /// From the select to MODF, in core cycles; the manual gives no figure.
    static constexpr uint32_t fault_delay = 40;

    const SpiV5Class columns_;
    SimRegisters regs_;
    bool gate_ = false;
    uint32_t ratio_ = 1;

    SimSpiV5Fifo tx_{};
    SimSpiV5Fifo rx_{};
    uint32_t written_ = 0;    ///< frames of the run the transmit FIFO has taken
    uint32_t left_ = 0;       ///< CTSIZE
    uint32_t ahead_ = 0;      ///< frames it has counted before their end (counts_early)

    bool eot_ = false;
    bool txtf_ = false;
    bool overrun_ = false;
    bool underrun_ = false;
    bool crc_error_ = false;
    bool frame_error_ = false;
    bool mode_fault_ = false;
    bool suspended_ = false;
    uint64_t fault_due_ = SimBus::never;

    // The shifter, one for both roles.
    uint32_t shift_out_ = 0;
    uint32_t shift_in_ = 0;
    uint32_t last_in_ = 0;
    bool data_level_ = false;
    bool sck_level_ = false;
    bool select_level_ = false;   ///< the NSS output: active, or TI's pulse

    // The master's run.
    bool running_ = false;
    bool stopping_ = false;    ///< CSUSP asked for: the frame on the wire is the last
    bool frozen_ = false;      ///< stopped by RDY, inside a frame
    bool under_way_ = false;   ///< this run has begun: a pause in it has no lead
    int half_ = 0;
    int late_ = -1;            ///< DRDS: the bit still to be taken
    uint64_t due_ = SimBus::never;

    // The slave's.
    bool joined_ = false;      ///< an edge of the hardware select seen since SPE
    bool fresh_ = false;       ///< the shifter holds a frame not yet begun
    bool begun_ = false;
    bool armed_ = false;       ///< TI: the pulse seen, the frame next
    bool data_held_ = false;   ///< TI: the data line driven
    int count_ = 0;
    uint64_t release_ = SimBus::never;

    // The checksum.
    uint32_t tx_crc_ = 0;
    uint32_t rx_crc_ = 0;
    uint64_t crc_in_ = 0;
    uint8_t crc_left_ = 0;     ///< checksum frames still to begin
    bool frame_is_crc_ = false;

    Counts counts_{};
};

// =============================================================================
// The chip
// =============================================================================

/// The kernel clocks of the simulated chip, a core of 64 MHz beside them: an
/// oscillator, a PLL's output, and the core's own clock; `other` is a source
/// one instance alone reaches.
enum class SimSpiKernel : uint8_t { hsi, pll, core, other };

/// The table SpiV5 stands on in a test (SpiV5Chip): four instances, 1 and 2
/// of the larger class (32 bits, 16 bytes a FIFO), 3 and 4 of the smaller (16
/// bits, 8 bytes).
struct SimSpi5 : SimChip {
    using SpiKernel = SimSpiKernel;
    using PinPull = SimPull;

    static constexpr uint8_t instances = 4;
    static constexpr uint32_t dma_max_bytes = 65535;
    /// The core's rate, which every ratio below is written for.
    static constexpr uint32_t core_hz = 64'000'000;

    template <uint8_t n>
    static SimSpiV5& model() {
        static_assert(n >= 1u && n <= instances);
        return models_[n - 1u];
    }

    template <uint8_t n>
    static constexpr bool present() {
        return n >= 1u && n <= instances;
    }
    template <uint8_t n>
    static SpiV5Regs::Block<SimWord>& regs() {
        return model<n>().block;
    }
    template <uint8_t n>
    static constexpr uint8_t irq() {
        return static_cast<uint8_t>(24u + n);
    }
    template <uint8_t n>
    static constexpr SpiV5Class instance_class() {
        return n <= 2u ? larger : smaller;
    }
    template <uint8_t n>
    static constexpr bool has_i2s() {
        return n <= 2u;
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

    // ---- the kernel clock: code 0 is the core's, 1 the PLL's, 3 the HSI's ------

    static constexpr SpiKernel kernel_default = SpiKernel::hsi;
    template <uint8_t n>
    static void kernel_clock(uint8_t code) {
        SimBus::idle();
        codes_[n - 1u] = code;
        clocks<n>();
    }
    template <uint8_t n>
    static uint8_t kernel_clock() {
        SimBus::idle();
        return codes_[n - 1u];
    }
    template <uint8_t n>
    static constexpr uint8_t kernel_code(SpiKernel k) {
        switch (k) {
            case SpiKernel::core: return 0;
            case SpiKernel::pll: return 1;
            case SpiKernel::hsi: return 3;
            case SpiKernel::other: return n == 4u ? 4u : 0xFFu;
        }
        return 0xFF;
    }
    /// False when a test has moved the selector ahead of instance n's.
    template <uint8_t n>
    static bool kernel_sound(SpiKernel k) {
        SimBus::idle();
        return k != SpiKernel::hsi || !hsi_diverted;
    }
    static inline bool hsi_diverted = false;
    static constexpr bool kernel_follows_core(SpiKernel k) { return k == SpiKernel::core; }
    template <typename Clock>
    static constexpr bool kernel_runs(SpiKernel k) {
        return k != SpiKernel::other;
    }
    template <typename Clock, uint8_t n>
    static constexpr uint32_t kernel_hz(SpiKernel k) {
        return core_hz / cycles_of(kernel_code<n>(k));
    }
    template <typename Clock, uint8_t n>
    static constexpr bool kernel_within_ceiling(SpiKernel) {
        return true;
    }
    /// The clock of instance n's kernel stopped, or back: what a program does
    /// that turns its source off.
    template <uint8_t n>
    static void kernel_stopped(bool stopped) {
        stopped_[n - 1u] = stopped;
        clocks<n>();
    }

    // ---- the pads --------------------------------------------------------------------

    /// Every signal at function 5, on the pads join() routes.
    template <uint8_t n>
    static constexpr bool pad_carries(SpiV5Signal s, const PinSel& p) {
        const auto at = static_cast<uint8_t>(s);
        return p.function == SimPinFunction::af5 && at < 5u && pads[n - 1u][at].index() == p.name().index();
    }
    template <uint8_t n>
    static constexpr bool has_ready_pad() {
        return n <= 3u;
    }
    /// PC10 is the slow one.
    static constexpr uint32_t sck_ceiling_hz(const PinSel& sck) {
        return sck.port == 'C' ? 3'000'000u : 32'000'000u;
    }

    template <uint8_t n>
    static constexpr uint8_t dma_rx_request() {
        return static_cast<uint8_t>(14u + 2u * n);
    }
    template <uint8_t n>
    static constexpr uint8_t dma_tx_request() {
        return static_cast<uint8_t>(15u + 2u * n);
    }

    /// The machine at time zero, the four instances on its bus, its pads, its
    /// interrupt lines and its DMA.
    static void reset(const SimPace& pace = {}, const SimDmaPace& dma = {}) {
        SimChip::reset(pace, dma);
        hsi_diverted = false;
        codes_ = {};
        stopped_ = {};
        join<1>();
        join<2>();
        join<3>();
        join<4>();
    }

private:
    static constexpr SpiV5Class larger{.max_bits = 32, .fifo_bytes = 16, .sampling_delay = true};
    static constexpr SpiV5Class smaller{.max_bits = 16, .fifo_bytes = 8, .sampling_delay = false};
    /// SCK, MISO, MOSI, NSS, RDY of each instance.
    static constexpr std::array<std::array<SimPadName, 5>, instances> pads{{
        {{{'A', 5}, {'A', 6}, {'A', 7}, {'A', 4}, {'A', 8}}},
        {{{'B', 13}, {'B', 14}, {'B', 15}, {'B', 12}, {'B', 11}}},
        {{{'C', 10}, {'C', 11}, {'C', 12}, {'C', 9}, {'C', 8}}},
        {{{'D', 10}, {'D', 11}, {'D', 12}, {'D', 9}, {'D', 8}}},
    }};

    static constexpr uint32_t cycles_of(uint8_t code) { return code == 0u ? 1u : code == 1u ? 2u : 4u; }
    template <uint8_t n>
    static void clocks() {
        model<n>().kernel(stopped_[n - 1u] || codes_[n - 1u] > 4u ? 0u : cycles_of(codes_[n - 1u]));
    }

    template <uint8_t n>
    static void join() {
        SimSpiV5& m = model<n>();
        SimPads::route(pads[n - 1u][0], 5, m.sck);
        SimPads::route(pads[n - 1u][1], 5, m.miso);
        SimPads::route(pads[n - 1u][2], 5, m.mosi);
        SimPads::route(pads[n - 1u][3], 5, m.nss);
        if (has_ready_pad<n>()) {
            SimPads::route(pads[n - 1u][4], 5, m.rdy);
        }
        m.power_on();
        clocks<n>();
        SimBus::attach(m, &m.block, sizeof m.block);
        SimBus::wire(irq<n>(), [](const void* self) { return static_cast<const SimSpiV5*>(self)->raised(); }, &m);
        SimDma::request(dma_rx_request<n>(), [](const void* self) { return static_cast<const SimSpiV5*>(self)->dma_rx(); },
                        &m);
        SimDma::request(dma_tx_request<n>(), [](const void* self) { return static_cast<const SimSpiV5*>(self)->dma_tx(); },
                        &m);
    }

    static inline std::array<uint8_t, instances> codes_{};
    static inline std::array<bool, instances> stopped_{};
    static inline std::array<SimSpiV5, instances> models_{
        {{"SPI1", larger}, {"SPI2", larger}, {"SPI3", smaller}, {"SPI4", smaller}}};
};

static_assert(SpiV5Chip<SimSpi5>);

} // namespace brio
