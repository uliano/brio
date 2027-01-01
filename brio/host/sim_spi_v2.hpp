/*
 * sim_spi_v2.hpp
 *
 * ST's SPI, version 2, made of RAM: the peripheral that
 * brio/st/spi_v2.hpp drives, shifting real frames bit by bit over the
 * simulated pads (brio/host/sim_pads.hpp), so that two instances joined by
 * four jumpers talk to each other on a PC as two do on a bench. Beside it
 * SimSpiV2Chip, the chip's table that puts the driver on three such
 * instances and their two I2S extensions.
 *
 *     using Clock = brio::SimClock<64'000'000>;
 *     using Host = brio::SpiV2Host<brio::SimSpiV2Chip, 1, host_pins>;
 *     brio::SimSpiV2Chip::reset({.access = 2});         // the machine at time zero
 *     brio::SimPads::join({'A', 5}, {'B', 13});         // SCK, and so on
 *     Host::init(Clock{}, 1'000'000);                   // the driver, unchanged
 *
 * The model is written from the manual (RM0090 Rev 22 chapter 28) over the
 * register description the driver uses, and from what was measured on
 * silicon where the manual is silent (docs/st/spi_v2.md). It is meant to be
 * no kinder than the silicon: where neither says when something happens, it
 * happens at the worst moment.
 *
 * TIME. The baud rate generator divides the instance's own bus clock, a
 * cycle of which is `bus_cycles` of the core's, so half an SCK period is
 * 2^BR of them. A frame of n bits is 2n half periods numbered from 0: half
 * period 2k begins with bit k put on the wire, 2k + 1 with bit k sampled.
 * With CPHA = 0 the SCK edges are at 1 to 2n, with CPHA = 1 at 0 to 2n - 1;
 * the next frame begins at 2n when the transmit buffer holds one.
 *
 * THE FLAGS, by 28.3.7 and the figures of 28.3.5:
 *   - TXE rises when the buffer goes to the shifter, "during the first bit
 *     transmission": in a master as the frame begins, in a slave with its
 *     first bit sampled;
 *   - RXNE rises "on the last sampling clock edge", at 2n - 1, so in the
 *     CPHA = 0 modes half a bit before the frame's last edge, and a master's
 *     BSY falls with it when no frame waits (measured on an STM32F446RE);
 *   - BSY rises two bus cycles after the store that starts a frame ("there
 *     is a 2 APB clock period delay between the write operation to SPI_DR and
 *     the BSY bit setting"), is up for as long as a receive-only master has
 *     SPE, and never up in a master receiving on one line; a slave's is down
 *     between two frames.
 *
 * WHAT IT REPORTS as a breach, beside what the registers' description
 * forbids (brio/host/sim_registers.hpp): an access with the clock gate
 * closed; DR written while TXE is low, or a 16-bit frame by a byte; a
 * transmitting master disabled with a frame still in it (28.3.8); CRCNEXT
 * with no data frame left for it to follow; a checksum register read while
 * BSY is up (28.5.6, 28.5.7); MSTR set over a receiving slave, where the
 * clock starts with SPE clear (ES0206 2.12.2).
 *
 * WHAT IT CHOOSES where the sources are silent, each time against the
 * driver: an answer a slave is given after the first edge of a frame is a
 * frame late; a slave with nothing to send repeats what it sent; a select
 * lost inside a frame throws the frame away; an idle master begins its frame
 * half an SCK period after the store and holds it in the buffer until then;
 * the select SSOE drives falls when "the master starts the communication"
 * (28.3.1), not with SPE; the checksum's calculators keep their sum past the
 * checksum, until CRCEN rises again; MODF stays up while the select is low,
 * which "must be pulled high during the MODF bit clearing sequence"
 * (28.3.10).
 *
 * THE I2S. While I2SCFGR.I2SMOD is set the data register, the status
 * register and the pads are SimI2sV2's (brio/host/sim_i2s_v2.hpp).
 *
 * WHAT IT DOES NOT DO: tell a byte access of the core's to DR, which 28.5
 * forbids, from a DMA's byte beat, which the bus bridge widens; the
 * silicon's own errata, but for the one above and one that can be asked for
 * (`busy_sticks`); a pad's slew.
 *
 * The static state of SimSpiV2Chip is one machine; reset() first in every
 * test.
 */

#pragma once

#include <stddef.h>
#include <stdint.h>

#include <algorithm>
#include <array>
#include <string>

#include "host/sim_bus.hpp"
#include "host/sim_chip.hpp"
#include "host/sim_dma.hpp"
#include "host/sim_i2s_v2.hpp"
#include "host/sim_pads.hpp"
#include "host/sim_registers.hpp"
#include "st/regs/spi_v2.hpp"
#include "st/spi_v2.hpp"

namespace brio {

/// The full-duplex extension of an I2S (28.4.2): "always in slave mode", its
/// CK and WS the instance's, its data on a pad of its own.
class SimI2sExtV2 {
public:
    using Regs = SpiV2Regs;
    using Cr2 = Regs::Cr2;
    using Sr = Regs::Sr;
    using I2scfgr = Regs::I2scfgr;

    SimI2sExtV2(const char* name, const bool& gate, SimSignal& ck, SimSignal& ws)
        : regs_(Regs::block, name), gate_(gate), i2s_(regs_, gate, ck, ws, sd, none_, true) {
        sd.name = "ext_SD";
    }
    SimI2sExtV2(const SimI2sExtV2&) = delete;
    SimI2sExtV2& operator=(const SimI2sExtV2&) = delete;

    Regs::Block<SimWord> block{};
    SimSignal sd;

    void reset() {
        regs_.reset();
        i2s_.reset();
    }
    void outputs() { i2s_.outputs(); }
    void ck_moved() { i2s_.ck_moved(); }
    void ws_moved() { i2s_.ws_moved(); }

    bool raised() const {
        const uint32_t cr2 = regs_.get(Cr2::reg);
        const uint32_t sr = i2s_.status();
        return ((cr2 & Cr2::txeie) != 0u && (sr & Sr::txe) != 0u) ||
               ((cr2 & Cr2::rxneie) != 0u && (sr & Sr::rxne) != 0u) ||
               ((cr2 & Cr2::errie) != 0u && (sr & (Sr::ovr | Sr::fre | Sr::udr)) != 0u);
    }

    uint32_t read(uint32_t offset, uint8_t bytes) {
        if (!gate_) {
            regs_.breach("read with its clock gate closed");
            return 0;
        }
        return offset == Regs::Dr::reg.offset  ? i2s_.read_data(bytes)
               : offset == Sr::reg.offset      ? i2s_.read_status()
                                               : regs_.software_read(offset);
    }
    void write(uint32_t offset, uint32_t value, uint8_t bytes) {
        if (!gate_) {
            regs_.breach("written with its clock gate closed");
            return;
        }
        if (offset == Regs::Dr::reg.offset) {
            i2s_.write_data(value, bytes);
            return;
        }
        if (offset == Regs::Cr1::reg.offset || offset == Regs::I2spr::reg.offset) {
            regs_.breach("an extension has no use for this register");
        }
        const uint32_t before = regs_.get(I2scfgr::reg);
        regs_.software_write(offset, value, bytes);
        if (offset == I2scfgr::reg.offset) {
            if (I2scfgr::i2scfg.in(value) >= 2u) {
                regs_.breach("an extension made a master");
            }
            i2s_.control_moved(before);
        }
    }
    uint64_t next() const { return SimBus::never; }
    void run() {}

private:
    SimRegisters regs_;
    const bool& gate_;
    SimSignal none_{};
    SimI2sV2 i2s_;
};

class SimSpiV2 {
public:
    using Regs = SpiV2Regs;
    using Cr1 = Regs::Cr1;
    using Cr2 = Regs::Cr2;
    using Sr = Regs::Sr;
    using I2scfgr = Regs::I2scfgr;

    SimSpiV2(const char* name, uint32_t cycles, bool with_i2s, bool with_extension)
        : bus_cycles(cycles), has_i2s(with_i2s), has_extension(with_extension), regs_(Regs::block, name) {
        sck.name = "SCK";
        miso.name = "MISO";
        mosi.name = "MOSI";
        nss.name = "NSS";
        mck.name = "MCK";
        sck.self = nss.self = this;
        sck.moved = [](void* self) { static_cast<SimSpiV2*>(self)->sck_moved(); };
        nss.moved = [](void* self) { static_cast<SimSpiV2*>(self)->select_moved(); };
    }
    SimSpiV2(const SimSpiV2&) = delete;
    SimSpiV2& operator=(const SimSpiV2&) = delete;

    /// Core cycles in a cycle of the instance's bus clock.
    const uint32_t bus_cycles;
    const bool has_i2s;
    const bool has_extension;

    /// The registers as the driver sees them.
    Regs::Block<SimWord> block{};

    /// The pads' ends; an I2S uses them as CK, SD (on MOSI) and WS (on NSS).
    SimSignal sck, miso, mosi, nss, mck;

private:
    bool gate_ = false;

public:
    /// The second block of a full-duplex I2S.
    SimI2sExtV2 extension{"I2Sext", gate_, sck, nss};

    /// ES0206 2.12.5: BSY may stay high at the end of a slave's transfer.
    bool busy_sticks = false;

    // ---- what a test may ask -------------------------------------------------

    struct Counts {
        uint32_t frames = 0;      ///< frames shifted whole
        uint32_t lost = 0;        ///< frames an overrun threw away
        uint32_t stale = 0;       ///< frames a slave sent with nothing new to send
        uint32_t broken = 0;      ///< frames a select or a TI pulse cut
        uint32_t empty_reads = 0; ///< reads of DR with the receive buffer empty
    };
    const Counts& counts() const { return counts_; }

    // ---- the RCC's side --------------------------------------------------------

    void bus_clock(bool on) {
        gate_ = on;
        outputs();
        extension.outputs();
    }
    bool bus_clock() const { return gate_; }
    /// Out of nothing: the clock gate closed, the counts at zero.
    void power_on() {
        gate_ = false;
        busy_sticks = false;
        reset();
        counts_ = {};
    }
    /// The peripheral's reset line pulsed.
    void reset() {
        regs_.reset();
        tx_ = rx_ = 0;
        tx_full_ = rx_full_ = false;
        overrun_ = overrun_read_ = false;
        mode_fault_ = mode_fault_seen_ = false;
        fault_due_ = SimBus::never;
        frame_error_ = false;
        running_ = tail_ = stopping_ = false;
        busy_from_ = 0;
        fresh_ = begun_ = armed_ = false;
        count_ = 0;
        shift_out_ = shift_in_ = 0;
        sck_level_ = data_level_ = false;
        nss_level_ = true;
        data_held_ = false;
        due_ = release_ = SimBus::never;
        crc_reset();
        i2s_.reset();
        extension.reset();
        outputs();
    }

    // ---- the lines out ----------------------------------------------------------

    /// The interrupt output (28.3.11, table 126), the extension's with it.
    bool raised() const {
        const uint32_t cr2 = regs_.get(Cr2::reg);
        const uint32_t sr = status();
        return ((cr2 & Cr2::txeie) != 0u && (sr & Sr::txe) != 0u) ||
               ((cr2 & Cr2::rxneie) != 0u && (sr & Sr::rxne) != 0u) ||
               ((cr2 & Cr2::errie) != 0u && (sr & (Sr::crcerr | Sr::modf | Sr::ovr | Sr::fre | Sr::udr)) != 0u) ||
               (has_extension && extension.raised());
    }
    bool dma_tx() const { return gate_ && regs_.has(Cr2::reg, Cr2::txdmaen) && (status() & Sr::txe) != 0u; }
    bool dma_rx() const { return gate_ && regs_.has(Cr2::reg, Cr2::rxdmaen) && (status() & Sr::rxne) != 0u; }

    // ---- the bus's side -----------------------------------------------------------

    uint32_t read(uint32_t offset, uint8_t bytes) {
        if (!gate_) {
            regs_.breach("read with its clock gate closed");
            return 0;
        }
        if (i2s() && offset == Regs::Dr::reg.offset) {
            return i2s_.read_data(bytes);
        }
        if (i2s() && offset == Sr::reg.offset) {
            return i2s_.read_status();
        }
        if (offset == Regs::Dr::reg.offset) {
            overrun_read_ = overrun_;
            counts_.empty_reads += rx_full_ ? 0u : 1u;
            rx_full_ = false;
            return rx_;   // an empty buffer reads what it held
        }
        if (offset == Sr::reg.offset) {
            const uint32_t sr = status();
            // 28.3.10: OVR goes with DR then SR, FRE with SR; MODF waits for CR1.
            if (overrun_ && overrun_read_) {
                overrun_ = overrun_read_ = false;
            }
            frame_error_ = false;
            mode_fault_seen_ = mode_fault_ && !select_low();
            return sr;
        }
        if (offset == Regs::Rxcrcr::reg.offset || offset == Regs::Txcrcr::reg.offset) {
            if (busy()) {
                regs_.breach("a checksum register read while BSY is up");
            }
            return offset == Regs::Rxcrcr::reg.offset ? rx_crc_ : tx_crc_;
        }
        return regs_.software_read(offset);
    }

    void write(uint32_t offset, uint32_t value, uint8_t bytes) {
        if (!gate_) {
            regs_.breach("written with its clock gate closed");
            return;
        }
        if (i2s() && offset == Regs::Dr::reg.offset) {
            i2s_.write_data(value, bytes);
            return;
        }
        if (offset == Regs::Dr::reg.offset) {
            write_data(value, bytes);
            return;
        }
        regs_.put(Sr::reg, status());   // BSY and the rest, for the locks
        const uint32_t cr1 = regs_.get(Cr1::reg);
        const uint32_t i2scfgr = regs_.get(I2scfgr::reg);
        if (offset == Cr1::reg.offset && mode_fault_) {
            // "Hardware does not allow the setting of the SPE and MSTR bits
            // while the MODF bit is set", the clearing write included.
            value &= ~(Cr1::spe | Cr1::mstr);
        }
        regs_.software_write(offset, value, bytes);
        if (offset == Cr1::reg.offset && mode_fault_seen_) {
            mode_fault_ = select_low();
            mode_fault_seen_ = false;
        }
        if (offset == Sr::reg.offset) {
            mode_fault_seen_ = mode_fault_ && !select_low();
            crc_error_ = crc_error_ && regs_.has(Sr::reg, Sr::crcerr);
        }
        if (offset == Cr1::reg.offset) {
            control_moved(cr1);
        }
        if (offset == I2scfgr::reg.offset) {
            if (i2s() && !has_i2s) {
                regs_.breach("I2SMOD set on an instance without an I2S");
            }
            i2s_.control_moved(i2scfgr);
        }
        if (i2s()) {
            return;
        }
        select_moved();
        outputs();
        kick();
    }

    uint64_t next() const { return std::min({due_, release_, fault_due_, i2s_.next()}); }
    void run() {
        if (fault_due_ <= SimBus::now()) {
            fault_due_ = SimBus::never;
            if (faulty()) {
                raise_fault();
            }
        }
        if (i2s_.next() <= SimBus::now()) {
            i2s_.run();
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
    bool master() const { return regs_.has(Cr1::reg, Cr1::mstr); }
    bool ti() const { return regs_.has(Cr2::reg, Cr2::frf); }
    bool cpol() const { return !ti() && regs_.has(Cr1::reg, Cr1::cpol); }
    bool cpha() const { return ti() || regs_.has(Cr1::reg, Cr1::cpha); }
    int bits() const { return regs_.has(Cr1::reg, Cr1::dff) ? 16 : 8; }
    uint32_t half() const { return bus_cycles << regs_.get(Cr1::reg, Cr1::br); }
    bool one_line() const { return regs_.has(Cr1::reg, Cr1::bidimode); }
    static bool sends(uint32_t cr1) {
        return (cr1 & Cr1::bidimode) != 0u ? (cr1 & Cr1::bidioe) != 0u : (cr1 & Cr1::rxonly) == 0u;
    }
    bool sends() const { return sends(regs_.get(Cr1::reg)); }
    bool receives() const { return !one_line() || !regs_.has(Cr1::reg, Cr1::bidioe); }
    bool nss_output() const {
        return !ti() && !regs_.has(Cr1::reg, Cr1::ssm) && regs_.has(Cr2::reg, Cr2::ssoe);
    }
    /// The internal select, active low: the pad or SSI (28.3.1).
    bool select_low() const {
        return regs_.has(Cr1::reg, Cr1::ssm) && !ti() ? !regs_.has(Cr1::reg, Cr1::ssi) : !nss.seen;
    }

    // ---- the status register, computed -------------------------------------------

    uint32_t status() const {
        if (i2s()) {
            return i2s_.status();
        }
        uint32_t sr = 0;
        sr |= Sr::rxne.of(rx_full_);
        sr |= Sr::txe.of(!tx_full_);
        sr |= Sr::crcerr.of(crc_error_);
        sr |= Sr::modf.of(mode_fault_);
        sr |= Sr::ovr.of(overrun_);
        sr |= Sr::fre.of(frame_error_);
        sr |= Sr::bsy.of(busy());
        return sr;
    }
    bool busy() const {
        if (master() || running_) {
            if (one_line() && !sends()) {
                return false;
            }
            return running_ && (!tail_ || goes_on()) && SimBus::now() >= busy_from_;
        }
        return enabled() && (begun_ || (busy_sticks && counts_.frames != 0u));
    }

    void write_data(uint32_t value, uint8_t bytes) {
        if (bytes == 1u && bits() == 16) {
            regs_.breach("DR written by a byte with frames of 16 bits");
        }
        if (tx_full_) {
            regs_.breach("DR written with TXE low: a frame is lost");
        }
        if (crc_next()) {
            regs_.breach("DR written with CRCNEXT up");
        }
        if (!running_ || tail_) {
            busy_from_ = SimBus::now() + 2u * bus_cycles;
        }
        tx_ = static_cast<uint16_t>(value);
        tx_full_ = true;
        dma_ended_ = dma_ended_ || SimBus::last_beat();
        load_slave();
        outputs();
        kick();
    }

    // ---- control ----------------------------------------------------------------------

    void control_moved(uint32_t before) {
        const uint32_t now = regs_.get(Cr1::reg);
        const uint32_t rose = now & ~before;
        const uint32_t fell = before & ~now;
        if ((rose & Cr1::mstr) != 0u && !sends(before)) {
            regs_.breach("MSTR set over a receiving slave: the clock starts with SPE clear");
        }
        if ((rose & Cr1::crcen) != 0u) {
            crc_reset();
        }
        if ((rose & Cr1::crcnext) != 0u) {
            judge_crc_next();
        }
        if ((rose & Cr1::spe) != 0u) {
            if (ti() && regs_.has(Cr1::reg, Cr1::crcen) && (cpol() || !cpha())) {
                // RM0390 26.4.2, the Note on the TI mode.
                regs_.breach("TI mode under the CRC without CPOL = 0 and CPHA = 1");
            }
            stopping_ = tail_ = false;
            count_ = 0;
            begun_ = fresh_ = armed_ = false;
            data_held_ = false;
            sck_level_ = cpol();
            nss_level_ = !ti();
            load_slave();
        }
        if ((fell & Cr1::spe) != 0u) {
            if (!master()) {
                begun_ = false;
            } else if (!sends()) {
                stopping_ = running_;   // the frame on the wire ends first (28.3.8)
            } else {
                if ((running_ && !tail_) || has_frame()) {
                    regs_.breach("a transmitting master disabled with a frame still in it");
                }
                running_ = tail_ = false;
                due_ = SimBus::never;
            }
        }
    }

    /// NSS or SSI moved: a master's fault, a slave's transaction.
    void select_moved() {
        if (has_extension) {
            extension.ws_moved();
        }
        if (i2s()) {
            i2s_.ws_moved();
            return;
        }
        if (!gate_ || !enabled()) {
            return;
        }
        if (master()) {
            fault_due_ = !faulty() ? SimBus::never : std::min(fault_due_, SimBus::now() + fault_delay);
            return;
        }
        if (!ti() && !select_low() && (count_ != 0 || begun_)) {
            ++counts_.broken;
            count_ = 0;
            begun_ = false;
        }
        if (!ti() && !cpha() && count_ == 0) {
            put_bit(0);
        }
        outputs();
    }

    /// 28.3.10: the select low under an enabled master that watches it.
    bool faulty() const {
        return gate_ && !i2s() && enabled() && master() && !ti() && !nss_output() && select_low();
    }
    void raise_fault() {
        mode_fault_ = true;
        running_ = stopping_ = tail_ = false;
        due_ = SimBus::never;
        regs_.set(Cr1::reg, Cr1::spe, 0);
        regs_.set(Cr1::reg, Cr1::mstr, 0);
        outputs();
    }

    void outputs() {
        if (i2s()) {
            i2s_.outputs();
            return;
        }
        const bool on = gate_ && (enabled() || stopping_);
        const bool m = master();
        SimPads::update(nss, on && m && (ti() || nss_output()), nss_level_);
        SimPads::update(mosi, on && m && sends(), data_level_);
        SimPads::update(miso, on && !m && sends() && (ti() ? data_held_ : select_low()), data_level_);
        SimPads::update(sck, on && m, sck_level_);
    }

    // ---- bits -----------------------------------------------------------------------------

    int place(int k) const { return regs_.has(Cr1::reg, Cr1::lsbfirst) && !ti() ? k : bits() - 1 - k; }
    void put_bit(int k) { data_level_ = ((shift_out_ >> place(k)) & 1u) != 0u; }
    /// The wire that comes in: the other line's, or the one line's far end.
    bool wire_in() const {
        return master() ? (one_line() ? mosi.seen : miso.seen) : (one_line() ? miso.seen : mosi.seen);
    }
    void sample(int k) {
        if (k == 0) {
            shift_in_ = 0;
        }
        shift_in_ = static_cast<uint16_t>(shift_in_ | (wire_in() ? 1u << place(k) : 0u));
    }

    // ---- frames ------------------------------------------------------------------------------

    bool crc_next() const { return regs_.has(Cr1::reg, Cr1::crcnext); }
    /// Whether the transmitter has a frame to begin: the buffer's, or the
    /// checksum.
    bool has_frame() const { return tx_full_ || crc_due_; }
    /// The next frame into the shifter; with none the old one stays there.
    void take_frame() {
        frame_is_crc_ = crc_due_;
        if (crc_due_) {
            crc_due_ = false;
            shift_out_ = tx_crc_;
        } else if (tx_full_) {
            shift_out_ = tx_;
        }
    }
    /// The last bit sampled: the frame counted, checked and kept.
    void frame_in() {
        ++counts_.frames;
        const uint16_t frame = shift_in_;
        if (regs_.has(Cr1::reg, Cr1::crcen)) {
            if (frame_is_crc_) {
                // "The received CRC value is compared to the SPI_RXCRCR value"
                // (28.3.6), by an end that receives.
                crc_error_ = crc_error_ || (receives() && frame != rx_crc_);
            } else {
                tx_crc_ = crc_of(tx_crc_, shift_out_);
                rx_crc_ = crc_of(rx_crc_, frame);
                if (!tx_full_ && (crc_next() || dma_ended_)) {
                    dma_ended_ = false;
                    regs_.set(Cr1::reg, Cr1::crcnext, 0);
                    crc_due_ = true;
                }
            }
        }
        if (!receives()) {
            return;   // one line, outward: nothing is taken in
        }
        if (overrun_ || rx_full_) {
            overrun_ = true;
            ++counts_.lost;
            return;
        }
        rx_ = frame;
        rx_full_ = true;
    }

    // ---- the checksum (28.3.6) ------------------------------------------------------------------

    void crc_reset() {
        tx_crc_ = rx_crc_ = 0;
        crc_due_ = crc_error_ = frame_is_crc_ = dma_ended_ = false;
    }
    /// One frame through a calculator, in the order of the wire: 8 bits of
    /// checksum over frames of 8, 16 over frames of 16.
    uint16_t crc_of(uint16_t crc, uint16_t frame) const {
        for (int k = 0; k < bits(); ++k) {
            crc = crc_step(crc, ((frame >> place(k)) & 1u) != 0u);
        }
        return crc;
    }
    uint16_t crc_step(uint16_t crc, bool in) const {
        const int width = bits();
        const bool out = ((crc >> (width - 1)) & 1u) != 0u;
        const uint32_t c = (static_cast<uint32_t>(crc) << 1) ^ (in != out ? regs_.get(Regs::Crcpr::reg) : 0u);
        return static_cast<uint16_t>(c & ((1u << width) - 1u));
    }
    /// "CRCNEXT must be written as soon as the last data is written" or, by a
    /// receiver, "after the second last data reception" (28.5.1): the last
    /// data frame must still have its end before it.
    void judge_crc_next() {
        if (!regs_.has(Cr1::reg, Cr1::crcen)) {
            regs_.breach("CRCNEXT set with CRCEN clear");
        } else if (master() && !tx_full_ && (!running_ || tail_)) {
            regs_.breach("CRCNEXT set with no data frame left before it: the checksum is never sent");
        } else if (!master() && !tx_full_ && !begun_) {
            regs_.breach("CRCNEXT set at a slave between two frames: the next one goes out as data");
        }
    }

    // ---- the master's engine ------------------------------------------------------------------------

    void kick() {
        if (!gate_ || !enabled() || !master() || running_ || i2s()) {
            return;
        }
        if (sends() && !has_frame()) {
            return;
        }
        if (!sends()) {
            busy_from_ = SimBus::now();
        }
        nss_level_ = ti() ? nss_level_ : false;
        begin_frame(true);
        due_ = SimBus::now() + std::max(2u * bus_cycles, half());
        outputs();
    }
    void begin_frame(bool from_rest) {
        running_ = true;
        tail_ = false;
        half_ = ti() && from_rest ? -2 : 0;
        taken_ = false;
    }

    void master_step() {
        const int n = bits();
        if (half_ == 2 * n) {
            end_frame();
            return;
        }
        if (!taken_ && half_ >= 0) {
            taken_ = true;
            const bool data = !crc_due_;
            take_frame();
            tx_full_ = tx_full_ && !data;
        }
        const int k = half_ / 2;
        const bool odd = half_ % 2 != 0;
        if (half_ == -2) {                                   // TI: the pulse before the first frame
            nss_level_ = true;
            sck_level_ = true;
        } else if (half_ == -1) {
            sck_level_ = false;
        } else if (!odd) {
            put_bit(k);
            sck_level_ = cpha() ? !cpol() : cpol();
            if (ti()) {
                nss_level_ = k == n - 1 && goes_on();
            }
        } else {
            sample(k);
            sck_level_ = cpha() ? cpol() : !cpol();
            if (k == n - 1) {
                outputs();
                frame_in();
                tail_ = true;
            }
        }
        ++half_;
        due_ += half();
        outputs();
    }
    /// Whether another frame follows this one without a pause.
    bool goes_on() const { return enabled() && (sends() ? has_frame() : true); }

    void end_frame() {
        sck_level_ = cpol();
        if (goes_on()) {
            // Its first half period is this instant; in the TI protocol a
            // frame that came too late for the pulse has one of its own.
            begin_frame(ti() && !nss_level_);
        } else {
            running_ = tail_ = stopping_ = false;
            due_ = SimBus::never;
            nss_level_ = ti() ? false : nss_level_;
        }
        outputs();
    }

    // ---- the slave's engine ---------------------------------------------------------------------------

    /// The buffer's frame into an idle shifter: at a write, at the enable, at
    /// the last sample of the frame before. TXE waits for its first bit.
    void load_slave() {
        if (!enabled() || master() || fresh_ || begun_ || !has_frame()) {
            return;
        }
        fresh_ = true;
        take_frame();
        if (!ti() && !cpha() && sck.seen == cpol()) {
            put_bit(0);   // before the first edge, and before nobody's
        }
    }

    void sck_moved() {
        if (has_extension) {
            extension.ck_moved();
        }
        if (i2s()) {
            i2s_.ck_moved();
            return;
        }
        if (!gate_ || master()) {
            return;
        }
        if (enabled() && ti()) {
            ti_edge(sck.seen);
            outputs();
            return;
        }
        if (!enabled() || !select_low()) {
            stray_edge();
            return;
        }
        const bool leading = sck.seen != cpol();
        if (leading == cpha()) {                    // the edge that puts a bit out
            if (cpha() && count_ == 0) {
                begin_slave();
            }
            if (cpha() || !begun_ || count_ != 0) {
                put_bit(count_);
            }
        } else {
            if (count_ == 0) {
                begin_slave();
            }
            sample(count_);
            sampled();
        }
        outputs();
    }
    /// "The CRC calculation is sensitive to the SCK slave input clock as soon
    /// as CRCEN is set, and this whatever the value of the SPE bit" (28.3.6),
    /// and with the select high too.
    void stray_edge() {
        if (regs_.has(Cr1::reg, Cr1::crcen) && (sck.seen != cpol()) != cpha()) {
            rx_crc_ = crc_step(rx_crc_, wire_in());
            tx_crc_ = crc_step(tx_crc_, data_level_);
        }
    }
    void begin_slave() {
        if (begun_) {
            return;
        }
        begun_ = true;
        if (!fresh_) {
            // Nothing new: the old frame goes again, but in a receiver the
            // checksum's turn still comes.
            frame_is_crc_ = false;
            counts_.stale += sends() ? 1u : 0u;
        }
    }
    void sampled() {
        if (count_ == 0 && fresh_ && !frame_is_crc_) {
            tx_full_ = false;
        }
        if (++count_ == bits()) {
            count_ = 0;
            begun_ = fresh_ = false;
            frame_in();
            load_slave();
        }
    }

    /// The TI protocol at a slave: a frame follows the clock period in which
    /// NSS was high, and a pulse inside a frame is an error (28.3.10).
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
            sampled();
            if (!begun_) {
                // t_release: half a period of this end's own baud rate and 4
                // to 6 bus clocks (28.3.1).
                release_ = SimBus::now() + half() + 5u * bus_cycles;
            } else if (pulse) {
                frame_error_ = true;
                ++counts_.broken;
                begun_ = false;
                count_ = 0;
                return;   // the pulse is ignored, the next one waited for
            }
        }
        armed_ = armed_ || pulse;
    }

    bool i2s() const { return regs_.has(I2scfgr::reg, I2scfgr::i2smod); }

    SimRegisters regs_;
    SimI2sV2 i2s_{regs_, gate_, sck, nss, mosi, mck};

    uint16_t tx_ = 0;
    uint16_t rx_ = 0;
    bool tx_full_ = false;
    bool rx_full_ = false;
    bool overrun_ = false;
    bool overrun_read_ = false;
    /// From the select's fall to MODF: the manual gives no figure, and some
    /// tens of cycles let a program act in between.
    static constexpr uint32_t fault_delay = 40;
    uint64_t fault_due_ = SimBus::never;
    bool mode_fault_ = false;
    bool mode_fault_seen_ = false;
    bool frame_error_ = false;

    // The shifter, one for both roles.
    uint16_t shift_out_ = 0;
    uint16_t shift_in_ = 0;
    bool data_level_ = false;
    bool sck_level_ = false;
    bool nss_level_ = true;

    // The master's frame.
    bool running_ = false;
    bool tail_ = false;       ///< its last bit sampled, the last half period going by
    bool stopping_ = false;   ///< a receive-only master's last frame, SPE already down
    bool taken_ = false;      ///< the frame begun has left the buffer
    int half_ = 0;
    uint64_t due_ = SimBus::never;
    uint64_t busy_from_ = 0;

    // The slave's.
    bool fresh_ = false;      ///< the shifter holds a frame not yet sent
    bool begun_ = false;
    bool armed_ = false;      ///< TI: the pulse seen, the frame next
    bool data_held_ = false;  ///< TI: MISO driven
    int count_ = 0;
    uint64_t release_ = SimBus::never;

    // The checksum.
    uint16_t tx_crc_ = 0;
    uint16_t rx_crc_ = 0;
    bool crc_due_ = false;    ///< the next frame is the checksum
    bool frame_is_crc_ = false;
    bool crc_error_ = false;
    bool dma_ended_ = false;  ///< the transmit channel's last beat is in the buffer

    Counts counts_{};
};

/**
 * The simulated chip's table for the block (SpiV2Chip): three instances, the
 * first on the core's clock, the second on a bus at half of it and the third
 * at a quarter, as an STM32F4 has them on two buses; the first two with an
 * I2S and its extension. Every signal is on alternate function 5 of the
 * pads route() names, an extension's data on function 6 of its instance's
 * MISO pad.
 */
struct SimSpiV2Chip : SimChip {
    using PinPull = SimPull;

    static constexpr uint8_t instances = 3;

    template <uint8_t n>
    static SimSpiV2& model() {
        static_assert(n >= 1u && n <= instances);
        return models_[n - 1u];
    }

    template <uint8_t n>
    static constexpr bool present() {
        return n >= 1u && n <= instances;
    }
    template <uint8_t n>
    static SpiV2Regs::Block<SimWord>& regs() {
        return model<n>().block;
    }
    template <uint8_t n>
    static constexpr uint8_t irq() {
        return static_cast<uint8_t>(24u + n);
    }
    template <uint8_t n>
    static constexpr bool on_apb2() {
        return n == 1u;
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

    template <uint8_t n>
    static constexpr uint32_t pclk_hz_at(uint32_t hz) {
        return hz >> (n - 1u);
    }
    template <uint8_t n, typename Clock>
    static constexpr uint32_t pclk_hz(Clock) {
        return pclk_hz_at<n>(Clock::hz);
    }

    static constexpr bool has_ti_format = true;
    /// Two figures to tell a class under its ceiling from one above it.
    static constexpr uint32_t sck_pclk_ceiling_hz(SimPinSpeed speed) {
        return speed >= SimPinSpeed::high ? 0xFFFF'FFFFu : 40'000'000u;
    }
    /// A test moves it to either side of an instance's bus clock.
    static inline uint32_t i2s_ceiling = 0xFFFF'FFFFu;
    static uint32_t i2s_pclk_ceiling_hz(SimPinSpeed) { return i2s_ceiling; }
    template <uint8_t n, typename Clock>
    static consteval SimPinSpeed default_sck_speed() {
        return pclk_hz_at<n>(Clock::hz) <= sck_pclk_ceiling_hz(SimPinSpeed::medium) ? SimPinSpeed::medium
                                                                                    : SimPinSpeed::high;
    }

    template <uint8_t n>
    static constexpr uint8_t dma_rx_request() {
        return static_cast<uint8_t>(14u + 2u * n);
    }
    template <uint8_t n>
    static constexpr uint8_t dma_tx_request() {
        return static_cast<uint8_t>(15u + 2u * n);
    }
    template <uint8_t n, typename Engine, bool transmit>
    static constexpr bool engine_placed() {
        return true;   // any channel takes any request
    }
    template <typename Tx, typename Rx>
    static constexpr bool engines_distinct() {
        return spi_engines_distinct<Tx, Rx>();
    }
    /// The memory this chip's DMA does not reach: a run a test names.
    static inline const uint8_t* unreached = nullptr;
    static inline size_t unreached_bytes = 0;
    static bool dma_reaches(const void* at) {
        const auto* const p = static_cast<const uint8_t*>(at);
        return p < unreached || p >= unreached + unreached_bytes;
    }

    static constexpr bool i2s_known = true;
    template <uint8_t n>
    static constexpr bool has_i2s() {
        return n <= 2u;
    }
    template <uint8_t n>
    static constexpr bool has_i2s_extension() {
        return n <= 2u;
    }
    template <uint8_t n>
    static SpiV2Regs::Block<SimWord>& i2s_extension_regs() {
        return model<n>().extension.block;
    }
    /// The most a test makes of SimI2sV2::kernel_cycles.
    static constexpr uint32_t i2s_kernel_core_cycles = 4;

    /// The machine at time zero, the three instances on its bus, its pads,
    /// its interrupt lines and its DMA.
    static void reset(const SimPace& pace = {}, const SimDmaPace& dma = {}) {
        SimChip::reset(pace, dma);
        unreached = nullptr;
        unreached_bytes = 0;
        SimI2sV2::kernel_cycles = 1;
        SimI2sV2::starts_on_level = true;
        SimI2sV2::lost_until_cleared = true;
        SimI2sV2::late_bits = 0;
        i2s_ceiling = 0xFFFF'FFFFu;
        join<1>({'A', 5}, {'A', 6}, {'A', 7}, {'A', 4}, {'A', 3});
        join<2>({'B', 13}, {'B', 14}, {'B', 15}, {'B', 12}, {'B', 11});
        join<3>({'C', 10}, {'C', 11}, {'C', 12}, {'C', 9}, {'C', 8});
    }

private:
    template <uint8_t n>
    static void join(SimPadName sck, SimPadName miso, SimPadName mosi, SimPadName nss, SimPadName mck) {
        SimSpiV2& m = model<n>();
        SimPads::route(sck, 5, m.sck);
        SimPads::route(miso, 5, m.miso);
        SimPads::route(mosi, 5, m.mosi);
        SimPads::route(nss, 5, m.nss);
        SimPads::route(mck, 5, m.mck);
        SimPads::route(miso, 6, m.extension.sd);
        m.power_on();
        SimBus::attach(m, &m.block, sizeof m.block);
        if (m.has_extension) {
            SimBus::attach(m.extension, &m.extension.block, sizeof m.extension.block);
        }
        SimBus::wire(irq<n>(), [](const void* self) { return static_cast<const SimSpiV2*>(self)->raised(); }, &m);
        SimDma::request(dma_rx_request<n>(), [](const void* self) { return static_cast<const SimSpiV2*>(self)->dma_rx(); },
                        &m);
        SimDma::request(dma_tx_request<n>(), [](const void* self) { return static_cast<const SimSpiV2*>(self)->dma_tx(); },
                        &m);
    }

    static inline std::array<SimSpiV2, instances> models_{
        {{"SPI1", 1, true, true}, {"SPI2", 2, true, true}, {"SPI3", 4, false, false}}};
};

static_assert(SpiV2Chip<SimSpiV2Chip>);

} // namespace brio
