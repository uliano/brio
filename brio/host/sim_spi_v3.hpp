/*
 * sim_spi_v3.hpp
 *
 * ST's SPI, version 3, made of RAM: the peripheral that
 * brio/st/spi_v3.hpp drives, shifting real frames bit by bit over the
 * simulated pads (brio/host/sim_pads.hpp), so that two instances joined by
 * four jumpers talk to each other on a PC as two do on a bench. Beside it
 * SimSpi, the chip's table that puts the driver on three such instances.
 *
 *     using Clock = brio::SimClock<64'000'000>;
 *     using Host = brio::SpiV3Host<brio::SimSpi, 1, host_pins>;
 *     brio::SimSpi::reset({.access = 2});               // the machine at time zero
 *     brio::SimPads::join({'A', 5}, {'B', 5});          // SCK, and so on
 *     Host::init(Clock{}, 1'000'000);                   // the driver, unchanged
 *
 * The model is written from the manual (RM0444 Rev 6 chapter 35, whose text
 * is RM0440's chapter 42) over the register description the driver uses,
 * and from what was measured on silicon where the manual is silent
 * (docs/st/spi_v3.md). It is meant to be no kinder than the silicon: where
 * neither says when something happens, it happens at the worst moment.
 *
 * TIME. The baud rate generator divides the core's clock, so half an SCK
 * period is 2^BR cycles. A frame of n bits is 2n half periods numbered from
 * 0: half period 2k begins with bit k put on the wire, 2k + 1 with bit k
 * sampled. With CPHA = 0 the SCK edges are at 1 to 2n, with CPHA = 1 at 0 to
 * 2n - 1; the next frame begins at 2n when the transmit FIFO holds one,
 * and otherwise BSY falls there. RXNE comes with the last sample, at
 * 2n - 1, so in the CPHA = 0 modes half a bit before the last edge
 * (measured).
 *
 * WHAT IT REPORTS as a breach, beside what the registers' description
 * forbids (brio/host/sim_registers.hpp): an access with the clock gate
 * closed; DR written while TXE is low, or by a width that is wrong for the
 * frame; a transmitting master disabled with a frame still in it (35.5.9);
 * CRCNEXT written too late to be acted on, or in the window before the last
 * frame's end where both checksums were measured to break.
 *
 * WHAT IT CHOOSES where the sources are silent, each time against the
 * driver: a slave takes its next frame from the transmit FIFO at the last
 * sample of the one before, so an answer written after that is a frame
 * late; a slave with nothing to send repeats what it sent; a select lost
 * inside a frame throws the frame away; an idle master takes its first
 * frame from the transmit FIFO half an SCK period after the store, so the
 * FIFO is no emptier in the meantime; MODF stays up while the select is
 * low, which "must be pulled high during the MODF bit clearing sequence"
 * (35.5.11).
 *
 * THE I2S. While I2SCFGR.I2SMOD is set the data register, the status
 * register and the pads are SimI2sV3's (brio/host/sim_i2s_v3.hpp).
 *
 * WHAT IT DOES NOT DO: the checksum of a receive-only master under DMA; the
 * silicon's own errata, but for one that can be asked for
 * (`busy_sticks`); a pad's slew.
 *
 * The static state of SimSpi is one machine; reset() first in every test.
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
#include "host/sim_i2s_v3.hpp"
#include "host/sim_pads.hpp"
#include "host/sim_registers.hpp"
#include "st/regs/spi_v3.hpp"
#include "st/spi_v3.hpp"

namespace brio {

/// One of the block's two 32-bit FIFOs, in bytes.
struct SimSpiFifo {
    std::array<uint8_t, 4> data{};
    uint8_t count = 0;

    /// A byte with no room for it is lost.
    void push(uint8_t v) {
        if (count < data.size()) {
            data[count++] = v;
        }
    }
    uint8_t pop() {
        const uint8_t v = data[0];
        if (count != 0u) {
            std::shift_left(data.begin(), data.end(), 1);
            --count;
        }
        return v;
    }
};

class SimSpiV3 {
public:
    using Regs = SpiV3Regs;
    using Cr1 = Regs::Cr1;
    using Cr2 = Regs::Cr2;
    using Sr = Regs::Sr;
    using I2scfgr = Regs::I2scfgr;

    SimSpiV3(const char* name, bool with_i2s) : has_i2s(with_i2s), regs_(Regs::block, name) {
        sck.name = "SCK";
        miso.name = "MISO";
        mosi.name = "MOSI";
        nss.name = "NSS";
        mck.name = "MCK";
        sck.self = nss.self = this;
        sck.moved = [](void* self) { static_cast<SimSpiV3*>(self)->sck_moved(); };
        nss.moved = [](void* self) { static_cast<SimSpiV3*>(self)->select_moved(); };
    }
    SimSpiV3(const SimSpiV3&) = delete;
    SimSpiV3& operator=(const SimSpiV3&) = delete;

    const bool has_i2s;

    /// The registers as the driver sees them.
    Regs::Block<SimWord> block{};

    /// The pads' ends; an I2S uses them as CK, SD (on MOSI) and WS (on NSS).
    SimSignal sck, miso, mosi, nss, mck;

    /// ES0548 2.12.2, ES0430 2.18.2: BSY stays high after a slave's transfer.
    bool busy_sticks = false;

    // ---- what a test may ask -------------------------------------------------

    struct Counts {
        uint32_t frames = 0;      ///< frames shifted whole
        uint32_t lost = 0;        ///< frames an overrun threw away
        uint32_t stale = 0;       ///< frames a slave sent with nothing new to send
        uint32_t broken = 0;      ///< frames a select or an NSS pulse cut
        uint32_t empty_reads = 0; ///< reads of DR with the receive FIFO empty
    };
    const Counts& counts() const { return counts_; }

    // ---- the RCC's side --------------------------------------------------------

    void bus_clock(bool on) {
        gate_ = on;
        outputs();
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
        tx_ = rx_ = {};
        overrun_ = overrun_read_ = false;
        mode_fault_ = mode_fault_seen_ = false;
        fault_due_ = SimBus::never;
        frame_error_ = false;
        running_ = stopping_ = false;
        fresh_ = begun_ = armed_ = false;
        count_ = 0;
        shift_out_ = shift_in_ = 0;
        sck_level_ = data_level_ = false;
        nss_level_ = true;
        data_held_ = false;
        due_ = release_ = SimBus::never;
        crc_reset();
        i2s_.reset();
        outputs();
    }

    // ---- the lines out ----------------------------------------------------------

    /// The interrupt output (35.6, table 206).
    bool raised() const {
        const uint32_t cr2 = regs_.get(Cr2::reg);
        const uint32_t sr = status();
        return ((cr2 & Cr2::txeie) != 0u && (sr & Sr::txe) != 0u) ||
               ((cr2 & Cr2::rxneie) != 0u && (sr & Sr::rxne) != 0u) ||
               ((cr2 & Cr2::errie) != 0u && (sr & (Sr::crcerr | Sr::modf | Sr::ovr | Sr::fre | Sr::udr)) != 0u);
    }
    bool dma_tx() const { return gate_ && regs_.has(Cr2::reg, Cr2::txdmaen) && (status() & Sr::txe) != 0u; }
    /// LDMA_RX: with an odd count of packed frames the last one stands alone
    /// in the FIFO, and is requested when the channel says it is its last beat.
    bool dma_rx() const {
        return gate_ && regs_.has(Cr2::reg, Cr2::rxdmaen) &&
               ((status() & Sr::rxne) != 0u ||
                (regs_.has(Cr2::reg, Cr2::ldma_rx) && SimBus::last_beat() && rx_.count != 0u));
    }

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
            return read_data(bytes);
        }
        if (offset == Sr::reg.offset) {
            const uint32_t sr = status();
            // 35.5.11: OVR goes with DR then SR, FRE with SR; MODF waits for CR1.
            if (overrun_ && overrun_read_) {
                overrun_ = overrun_read_ = false;
            }
            frame_error_ = false;
            mode_fault_seen_ = mode_fault_ && !select_low();
            return sr;
        }
        if (offset == Regs::Rxcrcr::reg.offset) {
            return rx_crc_;
        }
        if (offset == Regs::Txcrcr::reg.offset) {
            return tx_crc_;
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
            // "Hardware does not allow the SPE and MSTR bits to be set while
            // the MODF bit is set", the clearing write included.
            value &= ~(Cr1::spe | Cr1::mstr);
        }
        regs_.software_write(offset, value, bytes);
        if (offset == Cr1::reg.offset && mode_fault_seen_) {
            mode_fault_ = select_low();
            mode_fault_seen_ = false;
        }
        if (offset == Cr2::reg.offset && regs_.get(Cr2::reg, Cr2::ds) < 3u) {
            regs_.set(Cr2::reg, Cr2::ds, 7);   // "Not used" codes are forced to 8 bits (35.9.2)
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
    int bits() const { return static_cast<int>(regs_.get(Cr2::reg, Cr2::ds)) + 1; }
    uint8_t frame_bytes() const { return bits() > 8 ? 2 : 1; }
    uint32_t half() const { return 1u << regs_.get(Cr1::reg, Cr1::br); }
    bool one_line() const { return regs_.has(Cr1::reg, Cr1::bidimode); }
    bool sends() const {
        return one_line() ? regs_.has(Cr1::reg, Cr1::bidioe) : !regs_.has(Cr1::reg, Cr1::rxonly);
    }
    bool receives() const { return !one_line() || !regs_.has(Cr1::reg, Cr1::bidioe); }
    bool nss_output() const {
        return !ti() && !regs_.has(Cr1::reg, Cr1::ssm) && regs_.has(Cr2::reg, Cr2::ssoe);
    }
    bool pulses() const { return nss_output() && regs_.has(Cr2::reg, Cr2::nssp) && !cpha(); }
    /// The internal select, active low: the pad or SSI (35.5.5).
    bool select_low() const {
        return regs_.has(Cr1::reg, Cr1::ssm) && !ti() ? !regs_.has(Cr1::reg, Cr1::ssi) : !nss.seen;
    }

    // ---- the status register, computed -------------------------------------------

    uint32_t status() const {
        if (i2s()) {
            return i2s_.status();
        }
        uint32_t sr = 0;
        const bool quarter = regs_.has(Cr2::reg, Cr2::frxth);
        sr |= Sr::rxne.of(rx_.count >= (quarter ? 1u : 2u));
        // The transmitter's request stands while two bytes or more are free,
        // and stays down from CRCNEXT to the end of the checksum (measured).
        sr |= Sr::txe.of(tx_.count <= 2u && !checksum_waits());
        sr |= Sr::crcerr.of(crc_error_);
        sr |= Sr::modf.of(mode_fault_);
        sr |= Sr::ovr.of(overrun_);
        sr |= Sr::fre.of(frame_error_);
        sr |= Sr::bsy.of(busy());
        // Measured: one byte reads a quarter, two and three a half, four full.
        sr |= Sr::frlvl.of(rx_.count == 0u ? 0u : rx_.count == 1u ? 1u : rx_.count == 4u ? 3u : 2u);
        sr |= Sr::ftlvl.of(std::min<uint32_t>(tx_.count, 3u));
        return sr;
    }
    bool busy() const {
        if (running_) {
            return true;
        }
        if (!enabled()) {
            return false;
        }
        return master() ? has_frame() : begun_ || (busy_sticks && counts_.frames != 0u);
    }
    bool checksum_waits() const {
        return tx_.count == 0u && (crc_left_ != 0u || regs_.has(Cr1::reg, Cr1::crcnext));
    }

    // ---- the data register: a byte, or a half-word however wide the access (35.9) ----

    uint32_t read_data(uint8_t bytes) {
        overrun_read_ = overrun_;
        if (rx_.count == 0u) {
            ++counts_.empty_reads;
            return 0;
        }
        const bool alone = rx_.count == 1u;
        uint32_t v = rx_.pop();
        if (bytes > 1u && !alone) {
            v |= static_cast<uint32_t>(rx_.pop()) << 8;
        } else if (bytes == 2u && !(SimBus::last_beat() && regs_.has(Cr2::reg, Cr2::ldma_rx))) {
            regs_.breach("DR read by a half-word with one byte in the receive FIFO");
        }
        return v;
    }

    void write_data(uint32_t value, uint8_t bytes) {
        if (bytes == 1u && frame_bytes() == 2u) {
            regs_.breach("DR written by a byte with frames of more than 8 bits");
        }
        // Above half the FIFO is "considered as full" (35.5.9), room or not.
        if (tx_.count > 2u) {
            regs_.breach("DR written with TXE low");
        }
        // LDMA_TX: the last beat of an odd count carries one frame, not two.
        const bool single = bytes == 1u || (SimBus::last_beat() && regs_.has(Cr2::reg, Cr2::ldma_tx));
        tx_.push(static_cast<uint8_t>(value));
        if (!single) {
            tx_.push(static_cast<uint8_t>(value >> 8));
        }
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
        if ((rose & Cr1::crcen) != 0u) {
            crc_reset();
        }
        if ((rose & Cr1::crcnext) != 0u) {
            judge_crc_next();
        }
        if ((rose & Cr1::spe) != 0u) {
            if (ti() && regs_.has(Cr1::reg, Cr1::crcen) && (cpol() || !cpha())) {
                // 35.5.14's Note on the TI mode.
                regs_.breach("TI mode under the CRC without CPOL = 0 and CPHA = 1");
            }
            stopping_ = false;
            count_ = 0;
            begun_ = fresh_ = armed_ = false;
            data_held_ = false;
            sck_level_ = cpol();
            nss_level_ = ti() ? false : pulses();
            load_slave();
        }
        if ((fell & Cr1::spe) != 0u) {
            if (!master()) {
                begun_ = false;
            } else if (!sends()) {
                stopping_ = running_;   // the frame on the wire ends first (measured)
            } else {
                if (running_ || has_frame()) {
                    regs_.breach("a transmitting master disabled with a frame still in it");
                }
                running_ = false;
                due_ = SimBus::never;
            }
        }
    }

    /// NSS or SSI moved: a master's fault, a slave's transaction.
    void select_moved() {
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
            fresh_ = true;   // the cut frame waits for the next select
        }
        if (!ti() && !cpha() && count_ == 0) {
            put_bit(0);
        }
        outputs();
    }

    /// 35.5.11: the select low under an enabled master that watches it.
    bool faulty() const {
        return gate_ && !i2s() && enabled() && master() && !ti() && !nss_output() && select_low();
    }
    void raise_fault() {
        mode_fault_ = true;
        running_ = stopping_ = false;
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

    bool bit_out(int k) const {
        const int n = bits();
        const int at = regs_.has(Cr1::reg, Cr1::lsbfirst) && !ti() ? k : n - 1 - k;
        return ((shift_out_ >> at) & 1u) != 0u;
    }
    void put_bit(int k) { data_level_ = bit_out(k); }
    /// The wire that comes in: the other line's, or the one line's far end.
    bool wire_in() const { return master() ? (one_line() ? mosi.seen : miso.seen) : (one_line() ? miso.seen : mosi.seen); }
    void sample(int k) {
        if (k == 0) {
            shift_in_ = 0;
        }
        const int n = bits();
        const int at = regs_.has(Cr1::reg, Cr1::lsbfirst) && !ti() ? k : n - 1 - k;
        shift_in_ = static_cast<uint16_t>(shift_in_ | (wire_in() ? 1u << at : 0u));
    }

    // ---- frames ------------------------------------------------------------------------------

    /// Whether the transmitter has a frame to begin: one in the FIFO, or
    /// the checksum's.
    bool has_frame() const { return tx_.count >= frame_bytes() || crc_left_ != 0u; }
    /// The next frame into the shifter; false when there is none and the
    /// old one stays there.
    bool take_frame() {
        if (crc_left_ != 0u) {
            // A 16-bit checksum over 8-bit frames goes high byte first.
            const bool low = crc_left_ == 1u;
            shift_out_ = bits() == 16 || !crc16() ? tx_crc_ : static_cast<uint16_t>((tx_crc_ >> (low ? 0 : 8)) & 0xFFu);
            frame_is_crc_ = true;
            --crc_left_;
            return true;
        }
        frame_is_crc_ = false;
        if (tx_.count < frame_bytes()) {
            return false;
        }
        shift_out_ = tx_.pop();
        if (frame_bytes() == 2u) {
            shift_out_ = static_cast<uint16_t>(shift_out_ | tx_.pop() << 8);
        }
        return true;
    }
    /// The last bit sampled: the frame counted, checked and kept.
    void frame_in() {
        ++counts_.frames;
        const uint16_t frame = shift_in_;
        if (frame_is_crc_) {
            checksum_in(frame);
        } else {
            if (crc_over_) {
                crc_over_ = false;
                tx_crc_ = rx_crc_ = 0;
            }
            if (regs_.has(Cr1::reg, Cr1::crcen)) {
                tx_crc_ = crc_of(tx_crc_, shift_out_);
                rx_crc_ = crc_of(rx_crc_, frame);
            }
            checksum_due();
        }
        if (!receives()) {
            return;   // one line, outward: the receiver takes nothing (measured)
        }
        // 35.5.11: with the checksum on, a receive-only end has one frame's
        // room and no FIFO.
        const size_t room = regs_.has(Cr1::reg, Cr1::crcen) && !sends() ? frame_bytes() : rx_.data.size();
        if (overrun_ || rx_.count + frame_bytes() > room) {
            overrun_ = true;
            ++counts_.lost;
            return;
        }
        rx_.push(static_cast<uint8_t>(frame));
        if (frame_bytes() == 2u) {
            rx_.push(static_cast<uint8_t>(frame >> 8));
        }
    }

    // ---- the checksum (35.5.14) -----------------------------------------------------------------

    bool crc16() const { return regs_.has(Cr1::reg, Cr1::crcl); }
    void crc_reset() {
        tx_crc_ = rx_crc_ = 0;
        crc_left_ = 0;
        crc_in_ = 0;
        crc_error_ = false;
        crc_over_ = frame_is_crc_ = dma_ended_ = false;
    }
    /// One frame through a calculator, in the order of the wire.
    uint16_t crc_of(uint16_t crc, uint16_t frame) const {
        const int n = bits();
        const int width = crc16() ? 16 : 8;
        const uint32_t keep = (1u << width) - 1u;
        const uint32_t polynomial = regs_.get(Regs::Crcpr::reg);
        uint32_t c = crc;
        for (int k = 0; k < n; ++k) {
            const int at = regs_.has(Cr1::reg, Cr1::lsbfirst) ? k : n - 1 - k;
            const bool in = ((frame >> at) & 1u) != 0u;
            const bool out = ((c >> (width - 1)) & 1u) != 0u;
            c = ((c << 1) ^ (in != out ? polynomial : 0u)) & keep;
        }
        return static_cast<uint16_t>(c);
    }
    /// A data frame ended: is it the last, and the checksum next?
    void checksum_due() {
        if (!regs_.has(Cr1::reg, Cr1::crcen) || tx_.count >= frame_bytes()) {
            return;
        }
        if (regs_.has(Cr1::reg, Cr1::crcnext) || dma_ended_) {
            dma_ended_ = false;
            regs_.set(Cr1::reg, Cr1::crcnext, 0);
            crc_left_ = crc16() && bits() == 8 ? 2 : 1;
            crc_in_ = 0;
        }
    }
    void checksum_in(uint16_t frame) {
        crc_in_ = static_cast<uint16_t>(bits() == 16 ? frame : crc_in_ << 8 | frame);
        if (crc_left_ == 0u) {
            crc_error_ = crc_error_ || (receives() && crc_in_ != rx_crc_);
            crc_over_ = true;
            frame_is_crc_ = false;
        }
    }
    /// CRCNEXT must land before the last data frame ends, and was measured
    /// to spoil both checksums in the last 26 cycles before it.
    void judge_crc_next() {
        if (!regs_.has(Cr1::reg, Cr1::crcen) || tx_.count >= frame_bytes()) {
            return;
        }
        if (master() && !running_) {
            regs_.breach("CRCNEXT set with no frame on the wire: the checksum is never sent");
        } else if (master() && running_) {
            const int left = 2 * bits() - 1 - half_;
            const uint64_t until = left < 0 ? 0u : (due_ - SimBus::now()) + static_cast<uint64_t>(left) * half();
            if (until < 26u) {
                regs_.breach("CRCNEXT set " + std::to_string(until) + " cycles before the last frame's end: too late");
            }
        }
    }

    // ---- the master's engine ------------------------------------------------------------------------

    /// The least cycles from the store that gives an idle master something to
    /// do to its first half period; a slower clock's half period is longer.
    static constexpr uint32_t start_cycles = 2;

    void kick() {
        if (!gate_ || !enabled() || !master() || running_ || i2s()) {
            return;
        }
        if (sends() ? has_frame() : true) {
            begin_frame(true);
            due_ = SimBus::now() + std::max(start_cycles, half());
        }
    }
    void begin_frame(bool from_rest) {
        running_ = true;
        half_ = ti() ? (from_rest ? -2 : 0) : pulses() ? -1 : 0;
        waiting_ = true;
    }

    /// The half period where a frame's own time ends.
    int frame_end() const {
        const int n = bits();
        if (ti()) {
            return 2 * (n <= 5 ? n + 1 : n);   // 4 and 5 bits carry a dummy one (35.5.13)
        }
        return pulses() ? 2 * n + 3 : 2 * n;
    }

    void master_step() {
        const int n = bits();
        if (half_ == frame_end()) {
            end_frame();
            return;
        }
        if (waiting_ && half_ >= (ti() ? 0 : half_)) {
            waiting_ = false;
            if (sends()) {
                (void)take_frame();
            } else {
                frame_is_crc_ = crc_left_ != 0u;
                crc_left_ = frame_is_crc_ ? static_cast<uint8_t>(crc_left_ - 1u) : crc_left_;
            }
        }
        const int k = half_ / 2;
        const bool odd = half_ % 2 != 0;
        if (half_ == -2) {                                   // TI: the pulse before the first frame
            nss_level_ = true;
            sck_level_ = true;
        } else if (half_ == -1) {
            if (ti()) {
                sck_level_ = false;
            } else {
                nss_level_ = false;
                put_bit(0);
            }
        } else if (half_ < 2 * n) {
            if (!odd) {
                put_bit(k);
                if (cpha()) {
                    sck_level_ = !cpol();
                } else {
                    sck_level_ = cpol();
                }
                if (ti()) {
                    nss_level_ = n > 5 && k == n - 1 && goes_on();
                }
            } else {
                sample(k);
                sck_level_ = cpha() ? cpol() : !cpol();
                if (k == n - 1) {
                    outputs();
                    frame_in();
                }
            }
        } else if (ti()) {                                   // the dummy bit of 4 and 5
            sck_level_ = !odd;
            nss_level_ = !odd ? goes_on() : nss_level_;
        } else if (half_ == 2 * n) {
            sck_level_ = cpol();
        } else if (half_ == 2 * n + 1) {
            nss_level_ = true;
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
            // Its first half period is this instant. In TI mode a pulse is ahead
            // of every frame (Figure 370): one that came too late for the last
            // bit's, the checksum's among them, brings its own.
            begin_frame(ti() && !nss_level_);
        } else {
            running_ = stopping_ = false;
            due_ = SimBus::never;
            nss_level_ = ti() ? false : nss_level_;
        }
        outputs();
    }

    // ---- the slave's engine ---------------------------------------------------------------------------

    /// A frame out of the FIFO into an idle shifter: at a write, at the
    /// enable, at the last sample of the frame before.
    void load_slave() {
        if (!enabled() || master() || fresh_ || begun_ || !sends()) {
            return;
        }
        fresh_ = take_frame();
        if (fresh_ && !ti() && !cpha() && sck.seen == cpol()) {
            put_bit(0);   // before the first edge, and before nobody's
        }
    }

    void sck_moved() {
        if (i2s()) {
            i2s_.ck_moved();
            return;
        }
        if (!gate_ || !enabled() || master()) {
            return;
        }
        if (ti()) {
            ti_edge(sck.seen);
            outputs();
            return;
        }
        if (!select_low()) {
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
            if (++count_ == bits()) {
                end_slave();
            }
        }
        outputs();
    }
    void begin_slave() {
        if (!begun_) {
            begun_ = true;
            if (!fresh_ && sends()) {
                ++counts_.stale;   // nothing new: the old frame goes again
            }
            if (!sends()) {
                frame_is_crc_ = crc_left_ != 0u;
                crc_left_ = frame_is_crc_ ? static_cast<uint8_t>(crc_left_ - 1u) : crc_left_;
            }
        }
    }
    void end_slave() {
        count_ = 0;
        begun_ = fresh_ = false;
        frame_in();
        load_slave();
    }

    /// The TI protocol at a slave: a frame follows the clock period in which
    /// NSS was high, and a pulse inside a frame is an error (35.5.11).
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
            const bool last = ++count_ == bits();
            if (last) {
                end_slave();
                // t_release: half a period of this end's own baud rate and 4
                // to 6 clocks (35.5.13).
                release_ = SimBus::now() + half() + 5u;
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
    bool gate_ = false;
    SimI2sV3 i2s_{regs_, gate_, sck, nss, mosi, mck};

    SimSpiFifo tx_{};
    SimSpiFifo rx_{};
    bool overrun_ = false;
    bool overrun_read_ = false;
    /// From the select's fall to MODF: some tens of cycles, measured on an
    /// STM32G0; the manual gives no figure.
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
    bool stopping_ = false;   ///< a receive-only master's last frame, SPE already down
    bool waiting_ = false;    ///< the frame begun has not been taken from the FIFO yet
    int half_ = 0;
    uint64_t due_ = SimBus::never;

    // The slave's.
    bool fresh_ = false;      ///< the shifter holds a frame not yet begun
    bool begun_ = false;
    bool armed_ = false;      ///< TI: the pulse seen, the frame next
    bool data_held_ = false;  ///< TI: MISO driven
    int count_ = 0;
    uint64_t release_ = SimBus::never;

    // The checksum.
    uint16_t tx_crc_ = 0;
    uint16_t rx_crc_ = 0;
    uint16_t crc_in_ = 0;
    uint8_t crc_left_ = 0;    ///< checksum frames still to begin
    bool frame_is_crc_ = false;
    bool crc_error_ = false;
    bool crc_over_ = false;   ///< the next data frame starts both calculators again
    bool dma_ended_ = false;  ///< the transmit channel's last beat is in the FIFO

    Counts counts_{};
};

/// The I2S kernel clock's choices on the simulated chip: one that runs, at
/// the core's rate.
enum class SimI2sClock : uint8_t { core = 0 };

/**
 * The simulated chip's table for the block (SpiV3Chip): three instances,
 * the first two with an I2S, the last two on one interrupt line, as an
 * STM32G0B1 has them. Every signal is on alternate function 5 of the pads
 * route() names.
 */
struct SimSpi : SimChip {
    using I2sClock = SimI2sClock;

    static constexpr uint8_t instances = 3;

    template <uint8_t n>
    static SimSpiV3& model() {
        static_assert(n >= 1u && n <= instances);
        return models_[n - 1u];
    }

    template <uint8_t n>
    static constexpr bool present() {
        return n >= 1u && n <= instances;
    }
    template <uint8_t n>
    static SpiV3Regs::Block<SimWord>& regs() {
        return model<n>().block;
    }
    template <uint8_t n>
    static constexpr uint8_t irq() {
        return n == 1u ? 25u : 26u;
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
    template <uint8_t n>
    static bool i2s_kernel_clock(SimI2sClock) {
        return has_i2s<n>();
    }
    template <uint8_t n>
    static SimI2sClock i2s_kernel_clock() {
        return SimI2sClock::core;
    }
    template <uint8_t n>
    static constexpr uint8_t dma_rx_request() {
        return static_cast<uint8_t>(14u + 2u * n);
    }
    template <uint8_t n>
    static constexpr uint8_t dma_tx_request() {
        return static_cast<uint8_t>(15u + 2u * n);
    }

    /// The machine at time zero, the three instances on its bus, its pads,
    /// its interrupt lines and its DMA.
    static void reset(const SimPace& pace = {}, const SimDmaPace& dma = {}) {
        SimChip::reset(pace, dma);
        join<1>({'A', 5}, {'A', 6}, {'A', 7}, {'A', 4}, {'A', 3});
        join<2>({'B', 13}, {'B', 14}, {'B', 15}, {'B', 12}, {'B', 11});
        join<3>({'C', 10}, {'C', 11}, {'C', 12}, {'C', 9}, {'C', 8});
    }

private:
    template <uint8_t n>
    static void join(SimPadName sck, SimPadName miso, SimPadName mosi, SimPadName nss, SimPadName mck) {
        SimSpiV3& m = model<n>();
        SimPads::route(sck, 5, m.sck);
        SimPads::route(miso, 5, m.miso);
        SimPads::route(mosi, 5, m.mosi);
        SimPads::route(nss, 5, m.nss);
        SimPads::route(mck, 5, m.mck);
        m.power_on();
        SimBus::attach(m, &m.block, sizeof m.block);
        SimBus::wire(irq<n>(), [](const void* self) { return static_cast<const SimSpiV3*>(self)->raised(); }, &m);
        SimDma::request(dma_rx_request<n>(), [](const void* self) { return static_cast<const SimSpiV3*>(self)->dma_rx(); },
                        &m);
        SimDma::request(dma_tx_request<n>(), [](const void* self) { return static_cast<const SimSpiV3*>(self)->dma_tx(); },
                        &m);
    }

    static inline std::array<SimSpiV3, instances> models_{{{"SPI1", true}, {"SPI2", true}, {"SPI3", false}}};
};

static_assert(SpiV3Chip<SimSpi>);

} // namespace brio
