/*
 * sim_wch_spi_v1.hpp
 *
 * The SPI of WCH's CH32 parts made of RAM: the peripheral that
 * brio/wch/spi_v1.hpp drives, shifting real frames bit by bit over the
 * simulated pads (brio/host/sim_pads.hpp). Beside it SimWchSpiChip<part>, the
 * chip's table that puts the driver on it, once for each die whose behaviour
 * differs: one instance as a CH32V006, a CH32V003 or a CH32X035 has it, or
 * three as a CH32V303 has them, the second and the third with their I2S.
 *
 *     using Chip = brio::SimWchSpiChip<brio::SimWchPart::v006>;
 *     using Host = brio::WchSpiV1Host<Chip, 1, Chip::spi_pins(1, 0)>;
 *     Chip::reset({.access = 2});                      // the machine at time zero
 *     brio::SimPads::join({'A', 7}, {'A', 6});         // MOSI to MISO
 *     Host::init(brio::SimClock<48'000'000>{});        // the driver, unchanged
 *
 * The model is written from the four manuals (docs/wch/spi_v1.md names them)
 * over the register description the driver uses, and from what was measured
 * on silicon where the manuals are silent or wrong. What differs between dies
 * is one line each of SimWchSpiKind, with the part it was measured on.
 *
 * TIME. An SCK period is (2 << BR) cycles of the instance's bus, of which one
 * is `bus_cycles` of the core's. A frame of n bits is 2n half periods numbered
 * from 0: half period 2k begins with bit k put on the wire, 2k + 1 with bit k
 * sampled, and the frame ends at 2n, where the next one begins when the
 * transmit buffer holds one. The first frame begins two bus cycles after the
 * store that asks for it.
 *
 * THE FLAGS:
 *   - TXE rises when the buffer goes to the shifter: in a host as the frame
 *     begins, in a client with its first bit sampled (measured, CH32V006K8U6);
 *   - RXNE rises at the frame's END in a host, in all four modes, and not
 *     half a bit before as 16.2.2 has it (measured, CH32V006K8U6 and
 *     CH32V003F4P6);
 *   - BSY falls with it - but on the CH32X035 a few cycles before the frame
 *     lands (measured, CH32X035F8U6). A client's is up while a frame shifts.
 *
 * WHAT IT REPORTS as a breach, beside what the registers' description forbids
 * (brio/host/sim_registers.hpp): an access with the clock gate closed; DATAR
 * written while TXE is low, or a 16-bit frame by a byte; a transmitting host
 * disabled with a frame still in it; CRCNEXT with no frame left before it; a
 * checksum register read while BSY is up; HSRXEN set at a rate other than /2;
 * a block begun over a DMA request raised while its channel was disabled,
 * which the controller keeps and serves at the enable (measured, CH32V006K8U6:
 * every block after the first shifted by one) unless the block's own reset
 * came between; a client that answers in a mode or an order its die does not.
 *
 * WHAT IT CHOOSES where the sources are silent, each time against the
 * driver: an answer a client is given after the first edge of a frame is a
 * frame late; a client with nothing to send repeats what it sent; a select
 * lost inside a frame throws the frame away; the mode fault comes some cycles
 * after its cause; the frames that arrive while an overrun stands are lost.
 *
 * THE I2S. While I2SCFGR.I2SMOD is set the data register, the status register
 * and the pads are those of brio/host/sim_i2s_v2.hpp, the model of ST's: the
 * two registers of the audio face have the same fields at the same places,
 * asserted below. Two things differ and are here: there is no frame error,
 * and a transmitting face with I2SE clear reads TXE up and keeps the datum it
 * is given as its first (measured, CH32V303VCT6).
 *
 * WHAT IT DOES NOT DO: the time a client takes to put an answer out, so a
 * host's last bit at a high rate is never late here; the slew of a pad; the
 * second high-speed bit, HSRXEN2, which one lot has and another has not.
 *
 * The static state of SimWchSpiChip<part> is one machine; reset() first in
 * every test.
 */

#pragma once

#include <stddef.h>
#include <stdint.h>

#include <algorithm>
#include <array>
#include <string>

#include "host/sim_bus.hpp"
#include "host/sim_chip.hpp"
#include "host/sim_dma_wch.hpp"
#include "host/sim_i2s_v2.hpp"
#include "host/sim_pads.hpp"
#include "host/sim_registers.hpp"
#include "st/regs/spi_v2.hpp"
#include "wch/regs/spi_v1.hpp"
#include "wch/spi_v1.hpp"

namespace brio {

/// The dies that differ in what the model does.
enum class SimWchPart : uint8_t { v006, v003, x035, v303 };

/// What differs between them, each measured on the part named.
struct SimWchSpiKind {
    enum class Overrun : uint8_t {
        /// OVR falls at a STATR load that follows a DATAR read (CH32V006K8U6).
        status_after_data,
        /// OVR falls at a DATAR read that follows a STATR load which showed
        /// it, and at nothing else (CH32X035F8U6; the CH32V003F4P6 the same).
        data_after_status,
        /// As the first, but the load that clears it still reads it up
        /// (CH32V203C8T6, CH32V303VCT6).
        status_after_data_late,
    };
    Overrun overrun = Overrun::status_after_data;
    /// The two steps that put MODF down - a STATR read, a CTLR1 write - are
    /// broken by a read of CTLR1 or CTLR2 between them (CH32V203C8T6).
    bool fault_strict = true;
    /// STATR loads after the clearing write that may still show MODF
    /// (CH32X035F8U6: the store is posted).
    uint8_t fault_echo = 0;
    /// Core cycles by which BSY falls before the last frame lands
    /// (CH32X035F8U6, where it lands between the STATR load that shows BSY low
    /// and the DATAR load after it: less than two accesses of the fastest core
    /// here).
    uint8_t busy_early = 0;
    /// HSRXEN makes the divider BR + 2 (CH32X035F8U6) - and is not readable on
    /// any part but the CH32V006 (16.3.8 of its manual).
    bool second_ladder = false;
    bool hscr_reads = false;
    /// CTLR2.ODEN is there (the CH32X035).
    bool open_drain = false;
    /// A client answers only with CPOL = 1 (CH32V006K8U6), or only MSb first
    /// (CH32X035F8U6).
    bool answers_cpol_high = false;
    bool answers_msb = false;
    /// A DATAR read in the bit before the next answer goes to the shifter
    /// loses that answer (CH32V006K8U6).
    bool read_loses_answer = false;
    /// SSOE drives the pad low from the first frame on, not from SPE
    /// (CH32V203C8T6, CH32X035F8U6); 16.2.1 says "while SPE is set".
    bool ssoe_with_frame = false;
};

constexpr SimWchSpiKind sim_wch_spi_kind(SimWchPart p) {
    using Overrun = SimWchSpiKind::Overrun;
    switch (p) {
        case SimWchPart::v006:
            return {.hscr_reads = true, .answers_cpol_high = true, .read_loses_answer = true};
        case SimWchPart::v003:
            return {.overrun = Overrun::data_after_status, .answers_cpol_high = true, .read_loses_answer = true};
        case SimWchPart::x035:
            return {.overrun = Overrun::data_after_status, .fault_echo = 2, .busy_early = 2, .second_ladder = true,
                    .open_drain = true, .answers_msb = true, .ssoe_with_frame = true};
        case SimWchPart::v303: break;
    }
    return {.overrun = Overrun::status_after_data_late, .ssoe_with_frame = true};
}

class SimWchSpiV1 {
public:
    using Regs = WchSpiV1Regs;
    using Ctlr1 = Regs::Ctlr1;
    using Ctlr2 = Regs::Ctlr2;
    using Statr = Regs::Statr;
    using I2scfgr = Regs::I2scfgr;
    using Overrun = SimWchSpiKind::Overrun;

    static constexpr uint8_t columns = 2;
    /// The five signals, in the order of the pads a column names.
    enum Line : uint8_t { sck, miso, mosi, nss, mck, lines };

    SimWchSpiV1(const char* name, uint32_t cycles, bool with_i2s, const SimWchSpiKind& kind)
        : bus_cycles(cycles), has_i2s(with_i2s), regs_(Regs::block, name), kind_(kind) {
        for (uint8_t c = 0; c < columns; ++c) {
            for (uint8_t i = 0; i < lines; ++i) {
                for (SimSignal* s : {&out_[c][i], &in_[c][i]}) {
                    s->self = this;
                    s->moved = [](void* self) { static_cast<SimWchSpiV1*>(self)->pads_moved(); };
                }
            }
        }
    }
    SimWchSpiV1(const SimWchSpiV1&) = delete;
    SimWchSpiV1& operator=(const SimWchSpiV1&) = delete;

    /// Core cycles more by which BSY falls early, on every part: a die that
    /// was not measured may have them.
    static inline uint8_t busy_earlier = 0;

    const uint32_t bus_cycles;
    const bool has_i2s;

    Regs::Block<SimWord> block{};

    /// A pad as the peripheral's output, and as the input it listens on: the
    /// CH32 has no function number, a pad is one or the other by its mode.
    SimSignal& output(uint8_t column, Line line) { return out_[column][line]; }
    SimSignal& input(uint8_t column, Line line) { return in_[column][line]; }

    /// The AFIO's choice of pads.
    void route(uint8_t column) {
        column_ = column;
        outputs();
        pads_moved();
    }

    struct Counts {
        uint32_t frames = 0;  ///< frames shifted whole
        uint32_t lost = 0;    ///< frames that arrived with nowhere to go
        uint32_t stale = 0;   ///< frames a client answered with nothing new
        uint32_t broken = 0;  ///< frames thrown away by a select
    };
    const Counts& counts() const { return counts_; }

    /// Whether the DMA channel of each request is enabled: the chip's.
    bool (*channel_on)(const void* self, bool transmit) = nullptr;
    const void* channels = nullptr;

    void bus_clock(bool on) {
        gate_ = on;
        outputs();
    }
    bool bus_clock() const { return gate_; }

    void power_on() {
        gate_ = false;
        column_ = 0;
        reset();
        counts_ = {};
    }

    void reset() {
        regs_.reset();
        tx_ = rx_ = 0;
        tx_full_ = rx_full_ = false;
        overrun_ = overrun_step_ = false;
        mode_fault_ = mode_fault_seen_ = false;
        echo_ = 0;
        fault_due_ = SimBus::never;
        running_ = tail_ = stopping_ = false;
        fresh_ = begun_ = false;
        count_ = 0;
        shift_out_ = shift_in_ = 0;
        sck_level_ = data_level_ = false;
        nss_level_ = true;
        due_ = SimBus::never;
        i2s_held_ = false;
        kept_tx_ = kept_rx_ = false;
        crc_reset();
        i2s_.reset();
        outputs();
    }

    bool raised() const {
        const uint32_t en = regs_.get(Ctlr2::reg);
        const uint32_t st = status();
        return gate_ &&
               (((en & Ctlr2::txeie) != 0u && (st & Statr::txe) != 0u) ||
                ((en & Ctlr2::rxneie) != 0u && (st & Statr::rxne) != 0u) ||
                ((en & Ctlr2::errie) != 0u && (st & (Statr::crcerr | Statr::modf | Statr::ovr | Statr::udr)) != 0u));
    }

    /// The two requests, as the controller looks at them with the channel
    /// enabled: what was raised before that is served now.
    bool dma_tx() const { return kept(kept_tx_, "transmit") || asks_tx(); }
    bool dma_rx() const { return kept(kept_rx_, "receive") || asks_rx(); }

    uint32_t read(uint32_t offset, uint8_t bytes) {
        if (!gate_) {
            regs_.breach("read with its clock gate closed");
            return 0;
        }
        if (offset == Statr::reg.offset) {
            return i2s() ? i2s_status_read() : status_read();
        }
        if (offset == Regs::Datar::reg.offset) {
            return i2s() ? i2s_.read_data(bytes) : data_read();
        }
        if (kind_.fault_strict && (offset == Ctlr1::reg.offset || offset == Ctlr2::reg.offset)) {
            mode_fault_seen_ = false;
        }
        if (offset == Regs::Rcrcr::reg.offset || offset == Regs::Tcrcr::reg.offset) {
            if (busy()) {
                regs_.breach("a checksum register read while BSY is up");
            }
            return offset == Regs::Rcrcr::reg.offset ? rx_crc_ : tx_crc_;
        }
        if (offset == Regs::Hscr::reg.offset && !kind_.hscr_reads) {
            return 0;
        }
        return regs_.software_read(offset);
    }

    void write(uint32_t offset, uint32_t value, uint8_t bytes) {
        if (!gate_) {
            regs_.breach("written with its clock gate closed");
            return;
        }
        if (offset == Regs::Datar::reg.offset) {
            if (i2s()) {
                i2s_write(value, bytes);
            } else {
                write_data(value, bytes);
            }
            return;
        }
        regs_.put(Statr::reg, status());
        const uint32_t ctlr1 = regs_.get(Ctlr1::reg);
        const uint32_t ctlr2 = regs_.get(Ctlr2::reg);
        const uint32_t i2scfgr = regs_.get(I2scfgr::reg);
        if (offset == Ctlr1::reg.offset && mode_fault_) {
            // Measured, CH32V203C8T6: "while MODF stands, a CTLR1 write
            // raising SPE does not take"; MSTR is held with it.
            value &= ~(Ctlr1::spe | Ctlr1::mstr);
        }
        if (offset == Ctlr2::reg.offset && !kind_.open_drain && (value & Ctlr2::oden) != 0u) {
            regs_.breach("ODEN set on a part that has none");
            value &= ~Ctlr2::oden.mask;
        }
        regs_.software_write(offset, value, bytes);
        if (offset == Ctlr1::reg.offset) {
            if (mode_fault_seen_) {
                // 16.2.7: "a read or write operation to R16_SPI_STATR, then
                // write R16_SPI_CTLR1" - with the cause gone.
                mode_fault_ = select_low();
                echo_ = mode_fault_ ? uint8_t{0} : kind_.fault_echo;
            }
            control_moved(ctlr1);
        } else if (offset == Ctlr2::reg.offset) {
            requests_moved(ctlr2);
        } else if (offset == Statr::reg.offset) {
            crc_error_ = crc_error_ && regs_.has(Statr::reg, Statr::crcerr);
        } else if (offset == I2scfgr::reg.offset) {
            if (i2s() && !has_i2s) {
                regs_.breach("I2SMOD set on an instance without an I2S");
            }
            i2s_moved(i2scfgr);
        }
        mode_fault_seen_ = offset == Statr::reg.offset && mode_fault_ && !select_low();
        if (i2s()) {
            outputs();
            return;
        }
        select_moved();
        outputs();
        kick();
    }

    uint64_t next() const { return std::min({due_, fault_due_, i2s_.next()}); }

    void run() {
        if (fault_due_ <= SimBus::now()) {
            fault_due_ = SimBus::never;
            if (faulty()) {
                raise_fault();
            }
        }
        if (i2s_.next() <= SimBus::now()) {
            i2s_.run();
            outputs();
            if (i2s()) {
                requests_checked(Statr::txe | Statr::rxne);
            }
        }
        if (due_ <= SimBus::now()) {
            host_step();
        }
    }

private:
    bool asks_tx() const { return gate_ && regs_.has(Ctlr2::reg, Ctlr2::txdmaen) && (status() & Statr::txe) != 0u; }
    bool asks_rx() const { return gate_ && regs_.has(Ctlr2::reg, Ctlr2::rxdmaen) && (status() & Statr::rxne) != 0u; }
    bool kept(bool& latch, const char* which) const {
        if (latch) {
            latch = false;
            regs_.breach(std::string("a block begun over a ") + which + " request raised before its channel was enabled");
        }
        return false;
    }

    bool enabled() const { return regs_.has(Ctlr1::reg, Ctlr1::spe); }
    bool host() const { return regs_.has(Ctlr1::reg, Ctlr1::mstr); }
    bool cpol() const { return regs_.has(Ctlr1::reg, Ctlr1::cpol); }
    bool cpha() const { return regs_.has(Ctlr1::reg, Ctlr1::cpha); }
    bool lsb_first() const { return regs_.has(Ctlr1::reg, Ctlr1::lsbfirst); }
    int bits() const { return regs_.has(Ctlr1::reg, Ctlr1::dff) ? 16 : 8; }
    bool one_line() const { return regs_.has(Ctlr1::reg, Ctlr1::bidimode); }
    static bool sends(uint32_t ctlr1) {
        return (ctlr1 & Ctlr1::bidimode) != 0u ? (ctlr1 & Ctlr1::bidioe) != 0u : (ctlr1 & Ctlr1::rxonly) == 0u;
    }
    bool sends() const { return sends(regs_.get(Ctlr1::reg)); }
    bool receives() const { return !one_line() || !regs_.has(Ctlr1::reg, Ctlr1::bidioe); }
    bool nss_output() const { return !regs_.has(Ctlr1::reg, Ctlr1::ssm) && regs_.has(Ctlr2::reg, Ctlr2::ssoe); }
    bool select_low() const {
        return regs_.has(Ctlr1::reg, Ctlr1::ssm) ? !regs_.has(Ctlr1::reg, Ctlr1::ssi) : !line_[nss].seen;
    }

    /// 16.3.1: "000: FHCLK/2 ... 111: FHCLK/256", and with HSRXEN set "the SCK
    /// frequency is FHCLK/(BR+2)" (measured, CH32X035F8U6).
    uint32_t period() const {
        const uint32_t br = regs_.get(Ctlr1::reg, Ctlr1::br);
        const bool second = kind_.second_ladder && regs_.has(Regs::Hscr::reg, Regs::Hscr::hsrxen);
        return bus_cycles * (second ? br + 2u : 2u << br);
    }
    uint32_t half(int which) const { return which % 2 == 0 ? period() / 2u : period() - period() / 2u; }

    uint32_t status() const {
        if (i2s()) {
            const uint32_t audio = i2s_.status() & Statr::reg.defined();
            return i2s_waits() ? audio | (i2s_held_ ? 0u : Statr::txe.mask) : audio;
        }
        uint32_t st = 0;
        st |= Statr::rxne.of(rx_full_);
        st |= Statr::txe.of(!tx_full_);
        st |= Statr::crcerr.of(crc_error_);
        st |= Statr::modf.of(mode_fault_ || echo_ != 0u);
        st |= Statr::ovr.of(overrun_);
        st |= Statr::bsy.of(busy());
        return st;
    }

    bool busy() const {
        if (host() || running_) {
            if (one_line() && !sends()) {
                return false;
            }
            return running_ && (!tail_ || goes_on() || SimBus::now() + kind_.busy_early + busy_earlier < due_);
        }
        return enabled() && begun_;
    }

    uint32_t status_read() {
        const uint32_t st = status();
        if (overrun_ && overrun_step_ && kind_.overrun != Overrun::data_after_status) {
            overrun_ = overrun_step_ = false;
            return kind_.overrun == Overrun::status_after_data ? st & ~Statr::ovr.mask : st;
        }
        if (kind_.overrun == Overrun::data_after_status) {
            overrun_step_ = overrun_;
        }
        mode_fault_seen_ = mode_fault_ && !select_low();
        echo_ -= echo_ != 0u && !mode_fault_ ? 1u : 0u;
        return st;
    }

    uint32_t data_read() {
        if (kind_.overrun == Overrun::data_after_status) {
            overrun_ = overrun_ && !overrun_step_;
            overrun_step_ = false;
        } else {
            overrun_step_ = overrun_;
        }
        read_at_ = SimBus::now();
        read_over_answer_ = tx_full_;
        rx_full_ = false;
        return rx_;
    }

    void write_data(uint32_t value, uint8_t bytes) {
        if (bytes == 1u && bits() == 16) {
            regs_.breach("DATAR written by a byte with frames of 16 bits");
        }
        if (tx_full_) {
            regs_.breach("DATAR written with TXE low: a frame is lost");
        }
        if (regs_.has(Ctlr1::reg, Ctlr1::crcnext)) {
            regs_.breach("DATAR written with CRCNEXT up");
        }
        tx_ = static_cast<uint16_t>(value);
        tx_full_ = true;
        read_over_answer_ = false;
        dma_ended_ = dma_ended_ || SimBus::last_beat();
        load_client();
        outputs();
        kick();
    }

    void control_moved(uint32_t before) {
        const uint32_t now = regs_.get(Ctlr1::reg);
        const uint32_t rose = now & ~before;
        const uint32_t fell = before & ~now;
        if ((rose & Ctlr1::crcen) != 0u) {
            crc_reset();
        }
        if ((rose & Ctlr1::crcnext) != 0u) {
            judge_crc_next();
        }
        if ((rose & Ctlr1::spe) != 0u) {
            stopping_ = tail_ = false;
            count_ = 0;
            begun_ = fresh_ = false;
            // The select SSOE drives: at SPE, or with the first frame.
            nss_level_ = kind_.ssoe_with_frame;
            load_client();
        }
        if (!running_) {
            sck_level_ = cpol();
        }
        if ((fell & Ctlr1::spe) != 0u) {
            if (!host()) {
                begun_ = false;
            } else if (!sends()) {
                // 16.2.2 of receive-only: the frame that is shifting ends.
                stopping_ = running_;
            } else {
                if (busy() || has_frame()) {
                    regs_.breach("a transmitting host disabled with a frame still in it");
                }
                running_ = tail_ = false;
                due_ = SimBus::never;
                nss_level_ = true;
            }
        }
    }

    /// A request that rises with its channel disabled is kept by the
    /// controller and served at the next enable (measured, CH32V006K8U6).
    /// The block's reset pulse takes it away (measured, CH32V006K8U6 and
    /// CH32V003F4P6).
    void requests_moved(uint32_t before) {
        const uint32_t rose = regs_.get(Ctlr2::reg) & ~before;
        requests_checked(((rose & Ctlr2::txdmaen) != 0u ? Statr::txe.mask : 0u) |
                         ((rose & Ctlr2::rxdmaen) != 0u ? Statr::rxne.mask : 0u));
    }
    void requests_checked(uint32_t flags) {
        if (channel_on == nullptr) {
            return;
        }
        kept_tx_ = kept_tx_ || ((flags & Statr::txe) != 0u && asks_tx() && !channel_on(channels, true));
        kept_rx_ = kept_rx_ || ((flags & Statr::rxne) != 0u && asks_rx() && !channel_on(channels, false));
    }

    // --- The select and the mode fault --------------------------------------

    void select_moved() {
        if (i2s() || !gate_ || !enabled()) {
            return;
        }
        if (host()) {
            fault_due_ = !faulty() ? SimBus::never : std::min(fault_due_, SimBus::now() + fault_delay);
            return;
        }
        if (!select_low() && (count_ != 0 || begun_)) {
            ++counts_.broken;
            count_ = 0;
            begun_ = false;
        }
        if (!cpha() && count_ == 0) {
            put_bit(0);
        }
        outputs();
    }

    /// 16.2.7: the NSS pad low on a host whose select is the hardware's, or
    /// SSI clear on one whose select is software's.
    bool faulty() const { return gate_ && !i2s() && enabled() && host() && !nss_output() && select_low(); }

    void raise_fault() {
        mode_fault_ = true;
        running_ = stopping_ = tail_ = false;
        due_ = SimBus::never;
        regs_.set(Ctlr1::reg, Ctlr1::spe, 0);
        regs_.set(Ctlr1::reg, Ctlr1::mstr, 0);
        outputs();
    }

    // --- The pads -----------------------------------------------------------

    void drive(Line which, bool on, bool level) {
        SimSignal& s = line_[which];
        s.drives = on;
        s.level = level;
    }

    void outputs() {
        if (i2s()) {
            i2s_.outputs();
        } else {
            const bool on = gate_ && (enabled() || stopping_);
            const bool m = host();
            // 16.3.2, ODEN: the high level is the wire's to give.
            const bool od = regs_.has(Ctlr2::reg, Ctlr2::oden);
            drive(nss, on && m && nss_output() && !(od && nss_level_), nss_level_);
            drive(mosi, on && m && sends() && !(od && data_level_), data_level_);
            drive(miso, on && !m && sends() && select_low() && !(kind_.answers_msb && lsb_first()), data_level_);
            drive(sck, on && m && !(od && sck_level_), sck_level_);
            drive(mck, false, false);
        }
        for (uint8_t c = 0; c < columns; ++c) {
            for (uint8_t i = 0; i < lines; ++i) {
                SimPads::update(out_[c][i], c == column_ && line_[i].drives, line_[i].level);
            }
        }
    }

    /// What the pads of the chosen column read, whichever of the two modes
    /// each is in; an edge of SCK or of the select is acted on.
    void pads_moved() {
        bool moved[lines];
        for (uint8_t i = 0; i < lines; ++i) {
            const SimSignal& s = !in_[column_][i].pads.empty() ? in_[column_][i] : out_[column_][i];
            moved[i] = line_[i].seen != s.seen;
            line_[i].seen = s.seen;
        }
        if (moved[nss]) {
            if (i2s()) {
                i2s_.ws_moved();
            } else {
                select_moved();
            }
        }
        if (moved[sck]) {
            if (i2s()) {
                i2s_.ck_moved();
                requests_checked(Statr::txe | Statr::rxne);
            } else {
                sck_moved();
            }
        }
        if (moved[nss] || moved[sck]) {
            outputs();
        }
    }

    // --- The shifter --------------------------------------------------------

    int place(int k) const { return lsb_first() ? k : bits() - 1 - k; }
    void put_bit(int k) { data_level_ = ((shift_out_ >> place(k)) & 1u) != 0u; }
    bool wire_in() const { return host() != one_line() ? line_[miso].seen : line_[mosi].seen; }
    void sample(int k) {
        if (k == 0) {
            shift_in_ = 0;
        }
        shift_in_ = static_cast<uint16_t>(shift_in_ | (wire_in() ? 1u << place(k) : 0u));
    }

    bool has_frame() const { return tx_full_ || crc_due_; }

    void take_frame() {
        frame_is_crc_ = crc_due_;
        if (crc_due_) {
            crc_due_ = false;
            shift_out_ = tx_crc_;
        } else if (tx_full_) {
            shift_out_ = tx_;
        }
    }

    void frame_in() {
        ++counts_.frames;
        const uint16_t frame = shift_in_;
        if (regs_.has(Ctlr1::reg, Ctlr1::crcen)) {
            if (frame_is_crc_) {
                // 16.2.5: CRCERR when the checksum that came is not the one
                // calculated over what came before it.
                crc_error_ = crc_error_ || (receives() && frame != rx_crc_);
            } else {
                tx_crc_ = crc_of(tx_crc_, shift_out_);
                rx_crc_ = crc_of(rx_crc_, frame);
                // After CRCNEXT - or the DMA's last datum, with no CRCNEXT
                // written (measured, CH32V203C8T6) - the checksum follows.
                if (!tx_full_ && (regs_.has(Ctlr1::reg, Ctlr1::crcnext) || dma_ended_)) {
                    dma_ended_ = false;
                    regs_.set(Ctlr1::reg, Ctlr1::crcnext, 0);
                    crc_due_ = true;
                }
            }
        }
        if (!receives()) {
            return;
        }
        if (overrun_ || rx_full_) {
            overrun_ = true;
            ++counts_.lost;
            return;
        }
        rx_ = frame;
        rx_full_ = true;
        requests_checked(Statr::rxne);
    }

    void crc_reset() {
        tx_crc_ = rx_crc_ = 0;
        crc_due_ = crc_error_ = frame_is_crc_ = dma_ended_ = false;
    }
    uint16_t crc_of(uint16_t crc, uint16_t frame) const {
        const int width = bits();
        for (int k = 0; k < width; ++k) {
            const bool in = ((frame >> place(k)) & 1u) != 0u;
            const bool out = ((crc >> (width - 1)) & 1u) != 0u;
            const uint32_t next = (static_cast<uint32_t>(crc) << 1) ^ (in != out ? regs_.get(Regs::Crcr::reg) : 0u);
            crc = static_cast<uint16_t>(next & ((1u << width) - 1u));
        }
        return crc;
    }
    void judge_crc_next() {
        if (!regs_.has(Ctlr1::reg, Ctlr1::crcen)) {
            regs_.breach("CRCNEXT set with CRCEN clear");
        } else if (host() ? !tx_full_ && !running_ : !tx_full_ && !begun_) {
            regs_.breach("CRCNEXT set with no data frame left before it: the checksum is never sent");
        }
    }

    // --- The host -----------------------------------------------------------

    void kick() {
        if (!gate_ || !enabled() || !host() || running_ || i2s() || (sends() && !has_frame())) {
            return;
        }
        if (regs_.has(Regs::Hscr::reg, Regs::Hscr::hsrxen) && regs_.get(Ctlr1::reg, Ctlr1::br) != 0u) {
            regs_.breach("a frame begun with HSRXEN set at a rate other than /2 (16.3.8)");
        }
        nss_level_ = false;
        begin_frame();
        due_ = SimBus::now() + 2u * bus_cycles;
        outputs();
    }

    void begin_frame() {
        running_ = true;
        tail_ = false;
        half_ = 0;
    }

    void host_step() {
        const int n = bits();
        if (half_ == 2 * n) {
            end_frame();
            if (!running_) {
                return;
            }
        }
        if (half_ == 0) {
            const bool data = !crc_due_;
            take_frame();
            tx_full_ = tx_full_ && !data;
        }
        const int k = half_ / 2;
        if (half_ % 2 == 0) {
            put_bit(k);
            sck_level_ = cpha() ? !cpol() : cpol();
        } else {
            sample(k);
            sck_level_ = cpha() ? cpol() : !cpol();
            tail_ = k == n - 1;
        }
        due_ += half(half_);
        ++half_;
        outputs();
    }

    bool goes_on() const { return enabled() && (sends() ? has_frame() : true); }

    /// The frame's last edge: what came lands here, with RXNE.
    void end_frame() {
        sck_level_ = cpol();
        frame_in();
        if (goes_on()) {
            begin_frame();
        } else {
            running_ = tail_ = stopping_ = false;
            due_ = SimBus::never;
        }
        outputs();
    }

    // --- The client ---------------------------------------------------------

    void load_client() {
        if (!enabled() || host() || fresh_ || begun_ || !has_frame()) {
            return;
        }
        fresh_ = true;
        take_frame();
        if (!cpha() && line_[sck].seen == cpol()) {
            put_bit(0);
        }
    }

    void sck_moved() {
        if (!gate_ || host() || !enabled() || !select_low()) {
            return;
        }
        const bool leading = line_[sck].seen != cpol();
        if (leading == cpha()) {
            if (cpha() && count_ == 0) {
                begin_client();
            }
            if (cpha() || !begun_ || count_ != 0) {
                put_bit(count_);
            }
        } else {
            if (count_ == 0) {
                begin_client();
            }
            sample(count_);
            sampled();
        }
    }

    bool answers() const { return sends() && (!out_[column_][miso].pads.empty()); }

    void begin_client() {
        if (begun_) {
            return;
        }
        begun_ = true;
        if (answers() && ((kind_.answers_cpol_high && !cpol()) || (kind_.answers_msb && lsb_first()))) {
            regs_.breach("a client answers in a mode or an order this die does not answer in");
        }
        if (!fresh_) {
            frame_is_crc_ = false;
            counts_.stale += sends() ? 1u : 0u;
        }
    }

    void sampled() {
        const uint64_t bit = SimBus::now() - sampled_at_;
        sampled_at_ = SimBus::now();
        if (count_ == 0 && fresh_ && !frame_is_crc_) {
            tx_full_ = false;
            if (kind_.read_loses_answer && read_over_answer_ && SimBus::now() - read_at_ < bit_) {
                // Measured, CH32V006K8U6: "a DATAR read in the bit before the
                // next answer goes to the shifter loses that answer".
                shift_out_ = 0;
                ++counts_.stale;
            }
        } else if (count_ != 0) {
            bit_ = bit;
        }
        if (++count_ == bits()) {
            count_ = 0;
            begun_ = fresh_ = false;
            frame_in();
            load_client();
        }
    }

    // --- The audio face -----------------------------------------------------

    bool i2s() const { return regs_.has(I2scfgr::reg, I2scfgr::i2smod); }
    /// A transmitting face, configured and not enabled.
    bool i2s_waits() const {
        return !regs_.has(I2scfgr::reg, I2scfgr::i2se) && regs_.get(I2scfgr::reg, I2scfgr::i2scfg) % 2u == 0u;
    }
    uint32_t i2s_status_read() {
        const uint32_t st = status();
        (void)i2s_.read_status();
        return st;
    }
    void i2s_write(uint32_t value, uint8_t bytes) {
        if (!i2s_waits()) {
            i2s_.write_data(value, bytes);
            return;
        }
        if (i2s_held_) {
            regs_.breach("DATAR written with TXE low: a half-word is lost");
        }
        held_ = value;
        i2s_held_ = true;
    }
    void i2s_moved(uint32_t before) {
        i2s_.control_moved(before);
        if (!i2s() || i2s_waits()) {
            i2s_held_ = i2s_held_ && i2s();
        } else if (i2s_held_) {
            i2s_held_ = false;
            i2s_.write_data(held_, 4);
        }
    }

    // The audio face is ST's model's to run: its registers are these.
    using StRegs = SpiV2Regs;
    static_assert(StRegs::I2scfgr::reg.offset == I2scfgr::reg.offset &&
                  StRegs::I2scfgr::reg.defined() == I2scfgr::reg.defined() &&
                  StRegs::I2scfgr::i2scfg.mask == I2scfgr::i2scfg.mask &&
                  StRegs::I2scfgr::i2sstd.mask == I2scfgr::i2sstd.mask &&
                  StRegs::I2scfgr::datlen.mask == I2scfgr::datlen.mask &&
                  StRegs::I2spr::reg.offset == Regs::I2spr::reg.offset &&
                  StRegs::I2spr::reg.defined() == Regs::I2spr::reg.defined() &&
                  StRegs::I2spr::i2sdiv.mask == Regs::I2spr::i2sdiv.mask);
    static_assert((StRegs::Sr::reg.defined() & ~StRegs::Sr::fre.mask) == Statr::reg.defined() &&
                  StRegs::Sr::ovr.mask == Statr::ovr.mask && StRegs::Sr::udr.mask == Statr::udr.mask &&
                  StRegs::Sr::chside.mask == Statr::chside.mask && StRegs::Sr::bsy.mask == Statr::bsy.mask);

    SimRegisters regs_;
    const SimWchSpiKind kind_;
    bool gate_ = false;
    uint8_t column_ = 0;
    std::array<std::array<SimSignal, lines>, columns> out_{};
    std::array<std::array<SimSignal, lines>, columns> in_{};
    /// The peripheral's side of each signal; no pad of its own.
    std::array<SimSignal, lines> line_{};
    SimI2sV2 i2s_{regs_, gate_, line_[sck], line_[nss], line_[mosi], line_[mck]};
    uint32_t held_ = 0;
    bool i2s_held_ = false;

    uint16_t tx_ = 0;
    uint16_t rx_ = 0;
    bool tx_full_ = false;
    bool rx_full_ = false;
    bool overrun_ = false;
    bool overrun_step_ = false;  ///< the first half of its clearing is done
    static constexpr uint32_t fault_delay = 40;
    uint64_t fault_due_ = SimBus::never;
    bool mode_fault_ = false;
    bool mode_fault_seen_ = false;
    uint8_t echo_ = 0;

    uint16_t shift_out_ = 0;
    uint16_t shift_in_ = 0;
    bool data_level_ = false;
    bool sck_level_ = false;
    bool nss_level_ = true;
    bool running_ = false;
    bool tail_ = false;
    bool stopping_ = false;
    int half_ = 0;
    uint64_t due_ = SimBus::never;

    bool fresh_ = false;  ///< the client's next answer is in the shifter
    bool begun_ = false;
    int count_ = 0;
    uint64_t sampled_at_ = 0;
    uint64_t bit_ = 0;
    uint64_t read_at_ = 0;
    bool read_over_answer_ = false;

    uint16_t tx_crc_ = 0;
    uint16_t rx_crc_ = 0;
    bool crc_due_ = false;
    bool frame_is_crc_ = false;
    bool crc_error_ = false;
    bool dma_ended_ = false;
    mutable bool kept_tx_ = false;  ///< requests the DMA controller holds
    mutable bool kept_rx_ = false;
    Counts counts_{};
};

/// The pads of one instance's column, in the driver's vocabulary.
struct SimWchSpiPins {
    SimPinSel sck{};
    SimPinSel miso{};
    SimPinSel mosi{};
    SimPinSel nss{};
    uint8_t remap = 0;
};
struct SimWchI2sPins {
    SimPinSel ws{};
    SimPinSel ck{};
    SimPinSel sd{};
    SimPinSel mck{};
    uint8_t remap = 0;
};

/**
 * One machine: an SPI1 with two columns of pads on the core's own bus - and
 * on the CH32V303's, an SPI2 and an SPI3 with an I2S each on a bus of half the
 * rate. The pads are the model's own, no two instances sharing one.
 */
template <SimWchPart part>
struct SimWchSpiChip : SimWchDmaChip<part == SimWchPart::v303> {
    using Base = SimWchDmaChip<part == SimWchPart::v303>;
    using Dma = Base;
    using SpiPins = SimWchSpiPins;
    using I2sPins = SimWchI2sPins;
    static constexpr SimWchSpiKind kind = sim_wch_spi_kind(part);
    static constexpr bool large = part == SimWchPart::v303;
    static constexpr uint8_t instances = large ? 3 : 1;
    static constexpr uint8_t first_spi_line = 60;

    template <uint8_t n>
    static SimWchSpiV1& model() {
        static_assert(n >= 1u && n <= instances);
        return models_[n - 1u];
    }

    static constexpr uint8_t column_count(uint8_t n) { return n == 2u ? 1 : 2; }
    static constexpr SpiPins spi_pins(uint8_t n, uint8_t column) {
        const char port = static_cast<char>((n == 1u ? 'A' : 'A' + n) + column);
        const uint8_t from = n == 1u ? 4 : 12;
        return {.sck = {port, static_cast<uint8_t>(from + 1u)},
                .miso = {port, static_cast<uint8_t>(from + 2u)},
                .mosi = {port, static_cast<uint8_t>(from + 3u)},
                .nss = {port, from},
                .remap = column};
    }
    static constexpr I2sPins i2s_pins(uint8_t n) {
        const SpiPins p = spi_pins(n, 0);
        return {.ws = p.nss, .ck = p.sck, .sd = p.mosi, .mck = {p.sck.port, 11}, .remap = 0};
    }

    /**
     * A pad as a CH32 has it: an input is read by the peripheral whose column
     * it is in, a function is that peripheral's output, and set() and clear()
     * on an input with a pull turn the pull. `glitch_every` makes one look in
     * so many at SPI1's low select read it high, which a wire that rings does
     * (measured, CH32V203C8T6).
     */
    static inline uint32_t glitch_every = 0;
    template <SimPinSel sel>
    struct Pad {
        Pad() = delete;
        static constexpr SimPadName name = sel.name();
        static constexpr char port_letter = sel.port;
        static constexpr uint8_t pin_number = sel.pin;

        static constexpr SimPinRef ref() { return {name}; }
        static void set() { turn(true); }
        static void clear() { turn(false); }
        static bool read() {
            SimBus::idle();
            const bool level = SimPads::level(name);
            constexpr SpiPins select = spi_pins(1, 0);
            constexpr bool rings = sel.port == select.nss.port && sel.pin == select.nss.pin;
            return level || (rings && glitch_every != 0u && ++looks_ % glitch_every == 0u);
        }
        static void output(bool level = false) {
            SimBus::idle();
            pulled_ = by_block_ = false;
            SimPads::output_level(name, level);
            SimPads::configure(name, SimPadMode::output, SimPull::none, false, 0);
        }
        static void input(SimPull pull = SimPull::none) {
            SimBus::idle();
            pulled_ = pull != SimPull::none;
            by_block_ = false;
            listen(pull);
        }
        static void function() {
            SimBus::idle();
            pulled_ = false;
            by_block_ = true;
            SimPads::configure(name, SimPadMode::function, SimPull::none, false, output_function);
        }
        static void release() { input(); }
        /// The pad is an alternate function's output. What such a pad does
        /// while its block drives nothing the manuals do not say, so a program
        /// asks for the mode and not for a level.
        static bool by_block() { return by_block_; }

    private:
        static void turn(bool up) {
            if (pulled_) {
                SimBus::idle();
                listen(up ? SimPull::up : SimPull::down);
            } else {
                ref().clear();
                if (up) {
                    ref().set();
                }
            }
        }
        static void listen(SimPull pull) {
            if (in_a_column(name)) {
                SimPads::configure(name, SimPadMode::function, pull, false, input_function);
            } else {
                SimPads::configure(name, SimPadMode::input, pull, false, 0);
            }
        }
        static inline bool pulled_ = false;
        static inline bool by_block_ = false;
        static inline uint32_t looks_ = 0;
    };

    // --- WchSpiV1Chip -------------------------------------------------------

    template <uint8_t n>
    static constexpr bool present() {
        return n >= 1u && n <= instances;
    }
    template <uint8_t n>
    static WchSpiV1Regs::Block<SimWord>& regs() {
        return model<n>().block;
    }
    template <uint8_t n>
    static constexpr uint8_t irq() {
        return static_cast<uint8_t>(first_spi_line + n);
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
    static constexpr uint32_t bus_hz_at(uint32_t hz) {
        return n == 1u ? hz : hz / 2u;
    }
    template <uint8_t n>
    static bool route(uint8_t column) {
        if (column >= column_count(n)) {
            return false;
        }
        SimBus::idle();
        model<n>().route(column);
        return true;
    }

    template <uint8_t n>
    static constexpr bool pins_valid(const SpiPins& p) {
        const SimPinSel all[] = {p.sck, p.miso, p.mosi, p.nss};
        return p.sck.valid() && p.remap < column_count(n) && wch_spi_v1_pads_apart(all);
    }
    /// One pad joined with another in the package, as a CH32X033F8P6 has one.
    static constexpr bool pad_drives(SimPinSel sel) { return !(sel.port == 'E' && sel.pin == 0u); }
    template <SimPinSel sel>
    static void drive(SimPinSpeed) {
        Pad<sel>::function();
    }
    template <SimPinSel sel>
    static void listen(bool pull_up) {
        Pad<sel>::input(pull_up ? SimPull::up : SimPull::none);
    }

    /// The channel is the request.
    template <uint8_t n>
    static constexpr uint8_t dma_controller() {
        return n == 3u ? 2 : 1;
    }
    template <uint8_t n>
    static constexpr uint8_t dma_rx_channel() {
        return n == 1u ? 2 : n == 2u ? 4 : 1;
    }
    template <uint8_t n>
    static constexpr uint8_t dma_tx_channel() {
        return static_cast<uint8_t>(dma_rx_channel<n>() + 1u);
    }
    template <uint8_t n, typename Engine, bool transmit>
    static constexpr bool engine_placed() {
        if constexpr (Engine::present) {
            return Engine::controller == dma_controller<n>() &&
                   Engine::channel == (transmit ? dma_tx_channel<n>() : dma_rx_channel<n>());
        } else {
            return true;
        }
    }
    template <typename Tx, typename Rx>
    static constexpr bool engines_distinct() {
        if constexpr (Tx::present && Rx::present) {
            return Tx::controller != Rx::controller || Tx::channel != Rx::channel;
        } else {
            return true;
        }
    }
    using DmaIrq = SimDmaIrq;
    static constexpr DmaIrq dma_irq_end = DmaIrq::complete_and_error;
    static constexpr DmaIrq dma_irq_error = DmaIrq::error_only;
    template <typename Engine>
    static void arm_engine(volatile void* data, uint8_t, typename Base::DmaPriority level, DmaIrq irq) {
        (void)Engine::template arm<void>(
            data, irq == dma_irq_error ? Engine::flag_error : Engine::flag_complete | Engine::flag_error, level);
    }

    static constexpr bool has_open_drain = kind.open_drain;
    static constexpr bool high_speed_read_default = part == SimWchPart::x035;
    static constexpr bool busy_ends_early = kind.busy_early != 0u;
    static constexpr bool client_answers(SpiMode m, bool lsb_first) {
        return !(kind.answers_cpol_high && !spi_cpol(m)) && !(kind.answers_msb && lsb_first);
    }
    static constexpr bool select_rings = part == SimWchPart::v303;
    static constexpr bool compact = part == SimWchPart::v006 || part == SimWchPart::v003;
    static constexpr SimPinSpeed default_speed = SimPinSpeed::high;

    template <uint8_t n>
    static constexpr bool has_i2s() {
        return large && n >= 2u;
    }
    template <uint8_t n>
    static constexpr bool i2s_pins_valid(const I2sPins& p) {
        const I2sPins column = i2s_pins(n);
        const auto same = [](SimPinSel a, SimPinSel b) { return a.port == b.port && a.pin == b.pin; };
        return n >= 2u && p.remap == 0u && same(p.ws, column.ws) && same(p.ck, column.ck) && same(p.sd, column.sd) &&
               (!p.mck.valid() || same(p.mck, column.mck));
    }
    static constexpr uint32_t i2s_kernel_core_cycles = 1;

    // --- The machine --------------------------------------------------------

    static void reset(const SimPace& pace = {}, const SimDmaPace& dma = {}) {
        Base::reset(pace, dma);
        glitch_every = 0;
        SimI2sV2::kernel_cycles = 1;
        SimI2sV2::starts_on_level = true;
        SimI2sV2::lost_until_cleared = true;
        SimI2sV2::late_bits = 0;
        join<1>();
        if constexpr (large) {
            join<2>();
            join<3>();
        }
    }

private:
    static constexpr uint8_t output_function = 1;
    static constexpr uint8_t input_function = 2;

    static constexpr bool in_a_column(SimPadName at) {
        for (uint8_t n = 1; n <= instances; ++n) {
            for (uint8_t c = 0; c < column_count(n); ++c) {
                const SpiPins p = spi_pins(n, c);
                for (const SimPinSel& s : {p.sck, p.miso, p.mosi, p.nss}) {
                    if (s.port == at.port && s.pin == at.pin) {
                        return true;
                    }
                }
            }
        }
        return false;
    }

    template <uint8_t n>
    static void join() {
        SimWchSpiV1& m = model<n>();
        const auto pad = [&m](SimPadName at, uint8_t column, SimWchSpiV1::Line line) {
            SimPads::route(at, output_function, m.output(column, line));
            SimPads::route(at, input_function, m.input(column, line));
        };
        for (uint8_t c = 0; c < column_count(n); ++c) {
            const SpiPins p = spi_pins(n, c);
            pad(p.sck.name(), c, SimWchSpiV1::sck);
            pad(p.miso.name(), c, SimWchSpiV1::miso);
            pad(p.mosi.name(), c, SimWchSpiV1::mosi);
            pad(p.nss.name(), c, SimWchSpiV1::nss);
        }
        if constexpr (has_i2s<n>()) {
            SimPads::route(i2s_pins(n).mck.name(), output_function, m.output(0, SimWchSpiV1::mck));
        }
        m.power_on();
        m.channels = &m;
        m.channel_on = [](const void*, bool transmit) {
            return Base::template model<dma_controller<n>()>().running(transmit ? dma_tx_channel<n>()
                                                                                : dma_rx_channel<n>());
        };
        SimBus::attach(m, &m.block, sizeof m.block);
        SimBus::wire(irq<n>(), [](const void* self) { return static_cast<const SimWchSpiV1*>(self)->raised(); }, &m);
        const auto rx = [](const void* self) { return static_cast<const SimWchSpiV1*>(self)->dma_rx(); };
        const auto tx = [](const void* self) { return static_cast<const SimWchSpiV1*>(self)->dma_tx(); };
        if constexpr (dma_controller<n>() == 1u) {
            Base::wire(dma_rx_channel<n>(), rx, &m);
            Base::wire(dma_tx_channel<n>(), tx, &m);
        } else {
            Base::template model<2>().request(dma_rx_channel<n>(), rx, nullptr, &m);
            Base::template model<2>().request(dma_tx_channel<n>(), tx, nullptr, &m);
        }
    }

    static inline std::array<SimWchSpiV1, 3> models_{
        {{"SPI1", 1, false, kind}, {"SPI2", 2, true, kind}, {"SPI3", 2, true, kind}}};
};
static_assert(WchSpiV1Chip<SimWchSpiChip<SimWchPart::v006>> && WchSpiV1Chip<SimWchSpiChip<SimWchPart::x035>>);
static_assert(WchI2sV1Chip<SimWchSpiChip<SimWchPart::v303>>);

} // namespace brio
