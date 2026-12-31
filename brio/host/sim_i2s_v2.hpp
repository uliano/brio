/*
 * sim_i2s_v2.hpp
 *
 * The I2S half of ST's SPI, version 2, made of RAM. The block is an SPI or
 * an I2S by one bit, I2SCFGR.I2SMOD; SimSpiV2 (brio/host/sim_spi_v2.hpp)
 * owns one of these and hands it the data register, the status register and
 * the pads while that bit is set, and SimI2sExtV2 there is a full-duplex
 * extension block, one more of them on its instance's CK and WS. A test
 * uses it through SimSpiV2Chip and the driver's I2S face:
 *
 *     using Left = brio::I2sV2<brio::SimSpiV2Chip, 1>;
 *     brio::SimSpiV2Chip::reset({.access = 2});
 *     brio::SimPads::join({'A', 5}, {'B', 13});         // CK, on the SCK pads
 *     brio::SimPads::join({'A', 4}, {'B', 12});         // WS, on NSS
 *     brio::SimPads::join({'A', 7}, {'B', 15});         // SD, on MOSI
 *     Left::configure({.mode = brio::I2sV2Mode::host_transmit, .div = 8});
 *     Left::enable();
 *     Left::data(0x1234);                               // the left channel goes first
 *
 * The model is written from RM0090 Rev 22 section 28.4 and the registers'
 * sections 28.5.3, 28.5.8 and 28.5.9.
 *
 * THE UNIT is the half-word. A channel is 16 or 32 CK periods long, one or
 * two SLOTS of sixteen. A slot carries a half-word of the data register or,
 * with 16 data bits in a 32-bit channel, zeros. There is one 16-bit buffer
 * each way: a transmitter empties it into the shifter at the first bit of a
 * slot that carries data, a receiver fills it at the last.
 *
 * TIME. A cycle of the kernel clock is `kernel_cycles` cycles of the core.
 * With D = 2 x I2SDIV + ODD a CK period is D kernel cycles; with the master
 * clock out MCK's period is D and CK's is 8 x D for a 16-bit channel, 4 x D
 * for a 32-bit one, which are the formulas of 28.4.4. Data and WS move on
 * the falling edge of CK and are read on the rising one, in PCM the
 * reverse, whatever CKPOL says.
 *
 * WHAT IT REPORTS as a breach, beside what the registers' description
 * forbids: a master enabled with I2SDIV 0 or 1, or DATLEN 11; the data
 * register written while TXE is low, by a receiver, or by a byte; a
 * transmitter disabled before TXE = 1 and BSY = 0 (28.4.5, 28.4.6), which
 * for a slave is judged as a written half-word cut on the wire, because its
 * BSY is low for one CK period only and may be up again when the store lands.
 *
 * WHAT IT CHOOSES where the manual is silent or says two things, against
 * the driver when there is a choice:
 *   - how a slave starts. 28.4.6 has the communication begin "when the
 *     NSS_WS signal requests the transfer of data" and 28.4.8 wants a slave
 *     enabled "when the correct level is detected on the WS line", its rest
 *     level: so a slave may start on WS at its active level or on the
 *     transition to it. `starts_on_level` picks, a test runs both, and a
 *     program that keeps 28.4.8's rule must work with either;
 *   - whether a receive buffer read while OVR stands takes the next
 *     half-word. 28.4.8 has "all other subsequently transmitted half-words"
 *     lost and names DR and then SR as the flag's clear, and says nothing of
 *     the time between the two reads. `lost_until_cleared` picks, a test runs
 *     both;
 *   - the clocks before a master's first bit, which the chapter does not
 *     draw: with CK at rest low one or two periods in which WS is shown at
 *     rest, with CK at rest high none or one. A slave that waits for a
 *     transition may so miss the first frame, or in PCM the first sample;
 *   - a master transmitter with nothing in the buffer at the end of a frame
 *     stops the clock and drops BSY, and starts again at the next write; with
 *     nothing at any other slot it repeats the last half-word, since "it is
 *     not possible to have a partial frame" (28.4.5), and no flag tells;
 *   - a slave transmitter with nothing repeats the last half-word too, and
 *     raises UDR at every slot it finds so;
 *   - a slave whose CK returns to rest after the last bit takes that edge as
 *     the first of the next slot when it is one that moves data, and loads
 *     the buffer or raises UDR there;
 *   - a slave's BSY is low from the last bit read in a slot to the first
 *     read in the next, one CK period, and the slots of zeros count. Its TXE
 *     rises with that first bit read ("during the first bit transmission",
 *     28.4.6) and not half a period before, where the bit is put out: were
 *     TXE to rise while BSY is still low, the wait for TXE = 1 and BSY = 0
 *     that the manual prescribes would cut the last half-word;
 *   - after a frame error the slave keeps its own count and delivers
 *     misplaced bits until it is disabled. A WS that fails to move raises
 *     nothing: 28.4.8 names only a change that was not expected;
 *   - a master receiver disabled ends the slot in progress, and it alone:
 *     the unit that makes all three sequences of 28.4.5 come out right;
 *   - RXNE, OVR and the received half-word outlive the disable; a half-word
 *     waiting in the transmit buffer does not;
 *   - with 24 data bits the second half-word of the channel is complete at
 *     the end of its slot, its padding as the wire carried it;
 *   - with ODD set and no master clock the shorter half of a CK period is
 *     the one before the sampling edge, and MCK's shorter half is the high
 *     one;
 *   - SD is high before the first sample;
 *   - CHSIDE in PCM, which has no meaning there, goes on alternating.
 *
 * WHAT IT DOES NOT DO: the two PCLK cycles a slave must be enabled before
 * the master's first clock (28.4.6); I2SE set again while a master receiver
 * is ending its last slot, which starts afresh and drops that slot; the
 * errata of a slave in PCM's short frame. The erratum of a host's last bit
 * (ES0287 2.11.4) can be asked for: `late_bits`.
 */

#pragma once

#include <stdint.h>

#include <algorithm>
#include <string>

#include "host/sim_bus.hpp"
#include "host/sim_pads.hpp"
#include "host/sim_registers.hpp"
#include "st/regs/spi_v2.hpp"

namespace brio {

class SimI2sV2 {
public:
    using Regs = SpiV2Regs;
    using Sr = Regs::Sr;
    using I2scfgr = Regs::I2scfgr;
    using I2spr = Regs::I2spr;

    /// How a waiting slave starts: on WS at its active level, or on the
    /// transition to it, seen by this slave itself (the opening comment).
    static inline bool starts_on_level = true;
    /// Whether a half-word that comes with OVR up is lost though the buffer
    /// was read (the opening comment).
    static inline bool lost_until_cleared = true;
    /// ES0287 2.11.4: the last bit of what a master receives "keeps the value
    /// from the pattern received previously". The bits of a half-word that do
    /// so at a master, or at the extension on its side: 1 is the erratum.
    static inline uint16_t late_bits = 0;
    /// Core cycles in a cycle of the I2S kernel clock.
    static inline uint32_t kernel_cycles = 1;

    /// The registers, the clock gate and the pads are the whole block's. An
    /// extension only hears its instance's CK and WS (`listens`).
    SimI2sV2(SimRegisters& regs, const bool& gate, SimSignal& ck, SimSignal& ws, SimSignal& sd, SimSignal& mck,
             bool listens = false)
        : regs_(regs), gate_(gate), ck_pad_(ck), ws_pad_(ws), sd_pad_(sd), mck_pad_(mck), listens_(listens) {}
    SimI2sV2(const SimI2sV2&) = delete;
    SimI2sV2& operator=(const SimI2sV2&) = delete;

    /// The block's reset line pulsed; its registers are already reset.
    void reset() {
        stop();
        tx_full_ = rx_full_ = false;
        tx_ = rx_ = 0;
        held_ = 0;
        overrun_ = overrun_read_ = underrun_ = frame_error_ = false;
        chside_ = false;
        outputs();
    }

    // ---- the registers it answers for ---------------------------------------

    uint32_t status() const {
        uint32_t sr = 0;
        sr |= Sr::rxne.of(rx_full_);
        sr |= Sr::txe.of(enabled() && !tx_full_);
        sr |= Sr::chside.of(chside_);
        sr |= Sr::udr.of(underrun_);
        sr |= Sr::ovr.of(overrun_);
        sr |= Sr::fre.of(frame_error_);
        sr |= Sr::bsy.of(busy());
        return sr;
    }
    /// SR read by software. 28.4.8: UDR and FRE go with it, OVR when a read
    /// of DR came before.
    uint32_t read_status() {
        const uint32_t sr = status();
        if (overrun_read_) {
            overrun_ = overrun_read_ = false;
        }
        underrun_ = frame_error_ = false;
        return sr;
    }
    /// An empty buffer reads what it held.
    uint32_t read_data(uint8_t bytes) {
        if (bytes == 1u) {
            regs_.breach("DR read by a byte in I2S mode");
        }
        overrun_read_ = overrun_;
        rx_full_ = false;
        return rx_;
    }
    void write_data(uint32_t value, uint8_t bytes) {
        if (bytes == 1u) {
            regs_.breach("DR written by a byte in I2S mode");
        }
        if (!enabled() || !shape_.sends) {
            regs_.breach("DR written with no I2S transmitter enabled: the half-word is lost");
            return;
        }
        if (tx_full_) {
            regs_.breach("DR written with TXE low: a half-word is lost");
        }
        tx_ = static_cast<uint16_t>(value);
        tx_full_ = true;
        if (shape_.master && !running_) {
            start_clock();
        }
    }
    /// I2SCFGR written; `before` is what it held.
    void control_moved(uint32_t before) {
        const uint32_t now = regs_.get(I2scfgr::reg);
        const bool was = (before & I2scfgr::i2smod) != 0u && (before & I2scfgr::i2se) != 0u;
        if ((now & I2scfgr::i2smod) == 0u) {
            stop();
        } else if (enabled() && !was) {
            start();
        } else if (!enabled() && was) {
            disable();
        }
        outputs();
    }

    // ---- the pads -------------------------------------------------------------

    /// WS and SD before CK: whoever is clocked by that edge finds them moved.
    void outputs() {
        const bool on = gate_ && regs_.has(I2scfgr::reg, I2scfgr::i2smod) && (enabled() || running_);
        if (listens_) {
            SimPads::update(sd_pad_, on && shape_.sends, sd_);
            return;
        }
        SimPads::update(ws_pad_, on && shape_.master, ws_);
        SimPads::update(sd_pad_, on && shape_.sends, sd_);
        SimPads::update(ck_pad_, on && shape_.master, ck_);
        SimPads::update(mck_pad_, on && shape_.master && shape_.mck, mck_);
    }

    /// CK moved: a slave's only clock.
    void ck_moved() {
        if (!gate_ || !enabled() || shape_.master) {
            return;
        }
        if (ck_pad_.seen == shape_.pcm()) {
            slave_drive();
        } else {
            slave_sample();
        }
        outputs();
    }
    /// WS moved: where the first bit comes with it, a slave transmitter has
    /// to put that bit out before any edge of CK tells it to.
    void ws_moved() {
        if (!gate_ || !enabled() || shape_.master || !shape_.sends || !waiting_ || !shape_.first_bit_with_ws()) {
            return;
        }
        if (sync(ws_pad_.seen)) {
            waiting_ = false;
            started_by_ws_ = true;
            right_ = false;
            bit_ = 0;
            put_out();
            outputs();
        }
    }

    // ---- a master's time --------------------------------------------------------

    uint64_t next() const { return std::min(due_, mck_due_); }
    void run() {
        if (mck_due_ <= SimBus::now()) {
            mck_ = !mck_;
            mck_due_ += mck_ ? shape_.divider / 2u : shape_.divider - shape_.divider / 2u;
            outputs();
        }
        if (due_ <= SimBus::now()) {
            master_step();
        }
    }

private:
    enum class Standard : uint8_t { philips = 0, msb = 1, lsb = 2, pcm = 3 };

    /// The configuration as the enable found it.
    struct Shape {
        bool master = false;
        bool sends = false;
        Standard standard = Standard::philips;
        bool long_sync = false;
        bool rest = false;          ///< CK's level at rest
        bool mck = false;
        uint8_t data = 16;
        int channel = 16;
        uint32_t divider = 4;       ///< core cycles in 2 x I2SDIV + ODD kernel ones
        uint32_t period = 4;        ///< of CK

        bool pcm() const { return standard == Standard::pcm; }
        /// The first bit of a channel comes with WS, not one CK after it.
        bool first_bit_with_ws() const {
            return pcm() ? long_sync : standard != Standard::philips;
        }
        /// WS in a channel, `right` or not.
        bool ws_of(bool right) const { return standard == Standard::philips ? right : !right; }
        /// The level a slave waits for.
        bool ws_start() const { return standard != Standard::philips; }
        /// Whether a slot of the channel carries a half-word of DR.
        bool carries(int slot) const {
            return channel == 16 || data != 16u || slot == (standard == Standard::lsb ? 1 : 0);
        }
        /// What of a half-word is on the wire: all of it, but for the half
        /// of a 24-bit sample that has eight bits in it.
        uint16_t significant(int slot) const {
            if (data != 24u) {
                return 0xFFFFu;
            }
            if (standard == Standard::lsb) {
                return slot == 0 ? 0x00FFu : 0xFFFFu;
            }
            return slot == 1 ? 0xFF00u : 0xFFFFu;
        }
    };

    bool enabled() const { return regs_.has(I2scfgr::reg, I2scfgr::i2smod) && regs_.has(I2scfgr::reg, I2scfgr::i2se); }
    /// 28.4.7: never in a master receiver.
    bool busy() const {
        if (!enabled()) {
            return false;
        }
        return shape_.master ? running_ && shape_.sends : transfer_;
    }

    // ---- the enable ---------------------------------------------------------------

    void latch() {
        const uint32_t cfg = regs_.get(I2scfgr::reg);
        const uint32_t mode = I2scfgr::i2scfg.in(cfg);
        const uint32_t datlen = I2scfgr::datlen.in(cfg);
        shape_.master = mode >= 2u;
        shape_.sends = mode % 2u == 0u;
        shape_.standard = static_cast<Standard>(I2scfgr::i2sstd.in(cfg));
        shape_.long_sync = (cfg & I2scfgr::pcmsync) != 0u;
        shape_.rest = (cfg & I2scfgr::ckpol) != 0u;
        shape_.data = datlen == 0u ? 16 : datlen == 1u ? 24 : 32;
        shape_.channel = datlen != 0u || (cfg & I2scfgr::chlen) != 0u ? 32 : 16;
        if (datlen == 3u) {
            regs_.breach("the I2S enabled with DATLEN 11");
        }
        uint32_t div = regs_.get(I2spr::reg, I2spr::i2sdiv);
        if (shape_.master && div < 2u) {
            regs_.breach("an I2S master enabled with I2SDIV " + std::to_string(div));
            div = 2;
        }
        shape_.mck = regs_.has(I2spr::reg, I2spr::mckoe);
        shape_.divider = (2u * div + regs_.get(I2spr::reg, I2spr::odd)) * kernel_cycles;
        shape_.period = shape_.divider * (!shape_.mck ? 1u : shape_.channel == 32 ? 4u : 8u);
    }
    void start() {
        stop();
        latch();
        right_ = false;
        waiting_ = true;
        ws_known_ = false;
        chside_ = shape_.sends ? false : chside_;   // TXE goes high, for the left channel
        ck_ = shape_.rest;
        ws_ = !shape_.ws_start();
        sd_ = true;
        if (!shape_.master) {
            return;
        }
        base_ = SimBus::now() + start_cycles;
        mck_due_ = shape_.mck ? base_ : SimBus::never;
        // The clocks before the first bit, by the level at rest.
        if (shape_.pcm()) {
            bit_ = shape_.long_sync ? 0 : -1;
            sampling_ = shape_.rest;
            bit_ -= shape_.rest ? 1 : 0;
        } else if (shape_.standard == Standard::philips) {
            bit_ = shape_.rest ? -1 : -2;
        } else {
            bit_ = shape_.rest ? 0 : -2;
        }
        if (!shape_.sends) {
            start_clock();
        }
    }
    void disable() {
        if (shape_.sends) {
            if (shape_.master ? running_ || tx_full_ : transfer_ && fresh_) {
                regs_.breach("an I2S transmitter disabled with a half-word still in it");
            }
            stop();
        } else if (!shape_.master || !running_) {
            stop();
        }
        tx_full_ = false;
    }
    /// Everything at rest, at once.
    void stop() {
        running_ = sampling_ = false;
        transfer_ = waiting_ = started_by_ws_ = false;
        fresh_ = false;
        bit_ = 0;
        mck_ = false;
        due_ = mck_due_ = SimBus::never;
    }

    // ---- the half-words --------------------------------------------------------------

    /// The channel's bit `bit_` is due on the wire. At the first of a slot
    /// the shifter is loaded.
    void put_out() {
        if (bit_ % 16 == 0) {
            begin_slot(bit_ / 16);
        }
        if (shape_.sends) {
            sd_ = ((shift_ >> (15 - bit_ % 16)) & 1u) != 0u;
        }
    }
    void begin_slot(int slot) {
        shift_ = 0;
        fresh_ = false;
        if (!shape_.sends || !shape_.carries(slot)) {
            return;
        }
        if (tx_full_) {
            held_ = tx_;
            fresh_ = true;
            if (shape_.master) {
                ask_next(right_);
            }
        } else if (!shape_.master) {
            underrun_ = true;
        }
        shift_ = static_cast<uint16_t>(held_ & shape_.significant(slot));
    }
    /// The buffer is free, and TXE goes high: CHSIDE is the side of the
    /// half-word it asks for, after one that went out on `side`.
    void ask_next(bool side) {
        const bool more = shape_.data != 16u && bit_ < 16;
        tx_full_ = false;
        chside_ = more ? side : !side;
    }
    /// The channel's bit `bit_` read by a receiver, its side as WS tells it.
    void take_in(bool side) {
        if (shape_.sends) {
            return;
        }
        shift_ = static_cast<uint16_t>(shift_ << 1 | (sd_pad_.seen ? 1u : 0u));
        const int slot = bit_ / 16;
        if (bit_ % 16 != 15 || !shape_.carries(slot)) {
            return;
        }
        if (rx_full_ || (overrun_ && lost_until_cleared)) {
            overrun_ = true;
            return;
        }
        // 28.4.3: only the short half of an LSB justified sample is said to
        // be cleaned of what surrounds it.
        const bool forced = shape_.standard == Standard::lsb;
        const uint16_t before = rx_;
        rx_ = forced ? static_cast<uint16_t>(shift_ & shape_.significant(slot)) : shift_;
        if (on_master_side()) {
            rx_ = static_cast<uint16_t>((rx_ & ~late_bits) | (before & late_bits));
        }
        rx_full_ = true;
        chside_ = side;
    }
    /// A master, or the extension of an instance that is one: its CK pad is
    /// driven from here.
    bool on_master_side() const { return shape_.master || (listens_ && ck_pad_.drives); }
    void next_bit() {
        if (++bit_ == shape_.channel) {
            bit_ = 0;
            right_ = !right_;
        }
    }

    // ---- the master's engine -----------------------------------------------------------

    /// Cycles from the enable to the clock generator's first edge, and the
    /// least from a write to the CK period that begins with it.
    static constexpr uint32_t start_cycles = 2;

    /// The clock set going at a boundary of the generator's CK periods.
    void start_clock() {
        const uint64_t from = SimBus::now() + start_cycles - base_;
        running_ = true;
        due_ = base_ + (from + shape_.period - 1u) / shape_.period * shape_.period;
        due_ += sampling_ ? first_half() : 0u;
    }
    /// From the edge that moves the data to the one that reads it.
    uint32_t first_half() const { return shape_.period / 2u; }

    void master_step() {
        if (sampling_) {
            if (bit_ >= 0) {
                take_in(right_);
            }
            ck_ = !shape_.pcm();
            next_bit();
            sampling_ = false;
            due_ += shape_.period - first_half();
            outputs();
            return;
        }
        if (!shape_.sends && !enabled() && (bit_ < 0 || bit_ % 16 == 0)) {
            ck_ = shape_.rest;
            outputs();
            stop();
            outputs();
            return;
        }
        if (shape_.sends && bit_ == 0 && (shape_.pcm() || !right_) && !tx_full_) {
            ck_ = shape_.rest;
            running_ = false;
            due_ = SimBus::never;
            outputs();
            return;
        }
        ws_ = master_ws();
        if (bit_ >= 0) {
            put_out();
        }
        ck_ = shape_.pcm();
        sampling_ = true;
        due_ += first_half();
        outputs();
    }
    /// WS during bit `bit_`, the negative ones before the first channel.
    bool master_ws() const {
        const bool last = bit_ == shape_.channel - 1;
        switch (shape_.standard) {
            case Standard::philips: return bit_ == -2 || (bit_ >= 0 && right_ != last);
            case Standard::pcm: return shape_.long_sync ? bit_ >= 0 && bit_ < 13 : bit_ == -1 || last;
            default: return bit_ >= 0 && !right_;
        }
    }

    // ---- the slave's engine --------------------------------------------------------------

    /// Whether WS at this level starts a waiting slave.
    bool sync(bool ws) const {
        return ws == shape_.ws_start() && (starts_on_level || (ws_known_ && ws_last_ != ws));
    }
    void slave_drive() {
        if (waiting_ || started_by_ws_) {   // the bit WS started is out already
            return;
        }
        next_bit();
        put_out();
    }
    void slave_sample() {
        const bool ws = ws_pad_.seen;
        const bool begins = waiting_ && sync(ws);
        const bool moved = ws_known_ && ws != ws_last_;
        ws_last_ = ws;
        ws_known_ = true;
        started_by_ws_ = false;
        if (waiting_) {
            if (!begins) {
                return;
            }
            waiting_ = false;
            right_ = false;
            if (!shape_.first_bit_with_ws()) {
                bit_ = -1;
                return;
            }
            bit_ = 0;
            put_out();
        } else if (moved && !expected(ws)) {
            frame_error_ = true;
        }
        if (bit_ == 0) {
            side_ = shape_.pcm() ? right_ : ws == shape_.ws_of(true);
        }
        if (fresh_ && bit_ % 16 == 0) {
            ask_next(side_);
        }
        take_in(side_);
        transfer_ = bit_ % 16 != 15;
    }
    /// Whether WS may have moved to this level at bit `bit_`.
    bool expected(bool ws) const {
        const bool last = bit_ == shape_.channel - 1;
        switch (shape_.standard) {
            case Standard::philips: return last && ws == shape_.ws_of(!right_);
            case Standard::pcm: return shape_.long_sync ? !ws || bit_ == 0 : ws ? last : bit_ == 0;
            default: return bit_ == 0 && ws == shape_.ws_of(right_);
        }
    }

    SimRegisters& regs_;
    const bool& gate_;
    SimSignal& ck_pad_;
    SimSignal& ws_pad_;
    SimSignal& sd_pad_;
    SimSignal& mck_pad_;
    const bool listens_;

    Shape shape_{};

    // The two buffers and the flags.
    uint16_t tx_ = 0;
    uint16_t rx_ = 0;
    bool tx_full_ = false;
    bool rx_full_ = false;
    bool overrun_ = false;
    bool overrun_read_ = false;
    bool underrun_ = false;
    bool frame_error_ = false;
    bool chside_ = false;

    // The place on the wire, for either role.
    int bit_ = 0;               ///< in the channel; negative before the first
    bool right_ = false;        ///< the channel, by this end's own count
    uint16_t shift_ = 0;
    uint16_t held_ = 0;         ///< the last half-word sent
    bool fresh_ = false;        ///< the shifter holds a half-word software wrote

    // The master's clocks.
    bool running_ = false;
    bool sampling_ = false;     ///< the next edge of CK is the one that reads
    bool ck_ = false;
    bool ws_ = false;
    bool sd_ = false;
    bool mck_ = false;
    uint64_t base_ = 0;         ///< the generator's first edge
    uint64_t due_ = SimBus::never;
    uint64_t mck_due_ = SimBus::never;

    // The slave's.
    bool waiting_ = false;      ///< for the WS that starts it
    bool started_by_ws_ = false;
    bool ws_known_ = false;
    bool ws_last_ = false;
    bool side_ = false;         ///< the channel, by WS
    bool transfer_ = false;     ///< inside a slot
};

} // namespace brio
