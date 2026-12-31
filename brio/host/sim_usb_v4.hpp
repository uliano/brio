/*
 * sim_usb_v4.hpp
 *
 * ST's USB full-speed device block, version 4, made of RAM, and the host at
 * the other end of its cable: the peripheral that brio/st/usb_v4.hpp drives,
 * enumerated on a PC by a simulated host as it is on a desk by a real one.
 * Three things live here:
 *
 *   SimUsbV4    the block: its registers, its packet memory, one state
 *               machine an endpoint register;
 *   SimUsbHost  the host: the bus reset, the start-of-frame packets, the
 *               enumeration, control, bulk, interrupt and isochronous
 *               transfers, suspend and resume, and the faults of a bad wire;
 *   SimUsb      the chip's table that puts the driver on the block.
 *
 *     using Clock = brio::SimClock<48'000'000>;
 *     using Usb = brio::UsbV4<brio::SimUsb<>, brio::SimUsbKernel::hsi48>;
 *     brio::SimUsbMachine::reset(Clock::hz, {.access = 8});    // the machine at time zero, host and cable on it
 *     brio::SimBus::handler(brio::SimUsbMachine::irq, [] { Device::isr_without_edges(); });
 *     ...                                                       // the device attached: the host sees D+ rise
 *     brio::SimUsbMachine::host().out(1, bytes, [](auto& t) { ... });
 *
 * The model is written from the manual (RM0481 Rev 5 chapter 61, whose text
 * is RM0444's chapter 37) over the register description the driver uses. The
 * host is written from the USB 2.0 specification.
 *
 * TIME. A bit is twelve millionths of a second's part: the clock's rate over
 * 12 MHz, in cycles. The wire is modelled by packets: a token of 35 bits
 * (SYNC, PID, address, endpoint, CRC5, end of packet), a data packet of 35
 * bits and eight a byte, a handshake of 19, the turn-around of the bus 7, the
 * gap a host leaves 2. No bit is stuffed, so everything comes as early as it
 * can. The block looks at an endpoint's status 27 bits into the token, when
 * the endpoint's number is in, and updates its registers at the end of the
 * handshake.
 *
 * WHERE THE MANUAL IS SILENT OR DISAGREES WITH THE SILICON:
 *  - the buffer of a double-buffered reception. Table 687's receive rows put
 *    the block on the second descriptor word (USB_CHEP_RXTXBD) while DTOGRX
 *    is 0. The silicon fills the FIRST: measured on an STM32H562 and on an
 *    STM32H523 as echoes compared byte for byte through a double-buffered
 *    endpoint, which would come back a packet late and with other packets'
 *    counts if it were the second (docs/st/usb_v4.md). The model does what
 *    the silicon does. The isochronous reception, whose table 689 is written
 *    the same way, was not measured, and is taken to choose its buffer by the
 *    same rule;
 *  - when the packet memory is settled. The errata sheets (ES0565 2.20.1,
 *    ES0621 2.19.1) say that a reception's flag comes a little before its
 *    last accesses to the packet memory, and give 800 ns as the wait: here a
 *    packet's last eight bytes and its count arrive 750 ns after the flag;
 *  - a transaction taken before software changes the endpoint's status ends
 *    as if nothing had been written: NAK, the toggle flipped, the flag set;
 *  - a setup packet at a status of NAK is taken (61.5.2), though the text of
 *    UTYPE in 61.6.7 says it is not: every enumeration depends on it;
 *  - clearing USBRST leaves RST_DCON set, the "spurious pending interrupt"
 *    of 61.5.2.
 *
 * WHAT IT REPORTS as a breach, beside what the registers' description
 * forbids (brio/host/sim_registers.hpp): an access with the clock gate
 * closed; the transceiver switched on without its supply or its 48 MHz, or
 * the core let out of reset before the transceiver has started; the packet
 * memory reached by anything but a word; a buffer, a descriptor or an
 * endpoint's fixed fields touched while the block may use them; a reception
 * read before it is settled; a buffer outside the packet memory, over the
 * table or off a word's boundary; two enabled registers on one endpoint
 * number; both directions enabled on a register with two buffers for one; a
 * status an isochronous endpoint may not have; a completion on top of one
 * nobody has served; a resume driven outside a suspend, or for a time the
 * manual does not allow. The host reports what no device may send it.
 *
 * WHAT IT DOES NOT DO: host mode, LPM, battery charging detection, the
 * 512-byte threshold, bit stuffing.
 *
 * One machine, static; reset() first in every test.
 */

#pragma once

#include <stddef.h>
#include <stdint.h>

#include <algorithm>
#include <array>
#include <deque>
#include <functional>
#include <string>
#include <utility>
#include <vector>

#include "host/sim_bus.hpp"
#include "host/sim_chip.hpp"
#include "host/sim_registers.hpp"
#include "st/regs/usb_v4.hpp"
#include "st/usb_v4.hpp"
#include "util/usb/device.hpp"

namespace brio {

/// The packets' lengths and the gaps between them, in bit times (USB 2.0
/// 7.1.18, 8.4).
struct SimUsbTime {
    static constexpr uint32_t token = 35;
    static constexpr uint32_t known = 27;        ///< into a token, the endpoint's number is in
    static constexpr uint32_t data = 35;         ///< and eight a byte
    static constexpr uint32_t handshake = 19;
    static constexpr uint32_t turn = 7;          ///< between two packets of different senders
    static constexpr uint32_t gap = 2;           ///< between two packets of the host
    static constexpr uint32_t timeout = 18;      ///< no answer after this long
    static constexpr uint32_t frame = 12'000;
};

enum class SimUsbPid : uint8_t { out, in, setup };
enum class SimUsbAnswer : uint8_t { none, ack, nak, stall, data };

// =============================================================================
// The block
// =============================================================================

class SimUsbV4 {
public:
    using Regs = UsbV4Regs;
    using Chepr = Regs::Chepr;
    using Stat = Regs::Stat;
    using Type = Regs::Type;
    using Cntr = Regs::Cntr;
    using Istr = Regs::Istr;
    using Fnr = Regs::Fnr;
    using Daddr = Regs::Daddr;
    using Bcdr = Regs::Bcdr;

    SimUsbV4() : regs_(Regs::block, "USB") {}
    SimUsbV4(const SimUsbV4&) = delete;
    SimUsbV4& operator=(const SimUsbV4&) = delete;

    /// The registers and the packet memory as the driver sees them.
    Regs::Block<SimWord> block{};
    Regs::Pma<SimWord> pma{};

    /// The packet memory's place on the bus, a model of its own.
    struct Port {
        SimUsbV4* usb;
        uint32_t read(uint32_t offset, uint8_t bytes) { return usb->pma_read(offset, bytes); }
        void write(uint32_t offset, uint32_t value, uint8_t bytes) { usb->pma_write(offset, value, bytes); }
        uint64_t next() const { return SimBus::never; }
        void run() {}
    };
    Port port{this};

    /// Who hears that D+ or the resume signalling moved: the host.
    void (*moved)(void*) = nullptr;
    void* self = nullptr;

    /// How long after a reception's flag its last bytes arrive, in ns.
    uint32_t settle_ns = 750;
    uint32_t startup_ns = 1'000;
    /// The next so many packets find the packet memory too slow (PMAOVR).
    unsigned overruns = 0;

    /// The machine at time zero, the packet memory full of what a RAM holds.
    void power_on(uint32_t hz) {
        hz_ = hz;
        bit_ = hz / 12'000'000u;
        gate_ = false;
        supplied_ = false;
        padded_ = false;
        overruns = 0;
        for (uint32_t i = 0; i < Regs::pma_words; ++i) {
            ram_[i] = 0xA5A5'0000u + i * 0x0101u;
        }
        reset();
    }
    uint32_t bit() const { return bit_; }
    uint64_t ns(uint32_t n) const { return (uint64_t{hz_} * n + 999'999'999u) / 1'000'000'000u; }

    // ---- the table's hands ----------------------------------------------------

    void bus_clock(bool on) {
        if (gate_ && !on && regs_.has(Bcdr::reg, Bcdr::dppu_dpd)) {
            breach("the bus clock closed with the pull-up on D+ still set, which nothing can then clear");
        }
        gate_ = on;
    }
    bool bus_clock() const { return gate_; }
    /// The transceivers' supply and the 48 MHz.
    void supply(bool on) {
        supplied_ = on;
        line_moved();
    }
    bool supplied() const { return supplied_; }
    bool padded() const { return padded_; }
    void pads(bool on) {
        padded_ = on;
        line_moved();
    }
    /// The RCC's reset. The packet memory is a RAM and keeps what it holds.
    void reset() {
        regs_.reset();
        analog_at_ = SimBus::never;
        ready_at_ = SimBus::never;
        late_.clear();
        taken_ = {};
        doubled_ = 0;
        se0_ = resuming_ = false;
        l2_from_ = SimBus::never;
        stop_timer();
        line_moved();
    }

    // ---- the bus's side -------------------------------------------------------

    uint32_t read(uint32_t offset, uint8_t bytes) {
        if (!open("read")) {
            return 0;
        }
        if (bytes != 4u) {
            breach("a register read " + std::to_string(bytes) + " bytes wide");
        }
        if (offset == Istr::reg.offset) {
            regs_.put(Istr::reg, istr());
        } else if (offset == Fnr::reg.offset) {
            const uint8_t lines = line_state();
            regs_.set(Fnr::reg, Fnr::rxdp, lines >> 1);
            regs_.set(Fnr::reg, Fnr::rxdm, lines & 1u);
        }
        return regs_.software_read(offset);
    }

    void write(uint32_t offset, uint32_t value, uint8_t bytes) {
        if (!open("written")) {
            return;
        }
        if (offset < Regs::endpoints * 4u) {
            write_chep(static_cast<uint8_t>(offset / 4u), offset, value, bytes);
            return;
        }
        const uint32_t cntr = regs_.get(Cntr::reg);
        const uint32_t bcdr = regs_.get(Bcdr::reg);
        regs_.software_write(offset, value, bytes);
        if (offset == Cntr::reg.offset) {
            cntr_moved(cntr);
        } else if (offset == Bcdr::reg.offset) {
            if (((bcdr ^ regs_.get(Bcdr::reg)) & Bcdr::dppu_dpd.mask) != 0u) {
                line_moved();
            }
        } else if (offset == Daddr::reg.offset && in_reset()) {
            breach("DADDR written while the core is held in reset");
        }
    }

    uint64_t next() const {
        uint64_t at = std::min(ready_at_, esof_at_);
        for (const Late& l : late_) {
            at = std::min(at, l.at);
        }
        return at;
    }
    void run() {
        const uint64_t now = SimBus::now();
        for (const Late& l : late_) {
            if (l.at <= now) {
                ram_[l.word] = (ram_[l.word] & ~l.mask) | (l.value & l.mask);
            }
        }
        std::erase_if(late_, [now](const Late& l) { return l.at <= now; });
        if (ready_at_ <= now) {
            ready_at_ = SimBus::never;
            if (regs_.has(Cntr::reg, Cntr::suspen)) {
                regs_.set(Cntr::reg, Cntr::susprdy, 1);
            }
        }
        if (esof_at_ <= now) {
            esof();
        }
    }

    /// The interrupt line: a flag of ISTR and its mask stand at the same bit.
    static bool raised(const void* self) {
        const auto* me = static_cast<const SimUsbV4*>(self);
        constexpr uint32_t masks = 0x3FF80u;
        return (me->istr() & me->regs_.get(Cntr::reg) & masks) != 0u;
    }

    // ---- the cable's side -----------------------------------------------------

    /// D+ held up: the pads the block's, the transceivers supplied, DPPU set.
    bool pulled_up() const { return padded_ && supplied_ && regs_.has(Bcdr::reg, Bcdr::dppu_dpd); }
    /// The device drives the resume signalling.
    bool drives_k() const {
        return pulled_up() && regs_.has(Cntr::reg, Cntr::l2res);
    }
    /// The host drives both lines low, and lets them go.
    void reset_begins() {
        se0_ = true;
        activity();
        stop_timer();
    }
    /// 60 cycles of the 48 MHz into it: every endpoint register but its two
    /// completion flags, and the address (61.6.1, 61.6.7).
    void reset_seen() {
        if (!alive()) {
            return;
        }
        clear_session();
    }
    void reset_ends() {
        se0_ = false;
        if (alive()) {
            regs_.set(Istr::reg, Istr::rst_dcon, 1);
            start_timer();
        }
    }
    /// The host drives the resume signalling, and ends it.
    void resume_begins() {
        resuming_ = true;
        activity();
        stop_timer();
    }
    void resume_ends() {
        resuming_ = false;
        sofs_ = 0;
        start_timer();
    }
    void sof(uint16_t frame) {
        if (!hears()) {
            return;
        }
        regs_.set(Fnr::reg, Fnr::fn, frame);
        regs_.set(Fnr::reg, Fnr::lsof, 0);
        regs_.set(Istr::reg, Istr::sof, 1);
        if (++sofs_ >= 2u) {
            regs_.set(Fnr::reg, Fnr::lck, 1);
        }
        start_timer();
    }

    /// A token's endpoint is known: what the block will do with it. An OUT
    /// or a SETUP refused is refused only after its data.
    SimUsbAnswer token(SimUsbPid pid, uint8_t address, uint8_t endpoint) {
        taken_ = {};
        if (!hears()) {
            return SimUsbAnswer::none;
        }
        quiet_ = 0;
        const uint32_t daddr = regs_.get(Daddr::reg);
        if ((daddr & Daddr::ef.mask) == 0u || Daddr::add.in(daddr) != address) {
            return SimUsbAnswer::none;
        }
        for (uint8_t r = 0; r < Regs::endpoints; ++r) {
            const uint32_t c = chep(r);
            const bool in = pid == SimUsbPid::in;
            const uint32_t stat = in ? Chepr::stattx.in(c) : Chepr::statrx.in(c);
            if (Chepr::ea.in(c) != endpoint || stat == Stat::disabled) {
                continue;
            }
            const bool control = Chepr::utype.in(c) == Type::control;
            if (pid == SimUsbPid::setup) {
                if (!control || (c & Chepr::vtrx.mask) != 0u) {
                    return SimUsbAnswer::none;   // no handshake: the host must send it again (61.5.2)
                }
                regs_.set(Chepr::reg, Chepr::dtogtx, 1, r);
                regs_.set(Chepr::reg, Chepr::dtogrx, 0, r);
            } else if (stat == Stat::stall) {
                return SimUsbAnswer::stall;
            } else if (stat == Stat::nak || waits_for_software(r)) {
                return SimUsbAnswer::nak;
            }
            taken_ = {.on = true, .in = in, .setup = pid == SimUsbPid::setup, .r = r, .word = word_of(r, in)};
            const Range b = buffer(taken_.word, in);
            if ((b.from & 3u) != 0u || b.from < Regs::pma_table_bytes || b.to > Regs::pma_bytes) {
                breach("endpoint register " + std::to_string(r) + ": a buffer off a word's boundary, over the table "
                       "or past the packet memory");
            }
            return in ? SimUsbAnswer::data : SimUsbAnswer::ack;
        }
        return SimUsbAnswer::none;
    }

    /// The packet the block answers an IN with, read as it goes out.
    struct Packet {
        bool data1 = false;
        std::vector<uint8_t> bytes{};
    };
    Packet in_data() const {
        Packet p;
        const uint32_t c = chep(taken_.r);
        p.data1 = !isochronous(c) && (c & Chepr::dtogtx.mask) != 0u;
        const Range b = buffer(taken_.word, true);
        for (uint32_t at = b.from; at < b.to; ++at) {
            p.bytes.push_back(static_cast<uint8_t>(ram_[(at / 4u) % Regs::pma_words] >> (8u * (at % 4u))));
        }
        return p;
    }
    /// The packet memory did not serve the packet in time: a bit-stuff error
    /// is forced on the wire (61.6.2).
    bool in_overrun() {
        if (overruns == 0u) {
            return false;
        }
        --overruns;
        regs_.set(Istr::reg, Istr::pmaovr, 1);
        taken_ = {};
        return true;
    }
    /// The IN's end: the host's ACK, or none before the time-out. An
    /// isochronous packet ends with its last bit.
    void in_ends(bool acked) {
        if (!taken_.on || !alive()) {
            return;
        }
        const uint8_t r = taken_.r;
        const bool iso = isochronous(chep(r));
        taken_ = {};
        if (!acked && !iso) {
            regs_.set(Istr::reg, Istr::err, 1);
            return;
        }
        complete(r, Chepr::vttx, Chepr::dtogtx, Chepr::stattx);
    }

    /// The data packet of an OUT or a SETUP has gone by: the handshake it
    /// gets. `sound` is false when its CRC is wrong.
    SimUsbAnswer out_data(bool data1, const std::vector<uint8_t>& bytes, bool sound) {
        if (!taken_.on || !alive()) {
            return SimUsbAnswer::none;
        }
        const uint32_t c = chep(taken_.r);
        const bool iso = isochronous(c);
        const Range b = buffer(taken_.word, false);
        const uint32_t room = b.to - b.from;
        const auto count = static_cast<uint32_t>(bytes.size());
        // What the wire brought, up to the buffer's end (61.5.2), its last
        // eight bytes after the flag.
        late_.clear();
        const uint32_t to_flag = iso ? 0u : (SimUsbTime::turn + SimUsbTime::handshake) * bit_;
        const uint64_t at = SimBus::now() + to_flag + ns(settle_ns);
        for (uint32_t i = 0; i < count && i < room; ++i) {
            const uint32_t where = b.from + i;
            const uint32_t shift = 8u * (where % 4u);
            const uint32_t word = (where / 4u) % Regs::pma_words;
            const uint32_t mask = 0xFFu << shift;
            const uint32_t value = uint32_t{bytes[i]} << shift;
            if (i + 8u >= count) {
                late_.push_back({at, word, mask, value});
            } else {
                ram_[word] = (ram_[word] & ~mask) | value;
            }
        }
        if (overruns != 0u) {
            --overruns;
            regs_.set(Istr::reg, Istr::pmaovr, 1);
            taken_ = {};
            return SimUsbAnswer::none;
        }
        if (!sound) {
            regs_.set(Istr::reg, Istr::err, 1);
            if (!iso) {
                taken_ = {};
                return SimUsbAnswer::none;
            }
        }
        if (iso) {
            late_.push_back({at, taken_.word, Regs::RxBd::count.mask, Regs::RxBd::count.of(std::min(count, room))});
            return SimUsbAnswer::none;
        }
        const bool status_out = Chepr::utype.in(c) == Type::control && (c & Chepr::epkind.mask) != 0u && !taken_.setup;
        if (count > room || (status_out && count != 0u)) {
            taken_ = {};
            return SimUsbAnswer::stall;
        }
        if (data1 != ((c & Chepr::dtogrx.mask) != 0u)) {
            taken_ = {};   // seen before: acknowledged, and nobody told
            return SimUsbAnswer::ack;
        }
        late_.push_back({at, taken_.word, Regs::RxBd::count.mask, Regs::RxBd::count.of(count)});
        return SimUsbAnswer::ack;
    }
    /// The handshake has gone, or an isochronous packet's time.
    void out_ends() {
        if (!taken_.on || !alive()) {
            return;
        }
        const Taken t = std::exchange(taken_, {});
        const uint32_t c = chep(t.r);
        if (Chepr::utype.in(c) == Type::control && (c & Chepr::vtrx.mask) == 0u) {
            regs_.set(Chepr::reg, Chepr::setup, t.setup ? 1u : 0u, t.r);
        }
        if (t.setup) {
            regs_.set(Chepr::reg, Chepr::stattx, Stat::nak, t.r);
            regs_.set(Chepr::reg, Chepr::dtogtx, 1, t.r);
        }
        complete(t.r, Chepr::vtrx, Chepr::dtogrx, Chepr::statrx);
    }

    // ---- what a test may ask or do --------------------------------------------

    /// A register as it stands, no access made.
    uint32_t look(const Register& r, uint8_t copy = 0) const { return &r == &Istr::reg ? istr() : regs_.get(r, copy); }
    uint32_t look_word(uint32_t index) const { return ram_[index]; }
    bool in_flight() const { return taken_.on; }

private:
    struct Late {
        uint64_t at;
        uint32_t word;
        uint32_t mask;
        uint32_t value;
    };
    struct Taken {
        bool on = false;
        bool in = false;
        bool setup = false;
        uint8_t r = 0;
        uint32_t word = 0;   ///< the descriptor's
    };
    struct Range {
        uint32_t from = 0;
        uint32_t to = 0;
        bool holds(uint32_t offset) const { return offset + 4u > from && offset < to; }
    };

    void breach(const std::string& what) const { regs_.breach(what); }
    bool open(const char* how) const {
        if (!gate_) {
            breach(std::string(how) + " with its bus clock off");
        }
        return gate_;
    }
    uint32_t chep(uint8_t r) const { return regs_.get(Chepr::reg, r); }
    static bool isochronous(uint32_t c) { return Chepr::utype.in(c) == Type::isochronous; }
    static bool two_buffers(uint32_t c) {
        return isochronous(c) || (Chepr::utype.in(c) == Type::bulk && (c & Chepr::epkind.mask) != 0u);
    }
    bool in_reset() const { return regs_.has(Cntr::reg, Cntr::usbrst); }
    /// The core runs: clocked, supplied, switched on and out of reset.
    bool alive() const {
        return gate_ && supplied_ && padded_ && !in_reset() && !regs_.has(Cntr::reg, Cntr::pdwn);
    }
    /// And it listens: reception is off until RST_DCON is cleared (61.6.1),
    /// and while the block is suspended.
    bool hears() {
        if (!alive()) {
            return false;
        }
        activity();
        return !regs_.has(Istr::reg, Istr::rst_dcon) && !se0_ && !resuming_;
    }

    uint8_t line_state() const {
        if (se0_ || !pulled_up()) {
            return 0;
        }
        return resuming_ || drives_k() ? 1u : 2u;
    }

    /// ISTR as a read finds it: the register that asks first, by two levels
    /// of priority and then by its number (61.6.2).
    uint32_t istr() const {
        uint32_t w = regs_.get(Istr::reg) & Istr::cleared_by_zero;
        for (const bool first : {true, false}) {
            for (uint8_t r = 0; r < Regs::endpoints; ++r) {
                const uint32_t c = chep(r);
                if (two_buffers(c) == first && (c & (Chepr::vtrx.mask | Chepr::vttx.mask)) != 0u) {
                    return w | Istr::ctr.mask | Istr::idn.of(r) | ((c & Chepr::vtrx.mask) != 0u ? Istr::dir.mask : 0u);
                }
            }
        }
        return w;
    }

    // ---- the buffers ----------------------------------------------------------

    /// A register with two buffers whose two halves of the choice agree.
    /// The end of the first transaction after DBL_BUF was set turns that
    /// check on (61.5.3).
    bool waits_for_software(uint8_t r) const {
        const uint32_t c = chep(r);
        const bool agree = ((c & Chepr::dtogrx.mask) != 0u) == ((c & Chepr::dtogtx.mask) != 0u);
        return two_buffers(c) && !isochronous(c) && (doubled_ & (1u << r)) != 0u && agree;
    }
    /// The descriptor word the block uses for a direction now. With two
    /// buffers the direction's toggle names it, 0 the first word: the head of
    /// this file says on what evidence for a reception.
    uint32_t word_of(uint8_t r, bool in) const {
        const uint32_t c = chep(r);
        if (two_buffers(c) && !(isochronous(c) && (c & Chepr::epkind.mask) != 0u)) {
            return 2u * r + ((c & (in ? Chepr::dtogtx.mask : Chepr::dtogrx.mask)) != 0u ? 1u : 0u);
        }
        return 2u * r + (in ? 0u : 1u);
    }
    Range buffer(uint32_t word, bool in) const {
        const uint32_t d = ram_[word];
        const uint32_t from = Regs::TxBd::addr.in(d);
        return {from, from + (in ? Regs::TxBd::count.in(d) : Regs::RxBd::capacity(d))};
    }
    /// Whether the block may be using `offset` of the packet memory: a
    /// descriptor or a buffer of a transaction under way, or of a direction
    /// the next token can start one on.
    /// The one exception: a reading that a setup packet overtakes. A host
    /// may send one at any moment, the block takes it as soon as VTRX is
    /// clear, and 61.5.2 has software clear VTRX before it reads the count.
    std::string used_by_block(uint32_t offset, bool written) const {
        if (taken_.on && (written || !taken_.setup) && (offset / 4u == taken_.word || buffer(taken_.word, taken_.in).holds(offset)) &&
            (written || !taken_.in)) {
            return "a transaction under way on register " + std::to_string(taken_.r);
        }
        if (!alive()) {
            return {};
        }
        for (uint8_t r = 0; r < Regs::endpoints; ++r) {
            const uint32_t c = chep(r);
            for (const bool in : {true, false}) {
                if ((in ? Chepr::stattx.in(c) : Chepr::statrx.in(c)) != Stat::valid || waits_for_software(r) ||
                    (in && !written)) {
                    continue;
                }
                const uint32_t word = word_of(r, in);
                if ((written && offset / 4u == word) || buffer(word, in).holds(offset)) {
                    return "register " + std::to_string(r) + ", VALID";
                }
            }
        }
        return {};
    }

    uint32_t pma_read(uint32_t offset, uint8_t bytes) {
        if (!open("packet memory read")) {
            return 0;
        }
        if (bytes != 4u) {
            breach("the packet memory read " + std::to_string(bytes) + " bytes wide");
        }
        for (const Late& l : late_) {
            if (l.word == offset / 4u) {
                breach("the packet memory read at " + std::to_string(offset) + " before a reception has settled");
                break;
            }
        }
        if (const std::string who = used_by_block(offset, false); !who.empty()) {
            breach("the packet memory read at " + std::to_string(offset) + " while the block may write it: " + who);
        }
        return ram_[offset / 4u];
    }
    void pma_write(uint32_t offset, uint32_t value, uint8_t bytes) {
        if (!open("packet memory written")) {
            return;
        }
        if (bytes != 4u) {
            breach("the packet memory written " + std::to_string(bytes) + " bytes wide");
        }
        if (const std::string who = used_by_block(offset, true); !who.empty()) {
            breach("the packet memory written at " + std::to_string(offset) + " while the block may use it: " + who);
        }
        ram_[offset / 4u] = value;
    }

    // ---- software's stores ----------------------------------------------------

    void write_chep(uint8_t r, uint32_t offset, uint32_t value, uint8_t bytes) {
        const std::string name = "CHEP" + std::to_string(r) + "R";
        if (in_reset()) {
            breach(name + " written while the core is held in reset");
        }
        const uint32_t was = chep(r);
        regs_.software_write(offset, value, bytes);
        const uint32_t now = chep(r);
        constexpr uint32_t fixed = Chepr::ea.mask | Chepr::utype.mask | Chepr::epkind.mask;
        const bool valid = Chepr::stattx.in(was) == Stat::valid || Chepr::statrx.in(was) == Stat::valid;
        if (((was ^ now) & fixed) != 0u && (valid || (taken_.on && taken_.r == r))) {
            breach(name + ": number, type or kind changed on an endpoint in use");
        }
        if ((now & Chepr::epkind.mask) == 0u || Chepr::utype.in(now) != Type::bulk) {
            doubled_ &= ~(1u << r);
        }
        const uint32_t tx = Chepr::stattx.in(now);
        const uint32_t rx = Chepr::statrx.in(now);
        if (isochronous(now) && (tx == Stat::nak || tx == Stat::stall || rx == Stat::nak || rx == Stat::stall)) {
            breach(name + ": an isochronous endpoint at NAK or STALL");
        }
        if (two_buffers(now) && tx != Stat::disabled && rx != Stat::disabled) {
            breach(name + ": both directions enabled with two buffers for one");
        }
        if (tx != Stat::disabled || rx != Stat::disabled) {
            for (uint8_t o = 0; o < Regs::endpoints; ++o) {
                const uint32_t c = chep(o);
                const bool tx_too = tx != Stat::disabled && Chepr::stattx.in(c) != Stat::disabled;
                const bool rx_too = rx != Stat::disabled && Chepr::statrx.in(c) != Stat::disabled;
                if (o != r && Chepr::ea.in(c) == Chepr::ea.in(now) && (tx_too || rx_too)) {
                    breach(name + ": enabled on the endpoint number of register " + std::to_string(o));
                }
            }
        }
    }

    void cntr_moved(uint32_t was) {
        const uint32_t now = regs_.get(Cntr::reg);
        const uint32_t fell = was & ~now;
        const uint32_t rose = now & ~was;
        const uint64_t at = SimBus::now();
        if ((fell & Cntr::pdwn.mask) != 0u) {
            analog_at_ = at + ns(startup_ns);
            if (!supplied_) {
                breach("the transceiver switched on without its supply or its 48 MHz");
            }
        }
        if ((fell & Cntr::usbrst.mask) != 0u) {
            if ((now & Cntr::pdwn.mask) == 0u && (analog_at_ == SimBus::never || at < analog_at_)) {
                breach("the core let out of reset before the transceiver has started");
            }
            regs_.set(Istr::reg, Istr::rst_dcon, 1);
            start_timer();
        }
        if ((rose & Cntr::usbrst.mask) != 0u) {
            clear_session();
            stop_timer();
        }
        if ((rose & Cntr::suspen.mask) != 0u) {
            ready_at_ = at + bit_;
            stop_timer();
        }
        if ((fell & Cntr::suspen.mask) != 0u) {
            regs_.set(Cntr::reg, Cntr::susprdy, 0);
            start_timer();
        }
        if ((rose & Cntr::l2res.mask) != 0u) {
            if ((now & Cntr::suspen.mask) == 0u) {
                breach("the resume signalling driven outside a suspend");
            }
            l2_from_ = at;
            line_moved();
        }
        if ((fell & Cntr::l2res.mask) != 0u) {
            const uint64_t ms = hz_ / 1000u;
            if (at - l2_from_ < ms || at - l2_from_ > 15u * ms) {
                breach("the resume signalling driven for less than 1 ms or more than 15");
            }
            line_moved();
            if (resuming_) {
                wake();   // the host's own signalling, which the device's hid
            }
        }
    }

    // ---- the protocol's own hand ----------------------------------------------

    void complete(uint8_t r, const Field& flag, const Field& toggle, const Field& stat) {
        const uint32_t c = chep(r);
        if ((c & flag.mask) != 0u) {
            breach("CHEP" + std::to_string(r) + "R." + flag.name + ": a completion on top of one nobody has served");
        }
        regs_.set(Chepr::reg, toggle, (c & toggle.mask) != 0u ? 0u : 1u, r);
        const bool stays = isochronous(c) || (two_buffers(c) && (doubled_ & (1u << r)) != 0u);
        if (!stays) {
            regs_.set(Chepr::reg, stat, Stat::nak, r);
        }
        if (two_buffers(c)) {
            doubled_ |= 1u << r;
        }
        regs_.set(Chepr::reg, flag, 1, r);
    }

    void clear_session() {
        for (uint8_t r = 0; r < Regs::endpoints; ++r) {
            regs_.put(Chepr::reg, chep(r) & (Chepr::vtrx.mask | Chepr::vttx.mask), r);
        }
        regs_.put(Daddr::reg, 0);
        regs_.set(Fnr::reg, Fnr::lck, 0);
        sofs_ = 0;
        doubled_ = 0;
        taken_ = {};
    }

    /// Something moved on the wire: a suspended block wakes (61.6.2).
    void activity() {
        quiet_ = 0;
        if (alive() && regs_.has(Cntr::reg, Cntr::suspen) && !regs_.has(Cntr::reg, Cntr::l2res)) {
            wake();
        }
    }
    void wake() {
        regs_.set(Cntr::reg, Cntr::suspen, 0);
        regs_.set(Cntr::reg, Cntr::susprdy, 0);
        ready_at_ = SimBus::never;
        regs_.set(Istr::reg, Istr::wkup, 1);
        regs_.set(Fnr::reg, Fnr::lck, 0);
        sofs_ = 0;
    }

    // ---- the frame timer ------------------------------------------------------

    /// A start of frame is expected every millisecond, given a hundredth more.
    void start_timer() {
        const bool runs = alive() && pulled_up() && !se0_ && !resuming_ && !regs_.has(Cntr::reg, Cntr::suspen);
        esof_at_ = runs ? SimBus::now() + uint64_t{SimUsbTime::frame + SimUsbTime::frame / 100u} * bit_ : SimBus::never;
        quiet_ = 0;
    }
    void stop_timer() { esof_at_ = SimBus::never; }
    void esof() {
        esof_at_ += uint64_t{SimUsbTime::frame} * bit_;
        regs_.set(Istr::reg, Istr::esof, 1);
        regs_.set(Fnr::reg, Fnr::lsof, std::min(regs_.get(Fnr::reg, Fnr::lsof) + 1u, 3u));
        if (++quiet_ == 3u) {
            quiet_ = 0;
            regs_.set(Istr::reg, Istr::susp, 1);
        }
    }
    void line_moved() {
        const bool up = pulled_up();
        if (up != was_up_) {
            was_up_ = up;
            if (up) {
                start_timer();
            } else {
                stop_timer();
            }
        }
        if (moved != nullptr) {
            moved(self);
        }
    }

    SimRegisters regs_;
    std::array<uint32_t, Regs::pma_words> ram_{};
    uint32_t hz_ = 48'000'000;
    uint32_t bit_ = 4;
    bool gate_ = false;
    bool supplied_ = false;
    bool padded_ = false;
    bool was_up_ = false;
    bool se0_ = false;
    bool resuming_ = false;
    uint64_t analog_at_ = SimBus::never;
    uint64_t ready_at_ = SimBus::never;
    uint64_t esof_at_ = SimBus::never;
    uint64_t l2_from_ = SimBus::never;
    uint32_t quiet_ = 0;
    uint32_t sofs_ = 0;
    uint32_t doubled_ = 0;
    Taken taken_{};
    std::vector<Late> late_{};
};

// =============================================================================
// The host
// =============================================================================

/// How a transfer ended. `gone`: the device left the bus, or was reset.
enum class SimUsbEnd : uint8_t { pending, done, stalled, failed, gone, dropped };

/// What the wire does to a packet.
enum class SimUsbFault : uint8_t {
    out_crc,       ///< the host's data arrives with a wrong CRC
    in_crc,        ///< the device's data arrives with a wrong CRC
    lost_ack,      ///< the host's ACK never reaches the device
    lost_answer,   ///< the device's handshake never reaches the host
};

/// One transfer of the host's, control or not.
struct SimUsbTransfer {
    using Done = std::function<void(SimUsbTransfer&)>;

    bool control = false;
    UsbSetup setup{};
    std::vector<uint8_t> out{};   ///< to send: a bulk OUT's bytes, a control write's data stage
    std::vector<uint8_t> in{};    ///< received
    size_t want = 0;              ///< most bytes to receive
    bool zero_ends = false;       ///< an OUT of whole packets closed by an empty one
    Done done{};
    SimUsbEnd end = SimUsbEnd::pending;

    // the host's own
    enum class Stage : uint8_t { setup, data, status } stage = Stage::setup;
    size_t sent = 0;
    bool zero_sent = false;
    bool dropped = false;
    uint8_t errors = 0;
};

/// What crossed an endpoint's pipe since it was opened.
struct SimUsbCounts {
    uint32_t packets = 0;    ///< carried and acknowledged
    uint32_t bytes = 0;
    uint32_t naks = 0;
    uint32_t stalls = 0;
    uint32_t silences = 0;   ///< no answer, or one not understood
    uint32_t repeats = 0;    ///< an IN packet the host had already had
};

class SimUsbHost {
public:
    explicit SimUsbHost(SimUsbV4& usb) : usb_(&usb) {}
    SimUsbHost(const SimUsbHost&) = delete;
    SimUsbHost& operator=(const SimUsbHost&) = delete;

    enum class State : uint8_t { detached, debouncing, resetting, recovering, enumerating, configured, suspended, resuming };

    /// What a test may set before the device appears: whether the host
    /// enumerates by itself, and how long it holds the bus reset.
    bool enumerates = true;
    uint32_t reset_ms = 10;
    uint32_t debounce_ms = 100;
    /// Every setup packet sent with three bytes instead of eight, which no
    /// host does.
    bool short_setup = false;

    void power_on(uint32_t hz) {
        ms_ = hz / 1000u;
        bit_ = hz / 12'000'000u;
        enumerates = true;
        reset_ms = 10;
        debounce_ms = 100;
        short_setup = false;
        state_ = State::detached;
        phase_ = Phase::quiet;
        at_ = SimBus::never;
        sof_at_ = SimBus::never;
        frame_ = 0x7F0;   // the 11 bits wrap within the first frames
        faults_.clear();
        hold_ = 0;
        resets_ = 0;
        enumerations_ = 0;
        forget_device();
        usb_->self = this;
        usb_->moved = [](void* me) { static_cast<SimUsbHost*>(me)->line_moved(); };
    }

    // ---- what a test reads ----------------------------------------------------

    State state() const { return state_; }
    bool configured() const { return state_ == State::configured; }
    uint8_t address() const { return address_; }
    uint16_t frame() const { return frame_; }
    uint32_t resets() const { return resets_; }
    uint32_t enumerations() const { return enumerations_; }
    const std::vector<uint8_t>& device_descriptor() const { return device_; }
    const std::vector<uint8_t>& configuration() const { return configuration_; }
    const std::string& product() const { return product_; }
    const SimUsbCounts& counts(uint8_t endpoint_address) { return pipe(endpoint_address).counts; }
    /// What crossed every pipe, together.
    SimUsbCounts counts() const {
        SimUsbCounts all;
        for (const Pipe& p : pipes_) {
            all.packets += p.counts.packets;
            all.bytes += p.counts.bytes;
            all.naks += p.counts.naks;
            all.stalls += p.counts.stalls;
            all.silences += p.counts.silences;
            all.repeats += p.counts.repeats;
        }
        return all;
    }
    /// Transfers not ended.
    size_t waiting() const {
        size_t n = 0;
        for (const Pipe& p : pipes_) {
            n += p.queue.size();
        }
        return n;
    }

    // ---- what a test orders ---------------------------------------------------

    void control(const UsbSetup& setup, std::vector<uint8_t> out, SimUsbTransfer::Done done) {
        SimUsbTransfer t;
        t.control = true;
        t.setup = setup;
        t.want = setup.length;
        t.out = std::move(out);
        t.done = std::move(done);
        submit(0, std::move(t));
    }
    /// Bytes to an OUT endpoint, in packets of its largest size.
    void out(uint8_t number, std::vector<uint8_t> bytes, SimUsbTransfer::Done done, bool zero_ends = false) {
        SimUsbTransfer t;
        t.out = std::move(bytes);
        t.done = std::move(done);
        t.zero_ends = zero_ends;
        submit(number, std::move(t));
    }
    /// Up to `want` bytes from an IN endpoint; a short packet ends it.
    void in(uint8_t number, size_t want, SimUsbTransfer::Done done) {
        SimUsbTransfer t;
        t.want = want;
        t.done = std::move(done);
        submit(static_cast<uint8_t>(number | 0x80u), std::move(t));
    }
    /// CLEAR_FEATURE(ENDPOINT_HALT) and the host's own toggle with it.
    void clear_halt(uint8_t endpoint_address, SimUsbTransfer::Done done) {
        control({.request_type = 0x02, .request = UsbRequest::clear_feature, .value = 0, .index = endpoint_address, .length = 0},
                {}, [this, endpoint_address, done = std::move(done)](SimUsbTransfer& t) {
                    if (t.end == SimUsbEnd::done) {
                        pipe(endpoint_address).data1 = false;
                    }
                    if (done) {
                        done(t);
                    }
                });
    }
    /// SET_CONFIGURATION by hand: every pipe back at DATA0.
    void configure(uint8_t value, SimUsbTransfer::Done done) {
        control({.request_type = 0x00, .request = UsbRequest::set_configuration, .value = value, .index = 0, .length = 0},
                {}, [this, done = std::move(done)](SimUsbTransfer& t) {
                    if (t.end == SimUsbEnd::done) {
                        for (Pipe& p : pipes_) {
                            p.data1 = false;
                        }
                    }
                    if (done) {
                        done(t);
                    }
                });
    }
    /// A bus reset, then whatever `enumerates` says.
    void reset_bus() {
        if (state_ != State::detached) {
            start_reset();
        }
    }
    /// No more traffic once the packet under way has gone.
    void suspend() { suspend_asked_ = true; }
    void resume() {
        if (state_ == State::suspended) {
            begin_resume(SimBus::now());
        }
    }
    /// The control transfer under way dropped where it stands, at the next
    /// moment the wire is free; the next one's setup packet follows `delay`
    /// cycles later than it would.
    void drop_control(uint32_t delay = 0) {
        if (!pipes_[0].queue.empty()) {
            pipes_[0].queue.front().dropped = true;
        }
        hold_ = delay;
    }
    /// An endpoint's transfers dropped where they stand, at the next moment
    /// the wire is free: what a computer does before it configures a device
    /// anew.
    void cancel(uint8_t endpoint_address) { pipe(endpoint_address).cancelled = true; }
    /// The next `count` packets of an endpoint suffer `fault`, after `after`
    /// of them have gone by.
    void fault(uint8_t endpoint_address, SimUsbFault what, unsigned count = 1, unsigned after = 0) {
        faults_.push_back({endpoint_address, what, count, after});
    }

    // ---- the bus's side -------------------------------------------------------

    uint32_t read(uint32_t, uint8_t) { return 0; }
    void write(uint32_t, uint32_t, uint8_t) {}
    uint64_t next() const { return at_; }
    void run() {
        const uint64_t now = SimBus::now();
        at_ = SimBus::never;
        switch (phase_) {
            case Phase::quiet:
                break;
            case Phase::attached:
                start_reset();
                break;
            case Phase::reset_seen:
                usb_->reset_seen();
                step(Phase::reset_end, now + uint64_t{reset_ms} * ms_);
                break;
            case Phase::reset_end:
                usb_->reset_ends();
                state_ = State::recovering;
                recovered_at_ = now + 10u * ms_;
                sof_at_ = now + ms_ / 2u;
                step(Phase::free, sof_at_);
                break;
            case Phase::free:
                choose();
                break;
            case Phase::sof:
                usb_->sof(frame_);
                step(Phase::free, now + gap());
                break;
            case Phase::token_known:
                answer_ = usb_->token(pid_, target_, static_cast<uint8_t>(current_->number & 0x0Fu));
                step(Phase::token_end, now + (SimUsbTime::token - SimUsbTime::known) * bit_);
                break;
            case Phase::token_end:
                token_end(now);
                break;
            case Phase::data_end:
                data_end(now);
                break;
            case Phase::handshake_end:
                handshake_end(now);
                break;
            case Phase::resume_end:
                usb_->resume_ends();
                state_ = resumed_;
                sof_at_ = now + gap();
                recovered_at_ = now + 10u * ms_;
                step(Phase::free, sof_at_);
                break;
            case Phase::wake_seen:
                begin_resume(now);
                break;
        }
    }

private:
    enum class Phase : uint8_t {
        quiet, attached, reset_seen, reset_end, free, sof, token_known, token_end, data_end, handshake_end,
        wake_seen, resume_end,
    };
    struct Pipe {
        uint8_t number = 0;   ///< the endpoint's address
        uint8_t type = 0xFF;  ///< the descriptor's transfer type; 0xFF, no such endpoint
        uint16_t most = 64;   ///< the largest packet
        bool data1 = false;
        uint16_t served = 0xFFFF;   ///< the last frame a periodic pipe was asked in
        bool cancelled = false;
        std::deque<SimUsbTransfer> queue{};
        SimUsbCounts counts{};
    };
    struct Fault {
        uint8_t endpoint;
        SimUsbFault what;
        unsigned count;
        unsigned after;
    };

    uint32_t gap() const { return SimUsbTime::gap * bit_; }
    void step(Phase phase, uint64_t at) {
        phase_ = phase;
        at_ = at;
    }
    static size_t slot(uint8_t endpoint_address) { return (endpoint_address & 0x0Fu) + ((endpoint_address & 0x80u) != 0u ? 16u : 0u); }
    Pipe& pipe(uint8_t endpoint_address) { return pipes_[slot(endpoint_address)]; }

    void submit(uint8_t endpoint_address, SimUsbTransfer t) {
        Pipe& p = pipe(endpoint_address);
        if (state_ == State::detached || state_ == State::debouncing || p.type == 0xFFu) {
            t.end = SimUsbEnd::gone;
            if (t.done) {
                t.done(t);
            }
            return;
        }
        p.queue.push_back(std::move(t));
        if (phase_ == Phase::free) {
            at_ = std::min(at_, SimBus::now() + gap());
        }
    }

    /// Every transfer ended with `how`. The ends are told when the pipes are
    /// already empty, so that one may order anew.
    void end_all(SimUsbEnd how) {
        std::vector<SimUsbTransfer> ended;
        for (Pipe& p : pipes_) {
            for (SimUsbTransfer& t : p.queue) {
                ended.push_back(std::move(t));
            }
            p.queue.clear();
        }
        current_ = nullptr;
        for (SimUsbTransfer& t : ended) {
            t.end = how;
            if (t.done) {
                t.done(t);
            }
        }
    }
    void forget_device() {
        end_all(SimUsbEnd::gone);
        for (size_t i = 0; i < pipes_.size(); ++i) {
            pipes_[i] = Pipe{};
            pipes_[i].number = static_cast<uint8_t>((i & 0x0Fu) | (i >= 16u ? 0x80u : 0u));
        }
        pipes_[0].type = 0;
        address_ = 0;
        suspend_asked_ = false;
    }

    void line_moved() {
        const bool up = usb_->pulled_up();
        const uint64_t now = SimBus::now();
        if (state_ == State::detached) {
            if (up) {
                state_ = State::debouncing;
                failures_ = 0;
                step(Phase::attached, now + uint64_t{debounce_ms} * ms_);
            }
        } else if (!up) {
            state_ = State::detached;
            step(Phase::quiet, SimBus::never);
            sof_at_ = SimBus::never;
            forget_device();
        } else if (state_ == State::suspended && usb_->drives_k()) {
            step(Phase::wake_seen, now + ms_ / 2u);
        }
    }

    void start_reset() {
        const uint64_t now = SimBus::now();
        ++resets_;
        forget_device();
        state_ = State::resetting;
        sof_at_ = SimBus::never;
        usb_->reset_begins();
        step(Phase::reset_seen, now + 60u * bit_ / 4u);
    }
    void begin_resume(uint64_t now) {
        state_ = State::resuming;
        usb_->resume_begins();
        step(Phase::resume_end, now + 20u * ms_);
    }

    // ---- what goes on the wire next -------------------------------------------

    void choose() {
        const uint64_t now = SimBus::now();
        if (state_ == State::recovering && now >= recovered_at_) {
            state_ = State::enumerating;
            if (enumerates) {
                enumerate();
            }
        }
        if (now >= sof_at_) {
            frame_ = static_cast<uint16_t>((frame_ + 1u) & 0x7FFu);
            sof_at_ += ms_;
            step(Phase::sof, now + SimUsbTime::token * bit_);
            return;
        }
        if (suspend_asked_ && (state_ == State::configured || state_ == State::enumerating)) {
            suspend_asked_ = false;
            resumed_ = state_;
            state_ = State::suspended;
            sof_at_ = SimBus::never;
            step(Phase::quiet, SimBus::never);
            return;
        }
        for (Pipe& p : pipes_) {
            if (std::exchange(p.cancelled, false)) {
                while (!p.queue.empty()) {
                    finish(p, SimUsbEnd::dropped);
                }
            }
        }
        if (!pipes_[0].queue.empty() && pipes_[0].queue.front().dropped) {
            finish(pipes_[0], SimUsbEnd::dropped);
            if (phase_ != Phase::free) {
                return;   // what was told of the end has ordered a reset
            }
        }
        if (hold_ != 0u) {
            step(Phase::free, now + std::exchange(hold_, 0u));
            return;
        }
        if (now < recovered_at_) {
            step(Phase::free, std::min(sof_at_, recovered_at_));
            return;
        }
        // The longest transaction must end before the next frame begins.
        constexpr uint32_t longest = SimUsbTime::token + SimUsbTime::data + 8u * 64u + SimUsbTime::handshake + 40u;
        Pipe* const p = now + uint64_t{longest} * bit_ < sof_at_ ? next_pipe() : nullptr;
        if (p == nullptr) {
            step(Phase::free, sof_at_);
            return;
        }
        current_ = p;
        SimUsbTransfer& t = p->queue.front();
        target_ = address_;
        pid_ = pid(*p, t);
        step(Phase::token_known, now + SimUsbTime::known * bit_);
    }

    /// The periodic pipes once a frame, then the others in turn.
    Pipe* next_pipe() {
        for (Pipe& p : pipes_) {
            if (!p.queue.empty() && periodic(p) && p.served != frame_) {
                p.served = frame_;
                return &p;
            }
        }
        for (size_t i = 0; i < pipes_.size(); ++i) {
            turn_ = (turn_ + 1u) % pipes_.size();
            Pipe& p = pipes_[turn_];
            if (!p.queue.empty() && !periodic(p)) {
                return &p;
            }
        }
        return nullptr;
    }
    static bool periodic(const Pipe& p) { return p.type == 1u || p.type == 3u; }

    static bool reads(const SimUsbTransfer& t) { return t.setup.device_to_host(); }
    static SimUsbPid pid(const Pipe& p, const SimUsbTransfer& t) {
        if (!t.control) {
            return (p.number & 0x80u) != 0u ? SimUsbPid::in : SimUsbPid::out;
        }
        switch (t.stage) {
            case SimUsbTransfer::Stage::setup: return SimUsbPid::setup;
            case SimUsbTransfer::Stage::data: return reads(t) ? SimUsbPid::in : SimUsbPid::out;
            default: return reads(t) && t.setup.length != 0u ? SimUsbPid::out : SimUsbPid::in;
        }
    }

    /// The packet the host sends now.
    std::vector<uint8_t> packet() const {
        const SimUsbTransfer& t = current_->queue.front();
        if (t.control && t.stage == SimUsbTransfer::Stage::setup) {
            const UsbSetup& s = t.setup;
            if (short_setup) {
                return {s.request_type, s.request, 0};
            }
            return {s.request_type, s.request, static_cast<uint8_t>(s.value), static_cast<uint8_t>(s.value >> 8),
                    static_cast<uint8_t>(s.index), static_cast<uint8_t>(s.index >> 8), static_cast<uint8_t>(s.length),
                    static_cast<uint8_t>(s.length >> 8)};
        }
        if (t.control && t.stage == SimUsbTransfer::Stage::status) {
            return {};
        }
        const size_t n = std::min<size_t>(current_->most, t.out.size() - t.sent);
        const auto from = t.out.begin() + static_cast<ptrdiff_t>(t.sent);
        return {from, from + static_cast<ptrdiff_t>(n)};
    }

    void token_end(uint64_t now) {
        if (pid_ != SimUsbPid::in) {
            sending_ = packet();
            step(Phase::data_end, now + gap() + (SimUsbTime::data + 8u * sending_.size()) * bit_);
            return;
        }
        if (answer_ == SimUsbAnswer::data && usb_->in_overrun()) {
            answer_ = SimUsbAnswer::none;
        }
        if (answer_ == SimUsbAnswer::none) {
            step(Phase::handshake_end, now + SimUsbTime::timeout * bit_);
        } else if (answer_ == SimUsbAnswer::data) {
            received_ = usb_->in_data();
            step(Phase::data_end, now + (SimUsbTime::turn + SimUsbTime::data + 8u * received_.bytes.size()) * bit_);
        } else {
            step(Phase::handshake_end, now + (SimUsbTime::turn + SimUsbTime::handshake) * bit_);
        }
    }
    void data_end(uint64_t now) {
        if (pid_ == SimUsbPid::in) {
            if (isochronous()) {
                usb_->in_ends(true);
                in_arrived();
                return;
            }
            sound_ = !suffers(SimUsbFault::in_crc);
            heard_ = !suffers(SimUsbFault::lost_ack);
            step(Phase::handshake_end, now + (sound_ ? SimUsbTime::turn + SimUsbTime::handshake : SimUsbTime::timeout) * bit_);
            return;
        }
        const bool sound = !suffers(SimUsbFault::out_crc);
        if (answer_ == SimUsbAnswer::ack) {
            answer_ = usb_->out_data(current_data1(), sending_, sound);
        }
        if (isochronous()) {
            usb_->out_ends();
            Pipe& p = *current_;
            ++p.counts.packets;
            p.counts.bytes += static_cast<uint32_t>(sending_.size());
            out_taken(p);
            return;
        }
        step(Phase::handshake_end,
             now + (answer_ == SimUsbAnswer::none ? SimUsbTime::timeout : SimUsbTime::turn + SimUsbTime::handshake) * bit_);
    }
    void handshake_end(uint64_t) {
        Pipe& p = *current_;
        if (pid_ == SimUsbPid::in && answer_ == SimUsbAnswer::data) {
            usb_->in_ends(sound_ && heard_);
            if (!sound_) {
                silence(p);
                return;
            }
            in_arrived();
            return;
        }
        if (pid_ != SimUsbPid::in && answer_ == SimUsbAnswer::ack) {
            usb_->out_ends();
        }
        if (answer_ != SimUsbAnswer::none && suffers(SimUsbFault::lost_answer)) {
            answer_ = SimUsbAnswer::none;
        }
        step(Phase::free, SimBus::now() + gap());
        switch (answer_) {
            case SimUsbAnswer::ack:
                ++p.counts.packets;
                p.counts.bytes += static_cast<uint32_t>(sending_.size());
                p.queue.front().errors = 0;
                out_taken(p);
                return;
            case SimUsbAnswer::nak:
                if (pid_ == SimUsbPid::setup) {
                    complain(p, "a setup packet answered NAK");
                }
                ++p.counts.naks;
                p.queue.front().errors = 0;
                break;
            case SimUsbAnswer::stall:
                if (pid_ == SimUsbPid::setup) {
                    complain(p, "a setup packet answered STALL");
                }
                ++p.counts.stalls;
                finish(p, SimUsbEnd::stalled);
                break;
            default:
                silence(p);
                return;
        }
    }

    bool isochronous() const { return current_->type == 1u; }
    /// The data PID the host sends or expects.
    bool current_data1() const {
        const SimUsbTransfer& t = current_->queue.front();
        if (t.control && t.stage != SimUsbTransfer::Stage::data) {
            return t.stage == SimUsbTransfer::Stage::status;
        }
        return !isochronous() && current_->data1;
    }

    /// Nothing heard: three in a row end the transfer (USB 2.0 10.2.6).
    void silence(Pipe& p) {
        step(Phase::free, SimBus::now() + gap());
        ++p.counts.silences;
        if (++p.queue.front().errors >= 3u) {
            finish(p, SimUsbEnd::failed);
        }
    }

    void in_arrived() {
        Pipe& p = *current_;
        SimUsbTransfer& t = p.queue.front();
        step(Phase::free, SimBus::now() + gap());
        t.errors = 0;
        if (received_.data1 != current_data1()) {
            ++p.counts.repeats;   // acknowledged, and not taken twice
            return;
        }
        const size_t n = received_.bytes.size();
        ++p.counts.packets;
        p.counts.bytes += static_cast<uint32_t>(n);
        if (n > p.most) {
            complain(p, "a packet longer than the endpoint's largest");
        }
        if (t.control && t.stage == SimUsbTransfer::Stage::status) {
            if (n != 0u) {
                complain(p, "a status stage with bytes in it");
            }
            finish(p, SimUsbEnd::done);
            return;
        }
        p.data1 = !p.data1;
        t.in.insert(t.in.end(), received_.bytes.begin(), received_.bytes.end());
        if (t.in.size() > t.want) {
            complain(p, "more bytes than were asked for");
        }
        if (n < p.most || t.in.size() >= t.want) {
            if (t.control) {
                t.stage = SimUsbTransfer::Stage::status;
            } else {
                finish(p, SimUsbEnd::done);
            }
        }
    }

    /// An OUT or a SETUP acknowledged.
    void out_taken(Pipe& p) {
        SimUsbTransfer& t = p.queue.front();
        step(Phase::free, SimBus::now() + gap());
        if (t.control && t.stage == SimUsbTransfer::Stage::setup) {
            p.data1 = true;
            t.stage = t.setup.length != 0u ? SimUsbTransfer::Stage::data : SimUsbTransfer::Stage::status;
            return;
        }
        if (t.control && t.stage == SimUsbTransfer::Stage::status) {
            finish(p, SimUsbEnd::done);
            return;
        }
        p.data1 = !p.data1;
        t.sent += sending_.size();
        if (t.sent < t.out.size()) {
            return;
        }
        if (t.control) {
            t.stage = SimUsbTransfer::Stage::status;
            return;
        }
        if (t.zero_ends && !t.zero_sent && sending_.size() == p.most) {
            t.zero_sent = true;
            return;
        }
        finish(p, SimUsbEnd::done);
    }

    void finish(Pipe& p, SimUsbEnd how) {
        SimUsbTransfer t = std::move(p.queue.front());
        p.queue.pop_front();
        t.end = how;
        if (t.done) {
            t.done(t);
        }
    }

    bool suffers(SimUsbFault what) {
        for (Fault& f : faults_) {
            if (f.what == what && f.endpoint == current_->number && f.count != 0u) {
                if (f.after != 0u) {
                    --f.after;
                    return false;
                }
                --f.count;
                return true;
            }
        }
        return false;
    }
    void complain(const Pipe& p, const std::string& what) const {
        SimBus::breach("host, endpoint " + std::to_string(p.number & 0x0Fu) + ((p.number & 0x80u) != 0u ? " IN: " : ": ") + what);
    }

    // ---- the enumeration ------------------------------------------------------

    static UsbSetup get(uint8_t type, uint8_t index, uint16_t length) {
        return {.request_type = 0x80, .request = UsbRequest::get_descriptor,
                .value = static_cast<uint16_t>(type << 8 | index), .index = static_cast<uint16_t>(type == UsbDescriptorType::string && index != 0u ? 0x0409u : 0u),
                .length = length};
    }
    /// What a computer asks: the device descriptor, an address, the device
    /// descriptor again, the configuration's head and the whole of it, the
    /// product's name, the configuration set.
    void enumerate() {
        ++enumerations_;
        control(get(UsbDescriptorType::device, 0, 64), {}, [this](SimUsbTransfer& t) {
            if (!good(t, 8)) {
                return;
            }
            const auto give = static_cast<uint8_t>(1u + enumerations_ % 120u);
            control({.request_type = 0x00, .request = UsbRequest::set_address, .value = give, .index = 0, .length = 0}, {},
                    [this, give](SimUsbTransfer& a) {
                        if (!good(a, 0)) {
                            return;
                        }
                        address_ = give;
                        recovered_at_ = SimBus::now() + 2u * ms_;   // USB 2.0 9.2.6.3
                        control(get(UsbDescriptorType::device, 0, 18), {}, [this](SimUsbTransfer& d) { got_device(d); });
                    });
        });
    }
    void got_device(SimUsbTransfer& d) {
        if (!good(d, 18)) {
            return;
        }
        device_ = d.in;
        control(get(UsbDescriptorType::configuration, 0, 9), {}, [this](SimUsbTransfer& c) {
            if (!good(c, 9)) {
                return;
            }
            const auto total = static_cast<uint16_t>(c.in[2] | (c.in[3] << 8));
            control(get(UsbDescriptorType::configuration, 0, total), {}, [this, total](SimUsbTransfer& w) {
                if (!good(w, total)) {
                    return;
                }
                configuration_ = w.in;
                control(get(UsbDescriptorType::string, device_[15], 255), {}, [this](SimUsbTransfer& s) {
                    product_.clear();
                    for (size_t i = 2; i + 1 < s.in.size(); i += 2) {
                        product_ += static_cast<char>(s.in[i]);
                    }
                    configure(configuration_[5], [this](SimUsbTransfer& set) {
                        if (good(set, 0)) {
                            open_pipes();
                            state_ = State::configured;
                        }
                    });
                });
            });
        });
    }
    /// A step that failed starts the whole again, three times at most.
    bool good(const SimUsbTransfer& t, size_t least) {
        if (t.end == SimUsbEnd::done && t.in.size() >= least) {
            return true;
        }
        if (t.end != SimUsbEnd::gone && ++failures_ < 3u) {
            start_reset();
        }
        return false;
    }
    void open_pipes() {
        for (size_t at = 0; at + 1u < configuration_.size() && configuration_[at] >= 2u; at += configuration_[at]) {
            if (configuration_[at + 1u] == UsbDescriptorType::endpoint) {
                Pipe& p = pipe(configuration_[at + 2u]);
                p.type = configuration_[at + 3u] & 3u;
                p.most = static_cast<uint16_t>(configuration_[at + 4u] | (configuration_[at + 5u] << 8));
            }
        }
    }

public:
    /// A pipe opened by hand, for a device brought up without a stack: the
    /// descriptor's transfer type (1 isochronous, 2 bulk, 3 interrupt).
    void open_pipe(uint8_t endpoint_address, uint8_t type, uint16_t most) {
        Pipe& p = pipe(endpoint_address);
        p.type = type;
        p.most = most;
        p.data1 = false;
    }

private:
    SimUsbV4* usb_;
    uint32_t ms_ = 48'000;
    uint32_t bit_ = 4;
    State state_ = State::detached;
    State resumed_ = State::configured;
    Phase phase_ = Phase::quiet;
    uint64_t at_ = SimBus::never;
    uint64_t sof_at_ = SimBus::never;
    uint64_t recovered_at_ = 0;
    uint16_t frame_ = 0;
    uint8_t address_ = 0;
    uint8_t target_ = 0;
    uint32_t resets_ = 0;
    uint32_t enumerations_ = 0;
    uint32_t failures_ = 0;
    uint32_t hold_ = 0;
    bool suspend_asked_ = false;
    size_t turn_ = 0;
    std::array<Pipe, 32> pipes_{};
    Pipe* current_ = nullptr;
    SimUsbPid pid_ = SimUsbPid::out;
    SimUsbAnswer answer_ = SimUsbAnswer::none;
    std::vector<uint8_t> sending_{};
    SimUsbV4::Packet received_{};
    bool sound_ = true;
    bool heard_ = true;
    std::vector<Fault> faults_{};
    std::vector<uint8_t> device_{};
    std::vector<uint8_t> configuration_{};
    std::string product_{};
};

// =============================================================================
// The chip's table
// =============================================================================

enum class SimUsbKernel : uint8_t { hsi48, pll };

/// The simulated chip's one block with its host, and what a test may order
/// of the chip around it.
struct SimUsbMachine : SimChip {
    static SimUsbV4& model() {
        static SimUsbV4 the{};
        return the;
    }
    static SimUsbHost& host() {
        static SimUsbHost the{model()};
        return the;
    }

    static constexpr uint8_t irq = 40;

    /// The supply or the oscillator never comes.
    static inline bool power_fails = false;
    /// A core with no counter to count from: a wait lasts its whole time.
    static inline bool waits_whole = false;
    static inline BootCause cause = BootCause::software;
    static inline unsigned powered_up = 0;
    static inline unsigned powered_down = 0;

    /// The machine at time zero: the block, the host and its cable on the bus.
    static void reset(uint32_t hz, const SimPace& pace = {}) {
        SimChip::reset(pace);
        power_fails = waits_whole = false;
        cause = BootCause::software;
        powered_up = powered_down = 0;
        model().moved = nullptr;
        model().power_on(hz);
        host().power_on(hz);
        SimBus::attach(model(), &model().block, sizeof model().block);
        SimBus::attach(model().port, &model().pma, sizeof model().pma);
        SimBus::attach(host());
        SimBus::wire(irq, &SimUsbV4::raised, &model());
    }
};

/// The table. `tag` makes a type of its own, and with it a driver whose
/// static state is fresh, as after a boot; `words` is whether the core loads
/// a word from any address.
template <int tag = 0, bool words = true>
struct SimUsb : SimUsbMachine {
    static constexpr bool present = true;
    using Kernel = SimUsbKernel;

    static UsbV4Regs::Block<Word>& regs() { return model().block; }
    static UsbV4Regs::Pma<Word>& pma() { return model().pma; }

    static void bus_clock(bool on) {
        SimBus::idle();
        model().bus_clock(on);
    }
    static bool bus_clock() {
        SimBus::idle();
        return model().bus_clock();
    }
    static void reset() {
        SimBus::idle();
        model().reset();
    }
    template <typename Clock>
    static constexpr uint32_t bus_hz = Clock::hz;

    static void pads(bool on) {
        SimBus::idle();
        model().pads(on);
    }

    template <SimUsbKernel, typename Clock>
    static bool power_up() {
        SimBus::idle();
        ++powered_up;
        if (power_fails) {
            return false;
        }
        model().supply(true);
        return true;
    }
    static void power_down() {
        SimBus::idle();
        ++powered_down;
        model().supply(false);
    }
    static BootCause boot_cause() { return cause; }

    static constexpr uint32_t ctr_settle_ns = 800;
    static constexpr uint32_t startup_ns = 1'000;

    static uint32_t mark() { return static_cast<uint32_t>(SimBus::now()); }
    static void wait_since(uint32_t mark, uint32_t cycles) {
        const uint32_t gone = waits_whole ? 0u : static_cast<uint32_t>(SimBus::now()) - mark;
        if (gone < cycles) {
            SimBus::advance(cycles - gone);
        }
    }

    static constexpr bool unaligned_loads = words;

    template <typename Body>
    static UsbSubmit from_ram(uint8_t what) {
        return Body::run(what);
    }
};

static_assert(UsbV4Chip<SimUsb<>>);

} // namespace brio
