/*
 * i2c_v1.hpp (wch)
 *
 * The I2C of WCH's CH32V003, CH32V006, CH32X035, CH32V203 and CH32V303, one
 * block on all of them (its registers: brio/wch/regs/i2c_v1.hpp). A program
 * talks to the devices of a two-wire bus with the chip as the controller, or
 * makes the chip a target another controller addresses.
 *
 * A program never includes this file. Its family's i2c.hpp does, and gives the
 * types below the names every brio target uses:
 *
 *  - `I2c<n>` (WchI2cV1) is the resource: the registers' fields as verbs, the
 *    flags and the sequences that clear them. It decides nothing.
 *  - `I2cHost<n, pins, TxEngine, RxEngine>` (WchI2cV1Host) is the controller the
 *    arbiter of util/i2c_bus.hpp drives. One Request is one TENURE, the bus
 *    from a START to its STOP: a write, a read, a write then a read behind a
 *    repeated START, or the empty probe. Its data moves one byte an interrupt,
 *    or on two DMA channels when the request says so.
 *  - `I2cClient<n, pins>` (WchI2cV1Client) is the target: a polled surface and
 *    two interrupt bodies.
 *
 * The smallest use, a register written and read back:
 *
 *     using Bus = brio::I2cHost<1>;
 *     using Arb = brio::I2cBus<Bus, P, 4, brio::BusPassThrough, brio::ticks_from_ms<P>(20)>;
 *
 *     BRIO_CH32_VECTOR(i2c1_ev_handler) {
 *         if (Bus::isr()) { brio::post<Arb>(brio::TransferDone{Bus::status()}); }
 *     }
 *     BRIO_CH32_VECTOR(i2c1_er_handler) {
 *         if (Bus::error_isr()) { brio::post<Arb>(brio::TransferDone{Bus::status()}); }
 *     }
 *
 *     // In main(), after the clock task's init() and before the kernel runs:
 *     if (!Bus::init(clock)) { }   // no timing at this clock, or no such pads
 *
 *     // In a handler of Probe. out and in are lent until the reply.
 *     brio::post<Arb>(Bus::Request{.addr = 0x2C,
 *                                  .tx = brio::lend<brio::Lease::reply>(out), .tx_len = 1,
 *                                  .rx = brio::lend<brio::Lease::reply>(in),  .rx_len = 2,
 *                                  .reply = brio::reply_to<Probe, brio::I2cDone>()});
 *
 * WHO CALLS WHAT, AND FROM WHERE. init(), release(), unstick() and recover() are
 * setup and recovery verbs of the main context; the arbiter calls recover() from
 * its own dispatch for a tenure that never answered. start() is the arbiter's,
 * from its dispatch. It waits there twice, each time with a bound: up to 5 ms
 * for the last tenure's STOP to leave, and up to 100 us for a bus that reads
 * busy. isr(), error_isr() and dma_isr() are the bodies of the event vector, of
 * the error vector and of the two channels' vectors: the program's handlers call
 * them and nothing else does, and each answers true when the tenure just ended.
 * status() and busy() are one load, from any context. A Request's two buffers
 * are lent from the post to the reply, and the vectors read and write them in
 * place; nothing checks it. The bounded waits count on the STK, so the clock's
 * ticker should run by then: without it each is a count of polls and lasts
 * longer than named. Interrupts are masked in fail_over() around a decision of a
 * few instructions, in the client's commit() around one load and one store, and
 * in the resource's pe_cycle(). With engines, init(), recover(), release() and
 * the vectors at a DMA block's two ends also change the count of working
 * channels, under the DMA's own guard.
 *
 * THE BLOCK IS A MACHINE OF SOFTWARE SEQUENCES, and it holds SCL low until each
 * is done (the manual's figures "transfer sequence"): EVT5, SB up - read STAR1,
 * write the address; EVT6, ADDR up - read STAR1, then STAR2; EVT8, TXE up -
 * write DATAR; EVT8_2, BTF up - the last byte is out, a STOP or a repeated
 * START; EVT7, RXNE up - read DATAR. A read has a procedure by its length: for
 * one byte ACK falls before ADDR is cleared and STOP is set right after; for two
 * POS is set beside ACK, ACK falls after ADDR, and the pair is read behind one
 * BTF; three or more run on RXNE until three remain and then on BTF, twice.
 *
 * THE EVENT VECTOR IS A TENURE'S: start() raises it and the end takes it down.
 * Its flags are levels, and the BTF a STOP was requested on stands until that
 * STOP is on the wire. Left on, that level re-entered the vector four times after
 * every write at 100 kHz (measured on the CH32V203). A DMA block runs with the
 * event vector down too, for the channel's own interrupt ends it.
 *
 * THE FIRST TWO BYTES OF A WRITE GO IN AT ADDR: one through the data register
 * into the empty shifter, one behind it. TXE is up within 47 cycles of the clear
 * and again of the first store (measured on the CH32V203), and already standing
 * at ADDR on the CH32V00x; it is polled for a few reads, and the buffer interrupt
 * takes a byte it does not come for. So a write of one or two bytes, or a
 * register index before a read, costs no interrupt for a byte.
 *
 * THE REPEATED START IS REQUESTED WHILE THE LAST WRITTEN BYTE IS SHIFTING, on the
 * TXE that says it went into the shifter; the block sends it when the byte ends.
 * This is not the manual's order, which waits for BTF, and the reason is a loss.
 * A CH32V303VCT6 with its two controllers on one bus, one of them the target,
 * LOST THE LAST WRITTEN BYTE of a write-then-read when the START was requested
 * after BTF: the target acknowledged it and never raised RXNE, at one to four
 * bytes and both speeds. The same was measured on a CH32V203C8T6 linked to
 * itself with the target polled by the loop, and not with the target on its own
 * vector, nor with a CH32V203C8T6 on another board as the target, even 20 us
 * past BTF. So it wants one core that serves both ends. No loss of the kind was
 * seen on the CH32V006 and the CH32X035, in the order used here.
 *
 * A REFUSED LAST BYTE IS CLOSED FROM THAT REPEATED START. Its NACK finds START
 * still pending. The block sends the START after the refused byte all the same,
 * and a write of CTLR1 that takes START back and sets STOP races it: won on the
 * CH32V203 with the core at 48 MHz and above, lost at 8 MHz, and on the CH32V006
 * won at 100 kHz and lost at 400. The loser is left controller of a held bus
 * with STOP standing (CTLR1 0x201; STAR2 MSL, BUSY and TRA), and the next tenure
 * never starts. So nothing is written at the NACK. The START is let out, and its
 * SB is answered with the address, the write bit and a STOP requested behind
 * them: a void write, after which the tenure reports i2c_nack_data. An arbitration
 * lost in that byte is closed the same way when its START still stands, and reports
 * i2c_arb_lost; this case has not been measured.
 *
 * BTF BEHIND A DMA CHANNEL PROVES NOTHING. BTF falls by a read of STAR1 and then
 * an access of DATAR, and a channel's store has no such read before it. Once a
 * channel has been late for a byte's end BTF stays up over the block's remaining
 * bytes, although their stores do let SCL go (measured on the CH32V00x, the
 * CH32V203 and the CH32X035). So a transmit block that completes with BTF up is
 * ended by watching TXE and then the condition itself (end_behind()).
 *
 * BTF STAYS DOWN BEHIND A PENDING START (measured, polled, on the CH32V203 and
 * the CH32V303; on the CH32V006 no such interrupt was seen), so the vector needs
 * nothing stored in DATAR to keep it quiet there.
 *
 * LAST'S NACK FOLLOWS THE CHANNEL: it lands on the byte after the one the channel
 * moved next to last. When a channel above holds this one off from the
 * second-last byte to past the last one's acknowledge, the last byte is
 * acknowledged and the target clocks out one more. The reply is exact, and a
 * target whose reads have an effect has lost a byte. That is a read of three or
 * more under `dma`; a read of two has its NACK set by POS before any byte moves.
 *
 * BUSY IS THE WIRE, and it can be left standing over an idle one, by a tenure
 * whose STOP the block did not see: 19.12.1's own case for SWRST. start() takes
 * that reset when BUSY stood for the whole of its bound and no read in that time
 * found a line low, and writes the configuration again. The reset takes CTLR2
 * with it on every part measured, and CTLR1 and CKCFGR too on the CH32V00x. With the lines moving it
 * answers i2c_bus_busy and with one low and still i2c_line_held, and with BUSY
 * down a line read low answers i2c_line_held too. A START is never set into a
 * bus that is not free: on the CH32V203 it waits for the STOP or for a tick of
 * the block's own, some 80 us, and on the CH32X035 it reaches SB with the line
 * still held, or stays pending.
 *
 * WHAT A FAMILY'S TABLE DECIDES (WchI2cV1Chip): the window of FREQ, whether there
 * is a rise-time register, which SMBus bits there are, whether a lot of the chip
 * may lack the block, whether two of its columns can belong to the probe or to
 * the USB, how a pad is pulled low by hand on a port without open drain, and
 * whether a clock's rate outside the window is refused where the pack is written.
 *
 * Each instance has two interrupt lines of its own on every part, so a line is
 * enabled by init() and disabled by release() with no count of users.
 *
 * A WORD ON WIDTH. The registers are sixteen bits wide a word apart and are
 * reached here as 32-bit words. This form of the driver has not run on silicon;
 * the measurements above were made on the same sequences with half-word accesses.
 *
 * Not covered: 10-bit addresses on the host's side; PEC as a shape of tenure; the
 * SMBus protocols above the bits; a wake on an address match, which these parts
 * do not offer.
 */

#pragma once

#include <stdint.h>

#include <concepts>
#include <optional>
#include <span>
#include <type_traits>

#include "kernel/borrowed.hpp"
#include "kernel/post.hpp"
#include "st/chip.hpp"
#include "util/clock.hpp"
#include "util/delay_rate.hpp"
#include "util/i2c_bus.hpp"
#include "util/placement.hpp"
#include "util/register.hpp"
#include "util/vector_need.hpp"
#include "wch/regs/i2c_v1.hpp"

namespace brio {

/// STAR1's and STAR2's flags by meaning.
struct WchI2cV1Flag {
    WchI2cV1Flag() = delete;
    using Star1 = WchI2cV1Regs::Star1;
    using Star2 = WchI2cV1Regs::Star2;
    static constexpr uint32_t started = Star1::sb;
    static constexpr uint32_t addressed = Star1::addr;
    static constexpr uint32_t byte_done = Star1::btf;
    static constexpr uint32_t header = Star1::add10;
    static constexpr uint32_t stopped = Star1::stopf;
    static constexpr uint32_t received = Star1::rxne;
    static constexpr uint32_t tx_empty = Star1::txe;
    static constexpr uint32_t bus_error = Star1::berr;
    static constexpr uint32_t arb_lost = Star1::arlo;
    static constexpr uint32_t nacked = Star1::af;
    static constexpr uint32_t overrun = Star1::ovr;
    static constexpr uint32_t pec_error = Star1::pecerr;
    /// The errors of every part, those of a part with the SMBus, and the flags
    /// the block alone lowers.
    static constexpr uint32_t errors = bus_error | arb_lost | nacked | overrun | pec_error;
    static constexpr uint32_t smbus_errors = Star1::timeout | Star1::smbalert;
    static constexpr uint32_t events = started | addressed | byte_done | header | stopped | received | tx_empty;
};

/// CTLR2's interrupt and DMA enables.
struct WchI2cV1Enable {
    WchI2cV1Enable() = delete;
    using Ctlr2 = WchI2cV1Regs::Ctlr2;
    static constexpr uint32_t error = Ctlr2::iterren;
    static constexpr uint32_t event = Ctlr2::itevten;
    static constexpr uint32_t buffer = Ctlr2::itbufen;
    static constexpr uint32_t dma = Ctlr2::dmaen;
    static constexpr uint32_t dma_last = Ctlr2::last;
};

/// The two modes of the chapter.
enum class WchI2cV1Speed : uint8_t { standard_100k = 0, fast_400k = 1 };
inline constexpr uint8_t wch_i2c_v1_speed_count = 2;

constexpr uint32_t wch_i2c_v1_speed_hz(WchI2cV1Speed s) {
    return s == WchI2cV1Speed::fast_400k ? 400'000UL : 100'000UL;
}
/// The longest rise the I2C specification allows a wire in each mode.
constexpr uint16_t wch_i2c_v1_default_rise_ns(WchI2cV1Speed s) {
    return s == WchI2cV1Speed::fast_400k ? 300u : 1000u;
}

/// Fast mode's shape of SCL: low to high 2, or 16 to 9 (DUTY).
enum class WchI2cV1Duty : uint8_t { ratio_2 = 0, ratio_16_9 = 1 };

/// One speed solved for one bus clock: FREQ, CKCFGR and, where the chip has the
/// register, RTR (0 where it has not).
struct WchI2cV1Timing {
    uint8_t freq_mhz = 0;
    uint8_t trise = 0;
    uint16_t ckcfgr = 0;
};

/// What a part allows a timing: the bus clocks FREQ may state, and whether there
/// is a rise-time register to fill.
struct WchI2cV1Limits {
    uint32_t min_hz;
    uint32_t max_hz;
    bool rise_time;
};

/**
 * The registers for `speed` over a bus clock of `pclk`, or nothing: a clock
 * outside the part's window, or a rise that RTR's six bits cannot hold. Standard
 * mode divides by 2 CCR, fast mode by 3 CCR, or by 25 CCR at 16 to 9; CCR is
 * rounded up, so the bus never runs faster than asked. (The manuals give no
 * formula for CCR; WCH's own library has this one, rounded down.) TRISE is the
 * rise in periods of the bus clock, plus one (19.12.9); `rise_ns` 0 is the mode's
 * own maximum.
 */
[[gnu::always_inline]] constexpr std::optional<WchI2cV1Timing> wch_i2c_v1_timing_for(const WchI2cV1Limits& limits, uint32_t pclk,
                                                              WchI2cV1Speed speed,
                                                              WchI2cV1Duty duty = WchI2cV1Duty::ratio_2,
                                                              uint16_t rise_ns = 0) {
    using Ckcfgr = WchI2cV1Regs::Ckcfgr;
    if (pclk < limits.min_hz || pclk > limits.max_hz) {
        return {};
    }
    const bool fast = speed == WchI2cV1Speed::fast_400k;
    const bool wide = fast && duty == WchI2cV1Duty::ratio_16_9;
    const uint32_t div = (!fast ? 2UL : wide ? 25UL : 3UL) * wch_i2c_v1_speed_hz(speed);
    uint32_t ccr = (pclk + div - 1UL) / div;
    if (!fast && ccr < 4UL) {
        ccr = 4UL;
    }
    if (ccr > Ckcfgr::ccr.mask) {
        return {};
    }
    const uint32_t mhz = pclk / 1'000'000UL;
    uint32_t trise = 0;
    if (limits.rise_time) {
        const uint32_t rise = rise_ns != 0u ? rise_ns : wch_i2c_v1_default_rise_ns(speed);
        trise = (rise * mhz) / 1000UL + 1UL;
        if (trise > WchI2cV1Regs::Rtr::trise.mask) {
            return {};
        }
    }
    const uint32_t word = ccr | (fast ? Ckcfgr::fs.mask : 0u) | (wide ? Ckcfgr::duty.mask : 0u);
    return WchI2cV1Timing{static_cast<uint8_t>(mhz), static_cast<uint8_t>(trise), static_cast<uint16_t>(word)};
}

/// The SCL a timing makes over a bus clock, the wire's edges apart; 0 for an
/// empty one.
constexpr uint32_t wch_i2c_v1_scl_hz(uint32_t pclk, WchI2cV1Timing t) {
    using Ckcfgr = WchI2cV1Regs::Ckcfgr;
    const uint32_t ccr = Ckcfgr::ccr.in(t.ckcfgr);
    if (ccr == 0u) {
        return 0;
    }
    if ((t.ckcfgr & Ckcfgr::fs) == 0u) {
        return pclk / (2UL * ccr);
    }
    return pclk / (((t.ckcfgr & Ckcfgr::duty) != 0u ? 25UL : 3UL) * ccr);
}

/// The addresses a client answers, unshifted: one of 7 bits, with a second one
/// beside it, or one of 10; and the general call.
struct WchI2cV1AddressConfig {
    uint16_t own = 0;
    bool ten_bit = false;
    std::optional<uint8_t> second{};
    bool general_call = false;
};
constexpr bool wch_i2c_v1_address_config_valid(const WchI2cV1AddressConfig& a) {
    if (a.ten_bit) {
        return a.own <= 0x3FFu && !a.second;   // OADDR2 matches 7-bit addresses alone (19.12.4)
    }
    return a.own <= 0x7Fu && (!a.second || *a.second <= 0x7Fu);
}

/// What the event and error vectors of a client answer, one a call.
enum class WchI2cV1ClientEvent : uint8_t {
    none,
    addressed,       ///< ADDR: a tenure opened on one of the own addresses
    byte_received,   ///< RXNE: take() it
    byte_wanted,     ///< TXE: give() the next
    stop,            ///< STOPF: a STOP after a write to this target - or after a START
                     ///< and a STOP with no clock between them, no tenure open
    nacked,          ///< AF: the host refused a byte this client gave - the end of a read
    error,           ///< BERR, ARLO or OVR
};

/// What a client is beyond its addresses. `no_stretch` gives up the clock
/// stretch, and with it the guarantee against OVR. `interrupts` false leaves the
/// enables and the two lines down for a polled client: the flags are the loop's.
struct WchI2cV1ClientOptions {
    bool no_stretch = false;
    bool interrupts = true;
};

/// The DMA channel of the tenure reported a transfer error, or its end could not
/// be proved behind a client that holds the clock (I2cDone, with util/i2c_bus.hpp's
/// codes).
inline constexpr uint8_t wch_i2c_v1_dma_fault = bus_engine_status + 4;

/**
 * A chip's table for this block (st/chip.hpp says what a table is): the common
 * part, and the members below. brio/ch32v00x/i2c.hpp, brio/ch32vx03/i2c.hpp and
 * brio/ch32x035/i2c.hpp each write one.
 */
template <typename C>
concept WchI2cV1Chip =
    StChip<C> && requires(bool on, uint32_t hz, uint8_t column, const typename C::I2cPins& pins) {
        /// The pads of a bus: `scl` and `sda`, of C::PinSel, and `remap`, the
        /// column of the AFIO they are.
        { pins.scl } -> std::convertible_to<typename C::PinSel>;
        { pins.sda } -> std::convertible_to<typename C::PinSel>;
        { pins.remap } -> std::convertible_to<uint8_t>;
        /// Are they a bus of this instance on this package?
        { C::template pins_valid<1>(pins) } -> std::same_as<bool>;
        /// Whether the part has the instance; its registers, its two interrupt
        /// lines, its bus clock's gate and its reset.
        { C::template present<1>() } -> std::same_as<bool>;
        { C::template regs<1>() } -> std::same_as<WchI2cV1Regs::Block<typename C::Word>&>;
        { C::template event_irq<1>() } -> std::same_as<typename C::Irq>;
        { C::template error_irq<1>() } -> std::same_as<typename C::Irq>;
        C::template bus_clock<1>(on);
        { C::template bus_clock<1>() } -> std::same_as<bool>;
        C::template reset<1>();
        /// The clock FREQ and CCR count, for a core rate.
        { C::template bus_hz_at<1>(hz) } -> std::same_as<uint32_t>;
        /// The AFIO's column (st_route()).
        { C::template route<1>(column) } -> std::same_as<bool>;
        /// The window of FREQ and the rise-time register (WchI2cV1Limits).
        { C::limits } -> std::convertible_to<WchI2cV1Limits>;
        /// Which SMBus bits there are: all of 19.12's, and ENARP.
        { C::has_smbus } -> std::convertible_to<bool>;
        { C::has_arp } -> std::convertible_to<bool>;
        /// A lot of this chip may lack the block, and says so nowhere: init()
        /// asks the block itself.
        { C::may_be_absent } -> std::convertible_to<bool>;
        /// Whether a host refuses, where the clock's pack is written, a rate at
        /// which no speed is legal. Where it does not, start() refuses there.
        { C::refuses_rate } -> std::convertible_to<bool>;
        /// The core's cycle counter, which counts up and restarts from zero.
        { C::cycles() } -> std::same_as<uint32_t>;
        /// Whether an engine sits on the channel this instance's request is wired
        /// to and moves bytes, and whether two are two channels.
        { C::template engine_carries<1, typename C::NoEngine, true>() } -> std::same_as<bool>;
        { C::template engines_distinct<typename C::NoEngine, typename C::NoEngine>() } -> std::same_as<bool>;
        /// And, over a pad, checked where a pad is named:
        ///     drive<sel>()       the pad is the instance's, open drain
        ///     let_go<sel>()      the pad is the program's, driven by nobody
        ///     pull_low<sel>()    the pad is the program's, driven low
        ///     column_free<pins>()  neither the probe nor another block holds it now
    };

/// The pads of a bus on chip C, by the family's own name for them.
template <typename C>
using WchI2cV1PinsOf = typename C::I2cPins;

/**
 * A family's I2c<n>: one instance's registers as verbs. Each does one thing and
 * keeps nothing; the tasks below decide. A program that calls them itself is on
 * its own: nothing here knows a tenure is running.
 */
template <WchI2cV1Chip C, uint8_t n>
struct WchI2cV1 {
    static_assert(C::template present<n>(),
                  "brio I2c: this part has no I2C instance of that number (the part's own table, parts/<part>.hpp)");

    WchI2cV1() = delete;

    using Chip = C;
    using Regs = WchI2cV1Regs;
    using Ctlr1 = Regs::Ctlr1;
    using Ctlr2 = Regs::Ctlr2;
    using Oaddr1 = Regs::Oaddr1;
    using Oaddr2 = Regs::Oaddr2;
    using Star2 = Regs::Star2;
    using Flag = WchI2cV1Flag;

    static constexpr uint8_t number = n;
    static constexpr WchI2cV1Limits limits = C::limits;
    /// The error flags this part has.
    static constexpr uint32_t errors = Flag::errors | (C::has_smbus ? Flag::smbus_errors : 0u);

    [[gnu::always_inline]] static auto& regs() { return C::template regs<n>(); }
    static constexpr typename C::Irq event_irq() { return C::template event_irq<n>(); }
    static constexpr typename C::Irq error_irq() { return C::template error_irq<n>(); }
    static volatile void* data_address() { return &regs().DATAR; }

    // ---- the gate, the reset, the pads' column -----------------------------------
    [[gnu::always_inline]] static void bus_clock(bool on) { C::template bus_clock<n>(on); }
    [[gnu::always_inline]] static bool bus_clock() { return C::template bus_clock<n>(); }
    static void reset() { C::template reset<n>(); }
    /// The clock FREQ and CCR count, of a program's clock.
    template <typename Clock>
    static constexpr uint32_t bus_hz(Clock clock) {
        return C::template bus_hz_at<n>(clock_hz(clock));
    }
    /// The column of the AFIO the instance speaks on; false for one it has not.
    static bool remap(uint8_t code) { return st_route<C, n>(code); }

    // ---- the timing ----------------------------------------------------------------
    /// The registers for a speed on this part, or nothing (wch_i2c_v1_timing_for()).
    static constexpr std::optional<WchI2cV1Timing> solve(uint32_t pclk, WchI2cV1Speed speed,
                                                         WchI2cV1Duty duty = WchI2cV1Duty::ratio_2,
                                                         uint16_t rise_ns = 0) {
        return wch_i2c_v1_timing_for(limits, pclk, speed, duty, rise_ns);
    }
    /// FREQ, CKCFGR and RTR, with PE cleared on the way in, as RTR asks (19.12.9),
    /// and left DOWN: enable() follows. (RTR, CKCFGR and FREQ all take a write with
    /// PE set, measured on the CH32V203C8T6.)
    static void timing(WchI2cV1Timing t) {
        auto& r = regs();
        r.CTLR1 = r.CTLR1 & ~Ctlr1::pe;
        r.CTLR2 = (r.CTLR2 & ~Ctlr2::freq) | Ctlr2::freq.of(t.freq_mhz);
        r.CKCFGR = t.ckcfgr;
        if constexpr (limits.rise_time) {
            r.RTR = t.trise;
        }
    }
    /// Whether the block holds what is written into it, for a chip whose lots may
    /// lack it: a value in CKCFGR and back. It opens the gate, leaves it open and
    /// leaves the block reset.
    static bool present()
        requires(C::may_be_absent)
    {
        constexpr uint16_t probe = Regs::Ckcfgr::fs | 0x0A5u;
        bus_clock(true);
        reset();
        regs().CKCFGR = probe;
        const bool held = holds_clock_word(probe);
        reset();
        return held;
    }
    [[gnu::always_inline]] static bool holds_clock_word(uint16_t word) {
        return static_cast<uint16_t>(regs().CKCFGR) == word;
    }

    // ---- the addresses a target answers ----------------------------------------------
    /// False, and nothing written, for a set the registers cannot hold.
    static bool addresses(const WchI2cV1AddressConfig& a) {
        if (!wch_i2c_v1_address_config_valid(a)) {
            return false;
        }
        auto& r = regs();
        r.OADDR1 = a.ten_bit ? Oaddr1::addmode | a.own : static_cast<uint32_t>(a.own) << 1;
        r.OADDR2 = a.second ? Oaddr2::endual | Oaddr2::add2.of(*a.second) : 0u;
        general_call(a.general_call);
        return true;
    }
    /// Is the block configured as a target: an own address, a second one or the
    /// general call? addresses() alone writes them and a reset clears them, so a
    /// host's block reads false. (A target whose one address is 0x00 reads false
    /// too.)
    static bool holds_target() {
        auto& r = regs();
        return r.OADDR1 != 0u || (r.OADDR2 & Oaddr2::endual) != 0u || (r.CTLR1 & Ctlr1::engc) != 0u;
    }

    // ---- CTLR1 -----------------------------------------------------------------------
    static void enable() { ctlr1(Ctlr1::pe, true); }
    static void disable() { ctlr1(Ctlr1::pe, false); }
    static bool enabled() { return (regs().CTLR1 & Ctlr1::pe) != 0u; }
    /// What PE clear takes down with the flags and a setting wants back: ACK, and
    /// ALERT where the part has it (19.12.1).
    static constexpr uint32_t pe_settings = Ctlr1::ack | (C::has_smbus ? Ctlr1::alert.mask : 0u);
    /// PE down and up: the state machine, the flags and a byte waiting in DATAR
    /// are gone; the addresses, the timing and `pe_settings` stay.
    static void pe_cycle() {
        auto& r = regs();
        typename C::Guard guard;
        const uint32_t was = r.CTLR1;
        const uint32_t down =
            was & ~(Ctlr1::pe | Ctlr1::start | Ctlr1::stop | Ctlr1::pos | Ctlr1::pec | pe_settings);
        r.CTLR1 = down;
        r.CTLR1 = down | Ctlr1::pe;
        r.CTLR1 = down | Ctlr1::pe | (was & pe_settings);
    }
    /// SWRST up and down (19.12.1). It takes the configuration with it.
    static void software_reset() {
        auto& r = regs();
        r.CTLR1 = r.CTLR1 | Ctlr1::swrst;
        r.CTLR1 = r.CTLR1 & ~Ctlr1::swrst;
    }
    [[gnu::always_inline]] static void start() { ctlr1(Ctlr1::start, true); }
    [[gnu::always_inline]] static bool starting() { return (regs().CTLR1 & Ctlr1::start) != 0u; }
    [[gnu::always_inline]] static void stop() { ctlr1(Ctlr1::stop, true); }
    /// The STOP is requested and not yet on the wire.
    [[gnu::always_inline]] static bool stopping() { return (regs().CTLR1 & Ctlr1::stop) != 0u; }
    [[gnu::always_inline]] static void ack(bool on) { ctlr1(Ctlr1::ack, on); }
    /// ACK and PEC speak of the byte after the one being received.
    [[gnu::always_inline]] static void pos(bool on) { ctlr1(Ctlr1::pos, on); }
    static void general_call(bool on) { ctlr1(Ctlr1::engc, on); }
    static void no_stretch(bool on) { ctlr1(Ctlr1::nostretch, on); }
    static void pec(bool on) { ctlr1(Ctlr1::enpec, on); }
    static void pec_next(bool on) { ctlr1(Ctlr1::pec, on); }
    /// The SMBus bits, on a part that has them. ENARP is the CH32X035's too.
    static void smbus(bool on, bool host_type = false)
        requires(C::has_smbus)
    {
        auto& r = regs();
        r.CTLR1 = (r.CTLR1 & ~(Ctlr1::smbus | Ctlr1::smbtype)) | (on ? Ctlr1::smbus.mask : 0u) |
                  (host_type ? Ctlr1::smbtype.mask : 0u);
    }
    static void alert(bool on)
        requires(C::has_smbus)
    {
        ctlr1(Ctlr1::alert, on);
    }
    static void arp(bool on)
        requires(C::has_arp)
    {
        ctlr1(Ctlr1::enarp, on);
    }

    // ---- CTLR2 -----------------------------------------------------------------------
    /// DMAEN, and LAST beside it: the channel's end is the read's.
    static void dma(bool on, bool last = false) {
        auto& r = regs();
        r.CTLR2 = (r.CTLR2 & ~(Ctlr2::dmaen | Ctlr2::last)) | (on ? Ctlr2::dmaen.mask : 0u) |
                  (last ? Ctlr2::last.mask : 0u);
    }
    /// Raise the enables of `set` and lower those of `clear`, of WchI2cV1Enable.
    static void interrupts(uint32_t set, uint32_t clear) {
        auto& r = regs();
        r.CTLR2 = (r.CTLR2 & ~clear) | set;
    }
    static void event_interrupt(bool on) { ctlr2(Ctlr2::itevten, on); }
    static void buffer_interrupt(bool on) { ctlr2(Ctlr2::itbufen, on); }
    static void error_interrupt(bool on) { ctlr2(Ctlr2::iterren, on); }
    /// The whole register in one store: FREQ and WchI2cV1Enable's bits.
    [[gnu::always_inline]] static void control2(uint8_t freq_mhz, uint32_t enables) {
        regs().CTLR2 = freq_mhz | enables;
    }

    // ---- the data and the flags ------------------------------------------------------
    [[gnu::always_inline]] static void data(uint8_t v) { regs().DATAR = v; }
    [[gnu::always_inline]] static uint8_t data() { return static_cast<uint8_t>(regs().DATAR); }
    [[gnu::always_inline]] static uint32_t status1() { return regs().STAR1; }
    [[gnu::always_inline]] static uint32_t status2() { return regs().STAR2; }
    [[gnu::always_inline]] static bool flag(uint32_t mask) { return (regs().STAR1 & mask) != 0u; }
    [[gnu::always_inline]] static bool busy() { return (regs().STAR2 & Star2::busy) != 0u; }
    static bool host() { return (regs().STAR2 & Star2::msl) != 0u; }
    static bool transmitting() { return (regs().STAR2 & Star2::tra) != 0u; }
    static bool second_address_matched() { return (regs().STAR2 & Star2::dualf) != 0u; }
    static bool general_call_matched() { return (regs().STAR2 & Star2::gencall) != 0u; }
    static bool smbus_host_matched()
        requires(C::has_smbus)
    {
        return (regs().STAR2 & Star2::smbhost) != 0u;
    }
    static bool smbus_default_matched()
        requires(C::has_smbus)
    {
        return (regs().STAR2 & Star2::smbdefault) != 0u;
    }
    static uint8_t pec_value() { return static_cast<uint8_t>(Star2::pec.in(regs().STAR2)); }

    /// EVT6 and EVT1: STAR1, then STAR2, whose word is the answer.
    [[gnu::always_inline]] static uint32_t clear_addr() {
        touch(regs().STAR1);
        return regs().STAR2;
    }
    /// EVT4: STAR1, then a write of CTLR1. Not while START or STOP stands.
    static void clear_stopf() {
        auto& r = regs();
        touch(r.STAR1);
        r.CTLR1 = static_cast<uint32_t>(r.CTLR1);
    }
    /// The error flags of `mask` cleared, the others left. The event flags are
    /// written as ones: the register's table calls ADDR writable (19.12.6).
    static void clear_errors(uint32_t mask) { regs().STAR1 = (Flag::events | errors) & ~mask; }

private:
    [[gnu::always_inline]] static void ctlr1(uint32_t bit, bool on) {
        auto& r = regs();
        r.CTLR1 = on ? r.CTLR1 | bit : r.CTLR1 & ~bit;
    }
    static void ctlr2(uint32_t bit, bool on) { interrupts(on ? bit : 0u, on ? 0u : bit); }
};

/**
 * What a host asks of its two wires, apart from the host because it does not
 * depend on the engines: a program with two host types on one instance has one
 * copy of it.
 */
template <WchI2cV1Chip C, uint8_t n, WchI2cV1PinsOf<C> pins>
struct WchI2cV1Wire {
    WchI2cV1Wire() = delete;

    using S = WchI2cV1<C, n>;
    using SclPin = typename C::template Pad<pins.scl>;
    using SdaPin = typename C::template Pad<pins.sda>;

    /// The two lines as bits of one word, whoever drives them: the port's input
    /// register masked to the two pads when they share a port, one load; else SCL
    /// in bit 0 and SDA in bit 1.
    static constexpr bool one_load = pins.scl.port == pins.sda.port && requires { SclPin::P::in(); };
    static constexpr uint32_t both_high = [] {
        if constexpr (one_load) {
            return static_cast<uint32_t>(SclPin::mask | SdaPin::mask);
        } else {
            return uint32_t{3};
        }
    }();
    [[gnu::always_inline]] static uint32_t lines() {
        if constexpr (one_load) {
            return SclPin::P::in() & both_high;
        } else {
            return (SclPin::read() ? 1u : 0u) | (SdaPin::read() ? 2u : 0u);
        }
    }

    /**
     * Poll `pred` for `cycles` of the core at least; true as soon as it holds. Each
     * turn adds what the cycle counter moved since the last, and where the counter
     * started again what it counted since: a commit of the ticker, a crystal's
     * failure among them, credits nothing that did not run. A gap of a whole
     * period between two turns is lost from the sum and the wait ends later. The
     * turns are counted too, at the least a turn can cost, and end the wait where
     * the counter stands still.
     */
    template <typename Pred>
    [[gnu::noinline, gnu::cold, gnu::flatten]] static bool poll(Pred pred, uint32_t cycles) {
        uint32_t last = C::cycles();
        uint32_t elapsed = 0;
        uint32_t turns = 0;
        while (elapsed < cycles && turns < cycles) {
            if (pred()) {
                return true;
            }
            turns += C::poll_turn_cycles;
            const uint32_t now = C::cycles();
            elapsed += now >= last ? now - last : now;
            last = now;
        }
        return pred();
    }

    static constexpr uint8_t stood_idle = 0xFF;
    /**
     * A bus found busy, or with a line low: who holds it? BUSY rises on a low line
     * as well as on a START, so it cannot say, and the lines over `cycles` can.
     * i2c_ok when BUSY fell with both high; i2c_bus_busy when they moved, another
     * controller's tenure, whose SCL moves far inside the bound; i2c_line_held when
     * one stood low; stood_idle when BUSY stood and neither was ever seen low. A
     * low phase shorter than a turn can fall between two looks; the bound spans
     * many turns and a tenure many low phases.
     */
    [[gnu::noinline, gnu::cold]] static uint8_t judge(uint32_t cycles) {
        const uint32_t first = lines();
        bool moved = false;
        const bool freed = poll(
            [first, &moved] {
                if (!S::busy()) {
                    return true;
                }
                if (lines() != first) {
                    moved = true;
                }
                return false;
            },
            cycles);
        if (freed) {
            return lines() == both_high ? i2c_ok : i2c_line_held;
        }
        if (moved) {
            return i2c_bus_busy;
        }
        return first == both_high ? stood_idle : i2c_line_held;
    }

    static constexpr uint32_t half_bit_us = 5;
    /// The wire by hand, both pads already let go: up to nine pulses of SCL until
    /// SDA reads high, then SDA low and high again with SCL high, which is a STOP
    /// and gives a target no further clock to answer. The answer is unstick()'s.
    static uint8_t free_wire(DelayBound wait) {
        const auto half_bit = [wait] { return wait(half_bit_us, true); };
        if (!half_bit()) {
            return i2c_unstick_untimed;
        }
        if (!SclPin::read()) {
            return i2c_unstick_clock_held;   // no pulse of ours can move it
        }
        if (SdaPin::read()) {
            return 0u;
        }
        uint8_t released_at = 0;
        for (uint8_t pulses = 1; pulses <= 9u && released_at == 0u; ++pulses) {
            C::template pull_low<pins.scl>();
            const bool low = half_bit();
            C::template let_go<pins.scl>();
            if (!low || !half_bit()) {
                return i2c_unstick_untimed;
            }
            if (!SclPin::read()) {
                return i2c_unstick_clock_held;
            }
            if (SdaPin::read()) {
                released_at = pulses;
            }
        }
        C::template pull_low<pins.sda>();
        const bool timed = half_bit() && half_bit();
        const bool held = !SclPin::read();
        C::template let_go<pins.sda>();
        if (!timed) {
            return i2c_unstick_untimed;
        }
        if (held) {
            return i2c_unstick_clock_held;
        }
        if (!half_bit()) {
            return i2c_unstick_untimed;
        }
        return SdaPin::read() ? released_at : i2c_unstick_short;
    }
};

/**
 * A family's I2cHost<n, pins, TxEngine, RxEngine>: the engine I2cBus
 * (util/i2c_bus.hpp) drives. One Request is one bus tenure: START, the address,
 * tx_len bytes written, then, if rx_len is not zero, a repeated START, the
 * address with the read bit and rx_len bytes taken with the last one refused,
 * then STOP. Both lengths zero is the PROBE, the acknowledge on the address the
 * answer.
 *
 * A TENURE IS COMPLETE WHEN ITS STOP IS REQUESTED, about a bit before the
 * condition is on the wire: a program that needs the STOP out, to gate a clock or
 * to sleep, reads Resource::stopping().
 *
 * THE PROGRAM NAMES THE MECHANISM of every Request (Request::engine).
 * `interrupt`, the default, runs both phases on the event vector at any length,
 * one interrupt a byte past a write's first two. `dma` puts every phase with a
 * length on the two engine slots, one byte included, and is answered i2c_rejected,
 * nothing on the wire, by a host that has none. The address, the repeated START
 * and the end stay the event vector's. A read's last byte is refused by CTLR2.LAST
 * from three bytes on, by POS at two and by ACK at one, set before the byte moves
 * as the vector's own procedures have it. Name both engines or neither: a
 * write-then-read tenure needs both directions.
 *
 * Both engines arm at the level of a channel that only slows when starved
 * (docs/design/dma.md): a byte not given or not taken leaves BTF up and SCL low
 * until DATAR is served, so a late channel stretches the bus. A launch the engine
 * refuses, a run that crosses 64 KB on the CH32V303's DMA1, leaves that phase to
 * the event vector.
 *
 * A channel that never serves is answered by the arbiter's timeout and recover()
 * alone: no flag tells it from one that a channel above holds off.
 *
 * `Placement` says where the event vector's body lives (util/placement.hpp).
 */
template <WchI2cV1Chip C, uint8_t n, WchI2cV1PinsOf<C> pins, typename TxEngine = typename C::NoEngine,
          typename RxEngine = typename C::NoEngine, typename Placement = InFlash>
class WchI2cV1Host {
    using S = WchI2cV1<C, n>;
    using Wire = WchI2cV1Wire<C, n, pins>;
    using Flag = WchI2cV1Flag;
    using Enable = WchI2cV1Enable;
    using Ctlr1 = WchI2cV1Regs::Ctlr1;

    static_assert(HotPlacement<Placement, typename C::Platform>,
                  "brio I2cHost: the placement is util/placement.hpp's InFlash (the default) or InRam");
    static_assert(sizeof(TxEngine) > 0 && sizeof(RxEngine) > 0,
                  "the engine slots must name a complete type: a DmaTxEngine / DmaRxEngine from the family's "
                  "dma.hpp, or NoDmaEngine (the default)");
    static_assert(TxEngine::present == RxEngine::present,
                  "brio I2cHost: name both DMA engines or neither - a write-then-read tenure needs both directions "
                  "inside one tenure");
    static_assert(C::template engines_distinct<TxEngine, RxEngine>(),
                  "brio I2cHost: the two engines must ride two different DMA channels");
    static_assert(C::template engine_carries<n, TxEngine, true>() && C::template engine_carries<n, RxEngine, false>(),
                  "brio I2cHost: on these chips the channel IS the request - I2C1 transmits on DMA channel 6 and "
                  "receives on 7, I2C2 on 4 and 5 - and DATAR's data is a byte");
    static_assert(C::template engine_claimed<TxEngine, DmaOwner<DmaPeriph::i2c, n, DmaSignal::tx>>());
    static_assert(C::template engine_claimed<RxEngine, DmaOwner<DmaPeriph::i2c, n, DmaSignal::rx>>());
    static_assert(C::template pins_valid<n>(pins),
                  "brio I2cHost: these pads are not a bus on this part - SCL and SDA must both be named, distinct, of "
                  "one column the instance has, and brought out by the package");

    using SclPin = typename Wire::SclPin;
    using SdaPin = typename Wire::SdaPin;

public:
    WchI2cV1Host() = delete;

    using Resource = S;
    /// On a wire another controller shares, a START may be parked until only the
    /// arbiter's timeout can end it (util/i2c_bus.hpp's OnSharedWire): one taken
    /// between start()'s look at BUSY and CTLR1.START goes out after that tenure's
    /// STOP, or never.
    static constexpr bool shared_wire_needs_timeout = true;
    static constexpr WchI2cV1PinsOf<C> pin_pads = pins;
    /// Are DMA engines bound? A Request naming I2cEngine::dma on a host where this
    /// is false is answered i2c_rejected.
    static constexpr bool has_dma = TxEngine::present;
    static constexpr bool has_engines = has_dma;

    struct Request {
        /// The 7-bit address, unshifted, 0x08 to 0x77 (i2c_address_in_range());
        /// any other is answered i2c_rejected with nothing on the wire.
        uint8_t addr;
        /// The bytes written after START, lent until the reply; may be null when
        /// tx_len is 0.
        Borrowed<const uint8_t, Lease::reply> tx;
        uint8_t tx_len;
        /// Where the bytes read land, lent until the reply.
        Borrowed<uint8_t, Lease::reply> rx;
        uint8_t rx_len;
        ReplyTo<I2cDone> reply;
        WchI2cV1Speed speed = WchI2cV1Speed::standard_100k;
        /// Who moves the data (above). In the padding after `speed`.
        I2cEngine engine = I2cEngine::interrupt;
    };
    static_assert(std::is_trivially_copyable_v<Request>);

    // ---- lifecycle ------------------------------------------------------------------

    /**
     * Bring the instance up as a bus's controller, both speeds solved for `clock`;
     * `duty` is fast mode's shape. False, and the bus clock's gate closed again,
     * when not even standard mode is legal (a bus clock outside the part's window),
     * for a column the instance has not or that the probe or the USB holds now, and
     * for a chip whose lot has no I2C. The program's main context, once, after the
     * clock task's init() - the rate is the one the clock type claims - and before
     * the first request. Waits for nothing but the RCC's reset pulse.
     */
    template <typename Clock>
    static bool init(Clock clock, WchI2cV1Duty duty = WchI2cV1Duty::ratio_2) {
        return bring_up(clock, duty, 0);
    }
    /// The same over a wire whose SCL rises in `rise_ns`, for a chip with a
    /// rise-time register: the block's set-up and hold times are made from it
    /// (19.12.9). 0 is each mode's own maximum. A rise RTR cannot hold is refused.
    template <typename Clock>
    static bool init(Clock clock, WchI2cV1Duty duty, uint16_t rise_ns)
        requires(S::limits.rise_time)
    {
        return bring_up(clock, duty, rise_ns);
    }

    /// The ClockUser verbs (util/clock.hpp), for a host a DynamicClock lists. A
    /// host that does not hold the block - never brought up, released, or the
    /// instance an I2cClient's now - is not running: prepare() answers ready, and
    /// commit() and fail_over() touch neither the block nor a figure.
    ///
    /// Whether the rate has a legal FREQ, where the family refuses one that has not
    /// (C::refuses_rate); elsewhere every rate is served and start() refuses the
    /// speeds it cannot make.
    static constexpr bool serves(uint32_t hz) {
        const uint32_t bus = C::template bus_hz_at<n>(hz);
        return !C::refuses_rate || (bus >= S::limits.min_hz && bus <= S::limits.max_hz);
    }
    /// Busy while a tenure is in flight and while the STOP it asked for is still to
    /// leave, which commit()'s PE cycle would cut; never waiting.
    static ClockReady prepare(uint32_t) {
        return holds_block() && (busy() || S::stopping()) ? ClockReady::busy : ClockReady::ready;
    }
    /// The core has reached `hz`: both speeds solved again and the one in force
    /// written. The bus must be idle (prepare()'s ready). At a rate with no legal
    /// value the registers keep the old one and speed_ok() answers false.
    static void commit(uint32_t hz) {
        if (!holds_block()) {
            return;
        }
        solve(hz);
        if (S::enabled() && speed_ok(applied_)) {
            S::timing(table_[static_cast<uint8_t>(applied_)]);
            S::enable();
        }
    }
    /// The forced commit after a crystal's failure: a tenure in flight is claimed
    /// under the mask, its state set idle, so that a completion racing the claim ends
    /// nothing; then recover() puts it away and clock_lost() owes its requester one
    /// answer, clock_lost_status. A STOP a finished tenure asked for is given its time
    /// to leave. Main context.
    static bool fail_over(uint32_t hz) {
        if (!holds_block()) {
            return true;
        }
        bool cut = false;
        {
            typename C::Guard guard;
            cut = busy();
            if (cut) {
                t_.phase = Phase::idle;
            }
        }
        clock_lost_ = clock_lost_ || cut;
        if (cut || !stop_leaves()) {
            (void)recover();
        }
        commit(hz);
        return true;
    }
    /// True once after fail_over() ended a tenure: the program then posts
    /// TransferDone{clock_lost_status} to the bus that waits for it.
    static bool clock_lost() {
        const bool lost = clock_lost_;
        clock_lost_ = false;
        return lost;
    }

    /// Can the clock in force make this speed?
    static bool speed_ok(WchI2cV1Speed s) { return valid_[static_cast<uint8_t>(s)]; }
    static WchI2cV1Timing timing_of(WchI2cV1Speed s) { return table_[static_cast<uint8_t>(s)]; }
    static uint32_t scl_hz(WchI2cV1Speed s) { return wch_i2c_v1_scl_hz(bus_hz_, table_[static_cast<uint8_t>(s)]); }
    /// The bus clock the timings were solved for.
    static uint32_t reference_hz() { return bus_hz_; }

    // ---- the engine contract (util/bus_master.hpp) ------------------------------------

    /**
     * Start one tenure. False: it runs, and a vector completes it. True: it is
     * answered here, status() holding the code and nothing written: i2c_rejected (a
     * speed this clock cannot make, an address outside 0x08 to 0x77, `dma` with no
     * engines), i2c_timeout (the last tenure's STOP cannot leave, a target holding
     * SCL), i2c_bus_busy or i2c_line_held (the wire is not free,
     * WchI2cV1Wire::judge()).
     */
    static bool start(const Request& r) {
        if (!speed_ok(r.speed) || !i2c_address_in_range(r.addr) || (!has_dma && r.engine == I2cEngine::dma)) {
            return answer(i2c_rejected);
        }
        t_.addr = r.addr;
        t_.tx = r.tx.get();
        t_.tx_left = r.tx_len;
        t_.rx = r.rx.get();
        t_.rx_len = r.rx_len;
        t_.rx_left = r.rx_len;
        if constexpr (has_dma) {
            t_.dma = r.engine == I2cEngine::dma;
        }
        t_.status = i2c_ok;
        // STOP stands in CTLR1 until the condition is on the wire, a bit or so after
        // the completion, longer under a target that stretches, and CTLR1 is not
        // written while it does. No event marks a controller's own STOP leaving, so
        // it is waited for, with a bound.
        if (!stop_leaves()) {
            return answer(i2c_timeout);
        }
        // What stands between tenures would enter the vector as soon as its enable is
        // up, before the START. An ADDR of the target's half goes by this read of STAR1
        // and the read of STAR2 in busy().
        if ((S::status1() & leftovers) != 0u) [[unlikely]] {
            clear_leftovers();
        }
        if (S::busy() || !lines_high()) [[unlikely]] {
            const uint8_t wire = wait_bus_free();
            if (wire != i2c_ok) {
                return answer(wire);
            }
        }
        if (r.speed != applied_) {
            applied_ = r.speed;
            S::timing(table_[static_cast<uint8_t>(r.speed)]);
            S::enable();
        }
        // START before the phase: an error another controller's tenure raises around
        // here finds no tenure in flight, or this one's START still standing, and ends
        // nothing (error_isr()). The event vector last, so SB finds its phase.
        auto& reg = S::regs();
        reg.CTLR1 = (reg.CTLR1 & ~(Ctlr1::ack | Ctlr1::pos)) | Ctlr1::start;
        t_.phase = (r.tx_len == 0u && r.rx_len != 0u) ? Phase::start_rx : Phase::start_tx;
        S::control2(t_.freq, idle_enables | Enable::event);
        return false;
    }

    /// How many times start() has reset a BUSY standing over an idle wire.
    static uint16_t unwedges() { return unwedged_; }
    /// Both lines read high at their pads, whoever drives them. Any context.
    static bool lines_high() { return Wire::lines() == Wire::both_high; }
    /// The last tenure's answer, for TransferDone.
    static uint8_t status() { return t_.status; }
    /// Is a tenure in flight? What a program asks before it sleeps.
    static bool busy() { return t_.phase != Phase::idle; }

    /**
     * The EVENT vector's body. True when the tenure just ended. It masks nothing and
     * waits only where it polls TXE for a few reads (first_bytes()) and where a read
     * of two or more takes its last byte (receive_step()).
     *
     * An address phase that finds no ADDR goes to unserved(), so that a flag no
     * phase serves ends the tenure instead of entering the vector for ever.
     */
    [[gnu::always_inline]] static bool isr() {
        return Hot<Placement>::run([] { return event_entry(); });
    }

    /// The ERROR vector's body. Every error from the tenure's START on ends it with
    /// its code, a NACK that of the address or of a byte by the phase it lands in. True
    /// when the tenure just ended. It waits for nothing and masks nothing.
    [[gnu::always_inline]] static bool error_isr() {
        const uint32_t errs = S::status1() & S::errors;
        if (errs == 0u) {
            return false;
        }
        S::clear_errors(errs);
        if (t_.phase == Phase::idle) {
            return false;
        }
        if ((t_.phase == Phase::start_tx || t_.phase == Phase::start_rx) && S::starting()) {
            return false;   // another controller's: this tenure has not begun, and its START waits
        }
        const bool nacked = (errs & Flag::nacked) != 0u;
        const bool lost = !nacked && (errs & Flag::arb_lost) != 0u;
        uint8_t st = nacked ? i2c_nack_data : lost ? i2c_arb_lost : i2c_bus_error;
        if ((t_.phase == Phase::restart || t_.phase == Phase::refused) && (!lost || S::starting())) {
            // Behind the last written byte the repeated START is asked for already:
            // nothing is written here, and that START's SB closes the tenure. A lost
            // arbitration leaves it standing until the bus is free.
            t_.status = st;
            t_.phase = Phase::refused;
            return false;
        }
        if (t_.phase == Phase::closing) {
            return finish(t_.status);   // the void write's address refused too; its STOP is asked for
        }
        if (nacked && (t_.phase == Phase::addr_tx || t_.phase == Phase::addr_rx)) {
            st = i2c_nack_addr;
        }
        // 19.5.1, 19.5.2: after a refusal or a bus error the STOP is a controller's to
        // ask for. A lost arbitration lets the wires go by itself (19.5.3), and a time-out
        // of the SMBus asks for the STOP by itself (19.12.6). In a read ACK falls first: the
        // byte in flight is refused, and the STOP finds SDA let go. One whose acknowledge
        // has gone out leaves it to the target. A read of one has its STOP asked for.
        if (!S::stopping()) {
            S::ack(false);
            if (!lost && (!C::has_smbus || (errs & WchI2cV1Regs::Star1::timeout) == 0u)) {
                S::stop();
            }
        }
        put_engines_away();
        return finish(st);
    }

    /**
     * The two channels' body: call it from BOTH vectors. A receive block's end ends
     * the read. A transmit block's end drops DMAEN and gives the rest to the event
     * vector: BTF for a plain write; for a read to follow, the TXE that says the last
     * byte is in the shifter. A transfer error ends the tenure with
     * wch_i2c_v1_dma_fault. True when the tenure just ended. It waits only in
     * end_behind() and in dma_fault().
     */
    [[gnu::always_inline]] static bool dma_isr() {
        if constexpr (has_dma) {
            const uint32_t word = RxEngine::block_flags();
            const uint8_t tx = TxEngine::service(word);
            const uint8_t rx = RxEngine::service(word);
            if (((tx & TxEngine::flag_error) | (rx & RxEngine::flag_error)) != 0u && t_.phase != Phase::idle) {
                return dma_fault();
            }
            if ((tx & TxEngine::flag_complete) != 0u && t_.phase == Phase::tx_dma) {
                (void)TxEngine::complete();
                t_.tx_left = 0;
                t_.phase = Phase::tx;
                if (S::flag(Flag::byte_done)) {
                    return end_behind();
                }
                S::control2(t_.freq, idle_enables | Enable::event | (t_.rx_len != 0u ? Enable::buffer : 0u));
            }
            if ((rx & RxEngine::flag_complete) != 0u && t_.phase == Phase::rx_dma) {
                RxEngine::complete();
                if (t_.rx_len != 1u) {   // a read of one asked for its STOP at ADDR
                    // ACK down in the same store: with it up between tenures the block
                    // answers another controller's general call, OADDR1 at zero having
                    // no enable, and holds SCL at its ADDR.
                    auto& reg = S::regs();
                    reg.CTLR1 = (reg.CTLR1 & ~Ctlr1::ack) | Ctlr1::stop;
                }
                return finish(i2c_ok);
            }
        }
        return false;
    }

    // ---- recovery -------------------------------------------------------------------

    /**
     * Free the WIRE: a target left in the middle of a byte is clocked by hand until it
     * lets SDA go, up to nine pulses, and given a STOP. The pads are the program's for
     * that time, some 100 us at most of busy waiting, with the block's interrupts off.
     * The answer is the pulses it took, 0 for a wire that was not held, or a code of
     * util/i2c_bus.hpp: i2c_unstick_clock_held when SCL read low, i2c_unstick_short
     * when SDA still reads low after it all, i2c_unstick_untimed when the clock cannot
     * time a half bit, asked before anything moves. Main context, no tenure in
     * flight.
     */
    static uint8_t unstick() {
        if (!wait_(Wire::half_bit_us, false)) {
            return i2c_unstick_untimed;
        }
        S::control2(t_.freq, 0u);
        C::template let_go<pins.scl>();
        C::template let_go<pins.sda>();
        const uint8_t answer = Wire::free_wire(wait_);
        C::template drive<pins.scl>();
        C::template drive<pins.sda>();
        // The block watched it all: an error, and the STOPF a STOP raises in a block
        // that was not addressed (measured on the CH32V00x and the CH32X035).
        S::clear_errors(S::errors);
        if (S::flag(Flag::stopped)) {
            S::clear_stopf();
        }
        S::control2(t_.freq, idle_enables);
        return answer;
    }

    /// Put the BLOCK back where start() is legal, dropping a tenure in flight without
    /// an answer: the arbiter's verb for one that never answered. The wire stays the
    /// program's (unstick()). Always true. Main context.
    static bool recover() {
        t_.phase = Phase::idle;   // first: a vector that comes in between finds no tenure
        S::control2(t_.freq, 0u);
        engines_back();
        configure();
        return true;
    }

    /// Everything given back: the lines, the channels, the block with its gate, the
    /// pads. It first waits, bounded, for the last tenure's STOP to reach the wire:
    /// pads given back before let SDA and SCL rise together, which is no STOP. When
    /// the bound runs out that STOP never goes out, and nothing says so. Main context.
    static void release() {
        const bool open = S::bus_clock();
        if (open) {
            (void)stop_leaves();
        }
        t_.phase = Phase::idle;
        engines_back();
        C::Interrupts::disable(S::event_irq());
        C::Interrupts::disable(S::error_irq());
        if (open) {
            // A request DMAEN raised outlives DMAEN and PE (measured on the CH32V203),
            // so the block goes back by its reset, which takes the request down too.
            S::reset();
            S::bus_clock(false);
        }
        SclPin::release();
        SdaPin::release();
    }

private:
    /// `restart`: the repeated START asked for behind the last written byte, SB not
    /// yet seen, the phase in which a NACK is that byte's. `refused`: that NACK, or
    /// another error, taken into status(), the START still to come. `closing`: the
    /// void write that ends such a tenure, its address out and its STOP asked for.
    enum class Phase : uint8_t {
        idle, start_tx, start_rx, restart, refused, closing, addr_tx, addr_rx, tx, tx_dma, rx, rx_dma,
    };

    /// What CTLR2 holds between tenures besides FREQ.
    static constexpr uint32_t idle_enables = Enable::error;
    /// How many reads of STAR1 the ADDR entry waits for TXE before it leaves the byte
    /// to the buffer interrupt: several times the 47 cycles measured.
    static constexpr uint8_t txe_polls = 16;
    /// The bounds of start()'s two waits. A STOP takes a bit; what holds it longer is
    /// a target that stretches while it digests a write, and 5 ms is a fifth of what
    /// SMBus allows one. Our own STOP takes a moment to be seen in BUSY; 100 us is
    /// also twice SMBus's ceiling on SCL's high phase, so a tenure another
    /// controller clocks shows a low line inside it.
    static constexpr uint16_t stop_drain_us = 5'000;
    static constexpr uint16_t bus_free_us = 100;
    /// The longest bit, for dma_fault()'s wait inside a vector. Standard mode's is 10 us,
    /// up to a twentieth longer where CCR is rounded up (CCR is 20 at the least, at
    /// 4 MHz), 1 us for the rise of SCL (19.12.9's maximum) and a few clocks of the
    /// block: under 13 us. A target that stretches inside that one bit outlasts it.
    static constexpr uint16_t longest_bit_us = 15;

    static bool holds_block() { return S::bus_clock() && !S::holds_target(); }

    template <typename Clock>
    static bool bring_up(Clock clock, WchI2cV1Duty duty, [[maybe_unused]] uint16_t rise_ns) {
        static_assert(clock_follows<Clock, WchI2cV1Host>(),
                      "this I2cHost is initialized with a DynamicClock that does not list it among its Users: its "
                      "timing table would go stale on a clock change");
        if (!C::template column_free<pins>()) {
            return false;
        }
        wait_ = C::template delay_bound<Clock>;      // unstick()'s half bits, on this clock's own record
        fall_per_us_ = delay_fall_per_us<Clock>();   // the other bounds' floor through a crystal's fall
        C::Interrupts::disable(S::event_irq());
        C::Interrupts::disable(S::error_irq());
        duty_ = duty;
        if constexpr (S::limits.rise_time) {
            rise_ns_ = rise_ns;
        }
        S::bus_clock(true);
        S::reset();
        t_.phase = Phase::idle;
        t_.status = i2c_ok;
        applied_ = WchI2cV1Speed::standard_100k;
        solve(clock_hz(clock));
        if (!valid_[0]) {
            S::bus_clock(false);
            return false;
        }
        S::timing(table_[0]);
        if ((C::may_be_absent && !S::holds_clock_word(table_[0].ckcfgr)) || !st_route<C, n>(pins.remap)) {
            S::bus_clock(false);
            return false;
        }
        S::enable();
        if constexpr (has_dma) {
            [[maybe_unused]] static constexpr NeedsVector<static_cast<uint32_t>(TxEngine::irq_line)> tx_vector{};
            [[maybe_unused]] static constexpr NeedsVector<static_cast<uint32_t>(RxEngine::irq_line)> rx_vector{};
            C::template arm_engine<TxEngine>(S::data_address(), 0, C::dma_level_waits, C::dma_irq_end);
            C::template arm_engine<RxEngine>(S::data_address(), 0, C::dma_level_waits, C::dma_irq_end);
        }
        C::template drive<pins.scl>();
        C::template drive<pins.sda>();
        S::control2(t_.freq, idle_enables);
        [[maybe_unused]] static constexpr NeedsVector<static_cast<uint32_t>(S::event_irq())> event_vector{};
        [[maybe_unused]] static constexpr NeedsVector<static_cast<uint32_t>(S::error_irq())> error_vector{};
        C::Interrupts::enable(S::event_irq());
        C::Interrupts::enable(S::error_irq());
        return true;
    }

    /// Every figure the core's rate decides; no register written. A speed with no
    /// value at the rate keeps its last one, marked invalid.
    static void solve(uint32_t hz) {
        const uint32_t bus = C::template bus_hz_at<n>(hz);
        bus_hz_ = bus;
        for (uint8_t i = 0; i < wch_i2c_v1_speed_count; ++i) {
            uint16_t rise = 0;
            if constexpr (S::limits.rise_time) {
                rise = rise_ns_;
            }
            const auto t = S::solve(bus, static_cast<WchI2cV1Speed>(i), duty_, rise);
            valid_[i] = t.has_value();
            if (t) {
                table_[i] = *t;
                t_.freq = t->freq_mhz;
            }
        }
        rate_ = delay_rate(hz);
    }

    /// The block from whatever it holds to its configuration at rest: SWRST, the
    /// timing in force, PE, the error interrupt.
    static void configure() {
        S::software_reset();
        S::timing(table_[static_cast<uint8_t>(applied_)]);
        S::enable();
        S::ack(false);
        S::control2(t_.freq, idle_enables);
    }

    static bool answer(uint8_t st) {
        t_.status = st;
        t_.phase = Phase::idle;
        return true;
    }

    /// The tenure is over: CTLR2 back to rest in one store, so that the BTF a STOP
    /// leaves standing does not enter the vector again.
    [[gnu::always_inline]] static bool finish(uint8_t st) {
        t_.status = st;
        t_.phase = Phase::idle;
        S::control2(t_.freq, idle_enables);
        return true;
    }

    // ---- the event vector -------------------------------------------------------------

    [[gnu::always_inline]] static bool event_entry() {
        const uint32_t s1 = S::status1();
        // STOPF is the target's half of the block: a STOP behind a START this host did
        // not make, another controller's or unstick()'s. Left standing it enters this
        // vector again without end (measured on the CH32V00x). Its sequence writes
        // CTLR1, so it waits for START and STOP to leave.
        if ((s1 & Flag::stopped) != 0u && (S::regs().CTLR1 & (Ctlr1::start | Ctlr1::stop)) == 0u) {
            S::clear_stopf();
        }
        switch (t_.phase) {
            case Phase::idle:
                // No tenure: an ADDR is the target's half's too. The other levels clear
                // only by accesses no idle bus may make, so the vector goes down.
                if ((s1 & Flag::addressed) != 0u) {
                    touch(S::regs().STAR2);
                }
                S::control2(t_.freq, idle_enables);
                return false;

            case Phase::start_tx:
                if ((s1 & Flag::started) == 0u) {
                    return false;
                }
                S::data(static_cast<uint8_t>(t_.addr << 1));   // EVT5
                t_.phase = Phase::addr_tx;
                return false;

            case Phase::start_rx:
            case Phase::restart:
            case Phase::refused:
                if ((s1 & Flag::started) == 0u) {
                    return false;
                }
                if (t_.phase == Phase::restart && (s1 & Flag::nacked) != 0u) {
                    t_.status = i2c_nack_data;   // found here before the error vector ran
                    t_.phase = Phase::refused;
                }
                if (t_.phase == Phase::refused) {
                    return close_refused();
                }
                prime_receive();
                S::data(static_cast<uint8_t>((t_.addr << 1) | 1u));
                t_.phase = Phase::addr_rx;
                return false;

            case Phase::addr_tx:
                if ((s1 & Flag::addressed) == 0u) {
                    break;
                }
                if (t_.tx_left == 0u) {
                    touch(S::regs().STAR2);   // the probe, acknowledged
                    S::stop();
                    return finish(i2c_ok);
                }
                if constexpr (has_dma) {
                    // The channel first, then DMAEN in the store that takes the event
                    // vector down, then the clock let go. launch() and not start(), whose
                    // look at busy() has nothing to find here; a refused one leaves the
                    // phase to the bytes below.
                    if (t_.dma && TxEngine::launch(std::span<const uint8_t>(t_.tx, t_.tx_left))) {
                        S::control2(t_.freq, idle_enables | Enable::dma);
                        touch(S::regs().STAR2);
                        t_.phase = Phase::tx_dma;
                        return false;
                    }
                }
                touch(S::regs().STAR2);   // EVT6, and EVT8_1 follows
                return first_bytes();

            case Phase::tx:
                return transmit_step(s1);

            case Phase::addr_rx:
                if ((s1 & Flag::addressed) == 0u) {
                    break;
                }
                return begin_receive();

            case Phase::rx:
                return receive_step(s1);

            case Phase::tx_dma:
            case Phase::rx_dma:
                return false;   // the event vector is down: dma_isr() ends the block

            case Phase::closing:
                if ((s1 & Flag::addressed) == 0u) {
                    break;
                }
                touch(S::regs().STAR2);   // the void write acknowledged, and its STOP goes out
                return finish(t_.status);
        }
        return unserved(s1);
    }

    /**
     * An address phase entered with no ADDR. ADD10, SB and BTF are levels such a phase
     * cannot clear: one of them standing ends the tenure, i2c_bus_error; none is an
     * entry to ignore. The case is ADD10: the byte written at SB decides the shape of
     * the address, and 0x78 to 0x7B make a 10-bit header of it, SCL held for a second
     * byte. start() refuses those addresses, so this is the vector's own guarantee.
     *
     * THE STOP ALONE DOES NOT CLEAR ADD10, and a store into DATAR behind the request
     * does, with nothing on the wire: measured on the CH32V303VCT6 with a CH32V203C8T6
     * acknowledging 0x7A. With the STOP alone ADD10 stood on and the next tenure's
     * START never came out. After the request and never before it. The byte stays in
     * DATAR until the next address replaces it.
     */
    [[gnu::noinline, gnu::cold]] static bool unserved(uint32_t s1) {
        if ((s1 & (Flag::header | Flag::started | Flag::byte_done)) == 0u) {
            return false;
        }
        S::stop();
        S::data(0x00);
        return finish(i2c_bus_error);
    }

    [[gnu::always_inline]] static bool txe_soon() {
        for (uint8_t i = 0; i < txe_polls; ++i) {
            if (S::flag(Flag::tx_empty)) {
                return true;
            }
        }
        return false;
    }

    /// The repeated START, while the last written byte is shifting (the file header).
    [[gnu::always_inline]] static bool request_restart() {
        S::control2(t_.freq, idle_enables | Enable::event);
        t_.phase = Phase::restart;
        S::start();
        return false;
    }

    /// The repeated START behind a refused byte is out: the address with the write
    /// bit clears its SB, and the STOP follows it.
    [[gnu::always_inline]] static bool close_refused() {
        S::clear_errors(Flag::nacked);
        S::data(static_cast<uint8_t>(t_.addr << 1));
        S::stop();
        t_.phase = Phase::closing;
        return false;
    }

    /// EVT8_1: the first two bytes, or the one byte and the repeated START behind it.
    [[gnu::always_inline]] static bool first_bytes() {
        t_.phase = Phase::tx;
        if (txe_soon()) {
            S::data(*t_.tx++);
            --t_.tx_left;
            if (t_.tx_left != 0u) {
                if (txe_soon()) {
                    S::data(*t_.tx++);
                    --t_.tx_left;
                }
            } else if (t_.rx_len != 0u && txe_soon()) {
                return request_restart();
            }
        }
        if (t_.tx_left != 0u || t_.rx_len != 0u) {
            S::control2(t_.freq, idle_enables | Enable::event | Enable::buffer);
        }
        return false;   // else every byte is in, and BTF ends the write
    }

    /// EVT8, and EVT8_2 at the end of a plain write.
    [[gnu::always_inline]] static bool transmit_step(uint32_t s1) {
        if ((s1 & Flag::tx_empty) == 0u) {
            return false;
        }
        if (t_.tx_left != 0u) {
            S::data(*t_.tx++);
            --t_.tx_left;
            if (t_.tx_left == 0u && t_.rx_len == 0u) {
                S::control2(t_.freq, idle_enables | Enable::event);   // BTF alone from here on
            }
            return false;
        }
        if (t_.rx_len != 0u) {
            return request_restart();
        }
        if ((s1 & Flag::byte_done) != 0u) {
            S::stop();
            return finish(i2c_ok);
        }
        return false;
    }

    /**
     * A transmit block completed with BTF up, behind a late channel or a late vector:
     * the flag says nothing of the last byte (the file header), and on the event
     * vector it is a level until a START or a STOP. The end is waited for here, some
     * two bytes from a live target, each wait bounded. TXE says the last byte is in
     * the shifter, and the condition asked for then goes out behind it; AF, that the
     * byte before it was refused and the last one never leaves. A plain write
     * waits for its STOP to leave, and only then is AF the last byte's verdict; a read
     * to follow waits for SB, and goes on from there as the vector does. A target that
     * holds SCL past a bound ends the tenure wch_i2c_v1_dma_fault, its verdict
     * unknown.
     */
    [[gnu::noinline, gnu::cold]] static bool end_behind() {
        S::control2(t_.freq, idle_enables);   // DMAEN: TXE would ask a channel that is done
        const bool in_shifter = wait_until([] { return S::flag(Flag::tx_empty | Flag::nacked); });
        if (in_shifter && t_.rx_len != 0u && !S::flag(Flag::nacked)) {
            t_.phase = Phase::restart;
            S::start();
            if (wait_until([] { return S::flag(Flag::started); })) {
                S::control2(t_.freq, idle_enables | Enable::event);
                return false;
            }
            S::stop();
            return finish(wch_i2c_v1_dma_fault);
        }
        S::stop();
        if (!in_shifter || !wait_until([] { return !S::stopping(); })) {
            return finish(wch_i2c_v1_dma_fault);
        }
        return finish(S::flag(Flag::nacked) ? i2c_nack_data : i2c_ok);
    }

    /**
     * A channel's transfer error inside a tenure. A write ends with its STOP alone,
     * which goes out behind the byte in flight; a read of one asked for its STOP at
     * ADDR, and CTLR1 is not written while that stands.
     *
     * A LONGER READ must have refused a byte before its STOP: behind an acknowledged
     * one the target drives the next byte's first bit, and where that is a zero no
     * STOP can be made over it. So ACK goes down, and DATAR is emptied, because two
     * bytes unread hold SCL low. A byte that ends from here on is refused, but for
     * one whose acknowledge bit had begun already: that one is in DATAR within the
     * bit. So RXNE is looked for over the longest bit, and when it comes the byte
     * behind it has just begun, with ACK down. Either way the STOP asked for now
     * follows a refusal. DATAR is emptied once more for the byte still to come.
     *
     * BTF is not asked: behind a channel it may be standing since an earlier byte
     * (the file header). The looks at RXNE are the reads of STAR1 that let the last
     * read of DATAR take it down.
     */
    [[gnu::noinline, gnu::cold]] static bool dma_fault() {
        const bool read = t_.phase == Phase::rx_dma;
        if (read && t_.rx_len == 1u) {
            put_engines_away();
            return finish(wch_i2c_v1_dma_fault);
        }
        if (read) {
            S::ack(false);
        }
        put_engines_away();
        if (read) {
            touch(S::regs().DATAR);
            (void)wait_for_us([] { return S::flag(Flag::received); }, longest_bit_us);
        }
        S::stop();
        if (read) {
            touch(S::regs().DATAR);
        }
        return finish(wch_i2c_v1_dma_fault);
    }

    /// ACK and POS as the read's length wants them, set before the address goes out.
    [[gnu::always_inline]] static void prime_receive() {
        uint32_t bits = t_.rx_len != 1u ? Ctlr1::ack.mask : 0u;
        if (t_.rx_len == 2u) {
            bits |= Ctlr1::pos;
        }
        auto& reg = S::regs();
        reg.CTLR1 = (reg.CTLR1 & ~(Ctlr1::ack | Ctlr1::pos)) | bits;
    }

    /// ADDR up on a read: EVT6 by the length. The entry has read STAR1, so STAR2
    /// alone clears ADDR.
    [[gnu::always_inline]] static bool begin_receive() {
        bool channel = false;
        if constexpr (has_dma) {
            channel = t_.dma && RxEngine::start(std::span<uint8_t>(t_.rx, t_.rx_len));
            if (channel) {
                // The event vector down with DMAEN: behind a channel that does not serve,
                // RXNE and BTF stand and would hold the vector for ever.
                S::control2(t_.freq, idle_enables | Enable::dma | (t_.rx_len > 2u ? Enable::dma_last : 0u));
                t_.phase = Phase::rx_dma;
            }
        }
        if (!channel) {
            t_.phase = Phase::rx;
        }
        touch(S::regs().STAR2);
        if (t_.rx_len == 1u) {
            S::stop();   // EVT6_1
        } else if (t_.rx_len == 2u) {
            S::ack(false);   // POS puts the NACK on the second byte
        }
        if (!channel && (t_.rx_len == 1u || t_.rx_len > 3u)) {
            S::control2(t_.freq, idle_enables | Enable::event | Enable::buffer);
        }
        return false;
    }

    /// The read's bytes, by the length's procedure.
    [[gnu::always_inline]] static bool receive_step(uint32_t s1) {
        if (t_.rx_len == 1u) {
            if ((s1 & Flag::received) == 0u) {
                return false;
            }
            *t_.rx = S::data();
            return finish(i2c_ok);
        }
        if (t_.rx_left > 3u) {
            if ((s1 & Flag::received) != 0u) {
                *t_.rx++ = S::data();
                --t_.rx_left;
                if (t_.rx_left == 3u) {
                    S::control2(t_.freq, idle_enables | Enable::event);   // BTF from here on
                }
            }
            return false;
        }
        if ((s1 & Flag::byte_done) == 0u) {
            return false;
        }
        if (t_.rx_left == 3u) {
            // Byte N-2 in DATAR and N-1 in the shifter: the one to come is refused, and
            // reading N-2 lets it in.
            S::ack(false);
            *t_.rx++ = S::data();
            --t_.rx_left;
            return false;
        }
        // N-1 in DATAR and N in the shifter, whence it moves as N-1 is read, in a time
        // no manual gives: so it is waited for, in a read of two as well. A bound that
        // runs out leaves the buffer's last byte as it was.
        S::stop();
        *t_.rx++ = S::data();
        if (!wait_until([] { return S::flag(Flag::received); })) {
            return finish(i2c_bus_error);
        }
        *t_.rx = S::data();
        return finish(i2c_ok);
    }

    // ---- the engines ------------------------------------------------------------------

    /// The channels stopped and their claims given back.
    [[gnu::always_inline]] static void engines_back() {
        if constexpr (has_dma) {
            (void)TxEngine::abandon();
            RxEngine::stop();
        }
    }
    /// The same under a tenure: the requests down first.
    [[gnu::always_inline]] static void put_engines_away() {
        if constexpr (has_dma) {
            S::control2(t_.freq, idle_enables);
            engines_back();
        }
    }

    // ---- the waits --------------------------------------------------------------------

    /// Poll `pred` for `us` at least. Counted in cycles at the faster of the rate the
    /// last commit left and the one a crystal's failure drops the core to
    /// (delay_fall_per_us()).
    template <typename Pred>
    [[gnu::always_inline]] static bool wait_for_us(Pred pred, uint16_t us) {
        return Wire::poll(pred, cycles_of(us));
    }
    static uint32_t cycles_of(uint16_t us) {
        const uint32_t per_us = rate_.cycles_per_us > fall_per_us_ ? rate_.cycles_per_us : fall_per_us_;
        return us * per_us;
    }
    /// The last tenure's STOP on the wire: one load when it is. A byte that came in
    /// between a read's last and its STOP - a channel served late lets the clock run
    /// on - is taken out of the way, since a full receiver holds SCL.
    [[gnu::always_inline]] static bool stop_leaves() {
        return !S::stopping() || wait_for_us(
                                     [] {
                                         if (S::flag(Flag::received)) {
                                             touch(S::regs().DATAR);
                                         }
                                         return !S::stopping();
                                     },
                                     stop_drain_us);
    }
    /// What a tenure, or another controller's, can leave up in STAR1: a STOPF of the
    /// target's half; RXNE of that same byte; a BTF a channel took no notice of (a
    /// channel's read of DATAR has no read of STAR1 before it).
    static constexpr uint32_t leftovers = Flag::stopped | Flag::received | Flag::byte_done;
    [[gnu::noinline, gnu::cold]] static void clear_leftovers() {
        if (S::flag(Flag::stopped)) {
            S::clear_stopf();
        }
        touch(S::regs().STAR1);
        touch(S::regs().DATAR);
    }

    /// BUSY up or a line low at start(). SWRST's own case (19.12.1) is a BUSY that
    /// stands over an idle wire, and one look cannot tell it from another controller's
    /// tenure, whose lines are both high on SCL's high phase: so the reset is taken
    /// only when no look over the whole bound found a line low.
    [[gnu::noinline, gnu::cold]] static uint8_t wait_bus_free() {
        const uint8_t wire = Wire::judge(cycles_of(bus_free_us));
        if (wire != Wire::stood_idle) {
            return wire;
        }
        configure();
        ++unwedged_;
        return i2c_ok;
    }

    /// Poll `pred` 100 000 times at most: a wait inside a vector, for something the
    /// block does by itself within a byte or two.
    template <typename Pred>
    [[gnu::always_inline]] static bool wait_until(Pred pred) {
        for (uint32_t turns = 100'000u; turns != 0u; --turns) {
            if (pred()) {
                return true;
            }
        }
        return false;
    }

    // ---- state ------------------------------------------------------------------------

    /// The tenure in flight: what the vectors walk, and nothing else of the Request.
    struct Tenure {
        const uint8_t* tx;
        uint8_t* rx;
        uint8_t tx_left;
        uint8_t rx_len;
        uint8_t rx_left;
        uint8_t addr;
        uint8_t freq;   ///< FREQ in force, so that CTLR2 is one store
        bool dma;
        volatile uint8_t status;
        volatile Phase phase;
    };
    static inline Tenure t_{nullptr, nullptr, 0, 0, 0, 0, 0, false, i2c_ok, Phase::idle};
    static inline WchI2cV1Speed applied_ = WchI2cV1Speed::standard_100k;
    static inline WchI2cV1Duty duty_ = WchI2cV1Duty::ratio_2;
    static inline uint16_t rise_ns_ = 0;
    static inline uint16_t unwedged_ = 0;
    static inline uint32_t bus_hz_ = 0;
    static inline WchI2cV1Timing table_[wch_i2c_v1_speed_count]{};
    static inline bool valid_[wch_i2c_v1_speed_count]{};
    static inline bool clock_lost_ = false;
    static inline DelayRate rate_{};
    static inline uint8_t fall_per_us_ = 0;
    static inline DelayBound wait_ = &delay_unbound;
};

/**
 * A family's I2cClient<n, pins>: the target. The block matches the own address or
 * addresses, acknowledges, raises ADDR and stretches SCL until EVT1 clears it; each
 * byte then comes on RXNE or is asked for on TXE, with the clock stretched while the
 * flag stands unless NOSTRETCH. A read tenure ends with the host's NACK, on the error
 * vector; a write tenure with STOPF. What the bytes mean is the program's.
 *
 *     BRIO_CH32_VECTOR(i2c1_ev_handler) { act(Peer::service()); }
 *     BRIO_CH32_VECTOR(i2c1_er_handler) { act(Peer::error_service()); }
 *
 * A polled client (options.interrupts false) calls the same two from its loop, or
 * the verbs one by one. init(), release() and flush() are main context's; every other
 * verb is a load or two and a store, for the context that owns the client.
 */
template <WchI2cV1Chip C, uint8_t n, WchI2cV1PinsOf<C> pins>
class WchI2cV1Client {
    using S = WchI2cV1<C, n>;
    using Flag = WchI2cV1Flag;
    using Enable = WchI2cV1Enable;
    using Event = WchI2cV1ClientEvent;
    using SclPin = typename C::template Pad<pins.scl>;
    using SdaPin = typename C::template Pad<pins.sda>;

    static_assert(C::template pins_valid<n>(pins),
                  "brio I2cClient: these pads are not a bus on this part - SCL and SDA must both be named, distinct, "
                  "of one column the instance has, and brought out by the package");

public:
    WchI2cV1Client() = delete;

    using Resource = S;
    static constexpr WchI2cV1PinsOf<C> pin_pads = pins;

    /// Bring the instance up as a target. FREQ states the bus clock here too, for the
    /// block's own set-up and hold times, so the part's window applies. False, the
    /// gate closed, where the host's init() would refuse and for addresses the
    /// registers cannot hold.
    template <typename Clock>
    static bool init(Clock clock, const WchI2cV1AddressConfig& addr, const WchI2cV1ClientOptions& options = {}) {
        static_assert(clock_follows<Clock, WchI2cV1Client>(),
                      "this I2cClient is initialized with a DynamicClock that does not list it among its Users: FREQ, "
                      "which times its data setup and hold, would go stale on a clock change");
        if (!C::template column_free<pins>()) {
            return false;
        }
        C::Interrupts::disable(S::event_irq());
        C::Interrupts::disable(S::error_irq());
        S::bus_clock(true);
        S::reset();
        const auto t = timing_at(clock_hz(clock));
        if (!t || !configure(*t, addr)) {
            S::bus_clock(false);
            return false;
        }
        S::no_stretch(options.no_stretch);
        S::enable();
        S::ack(true);   // answer the own address
        C::template drive<pins.scl>();
        C::template drive<pins.sda>();
        if (options.interrupts) {
            S::control2(t->freq_mhz, Enable::event | Enable::buffer | Enable::error);
            C::Interrupts::enable(S::event_irq());
            C::Interrupts::enable(S::error_irq());
        }
        return true;
    }

    /**
     * The ClockUser verbs (util/clock.hpp). FREQ alone of what init() wrote matters to
     * a target; CCR and TRISE time an SCL it does not drive. So commit() writes that
     * field, PE up, its own enables kept, and prepare() never holds a change: the far
     * host's traffic is not this client's. FREQ takes a write with PE set and reads it
     * back (measured on the CH32V203C8T6); what the block does with the new value
     * inside a tenure is not measured. A client that is not running - gate closed, PE
     * down, or the block a host's now - is left alone, and one whose only address is
     * 0x00 reads as such.
     */
    static constexpr bool serves(uint32_t hz) { return !C::refuses_rate || timing_at(hz).has_value(); }
    static ClockReady prepare(uint32_t) { return ClockReady::ready; }
    static void commit(uint32_t hz) {
        using Ctlr2 = WchI2cV1Regs::Ctlr2;
        const auto t = timing_at(hz);
        if (!t || !S::bus_clock() || !S::enabled() || !S::holds_target()) {
            return;
        }
        auto& reg = S::regs();
        typename C::Guard guard;   // the one read-modify-write, beside a vector that moves the enables
        reg.CTLR2 = (reg.CTLR2 & ~Ctlr2::freq) | t->freq_mhz;
    }

    // ---- the protocol, polled ----------------------------------------------------------
    /// An address match is pending, SCL held meanwhile unless NOSTRETCH.
    static bool addressed() { return S::flag(Flag::addressed); }
    /// EVT1: answer the match and let the clock go. True when the host READS.
    static bool answer_address() { return (S::clear_addr() & WchI2cV1Regs::Star2::tra) != 0u; }
    /// After answer_address(): which address it was.
    static bool second_address_matched() { return S::second_address_matched(); }
    static bool general_call_matched() { return S::general_call_matched(); }
    /// The host writes: a byte is here.
    static bool data_ready() { return S::flag(Flag::received); }
    static uint8_t take() { return S::data(); }
    /// The host reads: the block wants the next byte.
    static bool data_wanted() { return S::flag(Flag::tx_empty); }
    static void give(uint8_t v) { S::data(v); }
    /// Whether to acknowledge the bytes, and the address, that arrive from here on.
    static void acknowledge(bool on) { S::ack(on); }
    /// A STOP came, the end of a write.
    static bool stop_seen() { return S::flag(Flag::stopped); }
    static void clear_stop() { S::clear_stopf(); }
    /// The host refused a byte, the end of a read.
    static bool host_nacked() { return S::flag(Flag::nacked); }
    static void clear_nack() { S::clear_errors(Flag::nacked); }
    static bool overrun() { return S::flag(Flag::overrun); }
    static void clear_overrun() { S::clear_errors(Flag::overrun); }
    static uint32_t flags() { return S::status1(); }

    /**
     * Throw away a byte the host never took. A transmitter is asked for one byte more
     * than the host takes, and the one standing in DATAR at the closing NACK would be
     * the first of the next read. No verb of the manual drops it; a PE cycle does,
     * with the flags, the addresses and the timing kept, and ACK comes back as it was.
     * True when there was a byte. To be asked right after the host's NACK: TXE reads
     * down in an idle client of the CH32V203, with a byte in DATAR or without. And
     * with the two vectors at one priority: TXE stands beside the NACK, and a
     * byte_wanted served behind the flush leaves a byte in DATAR again.
     */
    static bool flush() {
        if (S::flag(Flag::tx_empty)) {
            return false;
        }
        S::pe_cycle();
        return true;
    }

    // ---- the vectors' bodies --------------------------------------------------------------
    /// The EVENT vector's: one event a call, ADDR and STOPF cleared here; RXNE falls by
    /// take() and TXE by give(), which the program owes. A program late enough to find
    /// several standing is told them in the wire's order: the last byte, the STOP behind
    /// it, then the match of the next tenure. A refusal is the error vector's, and one
    /// found beside the next match is told after it: the flush() it owes is a PE cycle,
    /// which then cuts the tenure already matched.
    [[gnu::always_inline]] static Event service() {
        const uint32_t s1 = S::status1();
        if ((s1 & Flag::received) != 0u) {
            return Event::byte_received;
        }
        if ((s1 & Flag::stopped) != 0u) {
            S::clear_stopf();
            return Event::stop;
        }
        if ((s1 & Flag::addressed) != 0u) {
            host_reads_ = answer_address();
            return Event::addressed;
        }
        if ((s1 & Flag::tx_empty) != 0u) {
            return Event::byte_wanted;
        }
        return Event::none;
    }
    /// The ERROR vector's: the host's NACK or a real error, its flags cleared.
    [[gnu::always_inline]] static Event error_service() {
        const uint32_t errs = S::status1() & S::errors;
        if (errs == 0u) {
            return Event::none;
        }
        S::clear_errors(errs);
        return (errs & Flag::nacked) != 0u ? Event::nacked : Event::error;
    }
    /// The direction the last `addressed` opened: true when the host reads.
    static bool host_reads() { return host_reads_; }

    /// The block given back at its reset values, the lines and the pads with it.
    static void release() {
        C::Interrupts::disable(S::event_irq());
        C::Interrupts::disable(S::error_irq());
        S::reset();
        S::bus_clock(false);
        SclPin::release();
        SdaPin::release();
    }

private:
    static constexpr std::optional<WchI2cV1Timing> timing_at(uint32_t hz) {
        return S::solve(C::template bus_hz_at<n>(hz), WchI2cV1Speed::standard_100k);
    }
    static bool configure(const WchI2cV1Timing& t, const WchI2cV1AddressConfig& addr) {
        S::timing(t);
        return (!C::may_be_absent || S::holds_clock_word(t.ckcfgr)) && S::addresses(addr) &&
               st_route<C, n>(pins.remap);
    }

    static inline volatile bool host_reads_ = false;   ///< written by the event vector
};

} // namespace brio
