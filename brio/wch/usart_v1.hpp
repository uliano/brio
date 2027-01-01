/*
 * usart_v1.hpp
 *
 * The driver of the USART of WCH's CH32 parts, version 1 of the block: a serial
 * port for a program - the console it prints to, a line of commands, a byte
 * stream to another chip - and the other shapes the block can take: LIN, IrDA,
 * a smartcard, a synchronous master, one shared wire, a receiver that sleeps.
 * The block has a status register, a data register one character deep each way
 * and flags cleared by reading. The CH32V003 and CH32V00x, the CH32V203 and
 * CH32V303 and the CH32X035 carry it: their tables are the usart.hpp of
 * brio/ch32v00x/, brio/ch32vx03/ and brio/ch32x035/, the registers are
 * described in brio/wch/regs/usart_v1.hpp and the page is
 * docs/wch/usart_v1.md. A program includes its family's header and writes the
 * names that header gives. docs/design/serial.md is the stack above.
 *
 *  WchUsartV1<Chip, n>    the resource: one instance, one verb per register
 *  (Usart<n>)             fact - the frame, the divisor, mute mode, LIN's
 *                         break, one wire, IrDA, the smartcard, the
 *                         synchronous clock, RTS and CTS, the DMA requests,
 *                         every flag and every interrupt enable;
 *  WchUsartV1Uart<Chip,   the task (a driver with state of its own, served from
 *  Res, ...>  (Uart<n,    the instance's interrupt): the byte transport with a
 *  P, ...>)               ring each way, util/stream.hpp's ByteTransport, over
 *                         which print() and util/line_reader.hpp run.
 *
 * Section numbers are CH32FV2x_V3xRM's (CH32V203, CH32V303), chapter 18;
 * docs/wch/usart_v1.md maps them to the other manuals.
 *
 * WHO CALLS WHAT, AND FROM WHERE. init() and release() are setup verbs: main(),
 * after the clock's and before interrupts are enabled globally. init()
 * computes the divisor from the rate the clock type claims and reads no clock
 * register: a port opened before the clock task has run speaks at another
 * rate, and nothing refuses it. isr() is the interrupt body: the program's
 * handler for the instance's vector calls it and nothing else does; with
 * engines, dma_isr() is the body of each engine's channel vector. Both run to
 * completion, as every interrupt handler does in brio. A vector left unbound is
 * the crt's default handler, a spin. The transmit verbs (write_byte(),
 * write_bulk(), tx_room(), and print() over them) and the receive verbs
 * (read_byte(), read_span() with consume(), rx_pending(), harvest()) belong to
 * the main context - setup, or the handler of an active object, a brio object
 * with an event queue the kernel serves one event at a time - and never to an
 * interrupt handler: each ring has one producer and one consumer, and the
 * interrupt body is the other end of both. tx_drained() is read by the
 * program's glue in the instance's own vector, behind isr(). The resource's
 * verbs have no guard of their own: a program that drives Usart<n> beside a
 * running Uart on the same instance owns the ordering.
 *
 * WHAT WAITS. Nothing in the task waits. set_baud() and a dynamic clock's
 * prepare() answer busy while a byte is still on its way out, the drain being
 * the caller's: the transmit edge, then tx_tail_frames frames.
 *
 * WHAT IS MASKED. The claim of a transmit engine, its test-and-set alone; on a
 * port with a receive engine the arming of TXEIE, a read-modify-write of a
 * register the vector rewrites too; and the two control words of a receive
 * engine's restart. Every other path stores bare.
 *
 * THE FLAGS ARE CLEARED BY SEQUENCES (18.10.1). PE, FE, NE, ORE and IDLE go by
 * a read of STATR followed by a read of DATAR; TC by a read of STATR followed
 * by a write of DATAR, or by a written 0; RXNE by a read of DATAR or a written
 * 0. So the handler reads STATR once, decides from that copy, and lets the
 * access of DATAR do the clearing. What the second read takes is more than the
 * first one saw. Measured, with a DMA channel reading DATAR and the core never,
 * on the CH32V203C8T6 and the CH32V006K8U6 for the error flags and IDLE and on
 * the CH32X035F8U6 for PE and IDLE: a read of STATR ARMS the clear, and the next
 * read of DATAR clears every one of those flags standing at that read, the ones
 * its own frame has just raised included. A flag with no read of STATR since the
 * last read of DATAR stands. And clearing IDLE forgets the idle the clearing
 * frame armed: one frame after an idle that was read raises no IDLE of its
 * own, two frames do.
 *
 * THE RING'S LAST BYTE IS THE HANDLER'S, engine or not, and TC goes down behind
 * every byte the handler writes. TC says the wire has fallen idle, and it is up
 * from any earlier moment at which it did: before a block, inside one whose
 * channel came late, or between the handler's read of STATR and its write of
 * DATAR. A channel's writes of DATAR do not take it down. So an engine carries
 * all but the last byte the ring holds; the TXE entry behind the block writes
 * that one and then TC 0, with nothing between. A character then stands in
 * DATAR or in the shift register, so the next TC is its own, and tx_idle()
 * believes it.
 *
 * A DMA REQUEST ONCE RAISED IS HELD until a channel answers it or the block's
 * reset line is pulsed; clearing DMAT, DMAR or UE, or closing the gate, leaves
 * it standing (measured on the CH32V203C8T6 and the CH32V303VCT6,
 * docs/ch32vx03/dma.md, "A released requester"). Two things follow. init()
 * pulses the reset before it arms a channel. And a TXE that rose for a byte the
 * handler then wrote has left a request behind: a channel started now moves one
 * byte at once, over whatever waits in DATAR. So a block starts where DATAR is
 * empty - TXE read as up - or behind the engine's own block, whose requests
 * were all answered.
 *
 * TWO RINGS AND TWO EDGES. Bytes leave through a ring the TXE interrupt
 * drains: a write arms TXEIE, and the handler disarms it when the ring runs
 * dry, because TXE stands for as long as the transmitter is idle and would
 * re-enter the handler without end. They arrive into a ring RXNE fills. isr()
 * returns the receive edge, the ring gone from empty to not empty: one event a
 * transition and not one a byte. tx_drained() is the transmit side's.
 *
 * A BYTE THAT ARRIVED WITH AN ERROR IS DROPPED rather than pushed: a corrupted
 * byte in a line of text is worse than a gap, and a counter says it happened.
 * What is pushed is the format's data bits alone: with a parity bit the word's
 * last bit is that bit (18.2), a seven-bit frame's bit 7. A receive engine
 * moves DATAR's low byte whole, so a port with one refuses a seven-bit format.
 *
 * WITH A RECEIVE ENGINE THE RING IS THE CHANNEL'S. The engine writes the receive
 * storage lap after lap and is never armed again between bytes, so nothing is
 * lost between two runs: there are no runs. The consumer reads it through
 * util/ring.hpp's HardwareRing, whose producer index is the channel's own count
 * and the laps its vector counts. What the consumer can lose is a lap it did not
 * keep up with, which the view counts and reports as rx_overruns(). A vector
 * held off past half a lap finds both marks at one entry and counts a lap more
 * than they prove (ring_laps_of_marks()), so a lap it missed is counted and
 * skipped as well, never handed out as the stream; the half lap's wire time is
 * therefore the longest hold-off a ring rides without a skip, and the ring is
 * sized for it.
 *
 * THE BURST EDGE COMES FROM A VECTOR, never from a poll: with the receive
 * engine the USART's vector runs a machine of two states over the clears above,
 * the CPU never reading a byte. Waiting for the end, IDLEIE, PEIE and EIE are
 * armed: an idle line or an error enters, the status read counts the errors and
 * arms the clear, the edge is reported, and the vector turns to waiting for a
 * frame - those three disarmed, RXNEIE armed. The channel still takes the byte;
 * the interrupt only says that one came. An entry that finds the channel's
 * count moved turns back and reports the edge again: the edge of a burst of one
 * frame. The marks at the half and the end of a lap report it too, so a stream
 * that never falls silent is told twice a lap. Two interrupts a burst, none a
 * byte. rx_unmoved() says what an entry that finds the count where it was does.
 *
 * WHAT THE CHANNEL'S READ HIDES IS COUNTS, NEVER BYTES. The frame after one
 * whose error was counted loses its own: a run of errored frames counts every
 * other one, and errors a clean frame apart count each. So does the first frame
 * of a burst after an idle the vector saw, unless the vector runs before the
 * channel. And a status read that falls behind the channel's read arms the clear
 * for the next frame: one from anywhere else - tx_idle(), write_byte() and
 * write_bulk() where they start a block (pump_tx()), the transmitter's entry, a
 * program polling a flag - or the vector's own, where the channel's read
 * comes between its look at the count and its status read. An overrun is hidden
 * the same way, the one flag here that stands for a character lost: only a
 * channel AND a vector both kept away for more than a frame lead there.
 *
 * WHERE THE HOT PATHS RUN FROM is the port's placement, its last parameter
 * (util/placement.hpp), where the family offers one: inline in the vector that
 * binds them by default, one instance in SRAM under InRam. The DMA vector's
 * body takes it whole, for the transmit engine's block boundary - the flags'
 * read, the block's end and the next one's start with no call between them, the
 * faults out of line. isr() takes it only where the family's table says that a
 * call into SRAM and back costs less than the flash it saves.
 */

#pragma once

#include <stdint.h>
#include <string.h>

#include <atomic>
#include <concepts>
#include <optional>
#include <span>
#include <type_traits>

#include "kernel/platform.hpp"
#include "st/chip.hpp"
#include "util/clock.hpp"
#include "util/dma_owner.hpp"
#include "util/placement.hpp"
#include "util/register.hpp"
#include "util/ring.hpp"
#include "util/stream.hpp"
#include "util/vector_need.hpp"
#include "wch/regs/usart_v1.hpp"

namespace brio {

// ---- the frame ------------------------------------------------------------------

/// The DATA bits of a character: a parity bit comes on top of them, and the
/// word on the wire is the two together.
enum class WchUsartV1Bits : uint8_t { seven = 7, eight = 8, nine = 9 };

enum class WchUsartV1Parity : uint8_t { none, even, odd };

/// The stop bits, by CTLR2.STOP's code (18.10.5). The half and the one and a
/// half are the smartcard's.
enum class WchUsartV1Stop : uint8_t { one = 0, half = 1, two = 2, one_and_half = 3 };

/// The frame the two ends agree on. Defaults to 8N1.
struct WchUsartV1Format {
    WchUsartV1Bits bits = WchUsartV1Bits::eight;
    WchUsartV1Parity parity = WchUsartV1Parity::none;
    WchUsartV1Stop stop = WchUsartV1Stop::one;
};

/// CTLR1.M gives a word of eight or nine bits, the parity bit counted in
/// (18.2): seven data bits exist only with parity, nine only without.
constexpr bool uart_format_valid(const WchUsartV1Format& f) {
    if (f.bits == WchUsartV1Bits::seven) {
        return f.parity != WchUsartV1Parity::none;
    }
    if (f.bits == WchUsartV1Bits::nine) {
        return f.parity == WchUsartV1Parity::none;
    }
    return true;
}

/// CTLR1's M, PCE and PS for a format.
constexpr uint32_t usart_ctlr1_format(const WchUsartV1Format& f) {
    using Ctlr1 = WchUsartV1Regs::Ctlr1;
    uint32_t v = 0;
    const bool parity = f.parity != WchUsartV1Parity::none;
    if (f.bits == WchUsartV1Bits::nine || (f.bits == WchUsartV1Bits::eight && parity)) {
        v |= Ctlr1::m;
    }
    if (parity) {
        v |= Ctlr1::pce;
    }
    if (f.parity == WchUsartV1Parity::odd) {
        v |= Ctlr1::ps;
    }
    return v;
}

constexpr uint32_t usart_ctlr2_stop(WchUsartV1Stop s) {
    return WchUsartV1Regs::Ctlr2::stop.of(static_cast<uint32_t>(s));
}

/// The mask of the data bits a character carries in DATAR: the parity bit, when
/// there is one, is the receiver's to check and not the byte's.
constexpr uint16_t uart_data_mask(const WchUsartV1Format& f) {
    return f.bits == WchUsartV1Bits::nine ? 0x1FFu : f.bits == WchUsartV1Bits::eight ? 0xFFu : 0x7Fu;
}

// ---- the divisor ----------------------------------------------------------------

/// BRR counts the bus clock's periods in a bit, in sixteenths of a sampling
/// step (18.3), so the whole register is clock / baud, here rounded to nearest.
constexpr uint32_t wch_usart_v1_divisor(uint32_t bus_hz, uint32_t baud) {
    return baud == 0u ? 0u : (bus_hz + baud / 2u) / baud;
}

/// Below 16 the mantissa is 0 and the generator has nothing to divide by;
/// above 0xFFFF there is no register.
constexpr bool wch_usart_v1_divisor_valid(uint32_t brr) { return brr >= 16u && brr <= 0xFFFFu; }

constexpr uint32_t wch_usart_v1_actual_baud(uint32_t bus_hz, uint32_t brr) { return brr == 0u ? 0u : bus_hz / brr; }

/// The slowest bus clock a rate can be made from.
constexpr uint32_t wch_usart_v1_min_hz(uint32_t baud) { return baud * 16u; }

// ---- the modes' configurations ---------------------------------------------------

/// What wakes a muted receiver: a line that stays high for a frame, or a
/// character whose top bit is set and whose low four bits are this node's
/// address (18.10.4 WAKE, 18.10.5 ADD).
enum class WchUsartV1Wake : uint8_t { idle_line, address_mark };

struct WchUsartV1MuteConfig {
    WchUsartV1Wake wake = WchUsartV1Wake::idle_line;
    uint8_t address = 0;    ///< 0..15, the address mark's
};

constexpr bool mute_valid(const WchUsartV1MuteConfig& c) { return c.address <= 15u; }

struct WchUsartV1LinConfig {
    bool break_11bit = false;       ///< detect a break of 11 low bits instead of 10
    bool break_interrupt = false;   ///< LBDIE
};

/// IrDA. In normal mode the prescaler is 1; in low-power mode it divides the
/// bus clock down to the pulse's, 0 being reserved (18.10.7).
struct WchUsartV1IrdaConfig {
    bool low_power = false;
    uint8_t prescaler = 1;
};

constexpr bool irda_valid(const WchUsartV1IrdaConfig& c) {
    return c.prescaler != 0u && (c.low_power || c.prescaler == 1u);
}

/// The synchronous master's clock (18.4). `last_bit_clock` puts out the pulse of
/// the last data bit: LBCL as the silicon reads it and not as every manual does
/// (synchronous()).
struct WchUsartV1SyncConfig {
    bool clock_idle_high = false;
    bool capture_second_edge = false;
    bool last_bit_clock = false;
};

/// The smartcard (18.6). The card's clock is the bus clock divided by twice
/// `clock_prescaler`; `guard_time` is in bit times.
struct WchUsartV1SmartcardConfig {
    bool nack = true;
    uint8_t guard_time = 0;
    uint8_t clock_prescaler = 1;    ///< 1..31
};

constexpr bool smartcard_valid(const WchUsartV1SmartcardConfig& c) {
    return c.clock_prescaler >= 1u && c.clock_prescaler <= 31u;
}

/// The parity bit held at one or at zero, CTLR4.CHECK_SEL by its code
/// (18.10.8).
enum class WchUsartV1MarkSpace : uint8_t { off = 0, mark = 2, space = 3 };

/// A word of fewer than eight bits, CTLR1.M_EXT by its code (18.10.4).
enum class WchUsartV1ShortWord : uint8_t { off = 0, seven = 1, six = 2, five = 3 };

constexpr uint32_t usart_ctlr4_check(WchUsartV1MarkSpace m) {
    return WchUsartV1Regs::Ctlr4::check_sel.of(static_cast<uint32_t>(m));
}
constexpr WchUsartV1MarkSpace usart_mark_space_of(uint32_t ctlr4) {
    const uint32_t code = WchUsartV1Regs::Ctlr4::check_sel.in(ctlr4);
    return code == 2u   ? WchUsartV1MarkSpace::mark
           : code == 3u ? WchUsartV1MarkSpace::space
                        : WchUsartV1MarkSpace::off;
}
constexpr bool usart_mark_space_valid(WchUsartV1MarkSpace m) {
    return m == WchUsartV1MarkSpace::off || m == WchUsartV1MarkSpace::mark || m == WchUsartV1MarkSpace::space;
}
constexpr uint32_t usart_ctlr1_short_word(WchUsartV1ShortWord w) {
    return WchUsartV1Regs::Ctlr1::m_ext.of(static_cast<uint32_t>(w));
}
constexpr bool usart_short_word_valid(WchUsartV1ShortWord w) { return static_cast<uint8_t>(w) <= 3u; }
constexpr uint16_t usart_short_word_mask(WchUsartV1ShortWord w) {
    return static_cast<uint16_t>(0xFFu >> static_cast<uint8_t>(w));
}

/// STATR by what software does with it.
struct WchUsartV1Flag {
private:
    using Statr = WchUsartV1Regs::Statr;

public:
    WchUsartV1Flag() = delete;

    static constexpr uint32_t pe = Statr::pe;
    static constexpr uint32_t fe = Statr::fe;
    static constexpr uint32_t ne = Statr::ne;
    static constexpr uint32_t ore = Statr::ore;
    static constexpr uint32_t idle = Statr::idle;
    static constexpr uint32_t rxne = Statr::rxne;
    static constexpr uint32_t tc = Statr::tc;
    static constexpr uint32_t txe = Statr::txe;
    static constexpr uint32_t lbd = Statr::lbd;
    static constexpr uint32_t cts = Statr::cts;
    static constexpr uint32_t receive_errors = pe | fe | ne | ore;
    /// Cleared by a written 0; the others are read only.
    static constexpr uint32_t rc_w0 = rxne | tc | lbd | cts;
};

// ---- what the chip's table answers ------------------------------------------------

/// What one instance has, beyond the frame and the two rings' worth of flags.
struct WchUsartV1Features {
    bool synchronous = false;    ///< a CK pad, and CTLR2's CLKEN, CPOL, CPHA and LBCL
    bool smartcard = false;      ///< CTLR3's SCEN and NACK, and GPR's GT
    bool flow_control = false;   ///< RTS and CTS
    bool lot_registers = false;  ///< the part may have CTLR4, M_EXT, MS_ERR and RX_BUSY: the die says (ctlr4_present())
};

/// The table a family writes: the facts of its chip, and where its pads are.
///  - present, regs, irq, features, bus_clock, reset: the instance n;
///  - column(code): the pads a remap code gives instance n, an object with tx,
///    rx, cts and rts; pads(code) the same two pads in the family's own shape;
///  - column_exists: the part's register has the code and its package lets a
///    port use the column's TX;
///  - drives, bonded: whether a pad may be driven, and is brought out at all;
///  - column_taken<n, code>: asked at run time, true while the debug port holds
///    a pad of the column;
///  - tx_pad, rx_pad, cts_pad, rts_pad: a pad handed over as 18.5 and the GPIO
///    chapter ask; `one_wire` says TX is shared;
///  - engine_placed: the engine sits on the channel instance n's request is
///    wired to;
///  - bus_hz, bus_hz_at: the rate of instance n's bus, of a clock type and for
///    a core clock;
///  - copy_crossover: the run from which the runtime's memcpy beats the byte
///    loop, and copy_without_engine whether a port with no transmit engine
///    takes it too;
///  - routes_reset_column: whether init() writes the remap field for code 0 too,
///    or leaves the pads where the reset, or the program, put them;
///  - isr_placed: whether a port's placement moves isr() too.
template <typename C>
concept WchUsartV1Chip =
    StChip<C> &&
    requires {
        { C::copy_crossover } -> std::convertible_to<uint32_t>;
        { C::copy_without_engine } -> std::convertible_to<bool>;
        { C::routes_reset_column } -> std::convertible_to<bool>;
        { C::isr_placed } -> std::convertible_to<bool>;
    } &&
    requires(uint32_t hz, uint8_t code, bool on, typename C::PinSel pad) {
        { C::template present<1>() } -> std::same_as<bool>;
        { C::template regs<1>().STATR } -> std::same_as<typename C::Word&>;
        { C::template irq<1>() } -> std::same_as<typename C::Irq>;
        { C::template features<1>() } -> std::same_as<WchUsartV1Features>;
        C::template bus_clock<1>(on);
        { C::template bus_clock<1>() } -> std::same_as<bool>;
        C::template reset<1>();
        { C::template column<1>(code).tx } -> std::convertible_to<typename C::PinSel>;
        { C::template column<1>(code).rx } -> std::convertible_to<typename C::PinSel>;
        { C::template column<1>(code).cts } -> std::convertible_to<typename C::PinSel>;
        { C::template column<1>(code).rts } -> std::convertible_to<typename C::PinSel>;
        C::template pads<1>(code);
        { C::template column_exists<1>(code) } -> std::same_as<bool>;
        { C::template column_taken<1, 0>() } -> std::same_as<bool>;
        { C::drives(pad) } -> std::same_as<bool>;
        { C::bonded(pad) } -> std::same_as<bool>;
        { C::template bus_hz_at<1>(hz) } -> std::same_as<uint32_t>;
    };

/// A clock type the family's table can read: the rate of instance n's bus.
template <typename C, typename Clock, uint8_t n>
concept WchUsartV1ChipClock = requires(Clock clock) {
    { C::template bus_hz<n>(clock) } -> std::same_as<uint32_t>;
};

// ---- the resource -----------------------------------------------------------------

/**
 * One instance, one verb per register fact of 18.10. Every verb stores what it
 * names and nothing else; a verb whose combination the chapter excludes refuses
 * (false, nothing written). A verb this chip's instance has nothing for does
 * not exist: naming it is a compile error. Setup verbs carry no guard; the flag
 * and data verbs are single loads and stores, legal from any context.
 */
template <WchUsartV1Chip C, uint8_t n>
struct WchUsartV1 {
    static_assert(C::template present<n>(),
                  "brio Usart: this part does not offer a serial port of that number (the family's "
                  "table, from the part's data sheet)");

    WchUsartV1() = delete;

    using Statr = WchUsartV1Regs::Statr;
    using Brr = WchUsartV1Regs::Brr;
    using Ctlr1 = WchUsartV1Regs::Ctlr1;
    using Ctlr2 = WchUsartV1Regs::Ctlr2;
    using Ctlr3 = WchUsartV1Regs::Ctlr3;
    using Gpr = WchUsartV1Regs::Gpr;
    using Ctlr4 = WchUsartV1Regs::Ctlr4;

    using Chip = C;
    using Word = typename C::Word;
    using Block = WchUsartV1Regs::Block<Word>;

    static constexpr uint8_t number = n;
    static constexpr WchUsartV1Features has = C::template features<n>();
    static constexpr bool has_synchronous = has.synchronous;
    static constexpr bool has_smartcard = has.smartcard;
    static constexpr bool has_lot_registers = has.lot_registers;
    /// A USART and not a UART: the synchronous clock, the smartcard and the
    /// flow-control pair (chapter 18's opening).
    static constexpr bool is_full = has.synchronous && has.smartcard && has.flow_control;
    static constexpr typename C::Irq irq = C::template irq<n>();

    [[gnu::always_inline]] static Block& regs() { return C::template regs<n>(); }

    // --- the clock and the reset ---
    static void bus_clock(bool on) { C::template bus_clock<n>(on); }
    static bool bus_clock() { return C::template bus_clock<n>(); }
    static void reset() { C::template reset<n>(); }

    /// Route the instance's signals to a remap code's column of pads. False for
    /// a code the family's route refuses.
    static bool remap(uint8_t code) { return st_route<C, n>(code); }

    // --- the enables ---
    static bool enabled() { return (regs().CTLR1 & Ctlr1::ue) != 0u; }
    static void enable(bool on) { bits(regs().CTLR1, Ctlr1::ue, on); }
    static void transmitter(bool on) { bits(regs().CTLR1, Ctlr1::te, on); }
    static void receiver(bool on) { bits(regs().CTLR1, Ctlr1::re, on); }

    // --- the frame and the divisor ---
    /// The frame and the divisor, everything else in the two control registers
    /// left alone. Refuses a frame CTLR1.M cannot make and a divisor below 16.
    static bool configure(const WchUsartV1Format& f, uint32_t divisor) {
        if (!uart_format_valid(f) || !wch_usart_v1_divisor_valid(divisor)) {
            return false;
        }
        Block& r = regs();
        r.CTLR1 = (r.CTLR1 & ~(Ctlr1::m | Ctlr1::pce | Ctlr1::ps)) | usart_ctlr1_format(f);
        r.CTLR2 = (r.CTLR2 & ~Ctlr2::stop) | usart_ctlr2_stop(f.stop);
        r.BRR = divisor;
        return true;
    }
    /// Refuses anything but one stop bit while IrDA is on (18.7).
    static bool stop_bits(WchUsartV1Stop s) {
        if ((regs().CTLR3 & Ctlr3::iren) != 0u && s != WchUsartV1Stop::one) {
            return false;
        }
        regs().CTLR2 = (regs().CTLR2 & ~Ctlr2::stop) | usart_ctlr2_stop(s);
        return true;
    }
    static bool set_brr(uint32_t v) {
        if (!wch_usart_v1_divisor_valid(v)) {
            return false;
        }
        regs().BRR = v;
        return true;
    }
    static uint16_t brr() { return static_cast<uint16_t>(regs().BRR); }
    static uint32_t actual_baud(uint32_t bus_hz) { return wch_usart_v1_actual_baud(bus_hz, brr()); }

    // --- mute mode ---
    static bool mute_mode(const WchUsartV1MuteConfig& c) {
        if (!mute_valid(c)) {
            return false;
        }
        bits(regs().CTLR1, Ctlr1::wake, c.wake == WchUsartV1Wake::address_mark);
        regs().CTLR2 = (regs().CTLR2 & ~Ctlr2::add) | Ctlr2::add.of(c.address);
        return true;
    }
    /// Enter mute mode. Refused under an address mark's wake while RXNE stands,
    /// where RWU takes no write (18.10.4, note 2). An idle line's wake needs a
    /// character received before this call (note 1), which nothing here can see.
    static bool mute() {
        if ((regs().CTLR1 & Ctlr1::wake) != 0u && (regs().STATR & Statr::rxne) != 0u) {
            return false;
        }
        bits(regs().CTLR1, Ctlr1::rwu, true);
        return true;
    }
    static void unmute() { bits(regs().CTLR1, Ctlr1::rwu, false); }
    static bool muted() { return (regs().CTLR1 & Ctlr1::rwu) != 0u; }

    // --- LIN ---
    /// Refused while one of the modes 18.4 to 18.7 exclude from LIN stands: the
    /// synchronous clock, one wire, IrDA, the smartcard.
    static bool lin(const WchUsartV1LinConfig& c) {
        if (excluded(clken, Ctlr3::hdsel | Ctlr3::iren | scen)) {
            return false;
        }
        uint32_t v = regs().CTLR2 & ~(Ctlr2::lbdl | Ctlr2::lbdie);
        v |= Ctlr2::linen;
        if (c.break_11bit) { v |= Ctlr2::lbdl; }
        if (c.break_interrupt) { v |= Ctlr2::lbdie; }
        regs().CTLR2 = v;
        return true;
    }
    static void lin_off() { regs().CTLR2 = regs().CTLR2 & ~(Ctlr2::linen | Ctlr2::lbdl | Ctlr2::lbdie); }
    static bool lin_enabled() { return (regs().CTLR2 & Ctlr2::linen) != 0u; }
    /// Send a break: ten bits of low, thirteen in LIN mode (measured on the
    /// CH32V203C8T6; 18.2 gives the first figure). The hardware takes the bit
    /// back in the break's stop bit.
    static void send_break() { bits(regs().CTLR1, Ctlr1::sbk, true); }
    static bool break_pending() { return (regs().CTLR1 & Ctlr1::sbk) != 0u; }

    // --- one wire ---
    /// The TX pad both ways, the RX pad released (18.5). Whether the instance
    /// then hears itself is the part's: the CH32V006K8U6 does not
    /// (docs/ch32v00x/usart.md).
    static bool half_duplex(bool on) {
        if (on && excluded(Ctlr2::linen | clken, Ctlr3::iren | scen)) {
            return false;
        }
        bits(regs().CTLR3, Ctlr3::hdsel, on);
        return true;
    }
    static bool half_duplex() { return (regs().CTLR3 & Ctlr3::hdsel) != 0u; }

    // --- IrDA ---
    /// Refused with a prescaler the mode has not got, with more than one stop
    /// bit, and beside LIN, the synchronous clock, one wire or a smartcard
    /// (18.7).
    static bool irda(const WchUsartV1IrdaConfig& c) {
        if (!irda_valid(c) || excluded(Ctlr2::linen | clken | Ctlr2::stop, Ctlr3::hdsel | scen)) {
            return false;
        }
        regs().GPR = (regs().GPR & ~Gpr::psc) | c.prescaler;
        uint32_t v = regs().CTLR3 & ~Ctlr3::irlp;
        if (c.low_power) { v |= Ctlr3::irlp; }
        v |= Ctlr3::iren;
        regs().CTLR3 = v;
        return true;
    }
    static void irda_off() { regs().CTLR3 = regs().CTLR3 & ~(Ctlr3::iren | Ctlr3::irlp); }
    static bool irda_enabled() { return (regs().CTLR3 & Ctlr3::iren) != 0u; }
    static uint8_t prescaler() { return static_cast<uint8_t>(Gpr::psc.in(regs().GPR)); }

    // --- the smartcard ---
    /// The card's whole mode: SCEN, the NACK, the guard time, the prescaler, 1.5
    /// stop bits, and CLKEN, the clock being the card's (18.6). The frame, eight
    /// bits and a parity bit, is configure()'s. Refused beside LIN, one wire and
    /// IrDA.
    static bool smartcard(const WchUsartV1SmartcardConfig& c)
        requires(has.smartcard)
    {
        if (!smartcard_valid(c) || excluded(Ctlr2::linen, Ctlr3::hdsel | Ctlr3::iren)) {
            return false;
        }
        regs().GPR = Gpr::gt.of(c.guard_time) | c.clock_prescaler;
        regs().CTLR2 = (regs().CTLR2 & ~Ctlr2::stop) | usart_ctlr2_stop(WchUsartV1Stop::one_and_half) | Ctlr2::clken;
        uint32_t v = regs().CTLR3 & ~Ctlr3::nack;
        if (c.nack) { v |= Ctlr3::nack; }
        v |= Ctlr3::scen;
        regs().CTLR3 = v;
        return true;
    }
    /// SCEN and NACK down. The stop bits and the clock stay as smartcard() put
    /// them: stop_bits() and synchronous_off() are their verbs.
    static void smartcard_off()
        requires(has.smartcard)
    {
        regs().CTLR3 = regs().CTLR3 & ~(Ctlr3::scen | Ctlr3::nack);
    }
    static bool smartcard_enabled() {
        if constexpr (has.smartcard) {
            return (regs().CTLR3 & Ctlr3::scen) != 0u;
        } else {
            return false;
        }
    }
    static uint8_t guard_time()
        requires(has.smartcard)
    {
        return static_cast<uint8_t>(Gpr::gt.in(regs().GPR));
    }

    // --- the synchronous clock ---
    /// The CK pad's clock, the master's alone (18.4). Refused beside LIN, one
    /// wire, IrDA and a smartcard, and while TE or RE stands, where CPOL, CPHA
    /// and LBCL take no write. LBCL IS WRITTEN AS THE SILICON READS IT: set, the
    /// pulse of the last data bit comes out (CH32V003RM 12.10.5, and measured on
    /// the CH32V203C8T6, whose manual says the opposite in 18.10.5, as the
    /// CH32X035's does; no CH32X035 was measured).
    static bool synchronous(const WchUsartV1SyncConfig& c)
        requires(has.synchronous)
    {
        if (excluded(Ctlr2::linen, Ctlr3::hdsel | Ctlr3::iren | scen) || running()) {
            return false;
        }
        uint32_t v = regs().CTLR2 & ~(Ctlr2::cpol | Ctlr2::cpha | Ctlr2::lbcl);
        if (c.clock_idle_high) { v |= Ctlr2::cpol; }
        if (c.capture_second_edge) { v |= Ctlr2::cpha; }
        if (c.last_bit_clock) { v |= Ctlr2::lbcl; }
        v |= Ctlr2::clken;
        regs().CTLR2 = v;
        return true;
    }
    static bool synchronous_off()
        requires(has.synchronous)
    {
        if (running()) {
            return false;
        }
        regs().CTLR2 = regs().CTLR2 & ~(Ctlr2::clken | Ctlr2::cpol | Ctlr2::cpha | Ctlr2::lbcl);
        return true;
    }
    static bool synchronous_enabled() {
        if constexpr (has.synchronous) {
            return (regs().CTLR2 & Ctlr2::clken) != 0u;
        } else {
            return false;
        }
    }

    // --- the flow-control pair ---
    static bool flow_control(bool rts, bool cts)
        requires(has.flow_control)
    {
        uint32_t v = regs().CTLR3 & ~(Ctlr3::rtse | Ctlr3::ctse);
        if (rts) { v |= Ctlr3::rtse; }
        if (cts) { v |= Ctlr3::ctse; }
        regs().CTLR3 = v;
        return true;
    }
    static bool rts_enabled() { return (regs().CTLR3 & Ctlr3::rtse) != 0u; }
    static bool cts_enabled() { return (regs().CTLR3 & Ctlr3::ctse) != 0u; }

    // --- the DMA requests ---
    static void dma_transmit(bool on) { bits(regs().CTLR3, Ctlr3::dmat, on); }
    static void dma_receive(bool on) { bits(regs().CTLR3, Ctlr3::dmar, on); }

    // --- the interrupts ---
    static void interrupts(uint32_t ctlr1_mask, bool on) { bits(regs().CTLR1, ctlr1_mask, on); }
    static void rxne_interrupt(bool on) { bits(regs().CTLR1, Ctlr1::rxneie, on); }
    static void txe_interrupt(bool on) { bits(regs().CTLR1, Ctlr1::txeie, on); }
    static bool txe_interrupt() { return (regs().CTLR1 & Ctlr1::txeie) != 0u; }
    static void tc_interrupt(bool on) { bits(regs().CTLR1, Ctlr1::tcie, on); }
    static void idle_interrupt(bool on) { bits(regs().CTLR1, Ctlr1::idleie, on); }
    static void parity_interrupt(bool on) { bits(regs().CTLR1, Ctlr1::peie, on); }
    static void break_interrupt(bool on) { bits(regs().CTLR2, Ctlr2::lbdie, on); }
    static void cts_interrupt(bool on)
        requires(has.flow_control)
    {
        bits(regs().CTLR3, Ctlr3::ctsie, on);
    }
    /// FE, NE and ORE, and with DMAR standing alone (18.10.6).
    static void error_interrupt(bool on) { bits(regs().CTLR3, Ctlr3::eie, on); }

    // --- the flags ---
    static uint16_t status() { return static_cast<uint16_t>(regs().STATR); }
    static bool flag(uint32_t mask) { return (regs().STATR & mask) != 0u; }
    /// Write a 0 over the flags of `mask` that a written 0 clears (RXNE, TC, LBD,
    /// CTS); the others of the four keep their 1.
    [[gnu::always_inline]] static void clear_flags(uint32_t mask) { regs().STATR = WchUsartV1Flag::rc_w0 & ~mask; }
    /// The clearing sequence of PE, FE, NE, ORE and IDLE. It takes the character
    /// in DATAR with it.
    static void clear_by_read() {
        touch(regs().STATR);
        touch(regs().DATAR);
    }
    /// The receive errors that stand, cleared by the sequence when there are any:
    /// the character in DATAR then goes with them.
    static uint16_t take_errors() {
        const uint32_t errors = regs().STATR & WchUsartV1Flag::receive_errors;
        if (errors != 0u) {
            touch(regs().DATAR);
        }
        return static_cast<uint16_t>(errors);
    }
    static bool tx_empty() { return (regs().STATR & Statr::txe) != 0u; }
    static bool tx_complete() { return (regs().STATR & Statr::tc) != 0u; }
    static bool rx_ready() { return (regs().STATR & Statr::rxne) != 0u; }

    // --- the data ---
    static void write_data(uint8_t b) { regs().DATAR = b; }
    static void write_word(uint16_t v) { regs().DATAR = v & uint32_t{0x1FF}; }
    static uint8_t read_data() { return static_cast<uint8_t>(regs().DATAR); }
    static uint16_t read_word() { return static_cast<uint16_t>(regs().DATAR & 0x1FFu); }
    static Word* data_address() { return &regs().DATAR; }

    // --- the lot's registers ---
    /**
     * Whether this die has CTLR4 (18.10.8): its lot number says so, which no
     * register states, so the die is asked. An absent register may answer as a
     * mirror of another, so the word is read first - the real one holds nothing
     * outside its three bits - and then written on a disabled port alone, every
     * other register of the block compared before and after, and the block put
     * back through its reset line and the program's own words when one of them
     * moved. The answer is kept per instance; a port that is enabled answers
     * false without asking, and is asked again later.
     */
    static bool ctlr4_present()
        requires(has.lot_registers)
    {
        if (ctlr4_ != 0u) {
            return ctlr4_ == 1u;
        }
        Block& r = regs();
        if ((r.CTLR1 & Ctlr1::ue) != 0u) {
            return false;
        }
        constexpr uint32_t own = Ctlr4::ms_errie | Ctlr4::check_sel;
        const uint32_t word = r.CTLR4;
        if ((word & ~own) != 0u) {
            ctlr4_ = 2;
            return false;
        }
        const uint32_t statr = r.STATR;
        const uint32_t brr = r.BRR;
        const uint32_t c1 = r.CTLR1;
        const uint32_t c2 = r.CTLR2;
        const uint32_t c3 = r.CTLR3;
        const uint32_t gpr = r.GPR;
        const uint32_t probe = word ^ own;
        r.CTLR4 = probe;
        const bool took = (r.CTLR4 & own) == probe;
        const bool still = r.STATR == statr && r.BRR == brr && r.CTLR1 == c1 && r.CTLR2 == c2 && r.CTLR3 == c3 &&
                           r.GPR == gpr;
        if (took && still) {
            r.CTLR4 = word;
            ctlr4_ = 1;
            return true;
        }
        if (!still) {
            reset();
            r.BRR = brr;
            r.CTLR2 = c2;
            r.CTLR3 = c3;
            r.GPR = gpr;
            r.CTLR1 = c1;
        }
        ctlr4_ = 2;
        return false;
    }
    /// The die has been asked, and has it.
    static bool ctlr4_known()
        requires(has.lot_registers)
    {
        return ctlr4_ == 1u;
    }
    /// The check bit held at one or at zero instead of computed (18.10.8). False
    /// where the die has no CTLR4. The frame is configure()'s and is left as it
    /// is, and under one with a parity bit the CH32V303CBT6 holds the level in its
    /// receiver alone: what it sends is the computed bit (docs/wch/usart_v1.md).
    static bool mark_space(WchUsartV1MarkSpace m)
        requires(has.lot_registers)
    {
        if (!usart_mark_space_valid(m) || !ctlr4_present()) {
            return false;
        }
        regs().CTLR4 = (regs().CTLR4 & Ctlr4::ms_errie) | usart_ctlr4_check(m);
        return usart_mark_space_of(regs().CTLR4) == m;
    }
    static WchUsartV1MarkSpace mark_space()
        requires(has.lot_registers)
    {
        return ctlr4_known() ? usart_mark_space_of(regs().CTLR4) : WchUsartV1MarkSpace::off;
    }
    static bool mark_space_interrupt(bool on)
        requires(has.lot_registers)
    {
        if (!ctlr4_present()) {
            return false;
        }
        bits(regs().CTLR4, Ctlr4::ms_errie, on);
        return ((regs().CTLR4 & Ctlr4::ms_errie) != 0u) == on;
    }
    /// MS_ERR and RX_BUSY read as zero on a die without them.
    static bool mark_space_error()
        requires(has.lot_registers)
    {
        return (regs().STATR & Statr::ms_err) != 0u;
    }
    static bool receiving()
        requires(has.lot_registers)
    {
        return (regs().STATR & Statr::rx_busy) != 0u;
    }
    /// A word of seven, six or five data bits. On a disabled port alone; the
    /// field is written and read back, and false says the die did not keep it.
    static bool short_word(WchUsartV1ShortWord w)
        requires(has.lot_registers)
    {
        if (!usart_short_word_valid(w) || enabled()) {
            return false;
        }
        const uint32_t field = usart_ctlr1_short_word(w);
        regs().CTLR1 = (regs().CTLR1 & ~Ctlr1::m_ext) | field;
        if ((regs().CTLR1 & Ctlr1::m_ext) != field) {
            regs().CTLR1 = regs().CTLR1 & ~Ctlr1::m_ext;
            return false;
        }
        return true;
    }
    static WchUsartV1ShortWord short_word()
        requires(has.lot_registers)
    {
        return static_cast<WchUsartV1ShortWord>(Ctlr1::m_ext.in(regs().CTLR1));
    }

private:
    /// The mode bits an instance without the mode reserves: never asked there.
    static constexpr uint32_t clken = has.synchronous ? uint32_t{Ctlr2::clken} : 0u;
    static constexpr uint32_t scen = has.smartcard ? uint32_t{Ctlr3::scen} : 0u;

    static bool excluded(uint32_t ctlr2, uint32_t ctlr3) {
        return (regs().CTLR2 & ctlr2) != 0u || (regs().CTLR3 & ctlr3) != 0u;
    }
    static bool running() { return (regs().CTLR1 & (Ctlr1::te | Ctlr1::re)) != 0u; }

    [[gnu::always_inline]] static void bits(Word& r, uint32_t mask, bool on) {
        if (on) {
            r = r | mask;
        } else {
            r = r & ~mask;
        }
    }

    /// 0 = the die was not asked, 1 = CTLR4 is there, 2 = it is not.
    static inline uint8_t ctlr4_ = 0;
};

// ---- the transport ----------------------------------------------------------------

/// What a Uart may be told beyond its rings and its engines. The defaults are a
/// console's. A family may give the frame a template parameter of its own
/// beside these; `format` then stays at its default here.
template <typename C>
struct WchUsartV1Options {
    WchUsartV1Format format{};
    /// One wire: the TX pad both ways, the RX pad released (18.5).
    bool half_duplex = false;
    /// The column's RTS pad says whether the receiver can take a character, its
    /// CTS pad holds the transmitter back (18.10.6). RTS rises while DATAR is
    /// full, which covers a handler or a channel that comes late and not a
    /// consumer that stops reading: the handler empties DATAR whatever the ring
    /// holds, and the channel writes on. The ring is sized for the consumer.
    bool rts = false;
    bool cts = false;
    /// The receive engine's rank among its controller's channels: DATAR holds
    /// one character, and a channel served late loses the next one
    /// (docs/design/dma.md).
    typename C::DmaPriority rx_priority = C::dma_level_loses;
};

/// A DMA engine a slot takes: nothing, or the family's own for that direction.
template <typename E, typename C>
concept WchUsartV1TxEngine =
    (!E::present) || requires(volatile void* data, std::span<const uint8_t> run, uint32_t word) {
        { E::template arm<void>(data, C::dma_level_waits) } -> std::same_as<bool>;
        { E::block_flags() } -> std::same_as<uint32_t>;
        { E::service(word) } -> std::same_as<uint8_t>;
        { E::claim() } -> std::same_as<bool>;
        E::unclaim();
        { E::launch(run) } -> std::same_as<bool>;
        { E::complete() } -> std::convertible_to<uint32_t>;
        E::abandon();
        E::stop();
    };
template <typename E, typename C>
concept WchUsartV1RxEngine =
    (!E::present) || requires(volatile void* data, uint8_t (&storage)[64], uint32_t word, uint8_t marks) {
        { E::template arm_ring<void>(data, storage, C::dma_level_loses) } -> std::same_as<bool>;
        { E::block_flags() } -> std::same_as<uint32_t>;
        { E::service(word) } -> std::same_as<uint8_t>;
        { E::remaining() } -> std::same_as<uint32_t>;
        { E::idle() } -> std::same_as<bool>;
        E::count_marks(marks);
        E::abandon();
        E::stop();
    };

/// The receive ring a transport keeps: a SkipRing, which the handler pushes
/// into and tells when it lost a byte, or with an engine the CONSUMER HALF of a
/// ring the channel itself writes, over a storage array the transport owns. A
/// partial specialization and not std::conditional_t, because naming
/// HardwareRing over no engine would be checked even in the arm not taken.
template <bool engine, typename Owner, uint16_t size, typename Engine, typename P>
struct WchUsartV1RxRing {
    using type = SkipRing<uint8_t, size, P>;
};
template <typename Owner, uint16_t size, typename Engine, typename P>
struct WchUsartV1RxRing<true, Owner, size, Engine, P> {
    static_assert(size >= 2u && size <= 0x8000u && (size & (size - 1u)) == 0u,
                  "brio Uart: a receive engine runs the whole receive ring as one circular "
                  "block - a power of two, 2..32768 bytes");
    /// Where the channel's address counter turns at 64 KB the storage is aligned
    /// to its own size, so no place the linker chooses straddles the turn.
    alignas(Engine::bounded_to_64k ? size : 1u) static inline uint8_t storage[size]{};
    using type = HardwareRing<storage, Engine>;
};

/**
 * The interrupt-driven serial port: a ByteTransport for print() and
 * LineReader. Never an object: `constexpr Serial serial;` is a tag that names
 * the type to a function. `C` is the family's table and `Res` the instance; `P`
 * the platform, whose atomic_width decides how the rings share their indices
 * with the handler; `code` the remap code of the pads' column. The engines are
 * the program's to name, and which channel each may sit on is checked here.
 */
template <typename C, typename Res, typename P, uint16_t rx_size, uint16_t tx_size, typename TxEngine,
          typename RxEngine, uint8_t code, WchUsartV1Options<C> opts, typename Placement = InFlash>
class WchUsartV1Uart {
    using S = Res;
    using Chip = C;
    using PinSel = typename Chip::PinSel;
    using Guard = typename P::CriticalSection;
    using Block = typename Res::Block;
    using Ctlr1 = WchUsartV1Regs::Ctlr1;
    using Ctlr3 = WchUsartV1Regs::Ctlr3;
    using Flag = WchUsartV1Flag;

    static constexpr auto pads_of_column = Chip::template column<S::number>(code);
    static constexpr PinSel tx_pad = pads_of_column.tx;
    static constexpr PinSel rx_pad = pads_of_column.rx;
    static constexpr PinSel rts_pad = pads_of_column.rts;
    static constexpr PinSel cts_pad = pads_of_column.cts;

    template <typename E, bool transmit>
    static consteval bool placed() {
        if constexpr (E::present) {
            return Chip::template engine_placed<E, S::number, transmit>();
        } else {
            return true;
        }
    }
    static consteval bool engines_distinct() {
        if constexpr (TxEngine::present && RxEngine::present) {
            return TxEngine::controller != RxEngine::controller || TxEngine::channel != RxEngine::channel;
        } else {
            return true;
        }
    }

    static_assert(uart_format_valid(opts.format) && opts.format.bits != WchUsartV1Bits::nine,
                  "brio Uart: the rings carry bytes - seven data bits with a parity bit, or eight, "
                  "with or without one; nine-bit words are the resource's write_word()/read_word()");
    static_assert(!RxEngine::present || opts.format.bits != WchUsartV1Bits::seven,
                  "brio Uart: the receive engine moves DATAR's low byte whole, and a seven-bit frame's "
                  "parity bit is that byte's bit 7 (18.2) - the ring would hand it on as data; a port "
                  "with a receive engine runs eight data bits");
    static_assert(Chip::template column_exists<S::number>(code),
                  "brio Uart: no such column of pads for this instance on this part - the remap field "
                  "has no such code, or the package does not bring the column's TX out on a pin of its "
                  "own (the family's afio.hpp and the part's table)");
    static_assert(opts.half_duplex || Chip::bonded(rx_pad),
                  "brio Uart: this part's package does not bring out the column's RX pad");
    static_assert(!(opts.rts || opts.cts) || S::has.flow_control,
                  "brio Uart: this instance is a UART, with no RTS and no CTS (the part's table)");
    static_assert(!opts.rts || Chip::drives(rts_pad),
                  "brio Uart: this part's package does not bring the column's RTS pad out on a pin of its own");
    static_assert(!opts.cts || Chip::bonded(cts_pad),
                  "brio Uart: this part's package does not bring out the column's CTS pad");
    static_assert(sizeof(TxEngine) > 0 && sizeof(RxEngine) > 0,
                  "the engine slots must name a complete type: a DmaTxEngine / DmaRxEngine of the "
                  "family's dma.hpp, or NoDmaEngine (the default)");
    static_assert(WchUsartV1TxEngine<TxEngine, Chip> && WchUsartV1RxEngine<RxEngine, Chip>,
                  "brio Uart: an engine slot takes the family's DmaTxEngine or DmaRxEngine, the first "
                  "for transmit and the second for receive");
    static_assert(engines_distinct(), "brio Uart: the two engines must not share a DMA channel");
    static_assert(placed<TxEngine, true>(),
                  "brio Uart: the transmit engine is not on the DMA channel this instance's transmit "
                  "request is wired to (the family's table of DMA requests)");
    static_assert(placed<RxEngine, false>(),
                  "brio Uart: the receive engine is not on the DMA channel this instance's receive "
                  "request is wired to (the family's table of DMA requests)");
    static_assert(RxEngine::present || opts.rx_priority == Chip::dma_level_loses,
                  "brio Uart: rx_priority ranks the receive engine's channel - this port has no receive engine");
    static_assert(HotPlacement<Placement, P>,
                  "brio Uart: the placement is util/placement.hpp's InFlash (the default) or InRam, and "
                  "InRam only on a platform whose linker scripts place .fast_text");
    static_assert(!std::is_same_v<Placement, InRam> || TxEngine::present || Chip::isr_placed,
                  "brio Uart: InRam places the DMA vector's body for the transmit engine's block boundary - "
                  "a port without a transmit engine has nothing to place on this family (a program that "
                  "wants isr() in SRAM places the vector)");

    using RxStore = WchUsartV1RxRing<RxEngine::present, WchUsartV1Uart, rx_size, RxEngine, P>;

    // --- the state ---
    static inline typename RxStore::type rx_{};
    static inline Ring<uint8_t, tx_size, P> tx_{};
    using TxIndex = typename decltype(tx_)::index_t;
    static inline uint32_t baud_ = 0;
    /// The transmit edge, raised by isr() and taken by tx_drained().
    static inline volatile bool tx_drained_ = false;
    /// The receive edge's gate under an engine: open once the consumer has found
    /// the ring empty, shut by the vector that tells it.
    static inline volatile bool rx_drained_ = true;
    /// The vector's state under a receive engine: waiting for a frame, the
    /// channel's count when that wait began, the errors already counted while
    /// that count stands, and the entries that found it unmoved with a character
    /// to take.
    static inline volatile bool rx_waiting_ = false;
    static inline volatile uint16_t rx_at_ = 0;
    static inline uint8_t rx_counted_ = 0;
    static inline uint8_t rx_unmoved_ = 0;
    /// The vector gave the channel up; the consumer's look restarts it.
    static inline volatile bool rx_given_up_ = false;
    /// What an engine's ring lost behind the view's back: overruns, restarts.
    static inline volatile uint32_t rx_lost_ = 0;

    // The counters, saturating; the vector's to write.
    static inline volatile uint16_t rx_overruns_ = 0;
    static inline volatile uint16_t frame_errors_ = 0;
    static inline volatile uint16_t parity_errors_ = 0;
    static inline volatile uint16_t noise_errors_ = 0;
    static inline volatile uint16_t hw_overruns_ = 0;
    static inline volatile uint16_t dma_faults_ = 0;

    /// Always inline: a call would make a handler that has none save every
    /// caller-saved register, the twenty of the F extension with them on a
    /// CH32V303.
    [[gnu::always_inline]] static void bump(volatile uint16_t& counter) {
        const uint16_t v = counter;
        if (v != 0xFFFFu) {
            counter = static_cast<uint16_t>(v + 1u);
        }
    }

    /// STATR written so that TC alone goes down.
    static constexpr uint32_t clears_tc = Flag::rc_w0 & ~Flag::tc;
    /// The entries a character may stand in DATAR before the channel that should
    /// take it is given up (rx_unmoved()).
    static constexpr uint8_t rx_stall_entries = 255;

public:
    constexpr WchUsartV1Uart() = default;   // a tag instance: constexpr Uart<1, P> serial;

    using Resource = S;
    /// The requests this port's engines serve, the owners its engines claim their
    /// channels for (util/dma_owner.hpp).
    using TxOwner = DmaOwner<DmaPeriph::usart, S::number, DmaSignal::tx>;
    using RxOwner = DmaOwner<DmaPeriph::usart, S::number, DmaSignal::rx>;
    static_assert(Chip::template engine_claimed<TxEngine, TxOwner>());
    static_assert(Chip::template engine_claimed<RxEngine, RxOwner>());

    static constexpr uint8_t number = S::number;
    static constexpr uint8_t remap_code = code;
    static constexpr auto pads = Chip::template pads<S::number>(code);
    static constexpr auto column = pads_of_column;
    static constexpr WchUsartV1Options<Chip> options = opts;
    static constexpr bool has_tx_engine = TxEngine::present;
    static constexpr bool has_rx_engine = RxEngine::present;
    using Tx = typename Chip::template Pad<tx_pad>;
    using Rx = typename Chip::template Pad<rx_pad>;
    using Rts = typename Chip::template Pad<rts_pad>;
    using Cts = typename Chip::template Pad<cts_pad>;

    static Block& regs() { return S::regs(); }

    /**
     * Open the port: the divisor, the gate and the reset, the pads, the frame,
     * the engines, and the enables last. False, and no register of the port
     * written, for a divisor outside 16..65535 and for a column whose pads the
     * debug port holds; false with the port left disabled for a receive ring the
     * engine cannot run. A port that answered false drains nothing: what is
     * written to it stays in the ring. Waits for nothing.
     *
     * A running port may be opened again: the reset takes its flags away before
     * the rings are emptied, so an entry in between finds nothing to do.
     */
    template <typename Clock>
    static bool init(Clock clock, uint32_t baud) {
        static_assert(WchUsartV1ChipClock<Chip, Clock, S::number>, "the family's clock type, whose bus rates its table reads");
        static_assert(clock_follows<Clock, WchUsartV1Uart>(),
                      "brio Uart: the baud divisor is derived from the bus clock, so a dynamic clock "
                      "must list this port among its users");
        const uint32_t brr = divisor_for(Chip::template bus_hz<S::number>(clock), baud);
        if (!wch_usart_v1_divisor_valid(brr) || Chip::template column_taken<S::number, code>()) {
            return false;
        }
        S::bus_clock(true);
        S::reset();
        if constexpr (code != 0u || Chip::routes_reset_column) {
            (void)S::remap(code);
        }
        Chip::template tx_pad<tx_pad>(opts.half_duplex);
        if constexpr (!opts.half_duplex) {
            Chip::template rx_pad<rx_pad>();
        }
        if constexpr (opts.rts) {
            Chip::template rts_pad<rts_pad>();
        }
        if constexpr (opts.cts) {
            Chip::template cts_pad<cts_pad>();
        }

        baud_ = baud;
        tx_.clear();
        tx_drained_ = false;
        rx_.clear();
        clear_errors();

        Block& r = regs();
        r.BRR = brr;
        if constexpr (opts.format.stop != WchUsartV1Stop::one) {
            r.CTLR2 = usart_ctlr2_stop(opts.format.stop);
        }
        constexpr uint32_t ctlr3 = (has_tx_engine ? uint32_t{Ctlr3::dmat} : 0u) |
                                   (has_rx_engine ? Ctlr3::dmar | Ctlr3::eie : 0u) |
                                   (opts.half_duplex ? uint32_t{Ctlr3::hdsel} : 0u) |
                                   (opts.rts ? uint32_t{Ctlr3::rtse} : 0u) | (opts.cts ? uint32_t{Ctlr3::ctse} : 0u);
        if constexpr (ctlr3 != 0u) {
            r.CTLR3 = ctlr3;
        }
        if constexpr (has_rx_engine) {
            rx_waiting_ = false;
            rx_drained_ = true;
            rx_given_up_ = false;
            if (!RxEngine::template arm_ring<RxOwner>(S::data_address(), RxStore::storage, opts.rx_priority)) {
                return false;
            }
        }
        if constexpr (has_tx_engine) {
            (void)TxEngine::template arm<TxOwner>(S::data_address(), Chip::dma_level_waits);
        }
        r.CTLR1 = usart_ctlr1_format(opts.format) | Ctlr1::ue | Ctlr1::te | Ctlr1::re |
                  (has_rx_engine ? Ctlr1::idleie | Ctlr1::peie : uint32_t{Ctlr1::rxneie});
        [[maybe_unused]] static constexpr NeedsVector<static_cast<uint32_t>(S::irq)> vector_need{};
        Chip::Interrupts::enable(S::irq);
        return true;
    }

    /// The body of each engine's channel vector, one body for both: a block's end
    /// releases its bytes and starts the next block; the receive ring's marks
    /// count the laps and tell a stream with no silence in it. True for the
    /// receive edge, as isr(). A transfer error is counted (dma_faults()): a
    /// failed transmit block keeps its bytes in the ring for the next write to
    /// start again, a failed receive ring is started again by the consumer's
    /// next look.
    [[gnu::always_inline]] static bool dma_isr() {
        return Hot<Placement>::run([] { return dma_entry(); });
    }

    /// Ask the receive ring whether its consumer has something to do. NOBODY
    /// NEEDS TO ASK: isr() and dma_isr() report the edge, and a program posts on
    /// their answer. This is the same gate seen from the main context, shared
    /// with the vectors: true when bytes wait and the consumer has found the ring
    /// empty since the last true, from a vector or from here. So a program that
    /// drops the vectors' answer and asks here alone can miss a burst: the edge a
    /// vector took is not told a second time. It also starts again a channel a
    /// fault stopped, as every read verb does. False without an engine. Main
    /// context.
    static bool harvest() {
        if constexpr (!has_rx_engine) {
            return false;
        } else {
            restart_if_stopped();
            Guard guard;
            if (!rx_drained_ || rx_.waiting() == 0u) {
                return false;
            }
            rx_drained_ = false;
            return true;
        }
    }

    /// Blocks and rings a transfer error ended, and receive channels given up.
    static uint16_t dma_faults() { return dma_faults_; }

    // --- the rate ---
    /// The baud asked for last; 0 on a closed port.
    static uint32_t baud() { return baud_; }
    static constexpr uint32_t divisor_for(uint32_t bus_hz, uint32_t baud) { return wch_usart_v1_divisor(bus_hz, baud); }
    static constexpr uint32_t min_hz_for(uint32_t baud) { return wch_usart_v1_min_hz(baud); }
    static constexpr bool can_baud(uint32_t bus_hz, uint32_t baud) {
        return wch_usart_v1_divisor_valid(divisor_for(bus_hz, baud));
    }
    static uint32_t actual_baud(uint32_t bus_hz) { return S::actual_baud(bus_hz); }

    /// The frames still on their way when the transmit edge is told: one in the
    /// shift register, one in DATAR.
    static constexpr uint8_t tx_tail_frames = 2;

    // --- a dynamic clock's user (util/clock.hpp); `hz` is the core clock ---
    static constexpr bool serves(uint32_t) { return true; }
    /// Busy while a byte is on its way out. What arrives across the change is the
    /// peer's to hold back. A closed port is ready.
    static ClockReady prepare(uint32_t hz) {
        if (!S::enabled()) {
            return ClockReady::ready;
        }
        if (!can_baud(Chip::template bus_hz_at<S::number>(hz), baud_)) {
            return ClockReady::cannot;
        }
        return tx_idle() ? ClockReady::ready : ClockReady::busy;
    }
    static void commit(uint32_t hz) {
        if (!S::enabled()) {
            return;
        }
        const uint32_t brr = divisor_for(Chip::template bus_hz_at<S::number>(hz), baud_);
        if (wch_usart_v1_divisor_valid(brr)) {
            regs().BRR = brr;
        }
    }
    /// The clock fell without asking: follow it, whatever is on the wire.
    static bool fail_over(uint32_t hz) {
        const bool follows = prepare(hz) != ClockReady::cannot;
        if (follows) {
            commit(hz);
        }
        return follows;
    }

    /// Another rate for an open port, `hz` being the core clock. Never waits:
    /// busy until the transmitter is idle.
    static BaudChange set_baud(uint32_t hz, uint32_t baud) {
        if (!S::enabled()) {
            return BaudChange::closed;
        }
        const uint32_t brr = divisor_for(Chip::template bus_hz_at<S::number>(hz), baud);
        if (!wch_usart_v1_divisor_valid(brr)) {
            return BaudChange::unreachable;
        }
        if (!tx_idle()) {
            return BaudChange::busy;
        }
        regs().BRR = brr;
        baud_ = baud;
        return BaudChange::done;
    }

    /// The body of the instance's vector. True when the receive ring went from
    /// empty to not empty; under a receive engine, when the consumer is to look.
    [[gnu::always_inline]] static bool isr() {
        if constexpr (Chip::isr_placed) {
            return Hot<Placement>::run([] { return isr_entry(); });
        } else {
            return isr_entry();
        }
    }

    // --- the transmit side ---
    /// Queue one byte. False, and nothing queued, when the ring is full. Never
    /// waits.
    static bool write_byte(uint8_t b) {
        check_one_writer<WchUsartV1Uart>();   // debug builds: the claimed transport's one writer
        if (!tx_.push(b)) {
            if constexpr (has_tx_engine) {
                pump_tx();   // a block a transfer error ended left its bytes here
            }
            return false;
        }
        if constexpr (has_tx_engine) {
            pump_tx();
        } else {
            arm_txe();
        }
        return true;
    }

    /// Queue what fits of a run and say how many bytes that was. The bytes are
    /// copied: the caller's buffer is free when this returns. Never waits.
    /// Without an engine TXEIE is armed behind the first byte, so that the wire
    /// starts while the rest is copied, and once more behind the last, the
    /// handler having perhaps run the ring dry in between; with one the run is
    /// copied whole, a block being what the engine starts on.
    static uint32_t write_bulk(std::span<const uint8_t> src) {
        check_one_writer<WchUsartV1Uart>();
        uint32_t queued = 0;
        if constexpr (!has_tx_engine) {
            if (src.empty() || !tx_.push(src[0])) {
                return 0;
            }
            arm_txe();
            queued = 1;
        }
        while (queued < src.size()) {
            const auto room = tx_.write_span();
            if (room.empty()) {
                break;
            }
            const uint32_t want = static_cast<uint32_t>(src.size()) - queued;
            const uint32_t take = want < room.size() ? want : static_cast<uint32_t>(room.size());
            const uint8_t* from = src.data() + queued;
            uint8_t* to = room.data();
            if ((has_tx_engine || Chip::copy_without_engine) && tx_size >= Chip::copy_crossover &&
                take >= Chip::copy_crossover) {
                (void)memcpy(to, from, take);
            } else {
                // Two pointers and the test at the bottom: a load, a store, two
                // steps and a branch a byte. `take` is at least one here.
                uint8_t* const end = to + take;
                do {
                    *to++ = *from++;
                } while (to != end);
            }
            tx_.publish(static_cast<TxIndex>(take));
            queued += take;
        }
        if constexpr (has_tx_engine) {
            pump_tx();
        } else if (queued > 1u) {
            arm_txe();
        }
        return queued;
    }

    /// THE WIRE IS IDLE: nothing queued, no block in flight, and the last frame's
    /// stop bit off the pad (STATR.TC). A block holds its run in the ring until
    /// it ends, and the ring's last byte is written by isr(), which takes TC down
    /// behind it, so the flag never answers from a frame before that one. With
    /// bytes in the ring it reads no register; with none it reads STATR, which
    /// arms the clear the file's header speaks of.
    static bool tx_idle() { return tx_.empty() && (regs().STATR & Flag::tc) != 0u; }

    /// The bytes write_bulk() would take now (util/stream.hpp's RoomSink). It
    /// grows a byte at a time, or with an engine a block at a time.
    static uint32_t tx_room() { return tx_.room(); }
    static constexpr uint32_t tx_capacity() { return decltype(tx_)::capacity(); }

    /// The transmit edge, told once (util/stream.hpp's EdgeSink): true when isr()
    /// has run the ring dry since the last true. The glue reads it behind isr(),
    /// in the instance's vector, engine or not; at most tx_tail_frames frames are
    /// then still on their way.
    [[gnu::always_inline]] static bool tx_drained() {
        const bool drained = tx_drained_;
        if (drained) {
            tx_drained_ = false;
        }
        return drained;
    }

    // --- the receive side ---
    /// The next byte, false with none. With a receive engine also false for a
    /// byte the channel wrote over while it was read, which rx_overruns() counts.
    static bool read_byte(uint8_t& b) {
        if constexpr (has_rx_engine) {
            const std::span<const uint8_t> run = look();
            if (run.empty()) {
                return false;
            }
            b = run[0];
            return rx_.consume(1u);
        } else {
            const auto v = rx_.pop();
            if (!v) {
                return false;
            }
            b = *v;
            return true;
        }
    }

    /// The oldest contiguous run of received bytes, in place, the caller's until
    /// consume(). Empty with none. With a receive engine an empty answer also
    /// opens the edge's gate again, and a stopped ring is started here.
    static std::span<const uint8_t> read_span() {
        if constexpr (has_rx_engine) {
            return look();
        } else {
            return rx_.read_span();
        }
    }

    /// Release the first `count` bytes of read_span(), clamped to what is queued.
    /// With a receive engine the release also JUDGES the run: false for one the
    /// channel wrote over while it was held.
    static auto consume(uint32_t count) {
        if constexpr (has_rx_engine) {
            return rx_.consume(count);
        } else {
            constexpr uint32_t most = decltype(rx_)::capacity();
            rx_.consume(static_cast<typename decltype(rx_)::index_t>(count < most ? count : most));
        }
    }

    static auto rx_pending() { return rx_.count(); }

    /// The gaps in the stream the receive ring hands out, since the program
    /// started, never cleared: util/stream.hpp's SkippingSource, the epoch
    /// util/line_reader.hpp compares at every run.
    static uint32_t rx_skips() {
        if constexpr (has_rx_engine) {
            return rx_.skips() + rx_lost_;
        } else {
            return rx_.skips();
        }
    }

    /// What the receive side lost for want of room: without an engine a byte a
    /// count, with one a LAP the consumer did not keep up with, or a run written
    /// over while it was held.
    static uint16_t rx_overruns() {
        if constexpr (has_rx_engine) {
            const uint32_t laps = rx_.overruns();
            return laps > 0xFFFFu ? uint16_t{0xFFFF} : static_cast<uint16_t>(laps);
        } else {
            return rx_overruns_;
        }
    }
    static uint16_t frame_errors() { return frame_errors_; }
    static uint16_t parity_errors() { return parity_errors_; }
    static uint16_t noise_errors() { return noise_errors_; }
    static uint16_t hw_overruns() { return hw_overruns_; }

    /// Every counter to zero, the engines' faults with them. It races a vector
    /// that counts meanwhile.
    static void clear_errors() {
        if constexpr (has_rx_engine) {
            rx_.clear_overruns();
        } else {
            rx_overruns_ = 0;
        }
        frame_errors_ = 0;
        parity_errors_ = 0;
        noise_errors_ = 0;
        hw_overruns_ = 0;
        if constexpr (has_tx_engine || has_rx_engine) {
            dma_faults_ = 0;
        }
    }

    /// Close the port and give its pads back: the interrupt off, the engines
    /// stopped, the pads released, the block disabled and its gate closed. The
    /// pads go before the enable does, so that the wire is not left to a stopped
    /// block. No reset pulse: a request DMAT or DMAR raised stays held until the
    /// next init() (the file's header). Both rings are emptied, and bytes still
    /// queued are not sent: a program that wants them out waits for tx_idle()
    /// first. Main context.
    static void release() {
        Chip::Interrupts::disable(S::irq);
        if constexpr (has_tx_engine) {
            TxEngine::stop();
        }
        if constexpr (has_rx_engine) {
            RxEngine::stop();
        }
        Tx::release();
        if constexpr (!opts.half_duplex) {
            Rx::release();
        }
        if constexpr (opts.rts) {
            Rts::release();
        }
        if constexpr (opts.cts) {
            Cts::release();
        }
        regs().CTLR1 = 0;
        S::bus_clock(false);
        if constexpr (has_rx_engine) {
            // The stopped channel's count stays where it was and is the ring's
            // head, so the tail goes to it: clear()'s two zeros would show the
            // bytes of the last lap as unread.
            (void)rx_.consume(RxStore::type::size);
        } else {
            rx_.clear();
        }
        tx_.clear();
        baud_ = 0;   // no rate: a look starts no channel (restart_if_stopped())
    }

private:
    [[gnu::always_inline]] static bool isr_entry() {
        Block& r = regs();
        uint32_t st;
        bool edge = false;
        if constexpr (has_rx_engine) {
            const bool waiting = rx_waiting_;
            const bool moved = waiting && count_now() != rx_at_;
            if (moved) {
                // A frame came, and nothing here reads STATR: behind the
                // channel's read it would arm the clear the next frame's own
                // read performs. Only a transmitter waiting for its turn asks.
                wait_for_the_end(r);
                edge = told();
                if ((r.CTLR1 & Ctlr1::txeie) == 0u) {
                    return edge;
                }
            }
            st = r.STATR;
            // An error is counted at the first status read that shows it: no
            // read of DATAR has come between two entries that find the count
            // unmoved.
            uint32_t fresh = st & Flag::receive_errors;
            if (waiting && !moved) {
                fresh &= ~uint32_t{rx_counted_};
            }
            if (fresh != 0u) {
                count_errors(fresh);
            }
            if (waiting && !moved) {
                rx_counted_ = static_cast<uint8_t>(rx_counted_ | fresh);
                edge = rx_unmoved(r, st);
            } else if ((st & (Flag::idle | Flag::receive_errors)) != 0u ||
                       (!moved && ((st & Flag::txe) == 0u || (r.CTLR1 & Ctlr1::txeie) == 0u))) {
                rx_counted_ = static_cast<uint8_t>(fresh);
                edge = rx_ended(r) || edge;
            }
        } else {
            st = r.STATR;
            // ORE raises RXNEIE's interrupt by itself (18.10.4), and only the
            // read of DATAR takes it down.
            if ((st & (Flag::rxne | Flag::ore)) != 0u) {
                const uint8_t b = static_cast<uint8_t>(r.DATAR & uart_data_mask(opts.format));
                if ((st & Flag::receive_errors) != 0u) {
                    count_errors(st);
                    rx_.lost();
                } else {
                    const bool was_empty = rx_.empty();
                    if (rx_.push(b)) {
                        edge = was_empty;
                    } else {
                        bump(rx_overruns_);
                        rx_.lost();
                    }
                }
            }
        }
        if ((st & Flag::txe) != 0u && (r.CTLR1 & Ctlr1::txeie) != 0u) {
            if constexpr (has_tx_engine) {
                r.CTLR1 = r.CTLR1 & ~Ctlr1::txeie;
                if (tx_.count() > 1u) {
                    (void)TxEngine::launch(next_run());   // DATAR is empty: a held request finds room
                    return edge;
                }
            }
            if (const auto next = tx_.pop()) {
                r.DATAR = *next;
                r.STATR = clears_tc;
                if constexpr (!has_tx_engine) {
                    return edge;
                }
            }
            if constexpr (has_tx_engine) {
                TxEngine::unclaim();
            } else {
                r.CTLR1 = r.CTLR1 & ~Ctlr1::txeie;
            }
            tx_drained_ = true;
        }
        return edge;
    }

    [[gnu::always_inline]] static bool dma_entry() {
        bool edge = false;
        uint32_t word = 0;
        if constexpr (has_tx_engine) {
            word = TxEngine::block_flags();
            const uint8_t f = TxEngine::service(word);
            if ((f & TxEngine::flag_error) != 0u) {
                tx_fault();
            } else if ((f & TxEngine::flag_complete) != 0u) {
                tx_block_done();
            }
        }
        if constexpr (has_rx_engine) {
            if constexpr (!has_tx_engine || !same_controller()) {
                word = RxEngine::block_flags();
            }
            const uint8_t f = RxEngine::service(word);
            if ((f & RxEngine::flag_error) != 0u) {
                rx_fault();
                rx_drained_ = false;
                edge = true;
            } else if (f != 0u) {
                RxEngine::count_marks(f);
                edge = told();
            }
        }
        return edge;
    }

    /// One flag word serves both engines where they sit on one controller.
    static consteval bool same_controller() {
        if constexpr (has_tx_engine && has_rx_engine) {
            return TxEngine::controller == RxEngine::controller;
        } else {
            return true;
        }
    }

    // The two faults, out of line: no correct program's path.
    [[gnu::noinline]] static void tx_fault() {
        (void)TxEngine::abandon();
        bump(dma_faults_);
    }
    // A receive channel that stopped leaves the state a channel given up has (see
    // rx_unmoved()), with every receive interrupt down: the characters that go on
    // coming would raise them all and nothing would answer. One failure, one count.
    [[gnu::noinline]] static void rx_fault() {
        (void)RxEngine::abandon();
        bump(dma_faults_);
        Block& r = regs();
        r.CTLR1 = r.CTLR1 & ~(Ctlr1::rxneie | Ctlr1::idleie | Ctlr1::peie);
        r.CTLR3 = r.CTLR3 & ~Ctlr3::eie;
        rx_waiting_ = true;
        rx_at_ = count_now();
        rx_unmoved_ = rx_stall_entries;
        rx_given_up_ = true;
    }

    // --- the transmit engine ---
    /// The next block: the ring's contiguous run, less the last byte the ring
    /// holds, which is isr()'s. Asked with two bytes queued at least.
    [[gnu::always_inline]] static std::span<const uint8_t> next_run() {
        const std::span<const uint8_t> run = tx_.read_span();
        return run.size() == tx_.count() ? run.first(run.size() - 1u) : run;
    }

    /// A block's end, in the channel's vector. Its last byte has just gone into
    /// DATAR and every request it raised was answered, so the next block may
    /// start with DATAR full: its first beat waits for TXE. With one byte left
    /// the engine stays claimed and the TXE entry writes it.
    [[gnu::always_inline]] static void tx_block_done() {
        tx_.consume(static_cast<TxIndex>(TxEngine::complete()));
        const uint32_t left = tx_.count();
        if (left == 0u || !TxEngine::claim()) {
            return;
        }
        if (left == 1u) {
            regs().CTLR1 = regs().CTLR1 | Ctlr1::txeie;
        } else {
            (void)TxEngine::launch(next_run());
        }
    }

    /// The writer's nudge: hand a free engine what the ring holds. THE MASK
    /// COVERS THE CLAIM AND NOTHING ELSE: a claimed engine is not running and
    /// cannot end a block under this. The block starts here when there is one
    /// and DATAR is empty; otherwise the TXE entry starts it, or writes the only
    /// byte.
    static void pump_tx() {
        if constexpr (has_tx_engine) {
            {
                Guard guard;
                if (!TxEngine::claim()) {
                    return;
                }
            }
            const uint32_t queued = tx_.count();
            if (queued == 0u) {
                TxEngine::unclaim();
            } else if (queued > 1u && (regs().STATR & Flag::txe) != 0u) {
                (void)TxEngine::launch(next_run());
            } else {
                arm_txe();
            }
        }
    }

    /// Arm TXEIE from the main context. The vector rewrites CTLR1 under a receive
    /// engine, so there the read-modify-write is masked; elsewhere the vector
    /// only ever takes TXEIE down, and a store that sets it again is right.
    [[gnu::always_inline]] static void arm_txe() {
        if constexpr (has_rx_engine) {
            Guard guard;
            regs().CTLR1 = regs().CTLR1 | Ctlr1::txeie;
        } else {
            regs().CTLR1 = regs().CTLR1 | Ctlr1::txeie;
        }
    }

    // --- the receive engine ---
    [[gnu::always_inline]] static uint16_t count_now() { return static_cast<uint16_t>(RxEngine::remaining()); }

    /// The consumer's look: a stopped ring is started first; a look that finds
    /// the ring empty opens the edge's gate and looks again, so a byte that
    /// landed before the gate opened is in this run and one after it raises the
    /// edge.
    static std::span<const uint8_t> look() {
        restart_if_stopped();
        std::span<const uint8_t> run = rx_.read_span();
        if (run.empty()) {
            rx_drained_ = true;
            std::atomic_signal_fence(std::memory_order_seq_cst);
            run = rx_.read_span();
        }
        return run;
    }

    /// Start a ring a transfer error stopped, or a channel the vector gave up,
    /// from its first element: the unread bytes are gone, which rx_skips() says.
    /// A closed port's channel is stopped too and stays so: baud_ is 0 there.
    static void restart_if_stopped() {
        if constexpr (has_rx_engine) {
            if ((RxEngine::idle() || rx_given_up_) && baud_ != 0u) {
                rx_given_up_ = false;
                (void)RxEngine::template arm_ring<RxOwner>(S::data_address(), RxStore::storage, opts.rx_priority);
                rx_.clear();
                Guard guard;
                rx_lost_ = rx_lost_ + 1u;
                rx_waiting_ = false;
                regs().CTLR1 = (regs().CTLR1 & ~Ctlr1::rxneie) | Ctlr1::idleie | Ctlr1::peie;
                regs().CTLR3 = regs().CTLR3 | Ctlr3::eie;
            }
        }
    }

    /// The edge's gate, for the vectors: true once per idle-to-busy transition of
    /// the consumer. They call it where the channel has written since the
    /// consumer was last told, or is about to.
    [[gnu::always_inline]] static bool told() {
        if (rx_drained_) {
            rx_drained_ = false;
            return true;
        }
        return false;
    }

    [[gnu::always_inline]] static void count_errors(uint32_t st) {
        if ((st & Flag::fe) != 0u) { bump(frame_errors_); }
        if ((st & Flag::ne) != 0u) { bump(noise_errors_); }
        if ((st & Flag::pe) != 0u) { bump(parity_errors_); }
        if ((st & Flag::ore) != 0u) {
            bump(hw_overruns_);
            if constexpr (has_rx_engine) {
                rx_lost_ = rx_lost_ + 1u;
            }
        }
    }

    [[gnu::always_inline]] static void wait_for_the_end(Block& r) {
        rx_waiting_ = false;
        r.CTLR1 = (r.CTLR1 & ~Ctlr1::rxneie) | Ctlr1::idleie | Ctlr1::peie;
        r.CTLR3 = r.CTLR3 | Ctlr3::eie;
    }

    /// AN ENTRY WAITING FOR THE END. The status read has armed the clear, and the
    /// vector turns to waiting for a frame. An entry that showed neither an idle
    /// line nor an error, with no transmitter to explain it, is an idle line a
    /// status read elsewhere armed the clear of and a frame took before this
    /// ran: it is treated as the idle it was. A frame the channel takes before
    /// RXNEIE is armed raises nothing: the count is read before the arming and
    /// again behind it, and a difference is served at once. The edge is told
    /// behind the first read, so it covers every byte written by then.
    [[gnu::always_inline]] static bool rx_ended(Block& r) {
        rx_unmoved_ = 0;
        rx_waiting_ = true;
        const uint16_t at = count_now();
        rx_at_ = at;
        r.CTLR1 = (r.CTLR1 & ~(Ctlr1::idleie | Ctlr1::peie)) | Ctlr1::rxneie;
        r.CTLR3 = r.CTLR3 & ~Ctlr3::eie;
        bool edge = told();
        if (count_now() != at) {
            wait_for_the_end(r);
            edge = told() || edge;
        }
        return edge;
    }

    /**
     * AN ENTRY WAITING FOR A FRAME THAT FINDS THE COUNT WHERE IT WAS. No read of
     * DATAR has come since the wait's own status read, so the clear is armed
     * already and `st` costs nothing; and an error it shows is seen now or
     * never, because the channel's read takes every flag that stands.
     *
     * RXNE UP: the character is there and the channel has not taken it - it is
     * behind another one's burst, or it will not come. The edge is told ahead of
     * the byte, because the channel may take it between this and the handler's
     * return, and nothing would enter again. While RXNE stands under RXNEIE the
     * handler is entered again at once, and nothing here can stop that: the read
     * of DATAR is the channel's. So the entries are counted, and at
     * rx_stall_entries the channel is given up - stopped by a transfer error, or
     * frozen by a request another peripheral left held (docs/ch32vx03/dma.md):
     * a fault counted, RXNEIE down, the consumer told, whose look starts the
     * ring again.
     *
     * ORE UP AND RXNE DOWN: a starved channel took its character at last, and
     * the one the overrun lost never reached DATAR. ORE raises RXNEIE's
     * interrupt by itself (18.10.4) and would enter back to back with nothing
     * for the channel to move (measured on the CH32V203C8T6 and the
     * CH32X035F8U6). DATAR is read here, which finishes the clear. A character
     * that lands between the two loads is not lost by it: the core's read does
     * not withdraw the request, and the channel stores the byte (measured on the
     * CH32V203C8T6).
     */
    [[gnu::always_inline]] static bool rx_unmoved(Block& r, uint32_t st) {
        if ((st & Flag::rxne) == 0u) {
            if ((st & Flag::ore) != 0u) {
                touch(r.DATAR);
            } else if (count_now() == rx_at_) {
                return false;   // the transmitter's entry
            }
            wait_for_the_end(r);
            return told();
        }
        if (rx_unmoved_ == rx_stall_entries) {
            return false;   // given up already: the transmitter's entry
        }
        rx_unmoved_ = static_cast<uint8_t>(rx_unmoved_ + 1u);
        if (rx_unmoved_ != rx_stall_entries) {
            return told();
        }
        bump(dma_faults_);
        r.CTLR1 = r.CTLR1 & ~Ctlr1::rxneie;
        rx_given_up_ = true;
        rx_drained_ = false;
        return true;
    }
};

} // namespace brio
