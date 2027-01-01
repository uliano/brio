/*
 * usart_v2.hpp
 *
 * The driver of ST's USART, version 2 of the block: a serial port for a
 * program - the console it prints to, a line of commands, a byte stream to
 * another chip - and the other shapes the block can take: LIN, IrDA, a
 * smartcard, a synchronous master, one shared wire, a receiver that sleeps.
 * The block has a status register, a data register one character deep each
 * way and flags cleared by reading. The STM32F4 carries it; its table is
 * brio/stm32f4/usart.hpp, the registers are described in
 * brio/st/regs/usart_v2.hpp and the page is docs/st/usart_v2.md. A program
 * includes its family's header and writes the names that header gives.
 * docs/design/serial.md is the stack above.
 *
 *  UsartV2<Chip, n>       the resource: one instance, one verb per register
 *  (Usart<n>)             fact - the frame, the divisor with sixteen or eight
 *                         samples a bit, mute mode, LIN's break, one wire,
 *                         IrDA, the smartcard, the synchronous clock, RTS and
 *                         CTS, the DMA requests, every flag and every
 *                         interrupt enable;
 *  UsartV2Uart<Res, ...>  the task (a driver with state of its own, served
 *  (Uart<n, pins, ...>)   from the instance's interrupt): the byte transport
 *                         with a ring each way, util/stream.hpp's
 *                         ByteTransport, over which print() and
 *                         util/line_reader.hpp run.
 *
 * Section numbers are RM0390's (STM32F446), chapter 25; docs/st/usart_v2.md
 * maps them to the other manuals of the family.
 *
 * WHO CALLS WHAT, AND FROM WHERE. init() and release() are setup verbs: main(),
 * after the clock's and before interrupts are enabled globally. isr() is the
 * interrupt body: the program's handler for the instance's vector calls it and
 * nothing else does; with engines, dma_isr() is the body of each engine's own
 * vector. Both run to completion, as every interrupt handler does in brio. The
 * transmit verbs (write_byte(), write_bulk(), tx_room(), and print() over
 * them) and the receive verbs (read_byte(), read_bulk(), read_span() with
 * consume(), rx_pending(), harvest()) belong to the main context - setup, or
 * the handler of an active object, a brio object with an event queue the
 * kernel serves one event at a time - and never to an interrupt handler: each
 * ring has one producer and one consumer, and the interrupt body is the other
 * end of both. tx_drained() is read by the program's glue in the vector whose
 * body raised it. The resource's verbs have no guard of their own: a program
 * that drives Usart<n> beside a running Uart on the same instance owns the
 * ordering.
 *
 * WHAT WAITS. Nothing in the task waits, but for an engine's stop() inside
 * release() and init(), bounded by the family's DMA. set_baud() and a dynamic
 * clock's prepare() answer busy while a byte is still on its way out, the
 * drain being the caller's: the transmit edge, then tx_tail_frames frames.
 *
 * WHAT IS MASKED. TXEIE is armed through the chip's one-bit store, which a
 * handler cannot split; with a transmit engine the claim of the engine is
 * taken masked and the block starts with interrupts on (pump_tx()).
 *
 * THE RING'S LAST BYTE IS THE HANDLER'S, engine or not. TC says the wire has
 * fallen idle, and it is up from any earlier moment at which it did: before a
 * block, or inside one whose engine came late. An engine's writes of DR do not
 * take it down, and a TC written 0 at a block's start stands again if the frame
 * before ends ahead of the engine's first write. So an engine carries all but
 * the last byte the ring holds; the TXE entry behind the block writes that one
 * and then TC 0, with nothing between. A character then stands in DR or in the
 * shift register, so the next TC is its own.
 *
 * THE FLAGS ARE CLEARED BY SEQUENCES (25.6.1). PE, FE, NF, ORE and IDLE go by a
 * read of SR followed by a read of DR; TC by a read of SR followed by a write
 * of DR, or by a written 0; RXNE by a read of DR. So the handler reads SR
 * once, decides from that copy, and lets the access of DR do the clearing.
 *
 * TWO RINGS AND TWO EDGES. Bytes leave through a ring the TXE interrupt
 * drains: a write arms TXEIE, and the handler disarms it when the ring runs
 * dry, because TXE stands for as long as the transmitter is idle and would
 * re-enter the handler without end. They arrive into a ring RXNE fills. isr()
 * returns the receive edge, the ring gone from empty to not empty: one event a
 * transition and not one a byte. tx_drained() is the transmit side's.
 *
 * A BYTE THAT ARRIVED WITH AN ERROR IS DROPPED rather than pushed: a
 * corrupted byte in a line of text is worse than a gap, and a counter says it
 * happened. Noise alone (NF) keeps the byte and counts. A port that runs a
 * parity format says so in its type (the options' `parity`), and its receiver
 * then judges each word's parity itself as well as by SR.PE, which a write of
 * DR can clear while the port transmits (isr()).
 *
 * WITH A RECEIVE ENGINE THE RING IS THE CHANNEL'S. The engine writes the
 * receive storage lap after lap and is never armed again between bytes, so
 * nothing is lost between two runs: there are no runs. The consumer reads it
 * through util/ring.hpp's HardwareRing, whose producer index is the engine's
 * own count and the laps its vector counts. What the consumer can lose is a
 * lap it did not keep up with, which the view counts and reports as
 * rx_overruns(). A vector held off past half a lap finds both marks at one
 * entry and counts a lap more than they prove (ring_laps_of_marks()), so a
 * lap it missed is counted and skipped as well, never handed out as the
 * stream; the half lap's wire time is therefore the longest hold-off a ring
 * rides without a skip, and the ring is sized for it.
 *
 * UNDER A RECEIVE ENGINE THE CPU DOES NOT READ DR, since a read would take a
 * byte the engine was owed; so the engine's read is the second half of every
 * clear. A status read by the CPU followed by the engine's next read of DR
 * clears the flags that status read saw, and a flag raised after it survives
 * (measured on the STM32F446). Two things follow, both in the vector's design:
 * a flag stands until the next frame arrives, so the interrupt it raises is
 * disarmed until then, or it would re-enter for ever; and clearing IDLE that
 * way also forgets the idle the clearing frame armed, so a burst of one frame
 * after an idle the vector saw raises no IDLE of its own.
 *
 * THE BURST EDGE COMES FROM A VECTOR, never from a poll: with the receive
 * engine the USART's vector runs a machine of two states over those clears.
 * Waiting for the end, IDLEIE, PEIE and EIE are armed: an idle line or an
 * error enters, the status read counts the errors and begins the clear, the
 * edge is reported, and the vector turns to waiting for a frame - those three
 * disarmed, RXNEIE armed. The engine still takes the byte, RXNE being its
 * request; the interrupt only says that one came and that its read finished
 * the clear. The next entry that finds the engine's count moved counts what
 * stands as new errors and, when none does, turns back to waiting for the end
 * and reports the edge again: the edge of a burst of one frame. The marks at
 * the half and the end of a lap report it too, so a stream that never falls
 * silent is told twice a lap. Two interrupts a burst, none a byte.
 *
 * WHAT A BURST IS is what IDLE says it is, and IDLE does not rise wherever the
 * line was idle for a frame: a sender faster than this receiver, after an idle
 * of about one frame, starts its next character before the idle frame is
 * counted (ES0298 2.13.1 and its twins, no workaround). The two bursts are
 * then told as one, at the next idle seen or at a mark. AND A RUN OF ERRORED
 * FRAMES COUNTS EVERY OTHER ONE: an error on the frame right after one the
 * vector counted is cleared by the engine's read of that frame, the flag
 * being the same bit. Errors with a clean frame between them count each.
 *
 * The pads are the program's: TX and RX with the alternate function the data
 * sheet gives them, RTS and CTS through the options. init() hands them over
 * before the enable, so that TE's idle frame lands on a pad the block already
 * drives; the RX pad gets a pull-up, so that a line nobody drives reads idle.
 */

#pragma once

#include <stdint.h>
#include <string.h>

#include <atomic>
#include <concepts>
#include <optional>
#include <span>

#include "kernel/platform.hpp"
#include "kernel/shared.hpp"
#include "st/chip.hpp"
#include "st/regs/usart_v2.hpp"
#include "st/usart_words.hpp"
#include "util/clock.hpp"
#include "util/dma_owner.hpp"
#include "util/ring.hpp"
#include "util/stream.hpp"

namespace brio {

// ---- the frame ------------------------------------------------------------------

/// The DATA bits of a character: a parity bit comes on top of them, and the
/// word on the wire is the two together.
enum class UsartV2Bits : uint8_t { seven = 7, eight = 8, nine = 9 };

/// The frame the two ends agree on. Defaults to 8N1. The half and the one and
/// a half stop bits are the smartcard's, and not every instance's.
struct UsartV2Format {
    UsartV2Bits bits = UsartV2Bits::eight;
    UartParity parity = UartParity::none;
    UartStop stop = UartStop::one;
};

/// CR1.M gives a word of eight or nine bits, the parity bit counted in
/// (25.4.7): seven data bits exist only with parity, nine only without.
constexpr bool uart_format_valid(const UsartV2Format& f) {
    if (f.bits == UsartV2Bits::seven) {
        return f.parity != UartParity::none;
    }
    if (f.bits == UsartV2Bits::nine) {
        return f.parity == UartParity::none;
    }
    return true;
}

/// CR1's M, PCE and PS for a format.
constexpr uint32_t usart_cr1_format(const UsartV2Format& f) {
    using Cr1 = UsartV2Regs::Cr1;
    uint32_t v = 0;
    const bool parity = f.parity != UartParity::none;
    if (f.bits == UsartV2Bits::nine || (f.bits == UsartV2Bits::eight && parity)) {
        v |= Cr1::m;
    }
    if (parity) {
        v |= Cr1::pce;
    }
    if (f.parity == UartParity::odd) {
        v |= Cr1::ps;
    }
    return v;
}

constexpr uint32_t usart_cr2_stop(UartStop s) { return UsartV2Regs::Cr2::stop.of(static_cast<uint32_t>(s)); }

/// The mask of the data bits a character carries in DR: the parity bit, when
/// there is one, is the receiver's to check and not the byte's.
constexpr uint16_t usart_v2_data_mask(const UsartV2Format& f) {
    return f.bits == UsartV2Bits::nine ? 0x1FFu : f.bits == UsartV2Bits::eight ? 0xFFu : 0x7Fu;
}

/// The interrupt receiver's check of a received word's parity, decided once
/// from the format (the task's isr() says why it exists): 0 with parity off,
/// otherwise one word. Its high half is the received word's mask: the data
/// bits and the parity bit, which takes the word's most significant bit
/// (25.6.2: bit 8 with M = 1, bit 7 with M = 0). Its low half is a table
/// indexed by the word folded to a nibble, whose bit is 1 where the parity is
/// wrong: 0x6996 has bit k set exactly where k has an odd count of ones, so
/// even parity is wrong there and odd parity everywhere else (0x9669).
constexpr uint32_t uart_parity_check(const UsartV2Format& f) {
    if (f.parity == UartParity::none) {
        return 0u;
    }
    const uint32_t word_mask = f.bits == UsartV2Bits::eight ? 0x1FFu : 0xFFu;
    const uint32_t wrong = f.parity == UartParity::even ? 0x6996u : 0x9669u;
    return (word_mask << 16) | wrong;
}

/// Whether the received word has the wrong parity under `check`
/// (uart_parity_check(), not zero): the word masked, folded to a nibble by
/// two shifts and exclusive ORs - the nibble's count of ones has the parity of
/// the word's - and the table's bit for that nibble. No loop, no call.
[[gnu::always_inline]] constexpr bool uart_parity_wrong(uint32_t check, uint32_t word) {
    uint32_t x = word & (check >> 16);
    x ^= x >> 8;
    x ^= x >> 4;
    return ((check >> (x & 0xFu)) & 1u) != 0u;
}

static_assert(uart_parity_check({}) == 0u);
// The data bits under a parity format, one bit below the word's mask: what
// the interrupt receiver hands on.
static_assert((uart_parity_check({.parity = UartParity::even}) >> 17) ==
              usart_v2_data_mask({.parity = UartParity::even}));
static_assert((uart_parity_check({.bits = UsartV2Bits::seven, .parity = UartParity::odd}) >> 17) ==
              usart_v2_data_mask({.bits = UsartV2Bits::seven, .parity = UartParity::odd}));
// 0x5A has four ones: with its parity bit (the word's top bit) clear it is
// even, set it is odd; a seven-bit character's word ignores DR's bit 8.
static_assert(!uart_parity_wrong(uart_parity_check({.parity = UartParity::even}), 0x05Au));
static_assert(uart_parity_wrong(uart_parity_check({.parity = UartParity::even}), 0x15Au));
static_assert(!uart_parity_wrong(uart_parity_check({.parity = UartParity::odd}), 0x15Au));
static_assert(uart_parity_wrong(uart_parity_check({.parity = UartParity::odd}), 0x05Au));
static_assert(uart_parity_wrong(uart_parity_check({.parity = UartParity::odd}), 0x1FEu));
static_assert(!uart_parity_wrong(uart_parity_check({.bits = UsartV2Bits::seven, .parity = UartParity::even}), 0x05Au));
static_assert(uart_parity_wrong(uart_parity_check({.bits = UsartV2Bits::seven, .parity = UartParity::even}), 0x0DAu));
static_assert(!uart_parity_wrong(uart_parity_check({.bits = UsartV2Bits::seven, .parity = UartParity::even}), 0x15Au));
static_assert(!uart_parity_wrong(uart_parity_check({.bits = UsartV2Bits::seven, .parity = UartParity::odd}), 0x0DAu));
static_assert(uart_parity_wrong(uart_parity_check({.bits = UsartV2Bits::seven, .parity = UartParity::odd}), 0x05Au));

// ---- the divisor with eight samples a bit (25.4.4, 25.6.3) ----------------------------

/// BRR for `baud` at the bus clock `hz` with OVER8 = 1: USARTDIV = hz / (8 x
/// baud), so hz / baud is USARTDIV in eighths - its integer part the mantissa in
/// bits 15:4, its three-bit fraction in bits 2:0, bit 3 kept clear. 8, a
/// USARTDIV of 1 and the rate hz / 8, is the smallest the generator divides by.
constexpr std::optional<uint16_t> usart_v2_brr_over8(uint32_t hz, uint32_t baud) {
    if (hz == 0u || baud == 0u) {
        return std::nullopt;
    }
    const uint32_t div = (hz + baud / 2u) / baud;   // USARTDIV in eighths
    if (div < 8u || (div >> 3) > 0xFFFu) {
        return std::nullopt;
    }
    return static_cast<uint16_t>(((div >> 3) << 4) | (div & 0x7u));
}

/// The rate that BRR value really gives.
constexpr uint32_t usart_v2_actual_baud_over8(uint32_t hz, uint16_t brr) {
    const uint32_t eighths = (static_cast<uint32_t>(brr >> 4) << 3) | (brr & 0x7u);
    return eighths == 0u ? 0u : hz / eighths;
}

// The manual's own examples (25.4.4): USARTDIV 27.75 is 0x1BC and 0x1B6, and
// 8 MHz at 9600 baud is USARTDIV 104.125 with eight samples.
static_assert(usart_actual_baud(27'750'000u * 16u, 0x1BC) == 1'000'000u);
static_assert(usart_v2_actual_baud_over8(27'750'000u * 8u, 0x1B6) == 1'000'000u);
static_assert(*usart_v2_brr_over8(8'000'000u, 9'600u) == 0x681);

// ---- the modes' words -----------------------------------------------------------------

/// Mute mode (25.4.6): the receiver asleep until the line goes idle, or until
/// a character whose top bit is set carries this node's address.
struct UsartV2MuteConfig {
    MuteWake wake = MuteWake::idle_line;
    uint8_t address = 0;   ///< 0..15, for address_mark (CR2.ADD)
};
constexpr bool mute_valid(const UsartV2MuteConfig& c) { return c.address <= 15u; }

/// IrDA (25.4.12): the SIR encoder on TX and decoder on RX, in normal mode (a
/// pulse of 3/16 of a bit) or in low-power mode on the prescaled clock
/// (GTPR.PSC, 8 bits). A prescaler of 0 is reserved, and in normal mode PSC
/// "must be set to 00000001" (25.6.7): both are refused.
struct UsartV2IrdaConfig {
    bool low_power = false;
    uint8_t prescaler = 1;
};
constexpr bool irda_valid(const UsartV2IrdaConfig& c) {
    return c.prescaler != 0u && (c.low_power || c.prescaler == 1u);
}

/// The synchronous mode's three choices (25.4.9, figure 290): the clock's idle
/// level (CPOL), the capture edge (CPHA) and whether the last data bit gets a
/// clock pulse too (LBCL).
struct UsartV2SyncConfig {
    bool clock_idle_high = false;
    bool capture_second_edge = false;
    bool last_bit_clock = false;
};

/// The smartcard (25.4.11): ISO 7816-3's asynchronous protocol on one wire,
/// with the card's clock on CK - a NACK on a parity error, the guard time in
/// bit times (GTPR.GT) and the clock's prescaler (GTPR.PSC, five bits, the
/// source divided by twice the value).
struct UsartV2SmartcardConfig {
    bool nack = true;
    uint8_t guard_time = 0;
    uint8_t clock_prescaler = 1;   ///< 1..31: the bus clock / (2 x value) on CK
};
constexpr bool smartcard_valid(const UsartV2SmartcardConfig& c) {
    return c.clock_prescaler >= 1u && c.clock_prescaler <= 31u;
}

/// SR's bits, spelled once for the handlers and the suites.
struct UsartV2Flag {
private:
    using Sr = UsartV2Regs::Sr;

public:
    UsartV2Flag() = delete;
    static constexpr uint32_t pe = Sr::pe;
    static constexpr uint32_t fe = Sr::fe;
    static constexpr uint32_t ne = Sr::nf;
    static constexpr uint32_t ore = Sr::ore;
    static constexpr uint32_t idle = Sr::idle;
    static constexpr uint32_t rxne = Sr::rxne;
    static constexpr uint32_t tc = Sr::tc;
    static constexpr uint32_t txe = Sr::txe;
    static constexpr uint32_t lbd = Sr::lbd;
    static constexpr uint32_t cts = Sr::cts;
    /// The four the receiver may attach to a byte.
    static constexpr uint32_t receive_errors = pe | fe | ne | ore;
    /// The ones a written 0 clears (25.6.1); every other bit ignores a write.
    static constexpr uint32_t rc_w0 = rxne | tc | lbd | cts;
};

// ---- what a chip owes this file --------------------------------------------------------

/**
 * What one instance carries: the manual's table of features (25.3, table 148;
 * RM0090 30.5, table 148 too) and the register notes, read for that instance.
 * A row that is false makes the verbs and the options that need it refuse to
 * compile. Mute mode, one wire, LIN, IrDA and the DMA requests are every
 * instance's and have no row.
 */
struct UsartV2Features {
    bool full = false;           ///< a USART and not a UART: what a program reads as is_full
    bool over8 = false;          ///< CR1.OVER8, eight samples a bit
    bool one_bit = false;        ///< CR3.ONEBIT, one sample a bit
    bool half_stops = false;     ///< STOP's codes 01 and 11 (25.6.5)
    bool synchronous = false;    ///< CR2.CLKEN, the CK output
    bool smartcard = false;      ///< CR3.SCEN, and GTPR.GT with it
    bool flow_control = false;   ///< CR3.RTSE and CTSE
};

/// The two pads of a link, each with the alternate function the data sheet
/// gives the signal on that pad. No device header can check the number: the
/// data sheet is the authority, the bench the proof.
template <typename Sel>
struct UsartV2Pins {
    Sel tx;
    Sel rx;

    /// Two real pads, not the same one.
    constexpr bool valid() const {
        return tx.valid() && rx.valid() && !(tx.port == rx.port && tx.pin == rx.pin);
    }
    /// A link on one wire: only the TX pad.
    constexpr bool valid_single() const { return tx.valid(); }
};

/**
 * The contract: what a chip's table of its USARTs states so that this file can
 * drive the block without knowing which chip carries it. It is the family's
 * StChip (st/chip.hpp: pads, critical section, interrupt controller, the DMA's
 * words) and, on top, what follows. The questions about an instance are
 * templates on its number, so each answer is a compile-time constant.
 *
 * Five more are asked only where a transport names an engine, because an empty
 * slot has nothing to place or start (UsartV2TxEngine and UsartV2RxEngine
 * below check them there):
 *
 *     C::template engine_placed<E, n, transmit>()   whether the engine sits
 *                          where this instance's request arrives: always, on a
 *                          DMA whose requests go through a multiplexer
 *     C::template engines_distinct<Tx, Rx>()        two streams or channels
 *     C::template launch<E>(run)                    a claimed engine's block
 *     C::template arm_ring<E>(data, request, storage, level)
 *                          the receive engine over the whole storage, lap after
 *                          lap, from its first byte
 *     C::template service_ring<E>()                 that engine's flags, taken
 *                          and its marks counted as laps
 */
template <typename C>
concept UsartV2Chip =
    StChip<C> &&
    requires {
        /// A pad's pull, with the enumerators `up` and `down`.
        typename C::PinPull;
        /// The task's options, UsartV2Options below over the family.
        typename C::Options;
        /// The run length from which the runtime's memcpy copies a run into
        /// the transmit ring faster than a byte loop: a fact of the core and
        /// of the memory the code runs from, measured per family.
        { C::copy_crossover } -> std::convertible_to<uint32_t>;
        /// The most items one block of the family's DMA counts.
        { C::dma_most_items } -> std::convertible_to<uint32_t>;
    } &&
    requires(typename C::Word& word, uint32_t hz, bool on) {
        /// The instance itself: does it exist, its registers (a
        /// UsartV2Regs::Block over the chip's word), its line, its rows of the
        /// features.
        { C::template present<1>() } -> std::same_as<bool>;
        { C::template regs<1>().SR } -> std::same_as<typename C::Word&>;
        { C::template irq<1>() } -> std::same_as<typename C::Irq>;
        { C::template features<1>() } -> std::same_as<UsartV2Features>;
        /// Its bus clock's gate, written and read, and its reset pulse (every
        /// register back to its reset value).
        C::template bus_clock<1>(on);
        { C::template bus_clock<1>() } -> std::same_as<bool>;
        C::template reset<1>();
        /// The two request numbers its engines are armed with; a DMA whose
        /// engines carry their request in their type ignores them.
        { C::template dma_tx_request<1>() } -> std::same_as<uint8_t>;
        { C::template dma_rx_request<1>() } -> std::same_as<uint8_t>;
        /// The rate of the instance's bus clock, which is what BRR divides
        /// (25.4.4, fPCLK): derived from a rate of the program's clock by the
        /// clock's own rule, for a rate it is about to take; and derived from
        /// that rate and the bus dividers in force now.
        { C::template bus_hz_at<1>(hz) } -> std::same_as<uint32_t>;
        { C::template bus_hz_now<1>(hz) } -> std::same_as<uint32_t>;
        /// One bit of a register written so that no handler comes between
        /// its read and its write: by an alias of the bit where the core has
        /// one, under the guard where it has not.
        C::template assign_bit<uint32_t{1}>(word, on);
    };

/// The bus rate for the program's clock tag, the half of the contract that is a
/// template over the family's clock types and is checked where a clock is in
/// hand (the task's kernel_hz()).
template <typename C, typename Clock, uint8_t n>
concept UsartV2ChipClock = requires {
    { C::template bus_hz<n, Clock>() } -> std::same_as<uint32_t>;
};

/// The engine slots, as the task uses them. An empty slot says `present =
/// false` and nothing else; a transmit engine moves a run of the transmit ring
/// into DR, paced by TXE; a receive engine writes the receive ring's storage
/// from DR lap after lap, paced by RXNE, its count the ring's producer index
/// (util/ring.hpp's HardwareRing). Checked where a transport names them.
template <typename E, typename C>
concept UsartV2TxEngine =
    (!E::present) ||
    requires(volatile void* data, uint8_t request, std::span<const uint8_t> run) {
        C::template arm_engine<E>(data, request, C::dma_level_waits, C::dma_irq_end);
        { C::template launch<E>(run) } -> std::same_as<bool>;
        { E::service() } -> std::convertible_to<uint8_t>;
        { E::flag_complete } -> std::convertible_to<uint8_t>;
        { E::flag_error } -> std::convertible_to<uint8_t>;
        { E::claim() } -> std::same_as<bool>;
        { E::complete() } -> std::convertible_to<uint32_t>;
        E::abandon();
        E::stop();
    };

template <typename E, typename C>
concept UsartV2RxEngine =
    (!E::present) ||
    requires(volatile void* data, uint8_t request, typename C::DmaPriority level, uint8_t (&storage)[64]) {
        C::template arm_ring<E>(data, request, storage, level);
        { C::template service_ring<E>() } -> std::convertible_to<uint8_t>;
        { E::flag_error } -> std::convertible_to<uint8_t>;
        { E::remaining() } -> std::convertible_to<uint32_t>;
        E::abandon();
        E::stop();
    };

// =============================================================================
// UsartV2: the resource
// =============================================================================

/**
 * One serial instance, register by register. Every verb stores what it names
 * and nothing else. A verb whose combination the chapter declares undefined
 * refuses, false and nothing written; a verb whose feature the instance has not
 * got does not compile, and its question answers false. The task below is
 * written on these verbs; a program that wants the chapter beyond the transport
 * - a break on a LIN line, a muted receiver, an IrDA pulse, a card's clock -
 * reaches them here.
 */
template <UsartV2Chip C, uint8_t n>
struct UsartV2 {
    static_assert(C::template present<n>(),
                  "brio Usart: this device has no serial instance of that number (the "
                  "device header declares no base for it)");

    UsartV2() = delete;

    /// The registers' fields, by the manual's names (st/regs/usart_v2.hpp).
    using Sr = UsartV2Regs::Sr;
    using Brr = UsartV2Regs::Brr;
    using Cr1 = UsartV2Regs::Cr1;
    using Cr2 = UsartV2Regs::Cr2;
    using Cr3 = UsartV2Regs::Cr3;
    using Gtpr = UsartV2Regs::Gtpr;

    using Chip = C;
    using Word = typename C::Word;
    using Block = UsartV2Regs::Block<Word>;

    static constexpr uint8_t number = n;
    static constexpr UsartV2Features has = C::template features<n>();
    /// The full class of the table of features: a USART and not a UART.
    static constexpr bool is_full = has.full;
    static constexpr typename C::Irq irq = C::template irq<n>();

    [[gnu::always_inline]] static Block& regs() { return C::template regs<n>(); }

    // ---- the gate and the reset -----------------------------------------------------------
    static void bus_clock(bool on) { C::template bus_clock<n>(on); }
    static bool bus_clock() { return C::template bus_clock<n>(); }
    /// Every register to its reset value through the chip's reset line.
    static void reset() { C::template reset<n>(); }

    // ---- enables ---------------------------------------------------------------------------
    static bool enabled() { return (regs().CR1 & Cr1::ue) != 0u; }
    /// UE: off, the prescalers and the outputs stop at the end of the byte on
    /// its way (25.6.4).
    static void enable(bool on) { bits(regs().CR1, Cr1::ue, on); }
    /// TE and RE. Neither is taken down in the middle of a frame: the frame is
    /// lost, and TE's leaves a corrupted one on the wire (25.4.2, 25.4.3).
    static void transmitter(bool on) { bits(regs().CR1, Cr1::te, on); }
    static void receiver(bool on) { bits(regs().CR1, Cr1::re, on); }

    // ---- the frame and the rate -------------------------------------------------------------
    /// Whether this instance can run this frame: the word length carries it,
    /// and the half stop bits only where the table has them.
    static constexpr bool accepts(const UsartV2Format& f) { return uart_format_valid(f) && stop_offered(f.stop); }

    /// Write the frame into CR1 (M, PCE, PS; the rest of the register kept)
    /// and CR2 (STOP), and the divisor into BRR. Refused for a frame the
    /// instance does not accept, for stop bits the mode in force forbids
    /// (stop_bits()) and for a divisor set_brr() refuses. Not during a
    /// transfer (25.6.4's note on M).
    static bool configure(const UsartV2Format& f, uint16_t divisor) {
        if (!accepts(f) || !stop_allowed(f.stop) || !divisor_allowed(divisor)) {
            return false;
        }
        Block& r = regs();
        r.CR1 = (r.CR1 & ~(Cr1::m | Cr1::pce | Cr1::ps)) | usart_cr1_format(f);
        r.CR2 = (r.CR2 & ~Cr2::stop) | usart_cr2_stop(f.stop);
        r.BRR = divisor;
        return true;
    }
    /// STOP alone. Refused for a half stop bit the instance has not got, and in
    /// LIN and IrDA modes for anything but one stop bit (25.4.8, 25.4.12).
    static bool stop_bits(UartStop s) {
        if (!stop_offered(s) || !stop_allowed(s)) {
            return false;
        }
        regs().CR2 = (regs().CR2 & ~Cr2::stop) | usart_cr2_stop(s);
        return true;
    }
    /// BRR alone, taken at once by both baud counters: not during a
    /// communication (25.4.4). Refused below 16, a USARTDIV of 1, and with
    /// eight samples a bit for a value whose bit 3 is set (25.6.3).
    static bool set_brr(uint16_t v) {
        if (!divisor_allowed(v)) {
            return false;
        }
        regs().BRR = v;
        return true;
    }
    static uint16_t brr() { return static_cast<uint16_t>(regs().BRR); }

    /// OVER8 (25.6.4): eight samples a bit instead of sixteen, twice the top
    /// rate for less tolerance of the receiver (25.4.5). Refused while the
    /// instance is enabled, whose samples it would change under a frame, and
    /// in the smartcard, IrDA and LIN modes, where the hardware holds the bit
    /// at 0. The divisor is laid out anew after it: the two encodings differ.
    static bool oversampling8(bool on)
        requires(has.over8)
    {
        if (enabled() || (on && over8_barred())) {
            return false;
        }
        bits(regs().CR1, Cr1::over8, on);
        return true;
    }
    static bool oversampling8() {
        if constexpr (has.over8) {
            return (regs().CR1 & Cr1::over8) != 0u;
        } else {
            return false;
        }
    }
    /// The rate the divisor in the register gives at this bus clock, with the
    /// samples a bit the register says.
    static uint32_t actual_baud(uint32_t bus_hz) {
        const uint16_t v = brr();
        return oversampling8() ? usart_v2_actual_baud_over8(bus_hz, v) : usart_actual_baud(bus_hz, v);
    }
    /// ONEBIT (25.6.6): one sample a bit instead of three, more tolerance of a
    /// clock's deviation, no noise detection.
    static void one_bit_sampling(bool on)
        requires(has.one_bit)
    {
        bits(regs().CR3, Cr3::onebit, on);
    }

    // ---- the modes -------------------------------------------------------------------------------
    /// Mute mode: WAKE and ADD written, RWU left to mute() and unmute(),
    /// because the receiver must have taken a character before an idle line can
    /// wake it (25.6.4, RWU's first note).
    static bool mute_mode(const UsartV2MuteConfig& c) {
        if (!mute_valid(c)) {
            return false;
        }
        bits(regs().CR1, Cr1::wake, c.wake == MuteWake::address_mark);
        regs().CR2 = (regs().CR2 & ~Cr2::add) | Cr2::add.of(c.address);
        return true;
    }
    /// Put the receiver to sleep. With the address mark RWU cannot be written
    /// while RXNE stands (25.6.4, RWU's second note): refused then.
    static bool mute() {
        if ((regs().CR1 & Cr1::wake) != 0u && (regs().SR & Sr::rxne) != 0u) {
            return false;
        }
        bits(regs().CR1, Cr1::rwu, true);
        return true;
    }
    static void unmute() { bits(regs().CR1, Cr1::rwu, false); }
    static bool muted() { return (regs().CR1 & Cr1::rwu) != 0u; }

    /// LIN mode (25.4.8). Refused beside one wire, the smartcard, IrDA or the
    /// clock, with more than one stop bit, with a nine-bit word (a LIN character
    /// has eight) and with eight samples a bit, which the mode does not have.
    static bool lin(const LinConfig& c) {
        if ((regs().CR3 & (Cr3::hdsel | Cr3::iren | Cr3::scen)) != 0u ||
            (regs().CR2 & (Cr2::clken | Cr2::stop)) != 0u ||
            (regs().CR1 & (Cr1::m | Cr1::over8)) != 0u) {
            return false;
        }
        uint32_t v = regs().CR2 & ~(Cr2::lbdl | Cr2::lbdie);
        v |= Cr2::linen;
        if (c.break_11bit) { v |= Cr2::lbdl; }
        if (c.break_interrupt) { v |= Cr2::lbdie; }
        regs().CR2 = v;
        return true;
    }
    static void lin_off() { regs().CR2 = regs().CR2 & ~(Cr2::linen | Cr2::lbdl | Cr2::lbdie); }
    static bool lin_enabled() { return (regs().CR2 & Cr2::linen) != 0u; }

    /// SBK: one break after the character on its way, thirteen low bits in LIN
    /// mode, ten or eleven otherwise (25.4.2); the hardware takes the bit back
    /// in the break's stop bit. It goes out whatever CTS says (25.4.14). With CTS
    /// on, a break asked for during a character can keep TC from rising for it
    /// (ES0298 2.13.7 and its twins): a program that waits for TC asks for the
    /// break after it.
    static void send_break() { bits(regs().CR1, Cr1::sbk, true); }
    static bool break_pending() { return (regs().CR1 & Cr1::sbk) != 0u; }

    /// One wire (25.4.10): TX and RX joined inside the chip, the RX pad unused,
    /// the TX pad released while nothing is sent. Refused beside LIN, the
    /// clock, the smartcard or IrDA.
    static bool half_duplex(bool on) {
        if (on && ((regs().CR2 & (Cr2::linen | Cr2::clken)) != 0u || (regs().CR3 & (Cr3::iren | Cr3::scen)) != 0u)) {
            return false;
        }
        bits(regs().CR3, Cr3::hdsel, on);
        return true;
    }
    static bool half_duplex() { return (regs().CR3 & Cr3::hdsel) != 0u; }

    /// IrDA (25.4.12). Refused beside LIN, the clock, one wire or the smartcard,
    /// with more than one stop bit, with eight samples a bit, or with a
    /// prescaler irda_valid() refuses.
    static bool irda(const UsartV2IrdaConfig& c) {
        if (!irda_valid(c)) {
            return false;
        }
        if ((regs().CR2 & (Cr2::linen | Cr2::clken | Cr2::stop)) != 0u ||
            (regs().CR3 & (Cr3::hdsel | Cr3::scen)) != 0u || (regs().CR1 & Cr1::over8) != 0u) {
            return false;
        }
        regs().GTPR = (regs().GTPR & ~Gtpr::psc) | c.prescaler;
        uint32_t v = regs().CR3 & ~Cr3::irlp;
        if (c.low_power) { v |= Cr3::irlp; }
        v |= Cr3::iren;
        regs().CR3 = v;
        return true;
    }
    static void irda_off() { regs().CR3 = regs().CR3 & ~(Cr3::iren | Cr3::irlp); }
    static bool irda_enabled() { return (regs().CR3 & Cr3::iren) != 0u; }

    /// The smartcard (25.4.11). Sets the card's clock (CLKEN), 1.5 stop bits and
    /// SCEN; the frame is the caller's, eight bits and parity. Refused beside
    /// LIN, one wire or IrDA, with eight samples a bit, or with a prescaler
    /// outside 1..31. The clock on CK is the bus clock / (2 x prescaler). A
    /// character written on TXE goes out without waiting for the guard time
    /// (ES0298 2.13.8 and its twins): a program writes the next one on TC.
    static bool smartcard(const UsartV2SmartcardConfig& c)
        requires(has.smartcard)
    {
        if (!smartcard_valid(c)) {
            return false;
        }
        if ((regs().CR2 & Cr2::linen) != 0u || (regs().CR3 & (Cr3::hdsel | Cr3::iren)) != 0u ||
            (regs().CR1 & Cr1::over8) != 0u) {
            return false;
        }
        regs().GTPR = Gtpr::gt.of(c.guard_time) | c.clock_prescaler;
        regs().CR2 = (regs().CR2 & ~Cr2::stop) | usart_cr2_stop(UartStop::one_and_half) | Cr2::clken;
        uint32_t v = regs().CR3 & ~Cr3::nack;
        if (c.nack) { v |= Cr3::nack; }
        v |= Cr3::scen;
        regs().CR3 = v;
        return true;
    }
    /// SCEN and NACK dropped; the stop bits and the clock stay as the mode set
    /// them.
    static void smartcard_off()
        requires(has.smartcard)
    {
        regs().CR3 = regs().CR3 & ~(Cr3::scen | Cr3::nack);
    }
    static bool smartcard_enabled() {
        if constexpr (has.smartcard) {
            return (regs().CR3 & Cr3::scen) != 0u;
        } else {
            return false;
        }
    }

    /// The synchronous mode (25.4.9): the CK pad carries a clock while the
    /// transmitter shifts data, and only then, and the receiver samples on it.
    /// Refused beside LIN, one wire, IrDA or the smartcard, and while the
    /// transmitter or the receiver is enabled: CPOL, CPHA and LBCL are chosen
    /// with TE = RE = 0. The CK pad is the caller's to hand to the block.
    static bool synchronous(const UsartV2SyncConfig& c)
        requires(has.synchronous)
    {
        if ((regs().CR2 & Cr2::linen) != 0u || (regs().CR3 & (Cr3::hdsel | Cr3::iren | Cr3::scen)) != 0u) {
            return false;
        }
        if ((regs().CR1 & (Cr1::te | Cr1::re)) != 0u) {
            return false;
        }
        uint32_t v = regs().CR2 & ~(Cr2::cpol | Cr2::cpha | Cr2::lbcl);
        if (c.clock_idle_high) { v |= Cr2::cpol; }
        if (c.capture_second_edge) { v |= Cr2::cpha; }
        if (c.last_bit_clock) { v |= Cr2::lbcl; }
        v |= Cr2::clken;
        regs().CR2 = v;
        return true;
    }
    /// CLKEN and its three companions dropped; the same rule on TE and RE.
    static bool synchronous_off()
        requires(has.synchronous)
    {
        if ((regs().CR1 & (Cr1::te | Cr1::re)) != 0u) {
            return false;
        }
        regs().CR2 = regs().CR2 & ~(Cr2::clken | Cr2::cpol | Cr2::cpha | Cr2::lbcl);
        return true;
    }
    static bool synchronous_enabled() {
        if constexpr (has.synchronous) {
            return (regs().CR2 & Cr2::clken) != 0u;
        } else {
            return false;
        }
    }

    /// The flow-control pair (25.4.14): RTS driven low while the receiver can
    /// take a character, CTS looked at before each character goes out. RTS goes
    /// low as soon as its bit is set, the receiver running or not (ES0298 2.13.9
    /// and its twins): its pad is handed over after UE and RE.
    static bool flow_control(bool rts, bool cts)
        requires(has.flow_control)
    {
        uint32_t v = regs().CR3 & ~(Cr3::rtse | Cr3::ctse);
        if (rts) { v |= Cr3::rtse; }
        if (cts) { v |= Cr3::ctse; }
        regs().CR3 = v;
        return true;
    }
    static bool rts_enabled() { return (regs().CR3 & Cr3::rtse) != 0u; }
    static bool cts_enabled() { return (regs().CR3 & Cr3::ctse) != 0u; }

    static void dma_transmit(bool on) { bits(regs().CR3, Cr3::dmat, on); }
    static void dma_receive(bool on) { bits(regs().CR3, Cr3::dmar, on); }

    // ---- interrupts and flags (25.5, table 163) -------------------------------------------------------
    /// CR1's five enables: PEIE, TXEIE, TCIE, RXNEIE (ORE rides it), IDLEIE.
    /// The verbs of one bit go through the chip's one-bit store, which a
    /// handler that rewrites CR1's other bits cannot split; the receive
    /// engine's vector is one.
    static void interrupts(uint32_t cr1_mask, bool on) { bits(regs().CR1, cr1_mask, on); }
    [[gnu::always_inline]] static void rxne_interrupt(bool on) { C::template assign_bit<Cr1::rxneie.mask>(regs().CR1, on); }
    [[gnu::always_inline]] static void txe_interrupt(bool on) { C::template assign_bit<Cr1::txeie.mask>(regs().CR1, on); }
    static bool txe_interrupt() { return (regs().CR1 & Cr1::txeie) != 0u; }
    static void tc_interrupt(bool on) { C::template assign_bit<Cr1::tcie.mask>(regs().CR1, on); }
    static void idle_interrupt(bool on) { C::template assign_bit<Cr1::idleie.mask>(regs().CR1, on); }
    static void parity_interrupt(bool on) { C::template assign_bit<Cr1::peie.mask>(regs().CR1, on); }
    static void break_interrupt(bool on) { bits(regs().CR2, Cr2::lbdie, on); }
    static void cts_interrupt(bool on)
        requires(has.flow_control)
    {
        bits(regs().CR3, Cr3::ctsie, on);
    }
    /// EIE: FE, ORE and NF raise the vector, under DMAR only (25.6.6).
    static void error_interrupt(bool on) { bits(regs().CR3, Cr3::eie, on); }

    /// A read of SR, which arms what the next access of DR clears.
    static uint32_t status() { return regs().SR; }
    static bool flag(uint32_t mask) { return (regs().SR & mask) != 0u; }
    /// The flags a written 0 clears (RXNE, TC, LBD, CTS); any other bit in the
    /// mask is ignored. The rest of the register is written as 25.6.1 asks, its
    /// reserved bits at 0, which the flags not named do not notice.
    [[gnu::always_inline]] static void clear_flags(uint32_t mask) { regs().SR = UsartV2Flag::rc_w0 & ~mask; }
    /// The clear by reading of IDLE, ORE, NF, FE and PE, and of RXNE, whose
    /// character this discards. Never while an engine owns DR (DMAR set): the
    /// read takes a byte the engine was owed.
    static void clear_by_read() {
        touch(regs().SR);
        touch(regs().DR);
    }

    // ---- the data register --------------------------------------------------------------------
    static bool tx_empty() { return (regs().SR & Sr::txe) != 0u; }
    static bool tx_complete() { return (regs().SR & Sr::tc) != 0u; }
    static bool rx_ready() { return (regs().SR & Sr::rxne) != 0u; }
    static void write_data(uint8_t b) { regs().DR = b; }
    /// A 9-bit word (M set): the ninth bit is data or, with parity on, the
    /// hardware's.
    static void write_word(uint16_t v) { regs().DR = v & uint32_t{0x1FF}; }
    static uint8_t read_data() { return static_cast<uint8_t>(regs().DR & 0xFFu); }
    static uint16_t read_word() { return static_cast<uint16_t>(regs().DR & 0x1FFu); }
    /// Where an engine reads and writes.
    static Word* data_address() { return &regs().DR; }

private:
    [[gnu::always_inline]] static void bits(Word& r, uint32_t mask, bool on) {
        if (on) {
            r = r | mask;
        } else {
            r = r & ~mask;
        }
    }
    static constexpr bool stop_offered(UartStop s) {
        return has.half_stops || s == UartStop::one || s == UartStop::two;
    }
    /// LIN and IrDA keep STOP at 00.
    static bool stop_allowed(UartStop s) {
        return s == UartStop::one || ((regs().CR2 & Cr2::linen) == 0u && (regs().CR3 & Cr3::iren) == 0u);
    }
    static bool divisor_allowed(uint16_t v) { return v >= 16u && !((v & 8u) != 0u && oversampling8()); }
    /// Where the hardware holds OVER8 at 0 (25.6.4).
    static bool over8_barred() {
        return (regs().CR3 & (Cr3::scen | Cr3::iren)) != 0u || (regs().CR2 & Cr2::linen) != 0u;
    }
};

// =============================================================================
// UsartV2Uart: the transport
// =============================================================================

/// What a transport may be told beyond its rings and engines, as one trailing
/// template parameter. The defaults are a console's.
template <typename C>
struct UsartV2Options {
    /// OVER8: eight samples a bit, twice the reachable rate. An instance's
    /// whose table has it.
    bool over8 = false;
    /// ONEBIT: one sample a bit, no noise detection, more tolerance of the
    /// clocks. An instance's whose table has it.
    bool one_bit = false;
    /// One wire (25.4.10): the TX pad alone, open drain on a pull-up; the RX
    /// pad is left alone.
    bool half_duplex = false;
    /// The flow-control pair, each on the pad the data sheet gives it. An
    /// instance's whose table has it. RTS rises while DR is full (25.4.14),
    /// which covers a handler or an engine that comes late and not a consumer
    /// that stops reading: the handler empties DR whatever the ring holds, and
    /// the engine writes on. The ring is sized for the consumer.
    bool rts = false;
    bool cts = false;
    typename C::PinSel rts_pin{};
    typename C::PinSel cts_pin{};
    /// The output driver's slew class on the TX pad: low serves the console
    /// rates; a link of several megabaud asks for more.
    typename C::PinSpeed tx_speed = C::PinSpeed::low;
    /// On one wire, drive the pad push-pull while a frame goes out, the pull-up
    /// holding the line the transmitter releases between frames (25.4.10). For
    /// a line with no other driver - the loop of a port that hears itself, or a
    /// link whose other end only listens - because the open drain rises on the
    /// pull-up alone. Two drivers on one wire must keep the open drain.
    bool single_wire_push_pull = false;
    /// The receive engine's level in its controller's arbitration, the family's
    /// highest by default: DR holds one character, and an engine starved past
    /// one character time loses the next to an overrun. A program that ranks
    /// another engine above its ring says so here; refused on a port with no
    /// receive engine, which has nothing to rank.
    typename C::DmaPriority rx_priority = C::dma_level_loses;
    /// This port may be initialized with a parity format; without it init()
    /// refuses one. What it buys: the interrupt receiver judges each received
    /// word's parity itself as well as by SR.PE, which a write of DR can clear
    /// while the port transmits (25.4.7's note; ES0298 2.13.2 and its twins,
    /// "In full-duplex mode, the Parity Error (PE) flag can be cleared by
    /// writing to the data register"). What it costs is a few instructions a
    /// received frame (docs/st/usart_v2.md, "The cost"), and nothing without
    /// it. Refused at compile time on a port with a receive engine: the engine
    /// moves DR a byte at a time, so an eight-bit character's parity bit dies in
    /// the transfer. A port with a transmit engine alone may carry it: the
    /// transmitter makes the parity bit.
    bool parity = false;
};

/// The receive ring a transport keeps: the one the handler pushes into, or with
/// a receive engine the consumer's half of a ring the engine itself writes,
/// over a storage of the transport's own (keyed by its type). A partial
/// specialization, because the view cannot even be named over an empty slot.
template <bool engine, typename Owner, uint32_t size, typename Engine, typename P>
struct UsartV2RxRing {
    using type = SkipRing<uint8_t, size, P>;
};
template <typename Owner, uint32_t size, typename Engine, typename P>
struct UsartV2RxRing<true, Owner, size, Engine, P> {
    static inline uint8_t storage[size]{};
    using type = HardwareRing<storage, Engine>;
};

/**
 * UsartV2Uart<Res, pins, rx_size, tx_size, TxEngine, RxEngine, opts>: the
 * interrupt-driven byte transport, over a resource. The console of an
 * STM32F446RE's Nucleo board, with that family's names:
 *
 *   constexpr brio::UartPins console_pins{
 *       .tx = {'A', 2, brio::PinFunction::af7},   // USART2_TX (DS10693 table 11)
 *       .rx = {'A', 3, brio::PinFunction::af7},   // USART2_RX
 *   };
 *   using Serial = brio::Uart<2, console_pins>;
 *   extern "C" void USART2_IRQHandler() {
 *       if (Serial::isr()) { brio::post<SerialLines>(brio::RxActivity{}); }
 *   }
 *   Serial::init(clock, 115200);
 *
 * `SerialLines` stands for the program's LineReader active object
 * (util/line_reader.hpp), told of received bytes by the edge isr() returns.
 *
 * The two engine slots take one of the family's DMA engines each and the bytes
 * move without the CPU; left empty, every engine branch below disappears.
 */
template <typename Res, UsartV2Pins<typename Res::Chip::PinSel> pins, uint32_t rx_size = 64, uint32_t tx_size = 256,
          typename TxEngine = typename Res::Chip::NoEngine, typename RxEngine = typename Res::Chip::NoEngine,
          typename Res::Chip::Options opts = typename Res::Chip::Options{}>
class UsartV2Uart {
    using S = Res;
    using Chip = typename Res::Chip;
    using Platform = typename Chip::Platform;
    using Guard = typename Chip::Guard;
    using Block = typename Res::Block;
    using Cr1 = UsartV2Regs::Cr1;
    using Cr3 = UsartV2Regs::Cr3;
    using Flag = UsartV2Flag;

    static_assert(opts.half_duplex ? pins.valid_single() : pins.valid(),
                  "brio Uart: the two pads must be real pins of present ports, and TX "
                  "and RX cannot be the same pad (on one wire only TX is claimed)");
    // The slots must name a COMPLETE type: naming it in a sizeof instantiates
    // the engine here, at the template argument the application typed, so an
    // engine's own static_asserts are reported against the line that named it.
    static_assert(sizeof(TxEngine) > 0 && sizeof(RxEngine) > 0,
                  "the engine slots must name a complete type: a DmaTxEngine / "
                  "DmaRxEngine of the family's dma.hpp, or NoDmaEngine (the default)");
    static_assert(UsartV2TxEngine<TxEngine, Chip> && UsartV2RxEngine<RxEngine, Chip>,
                  "brio Uart: an engine slot takes the family's DmaTxEngine or DmaRxEngine, "
                  "the first for transmit and the second for receive");

    static consteval bool engines_distinct() {
        if constexpr (TxEngine::present && RxEngine::present) {
            return Chip::template engines_distinct<TxEngine, RxEngine>();
        } else {
            return true;
        }
    }
    template <typename E, bool transmit>
    static consteval bool placed() {
        if constexpr (E::present) {
            return Chip::template engine_placed<E, S::number, transmit>();
        } else {
            return true;
        }
    }
    static_assert(engines_distinct(),
                  "brio Uart: the transmit and receive engines must use DIFFERENT DMA "
                  "streams or channels - each moves data one way");
    static_assert(placed<TxEngine, true>(),
                  "brio Uart: the transmit engine does not sit where this instance's transmit "
                  "request arrives (the family's table of DMA requests; a part whose table was "
                  "not read has none, and an engine is refused there rather than guessed)");
    static_assert(placed<RxEngine, false>(),
                  "brio Uart: the receive engine does not sit where this instance's receive "
                  "request arrives - see the transmit engine's message");
    // Each engine is this instance's request's for the whole image
    // (docs/design/dma.md, "The ownership rule"): another owner of either, or
    // this request on another engine, does not compile.
    static_assert(Chip::template engine_claimed<TxEngine, DmaOwner<DmaPeriph::usart, S::number, DmaSignal::tx>>());
    static_assert(Chip::template engine_claimed<RxEngine, DmaOwner<DmaPeriph::usart, S::number, DmaSignal::rx>>());
    static_assert(!opts.rts || opts.rts_pin.valid(), "brio Uart: RTS flow control needs the RTS pad");
    static_assert(!opts.cts || opts.cts_pin.valid(), "brio Uart: CTS flow control needs the CTS pad");
    static_assert(!(opts.rts || opts.cts) || S::has.flow_control,
                  "brio Uart: this instance has no RTS and no CTS (the family's table of USART features)");
    static_assert(!opts.over8 || S::has.over8, "brio Uart: this instance has no oversampling by 8");
    static_assert(!opts.one_bit || S::has.one_bit, "brio Uart: this instance has no one-sample method");
    static_assert(RxEngine::present || opts.rx_priority == Chip::dma_level_loses,
                  "brio Uart: rx_priority ranks the receive engine - this port has no receive engine");
    static_assert(!(opts.parity && RxEngine::present),
                  "brio Uart: the option `parity` is the interrupt receiver's - the receive "
                  "engine moves DR a byte at a time and an eight-bit character's parity bit "
                  "dies in the transfer, so no word is left to judge (keeping it would take "
                  "half-word transfers, a ring twice the size, and a check per byte in the "
                  "consumer); a port with a receive engine runs no parity format");
    static_assert(!RxEngine::present || rx_size <= Chip::dma_most_items,
                  "brio Uart: with a receive engine the ring is one lap of the engine's count, "
                  "which this ring's size exceeds");

    using TxPin = typename Chip::template Pad<pins.tx>;
    using RxPin = typename Chip::template Pad<pins.rx>;
    using PinPull = typename Chip::PinPull;

    using RxRingOf = UsartV2RxRing<RxEngine::present, UsartV2Uart, rx_size, RxEngine, Platform>;
    using RxRing = typename RxRingOf::type;

    static inline RxRing rx_{};
    static inline Ring<uint8_t, tx_size, Platform> tx_{};

    static inline volatile uint8_t rx_overruns_ = 0;     // the receive ring full, a byte lost
    static inline volatile uint8_t frame_errors_ = 0;    // FE: the byte dropped
    static inline volatile uint8_t parity_errors_ = 0;   // PE: the byte dropped
    static inline volatile uint8_t noise_errors_ = 0;    // NF: the byte kept, the line suspect
    static inline volatile uint8_t hw_overruns_ = 0;     // ORE: a byte lost in the block
    static inline volatile uint8_t dma_faults_ = 0;      // blocks a stopped engine lost
    // The interrupt receiver's check of the word (uart_parity_check()), 0 with
    // a format without parity: written by init() before the vector is enabled,
    // read by isr() on every received frame, and named only under the option.
    static inline uint32_t parity_check_ = 0;
    // The transmit edge: set where the transmitter finds the ring dry (the TXE
    // entry that disarms), cleared by tx_drained()'s read.
    static inline volatile bool tx_drained_ = false;

    /// Every counter saturates at 255: one that wraps reads as a few errors
    /// after a storm of them. One compare on a rare path.
    [[gnu::always_inline]] static void bump(volatile uint8_t& counter) {
        const uint8_t v = counter;
        if (v != 0xFFu) {
            counter = static_cast<uint8_t>(v + 1u);
        }
    }
    // Under a receive engine, the bytes lost beside the view's own skips: one an
    // ORE, one a restart after a transfer error. Never cleared: rx_skips() is
    // the view's skips and this.
    static inline volatile uint32_t rx_lost_ = 0;
    static inline uint32_t baud_ = 0;   // for prepare() and commit()
    // The receive engine's two flags. `rx_drained_`: the consumer has found the
    // ring empty since the edge was last reported, which re-arms the edge.
    // `rx_restart_`: a transfer error stopped the engine, and the consumer's
    // next look binds it again.
    static inline volatile bool rx_drained_ = true;
    static inline volatile bool rx_restart_ = false;
    // The vector's state (the header's two): true while it waits for a frame,
    // RXNEIE armed and IDLEIE, PEIE and EIE not; and `rx_at_`, the engine's
    // count when that wait began, so that a frame the engine has taken since
    // is told from an entry that was not one.
    static inline volatile bool rx_waiting_ = false;
    static inline volatile uint16_t rx_at_ = 0;
    // The errors a status read of this wait has shown and counted: they stand
    // until the engine reads DR, and are not counted twice (rx_vector()).
    static inline volatile uint8_t rx_counted_ = 0;
    // The wait for a frame over an engine that does not move (rx_vector()):
    // `rx_behind_left_`, the entries still allowed to find RXNE standing;
    // `rx_parked_`, RXNEIE taken down until the engine's mark or the consumer's
    // look; `rx_parks_`, the times it was.
    static inline volatile uint8_t rx_behind_left_ = 0;
    static inline volatile bool rx_parked_ = false;
    static inline volatile uint32_t rx_parks_ = 0;

    /// SR written so that TC alone falls (S::clear_flags()).
    static constexpr uint32_t clears_tc = Flag::rc_w0 & ~uint32_t{Flag::tc};

    /// The entries that may find RXNE standing and the engine unmoved before
    /// RXNEIE goes down.
    static constexpr uint8_t rx_behind_entries = 2;

    using Divisor = std::optional<uint16_t>;

public:
    constexpr UsartV2Uart() = default;

    using Resource = S;

    /// Whether this instantiation carries an engine at all. Every engine
    /// branch below is behind one of these, so an image without engines has no
    /// DMA code in it.
    static constexpr bool has_tx_engine = TxEngine::present;
    static constexpr bool has_rx_engine = RxEngine::present;
    static constexpr typename Chip::Options options = opts;

    /// The rate the baud divisor really divides, for the program's clock: the
    /// instance's bus clock. A compile-time constant with a static clock.
    template <typename Clock>
    static constexpr uint32_t kernel_hz() {
        static_assert(UsartV2ChipClock<Chip, Clock, S::number>, "the family's clock type, whose bus rates its table reads");
        return Chip::template bus_hz<S::number, Clock>();
    }

    /// Bring the instance up: bus clock, reset, frame, baud, the options, pads,
    /// the receive interrupt and its line. A setup verb, main context.
    ///
    /// Call after the program's clock is set up and before interrupts are
    /// enabled globally; `clock` is its tag, and the divisor comes from the
    /// instance's bus clock as that type states it. Nothing reads the
    /// hardware's rate back, so a call before the clock's init() programs a
    /// divisor for a bus that is not running yet. False when the rate cannot be
    /// produced at that clock, for a frame the instance does not accept, for
    /// nine data bits (the rings carry bytes), or for a format with parity on a
    /// port without the option: the caller then knows the transport is not up.
    /// A refusal touches nothing: the block stays as it was.
    template <typename Clock>
    static bool init(Clock, uint32_t baud, const UsartV2Format& format = {}) {
        static_assert(clock_follows<Clock, UsartV2Uart>(),
                      "this Uart is initialized with a DynamicClock that does not "
                      "list it among its Users: it would keep the old baud after "
                      "a clock change");
        if (format.bits == UsartV2Bits::nine || !S::accepts(format)) {
            return false;   // the resource's word verbs speak nine
        }
        if constexpr (!opts.parity) {
            if (format.parity != UartParity::none) {
                return false;   // never SR.PE alone: the option is what judges the word
            }
        }
        const Divisor reg = divisor_for(kernel_hz<Clock>(), baud);
        if (!reg) {
            return false;
        }

        Chip::Interrupts::disable(S::irq);
        rx_.clear();
        tx_.clear();
        tx_drained_ = false;
        clear_errors();
        baud_ = baud;

        S::bus_clock(true);
        S::reset();
        if constexpr (opts.over8) {
            (void)S::oversampling8(true);
        }
        (void)S::configure(format, *reg);
        if constexpr (opts.parity) {
            parity_check_ = uart_parity_check(format);   // the vector's check of the word, decided once
        }
        if constexpr (opts.one_bit) {
            S::one_bit_sampling(true);
        }
        if constexpr (opts.half_duplex) {
            (void)S::half_duplex(true);
        }
        if constexpr (opts.rts || opts.cts) {
            (void)S::flow_control(opts.rts, opts.cts);
        }

        // Pads BEFORE the enable: TE's idle frame must land on a pad the block
        // already drives. The RX pad gets a pull-up, so that a line nobody
        // drives reads idle and not noise. RTS alone comes after it, below.
        if constexpr (opts.half_duplex) {
            TxPin::function(pins.tx.function, {.pull = PinPull::up,
                                               .open_drain = !opts.single_wire_push_pull,
                                               .speed = opts.tx_speed});
        } else {
            TxPin::function(pins.tx.function, {.speed = opts.tx_speed});
            RxPin::function(pins.rx.function, {.pull = PinPull::up});
        }
        if constexpr (opts.cts) {
            Chip::template Pad<opts.cts_pin>::function(opts.cts_pin.function, {.pull = PinPull::up});
        }

        // DMAT before the enable, so that the transmitter asks for its engine
        // from its first byte; DMAR AFTER the read that clears what the enable
        // left standing - the one read of DR this transport makes while it has
        // a receive engine, before the engine owns DR.
        if constexpr (has_tx_engine) {
            S::dma_transmit(true);
        }

        S::transmitter(true);
        S::receiver(true);
        S::enable(true);
        S::clear_by_read();
        if constexpr (has_rx_engine) {
            // Not RXNEIE: the engine takes RXNE, and a handler that also read
            // DR would race it for the byte. The vector waits for the end of a
            // burst: IDLE and the errors.
            arm_rx();
            S::dma_receive(true);
            rx_waiting_ = false;
            rx_parked_ = false;
            rx_parks_ = 0;
            S::interrupts(Cr1::idleie | Cr1::peie, true);
            S::error_interrupt(true);
        } else {
            S::rxne_interrupt(true);
        }
        if constexpr (has_tx_engine) {
            // A level below the receive ring's: a transmit engine that waits
            // leaves TXE standing and the line idle a while, and loses nothing.
            Chip::template arm_engine<TxEngine>(S::data_address(), Chip::template dma_tx_request<S::number>(),
                                                Chip::dma_level_waits, Chip::dma_irq_end);
        }
        // Without an engine TXE is armed on demand, by a write.

        if constexpr (opts.rts) {
            // Only once the receiver runs (ES0298 2.13.9 and its twins): the
            // block holds RTS low from RTSE on, ready to receive or not.
            Chip::template Pad<opts.rts_pin>::function(opts.rts_pin.function);
        }
        Chip::Interrupts::enable(S::irq);
        return true;
    }

    /// The interrupt body of WHICHEVER DMA engine this transport owns: call it
    /// from the vector of each. On the transmit engine a completion means the
    /// block has left the ring, so exactly that many bytes are released and what
    /// follows is started: a byte at least does, the last one being isr()'s, and
    /// so is the transmit edge. On the receive engine the marks have been
    /// counted as laps (the chip's service_ring()), half of the receive ring's
    /// producer index; they are also the edge of a stream that does not fall
    /// silent. A transfer error stops the engine: the receive one is bound again
    /// by the consumer's next look, and the transmit one's block stays in the
    /// ring for the next write to start again, with no edge until then
    /// (dma_faults() counts it).
    ///
    /// Returns true when the receive ring holds bytes its consumer has not
    /// been told of: the edge, as isr()'s.
    [[gnu::always_inline]] static bool dma_isr() {
        bool edge = false;
        if constexpr (has_tx_engine) {
            const uint8_t f = TxEngine::service();
            if ((f & TxEngine::flag_error) != 0u) {
                (void)TxEngine::abandon();
                bump(dma_faults_);
            } else if ((f & TxEngine::flag_complete) != 0u) {
                tx_.consume(static_cast<typename decltype(tx_)::index_t>(TxEngine::complete()));
                pump_tx();
            }
        }
        if constexpr (has_rx_engine) {
            const uint8_t f = Chip::template service_ring<RxEngine>();
            if ((f & RxEngine::flag_error) != 0u) {
                (void)RxEngine::abandon();
                bump(dma_faults_);
                rx_restart_ = true;
                rx_drained_ = false;
                edge = true;   // the consumer must come: its look binds the engine again
            } else if (f != 0u) {
                if (rx_parked_) {   // the engine moved: the wait for a frame goes on
                    rx_parked_ = false;
                    rx_behind_left_ = rx_behind_entries;
                    S::rxne_interrupt(true);
                }
                edge = told();   // the half or the full mark of a lap
            }
        }
        return edge;
    }

    /**
     * Ask the receive ring whether its consumer has something to do: the edge
     * the vectors report, asked from the consumer's side.
     *
     * NOBODY NEEDS TO ASK. isr() and dma_isr() report the edge - the idle line,
     * the first frame of a burst, the lap's marks - so a program posts
     * RxActivity from its vectors and polls nothing. This verb is the same gate
     * seen from the main context, for an owner that still asks: true when the
     * ring holds bytes and the consumer has found it empty since the last true,
     * from a vector or from here; asking twice is answering once. It also binds
     * again an engine a transfer error stopped, as every read verb does. It
     * reads neither SR nor DR: the errors are the vector's to count. False, and
     * free, without an engine.
     */
    static bool harvest() {
        if constexpr (!has_rx_engine) {
            return false;
        } else {
            if (rx_restart_) {
                arm_rx();
            }
            if (rx_parked_) {
                unpark_rx();
            }
            // The edge's test and its clear under the mask: told() takes the
            // same edge in the vectors, and one landing between the two would
            // report it a second time. waiting() is a look that writes nothing:
            // empty() may skip, moving the tail under a run the consumer holds.
            Guard guard;
            if (rx_.waiting() != 0u && rx_drained_) {
                rx_drained_ = false;
                return true;
            }
            return false;
        }
    }

    /// The times the vector took its wait for a frame down over an engine that
    /// did not move (rx_vector()), since init(). A measure of a starved ring,
    /// zero on a healthy one. Always 0, and free, without an engine.
    static uint32_t rx_parks() {
        if constexpr (has_rx_engine) {
            return rx_parks_;
        } else {
            return 0;
        }
    }

    /// DMA blocks this transport threw away because a transfer error had
    /// stopped them. Always 0, and free, without an engine.
    static uint8_t dma_faults() {
        if constexpr (has_tx_engine || has_rx_engine) {
            return dma_faults_;
        } else {
            return 0;
        }
    }

    /// The frames the transmitter still holds when the transmit ring runs dry:
    /// DR's and the shift register's (TC rises when the last has left it,
    /// 25.6.1). util/stream.hpp's tx_tail_us() turns it into the time between
    /// the transmit edge (tx_drained()) and tx_idle().
    static constexpr uint8_t tx_tail_frames = 2;

    /// A dynamic clock's user (util/clock.hpp's ClockUser). serves() is true
    /// for every rate: the baud is a run-time value, so whether the new rate
    /// makes it is prepare()'s question.
    static constexpr bool serves(uint32_t) { return true; }

    /// Whether the program's clock may go to `hz` now: `cannot` when no divisor
    /// makes this port's baud at the bus rate `hz` gives, `busy` while a byte
    /// is in the ring or the transmitter (tx_idle() false: a switch would cut a
    /// frame meant for the old rate), else `ready`; a port not running is
    /// always ready. Never waits, writes nothing; main context.
    static ClockReady prepare(uint32_t hz) {
        if (!S::enabled()) {
            return ClockReady::ready;
        }
        if (!divisor_for(Chip::template bus_hz_at<S::number>(hz), baud_)) {
            return ClockReady::cannot;
        }
        return tx_idle() ? ClockReady::ready : ClockReady::busy;
    }

    /// The clock has reached `hz`: load the divisor that keeps this port's baud
    /// at the new bus rate. BRR takes a write with the instance running, so a
    /// character that waits in DR is kept; a frame arriving across the switch
    /// is broken, the far end's to avoid, and counted as whatever error it
    /// ends in. Never waits; a port not running, or a rate prepare() would have
    /// answered `cannot` for, is left as it is. Main context.
    static void commit(uint32_t hz) {
        if (!S::enabled()) {
            return;
        }
        const Divisor reg = divisor_for(Chip::template bus_hz_at<S::number>(hz), baud_);
        if (!reg) {
            return;
        }
        S::regs().BRR = *reg;
    }
    /// The forced commit after a crystal's failure (util/clock.hpp's
    /// fail_over): no prepare(). What the transmitter held goes out at the
    /// wrong rate, the far end's to discard, and so may the frame arriving
    /// break; then the divisor for `hz`. False, and the port left as it was,
    /// when no divisor makes its baud at `hz` (prepare()'s `cannot`): the
    /// clock's follow_failure() then answers failed rather than leave a stale
    /// divisor unsaid. Main context.
    static bool fail_over(uint32_t hz) {
        const bool follows = prepare(hz) != ClockReady::cannot;
        if (follows) {
            commit(hz);
        }
        return follows;
    }

    /// Move the link to a different bit rate, the clock staying put. `hz` is
    /// the program's clock, as commit() takes it; the bus rate comes from it
    /// and the dividers in force. Never waits (util/stream.hpp's BaudChange):
    /// `closed` when the instance is not running, `unreachable` when no divisor
    /// makes `baud` at this clock, `busy` while a byte is in the ring or the
    /// transmitter (tx_idle() false), and nothing is written in any of the
    /// three; `done` once BRR is written. The drain is the caller's: the
    /// transmit edge (tx_drained()) says the ring ran dry, and tx_tail_frames
    /// frames are then still to go, tx_tail_us() long at the old baud.
    /// Received characters are kept, in the ring and in DR; one arriving across
    /// the write is broken, and no flag of this block tells of a frame half
    /// way in. Main context; the caller owns the agreement with the far end.
    static BaudChange set_baud(uint32_t hz, uint32_t baud) {
        if (!S::enabled()) {
            return BaudChange::closed;
        }
        const Divisor reg = divisor_for(Chip::template bus_hz_now<S::number>(hz), baud);
        if (!reg) {
            return BaudChange::unreachable;
        }
        if (!tx_idle()) {
            return BaudChange::busy;
        }
        S::regs().BRR = *reg;
        baud_ = baud;
        return BaudChange::done;
    }

    /// The divisor the bus clock `bus_hz` and `baud` ask for, with the
    /// options' samples a bit.
    static constexpr Divisor divisor_for(uint32_t bus_hz, uint32_t baud) {
        if constexpr (opts.over8) {
            return usart_v2_brr_over8(bus_hz, baud);
        } else {
            return usart_brr(bus_hz, baud);
        }
    }
    static constexpr uint32_t min_hz_for(uint32_t baud) {
        return opts.over8 ? usart_min_hz_over8(baud) : usart_min_hz(baud);
    }
    /// Whether `baud` is reachable from a bus clock `bus_hz`.
    static constexpr bool can_baud(uint32_t bus_hz, uint32_t baud) { return divisor_for(bus_hz, baud).has_value(); }
    /// The baud the port is ACTUALLY running at, from the divisor in the
    /// register at bus clock `bus_hz`: what a program reports instead of what
    /// it asked for.
    static uint32_t actual_baud(uint32_t bus_hz) {
        return opts.over8 ? usart_v2_actual_baud_over8(bus_hz, S::brr()) : usart_actual_baud(bus_hz, S::brr());
    }

    /// The instance's one interrupt body: call it from its vector, and from
    /// nowhere else.
    ///
    /// Returns true when the receive ring went from empty to not empty: the
    /// edge a program posts RxActivity on. Every such transition reports true
    /// and the consumer only empties the ring by draining it, so no wakeup is
    /// lost.
    ///
    /// UNDER THE OPTION `parity` THE INTERRUPT RECEIVER JUDGES PARITY FROM THE
    /// WORD AS WELL. With parity on, DR's word carries the received parity bit
    /// in its most significant bit (25.6.2), and the handler recomputes the
    /// parity of the data bits and that bit; a mismatch is a parity error
    /// exactly as SR.PE is, counted once whichever of the two said it, the byte
    /// dropped and reported to the ring. A write of DR can clear PE while the
    /// port transmits (ES0298 2.13.2 and its twins), and on the STM32F446RE,
    /// measured, it still happens in this handler's own order (one SR read, the
    /// DR read, then the write): about one errored frame in 10000 came with DR
    /// whole and PE clear, a race inside the status read that no order of reads
    /// and writes closes (docs/st/usart_v2.md).
    [[gnu::always_inline]] static bool isr() {
        Block& r = S::regs();
        const uint32_t st = r.SR;   // ONE read; the access of DR below completes the clears
        bool edge = false;

        // With a receive engine DR is the engine's, so this branch never reads
        // it: the machine of two states over the clears.
        if constexpr (has_rx_engine) {
            edge = rx_vector(st);
        } else if ((st & (Flag::rxne | Flag::ore)) != 0u) {
            // The read of DR clears RXNE and, after the SR read above, ORE, NF,
            // FE, PE and IDLE (25.6.1). An overrun without RXNE is the case
            // where the byte was already taken but ORE stands: the read clears
            // it, the byte is noise.
            const uint32_t word = r.DR;
            uint8_t b = static_cast<uint8_t>(word);
            uint32_t err = st & Flag::receive_errors;
            if constexpr (opts.parity) {
                const uint32_t check = parity_check_;
                // The format's data bits alone: with parity the word's top bit
                // is the parity's - bit 7 of a seven-bit character's byte. The
                // check's high half is the word's mask, data and parity; one
                // bit further down, the data's.
                if (check != 0u) {
                    b = static_cast<uint8_t>(word & (check >> 17));
                }
                // The word's parity, on a character that arrived (RXNE): an
                // overrun without RXNE reads a word already judged when it was
                // taken.
                if ((st & Flag::rxne) != 0u) {
                    if (check != 0u && uart_parity_wrong(check, word)) {
                        err |= Flag::pe;
                    }
                }
            }
            if (err != 0u) {
                if ((err & Flag::fe) != 0u) {
                    bump(frame_errors_);
                }
                if ((err & Flag::pe) != 0u) {
                    bump(parity_errors_);
                }
                if ((err & Flag::ne) != 0u) {
                    bump(noise_errors_);
                }
                if ((err & Flag::ore) != 0u) {
                    bump(hw_overruns_);
                }
            }
            // EVERY BYTE LOST IS REPORTED TO THE RECEIVE RING (its lost()): one
            // a full ring refuses or FE or PE drops, and an overrun's - the
            // shift register's, DR's own surviving it (25.6.1). The consumer's
            // next look skips everything queued.
            if ((st & Flag::rxne) != 0u) {
                if ((err & (Flag::fe | Flag::pe)) == 0u) {
                    const bool was_empty = rx_.empty();
                    if (rx_.push(b)) {
                        edge = was_empty;
                    } else {
                        bump(rx_overruns_);
                        rx_.lost();
                    }
                } else {
                    rx_.lost();
                }
            }
            if ((err & Flag::ore) != 0u) {
                rx_.lost();
            }
        }

        if ((st & Flag::txe) != 0u && (r.CR1 & Cr1::txeie) != 0u) {
            const auto v = tx_.pop();
            if (v) {
                r.DR = *v;
                // TC is this character's from here on. The write above clears it
                // only behind a read of SR (25.6.1), and the manual does not say
                // whether a TC that rose after that read goes too.
                r.SR = clears_tc;
            }
            if constexpr (has_tx_engine) {
                // The byte pump_tx() left to this entry, the engine claimed for
                // it with no block. DMAT comes back with DR written: TXE asks
                // from here on for a character that may be given.
                r.CR1 = r.CR1 & ~Cr1::txeie;
                r.CR3 = r.CR3 | Cr3::dmat;
                (void)TxEngine::complete();
                if (tx_.empty()) {
                    tx_drained_ = true;            // the transmit edge, tx_drained()'s
                } else {
                    pump_tx();                     // written while that one waited
                }
            } else if (!v) {
                r.CR1 = r.CR1 & ~Cr1::txeie;       // the ring dry: TXE would enter again for ever
                tx_drained_ = true;                // the transmit edge, tx_drained()'s
            }
        }
        return edge;
    }

    /**
     * Queue one byte; false when the ring is full (print() tries again). Main
     * context only, the ring's one producer; it does not wait.
     *
     * WITH AN ENGINE, A REFUSED BYTE STILL NUDGES. print() answers a false by
     * trying again for ever, so a path that can leave the transport unpoked
     * stops the program - and the ring is full precisely when nothing is
     * draining it. Without one a push that filled the ring already armed TXE,
     * and TXE is a condition that cannot be missed.
     */
    static bool write_byte(uint8_t b) {
        check_one_writer<UsartV2Uart>();   // debug builds: the claimed transport's one writer
        if (!tx_.push(b)) {
            if constexpr (has_tx_engine) {
                pump_tx();
            }
            return false;
        }
        if constexpr (has_tx_engine) {
            pump_tx();
        } else {
            S::txe_interrupt(true);
        }
        return true;
    }

    /// Fetch one received byte; false when nothing is pending.
    static bool read_byte(uint8_t& b) {
        if constexpr (has_rx_engine) {
            const std::span<const uint8_t> run = look();
            if (run.empty()) {
                return false;
            }
            b = run[0];
            return rx_.consume(1u);   // false: written over while held, rx_overruns()
        } else {
            const auto v = rx_.pop();
            if (!v) {
                return false;
            }
            b = *v;
            return true;
        }
    }

    /// Queue a run of bytes through the ring's contiguous span
    /// (util/stream.hpp's BulkSink). Returns the number queued, which is short
    /// of the run when the ring fills; it does not wait. Main context only,
    /// like write_byte(); the bytes are copied, so the caller's span is free
    /// again on return.
    ///
    /// THE FIRST BYTE GOES BEFORE THE COPY, without an engine: it is pushed and
    /// TXEIE armed exactly as write_byte() does, so an idle transmitter starts
    /// on it while the rest is copied. The handler disarms on the TXE entry that
    /// finds the ring empty, and that first byte was the whole ring, so the
    /// rest, once published, is armed again. A run that finds the ring full is
    /// write_byte()'s refusal. WITH AN ENGINE the run is copied whole and the
    /// engine pumped once, a block being what it starts on.
    static uint32_t write_bulk(std::span<const uint8_t> src) {
        check_one_writer<UsartV2Uart>();   // debug builds: the claimed transport's one writer
        uint32_t queued = 0;
        if constexpr (!has_tx_engine) {
            // write_byte()'s two steps, spelled here so that the run's path
            // holds no call: a full ring is its refusal, nothing to arm.
            if (src.empty() || !tx_.push(src[0])) {
                return 0;
            }
            S::txe_interrupt(true);
            queued = 1;
        }
        while (queued < src.size()) {
            auto dst = tx_.write_span();
            if (dst.empty()) {
                break;
            }
            const uint32_t chunk = dst.size() < src.size() - queued ? static_cast<uint32_t>(dst.size())
                                                                    : static_cast<uint32_t>(src.size() - queued);
            // Two pointers and no index, and the test at the bottom: a load, a
            // store, two steps and one branch a byte, where an index adds both
            // bases again every byte. `chunk` is at least one here: the room is
            // not empty and the run is not done.
            const uint8_t* from = src.data() + queued;
            uint8_t* to = dst.data();
            // A ring shorter than the crossover never takes memcpy: the test's
            // first half is a constant.
            if (tx_size >= Chip::copy_crossover && chunk >= Chip::copy_crossover) {
                (void)memcpy(to, from, chunk);
            } else {
                uint8_t* const end = to + chunk;
                do {
                    *to++ = *from++;
                } while (to != end);
            }
            tx_.publish(static_cast<typename decltype(tx_)::index_t>(chunk));
            queued += chunk;
        }
        if constexpr (has_tx_engine) {
            pump_tx();   // ONE nudge for the whole run
        } else if (queued > 1u) {
            S::txe_interrupt(true);   // the rest, behind a first byte the handler may have disarmed on
        }
        return queued;
    }

    /// Drain received bytes into `dst`; returns the number copied.
    static uint32_t read_bulk(std::span<uint8_t> dst) {
        uint32_t got = 0;
        while (got < dst.size()) {
            const std::span<const uint8_t> src = read_span();
            if (src.empty()) {
                break;
            }
            const uint32_t chunk = src.size() < dst.size() - got ? static_cast<uint32_t>(src.size())
                                                                 : static_cast<uint32_t>(dst.size() - got);
            for (uint32_t i = 0; i < chunk; ++i) {
                dst[got + i] = src[i];
            }
            (void)consume(chunk);   // an engine's run written over under the copy: rx_overruns()
            got += chunk;
        }
        return got;
    }

    /// The received bytes IN PLACE: the contiguous run ready to be read, never
    /// wrapping. With consume() it is util/stream.hpp's SpanSource, which
    /// LineReader drains a run at a time with no copy at all.
    static std::span<const uint8_t> read_span() {
        if constexpr (has_rx_engine) {
            return look();
        } else {
            return rx_.read_span();
        }
    }

    /// Release the first `count` bytes of read_span(), oldest first, clamped to
    /// what is queued. With a receive engine the release also JUDGES the run:
    /// false for one the engine wrote over while it was held, which
    /// rx_overruns() counts, the ring skipped to the engine's place.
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
    /// started, NEVER CLEARED: util/stream.hpp's SkippingSource, the epoch
    /// util/line_reader.hpp compares at every run. Without an engine it is the
    /// SkipRing's skips (modulo 2^8), one at the consumer's look after a byte a
    /// full ring refused or FE or PE dropped, or an overrun. With one it is the
    /// view's skips (a lap missed, a held run refused) and what the engine
    /// lost: an ORE, a restart after a transfer error.
    static uint32_t rx_skips() {
        if constexpr (has_rx_engine) {
            return rx_.skips() + rx_lost_;
        } else {
            return rx_.skips();
        }
    }

    /// THE WIRE IS IDLE: nothing queued, no block in flight, and the last
    /// frame's stop bit off the pad (SR.TC, 25.6.1). An engine's block holds
    /// its run in the ring until its completion, so an empty ring has none in
    /// flight; and the ring's last byte is written by isr(), which takes TC down
    /// behind it, so the flag never answers from a frame before that one.
    /// With bytes in the ring it reads no register; with none it reads SR, which
    /// begins the clear of any error standing there (rx_vector()).
    static bool tx_idle() { return tx_.empty() && (S::status() & Flag::tc) != 0u; }

    /// The bytes write_bulk() would take now: the transmit ring's free count
    /// (util/stream.hpp's RoomSink). Main context, the ring's producer; never
    /// waits. The room grows a byte at a time as the handler hands DR the
    /// ring's bytes; with a transmit engine a block holds its run in the ring
    /// until its completion, so it grows a block at a time.
    static uint32_t tx_room() { return tx_.room(); }

    /// The transmit ring's capacity: tx_room() when nothing is queued, the most
    /// a writer can ever find free.
    static constexpr uint32_t tx_capacity() { return decltype(tx_)::capacity(); }

    /// The transmit edge, told once (util/stream.hpp's EdgeSink): true when the
    /// transmitter has run the ring dry since the last true, the read clearing
    /// it. Raised by isr() on the TXE entry that finds the ring empty - the last
    /// byte just moved into the shift register, a frame before the wire is
    /// idle - or, with a transmit engine, on the one that writes the ring's
    /// last byte, two frames before at most: the glue reads it right after that
    /// body, in the instance's own vector. From main context the read is safe
    /// too, while that context is the ring's one producer: only a write it makes
    /// can arm the next edge.
    [[gnu::always_inline]] static bool tx_drained() {
        const bool drained = tx_drained_;
        if (drained) {
            tx_drained_ = false;
        }
        return drained;
    }

    /// What the receive side lost for want of room. Without an engine, each
    /// count is a byte the ring was full for; with one, a LAP the consumer did
    /// not keep up with, or a run written over while it was held: up to a
    /// ring's worth of bytes a count.
    static uint8_t rx_overruns() {
        if constexpr (has_rx_engine) {
            const uint32_t laps_lost = rx_.overruns();
            return static_cast<uint8_t>(laps_lost < 255u ? laps_lost : 255u);
        } else {
            return rx_overruns_;
        }
    }
    static uint8_t frame_errors() { return frame_errors_; }
    static uint8_t parity_errors() { return parity_errors_; }
    static uint8_t noise_errors() { return noise_errors_; }
    static uint8_t hw_overruns() { return hw_overruns_; }

    static void clear_errors() {
        rx_overruns_ = 0;
        frame_errors_ = 0;
        parity_errors_ = 0;
        noise_errors_ = 0;
        hw_overruns_ = 0;
        if constexpr (has_tx_engine || has_rx_engine) {
            dma_faults_ = 0;
        }
        if constexpr (has_rx_engine) {
            rx_.clear_overruns();
        }
    }

    /// Stop the port and give its pads back: the interrupt off, the engines
    /// stopped, the pads released, UE clear, the bus clock closed - no reset
    /// pulse. The engines stop before the block they serve, as the DMA's
    /// chapter asks. The pads go before UE does, so that the wire is not left
    /// to a stopped block. A DMA request DMAT or DMAR raised is HELD through the
    /// closed gate while its bit stands; init() starts from the reset line,
    /// which takes it away before an engine is armed again (docs/design/dma.md,
    /// the release contract). The rings are dropped, the bytes still queued
    /// with them: a program that wants them on the wire waits for tx_idle()
    /// first. Main context.
    static void release() {
        Chip::Interrupts::disable(S::irq);
        if constexpr (has_tx_engine) {
            TxEngine::stop();
        }
        if constexpr (has_rx_engine) {
            RxEngine::stop();
        }
        TxPin::release();
        if constexpr (!opts.half_duplex) {
            RxPin::release();
        }
        if constexpr (opts.rts) {
            Chip::template Pad<opts.rts_pin>::release();
        }
        if constexpr (opts.cts) {
            Chip::template Pad<opts.cts_pin>::release();
        }
        S::interrupts(Cr1::rxneie | Cr1::txeie | Cr1::idleie | Cr1::peie, false);
        S::error_interrupt(false);
        S::enable(false);
        S::bus_clock(false);
        if constexpr (has_rx_engine) {
            // The stopped engine's count stays where it was and is the ring's
            // head, so the tail goes to it: clear()'s two zeros would show the
            // bytes of the last lap as unread.
            (void)rx_.consume(RxRing::size);
        } else {
            rx_.clear();
        }
        tx_.clear();
    }

private:
    /**
     * Hand the transmit engine the ring's next contiguous run, if it is free to
     * take one.
     *
     * ALL BUT THE LAST BYTE THE RING HOLDS: that one is isr()'s, for TC's sake
     * (the header's "The ring's last byte is the handler's"). With one byte left
     * there is no block: TXEIE is armed, the engine staying claimed until the
     * entry. DMAT goes down first, because the request TXE raised is not
     * taken back by a write of DR that is not the engine's: measured on the
     * STM32F446's receive side, a request outlives the character that raised it
     * unless DMAR falls first, and here a block started later would write over
     * a character that waits.
     *
     * THE MASK COVERS THE CLAIM AND NOTHING ELSE. Two contexts race for the
     * engine - a print in the loop, a handler starting the ring's next run -
     * so the decision is taken masked: the run read and the engine's
     * test-and-set. The block starts with interrupts on, because a claimed
     * engine is not running and cannot complete under it. The run is read
     * INSIDE the mask so that a handler which queues bytes between the read and
     * the claim finds the engine claimed and leaves them to this run's
     * completion, rather than finding it free and starting a second block.
     *
     * Nothing kicks the first beat: TXE stands, and the engine writes DR as
     * soon as it runs.
     */
    static void pump_tx() {
        if constexpr (has_tx_engine) {
            std::span<const uint8_t> run;
            {
                Guard guard;
                run = tx_.read_span();
                if (run.empty() || !TxEngine::claim()) {
                    return;
                }
            }
            if (run.size() == tx_.count()) {
                run = run.first(run.size() - 1u);
                if (run.empty()) {
                    Chip::template assign_bit<Cr3::dmat>(S::regs().CR3, false);
                    S::txe_interrupt(true);
                    return;
                }
            }
            if constexpr (tx_size - 1u > Chip::dma_most_items) {
                if (run.size() > Chip::dma_most_items) {
                    run = run.first(Chip::dma_most_items);   // what one block counts
                }
            }
            (void)Chip::template launch<TxEngine>(run);
        }
    }

    /// Bind the receive engine over the whole storage, lap after lap from the
    /// first byte, and start the view over it empty, as its contract asks at
    /// that moment. Main context: the view is the consumer's.
    static void arm_rx() {
        if constexpr (has_rx_engine) {
            if (rx_restart_) {
                // The unread bytes went with the stopped engine: counted under
                // the mask, the receive vector counting an overrun into the
                // same word (count_errors()).
                increment_masked<Guard>(rx_lost_);
            }
            rx_restart_ = false;
            (void)Chip::template arm_ring<RxEngine>(S::data_address(), Chip::template dma_rx_request<S::number>(),
                                                    RxRingOf::storage, opts.rx_priority);
            rx_.clear();
            rx_drained_ = true;
        }
    }

    /// The consumer's look at the receive ring under an engine: an engine a
    /// transfer error stopped is bound again first (the look is the consumer's,
    /// so is the restart); a look that finds the ring empty RE-OPENS THE EDGE
    /// and looks again, so a byte that landed before the gate opened is in this
    /// run and one after it raises the edge. A wait for a frame the vector took
    /// down comes back first: rx_vector() says why the look is what brings it,
    /// and its entry counts an overrun that stood while it was down.
    static std::span<const uint8_t> look() {
        if (rx_restart_) {
            arm_rx();
        }
        const bool parked = rx_parked_;
        if (parked) {
            rx_drained_ = true;   // the entry behind tells, if the engine is still behind
            std::atomic_signal_fence(std::memory_order_seq_cst);
            unpark_rx();
        }
        std::span<const uint8_t> run = rx_.read_span();
        if (run.empty()) {
            rx_drained_ = true;
            std::atomic_signal_fence(std::memory_order_seq_cst);
            run = rx_.read_span();
        } else if (parked) {
            rx_drained_ = false;
        }
        return run;
    }

    /// A look brings the wait for a frame back. Masked for the decision alone,
    /// against a mark's entry doing the same; the next entry that finds the
    /// engine unmoved takes it down at once.
    static void unpark_rx() {
        Guard guard;
        if (rx_parked_) {
            rx_parked_ = false;
            rx_behind_left_ = 0;
            S::rxne_interrupt(true);
        }
    }

    /// THE EDGE'S GATE, for the vectors: true once per idle-to-busy transition
    /// of the consumer. Each vector calls it where the engine has written since
    /// the consumer was last told - an idle line, a burst's first frame, a lap's
    /// mark - or, from the wait taken down, is about to, so no look at the view
    /// is needed here, which a handler may not take: the view is the consumer's.
    [[gnu::always_inline]] static bool told() {
        if (rx_drained_) {
            rx_drained_ = false;
            return true;
        }
        return false;
    }

    [[gnu::always_inline]] static void count_errors(uint32_t err) {
        if ((err & Flag::ore) != 0u) {
            bump(hw_overruns_);
            rx_lost_ = rx_lost_ + 1u;
        }
        if ((err & Flag::fe) != 0u) {
            bump(frame_errors_);
        }
        if ((err & Flag::pe) != 0u) {
            bump(parity_errors_);
        }
        if ((err & Flag::ne) != 0u) {
            bump(noise_errors_);
        }
    }

    /// The vector's two turns: to waiting for the end of a burst, and to
    /// waiting for a frame. CR1 and CR3, a store each.
    [[gnu::always_inline]] static void wait_for_the_end(Block& r) {
        rx_waiting_ = false;
        rx_parked_ = false;
        r.CR1 = (r.CR1 & ~Cr1::rxneie) | Cr1::idleie | Cr1::peie;
        r.CR3 = r.CR3 | Cr3::eie;
    }
    [[gnu::always_inline]] static void wait_for_a_frame(Block& r) {
        r.CR1 = (r.CR1 & ~(Cr1::idleie | Cr1::peie)) | Cr1::rxneie;
        r.CR3 = r.CR3 & ~Cr3::eie;
    }

    /**
     * The receive engine's half of the vector: the header's two states, from
     * the one status read isr() made.
     *
     * WAITING FOR A FRAME (RXNEIE armed): an entry counts only once the engine
     * has moved since the wait began - otherwise it was the transmitter's, or
     * the engine has not yet read the character whose RXNE raised it. Then the
     * clear the last status read began is complete: SR is read again (the first
     * read may predate the engine's) and what it shows is counted; with none
     * standing, the vector turns back to waiting for the end.
     *
     * EVERY STATUS READ BEGINS A CLEAR the engine's read of DR may finish at any
     * moment after it, so an error is counted from the first read that shows it,
     * and `rx_counted_` keeps it from being counted again while it stands. One
     * read of SR that is not this vector's - tx_idle()'s, set_baud()'s and
     * prepare()'s through it, the program's own - can take an error away unseen.
     *
     * WAITING FOR THE END (IDLEIE, PEIE, EIE armed): an idle line or an error
     * begins its clear with the status read, is counted, and the vector turns
     * to waiting for a frame. An entry that shows neither, with no transmit
     * condition to explain it, is an idle line a status read elsewhere began to
     * clear and a frame finished before this vector ran (the vector held off
     * for a frame time): it is treated as the idle it was.
     *
     * A frame the engine takes between the status read and RXNEIE's arming
     * raises nothing: the engine's count is read before the arming and again
     * after it, and a difference is served at once. Every turn reports the
     * edge, which covers every byte the engine had written by then.
     *
     * AN OVERRUN WITH NOTHING TO TAKE. A starved engine that reads DR at last
     * before any status read saw the ORE leaves ORE up with RXNE down - the
     * character it took is out of DR, the one the overrun lost never reached it
     * - and RXNEIE, which ORE raises on its own (25.6.4), enters the wait for a
     * frame back to back with nothing for the engine to move: measured on the
     * STM32F446, the vector held the core until the next frame, at a message's
     * tail for ever. So an unmoved entry whose status read shows ORE without
     * RXNE reads DR - the clear that read began, with no byte the engine was
     * owed - counts the overrun unless the entry that began the wait already
     * did, and turns back to waiting for the end. A frame completing between
     * the two loads is the one the DR read takes, inside an overrun already.
     *
     * AN ENGINE THAT DOES NOT MOVE. RXNE stands under RXNEIE until the engine
     * reads DR, and nothing else may: the CPU's read takes a byte the engine is
     * owed, and clearing the flag with a written zero lets the next frame
     * overwrite DR with no ORE. So an entry that finds RXNE up and the engine
     * unmoved cannot clear what raised it, and left armed it enters again with
     * the thread never running for as long as the engine is starved.
     * rx_behind_entries such entries are let by (an engine merely behind another
     * one's burst); the next takes RXNEIE down, IDLE standing unread (its clear
     * needs the same read of DR, so IDLEIE would enter at once), and tells the
     * consumer, ahead of the byte. What brings RXNEIE back: the engine's half or
     * full mark, its proof of moving, or the consumer's look, the one way back
     * a burst too short for a mark has, since no interrupt of this block marks
     * an engine's read. So the consumer that was told comes, finds nothing, and
     * asks again by arming the entry that tells it again while the engine stays
     * starved: one entry a look, the kernel running between them. Nothing is
     * lost by the wait: the engine takes its characters whenever it is served,
     * and an overrun is counted at the first entry that sees it.
     */
    [[gnu::always_inline]] static bool rx_vector(uint32_t st) {
        Block& r = S::regs();
        bool edge = false;
        if (!rx_waiting_) {
            if ((st & (Flag::idle | Flag::receive_errors)) == 0u && (st & Flag::txe) != 0u &&
                (r.CR1 & Cr1::txeie) != 0u) {
                return false;   // the transmitter's entry
            }
            count_errors(st & Flag::receive_errors);
            rx_counted_ = static_cast<uint8_t>(st & Flag::receive_errors);
            rx_waiting_ = true;
            rx_behind_left_ = rx_behind_entries;
            const uint16_t at = static_cast<uint16_t>(RxEngine::remaining());
            rx_at_ = at;
            wait_for_a_frame(r);
            edge = told();
            if (static_cast<uint16_t>(RxEngine::remaining()) == at) {
                return edge;
            }
            // a frame came under the turn: served now, as its entry would
        }
        const uint16_t at = static_cast<uint16_t>(RxEngine::remaining());
        if (at == rx_at_) {
            if ((st & (Flag::ore | Flag::rxne)) != Flag::ore) {
                if ((st & Flag::rxne) == 0u) {
                    return edge;   // nothing stands: the transmitter's entry
                }
                // The engine has a character to take and has not taken it. The
                // errors this status read shows go with the engine's next read:
                // counted here, once, or never.
                const uint32_t fresh = st & Flag::receive_errors & ~uint32_t{rx_counted_};
                if (fresh != 0u) {
                    count_errors(fresh);
                    rx_counted_ = static_cast<uint8_t>(rx_counted_ | fresh);
                }
                const uint8_t left = rx_behind_left_;
                if (left != 0u) {
                    rx_behind_left_ = static_cast<uint8_t>(left - 1u);
                    return edge;
                }
                S::rxne_interrupt(false);
                rx_parked_ = true;
                rx_parks_ = rx_parks_ + 1u;
                return told() || edge;
            }
            // The overrun with nothing to take: DR read, the clear done.
            touch(r.DR);
            if ((rx_counted_ & Flag::ore) == 0u) {
                count_errors(Flag::ore);
            }
            wait_for_the_end(r);
            return told() || edge;
        }
        // The engine has moved. What `st` showed may have gone with its read of
        // DR and is counted from `st`; what stands now is a later frame's, or
        // came between the two reads.
        const uint32_t err = r.SR & Flag::receive_errors;
        count_errors((st & Flag::receive_errors & ~uint32_t{rx_counted_}) | err);
        if (err != 0u) {
            rx_counted_ = static_cast<uint8_t>(err);   // this read begins their clear: keep waiting for a frame
            rx_at_ = static_cast<uint16_t>(RxEngine::remaining());
        } else {
            wait_for_the_end(r);
        }
        const bool first = told();   // a burst's first frame: one frame raises no idle of its own
        return edge || first;
    }
};

} // namespace brio
