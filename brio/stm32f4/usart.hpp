/*
 * usart.hpp
 *
 * The STM32F4's USART (RM0090 ch. 30, RM0390 ch. 25, RM0383 ch. 19 -
 * one chapter, three manuals, the same registers) as a serial port for a
 * program: the console a program prints to, a line-oriented link, a
 * byte transport to another chip, or one of the protocol shapes the
 * peripheral offers (LIN, IrDA, smartcard, a synchronous master, mute
 * mode). The header has the two strata every brio serial driver has
 * (docs/design/serial.md is the stack above them):
 *
 *  Usart<n>              the resource: which instance (USART1..3, UART4/5,
 *                        USART6, UART7/8 - the family's numbering), where
 *                        its registers are, its bus and its gate, its
 *                        vector, and the whole register description of
 *                        the chapter as verbs - the frame, the divisor
 *                        in either oversampling, mute mode with both
 *                        wakes, LIN's break, single-wire half duplex,
 *                        IrDA, the smartcard, the synchronous clock, the
 *                        flow-control pair, the DMA requests, every flag
 *                        and every interrupt enable;
 *  Uart<n, pins, ...>    the task: the interrupt-driven byte transport
 *                        with two rings and one ISR body - every
 *                        console's personality, a ByteTransport for
 *                        print() and LineReader (util/stream.hpp's
 *                        concept, which is what lets util/line_reader.hpp
 *                        and print() compile here untouched). Its options
 *                        ride one trailing template parameter and cost
 *                        nothing when left at their defaults.
 *
 * The smallest use, the console on USART1's PA9/PA10, is written out at
 * Uart below (docs/stm32f4/usart.md carries it line by line): the two
 * pads named with the alternate function the datasheet gives them,
 * `using Serial = brio::Uart<1, console_pins>`, the instance's interrupt
 * vector bound to Serial::isr() by the program, `Serial::init(clock,
 * 115200)` after the clock task, then print(). init() computes the
 * divisor from the instance's APB clock as the clock type claims it, so
 * a port initialized before the clock task, with every bus still at the
 * 16 MHz reset rate, speaks at the wrong rate until the bus is raised,
 * and nothing refuses it.
 *
 * Who calls what, and from where. init() and release() are setup verbs:
 * main(), after the clock task and before interrupts are enabled
 * globally; init() waits for nothing beyond the bus gate's readback,
 * and release() with an engine waits, bounded, for each stream's EN to
 * read 0 (stm32f4/dma.hpp's abort()). isr() is the interrupt body: the
 * program's handler for the instance's vector calls it and nothing else
 * does, and with engines dma_isr() is the body of
 * each engine's stream vector; both run to completion like every
 * interrupt handler in brio, and tx_drained() is read by the program's
 * glue in the vector whose body raised it. The transmit verbs
 * (write_byte(), write_bulk(), tx_room(), and print() over them) and the
 * receive verbs
 * (read_byte(), read_bulk(), read_span() with consume(), rx_pending(),
 * harvest()) belong to the main context - setup, or the handler of an
 * active object, a brio object with an event queue the kernel serves one
 * event at a time - and never to an interrupt handler: each ring has one
 * producer and one consumer, and the interrupt body is the other end of
 * both. On the plain transport nothing masks interrupts: TXEIE is armed
 * through CR1's bit-band alias, one store a handler cannot split; with a
 * transmit engine the claim of the stream is taken masked, a dozen
 * cycles, and the block starts with interrupts on (pump_tx() below).
 * Beyond release(), nothing in the task waits: set_baud() and a
 * dynamic clock's prepare() answer busy while a byte is still on its
 * way out, the drain being the caller's (the transmit edge, then
 * tx_tail_frames frames; print()'s own wait for room in the ring is
 * util/print.hpp's).
 * Storage: the rings are the
 * task's own static arrays; write_bulk() copies the caller's span, which
 * is free again when it returns; read_span() hands out the ring's own
 * bytes, valid until consume() releases them. The resource's verbs have
 * no guard of their own: a program that drives Usart<n> beside a running
 * Uart on the same instance owns the ordering.
 *
 * The F1 lineage. This is the classic STM32 USART - SR/DR/BRR/CR1/CR2/
 * CR3/GTPR - the block the CH32V00x stratum drives under WCH's names,
 * and not the STM32G0's (ISR/ICR/TDR/RDR, FIFOs, a prescaler, a
 * wake-from-Stop unit). What that means for the code: the flags are
 * cleared by read sequences and not by a clear register (PE, FE, NE,
 * ORE and IDLE by reading SR then DR - 30.6.1 - TC by reading SR then
 * writing DR; RXNE by reading DR; LBD and CTS by writing 0), and the
 * handler is written around those sequences: it reads SR once, decides
 * from that copy, and lets the DR read do the clearing.
 *
 * Two rings and two flags. Bytes leave through a TX ring drained by
 * the TXE interrupt (write_byte() arms TXEIE, write_bulk() after a
 * run's first byte and again after the rest; the ISR disarms it when
 * the ring runs dry, because TXE stands for ever while the transmitter
 * is idle and would re-enter the handler without end), and arrive into
 * an RX ring filled by RXNE. isr() returns the "RX went non-empty" edge
 * that util/line_reader.hpp wants to post on - one event per idle-to-
 * busy transition, not one per byte. The transmit side's mirror is
 * tx_drained(), the edge the dry branch raises (with a transmit engine,
 * the completion that leaves the ring empty), and tx_room() the ring's
 * free count a writer asks before it queues (util/stream.hpp's
 * EdgeSink).
 *
 * The baud divisor (30.3.4): USARTDIV = fCK / (8 x (2 - OVER8) x baud),
 * a 12-bit mantissa and a 4-bit fraction in BRR. At OVER8 = 0 the
 * register value is simply fCK / baud in sixteenths - no field
 * arithmetic at all - and at OVER8 = 1 the fraction has three bits and
 * bit 3 must stay clear (30.6.3), which usart_brr_over8() lays out.
 * fCK is the instance's APB clock: PCLK2 for USART1 and USART6, PCLK1
 * for the rest (stm32f4/device_tables.hpp), and on this family the two
 * differ from HCLK at every rate above the buses' ceilings - the task's
 * init() asks the clock for the right one (stm32f4/clock.hpp's
 * apb_hz). Below 16 the generator has nothing to divide by: refused.
 *
 * A byte that arrived with an error is dropped rather than pushed: a
 * corrupted byte in a line assembler is worse than a gap, and the
 * counter says it happened. Noise alone (NE) keeps the byte and counts.
 * A port that runs a parity format says so in its type
 * (UartOptions::parity), and its interrupt receiver then judges each
 * word's parity itself as well as by SR.PE, which every F4 errata sheet
 * lets a write of DR clear while the port transmits (isr() below); a port
 * without the option refuses a parity format at init(), and a port with
 * a receive engine cannot have it. The byte that receiver hands on is the
 * format's data bits alone: a seven-bit frame's parity bit, bit 7 of DR
 * (RM0390 25.6.2), is taken off.
 *
 * Full and not. UART4, UART5, UART7 and UART8 have no synchronous mode,
 * no smartcard and no hardware flow control (30.5 table 148), and the
 * 0.5 and 1.5 stop bits are not theirs either (30.6.5). Each such verb
 * refuses on them at compile time where the instance is a template
 * argument and at run time where it is not.
 *
 * The modes exclude each other the way the chapter says (30.3.8 .. 30.3.11
 * and each mode's own list): half duplex is refused while LIN, smartcard
 * or IrDA is on; IrDA while LIN, half duplex or smartcard is on or the
 * stop bits are not one; LIN while half duplex, smartcard, IrDA or the
 * clock is on; the smartcard while LIN, half duplex or IrDA is on (it
 * wants the clock and 1.5 stop bits, which it sets itself); the
 * synchronous clock while LIN, half duplex or IrDA is on - each verb
 * refuses instead of storing a combination the chapter declares
 * undefined.
 *
 * Two optional DMA engine slots, the shape every brio Uart has: name a
 * stm32f4/dma.hpp DmaTxEngine and/or DmaRxEngine and the bytes move
 * without the CPU; name neither (the default, stm32f4/dma_engine.hpp's
 * NoDmaEngine) and every engine branch below disappears - `if constexpr`
 * throughout, so an engineless image carries no DMA code at all and is
 * byte-identical to the one built before the slots were filled.
 *
 * The receive engine runs circular over the whole ring, and the ring is
 * then not a Ring at all: the stream writes the receive storage lap after
 * lap (the engine's circular shape, stm32f4/dma.hpp) and the consumer
 * reads it through util/ring.hpp's HardwareRing, whose producer index is
 * the stream's own SxNDTR and the lap count its completion handler keeps.
 * Nothing re-arms anything between bytes, so no byte is lost between two
 * runs - there are no runs; what the consumer can lose is a lap it did
 * not keep up with, which the view counts and reports as rx_overruns(). A
 * vector held off past half a lap finds both marks at one entry and counts
 * a lap more than they prove (util/ring.hpp's ring_laps_of_marks()), so a
 * lap it missed is counted and skipped as well, never handed out as the
 * stream; the half lap's wire time is therefore the longest hold-off a
 * ring rides without a skip, and the ring is sized for it.
 *
 * A stream and a channel are not free here. On this family's controller
 * a peripheral reaches exactly the one or two (controller, stream,
 * channel) cells the request mapping gives it (RM0090 tables 43 and 44,
 * RM0390 tables 28 and 29, RM0383 tables 27 and 28 - they differ by
 * part), so an engine slot is checked against the reserve's serial
 * slice of those tables at compile time. A part class whose manual was
 * not read has no table, and an engine on it is refused rather than run
 * on a guessed channel.
 *
 * Under the receive engine the CPU never reads DR. IDLE, ORE, NE, FE and
 * PE go away only by a read of SR followed by a read of DR (RM0390
 * 25.6.1), and while DMAR is set the stream is what reads DR: a read by
 * the CPU would take a byte the stream was owed. So the channel's read is
 * the second half of every clear here - measured on the F446: a status
 * read by the CPU followed by the stream's next read of DR clears the
 * flags that status read saw, a flag raised after it surviving that read.
 * Two consequences of that hardware, both in the vector's design below:
 * a flag stands until the next frame arrives (so the interrupt it raises
 * is disarmed until then, or it would re-enter for ever), and clearing
 * IDLE that way also forgets the idle the clearing frame armed - a burst
 * of one frame after an idle the vector saw raises no IDLE of its own.
 *
 * The burst edge comes from a vector, never from a poll. With the receive
 * engine the USART's vector runs a two-state machine over the flags'
 * clears. Waiting for the end: IDLEIE, PEIE and EIE armed; an idle line
 * or an error enters, the status read counts the errors and begins the
 * clear, the edge is reported, and the vector turns to waiting for a
 * frame: those three disarmed, RXNEIE armed - the stream still takes the
 * byte (RXNE is its request), the interrupt only says one came, and its
 * read finished the clear. The next entry that finds the stream moved
 * (SxNDTR) counts what stands as new errors and, when none does, turns
 * back to waiting for the end and reports the edge again: that is the
 * edge of a burst of one frame, which has no idle of its own. The
 * circular stream's half and full marks report it too, so a stream that
 * never falls silent is not held for a lap. Two interrupts a burst, none
 * a byte. The edge itself is gated as the interrupt receiver's is: true
 * once per idle-to-busy transition of the consumer, re-opened when its
 * look finds the ring empty. A stream that does not move has the wait for
 * a frame taken down until its mark or the consumer's look (rx_vector()).
 *
 * What a burst is, then, is what IDLE says it is, and IDLE is not raised
 * everywhere the line was idle for a frame. On the F446, ES0298 2.13.1
 * ("idle frame is not detected if the receiver clock speed is deviated",
 * no workaround): after an idle of about one frame, a character from a
 * sender faster than this receiver starts before the idle frame is
 * counted, no IDLE is raised, and the engine takes the two bursts for
 * one - both told together at the next idle it does see, or at a mark.
 * The same geometry was read on the STM32G0's receiver, whose sheet
 * lists no such item (docs/stm32f4/usart.md, the bench findings). An idle
 * of a frame and a half or more was told after every burst from a sender
 * up to 3 % fast.
 *
 * What the channel's read cannot do: an error on the frame right after one
 * the vector counted is lost - the stream's read of that frame clears the
 * flag the count's status read saw, and it is the same bit. A run of k
 * errored frames in a row counts every other one; errors separated by a
 * clean frame count each.
 *
 * The pads are the application's: TX and RX as PinSel with the AF the
 * datasheet gives them (AF7 for USART1..3, AF8 for the rest), CTS and
 * RTS likewise through the options. init() hands them over before the
 * enable, so TE's idle frame lands on a pad the peripheral already
 * owns; the RX pad gets a pull-up so an unconnected line reads idle.
 */

#pragma once

#include <stdint.h>
#include <string.h>

#include <atomic>
#include <optional>
#include <span>

#include "stm32f4xx.h"

#include "kernel/shared.hpp"
#include "stm32f4/clock.hpp"
#include "stm32f4/device_tables.hpp"
#include "stm32f4/dma_engine.hpp"
#include "stm32f4/nvic.hpp"
#include "stm32f4/pin.hpp"
#include "stm32f4/platform.hpp"
#include "util/clock.hpp"
#include "util/ring.hpp"
#include "util/stream.hpp"

namespace brio {

// ---- the frame ------------------------------------------------------------------

enum class UartBits : uint8_t { seven = 7, eight = 8, nine = 9 };

enum class UartParity : uint8_t { none, even, odd };

/// CR2.STOP, all four codes (30.6.5); the half and one-and-a-half stops
/// are the FULL instances' alone.
enum class UartStop : uint8_t { one = 0, half = 1, two = 2, one_and_half = 3 };

/// The frame the two ends agree on. Defaults to 8N1.
struct UartFormat {
    UartBits bits = UartBits::eight;
    UartParity parity = UartParity::none;
    UartStop stop = UartStop::one;
};

/// The word length is the data bits plus the parity bit, and M has two
/// values: seven data bits exist only with parity, nine only without.
constexpr bool uart_format_valid(const UartFormat& f) {
    if (f.bits == UartBits::seven) {
        return f.parity != UartParity::none;
    }
    if (f.bits == UartBits::nine) {
        return f.parity == UartParity::none;
    }
    return true;
}

/// CR1's M, PCE and PS for a format.
constexpr uint32_t usart_cr1_format(const UartFormat& f) {
    uint32_t v = 0;
    const bool parity = f.parity != UartParity::none;
    if (f.bits == UartBits::nine || (f.bits == UartBits::eight && parity)) {
        v |= USART_CR1_M;
    }
    if (parity) {
        v |= USART_CR1_PCE;
    }
    if (f.parity == UartParity::odd) {
        v |= USART_CR1_PS;
    }
    return v;
}

constexpr uint32_t usart_cr2_stop(UartStop s) {
    return static_cast<uint32_t>(s) << USART_CR2_STOP_Pos;
}

/// The mask of the data bits a frame carries in DR (the parity bit,
/// when there is one, is the receiver's to check and not the byte's).
constexpr uint16_t uart_data_mask(const UartFormat& f) {
    return f.bits == UartBits::nine ? 0x1FFu : f.bits == UartBits::eight ? 0xFFu : 0x7Fu;
}

/// The interrupt receiver's parity check of the received word, decided
/// once from the format (Uart's isr() says why it exists): 0 with parity
/// off, otherwise one word - the received word's mask in the high half
/// (the data bits and the parity bit, which takes the word's most
/// significant bit, RM0390 25.6.2: bit 8 with M = 1, bit 7 with M = 0)
/// and, in the low half, a table indexed by the word folded to a nibble
/// whose bit is 1 where the parity is wrong. 0x6996 has bit k set exactly
/// where k has an odd count of ones: even parity is wrong there, odd
/// parity everywhere else (0x9669).
constexpr uint32_t uart_parity_check(const UartFormat& f) {
    if (f.parity == UartParity::none) {
        return 0u;
    }
    const uint32_t word_mask = f.bits == UartBits::eight ? 0x1FFu : 0xFFu;
    const uint32_t wrong = f.parity == UartParity::even ? 0x6996u : 0x9669u;
    return (word_mask << 16) | wrong;
}

/// Whether the received word `word` has the wrong parity under `check`
/// (uart_parity_check(), nonzero). The word masked, folded to a nibble
/// by two shifts and exclusive ORs - the nibble's ones count has the
/// parity of the word's - and the table's bit for that nibble: no loop,
/// no call.
[[gnu::always_inline]] constexpr bool uart_parity_wrong(uint32_t check, uint32_t word) {
    uint32_t x = word & (check >> 16);
    x ^= x >> 8;
    x ^= x >> 4;
    return ((check >> (x & 0xFu)) & 1u) != 0u;
}

// 0x5A has four ones: with its parity bit (the word's MSB) clear it is
// even, set it is odd; a seven-bit word ignores DR's bit 8.
static_assert(uart_parity_check({}) == 0u);
// The data bits under a parity format, one bit below the word's mask: what
// the interrupt receiver hands on (Uart's isr()).
static_assert((uart_parity_check({.parity = UartParity::even}) >> 17) ==
              uart_data_mask({.parity = UartParity::even}));
static_assert((uart_parity_check({.bits = UartBits::seven, .parity = UartParity::odd}) >> 17) ==
              uart_data_mask({.bits = UartBits::seven, .parity = UartParity::odd}));
static_assert(!uart_parity_wrong(uart_parity_check({.parity = UartParity::even}), 0x05Au));
static_assert(uart_parity_wrong(uart_parity_check({.parity = UartParity::even}), 0x15Au));
static_assert(!uart_parity_wrong(uart_parity_check({.parity = UartParity::odd}), 0x15Au));
static_assert(uart_parity_wrong(uart_parity_check({.parity = UartParity::odd}), 0x05Au));
static_assert(uart_parity_wrong(uart_parity_check({.parity = UartParity::odd}), 0x1FEu));
static_assert(!uart_parity_wrong(uart_parity_check({.bits = UartBits::seven, .parity = UartParity::even}), 0x05Au));
static_assert(uart_parity_wrong(uart_parity_check({.bits = UartBits::seven, .parity = UartParity::even}), 0x0DAu));
static_assert(!uart_parity_wrong(uart_parity_check({.bits = UartBits::seven, .parity = UartParity::even}), 0x15Au));
static_assert(!uart_parity_wrong(uart_parity_check({.bits = UartBits::seven, .parity = UartParity::odd}), 0x0DAu));
static_assert(uart_parity_wrong(uart_parity_check({.bits = UartBits::seven, .parity = UartParity::odd}), 0x05Au));

// ---- the divisor (30.3.4, 30.6.3) ----------------------------------------------------

/// BRR at OVER8 = 0: fCK / baud in sixteenths, rounded to nearest; 16
/// is the smallest value the generator can divide by and 0xFFFF the
/// register's top. Empty when the rate cannot be produced.
constexpr std::optional<uint16_t> usart_brr(uint32_t hz, uint32_t baud) {
    if (hz == 0u || baud == 0u) {
        return std::nullopt;
    }
    const uint32_t div = (hz + baud / 2u) / baud;
    if (div < 16u || div > 0xFFFFu) {
        return std::nullopt;
    }
    return static_cast<uint16_t>(div);
}

/// BRR at OVER8 = 1: USARTDIV = fCK / (8 x baud) (RM0390 25.4.4,
/// equation 1), so fCK / baud is USARTDIV in EIGHTHS - its integer part
/// the mantissa in bits 15:4, its three-bit fraction in bits 2:0 with bit
/// 3 clear; 8 (a USARTDIV of 1, the rate fCK / 8) is the smallest the
/// generator divides by. Pinned against the manual's own example in the
/// family fixture (8 MHz, 9600 baud: 0x681).
constexpr std::optional<uint16_t> usart_brr_over8(uint32_t hz, uint32_t baud) {
    if (hz == 0u || baud == 0u) {
        return std::nullopt;
    }
    const uint32_t div = (hz + baud / 2u) / baud;   // USARTDIV in eighths
    if (div < 8u || (div >> 3) > 0xFFFu) {
        return std::nullopt;
    }
    return static_cast<uint16_t>(((div >> 3) << 4) | (div & 0x7u));
}

/// The rate a BRR value really gives at fCK, either oversampling.
constexpr uint32_t usart_actual_baud(uint32_t hz, uint16_t brr) {
    return brr == 0u ? 0u : hz / brr;
}
constexpr uint32_t usart_actual_baud_over8(uint32_t hz, uint16_t brr) {
    const uint32_t eighths = (static_cast<uint32_t>(brr >> 4) << 3) | (brr & 0x7u);
    return eighths == 0u ? 0u : hz / eighths;
}

/// The smallest fCK that can produce `baud`: sixteen (eight) clocks a bit.
constexpr uint32_t usart_min_hz(uint32_t baud) { return baud * 16u; }
constexpr uint32_t usart_min_hz_over8(uint32_t baud) { return baud * 8u; }

// ---- the modes' vocabulary -------------------------------------------------------------

/// Mute mode (30.3.6): the receiver asleep until the line goes idle, or
/// until a frame whose MSB is set carries this node's 4-bit address.
enum class MuteWake : uint8_t { idle_line, address_mark };

struct MuteConfig {
    MuteWake wake = MuteWake::idle_line;
    uint8_t address = 0;   ///< 0..15, for address_mark (CR2.ADD)
};

constexpr bool mute_valid(const MuteConfig& c) { return c.address <= 15u; }

/// LIN mode (30.3.8): the break of thirteen low bits SBK sends, and its
/// detection at ten or eleven bits with its own flag and interrupt.
struct LinConfig {
    bool break_11bit = false;   ///< LBDL: 11-bit detection instead of 10
    bool break_interrupt = false;
};

/// IrDA (30.3.11): the SIR encoder on TX and decoder on RX, normal mode
/// at the bit rate (a 3/16 pulse) or low-power mode on the prescaled
/// clock (GTPR.PSC, 8 bits). A prescaler of 0 is Reserved and refused,
/// and so is NORMAL mode with any prescaler but 1: GTPR's description
/// (RM0090 30.6.7, RM0390 25.6.7) says "In normal IrDA mode: PSC must be
/// set to 00000001" - this ENDEC's normal-mode receiver has no glitch
/// filter to program, unlike a part whose PSC filters in both modes.
struct IrdaConfig {
    bool low_power = false;
    uint8_t prescaler = 1;
};

/// The synchronous mode's three choices (30.3.9, figure 316): the
/// clock's idle level (CPOL), the capture edge (CPHA) and whether the
/// last data bit gets a clock pulse too (LBCL).
struct UsartSyncConfig {
    bool clock_idle_high = false;
    bool capture_second_edge = false;
    bool last_bit_clock = false;
};

/// The smartcard (30.3.10): the ISO 7816-3 asynchronous protocol on a
/// single wire with the clock on CK - NACK on a parity error, the guard
/// time in bit times (GTPR.GT) and the clock prescaler (GTPR.PSC, five
/// bits, the source divided by twice the value).
struct SmartcardConfig {
    bool nack = true;
    uint8_t guard_time = 0;
    uint8_t clock_prescaler = 1;   ///< 1..31: fCK / (2 x value) on CK
};

constexpr bool irda_valid(const IrdaConfig& c) {
    return c.prescaler != 0u && (c.low_power || c.prescaler == 1u);
}
constexpr bool smartcard_valid(const SmartcardConfig& c) {
    return c.clock_prescaler >= 1u && c.clock_prescaler <= 31u;
}

/// The SR bits, spelled once for the handlers and the suites.
struct UsartFlag {
    UsartFlag() = delete;
    static constexpr uint32_t pe = USART_SR_PE;
    static constexpr uint32_t fe = USART_SR_FE;
    static constexpr uint32_t ne = USART_SR_NE;
    static constexpr uint32_t ore = USART_SR_ORE;
    static constexpr uint32_t idle = USART_SR_IDLE;
    static constexpr uint32_t rxne = USART_SR_RXNE;
    static constexpr uint32_t tc = USART_SR_TC;
    static constexpr uint32_t txe = USART_SR_TXE;
    static constexpr uint32_t lbd = USART_SR_LBD;
    static constexpr uint32_t cts = USART_SR_CTS;
    /// The four the receiver may attach to a byte.
    static constexpr uint32_t receive_errors = pe | fe | ne | ore;
    /// The write-zero-to-clear ones (30.6.1); every other bit ignores a
    /// write.
    static constexpr uint32_t rc_w0 = rxne | tc | lbd | cts;
};

/// The Cortex-M4's peripheral bit-band alias of the bit `mask` names in
/// the register at `r` (RM0390 2.2.5, PM0214 2.2.5: every peripheral of
/// this family sits in the first megabyte of 0x4000_0000). A store there
/// is a read-modify-write of that bit alone, done by the core as one
/// locked access: a handler cannot run between its read and its write,
/// so nothing a handler does to the register's other bits is lost - and
/// it is one instruction where the read-modify-write is three.
template <uint32_t mask>
[[gnu::always_inline]] inline void usart_bit_alias(volatile uint32_t& r, bool on) {
    static_assert(mask != 0u && (mask & (mask - 1u)) == 0u, "one bit");
    constexpr uint32_t bit = static_cast<uint32_t>(__builtin_ctz(mask));
    const uintptr_t a = reinterpret_cast<uintptr_t>(&r);
    *reinterpret_cast<volatile uint32_t*>(0x4200'0000u + (a - 0x4000'0000u) * 32u + bit * 4u) =
        on ? 1u : 0u;
}

// =============================================================================
// Usart<n>: the resource
// =============================================================================

/**
 * One serial instance, register by register. Every verb stores what it
 * names and nothing else; a verb whose combination the chapter declares
 * undefined, or whose feature the instance has not got, refuses (false,
 * nothing written). The task below is written on these verbs; a program
 * that wants the chapter beyond the transport - a break on a LIN line,
 * a muted receiver, an IrDA pulse, a card clock - reaches them here.
 */
template <uint8_t n>
struct Usart {
    static_assert(usart_present(n),
                  "brio Usart: this device has no serial instance of that number (the "
                  "device header declares no base for it)");

    Usart() = delete;

    static constexpr uint8_t number = n;
    static constexpr bool on_apb2 = usart_on_apb2(n);
    /// Synchronous mode, smartcard, hardware flow control and the half
    /// stop bits: the FULL instances' (USART1, 2, 3, 6).
    static constexpr bool is_full = usart_is_full(n);
    static constexpr IRQn_Type irq = usart_irq(n);

    static USART_TypeDef& regs() { return *reinterpret_cast<USART_TypeDef*>(usart_base(n)); }

    // ---- the gate and the reset -----------------------------------------------------------
    static void bus_clock(bool on) {
        if constexpr (on_apb2) {
            Rcc::apb2_clock(usart_clock_mask(n), on);
        } else {
            Rcc::apb1_clock(usart_clock_mask(n), on);
        }
    }
    static bool bus_clock() {
        if constexpr (on_apb2) {
            return Rcc::apb2_clock(usart_clock_mask(n));
        } else {
            return Rcc::apb1_clock(usart_clock_mask(n));
        }
    }
    /// Every register to its reset value through the RCC's reset line.
    static void reset() {
        if constexpr (on_apb2) {
            Rcc::apb2_reset(usart_clock_mask(n));
        } else {
            Rcc::apb1_reset(usart_clock_mask(n));
        }
    }

    // ---- enables ---------------------------------------------------------------------------
    static bool enabled() { return (regs().CR1 & USART_CR1_UE) != 0u; }
    /// UE: off, the prescalers and the outputs stop at the end of the
    /// current byte (30.6.4).
    static void enable(bool on) { bit(regs().CR1, USART_CR1_UE, on); }
    static void transmitter(bool on) { bit(regs().CR1, USART_CR1_TE, on); }
    static void receiver(bool on) { bit(regs().CR1, USART_CR1_RE, on); }

    // ---- the frame and the rate -------------------------------------------------------------
    /// Write the frame into CR1 (M, PCE, PS - the rest of the register
    /// kept) and CR2 (STOP), and the divisor into BRR. Refuses a format
    /// the word length cannot carry, a half stop bit on a non-full
    /// instance, and a divisor below 16.
    static bool configure(const UartFormat& f, uint16_t brr) {
        if (!uart_format_valid(f) || brr < 16u) {
            return false;
        }
        if (!is_full && (f.stop == UartStop::half || f.stop == UartStop::one_and_half)) {
            return false;
        }
        USART_TypeDef& r = regs();
        r.CR1 = (r.CR1 & ~(USART_CR1_M | USART_CR1_PCE | USART_CR1_PS)) | usart_cr1_format(f);
        r.CR2 = (r.CR2 & ~USART_CR2_STOP_Msk) | usart_cr2_stop(f.stop);
        r.BRR = brr;
        return true;
    }
    static bool stop_bits(UartStop s) {
        if (!is_full && (s == UartStop::half || s == UartStop::one_and_half)) {
            return false;
        }
        // 30.3.11: IrDA wants one stop bit.
        if ((regs().CR3 & USART_CR3_IREN) != 0u && s != UartStop::one) {
            return false;
        }
        regs().CR2 = (regs().CR2 & ~USART_CR2_STOP_Msk) | usart_cr2_stop(s);
        return true;
    }
    static bool set_brr(uint16_t v) {
        if (v < 16u) {
            return false;
        }
        regs().BRR = v;
        return true;
    }
    static uint16_t brr() { return static_cast<uint16_t>(regs().BRR); }
    /// OVER8 (30.6.4): eight samples a bit instead of sixteen, twice the
    /// top rate for half the receiver's tolerance. Written with UE clear
    /// only, per the bit's description: refused otherwise.
    static bool oversampling8(bool on) {
        if (enabled()) {
            return false;
        }
        bit(regs().CR1, USART_CR1_OVER8, on);
        return true;
    }
    static bool oversampling8() { return (regs().CR1 & USART_CR1_OVER8) != 0u; }
    /// The rate the divisor in the register gives at this fCK, in the
    /// oversampling the register says.
    static uint32_t actual_baud(uint32_t fck) {
        const uint16_t v = brr();
        return oversampling8() ? usart_actual_baud_over8(fck, v) : usart_actual_baud(fck, v);
    }
    /// ONEBIT (30.6.6): one sample per bit instead of three, more
    /// tolerance to a clock deviation, no noise detection.
    static void one_bit_sampling(bool on) { bit(regs().CR3, USART_CR3_ONEBIT, on); }

    // ---- the modes -------------------------------------------------------------------------------
    /// Mute mode: WAKE and ADD written, RWU left to mute()/unmute()
    /// because 30.3.6 wants the receiver to have seen a byte before an
    /// idle-line wake can work.
    static bool mute_mode(const MuteConfig& c) {
        if (!mute_valid(c)) {
            return false;
        }
        bit(regs().CR1, USART_CR1_WAKE, c.wake == MuteWake::address_mark);
        regs().CR2 = (regs().CR2 & ~USART_CR2_ADD_Msk) | (static_cast<uint32_t>(c.address) << USART_CR2_ADD_Pos);
        return true;
    }
    /// Put the receiver to sleep. 30.6.4's RWU note: under an address-
    /// mark wake RWU must not be set while RXNE stands - refused then.
    static bool mute() {
        if ((regs().CR1 & USART_CR1_WAKE) != 0u && (regs().SR & USART_SR_RXNE) != 0u) {
            return false;
        }
        regs().CR1 |= USART_CR1_RWU;
        return true;
    }
    static void unmute() { regs().CR1 &= ~USART_CR1_RWU; }
    static bool muted() { return (regs().CR1 & USART_CR1_RWU) != 0u; }

    /// LIN mode (30.3.8). Refused while half duplex, smartcard, IrDA or
    /// the clock is on (30.6.5's LINEN: "CLKEN, STOP[1:0], SCEN, HDSEL
    /// and IREN bits must be kept cleared").
    static bool lin(const LinConfig& c) {
        if ((regs().CR3 & (USART_CR3_HDSEL | USART_CR3_IREN | USART_CR3_SCEN)) != 0u ||
            (regs().CR2 & USART_CR2_CLKEN) != 0u) {
            return false;
        }
        uint32_t v = regs().CR2 & ~(USART_CR2_LBDL | USART_CR2_LBDIE);
        v |= USART_CR2_LINEN;
        if (c.break_11bit) { v |= USART_CR2_LBDL; }
        if (c.break_interrupt) { v |= USART_CR2_LBDIE; }
        regs().CR2 = v;
        return true;
    }
    static void lin_off() { regs().CR2 &= ~(USART_CR2_LINEN | USART_CR2_LBDL | USART_CR2_LBDIE); }
    static bool lin_enabled() { return (regs().CR2 & USART_CR2_LINEN) != 0u; }
    /// SBK: one break frame after the current one; the bit clears itself
    /// when the break's stop bit is out. Thirteen bits long in LIN mode,
    /// ten or eleven elsewhere (30.3.2).
    static void send_break() { regs().CR1 |= USART_CR1_SBK; }
    static bool break_pending() { return (regs().CR1 & USART_CR1_SBK) != 0u; }

    /// Single-wire half duplex (30.3.10): TX and RX joined inside the
    /// chip, the RX pad unused. Refused while LIN, smartcard or IrDA is
    /// on, or the clock.
    static bool half_duplex(bool on) {
        if (on && ((regs().CR2 & (USART_CR2_LINEN | USART_CR2_CLKEN)) != 0u ||
                   (regs().CR3 & (USART_CR3_IREN | USART_CR3_SCEN)) != 0u)) {
            return false;
        }
        bit(regs().CR3, USART_CR3_HDSEL, on);
        return true;
    }
    static bool half_duplex() { return (regs().CR3 & USART_CR3_HDSEL) != 0u; }

    /// IrDA (30.3.11): refused while LIN, half duplex or smartcard is on,
    /// with stop bits other than one, or with a prescaler irda_valid()
    /// refuses (zero, or other than 1 in normal mode). PSC is GTPR's low
    /// byte.
    static bool irda(const IrdaConfig& c) {
        if (!irda_valid(c)) {
            return false;
        }
        if ((regs().CR2 & USART_CR2_LINEN) != 0u || (regs().CR3 & (USART_CR3_HDSEL | USART_CR3_SCEN)) != 0u) {
            return false;
        }
        if ((regs().CR2 & USART_CR2_STOP_Msk) != 0u) {
            return false;
        }
        regs().GTPR = (regs().GTPR & ~USART_GTPR_PSC_Msk) | c.prescaler;
        uint32_t v = regs().CR3 & ~USART_CR3_IRLP;
        if (c.low_power) { v |= USART_CR3_IRLP; }
        v |= USART_CR3_IREN;
        regs().CR3 = v;
        return true;
    }
    static void irda_off() { regs().CR3 &= ~(USART_CR3_IREN | USART_CR3_IRLP); }
    static bool irda_enabled() { return (regs().CR3 & USART_CR3_IREN) != 0u; }

    /// The smartcard (30.3.10): a FULL instance's. Sets the clock (CLKEN),
    /// 1.5 stop bits and SCEN; refused while LIN, half duplex or IrDA
    /// is on, or with a prescaler outside 1..31. The card's clock is
    /// fCK / (2 x prescaler) on the CK pad, the guard time in bit times.
    static bool smartcard(const SmartcardConfig& c) {
        if constexpr (!is_full) {
            (void)c;
            return false;
        } else {
            if (!smartcard_valid(c)) {
                return false;
            }
            if ((regs().CR2 & USART_CR2_LINEN) != 0u || (regs().CR3 & (USART_CR3_HDSEL | USART_CR3_IREN)) != 0u) {
                return false;
            }
            regs().GTPR = (static_cast<uint32_t>(c.guard_time) << USART_GTPR_GT_Pos) | c.clock_prescaler;
            regs().CR2 = (regs().CR2 & ~USART_CR2_STOP_Msk) | usart_cr2_stop(UartStop::one_and_half) | USART_CR2_CLKEN;
            uint32_t v = regs().CR3 & ~USART_CR3_NACK;
            if (c.nack) { v |= USART_CR3_NACK; }
            v |= USART_CR3_SCEN;
            regs().CR3 = v;
            return true;
        }
    }
    static void smartcard_off() {
        if constexpr (is_full) {
            regs().CR3 &= ~(USART_CR3_SCEN | USART_CR3_NACK);
        }
    }
    static bool smartcard_enabled() {
        if constexpr (!is_full) {
            return false;
        } else {
            return (regs().CR3 & USART_CR3_SCEN) != 0u;
        }
    }

    /// THE SYNCHRONOUS MODE (30.3.9): the CK pad carries a clock while
    /// the transmitter shifts - and only then; the receiver samples on
    /// it. A FULL instance's. Refused while LIN, half duplex, IrDA or
    /// the smartcard is on, and while the transmitter or the receiver is
    /// enabled - CPOL, CPHA and LBCL "should not be written while the
    /// transmitter is enabled", so the caller pauses both around this
    /// verb. The CK pad is the caller's to hand to the peripheral.
    static bool synchronous(const UsartSyncConfig& c) {
        if constexpr (!is_full) {
            (void)c;
            return false;
        } else {
            if ((regs().CR2 & USART_CR2_LINEN) != 0u ||
                (regs().CR3 & (USART_CR3_HDSEL | USART_CR3_IREN | USART_CR3_SCEN)) != 0u) {
                return false;
            }
            if ((regs().CR1 & (USART_CR1_TE | USART_CR1_RE)) != 0u) {
                return false;
            }
            uint32_t v = regs().CR2 & ~(USART_CR2_CPOL | USART_CR2_CPHA | USART_CR2_LBCL);
            if (c.clock_idle_high) { v |= USART_CR2_CPOL; }
            if (c.capture_second_edge) { v |= USART_CR2_CPHA; }
            if (c.last_bit_clock) { v |= USART_CR2_LBCL; }
            v |= USART_CR2_CLKEN;
            regs().CR2 = v;
            return true;
        }
    }
    /// CLKEN and its three companions dropped; the same TE/RE rule.
    static bool synchronous_off() {
        if constexpr (!is_full) {
            return false;
        } else {
            if ((regs().CR1 & (USART_CR1_TE | USART_CR1_RE)) != 0u) {
                return false;
            }
            regs().CR2 &= ~(USART_CR2_CLKEN | USART_CR2_CPOL | USART_CR2_CPHA | USART_CR2_LBCL);
            return true;
        }
    }
    static bool synchronous_enabled() {
        if constexpr (!is_full) {
            return false;
        } else {
            return (regs().CR2 & USART_CR2_CLKEN) != 0u;
        }
    }

    /// The hardware flow-control pair (30.3.12): RTS driven low while
    /// the receiver can take a frame, CTS sampled before each frame goes
    /// out. A FULL instance's.
    static bool flow_control(bool rts, bool cts) {
        if constexpr (!is_full) {
            (void)rts; (void)cts;
            return false;
        } else {
            bit(regs().CR3, USART_CR3_RTSE, rts);
            bit(regs().CR3, USART_CR3_CTSE, cts);
            return true;
        }
    }
    static bool rts_enabled() { return (regs().CR3 & USART_CR3_RTSE) != 0u; }
    static bool cts_enabled() { return (regs().CR3 & USART_CR3_CTSE) != 0u; }

    static void dma_transmit(bool on) { bit(regs().CR3, USART_CR3_DMAT, on); }
    static void dma_receive(bool on) { bit(regs().CR3, USART_CR3_DMAR, on); }

    // ---- interrupts and flags (30.4, table 147) -------------------------------------------------------
    /// CR1's five enables: USART_CR1_PEIE, TXEIE, TCIE, RXNEIE (ORE rides
    /// it), IDLEIE. The single-bit verbs store through the bit-band alias:
    /// one store, and atomic against a handler that rewrites CR1's other
    /// bits (the receive engine's vector does).
    static void interrupts(uint32_t cr1_mask, bool on) { bit(regs().CR1, cr1_mask, on); }
    static void rxne_interrupt(bool on) { usart_bit_alias<USART_CR1_RXNEIE>(regs().CR1, on); }
    static void txe_interrupt(bool on) { usart_bit_alias<USART_CR1_TXEIE>(regs().CR1, on); }
    static bool txe_interrupt() { return (regs().CR1 & USART_CR1_TXEIE) != 0u; }
    static void tc_interrupt(bool on) { usart_bit_alias<USART_CR1_TCIE>(regs().CR1, on); }
    static void idle_interrupt(bool on) { usart_bit_alias<USART_CR1_IDLEIE>(regs().CR1, on); }
    static void parity_interrupt(bool on) { usart_bit_alias<USART_CR1_PEIE>(regs().CR1, on); }
    static void break_interrupt(bool on) { bit(regs().CR2, USART_CR2_LBDIE, on); }
    static void cts_interrupt(bool on) { bit(regs().CR3, USART_CR3_CTSIE, on); }
    /// EIE: FE, ORE and NE raise the vector - under DMAR only (30.6.6).
    static void error_interrupt(bool on) { bit(regs().CR3, USART_CR3_EIE, on); }

    static uint32_t status() { return regs().SR; }
    static bool flag(uint32_t mask) { return (regs().SR & mask) != 0u; }
    /// The write-zero-to-clear flags (RXNE, TC, LBD, CTS); any other bit
    /// in the mask is ignored, because writing it does nothing.
    static void clear_flags(uint32_t mask) { regs().SR = ~(mask & UsartFlag::rc_w0); }
    /// The read-sequence clear of IDLE, ORE, NE, FE and PE (and of RXNE,
    /// whose byte this discards). Never while a stream owns DR (DMAR): the
    /// read takes a byte the stream was owed.
    static void clear_by_read() {
        (void)regs().SR;
        (void)regs().DR;
    }

    // ---- the data register --------------------------------------------------------------------
    static bool tx_empty() { return (regs().SR & USART_SR_TXE) != 0u; }
    static bool tx_complete() { return (regs().SR & USART_SR_TC) != 0u; }
    static bool rx_ready() { return (regs().SR & USART_SR_RXNE) != 0u; }
    static void write_data(uint8_t b) { regs().DR = b; }
    /// A 9-bit word (M set): the ninth bit is data or, with parity on,
    /// the receiver's parity bit.
    static void write_word(uint16_t v) { regs().DR = v & 0x1FFu; }
    static uint8_t read_data() { return static_cast<uint8_t>(regs().DR & 0xFFu); }
    static uint16_t read_word() { return static_cast<uint16_t>(regs().DR & 0x1FFu); }
    static volatile uint32_t* data_address() { return &regs().DR; }

private:
    static void bit(volatile uint32_t& r, uint32_t mask, bool on) {
        if (on) {
            r |= mask;
        } else {
            r &= ~mask;
        }
    }
};

// =============================================================================
// Uart: the transport task
// =============================================================================

/// The two pads a transport claims, each with the AF the datasheet
/// gives the signal on that pad.
struct UartPins {
    PinSel tx;
    PinSel rx;
};

constexpr bool uart_pins_valid(const UartPins& p) {
    return p.tx.valid() && p.rx.valid() &&
           !(p.tx.port == p.rx.port && p.tx.pin == p.rx.pin);
}
constexpr bool uart_pins_valid_single(const UartPins& p) { return p.tx.valid(); }

/// Two engines on one transport must not name the same STREAM: a stream
/// moves data one way and has one FIFO, and pointing both directions at
/// it would have each re-programming the other's block. Generic over any
/// engine that says `present`, `controller` and `stream` - `if constexpr`
/// keeps those from being looked up on an absent engine, which is what
/// lets NoDmaEngine stay a two-line tag.
template <typename Tx, typename Rx>
constexpr bool uart_engines_distinct() {
    if constexpr (Tx::present && Rx::present) {
        return Tx::controller != Rx::controller || Tx::stream != Rx::stream;
    } else {
        return true;
    }
}

/// Whether an engine sits on a cell of the request mapping that really
/// carries instance `n`'s transmit (or receive) request. True for an
/// absent engine - there is nothing to place - and FALSE on a part class
/// whose request table was not read, where the reserve refuses rather
/// than guesses (stm32f4/device_tables.hpp).
template <uint8_t n, typename E, bool transmit>
constexpr bool uart_engine_placed() {
    if constexpr (!E::present) {
        return true;
    } else {
        return usart_dma_placement_valid(n, transmit, E::controller, E::stream, E::channel);
    }
}

/// What a Uart may be told beyond its rings and engines, as one trailing
/// template parameter. The defaults are the console's personality and
/// compile to exactly the code they did before this struct existed.
struct UartOptions {
    /// OVER8: eight samples a bit, twice the reachable rate.
    bool over8 = false;
    /// ONEBIT: one sample a bit, no noise detection, more clock tolerance.
    bool one_bit = false;
    /// Single-wire half duplex (30.3.10): one pad, the TX pad, as an
    /// alternate-function OPEN DRAIN with a pull-up; the RX pad is left
    /// alone.
    bool half_duplex = false;
    /// The flow-control pair, each on the pad the datasheet gives it.
    bool rts = false;
    bool cts = false;
    PinSel rts_pin{};
    PinSel cts_pin{};
    /// The output driver's slew class on the TX pad: low (about 2 MHz
    /// class) serves the console rates; a multi-megabaud link asks for
    /// more.
    PinSpeed tx_speed = PinSpeed::low;
    /// In half duplex, drive the pad PUSH-PULL while a frame goes out, the
    /// pull-up holding the line the transmitter releases between frames
    /// (25.4.10: TX is released when no data is transmitted). For a line
    /// with no other driver - the loop of a port that hears itself, or a
    /// link whose other end only listens - because the open drain rises on
    /// the pull-up alone: measured on the F446's PC6 on its internal
    /// pull-up, open drain carries 1 Mbaud and loses frames at 2.8125,
    /// push-pull carries 11.25 (OVER8, APB2 / 8). Two drivers on one wire
    /// must keep the open drain.
    bool single_wire_push_pull = false;
    /// The receive engine's level in its controller's arbitration (RM0090
    /// 10.3.4's SxCR.PL), `very_high` by default: DR holds one character,
    /// and a stream starved past one character time loses the next to an
    /// overrun - which three memory-to-memory copies on the ring's own
    /// controller, ranked above it, do (docs/stm32f4/dma.md). A program
    /// that ranks another stream above its ring says so here; refused on a
    /// port with no receive engine, which has no stream to rank.
    DmaPriority rx_priority = DmaPriority::very_high;
    /// This port may be initialized with a parity format; without it,
    /// init() refuses one (returns false). What it buys: the interrupt
    /// receiver judges each received word's parity itself as well as by
    /// SR.PE, which the full-duplex parity item of every F4 errata sheet
    /// lets a write of DR clear while the port transmits (ES0182 2.11.2,
    /// ES0206 2.11.2, ES0287 2.10.2, ES0298 2.13.2, ES0299 2.10.2,
    /// ES0321 2.13.2, ES0372 2.13.2; isr() below). What it costs: on
    /// every received frame, four instructions with a format without
    /// parity and eleven with one (the stored check's address, its load,
    /// a test, and with parity the fold of the word), measured on the
    /// STM32F446RE at about ten cycles a frame with a format without
    /// parity (docs/stm32f4/usart.md, "The cost"); nothing without it.
    /// Refused at compile time on a port with a receive engine: the
    /// stream moves DR a byte at a time, so an eight-bit frame's parity
    /// bit dies in the transfer, and keeping it would take half-word
    /// transfers (a ring twice the size) and a check per byte in the
    /// consumer. A port with a transmit
    /// engine alone may carry it: the transmitter makes the parity bit.
    bool parity = false;
};

/**
 * Uart<n, pins, rx_size, tx_size, TxEngine, RxEngine, opts>: the
 * interrupt-driven byte transport. The console on the Nucleo-F446RE's
 * USART2 (docs/stm32f4/usart.md has the USART1 one of the other boards):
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
 * (util/line_reader.hpp), told of received bytes by the edge isr()
 * returns. The shared Uart surface - same verbs, same return contracts:
 * init/prepare/commit/set_baud/isr/write_byte/write_bulk/read_byte/read_bulk/
 * read_span/consume, the error counters, release().
 */
template <uint8_t instance, UartPins pins, uint32_t rx_size = 64, uint32_t tx_size = 256,
          typename TxEngine = NoDmaEngine, typename RxEngine = NoDmaEngine,
          UartOptions opts = UartOptions{}>
class Uart {
    using S = Usart<instance>;

    static_assert(opts.half_duplex ? uart_pins_valid_single(pins) : uart_pins_valid(pins),
                  "brio Uart: the two pads must be real pins of present ports, and TX "
                  "and RX cannot be the same pad (in half duplex only TX is claimed)");
    // The slots must name a COMPLETE type: naming it in a sizeof
    // instantiates the engine here, at the template argument the
    // application typed, so an engine's own static_asserts are reported
    // against the line that named it.
    static_assert(sizeof(TxEngine) > 0 && sizeof(RxEngine) > 0,
                  "the engine slots must name a complete type: a DmaTxEngine / "
                  "DmaRxEngine from stm32f4/dma.hpp, or NoDmaEngine (the default)");
    static_assert(uart_engines_distinct<TxEngine, RxEngine>(),
                  "brio Uart: the transmit and receive engines must use DIFFERENT DMA "
                  "streams - a stream carries one direction and has one FIFO");
    static_assert(uart_engine_placed<instance, TxEngine, true>(),
                  "brio Uart: the transmit engine's (controller, stream, channel) is not "
                  "a cell this instance's transmit request is wired to - RM0090 tables 43 "
                  "and 44 and their RM0390 / RM0383 twins, keyed per part class in "
                  "stm32f4/device_tables.hpp (a part class whose manual was not read has "
                  "no table, and an engine is refused there rather than guessed)");
    static_assert(uart_engine_placed<instance, RxEngine, false>(),
                  "brio Uart: the receive engine's (controller, stream, channel) is not a "
                  "cell this instance's receive request is wired to - see the transmit "
                  "engine's message");
    // Each engine's stream is this instance's request's, for the whole
    // image (docs/design/dma.md, "The ownership rule"): another owner on
    // either stream, or this request on another stream, does not compile.
    static_assert(dma_engine_claim<TxEngine, DmaOwner<DmaPeriph::usart, instance, DmaSignal::tx>>());
    static_assert(dma_engine_claim<RxEngine, DmaOwner<DmaPeriph::usart, instance, DmaSignal::rx>>());
    static_assert(!opts.rts || opts.rts_pin.valid(), "brio Uart: RTS flow control needs the RTS pad");
    static_assert(!opts.cts || opts.cts_pin.valid(), "brio Uart: CTS flow control needs the CTS pad");
    static_assert(!(opts.rts || opts.cts) || S::is_full,
                  "brio Uart: hardware flow control is a FULL instance's (USART1, 2, 3, 6 - "
                  "RM0090 table 148); UART4/5/7/8 have no CTS/RTS");
    static_assert(RxEngine::present || opts.rx_priority == DmaPriority::very_high,
                  "brio Uart: rx_priority ranks the receive engine's stream - this port has "
                  "no receive engine");
    static_assert(!(opts.parity && RxEngine::present),
                  "brio Uart: UartOptions::parity is the interrupt receiver's - the receive "
                  "engine's stream moves DR a byte at a time and an eight-bit frame's parity "
                  "bit dies in the transfer, so no word is left to judge (keeping it would "
                  "take half-word transfers, a ring twice the size, and a check per byte in "
                  "the consumer); a port with a receive engine runs no parity format");
    static_assert(!RxEngine::present || rx_size <= 32768u,
                  "brio Uart: with a receive engine the ring is the circular stream's whole "
                  "storage, and SxNDTR counts 65535 at most - the largest power of two that "
                  "fits is 32768 bytes");

    using TxPin = Pin<pins.tx.port, pins.tx.pin>;
    using RxPin = Pin<pins.rx.port, pins.rx.pin>;

    /// The receive storage the circular stream writes - named only where
    /// there is a receive engine, so an engineless image has none of it.
    static inline uint8_t m_rx_storage[rx_size]{};

    /// THE RECEIVE RING: the SkipRing the RXNE handler pushes into and
    /// tells when it lost a byte (util/ring.hpp), or - with
    /// a receive engine - the view of the stream's own storage whose
    /// producer index is the engine (util/ring.hpp's HardwareRing over a
    /// RingCounter). A member template, so the view is named, and the
    /// storage with it, only on the branch that has the engine.
    template <bool hardware, typename Unused = void>
    struct RxRingOf {
        using type = SkipRing<uint8_t, rx_size, Stm32f4Platform<>>;
    };
    template <typename Unused>
    struct RxRingOf<true, Unused> {
        using type = HardwareRing<m_rx_storage, RxEngine>;
    };
    using RxRing = typename RxRingOf<RxEngine::present>::type;

    static inline RxRing m_rx{};
    static inline Ring<uint8_t, tx_size, Stm32f4Platform<>> m_tx{};

    static inline volatile uint8_t m_rx_overruns = 0;   // RX ring full, byte lost
    static inline volatile uint8_t m_frame_errors = 0;  // FE: byte dropped
    static inline volatile uint8_t m_parity_errors = 0; // PE: byte dropped
    static inline volatile uint8_t m_noise_errors = 0;  // NE: byte kept, line suspect
    static inline volatile uint8_t m_hw_overruns = 0;   // ORE: a byte lost in silicon
    static inline volatile uint8_t m_dma_faults = 0;    // blocks a dead stream lost
    // The interrupt receiver's parity check of the word (uart_parity_check()),
    // 0 with a format without parity: written by init() before the vector
    // is enabled, read by isr() on every received frame - named only under
    // UartOptions::parity, so a port without the option has none of it.
    static inline uint32_t m_parity_check = 0;
    // The transmit edge: set where the transmitter finds the ring dry (the
    // TXE entry that disarms, or a transmit block's completion that leaves
    // the ring empty), cleared by tx_drained()'s read.
    static inline volatile bool m_tx_drained = false;

    /// EVERY COUNTER SATURATES at 255: a count that wraps reads as a few
    /// errors after a storm of them. One compare on a rare path.
    [[gnu::always_inline]] static void bump(volatile uint8_t& counter) {
        const uint8_t v = counter;
        if (v != 0xFFu) {
            counter = static_cast<uint8_t>(v + 1u);
        }
    }
    // Under a receive engine, the bytes the stream lost beside the view's
    // own skips - one an ORE, one a restart after a transfer error (an FE
    // or PE frame is delivered: the stream moves it) - never cleared:
    // rx_skips() is the view's skips plus this.
    static inline volatile uint32_t m_rx_lost = 0;
    static inline uint32_t m_baud = 0;                  // for prepare() and commit()
    // The receive engine's two flags. `m_rx_drained`: the consumer has
    // found the ring empty since harvest() last reported the edge - what
    // re-arms the edge. `m_rx_restart`: a transfer error stopped the
    // circular stream, and harvest() binds it again.
    static inline volatile bool m_rx_drained = true;
    static inline volatile bool m_rx_restart = false;
    // The receive engine's vector state (the header's two states): true
    // while it waits for a frame - RXNEIE armed, IDLEIE/PEIE/EIE not -
    // and `m_rx_at`, the stream's SxNDTR when that wait began, so a
    // frame the stream took since is told from an entry that was not one.
    static inline volatile bool m_rx_waiting = false;
    static inline volatile uint16_t m_rx_at = 0;
    // Whether the entry that began the wait for a frame counted an ORE:
    // the overrun cleared there with nothing to take is then not counted
    // twice (rx_vector()).
    static inline volatile bool m_rx_ore_counted = false;
    // The wait for a frame over a stream that does not move (rx_vector()):
    // `m_rx_behind_left`, the entries still allowed to find RXNE standing;
    // `m_rx_parked`, RXNEIE taken down until the stream's mark or the
    // consumer's look; `m_rx_parks`, the times it was.
    static inline volatile uint8_t m_rx_behind_left = 0;
    static inline volatile bool m_rx_parked = false;
    static inline volatile uint32_t m_rx_parks = 0;

    /// rx_vector()'s allowance: the entries that may find RXNE standing and
    /// the stream unmoved before RXNEIE goes down.
    static constexpr uint8_t rx_behind_entries = 2;

    /// write_bulk()'s copy into the ring: the runtime's memcpy for a run
    /// of at least this many bytes, whatever the alignment of its two ends
    /// (the ring's head is wherever the last run left it), and the byte
    /// loop below it. Measured on the F446 at 180 MHz (bench_stm32f4
    /// letter m, its copy table, cycles a copy): the byte loop - four
    /// instructions - is 6 cycles a byte, 49 for 8 bytes, 73 for 12 and 97
    /// for 16; memcpy is 56, 56 and 64 with the two ends aligned alike,
    /// 55, 62 and 64 with the destination a byte past a word (rt/rt.cpp's
    /// one leaf). From 12 bytes memcpy is ahead at either alignment; at 8
    /// the byte loop still is, by 6 and 7 cycles. The leaf's dearest case
    /// is the source a byte past a word with the destination on one, which
    /// the table does not time: letter m's rows put it 8 cycles over the
    /// destination's case at 16 bytes (72 against 64), which carried to 12
    /// leaves memcpy some 3 cycles ahead of the loop there.
    static constexpr uint32_t copy_threshold = 12;

public:
    constexpr Uart() = default;

    using Resource = S;

    /// Whether this instantiation carries an engine at all. Every engine
    /// branch below is behind one of these, so an engineless image has
    /// no DMA code in it.
    static constexpr bool has_tx_engine = TxEngine::present;
    static constexpr bool has_rx_engine = RxEngine::present;
    static constexpr UartOptions options = opts;

    /// The rate the baud divisor really divides, for the app's clock:
    /// the instance's APB clock. A compile-time constant with a static
    /// clock.
    template <typename Clock>
    static constexpr uint32_t kernel_hz() {
        return apb_hz(Clock{}, S::on_apb2);
    }

    /// Bring the instance up: bus clock, frame, baud, the options, pads,
    /// the receive interrupt and its NVIC line. A setup verb, main
    /// context; it waits for nothing beyond the bus gate's readback.
    ///
    /// Call after the main clock is set up and before interrupts are
    /// enabled globally; `clock` is the app's brio::Clock tag, and the
    /// divisor comes from the instance's APB clock as that type states
    /// it - never from a second statement of the rate, and never from
    /// SYSCLK by assumption. Nothing reads the hardware's rate back, so a
    /// call before the clock task's init() programs a divisor for a bus
    /// that is not running yet. False when the rate cannot be produced at
    /// that clock, for nine data bits (the rings carry bytes), or for a
    /// format with parity on a port without UartOptions::parity (which a
    /// port with a receive engine cannot have): the caller then knows the
    /// transport is not up, rather than printing into a ring nothing will
    /// drain. A refusal touches nothing: the block stays as it was.
    template <typename Clock>
    static bool init(Clock clock, uint32_t baud, const UartFormat& format = {}) {
        static_assert(clock_follows<Clock, Uart>(),
                      "this Uart is initialized with a DynamicClock that does not "
                      "list it among its Users: it would keep the old baud after "
                      "a clock change");
        if (format.bits == UartBits::nine) {
            return false;   // the rings carry bytes; the resource's word verbs speak nine
        }
        if constexpr (!opts.parity) {
            if (format.parity != UartParity::none) {
                return false;   // never SR.PE alone: the option is what judges the word
            }
        }

        const uint32_t fck = apb_hz(clock, S::on_apb2);
        const std::optional<uint16_t> reg = divisor_for(fck, baud);
        if (!reg) {
            return false;
        }

        Nvic::disable(S::irq);
        m_rx.clear();
        m_tx.clear();
        m_tx_drained = false;
        clear_errors();
        m_baud = baud;

        S::bus_clock(true);
        S::reset();
        if constexpr (opts.over8) {
            (void)S::oversampling8(true);
        }
        if (!S::configure(format, *reg)) {
            return false;
        }
        if constexpr (opts.parity) {
            m_parity_check = uart_parity_check(format);   // the vector's word check, decided once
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

        // Pads BEFORE the enable: TE's idle frame must land on a pad the
        // peripheral already owns. The RX pad gets a pull-up so an
        // unconnected line reads idle rather than noise.
        if constexpr (opts.half_duplex) {
            TxPin::function(pins.tx.function, {.pull = PinPull::up,
                                               .open_drain = !opts.single_wire_push_pull,
                                               .speed = opts.tx_speed});
        } else {
            TxPin::function(pins.tx.function, {.speed = opts.tx_speed});
            RxPin::function(pins.rx.function, {.pull = PinPull::up});
        }
        if constexpr (opts.rts) {
            Pin<opts.rts_pin.port, opts.rts_pin.pin>::function(opts.rts_pin.function);
        }
        if constexpr (opts.cts) {
            Pin<opts.cts_pin.port, opts.cts_pin.pin>::function(opts.cts_pin.function, {.pull = PinPull::up});
        }

        // DMAT before the enable, so the transmitter asks for a stream
        // from its first byte; DMAR AFTER the read that clears what the
        // enable left standing - the one read of DR this transport makes
        // while it has a receive engine, before the engine owns DR.
        if constexpr (has_tx_engine) {
            S::dma_transmit(true);
        }

        S::transmitter(true);
        S::receiver(true);
        S::enable(true);
        S::clear_by_read();
        if constexpr (has_rx_engine) {
            // NOT S::rxne_interrupt(true): the stream consumes RXNE, and a
            // handler that also read DR would race it for the byte. The
            // vector waits for the end of a burst: IDLE and the errors.
            arm_rx();
            S::dma_receive(true);
            m_rx_waiting = false;
            m_rx_parked = false;
            m_rx_parks = 0;
            S::regs().CR1 |= USART_CR1_IDLEIE | USART_CR1_PEIE;
            S::error_interrupt(true);
        } else {
            S::rxne_interrupt(true);
        }
        if constexpr (has_tx_engine) {
            // HIGH, a level below the receive ring: a transmit stream that
            // waits leaves TXE standing and the line idle a while, and
            // loses nothing.
            TxEngine::arm(S::data_address(), DmaPriority::high);
        }
        // TXE is armed on demand by write_byte() when there is no engine.

        Nvic::enable(S::irq);
        return true;
    }

    /// The ISR body of WHICHEVER DMA stream this transport owns - call it
    /// from the vector of each engine's stream (one vector per stream on
    /// this family, shared with nothing):
    ///
    ///     extern "C" void DMA2_Stream7_IRQHandler() { (void)Serial::dma_isr(); }
    ///
    /// On the transmit stream a completion means the block has left the
    /// ring, so exactly that many bytes are released and the next
    /// contiguous run started. On the receive stream the engine's
    /// service_ring() has already counted the marks as laps - the full mark
    /// one, both at one entry two, util/ring.hpp's ring_laps_of_marks() -
    /// and that count is half of the receive ring's producer index; the
    /// lap's half and full marks are also the edge of a stream that does
    /// not fall silent; a transfer error stops the stream (10.3.18), and the
    /// consumer's next look binds it again, the vector calling it.
    ///
    /// Returns true when the receive ring holds bytes its consumer has not
    /// been told of - the edge, as isr()'s: post RxActivity on true.
    [[gnu::always_inline]] static bool dma_isr() {
        bool edge = false;
        if constexpr (has_tx_engine) {
            const uint8_t f = TxEngine::service();
            if ((f & TxEngine::flag_error) != 0u) {
                (void)TxEngine::abandon();
                bump(m_dma_faults);
            } else if ((f & TxEngine::flag_complete) != 0u) {
                m_tx.consume(static_cast<typename decltype(m_tx)::index_t>(TxEngine::complete()));
                if (m_tx.empty()) {
                    m_tx_drained = true;   // the transmit edge: no next run to start
                } else {
                    pump_tx();
                }
            }
        }
        if constexpr (has_rx_engine) {
            const uint8_t f = RxEngine::service_ring();   // the marks counted as laps there
            if ((f & RxEngine::flag_error) != 0u) {
                (void)RxEngine::abandon();
                bump(m_dma_faults);
                m_rx_restart = true;
                m_rx_drained = false;
                edge = true;   // the consumer must come: its look re-binds the stream
            } else if (f != 0u) {
                if (m_rx_parked) {   // the stream moved: the wait for a frame goes on
                    m_rx_parked = false;
                    m_rx_behind_left = rx_behind_entries;
                    S::rxne_interrupt(true);
                }
                edge = told();   // the half or the full mark of a lap
            }
        }
        return edge;
    }

    /**
     * Ask the receive ring whether its consumer has something to do: the
     * edge the vectors report, asked from the consumer's side.
     *
     * NOBODY NEEDS TO ASK. isr() and dma_isr() report the edge - the idle
     * line, the first frame of a burst, the lap's marks - so a program
     * posts RxActivity from its vectors and polls nothing. This verb is
     * the same gate seen from the main context, for an owner that still
     * asks: true when the ring holds bytes and the consumer has found it
     * empty since the last true, from a vector or from here; asking twice
     * is answering once. It also binds again a stream a transfer error
     * stopped (the ring restarted empty, dma_faults() counting it) - the
     * look is the consumer's, so is the restart, and every read verb does
     * the same. It reads neither SR nor DR: the errors are the vector's to
     * count, with the one status read the clears need (the header).
     * False, and free, without an engine.
     */
    static bool harvest() {
        if constexpr (!has_rx_engine) {
            return false;
        } else {
            if (m_rx_restart) {
                arm_rx();
            }
            // waiting(): a look that writes nothing - empty() may skip,
            // moving the tail under a run the consumer holds.
            if (m_rx_parked) {
                unpark_rx();
            }
            // THE EDGE'S TEST AND ITS CLEAR UNDER THE MASK: told() takes the
            // same edge in the vectors, and one landing between this test and
            // this clear would report it a second time.
            Stm32f4Platform<>::CriticalSection cs;
            if (m_rx.waiting() != 0u && m_rx_drained) {
                m_rx_drained = false;
                return true;
            }
            return false;
        }
    }

    /// The times the vector took its wait for a frame down over a stream
    /// that did not move (rx_vector()), since init(). A measure of a starved
    /// ring, zero on a healthy one. Always 0, and free, without an engine.
    static uint32_t rx_parks() {
        if constexpr (has_rx_engine) {
            return m_rx_parks;
        } else {
            return 0;
        }
    }

    /// DMA blocks this transport threw away because the controller had
    /// stopped running them (a transfer error clears EN in hardware,
    /// RM0090 10.3.18). Always 0, and free, without an engine.
    static uint8_t dma_faults() {
        if constexpr (has_tx_engine || has_rx_engine) {
            return m_dma_faults;
        } else {
            return 0;
        }
    }

    /// The frames the transmitter still holds when the transmit ring runs
    /// dry: DR and the shift register (TC rises when the last frame has
    /// left the shift register, RM0090 30.6.1). util/stream.hpp's
    /// tx_tail_us() turns it into the time between the transmit edge
    /// (tx_drained()) and tx_idle().
    static constexpr uint8_t tx_tail_frames = 2;

    /// A dynamic clock's user (util/clock.hpp's ClockUser). serves() is
    /// true for every rate: the baud is a run-time value, so whether the
    /// new rate makes it is prepare()'s question.
    static constexpr bool serves(uint32_t) { return true; }

    /// Whether the clock may switch to SYSCLK `hz` now: `cannot` when no
    /// divisor makes this port's baud at the APB rate `hz` gives
    /// (`apb_hz_at`, clock.hpp's one statement of the prescaler rule),
    /// `busy` while a byte is in the ring or the transmitter (tx_idle()
    /// false: a switch would cut a frame meant for the old rate), else
    /// `ready`; a port not running is always ready. Never waits, writes
    /// nothing; main context.
    static ClockReady prepare(uint32_t hz) {
        if (!S::enabled()) {
            return ClockReady::ready;
        }
        if (!divisor_for(apb_hz_at(hz, S::on_apb2), m_baud)) {
            return ClockReady::cannot;
        }
        return tx_idle() ? ClockReady::ready : ClockReady::busy;
    }

    /// The clock has reached SYSCLK `hz`: load the divisor that keeps this
    /// port's baud at the new APB rate, derived from `hz` (`apb_hz_at`).
    /// Never waits; a port not running, or a rate prepare() would have
    /// answered `cannot` for, is left as it is. Main context.
    static void commit(uint32_t hz) {
        if (!S::enabled()) {
            return;
        }
        const std::optional<uint16_t> reg = divisor_for(apb_hz_at(hz, S::on_apb2), m_baud);
        if (!reg) {
            return;
        }
        S::regs().BRR = *reg;
    }
    /// The forced commit after a crystal's failure (util/clock.hpp's
    /// fail_over): no prepare() - what the transmitter held goes out at the
    /// wrong rate, the far end's to discard - then the divisor for `hz`.
    /// False, and the port left as it was, when no divisor makes its baud
    /// at `hz` (prepare()'s `cannot`): the clock's follow_failure() then
    /// answers failed rather than leave a stale divisor unsaid. Main context.
    static bool fail_over(uint32_t hz) {
        const bool follows = prepare(hz) != ClockReady::cannot;
        if (follows) {
            commit(hz);
        }
        return follows;
    }

    /// Move the LINK to a different bit rate, the clock staying put.
    /// `hz` is SYSCLK, as commit() takes it. Never waits
    /// (util/stream.hpp's BaudChange): `closed` when the instance is not
    /// running, `unreachable` when no divisor makes `baud` at this clock,
    /// `busy` while a byte is in the ring or the transmitter (tx_idle()
    /// false), and nothing is written in any of the three; `done` once
    /// BRR is written. The drain is the caller's: the transmit edge
    /// (tx_drained()) says the ring ran dry, and tx_tail_frames frames
    /// are then still to go, tx_tail_us() long at the old baud. Main
    /// context; the caller owns the agreement with the other end.
    static BaudChange set_baud(uint32_t hz, uint32_t baud) {
        if (!S::enabled()) {
            return BaudChange::closed;
        }
        const uint32_t fck = hz / (S::on_apb2 ? Rcc::apb2_divider() : Rcc::apb1_divider());
        const std::optional<uint16_t> reg = divisor_for(fck, baud);
        if (!reg) {
            return BaudChange::unreachable;
        }
        if (!tx_idle()) {
            return BaudChange::busy;
        }
        S::regs().BRR = *reg;
        m_baud = baud;
        return BaudChange::done;
    }

    /// The divisor `fck` and `baud` ask for, in the options' oversampling.
    static constexpr std::optional<uint16_t> divisor_for(uint32_t fck, uint32_t baud) {
        if constexpr (opts.over8) {
            return usart_brr_over8(fck, baud);
        } else {
            return usart_brr(fck, baud);
        }
    }
    static constexpr uint32_t min_hz_for(uint32_t baud) {
        return opts.over8 ? usart_min_hz_over8(baud) : usart_min_hz(baud);
    }
    /// Whether `baud` is reachable from an APB clock `fck`.
    static constexpr bool can_baud(uint32_t fck, uint32_t baud) { return divisor_for(fck, baud).has_value(); }
    /// The baud the port is ACTUALLY running at, from the divisor in the
    /// register at APB clock `fck` - what a program reports instead of
    /// what it asked for.
    static uint32_t actual_baud(uint32_t fck) {
        return opts.over8 ? usart_actual_baud_over8(fck, S::brr()) : usart_actual_baud(fck, S::brr());
    }

    /// The instance's one interrupt body - call from its vector, and from
    /// nowhere else.
    ///
    /// Returns true when the RX ring transitioned empty -> non-empty: the
    /// edge signal for kernel glue ("post RxActivity on true"). Every
    /// empty->non-empty transition reports true and the consumer only
    /// empties the ring by draining it, so no wakeup is ever lost.
    ///
    /// UNDER UartOptions::parity THE INTERRUPT RECEIVER JUDGES PARITY FROM
    /// THE WORD AS WELL. With parity on, DR's word carries the received
    /// parity bit in its most significant bit (RM0390 25.6.2: bit 8 with
    /// M = 1, bit 7 with M = 0), and the vector recomputes the parity of
    /// the data bits and that bit; a mismatch is a parity error exactly as
    /// SR.PE is - counted once whichever of the two (or both) said it, the
    /// byte dropped and reported to the ring. Every F4 errata sheet says a
    /// write of DR can clear PE while the port transmits (the full-duplex
    /// parity item: ES0298 2.13.2 on the F446, its twins listed at
    /// UartOptions::parity), and on the STM32F446RE, measured, it still
    /// happens in the vector's own order (one SR read, the DR read, then
    /// the write): about one frame in 10000 came out of a parity error
    /// with DR whole and PE clear, a race inside the status read that no
    /// order of reads and writes closes (docs/stm32f4/usart.md). On every
    /// frame the race spares the check agrees with SR.PE and adds nothing.
    /// Its cost per received frame is one load and one test of a value
    /// init() stored with a format without parity, a few instructions
    /// more with one. Without the option none of it is compiled and
    /// init() refuses a format with parity; a port with a receive engine
    /// cannot carry the option (the stream moves DR a byte at a time and
    /// the vector never reads it).
    [[gnu::always_inline]] static bool isr() {
        USART_TypeDef& r = S::regs();
        const uint32_t st = r.SR;   // ONE read; the DR read below completes the clears
        bool edge = false;

        // With a receive engine the stream owns DR, so this branch never
        // reads it: the two-state machine over the clears (the header).
        if constexpr (has_rx_engine) {
            edge = rx_vector(st);
        } else if ((st & UsartFlag::rxne) != 0u || (st & UsartFlag::ore) != 0u) {
            // The DR read clears RXNE and, after the SR read above, ORE,
            // NE, FE, PE and IDLE (30.6.1). An overrun without RXNE is
            // the case where the byte was already taken but ORE stands:
            // the read clears it, the byte is noise.
            const uint32_t word = r.DR;
            uint8_t b = static_cast<uint8_t>(word);
            uint32_t err = st & UsartFlag::receive_errors;
            if constexpr (opts.parity) {
                const uint32_t check = m_parity_check;
                // The format's data bits alone: with a parity bit the word's
                // most significant bit is that bit (RM0390 25.6.2) - bit 7
                // of a seven-bit frame's byte, the receiver's to judge and
                // not the byte's. The check's high half is the word's mask,
                // data and parity bit; one bit further down, the data's.
                if (check != 0u) {
                    b = static_cast<uint8_t>(word & (check >> 17));
                }
                // The word's parity, on a frame that arrived (RXNE): an
                // overrun without RXNE reads a word already judged when it
                // was taken.
                if ((st & UsartFlag::rxne) != 0u) {
                    if (check != 0u && uart_parity_wrong(check, word)) {
                        err |= UsartFlag::pe;
                    }
                }
            }
            if (err != 0u) {
                if ((err & UsartFlag::fe) != 0u) {
                    bump(m_frame_errors);
                }
                if ((err & UsartFlag::pe) != 0u) {
                    bump(m_parity_errors);
                }
                if ((err & UsartFlag::ne) != 0u) {
                    bump(m_noise_errors);
                }
                if ((err & UsartFlag::ore) != 0u) {
                    bump(m_hw_overruns);
                }
            }
            // EVERY BYTE LOST IS REPORTED TO THE RECEIVE RING (its
            // lost()): one a full ring refuses or FE/PE drops, and an
            // overrun's - the shift register's bytes, DR's surviving it
            // (30.6.1). The consumer's next look skips everything queued.
            if ((st & UsartFlag::rxne) != 0u) {
                if ((err & (UsartFlag::fe | UsartFlag::pe)) == 0u) {
                    const bool was_empty = m_rx.empty();
                    if (m_rx.push(b)) {
                        edge = was_empty;
                    } else {
                        bump(m_rx_overruns);
                        m_rx.lost();
                    }
                } else {
                    m_rx.lost();
                }
            }
            if ((err & UsartFlag::ore) != 0u) {
                m_rx.lost();
            }
        }

        if ((st & UsartFlag::txe) != 0u && (r.CR1 & USART_CR1_TXEIE) != 0u) {
            const auto v = m_tx.pop();
            if (v) {
                r.DR = *v;
            } else {
                r.CR1 &= ~USART_CR1_TXEIE;   // ring dry: TXE would re-fire for ever
                m_tx_drained = true;         // the transmit edge, tx_drained()'s
            }
        }
        return edge;
    }

    /**
     * Queue one byte; false when the ring is full (print() retries). Main
     * context only - the ring's one producer - and it does not wait; on
     * the plain transport it arms TXEIE with one bit-band store.
     *
     * WITH AN ENGINE, A REFUSED BYTE STILL NUDGES. print() answers a
     * false by trying again for ever, so a path that can leave the
     * transport unpoked stops the program - and the ring is full
     * precisely when nothing is draining it. The plain transport does not
     * need it (a push that filled the ring already armed TXE, and TXE is
     * a condition that cannot be missed), which is also why the
     * engineless image is byte-identical to the one built before these
     * slots were filled.
     */
    static bool write_byte(uint8_t b) {
        check_one_writer<Uart>();   // debug builds: the claimed transport's one writer
        if (!m_tx.push(b)) {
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
            return m_rx.consume(1u);   // false: written over while held, rx_overruns()
        } else {
            const auto v = m_rx.pop();
            if (!v) {
                return false;
            }
            b = *v;
            return true;
        }
    }

    /// Queue a run of bytes through the ring's contiguous span
    /// (util/stream.hpp's BulkSink). Returns the number queued, which is
    /// short of the run when the ring fills; it does not wait. Main
    /// context only, like write_byte(); the bytes are copied, so the
    /// caller's span is free again on return.
    ///
    /// THE FIRST BYTE GOES BEFORE THE COPY, on the plain transport: it is
    /// pushed and TXEIE armed exactly as write_byte() does, so an idle
    /// transmitter starts on it while the rest is copied. The handler
    /// disarms on the TXE entry that finds the ring empty - the one after
    /// it hands DR that byte, TXE rising again as the byte moves to the
    /// shift register - and the first byte was the whole ring, so the
    /// rest, once published, is armed again: one more CR1 read-modify-
    /// write, idempotent, two a run at most. A run that finds the ring
    /// full is write_byte()'s refusal. WITH AN ENGINE the run is copied
    /// whole and the stream pumped once, a block being what it starts on.
    static uint32_t write_bulk(std::span<const uint8_t> src) {
        check_one_writer<Uart>();   // debug builds: the claimed transport's one writer
        uint32_t queued = 0;
        if constexpr (!has_tx_engine) {
            // write_byte()'s two steps, spelled here so the run's path
            // holds no call: a full ring is its refusal, nothing to arm.
            if (src.empty() || !m_tx.push(src[0])) {
                return 0;
            }
            S::txe_interrupt(true);
            queued = 1;
        }
        while (queued < src.size()) {
            auto dst = m_tx.write_span();
            if (dst.empty()) {
                break;
            }
            const uint32_t chunk = dst.size() < src.size() - queued
                                       ? static_cast<uint32_t>(dst.size())
                                       : static_cast<uint32_t>(src.size() - queued);
            // Two pointers and no index, and the test at the bottom: a
            // load, a store, two steps and one branch a byte, where an index
            // re-adds both bases every byte. `chunk` is at least one here -
            // the room is not empty and the run is not done.
            const uint8_t* from = src.data() + queued;
            uint8_t* to = dst.data();
            // A ring shorter than copy_threshold never takes memcpy: the
            // test's first half is a constant, and no copy is compiled past
            // the ring's end.
            if (tx_size >= copy_threshold && chunk >= copy_threshold) {
                (void)memcpy(to, from, chunk);
            } else {
                uint8_t* const end = to + chunk;
                do {
                    *to++ = *from++;
                } while (to != end);
            }
            m_tx.publish(static_cast<typename decltype(m_tx)::index_t>(chunk));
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
            std::span<const uint8_t> src;
            if constexpr (has_rx_engine) {
                src = look();
            } else {
                src = m_rx.read_span();
            }
            if (src.empty()) {
                break;
            }
            const uint32_t chunk = src.size() < dst.size() - got
                                       ? static_cast<uint32_t>(src.size())
                                       : static_cast<uint32_t>(dst.size() - got);
            for (uint32_t i = 0; i < chunk; ++i) {
                dst[got + i] = src[i];
            }
            if constexpr (has_rx_engine) {
                (void)m_rx.consume(chunk);   // a run written over under the copy: rx_overruns()
            } else {
                m_rx.consume(static_cast<typename decltype(m_rx)::index_t>(chunk));
            }
            got += chunk;
        }
        return got;
    }

    /// The received bytes IN PLACE: the contiguous run ready to be read,
    /// never wrapping - the receive ring's consumer half under the ring's
    /// own names. With consume() it is util/stream.hpp's SpanSource,
    /// which LineReader drains a run at a time with no copy at all.
    static std::span<const uint8_t> read_span() {
        if constexpr (has_rx_engine) {
            return look();
        } else {
            return m_rx.read_span();
        }
    }

    /// Release the first `count` bytes of read_span(), oldest first, clamped
    /// to what is queued. With a receive engine the release also JUDGES
    /// the run: one the stream wrote over while it was held is counted in
    /// rx_overruns(), and the consumer finds the ring skipped to the
    /// stream's head.
    static auto consume(uint32_t count) {
        if constexpr (has_rx_engine) {
            return m_rx.consume(count);   // false: the run was written over while held
        } else {
            constexpr uint32_t most = decltype(m_rx)::capacity();
            m_rx.consume(static_cast<typename decltype(m_rx)::index_t>(count < most ? count : most));
        }
    }

    static auto rx_pending() { return m_rx.count(); }

    /// The gaps in the stream the receive ring hands out, since the
    /// program started, NEVER CLEARED - util/stream.hpp's SkippingSource,
    /// the epoch util/line_reader.hpp compares at every run. Without an
    /// engine: the SkipRing's skips (modulo 2^8), one at the consumer's
    /// look after a byte a full ring refused or FE/PE dropped, or an
    /// overrun - the look that discards what the ring held. With one: the view's skips (a lap
    /// missed, a held run refused) plus m_rx_lost - an ORE, a restart after
    /// a transfer error - counted when the vector or the look sees them,
    /// so the line torn is the one begun when the consumer next looks,
    /// which is the one the loss cut when the consumer keeps up with its
    /// edges.
    static uint32_t rx_skips() {
        if constexpr (has_rx_engine) {
            return m_rx.skips() + m_rx_lost;
        } else {
            return m_rx.skips();
        }
    }

    /// THE WIRE IS IDLE: nothing queued, no block in flight, and the last
    /// frame's stop bit off the pad - SR.TC (25.6.1: set when a frame
    /// completes with TXE set). An engine's block holds its run in the
    /// ring until its completion, so an empty ring has none in flight;
    /// and a block clears TC as it starts (25.4.13's step 6), because the
    /// stream's writes of DR do not run TC's software sequence and the
    /// flag would otherwise answer from the frame before the block. On
    /// the interrupt path the handler's status read and data write clear
    /// it with every byte.
    static bool tx_idle() { return m_tx.empty() && (S::status() & UsartFlag::tc) != 0u; }

    /// The bytes write_bulk() would take now: the transmit ring's free
    /// count (util/stream.hpp's RoomSink). Main context, the ring's
    /// producer; one read of the consumer's index, never waits. On the
    /// plain transport the room grows a byte at a time as the handler
    /// hands DR the ring's bytes; with a transmit engine a block holds
    /// its run in the ring until its completion, so the room grows a
    /// block at a time.
    static uint32_t tx_room() { return m_tx.room(); }

    /// The transmit ring's capacity: tx_room() when nothing is queued, the
    /// most a writer can ever find free (util/line_writer.hpp keeps its
    /// stages within it).
    static constexpr uint32_t tx_capacity() { return decltype(m_tx)::capacity(); }

    /// The transmit edge, told once (util/stream.hpp's EdgeSink): true when the
    /// transmitter has run the ring dry since the last true, the read clearing
    /// it. Raised by isr() on the TXE entry that finds the ring empty and
    /// disarms - the last byte just moved into the shift register, a frame
    /// before the wire is idle - and, with a transmit engine, by dma_isr() on
    /// the completion that leaves the ring empty: the glue reads it right after
    /// that body, in the same vector (the instance's, or the transmit stream's
    /// under an engine). From main context the read is safe too, while that
    /// context is the ring's one producer: only a write it makes can arm the
    /// next edge.
    [[gnu::always_inline]] static bool tx_drained() {
        const bool drained = m_tx_drained;
        if (drained) {
            m_tx_drained = false;
        }
        return drained;
    }

    /// What the receive side lost for want of room. Without an engine,
    /// each count a byte the RX ring was full for; with one, each a LAP
    /// the consumer did not keep up with (or a run written over while it
    /// was held) - the view skipped what was left unread, so one count may
    /// stand for up to a ring's worth of bytes.
    static uint8_t rx_overruns() {
        if constexpr (has_rx_engine) {
            const uint32_t laps_lost = m_rx.overruns();
            return static_cast<uint8_t>(laps_lost < 255u ? laps_lost : 255u);
        } else {
            return m_rx_overruns;
        }
    }
    static uint8_t frame_errors() { return m_frame_errors; }
    static uint8_t parity_errors() { return m_parity_errors; }
    static uint8_t noise_errors() { return m_noise_errors; }
    static uint8_t hw_overruns() { return m_hw_overruns; }

    static void clear_errors() {
        m_rx_overruns = 0;
        m_frame_errors = 0;
        m_parity_errors = 0;
        m_noise_errors = 0;
        m_hw_overruns = 0;
        if constexpr (has_tx_engine || has_rx_engine) {
            m_dma_faults = 0;
        }
        if constexpr (has_rx_engine) {
            m_rx.clear_overruns();
        }
    }

    /// Stop the port and park its pads: interrupts off, UE clear, the bus
    /// clock closed, the pins released - no reset pulse. The engines'
    /// streams are stopped first, because 10.3.17's warning is explicit -
    /// switch the stream off and wait for EN to read 0 BEFORE the
    /// peripheral it serves. A request DMAT or DMAR raised is HELD through
    /// the gated clock while the bit stands, and a stream bound to its cell
    /// would take a stray item (docs/stm32f4/dma.md, "A released
    /// requester"): init() starts from the reset line, which takes it away
    /// before the streams are armed again (docs/design/dma.md, the release
    /// contract).
    static void release() {
        Nvic::disable(S::irq);
        if constexpr (has_tx_engine) {
            TxEngine::stop();
        }
        if constexpr (has_rx_engine) {
            RxEngine::stop();
        }
        S::regs().CR1 &= ~(USART_CR1_RXNEIE | USART_CR1_TXEIE | USART_CR1_IDLEIE | USART_CR1_PEIE);
        S::error_interrupt(false);
        S::enable(false);
        S::bus_clock(false);
        TxPin::release();
        if constexpr (!opts.half_duplex) {
            RxPin::release();
        }
    }

private:
    /**
     * Hand the transmit engine the ring's next contiguous run, if it is
     * free to take one.
     *
     * THE MASK COVERS THE CLAIM AND NOTHING ELSE. Two contexts race for
     * the stream - a print in the loop, the completion handler starting
     * the ring's next run - so the decision is taken masked: the run read
     * and the engine's test-and-set, a dozen cycles. The block start runs
     * with interrupts on, because a claimed stream is not running and
     * cannot complete under it. The run is read INSIDE the mask so that a
     * handler which queues bytes between the read and the claim finds
     * the engine claimed and leaves them to this run's completion,
     * rather than finding it free and starting a second block on them.
     *
     * NOTHING KICKS THE FIRST BEAT, AND THAT IS THIS CONTROLLER'S OWN
     * FACT. 10.3.2's handshake is level-driven: the stream is enabled, it
     * sees TXE asserted, it writes DR. Measured rather than assumed,
     * because a wrong answer is a transmitter that never starts.
     */
    static void pump_tx() {
        if constexpr (has_tx_engine) {
            std::span<const uint8_t> run;
            {
                typename Stm32f4Platform<>::CriticalSection cs;
                run = m_tx.read_span();
                if (run.empty() || !TxEngine::claim()) {
                    return;
                }
            }
            if constexpr (tx_size - 1u > dma_max_items) {
                if (run.size() > dma_max_items) {
                    run = run.first(dma_max_items);   // one block counts at most SxNDTR's 65535
                }
            }
            // TC from the frame before this block must not answer
            // tx_idle(): written 0, as 25.4.13 asks before the stream runs.
            S::clear_flags(UsartFlag::tc);
            (void)TxEngine::start_claimed(run);
        }
    }

    /// Bind the receive engine over the whole storage in its circular
    /// shape - the stream restarted at the first byte, its laps at zero -
    /// and start the view over it empty, as its contract asks at that
    /// moment. Main context: the view is the consumer's.
    static void arm_rx() {
        if constexpr (has_rx_engine) {
            if (m_rx_restart) {
                // The unread bytes went with the stopped stream: counted under
                // the mask, the receive vector counting an overrun into the
                // same word (count_errors()).
                increment_masked<Stm32f4Platform<>::CriticalSection>(m_rx_lost);
            }
            m_rx_restart = false;
            // At the options' level, very_high unless the program says
            // otherwise (UartOptions::rx_priority): DR holds one character.
            (void)RxEngine::arm(S::data_address(), std::span<uint8_t>(m_rx_storage),
                                opts.rx_priority);
            m_rx.clear();
            m_rx_drained = true;
        }
    }

    /// The consumer's look at the receive ring under an engine: a stream a
    /// transfer error stopped is bound again first (the look is the
    /// consumer's, so is the restart); a look that finds the ring empty
    /// RE-OPENS THE EDGE and looks again, so a byte that landed before the
    /// gate opened is in this run and one after it raises the edge - no
    /// wakeup lost between the two, at worst one edge more. A wait for a
    /// frame the vector took down comes back first: rx_vector() says why
    /// the look is what brings it, and its entry counts an overrun that stood
    /// while it was down.
    static std::span<const uint8_t> look() {
        if (m_rx_restart) {
            arm_rx();
        }
        const bool parked = m_rx_parked;
        if (parked) {
            m_rx_drained = true;   // the entry behind tells, if the stream is still behind
            std::atomic_signal_fence(std::memory_order_seq_cst);
            unpark_rx();
        }
        std::span<const uint8_t> run = m_rx.read_span();
        if (run.empty()) {
            m_rx_drained = true;
            std::atomic_signal_fence(std::memory_order_seq_cst);
            run = m_rx.read_span();
        } else if (parked) {
            m_rx_drained = false;
        }
        return run;
    }

    /// A look brings the wait for a frame back. Masked for the decision
    /// alone, the flag and one bit-band store, against a mark's entry doing
    /// the same; the next entry that finds the stream unmoved takes it down
    /// at once.
    static void unpark_rx() {
        typename Stm32f4Platform<>::CriticalSection cs;
        if (m_rx_parked) {
            m_rx_parked = false;
            m_rx_behind_left = 0;
            S::rxne_interrupt(true);
        }
    }

    /// THE EDGE'S GATE, for the vectors: true once per idle-to-busy
    /// transition of the consumer. Each vector calls it where the stream
    /// has written since the consumer was last told - an idle line, a
    /// burst's first frame, a lap's mark - or, from the wait taken down, is
    /// about to, so no look at the view is needed here, which a handler may
    /// not take (the view is the consumer's).
    [[gnu::always_inline]] static bool told() {
        if (m_rx_drained) {
            m_rx_drained = false;
            return true;
        }
        return false;
    }

    [[gnu::always_inline]] static void count_errors(uint32_t err) {
        if ((err & UsartFlag::ore) != 0u) {
            bump(m_hw_overruns);
            m_rx_lost = m_rx_lost + 1u;
        }
        if ((err & UsartFlag::fe) != 0u) {
            bump(m_frame_errors);
        }
        if ((err & UsartFlag::pe) != 0u) {
            bump(m_parity_errors);
        }
        if ((err & UsartFlag::ne) != 0u) {
            bump(m_noise_errors);
        }
    }

    /**
     * The receive engine's half of the vector: the header's two states,
     * from the one status read isr() made.
     *
     * WAITING FOR A FRAME (RXNEIE armed): an entry counts only once the
     * stream has moved since the wait began - otherwise it was the
     * transmitter's, or the stream has not yet read the frame whose RXNE
     * raised it. Then the clear the last status read began is complete,
     * so a flag that stands now is a later frame's: SR is read again (the
     * first read may predate the stream's) and counted; with none
     * standing, the vector turns back to waiting for the end.
     *
     * WAITING FOR THE END (IDLEIE, PEIE, EIE armed): an idle line or an
     * error begins its clear with the status read, is counted, and the
     * vector turns to waiting for a frame - three interrupts disarmed in
     * the same two stores that arm RXNEIE, CR1 and CR3. An entry that
     * shows neither, with no transmit condition to explain it, is an idle
     * line a status read elsewhere began to clear and a frame finished
     * before this vector ran (the vector held off for a frame time): it is
     * treated as the idle it was.
     *
     * A frame the stream takes between the status read and RXNEIE's
     * arming raises nothing: SxNDTR is read before the arming and again
     * after it, and a difference is served at once. Every turn reports the
     * edge, which covers every byte the stream had written by then.
     *
     * AN OVERRUN WITH NOTHING TO TAKE. A starved stream that reads DR at
     * last before any status read saw the ORE leaves ORE up with RXNE
     * down - the frame it took is out of DR, the one the overrun lost
     * never reached it - and RXNEIE, which ORE raises on its own (RM0390
     * 25.6.4), re-enters the wait for a frame back to back with nothing
     * for the stream to move: measured, the vector held the core until
     * the next frame, at a message's tail for ever. So an unmoved entry
     * whose status read shows ORE without RXNE reads DR - the clear that
     * read began (25.6.1), with no byte the stream was owed - counts the
     * overrun unless the entry that began the wait already did, and turns
     * back to waiting for the end. A frame completing between the two
     * loads is the one the DR read takes, inside an overrun already.
     *
     * A STREAM THAT DOES NOT MOVE. RXNE stands under RXNEIE until the
     * stream reads DR, and nothing else may: the CPU's read takes a byte
     * the stream is owed, and clearing the flag with a written zero (25.6.1)
     * lets the next frame overwrite DR with no ORE. So an entry that finds
     * RXNE up and the stream unmoved cannot clear what raised it, and left
     * armed it re-enters without the thread running for as long as the
     * stream is starved. rx_behind_entries such entries are let by (a stream
     * merely behind a burst of another stream's); the next takes RXNEIE
     * down, IDLE standing unread (its clear needs the same read of DR, so
     * IDLEIE would enter at once), and tells the consumer, ahead of the
     * byte. What brings RXNEIE back: the stream's half or full mark, its
     * proof of moving, or the consumer's look, the one way back a burst too
     * short for a mark has, since no interrupt of this peripheral marks a
     * stream's read. So the consumer that was told comes, finds nothing, and
     * asks again by arming the entry that tells it again while the stream
     * stays starved: one entry a look, the kernel running between them.
     * Nothing is lost by the wait: the stream takes its frames whenever it
     * is served, and an overrun is counted at the first entry that sees it,
     * the stream's read then taking the flag down, and a look comes after
     * that entry.
     */
    [[gnu::always_inline]] static bool rx_vector(uint32_t st) {
        USART_TypeDef& r = S::regs();
        bool edge = false;
        if (!m_rx_waiting) {
            if ((st & (UsartFlag::idle | UsartFlag::receive_errors)) == 0u) {
                if constexpr (!has_tx_engine) {
                    if ((st & UsartFlag::txe) != 0u && (r.CR1 & USART_CR1_TXEIE) != 0u) {
                        return false;   // the transmitter's entry
                    }
                }
            }
            count_errors(st & UsartFlag::receive_errors);
            m_rx_ore_counted = (st & UsartFlag::ore) != 0u;
            m_rx_waiting = true;
            m_rx_behind_left = rx_behind_entries;
            const uint16_t at = static_cast<uint16_t>(RxEngine::remaining());
            m_rx_at = at;
            r.CR1 = (r.CR1 & ~(USART_CR1_IDLEIE | USART_CR1_PEIE)) | USART_CR1_RXNEIE;
            r.CR3 &= ~USART_CR3_EIE;
            edge = told();
            if (static_cast<uint16_t>(RxEngine::remaining()) == at) {
                return edge;
            }
            // a frame came under the turn: served now, as its entry would
        }
        const uint16_t at = static_cast<uint16_t>(RxEngine::remaining());
        if (at == m_rx_at) {
            if ((st & (UsartFlag::ore | UsartFlag::rxne)) != UsartFlag::ore) {
                if ((st & UsartFlag::rxne) == 0u) {
                    return edge;   // nothing stands: the transmitter's entry
                }
                // The stream has a frame to take and has not taken it. An ORE
                // this status read shows goes with the stream's next read
                // (the header): counted here, once, or never.
                if ((st & UsartFlag::ore) != 0u && !m_rx_ore_counted) {
                    count_errors(UsartFlag::ore);
                    m_rx_ore_counted = true;
                }
                const uint8_t left = m_rx_behind_left;
                if (left != 0u) {
                    m_rx_behind_left = static_cast<uint8_t>(left - 1u);
                    return edge;
                }
                S::rxne_interrupt(false);
                m_rx_parked = true;
                m_rx_parks = m_rx_parks + 1u;
                return told() || edge;
            }
            // The overrun with nothing to take: DR read, the clear done.
            (void)r.DR;
            if (!m_rx_ore_counted) {
                count_errors(UsartFlag::ore);
            }
            m_rx_waiting = false;
            m_rx_parked = false;
            r.CR1 = (r.CR1 & ~USART_CR1_RXNEIE) | USART_CR1_IDLEIE | USART_CR1_PEIE;
            r.CR3 |= USART_CR3_EIE;
            return told() || edge;
        }
        const uint32_t err = r.SR & UsartFlag::receive_errors;
        if (err != 0u) {
            count_errors(err);   // this read begins their clear: keep waiting for a frame
            m_rx_ore_counted = (err & UsartFlag::ore) != 0u;
            m_rx_at = static_cast<uint16_t>(RxEngine::remaining());
        } else {
            m_rx_waiting = false;
            m_rx_parked = false;
            r.CR1 = (r.CR1 & ~USART_CR1_RXNEIE) | USART_CR1_IDLEIE | USART_CR1_PEIE;
            r.CR3 |= USART_CR3_EIE;
        }
        const bool first = told();   // a burst's first frame: one frame raises no idle of its own
        return edge || first;
    }
};

} // namespace brio
