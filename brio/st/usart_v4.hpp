/*
 * usart_v4.hpp
 *
 * ST's USART, version 4: the serial port of a program - the console it
 * prints to, a line-oriented link, a byte transport to another chip - or
 * one of the protocol shapes the block offers (RS-485, LIN, smartcard,
 * IrDA, a synchronous master).
 *
 * One driver for every chip that carries this version of the block. The
 * STM32G0, the STM32G4 and the STM32H5 do, and their manuals describe it
 * in the same words (RM0444 ch. 33, RM0440 ch. 40, RM0481 ch. 56), so the
 * section numbers below are RM0444's: 33.n is 40.n in RM0440, and RM0481
 * has one subsection more ("USART clocks", 56.5.3) and one register page
 * more (CR3 with the FIFO off, 56.8.5), so 33.5.n is 56.5.(n+1) from
 * 33.5.3 on and 33.8.n is 56.8.(n+1) from 33.8.5 on. What the block is -
 * its registers (brio/st/regs/usart_v4.hpp), its FIFOs, its sequences -
 * is here. What a chip decides around it - where the instances sit and
 * what each has, their clock gates and kernel clocks, interrupt lines,
 * DMA requests and pads - comes from the chip's table, the parameter `C`
 * below, and UsartV4Chip says what a table states. The low-power UART
 * beside it, the same block with another baud generator and fewer modes,
 * is brio/st/lpuart_v4.hpp, and its task is the one of this file.
 *
 * A program names none of these templates. It includes its family's
 * usart.hpp (brio/stm32g0/usart.hpp, brio/stm32g4/usart.hpp,
 * brio/stm32h5/usart.hpp), which gives them the names every brio target
 * uses, in the two layers every brio serial driver has
 * (docs/design/serial.md), and four polled personalities beside them:
 *
 *  Usart<n>              the resource (UsartV4 below): one instance by
 *                        number, one function per register fact, in both
 *                        register views (the FIFO's and the one-register
 *                        one), for a program that drives the block by
 *                        hand;
 *  Uart<n, pins, ...>    the task (UsartV4Uart: a driver layer with state
 *                        of its own, served from its peripheral's
 *                        interrupt): the asynchronous byte transport with
 *                        a transmit ring and a receive ring, both served
 *                        by one interrupt body - a ByteTransport for
 *                        print() and LineReader, over a USART or an
 *                        LPUART;
 *  SyncHost, IrdaLink, AutoBaud, Smartcard
 *                        the synchronous master, the IrDA SIR link, the
 *                        auto-baud detector and the smartcard, each a few
 *                        characters at a time, with no ring.
 *
 * The smallest use, the console on the STM32G0 as brio/stm32g0/usart.hpp
 * spells it:
 *
 *   constexpr brio::UartPins console_pins{
 *       .tx = {'A', 2, brio::PinFunction::af1},
 *       .rx = {'A', 3, brio::PinFunction::af1},
 *   };
 *   using Serial = brio::Uart<2, console_pins>;
 *   using SerialLines = brio::LineReader<Serial, P, Console, 80>;   // util/line_reader.hpp
 *   extern "C" void USART2_LPUART2_IRQHandler() {
 *       if (Serial::isr()) { brio::post<SerialLines>(brio::RxActivity{}); }
 *   }
 *   if (!Serial::init(clock, 115200)) { for (;;) {} }   // after the clock, before interrupts
 *
 * Who calls what, and from where. init() and release() are setup verbs:
 * main(), after the clock task and before interrupts are enabled
 * globally; init() waits for nothing beyond the port clocks' enable
 * readback. isr() is the interrupt body: the program's handler for the
 * instance's vector calls it and nothing else does; it runs to
 * completion like every interrupt handler in brio, and what it masks
 * is the few instructions of the resource's read-modify-write verbs it
 * calls; tx_drained(), the transmit edge, is read by the program's glue
 * in the vector whose body raised it (the instance's, or the transmit
 * channel's under an engine). The transmit verbs (write_byte(),
 * write_bulk(), tx_room(), and print() over them) and the receive verbs
 * (read_byte(), read_bulk(), read_span() with consume()) belong to the
 * main context - setup, or the handler of an active object, a brio
 * object with an event queue the kernel serves one event at a time - and
 * never to an interrupt handler: each ring has one producer and one
 * consumer, and the interrupt body is the other end of both. Arming a
 * transmit interrupt masks interrupts for a few instructions (the
 * resource's interrupt-enable verbs read, modify and write a register
 * the handler also writes, under the family's Guard). Nothing in the
 * task waits: set_baud() and a dynamic clock's prepare() answer busy
 * while a byte is still on its way out or a character received still waits
 * in the receiver, and the drain is the caller's (the transmit edge, then
 * tx_tail_frames frames). Storage: the rings are the task's own
 * static arrays; write_bulk() copies the caller's span, which is free
 * again when it returns; read_span() hands out the ring's own bytes,
 * valid until consume() releases them. The resource's configuring verbs
 * are setup verbs with no guard of their own and refuse while the
 * instance is enabled; its flag and data verbs are single loads and
 * stores, legal from any context.
 *
 * The facts of the silicon that shape the code, and what each one
 * decided:
 *  - BRR, CR1's frame fields, CR2, CR3's mode fields, GTPR and PRESC are
 *    written only with UE = 0 (33.8.x "can only be written when the USART
 *    is disabled" - for CR3 bit by bit, 33.8.4, and DMAT and DMAR carry
 *    no such clause); the task disables around every configuration,
 *    including a clock's commit(), and every resource verb below that touches such
 *    a field refuses while the instance is enabled rather than storing
 *    into a register the silicon ignores - "enable-protected", or
 *    "UE-protected", in the comments below;
 *  - the baud generator (33.5.7): USARTDIV = usart_ker_ck_pres / baud
 *    with OVER8 = 0 and 2 x that with OVER8 = 1, USARTDIV >= 16 in both
 *    - and under OVER8 the register is not the divisor: BRR[15:4] =
 *    USARTDIV[15:4], BRR[2:0] = USARTDIV[3:0] >> 1, BRR[3] = 0. The
 *    kernel clock is what the divisor divides, and it is usart_ker_ck
 *    after the PRESC prescaler, not PCLK by assumption;
 *  - TXE is a condition (transmit data register empty), so its interrupt
 *    is armed only while the ring holds something and disarmed from the
 *    handler when it runs dry - and so are TXFNF and TXFT, the FIFO
 *    view's two, of which the task rides TXFT by default: an instance
 *    with the 8-deep FIFOs runs the task in FIFO mode unless the program
 *    says otherwise, one interrupt refilling the whole transmit FIFO and
 *    the receiver nine characters deep (the eight entries and the shift
 *    register);
 *  - ORE raises the interrupt whenever RXNEIE is set (33.8.9), and it is
 *    cleared only through ICR.ORECF - a handler that reads RDR and
 *    leaves ORE standing re-enters for ever (the ORE storm, as the
 *    comments below call it). Every error flag has its ICR twin and the
 *    handler clears what it counts;
 *  - RDR holds the last good byte when ORE is set (the lost one is the
 *    next); FE/NE/PE flags belong to the byte in RDR, so a framed or
 *    parity-failed byte is dropped precisely - and in FIFO mode 33.5.4
 *    stores those three flags with each entry, so a draining handler
 *    reads ISR before each RDR or the attribution slides by one;
 *  - TE set sends an idle frame first (33.5.5), which is why the pads
 *    are handed to the peripheral before UE/TE are raised;
 *  - single-wire half-duplex (33.5.15) internally connects TX and RX,
 *    stops using the RX pin and releases the TX pin whenever it is not
 *    transmitting - so the pad must be alternate-function open drain
 *    with a pull-up, and the instance then hears every byte it sends.
 *    That is this block's loop-back, for it has no other;
 *  - the errata sheets of the chips that carry the block have one
 *    receiver item in common (ES0548 2.11.1 on the STM32G0B1, ES0430
 *    2.16.2 on the STM32G4, ES0565 2.16.1 on the STM32H562): a glitch to
 *    zero shorter than half a bit inside the second half of a stop bit
 *    corrupts the received byte. The workaround is a noiseless line or a
 *    filter, the board's business; on the STM32G0B1 the corrupted byte
 *    was measured to carry no error flag at all (docs/stm32g0/usart.md),
 *    so nothing in the task can see it. NE, which the task counts apart
 *    from the dropped-byte errors, reports noise the receiver's sampling
 *    did detect.
 *
 * Scope: the chapter, whole, bar what is declined with a reason in
 * docs/st/usart_v4.md: every frame format, both oversamplings, the
 * prescaler, the kernel-clock multiplexer, the FIFOs and their
 * thresholds, single-wire half-duplex, LIN, IrDA, smartcard, synchronous
 * master, hardware flow control and driver enable, mute mode, character
 * match, the receiver time-out and Modbus, auto-baud, the swap/invert
 * options, the request register and the wake from Stop. DMA rides the
 * task's two optional engine slots, which the family fills (UsartV4TxEngine
 * and UsartV4RxEngine below list what an engine owes), or leaves empty.
 *
 * The instance split is the first fact of the chapter: an instance is
 * full or basic, and which features a basic one has differs by family
 * (UsartV4Features below). Every feature verb an instance lacks refuses on
 * it (false, nothing written), and every option a task names on an
 * instance that lacks it fails to compile.
 */

#pragma once

#include <stdint.h>
#include <concepts>
#include <cstring>
#include <optional>
#include <span>

#include "kernel/platform.hpp"
#include "st/chip.hpp"
#include "st/regs/usart_v4.hpp"
#include "st/usart_words.hpp"
#include "util/clock.hpp"
#include "util/dma_owner.hpp"
#include "util/placement.hpp"
#include "util/ring.hpp"
#include "util/stream.hpp"

namespace brio {

// ---- frame vocabulary ---------------------------------------------------------

/// CR1.M1:M0 - the word length INCLUDING the parity bit (33.5.5: with
/// parity on, one of the data bits becomes the parity bit).
enum class UartBits : uint8_t {
    seven = 7,
    eight = 8,
    nine = 9,
};

/// The frame the two ends agree on. Defaults to 8N1.
struct UartFormat {
    UartBits bits = UartBits::eight;
    UartParity parity = UartParity::none;
    uint8_t stop_bits = 1;   ///< 1 or 2 (the 0.5/1.5 codes are smartcard's)
};

constexpr bool uart_format_valid(const UartFormat& f) {
    return (f.stop_bits == 1 || f.stop_bits == 2);
}

/// The data bits of a format's character, as a mask of the byte RDR
/// gives: the word length less the parity bit, which takes the word's
/// most significant position (RM0444 33.5.12, table 190: 7, 8 or 9 bits
/// with M, 6, 7 or 8 of them data with PCE) - the receiver's to judge
/// and not the byte's. Eight data bits or more mask to the whole byte.
constexpr uint8_t uart_data_mask(const UartFormat& f) {
    const uint8_t word = static_cast<uint8_t>(f.bits);
    const uint8_t data = static_cast<uint8_t>(word - (f.parity != UartParity::none ? 1u : 0u));
    return data >= 8u ? uint8_t{0xFFu} : static_cast<uint8_t>((1u << data) - 1u);
}
static_assert(uart_data_mask({}) == 0xFFu &&
              uart_data_mask({.bits = UartBits::nine, .parity = UartParity::even}) == 0xFFu &&
              uart_data_mask({.bits = UartBits::eight, .parity = UartParity::even}) == 0x7Fu &&
              uart_data_mask({.bits = UartBits::seven, .parity = UartParity::odd}) == 0x3Fu &&
              uart_data_mask({.bits = UartBits::seven}) == 0x7Fu);

// ---- the prescaler (33.8.14) -----------------------------------------------------

/// USART_PRESC.PRESCALER, the twelve implemented codes of 33.8.14. The
/// Reserved ones are not spelled, and the chapter's own note says the
/// silicon FORCES a Reserved code to 1011 (divide by 256) rather than
/// ignoring it - which is why prescaler() refuses instead of trusting.
enum class UsartPrescaler : uint8_t {
    div1 = 0, div2 = 1, div4 = 2, div6 = 3, div8 = 4, div10 = 5,
    div12 = 6, div16 = 7, div32 = 8, div64 = 9, div128 = 10, div256 = 11,
};

constexpr uint32_t usart_prescaler_divisor(UsartPrescaler p) {
    switch (p) {
        case UsartPrescaler::div1: return 1;
        case UsartPrescaler::div2: return 2;
        case UsartPrescaler::div4: return 4;
        case UsartPrescaler::div6: return 6;
        case UsartPrescaler::div8: return 8;
        case UsartPrescaler::div10: return 10;
        case UsartPrescaler::div12: return 12;
        case UsartPrescaler::div16: return 16;
        case UsartPrescaler::div32: return 32;
        case UsartPrescaler::div64: return 64;
        case UsartPrescaler::div128: return 128;
        default: return 256;
    }
}

constexpr bool usart_prescaler_valid(UsartPrescaler p) {
    return static_cast<uint8_t>(p) <= 11u;
}

/// usart_ker_ck_pres: what the baud divisor really divides - the kernel
/// clock AFTER the prescaler (33.5.7's own name for it).
constexpr uint32_t usart_kernel_hz(uint32_t ker_hz, UsartPrescaler p) {
    return ker_hz / usart_prescaler_divisor(p);
}

// ---- baud arithmetic (33.5.7) --------------------------------------------------

/// BRR for `baud` at kernel clock `hz` (already through the prescaler) with
/// OVER8 = 1 - and the register is NOT the divisor:
/// USARTDIV = 2 x hz / baud (still >= 16), BRR[15:4] = USARTDIV[15:4],
/// BRR[2:0] = USARTDIV[3:0] >> 1, BRR[3] kept clear (33.5.7).
/// USARTDIV's last bit is not written, so the divisor is the nearest EVEN
/// number: a quotient that rounds to an odd one goes to the even neighbour
/// on its own side.
///
/// A verb of its own rather than an argument of usart_brr(): the two
/// return different encodings, and a value of one is a wrong rate in the
/// other's hands.
constexpr std::optional<uint16_t> usart_brr_over8(uint32_t hz, uint32_t baud) {
    if (hz == 0u || baud == 0u) {
        return std::nullopt;
    }
    uint32_t div = ((hz << 1) + baud / 2u) / baud;
    if (div < 16u || div > 0xFFFFu) {
        return std::nullopt;
    }
    if ((div & 1u) != 0u && div != 0xFFFFu && (hz << 1) > div * baud) {
        ++div;   // the quotient lies above the odd number; below it, the shift drops the bit
    }
    return static_cast<uint16_t>((div & 0xFFF0u) | ((div & 0x000Fu) >> 1));
}

/// What the generator really produces, read back through the OVER8 encoding above.
constexpr uint32_t usart_actual_baud_over8(uint32_t hz, uint16_t brr) {
    const uint32_t div = (static_cast<uint32_t>(brr) & 0xFFF0u) |
                         ((static_cast<uint32_t>(brr) & 0x0007u) << 1);
    return div == 0u ? 0u : (2u * hz) / div;
}

// ---- the rest of the chapter's vocabulary --------------------------------------

/// CR3.RXFTCFG / CR3.TXFTCFG (33.5.4, 33.8.4). `full_or_empty` is code
/// 101: RXFIFO full on the receive side, TXFIFO empty on the transmit
/// side. `none` is brio's own and not a code: it means "leave the
/// threshold at its reset value and do not arm its interrupt", which is
/// what a transport pacing itself on RXFNE/TXFNF wants.
enum class UartFifoThreshold : uint8_t {
    eighth = 0, quarter = 1, half = 2, three_quarters = 3,
    seven_eighths = 4, full_or_empty = 5,
    none = 0xFF,
};

constexpr bool uart_fifo_threshold_valid(UartFifoThreshold t) {
    return t == UartFifoThreshold::none || static_cast<uint8_t>(t) <= 5u;
}

/// CR3.WUS (33.8.4): which event raises WUF. Code 01 is Reserved and is
/// not spelled; `none` is brio's own for "do not arm the wake at all".
enum class UsartWakeSource : uint8_t {
    address_match = 0,
    start_bit = 2,
    receive_ready = 3,     ///< RXNE / RXFNE
    none = 0xFF,
};

/// USART_RQR (33.8.8): five write-only strobes.
enum class UsartRequest : uint8_t {
    auto_baud = static_cast<uint8_t>(UsartV4Regs::Rqr::abrrq.mask),
    send_break = static_cast<uint8_t>(UsartV4Regs::Rqr::sbkrq.mask),
    mute = static_cast<uint8_t>(UsartV4Regs::Rqr::mmrq.mask),
    flush_receive = static_cast<uint8_t>(UsartV4Regs::Rqr::rxfrq.mask),
    flush_transmit = static_cast<uint8_t>(UsartV4Regs::Rqr::txfrq.mask),
};

/// CR2.ABRMODE (33.5.9): which character pattern the auto-baud unit
/// measures. `off` is brio's own.
enum class AutoBaudMode : uint8_t {
    start_bit = 0,      ///< any character starting with a 1
    falling_edges = 1,  ///< any character with a 10xx pattern
    frame_7f = 2,       ///< a 0x7F frame
    frame_55 = 3,       ///< a 0x55 frame
    off = 0xFF,
};

/// Mute mode: MME + WAKE + ADDM7 + CR2.ADD (33.5.10). `address` is the
/// 4- or 7-bit address the receiver answers to under address-mark
/// wake-up; under idle-line wake-up it is not consulted.
struct MuteConfig {
    MuteWake wake = MuteWake::idle_line;
    bool address_7bit = false;   ///< CR2.ADDM7: 7-bit address instead of 4-bit
    uint8_t address = 0;
};

/// CR3.DEM/DEP + CR1.DEAT/DEDT (33.5.20). THE UNITS ARE SAMPLE TIMES -
/// 1/16 of a bit with OVER8 = 0 and 1/8 with OVER8 = 1 - and not bit
/// times, which is the trap in that section's one sentence about them.
/// The LPUART counts otherwise (34.4.15): 1 + DEAT x BRR[20:11] periods of
/// its prescaled clock, an eighth of a bit a count. TC rises after the
/// deassertion time, as DE falls, and not at the end of the stop bit.
/// The DE signal comes out on the RTS pad.
struct DriverEnableConfig {
    uint8_t assertion = 0;      ///< DEAT, 0..31 sample times before the start bit
    uint8_t deassertion = 0;    ///< DEDT, 0..31 sample times after the last stop bit
    bool active_low = false;    ///< DEP
};

constexpr bool driver_enable_valid(const DriverEnableConfig& c) {
    return c.assertion <= 31u && c.deassertion <= 31u;
}

/// Synchronous master (33.5.14): the CK output beside TX.
struct SyncConfig {
    bool clock_idle_high = false;   ///< CPOL
    bool sample_second_edge = false; ///< CPHA
    bool last_bit_clock = false;    ///< LBCL: a clock pulse on the last data bit too
};

/// Smartcard (33.5.17): a single wire on the TX pad, 8 bits + parity,
/// 1.5 stop bits, a guard time counted in baud periods after the stop
/// bit, an optional CK output divided by 2 x PSC, automatic NACK and up
/// to seven auto-retries.
struct SmartcardConfig {
    bool nack = true;            ///< CR3.NACK: NACK a parity error (T = 0)
    uint8_t retries = 0;         ///< CR3.SCARCNT, 0..7
    uint8_t guard_time = 0;      ///< GTPR.GT, in baud periods
    uint8_t clock_prescaler = 0; ///< GTPR.PSC[4:0]; 0 = no CK output, else CK = ker/(2 x PSC)
    bool clock_output = false;   ///< CR2.CLKEN
    bool receive_half_stop = false; ///< STOP = 01 (0.5 stop bit) instead of 11 (1.5)
    uint8_t block_length = 0;    ///< RTOR.BLEN (T = 1 block mode)
};

constexpr bool smartcard_valid(const SmartcardConfig& c) {
    // 33.8.6: PSC[7:5] must be kept clear in smartcard mode, and 00000
    // is "Reserved - do not program this value" when a CK output is
    // wanted at all.
    return c.retries <= 7u && c.clock_prescaler <= 31u &&
           (!c.clock_output || c.clock_prescaler != 0u);
}

/// IrDA SIR ENDEC (33.5.18): IREN plus the low-power divisor. The
/// encoder/decoder DOES NOT WORK WITH PSC = 0 (the chapter says so in
/// as many words), the stop bits must be 1, and LINEN/CLKEN/SCEN/HDSEL
/// must be clear.
struct IrdaConfig {
    bool low_power = false;   ///< CR3.IRLP
    uint8_t prescaler = 1;    ///< GTPR.PSC[7:0], the low-power divisor; also the glitch filter
};

constexpr bool irda_valid(const IrdaConfig& c) { return c.prescaler != 0u; }

// ---- the resource -------------------------------------------------------------

/// USART_ISR bits, by BOTH names the register description gives them:
/// the non-FIFO spelling and, where the same bit changes meaning with
/// FIFOEN, the FIFO one beside it (the device header's own dual macros).
/// The four flags at the top - TXFE, RXFF, RXFT, TXFT - exist only in
/// the FIFO view.
struct UsartFlag {
private:
    using Isr = UsartV4Regs::Isr;

public:
    static constexpr uint32_t pe = Isr::pe;
    static constexpr uint32_t fe = Isr::fe;
    static constexpr uint32_t ne = Isr::ne;
    static constexpr uint32_t ore = Isr::ore;
    static constexpr uint32_t idle = Isr::idle;
    static constexpr uint32_t rxne = Isr::rxne;
    static constexpr uint32_t rxfne = Isr::rxne;
    static constexpr uint32_t tc = Isr::tc;
    static constexpr uint32_t txe = Isr::txe;
    static constexpr uint32_t txfnf = Isr::txe;
    static constexpr uint32_t lbdf = Isr::lbdf;
    static constexpr uint32_t ctsif = Isr::ctsif;
    static constexpr uint32_t cts = Isr::cts;
    static constexpr uint32_t rtof = Isr::rtof;
    static constexpr uint32_t eobf = Isr::eobf;
    static constexpr uint32_t udr = Isr::udr;
    static constexpr uint32_t abre = Isr::abre;
    static constexpr uint32_t abrf = Isr::abrf;
    static constexpr uint32_t busy = Isr::busy;
    static constexpr uint32_t cmf = Isr::cmf;
    static constexpr uint32_t sbkf = Isr::sbkf;
    static constexpr uint32_t rwu = Isr::rwu;
    static constexpr uint32_t wuf = Isr::wuf;
    static constexpr uint32_t teack = Isr::teack;
    static constexpr uint32_t reack = Isr::reack;
    static constexpr uint32_t txfe = Isr::txfe;
    static constexpr uint32_t rxff = Isr::rxff;
    static constexpr uint32_t tcbgt = Isr::tcbgt;
    static constexpr uint32_t rxft = Isr::rxft;
    static constexpr uint32_t txft = Isr::txft;
    static constexpr uint32_t receive_errors = ore | fe | ne | pe;
};

/// USART_ICR: the write-1-to-clear twins. Every clearable ISR bit has
/// one and they sit at the SAME positions - which is why the handlers
/// below can write an ISR mask straight into ICR.
struct UsartClear {
private:
    using Icr = UsartV4Regs::Icr;

public:
    static constexpr uint32_t pe = Icr::pecf;
    static constexpr uint32_t fe = Icr::fecf;
    static constexpr uint32_t ne = Icr::necf;
    static constexpr uint32_t ore = Icr::orecf;
    static constexpr uint32_t idle = Icr::idlecf;
    static constexpr uint32_t txfe = Icr::txfecf;
    static constexpr uint32_t tc = Icr::tccf;
    static constexpr uint32_t tcbgt = Icr::tcbgtcf;
    static constexpr uint32_t lbdf = Icr::lbdcf;
    static constexpr uint32_t ctsif = Icr::ctscf;
    static constexpr uint32_t rtof = Icr::rtocf;
    static constexpr uint32_t eobf = Icr::eobcf;
    static constexpr uint32_t udr = Icr::udrcf;
    static constexpr uint32_t cmf = Icr::cmcf;
    static constexpr uint32_t wuf = Icr::wucf;
    static constexpr uint32_t receive_errors = ore | fe | ne | pe;
    static constexpr uint32_t all = pe | fe | ne | ore | idle | txfe | tc | tcbgt |
                                    lbdf | ctsif | rtof | eobf | udr | cmf | wuf;
};

/// CR1/CR3 interrupt enables, gathered so a caller names one thing.
struct UsartInterrupt {
private:
    using Cr1 = UsartV4Regs::Cr1;

public:
    static constexpr uint32_t idle = Cr1::idleie;
    static constexpr uint32_t rxne = Cr1::rxneie;
    static constexpr uint32_t tc = Cr1::tcie;
    static constexpr uint32_t txe = Cr1::txeie;
    static constexpr uint32_t parity = Cr1::peie;
    static constexpr uint32_t character_match = Cr1::cmie;
    static constexpr uint32_t receiver_timeout = Cr1::rtoie;
    static constexpr uint32_t end_of_block = Cr1::eobie;
    static constexpr uint32_t tx_fifo_empty = Cr1::txfeie;
    static constexpr uint32_t rx_fifo_full = Cr1::rxffie;
};

// ---- what a family owes this file -------------------------------------------------

/**
 * What one instance carries: the family's implementation table (RM0444
 * tables 183/184, RM0440 table 370, RM0481 tables 624/625) read for that
 * instance. The manuals name the same three classes - full, basic,
 * low-power - and do NOT give them the same rows: a basic USART of the STM32G0 has no FIFO,
 * no prescaler, no kernel-clock multiplexer, no LIN, IrDA, receiver
 * time-out or auto-baud and no wake from Stop, where a basic UART of the
 * STM32G4 or the STM32H5 has all of those and lacks only the synchronous and smartcard
 * modes. So the class name is kept (`full`, what a program reads as
 * `is_full`) and every verb below refuses on the ROW it needs, never on
 * the class.
 */
struct UsartV4Features {
    bool full = false;              ///< the table's full class
    bool fifo = false;              ///< FIFOEN, the thresholds and the FIFO depth
    bool prescaler = false;         ///< USART_PRESC
    bool clock_select = false;      ///< a kernel-clock multiplexer in the family's RCC
    bool synchronous = false;       ///< CR2.CLKEN, the CK output
    bool smartcard = false;
    bool irda = false;
    bool lin = false;
    bool receiver_timeout = false;  ///< RTOR, and with it Modbus and the T = 1 block length
    bool auto_baud = false;
    uint8_t exti_line = 0xFF;       ///< the EXTI line the wake from Stop raises, 0xFF where none
};

/// The two pads of a link, each with the alternate function the data
/// sheet gives the signal on that pad. No device header can check the
/// number: the data sheet is the authority, the bench the proof.
template <typename Sel>
struct UsartV4Pins {
    Sel tx;
    Sel rx;

    /// Two real pads, not the same one.
    constexpr bool valid() const {
        return tx.valid() && rx.valid() && !(tx.port == rx.port && tx.pin == rx.pin);
    }
    /// A single-wire link (half-duplex, the smartcard's wire): only the TX pad.
    constexpr bool valid_single() const { return tx.valid(); }
};

/// Two engines of one transport on two different channels: a channel
/// moves one way.
template <typename Tx, typename Rx>
constexpr bool uart_engines_distinct() {
    if constexpr (Tx::present && Rx::present) {
        return Tx::controller != Rx::controller || Tx::channel != Rx::channel;
    } else {
        return true;
    }
}

/**
 * The contract: what a chip's table of its USARTs states so that this
 * file can drive the block without knowing which chip carries it. It is
 * the family's StChip (st/chip.hpp: pads, critical section, interrupt
 * controller, the DMA's words) and, on top, what follows. A family writes
 * two such tables, one of its USARTs and one of its LPUARTs, over the
 * same kernel clocks. The questions about an instance are templates on
 * its number, so each answer is a compile-time constant; one question
 * more is asked only of an instance whose features name an EXTI line:
 *
 *     C::wake_line(line, on), C::wake_line(line)
 *
 * the mask of the EXTI line a wake from Stop arrives on, written and read.
 */
template <typename C>
concept UsartV4Chip =
    StChip<C> &&
    requires {
        /// A pad's pull, with the enumerators `up` and `down`.
        typename C::PinPull;
        /// The kernel-clock multiplexer's codes, one of which is named
        /// `pclk` (the instance's bus clock, the reset value).
        typename C::KernelClock;
        /// The task's options, UsartV4Options below over the family: one
        /// type for the two tables, so that a program's options serve a
        /// USART and an LPUART alike.
        typename C::Options;
        /// The run length from which the runtime's memcpy copies a run
        /// into the transmit ring faster than a byte loop: a fact of the
        /// core and the memory the code runs from, measured per family.
        { C::copy_crossover } -> std::convertible_to<uint32_t>;
        /// Whether a receive engine over the FIFO may drop DMAR and raise
        /// it again to restart a wedged request (UsartV4Uart's kick): a
        /// fact of the family's DMA and of its manual. On the STM32G0 the
        /// receive FIFO is left wedged behind a starved channel and the
        /// kick cures it; RM0481 56.5.20 says DMAR "must not be cleared
        /// before the DMA end of transfer", which a receive ring never
        /// reaches.
        { C::rx_request_restart } -> std::convertible_to<bool>;
    } &&
    requires(typename C::KernelClock clock, bool on) {
        /// The instance itself: does it exist, its registers (a
        /// UsartV4Regs::Block, or a LpuartV4Regs::Block, over the chip's
        /// word), its line, its rows of the implementation table.
        { C::template present<1>() } -> std::same_as<bool>;
        { C::template regs<1>().CR1 } -> std::same_as<typename C::Word&>;
        { C::template irq<1>() } -> std::same_as<typename C::Irq>;
        { C::template features<1>() } -> std::same_as<UsartV4Features>;
        /// Its bus clock gate, its reset pulse (every register back to
        /// its reset value), and its kernel-clock multiplexer, written
        /// and read - asked only of an instance whose features say
        /// clock_select. The write answers false, and writes nothing, for
        /// a code the family does not offer.
        C::template bus_clock<1>(on);
        C::template reset<1>();
        { C::template select_kernel_clock<1>(clock) } -> std::same_as<bool>;
        { C::template kernel_clock<1>() } -> std::same_as<typename C::KernelClock>;
        /// The two request numbers its engines are armed with.
        { C::template dma_rx_request<1>() } -> std::same_as<uint8_t>;
        { C::template dma_tx_request<1>() } -> std::same_as<uint8_t>;
        /// What a kernel-clock code is worth: whether it is the program's
        /// clock (a clock change moves it, and commit() follows), the
        /// fixed rate of one that is not, and whether it keeps running in
        /// Stop. A fixed rate of 0 says the rate is not one constant: the
        /// clock type decides it (the STM32H5's HSI, after the divider its
        /// clock task sets), or the clock does not run at all -
        /// kernel_clock_hz<Clock>() then answers, and the task's verbs
        /// that take a rate rather than the clock tag do not compile.
        { C::follows_core(clock) } -> std::same_as<bool>;
        { C::fixed_kernel_hz(clock) } -> std::same_as<uint32_t>;
        { C::survives_stop(clock) } -> std::same_as<bool>;
        /// Whether the source behind a kernel-clock code runs now: init()
        /// asks it of every code but the bus clock and refuses the port
        /// when it does not, since a port with no clock sends nothing and
        /// reports nothing. A family where a stopped source was not
        /// measured answers true.
        { C::kernel_clock_running(clock) } -> std::same_as<bool>;
    };

/// Which rate a kernel-clock code is for the program's clock tag - the
/// half of the contract that is a template over the family's clock types
/// and so can only be checked where a clock is in hand (UsartV4Uart's
/// kernel_hz()).
template <typename C, typename Clock>
concept UsartV4ChipClock = requires(typename C::KernelClock code) {
    { C::template kernel_clock_hz<Clock>(code) } -> std::same_as<uint32_t>;
};

/**
 * The engine slots, as the task uses them (docs/st/usart_v4.md, "The
 * engine slots"). An empty slot says `present = false` and nothing else;
 * a transmit engine moves a run of the transmit ring into TDR, paced by
 * the block's own request, and a receive engine writes the receive
 * ring's storage from RDR lap after lap, its count the ring's producer
 * index (util/ring.hpp's HardwareRing). Checked where a transport names
 * them.
 */
template <typename E, typename C>
concept UsartV4TxEngine =
    (!E::present) ||
    requires(volatile void* data, uint8_t request, std::span<const uint8_t> run) {
        C::template arm_engine<E>(data, request, C::dma_level_waits, C::dma_irq_end);
        { E::service() } -> std::convertible_to<uint8_t>;
        { E::flag_complete } -> std::convertible_to<uint8_t>;
        { E::flag_error } -> std::convertible_to<uint8_t>;
        E::abandon();
        { E::complete() } -> std::convertible_to<uint32_t>;
        { E::busy() } -> std::same_as<bool>;
        { E::claim() } -> std::same_as<bool>;
        E::unclaim();
        { E::launch(run) } -> std::same_as<bool>;
        E::stop();
    };

template <typename E, typename C>
concept UsartV4RxEngine =
    (!E::present) ||
    requires(volatile void* data, uint8_t request, typename C::DmaPriority level,
             uint8_t (&storage)[64]) {
        E::arm(data, request, storage, level);
        { E::service() } -> std::convertible_to<uint8_t>;
        { E::flag_complete } -> std::convertible_to<uint8_t>;
        { E::flag_error } -> std::convertible_to<uint8_t>;
        E::abandon();
        E::complete();
        { E::idle() } -> std::same_as<bool>;
        E::start();
        E::stop();
    };

/**
 * UsartV4<Chip, n>: the instance, USARTn of the family `Chip` names (the
 * family's alias is `Usart<n>`). Every verb is one register fact; the
 * order (configure disabled, pads before enable) is the task's. The
 * configuring verbs are setup verbs, called from the main context with
 * the instance disabled and masking nothing; the flag and data verbs
 * near the end are single loads and stores, legal from any context; the
 * interrupt-enable verbs mask interrupts for their read-modify-write,
 * since the handler writes the same registers.
 *
 * The enable rule, everywhere: a field 33.8.x calls "can only be written
 * when the USART is disabled" is written by a verb that returns false
 * and stores nothing while UE stands. The silicon's own behaviour is not
 * uniform enough to trust (a forbidden write has been measured landing
 * anyway on the STM32G0's other peripherals), so the refusal is the
 * driver's.
 */
template <UsartV4Chip C, uint8_t n>
struct UsartV4 {
    static_assert(C::template present<n>(),
                  "brio Usart: this device has no such USART instance (the family's "
                  "device header declares no base address for it)");

    UsartV4() = delete;

    /// The registers' fields, by the manual's names (st/regs/usart_v4.hpp).
    using Cr1 = UsartV4Regs::Cr1;
    using Cr2 = UsartV4Regs::Cr2;
    using Cr3 = UsartV4Regs::Cr3;
    using Gtpr = UsartV4Regs::Gtpr;
    using Rtor = UsartV4Regs::Rtor;
    using Presc = UsartV4Regs::Presc;

    /// The family's facts, for the task above this resource.
    using Chip = C;
    static constexpr UsartV4Features features = C::template features<n>();

    static constexpr uint8_t index = n;
    /// The kind a DMA claim names this instance's requests by
    /// (util/dma_owner.hpp): USARTn's transmit is DmaOwner<usart, n, tx>.
    static constexpr DmaPeriph dma_periph = DmaPeriph::usart;
    static constexpr bool has_clock_select = features.clock_select;

    /// The implementation table's class.
    static constexpr bool is_full = features.full;
    /// The rows of the table each verb below refuses on. On the STM32G0
    /// every one of them but synchronous mode is the full class's; on the
    /// STM32G4 and the STM32H5 a basic instance has all of them but synchronous and
    /// smartcard - which is why none of them is another reading of
    /// `is_full`.
    static constexpr bool has_prescaler = features.prescaler;
    static constexpr bool has_fifo_mode = features.fifo;
    /// Synchronous mode is the one row of the STM32G0's table that breaks
    /// the full/basic reading: "Synchronous mode (Master/Slave) X X -"
    /// gives it to the full and the basic column and denies it to the LP
    /// one; 33.8.3's note on CR2.CLKEN says the same the other way round
    /// ("if neither synchronous mode nor smartcard mode is supported, this
    /// bit is reserved").
    static constexpr bool has_synchronous_mode = features.synchronous;
    static constexpr bool has_receiver_timeout = features.receiver_timeout;
    /// 33.8.3's note on CR2.LBDL: the bit is reserved where the mode is
    /// absent.
    static constexpr bool has_lin_mode = features.lin;
    static constexpr bool has_smartcard_mode = features.smartcard;
    static constexpr bool has_irda_mode = features.irda;
    static constexpr bool has_auto_baud_mode = features.auto_baud;
    /// FIFO depth in characters: eight each way where the instance has the
    /// FIFO ("Tx/Rx FIFO size 8", RM0444 table 184, RM0440 table 370,
    /// RM0481 table 625), and otherwise the single data register, a depth
    /// of 1.
    static constexpr uint8_t fifo_depth = has_fifo_mode ? uint8_t{8} : uint8_t{1};
    /// The EXTI line the wake-up raises, 0xFF where there is no wake.
    static constexpr uint8_t exti_line = features.exti_line;
    /// LPUART-ness, so a shared task can branch on the arithmetic.
    static constexpr bool is_lpuart = false;
    static constexpr bool has_oversampling8 = true;

    static auto& regs() { return C::template regs<n>(); }
    static constexpr typename C::Irq irq() { return C::template irq<n>(); }

    /// The bus clock of the block, gated in the family's RCC. Dead
    /// registers without it.
    static void bus_clock(bool on) { C::template bus_clock<n>(on); }

    /// The kernel clock (the family's multiplexer field for USARTn) where
    /// the instance has the multiplexer; an instance without one runs on
    /// its bus clock and this verb answers whether the request is that
    /// one thing.
    /// False, and nothing written, for a code the family does not offer.
    static bool kernel_clock(typename C::KernelClock c) {
        if constexpr (has_clock_select) {
            return C::template select_kernel_clock<n>(c);
        } else {
            return c == C::KernelClock::pclk;
        }
    }
    /// What the multiplexer holds now. Always pclk where there is none.
    static typename C::KernelClock kernel_clock() {
        if constexpr (has_clock_select) {
            return C::template kernel_clock<n>();
        } else {
            return C::KernelClock::pclk;
        }
    }

    /// CR1.UE: whether the instance is on, and switching it. enable(false)
    /// is what the configuring verbs below need first; a read-modify-write
    /// with no guard, a main-context verb.
    static bool enabled() { return (regs().CR1 & Cr1::ue) != 0u; }
    static void enable(bool on) {
        regs().CR1 = on ? (regs().CR1 | Cr1::ue) : (regs().CR1 & ~Cr1::ue);
    }

    /// The whole frame + baud configuration, written with UE clear and
    /// the receiver/transmitter enables set for the moment UE rises.
    /// Refused (false, nothing written) while the instance is enabled.
    static bool configure(const UartFormat& f, uint16_t brr) {
        if (enabled() || !uart_format_valid(f)) {
            return false;
        }
        auto& r = regs();
        uint32_t cr1 = Cr1::te | Cr1::re;
        switch (f.bits) {
            case UartBits::seven: cr1 |= Cr1::m1; break;
            case UartBits::nine: cr1 |= Cr1::m0; break;
            default: break;
        }
        if (f.parity != UartParity::none) {
            cr1 |= Cr1::pce;
            if (f.parity == UartParity::odd) {
                cr1 |= Cr1::ps;
            }
        }
        r.CR1 = cr1;                                          // OVER8 = 0, FIFOEN = 0
        r.CR2 = f.stop_bits == 2 ? Cr2::stop.of(2u) : 0u;     // 10 = 2 stop bits
        r.CR3 = 0;
        r.PRESC = 0;
        r.BRR = brr;
        return true;
    }

    /// CR2.STOP written on its own, for the two codes UartFormat cannot
    /// name (0.5 and 1.5 - smartcard's). Enable-protected.
    static bool stop_bits(UartStop s) {
        if (enabled()) {
            return false;
        }
        regs().CR2 = (regs().CR2 & ~Cr2::stop) |
                     Cr2::stop.of(static_cast<uint32_t>(s));
        return true;
    }

    /// BRR as it stands, and a raw write of it. set_brr() checks nothing:
    /// BRR is UE-protected, and clearing UE around the write is the
    /// caller's (the task's commit() and set_baud() do).
    static uint16_t brr() { return static_cast<uint16_t>(regs().BRR); }
    static void set_brr(uint16_t v) { regs().BRR = v; }

    /// BRR for this peripheral's own arithmetic - what a shared task
    /// asks instead of knowing which of the two baud generators it is
    /// driving (LpuartV4 in st/lpuart_v4.hpp answers the same question
    /// its way).
    [[gnu::always_inline]] static constexpr std::optional<uint16_t> brr_for(uint32_t ker_hz, uint32_t baud) {
        return usart_brr(ker_hz, baud);
    }
    [[gnu::always_inline]] static constexpr std::optional<uint16_t> brr_for_over8(uint32_t ker_hz,
                                                           uint32_t baud) {
        return usart_brr_over8(ker_hz, baud);
    }
    [[gnu::always_inline]] static constexpr uint32_t baud_for(uint32_t ker_hz, uint16_t reg) {
        return usart_actual_baud(ker_hz, reg);
    }
    [[gnu::always_inline]] static constexpr uint32_t baud_for_over8(uint32_t ker_hz, uint16_t reg) {
        return usart_actual_baud_over8(ker_hz, reg);
    }
    [[gnu::always_inline]] static constexpr uint32_t min_hz_for(uint32_t baud) { return usart_min_hz(baud); }
    [[gnu::always_inline]] static constexpr uint32_t min_hz_for_over8(uint32_t baud) {
        return usart_min_hz_over8(baud);
    }

    // ---- CR1's own fields, all enable-protected ---------------------------------

    /// CR1.OVER8 (33.5.7): eight samples a bit instead of sixteen, which
    /// halves the minimum divisor - and the tolerance with it (tables
    /// 188/189). BRR must be RE-COMPUTED when this moves: the register's
    /// meaning changes, not just its value.
    static bool oversampling(bool over8) {
        if (enabled()) {
            return false;
        }
        regs().CR1 = over8 ? (regs().CR1 | Cr1::over8)
                           : (regs().CR1 & ~Cr1::over8);
        return true;
    }
    static bool oversampling() { return (regs().CR1 & Cr1::over8) != 0u; }

    /// CR1.FIFOEN (33.5.4). Refused on a BASIC instance, where the bit
    /// is Reserved - and where writing it reads back clear anyway,
    /// which is measured. And turning it ON is refused in LIN or IrDA
    /// mode: 33.8.1's note on the bit, "it must not be enabled in IrDA
    /// and LIN modes" (lin() and irda() refuse the other order).
    static bool fifo(bool on) {
        if (enabled() || !has_fifo_mode) {
            return false;
        }
        if (on && ((regs().CR2 & Cr2::linen) != 0u ||
                   (regs().CR3 & Cr3::iren) != 0u)) {
            return false;
        }
        regs().CR1 = on ? (regs().CR1 | Cr1::fifoen)
                        : (regs().CR1 & ~Cr1::fifoen);
        return true;
    }
    static bool fifo() { return (regs().CR1 & Cr1::fifoen) != 0u; }

    /// CR3.RXFTCFG / TXFTCFG. `none` leaves that side's code alone.
    static bool fifo_thresholds(UartFifoThreshold rx, UartFifoThreshold tx) {
        if (enabled() || !has_fifo_mode ||
            !uart_fifo_threshold_valid(rx) || !uart_fifo_threshold_valid(tx)) {
            return false;
        }
        uint32_t cr3 = regs().CR3;
        if (rx != UartFifoThreshold::none) {
            cr3 = (cr3 & ~Cr3::rxftcfg) |
                  Cr3::rxftcfg.of(static_cast<uint32_t>(rx));
        }
        if (tx != UartFifoThreshold::none) {
            cr3 = (cr3 & ~Cr3::txftcfg) |
                  Cr3::txftcfg.of(static_cast<uint32_t>(tx));
        }
        regs().CR3 = cr3;
        return true;
    }

    /// CR1.MME/WAKE/ADDM7 + CR2.ADD (33.5.10). ADD is SHARED with the
    /// character match of 33.5.11 - the same eight bits mean the mute
    /// address here and the matched character there - so a program
    /// cannot have both at two different values, and this driver does
    /// not pretend it can.
    static bool mute_mode(const MuteConfig& c) {
        if (enabled()) {
            return false;
        }
        uint32_t cr1 = regs().CR1 | Cr1::mme;
        cr1 = c.wake == MuteWake::address_mark ? (cr1 | Cr1::wake)
                                               : (cr1 & ~Cr1::wake);
        regs().CR1 = cr1;
        uint32_t cr2 = regs().CR2 & ~(Cr2::add | Cr2::addm7);
        if (c.address_7bit) {
            cr2 |= Cr2::addm7;
        }
        regs().CR2 = cr2 | Cr2::add.of(static_cast<uint32_t>(c.address));
        return true;
    }
    static bool mute_mode_off() {
        if (enabled()) {
            return false;
        }
        regs().CR1 = regs().CR1 & ~Cr1::mme;
        return true;
    }
    static bool muted() { return (regs().ISR & UsartFlag::rwu) != 0u; }

    /// The character-match half of the SAME CR2.ADD field (33.5.11's
    /// Modbus/ASCII: put LF there and CMF marks the end of a block). The
    /// full eight bits are compared when mute mode is not running.
    static bool character_match(uint8_t ch) {
        if (enabled()) {
            return false;
        }
        regs().CR2 = (regs().CR2 & ~Cr2::add) |
                     Cr2::add.of(static_cast<uint32_t>(ch));
        return true;
    }

    /// CR1.DEAT/DEDT + CR3.DEM/DEP (33.5.20). The DE signal comes out on
    /// the RTS pad, so the caller hands that pad to the peripheral.
    static bool driver_enable(const DriverEnableConfig& c) {
        if (enabled() || !driver_enable_valid(c)) {
            return false;
        }
        regs().CR1 = (regs().CR1 & ~(Cr1::deat | Cr1::dedt)) |
                     Cr1::deat.of(static_cast<uint32_t>(c.assertion)) |
                     Cr1::dedt.of(static_cast<uint32_t>(c.deassertion));
        uint32_t cr3 = regs().CR3 | Cr3::dem;
        cr3 = c.active_low ? (cr3 | Cr3::dep) : (cr3 & ~Cr3::dep);
        regs().CR3 = cr3;
        return true;
    }
    static bool driver_enable_off() {
        if (enabled()) {
            return false;
        }
        regs().CR3 = regs().CR3 & ~Cr3::dem;
        return true;
    }

    // ---- CR2's own fields --------------------------------------------------------

    /// CR2.SWAP: TX and RX exchange PADS (not signals) - a crossed cable
    /// undone in the chip.
    static bool swap(bool on) {
        if (enabled()) {
            return false;
        }
        regs().CR2 = on ? (regs().CR2 | Cr2::swap) : (regs().CR2 & ~Cr2::swap);
        return true;
    }
    static bool swap() { return (regs().CR2 & Cr2::swap) != 0u; }

    /// CR2.TXINV/RXINV/DATAINV. The first two invert the LINE's idle and
    /// active levels; the third inverts the DATA (and, 33.5.17 says, the
    /// parity bit with it) - which is the smartcard inverse convention's
    /// other half.
    static bool invert(bool tx, bool rx, bool data) {
        if (enabled()) {
            return false;
        }
        uint32_t cr2 = regs().CR2 &
                       ~(Cr2::txinv | Cr2::rxinv | Cr2::datainv);
        if (tx) { cr2 |= Cr2::txinv; }
        if (rx) { cr2 |= Cr2::rxinv; }
        if (data) { cr2 |= Cr2::datainv; }
        regs().CR2 = cr2;
        return true;
    }

    /// CR2.MSBFIRST: the data bits go out most significant first.
    static bool msb_first(bool on) {
        if (enabled()) {
            return false;
        }
        regs().CR2 = on ? (regs().CR2 | Cr2::msbfirst)
                        : (regs().CR2 & ~Cr2::msbfirst);
        return true;
    }

    /// LIN mode (33.5.13). 8-bit words only, and the company the chapter
    /// forbids is REFUSED here rather than written: STOP must be 00 and
    /// CLKEN, SCEN, HDSEL and IREN clear. OVER8 too - equation 2 of
    /// 33.5.7 gives LIN, smartcard and IrDA the OVER8 = 0 formula alone.
    /// And FIFOEN, which 33.8.1 forbids in LIN mode - a Uart leaves it
    /// set by default on a FULL instance, so the order matters here.
    static bool lin(const LinConfig& c) {
        if (enabled() || !has_lin_mode) {
            return false;
        }
        const uint32_t cr1 = regs().CR1;
        const uint32_t cr2 = regs().CR2;
        const uint32_t cr3 = regs().CR3;
        if ((cr1 & (Cr1::m0 | Cr1::m1 | Cr1::over8 | Cr1::fifoen)) != 0u ||
            (cr2 & (Cr2::stop | Cr2::clken)) != 0u ||
            (cr3 & (Cr3::scen | Cr3::hdsel | Cr3::iren)) != 0u) {
            return false;
        }
        uint32_t v = cr2 | Cr2::linen;
        v = c.break_11bit ? (v | Cr2::lbdl) : (v & ~Cr2::lbdl);
        v = c.break_interrupt ? (v | Cr2::lbdie) : (v & ~Cr2::lbdie);
        regs().CR2 = v;
        return true;
    }
    static bool lin_off() {
        if (enabled()) {
            return false;
        }
        regs().CR2 = regs().CR2 & ~(Cr2::linen | Cr2::lbdie);
        return true;
    }

    /// Synchronous master (33.5.14): CLKEN + CPOL/CPHA/LBCL. The same
    /// exclusions as LIN's, the other way round.
    static bool synchronous(const SyncConfig& c) {
        if (enabled() || !has_synchronous_mode) {
            return false;
        }
        const uint32_t cr2 = regs().CR2;
        const uint32_t cr3 = regs().CR3;
        if ((cr2 & Cr2::linen) != 0u ||
            (cr3 & (Cr3::scen | Cr3::hdsel | Cr3::iren)) != 0u) {
            return false;
        }
        uint32_t v = cr2 | Cr2::clken;
        v = c.clock_idle_high ? (v | Cr2::cpol) : (v & ~Cr2::cpol);
        v = c.sample_second_edge ? (v | Cr2::cpha) : (v & ~Cr2::cpha);
        v = c.last_bit_clock ? (v | Cr2::lbcl) : (v & ~Cr2::lbcl);
        regs().CR2 = v;
        return true;
    }
    static bool synchronous_off() {
        if (enabled()) {
            return false;
        }
        regs().CR2 = regs().CR2 & ~Cr2::clken;
        return true;
    }

    /// CR2.RTOEN + RTOR.RTO (33.5.16): RTOF after `bits` bit times of
    /// silence on the receive line. Two verbs: RTOR may be written on the
    /// fly (33.8.7), and its verb takes a value at any time; the enable is
    /// this driver's to refuse while UE is set, a setup verb like the
    /// others of CR2 - 33.8.3 asks no such thing of RTOEN.
    static bool receiver_timeout_enable(bool on) {
        if (enabled() || !has_receiver_timeout) {
            return false;
        }
        regs().CR2 = on ? (regs().CR2 | Cr2::rtoen)
                        : (regs().CR2 & ~Cr2::rtoen);
        return true;
    }
    static bool receiver_timeout(uint32_t bits) {
        if (!has_receiver_timeout || bits > 0x00FF'FFFFu) {
            return false;
        }
        regs().RTOR = (regs().RTOR & ~Rtor::rto) | bits;
        return true;
    }
    static uint32_t receiver_timeout() { return regs().RTOR & Rtor::rto; }

    /// RTOR.BLEN (33.5.17's T = 1 block mode): EOBF after BLEN + 4
    /// characters.
    static bool block_length(uint8_t blen) {
        if (!has_receiver_timeout) {
            return false;
        }
        regs().RTOR = (regs().RTOR & ~Rtor::blen) |
                      Rtor::blen.of(static_cast<uint32_t>(blen));
        return true;
    }

    /// CR2.ABREN + ABRMODE (33.5.9). BRR MUST ALREADY HOLD A NON-ZERO
    /// value - the chapter says so and the unit measures against it - so
    /// this refuses on a zero BRR rather than arming a detector that
    /// cannot converge.
    static bool auto_baud(AutoBaudMode m) {
        if (enabled() || !has_auto_baud_mode || m == AutoBaudMode::off) {
            return false;
        }
        if ((regs().BRR & 0xFFFFu) == 0u) {
            return false;
        }
        regs().CR2 = (regs().CR2 & ~Cr2::abrmod) | Cr2::abren |
                     Cr2::abrmod.of(static_cast<uint32_t>(m));
        return true;
    }
    /// REFUSES with UE set - which is CR2's own protection, and ALSO the
    /// structural answer to ES0418 2.12.4 (the STM32G071's; no twin in the
    /// STM32G0B1's ES0548) and ES0565 2.16.4 (the STM32H562's, the same
    /// text): clearing ABREN DURING a reception corrupts
    /// the data being received. This driver has no path to that write -
    /// the instance is disabled first, and a disabled receiver is not
    /// receiving - so the erratum has nothing to act on.
    static bool auto_baud_off() {
        if (enabled()) {
            return false;
        }
        regs().CR2 = regs().CR2 & ~(Cr2::abren | Cr2::abrmod);
        return true;
    }
    /// 33.5.9: a new detection is launched by RESETTING ABRF - and the
    /// way to reset it is to write a ONE to RQR.ABRRQ, which clears
    /// ABRF and ABRE together and starts a fresh measurement (33.8.8).
    /// RQR is a write-only strobe register and not the ICR, so this is
    /// the one flag of the chapter that is cleared from somewhere else.
    static void auto_baud_restart() { regs().RQR = UsartV4Regs::Rqr::abrrq; }

    // ---- CR3's own fields ---------------------------------------------------------

    /// CR3.HDSEL (33.5.15): TX and RX internally connected, the RX pin
    /// unused, the TX pin RELEASED whenever nothing is transmitted. The
    /// pad must be alternate-function OPEN DRAIN with a pull-up - the
    /// task does that when the option is set, and a caller driving the
    /// resource by hand owes it.
    static bool half_duplex(bool on) {
        if (enabled()) {
            return false;
        }
        if (on) {
            const uint32_t cr2 = regs().CR2;
            const uint32_t cr3 = regs().CR3;
            if ((cr2 & (Cr2::linen | Cr2::clken)) != 0u ||
                (cr3 & (Cr3::scen | Cr3::iren)) != 0u) {
                return false;
            }
            regs().CR3 = cr3 | Cr3::hdsel;
        } else {
            regs().CR3 = regs().CR3 & ~Cr3::hdsel;
        }
        return true;
    }
    static bool half_duplex() { return (regs().CR3 & Cr3::hdsel) != 0u; }

    /// CR3.ONEBIT (33.5.8): one sample a bit instead of the majority of
    /// three. It buys tolerance (tables 188/189) and LOSES the noise
    /// flag, which is a majority-vote disagreement and nothing else - on
    /// the STM32H5's revision X not quite: ES0565 2.16.5, NE still rises on
    /// noise in the start bit, no workaround.
    static bool one_bit_sampling(bool on) {
        if (enabled()) {
            return false;
        }
        regs().CR3 = on ? (regs().CR3 | Cr3::onebit)
                        : (regs().CR3 & ~Cr3::onebit);
        return true;
    }

    /// CR3.OVRDIS: the receiver stops reporting overruns AND STOPS
    /// KEEPING THE OLD BYTE - a new character overwrites RDR instead of
    /// being dropped. It is not "no more errors", it is "lose the old
    /// one silently instead of the new one loudly".
    static bool overrun_disable(bool on) {
        if (enabled()) {
            return false;
        }
        regs().CR3 = on ? (regs().CR3 | Cr3::ovrdis)
                        : (regs().CR3 & ~Cr3::ovrdis);
        return true;
    }

    /// CR3.RTSE/CTSE (33.5.20). RTS is an OUTPUT the receiver asserts
    /// when it cannot take more; CTS is an INPUT the transmitter obeys
    /// between frames. Both ride pads the caller hands over.
    static bool flow_control(bool rts, bool cts) {
        if (enabled()) {
            return false;
        }
        uint32_t cr3 = regs().CR3 & ~(Cr3::rtse | Cr3::ctse);
        if (rts) { cr3 |= Cr3::rtse; }
        if (cts) { cr3 |= Cr3::ctse; }
        regs().CR3 = cr3;
        return true;
    }

    /// Smartcard mode (33.5.17): SCEN, NACK, SCARCNT, the guard time and
    /// the CK prescaler. STOP is set to 1.5 (or 0.5 for a receive-only
    /// arrangement) here, because the standard has no other legal value.
    static bool smartcard(const SmartcardConfig& c) {
        if (enabled() || !has_smartcard_mode || !smartcard_valid(c)) {
            return false;
        }
        const uint32_t cr2 = regs().CR2;
        if ((cr2 & Cr2::linen) != 0u ||
            (regs().CR3 & (Cr3::hdsel | Cr3::iren)) != 0u) {
            return false;
        }
        // 33.8.3's order, which it asks for so that the card's clock is
        // provided correctly: SCEN, then GTPR, then CLKEN, then UE.
        const uint32_t v = (cr2 & ~(Cr2::stop | Cr2::clken)) |
                           Cr2::stop.of(static_cast<uint32_t>(c.receive_half_stop ? UartStop::half : UartStop::one_and_half));
        regs().CR2 = v;
        uint32_t cr3 = (regs().CR3 & ~Cr3::scarcnt) | Cr3::scen |
                       Cr3::scarcnt.of(static_cast<uint32_t>(c.retries));
        cr3 = c.nack ? (cr3 | Cr3::nack) : (cr3 & ~Cr3::nack);
        regs().CR3 = cr3;
        regs().GTPR = Gtpr::gt.of(static_cast<uint32_t>(c.guard_time)) |
                      static_cast<uint32_t>(c.clock_prescaler);
        if (c.clock_output) {
            regs().CR2 = v | Cr2::clken;
        }
        (void)block_length(c.block_length);
        return true;
    }
    static bool smartcard_off() {
        if (enabled()) {
            return false;
        }
        regs().CR3 = regs().CR3 & ~(Cr3::scen | Cr3::nack | Cr3::scarcnt);
        regs().CR2 = regs().CR2 & ~(Cr2::stop | Cr2::clken);
        regs().GTPR = 0;
        return true;
    }
    /// 33.8.4: SCARCNT may be written to ZERO with the USART enabled -
    /// the one documented escape from the enable rule in this register -
    /// and its purpose is to STOP a retransmission in progress.
    static void stop_retries() { regs().CR3 = regs().CR3 & ~Cr3::scarcnt; }

    /// IrDA (33.5.18): IREN + IRLP + the GTPR.PSC divisor, which is both
    /// the low-power baud divisor and the receive glitch filter. Stop
    /// bits must be 1 and LINEN/CLKEN/SCEN/HDSEL clear - refused, not
    /// written over - and FIFOEN clear, 33.8.1's note on that bit.
    static bool irda(const IrdaConfig& c) {
        if (enabled() || !has_irda_mode || !irda_valid(c)) {
            return false;
        }
        const uint32_t cr2 = regs().CR2;
        if ((regs().CR1 & Cr1::fifoen) != 0u ||
            (cr2 & (Cr2::linen | Cr2::stop | Cr2::clken)) != 0u ||
            (regs().CR3 & (Cr3::scen | Cr3::hdsel)) != 0u) {
            return false;
        }
        regs().GTPR = (regs().GTPR & Gtpr::gt) | static_cast<uint32_t>(c.prescaler);
        uint32_t cr3 = regs().CR3 | Cr3::iren;
        cr3 = c.low_power ? (cr3 | Cr3::irlp) : (cr3 & ~Cr3::irlp);
        regs().CR3 = cr3;
        return true;
    }
    static bool irda_off() {
        if (enabled()) {
            return false;
        }
        regs().CR3 = regs().CR3 & ~(Cr3::iren | Cr3::irlp);
        return true;
    }

    /// CR1.UESM + CR3.WUS/WUFIE (33.5.21) and the EXTI line that carries
    /// the wake out of the peripheral. The obligations this verb CANNOT
    /// enforce, and which the caller owes: no transfer ongoing when Stop
    /// is entered, REACK checked after the enable, DMA reception
    /// disabled first, and a kernel clock that survives Stop (the family's
    /// table says which: HSI16 or LSE on the STM32G0, since PCLK and SYSCLK
    /// do not).
    ///
    /// AND ONE MORE THE CALLER OWES BECAUSE WUF IS A LEVEL: with WUFIE
    /// set, a handler that does not clear WUF re-enters for ever - the
    /// ORE storm one flag along. The task's isr() clears it when the
    /// option is named; a program arming the wake through the RESOURCE,
    /// under a task not compiled for it, must clear WUF itself. Measured
    /// the hard way on the STM32G0's bench, by halt-and-dump.
    ///
    /// On the STM32G0, ES0548 2.2.4 applies here and nowhere this driver
    /// can help: with
    /// HSIDIV != 0 the wake does not happen at all on an HSI16 kernel
    /// (measured, from the host and from a far chip), and RCC_CR.HSIKERON
    /// does not rescue it - a kernel on the LSE does (measured: woken on
    /// a divided HSI, every frame whole).
    static bool wake_from_stop(UsartWakeSource s) {
        if (enabled() || exti_line == 0xFF) {
            return false;
        }
        if (s == UsartWakeSource::none) {
            regs().CR1 = regs().CR1 & ~Cr1::uesm;
            regs().CR3 = regs().CR3 & ~(Cr3::wus | Cr3::wufie);
            return true;
        }
        regs().CR1 = regs().CR1 | Cr1::uesm;
        regs().CR3 = (regs().CR3 & ~Cr3::wus) | Cr3::wufie |
                     Cr3::wus.of(static_cast<uint32_t>(s));
        return true;
    }
    /// The EXTI mask bit the wake needs to reach the NVIC. The line is
    /// direct (RM0444 table 65, RM0481 table 157): no sense to choose and
    /// no pending bit of the EXTI's own - WUF is the pending state.
    static bool wake_line(bool on) {
        if constexpr (exti_line == 0xFF) {
            return false;
        } else {
            return C::wake_line(exti_line, on);
        }
    }

    /// The PRESC prescaler (33.8.14). A Reserved code is REFUSED, not
    /// written: the chapter's own note says the silicon turns one into
    /// 1011 (divide by 256), which is a rate no caller asked for.
    static bool prescaler(UsartPrescaler p) {
        if (enabled() || !has_prescaler || !usart_prescaler_valid(p)) {
            return false;
        }
        regs().PRESC = static_cast<uint32_t>(p);
        return true;
    }
    static UsartPrescaler prescaler() {
        return static_cast<UsartPrescaler>(regs().PRESC & Presc::prescaler);
    }

    /// GTPR, raw - the guard time and the prescaler share one register
    /// and mean different things per mode (smartcard vs IrDA).
    static bool guard_time(uint8_t gt) {
        if (enabled()) {
            return false;
        }
        regs().GTPR = (regs().GTPR & ~Gtpr::gt) |
                      Gtpr::gt.of(static_cast<uint32_t>(gt));
        return true;
    }

    // ---- requests, data, flags ----------------------------------------------------

    /// USART_RQR (33.8.8): a write-only strobe, legal while enabled -
    /// which is the whole point of the register.
    static void request(UsartRequest r) { regs().RQR = static_cast<uint32_t>(r); }
    /// 33.5.13: with LINEN set, SBKRQ sends 13 zero bits and then two
    /// ones; without it, one break character of the frame's own length.
    static void send_break() { request(UsartRequest::send_break); }

    /// The flag and data registers as they are, from any context: status()
    /// is one ISR load and flag() its test against a UsartFlag mask;
    /// clear_flags() writes a UsartClear mask into ICR; read_data() takes
    /// the character at the FIFO's head (or frees RDR, without the FIFO);
    /// write_data() stores into TDR with no check that there is room -
    /// TXE, or TXFNF in FIFO mode, is the caller's to look at first.
    static uint32_t status() { return regs().ISR; }
    static bool flag(uint32_t mask) { return (regs().ISR & mask) != 0u; }
    static void clear_flags(uint32_t icr_mask) { regs().ICR = icr_mask; }
    static uint8_t read_data() { return static_cast<uint8_t>(regs().RDR); }
    /// The full 9-bit datum, for a frame that carries one.
    static uint16_t read_word() { return static_cast<uint16_t>(regs().RDR & 0x1FFu); }
    static void write_data(uint8_t b) { regs().TDR = b; }
    static void write_word(uint16_t v) { regs().TDR = v & 0x1FFu; }

    /// Where a DMA channel reads from and writes to. Two registers, not
    /// one: a receive engine points at RDR and a transmit engine at TDR,
    /// and neither can be mistaken for the other.
    static volatile void* tx_data_address() { return &regs().TDR; }
    static volatile void* rx_data_address() { return &regs().RDR; }

    /**
     * CR3.DMAT / CR3.DMAR (33.8.4): whether the peripheral raises a DMA
     * request for the condition, instead of - or as well as - the
     * interrupt. With the bit set, TXE (or RXNE) drives the request line
     * and the channel clears the condition by writing (or reading) the
     * data register, so the matching interrupt must not also be armed:
     * both would serve the same byte.
     *
     * Not UE-protected: 33.8.4 gives the "only when UE = 0" clause bit by
     * bit, and DMAT and DMAR carry none, so either is written with the
     * instance running. Not part of configure() all the same - an engine
     * turns its bit on once the frame is settled, and an application
     * without one never touches them. CR3 is read-modify-written here
     * and by the receive engine's vector (rx_request_restart()), hence the
     * guard: interrupts masked for the read-modify-write
     * (the family's Guard), from any context.
     */
    static void dma_transmit(bool on) {
        typename C::Guard guard;
        regs().CR3 = on ? (regs().CR3 | Cr3::dmat) : (regs().CR3 & ~Cr3::dmat);
    }
    static void dma_receive(bool on) {
        typename C::Guard guard;
        regs().CR3 = on ? (regs().CR3 | Cr3::dmar) : (regs().CR3 & ~Cr3::dmar);
    }

    /**
     * DMAR dropped and raised again: the receive request presented anew.
     * The cure for the STM32G0's FIFO wedge (docs/stm32g0/usart.md, "The
     * receive FIFO under a starved channel"): after a starvation of a
     * little over a character time, a receive FIFO holding entries can
     * keep its request standing while the channel takes no further one,
     * and nothing but the request seen to fall restarts it - its DMAMUX
     * routed away and back does the same, a cleared flag or a new
     * character does not. Legal with UE set (33.8.4, above); the
     * bracketed read and two stores, under a guard because CR3 is shared
     * with the main context's verbs.
     */
    static void rx_request_restart() {
        typename C::Guard guard;
        const uint32_t cr3 = regs().CR3;
        regs().CR3 = cr3 & ~Cr3::dmar;
        regs().CR3 = cr3;
    }

    /// The request lines this instance publishes on the family's DMA
    /// (on the STM32G0 the DMAMUX rows of RM0444 table 55, which no device
    /// header spells): a fabric driver owns the fabric and takes a plain
    /// request id, so the numbers are the family's and the peripheral's,
    /// never the DMA driver's.
    static constexpr uint8_t dma_rx_request() {
        return C::template dma_rx_request<n>();
    }
    static constexpr uint8_t dma_tx_request() {
        return C::template dma_tx_request<n>();
    }

    // ---- interrupt enables ---------------------------------------------------------
    //
    // Each masks interrupts for its read-modify-write (the family's Guard):
    // CR1 and CR3 are written by the handler too. Callable from any
    // context, with the instance enabled or not; none waits.

    static void rxne_interrupt(bool on) {
        typename C::Guard guard;   // CR1 is read-modify-write and shared with the handler
        regs().CR1 = on ? (regs().CR1 | Cr1::rxneie)
                        : (regs().CR1 & ~Cr1::rxneie);
    }
    static void txe_interrupt(bool on) {
        typename C::Guard guard;
        regs().CR1 = on ? (regs().CR1 | Cr1::txeie)
                        : (regs().CR1 & ~Cr1::txeie);
    }
    static bool txe_interrupt() { return (regs().CR1 & Cr1::txeie) != 0u; }

    /// Any set of the CR1 interrupt enables at once (UsartInterrupt).
    static void interrupts(uint32_t cr1_mask, bool on) {
        typename C::Guard guard;
        regs().CR1 = on ? (regs().CR1 | cr1_mask) : (regs().CR1 & ~cr1_mask);
    }
    static uint32_t interrupts() { return regs().CR1; }

    /// CR3's four: the error interrupt (EIE - FE/ORE/NE while DMA
    /// reception is on), CTS, and the two FIFO thresholds.
    static void error_interrupt(bool on) {
        typename C::Guard guard;
        regs().CR3 = on ? (regs().CR3 | Cr3::eie) : (regs().CR3 & ~Cr3::eie);
    }
    static void cts_interrupt(bool on) {
        typename C::Guard guard;
        regs().CR3 = on ? (regs().CR3 | Cr3::ctsie) : (regs().CR3 & ~Cr3::ctsie);
    }
    static void rx_threshold_interrupt(bool on) {
        typename C::Guard guard;
        regs().CR3 = on ? (regs().CR3 | Cr3::rxftie) : (regs().CR3 & ~Cr3::rxftie);
    }
    /// EIE and RXFTIE in one store: the receive engine's watch, taken down
    /// and brought back whole over a channel that does not move.
    static void rx_watch_interrupts(bool on) {
        typename C::Guard guard;
        constexpr uint32_t watch = Cr3::eie | Cr3::rxftie;
        regs().CR3 = on ? (regs().CR3 | watch) : (regs().CR3 & ~watch);
    }
    static void tx_threshold_interrupt(bool on) {
        typename C::Guard guard;
        regs().CR3 = on ? (regs().CR3 | Cr3::txftie) : (regs().CR3 & ~Cr3::txftie);
    }

    /// Software reset of the block through the family's RCC: every
    /// register back to its reset value. A setup verb; the task's init()
    /// and release() both call it.
    static void reset() { C::template reset<n>(); }

};

// ---- the task -----------------------------------------------------------------

/*
 * The two optional engine slots default to the family's empty tag
 * (`Chip::NoEngine`): an image whose transports all take it carries no
 * DMA code at all, and a transport reaches a present engine only through
 * the published names UsartV4TxEngine and UsartV4RxEngine list - so this
 * file never names a family's DMA controller.
 */

/**
 * UartOptions::fifo - CR1.FIFOEN as the task's option, in three states:
 * stated on (`.fifo = true`, refused at compile time on an instance with
 * no FIFO), stated off (`.fifo = false`), and unstated, the default, in
 * which the task decides from the instance (UsartV4Uart::fifo_mode says
 * how). A bool cannot tell "off" from "not said", and std::optional<bool>
 * is not a structural type, which a template argument must be - so this
 * is a struct a bool converts to implicitly, on purpose: every program
 * that wrote `.fifo = true` or `.fifo = false` still means what it meant.
 */
struct UartFifo {
    bool stated = false;
    bool on = false;
    constexpr UartFifo() = default;
    constexpr UartFifo(bool v) : stated(true), on(v) {}
};

/**
 * Everything the chapter offers a byte transport, as one constexpr
 * struct the task takes as its options template argument, after the two
 * engine slots - and every member of it is `if constexpr`-ed below, so a
 * feature nobody names costs nothing. A program states it once, as a
 * constexpr value, and names it in the Uart's template arguments.
 *
 * The default is not the one-register shape: with `fifo` unstated the
 * task turns the FIFO on wherever the instance has one and paces the
 * transmitter on the FIFO running empty, one interrupt refilling eight
 * characters, because that is the better transport on the silicon it
 * was measured on (the STM32G0: docs/stm32g0/usart.md has the numbers).
 * A program that wants one character per interrupt says `.fifo = false`.
 *
 * `C` is the family's part of the table, the one its USARTs and its
 * LPUARTs share (its clock codes, pads and DMA levels), so one options
 * value serves either; a family gives the type the name UartOptions.
 *
 * Why an options struct and not ten template parameters: the surface of
 * Uart is a shared one (util/line_reader.hpp and print() compile
 * against every target's), so its parameter list cannot grow a
 * target-specific tail. One trailing non-type template parameter with a
 * default is the whole change, and a caller who names nothing sees
 * nothing.
 */
template <typename C>
struct UsartV4Options {
    /// The family's kernel-clock multiplexer: which clock feeds the baud
    /// generator. A kernel clock that does not follow the program's clock
    /// (HSI16 or LSE on the STM32G0) does not move with it, so commit()
    /// rewrites nothing for one - which is the point of having one.
    typename C::KernelClock kernel_clock = C::KernelClock::pclk;
    UsartPrescaler prescaler = UsartPrescaler::div1;
    bool over8 = false;

    /// FIFO mode (33.5.4): unstated, the task decides (UartFifo above,
    /// UsartV4Uart::fifo_mode). The thresholds are written when the FIFO is
    /// on and they are not `none`.
    ///
    /// The transmitter rides TXFT, by default at code 101, "TXFIFO
    /// becomes empty" (33.8.4): the flag rises as the shift register
    /// takes the last entry, so the handler refills all eight places
    /// while that character still has a whole frame to go - one
    /// interrupt per eight characters, and no gap on the wire unless the
    /// handler is a frame late. A code below 101 trades interrupts for
    /// slack against a late handler; `none` rides TXFNF, which under a
    /// long print tops the FIFO up one character an entry - measured
    /// (docs/stm32g0/usart.md) dearer per character than the FIFO left off. A transmit threshold
    /// never leaves a tail behind: the FIFO drains on its own, so the
    /// condition always comes.
    ///
    /// The receiver rides RXFT, by default at code 010, half the FIFO
    /// (33.8.4): one entry drains four characters or more, and a handler
    /// late by five frames still loses nothing (four places and the shift
    /// register). A threshold alone would strand the tail below it, so
    /// the line's own end-of-burst condition serves the tail - the
    /// receiver time-out where the instance has one (33.5.16: RTOF after
    /// `rx_timeout` bit times of silence past the last stop bit, a full
    /// USART's), the IDLE flag where it has not (an LPUART: one idle
    /// frame, set once a burst - 33.8.10's note keeps it from rising
    /// again before a character has). One entry per level plus one a
    /// burst, where RXFNE costs one per character. `none` keeps RXFNE -
    /// every character its own entry, the shape for a receiver that
    /// must answer each byte at once.
    ///
    /// Under a receive engine the receive threshold is the task's: seven
    /// eighths, the FIFO wedge's watch (UsartV4Uart, "The FIFO stays on
    /// under a receive engine"), and `rx_threshold` left at its default -
    /// a value named there is refused, since nothing would read it.
    UartFifo fifo{};
    UartFifoThreshold rx_threshold = UartFifoThreshold::half;
    UartFifoThreshold tx_threshold = UartFifoThreshold::full_or_empty;
    /// RTOR.RTO in bit times (33.8.7, 24 bits): how much silence ends a
    /// burst for the paced receiver. Ten is an 8N1 frame's length - the
    /// idle frame an LPUART waits for -, so the tail arrives within two
    /// frames of the last stop bit; RTOF rises within two samples of it
    /// (33.8.10's note). A pause that long inside a stream costs one entry
    /// that finds what the FIFO holds, nothing more.
    uint32_t rx_timeout = 10;

    /// The pad options of 33.8.3.
    bool swap = false;
    bool invert_tx = false;
    bool invert_rx = false;
    bool invert_data = false;
    bool msb_first = false;

    /// 33.5.15: one wire on the TX pad, open drain with a pull-up. The
    /// RX pad of `pins` is then not claimed, and every byte transmitted
    /// comes back through the receiver.
    bool half_duplex = false;

    /// The output driver's slew class on the TX pad (OSPEEDR, 7.4.3): low
    /// serves the console rates; a multi-megabaud link asks for more.
    typename C::PinSpeed tx_speed = C::PinSpeed::low;
    /// In half duplex, drive the pad push-pull while a frame goes out, the
    /// pull-up holding the line the transmitter releases between frames
    /// (33.5.15: "the TX pin is always released when no data is
    /// transmitted"). For a line with no other driver - the loop of a port
    /// that hears itself, or a link whose far end only listens - because
    /// the open drain rises on the pull-up alone, an RC that a link wire's
    /// load slows further (docs/stm32g0/usart.md, "The baud generator").
    /// Two drivers on one wire must keep the open drain.
    bool single_wire_push_pull = false;

    /// 33.5.8 / 33.8.4: one sample a bit (more tolerance, no noise flag)
    /// and the overrun that overwrites instead of dropping.
    bool one_bit = false;
    bool overrun_disable = false;

    /// RS-485 driver enable (33.5.20). The DE signal comes out on the
    /// RTS pad, which is why the pad travels in the options.
    bool driver_enable = false;
    typename C::PinSel de_pin{};
    uint8_t de_assertion = 0;
    uint8_t de_deassertion = 0;
    bool de_active_low = false;

    /// RS-232 flow control (33.5.20). RTS and CTS are separate pads and
    /// separate enables; naming a pad without its enable claims nothing.
    ///
    /// RTS speaks for the RECEIVER and not for the receive ring: it rises
    /// when RDR, or the FIFO, is full, which covers a handler or a channel
    /// that comes late. The handler empties the receiver whatever the ring
    /// holds, and a circular channel writes on, so a consumer that stops
    /// reading loses characters with RTS inviting more (rx_overruns()
    /// counts them): `rx_size`, or the protocol, has to cover the consumer.
    bool rts = false;
    bool cts = false;
    typename C::PinSel rts_pin{};
    typename C::PinSel cts_pin{};

    /// 33.5.21: what wakes the core out of Stop through this instance.
    UsartWakeSource wake_from_stop = UsartWakeSource::none;

    /// The receive engine's level in the family's DMA arbitration (on the
    /// STM32G0 RM0444 10.4.4's CCR.PL), the family's highest by default
    /// (`Chip::dma_level_loses`, very_high on the STM32G0): RDR and the FIFO behind it hold
    /// nine characters at most, and a channel starved past them loses the
    /// next one to an overrun - which two memory-to-memory copies, each
    /// alternating with the other, do to a ring ranked below them
    /// (docs/design/dma.md). A program that ranks another channel above
    /// its ring says so here; refused on a port with no receive engine,
    /// which has no channel to rank.
    typename C::DmaPriority rx_priority = C::dma_level_loses;
};

/**
 * The receive ring a transport keeps, chosen by whether its receive has
 * an engine: Ring, which the handler pushes into, where it has none, and
 * where it has one the consumer half of a ring the channel itself writes
 * - util/ring.hpp's HardwareRing over a storage array the transport owns
 * (keyed by the transport's type), the receive engine its RingCounter.
 * A partial specialization and not std::conditional_t, because naming
 * HardwareRing over the empty slot would be checked even in the arm not
 * taken, and the empty slot counts nothing.
 */
template <bool engine, typename Owner, uint32_t size, typename Engine, typename P>
struct UartRxRing {
    using type = SkipRing<uint8_t, size, P>;
};
template <typename Owner, uint32_t size, typename Engine, typename P>
struct UartRxRing<true, Owner, size, Engine, P> {
    static inline uint8_t storage[size]{};
    using type = HardwareRing<storage, Engine>;
};

/**
 * UsartV4Uart<Resource, pins, rx_size, tx_size, TxEngine, RxEngine, opts,
 * Placement>: the interrupt-driven byte transport, over a USART or an
 * LPUART. The smallest use, the console with its received bytes
 * announced to an active object, as the STM32G0 spells it (its pads, its
 * shared vector, its aliases in stm32g0/usart.hpp):
 *
 *   constexpr brio::UartPins console_pins{
 *       .tx = {'A', 2, brio::PinFunction::af1},   // USART2_TX (DS13560 table 13)
 *       .rx = {'A', 3, brio::PinFunction::af1},   // USART2_RX
 *   };
 *   using Serial = brio::Uart<2, console_pins>;
 *   extern "C" void USART2_LPUART2_IRQHandler() {
 *       if (Serial::isr()) { brio::post<SerialLines>(brio::RxActivity{}); }
 *   }
 *   Serial::init(clock, 115200);
 *
 * The shared Uart surface - same verbs, same return contracts:
 * init/prepare/commit/set_baud/isr/write_byte/write_bulk/read_byte/read_bulk/read_span/
 * consume, the error counters, release(). isr() answers true on the
 * receive edge - the moment the receive ring holds bytes the consumer
 * has not been told of - and the program's handler posts an event on
 * it, as above; the consumer then drains the ring from its own context.
 *
 * One implementation, two peripherals. `Uart<n, ...>` names it over
 * `Usart<n>` and `LpUart<n, ...>` over `Lpuart<n>` (a family's aliases);
 * everything that differs - the baud arithmetic, which features exist,
 * where the kernel-clock field sits, which vector and which EXTI line -
 * the resource answers. Chapter 34 is chapter 33 with a different
 * divisor and fewer modes; the fields the task touches are the same bits
 * in both, which st/lpuart_v4.hpp proves at compile time.
 *
 * The two optional engine slots: name one of the family's DMA engines
 * (DmaTxEngine and/or DmaRxEngine of its dma.hpp; the engine paragraphs
 * below cite RM0444 ch. 10, the STM32G0's, and the STM32H5's GPDMA answers
 * the same questions in docs/stm32h5/dma.md) and the bytes move without
 * the CPU; name neither (the default) and every engine branch below
 * disappears - `if constexpr` throughout, so an engineless image carries
 * no DMA code at all.
 *
 * Whichever direction has an engine does not arm its interrupt: the DMA
 * request and the interrupt are the same condition (TXE, RXNE), so arming
 * both would have the channel and the handler each serve one byte.
 *
 * The receive engine runs a ring, not runs. The receive engine is armed
 * in its circular shape over the whole receive ring's storage
 * (stm32g0/dma.hpp's DmaRxEngine): the channel writes the storage lap
 * after lap and is never re-armed, the ring's producer index is the
 * channel's own count, and the receive ring is the consumer half of that
 * (util/ring.hpp's HardwareRing) - so a byte that lands is readable at
 * once, a burst longer than the run to the end of the storage wraps with
 * no CPU, and nothing is lost between runs because there are none. What
 * the consumer did not keep up with - a lap written over its unread bytes
 * - is counted and skipped by the ring, and rx_overruns() reports it. A
 * vector held off past half a lap finds both marks at one entry and counts
 * a lap more than they prove (util/ring.hpp's ring_laps_of_marks()), so a
 * lap it missed is counted and skipped as well, never handed out as the
 * stream; the half lap's wire time is therefore the longest hold-off a
 * ring rides without a skip, and the ring is sized for it.
 *
 * The receive edge comes from a vector, never from a poll. Without an
 * engine the receiver rides RXFT with the line's end-of-burst flag for
 * the tail (UartOptions), and isr() reports the ring's empty -> non-empty
 * transition. With one, the line's IDLE enters isr() and the ring's half
 * and full marks enter dma_isr(); both run harvest(), whose answer is the
 * edge - so a burst is told within an idle frame of its last stop bit,
 * and a stream that never pauses twice a lap.
 *
 * What a receive engine trades away, and it cannot be given back:
 * per-byte error attribution. With the interrupt receiver ISR is read for
 * each character before its RDR and a framed or parity-failed byte is
 * dropped precisely. With a channel consuming RXNE instead, each error
 * enters the vector on its own (EIE, PEIE) and is counted there; the
 * character it belongs to is not transferred (DDRE clear, 33.8.4), and
 * no flag is ever cleared by a read of RDR - every one has its ICR bit -
 * so the channel loses nothing to a clear.
 *
 * The receive engine arms at `rx_priority`, the family's highest level
 * by default, and the transmit engine at the level below
 * (`Chip::dma_level_waits`; docs/design/dma.md): a starved receive
 * overruns, a starved transmit leaves the line idle a while.
 *
 * The FIFO stays on under a receive engine, with a kick where the family
 * allows one (`Chip::rx_request_restart`: the STM32G0; the STM32H5's
 * manual forbids DMAR cleared before a transfer's end, and its ring ran
 * starved and recovered without one, docs/stm32h5/dma.md). On the STM32G0
 * a channel starved for a little over a character time - two entries
 * queued - can leave the receive FIFO wedged: entries standing, DMAR set,
 * the channel enabled with its count frozen, and nothing moving until
 * the request is seen to fall; the FIFO then fills and overruns, and the
 * receiver is dead. ST's own HAL wedges the same way on the same board
 * (docs/stm32g0/usart.md has the measurement and what does and does not
 * release it). So isr() watches for it: an entry for the line's IDLE, a
 * receive error, or RXFT - armed at seven eighths, the FIFO one entry and
 * the shift register short of an overrun - that finds RXFNE still set
 * drops DMAR and raises it again (Usart::rx_request_restart()), and the
 * channel takes the standing entries at once with no byte lost. With it
 * the FIFO absorbs any starvation up to the nine characters it and the
 * shift register hold; without the FIFO (`.fifo = false`) the same
 * starvation above one character loses frames. A healthy stream never
 * kicks; rx_kicks() counts the kicks.
 *
 * RXFT is a level only the channel takes below the threshold, and ORE,
 * cleared through ICR, rises again with the next character, so a kick over
 * a channel that is starved rather than wedged changes nothing and the
 * entry comes straight back. The second entry for either since the watch
 * came up kicks once more and takes the watch down, RXFTIE and EIE in one
 * store (rx_parks() counts these), telling the consumer. The way back is the
 * line's IDLE and the ring's marks, which harvest() runs, or a look at the
 * ring, the only one a wedge inside a continuous stream leaves: at most two
 * entries between one way back and the next, the kernel running between
 * them. Errors raised meanwhile stand and are counted once, at the entry
 * behind that look, which runs before the look reads the ring.
 *
 * Where the hot paths run from: the task's placement, its last template
 * parameter (util/placement.hpp). Both interrupt bodies take it, each one
 * function of it: isr() - the receiver, the transmitter's FIFO refill or
 * per-byte TXE, the errors - and dma_isr(), the transmit engine's
 * completion with the next block's launch and the receive engine's marks.
 * Under InFlash, the default, each is inline in the vector that binds it,
 * as without the placement; under InRam each is one flattened instance in
 * SRAM (`.fast_text.brio`), called through the linker's long-branch
 * veneer from the flash. On the STM32G0 at 64 MHz the flash answers at
 * two wait states behind the prefetch and the cache (RM0444 3.3.4, 3.3.5)
 * and the SRAM at none (2.3), and there both bodies come out shorter from SRAM
 * even behind a vector left in the flash, the veneer and the call's frame
 * counted: the receiver's entry by a ninth, the transmit engine's
 * completion by a tenth, the transmitter's refill by a sixtieth to a
 * sixteenth (docs/stm32g0/usart.md has every figure, both placements).
 * Both placements flatten the body, pump_tx() included - the next
 * block's launch inline in the completion, never a call - and keep
 * harvest() and the engines' abandon() out of line: once a burst and
 * the error path, not once a byte.
 */
template <typename Res, UsartV4Pins<typename Res::Chip::PinSel> pins, uint32_t rx_size = 64,
          uint32_t tx_size = 256, typename TxEngine = typename Res::Chip::NoEngine,
          typename RxEngine = typename Res::Chip::NoEngine,
          typename Res::Chip::Options opts = typename Res::Chip::Options{},
          typename Placement = InFlash>
class UsartV4Uart {
    using S = Res;
    using Chip = typename Res::Chip;

    using Cr1 = UsartV4Regs::Cr1;
    using Cr3 = UsartV4Regs::Cr3;
    using Icr = UsartV4Regs::Icr;

    static_assert(HotPlacement<Placement, typename Chip::Platform>,
                  "brio Uart: the placement is util/placement.hpp's InFlash (the default) or InRam");

    /// The divisor type this peripheral's baud generator speaks: sixteen
    /// bits for a USART (33.5.7), twenty for an LPUART (34.4.7). Named
    /// once, so every arithmetic verb below is the same text for both.
    using Divisor = decltype(S::brr_for(uint32_t{}, uint32_t{}));

    static_assert(opts.half_duplex ? pins.valid_single() : pins.valid(),
                  "brio Uart: the two pads must be real pins of present ports, and TX "
                  "and RX cannot be the same pad (in half duplex only TX is claimed)");
    static_assert(opts.half_duplex || !opts.single_wire_push_pull,
                  "brio Uart: single_wire_push_pull drives the ONE pad of a half-duplex "
                  "line (33.5.15); a full-duplex TX pad is push-pull already");

    // AN ENGINE IS CHECKED WHERE IT IS NAMED. `sizeof` demands a COMPLETE
    // type, which instantiates the engine right here, at the template
    // argument the application typed - so an engine's own static_asserts
    // (its channel number above all) fire on that line. Without this the
    // engine stays uninstantiated until something first touches it, and a
    // Uart carrying an impossible channel compiles perfectly happily.
    static_assert(sizeof(TxEngine) > 0 && sizeof(RxEngine) > 0,
                  "the engine slots must name a complete type: one of the family's "
                  "DMA engines, or its empty slot (the default)");
    static_assert(UsartV4TxEngine<TxEngine, Chip> && UsartV4RxEngine<RxEngine, Chip>,
                  "brio Uart: an engine slot names a type without the verbs the task "
                  "calls (docs/st/usart_v4.md, \"The engine slots\")");
    static_assert(uart_engines_distinct<TxEngine, RxEngine>(),
                  "the transmit and receive engines must use DIFFERENT DMA "
                  "channels: a channel moves data in one direction only");
    // Each engine's channel is this instance's request's, for the whole
    // image (docs/design/dma.md, "The ownership rule"): another owner on
    // either channel, or this request on another channel, does not compile.
    static_assert(Chip::template engine_claimed<TxEngine,
                                                DmaOwner<S::dma_periph, S::index, DmaSignal::tx>>());
    static_assert(Chip::template engine_claimed<RxEngine,
                                                DmaOwner<S::dma_periph, S::index, DmaSignal::rx>>());
    static_assert(RxEngine::present || opts.rx_priority == Chip::dma_level_loses,
                  "brio Uart: rx_priority ranks the receive engine's channel - this port "
                  "has no receive engine");
    static_assert(!RxEngine::present || opts.rx_threshold == UartFifoThreshold::half,
                  "brio Uart: under a receive engine the receive FIFO threshold is the "
                  "task's (seven eighths, the wedge's watch - docs/st/usart_v4.md); "
                  "rx_threshold is the interrupt receiver's pace");

    // The instance-capability refusals of the implementation table, at the
    // line the application typed them on.
    static_assert(!(opts.fifo.stated && opts.fifo.on) || S::has_fifo_mode,
                  "brio Uart: this instance has no FIFO (the family's implementation "
                  "table: RM0444 table 184 on the STM32G0), and FIFOEN would not even stick");
    static_assert(opts.prescaler == UsartPrescaler::div1 || S::has_prescaler,
                  "brio Uart: this instance has no PRESC prescaler (the family's "
                  "implementation table; ES0548 2.11.2 on the STM32G0's manual revisions "
                  "that omit the split)");
    static_assert(!opts.over8 || S::has_oversampling8,
                  "brio Uart: the LPUART has no OVER8 - its baud generator is "
                  "256 x fck / LPUARTDIV and nothing else (RM0444 34.4.7)");
    static_assert(opts.kernel_clock == Chip::KernelClock::pclk || S::has_clock_select,
                  "brio Uart: this instance has no kernel-clock multiplexer (on the "
                  "STM32G0 RCC_CCIPR carries one for USART1..3 and the LPUARTs only); "
                  "it runs on PCLK");
    static_assert(opts.wake_from_stop == UsartWakeSource::none || S::exti_line != 0xFF,
                  "brio Uart: this instance cannot wake the core from Stop (the "
                  "implementation table's last row); there is no EXTI line for it");
    static_assert(opts.wake_from_stop == UsartWakeSource::none ||
                      Chip::survives_stop(opts.kernel_clock),
                  "brio Uart: a wake from Stop needs a kernel clock that survives Stop - "
                  "HSI16 or LSE on the STM32G0 (RM0444 33.5.21). PCLK and SYSCLK are "
                  "both stopped, so the receiver would never see the start bit");
    static_assert(uart_fifo_threshold_valid(opts.rx_threshold) &&
                      uart_fifo_threshold_valid(opts.tx_threshold),
                  "brio Uart: a FIFO threshold code is 000..101 (33.8.4); the remaining "
                  "combinations are Reserved");
    static_assert(opts.rx_timeout >= 1u && opts.rx_timeout <= 0x00FF'FFFFu,
                  "brio Uart: RTOR.RTO is 24 bits of bit times, and a time-out of none "
                  "would raise RTOF at every character (33.8.7)");
    static_assert(usart_prescaler_valid(opts.prescaler),
                  "brio Uart: a Reserved PRESC code (33.8.14) - and the silicon turns "
                  "one into 1011, divide by 256, rather than ignoring it");
    static_assert(driver_enable_valid(DriverEnableConfig{opts.de_assertion,
                                                         opts.de_deassertion,
                                                         opts.de_active_low}),
                  "brio Uart: DEAT and DEDT are five bits each - 0..31 SAMPLE times "
                  "(1/16 of a bit at OVER8 = 0, 1/8 at OVER8 = 1)");
    static_assert(!opts.driver_enable || opts.de_pin.valid(),
                  "brio Uart: the driver-enable signal comes out on the RTS pad, so it "
                  "needs one (RM0444 33.5.20)");
    static_assert(!opts.rts || opts.rts_pin.valid(),
                  "brio Uart: RTS flow control needs the RTS pad");
    static_assert(!opts.cts || opts.cts_pin.valid(),
                  "brio Uart: CTS flow control needs the CTS pad");
    static_assert(!(opts.driver_enable && opts.rts),
                  "brio Uart: DE and RTS are the SAME pad and the same driver (33.5.20) "
                  "- an instance does one or the other");

    using TxPin = typename Chip::template Pad<pins.tx>;
    using RxPin = typename Chip::template Pad<pins.rx>;

    // The receive ring: without an engine a SkipRing, told by the handler
    // that it lost a character; the view over the channel's ring with one
    // (UartRxRing above).
    using RxRing = UartRxRing<RxEngine::present, UsartV4Uart, rx_size, RxEngine,
                              typename Chip::Platform>;
    static_assert(!RxEngine::present || rx_size <= 0x8000u,
                  "brio Uart: the receive engine's ring is one circular block, and "
                  "CNDTR counts 65535 elements at most (RM0444 10.6.4)");
    static inline typename RxRing::type m_rx{};
    static inline Ring<uint8_t, tx_size, typename Chip::Platform> m_tx{};

    static inline volatile uint8_t m_rx_overruns = 0;   // RX ring full, byte lost
    static inline volatile uint8_t m_frame_errors = 0;  // FE: byte dropped
    static inline volatile uint8_t m_parity_errors = 0; // PE: byte dropped
    static inline volatile uint8_t m_noise_errors = 0;  // NE: byte kept, line suspect
    static inline volatile uint8_t m_hw_overruns = 0;   // ORE: a byte lost in silicon
    // Under a receive engine, the characters the stream lost beside the
    // ring's own skips - one an ORE, an FE or a PE (DDRE clear: the
    // channel never takes them), one a restart after a transfer error -
    // never cleared: rx_skips() is the ring's skips plus this.
    static inline volatile uint32_t m_rx_lost = 0;
    static inline uint32_t m_baud = 0;                  // for prepare() and commit()
    // The interrupt line, which several instances share on some chips (on
    // an STM32G0B1 USART3 to USART6 with LPUART1, USART2 with LPUART2):
    // enabled while any port on it is up (st/chip.hpp's StLine).
    using Line = StLine<typename Chip::Chip, S::irq()>;
    static inline bool m_line_held = false;
    // The format's data bits (uart_data_mask()): written by init() with
    // the line disabled, read by the interrupt receiver on every byte.
    static inline uint8_t m_data_mask = 0xFFu;

    /// DMA blocks this transport had to throw away. Touched only from
    /// inside `if constexpr (has_*_engine)` branches, so an engineless
    /// build never reads or writes it.
    static inline volatile uint8_t m_dma_faults = 0;

    /// The receive request presented anew (isr()'s kick, rx_kicks()).
    /// Touched only under a receive engine with the FIFO on.
    static inline volatile uint8_t m_rx_kicks = 0;
    /// The receive engine's watch (isr_entry()): the entries it has raised
    /// since it came up, whether it is down, and the times it was taken
    /// down. Touched only under a receive engine with the FIFO on.
    static inline volatile uint8_t m_rx_watch_entries = 0;
    static inline volatile bool m_rx_parked = false;
    static inline volatile uint32_t m_rx_parks = 0;

    /// The transmit edge: set where the transmitter finds the ring dry
    /// (the transmit entry that disarms, or a transmit block's completion
    /// that leaves the ring empty), cleared by tx_drained()'s read.
    static inline volatile bool m_tx_drained = false;

    /// EVERY COUNTER SATURATES at 255: a count that wraps reads as a few
    /// errors after a storm of them. One compare on a rare path.
    [[gnu::always_inline]] static void bump(volatile uint8_t& counter) {
        const uint8_t v = counter;
        if (v != 0xFFu) {
            counter = static_cast<uint8_t>(v + 1u);
        }
    }

    /// Whether the consumer has looked at the receive ring and found it
    /// empty since the last harvest() that reported an edge - what makes
    /// harvest()'s answer an EDGE over a ring the channel fills with no
    /// step of ours in between. TWO CONTEXTS: the consumer writes it, the
    /// vectors that call harvest() test it and clear it. The consumer
    /// sets it BEFORE it looks and clears it again when the look found
    /// bytes, so a byte that lands between the look and the store can
    /// only be reported twice - an RxActivity the drain finds nothing
    /// for - and never not at all. Engined only.
    static inline volatile bool m_rx_drained = true;

    /// The line fell idle with a character still in the receiver: the
    /// channel is behind, and will put it in the ring with no flag of the
    /// line's left to tell of it. Set and cleared by the vector; while it
    /// stands, a consumer's look raises RXNEIE, so that the vector comes
    /// back at once over a character still waiting, and tells the consumer
    /// again (isr_entry()). Engined only.
    static inline volatile bool m_rx_behind = false;

public:
    constexpr UsartV4Uart() = default;

    using Resource = S;

    /// Whether this instantiation carries an engine at all. Every engine
    /// branch below is `if constexpr` on these, so a false one costs
    /// nothing - not a byte, not a branch.
    static constexpr bool has_tx_engine = TxEngine::present;
    static constexpr bool has_rx_engine = RxEngine::present;
    static constexpr typename Chip::Options options = opts;

    /// FIFO mode as this instantiation resolved it - what `options.fifo`
    /// alone no longer says. Stated, the option decides (and "on" is
    /// refused above where the instance has no FIFO). Unstated, the task
    /// decides: on where the instance has the FIFO (`has_fifo_mode`: on the
    /// STM32G0 table 184 gives it to the full USARTs and to every LPUART,
    /// on the STM32H5 table 625 to every instance) - except
    /// under a wake on an address match, because 33.5.21 says "when the
    /// FIFO is enabled, waking up from low-power mode on address match
    /// is only possible when mute mode is enabled", and mute mode is the
    /// resource's and not this task's. Without the FIFO, WUF rises on the
    /// match with mute mode off - but the task's own RXNEIE is a wake-up
    /// source of its own (33.5.21's first bullet), so the first frame of
    /// any address ends a Stop; a program that wants its address alone to
    /// wake it sets mute mode on the resource (both measured against a far
    /// sender, docs/stm32g0/usart.md).
    static constexpr bool fifo_mode =
        opts.fifo.stated ? opts.fifo.on
                         : (S::has_fifo_mode &&
                            opts.wake_from_stop != UsartWakeSource::address_match);
    static_assert(opts.fifo.stated || !fifo_mode || S::has_fifo_mode,
                  "brio Uart: the default FIFO decision must follow the instance's "
                  "presence (RM0444 table 184): FIFOEN does not stick on a BASIC USART");

    /// The receiver's pace as this instantiation resolved it: on RXFT at
    /// `rx_threshold` with the line's end-of-burst flag for the tail
    /// (UartOptions says why), where the FIFO is on, no engine owns the
    /// receive and a threshold is named; otherwise RXFNE, a character an
    /// entry - the one-register instance, and `rx_threshold = none`.
    static constexpr bool rx_paced =
        !RxEngine::present && fifo_mode && opts.rx_threshold != UartFifoThreshold::none;

    /// The receive engine's kick, where it applies: an engine over the
    /// FIFO, on a family whose table allows DMAR to drop under a running
    /// ring (`Chip::rx_request_restart`).
    /// Its watch is RXFT at seven eighths beside IDLE and the
    /// receive errors (the class comment's "The FIFO stays on under a
    /// receive engine"); without the FIFO there is no second entry to
    /// wedge behind, and nothing to watch.
    static constexpr bool rx_kick = RxEngine::present && fifo_mode && Chip::rx_request_restart;

    /// The receive threshold CR3.RXFTCFG carries: the interrupt receiver's
    /// pace, or under an engine the wedge's watch.
    static constexpr UartFifoThreshold rx_threshold_in_force =
        RxEngine::present ? UartFifoThreshold::seven_eighths : opts.rx_threshold;

    /// The end of a burst, the flag that delivers the tail and the
    /// engine's edge: the receiver time-out (33.5.16) for the paced
    /// receiver of an instance that has one, IDLE otherwise - an LPUART,
    /// and every receive engine, because a channel can sit on a basic
    /// USART or an LPUART and IDLE is the flag the manuals give every
    /// instance. ISR and ICR carry each at the same position.
    static constexpr uint32_t rx_tail =
        (RxEngine::present || !S::has_receiver_timeout) ? UsartFlag::idle : UsartFlag::rtof;

    /// The rate the baud divisor really divides, for the app's clock -
    /// the kernel clock the options name, through the prescaler they
    /// name. A compile-time constant with a static clock.
    template <typename Clock>
    static constexpr uint32_t kernel_hz() {
        static_assert(UsartV4ChipClock<Chip, Clock>,
                      "brio Uart: the family's table does not say what its kernel clocks "
                      "are worth for this clock type");
        return usart_kernel_hz(Chip::template kernel_clock_hz<Clock>(opts.kernel_clock),
                               opts.prescaler);
    }

    /// Bring the instance up: bus clock, kernel clock, frame, baud,
    /// the chapter options, pads, the receive interrupt and its NVIC line.
    ///
    /// Call after the main clock is set up and before interrupts are
    /// enabled globally; `clock` is the app's brio::Clock tag, and the
    /// divisor comes from the kernel clock the options name - never from
    /// a second statement of the rate, and never from PCLK by assumption.
    /// False when the rate cannot be produced at that clock, when the
    /// source of a kernel clock other than the bus clock is not running
    /// (the family's kernel_clock_running(); nothing has been touched
    /// then), when the resource refuses the kernel clock or the frame, or,
    /// with a receive engine, for a frame of fewer than eight data bits
    /// AND a parity bit (uart_data_mask(); nothing touched): the caller then
    /// knows the transport is not up, rather than printing into a ring
    /// nothing will drain. Waits for nothing beyond the port clocks'
    /// enable readback; keeps nothing of the caller's (`format` is read
    /// here and the rings are the task's own statics, cleared here).
    template <typename Clock>
    static bool init(Clock clock, uint32_t baud, const UartFormat& format = {}) {
        static_assert(clock_follows<Clock, UsartV4Uart>(),
                      "this Uart is initialized with a DynamicClock that does not "
                      "list it among its Users: it would keep the old baud after "
                      "a clock change");

        // clock_hz(clock) is SYSCLK = PCLK (the clock task pins the
        // prescalers): a constant for a static clock, the rate in force
        // for a dynamic one; baud_clock_for() turns it into what the
        // divisor divides through the options' kernel clock and prescaler
        // - asking the clock type itself for a kernel clock whose rate it
        // decides.
        const uint32_t sys_hz = clock_hz(clock);
        const Divisor reg = divisor_for(baud_clock_for<Clock>(sys_hz), baud);
        if (!reg) {
            return false;
        }
        // A character of fewer than eight data bits WITH a parity bit
        // carries that bit in the byte RDR gives, as the word's most
        // significant bit (uart_data_mask()); the receive engine's channel
        // moves that byte whole, so such a format is refused there,
        // nothing touched - the interrupt receiver takes the bit off.
        // Without parity RDR's description names no bit above the word
        // (33.8.12: the parity bit is the one the MSB may hold), so the
        // byte is the character and 7N1 runs on the engine - a reading,
        // not measured.
        if constexpr (has_rx_engine) {
            if (format.parity != UartParity::none && uart_data_mask(format) != 0xFFu) {
                return false;
            }
        }

        if constexpr (opts.kernel_clock != Chip::KernelClock::pclk) {
            if (!Chip::kernel_clock_running(opts.kernel_clock)) {
                return false;
            }
        }

        // The reset before the rings' clear: another port on this line may
        // keep it enabled (m_line_held), and an entry for it that comes in
        // between finds nothing raised here to move.
        Line::give(m_line_held);
        S::bus_clock(true);
        S::reset();
        m_rx.clear();
        m_tx.clear();
        m_tx_drained = false;
        clear_errors();
        m_baud = baud;

        if (!S::kernel_clock(opts.kernel_clock)) {
            return false;
        }
        if (!S::configure(format, *reg)) {
            return false;
        }
        m_data_mask = uart_data_mask(format);

        // The chapter options, all of them written with UE still clear -
        // and every one of them elided when it is not asked for.
        if constexpr (opts.over8) {
            (void)S::oversampling(true);
        }
        if constexpr (opts.prescaler != UsartPrescaler::div1) {
            (void)S::prescaler(opts.prescaler);
        }
        if constexpr (fifo_mode) {
            (void)S::fifo(true);
            (void)S::fifo_thresholds(rx_threshold_in_force, opts.tx_threshold);
        }
        if constexpr (opts.swap) {
            (void)S::swap(true);
        }
        if constexpr (opts.invert_tx || opts.invert_rx || opts.invert_data) {
            (void)S::invert(opts.invert_tx, opts.invert_rx, opts.invert_data);
        }
        if constexpr (opts.msb_first) {
            (void)S::msb_first(true);
        }
        if constexpr (opts.one_bit) {
            (void)S::one_bit_sampling(true);
        }
        if constexpr (opts.overrun_disable) {
            (void)S::overrun_disable(true);
        }
        if constexpr (opts.half_duplex) {
            (void)S::half_duplex(true);
        }
        if constexpr (opts.driver_enable) {
            (void)S::driver_enable(DriverEnableConfig{opts.de_assertion,
                                                      opts.de_deassertion,
                                                      opts.de_active_low});
        }
        if constexpr (opts.rts || opts.cts) {
            (void)S::flow_control(opts.rts, opts.cts);
        }
        if constexpr (opts.wake_from_stop != UsartWakeSource::none) {
            (void)S::wake_from_stop(opts.wake_from_stop);
            (void)S::wake_line(true);
        }

        // Pads BEFORE the enable: TE's idle frame must land on a pad the
        // peripheral already owns. The RX pad gets a pull-up so an
        // unconnected line reads idle rather than noise.
        if constexpr (opts.half_duplex) {
            // 33.5.15: ONE pad, alternate function OPEN DRAIN with a
            // pull-up - the chapter asks for an external one and the
            // 40 k internal one serves - or push-pull where the options
            // say the line has no other driver. The RX pad is not
            // claimed at all; it "is no longer used".
            TxPin::function(pins.tx.function,
                            {.pull = Chip::PinPull::up,
                             .open_drain = !opts.single_wire_push_pull,
                             .speed = opts.tx_speed});
        } else {
            TxPin::function(pins.tx.function, {.speed = opts.tx_speed});
            RxPin::function(pins.rx.function, {.pull = Chip::PinPull::up});
        }
        if constexpr (opts.driver_enable) {
            Chip::template Pad<opts.de_pin>::function(opts.de_pin.function);
        }
        if constexpr (opts.rts) {
            Chip::template Pad<opts.rts_pin>::function(opts.rts_pin.function);
        }
        if constexpr (opts.cts) {
            Chip::template Pad<opts.cts_pin>::function(opts.cts_pin.function,
                                                       {.pull = Chip::PinPull::up});
        }

        // The receiver time-out, its enable and its value, set up with the
        // rest: neither asks for UE = 0 (33.8.3, 33.8.7), and the
        // resource's enable does.
        if constexpr (rx_paced && rx_tail == UsartFlag::rtof) {
            (void)S::receiver_timeout_enable(true);
            (void)S::receiver_timeout(opts.rx_timeout);
        }

        // CR3's two request bits carry no UE clause (33.8.4); they go in
        // before the enable all the same, so the first TXE and the first
        // RXNE already find their requests armed.
        if constexpr (has_tx_engine) {
            S::dma_transmit(true);
        }
        if constexpr (has_rx_engine) {
            S::dma_receive(true);
        }

        S::enable(true);
        S::clear_flags(Icr::orecf | Icr::fecf | Icr::necf | Icr::pecf);

        if constexpr (has_rx_engine) {
            // NOT S::rxne_interrupt(true): the channel consumes RXNE -
            // into the whole receive ring, lap after lap, from here on -
            // at the options' level, the family's highest unless the
            // program says otherwise (the options' rx_priority).
            RxEngine::arm(S::rx_data_address(), S::dma_rx_request(), RxRing::storage,
                          opts.rx_priority);
            m_rx_drained = true;
            m_rx_behind = false;
            (void)RxEngine::start();
            // The vector serves the line's IDLE edge and every receive
            // error as it happens: EIE raises FE, NE and ORE while DMAR is
            // set (33.8.4), PEIE raises PE (33.8.1). DDRE stays clear, so
            // a character with an error is not transferred and the next
            // good one is (33.8.4) - and each error is ONE ENTRY, so the
            // counters are exact rather than the once-a-look of a poll.
            S::clear_flags(UsartClear::idle);
            S::interrupts(UsartInterrupt::idle | UsartInterrupt::parity, true);
            S::error_interrupt(true);
            if constexpr (rx_kick) {
                // The wedge's watch: RXFT at seven eighths enters the
                // vector one entry and the shift register short of an
                // overrun, where the kick still loses nothing.
                m_rx_parked = false;
                m_rx_parks = 0;
                m_rx_watch_entries = 0;
                S::rx_threshold_interrupt(true);
            }
        } else if constexpr (rx_paced) {
            S::clear_flags(rx_tail);
            S::rx_threshold_interrupt(true);
            S::interrupts(rx_tail == UsartFlag::rtof ? UsartInterrupt::receiver_timeout
                                                     : UsartInterrupt::idle,
                          true);
        } else {
            S::rxne_interrupt(true);
        }
        if constexpr (has_tx_engine) {
            // A level below the receive ring: a transmit channel
            // that waits leaves TXE standing and the line idle a while,
            // and loses nothing.
            Chip::template arm_engine<TxEngine>(S::tx_data_address(), S::dma_tx_request(),
                                                Chip::dma_level_waits, Chip::dma_irq_end);
        }
        // TXE is armed on demand by write_byte() when there is no engine.

        Line::take(m_line_held);
        return true;
    }

    /// The ISR body of WHICHEVER DMA channel this transport owns -
    /// call it from the vector(s) the engines' channels report on.
    ///
    ///     extern "C" void DMA1_Channel2_3_IRQHandler() {   // the STM32G0's spelling
    ///         if (Serial::dma_isr()) { brio::post<SerialLines>(brio::RxActivity{}); }
    ///     }
    ///
    /// Each engine's channel reads only its own flags (there is no
    /// "which channel interrupted" register on this controller), so this is
    /// safe to call from a shared vector that also serves other people's
    /// channels. Interrupt context, like isr(); it masks interrupts only
    /// for the claim of the transmit engine (pump_tx()).
    ///
    /// On the transmit channel a completion means the block has left the
    /// ring, so exactly that many bytes are released and the next
    /// contiguous run started. On the receive channel the half and the
    /// full marks of the ring's lap arrive here (on the STM32G0, stm32g0/dma.hpp's
    /// circular arm): the full one is a lap, counted - the channel reloaded
    /// itself and nothing is re-armed - and either one hands the edge to
    /// harvest(), so a stream that never pauses for the line's IDLE still
    /// tells its consumer twice a lap.
    ///
    /// Returns harvest()'s edge: true when the receive ring holds bytes
    /// the consumer has not been told of - the same answer isr() gives,
    /// so the same kernel glue posts RxActivity on it. False on a vector
    /// entered for the transmit channel alone. Through the task's
    /// placement (the class comment).
    [[gnu::always_inline]] static bool dma_isr() {
        return Hot<Placement>::run([] { return dma_entry(); });
    }

private:
    /// The channels' body, written once: dma_isr() runs it through the
    /// task's placement.
    [[gnu::always_inline]] static bool dma_entry() {
        bool edge = false;
        if constexpr (has_tx_engine) {
            const uint8_t f = TxEngine::service();
            if ((f & TxEngine::flag_error) != 0u) {
                (void)TxEngine::abandon();
                bump(m_dma_faults);
            } else if ((f & TxEngine::flag_complete) != 0u) {
                m_tx.consume(static_cast<typename decltype(m_tx)::index_t>(
                    TxEngine::complete()));
                if (m_tx.empty()) {
                    m_tx_drained = true;   // the transmit edge: no next run to start
                } else {
                    pump_tx();
                }
            }
        }
        if constexpr (has_rx_engine) {
            const uint8_t f = RxEngine::service();
            if (f != 0u) {
                if ((f & RxEngine::flag_error) != 0u) {
                    (void)RxEngine::abandon();   // harvest() starts it again
                    bump(m_dma_faults);
                } else {
                    // A lap counted for the full mark, nothing re-armed; both
                    // marks at one entry say the vector was held past half a
                    // lap, the wraps it missed unknown, and count one lap
                    // more, which the ring reads as the overrun it may hide
                    // (util/ring.hpp's ring_laps_of_marks()).
                    RxEngine::count_marks(f);
                }
                edge = harvest();
            }
        }
        return edge;
    }

public:
    /// The receive engine's housekeeping and its edge, the body both of
    /// this transport's vectors run on a receive event: isr() on the
    /// line's IDLE and on a receive error, dma_isr() on the ring's half
    /// and full marks. A public verb still, and idempotent: an owner that
    /// calls it as well is told nothing twice.
    ///
    /// What it does: the receive error flags read and cleared through ICR
    /// - no data-register read, so no byte is taken from under the
    /// channel (33.8.11: every flag of this block clears by its ICR bit) -
    /// and counted; a channel a transfer error stopped started again, the
    /// ring cleared with it - its unread bytes gone with the abandoned
    /// lap, which dma_faults() counted; and the edge.
    ///
    /// Returns true when the ring holds bytes and the consumer has looked
    /// and found it empty since the last true - the same edge contract
    /// isr() has: every byte that lands after the consumer's last look at
    /// an empty ring is reported by the next vector, and a consumer that
    /// has not drained yet is not told twice. The look is the ring's
    /// waiting(), which writes nothing, so a vector asks it while the
    /// consumer holds a run. False, and free, without an engine.
    ///
    /// One race is named and left: the restart after a transfer error
    /// clears the ring's view, which is not concurrent - a consumer holding
    /// a run across it releases into the restarted ring. A transfer error
    /// is a bus error on an address the binding fixed (10.4.7), never a
    /// receive condition, and dma_faults() reports the lap it cost.
    ///
    /// Out of line: once a burst or half a lap, not once a byte, and from
    /// both vectors, so the placement's flatten copies it into neither -
    /// nor, under InRam, into SRAM (the class comment).
    ///
    /// It masks interrupts (the chip's Guard) for three decisions and
    /// nothing else: the error flags' read, clear and counts; the restart's
    /// loss count; the edge's test and clear. The restart itself, the
    /// channel's programming, runs unmasked.
    [[gnu::noinline]] static bool harvest() {
        if constexpr (!has_rx_engine) {
            return false;
        } else {
            if constexpr (rx_kick) {
                if (m_rx_parked) {   // an idle line, an error or a mark: the watch comes back
                    unpark_rx();
                }
            }
            // The flags read, cleared and counted under the mask: this body
            // runs from both vectors and from the program, and a vector
            // landing between the program's read and its clear would take
            // the same errors and count them twice, or lose an increment of
            // its own under the program's store.
            {
                typename Chip::Guard guard;
                const uint32_t errors = S::status() & UsartFlag::receive_errors;
                if (errors != 0u) {
                    S::clear_flags(errors);   // the ICR bits sit at the ISR positions
                    if ((errors & UsartFlag::ore) != 0u) {
                        bump(m_hw_overruns);
                    }
                    if ((errors & UsartFlag::fe) != 0u) {
                        bump(m_frame_errors);
                    }
                    if ((errors & UsartFlag::pe) != 0u) {
                        bump(m_parity_errors);
                    }
                    if ((errors & UsartFlag::ne) != 0u) {
                        bump(m_noise_errors);
                    }
                    if ((errors & (UsartFlag::ore | UsartFlag::fe | UsartFlag::pe)) != 0u) {
                        m_rx_lost = m_rx_lost + 1u;   // characters the channel never took
                    }
                }
            }

            // THE SILICON IS ASKED, NOT THE ARITHMETIC: a ring never stops
            // on its own, so a channel that is not running was stopped by a
            // transfer error (10.4.7) - started again from the storage's
            // first element, the view's positions with it, and the bytes
            // unread with the abandoned lap a gap in the stream.
            if (RxEngine::idle()) {
                m_rx.clear();
                {
                    typename Chip::Guard guard;   // the count's increment alone: a vector counts here too
                    m_rx_lost = m_rx_lost + 1u;
                }
                m_rx_drained = true;
                (void)RxEngine::start();
            }
            // THE EDGE'S TEST AND ITS CLEAR UNDER THE MASK: this body runs
            // from both vectors and from the program, and a vector landing
            // between the program's test and its clear would report the same
            // edge a second time.
            typename Chip::Guard guard;
            if (!m_rx_drained || m_rx.waiting() == 0u) {
                return false;
            }
            m_rx_drained = false;
            return true;
        }
    }

    /// The times the vector took the receive engine's watch down over a
    /// channel that did not move (the class comment), since init(). A
    /// measure of a starved ring, zero on a healthy one. Always 0, and free,
    /// without a receive engine or without the FIFO.
    static uint32_t rx_parks() {
        if constexpr (rx_kick) {
            return m_rx_parks;
        } else {
            return 0;
        }
    }

    /// The frames the transmitter still holds when the transmit ring runs
    /// dry: the data register, or the TXFIFO's places in FIFO mode, and
    /// the shift register (TC rises when the last frame has left the
    /// shift register AND, in FIFO mode, the TXFIFO is empty, 33.5.5 step
    /// 8). util/stream.hpp's tx_tail_us() turns it into the time between
    /// the transmit edge (tx_drained()) and tx_idle(); `driver_enable` adds
    /// its two times, 31 sample times each at most.
    static constexpr uint8_t tx_tail_frames =
        fifo_mode ? static_cast<uint8_t>(S::fifo_depth + 1u) : uint8_t{2};

    /// A dynamic clock's user (util/clock.hpp's ClockUser), for an
    /// instance whose kernel clock follows the program's clock (the
    /// table's follows_core); one on HSI16, the HSI, the CSI or the LSE
    /// is not moved by a switch and answers ready and commits nothing,
    /// which is what a program asks for when it puts a console there.
    /// serves() is true for every rate: the baud is a run-time value, so
    /// whether the new rate makes it is prepare()'s question.
    static constexpr bool serves(uint32_t) { return true; }

    /// Whether the clock may switch to `hz` now: `cannot` when no divisor
    /// makes this port's baud at `hz`, `busy` while a byte is in the ring,
    /// an engine's block or the transmitter (tx_idle() false: a switch
    /// would cut a frame meant for the old rate) or while the receiver
    /// holds a character its handler or its channel has not taken
    /// (rx_holds(): commit() would lose it), else `ready`; a port
    /// not running is always ready. Never waits, writes nothing; main
    /// context.
    static ClockReady prepare(uint32_t hz) {
        if constexpr (!follows_sysclk) {
            (void)hz;
            return ClockReady::ready;
        } else {
            if (!S::enabled()) {
                return ClockReady::ready;
            }
            const Divisor reg = divisor_for(baud_clock(hz), m_baud);
            if (!reg) {
                return ClockReady::cannot;
            }
            return tx_idle() && !rx_holds() ? ClockReady::ready : ClockReady::busy;
        }
    }

    /// The clock has reached `hz`: load the divisor that keeps this
    /// port's baud. BRR is UE-protected, so the instance is stopped
    /// around the write, and that empties its receiver (33.8.1). Lost, and
    /// counted by nothing: a frame arriving in that window, the far end's
    /// to avoid, and the characters the receiver still holds, which are
    /// none when prepare() has just answered `ready` and none has come
    /// since. Never waits; a port not running, or a rate prepare() would
    /// have answered `cannot` for, is left as it is. Main context.
    static void commit(uint32_t hz) {
        if constexpr (!follows_sysclk) {
            (void)hz;
        } else {
            if (!S::enabled()) {
                return;
            }
            const Divisor reg = divisor_for(baud_clock(hz), m_baud);
            if (!reg) {
                return;
            }
            // UE falls with a receive engine's channel armed (write_baud()).
            S::enable(false);
            S::regs().BRR = *reg;
            S::enable(true);
        }
    }
    /// The forced commit after a crystal's failure (util/clock.hpp's
    /// fail_over), over whatever the port was doing. What the transmitter
    /// held is dropped or goes out at the wrong rate, the far end's to
    /// discard; the characters the receiver held, nine at most in FIFO mode,
    /// are lost and counted by nothing. Then the divisor for `hz`.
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

    /// Move the link to a different bit rate, the clock staying put.
    /// Never waits (util/stream.hpp's BaudChange): `closed` when the
    /// instance is not running, `unreachable` when no divisor makes `baud`
    /// at this clock, `busy` while a byte is in the ring, an engine's
    /// block or the transmitter (tx_idle() false) or while the receiver
    /// holds a character not yet in the ring, and nothing is written
    /// in any of the three; `done` once BRR is written, with the instance
    /// stopped around the write since BRR is UE-protected like every
    /// other frame field.
    ///
    /// The receiver is asked because stopping the instance empties it
    /// ("all the USART_ISR status flags are reset", 33.8.1), and in FIFO
    /// mode the handler leaves a burst's last characters there until its
    /// end is told (the receiver time-out, ten bits; an LPUART's idle line,
    /// a frame): asked again after that, the answer is `done` and the ring
    /// has them. A stream with no pause gives the answer between an entry of
    /// the handler and the next character. A frame still arriving when the
    /// instance stops is lost.
    ///
    /// `hz` is the clock tag's rate (SYSCLK on the STM32G0, where PCLK
    /// equals it), the rate commit() takes; what the divisor divides is
    /// derived from it through the options' kernel clock and prescaler, so
    /// a caller never has to know which.
    ///
    /// The drain is the caller's: what it queued goes out at the old rate
    /// first. The transmit edge (tx_drained()) says the ring ran dry;
    /// tx_tail_frames frames are then still to go, tx_tail_us() long at
    /// the old baud, after which tx_idle() turns true. Main context only,
    /// and the caller owns the agreement with whatever is on the other
    /// end: a receiver still at the old rate reads noise.
    ///
    /// A kernel clock whose rate the clock type decides (the table's
    /// fixed_kernel_hz is 0 for it: the STM32H5's HSI) has no answer
    /// from a rate alone, so this form does not compile for it; the
    /// form below, which takes the clock tag, does.
    static BaudChange set_baud(uint32_t hz, uint32_t baud) {
        if (!S::enabled()) {
            return BaudChange::closed;
        }
        const Divisor reg = divisor_for(baud_clock(hz), baud);
        return write_baud(reg, baud);
    }

    /// set_baud() with the program's clock tag in place of its rate: the
    /// same answers and the same write, and the form that serves every
    /// kernel clock - the divisor's input comes from the clock type
    /// exactly as init()'s does.
    template <typename Clock>
        requires requires { Clock::is_static; }
    static BaudChange set_baud(Clock clock, uint32_t baud) {
        if (!S::enabled()) {
            return BaudChange::closed;
        }
        const uint32_t hz = clock_hz(clock);
        const Divisor reg = divisor_for(baud_clock_for<Clock>(hz), baud);
        return write_baud(reg, baud);
    }

    /// The baud arithmetic of this instantiation, for a program that asks
    /// before it calls init() or set_baud(): the lowest kernel clock that
    /// reaches `baud`; whether `baud` is reachable with the clock tag at
    /// `hz`; and the rate BRR produces now, at `hz`. Pure arithmetic
    /// (actual_baud() reads BRR), from any context.
    static constexpr uint32_t min_hz_for(uint32_t baud) {
        return opts.over8 ? S::min_hz_for_over8(baud) : S::min_hz_for(baud);
    }
    static constexpr bool can_baud(uint32_t hz, uint32_t baud) {
        return divisor_for(baud_clock(hz), baud).has_value();
    }
    static uint32_t actual_baud(uint32_t hz) {
        if constexpr (opts.over8) {
            return S::baud_for_over8(baud_clock(hz), S::brr());
        } else {
            return S::baud_for(baud_clock(hz), S::brr());
        }
    }

    /// can_baud() and actual_baud() with the clock tag in place of its
    /// rate - the forms that answer for every kernel clock, as init()
    /// and set_baud(clock, baud) compute; the forms above do not compile
    /// for a kernel clock whose rate the clock type decides.
    template <typename Clock>
        requires requires { Clock::is_static; }
    static constexpr bool can_baud(Clock clock, uint32_t baud) {
        return divisor_for(baud_clock_for<Clock>(clock_hz(clock)), baud).has_value();
    }
    template <typename Clock>
        requires requires { Clock::is_static; }
    static uint32_t actual_baud(Clock clock) {
        if constexpr (opts.over8) {
            return S::baud_for_over8(baud_clock_for<Clock>(clock_hz(clock)), S::brr());
        } else {
            return S::baud_for(baud_clock_for<Clock>(clock_hz(clock)), S::brr());
        }
    }

    /// The instance's one interrupt body - call from the vector
    /// the device gives this instance (shared with others on the STM32G0),
    /// and from nowhere else: it is the handler's end of both rings. It
    /// runs to completion, masking interrupts only inside the resource
    /// verbs it calls (the transmit disarm, the receive request's kick).
    ///
    /// Returns true when the RX ring holds bytes the consumer has not
    /// been told of: the edge signal for kernel glue ("post RxActivity on
    /// true"). Without an engine that is the ring's empty -> non-empty
    /// transition, read across the whole entry; the consumer only empties
    /// the ring by draining it, so no wakeup is ever lost. With a receive
    /// engine no received byte passes through here: the entry is the
    /// line's IDLE or a receive error, and the edge is harvest()'s - or is
    /// told ahead of a character the channel has not moved yet when the
    /// line falls idle, for which a drain may find nothing and is then told
    /// again (m_rx_behind).
    /// Through the task's placement (the class comment).
    [[gnu::always_inline]] static bool isr() {
        return Hot<Placement>::run([] { return isr_entry(); });
    }

private:
    /// The instance's body, written once: isr() runs it through the
    /// task's placement.
    [[gnu::always_inline]] static bool isr_entry() {
        auto& r = S::regs();
        const uint32_t st = r.ISR;
        bool edge = false;

        if constexpr (opts.wake_from_stop != UsartWakeSource::none) {
            // WUF is a level until ICR clears it, and it is set whether
            // the core was asleep or not (33.5.21): counting it here is
            // the only place that can tell a wake from a plain byte.
            if ((st & UsartFlag::wuf) != 0u) {
                r.ICR = UsartClear::wuf;
                bump(m_wakes);
            }
        }

        if constexpr (has_rx_engine) {
            // THE CHANNEL OWNS RXNE: it reads RDR into the ring the
            // consumer reads, and this body never touches RDR - a read
            // here would take a byte from under the channel. IDLE is
            // cleared through ICR; the errors are harvest()'s, through ICR
            // too.
            constexpr uint32_t told = UsartFlag::idle | UsartFlag::receive_errors;
            // Whether the channel has left a character in the receiver: a
            // fresh read, before harvest() looks at the ring, so that a
            // character gone from here is one the ring has.
            const bool behind = m_rx_behind;
            bool holds = false;
            if ((st & (rx_kick ? told | UsartFlag::rxft : told)) != 0u || behind) {
                holds = (r.ISR & UsartFlag::rxne) != 0u;
            }
            bool watch_down = false;
            if constexpr (rx_kick) {
                // THE KICK, before harvest() clears the errors: an entry for
                // the line's IDLE, a receive error or the threshold that
                // finds the FIFO STILL holding a character - a fresh read,
                // a healthy channel having emptied it within a few bus
                // cycles - is a request the channel is not serving, and
                // DMAR dropped and raised presents it anew (the class
                // comment). The threshold is a level and an overrun rises
                // again with the next character, so a kick that cured
                // leaves neither standing and the second entry since the
                // watch came up takes it down, whatever the channel did:
                // below. IDLE needs a new silence to rise again and is not
                // counted.
                if ((st & (told | UsartFlag::rxft)) != 0u && holds) {
                    if ((st & UsartFlag::idle) == 0u) {
                        watch_down = m_rx_watch_entries != 0u;
                        m_rx_watch_entries = 1u;
                    }
                    S::rx_request_restart();
                    bump(m_rx_kicks);
                }
            }
            if ((st & told) != 0u || behind) {
                r.ICR = UsartClear::idle;
                edge = harvest();
            }
            if ((st & UsartFlag::idle) != 0u || behind) {
                // A channel held off past the line's IDLE: what it has not
                // moved yet will reach the ring with no flag to say so. The
                // consumer is told of it now, and its look brings this entry
                // back while the character waits (look_brings_watch()): one
                // entry a look, none for a consumer that does not look.
                if (behind) {
                    S::rxne_interrupt(false);
                }
                m_rx_behind = holds;
                if (holds && m_rx_drained) {
                    m_rx_drained = false;
                    edge = true;
                }
            }
            if constexpr (rx_kick) {
                if (watch_down) {   // behind harvest(), whose way back it undoes
                    S::rx_watch_interrupts(false);
                    m_rx_parked = true;
                    m_rx_parks = m_rx_parks + 1u;
                    if (m_rx_drained) {
                        m_rx_drained = false;
                        edge = true;
                    }
                }
            }
        } else if constexpr (fifo_mode) {
            if constexpr (rx_paced) {
                // The tail's flag, cleared BEFORE the drain: a character
                // landing behind the drain's last look starts a time-out
                // (or an idle frame) of its own.
                if ((st & rx_tail) != 0u) {
                    r.ICR = rx_tail;
                }
            }
            // An entry for the transmitter alone touches no ring.
            if ((st & UsartFlag::rxne) != 0u) {
                edge = receive_fifo(r, st);
            }
        } else if ((st & UsartFlag::rxne) != 0u) {
            // The flags cleared BEFORE the read that frees RDR: a character
            // that lands in it the moment it is read raises its own (the
            // FIFO path's rule, take() below).
            const uint32_t err = st & (UsartFlag::fe | UsartFlag::ne | UsartFlag::pe);
            if (err != 0u) {
                r.ICR = err;   // the ICR bits sit at the ISR positions
            }
            // clears RXNE; the format's data bits alone (uart_data_mask())
            const uint8_t b = static_cast<uint8_t>(r.RDR & m_data_mask);
            if (err != 0u) {
                count_errors(err);
            }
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
        if constexpr (!has_rx_engine) {
            if ((st & UsartFlag::ore) != 0u) {
                r.ICR = Icr::orecf;   // or this handler re-enters for ever
                bump(m_hw_overruns);
                // Characters lost in the silicon (33.5.4): wherever in this
                // entry's drain they fell, the consumer's next look skips
                // past all of it.
                m_rx.lost();
            }
        }

        if constexpr (has_tx_engine) {
            // The channel owns the transmitter; nothing of it is armed here.
        } else if constexpr (fifo_mode) {
            // Fill while there is room, on whichever condition the
            // options armed: TXFT at the transmit threshold (by default
            // the FIFO run empty), TXFNF under `none`. Either way the
            // loop stops at TXFNF clear, so the FIFO is filled and not
            // overrun - and an entry for the RECEIVER tops it up too.
            //
            // THE RING IS READ AS A RUN: read_span() hands over the
            // contiguous characters, the loop stores them while TXFNF
            // stands - one ISR load, one byte load and one TDR store a
            // character - and consume() releases what went, once. A ring
            // found empty disarms at once, the one the FIFO has just
            // taken the last of included, so a print does not end on an
            // entry that finds nothing to send.
            if (tx_armed()) {
                for (;;) {
                    const auto run = m_tx.read_span();
                    if (run.empty()) {
                        disarm_tx();
                        m_tx_drained = true;   // the transmit edge, tx_drained()'s
                        break;
                    }
                    uint32_t sent = 0;
                    while (sent < run.size() && (r.ISR & UsartFlag::txfnf) != 0u) {
                        r.TDR = run[sent];
                        ++sent;
                    }
                    m_tx.consume(static_cast<typename decltype(m_tx)::index_t>(sent));
                    if (sent < run.size()) {
                        break;   // the FIFO is full; the ring keeps the rest
                    }
                }
            }
        } else if ((st & UsartFlag::txe) != 0u && (r.CR1 & Cr1::txeie) != 0u) {
            const auto v = m_tx.pop();
            if (v) {
                r.TDR = *v;
            } else {
                r.CR1 = r.CR1 & ~Cr1::txeie;   // ring dry: TXE would re-fire
                m_tx_drained = true;                        // the transmit edge, tx_drained()'s
            }
        }
        return edge;
    }

public:
    /**
     * Queue one byte; false when the ring is full (print() retries). The
     * byte is copied into the ring. Main context - setup or an active
     * object's handler, the ring's one producer - never an interrupt
     * handler; it does not wait, and arming the transmit interrupt masks
     * interrupts for a few instructions.
     *
     * With an engine, a refused byte still nudges. print() answers a
     * false by trying again for ever, so a path that can leave the
     * transport unpoked stops the program - and the ring is full
     * precisely when nothing is draining it. The plain transport does not
     * need it: a push that filled the ring already armed TXE, and TXE is
     * a condition that cannot be missed.
     */
    static bool write_byte(uint8_t b) {
        check_one_writer<UsartV4Uart>();   // debug builds: the claimed transport's one writer
        if (!m_tx.push(b)) {
            if constexpr (has_tx_engine) {
                pump_tx();
            }
            return false;
        }
        if constexpr (has_tx_engine) {
            pump_tx();
        } else if constexpr (tx_on_threshold) {
            S::tx_threshold_interrupt(true);
        } else {
            S::txe_interrupt(true);
        }
        return true;
    }

    /// Fetch one received byte; false when nothing is pending - or, with
    /// a receive engine, when the byte was written over while it was
    /// being read (the ring counts it in rx_overruns()). Main context, the
    /// receive ring's one consumer; never waits.
    static bool read_byte(uint8_t& b) {
        if constexpr (has_rx_engine) {
            m_rx_drained = true;   // before the look (m_rx_drained says why)
        }
        look_brings_watch();
        const auto v = m_rx.pop();
        if (!v) {
            return false;
        }
        if constexpr (has_rx_engine) {
            m_rx_drained = false;
        }
        b = *v;
        return true;
    }

    /// Queue a run of bytes through the ring's contiguous span
    /// (util/stream.hpp's BulkSink). Returns the number queued, fewer
    /// than asked when the ring fills - the rest stays the caller's to
    /// offer again. The bytes are copied; `src` is free when this
    /// returns. Main context, like write_byte(), and no wait.
    ///
    /// The first byte goes before the copy, on the plain transport: it is
    /// pushed and the transmit interrupt armed exactly as write_byte()
    /// does, so an idle transmitter starts on it while the rest is
    /// copied. The handler disarms when it finds the ring empty - in the
    /// same entry that hands the FIFO that byte, and on the TXE entry
    /// after it without the FIFO - and the first byte was the whole ring,
    /// so the rest, once published, is armed again: the same masked arm,
    /// idempotent, two a run at most. A run that finds the ring full is
    /// write_byte()'s refusal. With an engine the run is copied whole and
    /// the engine pumped once, a block being what it starts on.
    static uint32_t write_bulk(std::span<const uint8_t> src) {
        check_one_writer<UsartV4Uart>();   // debug builds: the claimed transport's one writer
        uint32_t queued = 0;
        if constexpr (!has_tx_engine) {
            // write_byte()'s two steps, spelled here so the run's path
            // holds no call: a full ring is its refusal, nothing to arm.
            if (src.empty() || !m_tx.push(src[0])) {
                return 0;
            }
            if constexpr (tx_on_threshold) {
                S::tx_threshold_interrupt(true);
            } else {
                S::txe_interrupt(true);
            }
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
            copy_run(dst.data(), src.data() + queued, chunk);
            m_tx.publish(static_cast<typename decltype(m_tx)::index_t>(chunk));
            queued += chunk;
        }
        if constexpr (has_tx_engine) {
            pump_tx();   // ONE nudge for the whole run
        } else if (queued > 1u) {
            // The rest, behind a first byte the handler may have disarmed on.
            if constexpr (tx_on_threshold) {
                S::tx_threshold_interrupt(true);
            } else {
                S::txe_interrupt(true);
            }
        }
        return queued;
    }

    /// Drain received bytes into `dst`; returns the number copied, up to
    /// what was queued. With a receive engine a run written over while it
    /// was being copied is not counted - its bytes are not the stream -
    /// and the copy goes on from where the ring skipped to. Main context;
    /// never waits.
    static uint32_t read_bulk(std::span<uint8_t> dst) {
        uint32_t got = 0;
        while (got < dst.size()) {
            if constexpr (has_rx_engine) {
                m_rx_drained = true;   // before the look (m_rx_drained says why)
            }
            look_brings_watch();
            auto src = m_rx.read_span();
            if (src.empty()) {
                break;
            }
            if constexpr (has_rx_engine) {
                m_rx_drained = false;
            }
            const uint32_t chunk = src.size() < dst.size() - got
                                       ? static_cast<uint32_t>(src.size())
                                       : static_cast<uint32_t>(dst.size() - got);
            for (uint32_t i = 0; i < chunk; ++i) {
                dst[got + i] = src[i];
            }
            if constexpr (has_rx_engine) {
                if (!m_rx.consume(chunk)) {
                    continue;
                }
            } else {
                m_rx.consume(static_cast<typename decltype(m_rx)::index_t>(chunk));
            }
            got += chunk;
        }
        return got;
    }

    /// The received bytes in place: the contiguous run ready to be read,
    /// never wrapping - the receive ring's consumer half under the ring's
    /// own names. With consume() it is util/stream.hpp's SpanSource,
    /// which LineReader drains a run at a time with no copy at all. The
    /// span is the ring's own storage: valid until consume() releases it,
    /// and without an engine the handler appends behind it and never
    /// writes over it. Main context.
    ///
    /// With a receive engine the run is the channel's ring, read where it
    /// writes: the bytes in it are the stream as long as the consumer is
    /// less than a lap behind, and consume() says whether they were.
    static std::span<const uint8_t> read_span() {
        if constexpr (has_rx_engine) {
            m_rx_drained = true;   // before the look (m_rx_drained says why)
            look_brings_watch();
            const std::span<const uint8_t> run = m_rx.read_span();
            if (!run.empty()) {
                m_rx_drained = false;
            }
            return run;
        } else {
            return m_rx.read_span();
        }
    }

    /// Release the first `count` bytes of read_span(), oldest first, clamped
    /// to what is queued. With a receive engine it answers whether the run
    /// was intact when it was read - false when the channel wrote over it
    /// while it was held, which the ring counts in rx_overruns() and skips.
    static auto consume(uint32_t count) {
        if constexpr (has_rx_engine) {
            return m_rx.consume(count);
        } else {
            constexpr uint32_t most = decltype(m_rx)::capacity();
            m_rx.consume(static_cast<typename decltype(m_rx)::index_t>(count < most ? count : most));
        }
    }

    /// Bytes waiting in the receive ring now; one load, any context.
    static auto rx_pending() { return m_rx.count(); }

    /// The skip epoch: it moves whenever the line carried something the
    /// receive ring will not deliver, since the program started, never
    /// cleared (modulo 2^32) - util/stream.hpp's SkippingSource, the epoch
    /// util/line_reader.hpp compares at every run. Without an engine: the
    /// SkipRing's skips, one at the consumer's look after a character a
    /// full ring refused or FE/PE dropped, or an overrun - the ring
    /// discarding what it held. With one: the ring's skips (a lap missed,
    /// a held run refused - a character apiece) plus m_rx_lost - one for
    /// each ORE, FE or PE the channel never took and each restart after a
    /// transfer error, counted when the vector sees them, so the line torn
    /// is the one begun when the consumer next looks, which is the one the
    /// error cut when the consumer keeps up with its edges. An overrun
    /// counts one however many characters it cost - the receiver cannot
    /// tell (measured on the STM32G0: 60916 frames lost at 6.4 Mbaud under
    /// a starved ring, the epoch moved 20016 times, never fewer than the
    /// gaps).
    static uint32_t rx_skips() {
        if constexpr (has_rx_engine) {
            return m_rx.skips() + m_rx_lost;
        } else {
            return m_rx.skips();
        }
    }

    /// The wire is idle: nothing queued, no block in flight, and TC - the
    /// last frame's stop bit off the pad, the TXFIFO empty with it in FIFO
    /// mode (33.5.5, step 8). TC cannot answer from a frame before the
    /// current one: the handler's TDR store clears it (33.8.10), and a
    /// transmit block clears it through ICR when it starts (pump_tx(),
    /// 33.5.19's step 6), so a TC standing from the previous block is
    /// gone before the block's first frame. With `driver_enable` TC rises as
    /// DE falls, the deassertion time over: a port found idle has let the
    /// bus go.
    static bool tx_idle() {
        if constexpr (has_tx_engine) {
            return m_tx.empty() && !TxEngine::busy() && (S::status() & UsartFlag::tc) != 0u;
        } else {
            return m_tx.empty() && (S::status() & UsartFlag::tc) != 0u;
        }
    }

    /// The bytes write_bulk() would take now: the transmit ring's free
    /// count (util/stream.hpp's RoomSink). Main context, the ring's
    /// producer; one read of the consumer's index, never waits. Without
    /// an engine the room grows as the handler moves the ring into TDR
    /// (a byte an entry, or as much as TXFNF lets through with the FIFO
    /// on); with one, a block holds its run in the ring until its
    /// completion, so the room grows a block at a time.
    static uint32_t tx_room() { return m_tx.room(); }

    /// The transmit ring's capacity: tx_room() when nothing is queued, the
    /// most a writer can ever find free (util/line_writer.hpp keeps its
    /// stages within it).
    static constexpr uint32_t tx_capacity() { return decltype(m_tx)::capacity(); }

    /// The transmit edge, told once (util/stream.hpp's EdgeSink): true when the
    /// transmitter has run the ring dry since the last true, the read clearing
    /// it. Raised by isr() on the transmit entry that finds the ring empty and
    /// disarms - the last byte in the shift register, or the last ones in the
    /// TXFIFO with the FIFO on - and, with a transmit engine, by dma_isr() on
    /// the completion that leaves the ring empty: the glue reads it right after
    /// that body, in the same vector (the instance's, or the transmit
    /// channel's). From main context the read is safe too, while that context
    /// is the ring's one producer: only a write it makes can arm the next edge.
    [[gnu::always_inline]] static bool tx_drained() {
        const bool drained = m_tx_drained;
        if (drained) {
            m_tx_drained = false;
        }
        return drained;
    }

    /// The receive ring's losses to a consumer that did not keep up:
    /// without an engine, each byte a full ring refused; with one, each
    /// lap of the channel's ring written over unread bytes and each run
    /// written over while it was held - a skip apiece (util/ring.hpp's
    /// HardwareRing::overruns()).
    static uint8_t rx_overruns() {
        if constexpr (has_rx_engine) {
            const uint32_t n = m_rx.overruns();
            return n > 0xFFu ? uint8_t{0xFF} : static_cast<uint8_t>(n);   // saturating
        } else {
            return m_rx_overruns;
        }
    }
    static uint8_t frame_errors() { return m_frame_errors; }
    static uint8_t parity_errors() { return m_parity_errors; }
    static uint8_t noise_errors() { return m_noise_errors; }
    static uint8_t hw_overruns() { return m_hw_overruns; }

    /// How many times the receive engine's vector presented the receive
    /// request anew - the FIFO wedge's cure fired (isr(), and the class
    /// comment's "The FIFO stays on under a receive engine"). A healthy
    /// stream never moves it; a
    /// channel starved past a character time may. Always 0, and free,
    /// without a receive engine or without the FIFO.
    static uint8_t rx_kicks() {
        if constexpr (rx_kick) {
            return m_rx_kicks;
        } else {
            return 0;
        }
    }

    /// How many times WUF was seen in the handler - the only way to tell
    /// "the USART brought the core out of Stop" from "something else
    /// did and a byte happened to be there". Always 0, and free, without
    /// the wake option.
    static uint8_t wakes() {
        if constexpr (opts.wake_from_stop != UsartWakeSource::none) {
            return m_wakes;
        } else {
            return 0;
        }
    }

    /// DMA blocks this transport threw away because the controller had
    /// stopped running them (a transfer error disables a channel in
    /// hardware, RM0444 10.4.7). Always 0, and free, without an engine.
    static uint8_t dma_faults() {
        if constexpr (has_tx_engine || has_rx_engine) {
            return m_dma_faults;
        } else {
            return 0;
        }
    }

    /// Every counter above back to zero. Main context; a handler that runs
    /// between two of the stores may bump one, which is then kept.
    static void clear_errors() {
        if constexpr (has_rx_engine) {
            m_rx.clear_overruns();
        } else {
            m_rx_overruns = 0;
        }
        m_frame_errors = 0;
        m_parity_errors = 0;
        m_noise_errors = 0;
        m_hw_overruns = 0;
        if constexpr (rx_kick) {
            m_rx_kicks = 0;
        }
        if constexpr (opts.wake_from_stop != UsartWakeSource::none) {
            m_wakes = 0;
        }
    }

    /// Put everything back: the interrupt line let go (disabled, unless
    /// another port that is up shares it: the program's vector then still
    /// calls this port's isr(), which reads a block behind a closed clock
    /// gate and finds no flag), instance disabled, pads to
    /// analog, bus clock off - no reset pulse: init() starts from one
    /// (docs/design/dma.md, the release contract), which withdraws a DMA
    /// request this release left behind, its enable still set, before a
    /// channel is armed again. The rings are dropped, the bytes still
    /// queued with them: a program that wants them on the wire waits for
    /// tx_idle() first. Main context; no wait of its own - an engine's
    /// stop() waits as its family's controller asks (the STM32H5's GPDMA
    /// suspends a running channel before its reset, a bounded wait for the
    /// transfer on the bus, stm32h5/dma.hpp).
    ///
    /// The instance stops before its channels: a receive ring never ends,
    /// and 10.4.5 stops a circular channel by stopping the peripheral's
    /// requests first and disabling the channel after.
    static void release() {
        Line::give(m_line_held);
        S::enable(false);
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
        if constexpr (opts.driver_enable) {
            Chip::template Pad<opts.de_pin>::release();
        }
        if constexpr (opts.rts) {
            Chip::template Pad<opts.rts_pin>::release();
        }
        if constexpr (opts.cts) {
            Chip::template Pad<opts.cts_pin>::release();
        }
        if constexpr (opts.wake_from_stop != UsartWakeSource::none) {
            (void)S::wake_line(false);
        }
        S::bus_clock(false);
        if constexpr (has_rx_engine) {
            // The stopped channel's count stays where it was and is the ring's
            // head, so the tail goes to it: clear()'s two zeros would show the
            // bytes of the last lap as unread.
            (void)m_rx.consume(RxRing::type::size);
            m_rx_behind = false;   // a shared vector's entry finds a closed port
        } else {
            m_rx.clear();
        }
        m_tx.clear();
    }

private:
    static inline volatile uint8_t m_wakes = 0;

    /// Whether the receiver holds a character on its way to the ring: the
    /// handler's to take, or the channel's.
    static bool rx_holds() { return S::flag(UsartFlag::rxne); }

    /// set_baud()'s tail, the instance known running: the refusals that
    /// write nothing, then BRR with the instance stopped around it.
    ///
    /// 33.8.1 asks for the DMA channel to be disabled before UE falls, for
    /// UE resets the requests with the flags. The receive engine's channel
    /// stays armed all the same: a channel stopped can only begin its ring
    /// anew (10.4.5 has no suspend and resume), and the characters unread
    /// in it would be gone. What the rule guards against is a request taken
    /// back under the channel, and none stands here: RXNE is down, the
    /// refusal above.
    static BaudChange write_baud(const Divisor& reg, uint32_t baud) {
        if (!reg) {
            return BaudChange::unreachable;
        }
        if (!tx_idle() || rx_holds()) {
            return BaudChange::busy;
        }
        S::enable(false);
        S::regs().BRR = *reg;
        S::enable(true);
        m_baud = baud;
        return BaudChange::done;
    }

    /// Whether a change of the program's clock moves this instance's
    /// divisor at all (the table's follows_core).
    static constexpr bool follows_sysclk = Chip::follows_core(opts.kernel_clock);

    /// The divisor this instantiation's oversampling asks for.
    static constexpr Divisor divisor_for(uint32_t ker_hz, uint32_t baud) {
        if constexpr (opts.over8) {
            return S::brr_for_over8(ker_hz, baud);
        } else {
            return S::brr_for(ker_hz, baud);
        }
    }

    /// The clock tag's rate a caller hands in, turned into what the
    /// divisor divides: the argument itself for the default options.
    static constexpr uint32_t baud_clock(uint32_t hz) {
        if constexpr (follows_sysclk) {
            return usart_kernel_hz(hz, opts.prescaler);
        } else {
            (void)hz;
            constexpr uint32_t fixed_hz = Chip::fixed_kernel_hz(opts.kernel_clock);
            static_assert(fixed_hz != 0u,
                          "brio Uart: this kernel clock's rate is the clock type's to say "
                          "(the table's fixed_kernel_hz is 0 for it) - call the verb with "
                          "the clock tag, set_baud(clock, baud), can_baud(clock, baud), "
                          "actual_baud(clock), rather than with a rate");
            return usart_kernel_hz(fixed_hz, opts.prescaler);
        }
    }

    /// baud_clock() for a caller that has the clock type in hand (init()
    /// and the clock-tag forms of the baud verbs). It is baud_clock() for
    /// a kernel clock that follows the core or has a fixed rate; for one
    /// whose fixed rate is 0 it asks the clock type (kernel_clock_hz<Clock>),
    /// refusing at compile time a clock that does not run under it.
    template <typename Clock>
    static constexpr uint32_t baud_clock_for(uint32_t hz) {
        if constexpr (follows_sysclk || Chip::fixed_kernel_hz(opts.kernel_clock) != 0u) {
            return baud_clock(hz);
        } else {
            (void)hz;
            static_assert(UsartV4ChipClock<Chip, Clock>,
                          "brio Uart: the family's table does not say what its kernel clocks "
                          "are worth for this clock type");
            constexpr uint32_t ker_hz = Chip::template kernel_clock_hz<Clock>(opts.kernel_clock);
            static_assert(ker_hz != 0u,
                          "brio Uart: this kernel clock does not run under the program's "
                          "clock type (the family's clock task does not start it; on the "
                          "STM32H5 a PLL output runs where the Clock type's PllOutputs names "
                          "its rate) - the port would be dead");
            return usart_kernel_hz(ker_hz, opts.prescaler);
        }
    }

    /// Which transmit condition this transport rides, and how it is
    /// armed and disarmed. Without the FIFO it is TXE (TXEIE); with it,
    /// TXFT (TXFTIE) at the transmit threshold - by default the FIFO run
    /// empty - and TXFNF where the threshold is `none`.
    static constexpr bool tx_on_threshold =
        fifo_mode && opts.tx_threshold != UartFifoThreshold::none;

    /// write_bulk()'s copy into the ring's free run. THE RUNTIME'S memcpy
    /// WHERE ITS FIXED COST PAYS, the byte loop below it: a run of
    /// `copy_crossover` bytes or more goes to memcpy whatever its
    /// alignment, the family's measured crossover (on the STM32G0's
    /// Cortex-M0+ at 64 MHz and two wait states, 24 bytes:
    /// docs/st/usart_v4.md, "What it costs"). The loop takes the rest:
    /// two pointers and no index, the test at the bottom, a load, a store,
    /// two steps and one branch a byte. `n` is at least one.
    static constexpr uint32_t copy_crossover = Chip::copy_crossover;
    [[gnu::always_inline]] static void copy_run(uint8_t* to, const uint8_t* from, uint32_t n) {
        // A ring shorter than copy_crossover never takes memcpy: the test's
        // first half is a constant, and no copy is compiled past the
        // ring's end.
        if (tx_size >= copy_crossover && n >= copy_crossover) {
            std::memcpy(to, from, n);
            return;
        }
        uint8_t* const end = to + n;
        do {
            *to++ = *from++;
        } while (to != end);
    }

    /// The three per-character error flags counted (the caller cleared
    /// them): FE and PE drop the character, NE keeps it.
    [[gnu::always_inline]] static void count_errors(uint32_t err) {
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

    /// Drain the RXFIFO into the ring, from the entry's own ISR read `s`
    /// on: per character one ISR load and its test, one RDR load and the
    /// ring's push, inline - the error flags tested on the ISR word
    /// already in hand and served off the character's path. The ring's
    /// edge is read across the whole entry, empty at its start and not at
    /// its end, since nothing consumes while a handler runs.
    ///
    /// 33.5.4: the RXFIFO carries PE/NE/FE WITH EACH ENTRY and ISR reports
    /// the flags of the entry AT THE HEAD - so ISR is re-read before every
    /// RDR, or the attribution slides by one and a good byte inherits its
    /// neighbour's framing error. AND THE FLAGS ARE CLEARED BEFORE THE RDR
    /// READ THAT POPS THEIR ENTRY: a flag the next entry also carries is
    /// the same ISR bit, standing, and a clear after the pop takes the next
    /// entry's flag with it - measured from a foreign sender, six frames
    /// of the wrong parity drained from the FIFO counted three, every other
    /// one delivered as good; the clear first,
    /// six of six.
    ///
    /// A character the ring refuses or FE or PE drops is reported to the
    /// ring where it is met, on its rare path: where in the stream it fell
    /// is nobody's business, since the consumer's look after it skips
    /// everything queued (util/ring.hpp's SkipRing), and nothing is kept
    /// across the loop for it.
    [[gnu::always_inline]] static bool receive_fifo(auto& r, uint32_t s) {
        const bool was_empty = m_rx.empty();
        for (;; s = r.ISR) {
            if ((s & UsartFlag::rxne) == 0u) {
                break;
            }
            take(r, s);
        }
        return was_empty && !m_rx.empty();
    }

    /// The character at the RXFIFO's head, `s` the ISR word read for it.
    [[gnu::always_inline]] static void take(auto& r, uint32_t s) {
        const uint32_t err = s & (UsartFlag::fe | UsartFlag::ne | UsartFlag::pe);
        if (err != 0u) [[unlikely]] {
            r.ICR = err;   // BEFORE the RDR read: the next entry's flags are its own
            const uint8_t b = static_cast<uint8_t>(r.RDR & m_data_mask);
            count_errors(err);
            if ((err & (UsartFlag::fe | UsartFlag::pe)) == 0u) {
                keep(b);
            } else {
                m_rx.lost();
            }
            return;
        }
        keep(static_cast<uint8_t>(r.RDR & m_data_mask));   // the format's data bits alone
    }

    /// One received character into the ring, or counted as the ring's
    /// overrun and reported lost.
    [[gnu::always_inline]] static void keep(uint8_t b) {
        if (!m_rx.push(b)) [[unlikely]] {
            bump(m_rx_overruns);
            m_rx.lost();
        }
    }

    /// A look at the receive ring: the watch comes back first if it is down
    /// (the class comment), its entry counting an overrun that stood
    /// meanwhile; and a channel left behind at the line's IDLE has the
    /// vector come back while a character waits (m_rx_behind). A load for
    /// each, and nothing at all without a receive engine. The caller has set
    /// m_rx_drained.
    [[gnu::always_inline]] static void look_brings_watch() {
        if constexpr (rx_kick) {
            if (m_rx_parked) {
                unpark_rx();
            }
        }
        if constexpr (has_rx_engine) {
            if (m_rx_behind) {
                recall_rx();
            }
        }
    }

    /// RXNEIE up for a channel left behind. Masked for the decision: an
    /// entry between the test and the store clears the flag, and RXNEIE
    /// raised after it would have nobody to lower it. Out of line: a starved
    /// channel's path, not every look's.
    [[gnu::noinline]] static void recall_rx() {
        typename Chip::Guard guard;
        if (m_rx_behind) {
            S::rxne_interrupt(true);
        }
    }

    /// The watch back up. Masked for the decision alone, against a vector
    /// doing the same, so a look and a mark cannot both store.
    static void unpark_rx() {
        typename Chip::Guard guard;
        if (m_rx_parked) {
            m_rx_parked = false;
            m_rx_watch_entries = 0;
            S::rx_watch_interrupts(true);
        }
    }

    static void disarm_tx() {
        if constexpr (tx_on_threshold) {
            S::tx_threshold_interrupt(false);
        } else {
            S::txe_interrupt(false);
        }
    }
    static bool tx_armed() {
        if constexpr (tx_on_threshold) {
            return (S::regs().CR3 & Cr3::txftie) != 0u;
        } else {
            return S::txe_interrupt();
        }
    }

    /**
     * Hand the transmit engine the ring's next contiguous run, if it is
     * free to take one.
     *
     * THE MASK COVERS THE CLAIM AND NOTHING ELSE. Two contexts start
     * blocks - the thread through write_byte()/write_bulk() and the
     * channel's completion through dma_isr() - so the engine's busy flag
     * is taken under the guard, a test-and-set of a few instructions.
     * Everything after it runs unmasked, and that is safe on this
     * controller for a reason the claim itself carries: an engine that
     * was free has no block in flight, so no completion, error or
     * consume() can arrive under the programming, and the ring's read
     * side is this call's until the block is enabled. A claim that finds
     * the ring empty (the handler's call after the last run) is given
     * back.
     *
     * NOTHING KICKS THE FIRST BEAT, AND THAT IS THIS CONTROLLER'S OWN
     * FACT. A controller that latched a trigger on the RISE would need
     * to be asked whether the peripheral's request was already standing
     * and software-triggered if it was. On the STM32G0 RM0444 10.4.3's
     * handshake is level-driven: the channel is enabled, it sees TXE
     * asserted, it writes TDR. On the STM32H5's GPDMA a block started
     * over a standing TXFNF moves at once too (docs/stm32h5/dma.md, "The
     * release contract here"). Measured rather than assumed, because a wrong
     * answer is a transmitter that never starts.
     */
    static void pump_tx() {
        if constexpr (has_tx_engine) {
            {
                typename Chip::Platform::CriticalSection cs;
                if (!TxEngine::claim()) {
                    return;
                }
            }
            auto run = m_tx.read_span();
            if constexpr (tx_size > 0xFFFFu) {
                // CNDTR counts to 65535: a ring that big hands a longer
                // run over in two blocks.
                if (run.size() > 0xFFFFu) {
                    run = run.first(0xFFFFu);
                }
            }
            if (run.empty()) {
                TxEngine::unclaim();
                return;
            }
            // 33.5.19, step 6: TC cleared before the channel starts, so
            // tx_idle() never reads the previous block's stop bit as this
            // one's - the channel's TDR stores are not the software clear.
            S::clear_flags(UsartClear::tc);
            if (!TxEngine::launch(run)) {
                TxEngine::unclaim();
            }
        }
    }

};

// ---- the chapter's other personalities -----------------------------------------
//
// Each of these is a polled task over the resource, with no ring and no
// interrupt of its own: they are protocol shapes, not byte transports,
// and every one of them is used a few characters at a time. Their verbs
// are the main context's; a send() or drain() waits, polling a flag,
// and gives up after `spins` turns rather than hanging the caller. A
// ring-fed version of any of them is a Uart with the right options plus
// that shape's own configure() call.

/**
 * SyncHost<n, pins, ck>: the synchronous master of 33.5.14 - the
 * asynchronous transmitter with a CK output beside it, so the data on TX
 * is clocked.
 *
 * What is built and what is not. The master's CK generation, its
 * polarity, its phase and LBCL (the clock pulse on the last data bit)
 * are all here and are all observable on the CK pad with no peer at all.
 * The data path is declined: a synchronous link needs something at the
 * other end to clock, and no such link has been run. The
 * slave half (CR2.SLVEN, DIS_NSS and the underrun flag UDR) is not
 * built: neither this task nor the resource has a verb for it.
 */
template <UsartV4Chip C, uint8_t n, UsartV4Pins<typename C::PinSel> pins, typename C::PinSel ck>
struct UsartV4SyncHost {
    using S = UsartV4<C, n>;
    static_assert(S::has_synchronous_mode,
                  "brio SyncHost: this instance has no synchronous mode (on the STM32G0 "
                  "every USART has it, RM0444 table 184 giving it to the FULL and the "
                  "BASIC column; on the STM32H5 only the full ones) - and no LPUART has "
                  "a CK output at all");
    static_assert(ck.valid(), "brio SyncHost: the CK pad must be a real pin");

    UsartV4SyncHost() = delete;
    using Resource = S;

    /// Up at `baud` with the clock output `sync` describes, on PCLK; the
    /// three pads claimed. False when the rate has no divisor or the
    /// resource refuses a write. A setup verb, after the clock task.
    template <typename Clock>
    static bool init(Clock clock, uint32_t baud, const SyncConfig& sync,
                     const UartFormat& format = {}) {
        static_assert(clock_follows<Clock, UsartV4SyncHost>(),
                      "brio SyncHost: no commit() - a dynamic clock is refused");
        const std::optional<uint16_t> reg = usart_brr(clock_hz(clock), baud);
        if (!reg) {
            return false;
        }
        S::bus_clock(true);
        S::reset();
        (void)S::kernel_clock(C::KernelClock::pclk);
        if (!S::configure(format, *reg)) {
            return false;
        }
        if (!S::synchronous(sync)) {
            return false;
        }
        C::template Pad<pins.tx>::function(pins.tx.function);
        C::template Pad<pins.rx>::function(pins.rx.function, {.pull = C::PinPull::up});
        C::template Pad<ck>::function(ck.function);
        S::enable(true);
        return true;
    }

    /// One character out, polled: waits for TXE up to `spins` turns, false
    /// when it never came. The CK pulses come with it.
    static bool send(uint8_t b, uint32_t spins = 200'000u) {
        while ((S::status() & UsartFlag::txe) == 0u) {
            if (spins-- == 0u) {
                return false;
            }
        }
        S::write_data(b);
        return true;
    }
    /// Wait for the transmission to be complete on the wire (TC), up to
    /// `spins` turns.
    static bool drain(uint32_t spins = 400'000u) {
        while ((S::status() & UsartFlag::tc) == 0u) {
            if (spins-- == 0u) {
                return false;
            }
        }
        return true;
    }

    static void release() {
        S::enable(false);
        S::reset();
        C::template Pad<pins.tx>::release();
        C::template Pad<pins.rx>::release();
        C::template Pad<ck>::release();
        S::bus_clock(false);
    }
};

/**
 * IrdaLink<n, pins>: the SIR ENDEC of 33.5.18 - a 3/16-of-a-bit pulse
 * for every zero on the way out and an RZI decoder on the way in.
 *
 * The prescaler is both the low-power divisor and the receive glitch
 * filter, and it may not be zero (the chapter says the encoder/decoder
 * "doesn't work when PSC = 0"); the stop bits must be one, and the
 * chapter's exclusions - LINEN, CLKEN, SCEN, HDSEL - are refused by the
 * resource rather than written over.
 *
 * It is half duplex by physics and the chapter says so: while the
 * encoder is busy the decoder ignores the line. The pads stay two -
 * IrDA_OUT is the TX pad and IrDA_IN the RX pad - because the ENDEC sits
 * between the USART and the transceiver, not between the USART and the
 * pin.
 *
 * The line inversions are init()'s, and so is the moment the TX pad joins
 * the block. "The transmit encoder output has the opposite polarity to
 * the decoder input" (33.5.18), so two ST ENDECs facing each other need
 * one inversion each way, and TXINV/RXINV act on the SIR side (measured,
 * docs/stm32g0/usart.md); both are UE-protected, so they go in before the
 * enable. And a TX pad that sits on the block while it is reset and
 * configured puts a low on the line that a far decoder of an inverted
 * link takes as a start - an 0xFF frame, measured on the far F446 in
 * every leg, with the inversions written before the enable or after it
 * alike, and in none once the pad waited. So the pad is held at the
 * line's idle by a pull (high inverted, low not: "the SIR output is in
 * low state when Idle") and handed over once TEACK says the transmitter
 * is up.
 */
struct IrdaInversion {
    bool tx = false;   ///< CR2.TXINV: the encoder's output idles high, a zero a low pulse
    bool rx = false;   ///< CR2.RXINV: the decoder reads a high pulse as a zero
};

template <UsartV4Chip C, uint8_t n, UsartV4Pins<typename C::PinSel> pins>
struct UsartV4IrdaLink {
    using S = UsartV4<C, n>;
    static_assert(S::has_irda_mode,
                  "brio IrdaLink: this instance has no IrDA ENDEC (the family's "
                  "implementation table: a FULL instance's on the STM32G0, RM0444 table 184)");
    static_assert(pins.valid(), "brio IrdaLink: two real, different pads");

    UsartV4IrdaLink() = delete;
    using Resource = S;
    using TxPin = typename C::template Pad<pins.tx>;

    /// Up at `baud` as `cfg` says, the line inverted as `inv` says. False
    /// when the rate has no divisor or the resource refuses a write; the
    /// TX pad is then left held at its idle, not on the block.
    template <typename Clock>
    static bool init(Clock clock, uint32_t baud, const IrdaConfig& cfg,
                     UartParity parity = UartParity::none, IrdaInversion inv = {}) {
        static_assert(clock_follows<Clock, UsartV4IrdaLink>(),
                      "brio IrdaLink: no commit() - a dynamic clock is refused");
        const std::optional<uint16_t> reg = usart_brr(clock_hz(clock), baud);
        if (!reg) {
            return false;
        }
        TxPin::input(inv.tx ? C::PinPull::up : C::PinPull::down);
        S::bus_clock(true);
        S::reset();
        (void)S::kernel_clock(C::KernelClock::pclk);
        // 33.5.18: one stop bit, and OVER8 = 0 (equation 2 of 33.5.7).
        const UartFormat format{.bits = UartBits::eight, .parity = parity, .stop_bits = 1};
        if (!S::configure(format, *reg)) {
            return false;
        }
        // With a parity the word is seven data bits and the parity bit,
        // which RDR gives as bit 7 (RM0444 33.5.12): receive() hands on the data
        // bits alone.
        data_mask_ = uart_data_mask(format);
        if (!S::irda(cfg)) {
            return false;
        }
        if ((inv.tx || inv.rx) && !S::invert(inv.tx, inv.rx, false)) {
            return false;
        }
        C::template Pad<pins.rx>::function(pins.rx.function, {.pull = C::PinPull::up});
        S::enable(true);
        // TEACK: "set ... when the Transmit Enable value is taken into
        // account" (33.8.9); the bound only keeps a block that never
        // answers from hanging the call.
        for (uint32_t k = 100'000u; (S::status() & UsartFlag::teack) == 0u && k != 0u; --k) {
        }
        TxPin::function(pins.tx.function);
        return true;
    }

    /// One character out, polled: waits for TXE up to `spins` turns.
    static bool send(uint8_t b, uint32_t spins = 200'000u) {
        while ((S::status() & UsartFlag::txe) == 0u) {
            if (spins-- == 0u) {
                return false;
            }
        }
        S::write_data(b);
        return true;
    }
    /// Wait for TC, the last pulse out, up to `spins` turns.
    static bool drain(uint32_t spins = 400'000u) {
        while ((S::status() & UsartFlag::tc) == 0u) {
            if (spins-- == 0u) {
                return false;
            }
        }
        return true;
    }
    /// One character in, if one has arrived; never waits. The character
    /// is the format's data bits alone - with a parity, the seven below
    /// the parity bit RDR carries as bit 7. The error flags travel with
    /// it in `flags` (UsartFlag's receive_errors), exactly as in the
    /// non-FIFO view of the plain receiver, and are cleared here.
    static std::optional<uint8_t> receive(uint32_t& flags) {
        const uint32_t st = S::status();
        if ((st & UsartFlag::rxne) == 0u) {
            return std::nullopt;
        }
        flags = st & UsartFlag::receive_errors;
        if (flags != 0u) {
            S::clear_flags(flags);   // BEFORE the read that frees RDR: the next character's are its own
        }
        return static_cast<uint8_t>(S::read_data() & data_mask_);
    }

    static void release() {
        S::enable(false);
        S::reset();
        C::template Pad<pins.tx>::release();
        C::template Pad<pins.rx>::release();
        S::bus_clock(false);
    }

private:
    /// The format's data bits (uart_data_mask()), written by init().
    static inline uint8_t data_mask_ = 0xFFu;
};

/**
 * AutoBaud<n>: the detector of 33.5.9, as the three-step protocol it is
 * - state a non-zero BRR, arm a pattern, wait for ABRF and then read
 * what the silicon put in BRR.
 *
 * It is a view and not a transport: it configures nothing about the
 * frame and claims no pad, because the whole point is to run it on a
 * receiver that is already up. The caller arms it, feeds the line a
 * character of the right shape, and asks. Main-context verbs; only
 * wait() waits, and it is bounded.
 *
 * Under LIN it is armed on the break, not before it. Armed first, the
 * break is its first character: its start bit is all thirteen zero
 * bits, LBDF never rises and the detector ends in ABRE (measured from a
 * foreign master, docs/stm32g0/usart.md). A LIN
 * slave therefore keeps its nominal rate, takes LBDF, and arms inside
 * the delimiter - UE cleared, arm(), UE set - so the sync field is what
 * the detector measures.
 */
template <UsartV4Chip C, uint8_t n>
struct UsartV4AutoBaud {
    using S = UsartV4<C, n>;
    static_assert(S::has_auto_baud_mode,
                  "brio AutoBaud: this instance has no automatic baud rate detection (the "
                  "family's implementation table: a FULL instance's on the STM32G0, RM0444 "
                  "table 184)");

    UsartV4AutoBaud() = delete;
    using Resource = S;

    /// Arm a mode. The instance must be disabled (CR2 is UE-protected)
    /// and BRR already non-zero - 33.5.9's own precondition, which the
    /// resource enforces (false, nothing written, otherwise).
    static bool arm(AutoBaudMode m) { return S::auto_baud(m); }
    static bool disarm() { return S::auto_baud_off(); }

    /// A new measurement on an already-armed detector, with the USART
    /// running: RQR.ABRRQ.
    static void restart() { S::auto_baud_restart(); }

    static bool done() { return (S::status() & UsartFlag::abrf) != 0u; }
    static bool failed() { return (S::status() & UsartFlag::abre) != 0u; }
    static uint16_t learned_brr() { return S::brr(); }
    /// What the learned divisor is worth at the kernel rate the caller
    /// states - the only way to compare a detection with the truth.
    static uint32_t learned_baud(uint32_t ker_hz) {
        return S::oversampling() ? usart_actual_baud_over8(ker_hz, S::brr())
                                 : usart_actual_baud(ker_hz, S::brr());
    }

    /// Poll until the detector has an answer, or the spins run out.
    /// True when ABRF rose AND ABRE stayed clear.
    static bool wait(uint32_t spins = 4'000'000u) {
        while (!done()) {
            if (spins-- == 0u) {
                return false;
            }
        }
        return !failed();
    }
};

/**
 * Smartcard<n, pad>: the ISO 7816-3 personality of 33.5.17 - 8 bits plus
 * parity, 1.5 stop bits, one wire on the TX pad, a guard time counted in
 * baud periods after the stop bit, an automatic NACK on a parity error
 * and up to seven retries.
 *
 * The pad is open drain with a pull-up, exactly as the half-duplex mode
 * asks, and for the same reason: the card drives the same wire. The
 * optional CK output is a second pad and a separate claim, because a
 * card that supplies its own clock does not want one.
 *
 * What a bench without a card can still see, and what this task is
 * shaped to let it see: the frame on the wire (the loop-back through the
 * driver's own receiver), the guard time as a delay of TC, the CK
 * frequency on its pad, and the NACK - which is a caller pulling the
 * line low during the 1.5 stop bit, since a NACK is nothing more.
 */
template <UsartV4Chip C, uint8_t n, typename C::PinSel pad,
          typename C::PinSel ck = typename C::PinSel{}>
struct UsartV4Smartcard {
    using S = UsartV4<C, n>;
    static_assert(S::has_smartcard_mode,
                  "brio Smartcard: this instance has no smartcard mode (a FULL instance's "
                  "RM0444 table 184, RM0440 table 370, RM0481 table 625)");
    static_assert(pad.valid(), "brio Smartcard: the single wire needs a real pad");

    UsartV4Smartcard() = delete;
    using Resource = S;

    /// Up at `baud` as `cfg` says, on PCLK, the wire (and the CK pad, if
    /// named) claimed. False when the rate has no divisor or the resource
    /// refuses a write. A setup verb, after the clock task.
    template <typename Clock>
    static bool init(Clock clock, uint32_t baud, const SmartcardConfig& cfg) {
        static_assert(clock_follows<Clock, UsartV4Smartcard>(),
                      "brio Smartcard: no commit() - a dynamic clock is refused");
        const std::optional<uint16_t> reg = usart_brr(clock_hz(clock), baud);
        if (!reg) {
            return false;
        }
        S::bus_clock(true);
        S::reset();
        (void)S::kernel_clock(C::KernelClock::pclk);
        // 33.5.17: 8 bits PLUS parity is M = 1 (nine bits including it),
        // and the parity is even.
        if (!S::configure({.bits = UartBits::nine, .parity = UartParity::even,
                           .stop_bits = 1},
                          *reg)) {
            return false;
        }
        if (!S::smartcard(cfg)) {
            return false;
        }
        // One wire, open drain, pulled up - the card and the USART share
        // it and neither may drive it high.
        C::template Pad<pad>::function(pad.function, {.pull = C::PinPull::up, .open_drain = true});
        if constexpr (ck.valid()) {
            C::template Pad<ck>::function(ck.function);
        }
        S::enable(true);
        return true;
    }

    /// One character out, polled: waits for TXE up to `spins` turns.
    static bool send(uint8_t b, uint32_t spins = 200'000u) {
        while ((S::status() & UsartFlag::txe) == 0u) {
            if (spins-- == 0u) {
                return false;
            }
        }
        S::write_data(b);
        return true;
    }
    /// Wait for TC, which in this mode rises only after the guard time
    /// (33.5.17), up to `spins` turns.
    static bool drain(uint32_t spins = 4'000'000u) {
        while ((S::status() & UsartFlag::tc) == 0u) {
            if (spins-- == 0u) {
                return false;
            }
        }
        return true;
    }
    /// TCBGT - "transmission complete before guard time", which is the
    /// flag that says the frame left and no NACK came back, without
    /// waiting for the guard time TC waits for.
    static bool complete_before_guard_time() {
        return (S::status() & UsartFlag::tcbgt) != 0u;
    }
    /// One character in, if one has arrived; never waits. The error flags
    /// come back in `flags` and are cleared here.
    static std::optional<uint8_t> receive(uint32_t& flags) {
        const uint32_t st = S::status();
        if ((st & UsartFlag::rxne) == 0u) {
            return std::nullopt;
        }
        flags = st & UsartFlag::receive_errors;
        if (flags != 0u) {
            S::clear_flags(flags);   // BEFORE the read that frees RDR: the next character's are its own
        }
        return S::read_data();
    }
    /// RTOR.BLEN's end-of-block flag (T = 1).
    static bool end_of_block() { return (S::status() & UsartFlag::eobf) != 0u; }

    static void release() {
        S::enable(false);
        S::reset();
        C::template Pad<pad>::release();
        if constexpr (ck.valid()) {
            C::template Pad<ck>::release();
        }
        S::bus_clock(false);
    }
};

} // namespace brio
