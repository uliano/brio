/*
 * sercom.hpp
 *
 * The SAM C21 SERCOM in USART mode (DS60001479M ch. 31, with the baud
 * generator and the pad matrix of the shared ch. 30) as a serial port for
 * a program: the console a program prints to, a line-oriented link, a
 * byte transport to another chip, or one of the shapes the USART offers
 * (RS-485, LIN, IrDA, a synchronous host or client, collision detection).
 *
 * The smallest use, the console on SERCOM5's PB30/PB31 (written out in
 * docs/samc21/sercom.md, "How to use it"): the two pads named with the
 * pins and PMUX function they come out on in a UartPads value,
 * `using Serial = brio::Uart<5, console_pads>`, the instance's vector
 * bound by the program to Serial::isr() (below), `Serial::init(clock,
 * 115200)` in main() after the clock task's init(), then print().
 *
 * Who calls what, and from where. init() and release() are setup verbs:
 * main(), after the clock task and before interrupts are enabled
 * globally; init() waits, bounded, for the instance's reset, enable and
 * CTRLB synchronizations and answers false when one did not complete, the
 * rate cannot be made at the clock's rate, or (with an engine) the DMAC
 * block or a channel would not reset. isr() is the interrupt
 * body: the program's handler for the instance's one vector calls it and
 * nothing else does, and it runs to completion like every interrupt
 * handler in brio; dma_isr() is the DMAC vector's body, for a transport
 * that holds engines, and tx_drained() is read by the
 * program's glue in the vector whose body raised it. The transmit verbs
 * (write_byte(), write_bulk(), tx_room(), and print() over them) and the
 * receive verbs (read_byte(),
 * read_bulk(), read_span() with consume()) belong to the main context -
 * setup, or the handler of an active object, a brio object with an event
 * queue the kernel serves one event at a time - and never to an interrupt
 * handler: each ring has one producer and one consumer, and the interrupt
 * body is the other end of both. Without an engine nothing here masks
 * interrupts (the transmit interrupt is armed by a plain INTENSET store,
 * which cannot race the handler's INTENCLR); with an engine, its
 * reservation is taken under the platform's critical section and the channel
 * programmed unmasked (pump_tx(), rearm_rx()), the enable itself masked
 * for its two stores (samc21/dmac.hpp). Nothing in the task waits
 * except init() above (set_baud() answers busy while a byte is still on
 * its way out, the drain being the caller's) and release(), which with the engine waits, bounded by that block's wire
 * time, for the transmit block in flight to end.
 * Storage: the rings are the task's own static arrays; write_bulk()
 * copies the caller's span, which is free again when it returns;
 * read_span() hands out the ring's own bytes, valid until consume()
 * releases them. The resource's configuring verbs are setup verbs with
 * no guard of their own.
 *
 * The header has the two strata the rest of this target uses:
 *
 *  Sercom<n>   the resource - a typed view of one instance's USART_INT
 *              register set: the bus and core clocks it needs before it
 *              answers at all, the reset/enable discipline with its
 *              SYNCBUSY waits, the whole configuration in one struct,
 *              the flag verbs, and the one combined interrupt question
 *              this core's single vector has to ask.
 *
 *  Uart<n, pads, rx_size, tx_size, TxEngine, RxEngine, Placement>
 *              the task - the interrupt-driven full-duplex byte
 *              transport every console sits on: two SPSC rings
 *              (util/ring.hpp, lock-free here: atomic_width is 4),
 *              error counters, an init() that speaks hertz, and the
 *              ByteSink/ByteSource surface print.hpp writes to.
 *
 * Scope. USART mode only. The resource speaks the chapter's
 * whole option space: every CTRLA.SAMPR regime (16x, 8x and 3x
 * arithmetic, 16x and 8x fractional, table 30-2), the sample adjustment,
 * the synchronous mode with an internal or an external XCK and either
 * polarity (31.6.2.3.1, the 8-bit BAUD of table 30-2), the IrDA coder
 * (31.6.3.3, ENC and RXPL), the four TXPO pinouts - TxD alone, RTS/CTS
 * handshaking (31.6.3.2) and RS-485's TE with its guard time (31.6.3.6) -,
 * the three frame families of CTRLA.FORM - the USART frame, the LIN
 * host's header generation (31.6.3.5, LINCMD, BRKLEN, HDRDLY) and break
 * detection with auto-baud (31.6.3.4) -, collision detection (31.6.3.7,
 * COLDEN, its erratum's clock rule enforced), start-of-frame detection
 * (31.6.3.9, SFDE with the interrupt it wakes on), and the two
 * directions switched at run time (CTRLB.TXEN/RXEN, 31.8.2). The task
 * above it is the console's: asynchronous, internal clock, 16x
 * arithmetic on generator 0. The SERCOM's other personalities are whole
 * chapters of their own and get their own headers - SPI host/client is
 * ch. 32 in samc21/spi.hpp, which reaches the registers through
 * Sercom<n>::spi_regs() and shares this class's per-instance facts
 * (clocks, NVIC line); I2C host/client is ch. 33, in samc21/i2c.hpp.
 * What the task does not carry is listed with its reasons in
 * docs/samc21/sercom.md.
 *
 * One interrupt vector, not two, whatever a two-vector transport would
 * lead one to expect. A SERCOM has exactly one line in the NVIC
 * (SERCOM5_IRQn = 14 here) shared by DRE, TXC, RXC, RXS, CTSIC, RXBRK and
 * ERROR - so the task offers one ISR body, Uart::isr(), which reads
 * INTFLAG, masks it with INTENSET (a raised flag nobody asked for must
 * not be acted on - DRE in particular reads 1 whenever the transmit
 * buffer is empty, which is most of the time) and serves whatever is
 * genuinely pending. The app binds exactly one vector (a vector left
 * unbound is the crt's weak alias of its silent spin, where the program
 * stops at the first received byte or the first armed transmit):
 *
 *   extern "C" void SERCOM5_Handler() {
 *       if (Serial::isr()) { brio::post<SerialLines>(brio::RxActivity{}); }
 *   }
 *
 * Synchronization is real here. SWRST, ENABLE and CTRLB cross into the
 * peripheral's own clock domain, and 31.8.10 promises an APB error for
 * a CTRLB write issued while the previous one is still in flight. Every
 * such write in this file is followed by a bounded wait (clock.hpp's
 * clock_wait, the same helper and the same discipline the clock tree
 * uses - it waits on a synchronization bit, whichever peripheral owns
 * it). A wait that times out is reported, never hung on.
 *
 * Pads are not pins. The SERCOM knows four pads and nothing else: which
 * pad carries TxD is CTRLA.TXPO, which one carries RxD is CTRLA.RXPO,
 * and those two fields are all this resource has to say about routing.
 * Which PIN a pad is bonded to, and through which PMUX function, is a
 * fact of the package's I/O multiplexing table - the device header's
 * PIN_P<pad><fn>_SERCOM<n>_PAD<k> symbols - and it is handed to the
 * task as the UartPads value below, whose two SercomPadPin members the
 * task turns into ordinary Pin<>::function() calls. A generic per-
 * package pad table is the same device-table job pin.hpp leaves open
 * for pin bonding, and it is equally not built here: naming the pin is
 * the application's, because only the board knows.
 *
 * TxD cannot go anywhere. CTRLA.TXPO (31.8.1) offers TxD on SERCOM
 * PAD[0] or PAD[2] and on no other pad, while RxD may be any of the
 * four. So a two-wire link is never free to swap its two pads: with the
 * console's PAD[0]/PAD[1] pair, PAD[0] is the transmitter and PAD[1] the
 * receiver, and "the other way round" is not a configuration the silicon
 * offers - it is a different pad pair. uart_pads_valid() refuses the
 * impossible one at compile time instead of letting it fail on the wire.
 * Note the device header's own naming trap: it calls TXPO = 0x1
 * `TXPO_PAD1_Val`, but that code puts TxD on SERCOM PAD[2] - the
 * enumerator names the code, not the pad. Everything below is named
 * after the pad the signal lands on.
 *
 * Facts that shape the code (DS60001479M 30.6.2.3, 31.5.1, 31.6.2.1,
 * 31.8.x, and errata DS80000740S, silicon rev F on the bench chip):
 *  - CTRLA, CTRLB and BAUD are enable-protected (31.6.2.1): a write
 *    while the peripheral is enabled is discarded. Everything that
 *    changes them here disables first;
 *  - the input pull of a SERCOM input pin can only be a pull-down
 *    (31.5.1): an idle RxD line has to be held high by whatever drives
 *    it, there is no internal pull-up to lean on;
 *  - STATUS carries the error bits of the character at the head of the
 *    two-deep receive FIFO and must be read before DATA (31.8.11);
 *    reading DATA is also what clears INTFLAG.RXC;
 *  - INTFLAG.TXC is cleared by writing DATA and set when the shifter
 *    has emptied with nothing new queued (31.8.8) - which makes it an
 *    exact "the last byte is on the wire" answer, and is why tx_idle()
 *    needs no timing guesswork;
 *  - erratum 1.17.15: the ERROR interrupt does not wake the device, and
 *    the documented work-around is to take the errors on RXC and read
 *    STATUS - which is what this driver does, so the ERROR interrupt is
 *    never enabled at all;
 *  - erratum 1.17.16: CTRLA.SWRST does nothing while CTRLA.ENABLE = 0.
 *    reset() therefore enables the instance first when it finds it
 *    disabled - see the comment there;
 *  - erratum 1.17.4: DBGCTRL.DBGSTOP does not actually halt transmission
 *    in Debug mode. The field is exposed and the erratum named, because
 *    a fact with no code behind it must at least be visible;
 *  - erratum 1.17.14 (standby over-consumption with RUNSTDBY = 0 and the
 *    receiver disabled) is a sleep-current fact: nothing here sleeps;
 *  - erratum 1.17.19: SWRST clears DBGCTRL too (see reset());
 *  - erratum 1.17.12: collision detection does not abort the transfer
 *    when the SERCOM's APB clock is not faster than its core clock - so a
 *    configuration with COLDEN is accepted only with the two rates stated
 *    and the APB's the higher (SercomClocks, configure());
 *  - erratum 1.17.2: in auto-baud mode a missing stop bit is flagged
 *    neither as ISF nor as FERR on silicon revisions B to E of the E, G
 *    and J parts - sercom_autobaud_checks_stop() answers it from the
 *    die's DID.REVISION;
 *  - erratum 1.10.4 (the DMAC's, concurrent channel triggers corrupting
 *    the write-back): the Uart has two optional engine slots filled by
 *    samc21/dmac.hpp's DmaTxEngine and DmaRxEngine, each a channel of the
 *    two an image may hold (docs/samc21/dmac.md, "The rule"), each claimed
 *    for this SERCOM's request when the program is compiled
 *    (sercom_dma_claimed(), below). A receive
 *    engine comes with a transmit engine and never alone, so the pair
 *    holds the whole budget and no channel of another owner runs beside
 *    it. No engine in the receive slot is the interrupt receiver.
 *
 * Where the hot paths run from. The flash runs behind two wait states at
 * 48 MHz (DS60001479M table 45-41), and both interrupt bodies are inline
 * in the vector that binds them, so a program that places that vector in
 * `.fast_text` runs them from SRAM whole, with no call (docs/samc21/
 * platform.md, "A handler in SRAM"). The Uart's placement, its last
 * template parameter (util/placement.hpp), moves one path for a program
 * that keeps the vector in the flash: dma_isr(), the engines' completions
 * with the next blocks' launches, one flattened instance in
 * SRAM under InRam (`.fast_text.brio`, copied with .data) - a call
 * through the linker's long-branch veneer that still comes out a tenth
 * shorter than the body inline in the flash. The per-byte isr() takes no
 * placement: as an InRam instance behind a flash vector the veneer and
 * the call's own frame ate what the fetch saved, a transmitted byte a
 * few cycles shorter and a received one a few longer (docs/samc21/
 * sercom.md). InRam on a Uart with no engine places nothing and is
 * refused.
 */

#pragma once

#include <stdint.h>

#include <concepts>
#include <cstddef>
#include <cstring>
#include <span>
#include <optional>

#include "sam.h"

#include "kernel/shared.hpp"
#include "samc21/clock.hpp"
#include "samc21/nvic.hpp"
#include "samc21/pin.hpp"
#include "samc21/platform.hpp"
#include "util/clock.hpp"
#include "util/dma_owner.hpp"
#include "util/placement.hpp"
#include "util/ring.hpp"
#include "util/stream.hpp"

namespace brio {

// =============================================================================
// Which instances exist
// =============================================================================

/// SERCOM instances on THIS device. The device header is the authority:
/// it declares an instance by defining its <INSTANCE>_REGS address, and
/// the count differs across the family (four on the E package, six on
/// the G and J). Every per-instance lookup below is gated on the same
/// symbols, so an instance that is not bonded never names a register.
#if defined(SERCOM5_REGS)
inline constexpr uint8_t sercom_count = 6;
#elif defined(SERCOM4_REGS)
inline constexpr uint8_t sercom_count = 5;
#elif defined(SERCOM3_REGS)
inline constexpr uint8_t sercom_count = 4;
#elif defined(SERCOM2_REGS)
inline constexpr uint8_t sercom_count = 3;
#else
inline constexpr uint8_t sercom_count = 2;
#endif

// =============================================================================
// Pads, pins and the frame
// =============================================================================

/// The four pads a SERCOM knows. RXPO takes any of them; TXPO does not
/// (see the file header).
enum class SercomPad : uint8_t { pad0 = 0, pad1 = 1, pad2 = 2, pad3 = 3 };

/// Where one pad is bonded on THIS board: a PORT pin and the PMUX
/// function that reaches the SERCOM from it. Both come from the device
/// header's I/O multiplexing symbols (PIN_PB30D_SERCOM5_PAD0 and its
/// MUX_ twin say "PB30, function D"); an application states them, and
/// may cross-check its statement against those very macros - see the
/// console app for the shape of that assertion.
struct SercomPadPin {
    char port = 'A';
    uint8_t pin = 0;
    PinFunction function = PinFunction::d;

    constexpr bool valid() const { return port_exists(port) && pin < 32u; }
};

/// A two-wire asynchronous link: which pad carries each direction, and
/// where those two pads come out.
struct UartPads {
    SercomPad tx = SercomPad::pad0;
    SercomPad rx = SercomPad::pad1;
    SercomPadPin tx_pin{};
    SercomPadPin rx_pin{};
};

/// TxD lives on PAD[0] or PAD[2] and nowhere else (CTRLA.TXPO, 31.8.1).
constexpr bool uart_tx_pad_exists(SercomPad p) {
    return p == SercomPad::pad0 || p == SercomPad::pad2;
}

/// The TXPO code that puts TxD on `p`. The two codes this driver can
/// use are the two that leave RTS/CTS/TE out of the picture.
constexpr uint8_t uart_txpo(SercomPad p) {
    return p == SercomPad::pad2
               ? static_cast<uint8_t>(SERCOM_USART_INT_CTRLA_TXPO_PAD1_Val)
               : static_cast<uint8_t>(SERCOM_USART_INT_CTRLA_TXPO_PAD0_Val);
}

/// RXPO is simply the pad number (31.8.1).
constexpr uint8_t uart_rxpo(SercomPad p) { return static_cast<uint8_t>(p); }

/// Where XCK lands for the TXPO code that puts TxD on `tx` (31.8.1's
/// table): PAD[1] beside a PAD[0] transmitter, PAD[3] beside a PAD[2]
/// one. The pad is the clock's in a synchronous configuration and in an
/// asynchronous one on an external clock, and unused otherwise.
constexpr SercomPad uart_xck_pad(SercomPad tx) {
    return tx == SercomPad::pad2 ? SercomPad::pad3 : SercomPad::pad1;
}

/// The LOOP-BACK pair: RxD on the very pad TxD drives, both directions
/// on one pin (31.6.3.8: "configure RXPO and TXPO to use the same data
/// pins for transmit and receive. The loop-back is through the pad, so
/// the signal is also available externally"). The receiver hears its own
/// transmitter with no wire - a loop at every rate the generator makes.
constexpr bool uart_pads_loop_back(const UartPads& p) {
    return p.tx == p.rx && p.tx_pin.port == p.rx_pin.port && p.tx_pin.pin == p.rx_pin.pin &&
           p.tx_pin.function == p.rx_pin.function;
}

/// Is this pad/pin pair something the silicon and the package can do?
/// The pad side is exact; the pin side is checked only as far as this
/// header can know it (the group exists, the pin number is in range) -
/// that a given PIN really reaches that PAD is the open device-table
/// question of the file header. Two directions on one pad are the
/// loop-back above, and only with one pin named twice.
constexpr bool uart_pads_valid(const UartPads& p) {
    return uart_tx_pad_exists(p.tx) && (p.tx != p.rx || uart_pads_loop_back(p)) &&
           p.tx_pin.valid() && p.rx_pin.valid();
}

/// CTRLB.CHSIZE (31.8.2). The codes are not the bit counts and are not
/// contiguous: the device header publishes no enumerators for them, so
/// the datasheet's own table is transcribed here.
enum class UartBits : uint8_t {
    eight = 0x0,
    nine = 0x1,
    five = 0x5,
    six = 0x6,
    seven = 0x7,
};

/// Parity is TWO registers: CTRLA.FORM turns the parity bit on, CTRLB
/// PMODE picks its sense. One enum here, because the two must agree and
/// only the driver can guarantee they do.
enum class UartParity : uint8_t { none, even, odd };

/// The frame, in the application's terms.
struct UartFormat {
    UartBits bits = UartBits::eight;
    UartParity parity = UartParity::none;
    bool two_stop = false;    ///< CTRLB.SBMODE (the receiver ignores it)
    /// CTRLA.DORD. A standard UART frame is LSB-FIRST on the wire, and
    /// that is what the chapter's own init sequence prescribes - but
    /// the BIT's reset value is MSB-first, so the default here must
    /// say it out loud. Bench-caught: with this defaulted false the
    /// banner arrived exactly bit-reversed (0x0D 0x0A 'S' read back as
    /// 0xB0 0x50 0xCA), every other register verified correct over SWD.
    bool lsb_first = true;
};

/// CTRLA.SAMPR (31.8.1): samples a bit, and which of the two baud
/// generators of table 30-2 divides the reference. The codes are the
/// register's; 0x5..0x7 are reserved and have no name here.
enum class UartSampling : uint8_t {
    x16_arithmetic = SERCOM_USART_INT_CTRLA_SAMPR_16X_ARITHMETIC_Val,
    x16_fractional = SERCOM_USART_INT_CTRLA_SAMPR_16X_FRACTIONAL_Val,
    x8_arithmetic = SERCOM_USART_INT_CTRLA_SAMPR_8X_ARITHMETIC_Val,
    x8_fractional = SERCOM_USART_INT_CTRLA_SAMPR_8X_FRACTIONAL_Val,
    x3_arithmetic = SERCOM_USART_INT_CTRLA_SAMPR_3X_ARITHMETIC_Val,
};

/// S of table 30-2: the samples one bit takes under `s`.
constexpr uint8_t uart_samples(UartSampling s) {
    switch (s) {
        case UartSampling::x8_arithmetic:
        case UartSampling::x8_fractional: return 8;
        case UartSampling::x3_arithmetic: return 3;
        default: return 16;
    }
}

/// The fractional generator: BAUD's top three bits are FP (31.8.4).
constexpr bool uart_fractional(UartSampling s) {
    return s == UartSampling::x16_fractional || s == UartSampling::x8_fractional;
}

/**
 * What CTRLA.TXPO puts BESIDE TxD (31.8.1's table). TxD alone is codes
 * 0x0 and 0x1, the pad UartPads::tx names choosing between them; the two
 * other codes both put TxD on PAD[0] and add an output on PAD[2]:
 *  - flow_control (0x2): RTS out on PAD[2], CTS in on PAD[3] - the
 *    receiver drives RTS high while it is disabled or its two-level
 *    buffer is full, and a character starts only while CTS reads 0
 *    (31.6.3.2). Asynchronous on the internal clock only;
 *  - rs485 (0x3): TE out on PAD[2], high from a frame's start bit to the
 *    end of its stop bit and for CTRLC.GTIME bit times more, TXC raised
 *    only once TE has fallen (31.6.3.6); XCK stays on PAD[1]. The USART
 *    frame formats only (FORM 0x0, 0x1).
 */
enum class UartPinout : uint8_t { plain, flow_control, rs485 };

/**
 * CTRLA.FORM's three frame families (31.8.1), the parity bit folded in
 * from UartFormat (0x0/0x1 and 0x4/0x5 differ in it alone):
 *  - usart: the plain frame;
 *  - lin_host (0x2): the transmitter generates a LIN header - a break of
 *    CTRLC.BRKLEN bit times, the 0x55 sync and the identifier - on
 *    lin_command()'s strobe (31.6.3.5); no parity variant exists;
 *  - auto_baud (0x4/0x5): the receiver takes a low of more than 11
 *    nominal bit times as a break (INTFLAG.RXBRK), times the 0x55 sync
 *    field after it and writes the rate it measured into BAUD and FP
 *    (31.6.3.4); a sync that is not 0x55 raises STATUS.ISF and leaves
 *    BAUD alone.
 * Both LIN families are asynchronous at 16x on the FRACTIONAL generator
 * (CTRLA.SAMPR = 0x1, 31.6.3.4 and 31.6.3.5): the measured rate is an
 * integer part and an eighth, BAUD and FP.
 */
enum class UartForm : uint8_t { usart, lin_host, auto_baud };

/**
 * CTRLB.SFDE and the interrupt the start-of-frame detector wakes the
 * device with - the three rows of 31.8.2's SFDE table that are not
 * reserved (SFDE with neither RXS nor RXC enabled is), so configure()
 * arms the interrupt enable each row names and the reserved row cannot
 * be written. The NVIC line stays the caller's.
 */
enum class UartStartOfFrame : uint8_t { off, wake_on_rxc, wake_on_rxs, wake_on_both };

/// CTRLB.LINCMD (31.8.2), a strobe in LIN host form: 0x1 sends a break
/// when DATA is next written (the sync and identifier are then the
/// caller's writes), 0x2 the whole header - break, sync, identifier - when
/// DATA is written with the identifier.
enum class LinCommand : uint8_t {
    none = SERCOM_USART_INT_CTRLB_LINCMD_NONE_Val,
    break_on_write = SERCOM_USART_INT_CTRLB_LINCMD_SOFTWARE_CONTROL_TRANSMIT_CMD_Val,
    header_on_write = SERCOM_USART_INT_CTRLB_LINCMD_AUTO_TRANSMIT_CMD_Val,
};

/// CTRLC.BRKLEN's four lengths (31.8.3), in bit times.
constexpr uint8_t lin_break_bits(uint8_t brklen) {
    return brklen == 0u ? 13u : brklen == 1u ? 17u : brklen == 2u ? 21u : 26u;
}

/// CTRLC.HDRDLY's delay from the break's end to the sync's start bit, in
/// bit times (31.8.3): 1, 4, 8 and 14.
constexpr uint8_t lin_break_to_sync_bits(uint8_t hdrdly) {
    return hdrdly == 0u ? 1u : hdrdly == 1u ? 4u : hdrdly == 2u ? 8u : 14u;
}

/**
 * The idle bit times between the sync's stop bit and the identifier's
 * start bit, AS THIS SILICON MAKES THEM: one less than the break-to-sync
 * delay at every HDRDLY - 0, 3, 7 and 13 -, measured on the bench die (rev
 * F, the header's own edges timed on its pad, test_samc_uart letter O,
 * docs/samc21/sercom.md). 31.8.3's table gives the sync-to-identifier
 * delay as 1, 4, 4 and 4: read as the gap, the first two rows are a bit
 * long; read with the stop bit counted in, the last two are 4 and 10 bits
 * short of the silicon. The function speaks the silicon.
 */
constexpr uint8_t lin_sync_to_id_gap_bits(uint8_t hdrdly) {
    return static_cast<uint8_t>(lin_break_to_sync_bits(hdrdly) - 1u);
}

/**
 * Erratum 1.17.2 (DS80000740S): in auto-baud mode a MISSING STOP BIT is
 * flagged neither as ISF nor as FERR on silicon revisions B to E of the
 * E, G and J parts; F and H flag it. `die_revision` is DSU DID.REVISION
 * (samc21/dsu.hpp, 0 = rev A): true where the check is the silicon's.
 */
constexpr bool sercom_autobaud_checks_stop(uint8_t die_revision) { return die_revision >= 5u; }

/// Everything one instance is configured with. `baud` is the BAUD
/// REGISTER value - sercom_uart_baud_reg() computes it from a reference
/// rate and a bit rate under the configuration's sampling, and
/// sercom_sync_baud_reg() the synchronous one: the resource speaks the
/// register, the task speaks hertz.
///
/// THE CLOCKING IS TWO BITS, KEPT AS TWO. CTRLA.CMODE chooses
/// asynchronous or synchronous framing, CTRLA.MODE the internal
/// generator or the XCK pad as the reference (31.6.2.3); all four
/// pairings are the chapter's. Synchronous on the internal clock is the
/// HOST (XCK an output at f_ref / (2 x (BAUD + 1)), the eight low bits of
/// BAUD); synchronous on an external clock the CLIENT (the shift
/// registers run on XCK itself, "up to the system frequency", BAUD
/// ignored); asynchronous on an external clock takes XCK as the baud
/// generator's reference. XCK's pad is uart_xck_pad(pads.tx), the pin
/// behind it the caller's (pads are the SERCOM's, pins are PORT's).
struct SercomUartConfig {
    UartPads pads{};
    UartFormat format{};
    uint16_t baud = 0;
    /// CTRLA.SAMPR. Asynchronous only: a synchronous configuration has
    /// nothing to sample and must leave it at its reset value.
    UartSampling sampling = UartSampling::x16_arithmetic;
    /// CTRLA.SAMPA (31.6.3.10): which three samples vote - 0 is 7-8-9 of
    /// 16 (3-4-5 of 8), each step two samples later (one of 8).
    uint8_t sample_adjust = 0;
    bool synchronous = false;         ///< CTRLA.CMODE
    bool external_clock = false;      ///< CTRLA.MODE = 0x0: the reference is XCK
    /// CTRLA.CPOL, synchronous only: TxD changes on the FALLING XCK edge
    /// and RxD is sampled on the rising one (0: the other way round).
    bool invert_clock = false;
    /// CTRLB.ENC (31.6.3.3): the IrDA coder - a 0 bit sent as a HIGH
    /// pulse of 3/16 of a bit, a LOW pulse of at least RXPL + 2 core
    /// clocks taken as a 0 on reception. Asynchronous at 16x arithmetic
    /// only.
    bool irda = false;
    uint8_t rx_pulse = 0;             ///< RXPL (31.8.5), IrDA only
    bool rx = true;                   ///< CTRLB.RXEN
    bool tx = true;                   ///< CTRLB.TXEN
    bool run_standby = false;         ///< CTRLA.RUNSTDBY (see erratum 1.17.14)
    bool immediate_overflow = false;  ///< CTRLA.IBON
    bool debug_stop = false;          ///< DBGCTRL.DBGSTOP (see erratum 1.17.4)
    /// CTRLA.TXPO beyond TxD's pad (UartPinout): RTS/CTS or RS-485's TE,
    /// both with TxD on PAD[0].
    UartPinout pinout = UartPinout::plain;
    uint8_t guard_time = 0;           ///< CTRLC.GTIME, RS-485 only: 0..7 bit times of TE
    UartForm form = UartForm::usart;  ///< CTRLA.FORM's family
    uint8_t lin_break = 0;            ///< CTRLC.BRKLEN, LIN host only (lin_break_bits())
    uint8_t lin_header_delay = 0;     ///< CTRLC.HDRDLY, LIN host only
    /// CTRLB.COLDEN (31.6.3.7): each transmitted bit compared with the one
    /// received; on a difference the transfer is aborted, TXEN cleared and
    /// TxD tri-stated, STATUS.COLL and INTFLAG.ERROR raised. Both directions
    /// enabled, the receiver on the transmitter's wire. Configured only with
    /// the clocks stated (erratum 1.17.12, SercomClocks). THE AFTERMATH IS
    /// NOT 31.6.3.7's: measured on the bench die, TXC does not rise and DRE
    /// stays low - the frame waiting in DATA never leaves - and neither
    /// enable_tx(true) nor COLL cleared with TXEN cycled restarts the
    /// transmitter; disabling the instance and enabling it again
    /// (configure(), enable()) does (test_samc_uart W,
    /// docs/samc21/sercom.md).
    bool collision_detect = false;
    UartStartOfFrame start_of_frame = UartStartOfFrame::off;   ///< CTRLB.SFDE
};

/// The CTRLA.TXPO code a configuration takes (31.8.1).
constexpr uint8_t sercom_uart_txpo(const SercomUartConfig& c) {
    switch (c.pinout) {
        case UartPinout::flow_control:
            return static_cast<uint8_t>(SERCOM_USART_INT_CTRLA_TXPO_PAD2_Val);
        case UartPinout::rs485:
            return static_cast<uint8_t>(SERCOM_USART_INT_CTRLA_TXPO_PAD3_Val);
        default: return uart_txpo(c.pads.tx);
    }
}

/// The pad TXPO puts beside TxD as an OUTPUT - RTS or TE on PAD[2] - or
/// nullopt for the plain pinout.
constexpr std::optional<SercomPad> uart_control_pad(const SercomUartConfig& c) {
    if (c.pinout == UartPinout::plain) {
        return {};
    }
    return SercomPad::pad2;
}

/**
 * Is this a configuration the chapter offers? The pads as
 * uart_pads_valid() reads them, and the rules that live between the
 * fields:
 *  - SAMPA is two bits;
 *  - a synchronous configuration samples nothing (SAMPR at its reset
 *    value), keeps RxD off the XCK pad, and as the host - the internal
 *    clock - has a BAUD of eight bits (31.6.2.3);
 *  - the fractional generator's integer part is at least 1 (30.6.2.3:
 *    "the BAUD setting must be greater than or equal to 1");
 *  - the IrDA coder wants asynchronous framing at 16x with the
 *    arithmetic generator, 31.6.3.3's list ("16x sample rate
 *    (CTRLA.SAMPR[0]=0)" - read as the one code both halves of that
 *    sentence admit, 0x0), and RXPL means something under it alone;
 *  - the flow-control and RS-485 pinouts put TxD on PAD[0] and an output
 *    on PAD[2] (and CTS on PAD[3]), where RxD cannot be; handshaking is
 *    asynchronous on the internal clock (31.6.3.2), RS-485 takes the
 *    USART frame alone (31.6.3.6), and GTIME is three bits under it alone;
 *  - the two LIN families are asynchronous at 16x on the fractional
 *    generator (31.6.3.4, 31.6.3.5); the host's has no parity variant,
 *    and BRKLEN and HDRDLY are two bits each under it alone;
 *  - collision detection compares the receiver with the transmitter, so
 *    both are enabled (31.6.3.7).
 */
constexpr bool sercom_uart_config_valid(const SercomUartConfig& c) {
    if (!uart_pads_valid(c.pads) || c.sample_adjust > 3u) {
        return false;
    }
    if (c.pinout != UartPinout::plain) {
        if (c.pads.tx != SercomPad::pad0 || c.pads.rx == SercomPad::pad2) {
            return false;
        }
        if (c.pinout == UartPinout::flow_control &&
            (c.pads.rx == SercomPad::pad3 || c.synchronous || c.external_clock)) {
            return false;
        }
        if (c.pinout == UartPinout::rs485 && c.form != UartForm::usart) {
            return false;
        }
    }
    if (c.guard_time > 7u || (c.guard_time != 0u && c.pinout != UartPinout::rs485)) {
        return false;
    }
    if (c.form != UartForm::usart &&
        (c.synchronous || c.sampling != UartSampling::x16_fractional)) {
        return false;
    }
    if (c.form == UartForm::lin_host && c.format.parity != UartParity::none) {
        return false;
    }
    if (c.lin_break > 3u || c.lin_header_delay > 3u ||
        ((c.lin_break != 0u || c.lin_header_delay != 0u) && c.form != UartForm::lin_host)) {
        return false;
    }
    if (c.collision_detect && !(c.rx && c.tx)) {
        return false;
    }
    if (c.synchronous) {
        if (c.sampling != UartSampling::x16_arithmetic || c.irda ||
            c.pads.rx == uart_xck_pad(c.pads.tx)) {
            return false;
        }
        if (!c.external_clock && c.baud > 0xFFu) {
            return false;
        }
    }
    if (uart_fractional(c.sampling) && (c.baud & SERCOM_USART_INT_BAUD_FRAC_BAUD_Msk) == 0u) {
        return false;
    }
    if (c.irda && c.sampling != UartSampling::x16_arithmetic) {
        return false;
    }
    return c.irda || c.rx_pulse == 0u;
}

// =============================================================================
// The baud arithmetic (pure: no register is touched below this line)
// =============================================================================

/**
 * floor(n x 65536 / d) rounded to nearest, for n < d.
 *
 * THE WIDTH IS THE WHOLE PROBLEM, so it is spelled out. The baud
 * equation below needs a numerator of n x 65536 - about 2^42 at a
 * 48 MHz reference - which neither 16 nor 32 bits hold, and which
 * `uint64_t` would hold only by dragging a 64-bit division
 * (__aeabi_uldivmod) into a driver that computes this once. So the
 * product is never FORMED: sixteen restoring-division steps double a
 * REMAINDER that is always smaller than d, which makes 2 x d the widest
 * value that ever exists, and uint32_t is named explicitly for it. The
 * result is exact.
 *
 * Cost, measured rather than assumed: in a constant-expression context
 * (a static_assert, a `constexpr` BAUD an application spells itself) it
 * evaluates entirely at compile time and costs nothing; called with the
 * rate as an ordinary argument, gcc at -Os does NOT unroll it, so it
 * stays a sixteen-iteration loop of about thirty bytes, run once per
 * init(). Both are cheaper than the library division the wide product
 * would have needed.
 *
 * Preconditions (guaranteed by the only caller): n < d and 2 x d fits
 * in 32 bits.
 */
constexpr uint16_t sercom_scale_65536(uint32_t n, uint32_t d) {
    if (d == 0u || n >= d) {
        return 0;
    }
    uint32_t rem = n;
    uint32_t quot = 0;
    for (uint8_t step = 0; step < 16u; ++step) {
        quot <<= 1;
        rem <<= 1;
        if (rem >= d) {
            rem -= d;
            quot |= 1u;
        }
    }
    if (2u * rem >= d) {
        ++quot;   // round to nearest: the granularity is one 65536th
    }
    return static_cast<uint16_t>(quot > 0xFFFFu ? 0xFFFFu : quot);
}

/**
 * The BAUD register value for a bit rate, in 16x ARITHMETIC
 * oversampling (CTRLA.SAMPR = 0x0), from table 30-2:
 *
 *     BAUD = 65536 x (1 - S x f_baud / f_ref)
 *
 * with S = 16 samples per bit and f_ref the SERCOM's core clock
 * (GCLK_SERCOMx_CORE, NOT the CPU clock in general - see Uart::init()).
 * Nullopt when the rate is out of the mode's own range (f_baud must not
 * exceed f_ref / S, table 30-2's condition column): 0 is a LEGAL BAUD
 * value here - it is the fastest rate the generator produces - so it
 * cannot double as a refusal, and std::optional says so.
 */
constexpr std::optional<uint16_t> sercom_baud_reg(uint32_t ref_hz, uint32_t baud,
                                                  uint8_t samples = 16) {
    if (ref_hz == 0u || baud == 0u || samples == 0u) {
        return {};
    }
    if (baud > ref_hz / samples) {
        return {};
    }
    const uint32_t consumed = static_cast<uint32_t>(samples) * baud;
    return sercom_scale_65536(ref_hz - consumed, ref_hz);
}

/**
 * What a BAUD register value really produces at a reference rate - the
 * generator's own answer, not the one that was asked for:
 *
 *     f_baud = f_ref x (65536 - BAUD) / (65536 x S)
 *
 * f_ref x (65536 - BAUD) is again too wide, and again is not formed:
 * f_ref is split at bit 16, the high half divides exactly and the low
 * one multiplies to at most 65535 x 65536 - the largest product 32 bits
 * still hold, which is why the split is at 16 and not elsewhere.
 */
constexpr uint32_t sercom_actual_baud(uint32_t ref_hz, uint16_t reg,
                                      uint8_t samples = 16) {
    if (samples == 0u) {
        return 0;
    }
    const uint32_t k = 65536u - static_cast<uint32_t>(reg);   // 1 .. 65536
    const uint32_t hi = ref_hz >> 16;
    const uint32_t lo = ref_hz & 0xFFFFu;
    const uint32_t scaled = hi * k + ((lo * k) >> 16);        // f_ref x k / 65536
    return scaled / samples;
}

/// The slowest core clock that can still produce `baud`: the mode's own
/// condition f_baud <= f_ref / S.
constexpr uint32_t sercom_min_ref_hz(uint32_t baud, uint8_t samples = 16) {
    return baud * samples;
}

/**
 * The BAUD register for a bit rate on the FRACTIONAL generator (CTRLA.
 * SAMPR = 0x1 or 0x3), table 30-2:
 *
 *     f_baud = f_ref / (S x (BAUD + FP/8))
 *
 * so 8 x BAUD + FP = 8 x f_ref / (S x f_baud), rounded to nearest, and
 * the register is FP in bits 15:13 over a 13-bit BAUD (31.8.4). Where the
 * arithmetic generator's step is 1/65536 of the reference spread over a
 * frame, this one's is an eighth of a sample: coarse at the top rates,
 * EXACT wherever S x f_baud divides 8 x f_ref - 3750 baud on a 24 MHz
 * reference is 400.0, where the arithmetic one is 0.1 % off.
 *
 * Nullopt above the mode's own f_ref / S, for an integer part outside
 * 1..8191 (30.6.2.3: "the BAUD setting must be greater than or equal to
 * 1"), and for a reference above sercom_fractional_ref_most - the
 * rounded eightfold, 8.5 x f_ref at most, must fit 32 bits, and 500 MHz
 * is far past any GCLK this family makes. Every other product stays
 * inside 32 bits: S x f_baud <= f_ref.
 */
inline constexpr uint32_t sercom_fractional_ref_most = 500'000'000u;

constexpr std::optional<uint16_t> sercom_fractional_baud_reg(uint32_t ref_hz, uint32_t baud,
                                                             uint8_t samples = 16) {
    if (ref_hz == 0u || baud == 0u || samples == 0u || ref_hz > sercom_fractional_ref_most) {
        return {};
    }
    if (baud > ref_hz / samples) {
        return {};
    }
    const uint32_t per_bit = static_cast<uint32_t>(samples) * baud;
    const uint32_t eighths = (8u * ref_hz + per_bit / 2u) / per_bit;
    const uint32_t whole = eighths >> 3;
    if (whole < 1u || whole > 0x1FFFu) {
        return {};
    }
    return static_cast<uint16_t>(SERCOM_USART_INT_BAUD_FRAC_FP(eighths & 7u) |
                                 SERCOM_USART_INT_BAUD_FRAC_BAUD(whole));
}

/// What a fractional BAUD register really produces: f_ref x 8 /
/// (S x (8 x BAUD + FP)). Zero for a register whose integer part is 0
/// (not a legal setting).
constexpr uint32_t sercom_fractional_actual_baud(uint32_t ref_hz, uint16_t reg,
                                                 uint8_t samples = 16) {
    const uint32_t whole = reg & SERCOM_USART_INT_BAUD_FRAC_BAUD_Msk;
    const uint32_t fp = (reg & SERCOM_USART_INT_BAUD_FRAC_FP_Msk) >> SERCOM_USART_INT_BAUD_FRAC_FP_Pos;
    const uint32_t eighths = 8u * whole + fp;
    if (whole == 0u || samples == 0u || ref_hz > sercom_fractional_ref_most) {
        return 0;
    }
    return (8u * ref_hz) / (static_cast<uint32_t>(samples) * eighths);
}

/// The BAUD register under a whole sampling regime: the arithmetic or the
/// fractional generator at its S.
constexpr std::optional<uint16_t> sercom_uart_baud_reg(uint32_t ref_hz, uint32_t baud,
                                                       UartSampling s) {
    return uart_fractional(s) ? sercom_fractional_baud_reg(ref_hz, baud, uart_samples(s))
                              : sercom_baud_reg(ref_hz, baud, uart_samples(s));
}

/// What `reg` produces under `s` at `ref_hz`.
constexpr uint32_t sercom_uart_actual_baud(uint32_t ref_hz, uint16_t reg, UartSampling s) {
    return uart_fractional(s) ? sercom_fractional_actual_baud(ref_hz, reg, uart_samples(s))
                              : sercom_actual_baud(ref_hz, reg, uart_samples(s));
}

/// A sampling regime and the BAUD register it takes.
struct SercomBaud {
    UartSampling sampling = UartSampling::x16_arithmetic;
    uint16_t reg = 0;
};

/**
 * THE GENERATOR CLOSEST TO THE RATE, at a given S (16 or 8): both of
 * table 30-2's asynchronous generators asked, the one whose actual rate
 * lies nearer the request kept, the arithmetic one on a tie. Neither is
 * better everywhere: the arithmetic one's step is 1/65536 of the
 * reference (921600 baud on 24 MHz: -0.001 %, the fractional +0.16 %),
 * the fractional one is exact wherever S x f_baud divides 8 x f_ref (3750
 * baud on 24 MHz: exact, the arithmetic +0.1 %). Nullopt when neither
 * can express the rate, or for an S with no fractional generator (3).
 */
constexpr std::optional<SercomBaud> sercom_closest_baud(uint32_t ref_hz, uint32_t baud,
                                                        uint8_t samples = 16) {
    if (samples != 16u && samples != 8u) {
        return {};
    }
    const UartSampling ar = samples == 8u ? UartSampling::x8_arithmetic
                                          : UartSampling::x16_arithmetic;
    const UartSampling fr = samples == 8u ? UartSampling::x8_fractional
                                          : UartSampling::x16_fractional;
    const std::optional<uint16_t> a = sercom_uart_baud_reg(ref_hz, baud, ar);
    const std::optional<uint16_t> f = sercom_uart_baud_reg(ref_hz, baud, fr);
    if (!a && !f) {
        return {};
    }
    if (!f) {
        return SercomBaud{ar, *a};
    }
    if (!a) {
        return SercomBaud{fr, *f};
    }
    const uint32_t got_a = sercom_uart_actual_baud(ref_hz, *a, ar);
    const uint32_t got_f = sercom_uart_actual_baud(ref_hz, *f, fr);
    const uint32_t err_a = got_a > baud ? got_a - baud : baud - got_a;
    const uint32_t err_f = got_f > baud ? got_f - baud : baud - got_f;
    return err_f < err_a ? SercomBaud{fr, *f} : SercomBaud{ar, *a};
}

/**
 * The synchronous HOST's BAUD (table 30-2's third row, 31.6.2.3: the
 * eight low bits of the register):
 *
 *     f_xck = f_ref / (2 x (BAUD + 1))
 *
 * rounded to the nearest divisor. Nullopt above f_ref / 2 and below
 * f_ref / 512. A synchronous CLIENT has no BAUD at all - its shift
 * registers run on XCK (31.6.2.3.1).
 */
constexpr std::optional<uint8_t> sercom_sync_baud_reg(uint32_t ref_hz, uint32_t xck_hz) {
    if (ref_hz == 0u || xck_hz == 0u || xck_hz > ref_hz / 2u) {
        return {};
    }
    const uint32_t two_f = 2u * xck_hz;
    const uint32_t divisor = (ref_hz + xck_hz) / two_f;   // BAUD + 1, rounded
    if (divisor < 1u || divisor > 256u) {
        return {};
    }
    return static_cast<uint8_t>(divisor - 1u);
}

/// What a synchronous host's BAUD really puts on XCK.
constexpr uint32_t sercom_sync_actual_hz(uint32_t ref_hz, uint8_t reg) {
    return ref_hz / (2u * (static_cast<uint32_t>(reg) + 1u));
}

// =============================================================================
// The resource
// =============================================================================

/// INTFLAG, INTENSET and INTENCLR share one bit layout (31.8.6 - 31.8.8)
/// and, on this core, one interrupt vector. These are the seven sources
/// that vector multiplexes.
struct SercomFlag {
    SercomFlag() = delete;

    static constexpr uint8_t dre = static_cast<uint8_t>(SERCOM_USART_INT_INTFLAG_DRE_Msk);
    static constexpr uint8_t txc = static_cast<uint8_t>(SERCOM_USART_INT_INTFLAG_TXC_Msk);
    static constexpr uint8_t rxc = static_cast<uint8_t>(SERCOM_USART_INT_INTFLAG_RXC_Msk);
    static constexpr uint8_t rxs = static_cast<uint8_t>(SERCOM_USART_INT_INTFLAG_RXS_Msk);
    static constexpr uint8_t ctsic = static_cast<uint8_t>(SERCOM_USART_INT_INTFLAG_CTSIC_Msk);
    static constexpr uint8_t rxbrk = static_cast<uint8_t>(SERCOM_USART_INT_INTFLAG_RXBRK_Msk);
    static constexpr uint8_t error = static_cast<uint8_t>(SERCOM_USART_INT_INTFLAG_ERROR_Msk);
    static constexpr uint8_t all = static_cast<uint8_t>(SERCOM_USART_INT_INTFLAG_Msk);
};

/// STATUS (31.8.9). Every bit here is write-one-to-clear except CTS,
/// which is a live pin level.
struct SercomStatus {
    SercomStatus() = delete;

    static constexpr uint16_t parity_error = SERCOM_USART_INT_STATUS_PERR_Msk;
    static constexpr uint16_t frame_error = SERCOM_USART_INT_STATUS_FERR_Msk;
    static constexpr uint16_t overflow = SERCOM_USART_INT_STATUS_BUFOVF_Msk;
    static constexpr uint16_t cts = SERCOM_USART_INT_STATUS_CTS_Msk;
    static constexpr uint16_t sync_field_error = SERCOM_USART_INT_STATUS_ISF_Msk;
    static constexpr uint16_t collision = SERCOM_USART_INT_STATUS_COLL_Msk;
    /// LIN host form only: no transmission ongoing and TxDATA empty.
    static constexpr uint16_t transmitter_empty = SERCOM_USART_INT_STATUS_TXE_Msk;
    /// The three a plain 8N1 receiver can ever see.
    static constexpr uint16_t receive_errors = parity_error | frame_error | overflow;
};

/// The CTRLA.FORM code: the family, with the parity bit where the family
/// has a parity variant.
constexpr uint32_t sercom_uart_form(const SercomUartConfig& c) {
    const bool parity = c.format.parity != UartParity::none;
    switch (c.form) {
        case UartForm::lin_host: return SERCOM_USART_INT_CTRLA_FORM_USART_FRAME_LIN_MASTER_MODE_Val;
        case UartForm::auto_baud:
            return parity ? SERCOM_USART_INT_CTRLA_FORM_USART_FRAME_AUTO_BAUD_WITH_PARITY_Val
                          : SERCOM_USART_INT_CTRLA_FORM_USART_FRAME_AUTO_BAUD_NO_PARITY_Val;
        default:
            return parity ? SERCOM_USART_INT_CTRLA_FORM_USART_FRAME_WITH_PARITY_Val
                          : SERCOM_USART_INT_CTRLA_FORM_USART_FRAME_NO_PARITY_Val;
    }
}

/// CTRLA for a USART-mode configuration - ENABLE deliberately NOT
/// included: the whole register is written while the instance is
/// disabled (it is enable-protected), and enable() sets the bit
/// afterwards in a store of its own.
constexpr uint32_t sercom_uart_ctrla(const SercomUartConfig& c) {
    return SERCOM_USART_INT_CTRLA_MODE(c.external_clock
                                           ? SERCOM_USART_EXT_CTRLA_MODE_USART_EXT_CLK_Val
                                           : SERCOM_USART_INT_CTRLA_MODE_USART_INT_CLK_Val) |
           SERCOM_USART_INT_CTRLA_CMODE(c.synchronous ? SERCOM_USART_INT_CTRLA_CMODE_SYNC_Val
                                                      : SERCOM_USART_INT_CTRLA_CMODE_ASYNC_Val) |
           (c.invert_clock ? SERCOM_USART_INT_CTRLA_CPOL_Msk : 0u) |
           SERCOM_USART_INT_CTRLA_SAMPR(static_cast<uint32_t>(c.sampling)) |
           SERCOM_USART_INT_CTRLA_SAMPA(static_cast<uint32_t>(c.sample_adjust)) |
           SERCOM_USART_INT_CTRLA_TXPO(sercom_uart_txpo(c)) |
           SERCOM_USART_INT_CTRLA_RXPO(uart_rxpo(c.pads.rx)) |
           SERCOM_USART_INT_CTRLA_FORM(sercom_uart_form(c)) |
           (c.format.lsb_first ? SERCOM_USART_INT_CTRLA_DORD_Msk : 0u) |
           (c.run_standby ? SERCOM_USART_INT_CTRLA_RUNSTDBY_Msk : 0u) |
           (c.immediate_overflow ? SERCOM_USART_INT_CTRLA_IBON_Msk : 0u);
}

/// CTRLB, including the two direction enables.
constexpr uint32_t sercom_uart_ctrlb(const SercomUartConfig& c) {
    return SERCOM_USART_INT_CTRLB_CHSIZE(static_cast<uint32_t>(c.format.bits)) |
           (c.format.two_stop ? SERCOM_USART_INT_CTRLB_SBMODE_Msk : 0u) |
           (c.format.parity == UartParity::odd ? SERCOM_USART_INT_CTRLB_PMODE_Msk : 0u) |
           (c.irda ? SERCOM_USART_INT_CTRLB_ENC_Msk : 0u) |
           (c.collision_detect ? SERCOM_USART_INT_CTRLB_COLDEN_Msk : 0u) |
           (c.start_of_frame != UartStartOfFrame::off ? SERCOM_USART_INT_CTRLB_SFDE_Msk : 0u) |
           (c.tx ? SERCOM_USART_INT_CTRLB_TXEN_Msk : 0u) |
           (c.rx ? SERCOM_USART_INT_CTRLB_RXEN_Msk : 0u);
}

/// CTRLC (31.8.3): RS-485's guard time and the LIN host's break length
/// and header delay - zero for every other configuration.
constexpr uint32_t sercom_uart_ctrlc(const SercomUartConfig& c) {
    return SERCOM_USART_INT_CTRLC_GTIME(static_cast<uint32_t>(c.guard_time)) |
           SERCOM_USART_INT_CTRLC_BRKLEN(static_cast<uint32_t>(c.lin_break)) |
           SERCOM_USART_INT_CTRLC_HDRDLY(static_cast<uint32_t>(c.lin_header_delay));
}

/// The interrupt enables the start-of-frame row arms (31.8.2's table).
constexpr uint8_t sercom_uart_sof_armed(const SercomUartConfig& c) {
    switch (c.start_of_frame) {
        case UartStartOfFrame::wake_on_rxc: return static_cast<uint8_t>(SERCOM_USART_INT_INTENSET_RXC_Msk);
        case UartStartOfFrame::wake_on_rxs: return static_cast<uint8_t>(SERCOM_USART_INT_INTENSET_RXS_Msk);
        case UartStartOfFrame::wake_on_both:
            return static_cast<uint8_t>(SERCOM_USART_INT_INTENSET_RXC_Msk |
                                        SERCOM_USART_INT_INTENSET_RXS_Msk);
        default: return 0;
    }
}

/**
 * The two clock rates erratum 1.17.12 is about: the SERCOM's APB clock
 * (CLK_APBC, the main clock over MCLK.CPUDIV) and its core clock (the
 * GCLK generator core_clock() connected). Collision detection does not
 * abort the transfer when the APB clock is LOWER than the core clock
 * (DS80000740S 1.17.12), and the work-around is the APB clock "always
 * higher" - so a COLDEN configuration is valid only with the APB's the
 * higher rate, and is configured only with both stated.
 */
struct SercomClocks {
    uint32_t apb_hz = 0;
    uint32_t core_hz = 0;
};

constexpr bool sercom_uart_clocks_valid(const SercomUartConfig& c, SercomClocks k) {
    return !c.collision_detect || k.apb_hz > k.core_hz;
}

// ONE VIEW FOR BOTH CLOCKINGS. The device header gives the USART two
// register sets, USART_INT and USART_EXT, at one address; CTRLA.MODE is
// what chooses between them, and they are the same layout - checked
// here on the fields this file writes, so the INT view below speaks for
// the external-clock configurations too.
static_assert(SERCOM_USART_EXT_CTRLA_MODE_Pos == SERCOM_USART_INT_CTRLA_MODE_Pos &&
                  SERCOM_USART_EXT_CTRLA_CMODE_Pos == SERCOM_USART_INT_CTRLA_CMODE_Pos &&
                  SERCOM_USART_EXT_CTRLA_CPOL_Pos == SERCOM_USART_INT_CTRLA_CPOL_Pos &&
                  SERCOM_USART_EXT_CTRLA_SAMPR_Pos == SERCOM_USART_INT_CTRLA_SAMPR_Pos &&
                  SERCOM_USART_EXT_CTRLB_ENC_Pos == SERCOM_USART_INT_CTRLB_ENC_Pos &&
                  SERCOM_USART_EXT_CTRLB_TXEN_Pos == SERCOM_USART_INT_CTRLB_TXEN_Pos,
              "the USART_EXT and USART_INT views must share their layout");
static_assert(offsetof(sercom_usart_ext_registers_t, SERCOM_RXPL) ==
                  offsetof(sercom_usart_int_registers_t, SERCOM_RXPL) &&
              offsetof(sercom_usart_ext_registers_t, SERCOM_BAUD) ==
                  offsetof(sercom_usart_int_registers_t, SERCOM_BAUD),
              "the USART_EXT and USART_INT views must share their layout");

/**
 * One SERCOM instance, seen through its USART_INT register view.
 *
 * The instance answers nothing until BOTH its clocks run: the APB bus
 * clock (MCLK, or the registers do not respond) and the core clock
 * (a GCLK peripheral channel, or nothing ever synchronizes). init()
 * order on the task below is bus, core, reset, configure, enable -
 * and it is that order for those reasons.
 */
template <uint8_t n>
class Sercom {
    static_assert(n < sercom_count,
                  "no such SERCOM on this device: the E package has four "
                  "(SERCOM0..3), the G and J packages six");

public:
    Sercom() = delete;

    static constexpr uint8_t index = n;

    // ---- where this instance lives ---------------------------------------

    /**
     * The instance itself - the UNION of the SERCOM's four personalities
     * (the device header's `sercom_registers_t`: I2CM, I2CS, SPIS, SPIM,
     * USART_EXT, USART_INT at one address).
     *
     * The address ladder lives here, once, and each personality's header
     * picks its own member off it: this file takes USART_INT below,
     * samc21/spi.hpp takes SPIM. Everything that is a fact of the INSTANCE
     * rather than of a mode - the two clocks, the NVIC line, the DMAC
     * trigger codes - stays a member of this class and is shared by all
     * of them, which is what keeps a second personality from becoming a
     * second source of truth about which channel SERCOM5 is on.
     */
    static sercom_registers_t& instance() {
        if constexpr (n == 0) return *SERCOM0_REGS;
#if defined(SERCOM1_REGS)
        else if constexpr (n == 1) return *SERCOM1_REGS;
#endif
#if defined(SERCOM2_REGS)
        else if constexpr (n == 2) return *SERCOM2_REGS;
#endif
#if defined(SERCOM3_REGS)
        else if constexpr (n == 3) return *SERCOM3_REGS;
#endif
#if defined(SERCOM4_REGS)
        else if constexpr (n == 4) return *SERCOM4_REGS;
#endif
#if defined(SERCOM5_REGS)
        else if constexpr (n == 5) return *SERCOM5_REGS;
#endif
        else return *SERCOM0_REGS;
    }

    static sercom_usart_int_registers_t& regs() { return instance().USART_INT; }

    /// The same instance seen as an SPI HOST register set - the view
    /// samc21/spi.hpp works through. SPIM and SPIS have IDENTICAL layouts
    /// in this device header (the same offsets, the same field positions
    /// under two name prefixes), so ONE view serves both roles and the
    /// role is CTRLA.MODE and nothing else; spi.hpp static_asserts that
    /// agreement rather than trusting it.
    static sercom_spim_registers_t& spi_regs() { return instance().SPIM; }

    /// The instance seen as an I2C HOST and as an I2C CLIENT - the two
    /// views samc21/i2c.hpp works through. UNLIKE the SPI pair these are
    /// genuinely DIFFERENT register sets (the client has no BAUD and no
    /// bus state, the host no AMATCH machinery; STATUS and INTFLAG carry
    /// different bits at the same offsets), so both views exist and the
    /// role decides which one speaks the truth.
    static sercom_i2cm_registers_t& i2cm_regs() { return instance().I2CM; }
    static sercom_i2cs_registers_t& i2cs_regs() { return instance().I2CS; }

    /// The GCLK peripheral channel feeding this instance's SLOW clock -
    /// the one the I2C's three SMBus time-outs count on (33.6.3.1: it
    /// must run at 32.768 kHz). IT IS SHARED: SERCOM0..4 all sit on
    /// channel 18 and only SERCOM5 has its own (24), so routing it for
    /// one instance's time-outs routes it for every colleague's - a fact
    /// of the clock tree, stated here because this accessor is where a
    /// caller finds the channel.
    static constexpr uint8_t gclk_slow_id() {
        if constexpr (n == 0) return SERCOM0_GCLK_ID_SLOW;
#if defined(SERCOM1_REGS)
        else if constexpr (n == 1) return SERCOM1_GCLK_ID_SLOW;
#endif
#if defined(SERCOM2_REGS)
        else if constexpr (n == 2) return SERCOM2_GCLK_ID_SLOW;
#endif
#if defined(SERCOM3_REGS)
        else if constexpr (n == 3) return SERCOM3_GCLK_ID_SLOW;
#endif
#if defined(SERCOM4_REGS)
        else if constexpr (n == 4) return SERCOM4_GCLK_ID_SLOW;
#endif
#if defined(SERCOM5_REGS)
        else if constexpr (n == 5) return SERCOM5_GCLK_ID_SLOW;
#endif
        else return SERCOM0_GCLK_ID_SLOW;
    }

    /// The GCLK peripheral channel that feeds this instance's core
    /// clock. NOT a formula: the device header gives SERCOM0..4 the
    /// channels 19..23 but SERCOM5 the channel 25 (24 being its own
    /// private SLOW channel, where the others share 18), so each one is
    /// read off the header rather than computed.
    static constexpr uint8_t gclk_core_id() {
        if constexpr (n == 0) return SERCOM0_GCLK_ID_CORE;
#if defined(SERCOM1_REGS)
        else if constexpr (n == 1) return SERCOM1_GCLK_ID_CORE;
#endif
#if defined(SERCOM2_REGS)
        else if constexpr (n == 2) return SERCOM2_GCLK_ID_CORE;
#endif
#if defined(SERCOM3_REGS)
        else if constexpr (n == 3) return SERCOM3_GCLK_ID_CORE;
#endif
#if defined(SERCOM4_REGS)
        else if constexpr (n == 4) return SERCOM4_GCLK_ID_CORE;
#endif
#if defined(SERCOM5_REGS)
        else if constexpr (n == 5) return SERCOM5_GCLK_ID_CORE;
#endif
        else return SERCOM0_GCLK_ID_CORE;
    }

    /// This instance's bit in MCLK.APBCMASK - every SERCOM is on the
    /// APB-C bus (17.8.x).
    static constexpr uint32_t apb_mask() {
        if constexpr (n == 0) return MCLK_APBCMASK_SERCOM0_Msk;
#if defined(SERCOM1_REGS)
        else if constexpr (n == 1) return MCLK_APBCMASK_SERCOM1_Msk;
#endif
#if defined(SERCOM2_REGS)
        else if constexpr (n == 2) return MCLK_APBCMASK_SERCOM2_Msk;
#endif
#if defined(SERCOM3_REGS)
        else if constexpr (n == 3) return MCLK_APBCMASK_SERCOM3_Msk;
#endif
#if defined(SERCOM4_REGS)
        else if constexpr (n == 4) return MCLK_APBCMASK_SERCOM4_Msk;
#endif
#if defined(SERCOM5_REGS)
        else if constexpr (n == 5) return MCLK_APBCMASK_SERCOM5_Msk;
#endif
        else return MCLK_APBCMASK_SERCOM0_Msk;
    }

    /// This instance's DMAC transmit trigger: "the transmit buffer is
    /// free" (CHCTRLB.TRIGSRC, table 25-2) - the one trigger the transmit
    /// engine needs. A per-instance constant of the SERCOM's own device
    /// header (SERCOMn_DMAC_ID_TX, in instance/sercomN.h), read beside
    /// gclk_core_id() and apb_mask() the same way and never computed from
    /// n.
    static constexpr uint8_t dma_tx_trigger() {
        if constexpr (n == 0) return SERCOM0_DMAC_ID_TX;
#if defined(SERCOM1_REGS)
        else if constexpr (n == 1) return SERCOM1_DMAC_ID_TX;
#endif
#if defined(SERCOM2_REGS)
        else if constexpr (n == 2) return SERCOM2_DMAC_ID_TX;
#endif
#if defined(SERCOM3_REGS)
        else if constexpr (n == 3) return SERCOM3_DMAC_ID_TX;
#endif
#if defined(SERCOM4_REGS)
        else if constexpr (n == 4) return SERCOM4_DMAC_ID_TX;
#endif
#if defined(SERCOM5_REGS)
        else if constexpr (n == 5) return SERCOM5_DMAC_ID_TX;
#endif
        else return SERCOM0_DMAC_ID_TX;
    }

    /// This instance's DMAC receive trigger: "a character waits in the receive
    /// buffer" - the same table, SERCOMn_DMAC_ID_RX.
    static constexpr uint8_t dma_rx_trigger() {
        if constexpr (n == 0) return SERCOM0_DMAC_ID_RX;
#if defined(SERCOM1_REGS)
        else if constexpr (n == 1) return SERCOM1_DMAC_ID_RX;
#endif
#if defined(SERCOM2_REGS)
        else if constexpr (n == 2) return SERCOM2_DMAC_ID_RX;
#endif
#if defined(SERCOM3_REGS)
        else if constexpr (n == 3) return SERCOM3_DMAC_ID_RX;
#endif
#if defined(SERCOM4_REGS)
        else if constexpr (n == 4) return SERCOM4_DMAC_ID_RX;
#endif
#if defined(SERCOM5_REGS)
        else if constexpr (n == 5) return SERCOM5_DMAC_ID_RX;
#endif
        else return SERCOM0_DMAC_ID_RX;
    }

    /// The address the engines write and read: DATA, whose low byte a
    /// byte beat reaches - where an 8-bit frame lives.
    static volatile void* data_address() { return &regs().SERCOM_DATA; }

    /// The ONE NVIC line this instance raises - every interrupt source
    /// of the peripheral arrives on it (see the file header).
    static constexpr IRQn_Type irq() {
        if constexpr (n == 0) return SERCOM0_IRQn;
#if defined(SERCOM1_REGS)
        else if constexpr (n == 1) return SERCOM1_IRQn;
#endif
#if defined(SERCOM2_REGS)
        else if constexpr (n == 2) return SERCOM2_IRQn;
#endif
#if defined(SERCOM3_REGS)
        else if constexpr (n == 3) return SERCOM3_IRQn;
#endif
#if defined(SERCOM4_REGS)
        else if constexpr (n == 4) return SERCOM4_IRQn;
#endif
#if defined(SERCOM5_REGS)
        else if constexpr (n == 5) return SERCOM5_IRQn;
#endif
        else return SERCOM0_IRQn;
    }

    // ---- clocks -----------------------------------------------------------

    /// The APB bus clock: without it the registers do not answer at all.
    static void bus_clock(bool on) { Mclk::apb_c(apb_mask(), on); }
    /// Whether the instance is running: its bus clock on (MCLK.APBCMASK
    /// asked first, so a gated instance's registers are never read) and
    /// CTRLA.ENABLE set.
    static bool running() { return (MCLK_REGS->MCLK_APBCMASK & apb_mask()) != 0u && enabled(); }

    /// The core clock: which GCLK generator drives the serial engine
    /// (and therefore every synchronization in this file). f_ref of the
    /// baud arithmetic IS this generator's rate.
    static bool core_clock(uint8_t generator) {
        return GclkChannel::connect(gclk_core_id(), generator);
    }

    // ---- synchronization (31.8.10) ----------------------------------------

    static bool sync_busy(uint32_t mask) { return (regs().SERCOM_SYNCBUSY & mask) != 0u; }

    /// Bounded, like every wait in this stratum: a synchronization that
    /// never completes is reported, never hung on. (clock_wait lives in
    /// samc21/clock.hpp because the clock tree needed it first; it waits
    /// on a synchronization bit, whichever peripheral owns it.)
    static bool wait_sync(uint32_t mask, uint32_t spins = 0xFFFFu) {
        return clock_wait(regs().SERCOM_SYNCBUSY, mask, false, spins);
    }

    // ---- reset and enable (31.6.2.2) --------------------------------------

    static bool enabled() {
        return (regs().SERCOM_CTRLA & SERCOM_USART_INT_CTRLA_ENABLE_Msk) != 0u;
    }

    /**
     * Everything back to its reset value, instance disabled - DBGCTRL
     * INCLUDED although 31.6.2.2 excepts it: erratum 1.17.19 (live on
     * every revision) has SWRST clear it, which is harmless here because
     * configure() writes DBGCTRL after any reset.
     *
     * ERRATUM 1.17.16: SWRST does nothing while ENABLE = 0 - which is
     * exactly the state a freshly booted instance is in, so the obvious
     * "reset first, then configure" would silently do nothing and leave
     * whatever a debugger or a bootloader had set up. So a disabled
     * instance is ENABLED first, in USART internal-clock mode (the mode
     * matters: the synchronization the enable needs runs on the core
     * clock, and only the internal-clock mode uses it), and reset from
     * there. No pad is muxed to the SERCOM at this point in init(), so
     * the brief enable is invisible outside the chip.
     */
    static bool reset(uint32_t spins = 0xFFFFu) {
        if (!enabled()) {
            regs().SERCOM_CTRLA =
                SERCOM_USART_INT_CTRLA_MODE(SERCOM_USART_INT_CTRLA_MODE_USART_INT_CLK_Val) |
                SERCOM_USART_INT_CTRLA_ENABLE_Msk;
            if (!wait_sync(SERCOM_USART_INT_SYNCBUSY_ENABLE_Msk, spins)) {
                return false;
            }
        }
        regs().SERCOM_CTRLA = SERCOM_USART_INT_CTRLA_SWRST_Msk;
        return wait_sync(SERCOM_USART_INT_SYNCBUSY_SWRST_Msk, spins);
    }

    /**
     * ENABLE, waiting out BOTH synchronizations it triggers.
     *
     * The second one is easy to miss: 31.8.2 says that enabling the
     * peripheral CLEARS CTRLB.TXEN/RXEN and raises SYNCBUSY.CTRLB until
     * the two directions are really up. A driver that returned as soon
     * as SYNCBUSY.ENABLE cleared would hand back a transmitter that is
     * not enabled yet.
     *
     * ON AN EXTERNAL CLOCK THAT SECOND HALF WAITS FOR XCK: the directions
     * come up in XCK's domain, and with the far host not yet clocking
     * SYNCBUSY.CTRLB does not clear - measured, a synchronous client's
     * enable timed out every time and the client then received every
     * frame the host clocked (test_avr_serial q against this SERCOM). The
     * false is then the CTRLB half's alone; a caller on an external clock
     * bounds the wait short and judges enabled().
     */
    static bool enable(bool on, uint32_t spins = 0xFFFFu) {
        const uint32_t v = regs().SERCOM_CTRLA;
        regs().SERCOM_CTRLA = on ? (v | SERCOM_USART_INT_CTRLA_ENABLE_Msk)
                                 : (v & ~SERCOM_USART_INT_CTRLA_ENABLE_Msk);
        bool ok = wait_sync(SERCOM_USART_INT_SYNCBUSY_ENABLE_Msk, spins);
        ok = wait_sync(SERCOM_USART_INT_SYNCBUSY_CTRLB_Msk, spins) && ok;
        return ok;
    }

    // ---- configuration ----------------------------------------------------

    /**
     * Write the whole USART configuration. CTRLA, CTRLB and BAUD are
     * enable-protected (31.6.2.1) - a write while the instance runs is
     * DISCARDED, not refused - so this disables first and leaves the
     * instance disabled: enable(true) is a separate, deliberate step.
     *
     * False (and nothing programmed) when the configuration is not one
     * the chapter offers (sercom_uart_config_valid()), or when a
     * synchronization did not complete. RXPL and CTRLC are written with
     * the rest: they are enable-protected too (31.8.3, 31.8.5). A
     * start-of-frame row arms the interrupt enables it names (the
     * reserved row of 31.8.2's table cannot be written); every other
     * interrupt enable is cleared. The PORT side of the pads is NOT
     * touched here: pads are the SERCOM's, pins are PORT's and the task's.
     *
     * A configuration with COLLISION DETECTION is refused here: it is
     * configured through the overload that states the clocks (erratum
     * 1.17.12).
     */
    static bool configure(const SercomUartConfig& cfg, uint32_t spins = 0xFFFFu) {
        if (cfg.collision_detect) {
            return false;
        }
        return write_config(cfg, spins);
    }

    /// The same with the two clock rates stated - the one way a COLDEN
    /// configuration is written, and only with the APB clock the higher
    /// (sercom_uart_clocks_valid(), erratum 1.17.12).
    static bool configure(const SercomUartConfig& cfg, SercomClocks clocks,
                          uint32_t spins = 0xFFFFu) {
        if (!sercom_uart_clocks_valid(cfg, clocks)) {
            return false;
        }
        return write_config(cfg, spins);
    }

    /// The compile-time twin: a configuration the chapter does not offer
    /// is a compile error rather than a false at run time.
    template <SercomUartConfig cfg>
    static bool configure(uint32_t spins = 0xFFFFu) {
        static_assert(sercom_uart_config_valid(cfg),
                      "this USART configuration is not one the chapter offers: TxD on "
                      "PAD[0] or PAD[2] only, SAMPA two bits, a synchronous link with no "
                      "sampling regime, RxD off its XCK pad and (as the host) an 8-bit "
                      "BAUD, a fractional BAUD of at least 1, IrDA asynchronous at 16x "
                      "arithmetic only and RXPL under IrDA alone, the flow-control and "
                      "RS-485 pinouts with TxD on PAD[0] and RxD off PAD[2] (and off "
                      "PAD[3] beside CTS), handshaking asynchronous on the internal "
                      "clock, RS-485 on the USART frame, GTIME under RS-485 alone, the "
                      "LIN families asynchronous at 16x fractional, no parity for the "
                      "LIN host and BRKLEN/HDRDLY under it alone, collision detection "
                      "with both directions (31.6.2.3, 31.6.3.2 - 31.6.3.7, 31.8.1 - "
                      "31.8.3, 30.6.2.3)");
        static_assert(!cfg.collision_detect,
                      "collision detection is configured with the clocks stated: "
                      "configure<cfg, SercomClocks{apb_hz, core_hz}>() (erratum "
                      "1.17.12: the APB clock must be higher than the core clock)");
        return write_config(cfg, spins);
    }

    /// The compile-time twin of the clocked overload.
    template <SercomUartConfig cfg, SercomClocks clocks>
    static bool configure(uint32_t spins = 0xFFFFu) {
        static_assert(sercom_uart_config_valid(cfg),
                      "this USART configuration is not one the chapter offers (see "
                      "sercom_uart_config_valid())");
        static_assert(sercom_uart_clocks_valid(cfg, clocks),
                      "collision detection does not abort the transfer when the SERCOM's "
                      "APB clock is not higher than its core clock (erratum 1.17.12, "
                      "DS80000740S): raise the APB clock or slow the core generator");
        return write_config(cfg, spins);
    }

    /**
     * Strobe CTRLB.LINCMD (31.8.2) on a running instance in LIN host form:
     * the next DATA write sends a break (break_on_write) or the whole
     * header with DATA as its identifier (header_on_write). The bits are
     * not enable-protected and read back zero; CTRLB is write-synchronized,
     * so the previous write is waited out first and this one after, as the
     * direction verbs do. False on another form ("only valid in LIN Host
     * mode"), or when a synchronization did not complete.
     */
    static bool lin_command(LinCommand cmd, uint32_t spins = 0xFFFFu) {
        if ((regs().SERCOM_CTRLA & SERCOM_USART_INT_CTRLA_FORM_Msk) !=
            SERCOM_USART_INT_CTRLA_FORM(SERCOM_USART_INT_CTRLA_FORM_USART_FRAME_LIN_MASTER_MODE_Val)) {
            return false;
        }
        if (!wait_sync(SERCOM_USART_INT_SYNCBUSY_CTRLB_Msk, spins)) {
            return false;
        }
        const uint32_t v = regs().SERCOM_CTRLB & ~SERCOM_USART_INT_CTRLB_LINCMD_Msk;
        regs().SERCOM_CTRLB = v | SERCOM_USART_INT_CTRLB_LINCMD(static_cast<uint32_t>(cmd));
        return wait_sync(SERCOM_USART_INT_SYNCBUSY_CTRLB_Msk, spins);
    }

    // ---- the two directions at run time (31.8.2) --------------------------

    /**
     * CTRLB.TXEN while the instance runs - the one CTRLB bit pair that is
     * not enable-protected, and WRITE-SYNCHRONIZED: SYNCBUSY.CTRLB stands
     * from the write until the direction is really up or down, and a
     * second CTRLB write inside that window is an APB error (31.8.10), so
     * the verb waits the previous one out first and its own afterwards,
     * bounded both times.
     *
     * OFF IS NOT IMMEDIATE, AND IT IS NOT A RELEASE. The disable "will
     * not become effective until ongoing and pending transmissions are
     * completed" (31.8.2), and then the transmitter sends nothing - but
     * the pad stays DRIVEN at the idle level, high: measured on SERCOM1's
     * PA18 under its pull-down (the pull live under the mux - the pad
     * falls with the instance disabled), the pad stood high with TXEN
     * and RXEN both off, fell when handed to PORT and rose again when
     * handed back to the SERCOM, the transmitter still off
     * (test_samc_uart letter g). 31.6.3.7's step 3 tri-states TxD after a
     * COLLISION, and that is the only release the chapter describes. A
     * pad that must carry no driver is taken from the SERCOM (PMUXEN,
     * Pin::release()) or the instance disabled; a byte written while the
     * transmitter is off waits in DATA and goes out at the re-enable
     * (measured the same way).
     */
    static bool enable_tx(bool on, uint32_t spins = 0xFFFFu) {
        return direction(SERCOM_USART_INT_CTRLB_TXEN_Msk, on, spins);
    }

    /// CTRLB.RXEN, the same way. Off "will disable the USART receiver,
    /// flush the two-level receive buffer" and clear FERR, PERR and
    /// BUFOVF (31.8.2): a character in flight is lost.
    static bool enable_rx(bool on, uint32_t spins = 0xFFFFu) {
        return direction(SERCOM_USART_INT_CTRLB_RXEN_Msk, on, spins);
    }

    static bool tx_enabled() {
        return (regs().SERCOM_CTRLB & SERCOM_USART_INT_CTRLB_TXEN_Msk) != 0u;
    }
    static bool rx_enabled() {
        return (regs().SERCOM_CTRLB & SERCOM_USART_INT_CTRLB_RXEN_Msk) != 0u;
    }

    static uint16_t baud_reg() { return regs().SERCOM_BAUD; }
    /// Enable-protected: the instance must be disabled or the store is
    /// discarded (31.6.2.1).
    static void baud_reg(uint16_t v) { regs().SERCOM_BAUD = v; }

    /**
     * Hand the instance back: interrupts off, the instance disabled, core
     * clock released, bus clock off - and no reset. The pads' PINS are
     * the task's to release.
     *
     * THE RESET IS THE NEXT init()'S (docs/design/dma.md, "The release
     * contract"). The transmitter's DMA request is a level - "set when the
     * transmit buffer (TX DATA) is empty, cleared when DATA is written"
     * (31.6.4.1) - and a GATED CLOCK HOLDS IT: an instance gated with
     * ENABLE set reads DRE up behind the gate, and a channel bound to its
     * trigger takes one stray beat. The disable here withdraws it, CTRLA
     * and the rest left standing (measured, docs/samc21/dmac.md, "A
     * released requester"); its synchronization's answer is not needed,
     * because whatever state the instance is left in, the one transport
     * that binds its trigger again - the same one, under the ownership
     * rule - resets it (reset(), CTRLA.SWRST, 31.6.2.2) before it writes a
     * register of its own and before it arms a channel.
     */
    static void release(uint32_t spins = 0xFFFFu) {
        regs().SERCOM_INTENCLR = SercomFlag::all;
        (void)enable(false, spins);
        GclkChannel::disconnect(gclk_core_id());
        bus_clock(false);
    }

    // ---- interrupts (31.8.6 - 31.8.8) -------------------------------------

    /**
     * The flags that are BOTH raised and enabled - the one question a
     * shared vector has to ask, and the reason the answer cannot be
     * INTFLAG alone: DRE is a CONDITION, not an event, and reads 1
     * whenever the transmit buffer is empty. A handler that acted on
     * every raised flag would run the transmit path on every receive
     * interrupt.
     */
    [[gnu::always_inline]] static uint8_t pending() {
        return static_cast<uint8_t>(regs().SERCOM_INTFLAG & regs().SERCOM_INTENSET);
    }

    /// The flag reads are FORCED INLINE: each is one load and a mask, and
    /// they are what a polled loop tests on every turn - left to -Os, gcc
    /// keeps them out of line in a program that calls them from several
    /// places, and a polled receiver then pays a call a character
    /// (counted in a polled peer's release listing).
    [[gnu::always_inline]] static uint8_t flags() { return regs().SERCOM_INTFLAG; }
    static uint8_t armed() { return regs().SERCOM_INTENSET; }

    /// The write-one-to-clear half of INTFLAG (TXC, RXS, CTSIC, RXBRK,
    /// ERROR). RXC and DRE are conditions and ignore a write: RXC is
    /// cleared by reading DATA, DRE by writing it.
    static void clear_flags(uint8_t mask) { regs().SERCOM_INTFLAG = mask; }

    /// INTENSET and INTENCLR are set-only and clear-only registers, so
    /// each of these is a PLAIN STORE of one bit: no read-modify-write
    /// to race with the handler.
    static void enable_interrupt(uint8_t mask, bool on) {
        if (on) {
            regs().SERCOM_INTENSET = mask;
        } else {
            regs().SERCOM_INTENCLR = mask;
        }
    }
    static void enable_dre_interrupt(bool on) { enable_interrupt(SercomFlag::dre, on); }
    static void enable_rxc_interrupt(bool on) { enable_interrupt(SercomFlag::rxc, on); }
    static void enable_txc_interrupt(bool on) { enable_interrupt(SercomFlag::txc, on); }

    [[gnu::always_inline]] static bool dre_flag() {
        return (regs().SERCOM_INTFLAG & SercomFlag::dre) != 0u;
    }
    [[gnu::always_inline]] static bool rxc_flag() {
        return (regs().SERCOM_INTFLAG & SercomFlag::rxc) != 0u;
    }
    /// Set when the shifter has emptied and DATA holds nothing new;
    /// cleared by writing DATA. An exact "the last byte is out".
    [[gnu::always_inline]] static bool txc_flag() {
        return (regs().SERCOM_INTFLAG & SercomFlag::txc) != 0u;
    }

    // ---- status and data --------------------------------------------------

    /// STATUS describes the character at the HEAD of the receive FIFO
    /// and must be read BEFORE data() (31.8.11).
    [[gnu::always_inline]] static uint16_t status() { return regs().SERCOM_STATUS; }
    /// Write-one-to-clear, as a plain store of just those bits.
    static void clear_status(uint16_t mask) { regs().SERCOM_STATUS = mask; }

    /// Reading DATA also clears INTFLAG.RXC; writing it clears
    /// INTFLAG.DRE and INTFLAG.TXC (31.6.2.4).
    [[gnu::always_inline]] static uint16_t data() { return regs().SERCOM_DATA; }
    [[gnu::always_inline]] static void data(uint16_t v) { regs().SERCOM_DATA = v; }

    /// Drain the two-deep receive FIFO (and its shifter's spill).
    static void flush_rx() {
        for (uint8_t i = 0; i < 4u && rxc_flag(); ++i) {
            (void)data();
        }
        clear_status(SercomStatus::receive_errors);
    }

private:
    /// The whole configuration, the instance disabled first and left so.
    static bool write_config(const SercomUartConfig& cfg, uint32_t spins) {
        if (!sercom_uart_config_valid(cfg)) {
            return false;
        }
        if (!enable(false, spins)) {
            return false;
        }
        regs().SERCOM_INTENCLR = SercomFlag::all;
        regs().SERCOM_CTRLA = sercom_uart_ctrla(cfg);
        regs().SERCOM_CTRLB = sercom_uart_ctrlb(cfg);
        // Writing CTRLB again before this clears is an APB ERROR
        // (31.8.10) - the one synchronization here that is not merely
        // about knowing when a setting took effect.
        if (!wait_sync(SERCOM_USART_INT_SYNCBUSY_CTRLB_Msk, spins)) {
            return false;
        }
        regs().SERCOM_CTRLC = sercom_uart_ctrlc(cfg);
        regs().SERCOM_BAUD = cfg.baud;
        regs().SERCOM_RXPL = cfg.rx_pulse;
        regs().SERCOM_DBGCTRL =
            cfg.debug_stop ? static_cast<uint8_t>(SERCOM_USART_INT_DBGCTRL_DBGSTOP_Msk) : 0u;
        clear_status(SercomStatus::receive_errors | SercomStatus::sync_field_error |
                     SercomStatus::collision | SercomStatus::transmitter_empty);
        regs().SERCOM_INTFLAG = SercomFlag::all;
        const uint8_t armed = sercom_uart_sof_armed(cfg);
        if (armed != 0u) {
            regs().SERCOM_INTENSET = armed;
        }
        return true;
    }

    /// One CTRLB direction bit, written as the whole register: the other
    /// CTRLB bits are enable-protected, so on a running instance their
    /// share of the store is discarded (31.6.2.1) - and it carries the
    /// values they already hold anyway.
    static bool direction(uint32_t bit, bool on, uint32_t spins) {
        if (!wait_sync(SERCOM_USART_INT_SYNCBUSY_CTRLB_Msk, spins)) {
            return false;
        }
        const uint32_t v = regs().SERCOM_CTRLB;
        regs().SERCOM_CTRLB = on ? (v | bit) : (v & ~bit);
        return wait_sync(SERCOM_USART_INT_SYNCBUSY_CTRLB_Msk, spins);
    }
};

// =============================================================================
// The task
// =============================================================================

/*
 * Uart<n, pads, rx_size, tx_size, TxEngine, RxEngine, Placement>
 *
 * The interrupt-driven full-duplex byte transport: 8N1 by default, SPSC
 * rings on both sides, ByteSink + ByteSource. It carries the Uart surface
 * every target's console sits on, with ONE combined isr() rather than a
 * per-condition pair, because this core gives the peripheral one vector
 * (see the file header). `TxEngine` and `RxEngine` are the two directions'
 * optional DMA engines (NoDmaEngine below); `Placement` is where the
 * engines' completions run from (util/placement.hpp; the file header):
 * InFlash, the default, or InRam, which an engined port alone may name.
 *
 *  - all state is `static inline` (one set per instantiation, in .bss,
 *    no constructor before main): hardware is touched ONLY by the
 *    explicit init(), called after the clock is up;
 *  - byte transport only - text formatting lives in util/print.hpp;
 *  - RX hardware error flags (frame / parity / buffer overflow) are
 *    counted; corrupted bytes (frame or parity) are dropped.
 *
 * The empty default constructor is intentionally AVAILABLE: an instance
 * carries no state and acts as a zero-cost tag so call sites read
 * naturally, e.g.
 *
 *   constexpr brio::UartPads console_pads{
 *       .tx = brio::SercomPad::pad0,
 *       .rx = brio::SercomPad::pad1,
 *       .tx_pin = {'B', 30, brio::PinFunction::d},
 *       .rx_pin = {'B', 31, brio::PinFunction::d},
 *   };
 *   using Serial = brio::Uart<5, console_pads>;
 *   constexpr Serial serial;                    // tag object (no state)
 *
 *   extern "C" void SERCOM5_Handler() { (void)Serial::isr(); }
 *
 *   int main() {
 *       SysClock::init();
 *       Serial::init(clock, 115200);
 *       brio::enable_interrupts();
 *       brio::print(serial, "hello", brio::crlf);
 *   }
 *
 * TX policy: write_byte() has TRY semantics (false when the TX ring is
 * full, nothing counted - the caller decides whether to retry, drop or
 * block; print.hpp blocks). RX overflow (ring full, byte lost) IS
 * counted, as are the hardware error flags.
 *
 * Ring sizes: NOTHING here pushes them towards 256. This core reads a
 * word atomically (SamPlatform::atomic_width == 4), so util/ring.hpp
 * takes its lock-free path at every size and a larger ring costs only
 * RAM. 64/256 are kept as console-class defaults, not as a ceiling.
 */
/**
 * THE COPY'S CROSSOVER: the run length from which the transport's copy
 * into or out of a ring calls the runtime's memcpy instead of its own
 * byte loop (Uart::copy_run()), whatever the alignment of the two ends.
 * Measured with bench_samc's letter u - write_bulk() timed at twelve
 * lengths with the ring's head at each of its four offsets from a word,
 * the source aligned alike and on a word, the call and the pump included;
 * the figures in docs/samc21/sercom.md: the inline byte loop costs about
 * nine and a half cycles a byte at 48 MHz behind two wait states (553 to
 * 563 cycles for a run of 16, 589 to 601 for 20, and some 50 less in
 * another image, the loop's address behind the wait states); memcpy,
 * past its fixed cost, about one cycle a byte when the ends share their
 * alignment and three to three and a half when they do not (its copy
 * across alignments, rt/rt.cpp). At 24 bytes memcpy takes 491 cycles
 * with both ends on a word, 537 to 545 aligned alike at the other heads
 * and 624 to 632 with the source on a word and the head off it (three
 * head bytes at a head of one), against the loop's 627 to 639 carried on
 * from 20: ahead by a hundred one time in four, within ten of the loop
 * otherwise, and from 32 bytes ahead at every pair of offsets (654 to
 * 656 against 703 to 715).
 */
inline constexpr uint32_t uart_copy_crossover = 24;

/**
 * The "no DMA engine" default of the Uart's and the SPI host's engine slots.
 *
 * It is a TAG, not a base class: `present` is the only thing the task
 * asks about, and it asks with `if constexpr`, so every engine branch -
 * the pump, the completion path, the state they need - disappears from a
 * Uart that does not name one: an engineless image carries none of it.
 *
 * The real engines are samc21/dmac.hpp's DmaTxEngine and DmaRxEngine, and
 * they live THERE rather than here on purpose: sercom.hpp must not include
 * dmac.hpp, or every program with a serial port would carry the controller.
 * An application that wants an engine includes both headers and names it;
 * one that does not, never sees the DMAC at all.
 *
 * A RECEIVE ENGINE COMES WITH A TRANSMIT ENGINE. A channel is disabled only
 * at its block's end or when no other channel runs (docs/samc21/dmac.md,
 * "The rule"), and a receive block on an idle line has no end: only with
 * the budget's other channel its own can this transport know that nothing
 * else runs when it lets the channel go.
 */
struct NoDmaEngine {
    NoDmaEngine() = delete;
    static constexpr bool present = false;
};

/**
 * The claim an engine slot makes (util/dma_owner.hpp; docs/design/dma.md,
 * "The ownership rule"): the channel the engine names, DmaSlotId<0, ch> - the
 * DMAC numbers no controller -, given to SERCOM `n`'s `signal` request, the
 * transmit or the receive line whichever personality the instance has. A
 * transport writes it in its class body for each of its slots,
 * `static_assert(sercom_dma_claimed<TxEngine, n, DmaSignal::tx>())`, so the
 * claim counts wherever the transport type is used. A second owner on a
 * channel, or one request on both channels, then fails to compile; with two
 * channel numbers that is the DMAC's budget of two (samc21/dmac.hpp) kept by
 * the compiler. True, and nothing claimed, for an empty slot.
 */
template <typename Engine, uint8_t n, DmaSignal signal>
constexpr bool sercom_dma_claimed() {
    if constexpr (Engine::present) {
        return dma_claim<DmaSlotId<0, Engine::channel>, DmaOwner<DmaPeriph::sercom, n, signal>>;
    } else {
        return true;
    }
}

/**
 * How a Uart's receive engine settled its receive errors since init()
 * (Uart::rx_settles()): diagnostics of the rare paths, each a count modulo
 * 2^16, read field by field - a snapshot of several is not one instant.
 */
struct UartSettles {
    /// harvest() looks that published the hit character's run and reported.
    uint16_t at_harvest = 0;
    /// harvest() looks that kept the errors for a later look: the receiver
    /// or the channel not still, the block over under the look, or a reading
    /// refused.
    uint16_t kept = 0;
    /// Completions that settled errors: the receiver emptied, then the report.
    uint16_t at_block_end = 0;
    /// Characters those completions read from the receiver and dropped.
    uint16_t dropped = 0;
    /// Completions whose emptying ran out of turns on a standing character
    /// (a second report owed by the next look).
    uint16_t unsettled = 0;
};

template <uint8_t n, UartPads pads, uint32_t rx_size = 64, uint32_t tx_size = 256,
          typename TxEngine = NoDmaEngine, typename RxEngine = NoDmaEngine,
          typename Placement = InFlash>
class Uart {
    using S = Sercom<n>;

    static_assert(HotPlacement<Placement, SamPlatform>,
                  "brio Uart: the placement is util/placement.hpp's InFlash (the default) or InRam");
    static_assert(std::same_as<Placement, InFlash> || TxEngine::present,
                  "brio Uart: InRam places the engines' completions, and this port has no "
                  "engine - the per-byte isr() moves to SRAM with the vector the program places "
                  "in .fast_text (the file header)");

    // The channels' one owner each, this SERCOM's two requests: a second owner
    // of either channel in the image, or this SERCOM's request on both, does not
    // compile (sercom_dma_claimed()).
    static_assert(sercom_dma_claimed<TxEngine, n, DmaSignal::tx>());
    static_assert(sercom_dma_claimed<RxEngine, n, DmaSignal::rx>());

    static_assert(uart_pads_valid(pads),
                  "these SERCOM pads cannot carry an asynchronous link: TxD exists "
                  "only on PAD[0] and PAD[2] (CTRLA.TXPO), the two directions share a "
                  "pad only as the loop-back (31.6.3.8: one pin named for both), and "
                  "both pins must be real ones on this device");

    // AN ENGINE IS CHECKED WHERE IT IS NAMED. `sizeof` demands a
    // COMPLETE type, which instantiates the engine here, at the template
    // argument the application actually typed - so an engine's own
    // static_asserts (its channel number, above all) fire on that line.
    // Without this the engine stays uninstantiated until something first
    // touches it, and a Uart carrying an impossible channel compiled
    // perfectly happily; the family fixture's negative TU says so.
    static_assert(sizeof(TxEngine) > 0 && sizeof(RxEngine) > 0,
                  "the engine slots must name a complete type: samc21/dmac.hpp's "
                  "DmaTxEngine and DmaRxEngine, or NoDmaEngine (the default)");
    static_assert(!RxEngine::present || TxEngine::present,
                  "brio Uart: a receive engine comes with a transmit engine, the pair holding "
                  "both channels of the budget (docs/samc21/dmac.md, \"The rule\"): a receive "
                  "block on an idle line has no end, and this transport must know no other "
                  "channel runs when it lets its own go");
    static_assert([] {
        if constexpr (RxEngine::present) {
            return TxEngine::channel != RxEngine::channel;
        } else {
            return true;
        }
    }(), "brio Uart: the two engines ride two different DMA channels, 0 and 1");
    // An engine moves a ring's run as ONE block, and BTCNT counts 65535
    // beats at most (25.6.1.1): an engined ring is no longer.
    static_assert(!TxEngine::present || tx_size <= 65535u,
                  "an engined transmit ring holds at most 65535 bytes: the engine "
                  "moves a run of it as one DMA block, and BTCNT is 16 bits");
    static_assert(!RxEngine::present || rx_size <= 65535u,
                  "an engined receive ring holds at most 65535 bytes: the engine "
                  "fills a run of it as one DMA block, and BTCNT is 16 bits");

    using TxPin = Pin<pads.tx_pin.port, pads.tx_pin.pin>;
    using RxPin = Pin<pads.rx_pin.port, pads.rx_pin.pin>;

    // One ring pair per instantiation (static inline -> .bss, no ctor).
    //
    // THE RECEIVE RING SKIPS A LOSS when the handler fills it: a character
    // lost on the handler's rare paths (a full ring, a frame or parity
    // error, an overflow before the character in hand) is reported to the
    // ring (util/ring.hpp's SkipRing), whose consumer's next look skips
    // everything queued, the skip epoch moving between the last run before
    // the loss and the first after it. A RECEIVE ENGINE publishes into the
    // same ring: STATUS is read at each publish, and an error is reported
    // only once every character it may belong to has been published or
    // dropped (settle_block_end(), harvest_settle()), so the consumer is
    // handed no run that holds a hit character.
    //
    // BOTH RINGS START ON A WORD BOUNDARY (alignas(4): a Ring opens with
    // its slots, and a SkipRing with its Ring): a run starting at a slot
    // index that is a multiple of four is then word-aligned, and memcpy
    // copies it with no head byte (copy_run()) - instead of whatever
    // alignment the linker's placement of the statics happened to give.
    alignas(4) static inline SkipRing<uint8_t, rx_size, SamPlatform> m_rx{};
    alignas(4) static inline Ring<uint8_t, tx_size, SamPlatform> m_tx{};

    // Error counters, written in the handler, read from the main loop.
    // A byte moves in one access on this core; they wrap at 255. Written
    // as `x = x + 1` because compound ops on volatile are deprecated in
    // C++20.
    static inline volatile uint8_t m_rx_overruns = 0;   // RX ring full, byte lost
    static inline volatile uint8_t m_frame_errors = 0;  // FERR: byte dropped
    static inline volatile uint8_t m_parity_errors = 0; // PERR: byte dropped
    static inline volatile uint8_t m_hw_overruns = 0;   // BUFOVF: bytes lost in HW
    /// DMA blocks abandoned because the silicon had stopped running them
    /// (see nudge_blocked_tx()). Touched only from inside `if constexpr
    /// (has_tx_engine)` branches, so an engineless Uart never odr-uses it
    /// and does not carry the byte. The DMAC's vector increments it bare;
    /// the paths the program runs too (nudge_blocked_tx(), and
    /// relaunch_born_dead() under pump_tx()) increment it under the mask,
    /// so neither loses the other's count.
    static inline volatile uint8_t m_dma_faults = 0;
    /// The receive engine's block in flight: set under the mask with its
    /// enable (rearm_rx()), so nobody sees a block on a channel not yet
    /// started; cleared by the completion that retires it.
    static inline volatile bool m_rx_armed = false;
    /// The receive ring was full at a re-arm: no block runs, so no completion
    /// comes, and the consumer's next look is what starts the next (resume_rx());
    /// cleared by the re-arm that starts a block.
    static inline volatile bool m_rx_stalled = false;
    /// Receive errors taken from STATUS (cleared there, and counted when
    /// taken) whose loss is not reported yet: the characters they may belong
    /// to were still in the receiver or on a beat the count had not reached,
    /// so the report waits for a look that settles them - the block's
    /// completion always does (settle_block_end()), harvest() when it finds
    /// the receiver empty and the channel still (harvest_settle()). Nonzero,
    /// no run is published without the report behind it in the same masked
    /// step. Written by harvest() under the mask and by the DMAC's vector;
    /// rx_unsettled is a loss to report again.
    static inline volatile uint16_t m_rx_hit = 0;
    /// How the receive errors were settled (rx_settles()): main context
    /// writes the first two under harvest()'s mask, the DMAC's vector the
    /// other three, one writer a word. Rare paths only.
    static inline volatile uint16_t m_settled_harvest = 0;
    static inline volatile uint16_t m_kept_harvest = 0;
    static inline volatile uint16_t m_settled_block_end = 0;
    static inline volatile uint16_t m_dropped = 0;
    static inline volatile uint16_t m_unsettled = 0;
    static constexpr uint16_t rx_unsettled = 0x8000u;
    static_assert((SercomStatus::receive_errors & rx_unsettled) == 0u,
                  "the unsettled mark lies outside STATUS's receive errors");
    static inline uint32_t m_baud = 0;                  // for prepare() and commit()
    /// A byte was handed to the transmitter since init(). TXC is clear out
    /// of configure() and only a frame's departure sets it, so a port that
    /// has sent nothing reads idle by this and not by the flag. Written by
    /// the producer's verbs alone, in main context.
    static inline bool m_tx_used = false;
    /// The transmit edge: set where the transmitter finds the ring dry
    /// (feed()'s disarm on the ring's last byte, or a transmit block's
    /// completion that leaves the ring empty), cleared by tx_drained()'s
    /// read.
    static inline volatile bool m_tx_drained = false;

    /// The longest run the engine moves as one block: half the ring. A
    /// block's completion is where its slots are freed, so the producer
    /// fills one half while the channel drains the other.
    static constexpr uint32_t tx_block_most = tx_size / 2u;
    /// The longest run the receive engine fills as one block: half the ring,
    /// so a consumer told at each half drains one while the channel fills the
    /// other.
    static constexpr uint32_t rx_block_most = rx_size / 2u;

public:
    /// Instances are empty tags for concept-based call sites (print(serial, ...)).
    constexpr Uart() = default;

    /// The resource underneath, for the register-level verbs a console
    /// occasionally wants (the status flags, DBGCTRL, the teardown).
    using Resource = S;

    /// Whether a direction was given a DMA engine. Everything below branches
    /// on these with `if constexpr`, so a false one costs nothing at all -
    /// not a test, not a byte of state.
    static constexpr bool has_tx_engine = TxEngine::present;
    static constexpr bool has_rx_engine = RxEngine::present;

    /// The GCLK generator this task takes its core clock from.
    /// Generator 0 is CLK_MAIN undivided in this stratum (samc21/clock.hpp
    /// states it so, and Clock::hz is that rate), which is what lets
    /// init() derive the baud divisor from the app's Clock tag alone. A
    /// SERCOM on any OTHER generator would need its own reference rate
    /// and is not built.
    static constexpr uint8_t generator = 0;

    // ---- lifecycle --------------------------------------------------------

    /// Bring the instance up: clocks, configuration, pads, pins,
    /// the receive interrupt and its NVIC line. A setup verb, main
    /// context; it waits, bounded, for the instance's synchronizations,
    /// and it starts the transport afresh (the rings and the error
    /// counters cleared, the skip epoch kept).
    ///
    /// Call after the main clock is set up and before interrupts are
    /// enabled globally; `clock` is the app's brio::Clock tag
    /// (samc21/clock.hpp), so the baud divisor comes from Clock::hz and
    /// never from a second statement of the rate. The divisor is computed
    /// here rather than folded - see sercom_scale_65536() for what that
    /// costs and why it is still the cheap option.
    ///
    /// False when the rate cannot be produced at this clock, or when one
    /// of the peripheral's synchronizations did not complete - the caller
    /// then knows the transport is not up, rather than printing into a
    /// ring nothing will drain.
    template <typename Clock>
    static bool init(Clock clock, uint32_t baud, const UartFormat& format = {}) {
        static_assert(clock_follows<Clock, Uart>(),
                      "this Uart is initialized with a DynamicClock that does not "
                      "list it among its Users: it would keep the old baud after "
                      "a clock change");

        const std::optional<uint16_t> reg = sercom_baud_reg(clock_hz(clock), baud);
        if (!reg) {
            return false;
        }

        // init() STARTS the transport: nothing a previous life left in
        // the rings or the counters is this one's traffic. The handler
        // is the rings' other party, so its line goes down first -
        // Ring::clear() is the one verb that is not concurrent.
        Nvic::disable(S::irq());
        m_rx.clear();
        m_tx.clear();
        m_tx_drained = false;
        clear_errors();
        m_baud = baud;
        m_tx_used = false;

        S::bus_clock(true);
        if (!S::core_clock(generator)) {
            return false;
        }
        // THE BLOCK FROM RESET, first (docs/design/dma.md, "The release
        // contract"): the clock just opened, no register of this transport's
        // written and no channel armed, SWRST withdraws whatever a previous
        // life left standing - a transmit request held behind the gate
        // included - so the engines meet none.
        if (!S::reset()) {
            return false;
        }

        const SercomUartConfig cfg{.pads = pads, .format = format, .baud = *reg};
        if (!S::configure(cfg)) {
            return false;
        }
        if (!S::enable(true)) {
            return false;
        }

        // The pads go to the SERCOM only now, with the transmitter
        // already enabled and its TxD idling high: handing PORT the pin
        // first would park a not-yet-driven pad on the line, and a
        // low-going edge there is a start bit to whatever listens.
        // A SERCOM input pin can be given a pull-DOWN and nothing else
        // (31.5.1), so RxD is left bare - the idle level is the sender's
        // to hold.
        TxPin::function(pads.tx_pin.function);
        RxPin::function(pads.rx_pin.function, {.input_enable = true});

        S::flush_rx();

        // WITH AN ENGINE ITS INTERRUPT IS NEVER ARMED: the DMA trigger and the
        // interrupt are the SAME condition, so arming both would have the
        // channel and the handler both serve one character. Without the engine,
        // DRE is armed on demand by write_byte(), and RXC here.
        if constexpr (has_tx_engine) {
            if (!TxEngine::arm(S::data_address(), S::dma_tx_trigger())) {
                return false;
            }
        }
        if constexpr (has_rx_engine) {
            if (!RxEngine::arm(S::data_address(), S::dma_rx_trigger())) {
                TxEngine::release();
                return false;
            }
            m_rx_armed = false;
            m_rx_stalled = false;
            m_rx_hit = 0;
            m_settled_harvest = 0;
            m_kept_harvest = 0;
            m_settled_block_end = 0;
            m_dropped = 0;
            m_unsettled = 0;
            rearm_rx();
        } else {
            S::enable_rxc_interrupt(true);
        }

        Nvic::enable(S::irq());
        return true;
    }

    /// The frames the transmitter still holds when the transmit ring runs
    /// dry: DATA and the shift register (TXC is set when the shifter has
    /// emptied with nothing new queued, 31.8.8). util/stream.hpp's
    /// tx_tail_us() turns it into the time between the transmit edge
    /// (tx_drained()) and tx_idle().
    static constexpr uint8_t tx_tail_frames = 2;

    /// The ClockUser shape (util/clock.hpp), for a program that moves the
    /// generator this port's baud divides (this family has no dynamic
    /// clock, so the program calls the pair itself around its own move).
    /// serves() is true for every rate: the baud is a run-time value, so
    /// whether the new rate makes it is prepare()'s question.
    static constexpr bool serves(uint32_t) { return true; }

    /// Whether the reference clock may move to `hz` now: `cannot` when the
    /// generator cannot express this port's baud at `hz`, `busy` while a
    /// byte is in the ring, an engine's block or the transmitter
    /// (tx_idle() false: TXC answers "the last byte has left the shifter"
    /// exactly, so no timing guess is needed), else `ready`; a port not
    /// running is always ready. Never waits, writes nothing; main context.
    static ClockReady prepare(uint32_t hz) {
        if (!S::running()) {
            return ClockReady::ready;
        }
        if (!sercom_baud_reg(hz, m_baud)) {
            return ClockReady::cannot;
        }
        return tx_idle() ? ClockReady::ready : ClockReady::busy;
    }

    /// The reference clock has reached `hz`: load the BAUD that keeps this
    /// port's rate. BAUD is enable-protected, so the instance is stopped
    /// around the write (a byte being received in that window may be
    /// garbled, the far end's to avoid). Never waits beyond the enable's
    /// bounded synchronization; a port not running, or a rate prepare()
    /// would have answered `cannot` for, is left as it is. Main context.
    static void commit(uint32_t hz) {
        if (!S::running()) {
            return;
        }
        const std::optional<uint16_t> reg = sercom_baud_reg(hz, m_baud);
        if (!reg) {
            return;
        }
        (void)S::enable(false);
        S::baud_reg(*reg);
        (void)S::enable(true);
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

    /**
     * Change the rate under the running port: BAUD rewritten for `baud`
     * at the reference clock `hz`. Never waits (util/stream.hpp's
     * BaudChange) beyond the enable's bounded synchronization: `closed`
     * when the port is not running, `unreachable` when the generator
     * cannot express the rate, `busy` while a byte is in the ring, an
     * engine's block or the transmitter (tx_idle() false), and nothing is
     * written in any of the three; `done` once BAUD is written, the
     * instance stopped around the write. The drain is the caller's: the
     * transmit edge (tx_drained()) says the ring ran dry, and
     * tx_tail_frames frames are then still to go, tx_tail_us() long at
     * the old baud. Main context only; the caller owns the agreement with
     * the other end.
     */
    static BaudChange set_baud(uint32_t hz, uint32_t baud) {
        if (!S::running()) {
            return BaudChange::closed;
        }
        const std::optional<uint16_t> reg = sercom_baud_reg(hz, baud);
        if (!reg) {
            return BaudChange::unreachable;
        }
        if (!tx_idle()) {
            return BaudChange::busy;
        }
        (void)S::enable(false);
        S::baud_reg(*reg);
        (void)S::enable(true);
        m_baud = baud;
        return BaudChange::done;
    }

    /// The slowest core clock that can still produce `baud` (the mode's
    /// own f_baud <= f_ref/16). Below it prepare() answers `cannot`.
    static constexpr uint32_t min_hz_for(uint32_t baud) { return sercom_min_ref_hz(baud); }

    /// True if the generator can produce `baud` at `hz`.
    static constexpr bool can_baud(uint32_t hz, uint32_t baud) {
        return sercom_baud_reg(hz, baud).has_value();
    }

    /// What the generator really produces at `hz` (the divisor read back
    /// from BAUD), not what was asked for.
    static uint32_t actual_baud(uint32_t hz) {
        return sercom_actual_baud(hz, S::baud_reg());
    }

    // ---- the ISR body -----------------------------------------------------

    /// The instance's one interrupt body - call from SERCOMn_Handler(),
    /// the program's handler for the instance's vector, and from nowhere
    /// else.
    ///
    /// Every source of this peripheral shares the vector, so the body
    /// starts by asking which of them is both raised AND enabled, then
    /// serves each. Only the two a byte transport needs are ever armed:
    /// RXC and, on demand, DRE. The ERROR interrupt deliberately is not -
    /// erratum 1.17.15 says it does not wake the device and directs the
    /// error check to the RXC path, which is exactly where STATUS is read
    /// anyway (it has to be read before DATA).
    ///
    /// Returns true when the RX ring transitioned empty -> non-empty: the
    /// edge signal for kernel glue ("post RxActivity to the serial AO on
    /// true"). Every empty->non-empty transition reports true and the
    /// consumer only empties the ring by draining it, so no wakeup is
    /// ever lost. Plain (non-kernel) apps may ignore the return value.
    ///
    /// THE RECEIVER IS A TWO-LEVEL BUFFER (31.6.2.6), and an entry takes
    /// every level it finds: RXC is asked again after each character and
    /// the loop ends when it reads clear. One entry per character on a
    /// line slower than the handler, one per two where characters arrive
    /// faster than an entry and its exit - the shape that decides whether
    /// the receiver keeps up at the generator's top rate (sercom.md).
    /// A CLEAN CHARACTER'S PATH IS CALL-FREE: the body, the ring's verbs
    /// and the register accesses are all inline, so a vector the program
    /// places in `.fast_text` (docs/samc21/platform.md) runs it from SRAM
    /// entirely; a receive error and a full ring are calls out of line
    /// (receive_hit(), receive_full()).
    // always_inline: a single call site (the vector binding in the app),
    // so inlining costs no flash and lets the compiler save only the
    // registers it actually uses - see ticker.hpp tick().
    [[gnu::always_inline]] static bool isr() {
        const uint8_t active = S::pending();
        bool edge = false;
        if ((active & SercomFlag::rxc) != 0u) {
            edge = receive();
        }
        if ((active & SercomFlag::dre) != 0u) {
            feed();
        }
        return edge;
    }

    // ---- the DMA half ------------------------------------------------------

    /// The DMAC's interrupt body, for a transport that holds engines - call
    /// from DMAC_Handler(), beside every other owner of the image:
    ///
    ///     extern "C" void DMAC_Handler() { Serial::dma_isr(); }
    ///
    /// THE RECEIVE CHANNEL FIRST. A filled receive block leaves its channel
    /// idle until this body's re-arm, and the receiver's two levels and the
    /// shifter are all that covers the gap: the block's last beat empties
    /// the buffer, and a third character completing with both levels full
    /// overflows (31.6.2.6), three frames after that beat - 480 core cycles
    /// at 3 Mbaud. A transmit block's end only leaves the line idle a while,
    /// so nothing of it runs ahead of a re-arm already asked for. Both are
    /// asked again after each turn, the two flags able to rise while the
    /// other is served - and a receive completion that rises during a
    /// transmit completion's work waits for it: from the flash the two make
    /// about 500 cycles, so the pair holds 2 Mbaud there and not 3, which
    /// this body in SRAM does (docs/samc21/sercom.md, "The receive channel
    /// first").
    ///
    /// On the receive channel a completion means the block filled its run -
    /// half the ring at most - and this is the engine's edge: the run is
    /// published and the channel handed the next one here. WHAT HAS NO EDGE is
    /// a run that stops short of its block's end: this silicon has no idle
    /// detector and no receiver time-out (31.6: RXC, RXS, RXBRK and the errors
    /// are the receiver's whole interrupt list), so the tail of a burst waits
    /// for harvest(), or for more bytes to complete the block.
    ///
    /// On the transmit channel a completion means the block handed over has
    /// gone into DATA, so exactly that many bytes are released from the ring
    /// and the next contiguous run is started. A transfer error on either (a
    /// bus error: the silicon disabled the channel, 25.6.2.8) is a block lost -
    /// abandoned, counted in dma_faults() - and the next run started. The
    /// completions and the launches are one flattened path of the port's
    /// placement (the file header).
    ///
    /// Returns true when the receive ring went from empty to non-empty, the
    /// edge isr() answers with, so the same glue posts RxActivity on it. False,
    /// and free, without an engine.
    [[gnu::always_inline]] static bool dma_isr() {
        if constexpr (has_tx_engine) {
            bool edge = false;
            Hot<Placement>::run([&edge] {
                for (;;) {
                    uint8_t seen = 0;
                    if constexpr (has_rx_engine) {
                        seen = RxEngine::take_interrupt();
                        if (seen != 0u) {
                            edge = receive_block_over(seen) || edge;
                        }
                    }
                    const uint8_t flags = TxEngine::take_interrupt();
                    if (flags != 0u) {
                        if ((flags & TxEngine::flag_error) != 0u) {
                            if (TxEngine::abandon()) {
                                m_dma_faults = m_dma_faults + 1;
                            }
                        } else if ((flags & TxEngine::flag_complete) != 0u) {
                            m_tx.consume(static_cast<typename decltype(m_tx)::index_t>(
                                TxEngine::complete()));
                            if (m_tx.empty()) {
                                m_tx_drained = true;   // the transmit edge: no next run to start
                            }
                        }
                        pump_tx();
                    } else if (seen == 0u) {
                        break;
                    }
                }
            });
            return edge;
        } else {
            return false;
        }
    }

    /// Ask the receive engine what has arrived, publish it, and hand the
    /// channel a new run when its block is over.
    ///
    /// THE OWNER'S VERB, for what no completion will report: the tail of a run
    /// that stopped short of its block's end. When to ask is the owner's
    /// knowledge - a line protocol at its terminator's expected time, a stream
    /// at its end, a kernel time event for a stream of unknown length. Main
    /// context. On the clean path it never waits; behind a receive error it
    /// polls the receiver and the channel unmasked for the hit character's
    /// beat to land - at most 64 polls, about 2000 to 2400 core cycles, the
    /// usual case one or two - then takes one masked step: about 50
    /// instructions when it keeps the errors, about 180 when it publishes and
    /// reports (harvest_settle(), docs/samc21/sercom.md).
    ///
    /// THE READING NEEDS NO SUSPEND: a software suspend of a running channel
    /// corrupts the other channel's live descriptor (docs/samc21/dmac.md, "The
    /// rule"), so the count is DmaRxEngine::remaining()'s, ACTIVE's or the
    /// write-back's, behind the beats at worst and caught up by the next ask. It
    /// is read with interrupts enabled.
    ///
    /// THE MASK COVERS THE DECISION: two contexts produce into the ring, this
    /// verb and the completion's handler. The reading is taken first, unmasked,
    /// with the number of the block it read (DmaRxEngine::block()); under the
    /// mask the number is compared - unchanged, no completion retired that block
    /// and started the next between the two - STATUS and the kept errors are
    /// read, and the landed beats are taken and published (the masked
    /// instructions counted in docs/samc21/sercom.md). A reading of another block is dropped, the completion
    /// having published that block whole. A block found over is left to its
    /// completion (a finished block reads its whole count, so nothing is taken
    /// here), which re-arms it in the handler.
    ///
    /// AN ERROR IS REPORTED AFTER ITS CHARACTER, NEVER BEFORE. STATUS's errors
    /// describe the character at the head of the receiver and stay set until
    /// written (31.6.2.6.2, 31.8.9): one found here may belong to a character
    /// still standing in the receiver, or on a beat the count has not reached -
    /// published after the report, it would be handed out clean. So an error
    /// takes the rare path (harvest_settle()): nothing is published on this
    /// look until the receiver is empty and the channel still, the loss then
    /// reported behind the run that reaches the hit character.
    ///
    /// WHAT IS TRADED AWAY, and it cannot be given back: per-byte error
    /// attribution. With the channel consuming RXC nobody reads STATUS per
    /// character - it is read at each publish, and an error discards what the
    /// ring holds (the SkipRing) rather than a byte; when the loss is settled
    /// at a block's end the DMAC's vector itself reads DATA, the channel idle
    /// between two blocks, and drops what stands in the receiver behind the
    /// block - its two levels and what completes meanwhile - inside the same
    /// reported loss (settle_block_end()). A protocol with its own
    /// framing does not care; a console that wants exact attribution takes no
    /// receive engine.
    ///
    /// Returns true when the receive ring went from empty to non-empty, the
    /// same edge isr() answers with. False, and free, without an engine.
    static bool harvest() {
        if constexpr (!has_rx_engine) {
            return false;
        } else {
            bool edge = false;
            bool hit = false;
            const uint8_t block = RxEngine::block();
            const std::optional<uint16_t> left = RxEngine::remaining();
            {
                typename SamPlatform::CriticalSection cs;
                if (m_rx_armed && left && RxEngine::block() == block) {
                    if ((status_now() | m_rx_hit) == 0u) [[likely]] {
                        edge = publish_landed(*left);
                    } else {
                        hit = true;
                    }
                }
            }
            if (hit) [[unlikely]] {
                edge = harvest_settle(block);
            }
            resume_rx();
            return edge;
        }
    }

    // ---- byte transport (satisfies ByteSink / ByteSource) -----------------

    /// Try to queue one byte for transmission; false when the TX ring is
    /// full. Main context only (the ring's one producer), never from an
    /// interrupt handler; it never waits. Without an engine, arming DRE
    /// is a plain store to INTENSET, so it cannot race the handler's INTENCLR; with one, the DRE
    /// interrupt stays off for good and the engine is nudged instead.
    /// The public behaviour is identical either way - print() still
    /// blocks on a full ring and returns when the bytes are queued.
    static bool write_byte(uint8_t b) {
        check_one_writer<Uart>();   // debug builds: the claimed transport's one writer
        if (!m_tx.push(b)) {
            // A REFUSED BYTE STILL NUDGES. print() answers a false here
            // by trying again for ever, so if this path can leave the
            // transport unpoked the program stops - and it could: the
            // ring is full precisely when nothing is draining it. See
            // nudge_blocked_tx().
            nudge_blocked_tx();
            return false;
        }
        m_tx_used = true;
        if constexpr (has_tx_engine) {
            pump_tx();
        } else {
            S::enable_dre_interrupt(true);
        }
        return true;
    }

    /// Fetch one received byte; false when nothing is pending. Main
    /// context only (the receive ring's one consumer); it never waits. Every
    /// look releases, an empty one included: a look that skipped past a loss
    /// emptied the ring, and a receive engine stalled on it full starts again
    /// here (resume_rx()) - with no block running nothing else would.
    static bool read_byte(uint8_t& b) {
        const auto v = m_rx.pop();
        resume_rx();
        if (!v) {
            return false;
        }
        b = *v;
        return true;
    }

    /**
     * Queue a run of bytes in BULK: copy straight into the ring's own
     * free run and nudge the transport once a run - twice at most, the
     * first byte's own below - instead of once per byte. Returns how
     * many were queued (short of `src.size()` when the ring filled). Main
     * context only, never from an interrupt handler; it never waits, and
     * the caller's span is free again when it returns.
     *
     * WHY THIS EXISTS, measured rather than assumed. write_byte() ends
     * in a nudge - arming DRE on the plain transport, pump_tx() on the
     * engined one - and paying that per byte is what a link faster than
     * about 1 Mbaud runs out of CPU for. The probe app `serial_speed`
     * measured a hard plateau at 98 kB/s through write_byte() at EVERY
     * rate from 1 Mbaud up, while the same wire polled bare
     * reached 299 kB/s at 3 Mbaud: the ceiling was this API, not the
     * silicon and not the cable. Worse, the DMA engine came out SLOWER
     * than the interrupt (64 kB/s), because a pump_tx() per byte starts
     * a fresh block for one byte and the engine never gets a run to move.
     *
     * The ring already had the two halves this needs (write_span() +
     * publish(), util/ring.hpp): a producer may fill the contiguous run
     * it already owns and then publish it, which is exactly one index
     * store. Nothing about the concurrency model changes - this side
     * still writes only its own index - so the engine or the handler
     * draining the other end needs no cooperation.
     *
     * THE FIRST BYTE GOES BEFORE THE COPY, on the plain transport: it is
     * pushed and DRE armed exactly as write_byte() does, so an idle
     * transmitter starts on it while the rest is copied, where a nudge
     * after the copy started the first frame only once the whole run was
     * in the ring. feed() disarms DRE when it pops the ring's last byte,
     * and that first byte WAS the ring, so the rest, once published, is
     * armed again - one more INTENSET store, idempotent: two nudges a run
     * at most. A run that finds the ring full is write_byte()'s refusal,
     * nudge included. WITH AN ENGINE the run is copied whole and the
     * engine pumped once: an engine starts on a block, and a first byte
     * of its own would be a block and a completion interrupt more every
     * run.
     *
     * THE COPY is copy_run(): the runtime's memcpy for a run of at least
     * uart_copy_crossover bytes, the inline byte loop below it (the
     * measurement is there).
     */
    static uint32_t write_bulk(std::span<const uint8_t> src) {
        check_one_writer<Uart>();   // debug builds: the claimed transport's one writer
        uint32_t done = 0;
        if constexpr (!has_tx_engine) {
            // write_byte()'s two steps, spelled here so the run's path
            // holds no call. A full ring is its refusal, nudge included -
            // and so is an empty run, the legal nudge sercom.md documents.
            if (src.empty() || !m_tx.push(src[0])) {
                nudge_blocked_tx();
                return 0;
            }
            S::enable_dre_interrupt(true);
            done = 1;
        }
        while (done < src.size()) {
            const auto room = m_tx.write_span();
            if (room.empty()) {
                break;
            }
            const uint32_t want = static_cast<uint32_t>(src.size()) - done;
            const uint32_t take =
                want < room.size() ? want : static_cast<uint32_t>(room.size());
            copy_run(room.data(), src.data() + done, take);
            m_tx.publish(static_cast<typename decltype(m_tx)::index_t>(take));
            done += take;
        }
        if (done != 0u) {
            m_tx_used = true;
        }
        if constexpr (has_tx_engine) {
            if (done != 0u) {
                pump_tx();   // ONE nudge for the whole run - the entire point
            } else {
                nudge_blocked_tx();   // nothing fitted: see write_byte()
            }
        } else if (done > 1u) {
            S::enable_dre_interrupt(true);   // the rest, behind a first byte feed() may have disarmed on
        }
        return done;
    }

    /**
     * Take a run of received bytes in BULK, the mirror of write_bulk():
     * copy out of the ring's own ready run and consume it with one index
     * store, instead of a pop() per byte. Returns how many were taken.
     */
    static uint32_t read_bulk(std::span<uint8_t> dst) {
        uint32_t done = 0;
        while (done < dst.size()) {
            const auto run = m_rx.read_span();
            if (run.empty()) {
                break;
            }
            const uint32_t want = static_cast<uint32_t>(dst.size()) - done;
            const uint32_t take =
                want < run.size() ? want : static_cast<uint32_t>(run.size());
            copy_run(dst.data() + done, run.data(), take);
            m_rx.consume(static_cast<typename decltype(m_rx)::index_t>(take));
            done += take;
        }
        resume_rx();
        return done;
    }

    /// The received bytes IN PLACE: the contiguous run ready to be read,
    /// never wrapping - the receive ring's consumer half under the ring's
    /// own names. With consume() it is util/stream.hpp's SpanSource,
    /// which LineReader drains a run at a time with no copy at all. An empty
    /// look releases as read_byte()'s does: one that skipped past a loss
    /// emptied the ring, and a consumer handed nothing calls no consume().
    static std::span<const uint8_t> read_span() {
        const std::span<const uint8_t> run = m_rx.read_span();
        if (run.empty()) {
            resume_rx();
        }
        return run;
    }

    /// Release the first `count` bytes of read_span(), oldest first, clamped
    /// to what is queued.
    static void consume(uint32_t count) {
        constexpr uint32_t most = decltype(m_rx)::capacity();
        m_rx.consume(static_cast<typename decltype(m_rx)::index_t>(count < most ? count : most));
        resume_rx();
    }

    // ---- introspection -----------------------------------------------------

    static auto rx_pending() { return m_rx.count(); }

    /// THE WIRE IS IDLE: nothing queued, no block in flight, and the last
    /// stop bit off the pad. TXC is that last clause exactly - set when
    /// the shifter has emptied with nothing new in DATA, cleared by any
    /// write to DATA (31.6.2.5, 31.8.8), the transmit channel's beats
    /// included, so it never answers for a frame before the current one.
    /// The ring's emptiness covers the other two: the engine releases a
    /// block's bytes only at its completion, when its last beat has
    /// written DATA. A port that has sent nothing since init() has TXC
    /// clear and is idle (m_tx_used).
    static bool tx_idle() { return m_tx.empty() && (!m_tx_used || S::txc_flag()); }

    /// The bytes write_bulk() would take now: the transmit ring's free
    /// count (util/stream.hpp's RoomSink). Main context, the ring's
    /// producer; one read of the consumer's index, never waits. Without
    /// an engine the room grows a byte at a time as feed() hands DATA the
    /// ring's bytes; with one, a block holds its run (half the ring at
    /// most) until its completion, so the room grows a block at a time.
    static uint32_t tx_room() { return m_tx.room(); }

    /// The transmit ring's capacity: tx_room() when nothing is queued, the
    /// most a writer can ever find free (util/line_writer.hpp keeps its
    /// stages within it).
    static constexpr uint32_t tx_capacity() { return decltype(m_tx)::capacity(); }

    /// The transmit edge, told once (util/stream.hpp's EdgeSink): true when the
    /// transmitter has run the ring dry since the last true, the read clearing
    /// it. Raised by isr() on the DRE entry that hands DATA the ring's last
    /// byte and disarms DRE - that byte and the one in the shift register still
    /// to go - and, with the engine, by dma_isr() on the completion that leaves
    /// the ring empty: the glue reads it right after that body, in the same
    /// vector (the SERCOM's, or DMAC_Handler under the engine). From main
    /// context the read is safe too, while that context is the ring's one
    /// producer: only a write it makes can arm the next edge.
    [[gnu::always_inline]] static bool tx_drained() {
        const bool drained = m_tx_drained;
        if (drained) {
            m_tx_drained = false;
        }
        return drained;
    }

    static uint8_t rx_overruns() { return m_rx_overruns; }

    /**
     * The skip epoch (util/stream.hpp's SkippingSource, docs/design/
     * serial.md): a count, modulo 2^8 (the SkipRing's own byte, returned
     * widened) and never cleared - neither by clear_errors() nor by
     * init() -, that moves by one at each skip of the characters the line
     * carried and the receive ring does not deliver clean: a step an
     * event, not a character. A reader that
     * compares it at every run knows a run is not contiguous with the one
     * before.
     *
     * It is the SkipRing's skips(): a character dropped on a full ring or
     * for a frame or parity error, and an overflow (BUFOVF: one at least
     * lost in the hardware before the character in hand), each reported to
     * the ring, a skip made at the consumer's next read_span() - which
     * discards what the ring held, so the count moves between the run
     * before the loss and the run after it. Rare paths only: nothing on a
     * clean character's path.
     */
    static uint32_t rx_skips() { return m_rx.skips(); }

    /// How the receive engine settled its receive errors since init()
    /// (UartSettles). Main context. All zero, and free, without the engine.
    static UartSettles rx_settles() {
        if constexpr (has_rx_engine) {
            return UartSettles{.at_harvest = m_settled_harvest,
                               .kept = m_kept_harvest,
                               .at_block_end = m_settled_block_end,
                               .dropped = m_dropped,
                               .unsettled = m_unsettled};
        } else {
            return {};
        }
    }

    static uint8_t frame_errors() { return m_frame_errors; }
    static uint8_t parity_errors() { return m_parity_errors; }
    static uint8_t hw_overruns() { return m_hw_overruns; }

    /// Blocks this transport had to throw away - a transmit block the
    /// silicon stopped running (nudge_blocked_tx()) or a bus error on either
    /// channel (dma_isr()). Inside the rule (docs/samc21/dmac.md) the one known
    /// cause is another owner's channel disabled mid-block beside this one;
    /// every suite judges this zero. Always 0, and free, without the engine.
    static uint8_t dma_faults() {
        if constexpr (has_tx_engine) {
            return m_dma_faults;
        } else {
            return 0;
        }
    }

    static void clear_errors() {
        m_rx_overruns = 0;
        m_frame_errors = 0;
        m_parity_errors = 0;
        m_hw_overruns = 0;
        if constexpr (has_tx_engine) {
            m_dma_faults = 0;
        }
    }

    /// Stop the transport and hand everything back: the engines first (a
    /// channel still writing DATA of a SERCOM being torn down is the one
    /// teardown order that matters), then the NVIC line, the peripheral -
    /// disabled before its clocks are gated, and not reset: init() resets it
    /// (Sercom::release(), the release contract) - both clocks and the two
    /// pins.
    ///
    /// THE TRANSMIT BLOCK IN FLIGHT ENDS FIRST. A channel is disabled only at
    /// its block's end or when no other channel runs (docs/samc21/dmac.md, "The
    /// rule"), and another owner's channel may be running. So this waits for
    /// the block's own end - the channel disabled by the silicon (25.6.2.6), so
    /// no vector is needed and it holds under a mask - bounded by the block's
    /// wire time, and a block that outlives the bound is disabled anyway: a
    /// transmitter that stopped would otherwise hold the release for ever. A
    /// receive block has no end on an idle line, and it goes after the transmit
    /// one, which by then leaves no other channel running: the pair holds the
    /// whole budget. What the ring still held is dropped. Setup verb, main
    /// context.
    static void release() {
        if constexpr (has_tx_engine) {
            uint32_t spins = tx_block_spins(TxEngine::in_flight());
            while (TxEngine::running() && spins-- != 0u) {
            }
            TxEngine::release();
        }
        if constexpr (has_rx_engine) {
            RxEngine::release();
            m_rx_armed = false;
            m_rx_stalled = false;
        }
        Nvic::disable(S::irq());
        S::release();
        TxPin::release();
        RxPin::release();
    }

private:
    /**
     * The producer has been refused: the transmit ring is full, which is
     * exactly the state in which nothing is draining it. Repair whatever
     * is repairable, then nudge.
     *
     * THE DEAD-BLOCK PREDICATE: a channel waiting for a trigger that
     * stands. The peripheral says its transmit buffer is EMPTY (DRE) and
     * its shifter has finished (TXC) - DRE is this channel's trigger, high
     * - and the channel says it is ENABLED with no trigger pending and no
     * beat moving (DmaTxEngine::waiting(): CHCTRLA.ENABLE, CHSTATUS.PEND
     * and BUSY). A channel with beats left takes DRE's request and fills
     * DATA within one beat, so it cannot read that way; this one has lost
     * its trigger or is running a descriptor that is not the one
     * programmed. So the block is not slow, it is dead, and the only thing
     * to do is throw it away and start the next one. No timer, no rate,
     * no guess: the contradiction IS the evidence.
     *
     * THE ENGINE'S OWN "IN FLIGHT" IS NOT THE CHANNEL'S, and the
     * predicate asks the channel because of it. busy() is software: it
     * stays true from a block's last beat until dma_isr() hears the
     * completion, and it is true again for a block the handler has just
     * started whose first beat has not landed. Main context preempted
     * across that handler for a character time sees DRE and TXC both up
     * in either window - measured at 2 Mbaud with ONE channel and no
     * erratum in reach: blocks abandoned in nine echoes of twenty, up to
     * four in one, when the test was busy() and the flags alone. A
     * finished single block is DISABLED (25.6.2.6) and a just-started one
     * shows PEND - measured on 3376 starts onto a standing DRE, never
     * "nothing pending" (docs/samc21/sercom.md) - so neither reads as
     * waiting. And the three readings are taken under the mask, so the
     * handler cannot complete one block and start the next between them;
     * the abandon itself runs unmasked, a dead channel raising no
     * interrupt that could change its state.
     *
     * What kills a block that way, measured: another channel disabled
     * mid-block beside this one, which loses this one's pending trigger
     * (docs/samc21/dmac.md, "The rule"), and outside the rule erratum 1.10.4,
     * a third channel corrupting this one's write-back. Without the repair
     * a dead block would leave the transport simply stopped: busy() true
     * for ever,
     * pump_tx() returns at its first line every time, the ring fills,
     * and print() spins in Ring::push with the board silent. A
     * corruption that leaves DATA full or the transmitter off (DRE
     * clear) is beyond it: the predicate sees only the dead block that
     * left the transmitter idle and asking.
     *
     * WITHOUT an engine there is nothing to repair and the nudge is the
     * ordinary one - arming DRE, which write_byte() would have done
     * anyway had the byte fitted.
     */
    static void nudge_blocked_tx() {
        if constexpr (has_tx_engine) {
            // The cheap half first, unmasked: this path runs on every
            // refused byte of a spinning print(), and almost always one of
            // the two is false.
            if (TxEngine::busy() && transmitter_idle() && tx_block_dead()) {
                if (TxEngine::abandon()) {
                    increment_masked<SamPlatform::CriticalSection>(m_dma_faults);
                }
            }
            pump_tx();
        } else {
            S::enable_dre_interrupt(true);
        }
    }

    /// DRE and TXC both up: nothing in DATA, nothing in the shifter.
    static bool transmitter_idle() {
        constexpr uint8_t idle = SercomFlag::dre | SercomFlag::txc;
        return (S::flags() & idle) == idle;
    }

    /// The predicate's DECISION, under the mask (see nudge_blocked_tx()):
    /// the engine claims a block, its channel waits, the trigger stands.
    static bool tx_block_dead() {
        typename SamPlatform::CriticalSection cs;
        return TxEngine::busy() && TxEngine::waiting() && transmitter_idle();
    }

    /// The turns of a one-register poll a transmit block of `count` bytes can
    /// take on the wire: thirteen bits a frame at most (31.6.2.2's longest,
    /// nine data bits, parity and two stops) and the bit's core cycles read
    /// back from BAUD, f_ref / f_baud = 16 x 65536 / (65536 - BAUD) (table
    /// 30-2, arithmetic at 16x). A poll turn takes several core cycles, so this
    /// is the block's time with room over it; the other regimes the resource
    /// offers are faster at one BAUD. Rare path: a division.
    static uint32_t tx_block_spins(uint32_t count) {
        const uint32_t room = 65536u - S::baud_reg();
        const uint32_t cycles_a_bit = room == 0u ? 1048576u : 1048576u / room;
        return (count + 2u) * 13u * cycles_a_bit;
    }

    /**
     * Hand the transmit engine the next contiguous run of the TX ring,
     * if it is free to take one.
     *
     * TWO CONTEXTS, ONE CONSUMER. This runs both from write_byte() in
     * main context and from dma_isr() in the handler, and it is the
     * ring's CONSUMER side in both - which the SPSC contract allows only
     * one of. The engine's reservation is what makes the two into one
     * logical consumer: it is taken under the critical section, and the
     * context that holds it is the only one that reads the run and starts
     * the block - the other finds the engine reserved and returns. The
     * consumer index moves only in dma_isr(), on a completion, which no
     * reserved engine with no block in flight can raise.
     *
     * The run is contiguous by construction: read_span() stops at the
     * end of the buffer, so a wrapped ring goes out in two blocks and
     * the second is started by the first one's completion.
     */
    static void pump_tx() {
        if constexpr (has_tx_engine) {
            {
                // THE MASK COVERS THE CLAIM AND NOTHING ELSE: a
                // test-and-set of the engine's busy flag. Once it is held,
                // no completion of this engine can land - no block of it
                // is in flight - so the ring's run and the channel's
                // programming need no mask at all.
                typename SamPlatform::CriticalSection cs;
                if (!TxEngine::reserve()) {
                    return;
                }
            }
            auto run = m_tx.read_span();
            if (run.empty()) {
                TxEngine::cancel();
                return;
            }
            // HALF THE RING AT MOST: the block's completion is what frees
            // its slots, so a block of the whole ring leaves a producer
            // longer than the ring nothing to refill until the wire has
            // gone idle - measured, a 4096-byte print through a 2048-byte
            // ring waited a whole copy at 3 Mbaud (sercom.md).
            if (run.size() > tx_block_most) {
                run = run.first(tx_block_most);
            }
            // NO KICK. DRE is a level the channel serves as it finds it:
            // standing at the enable - or when arm() selected the
            // trigger onto it - it fires the first beat by itself (and a
            // DRE that rose and fell while the channel was disabled leaves
            // nothing, samc21/dmac.hpp). Measured on 3376 block
            // starts, after a DRE standing up to 1.8 ms among them: the
            // first beat had always landed by the next register read, and
            // a kick that came after it had started was a second beat
            // into a full DATA (one byte of a block lost, sercom.md).
            (void)TxEngine::launch(run);
            // BORN DEAD (tx_born_dead()): abandoned, counted, and the run
            // offered once more on the reset channel; dead again, the engine is
            // left free and the next write or nudge starts it.
            if (tx_born_dead()) [[unlikely]] {
                relaunch_born_dead();
            }
        }
    }

    /// THE BLOCK'S BIRTH, LOOKED AT ONCE. The dead-block predicate of the
    /// refused write (nudge_blocked_tx()) needs TXC, which only a frame's
    /// departure raises: a block that dies before its first beat, as the
    /// first one after init(), never meets it, and every writer would spin.
    /// So the launch looks: enabled, nothing pending or moving and DRE
    /// standing. A live channel read right after its enable shows the first
    /// beat pending or moving (measured on 3376 starts, the predicate's
    /// comment), or has taken it. One masked pair and one load a block on the
    /// clean path, the confirmation out of line.
    [[gnu::always_inline]] static bool tx_born_dead() {
        if (!TxEngine::waiting() || !S::dre_flag()) [[likely]] {
            return false;
        }
        return tx_born_dead_confirmed();
    }

    /// The look taken 64 times more, look k after a spin of k turns: the steps
    /// between looks grow by one, so their phase against any frame period
    /// moves and no frame keeps them all inside the few cycles between a
    /// DRE's rise and the arbiter's PEND, the one instant a live channel reads
    /// that way. Dead at every look, it is dead.
    [[gnu::noinline, gnu::cold]] static bool tx_born_dead_confirmed() {
        for (uint8_t k = 0; k < 64u; ++k) {
            for (volatile uint8_t spin = 0; spin < k; spin = static_cast<uint8_t>(spin + 1u)) {
            }
            if (!TxEngine::waiting() || !S::dre_flag()) {
                return false;
            }
        }
        return true;
    }

    /// A born-dead block abandoned (counted in dma_faults(); the channel reset
    /// and its trigger written back, DmaChannel::take()) and its run - the
    /// ring's, unconsumed - launched once more; dead again, abandoned and left.
    [[gnu::noinline, gnu::cold]] static void relaunch_born_dead() {
        for (uint8_t tries = 0; tries < 2u; ++tries) {
            if (TxEngine::abandon()) {
                increment_masked<SamPlatform::CriticalSection>(m_dma_faults);
            }
            if (tries != 0u) {
                return;
            }
            {
                typename SamPlatform::CriticalSection cs;
                if (!TxEngine::reserve()) {
                    return;
                }
            }
            auto run = m_tx.read_span();
            if (run.empty()) {
                TxEngine::cancel();
                return;
            }
            if (run.size() > tx_block_most) {
                run = run.first(tx_block_most);
            }
            (void)TxEngine::launch(run);
            if (!tx_born_dead()) {
                return;
            }
        }
    }

    /// The receive channel's flags, in the DMAC's vector: a completion
    /// publishes its run and re-arms, and the re-arm is the race against the
    /// receiver's two levels (dma_isr()). harvest() never retires a block, so
    /// a completion here is always the armed block's.
    /// A bus error loses what the block held, abandoned and counted. True when
    /// the ring went from empty to non-empty.
    [[gnu::always_inline]] static bool receive_block_over(uint8_t flags) {
        bool edge = false;
        if ((flags & RxEngine::flag_error) != 0u) {
            RxEngine::abandon();
            m_dma_faults = m_dma_faults + 1;
            m_rx.lost();
        } else if ((flags & RxEngine::flag_complete) != 0u) {
            const bool was_empty = m_rx.empty();
            m_rx.publish(static_cast<typename decltype(m_rx)::index_t>(RxEngine::complete()));
            edge = was_empty;
        }
        m_rx_armed = false;
        // STATUS BEFORE THE RE-ARM, and the receiver emptied behind an error.
        // The block's beats have all landed and are published, so an error in
        // STATUS belongs to one of them - reported now, behind its run - or to
        // a character standing in the receiver's two levels (STATUS speaks for
        // the head, 31.8.9), which the next block's first beat would take and
        // hand out after the skip, clean. The channel is idle until the re-arm,
        // so the receiver is this handler's alone: settle_block_end() drops
        // what stands there before the report. A loss harvest() could not
        // settle (m_rx_hit) is settled here the same way. The clean path's
        // cost ahead of the race is two loads, an AND, an OR and a branch -
        // m_rx_hit's load and the OR over STATUS's alone (release listing).
        if ((status_now() | m_rx_hit) != 0u) [[unlikely]] {
            settle_block_end();
        }
        rearm_rx();
        return edge;
    }

    /// The next contiguous run of FREE space in the receive ring on the channel:
    /// half the ring at most, the three descriptor stores unmasked, the enable and
    /// the claim it sets one step under the mask. Only the completion that retired
    /// the last block calls this, or init(), or the consumer resuming a stalled
    /// engine, so neither the handler nor harvest() touches the slot meanwhile.
    ///
    /// The engine writes straight into the ring's slots - memory the SPSC invariant
    /// has made the producer's alone - and nothing is visible to the consumer until
    /// a publish. An empty run means the ring is full: the channel is left idle, the
    /// stall counted in rx_overruns(), and what the line carries beyond the
    /// receiver's two levels is lost in the hardware, BUFOVF counted and reported at
    /// the next look at STATUS. Nothing would re-arm it, no block running, so the
    /// consumer's next look does (resume_rx()), an empty one included.
    ///
    /// ONE STALL, ONE OVERRUN: the stall lasts from the re-arm that found no room
    /// to the one that starts a block, and that one clears it - under the mask,
    /// before the enable, so a block of one slot completing at once (the
    /// receiver's levels standing) finds the stall over and may count the next.
    /// A re-arm asked on a ring still full (an owner's harvest(), consume(0), an
    /// empty read_bulk()) finds the stall standing and counts nothing.
    [[gnu::always_inline]] static void rearm_rx() {
        if constexpr (has_rx_engine) {
            auto room = m_rx.write_span();
            if (room.empty()) {
                if (!m_rx_stalled) {
                    m_rx_overruns = m_rx_overruns + 1;
                    m_rx_stalled = true;
                }
                return;
            }
            const uint32_t count =
                room.size() > rx_block_most ? rx_block_most : static_cast<uint32_t>(room.size());
            RxEngine::prepare(room.data(), static_cast<uint16_t>(count));
            typename SamPlatform::CriticalSection cs;
            m_rx_armed = true;
            m_rx_stalled = false;
            RxEngine::launch();
        }
    }

    /// The receive errors STATUS holds now.
    [[gnu::always_inline]] static uint16_t status_now() {
        return static_cast<uint16_t>(S::status() & SercomStatus::receive_errors);
    }

    /// The receive errors STATUS holds, taken: cleared by being written
    /// (31.8.9) with the combined ERROR flag that travels with them, never by
    /// a read of DATA, so the clear takes no character the channel is owed.
    [[gnu::always_inline]] static uint16_t take_errors() {
        const uint16_t errors = status_now();
        if (errors != 0u) {
            S::clear_status(errors);
            S::clear_flags(SercomFlag::error);
        }
        return errors;
    }

    /// The landed beats a reading counts, taken and published; true when the
    /// ring went from empty to non-empty. Under the caller's mask, the block
    /// the reading was taken of still the armed one.
    [[gnu::always_inline]] static bool publish_landed(uint16_t remaining) {
        const bool was_empty = m_rx.empty();
        const uint16_t fresh = RxEngine::take_landed(remaining);
        if (fresh == 0u) {
            return false;
        }
        m_rx.publish(static_cast<typename decltype(m_rx)::index_t>(fresh));
        return was_empty;
    }

    /// Receive errors counted by class, where they are taken from STATUS - so a
    /// count moves even while its loss waits for a look that settles it (a
    /// receiver that never empties included). The loss itself is reported to
    /// the SkipRing apart, at the engine's granularity - a run and not a byte,
    /// the honest resolution this mode has - and only once every character it
    /// may belong to has been published or dropped (the callers').
    [[gnu::noinline, gnu::cold]] static void count_errors(uint16_t errors) {
        if ((errors & SercomStatus::overflow) != 0u) {
            m_hw_overruns = m_hw_overruns + 1;
        }
        if ((errors & SercomStatus::frame_error) != 0u) {
            m_frame_errors = m_frame_errors + 1;
        }
        if ((errors & SercomStatus::parity_error) != 0u) {
            m_parity_errors = m_parity_errors + 1;
        }
    }

    /// The turns drop_standing() takes at most. A turn reads at most four
    /// characters and the flags, a few dozen cycles; a character completes
    /// at most once a frame, 112 core cycles at the fastest the generator
    /// makes (3 Mbaud, 5N1: seven bits of sixteen cycles at 48 MHz), so the
    /// second turn finds the receiver empty after its clear, and the third is
    /// margin.
    static constexpr uint8_t drop_turns = 3;

    /// The receiver's standing characters dropped and their errors taken,
    /// the clear proven to follow every character whose flag it wipes. A turn
    /// reads DATA while RXC stands - "empty the two-level RX buffer by reading
    /// RxDATA, until the receiver complete interrupt flag (INTFLAG.RXC) is
    /// cleared" (31.6.2.6.2) - gathering STATUS before each read (31.8.9: it
    /// speaks for the head), clears the errors, and asks RXC again: a character
    /// that completed between the reads and the clear may have lost its flag
    /// to the clear, and the next turn drops it too. Returns the errors
    /// gathered, with rx_unsettled when the turns ran out on a standing
    /// character. ON AN IDLE CHANNEL ALONE (the completion's, before its
    /// re-arm): a character read here is one no beat will take.
    [[gnu::noinline, gnu::cold]] static uint16_t drop_standing() {
        uint16_t seen = 0;
        for (uint8_t turn = 0; turn < drop_turns; ++turn) {
            for (uint8_t k = 0; k < 4u && S::rxc_flag(); ++k) {
                seen = static_cast<uint16_t>(seen | status_now());
                (void)S::data();
                m_dropped = static_cast<uint16_t>(m_dropped + 1u);
            }
            seen = static_cast<uint16_t>(seen | take_errors());
            if (!S::rxc_flag()) {
                return seen;
            }
        }
        return static_cast<uint16_t>(seen | rx_unsettled);
    }

    /// The completion's rare path: an error in STATUS, or one harvest() left
    /// unsettled. The block is published and the channel idle, so dropping
    /// what stands in the receiver settles every character the errors may
    /// belong to, and the loss is reported behind the block's run. Should the
    /// turns run out on a standing character (drop_standing()), the loss is
    /// reported now and once more by the next look, which the mark keeps from
    /// publishing anything without a report behind it. The errors harvest()
    /// kept were counted when it took them; those taken here are counted here.
    [[gnu::noinline, gnu::cold]] static void settle_block_end() {
        const uint16_t dropped = drop_standing();
        const uint16_t errors = static_cast<uint16_t>(dropped & SercomStatus::receive_errors);
        if (errors != 0u) {
            count_errors(errors);
        }
        m_rx_hit = static_cast<uint16_t>(dropped & rx_unsettled);
        m_settled_block_end = static_cast<uint16_t>(m_settled_block_end + 1u);
        if ((dropped & rx_unsettled) != 0u) {
            m_unsettled = static_cast<uint16_t>(m_unsettled + 1u);
        }
        rx_lost();
    }

    /// The polls harvest_settle() gives the channel unmasked, each a load of
    /// RXC, a selected read of CHCTRLA under a short mask and two loads of the
    /// controller's busy and pending registers: 18 to 22 instructions in the
    /// release listing, some 30 to 37 core cycles before the flash's wait
    /// states, so 64 polls are at most about 2000 to 2400 cycles, 40 to 50 us
    /// at 48 MHz - several frames at 3 Mbaud, where a standing character waits
    /// for one beat, tens of cycles. The bound is reached only where RXC stays
    /// up over an enabled channel that does not take it (a channel that lost
    /// its trigger), and then every harvest() pays it.
    static constexpr uint8_t settle_polls = 64;

    /// harvest()'s rare path: an error in STATUS, or one taken before and not
    /// reported (m_rx_hit). The hit character may stand in the receiver or ride
    /// a beat not yet counted, so first, unmasked, the channel is given the
    /// receiver's characters: polled until RXC is clear and the channel has
    /// nothing pending or moving (DmaRxEngine::moving()), or its block is over.
    /// Then, under the mask, the block's number compared as on the clean path,
    /// STATUS's errors are taken and kept in m_rx_hit, and THEN the receiver and
    /// the channel asked again, RXC first: clear and still, every character
    /// that completed before the clear - whose flag the clear may have wiped -
    /// has been taken by a beat that has landed, so the count read after them
    /// reaches it; the landed beats are published and the loss reported behind
    /// them. Not still - a character arriving in the gap, or the block over
    /// with its completion waiting behind this mask - nothing is published, and
    /// the next look settles the kept errors: harvest(), or the completion,
    /// which empties the receiver itself. A reading refused (observe()'s erratum
    /// check), or one the block ended under, waits the same way. A completion that ran during the polls has
    /// settled STATUS's errors itself, and the block's number says so.
    [[gnu::noinline, gnu::cold]] static bool harvest_settle(uint8_t block) {
        for (uint8_t poll = 0; poll < settle_polls; ++poll) {
            if (RxEngine::idle() || (!S::rxc_flag() && !RxEngine::moving())) {
                break;
            }
        }
        typename SamPlatform::CriticalSection cs;
        if (!m_rx_armed || RxEngine::block() != block) {
            return false;
        }
        const uint16_t taken = take_errors();
        if (taken != 0u) {
            count_errors(taken);
            m_rx_hit = static_cast<uint16_t>(m_rx_hit | taken);
        }
        if (RxEngine::idle() || S::rxc_flag() || RxEngine::moving()) {
            m_kept_harvest = static_cast<uint16_t>(m_kept_harvest + 1u);
            return false;
        }
        // The block asked once more AFTER the reading: one that ended under it
        // - a character completing and taken as its last beat - reads its
        // whole count, takes nothing, and would leave the hit character to
        // its completion's publish, behind this report.
        const std::optional<uint16_t> count = RxEngine::remaining();
        if (!count || RxEngine::idle()) {
            m_kept_harvest = static_cast<uint16_t>(m_kept_harvest + 1u);
            return false;
        }
        const bool edge = publish_landed(*count);
        if (m_rx_hit != 0u) {
            m_rx_hit = 0;
            m_settled_harvest = static_cast<uint16_t>(m_settled_harvest + 1u);
            rx_lost();
        }
        return edge;
    }

    /// The consumer looked: a receive engine left idle on a full ring gets its run
    /// now if the look freed room (rearm_rx() ends the stall only by starting a
    /// block). A flag test on the consumer's path, and no mask: a stalled engine has
    /// no block, so no completion can come and the handler cannot touch it.
    [[gnu::always_inline]] static void resume_rx() {
        if constexpr (has_rx_engine) {
            if (m_rx_stalled) {
                rearm_rx();
            }
        }
    }

    /// The copy into the transmit ring's free run and out of the receive
    /// ring's ready one: two pointers and the test at the bottom - a load,
    /// a store, two steps and one branch a byte - unless the run is at
    /// least uart_copy_crossover long, where the runtime's memcpy moves it
    /// in words whatever the alignment of its two ends (rt/rt.cpp). `len`
    /// is at least one.
    [[gnu::always_inline]] static void copy_run(uint8_t* to, const uint8_t* from, uint32_t len) {
        if (len >= uart_copy_crossover) {
            std::memcpy(to, from, len);
            return;
        }
        uint8_t* const end = to + len;
        do {
            *to++ = *from++;
        } while (to != end);
    }

    /// Every received character the two-level buffer holds: per character
    /// STATUS first (it belongs to the character about to be read), then
    /// DATA (which is what advances the FIFO and clears RXC), then RXC
    /// asked again. A buffer overflow means the hardware ALREADY lost
    /// bytes, but the one in hand is good; a frame or parity error means
    /// this one is not, and it is dropped. The edge is the ring's empty ->
    /// non-empty across the whole entry.
    [[gnu::always_inline]] static bool receive() {
        const bool was_empty = m_rx.empty();
        bool pushed = false;
        do {
            const uint16_t st = S::status();
            const uint8_t byte = static_cast<uint8_t>(S::data());
            const uint16_t errors = static_cast<uint16_t>(st & SercomStatus::receive_errors);
            // THE CLEAN CHARACTER'S PATH STAYS IN THE BODY; the errors,
            // the full ring and the losses they report are calls out of
            // line (receive_hit(), receive_full()).
            if (errors == 0u) [[likely]] {
                if (m_rx.push(byte)) [[likely]] {
                    pushed = true;
                } else {
                    receive_full();
                }
            } else {
                pushed = receive_hit(errors, byte) || pushed;
            }
        } while (S::rxc_flag());
        return was_empty && pushed;
    }

    /// THE RARE PATHS, OUT OF LINE: a character that found the ring full,
    /// and one that carries a receive error - counted, cleared, and its
    /// loss reported. Kept out of the handler's body so the clean
    /// character's path keeps its registers: inlined, a rare path's
    /// counters spill the character to the stack (counted in the release
    /// listing); out of line the clean path costs 218 cycles a character
    /// from the flash (letter u of bench_samc; 140 from SRAM,
    /// bench_samc_ram).
    [[gnu::noinline, gnu::cold]] static void receive_full() {
        m_rx_overruns = m_rx_overruns + 1;
        rx_lost();
    }

    /// True when the character was kept and pushed. BUFOVF reports the
    /// characters lost before it, which is kept; FERR or PERR drop it.
    [[gnu::noinline, gnu::cold]] static bool receive_hit(uint16_t errors, uint8_t byte) {
        S::clear_status(errors);
        S::clear_flags(SercomFlag::error);   // the combined flag travels with them
        if ((errors & SercomStatus::overflow) != 0u) {
            m_hw_overruns = m_hw_overruns + 1;
            rx_lost();   // the characters lost BEFORE this one
        }
        bool keep = true;
        if ((errors & SercomStatus::frame_error) != 0u) {
            m_frame_errors = m_frame_errors + 1;
            keep = false;
        }
        if ((errors & SercomStatus::parity_error) != 0u) {
            m_parity_errors = m_parity_errors + 1;
            keep = false;
        }
        if (!keep) {
            rx_lost();
            return false;
        }
        if (m_rx.push(byte)) {
            return true;
        }
        receive_full();
        return false;
    }

    /// A character the interrupt receiver lost, reported to the SkipRing.
    [[gnu::always_inline]] static void rx_lost() { m_rx.lost(); }

    /// Feed the next byte and disarm when the ring drains (write_byte()
    /// re-arms). No race with write_byte(): a handler on this core runs
    /// to completion against the main context, so the ring test and the
    /// disarm are one indivisible step from main's point of view.
    [[gnu::always_inline]] static void feed() {
        if (const auto c = m_tx.pop()) {
            S::data(*c);
            if (m_tx.empty()) {
                S::enable_dre_interrupt(false);
                m_tx_drained = true;   // the transmit edge, tx_drained()'s
            }
        } else {
            S::enable_dre_interrupt(false);
        }
    }
};

namespace detail {
/// A pad pair every device of the family bonds, used only to check the
/// concepts below at namespace scope.
inline constexpr UartPads sercom_probe_pads{
    .tx = SercomPad::pad0,
    .rx = SercomPad::pad1,
    .tx_pin = {'A', 4, PinFunction::d},
    .rx_pin = {'A', 5, PinFunction::d},
};
} // namespace detail

static_assert(ByteTransport<Uart<0, detail::sercom_probe_pads>> &&
                  BulkSink<Uart<0, detail::sercom_probe_pads>> &&
                  EdgeSink<Uart<0, detail::sercom_probe_pads>> &&
                  SkippingSource<Uart<0, detail::sercom_probe_pads>>,
              "Uart must satisfy the transport concepts, the skip epoch included");
static_assert(ClockUser<Uart<0, detail::sercom_probe_pads>>,
              "Uart must be listable among a dynamic clock's users");

} // namespace brio
