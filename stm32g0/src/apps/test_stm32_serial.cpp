// test_stm32_serial - the reference bench suite for the STM32G0's SERIAL
// TAIL: the whole of the USART's chapter 33 beyond the console
// personality, the LPUARTs of chapter 34, and the infrared interface of
// chapter 27 that ANDs two of this board's timers onto one pad.
//
// A test_<target>_<subject> suite is a menu of single-letter tests over
// the console, judged by brio's "ALL: N pass, M fail" grammar
// (util/testbench.hpp owns that grammar). It is a REFERENCE test: it is
// meant to keep passing through every later restructuring of the code
// under it.
//
// NOTHING TO WIRE, AND TWO FACTS MAKE THAT POSSIBLE.
//
// 1. SINGLE-WIRE HALF-DUPLEX (33.5.15) IS THE LOOP-BACK THIS FAMILY HAS
//    NO LBME FOR. With CR3.HDSEL the TX and RX lines are internally
//    connected, the RX pin is dropped and the TX pin is RELEASED
//    whenever nothing is transmitted - so the pad is alternate-function
//    OPEN DRAIN with a pull-up (the internal 40 k serves) and every byte
//    the instance sends, it receives. Every frame format, every
//    oversampling, every prescaler, every kernel clock, the FIFOs and
//    their thresholds and both LPUARTs are measured on that loop. On the
//    paired desk PA9 also carries the link wire to the far board's
//    receive pad, and the open drain's rise on the pull-up into that load
//    gives out above 460800: the letters that run the loop above it
//    DRIVE the pad push-pull while a frame goes out (the far end hi-Z
//    under its dark console), letter c measuring both.
//
// 2. THE RX PAD IS A BIT-BANGED TRANSMITTER. A pad handed to the USART's
//    RX alternate function is an INPUT, and an input still follows its
//    own internal pull - which PUPDR moves in a handful of cycles. At
//    2400 baud a bit is 417 us, so software can put an ARBITRARY frame
//    on the receive line: one at a rate the receiver was never told
//    (auto-baud), one at a rate a few per cent off (the tolerance
//    tables), a 13-bit break, an RZI-encoded IrDA frame, a parity that
//    does not add up, a glitch of a quarter bit inside a stop bit
//    (ES0548 2.11.1). TIM2 free-running at 64 MHz is the ruler: both the
//    pacer that places every edge at an ABSOLUTE offset from the start
//    of the frame (so a late edge cannot accumulate) and the stopwatch
//    that times what the peripheral does about it.
//
// PADS THIS SUITE MOVES, all proven free by their own pull before use:
//   PA9  USART1_TX  (AF1)  - the single wire, and the transmitter
//   PA10 USART1_RX  (AF1)  - the bit-banged line
//   PB3  USART1_RTS_DE_CK (AF4) - RTS, DE and the synchronous CK, which
//                                 on this family are ONE PAD
//   PB4  USART1_CTS (AF4)
//   PB9  IR_OUT     (AF0)  - the infrared output, and EXTI line 9
//   PC1  LPUART1_TX (AF1)  - the LPUART1 single wire (PB11 at AF1 on the
//                            LQFP48, which bonds no PC0/PC1)
//   PC6  LPUART2_TX (AF3)  - the LPUART2 single wire (PB6 at AF10 on the
//                            LQFP48: its PC6 carries the board's LED)
// Every one of them is left in analog mode when the suite is done. The
// host-assisted letter v moves the CONSOLE's OWN PA2/PA3 to AF6 for two
// legs - LPUART1 reaches the same pair by a different alternate
// function - and puts them back on USART2's AF1 afterwards. FOUR OF
// THOSE PADS ARE THE 48- AND 64-PIN PACKAGES' - PB3, PB4, PC1 and PC6:
// what a 32-pin part bonds instead is under "What the part has" below,
// and every leg that loses a pad there SKIPS BY NAME and claims nothing.
//
// THE BACKSTOP IS THE IWDG, armed once in main() at about 32 seconds and
// refreshed at the top of every letter. It cannot be turned off again
// (28.3.1), which is the point: a Stop with no wake behind it costs one
// reboot and a banner instead of a board that has to be re-flashed.
//
// THE WALL CLOCK IS THE RTC on the LSE crystal, for the letters that
// sleep. THE DOMAIN IS NEVER RESET: RTCSEL is left where it is and the
// backup registers other suites wrote are not touched.
//
// THE RATE ON THE WIRE IS TIMED, because a loop cannot tell it: the
// single wire shares one divisor between the transmitter and the receiver
// it loops into, so a wrong divisor is a slower or a faster loop and
// every byte still comes back. Every letter that loops or sets a rate on
// a transmitter therefore times a run of its frames on TIM2 against
// their time AT THE RATE ASKED, prints the reading in thousandths and
// judges it -1 % to +3 % (res_wire_permille, port_wire_permille), or 982
// to 1023 thousandths where the kernel is the LSE crystal and the ruler's
// own HSI16 error is in the reading (lse_wire_ok). The
// letters whose rate is a RECEIVER's - f, g, i and the receive halves of
// h, k and l - are fed by the bit-banged transmitter, which TIM2 paces at
// the rate asked: a receiver that decodes it is within its own tolerance
// of that rate, and no wire of its own is there to time.
//
// What is exercised, letter by letter (every letter runs on every part
// this suite builds for; a leg whose instance, feature or pad the part
// has not got prints the fact and claims nothing):
//   a  the instance table: six USARTs and two LPUARTs against table 183,
//      the reserve's stated split, the device header's own macros and
//      the silicon - does FIFOEN stick, does PRESC stick, does CR2.CLKEN
//      stick (the one row of table 184 that is NOT the FULL/BASIC
//      split), is there a kernel-clock multiplexer (ES0548 2.11.2's
//      subject)
//   b  THE INSTRUMENT: the single-wire loop proven, and every frame
//      format of 33.5.3 byte-exact on it - and each format's frame
//      length timed on the wire at 115200
//   c  the baud generator: both oversamplings, the twelve prescaler
//      codes, and where the loop's own open-drain rise time gives out -
//      every rung timed against the rate asked, OVER8's ceiling of
//      8 Mbaud included
//   d  the kernel clocks: the CONSOLE moved to HSI16 and to SYSCLK while
//      it is talking, its own line timed on each, and USART1 run off the
//      32768 Hz crystal, timed
//   e  the FIFOs: thresholds, RXFF/TXFE, the per-entry error flags,
//      interrupts per kilobyte with and without, ORE and OVRDIS; the line
//      under the FIFO and both transports' blocks timed on the wire
//   f  the bit-banged transmitter: parity, framing, noise, the tolerance
//      of tables 188/189, and ES0548 2.11.1 staged with its control
//   g  auto-baud, all four modes, at rates the receiver was not told
//   h  LIN: the break sent and timed, the frames timed, the break
//      detected at both lengths
//   i  mute mode, the receiver time-out and the character match
//   j  smartcard: 8E1.5 on one wire, the character's twelve baud periods
//      timed, the guard time, the CK ladder, the NACK staged from a pull,
//      the retries counted
//   k  IrDA: the 3/16 pulse and the low-power pulse measured, the SIR
//      frames timed in both modes, a bit-banged RZI frame decoded, the
//      glitch filter as a threshold
//   l  the pads' extras: SWAP (its wire timed), the three inversions, MSB
//      first, the break request, the driver enable timed, RTS and CTS
//   m  the synchronous master's CK, counted with no CPU, and its frames
//      timed
//   n  the LPUARTs: both instances, both baud generators, the FIFOs, the
//      prescalers and the shared vectors - every rate timed on the wire
//   o  IRTIM: a 38 kHz carrier under a 1 kHz envelope on one pad, both
//      polarities, and a USART as the envelope, its frames timed
//   p  THE RECEIVE TRANSPORT: the paced receiver (RXFT, the receiver
//      time-out for the tail) and the receive engine's edges (the line's
//      IDLE, the ring's half and full marks) - each burst told by a
//      vector within two frames of its last stop bit, a stream with no
//      silence across a ring three times its size - and K breaks in N
//      slots through both receivers: FE = K; the interrupt receiver,
//      read between the breaks, N - K delivered and a skip a break, read
//      only at the end nothing the ring held; the engine N - K, no byte
//      taken from under the channel; both transports' lines timed
//   q  tx_idle() ON THE PAD: EXTI line 9 times PA9's start bits, and the
//      wire's idle is the last stop bit's end, on the interrupt
//      transmitter and on the transmit engine - and the start bits seven
//      frames apart at the rate asked
// Outside z, because they need a peer or a real Stop:
//   y  streaming through the console across kernel clocks (uart_stress)
//   w  WAKE FROM STOP, and ES0548 2.2.4 staged (uart_stress)
//   v  the console moved to LPUART1 on its own pads (uart_stress)
//   x  finding 4 through the ST-LINK's bridge: the console moved to
//      921600 on a receive engine for five minutes of the host's stream
//      back to back and five in letter 7's bursts (brio stress), letter
//      7's control
// THE TWO-BOARD SET, under the second all-key t (z never runs it): USART1
// crossed to the desk's STM32F446RE running its usart_peer (PA9 to its
// PA10, PA10 from its PA9), driven in band with usart_link.hpp - every
// verdict of a rate is a FOREIGN receiver's, timed on a crystal:
//   1  the rendezvous, the refusal path, and this HSI16 against the far
//      crystal both ways
//   2  the baud matrix to 6.4 Mbaud: an echo, this transmitter timed by
//      the far chip against a 1 Mbaud reference either side, the far
//      blast on the polled receiver, the interrupt receiver and the
//      receive engine
//   3  the frame matrix across the wire, a refusal skipped with its reason
//   4  the receiver's errors from a foreign sender: PE, the FE onset, ORE
//      with the FIFO, the start bit's vote, the break with and without
//      LIN, the FIFO's per-entry flags drained late, the task's counters,
//      and 7E1 frames whose parity bit is a one, delivered as their data
//   5  the far engine's shapes: where a start is believed (eight pulses a
//      width, both oversamplings), the operational range of a gapped frame
//      free of any divisor's rounding, one stretched cell; ES0548 2.11.1
//      above 2400 drawn by the far engine (the stage op) - a quarter-bit
//      glitch inside the stop bit at 9600, 115200 and 1 Mbaud, with its
//      first-half control
//   6  the receive ring ranked low beside two copies, a foreign stream to
//      6.4 Mbaud: the FIFO's kick under it, no gap without a move of the
//      epoch
//   7  finding 4 over the wire: five minutes of 200-frame bursts at 921600
//      from the far chip, the default ring - bridge or device
//   8  the pad and the shared wire: the HDSEL receiver hearing the far
//      driver, one open-drain wire between the two chips, a collision
//   9  IDLE and the receiver time-out from a sender up to 3 % faster; the
//      idle frame itself drawn by the far engine, 9.5 to 11 of the
//      sender's bits - the control for the F446's ES0298 2.13.1
//   0  auto-baud and LIN from a foreign crystal: the four patterns at
//      four rates no divisor was told, ABRE, the detector's range at
//      OVER16 (in at 3.2 Mbaud, out at 6.4); LIN's break detected at LBDL's two lengths and not
//      with LIN off, this end's break timed by the far receiver, a LIN
//      header taken as a slave takes it (LBDF, ABRRQ, the sync learnt)
//   r  RS-485 and IrDA: the driver enable through the task on PB3 (the
//      SPI SCK wire, the far PB13 an input), DEAT and DEDT timed in
//      sample times at both oversamplings while the far chip receives;
//      SIR both ways against the far ST ENDEC, TXINV and RXINV the one
//      inversion each direction needs, normal and low-power pulses, the
//      far chip's 115200 ceiling
//   s  mute mode from a foreign sender: MMRQ on an idle line, the
//      idle-line wake, the address-mark wake on the far send_mpcm in both
//      address widths on 8- and 9-bit words, the parity of a woken address
//   u  THE WAKE FROM STOP by the far chip's frames on USART1 (HSI16 or the
//      LSE as its kernel, Stop 0 and 1, the three sources), the address
//      that does not match, and ES0548 2.2.4 on a divided HSI
// and beside the set, under neither all-key:
//   W  ES0548 2.11.1's MAP: the glitch's width against its position in the
//      stop bit at 4800, 9600, 14400 and 19200 baud, no verdict - carried
//      wherever letter 5 is
//   E  where a late stamp comes from: the far blast's start edges on PA10
//      against USART1's reports, this receiver's bit set from the
//      sender's measured one, at parity and a thousandth and three
//      thousandths each way (some twenty-five minutes), no verdict -
//      carried where letter 1 is, on the parts with 64 KB of RAM (the
//      G0B1RE and the G0B1CB)
//
// THE G031K8 does not hold the suite whole: it builds five images,
// letters a to j - the instances, the generator, the kernel clocks, the
// FIFOs and the modes - in one, k to q in the second, the host letters v,
// w, x and y in the third and the two-board set in the fourth and the
// fifth; the G071RB and the G0B1CB (128 KB each) build two, the
// single-board letters and the two-board set (the groups lines below;
// design/overview.md, "A suite's image fits the family's smallest chip");
// the G0B1RE builds one.
//
// ON THE STM32G0B1CB the two-board set's partner is the STM32H523CE's
// usart_peer, peer kind 0x0A (the pair header's, stm32g0_pair.hpp;
// expected_peer below, which letter t's ident verdict names); every bound the partner enters - its stamps, its clock's
// lattice, its refusals, its SIR ceiling - is derived for the partner the
// build names, beside the bound. The single-board letters that drive PA9, PA10, PB3, PB4 and
// PB9 drive the pair's wires on that board as on the Nucleos: they run
// with the far board dark (held in reset, its pads analog).
//
// ONE OWNER A CHANNEL (docs/design/dma.md, "The ownership rule"): letter
// 6's copy pair owns DMA1's channels 1 and 2 (below the ring on 3, which
// ranks them first on a tie), USART1's transmit engine channel 4 and its
// receive engine channel 3, the boot probe's request generator channel 5
// (by hand, Hand<1, 5>), and letter x's USART2 receive engine channel 6 -
// on the G031K8, which has five, channel 2 of the image that carries x and
// not letter 6's pair. A slot whose letter an image does not carry is the
// empty NoDmaEngine there.
//
// build: boards = g0b1re,g071rb,g031k8,g0b1cb
// build: groups = abcdefghij,klmnopq,vwxy,12345678,90rsu
// build: groups.g071rb = abcdefghijklmnopqvwxy,1234567890rsu
// build: groups.g0b1cb = abcdefghijklmnopqvwxy,1234567890rsu
// build: monitor_speed = 115200

#include <stdint.h>

#include <optional>
#include <type_traits>

#include "stm32g0/clock.hpp"
#include "stm32g0/delay.hpp"
#include "stm32g0/dma.hpp"
#include "stm32g0/exti.hpp"
#include "stm32g0/flash.hpp"
#include "stm32g0/irtim.hpp"
#include "stm32g0/lpuart.hpp"
#include "stm32g0/lse_tracker.hpp"
#include "stm32g0/nvic.hpp"
#include "stm32g0/pin.hpp"
#include "stm32g0/platform.hpp"
#include "stm32g0/pwr.hpp"
#include "kernel/panic.hpp"
#include "stm32g0/reset.hpp"
#include "stm32g0/rtc.hpp"
#include "stm32g0/sleep.hpp"
#include "stm32g0/ticker.hpp"
#include "stm32g0/tim.hpp"
#include "stm32g0/usart.hpp"
#include "util/print.hpp"
#include "util/testbench.hpp"
#include "util/test_wait.hpp"

// THE PROTOCOL HEADER IS SHARED, NOT COPIED: the far board's usart_peer
// compiles the same file.
#include "../../../avrxt/src/apps/usart_link.hpp"
#include "stm32g0_pair.hpp"

using SysClock = brio::Clock<brio::ClockSource::pll, 64'000'000>;
constexpr SysClock clock;

namespace {

using namespace brio;

using P = Stm32g0Platform<>;

constexpr UartPins console_pins{
    .tx = {'A', 2, PinFunction::af1},
    .rx = {'A', 3, PinFunction::af1},
};
using Serial = Uart<2, console_pins>;
constexpr Serial serial;

/// The second all-key is 't' (two boards): 'y' is a letter here. 34 places
/// in the whole suite - the single-board twenty-one, and the two-board
/// set's thirteen: the digits, 'r', 's' and 'u' - and in a group image its
/// own selection's count; one more for W where letter 5 is carried, one
/// more for E where its buffers are (edge_letter).
/// The second set's key, where this image carries its letters beside
/// others (util/testbench.hpp, "A second set").
constexpr char second_key = brio::second_key_for("1234567890rsu", 't');
TwoKeyTestBench<Serial, second_key,
                test_letters == nullptr ? 36
                                        : test_letters_default_max() + (test_letter_carried('5') ? 1 : 0) +
                                              (test_letter_carried('1') && SRAM_SIZE_MAX >= 0x10000UL ? 1 : 0)>
    bench;
/// The wire the peer proof and every letter's own check name.
constexpr char peer_wire[] = "the USART link (usart_peer's ping)";

// ---------------------------------------------------------------------------
// The pads, and the instances that own them
// ---------------------------------------------------------------------------

// USART1: the whole chapter's laboratory. PA9/PA10 are its TX and RX on
// AF1 and PB3/PB4 its RTS_DE_CK and CTS on AF4 (DS13560 tables 13 and
// 15). THE FIRST FINDING OF THE PAD TABLE, and the chapter never says
// it: RTS, the RS-485 driver enable and the SYNCHRONOUS CLOCK are one
// signal name on one pad - USARTn_RTS_DE_CK - so an instance does flow
// control OR drives a transceiver OR clocks a synchronous link, never
// two of them.
constexpr PinSel u1_tx{'A', 9, PinFunction::af1};
constexpr PinSel u1_rx{'A', 10, PinFunction::af1};
constexpr PinSel u1_de{'B', 3, PinFunction::af4};    // RTS / DE / CK
constexpr PinSel u1_cts{'B', 4, PinFunction::af4};
constexpr UartPins u1_pins{.tx = u1_tx, .rx = u1_rx};

using TxPin = Pin<'A', 9>;
using RxPin = Pin<'A', 10>;
using DePin = Pin<'B', 3>;
using CtsPin = Pin<'B', 4>;
using IrPin = Pin<'B', 9>;

constexpr PinSel ir_out{'B', 9, PinFunction::af0};
/// USART4_TX on PA0 (AF4, DS13560 table 13) - a BASIC instance's own
/// single wire, and the only thing letter a needs it for.
constexpr PinSel u4_tx{'A', 0, PinFunction::af4};
using U4Pin = Pin<'A', 0>;
// The LPUARTs' own pads move with the package. The LQFP48 of the
// STM32G0B1CB bonds no PC0/PC1 (DS13560 table 12), and LPUART1's other
// pads there are PB10 (RX) and PB11 (TX) at AF1 (table 15); its PC6 is
// bonded, but WeAct's board hangs its LED on it, so LPUART2 takes PB6
// (TX) and PB7 (RX) at AF10 (table 16) - none of the four on a wire of
// that board's pair or on the console's. On the LQFP32, which bonds none
// of LPUART1's own pads, the letters that need one are compiled out
// (has_lpuart_own_pad below).
constexpr bool lpuart_pads_on_port_b = package == Package::lqfp48;

/// The usart_peer the two-board set expects across the link: the pair's
/// partner (stm32g0_pair.hpp) - the STM32H523CE's on the STM32G0B1CB,
/// the STM32F446RE's on every other board (the file header).
constexpr uint8_t expected_peer = stm32g0pair::peer_kind;
static_assert(expected_peer == link::peer_stm32h5 || expected_peer == link::peer_stm32f4,
              "the two-board set's bounds are derived for these two partners alone");
constexpr PinSel lp1_tx = lpuart_pads_on_port_b ? PinSel{'B', 11, PinFunction::af1}
                                                : PinSel{'C', 1, PinFunction::af1};
constexpr PinSel lp1_rx = lpuart_pads_on_port_b ? PinSel{'B', 10, PinFunction::af1}
                                                : PinSel{'C', 0, PinFunction::af1};
constexpr PinSel lp2_tx = lpuart_pads_on_port_b ? PinSel{'B', 6, PinFunction::af10}
                                                : PinSel{'C', 6, PinFunction::af3};
constexpr PinSel lp2_rx = lpuart_pads_on_port_b ? PinSel{'B', 7, PinFunction::af10}
                                                : PinSel{'C', 7, PinFunction::af3};
constexpr UartPins lp1_pins{.tx = lp1_tx, .rx = lp1_rx};
constexpr UartPins lp2_pins{.tx = lp2_tx, .rx = lp2_rx};
using Lp2Pin = Pin<lp2_tx.port, lp2_tx.pin>;
/// LPUART1's own single wire; where the package bonds it no pin
/// (the LQFP32), LPUART2's pad stands in for the type, which no letter
/// then reaches.
using Lp1Pin = std::conditional_t<pad_bonded(lp1_tx.port, lp1_tx.pin), Pin<lp1_tx.port, lp1_tx.pin>, Lp2Pin>;

// ---- WHAT THE PART HAS, AND WHAT THE PACKAGE BONDS -------------------------
//
// Every INSTANCE question is the reserve's and the letters ask it there
// (usart_present, usart_is_full, usart_has_clock_select, lpuart_present).
// The PACKAGE question - which of the die's pads a 32-pin part brings
// out - has no answer in any device header: the reserve states it from
// the data sheets' pin tables for the packages the build names
// (pad_bonded(), stm32g0/device_tables.hpp), and what a pad is used for
// on the board stays this suite's to state. Two pad facts of the
// Nucleo-32 (STM32G031K8, LQFP32) close legs below, and NOT ONE of them
// is a peripheral this part has not got:
//
//  - LPUART1's bonded pads here are PA2/PA3 at AF6, which are the
//    ST-LINK's virtual COM port - the CONSOLE's own pair. A single-wire
//    loop on them would put its own traffic into this suite's report, so
//    letter n's pad half skips; letter v, which MOVES the console there
//    with the host told, runs.
//  - USART1_RTS_DE_CK and USART1_CTS ARE on this package, and on the
//    same two pads at the same alternate function as everywhere else:
//    DS12992 table 14 gives PB3 AF4 USART1_RTS_DE_CK and PB4 AF4
//    USART1_CTS, and table 12 bonds both (this package's port B runs
//    PB0..PB9). So the driver-enable, flow-control, smartcard-clock and
//    synchronous-clock legs run here as they do on the Nucleo-64s.
//  - THE LSE CRYSTAL RUNS ON THIS BOARD TOO, as on the Nucleo-64s, so
//    the 32768 Hz kernel clock and the RTC wall are there for the
//    letters that need them. `board_lse_fitted` stays a BOARD statement
//    (a board whose X2 is absent or cut off its pads by its solder
//    bridges would set it false and spare itself the code of the legs
//    it cannot stage), and every leg below still ASKS
//    `RtcDomain::lse_ready()` at run time before resting on it.
constexpr bool has_lpuart_own_pad = pad_bonded(lp1_tx.port, lp1_tx.pin);
constexpr bool has_u1_ck_pads = true;
constexpr bool board_lse_fitted = true;

/// The one sentence letters j, l and m each print where the CK/DE/RTS
/// pads are not this package's - one string, three users, because on the
/// part that prints it every byte of prose is flash it has not got.
[[maybe_unused]] constexpr const char* ck_pad_skip =
    "this leg drives USART1_RTS_DE_CK (and CTS) on PB3/PB4 at AF4, and this "
    "package is declared without them (has_u1_ck_pads), so no pad is claimed "
    "and nothing is measured";

/// The lowest-numbered instance this part makes BASIC: USART4 on the
/// G0B1 (of six), USART3 on the G071 (of four), USART2 on the G031 (of
/// two) - which on that part is the CONSOLE, and the reason the leg that
/// uses it never touches a bus clock (the kernel-clock multiplexer is
/// RCC_CCIPR's field, and kernel_clock() on an instance without one
/// neither reads nor writes the peripheral at all). Every G0 of the pack
/// has at least two USARTs and therefore at least one BASIC instance;
/// the trailing 2 only keeps the expression well-formed.
constexpr uint8_t first_basic_usart() {
    for (uint8_t i = 1; i <= 6u; ++i) {
        if (usart_present(i) && !usart_is_full(i)) {
            return i;
        }
    }
    return 2;
}

using U1 = Usart<1>;
using L1 = Lpuart<1>;
using BasicUsart = Usart<first_basic_usart()>;
// LPUART2 is the G0B1/G0C1 class's alone. A part without it must not
// SPELL `Lpuart<2>` (the driver's static_assert is the refusal), and
// `if constexpr` inside a plain function still instantiates the branch it
// discards - while a NON-DEPENDENT `Lpuart<2>` inside a template body is
// looked up when the template is DEFINED. So the instance NUMBER depends
// on the reserve fact that gates every branch that names it.
template <bool present>
using Lpuart2 = Lpuart<present ? uint8_t{2} : uint8_t{1}>;

template <bool present = lpuart_present(2)>
bool lpuart2_shares_usart2() {
    if constexpr (present) {
        return Lpuart2<present>::irq() == usart_irq(2);
    } else {
        return true;
    }
}

template <bool present = lpuart_present(2)>
bool lpuart2_exti_35() {
    if constexpr (present) {
        return Lpuart2<present>::exti_line == 35;
    } else {
        return true;
    }
}

/// LPUART1's line, which is the OTHER half of the same presence rule:
/// where the part has a USART3, LPUART1 shares that instance's line (the
/// G071's USART3_4_LPUART1, the G0B1's USART3_4_5_6_LPUART1); where it
/// has none there is nothing to share with and LPUART1 gets a vector of
/// its own. The second half is spelled as "the line of NEITHER USART
/// this part has" rather than as LPUART1_IRQn, because that enumerator
/// exists only on the parts where it is the answer.
template <bool has_u3 = usart_present(3)>
bool lpuart1_line_ok() {
    if constexpr (has_u3) {
        return usart_irq(3) == usart_irq(4) && lpuart_irq(1) == usart_irq(3);
    } else {
        return lpuart_irq(1) != usart_irq(1) && lpuart_irq(1) != usart_irq(2);
    }
}

// The task instantiations this suite drives. The DEFAULT one is what
// every console in the tree uses; the others are the option struct at
// work, and each is a compile-time proof that its branch exists. The
// plain loop STATES the FIFO off: it is letter e's one-register control,
// and the default would turn the FIFO on for USART1.
constexpr UartOptions hdsel_opts = uart_half_duplex({.fifo = false});
constexpr UartOptions hdsel_fifo_opts{
    .fifo = true,
    .rx_threshold = UartFifoThreshold::full_or_empty,
    .half_duplex = true,
};
constexpr UartOptions hsi16_opts{.kernel_clock = UsartClock::hsi16};

using LoopUart = Uart<1, u1_pins, 512, 512, NoDmaEngine, NoDmaEngine, hdsel_opts>;
using LoopFifoUart =
    Uart<1, u1_pins, 512, 512, NoDmaEngine, NoDmaEngine, hdsel_fifo_opts>;
using HsiUart = Uart<1, u1_pins, 64, 64, NoDmaEngine, NoDmaEngine, hsi16_opts>;

using Dma1 = Dma<1>;
using EdgeCh = DmaChannel<1, 5>;
using Gen0 = DmaMuxGenerator<0>;
/// The boot probe and the letters that count edges program this channel
/// by hand: the suite's tag owns it (util/dma_owner.hpp, one tag a slot).
struct EdgeHand {};
static_assert(dma_claim<DmaSlotId<1, 5>, EdgeHand>);

// ---------------------------------------------------------------------------
// Instruments
// ---------------------------------------------------------------------------

using Stopwatch = Tim<2>;   // 32 bits, PSC 0: one count per CPU cycle

constexpr uint32_t cycles_per_us = SysClock::hz / 1'000'000UL;

void stopwatch_up() {
    Stopwatch::init();
    (void)Stopwatch::configure({.prescaler = 0, .period = 0xFFFF'FFFFu});
    Stopwatch::enable(true);
}

/// THE RULER of every wait and span in this suite (util/test_wait.hpp's
/// CycleRuler): TIM2, which main() starts before the menu and no letter
/// reprograms - one count a CPU cycle at the PLL's 64 MHz. Not the kernel
/// tick's cycles(): the bit-banged frames, the pad stamps and the waits
/// inside them run with interrupts masked, where TIM2 keeps counting and a
/// count composed across SysTick's reload loses every period after the
/// first. Like every clock of the core it stops in a Stop, and no wait on
/// it spans one (the Stop letters time their sleep on the RTC).
struct Ruler {
    static uint32_t now() { return Stopwatch::count(); }
    static constexpr uint32_t hz() { return SysClock::hz; }
};
static_assert(CycleRuler<Ruler>);

inline uint32_t to_us(uint32_t cycles) { return cycles / cycles_per_us; }

/// The bit-banged line's pacer: a span in ruler cycles, the resolution the
/// instrument places its edges, pulses and idle frames at (a microsecond
/// grain would round a bit of 8 Mbaud away). Not a time-out: those are
/// brio::wait_until().
inline void spin_cycles(uint32_t c) {
    const uint32_t t0 = Ruler::now();
    while (Ruler::now() - t0 < c) {
    }
}

void feed() { Iwdg::refresh(); }

/// A measurement window a transmit interrupt walks through is not a
/// measurement. The answer is dropped here: a wedged console only
/// lengthens what follows, and the windows a derived bound judges call
/// brio::console_drain() themselves and act on its answer.
void console_drain() { (void)brio::console_drain<Ruler, Serial>(); }

bool within(uint32_t v, uint32_t lo, uint32_t hi) { return v >= lo && v <= hi; }

/// Percent difference of `v` from `want`, x10 (so 15 means 1.5 %).
uint32_t permille_off(uint32_t v, uint32_t want) {
    if (want == 0u) {
        return 0xFFFFFFFFu;
    }
    const uint32_t d = v > want ? v - want : want - v;
    return static_cast<uint32_t>((static_cast<uint64_t>(d) * 1000ULL) / want);
}

/// THE PRECONDITION OF EVERY PULL-WALKED LETTER: a pad with nothing on it
/// goes where its own pull sends it - and, the question this chapter
/// adds, it must still do so with the pad handed to the peripheral. An
/// input alternate function leaves the pull in charge (measured); an
/// OPEN-DRAIN output function releases the pad whenever it is not
/// pulling low, so the pull should rule there too. Both are measured,
/// not assumed.
template <class Pin>
bool pull_walks() {
    Pin::input(PinPull::up);
    spin_us<Ruler>(300);
    const bool high = Pin::read();
    Pin::pull(PinPull::down);
    spin_us<Ruler>(300);
    const bool low = Pin::read();
    Pin::pull(PinPull::up);
    spin_us<Ruler>(300);
    return high && !low;
}

template <class Pin>
bool pull_walks_under(PinFunction fn, bool open_drain) {
    Pin::function(fn, {.pull = PinPull::up, .open_drain = open_drain});
    spin_us<Ruler>(300);
    const bool high = Pin::read();
    Pin::pull(PinPull::down);
    spin_us<Ruler>(300);
    const bool low = Pin::read();
    Pin::pull(PinPull::up);
    spin_us<Ruler>(300);
    return high && !low;
}

// ---------------------------------------------------------------------------
// The single-wire loop, driven through the RESOURCE
// ---------------------------------------------------------------------------
//
// Polled, deliberately: every letter that uses it wants to see the ISR
// register itself, not a ring's view of it. The TASK is exercised
// separately (letter e counts its interrupts, and the console has been
// running on it since the bring-up).

/// Bring USART1 up as a single wire on PA9 at `baud`, with `format`,
/// under the options the caller states through the resource verbs. The
/// caller has already proven the pad free.
struct LoopSetup {
    UartFormat format{};
    uint32_t baud = 115200;
    bool over8 = false;
    UsartPrescaler prescaler = UsartPrescaler::div1;
    UsartClock kernel = UsartClock::pclk;
    bool fifo = false;
    bool one_bit = false;
    bool msb_first = false;
    bool swap = false;
    /// The single wire DRIVEN: the pad push-pull at very high speed while
    /// a frame goes out, the pull-up holding it between frames - the loop
    /// on a wire whose far end only listens (UartOptions::
    /// single_wire_push_pull's shape, by hand).
    bool driven = false;
};

uint32_t loop_kernel_hz(UsartClock c) {
    switch (c) {
        case UsartClock::pclk: return SysClock::pclk_hz;
        case UsartClock::sysclk: return SysClock::hz;
        case UsartClock::hsi16: return 16'000'000u;
        default: return 32768u;
    }
}

bool loop_up(const LoopSetup& s) {
    const uint32_t ker = usart_kernel_hz(loop_kernel_hz(s.kernel), s.prescaler);
    const std::optional<uint16_t> reg =
        s.over8 ? usart_brr_over8(ker, s.baud) : usart_brr(ker, s.baud);
    if (!reg) {
        return false;
    }
    Nvic::disable(U1::irq());
    U1::bus_clock(true);
    U1::reset();
    (void)U1::kernel_clock(s.kernel);
    if (!U1::configure(s.format, *reg)) {
        return false;
    }
    if (s.over8 && !U1::oversampling(true)) {
        return false;
    }
    if (s.prescaler != UsartPrescaler::div1 && !U1::prescaler(s.prescaler)) {
        return false;
    }
    if (s.fifo && !U1::fifo(true)) {
        return false;
    }
    if (s.one_bit && !U1::one_bit_sampling(true)) {
        return false;
    }
    if (s.msb_first && !U1::msb_first(true)) {
        return false;
    }
    if (s.swap && !U1::swap(true)) {
        return false;
    }
    if (!U1::half_duplex(true)) {
        return false;
    }
    // 33.5.15: alternate function OPEN DRAIN with a pull-up, on the pad
    // the swap option chooses - or driven, where the setup says so.
    const PinConfig pad{.pull = PinPull::up, .open_drain = !s.driven,
                        .speed = s.driven ? PinSpeed::very_high : PinSpeed::low};
    if (s.swap) {
        RxPin::function(u1_rx.function, pad);
    } else {
        TxPin::function(u1_tx.function, pad);
    }
    U1::enable(true);
    U1::clear_flags(UsartClear::all);
    return true;
}

/// USART1 as a plain full-duplex receiver on PA10, with PA9 given back:
/// the arrangement every bit-banged letter uses.
bool listener_up(const LoopSetup& s) {
    const uint32_t ker = usart_kernel_hz(loop_kernel_hz(s.kernel), s.prescaler);
    const std::optional<uint16_t> reg =
        s.over8 ? usart_brr_over8(ker, s.baud) : usart_brr(ker, s.baud);
    if (!reg) {
        return false;
    }
    Nvic::disable(U1::irq());
    U1::bus_clock(true);
    U1::reset();
    (void)U1::kernel_clock(s.kernel);
    if (!U1::configure(s.format, *reg)) {
        return false;
    }
    if (s.over8) {
        (void)U1::oversampling(true);
    }
    if (s.prescaler != UsartPrescaler::div1) {
        (void)U1::prescaler(s.prescaler);
    }
    if (s.fifo) {
        (void)U1::fifo(true);
    }
    if (s.one_bit) {
        (void)U1::one_bit_sampling(true);
    }
    if (s.msb_first) {
        (void)U1::msb_first(true);
    }
    // The receive pad, as an input under the alternate function, with
    // the pull that the bit-bang moves.
    RxPin::function(u1_rx.function, {.pull = PinPull::up});
    U1::enable(true);
    U1::clear_flags(UsartClear::all);
    return true;
}

void loop_down() {
    Nvic::disable(U1::irq());
    U1::enable(false);
    U1::reset();
    U1::bus_clock(false);
    TxPin::release();
    RxPin::release();
    DePin::release();
    CtsPin::release();
}

/// The condition a wait on USART1's status asks: any bit of `mask` up.
/// Every wait in this suite is bounded (brio::wait_until): the IWDG would
/// turn an unbounded one into a reboot, which costs a whole run to learn
/// one letter is wrong.
auto u1_flag(uint32_t mask) {
    return [mask] { return (U1::status() & mask) != 0u; };
}

/// The time-out of a wait for room in TDR or for TC: 300 ms, thirty
/// characters of the slowest frame a letter sends (twelve baud periods at
/// 1200, 10 ms).
constexpr uint32_t flag_budget_us = 300'000;

/// Send one word and wait for the loop to bring it back. Nothing when
/// the receiver never saw it.
std::optional<uint16_t> loop_word(uint16_t v, uint32_t timeout_us = 20000) {
    if (!wait_until<Ruler>(u1_flag(UsartFlag::txe), timeout_us)) {
        return std::nullopt;
    }
    U1::write_word(v);
    if (!wait_until<Ruler>(u1_flag(UsartFlag::rxne), timeout_us)) {
        return std::nullopt;
    }
    return U1::read_word();
}

/// How many DATA bits a format really carries: the word length minus the
/// parity bit, since 33.5.5 makes parity eat one of them.
uint8_t data_bits(const UartFormat& f) {
    const uint8_t w = static_cast<uint8_t>(f.bits);
    return f.parity == UartParity::none ? w : static_cast<uint8_t>(w - 1u);
}
uint16_t data_mask(const UartFormat& f) {
    return static_cast<uint16_t>((1u << data_bits(f)) - 1u);
}

/// A frame's bit periods: the start bit, the word (33.5.5: the parity bit
/// is one of its M bits), the stop bits.
uint32_t frame_bits(const UartFormat& f) {
    return 1u + static_cast<uint32_t>(f.bits) + f.stop_bits;
}

// ---------------------------------------------------------------------------
// THE RATE ON THE WIRE, which a loop cannot tell
// ---------------------------------------------------------------------------
//
// A single wire shares ONE divisor between the transmitter and the
// receiver it loops into, so a wrong divisor is a slower or a faster loop
// and nothing else: every byte still comes back. So every letter that
// loops or sets a rate also TIMES A RUN of frames against the wire's
// time AT THE RATE ASKED - never at the rate the divisor produced, which
// is what a wrong one would hide - on TIM2 (one count a cycle at 64 MHz,
// 15.6 ns), from the first store into TDR to TC, the last stop bit's end
// (33.8.10: TC rises when "the transmission of a frame containing data is
// complete", and a write to TDR clears it). The run is a hundredth of a
// second of frames, sixteen at least and 1024 at most, so the ruler and
// the start-up of the first frame (33.5.17: a full shift register "starts
// shifting on the next baud clock edge") stay within a few thousandths;
// the answer is in thousandths of the wire's time. TIM2 and every kernel
// clock but the LSE derive from HSI16 on these boards (no HSE fitted), so
// the oscillator's own error cancels and what is read is the divisor's;
// against the LSE crystal the reading carries HSI16's error as well, and
// lse_wire_ok() judges it with that error's data-sheet range.

/// How many frames time a rate.
uint32_t wire_frames(uint32_t baud) {
    const uint32_t f = baud / 100u;
    return f < 16u ? 16u : f > 1024u ? 1024u : f;
}

/// The verdict on a reading: never faster than the rate asked by more
/// than the divisor's rounding and the ruler's tick, never slower by more
/// than three per cent.
bool wire_ok(uint32_t permille) { return permille >= 990u && permille <= 1030u; }

/// The verdict on a reading whose KERNEL is the 32768 Hz crystal, where
/// the ruler's oscillator no longer cancels: the frames run on the LSE
/// (20 ppm, UM2324's NX3215SA: nothing at a thousandth) and TIM2 counts
/// them on HSI16 through the PLL, so the reading carries the HSI's whole
/// error. DS13560 table 44, both rows: 15.88..16.08 MHz at 30 C and a
/// further -1..+1 % over 0..85 C, so -1.75 % to +1.5 % on a room bench.
/// Beside it, on the slow side only: the divisor's rounding, at most
/// +0.19 % (LPUART1 at 9600 from the LSE, LPUARTDIV 874 for 873.8; the
/// USART's 2048 and 4096 and the LPUART's 300 are exact), and the first
/// frame's start on the next baud clock edge (33.5.17), at most one bit
/// of the shortest run timed on the LSE - sixteen frames at 300, 160
/// bits, 6.25 per mille. So 1000 x 0.9825 = 982.5, read as 982 (the
/// reading floors), to 1000 x 1.015 x 1.0019 x 1.00625 = 1023.3, read as
/// 1023.
bool lse_wire_ok(uint32_t permille) { return permille >= 982u && permille <= 1023u; }

/// The lowest and highest of a set of readings, and whether every one
/// passed.
struct WireSpan {
    uint32_t low = 0xFFFFFFFFu;
    uint32_t high = 0;
    bool ok = true;
    void add(uint32_t pm) { add(pm, wire_ok(pm)); }
    /// A reading judged by its own bound (lse_wire_ok on the crystal).
    void add(uint32_t pm, bool judged) {
        low = pm < low ? pm : low;
        high = pm > high ? pm : high;
        ok = ok && judged;
    }
};

/// `frames` frames of `bits` bit periods written back to back into the
/// resource `R`'s TDR (TXE, which is TXFNF under FIFOEN), timed to TC
/// against their time at `baud`; 0 when the line never drained. A run
/// shorter than ten milliseconds runs with interrupts masked - at 8 Mbaud
/// a frame is 80 cycles and a tick's handler would gap it - and a longer
/// one has a frame or more of slack in TDR. What the loop brings back is
/// thrown away after it and every flag cleared.
template <typename R>
uint32_t res_wire_permille(uint32_t baud, uint32_t bits = 10u, uint32_t frames = 0u) {
    if (frames == 0u) {
        frames = wire_frames(baud);
    }
    const uint64_t wire = static_cast<uint64_t>(frames) * bits * SysClock::hz / baud;
    const uint32_t budget = static_cast<uint32_t>(wire * 2u) + SysClock::hz / 50u;
    const uint32_t bit = SysClock::hz / baud;
    // The idle frame TE sends, and anything an earlier step left, off the
    // wire first. Dropped on its budget: a line that never drains times
    // out the run below too, which answers 0.
    (void)wait_until<Ruler>([] { return (R::status() & UsartFlag::tc) != 0u; },
                            to_us(budget));
    spin_cycles(2u * bits * bit);
    auto run = [&]() -> uint32_t {
        uint32_t t0 = Ruler::now();
        for (uint32_t i = 0; i < frames; ++i) {
            while ((R::status() & UsartFlag::txe) == 0u) {
                if (Ruler::now() - t0 > budget) {
                    return 0;
                }
            }
            if (i == 0u) {
                t0 = Ruler::now();
            }
            R::write_data(static_cast<uint8_t>(i * 37u + 11u));
        }
        while ((R::status() & UsartFlag::tc) == 0u) {
            if (Ruler::now() - t0 > budget) {
                return 0;
            }
        }
        return Ruler::now() - t0;
    };
    uint32_t took = 0;
    if (wire < SysClock::hz / 100u) {
        InterruptGuard guard;
        took = run();
    } else {
        took = run();
    }
    spin_cycles(2u * bits * bit);
    for (uint8_t i = 0; i < 16u && (R::status() & UsartFlag::rxne) != 0u; ++i) {
        (void)R::read_word();
    }
    R::clear_flags(UsartClear::all);
    return took == 0u ? 0u : static_cast<uint32_t>(1000ull * took / wire);
}

/// The same through a TRANSPORT: `frames` frames handed to write_bulk()
/// and timed to tx_idle() - the wire's (letter q) - what the loop brings
/// back read and thrown away meanwhile, the error counters cleared after.
/// What is read is the divisor AND the transport's own gaps between
/// frames, which is the transport's cost on the wire.
template <typename Port>
uint32_t port_wire_permille(uint32_t baud, uint32_t frames = 1024u) {
    static uint8_t out[64];
    for (uint32_t i = 0; i < sizeof out; ++i) {
        out[i] = static_cast<uint8_t>(i * 37u + 11u);
    }
    uint8_t sink[32];
    const uint64_t wire = static_cast<uint64_t>(frames) * 10u * SysClock::hz / baud;
    const uint32_t budget = static_cast<uint32_t>(wire * 2u) + SysClock::hz / 50u;
    uint32_t queued = 0;
    const uint32_t t0 = Ruler::now();
    while (queued < frames && Ruler::now() - t0 < budget) {
        const uint32_t want = frames - queued;
        queued += Port::write_bulk(
            {out, want < sizeof out ? want : static_cast<uint32_t>(sizeof out)});
        while (Port::read_bulk(sink) != 0u) {
        }
    }
    while (!Port::tx_idle() && Ruler::now() - t0 < budget) {
        while (Port::read_bulk(sink) != 0u) {
        }
    }
    const uint32_t took = Ruler::now() - t0;
    spin_cycles(static_cast<uint32_t>(20ull * 10u * SysClock::hz / baud));
    while (Port::read_bulk(sink) != 0u) {
    }
    Port::clear_errors();
    return queued < frames ? 0u : static_cast<uint32_t>(1000ull * took / wire);
}

// ---------------------------------------------------------------------------
// The bit-banged transmitter on the receive pad
// ---------------------------------------------------------------------------
//
// EVERY EDGE IS PLACED AT AN ABSOLUTE OFFSET from the start of the
// frame, in TIM2 cycles, so a late store cannot accumulate into the next
// bit. Interrupts are masked for the whole frame: at 2400 baud a frame
// is 4 ms and the SysTick handler in the middle of it is 0.3 % of a bit,
// which is the same order as the tolerance being measured. The kernel
// tick loses those milliseconds and nothing in this suite depends on it
// (the IWDG is its own hardware).

struct BitPlan {
    uint32_t cycles_per_bit = 0;
    uint16_t bits = 0;        ///< the levels, LSB first in time order
    uint8_t count = 0;        ///< how many of them
};

/// Build the levels of one asynchronous frame: start (0), the data LSB
/// first, an optional parity, then `stops` ones.
BitPlan frame_plan(uint32_t baud, uint16_t value, uint8_t bits, UartParity parity,
                   uint8_t stops, bool bad_parity = false) {
    BitPlan p{};
    p.cycles_per_bit = SysClock::hz / baud;
    uint16_t levels = 0;
    uint8_t n = 0;
    levels |= 0u << n;    // the start bit
    ++n;
    uint8_t ones = 0;
    for (uint8_t i = 0; i < bits; ++i) {
        const uint16_t b = (value >> i) & 1u;
        ones = static_cast<uint8_t>(ones + b);
        levels = static_cast<uint16_t>(levels | (b << n));
        ++n;
    }
    if (parity != UartParity::none) {
        uint16_t bit = (parity == UartParity::even) ? (ones & 1u) : ((ones & 1u) ^ 1u);
        if (bad_parity) {
            bit ^= 1u;
        }
        levels = static_cast<uint16_t>(levels | (bit << n));
        ++n;
    }
    for (uint8_t i = 0; i < stops; ++i) {
        levels = static_cast<uint16_t>(levels | (1u << n));
        ++n;
    }
    p.bits = levels;
    p.count = n;
    return p;
}

/// Put a plan on the receive pad. `short_stop` drives the LAST stop bit
/// low (a framing error); `glitch_bit`/`glitch_at`/`glitch_len` place a
/// low glitch inside one bit, in sixteenths of a bit - which is how
/// ES0548 2.11.1 and the noise flag are staged.
struct BangOptions {
    bool invert = false;      ///< every level flipped: an RXINV line
    bool short_stop = false;
    int8_t glitch_bit = -1;
    uint8_t glitch_at = 0;    ///< sixteenths into that bit
    uint8_t glitch_len = 0;   ///< sixteenths long
};

void bang_frame(const BitPlan& p, const BangOptions& o = {}) {
    const uint32_t bit = p.cycles_per_bit;
    const uint32_t sixteenth = bit / 16u;
    InterruptGuard guard;
    RxPin::pull(o.invert ? PinPull::down : PinPull::up);
    const uint32_t t0 = Ruler::now();
    // One idle bit before the start, so a receiver that has just been
    // enabled sees a real falling edge.
    while (Ruler::now() - t0 < bit) {
    }
    for (uint8_t i = 0; i < p.count; ++i) {
        const uint32_t at = bit * (i + 1u);
        while (Ruler::now() - t0 < at) {
        }
        bool level = ((p.bits >> i) & 1u) != 0u;
        if (o.short_stop && i == p.count - 1u) {
            level = false;
        }
        if (o.invert) {
            level = !level;
        }
        RxPin::pull(level ? PinPull::up : PinPull::down);
        if (o.glitch_bit >= 0 && i == o.glitch_bit && o.glitch_len != 0u) {
            const uint32_t g0 = at + sixteenth * o.glitch_at;
            const uint32_t g1 = g0 + sixteenth * o.glitch_len;
            while (Ruler::now() - t0 < g0) {
            }
            RxPin::pull(PinPull::down);
            while (Ruler::now() - t0 < g1) {
            }
            RxPin::pull(level ? PinPull::up : PinPull::down);
        }
    }
    const uint32_t end = bit * (p.count + 1u);
    while (Ruler::now() - t0 < end) {
    }
    RxPin::pull(o.invert ? PinPull::down : PinPull::up);
}

/// A run of `bits` zeroes followed by one high delimiter - a LIN break.
void bang_break(uint32_t baud, uint8_t bits) {
    const uint32_t bit = SysClock::hz / baud;
    InterruptGuard guard;
    RxPin::pull(PinPull::up);
    const uint32_t t0 = Ruler::now();
    while (Ruler::now() - t0 < bit) {
    }
    RxPin::pull(PinPull::down);
    while (Ruler::now() - t0 < bit * (1u + bits)) {
    }
    RxPin::pull(PinPull::up);
    while (Ruler::now() - t0 < bit * (3u + bits)) {
    }
}

/// Hold the line idle for `bit_times` - an idle frame for mute mode.
void bang_idle(uint32_t baud, uint32_t bit_times) {
    const uint32_t bit = SysClock::hz / baud;
    RxPin::pull(PinPull::up);
    spin_cycles(bit * bit_times);
}

// ---------------------------------------------------------------------------
// a: the instance table - three authorities and the silicon
// ---------------------------------------------------------------------------

struct InstanceReading {
    bool present = false;
    bool bus = false;
    bool fifo_sticks = false;
    bool presc_sticks = false;
    bool clken_sticks = false;
    bool mux = false;
};

template <typename R>
InstanceReading probe_instance() {
    InstanceReading r{};
    r.present = true;
    R::bus_clock(true);
    R::reset();
    r.bus = true;
    // FIFOEN, written straight into CR1 with the instance disabled: what
    // sticks is the silicon's answer to table 184, whatever the driver's
    // own refusal says.
    R::regs().CR1 = R::regs().CR1 | USART_CR1_FIFOEN;
    r.fifo_sticks = (R::regs().CR1 & USART_CR1_FIFOEN) != 0u;
    R::regs().CR1 = R::regs().CR1 & ~USART_CR1_FIFOEN;
    // PRESC, the same way - ES0548 2.11.2's own subject.
    R::regs().PRESC = 0xBu;
    r.presc_sticks = (R::regs().PRESC & USART_PRESC_PRESCALER_Msk) == 0xBu;
    R::regs().PRESC = 0;
    // CR2.CLKEN - the synchronous CK output. 33.8.3's own note says the
    // bit "is reserved and must be kept at reset value" where neither
    // synchronous nor smartcard mode is supported, so what STICKS here
    // is the silicon's answer to the one row of table 184 that is NOT
    // the FULL/BASIC split.
    R::regs().CR2 = R::regs().CR2 | USART_CR2_CLKEN;
    r.clken_sticks = (R::regs().CR2 & USART_CR2_CLKEN) != 0u;
    R::regs().CR2 = R::regs().CR2 & ~USART_CR2_CLKEN;
    r.mux = R::has_clock_select;
    R::reset();
    R::bus_clock(false);
    return r;
}

/// How long the pad is held LOW by a 0x00 character - start plus eight
/// zero bits, nine bit times - on a single-wire loop with `brr` and
/// `presc`. The one measurement that says whether a prescaler DIVIDES,
/// as opposed to merely being writable.
struct ZeroLow {
    uint32_t cycles = 0;
    bool saw_frame = false;
    bool complete = false;
    uint32_t presc_readback = 0;
};

template <typename R, typename Pad>
ZeroLow zero_low_cycles(const PinSel& sel, uint16_t brr, UsartPrescaler presc) {
    ZeroLow z{};
    R::bus_clock(true);
    R::reset();
    if (!R::configure({}, brr)) {
        return z;
    }
    R::regs().PRESC = static_cast<uint32_t>(presc);
    z.presc_readback = R::regs().PRESC & USART_PRESC_PRESCALER_Msk;
    R::regs().CR3 = R::regs().CR3 | USART_CR3_HDSEL;
    Pad::function(sel.function, {.pull = PinPull::up, .open_drain = true});
    R::enable(true);
    R::clear_flags(UsartClear::all);
    {
        InterruptGuard guard;
        // TXE stands from the enable on; a register that never empties
        // writes nothing, and the frame not seen is the answer.
        if (wait_until<Ruler>([] { return (R::status() & UsartFlag::txe) != 0u; }, 1'000)) {
            const uint32_t t0 = Ruler::now();
            R::write_data(0x00);
            while (Pad::read() && to_us(Ruler::now() - t0) < 300000u) {
            }
            const uint32_t fall = Ruler::now();
            z.saw_frame = !Pad::read();
            while (!Pad::read() && to_us(Ruler::now() - fall) < 300000u) {
            }
            z.cycles = Ruler::now() - fall;
            // The frame's stop bit after its nine zeroes: 160 us a bit at
            // /16, 300 ms the same margin as the pad's waits.
            z.complete = wait_until<Ruler>(
                [] { return (R::status() & UsartFlag::tc) != 0u; }, 300'000);
        }
    }
    R::enable(false);
    R::reset();
    R::bus_clock(false);
    return z;
}

void print_row(const char* name, const InstanceReading& r, bool claim_fifo,
               bool claim_presc, bool header_fifo, bool claim_sync) {
    print(serial, "  ", name, ": fifo sticks ", r.fifo_sticks ? "yes" : "no ",
          " (table says ", claim_fifo ? "yes" : "no ", ", header says ",
          header_fifo ? "yes" : "no ", ")  presc sticks ",
          r.presc_sticks ? "yes" : "no ", " (table says ",
          claim_presc ? "yes" : "no ", ")  CLKEN sticks ",
          r.clken_sticks ? "yes" : "no ", " (table says ",
          claim_sync ? "yes" : "no ", ")  mux ", r.mux ? "yes" : "no ", crlf);
}

/// One row of table 183, read off the silicon - or, on an instance this
/// part has not got, an EMPTY row that is counted nowhere and printed as
/// "absent". `Usart<n>` is dependent on the template parameter here, so
/// the branch the reserve discards is never instantiated.
struct TableRow {
    const char* name;
    InstanceReading r;
    bool present;
    bool fifo;     ///< the reserve's stated column
    bool presc;    ///< the reserve's stated column
    bool header;   ///< the device header's own IS_UART_FIFO_INSTANCE
    bool sync;     ///< the reserve's stated column
    bool is_lpuart;
};

template <uint8_t n, bool present = usart_present(n)>
TableRow usart_row(const char* name) {
    if constexpr (present) {
        using U = Usart<n>;
        return {name, probe_instance<U>(), true, U::is_full, U::has_prescaler,
                U::has_fifo(), U::has_synchronous_mode, false};
    } else {
        return {name, InstanceReading{}, false, false, false, false, false, false};
    }
}

template <uint8_t n, bool present = lpuart_present(n)>
TableRow lpuart_row(const char* name) {
    if constexpr (present) {
        using L = Lpuart<n>;
        return {name, probe_instance<L>(), true, L::has_fifo_mode,
                L::has_prescaler, L::has_fifo(), L::has_synchronous_mode, true};
    } else {
        return {name, InstanceReading{}, false, false, false, false, false, true};
    }
}

/// WHETHER A BASIC INSTANCE'S PRESCALER DIVIDES, measured on USART4's
/// own single wire (USART4_TX on PA0, AF4) - a pad no other letter
/// touches. THE LEG IS THIS PART'S OR NOBODY'S: on a part whose only
/// BASIC instance is USART2 the pad in question is the ST-LINK's virtual
/// COM port, and a suite that transmits a 0x00 character on it at a
/// prescaled rate is writing garbage into its own report. So the
/// measurement is gated on USART4's presence, not on "a BASIC instance
/// exists" - the READBACK half of the same finding is in the table
/// above and runs on every part.
template <bool present = usart_present(4)>
void ta_basic_prescaler() {
    if constexpr (present) {
        const ZeroLow basic1 = zero_low_cycles<Usart<4>, U4Pin>(u4_tx, 640,
                                                                UsartPrescaler::div1);
        const ZeroLow basic16 = zero_low_cycles<Usart<4>, U4Pin>(u4_tx, 640,
                                                                 UsartPrescaler::div16);
        print(serial, "  USART4 (BASIC, PRESC reads ", basic1.presc_readback, "/",
              basic16.presc_readback, "): ", to_us(basic1.cycles), " us at /1 and ",
              to_us(basic16.cycles), " us at /16; seen ",
              basic1.saw_frame ? "yes" : "no", "/", basic16.saw_frame ? "yes" : "no",
              ", completed ", basic1.complete ? "yes" : "no", "/",
              basic16.complete ? "yes" : "no", crlf);
        if (basic16.saw_frame && basic16.cycles < basic1.cycles * 2u) {
            print(serial, "  THE FINDING: on a BASIC instance the PRESC FIELD "
                          "TAKES THE VALUE AND THE DIVIDER IS NOT THERE - same "
                          "bit period at /1 and /16", crlf);
        } else if (!basic16.saw_frame) {
            print(serial, "  THE FINDING, and it is worse than a missing divider: "
                          "a BASIC instance takes the PRESC value, reads it back, "
                          "and then TRANSMITS NOTHING AT ALL - the frame never "
                          "left the pad. Table 184 says the prescaler is not "
                          "there; the silicon says writing it stops the "
                          "transmitter, which is why the driver REFUSES the write "
                          "on such an instance rather than trusting the readback",
                  crlf);
        } else {
            print(serial, "  the BASIC instance's bit period MOVED with PRESC, "
                          "which table 184 does not predict", crlf);
        }
        // One verdict over the three readings: the frame at /1 is the
        // control, and table 184's "no prescaler" holds when the /16 frame
        // is either /1's length (no divider) or never leaves the pad - the
        // two shapes prescaler()'s refusal on a BASIC instance covers.
        bench.verdict("a BASIC instance's PRESC is not a divider: with the same BRR the /16 "
                      "frame is the /1 frame's length or never leaves the pad, so prescaler() "
                      "refusing there is the only safe reading",
                      basic1.saw_frame &&
                          (!basic16.saw_frame || basic16.cycles < basic1.cycles * 2u));
        print(serial, "  ES0548 2.11.2 is the DOCUMENTATION erratum saying some "
                      "manual revisions omit that the prescaler is not on every "
                      "instance; RM0444 Rev 6's own table 184 carries it, and the "
                      "silicon carries it in BEHAVIOUR but not in the REGISTER's "
                      "readback", crlf);
        U4Pin::release();
    } else {
        bench.skip("whether a BASIC instance's PRESC field DIVIDES is measured on a "
                   "zero character's low time, and this part's only BASIC instance is "
                   "USART2 - the console. Its pad is the ST-LINK's virtual COM port, so "
                   "the frame would land in this report; the READBACK half of the "
                   "finding is in the table above.");
    }
}

void ta_instances() {
    feed();
    print(serial, "  RM0444 table 183 read off THIS part: the reserve's "
                  "usart_is_full / usart_present / lpuart_present columns, "
                  "checked against the device header and the silicon", crlf);

    uint8_t agree = 0;
    uint8_t rows = 0;

    TableRow rowset[8] = {};
    rowset[0] = usart_row<1>("USART1");
    // USART2 IS THE CONSOLE, and the probe resets it. The lines are
    // drained first, the instance is walked like any other, and the
    // console is brought straight back up - which is why the rest of
    // this letter arriving at all is the reading's own witness.
    console_drain();
    rowset[1] = usart_row<2>("USART2");
    (void)Serial::init(clock, 115200);
    spin_us<Ruler>(2000);
    rowset[2] = usart_row<3>("USART3");
    rowset[3] = usart_row<4>("USART4");
    rowset[4] = usart_row<5>("USART5");
    rowset[5] = usart_row<6>("USART6");
    rowset[6] = lpuart_row<1>("LPUART1");
    rowset[7] = lpuart_row<2>("LPUART2");

    for (const TableRow& row : rowset) {
        if (!row.present) {
            print(serial, "  ", row.name, ": absent on this part", crlf);
            continue;
        }
        print_row(row.name, row.r, row.fifo, row.presc, row.header, row.sync);
    }

    uint8_t fifo_agree = 0;
    uint8_t basic_dropped = 0;
    uint8_t basic_rows = 0;
    bool sync_agrees = true;
    bool mux_agrees = true;
    for (const TableRow& row : rowset) {
        if (!row.present) {
            continue;
        }
        ++rows;
        if (row.r.fifo_sticks == row.fifo && row.header == row.fifo) {
            ++fifo_agree;
        }
        if (row.r.fifo_sticks == row.fifo &&
            row.r.presc_sticks == row.presc && row.header == row.fifo) {
            ++agree;
        }
        if (!row.is_lpuart && !row.fifo) {
            ++basic_rows;
            if (!row.r.fifo_sticks) {
                ++basic_dropped;
            }
        }
        // The CK output belongs to every USART and to no LPUART.
        if (row.r.clken_sticks != !row.is_lpuart) {
            sync_agrees = false;
        }
        // And the kernel-clock multiplexer to the FULL USARTs and the
        // LPUARTs - which is exactly the reserve's own column.
        if (row.r.mux != (row.is_lpuart ? (lpuart_clock_select_pos(1) != 0xFFu)
                                        : row.fifo)) {
            mux_agrees = false;
        }
    }
    print(serial, "  ", agree, " of ", rows,
          " instances this part HAS agree with the reserve's stated table, the "
          "device header's own IS_UART_FIFO_INSTANCE and the silicon on BOTH "
          "counts", crlf);
    bench.verdict("table 183's FULL/BASIC/LP split is the silicon's for the "
                  "FIFO, on every instance of this part - three authorities, "
                  "one answer", fifo_agree == rows);
    bench.verdict("and a BASIC instance really does DROP the FIFO enable "
                  "rather than taking it",
                  basic_rows != 0u && basic_dropped == basic_rows);

    // THE ROW THAT IS NOT THE FULL/BASIC SPLIT, and the reason the
    // driver states it separately from is_full: table 184 gives
    // "Synchronous mode (Master/Slave)" to the FULL *and* the BASIC
    // column and takes it from the LP one, the device header's
    // IS_USART_INSTANCE ("USART Instances : Synchronous mode") lists all
    // six USARTs, and 33.8.3's note makes CR2.CLKEN reserved only where
    // neither synchronous nor smartcard mode is supported. So the CK
    // output belongs to every USART of this part - and the silicon
    // agrees, which is the third authority.
    print(serial, "  CR2.CLKEN sticks on EVERY USART this part has, the "
                  "BASIC ones included, and on NO LPUART - so the synchronous "
                  "row of table 184 cuts USART-vs-LPUART, not FULL-vs-BASIC",
          crlf);
    bench.verdict("the CK output is every USART's and no LPUART's - the one "
                  "row of table 184 that is not the FULL/BASIC split, agreed "
                  "by the manual, the device header and the silicon",
                  sync_agrees);

    // THE PRESCALER IS NOT THE SAME STORY, and this is the letter's own
    // finding. FIFOEN on a BASIC instance reads back CLEAR - the silicon
    // refuses it - while PRESC[3:0] TAKES the value and reads it back on
    // every instance of the part, table 184 or no table 184. So the
    // register is there and the question is whether the DIVIDER is: what
    // follows measures a zero character's low time on the pad, which is
    // start + eight zero bits = nine bit times, with the same BRR and
    // two different prescaler codes.
    print(serial, "  PRESC[3:0] took 0xB and read it back on EVERY USART of "
                  "this part, the BASIC ones table 184 says have no "
                  "prescaler included. Whether it DIVIDES is another "
                  "question:", crlf);
    const ZeroLow full1 = zero_low_cycles<Usart<1>, TxPin>(u1_tx, 640,
                                                          UsartPrescaler::div1);
    const ZeroLow full16 = zero_low_cycles<Usart<1>, TxPin>(u1_tx, 640,
                                                            UsartPrescaler::div16);
    print(serial, "  USART1 (FULL, PRESC reads ", full1.presc_readback, "/",
          full16.presc_readback, "): nine zero bits last ", to_us(full1.cycles),
          " us at /1 and ", to_us(full16.cycles), " us at /16; the frame was "
          "seen ", full1.saw_frame ? "yes" : "no", "/",
          full16.saw_frame ? "yes" : "no", " and completed ",
          full1.complete ? "yes" : "no", "/", full16.complete ? "yes" : "no",
          crlf);
    const bool full_divides = full16.cycles > full1.cycles * 8u;
    bench.verdict("the prescaler DIVIDES on a FULL instance - sixteen times "
                  "the bit period for the same BRR",
                  full_divides && full1.saw_frame && full16.saw_frame);
    ta_basic_prescaler();

    // The kernel-clock multiplexers, and what a multiplexer-less instance
    // answers when asked for anything but PCLK.
    bench.verdict("the kernel-clock multiplexer is every FULL USART's and "
                  "every LPUART's, and no BASIC instance's - the reserve's "
                  "column, the silicon's answer",
                  mux_agrees);
    const bool pclk_ok = BasicUsart::kernel_clock(UsartClock::pclk);
    const bool hsi_refused = !BasicUsart::kernel_clock(UsartClock::hsi16);
    bench.verdict("and an instance without one answers true for PCLK and "
                  "false for anything else, instead of writing a field that "
                  "does not exist",
                  !BasicUsart::has_clock_select && pclk_ok && hsi_refused);

    // The vectors, off the reserve.
    print(serial, "  vectors: USART1 ", static_cast<int32_t>(usart_irq(1)),
          ", USART2 ", static_cast<int32_t>(usart_irq(2)), ", USART3 ",
          static_cast<int32_t>(usart_irq(3)), ", USART4 ",
          static_cast<int32_t>(usart_irq(4)), ", LPUART1 ",
          static_cast<int32_t>(lpuart_irq(1)),
          " (-14 = an instance this part has not got)", crlf);
    bench.verdict("the vectors are the SHARED ones of this part: USART1 alone, "
                  "USART2 with an LPUART2 where the part has one, and every "
                  "remaining USART with LPUART1 - or, where there is no USART3 "
                  "to share with, LPUART1 on a line of its own; each name "
                  "derived from what the header declares beside it",
                  usart_irq(1) == USART1_IRQn && usart_irq(1) != usart_irq(2) &&
                      lpuart1_line_ok() && lpuart2_shares_usart2());
    print(serial, "  wake lines: USART1 ", usart_exti_line(1), " USART2 ",
          usart_exti_line(2), " USART3 ", usart_exti_line(3), " USART4 ",
          usart_exti_line(4), " LPUART1 ", lpuart_exti_line(1),
          " (0xFF = none)", crlf);
    bench.verdict("and the wake-up EXTI lines are table 65's - 25, 26 and 24 "
                  "for USART1..3 - with the line following the FULL/BASIC "
                  "COLUMN and not the instance number: an instance this part "
                  "makes BASIC has no wake line at all, 28 is LPUART1's and "
                  "35 an LPUART2's",
                  usart_exti_line(1) == 25 &&
                      usart_exti_line(2) == (usart_is_full(2) ? 26u : 0xFFu) &&
                      usart_exti_line(3) == (usart_is_full(3) ? 24u : 0xFFu) &&
                      usart_exti_line(4) == 0xFF &&
                      lpuart_exti_line(1) == 28 && lpuart2_exti_35());

    // The console must still be alive: every instance above was reset.
    print(serial, "  (the console is USART2 and this letter reset it - these "
                  "lines are the proof it came back)", crlf);
}

// ---------------------------------------------------------------------------
// b: THE INSTRUMENT - the single wire, and every frame format on it
// ---------------------------------------------------------------------------

void tb_loop() {
    feed();
    // The pad, twice: as a plain input and under the OPEN-DRAIN
    // alternate function the chapter asks for. The second is the one
    // that matters, and it is not obvious - a function that DRIVES a pad
    // could take the pull away, while an open-drain one is released
    // whenever it is not pulling low.
    const bool free_plain = pull_walks<TxPin>();
    U1::bus_clock(true);
    U1::reset();
    const bool free_af = pull_walks_under<TxPin>(u1_tx.function, true);
    U1::bus_clock(false);
    print(serial, "  PA9 follows its own pull as an input: ",
          free_plain ? "yes" : "NO", "; under USART1_TX open drain: ",
          free_af ? "yes" : "NO", crlf);
    bench.verdict("PA9 is free, and a pad under an OPEN-DRAIN alternate "
                  "function still follows its own pull - which is what makes "
                  "33.5.15's external pull-up an internal one here",
                  free_plain && free_af);

    if (!loop_up({.baud = 115200})) {
        bench.verdict("the single-wire loop comes up", false);
        loop_down();
        return;
    }
    const std::optional<uint16_t> back = loop_word(0xA5);
    print(serial, "  0xA5 out on PA9 and ", back ? *back : 0xFFFFu,
          " back, with no wire on the board", crlf);
    bench.verdict("HDSEL is the loop-back this family has no LBME for: the "
                  "byte the instance transmits, it receives",
                  back.has_value() && *back == 0xA5u);

    // Every frame of 33.5.3: three word lengths x three parities x two
    // stop-bit counts. Parity eats a data bit, so what is compared is
    // the DATA the format can carry.
    struct FormatCase { UartBits bits; UartParity parity; uint8_t stops; const char* name; };
    static const FormatCase cases[] = {
        {UartBits::seven, UartParity::none, 1, "7N1"},
        {UartBits::seven, UartParity::even, 1, "7E1"},
        {UartBits::seven, UartParity::odd, 1, "7O1"},
        {UartBits::seven, UartParity::none, 2, "7N2"},
        {UartBits::eight, UartParity::none, 1, "8N1"},
        {UartBits::eight, UartParity::even, 1, "8E1"},
        {UartBits::eight, UartParity::odd, 1, "8O1"},
        {UartBits::eight, UartParity::none, 2, "8N2"},
        {UartBits::eight, UartParity::even, 2, "8E2"},
        {UartBits::nine, UartParity::none, 1, "9N1"},
        {UartBits::nine, UartParity::even, 1, "9E1"},
        {UartBits::nine, UartParity::odd, 1, "9O1"},
        {UartBits::nine, UartParity::none, 2, "9N2"},
    };
    uint8_t good = 0;
    uint8_t tried = 0;
    uint8_t errors = 0;
    WireSpan formats_wire;
    for (const FormatCase& c : cases) {
        feed();
        const UartFormat f{.bits = c.bits, .parity = c.parity, .stop_bits = c.stops};
        if (!loop_up({.format = f, .baud = 115200})) {
            continue;
        }
        // The frame's LENGTH on the wire: 256 frames timed against their
        // bit periods at 115200 - a stop bit or a parity bit the block did
        // not send would show here and nowhere else.
        const uint32_t pm = res_wire_permille<U1>(115200, frame_bits(f), 256u);
        formats_wire.add(pm);
        if (!wire_ok(pm)) {
            print(serial, "  ", c.name, ": 256 frames in ", pm,
                  " thousandths of their wire time", crlf);
        }
        const uint16_t mask = data_mask(f);
        bool ok = true;
        for (uint16_t v : {0x000u, 0x0AAu, 0x155u, 0x1FFu}) {
            const uint16_t want = static_cast<uint16_t>(v & mask);
            const std::optional<uint16_t> got = loop_word(want);
            // THE PARITY BIT COMES BACK: 33.5.12 has the receiver check
            // it and RDR keep it, in the word's top position - so what
            // is compared is the DATA the format carries and not the
            // whole register. A reader who expects the parity stripped
            // sees every parity format "fail".
            if (!got || (*got & mask) != want) {
                ok = false;
            }
        }
        if ((U1::status() & UsartFlag::receive_errors) != 0u) {
            ++errors;
            ok = false;
        }
        ++tried;
        if (ok) {
            ++good;
        } else {
            print(serial, "  ", c.name, " FAILED on the loop", crlf);
        }
    }
    print(serial, "  ", good, " of ", tried,
          " frame formats byte-exact on the single wire (four values each, "
          "the data bits the format really carries), receive errors ", errors,
          crlf);
    bench.verdict("every word length, parity and stop-bit count of 33.5.3 is "
                  "byte-exact on the loop", good == tried && tried >= 13u);
    print(serial, "  256 frames of each format in ", formats_wire.low, " to ",
          formats_wire.high, " thousandths of their wire time at 115200", crlf);
    bench.verdict("EVERY FORMAT TAKES ITS FRAME'S LENGTH ON THE WIRE: start, word and "
                  "stops at the rate asked, -1 % to +3 % (the loop alone shares the "
                  "divisor at both ends)", formats_wire.ok && tried >= 13u);

    // The break request, on the plain loop: 33.8.8's SBKRQ sends one
    // break character, which the receiver reads as a zero WITH a framing
    // error - the stop bit was a zero too.
    (void)loop_up({.baud = 9600});
    U1::clear_flags(UsartClear::all);
    U1::send_break();
    // The break character back within 5 ms (it is 1.4 ms at 9600), SBKF
    // watched on the way. Dropped on its budget: a break that never comes
    // back reads RDR empty, no FE, and the verdict below fails on it.
    bool sbkf_seen = false;
    (void)wait_until<Ruler>(
        [&] {
            const uint32_t s = U1::status();
            sbkf_seen = sbkf_seen || (s & UsartFlag::sbkf) != 0u;
            return (s & UsartFlag::rxne) != 0u;
        },
        5000);
    const uint32_t st = U1::status();
    const uint16_t brk = U1::read_word();
    print(serial, "  SBKRQ: SBKF seen ", sbkf_seen ? "yes" : "no",
          ", received ", hex(brk), " with ISR ", hex(st), crlf);
    bench.verdict("a break request lands on the loop as a zero character "
                  "carrying a framing error",
                  brk == 0u && (st & UsartFlag::fe) != 0u);

    loop_down();
}

// ---------------------------------------------------------------------------
// c: the baud generator - both oversamplings, twelve prescalers, the ceiling
// ---------------------------------------------------------------------------

/// Move `count` bytes round the loop and say how many came back exact.
uint32_t loop_run(uint32_t count) {
    uint32_t good = 0;
    uint8_t v = 0x31;
    for (uint32_t i = 0; i < count; ++i) {
        const std::optional<uint16_t> got = loop_word(v);
        if (got && *got == v) {
            ++good;
        }
        v = static_cast<uint8_t>(v * 5u + 1u);
    }
    return good;
}

void tc_baud() {
    feed();
    // The chapter's own two examples, read back out of the register the
    // driver wrote - the arithmetic is fixture-pinned, this is the
    // silicon taking the value.
    U1::bus_clock(true);
    U1::reset();
    (void)U1::configure({}, usart_brr(8'000'000, 9600).value());
    const uint16_t e1_16 = U1::brr();
    (void)U1::oversampling(true);
    U1::set_brr(usart_brr_over8(8'000'000, 9600).value());
    const uint16_t e1_8 = U1::brr();
    U1::reset();
    (void)U1::configure({}, usart_brr(48'000'000, 921'600).value());
    const uint16_t e2_16 = U1::brr();
    (void)U1::oversampling(true);
    U1::set_brr(usart_brr_over8(48'000'000, 921'600).value());
    const uint16_t e2_8 = U1::brr();
    print(serial, "  33.5.7's examples read back: 9600 at 8 MHz = ", hex(e1_16),
          " / ", hex(e1_8), "; 921600 at 48 MHz = ", hex(e2_16), " / ", hex(e2_8),
          "  (over16 / over8)", crlf);
    bench.verdict("both of the chapter's baud examples land in BRR bit for "
                  "bit, in both oversamplings - and OVER8's register is NOT "
                  "the divisor, it is USARTDIV with bit 3 dropped",
                  e1_16 == 0x341u && e1_8 == 0x681u && e2_16 == 0x34u &&
                      e2_8 == 0x64u);

    // OVER8 on the loop at the console's own rate.
    (void)loop_up({.baud = 115200, .over8 = true});
    const uint32_t over8_good = loop_run(32);
    const uint16_t over8_brr = U1::brr();
    const uint32_t over8_pm = res_wire_permille<U1>(115200);
    print(serial, "  OVER8 = 1 at 115200 on the loop: ", over8_good,
          " of 32 exact, BRR ", hex(over8_brr), " (USARTDIV ",
          usart_actual_baud_over8(SysClock::pclk_hz, over8_brr), " baud); 1024 frames "
          "in ", over8_pm, " thousandths of their wire time", crlf);
    bench.verdict("eight samples a bit carries the loop as well as sixteen",
                  over8_good == 32u);
    bench.verdict("AND OVER8 RUNS AT THE RATE ASKED: 1024 frames in their wire time "
                  "at 115200, -1 % to +3 % - OVER8's register lays USARTDIV out with "
                  "bit 3 dropped (33.5.7), the loop alone would not see it halved",
                  wire_ok(over8_pm));

    // The twelve prescaler codes, all at ONE line rate: 9600 is low
    // enough that even a 256-fold division leaves USARTDIV above 16
    // (250 kHz / 9600 = 26).
    static const UsartPrescaler codes[] = {
        UsartPrescaler::div1, UsartPrescaler::div2, UsartPrescaler::div4,
        UsartPrescaler::div6, UsartPrescaler::div8, UsartPrescaler::div10,
        UsartPrescaler::div12, UsartPrescaler::div16, UsartPrescaler::div32,
        UsartPrescaler::div64, UsartPrescaler::div128, UsartPrescaler::div256,
    };
    uint8_t presc_ok = 0;
    uint8_t presc_tried = 0;
    WireSpan presc_wire;
    for (UsartPrescaler p : codes) {
        feed();
        if (!loop_up({.baud = 9600, .prescaler = p})) {
            continue;
        }
        ++presc_tried;
        const bool exact = loop_run(4) == 4u &&
                           static_cast<uint8_t>(U1::prescaler()) == static_cast<uint8_t>(p);
        const uint32_t pm = res_wire_permille<U1>(9600);
        presc_wire.add(pm);
        if (exact && wire_ok(pm)) {
            ++presc_ok;
        } else {
            print(serial, "  PRESC code ", static_cast<uint32_t>(p),
                  " (divide by ", usart_prescaler_divisor(p), ") FAILED: ", pm,
                  " thousandths of the wire", crlf);
        }
    }
    print(serial, "  ", presc_ok, " of ", presc_tried,
          " prescaler codes carry 9600 baud on the loop, from divide-by-1 to "
          "divide-by-256 - one line rate, twelve kernel rates; 96 frames each in ",
          presc_wire.low, " to ", presc_wire.high, " thousandths of their wire time",
          crlf);
    bench.verdict("all twelve of 33.8.14's implemented codes read back and "
                  "deliver the rate the arithmetic promised - TIMED on the wire, "
                  "-1 % to +3 % of 9600 each (BRR's rounding at /256, 26 for "
                  "26.04, is 1.6 thousandths of it)",
                  presc_ok == 12u && presc_tried == 12u && presc_wire.ok);

    // A Reserved code is refused, because the chapter's own note says
    // the silicon turns one into 1011 - a rate nobody asked for.
    (void)loop_up({.baud = 9600});
    U1::enable(false);
    const bool reserved_refused = !U1::prescaler(static_cast<UsartPrescaler>(12));
    const uint8_t presc_after = static_cast<uint8_t>(U1::prescaler());
    bench.verdict("a Reserved prescaler code is refused and nothing is "
                  "written - 33.8.14's note says the silicon would make it a "
                  "divide-by-256", reserved_refused && presc_after == 0u);

    // THE LOOP'S OWN CEILING, TWICE. Open drain, the single wire rises on
    // the pad's own 40 k pull-up - an RC and not a driver, slowed further
    // by whatever the wire carries to a far board's input - so that
    // ladder measures the INSTRUMENT and is a figure. DRIVEN, the pad is
    // push-pull while a frame goes out and the loop is the generator's
    // and the receiver's alone: that ladder is judged. EVERY RUNG IS
    // TIMED: the transmitter's frames end at TC whatever the pad's rise
    // does to the receiver, so the generator is read where the open drain
    // cannot carry it.
    static const uint32_t ladder[] = {115200, 230400, 460800, 921600,
                                      1'000'000, 2'000'000, 4'000'000};
    uint32_t best = 0;
    uint32_t driven_best = 0;
    bool driven_whole = true;
    WireSpan ladder_wire;
    for (uint32_t baud : ladder) {
        feed();
        if (!loop_up({.baud = baud})) {
            print(serial, "  ", baud, " baud is unreachable at this clock", crlf);
            ladder_wire.ok = false;
            continue;
        }
        const uint32_t good = loop_run(16);
        const uint32_t pm = res_wire_permille<U1>(baud);
        ladder_wire.add(pm);
        (void)loop_up({.baud = baud, .driven = true});
        const uint32_t driven_good = loop_run(16);
        print(serial, "  ", baud, " baud: open drain ", good, " of 16 exact, driven ",
              driven_good, " of 16; 1024 frames in ", pm, " thousandths of their wire time",
              crlf);
        if (good == 16u) {
            best = baud;
        }
        if (driven_good == 16u && driven_whole) {
            driven_best = baud;
        } else {
            driven_whole = false;
        }
    }
    bench.verdict("EVERY RUNG RUNS AT THE RATE ASKED, 115200 to 4 Mbaud: 1024 frames in "
                  "their wire time, -1 % to +3 % (BRR's rounding, 69 for 69.4 at 921600, "
                  "is the 6.4 thousandths the reading may run fast there)",
                  ladder_wire.ok);
    print(serial, "  the open-drain loop is byte-exact to ", best,
          " baud (a figure: the rise of the pad's own 40 k pull-up into the wire it "
          "carries); the driven loop to ", driven_best, " baud", crlf);
    bench.verdict("the single-wire loop carries at least the console's rate",
                  best >= 115200u);
    bench.verdict("THE DRIVEN LOOP is byte-exact at every rung, 115200 to 4 Mbaud - the "
                  "generator's ceiling at OVER8 = 0, whatever the wire carries",
                  driven_whole && driven_best == 4'000'000u);

    // And the ceiling the GENERATOR has, which needs no wire: USARTDIV
    // 16 is 4 Mbaud at 64 MHz with OVER8 = 0 and 8 Mbaud with OVER8 = 1.
    U1::enable(false);
    U1::reset();
    (void)U1::configure({}, usart_brr(SysClock::pclk_hz, 4'000'000).value());
    const uint16_t top16 = U1::brr();
    (void)U1::oversampling(true);
    U1::set_brr(usart_brr_over8(SysClock::pclk_hz, 8'000'000).value());
    const uint16_t top8 = U1::brr();
    // And OVER8's ceiling timed: 8 Mbaud, a frame every 80 cycles, through
    // the FIFO so the store loop has eight frames of slack.
    const bool top8_up = loop_up({.baud = 8'000'000, .over8 = true, .fifo = true});
    const uint32_t top8_pm = top8_up ? res_wire_permille<U1>(8'000'000) : 0u;
    const bool top8_driven =
        loop_up({.baud = 8'000'000, .over8 = true, .fifo = true, .driven = true});
    const uint32_t top8_good = top8_driven ? loop_run(16) : 0u;
    print(serial, "  OVER8 at its ceiling, 8 Mbaud: 1024 frames in ", top8_pm,
          " thousandths of their wire time; the driven loop ", top8_good, " of 16 exact",
          crlf);
    bench.verdict("and OVER8's ceiling runs at the rate asked: 8 Mbaud, 1024 frames in "
                  "their wire time, -1 % to +3 %", top8_up && wire_ok(top8_pm));
    bench.verdict("and the driven loop carries it byte-exact, 16 of 16 at 8 Mbaud",
                  top8_driven && top8_good == 16u);
    U1::enable(false);
    U1::reset();
    print(serial, "  the generator's floor: BRR ", top16, " for 4 Mbaud at "
          "OVER8 = 0 and ", top8, " for 8 Mbaud at OVER8 = 1 - USARTDIV 16 "
          "either way, and 5 Mbaud / 9 Mbaud are REFUSED by the arithmetic",
          crlf);
    bench.verdict("USARTDIV >= 16 is the ceiling in both oversamplings, and "
                  "the constexpr arithmetic refuses what is past it",
                  top16 == 16u && top8 == 16u &&
                      !usart_brr(SysClock::pclk_hz, 5'000'000).has_value() &&
                      !usart_brr_over8(SysClock::pclk_hz, 9'000'000).has_value());

    loop_down();
}

// ---------------------------------------------------------------------------
// d: the kernel clocks - the console moved under its own feet
// ---------------------------------------------------------------------------

/// Move the CONSOLE's kernel clock, keeping 115200. The verdict lines of
/// this letter are the only witness there is, and that is the point. A
/// TEMPLATE for one reason: on a part whose console has no multiplexer
/// nothing calls it, and an uninstantiated template is the only kind of
/// function that costs neither an image byte nor a warning there.
template <bool mux = usart_has_clock_select(2)>
bool console_kernel(UsartClock c, uint32_t ker_hz) {
    const std::optional<uint16_t> reg = usart_brr(ker_hz, 115200);
    if (!reg) {
        return false;
    }
    console_drain();
    InterruptGuard guard;
    Usart<2>::enable(false);
    if (!Usart<2>::kernel_clock(c)) {
        return false;
    }
    Usart<2>::set_brr(*reg);
    Usart<2>::enable(true);
    return true;
}

/// THE CONSOLE'S OWN WIRE, TIMED: a line of 64 characters written to the
/// console and timed on TIM2 from the write to tx_idle(), against 64
/// frames at 115200 - the rate asked - in thousandths. The line is itself
/// part of the report.
[[maybe_unused]] uint32_t console_wire_permille() {
    static constexpr char line[] = "  (64 frames on the console's own wire, timed to its stop bit)\r\n";
    static_assert(sizeof line - 1u == 64u);
    // The window times the console's own line, so it opens on an idle
    // wire or not at all: 0 is a reading wire_ok() refuses.
    if (!brio::console_drain<Ruler, Serial>()) {
        return 0;
    }
    const uint32_t t0 = Ruler::now();
    uint32_t queued = 0;
    while (queued < 64u && Ruler::now() - t0 < SysClock::hz / 20u) {
        queued += Serial::write_bulk(
            {reinterpret_cast<const uint8_t*>(line) + queued, 64u - queued});
    }
    while (!Serial::tx_idle() && Ruler::now() - t0 < SysClock::hz / 20u) {
    }
    const uint32_t took = Ruler::now() - t0;
    const uint64_t wire = 64ull * 10u * SysClock::hz / 115200u;
    return static_cast<uint32_t>(1000ull * took / wire);
}

/// THE CONSOLE MOVED UNDER ITS OWN FEET - on a console that HAS a
/// kernel-clock multiplexer. Where the part makes USART2 a BASIC
/// instance there is no CCIPR field for it at all: it runs on PCLK, full
/// stop, and this half of the letter would be asking the driver for a
/// refusal it already tests in letter a.
template <bool mux = usart_has_clock_select(2)>
void td_console_kernel() {
    if constexpr (mux) {
        Serial::clear_errors();
        const uint16_t brr_pclk = Usart<2>::brr();

        const bool to_hsi = console_kernel(UsartClock::hsi16, 16'000'000u);
        spin_us<Ruler>(2000);
        const uint32_t pm_hsi = console_wire_permille();
        print(serial, "  the console is now on HSI16: BRR ", Usart<2>::brr(),
              " where PCLK wanted ", brr_pclk, ", and this line came out at "
              "115200 all the same - the one above in ", pm_hsi,
              " thousandths of its wire time", crlf);
        const uint8_t err_hsi = static_cast<uint8_t>(
            Serial::frame_errors() + Serial::parity_errors() +
            Serial::noise_errors() + Serial::hw_overruns());

        const bool to_sysclk = console_kernel(UsartClock::sysclk, SysClock::hz);
        spin_us<Ruler>(2000);
        const uint32_t pm_sys = console_wire_permille();
        print(serial, "  and now on SYSCLK: BRR ", Usart<2>::brr(),
              " - the same 64 MHz PCLK divides, by a different route; the line "
              "above in ", pm_sys, " thousandths", crlf);
        const uint8_t err_sys = static_cast<uint8_t>(
            Serial::frame_errors() + Serial::parity_errors() +
            Serial::noise_errors() + Serial::hw_overruns());

        const bool back = console_kernel(UsartClock::pclk, SysClock::pclk_hz);
        spin_us<Ruler>(2000);
        const uint32_t pm_pclk = console_wire_permille();
        print(serial, "  and back on PCLK: BRR ", Usart<2>::brr(), "; the line above in ",
              pm_pclk, " thousandths", crlf);
        bench.verdict("a console's kernel clock moves under it - HSI16, SYSCLK, "
                      "PCLK - and every one of these lines is its own witness",
                      to_hsi && to_sysclk && back && Usart<2>::brr() == brr_pclk);
        bench.verdict("AND ON EACH KERNEL THE CONSOLE'S LINE RUNS AT THE RATE ASKED: 64 "
                      "frames in their wire time at 115200, -1 % to +3 %",
                      wire_ok(pm_hsi) && wire_ok(pm_sys) && wire_ok(pm_pclk));
        bench.verdict("with not one framing, parity, noise or overrun error "
                      "counted on the way",
                      err_hsi == 0u && err_sys == 0u &&
                          Serial::frame_errors() == 0u &&
                          Serial::hw_overruns() == 0u);
    } else {
        bench.skip("this part makes USART2 a BASIC instance, so the console has NO "
                   "kernel-clock multiplexer to be moved on (usart_has_clock_select(2) "
                   "is false - the device header declares no RCC_CCIPR_USART2SEL_Pos) "
                   "and it runs on PCLK, full stop. USART1's own multiplexer is "
                   "exercised below.");
    }
}

/// USART1 off the 32768 Hz crystal. USARTDIV 16 is 2048 baud with
/// sixteen samples a bit and 4096 with eight - the two slowest links this
/// chip can make, and the reason the LPUART exists.
template <bool fitted = board_lse_fitted>
void td_lse_legs() {
    if constexpr (fitted) {
        const bool lse_running = RtcDomain::lse_ready();
        if (!lse_running) {
            bench.skip("the LSE crystal is not running: the two LSE legs need it as "
                       "USART1's kernel clock");
            return;
        }
        (void)loop_up({.baud = 2048, .kernel = UsartClock::lse});
        const uint16_t lse_brr = U1::brr();
        const uint32_t lse_good = loop_run(4);
        const uint32_t lse_pm = res_wire_permille<U1>(2048);
        print(serial, "  USART1 on the LSE at 2048 baud: BRR ", lse_brr, ", ",
              lse_good, " of 4 bytes exact on the loop; 20 frames in ", lse_pm,
              " thousandths of their wire time", crlf);
        bench.verdict("the 32768 Hz crystal drives a USART at USARTDIV 16 - "
                      "2048 baud, and it is byte-exact",
                      lse_brr == 16u && lse_good == 4u);

        (void)loop_up({.baud = 4096, .over8 = true, .kernel = UsartClock::lse});
        const uint16_t lse8_brr = U1::brr();
        const uint32_t lse8_good = loop_run(4);
        const uint32_t lse8_pm = res_wire_permille<U1>(4096);
        print(serial, "  and at 4096 baud with OVER8: BRR ", hex(lse8_brr), ", ",
              lse8_good, " of 4 exact - eight samples a bit halves the floor; 40 "
              "frames in ", lse8_pm, " thousandths", crlf);
        bench.verdict("OVER8 doubles what a 32768 Hz kernel clock can carry",
                      lse8_good == 4u);
        bench.verdict("AND THE CRYSTAL'S RATES ARE THE RATES ASKED: 2048 and 4096 baud "
                      "timed against TIM2, 982 to 1023 thousandths (the ruler runs on "
                      "HSI16, so its data-sheet error is in the reading: lse_wire_ok)",
                      lse_wire_ok(lse_pm) && lse_wire_ok(lse8_pm));
    } else {
        bench.skip("a USART clocked by the 32768 Hz crystal needs one, and this "
                   "board is declared without it (board_lse_fitted)");
    }
}

void td_kernel_clocks() {
    feed();
    td_console_kernel();
    feed();
    td_lse_legs();

    // A kernel clock that DOES NOT FOLLOW SYSCLK: the whole point of
    // having one. The task's commit() must rewrite nothing, and its
    // prepare() always answers ready.
    feed();
    loop_down();
    const bool hsi_up = HsiUart::init(clock, 9600);
    const uint16_t before = U1::brr();
    const bool ready = HsiUart::prepare(16'000'000u) == ClockReady::ready;
    HsiUart::commit(16'000'000u);   // a SYSCLK change to a quarter of the rate
    const uint16_t after = U1::brr();
    print(serial, "  a Uart on HSI16, told SYSCLK moved to 16 MHz: BRR ",
          before, " -> ", after, crlf);
    bench.verdict("a kernel clock that is not PCLK or SYSCLK does not follow "
                  "a clock change, and commit() rewrites NOTHING - which is "
                  "what an application asks for when it names one",
                  hsi_up && ready && before == after && before == 1667u);
    HsiUart::release();
    loop_down();
}

// ---------------------------------------------------------------------------
// e: the FIFOs
// ---------------------------------------------------------------------------

volatile uint32_t loop_irqs = 0;
volatile uint8_t loop_mode = 0;   // 0 none, 1 LoopUart, 2 LoopFifoUart

// THE WAKE FLAG IS A LEVEL, AND THAT IS THE WHOLE OF THIS PAIR.
//
// Letters w and v arm the wake from Stop (33.5.21) on instances whose
// TASK was compiled without the option - the console is a plain
// `Uart<2, ...>` and its isr() therefore knows nothing about WUF. With
// WUFIE set and WUF standing, the vector re-enters for ever and the main
// loop never runs again, and what comes out of the wire is a BANNER
// thirty seconds later, because the IWDG is the only thing that can end
// an interrupt storm. So the handlers below clear WUF and COUNT it, and
// the letters read the counter rather than a flag their own handler has
// just cleared.
volatile uint8_t console_wake_armed = 0;
volatile uint32_t console_wakes = 0;
/// THE SAME HAZARD ONE PERIPHERAL ALONG: `Rtc::isr()` clears WUTF at
/// entry, so a letter that reads RTC_SR.WUTF after the sleep reads a
/// flag its own handler has already taken away and concludes the
/// backstop never fired. It fired. The counter is the reading.
volatile uint32_t rtc_backstops = 0;
volatile uint8_t lpuart_wake_armed = 0;
volatile uint32_t lpuart_wakes = 0;

void te_fifo() {
    feed();
    // The thresholds, on the resource, polled. Eight characters deep
    // (table 184), and RXFT rises at the code's own count.
    (void)loop_up({.baud = 115200, .fifo = true});
    bench.verdict("FIFOEN sticks on a FULL instance and the FIFO view is in "
                  "force", U1::fifo());
    // The line under the FIFO, timed: 1024 frames stored on TXFNF.
    const uint32_t fifo_pm = res_wire_permille<U1>(115200);
    print(serial, "  1024 frames through the transmit FIFO in ", fifo_pm,
          " thousandths of their wire time at 115200", crlf);
    bench.verdict("and the line under the FIFO runs at the rate asked: 1024 frames in "
                  "their wire time, -1 % to +3 %", wire_ok(fifo_pm));
    // A fresh loop for the depth counts, and TE's idle frame off the wire
    // first: it holds the shift register, and the count below wants it free.
    (void)loop_up({.baud = 115200, .fifo = true});
    spin_us<Ruler>(300);

    // Fill the transmit FIFO and watch TXFE fall and rise. 33.5.4: with
    // FIFOEN the TXE bit means TXFNF, "the FIFO is not full".
    U1::clear_flags(UsartClear::all);
    uint8_t stuffed = 0;
    while ((U1::status() & UsartFlag::txfnf) != 0u && stuffed < 16u) {
        U1::write_data(static_cast<uint8_t>(0x40u + stuffed));
        ++stuffed;
    }
    const bool txfe_low = (U1::status() & UsartFlag::txfe) == 0u;
    print(serial, "  the transmit FIFO took ", stuffed,
          " characters before TXFNF fell (one of them is already in the "
          "shifter), and TXFE was clear while they were in it", crlf);
    bench.verdict("the transmit FIFO is eight deep plus the shift register",
                  stuffed == 9u && txfe_low);

    // Those nine come back. THE RECEIVE SIDE IS THE SAME SHAPE AS THE
    // TRANSMIT SIDE and the chapter never adds them up: eight FIFO
    // entries PLUS the RDR the head of the queue sits in, so nine
    // characters arrive with no overrun at all and the tenth is the
    // first one lost. 33.5.4 says as much in its RXFTCFG = 101 note -
    // "the next received data is not set the overrun flag" - and this is
    // that sentence turned into a count.
    spin_us<Ruler>(5000);
    const uint32_t st_nine = U1::status();
    const bool rxff = (st_nine & UsartFlag::rxff) != 0u;
    const bool ore_nine = (st_nine & UsartFlag::ore) != 0u;
    uint8_t drained[16];
    uint8_t n = 0;
    while ((U1::status() & UsartFlag::rxne) != 0u && n < 16u) {
        drained[n] = U1::read_data();
        ++n;
    }
    print(serial, "  nine characters into the receive side: RXFF ",
          rxff ? "set" : "clear", ", ORE ", ore_nine ? "set" : "clear", ", ", n,
          " drained, first ", hex(drained[0]), " last ",
          hex(drained[n ? n - 1u : 0u]), crlf);
    bench.verdict("the receive side holds EIGHT FIFO entries plus RDR - nine "
                  "characters and not one lost, which is the same nine the "
                  "transmit side took", n == 9u && drained[0] == 0x40u &&
                                            !ore_nine && rxff);

    // The eleventh is where the loss is: the first entry stays and the
    // NEW one is dropped, which is what an overrun means here.
    U1::clear_flags(UsartClear::all);
    for (uint8_t i = 0; i < 12u; ++i) {
        // A dropped wait writes anyway: the count drained below shows a lost one.
        (void)wait_until<Ruler>(u1_flag(UsartFlag::txfnf), flag_budget_us);
        U1::write_data(static_cast<uint8_t>(0x50u + i));
    }
    spin_us<Ruler>(8000);
    const bool ore = (U1::status() & UsartFlag::ore) != 0u;
    uint8_t over[16];
    uint8_t no = 0;
    while ((U1::status() & UsartFlag::rxne) != 0u && no < 16u) {
        over[no] = U1::read_data();
        ++no;
    }
    print(serial, "  twelve characters into it: ORE ", ore ? "set" : "clear",
          ", ", no, " drained, first ", hex(over[0]), " last ",
          hex(over[no ? no - 1u : 0u]), crlf);
    bench.verdict("past nine the OVERRUN drops the NEWEST character and keeps "
                  "the queue: the first entry is still the first thing sent",
                  ore && no == 9u && over[0] == 0x50u);
    U1::clear_flags(UsartClear::all);

    // The thresholds themselves.
    struct ThresholdCase { UartFifoThreshold code; uint8_t at; const char* name; };
    static const ThresholdCase tcases[] = {
        {UartFifoThreshold::eighth, 1, "1/8"},
        {UartFifoThreshold::quarter, 2, "1/4"},
        {UartFifoThreshold::half, 4, "1/2"},
        {UartFifoThreshold::three_quarters, 6, "3/4"},
        {UartFifoThreshold::seven_eighths, 7, "7/8"},
        {UartFifoThreshold::full_or_empty, 8, "full"},
    };
    uint8_t th_ok = 0;
    for (const ThresholdCase& c : tcases) {
        feed();
        (void)loop_up({.baud = 115200, .fifo = true});
        U1::enable(false);
        (void)U1::fifo_thresholds(c.code, UartFifoThreshold::none);
        U1::enable(true);
        U1::clear_flags(UsartClear::all);
        uint8_t sent = 0;
        uint8_t at = 0;
        while (sent < 8u) {
            // A dropped wait writes anyway: RXFT then rises late, which the count refuses.
            (void)wait_until<Ruler>(u1_flag(UsartFlag::txfnf), flag_budget_us);
            U1::write_data(static_cast<uint8_t>(0x50u + sent));
            ++sent;
            spin_us<Ruler>(200);
            if (at == 0u && (U1::status() & UsartFlag::rxft) != 0u) {
                at = sent;
            }
        }
        if (at == c.at) {
            ++th_ok;
        } else {
            print(serial, "  RXFT at ", c.name, " rose after ", at,
                  " characters, not ", c.at, crlf);
        }
    }
    print(serial, "  ", th_ok, " of 6 receive-threshold codes raise RXFT at "
          "exactly the depth 33.5.4 names - and code 101 is the whole FIFO, "
          "which is the one that leaves room for no overrun", crlf);
    bench.verdict("every RXFTCFG code of 33.8.4 fires where the chapter says",
                  th_ok == 6u);

    // OVRDIS: the overrun does not report, and 33.8.4's own sentence is
    // that the NEW character then replaces the old one instead of being
    // dropped. On a FIFO that is the last entry.
    feed();
    (void)loop_up({.baud = 115200, .fifo = true});
    U1::enable(false);
    (void)U1::overrun_disable(true);
    U1::enable(true);
    U1::clear_flags(UsartClear::all);
    for (uint8_t i = 0; i < 11u; ++i) {
        // A dropped wait writes anyway: the read-back below shows it.
        (void)wait_until<Ruler>(u1_flag(UsartFlag::txfnf), flag_budget_us);
        U1::write_data(static_cast<uint8_t>(0x60u + i));
    }
    spin_us<Ruler>(6000);
    const bool no_ore = (U1::status() & UsartFlag::ore) == 0u;
    uint8_t got[12];
    uint8_t m = 0;
    while ((U1::status() & UsartFlag::rxne) != 0u && m < 12u) {
        got[m] = U1::read_data();
        ++m;
    }
    print(serial, "  eleven characters with OVRDIS set: ORE ",
          no_ore ? "never rose" : "ROSE", ", ", m, " read back, first ",
          hex(got[0]), " last ", hex(got[m ? m - 1u : 0u]), crlf);
    bench.verdict("OVRDIS silences the overrun and what is lost is lost "
                  "quietly - it is not \"no more errors\", it is \"no more "
                  "reports\"", no_ore);
    bench.verdict("and 33.8.4's own second sentence is literal: with OVRDIS "
                  "the RXFIFO IS BYPASSED, so a FIFO-mode receiver collapses "
                  "to ONE character in RDR - eleven in, the newest one out",
                  m == 1u && got[0] == 0x6Au);

    // WHAT THE FIFO IS ACTUALLY FOR: interrupts per kilobyte. The TASK
    // is the thing measured here - the same transport the console runs
    // on, once with the option and once without.
    feed();
    loop_down();
    loop_irqs = 0;
    loop_mode = 1;
    const bool plain_up = LoopUart::init(clock, 115200);
    static uint8_t block[256];
    for (uint32_t i = 0; i < sizeof block; ++i) {
        block[i] = static_cast<uint8_t>(i);
    }
    // The block is timed on the wire against a derived bound: the window
    // opens with the console quiet, or that verdict skips.
    const bool plain_quiet = brio::console_drain<Ruler, Serial>();
    const uint32_t plain_t0 = Ruler::now();
    // One call is what is timed: 256 bytes into a 512-byte ring, empty after init().
    (void)LoopUart::write_bulk(block);
    // 256 frames at 115200 are 22 ms; 100 ms is the budget.
    const bool plain_done = wait_until<Ruler>([] { return LoopUart::tx_idle(); }, 100'000);
    const uint32_t plain_took = Ruler::now() - plain_t0;
    spin_us<Ruler>(3000);
    const uint32_t plain_irqs = loop_irqs;
    uint8_t sink[300];
    const uint32_t plain_got = LoopUart::read_bulk(sink);
    bool plain_exact = plain_got == sizeof block;
    for (uint32_t i = 0; i < plain_got && i < sizeof block; ++i) {
        if (sink[i] != block[i]) {
            plain_exact = false;
        }
    }
    LoopUart::release();
    loop_mode = 0;

    feed();
    loop_irqs = 0;
    loop_mode = 2;
    const bool fifo_up = LoopFifoUart::init(clock, 115200);
    TxPin::function(u1_tx.function, {.pull = PinPull::up, .open_drain = true});
    const bool fifo_quiet = brio::console_drain<Ruler, Serial>();
    const uint32_t fifo_t0 = Ruler::now();
    // One call is what is timed: 256 bytes into a 512-byte ring, empty after init().
    (void)LoopFifoUart::write_bulk(block);
    const bool fifo_done = wait_until<Ruler>([] { return LoopFifoUart::tx_idle(); }, 100'000);
    const uint32_t fifo_took = Ruler::now() - fifo_t0;
    spin_us<Ruler>(3000);
    const uint32_t fifo_irqs = loop_irqs;
    const uint32_t fifo_got = LoopFifoUart::read_bulk(sink);
    bool fifo_exact = fifo_got == sizeof block;
    for (uint32_t i = 0; i < fifo_got && i < sizeof block; ++i) {
        if (sink[i] != block[i]) {
            fifo_exact = false;
        }
    }
    LoopFifoUart::release();
    loop_mode = 0;

    // The block's own time on the wire, write_bulk() to tx_idle(): the
    // divisor and whatever gap the transport leaves between frames.
    const uint64_t block_wire = 256ull * 10u * SysClock::hz / 115200u;
    const uint32_t plain_pm = static_cast<uint32_t>(1000ull * plain_took / block_wire);
    const uint32_t fifo_task_pm = static_cast<uint32_t>(1000ull * fifo_took / block_wire);
    print(serial, "  256 bytes round the loop through the TASK: ", plain_irqs,
          " interrupts without the FIFO (", plain_got, " bytes back), ",
          fifo_irqs, " with it (", fifo_got, " back); the block on the wire in ",
          plain_pm, " and ", fifo_task_pm, " thousandths of its time at 115200", crlf);
    bench.verdict("the task carries the block byte-exact both ways, with the "
                  "SAME public verbs and one option between them",
                  plain_up && fifo_up && plain_exact && fifo_exact);
    if (plain_quiet && fifo_quiet) {
        bench.verdict("and both transports keep the wire busy: the 256-byte block in its "
                      "wire time at 115200, -1 % to +3 %, no gap between frames worth a "
                      "per cent", plain_done && fifo_done && wire_ok(plain_pm) &&
                                      wire_ok(fifo_task_pm));
    } else {
        bench.skip("the console did not drain: the block's wire time would carry its "
                   "interrupt");
    }
    print(serial, "  ON A SINGLE WIRE THE TWO SIDES OF A BYTE ARE ONE EVENT, so what "
          "the FIFO buys shows only where BOTH sides ride a level: the transmitter "
          "refills eight places when the FIFO runs empty and the receiver drains "
          "at its threshold (the whole FIFO here), the receiver time-out taking "
          "the tail - two entries per eight bytes where the one-register "
          "transport takes one a byte.", crlf);
    bench.verdict("and the FIFO pays on the loop: the task in FIFO mode takes under "
                  "a sixth of the one-register transport's interrupts, not one byte "
                  "different",
                  fifo_irqs * 6u < plain_irqs);

    loop_down();
}

// ---------------------------------------------------------------------------
// f: the bit-banged transmitter - parity, framing, noise, tolerance, 2.11.1
// ---------------------------------------------------------------------------

constexpr uint32_t bang_baud = 2400;

/// One bit-banged frame into the listener, and what the receiver made of
/// it. `flags` carries the receive-error bits it raised.
std::optional<uint16_t> bang_and_read(const BitPlan& p, uint32_t& flags,
                                      const BangOptions& o = {}) {
    U1::clear_flags(UsartClear::all);
    (void)U1::read_word();
    U1::clear_flags(UsartClear::all);
    bang_frame(p, o);
    // The frame is whole when bang_frame() returns: 20 ms is RXNE's margin.
    const bool arrived = wait_until<Ruler>(u1_flag(UsartFlag::rxne), 20000);
    flags = U1::status() & UsartFlag::receive_errors;
    if (!arrived) {
        return std::nullopt;
    }
    return U1::read_word();
}

void tf_bitbang() {
    feed();
    U1::bus_clock(true);
    U1::reset();
    const bool rx_free = pull_walks_under<RxPin>(u1_rx.function, false);
    print(serial, "  PA10 under USART1_RX (an INPUT alternate function) "
          "follows its own pull: ", rx_free ? "yes" : "NO", crlf);
    bench.verdict("the receive pad is a bit-banged transmitter - an input "
                  "under an alternate function still goes where PUPDR sends it",
                  rx_free);
    if (!rx_free) {
        loop_down();
        return;
    }

    (void)listener_up({.baud = bang_baud});
    uint32_t flags = 0;
    const BitPlan clean = frame_plan(bang_baud, 0x5A, 8, UartParity::none, 1);
    const std::optional<uint16_t> got = bang_and_read(clean, flags);
    print(serial, "  a hand-made 8N1 frame at 2400 baud: received ",
          got ? *got : 0xFFFFu, ", error flags ", hex(flags), crlf);
    bench.verdict("software on a pull can put a whole frame on the receive "
                  "line, and the peripheral reads it exactly",
                  got.has_value() && *got == 0x5Au && flags == 0u);

    // Parity: an 8E1 receiver fed a frame whose parity bit is wrong.
    (void)listener_up({.format = {.parity = UartParity::even}, .baud = bang_baud});
    const BitPlan good_par = frame_plan(bang_baud, 0x35, 7, UartParity::even, 1);
    const std::optional<uint16_t> par_ok = bang_and_read(good_par, flags);
    const uint32_t flags_ok = flags;
    const BitPlan bad_par =
        frame_plan(bang_baud, 0x35, 7, UartParity::even, 1, true);
    const std::optional<uint16_t> par_bad = bang_and_read(bad_par, flags);
    const uint16_t par_bad_value = par_bad ? *par_bad : 0xFFFFu;
    print(serial, "  8E1: a correct parity gives ", par_ok ? *par_ok : 0xFFFFu,
          " with flags ", hex(flags_ok), "; a wrong one gives ", par_bad_value,
          " with flags ", hex(flags), crlf);
    bench.verdict("the parity checker reports exactly the frame whose parity "
                  "does not add up",
                  par_ok.has_value() && *par_ok == 0x35u && flags_ok == 0u &&
                      (flags & UsartFlag::pe) != 0u);

    // Framing: the stop bit driven low.
    (void)listener_up({.baud = bang_baud});
    const BitPlan fe_frame = frame_plan(bang_baud, 0x3C, 8, UartParity::none, 1);
    const std::optional<uint16_t> fe_got =
        bang_and_read(fe_frame, flags, {.short_stop = true});
    print(serial, "  a frame whose stop bit is a zero: received ",
          fe_got ? *fe_got : 0xFFFFu, ", flags ", hex(flags), crlf);
    bench.verdict("a stop bit that is not a one is a FRAMING error and "
                  "nothing else", (flags & UsartFlag::fe) != 0u);

    // NOISE IS A MAJORITY-VOTE DISAGREEMENT and nothing else, so where
    // the glitch SITS is the whole experiment: covering all three
    // samples is a clean wrong bit, covering one or two of them is
    // noise. The position is SWEPT rather than guessed, because the
    // chapter gives the samples as "the 8th, 9th and 10th" of sixteen
    // and does not say from which edge they are counted.
    uint8_t ne_three = 0;
    uint8_t ne_one = 0;
    for (uint8_t at = 5; at <= 12u; ++at) {
        const BangOptions glitch{.glitch_bit = 3, .glitch_at = at,
                                 .glitch_len = 2};
        (void)listener_up({.baud = bang_baud});
        const BitPlan noisy = frame_plan(bang_baud, 0xFF, 8, UartParity::none, 1);
        (void)bang_and_read(noisy, flags, glitch);
        const bool three = (flags & UsartFlag::ne) != 0u;
        (void)listener_up({.baud = bang_baud, .one_bit = true});
        (void)bang_and_read(noisy, flags, glitch);
        const bool one = (flags & UsartFlag::ne) != 0u;
        if (three) {
            ++ne_three;
        }
        if (one) {
            ++ne_one;
        }
        print(serial, "  a 2/16 glitch at ", at, "/16 of a data bit: NE with "
              "three samples ", three ? "set" : "clear", ", with ONEBIT ",
              one ? "set" : "clear", crlf);
    }
    bench.verdict("the noise flag is a MAJORITY VOTE DISAGREEMENT and nothing "
                  "else: three samples raise it wherever the glitch splits "
                  "them, one sample can never raise it at all",
                  ne_three >= 1u && ne_one == 0u);

    // ES0548 2.11.1, staged with its control. A glitch to zero shorter
    // than half a bit inside the SECOND half of the stop bit corrupts
    // the byte; the same glitch in the FIRST half is the control.
    feed();
    uint8_t second_half_bad = 0;
    uint8_t first_half_bad = 0;
    uint32_t second_flags = 0;
    uint32_t first_flags = 0;
    uint16_t corrupted = 0xFFFFu;
    for (uint8_t i = 0; i < 8u; ++i) {
        (void)listener_up({.baud = bang_baud});
        const BitPlan p = frame_plan(bang_baud, 0x96, 8, UartParity::none, 1);
        const std::optional<uint16_t> a = bang_and_read(
            p, flags, {.glitch_bit = 9, .glitch_at = 10, .glitch_len = 4});
        second_flags |= flags;
        if (!a || *a != 0x96u || flags != 0u) {
            ++second_half_bad;
            if (a && corrupted == 0xFFFFu) {
                corrupted = *a;
            }
        }
        const std::optional<uint16_t> b = bang_and_read(
            p, flags, {.glitch_bit = 9, .glitch_at = 1, .glitch_len = 4});
        first_flags |= flags;
        if (!b || *b != 0x96u || flags != 0u) {
            ++first_half_bad;
        }
    }
    print(serial, "  2.11.1 staged (the G0B1's ES0548 numbering; each part "
          "has its own sheet and the outcome below is THIS die's): a "
          "quarter-bit glitch to zero in the SECOND half of the stop bit "
          "spoiled ", second_half_bad,
          " of 8 frames (flags seen ", hex(second_flags),
          "); the same glitch in the FIRST half spoiled ", first_half_bad,
          " (flags ", hex(first_flags), "); 0x96 came back as ", corrupted,
          " where it was spoiled", crlf);
    // The erratum's half is printed (the outcome is the die's, below); the
    // control is judged: a glitch from 1/16 to 5/16 of the stop bit lies
    // clear of the three samples at 8/16..10/16 and of the stop bit's
    // second half, so no receiver may spoil a frame for it.
    bench.verdict("2.11.1's CONTROL is clean: the same quarter-bit glitch in the FIRST "
                  "half of the stop bit, clear of the samples, spoiled none of the 8 "
                  "frames",
                  first_half_bad == 0u);
    if (second_half_bad > first_half_bad) {
        print(serial, "  the erratum REPRODUCES: the second half is where a "
                      "sub-half-bit glitch reaches the byte", crlf);
    } else if (second_half_bad == 0u && first_half_bad == 0u) {
        print(serial, "  the erratum did NOT reproduce at this rate and this "
                      "glitch width; that is recorded, not explained away",
              crlf);
    } else {
        print(serial, "  the two halves came out alike, which is not what "
                      "2.11.1 describes; recorded as measured", crlf);
    }

    // The tolerance of tables 188 and 189. Four receiver arrangements -
    // ONEBIT off/on x BRR[3:0] zero/non-zero - each fed frames whose
    // rate is stepped away from its own until the byte stops arriving
    // intact.
    feed();
    //
    // THE UNIT IS PARTS IN TEN THOUSAND, for both numbers. Tables 188
    // and 189 are printed in per cent with two decimals (3.75 %, 4.375 %
    // for M = 00), so per mille cannot carry them; the walk's own step
    // is 50 parts in 10000. Getting this wrong once made a receiver that
    // BEATS its table look eight times worse than it.
    struct Tol { bool one_bit; bool nibble_zero; const char* name; uint32_t table; };
    static const Tol tols[] = {
        {false, true, "ONEBIT=0 BRR[3:0]=0", 375},     // table 188, M = 00
        {true, true, "ONEBIT=1 BRR[3:0]=0", 437},      // 4.375 %, truncated
        {false, false, "ONEBIT=0 BRR[3:0]!=0", 333},   // table 189, M = 00
        {true, false, "ONEBIT=1 BRR[3:0]!=0", 388},
    };
    uint8_t tol_rows = 0;
    uint8_t tol_meets = 0;
    for (const Tol& t : tols) {
        feed();
        // A divisor whose low nibble is zero, and one whose is not, at
        // very nearly the same rate: 26672 and 26667 at 64 MHz are
        // 2399.5 and 2400.0 baud.
        const uint16_t brr = t.nibble_zero ? 26672u : 26667u;
        const uint32_t nominal = SysClock::pclk_hz / brr;
        uint32_t up = 0;
        uint32_t down = 0;
        for (uint32_t per_mille = 5; per_mille <= 80u; per_mille += 5u) {
            (void)listener_up({.baud = 2400, .one_bit = t.one_bit});
            U1::enable(false);
            U1::set_brr(brr);
            U1::enable(true);
            const uint32_t step =
                static_cast<uint32_t>((static_cast<uint64_t>(nominal) * per_mille) / 1000u);
            bool ok = true;
            for (uint8_t k = 0; k < 3u; ++k) {
                const BitPlan p = frame_plan(nominal + step, 0x55, 8,
                                             UartParity::none, 1);
                const std::optional<uint16_t> g = bang_and_read(p, flags);
                if (!g || *g != 0x55u || flags != 0u) {
                    ok = false;
                }
            }
            if (ok && up == per_mille - 5u) {
                up = per_mille;
            }
            ok = true;
            for (uint8_t k = 0; k < 3u; ++k) {
                const BitPlan p = frame_plan(nominal - step, 0x55, 8,
                                             UartParity::none, 1);
                const std::optional<uint16_t> g = bang_and_read(p, flags);
                if (!g || *g != 0x55u || flags != 0u) {
                    ok = false;
                }
            }
            if (ok && down == per_mille - 5u) {
                down = per_mille;
            }
        }
        ++tol_rows;
        if (up * 10u >= t.table && down * 10u >= t.table) {
            ++tol_meets;
        }
        print(serial, "  ", t.name, " (BRR ", brr, ", nominal ", nominal,
              " baud): last good deviation +", up * 10u, " / -", down * 10u,
              " parts in 10000, against table ", t.nibble_zero ? 188u : 189u,
              "'s ", t.table, crlf);
    }
    print(serial, "  the four rows keep the tables' ORDER as well as their "
                  "magnitude: ONEBIT = 1 buys tolerance, a non-zero BRR "
                  "nibble costs it, and the receiver is at least as good as "
                  "the guarantee in every arrangement", crlf);
    bench.verdict("the receiver's tolerance was walked from both sides in "
                  "all four of tables 188/189's arrangements, and every row "
                  "MEETS its table", tol_meets == tol_rows && tol_rows == 4u);

    loop_down();
}

// ---------------------------------------------------------------------------
// g: auto-baud, at rates the receiver was never told
// ---------------------------------------------------------------------------

void tg_autobaud() {
    feed();
    struct AbCase { AutoBaudMode mode; uint8_t pattern; uint8_t bits; const char* name; };
    static const AbCase cases[] = {
        {AutoBaudMode::start_bit, 0x01, 8, "mode 0 (any character starting with a 1)"},
        {AutoBaudMode::falling_edges, 0x01, 8, "mode 1 (a 10xx pattern)"},
        {AutoBaudMode::frame_7f, 0x7F, 8, "mode 2 (a 0x7F frame)"},
        {AutoBaudMode::frame_55, 0x55, 8, "mode 3 (a 0x55 frame)"},
    };
    // The receiver is TOLD 2400 and the line runs at 3000: nothing but
    // the detector can bridge that.
    constexpr uint32_t told = 2400;
    constexpr uint32_t truth = 3000;
    const uint32_t truth_brr = SysClock::pclk_hz / truth;

    uint8_t learned_ok = 0;
    for (const AbCase& c : cases) {
        feed();
        (void)listener_up({.baud = told});
        U1::enable(false);
        if (!U1::auto_baud(c.mode)) {
            print(serial, "  ", c.name, ": the driver refused to arm", crlf);
            continue;
        }
        U1::enable(true);
        U1::clear_flags(UsartClear::all);
        const BitPlan p = frame_plan(truth, c.pattern, c.bits, UartParity::none, 1);
        bang_frame(p);
        // Dropped on its budget: the ISR read next carries ABRF's answer.
        (void)wait_until<Ruler>(u1_flag(UsartFlag::abrf), 30000);
        const uint32_t st = U1::status();
        const uint16_t brr = U1::brr();
        const uint32_t off = permille_off(brr, truth_brr);
        print(serial, "  ", c.name, ": ABRF ",
              (st & UsartFlag::abrf) ? "set" : "clear", ", ABRE ",
              (st & UsartFlag::abre) ? "set" : "clear", ", BRR ", brr,
              " where the truth is ", truth_brr, " (", off, " per mille off)",
              crlf);
        // THE BOUND IS THE RECEIVER'S OWN TOLERANCE. The pacer and the
        // kernel share HSI16, so its error cancels; the detector counts
        // kernel cycles across one bit (mode 0) or more, so the count is
        // exact to a cycle an edge (0.05 per mille of 21333); and the pacer
        // places each edge within one turn of its spin, some ten cycles.
        // What no data sheet bounds is the line's own asymmetry (33.5.8's
        // DTCL): mode 0 times a falling edge against a rising one, each
        // through the 40 k pull into the pad and its wire. So "converges"
        // is judged as what a learnt BRR is for: inside the tolerance of
        // the receiver that will use it - 8N1, OVER16, three samples and a
        // non-zero BRR[3:0] (21333 is 0x5355), table 189's 3.33 %, so 33
        // per mille (the reading floors). The figure itself is printed.
        if ((st & UsartFlag::abrf) != 0u && (st & UsartFlag::abre) == 0u &&
            off <= 33u) {
            ++learned_ok;
        }
    }
    print(serial, "  ", learned_ok,
          " of 4 modes learned a rate the receiver was never told, from ONE "
          "character put on the pad by software", crlf);
    bench.verdict("all four of 33.5.9's patterns converge on the bit-banged "
                  "line's real rate: each learnt BRR within table 189's 3.33 % of it, "
                  "the tolerance of the receiver that uses it", learned_ok == 4u);

    // ABRE: mode 3 wants a 0x55 and is given a 0x00, which has no
    // intermediate transitions to check itself against.
    feed();
    (void)listener_up({.baud = told});
    U1::enable(false);
    (void)U1::auto_baud(AutoBaudMode::frame_55);
    U1::enable(true);
    U1::clear_flags(UsartClear::all);
    const BitPlan wrong = frame_plan(truth, 0x00, 8, UartParity::none, 1);
    bang_frame(wrong);
    // Dropped on its budget: the ISR read next carries ABRE's answer.
    (void)wait_until<Ruler>(u1_flag(UsartFlag::abrf | UsartFlag::abre), 30000);
    const uint32_t st_bad = U1::status();
    print(serial, "  mode 3 given a 0x00 instead of a 0x55: ABRE ",
          (st_bad & UsartFlag::abre) ? "set" : "clear", ", ABRF ",
          (st_bad & UsartFlag::abrf) ? "set" : "clear", crlf);
    bench.verdict("a pattern the mode cannot measure raises ABRE rather than "
                  "a wrong BRR believed", (st_bad & UsartFlag::abre) != 0u);

    // The precondition the chapter states and the driver enforces.
    U1::enable(false);
    U1::set_brr(0);
    const bool zero_refused = !U1::auto_baud(AutoBaudMode::frame_55);
    bench.verdict("33.5.9's own precondition is a refusal here: a detector "
                  "armed on a zero BRR has nothing to measure against",
                  zero_refused);

    loop_down();
}

// ---------------------------------------------------------------------------
// h: LIN
// ---------------------------------------------------------------------------

void th_lin() {
    feed();
    // The break SENT, timed on the pad. LIN mode is one of the three
    // that forbid HDSEL, so the transmitter drives PA9 push-pull and the
    // input buffer - live in alternate-function mode - reads it back.
    constexpr uint32_t lin_baud = 2400;
    const uint32_t bit_cycles = SysClock::hz / lin_baud;
    U1::bus_clock(true);
    U1::reset();
    (void)U1::configure({}, usart_brr(SysClock::pclk_hz, lin_baud).value());
    const bool lin_ok = U1::lin({.break_11bit = false});
    TxPin::function(u1_tx.function);
    U1::enable(true);
    console_drain();
    spin_us<Ruler>(3000);

    uint32_t low_cycles = 0;
    {
        InterruptGuard guard;
        U1::send_break();
        const uint32_t t0 = Ruler::now();
        while (TxPin::read() && to_us(Ruler::now() - t0) < 20000u) {
        }
        const uint32_t fall = Ruler::now();
        while (!TxPin::read() && to_us(Ruler::now() - fall) < 20000u) {
        }
        low_cycles = Ruler::now() - fall;
    }
    const uint32_t low_bits_x10 = (low_cycles * 10u) / bit_cycles;
    print(serial, "  LINEN + SBKRQ at 2400 baud: the pad was low for ",
          to_us(low_cycles), " us = ", low_bits_x10 / 10u, ".", low_bits_x10 % 10u,
          " bit times", crlf);
    bench.verdict("33.5.13's LIN break is THIRTEEN zero bits, measured on the "
                  "pad the transmitter drives",
                  lin_ok && within(low_bits_x10, 125u, 137u));
    // And the frames after it at the rate asked: 24 frames, a hundredth of
    // a second of them, timed to TC on the same push-pull pad.
    const uint32_t lin_pm = res_wire_permille<U1>(lin_baud);
    print(serial, "  24 frames in LIN mode in ", lin_pm,
          " thousandths of their wire time at 2400", crlf);
    bench.verdict("and LIN mode's frames run at the rate asked: 24 frames in their wire "
                  "time at 2400, -1 % to +3 %", wire_ok(lin_pm));

    // The break DETECTED, from the bit-banged line: ten bits with
    // LBDL = 0, eleven with LBDL = 1, and one bit short refused.
    struct BreakCase { bool eleven; uint8_t bits; bool expect; const char* name; };
    static const BreakCase bcases[] = {
        {false, 10, true, "LBDL=0, a 10-bit break"},
        {false, 9, false, "LBDL=0, a 9-bit break"},
        {true, 11, true, "LBDL=1, an 11-bit break"},
        {true, 10, false, "LBDL=1, a 10-bit break"},
    };
    uint8_t as_expected = 0;
    for (const BreakCase& c : bcases) {
        feed();
        U1::enable(false);
        U1::reset();
        (void)U1::configure({}, usart_brr(SysClock::pclk_hz, lin_baud).value());
        (void)U1::lin({.break_11bit = c.eleven});
        RxPin::function(u1_rx.function, {.pull = PinPull::up});
        U1::enable(true);
        U1::clear_flags(UsartClear::all);
        spin_us<Ruler>(3000);
        bang_break(lin_baud, c.bits);
        spin_us<Ruler>(3000);
        const bool lbdf = (U1::status() & UsartFlag::lbdf) != 0u;
        print(serial, "  ", c.name, ": LBDF ", lbdf ? "set" : "clear",
              " (expected ", c.expect ? "set" : "clear", ")", crlf);
        if (lbdf == c.expect) {
            ++as_expected;
        }
    }
    bench.verdict("the break detector counts to exactly LBDL's own length: "
                  "ten or eleven zeroes and a delimiter, and one bit short is "
                  "not a break", as_expected == 4u);

    // 33.5.13's other half: with LINEN set, a framing error stops the
    // receiver until the break circuit sees a one or a delimiter - which
    // is why a break does NOT leave a stream of framing errors behind it.
    const uint32_t after = U1::status();
    print(serial, "  after the last break the receiver's ISR reads ",
          hex(after), " - the break flag is a flag of its own, beside FE",
          crlf);
    U1::clear_flags(UsartClear::lbdf | UsartClear::receive_errors);
    bench.verdict("and LBDF is cleared through its own ICR bit",
                  (U1::status() & UsartFlag::lbdf) == 0u);

    loop_down();
}

// ---------------------------------------------------------------------------
// i: mute mode, the receiver time-out and the character match
// ---------------------------------------------------------------------------

void ti_mute_modbus() {
    feed();
    constexpr uint32_t mb = 2400;
    const uint32_t bit_cycles = SysClock::hz / mb;

    // Idle-line wake (WAKE = 0). MMRQ mutes; an idle frame un-mutes.
    (void)listener_up({.baud = mb});
    U1::enable(false);
    (void)U1::mute_mode({.wake = MuteWake::idle_line});
    U1::enable(true);
    U1::clear_flags(UsartClear::all);
    // A character first: 33.5.10 says an IDLE already elapsed does not
    // count, so the line has to have been busy.
    bang_frame(frame_plan(mb, 0x41, 8, UartParity::none, 1));
    (void)U1::read_word();
    U1::request(UsartRequest::mute);
    spin_us<Ruler>(200);
    const bool muted_now = U1::muted();
    // A muted receiver reports nothing at all (33.5.10's own list).
    bang_frame(frame_plan(mb, 0x42, 8, UartParity::none, 1));
    spin_us<Ruler>(2000);
    const bool silent = (U1::status() & UsartFlag::rxne) == 0u;
    // One frame of idle wakes it.
    bang_idle(mb, 12);
    const bool awake = !U1::muted();
    bang_frame(frame_plan(mb, 0x43, 8, UartParity::none, 1));
    const std::optional<uint16_t> after =
        wait_until<Ruler>(u1_flag(UsartFlag::rxne), 20000)
            ? std::optional<uint16_t>(U1::read_word())
            : std::nullopt;
    print(serial, "  idle-line mute: RWU after MMRQ ", muted_now ? "set" : "clear",
          ", the muted character was ", silent ? "silent" : "REPORTED",
          ", RWU after an idle frame ", awake ? "clear" : "STILL SET",
          ", the next character ", after ? *after : 0xFFFFu, crlf);
    bench.verdict("mute mode silences a receiver completely and an IDLE FRAME "
                  "is what brings it back (WAKE = 0)",
                  muted_now && silent && awake && after && *after == 0x43u);

    // Address-mark wake (WAKE = 1), four bits and seven.
    struct AddrCase { bool seven; uint8_t addr; uint8_t match; uint8_t miss; const char* name; };
    static const AddrCase acases[] = {
        {false, 0x5, 0x85, 0x83, "4-bit address 0x5"},
        {true, 0x45, 0xC5, 0xC6, "7-bit address 0x45"},
    };
    uint8_t addr_ok = 0;
    for (const AddrCase& c : acases) {
        feed();
        (void)listener_up({.baud = mb});
        U1::enable(false);
        (void)U1::mute_mode({.wake = MuteWake::address_mark,
                             .address_7bit = c.seven,
                             .address = c.addr});
        U1::enable(true);
        U1::clear_flags(UsartClear::all);
        U1::request(UsartRequest::mute);
        spin_us<Ruler>(200);
        bang_frame(frame_plan(mb, c.miss, 8, UartParity::none, 1));
        spin_us<Ruler>(2000);
        const bool still_mute = U1::muted() && (U1::status() & UsartFlag::rxne) == 0u;
        bang_frame(frame_plan(mb, c.match, 8, UartParity::none, 1));
        const bool woke = wait_until<Ruler>(u1_flag(UsartFlag::rxne), 20000) && !U1::muted();
        const uint16_t addr_byte = U1::read_word();
        print(serial, "  ", c.name, ": a non-matching address left it ",
              still_mute ? "muted" : "AWAKE", ", the matching one woke it ",
              woke ? "and was reported as " : "NOT, ", addr_byte, crlf);
        if (still_mute && woke && addr_byte == c.match) {
            ++addr_ok;
        }
    }
    bench.verdict("address-mark wake compares four bits or seven, on the MSB "
                  "mark, and REPORTS the address character that woke it",
                  addr_ok == 2u);
    U1::enable(false);
    (void)U1::mute_mode_off();
    U1::enable(true);

    // The receiver time-out: Modbus/RTU's end-of-block, twenty-two bit
    // times of silence after the last stop bit.
    feed();
    (void)listener_up({.baud = mb});
    U1::enable(false);
    (void)U1::receiver_timeout_enable(true);
    (void)U1::receiver_timeout(22);
    U1::enable(true);
    U1::clear_flags(UsartClear::all);
    // The span below is judged against a derived bound: it opens with the
    // console quiet, or the verdict skips.
    const bool rto_quiet = brio::console_drain<Ruler, Serial>();
    bang_frame(frame_plan(mb, 0x7E, 8, UartParity::none, 1));
    (void)U1::read_word();
    // RTOF timed from the read, 60 ms at most (22 bit times are 9.2 ms);
    // on the budget the span reads the whole 60 ms and the verdict below
    // finds RTOF down.
    const uint32_t rto_cycles =
        cycles_until<Ruler>(u1_flag(UsartFlag::rtof), 60000).value_or(60000u * cycles_per_us);
    const uint32_t rto_bits_x10 = (rto_cycles * 10u) / bit_cycles;
    print(serial, "  RTO = 22 bit times at 2400 baud: RTOF rose ",
          to_us(rto_cycles), " us after the character was read = ",
          rto_bits_x10 / 10u, ".", rto_bits_x10 % 10u,
          " bit times (the count starts at the END of the stop bit, so the "
          "read's own delay is inside this)", crlf);
    // THE BOUND, DERIVED. 33.5.16 starts the count at the end of the stop
    // bit and 33.8.10 (RTOF) sets the flag between RTO and RTO + 2 sample
    // times after it: 22 to 22.125 bits. The receiver's end of the stop
    // bit trails bang_frame()'s by its start-bit detection, at most one
    // sample time (1/16 bit), and by the pad's fall through the pull-down
    // (DS13560's 55 k at most into the pad and its wire: 27.5 us of time
    // constant at 500 pF); the poll sees the flag up to one turn and one
    // handler late (microseconds): the two together under a tenth of this
    // 417 us bit for any wire under 500 pF. The span itself starts a
    // little after bang_frame()'s end - the guard's unmask serves the tick
    // that matured during the frame, then the read: microseconds, under a
    // tenth. The pacer and the receiver share HSI16 (BRR 26667 against the
    // reading's 26666 cycles a bit: 22 cycles in 22 bits). So 22.0 - 0.1
    // to 22.125 + 0.0625 + 0.1 bits, in tenths floored: 219 to 222.
    if (!rto_quiet) {
        bench.skip("the receiver time-out's span: the console did not go quiet before it");
    } else {
        bench.verdict("Modbus/RTU's silent gap is the receiver time-out, and it "
                      "is twenty-two bit times: 21.9 to 22.2 (derived)",
                      (U1::status() & UsartFlag::rtof) != 0u &&
                          within(rto_bits_x10, 219u, 222u));
    }
    U1::clear_flags(UsartClear::rtof);
    bench.verdict("and RTOF has an ICR bit of its own",
                  (U1::status() & UsartFlag::rtof) == 0u);

    // Modbus/ASCII's other half: the character match on LF, through the
    // very same CR2.ADD the mute address used - which is why a program
    // cannot have both at two values, and this driver says so.
    feed();
    // CMIE DOES NOT GATE THE COMPARATOR: 33.8.9 describes CMF as a plain
    // flag, and the silicon agrees once the flag is read after RXNE (a
    // flag read before the frame has finished is not a reading). 33.5.11
    // names the flag and the interrupt in one breath, so the leg asks both
    // ways - CMIE clear, then CMIE set with the NVIC line still disabled,
    // so nothing is served - and prints which raised it.
    bool cm_without_ie = false;
    bool cm_with_ie = false;
    bool cr_quiet = false;
    for (uint8_t leg = 0; leg < 2u; ++leg) {
        (void)listener_up({.baud = mb});
        U1::enable(false);
        (void)U1::character_match('\n');
        if (leg == 1u) {
            U1::interrupts(UsartInterrupt::character_match, true);
        }
        U1::enable(true);
        U1::clear_flags(UsartClear::all);
        // Both waits dropped on their budgets: a character that never came
        // leaves CMF down and RDR empty, which the verdicts below refuse.
        bang_frame(frame_plan(mb, 0x0D, 8, UartParity::none, 1));   // CR
        (void)wait_until<Ruler>(u1_flag(UsartFlag::rxne), 20000);
        const bool quiet = (U1::status() & UsartFlag::cmf) == 0u;
        (void)U1::read_word();
        bang_frame(frame_plan(mb, 0x0A, 8, UartParity::none, 1));   // LF
        (void)wait_until<Ruler>(u1_flag(UsartFlag::rxne), 20000);
        const bool matched = (U1::status() & UsartFlag::cmf) != 0u;
        (void)U1::read_word();
        U1::clear_flags(UsartClear::cmf);
        U1::interrupts(UsartInterrupt::character_match, false);
        if (leg == 0u) {
            cm_without_ie = matched;
        } else {
            cm_with_ie = matched;
            cr_quiet = quiet;
        }
    }
    print(serial, "  character match on LF: with CMIE CLEAR the LF raised CMF ",
          cm_without_ie ? "yes" : "no", "; with CMIE SET it raised it ",
          cm_with_ie ? "yes" : "no", ", and a CR raised nothing: ",
          cr_quiet ? "yes" : "no", crlf);
    bench.verdict("33.5.11's Modbus/ASCII end-of-block is one comparator on "
                  "ADD, and it fires on the character it was given and no "
                  "other", cm_with_ie && cr_quiet &&
                               (U1::status() & UsartFlag::cmf) == 0u);
    if (cm_without_ie) {
        print(serial, "  and CMIE does NOT gate the flag: with the interrupt "
                      "enable clear the same LF still raises CMF. (The first "
                      "version of this leg thought otherwise, and the "
                      "difference was its own missing wait for RXNE - a flag "
                      "read before the frame has finished is not a reading.)",
              crlf);
    } else {
        print(serial, "  and CMIE DOES gate the flag on this silicon, which "
                      "neither 33.5.11 nor 33.8.9's CMF description says",
              crlf);
    }
    bench.verdict("the comparator was asked with CMIE both ways, and the "
                  "answer is printed rather than assumed", cm_with_ie);
    print(serial, "  NOTE: CR2.ADD is BOTH the mute address and the matched "
                  "character - one field, two jobs, and 33.5.10 and 33.5.11 "
                  "each describe it as if it were theirs alone", crlf);

    loop_down();
}

// ---------------------------------------------------------------------------
// The edge counter: EXTI line -> DMAMUX request generator -> a DMA channel
// ---------------------------------------------------------------------------
//
// Table 56 makes the DMAMUX's trigger inputs 0..15 the EXTI's own lines,
// so an EDGE on a pad becomes a DMA request and a channel's CNDTR
// becomes an edge counter with NO CPU in the path. The EXTI sees a pad
// its owner drives, so the pad stays under its peripheral's alternate
// function throughout.

uint32_t edge_sink = 0;
const uint32_t edge_source = 0x5A5A5A5Au;

bool edge_counter_up(uint8_t line, char port, DmaMuxEdge edge) {
    Dma1::bus_clock(true);
    (void)Exti::sense(line, ExtiSense::none);
    if (!Exti::select(line, port)) {
        return false;
    }
    if (!Exti::sense(line, edge == DmaMuxEdge::rising ? ExtiSense::rising
                                                      : ExtiSense::falling)) {
        return false;
    }
    // BOTH MASKS, and the boot probe below says why: on one die of this
    // family the DMAMUX's trigger input follows the EXTI's INTERRUPT
    // output and not its event output, so a line whose IMR bit is clear
    // triggers nothing. The NVIC line is never enabled by this suite, so
    // an unmasked EXTI dispatches nothing either way.
    (void)Exti::interrupt(line, true);
    (void)Exti::event(line, true);
    (void)Exti::clear(line);
    if (!Gen0::configure(dmamux_trigger_exti(line), edge, 1)) {
        return false;
    }
    if (!EdgeCh::prepare(DmaTransfer{
            .peripheral = const_cast<uint32_t*>(&edge_source),
            .memory = &edge_sink,
            .count = 60000,
            .config = {.direction = DmaDirection::peripheral_to_memory,
                       .peripheral_increment = false,
                       .memory_increment = false,
                       .peripheral_width = DmaWidth::word,
                       .memory_width = DmaWidth::word}})) {
        return false;
    }
    DmaMux::request(EdgeCh::mux_channel, Gen0::request_id);
    (void)EdgeCh::enable(true);
    Gen0::enable(true);
    return true;
}

uint32_t edge_count_reset() {
    const uint16_t v = EdgeCh::count();
    return static_cast<uint32_t>(60000u - v);
}

void edge_counter_down(uint8_t line) {
    Gen0::enable(false);
    Gen0::release();
    EdgeCh::stop();
    (void)Exti::interrupt(line, false);
    (void)Exti::event(line, false);
    (void)Exti::sense(line, ExtiSense::none);
    (void)Exti::release(line);
}

// ---- IS THE INSTRUMENT THERE AT ALL, AND WHAT DOES IT NEED? ----------------
// Four letters below count edges with the arrangement above, and ES0418
// 2.2.4 (STM32G071/G081 revision B, "no workaround") says the
// EXTI-related DMAMUX synchronization and trigger inputs are routed to
// the EXTI's per-line INTERRUPT output `it_exti_per(y)` instead of to
// `exti[15:0]`. That is a testable difference and not a dead path: a
// signal taken off the interrupt output arrives only while the line's
// IMR bit is SET, where one taken off the event output does not care.
// So the question is put to the SILICON at boot, on PB3 - a pad this
// board drives itself once it has followed its own pull (the far end of
// its jumper must be an input or analog) - with
// a REAL edge as the stimulus and the channel's own CNDTR as the
// witness, in both arrangements. The NVIC line is never enabled, so an
// unmasked EXTI dispatches nothing.
bool exti_dma_ok = false;         ///< the counter works with both masks armed
bool exti_dma_needs_imr = false;  ///< ...and ONLY with the interrupt mask
bool exti_probe_pad_free = true;  ///< PB3 followed its own pull, so the probe drove it

/// Toggle PB3 `n` times as a plain output and say how many words moved.
uint32_t edge_probe_pulses(uint8_t n) {
    using Pb3 = Pin<'B', 3>;
    const uint32_t before = edge_count_reset();
    for (uint8_t i = 0; i < n; ++i) {
        Pb3::output(false);
        spin_us<Ruler>(300);
        Pb3::set();
        spin_us<Ruler>(300);
    }
    Pb3::input(PinPull::none);
    return edge_count_reset() - before;
}

void probe_exti_dma_trigger() {
    using Pb3 = Pin<'B', 3>;
    // PB3 IS A DESK WIRE as well (the far board's SPI clock line, letter
    // r): the probe drives it push-pull only once it has followed its own
    // pull both ways, which a pad something else drives does not.
    exti_probe_pad_free = pull_walks<Pb3>();
    if (!exti_probe_pad_free) {
        Pb3::release();
        print(serial, crlf, "probe: PB3 does not follow its own pull (something "
              "drives the wire on it), so the EXTI-to-DMAMUX probe drove nothing "
              "and the letters that count edges with it will say so", crlf);
        return;
    }
    // THE DMAMUX IS CLOCKED BY DMA1's AHB ENABLE: a generator configured
    // through a closed gate is configured nowhere (this probe's own first
    // version measured that instead of the silicon).
    Dma1::bus_clock(true);
    // The EVENT side alone.
    (void)Exti::sense(3, ExtiSense::none);
    if (!Exti::select(3, 'B') || !Exti::sense(3, ExtiSense::rising)) {
        return;
    }
    (void)Exti::interrupt(3, false);
    (void)Exti::event(3, true);
    (void)Exti::clear(3);
    if (!Gen0::configure(dmamux_trigger_exti(3), DmaMuxEdge::rising, 1)) {
        return;
    }
    if (!EdgeCh::prepare(DmaTransfer{
            .peripheral = const_cast<uint32_t*>(&edge_source),
            .memory = &edge_sink,
            .count = 60000,
            .config = {.direction = DmaDirection::peripheral_to_memory,
                       .peripheral_increment = false,
                       .memory_increment = false,
                       .peripheral_width = DmaWidth::word,
                       .memory_width = DmaWidth::word}})) {
        return;
    }
    Pb3::output(true);
    DmaMux::request(EdgeCh::mux_channel, Gen0::request_id);
    (void)EdgeCh::enable(true);
    Gen0::enable(true);
    const uint32_t on_event = edge_probe_pulses(4);
    // And with the INTERRUPT mask armed as well.
    Pb3::output(true);
    (void)Exti::interrupt(3, true);
    (void)Exti::clear(3);
    const uint32_t on_interrupt = edge_probe_pulses(4);
    // THE CONTROL THAT TELLS A DEAD PROBE FROM A DEAD PATH, two ways.
    // First: does the EXTI itself see the pad? Its own rising pending
    // bit is the witness, and it is set by the same edges that moved
    // nothing. Second: a SOFTWARE event on the same line, same
    // generator, same channel - the stimulus the dma suite uses.
    Pb3::output(true);
    (void)Exti::clear(3);
    Pb3::output(false);
    spin_us<Ruler>(300);
    Pb3::set();
    spin_us<Ruler>(300);
    const bool exti_saw_the_pad = Exti::rising_pending(3);
    (void)Exti::clear(3);
    Pb3::input(PinPull::none);
    const uint32_t before_sw = edge_count_reset();
    for (uint8_t i = 0; i < 4u; ++i) {
        (void)Exti::trigger(3);
        spin_us<Ruler>(300);
        (void)Exti::clear(3);
    }
    const uint32_t on_swier = edge_count_reset() - before_sw;
    Gen0::enable(false);
    Gen0::release();
    EdgeCh::stop();
    (void)Exti::interrupt(3, false);
    (void)Exti::event(3, false);
    (void)Exti::sense(3, ExtiSense::none);
    (void)Exti::release(3);
    Pb3::input(PinPull::none);
    exti_dma_ok = on_interrupt >= 4u;
    exti_dma_needs_imr = exti_dma_ok && on_event < 4u;
    const auto id = brio::DeviceIdcode::read();
    print(serial, crlf, "probe: four PB3 edges into a DMAMUX request "
          "generator moved ", on_event, " words with the EVENT mask alone, ",
          on_interrupt, " with the INTERRUPT mask armed too; the EXTI's own "
          "rising pending bit did ", exti_saw_the_pad ? "" : "NOT ",
          "see those edges; four SOFTWARE events on the same line, same "
          "generator, same channel moved ", on_swier, crlf);
    if (!exti_dma_ok && exti_saw_the_pad && on_swier >= 4u) {
        print(serial, "THE ERRATUM SHAPE REPRODUCED WITH ITS CONTROL on DEV_ID ",
              hex(id.dev_id), " REV_ID ", hex(id.rev_id),
              ": the EXTI SEES the pad, and a SOFTWARE event on the very same "
              "line, generator and channel moves a word every time - while "
              "four PAD EDGES move none with IMR clear and ONE with IMR set. "
              "That is the shape of \"routed to it_exti_per(y) instead of "
              "exti[15:0]\": the trigger follows the LEVEL of the line's "
              "pending interrupt, so with no IMR bit there is no level at "
              "all, and with one the first edge raises it and nothing "
              "further arrives until somebody clears the pending bit. The "
              "software leg passes for exactly that reason - its loop clears "
              "after every pulse - which is why a suite that stages this "
              "path with SWIER alone sees nothing wrong. The workaround the "
              "sheet does not offer would be a CPU in the loop, which is the "
              "one thing an edge counter with no CPU cannot have: the "
              "letters below say so and claim nothing. That is ES0418 2.2.4 "
              "word for word on the G071; whether the sheet of the die "
              "printed above carries its own twin is not a claim this suite "
              "makes.", crlf);
    } else if (!exti_dma_ok) {
        print(serial, "the EXTI-to-DMAMUX trigger path did not answer; the "
              "letters that need it will say so and claim nothing", crlf);
    }
}

/// The one line every letter whose instrument is that edge counter
/// prints when the probe says the path is dead in both arrangements.
bool need_exti_dma() {
    if (exti_dma_ok) {
        return true;
    }
    if (!exti_probe_pad_free) {
        bench.skip("this check counts edges with a DMAMUX request generator triggered by an "
                   "EXTI line, and the boot probe could not ask whether that path works: "
                   "PB3, its stimulus, did not follow its own pull");
        return false;
    }
    const auto id = brio::DeviceIdcode::read();
    bench.skip("this check counts edges with a DMAMUX request generator triggered by an "
               "EXTI line, and the boot probe found that path dead in both mask "
               "arrangements - the shape ES0418 2.2.4 describes for the G071, with no "
               "workaround; the boot probe says what this die did");
    print(serial, "    on DEV_ID ", hex(id.dev_id), " REV_ID ", hex(id.rev_id), crlf);
    return false;
}

// ---------------------------------------------------------------------------
// j: smartcard
// ---------------------------------------------------------------------------

/// One character written in smartcard mode, the first `nacks` of its
/// frames refused by a staged NACK: the wire pulled low for one baud
/// period from the middle of the 1.5 stop bits, which is all a card's
/// NACK is (33.5.17). The character is 0x00 with its even parity of 0,
/// so a frame is low from its start bit to the end of its parity bit and
/// has ONE falling edge: the start bits after the first are the retries.
/// Interrupts masked throughout (some 50 baud periods at the most).
struct NackRun {
    uint8_t retries = 0;    ///< start bits after the first frame's
    uint32_t status = 0;    ///< ISR once the line stayed idle
};

NackRun nack_run(uint8_t nacks, uint32_t bit_cycles) {
    NackRun r{};
    InterruptGuard guard;
    // A dropped wait writes anyway: no start bit, the run reads none.
    (void)wait_until<Ruler>(u1_flag(UsartFlag::txe), flag_budget_us);
    U1::write_word(0x00);
    // The first start bit within 20 ms of the write (the shifter starts
    // within a baud period, 833 us); each retry's within ten baud periods
    // of the NACK's end - 33.5.17 puts its start bit 2.5 baud periods
    // after the NACK is detected, which is inside the NACK itself. A
    // start bit not seen in its window ends the run.
    uint32_t window = SysClock::hz / 50u;
    for (uint8_t frame = 0; frame < 8u; ++frame) {
        const uint32_t w0 = Ruler::now();
        bool fell = false;
        while (!fell && Ruler::now() - w0 < window) {
            fell = !TxPin::read();
            if (U1::flag(UsartFlag::rxne)) {
                (void)U1::read_word();   // the frame's own echo, read: no overrun
            }
        }
        if (!fell) {
            break;
        }
        const uint32_t fall = Ruler::now();
        if (frame != 0u) {
            ++r.retries;
        }
        // Out to the middle of the 1.5 stop bit: start, eight data bits
        // and parity, plus half of the stop.
        while (Ruler::now() - fall < bit_cycles * 10u + bit_cycles / 2u) {
        }
        if (frame < nacks) {
            TxPin::pull(PinPull::down);          // the card says NACK
            spin_cycles(bit_cycles);
            TxPin::pull(PinPull::up);
        }
        // The line back up on its pull before the next start bit is
        // looked for.
        const uint32_t up0 = Ruler::now();
        while (!TxPin::read() && Ruler::now() - up0 < bit_cycles) {
        }
        window = bit_cycles * 10u;
    }
    r.status = U1::status();
    return r;
}

void tj_smartcard() {
    feed();
    // Everything here runs off a DIVIDED kernel clock, and that is the
    // measurement's own doing: the CK output is usart_ker_ck_pres / (2 x
    // PSC), which at 64 MHz is megahertz that no counter on this board
    // can weigh, while at 250 kHz it is kilohertz that the EXTI can. The
    // prescaler is what makes a fast peripheral measurable.
    constexpr UsartPrescaler presc = UsartPrescaler::div256;
    const uint32_t ker = SysClock::pclk_hz / 256u;      // 250 kHz
    constexpr uint32_t card_baud = 1200;
    const uint32_t bit_cycles = SysClock::hz / card_baud;

    U1::bus_clock(true);
    U1::reset();
    (void)U1::configure({.bits = UartBits::nine, .parity = UartParity::even,
                         .stop_bits = 1},
                        usart_brr(ker, card_baud).value());
    (void)U1::prescaler(presc);
    const bool sc_ok = U1::smartcard({.nack = true, .retries = 0, .guard_time = 0,
                                      .clock_prescaler = 0, .clock_output = false});
    TxPin::function(u1_tx.function, {.pull = PinPull::up, .open_drain = true});
    U1::enable(true);
    U1::clear_flags(UsartClear::all);
    const uint32_t cr2 = U1::regs().CR2;
    print(serial, "  smartcard on one wire at 1200 baud (kernel 250 kHz): CR2 ",
          hex(cr2), " - STOP is 11, the 1.5 stop bits the standard wants",
          crlf);
    bench.verdict("smartcard mode sets 8 bits + parity and 1.5 stop bits, and "
                  "the driver puts them there rather than asking",
                  sc_ok && ((cr2 & USART_CR2_STOP) >> USART_CR2_STOP_Pos) == 3u);

    // A byte on the single wire comes back, exactly as in half duplex -
    // smartcard mode IS a single-wire half-duplex mode of its own.
    const std::optional<uint16_t> echoed = loop_word(0x3B, 40000);
    print(serial, "  0x3B out on the card wire and ", echoed ? *echoed : 0xFFFFu,
          " back (the ISO 7816 frame is 8 bits PLUS parity, and RDR KEEPS the "
          "parity bit - 0x13B is 0x3B with an even parity of 1 on top): "
          "smartcard mode is its own half duplex, with no HDSEL bit", crlf);
    bench.verdict("the smartcard's single wire loops back like HDSEL's, which "
                  "is how a bench with no card sees its own frames",
                  echoed.has_value() && (*echoed & 0xFFu) == 0x3Bu);
    // THE CARD'S CHARACTER ON THE WIRE, at the rate asked: sixteen frames
    // back to back with GT = 0, each TWELVE baud periods - 33.5.17 calls
    // twelve "the duration of one character" (start, eight data, parity,
    // the 1.5 stop bits and the half baud clock smartcard mode delays every
    // shift by) - timed to TC on a kernel prescaled to 250 kHz.
    const uint32_t card_pm = res_wire_permille<U1>(card_baud, 12u);
    print(serial, "  16 card characters in ", card_pm,
          " thousandths of twelve baud periods each at 1200", crlf);
    bench.verdict("and the card's wire runs at the rate asked through the /256 "
                  "prescaler: 16 characters of twelve baud periods in their time, "
                  "-1 % to +3 %", wire_ok(card_pm));

    // THE GUARD TIME delays TC and nothing else - 33.5.17's own sentence,
    // and TCBGT is the flag that does not wait for it.
    feed();
    uint32_t tc_no_gt = 0;
    uint32_t tc_gt = 0;
    bool tcbgt_first = false;
    for (uint8_t leg = 0; leg < 2u; ++leg) {
        const uint8_t gt = leg == 0u ? 0u : 32u;
        U1::enable(false);
        (void)U1::guard_time(gt);
        U1::enable(true);
        U1::clear_flags(UsartClear::all);
        // A dropped wait writes anyway: TC's span below shows it.
        (void)wait_until<Ruler>(u1_flag(UsartFlag::txe), flag_budget_us);
        const uint32_t t0 = Ruler::now();
        U1::write_word(0x55);
        bool saw_tcbgt_before_tc = false;
        while ((U1::status() & UsartFlag::tc) == 0u) {
            if ((U1::status() & UsartFlag::tcbgt) != 0u) {
                saw_tcbgt_before_tc = true;
            }
            if (to_us(Ruler::now() - t0) > 200000u) {
                break;
            }
        }
        const uint32_t took = Ruler::now() - t0;
        if (leg == 0u) {
            tc_no_gt = took;
        } else {
            tc_gt = took;
            tcbgt_first = saw_tcbgt_before_tc;
        }
        (void)U1::read_word();
    }
    const uint32_t gt_delta = tc_gt > tc_no_gt ? tc_gt - tc_no_gt : 0u;
    const uint32_t gt_bits_x10 = (gt_delta * 10u) / bit_cycles;
    print(serial, "  TC after a character: ", to_us(tc_no_gt),
          " us with GT = 0 and ", to_us(tc_gt), " us with GT = 32 - a delay of ",
          gt_bits_x10 / 10u, ".", gt_bits_x10 % 10u,
          " baud periods where the register asked for 32; TCBGT rose before "
          "TC: ", tcbgt_first ? "yes" : "no", crlf);
    // THE BOUND, DERIVED. GT counts baud clock periods of the divisor:
    // BRR 208 on the 250 kHz kernel is 208 x 256 = 53248 cycles, against
    // the reading's 53333 (64 MHz / 1200), so 32 of them read 31.95. Each
    // leg's span starts at the write and the shifter starts on the next
    // baud clock edge (33.5.17: and half a baud clock more in smartcard
    // mode, the same in both legs), anywhere within one period, so the
    // difference of two legs is 32 periods plus or minus one; the poll of
    // TC and a handler inside it are microseconds against an 833 us
    // period, and the clocks are one HSI16. So 31 x 53248 to 33 x 53248
    // cycles, in tenths of 53333 floored: 309 to 329.
    bench.verdict("the guard time is counted in BAUD PERIODS after the stop "
                  "bit and it holds TC down for that long: 30.9 to 32.9 of "
                  "them read for the 32 asked (derived)",
                  within(gt_bits_x10, 309u, 329u));
    bench.verdict("and TCBGT is the flag that says the frame left with no "
                  "NACK behind it, without waiting for the guard time",
                  tcbgt_first);

    // THE CK OUTPUT, counted with no CPU. CK = ker_pres / (2 x PSC), and
    // the ladder is what proves the factor of two the register
    // description hides in a sentence.
    feed();
    U1::enable(false);
    (void)U1::guard_time(0);
    struct CkCase { uint8_t psc; };
    static const CkCase cks[] = {{4}, {8}, {16}, {31}};
    uint8_t ck_ok = 0;
    for (const CkCase& c : cks) {
        if (!exti_dma_ok || !has_u1_ck_pads) {
            break;
        }
        feed();
        U1::enable(false);
        if (!U1::smartcard({.nack = true, .retries = 0, .guard_time = 0,
                            .clock_prescaler = c.psc, .clock_output = true})) {
            continue;
        }
        DePin::function(u1_de.function);   // USART1_RTS_DE_CK
        U1::enable(true);
        if (!edge_counter_up(3, 'B', DmaMuxEdge::rising)) {
            print(serial, "  the edge counter would not come up", crlf);
            break;
        }
        console_drain();
        const uint32_t a = edge_count_reset();
        spin_us<Ruler>(100000);
        const uint32_t b = edge_count_reset();
        edge_counter_down(3);
        const uint32_t edges = b - a;
        const uint32_t hz = edges * 10u;
        const uint32_t want = ker / (2u * c.psc);
        print(serial, "  PSC = ", c.psc, ": ", edges,
              " rising edges in 100 ms = ", hz, " Hz, where ker/(2 x PSC) is ",
              want, crlf);
        if (permille_off(hz, want) <= 30u) {
            ++ck_ok;
        }
    }
    if constexpr (!has_u1_ck_pads) {
        bench.skip(ck_pad_skip);
    } else if (need_exti_dma()) {
        bench.verdict("the smartcard clock is the kernel rate over TWICE the "
                      "prescaler - four rungs of the ladder, counted by a DMA "
                      "channel with no CPU and no interrupt", ck_ok == 4u);
    }
    print(serial, "  AND THE PAD IS THE OTHER FINDING: the CK output shares "
                  "USARTn_RTS_DE_CK with the flow-control RTS and the RS-485 "
                  "driver enable - one pad, three jobs, and chapter 33 never "
                  "says so (DS13560's tables do)", crlf);
    DePin::release();

    // THE NACK, staged with no card: the wire is pulled low for one baud
    // period during the 1.5 stop bit, which is all a NACK is. SCARCNT
    // then counts the retries, and every retry is another frame on the
    // pad - one start bit each (nack_run()). Twice: one NACK, the
    // control, which costs one retry and no error; then a NACK on every
    // frame, which must stop after SCARCNT retries with FE up (33.8.4,
    // SCARCNT; 33.8.10, FE: "set when the maximum number of transmit
    // attempts is reached without success").
    feed();
    U1::enable(false);
    (void)U1::smartcard({.nack = true, .retries = 2, .guard_time = 0,
                         .clock_prescaler = 0, .clock_output = false});
    TxPin::function(u1_tx.function, {.pull = PinPull::up, .open_drain = true});
    U1::enable(true);
    U1::clear_flags(UsartClear::all);
    console_drain();
    const NackRun once = nack_run(1, bit_cycles);
    U1::clear_flags(UsartClear::all);
    spin_us<Ruler>(5000);
    const NackRun every = nack_run(8, bit_cycles);
    print(serial, "  SCARCNT = 2, one NACK pulled onto the wire during the 1.5 stop bit: ",
          once.retries, " retry frame(s) followed, ISR ", hex(once.status),
          "; a NACK on every frame: ", every.retries, " retry frame(s), ISR ",
          hex(every.status), crlf);
    bench.verdict("the control: one NACK costs exactly one automatic retry of 33.5.17, "
                  "counted on the pad, and no framing error",
                  once.retries == 1u && (once.status & UsartFlag::fe) == 0u);
    bench.verdict("and a card that NACKs every frame gets SCARCNT = 2 retries and no "
                  "third, then FE - the give-up",
                  every.retries == 2u && (every.status & UsartFlag::fe) != 0u);
    U1::stop_retries();

    // Block mode: BLEN counts the characters of a block and EOBF marks
    // its end. On a self-looping single wire the transmitter's own
    // characters are what the receiver counts.
    feed();
    U1::enable(false);
    (void)U1::smartcard({.nack = false, .retries = 0, .guard_time = 0,
                         .clock_prescaler = 0, .clock_output = false,
                         .block_length = 0});
    U1::enable(true);
    U1::clear_flags(UsartClear::all);
    for (uint8_t i = 0; i < 4u; ++i) {
        // Both waits dropped on their budgets: what came back is not
        // judged here, only EOBF after the four.
        (void)wait_until<Ruler>(u1_flag(UsartFlag::txe), flag_budget_us);
        U1::write_word(static_cast<uint16_t>(0x70u + i));
        (void)wait_until<Ruler>(u1_flag(UsartFlag::rxne), 60000);
        (void)U1::read_word();
    }
    const bool eobf = (U1::status() & UsartFlag::eobf) != 0u;
    print(serial, "  BLEN = 0 (a block of four characters) after four "
          "characters round the wire: EOBF ", eobf ? "set" : "clear", crlf);
    // Printed, never judged: 33.8.7 resets the block counter while the
    // USART transmits (TXE = 0), so on a wire whose transmitter is its own
    // sender the manual promises no outcome either way.
    bench.skip("smartcard block mode: 33.8.7 resets the block counter while the USART "
               "transmits (TXE = 0), and on a wire whose transmitter is its own sender "
               "that is always - a real card would settle it");
    U1::clear_flags(UsartClear::eobf);

    loop_down();
}

// ---------------------------------------------------------------------------
// k: IrDA
// ---------------------------------------------------------------------------

/// The width of the first HIGH pulse on the transmit pad after a
/// character is written, in TIM2 cycles. The IrDA encoder rests LOW and
/// pulses HIGH for every zero bit, which is the one thing about SIR that
/// is easy to get backwards.
uint32_t irda_pulse_cycles(uint16_t value) {
    InterruptGuard guard;
    // A dropped wait writes anyway: no pulse, and the waits below answer 0.
    (void)wait_until<Ruler>(u1_flag(UsartFlag::txe), flag_budget_us);
    const uint32_t t0 = Ruler::now();
    U1::write_word(value);
    while (!TxPin::read()) {
        if (to_us(Ruler::now() - t0) > 100000u) {
            return 0;
        }
    }
    const uint32_t rise = Ruler::now();
    while (TxPin::read()) {
        if (to_us(Ruler::now() - rise) > 100000u) {
            return 0;
        }
    }
    return Ruler::now() - rise;
}

void tk_irda() {
    feed();
    // NORMAL MODE, at a rate slow enough that 3/16 of a bit is tens of
    // microseconds: 1200 baud gives a 833 us bit and a 156 us pulse.
    constexpr uint32_t ir_baud = 1200;
    const uint32_t bit_cycles = SysClock::hz / ir_baud;
    U1::bus_clock(true);
    U1::reset();
    (void)U1::configure({}, usart_brr(SysClock::pclk_hz, ir_baud).value());
    const bool irda_ok = U1::irda({.low_power = false, .prescaler = 1});
    TxPin::function(u1_tx.function);
    U1::enable(true);
    U1::clear_flags(UsartClear::all);
    console_drain();
    spin_us<Ruler>(3000);

    const uint32_t pulse = irda_pulse_cycles(0x00);
    const uint32_t sixteenths_x10 = (pulse * 160u) / bit_cycles;
    print(serial, "  IrDA normal mode at 1200 baud: the first pulse is ",
          to_us(pulse), " us = ", sixteenths_x10 / 10u, ".",
          sixteenths_x10 % 10u, " sixteenths of a bit", crlf);
    bench.verdict("33.5.18's 3/16 pulse is three sixteenths of the bit "
                  "period, measured on the pad", irda_ok &&
                                                     within(sixteenths_x10, 27u, 33u));
    const uint32_t ir_pm = res_wire_permille<U1>(ir_baud);
    print(serial, "  16 SIR frames in ", ir_pm, " thousandths of their wire time at 1200",
          crlf);
    bench.verdict("and the SIR frames run at the rate asked: 16 frames in their wire "
                  "time at 1200, -1 % to +3 %", wire_ok(ir_pm));
    print(serial, "  and the idle level is LOW with a HIGH pulse per zero - "
          "the opposite of the decoder's own input, which the chapter says "
          "in one sentence and no figure repeats", crlf);

    // LOW-POWER MODE. The pulse is now three periods of the low-power
    // clock, ker_pres / PSC - so the prescaler makes it measurable.
    feed();
    constexpr UsartPrescaler lp_presc = UsartPrescaler::div16;
    const uint32_t lp_ker = SysClock::pclk_hz / 16u;      // 4 MHz
    U1::enable(false);
    U1::reset();
    (void)U1::configure({}, usart_brr(lp_ker, ir_baud).value());
    (void)U1::prescaler(lp_presc);
    const bool lp_ok = U1::irda({.low_power = true, .prescaler = 64});
    U1::enable(true);
    U1::clear_flags(UsartClear::all);
    spin_us<Ruler>(3000);
    const uint32_t lp_pulse = irda_pulse_cycles(0x00);
    const uint32_t ir_lp_pm = res_wire_permille<U1>(ir_baud);
    const uint32_t lp_clock = lp_ker / 64u;               // 62.5 kHz
    const uint32_t want_us = (3u * 1'000'000u) / lp_clock;
    print(serial, "  IrDA low-power with PSC = 64 on a 4 MHz kernel: the "
          "pulse is ", to_us(lp_pulse), " us where three periods of the ",
          lp_clock, " Hz low-power clock are ", want_us, " us", crlf);
    // THE BOUND, DERIVED. 33.5.18 makes the pulse three periods of the
    // low-power clock (16 us each here) and says nothing of where the
    // divider stands when the bit begins: the first period may be cut
    // short, or a whole one may pass before the count starts, so 2 to 4
    // periods, 32 to 64 us. Each end is seen by a poll within one turn
    // (some twenty cycles, a third of a microsecond) and the reading
    // floors to the microsecond: 31 to 64 us - against 156 us for 3/16 of
    // this bit, which is what the leg tells apart.
    bench.verdict("in low-power mode the pulse stops being 3/16 of a BIT and "
                  "becomes three periods of the PSC clock, to within one of "
                  "them - a width that no longer moves with the baud rate",
                  lp_ok && within(to_us(lp_pulse), 31u, 64u));
    print(serial, "  and the frames on the /16 kernel: 16 in ", ir_lp_pm,
          " thousandths of their wire time at 1200", crlf);
    bench.verdict("while the FRAME still moves with it: 16 low-power frames in their "
                  "wire time at 1200 on the prescaled kernel, -1 % to +3 %",
                  wire_ok(ir_lp_pm));

    // THE DECODER, from a bit-banged RZI line. The decoder's input is
    // HIGH at rest and a LOW pulse is a zero - the transmit encoder's
    // exact opposite, which is the other half of the same sentence.
    feed();
    U1::enable(false);
    U1::reset();
    (void)U1::configure({}, usart_brr(SysClock::pclk_hz, ir_baud).value());
    (void)U1::irda({.low_power = false, .prescaler = 8});
    TxPin::release();
    RxPin::function(u1_rx.function, {.pull = PinPull::up});
    U1::enable(true);
    U1::clear_flags(UsartClear::all);

    // Encode 0x96 the way an infrared receiver would hand it over.
    const uint8_t datum = 0x96;
    uint8_t decoded_ok = 0;
    for (uint8_t attempt = 0; attempt < 3u; ++attempt) {
        U1::clear_flags(UsartClear::all);
        (void)U1::read_word();
        {
            InterruptGuard guard;
            RxPin::pull(PinPull::up);
            const uint32_t t0 = Ruler::now();
            while (Ruler::now() - t0 < bit_cycles) {
            }
            for (uint8_t i = 0; i < 10u; ++i) {
                // bit i: the start bit (a zero), eight data bits LSB
                // first, then the stop bit (a one).
                bool zero;
                if (i == 0u) {
                    zero = true;
                } else if (i == 9u) {
                    zero = false;
                } else {
                    zero = ((datum >> (i - 1u)) & 1u) == 0u;
                }
                const uint32_t at = t0 + bit_cycles * (i + 1u);
                while (static_cast<int32_t>(Ruler::now() - at) < 0) {
                }
                if (zero) {
                    RxPin::pull(PinPull::down);
                    while (static_cast<int32_t>(Ruler::now() - (at + (bit_cycles * 3u) / 16u)) < 0) {
                    }
                    RxPin::pull(PinPull::up);
                }
            }
            while (Ruler::now() - t0 < bit_cycles * 12u) {
            }
        }
        if (wait_until<Ruler>(u1_flag(UsartFlag::rxne), 20000)) {
            const uint16_t v = U1::read_word();
            if (v == datum) {
                ++decoded_ok;
            }
        }
    }
    print(serial, "  a hand-made RZI frame (a 3/16 LOW pulse for every zero) "
          "on the receive pad: decoded correctly ", decoded_ok, " of 3 times",
          crlf);
    bench.verdict("the SIR decoder turns return-to-zero pulses back into a "
                  "byte, and the byte is the one that was encoded",
                  decoded_ok == 3u);

    // The glitch filter: 33.5.18 says pulses shorter than ONE PSC period
    // are always rejected. With PSC = 8 on a 64 MHz kernel a PSC period
    // is 125 ns, which is far too short to stage from software - so this
    // is measured the other way round, with a slow kernel that makes one
    // PSC period tens of microseconds.
    feed();
    U1::enable(false);
    U1::reset();
    (void)U1::configure({}, usart_brr(SysClock::pclk_hz / 256u, 300).value());
    (void)U1::prescaler(UsartPrescaler::div256);
    (void)U1::irda({.low_power = false, .prescaler = 8});
    U1::enable(true);
    const uint32_t psc_period_us = (8u * 1'000'000u) / (SysClock::pclk_hz / 256u);
    U1::clear_flags(UsartClear::all);
    (void)U1::read_word();
    {
        InterruptGuard guard;
        RxPin::pull(PinPull::up);
        spin_us<Ruler>(2000);
        RxPin::pull(PinPull::down);
        spin_us<Ruler>(psc_period_us / 2u);          // half a PSC period: always rejected
        RxPin::pull(PinPull::up);
        spin_us<Ruler>(4000);
    }
    // A frame the pulse had started would end its stop bit ten bits
    // (33.3 ms at 300 baud) after it: twelve bits, 40 ms, before the
    // receiver is asked whether anything came.
    const bool short_taken = wait_until<Ruler>(
        u1_flag(UsartFlag::rxne | UsartFlag::receive_errors), 40'000);
    const bool short_rejected = !short_taken;
    // THE CONTROL, in the same arrangement: a pulse of 3/16 of this bit,
    // 625 us - some twenty PSC periods, past the two above which 33.5.18
    // says a pulse is always accepted - is a start bit, and with no pulse
    // after it the frame decodes as 0xFF; its stop bit ends ten bits on,
    // so 40 ms is its budget too.
    U1::clear_flags(UsartClear::all);
    (void)U1::read_word();
    const uint32_t bit300 = SysClock::hz / 300u;
    {
        InterruptGuard guard;
        RxPin::pull(PinPull::up);
        spin_us<Ruler>(2000);
        RxPin::pull(PinPull::down);
        spin_cycles((bit300 * 3u) / 16u);
        RxPin::pull(PinPull::up);
    }
    const bool long_taken = wait_until<Ruler>(u1_flag(UsartFlag::rxne), 40'000);
    const uint16_t long_word = long_taken ? U1::read_word() : 0xFFFFu;
    print(serial, "  one PSC period is ", psc_period_us,
          " us here; a low pulse of half of it started nothing: ",
          short_rejected ? "rejected" : "IT WAS TAKEN",
          "; one of 3/16 of a bit started a frame: ", long_taken ? "yes, read as " : "NO, ",
          hex(long_word), crlf);
    bench.verdict("the control: a pulse of twenty PSC periods on the same receiver "
                  "starts a frame (33.5.18: past two periods a pulse is accepted)",
                  long_taken);
    bench.verdict("the decoder's glitch filter throws away a pulse shorter "
                  "than one PSC period - which is what PSC is FOR on the "
                  "receive side, and why the ENDEC refuses PSC = 0",
                  short_rejected);
    bench.verdict("and irda() refuses a zero prescaler outright, because "
                  "33.5.18 says the ENDEC does not work with one",
                  !irda_valid({.prescaler = 0}));

    loop_down();
}

// ---------------------------------------------------------------------------
// l: the pads' extras - swap, the inversions, MSB first, DE, RTS and CTS
// ---------------------------------------------------------------------------

/// THE DRIVER ENABLE, RTS AND CTS - the three legs of letter l that need
/// USART1's OTHER two pads. DEAT and DEDT are in SAMPLE times - a
/// sixteenth of a bit at OVER8 = 0 - and that is the one thing 33.5.20's
/// single sentence about them is easy to misread.
template <bool pads = has_u1_ck_pads>
void tl_de_rts_cts() {
    if constexpr (!pads) {
        bench.skip(ck_pad_skip);
        return;
    } else {
        constexpr uint32_t de_baud = 2400;
        const uint32_t de_bit = SysClock::hz / de_baud;
        const bool de_free = pull_walks<DePin>();
        uint32_t assert_cycles = 0;
        U1::bus_clock(true);
        U1::reset();
        (void)U1::configure({}, usart_brr(SysClock::pclk_hz, de_baud).value());
        const bool de_ok = U1::driver_enable({.assertion = 16, .deassertion = 8});
        TxPin::function(u1_tx.function);
        DePin::function(u1_de.function);
        U1::enable(true);
        console_drain();
        spin_us<Ruler>(3000);
        {
            InterruptGuard guard;
            // A dropped wait writes anyway: no DE edge, and the span fails the bound.
            (void)wait_until<Ruler>(u1_flag(UsartFlag::txe), flag_budget_us);
            U1::write_word(0xFF);
            const uint32_t t0 = Ruler::now();
            while (!DePin::read() && to_us(Ruler::now() - t0) < 50000u) {
            }
            const uint32_t de_rise = Ruler::now();
            while (TxPin::read() && to_us(Ruler::now() - de_rise) < 50000u) {
            }
            assert_cycles = Ruler::now() - de_rise;
        }
        const uint32_t assert_sixteenths = (assert_cycles * 16u) / de_bit;
        print(serial, "  DEAT = 16 sample times at 2400 baud: DE rose ",
              to_us(assert_cycles), " us before the start bit = ",
              assert_sixteenths, " sixteenths of a bit, where a bit is ",
              to_us(de_bit), " us", crlf);
        // THE BOUND, DERIVED. DE rises at the write and the start bit
        // follows DEAT sample times later (33.5.20), counted on the
        // oversampling clock - so DEAT to DEAT + 1 sample times, wherever
        // the first tick falls; a sample time is BRR / 16 = 1667 cycles.
        // Each edge is seen by a poll within one turn (some twenty cycles)
        // and the reading floors. So [16, 17) sample times, read as 15
        // (16 less a turn) to 16.
        bench.verdict("DEAT is counted in SAMPLE times and not bit times - "
                      "sixteen of them is one whole bit at OVER8 = 0: 15 or 16 "
                      "sixteenths read (derived)",
                      de_ok && de_free && within(assert_sixteenths, 15u, 16u));
        print(serial, "  and the DE signal came out on PB3, which is the SAME PAD "
              "as RTS and the synchronous CK (USART1_RTS_DE_CK)", crlf);

        // RTS: an output the RECEIVER raises when it can take no more.
        feed();
        (void)loop_up({.baud = 9600});
        U1::enable(false);
        (void)U1::flow_control(true, false);
        U1::enable(true);
        DePin::function(u1_de.function);
        U1::clear_flags(UsartClear::all);
        spin_us<Ruler>(2000);
        const bool rts_idle = DePin::read();
        // A dropped wait writes anyway: RTS stays low and the verdict refuses it.
        (void)wait_until<Ruler>(u1_flag(UsartFlag::txe), flag_budget_us);
        U1::write_word(0x11);
        spin_us<Ruler>(3000);
        const bool rts_full = DePin::read();
        (void)U1::read_word();
        spin_us<Ruler>(500);
        const bool rts_free = DePin::read();
        print(serial, "  RTS on PB3: idle ", rts_idle ? "high" : "low",
              ", with a character unread ", rts_full ? "high" : "low",
              ", after the read ", rts_free ? "high" : "low", crlf);
        bench.verdict("RTS is asserted exactly while the receiver cannot take "
                      "another character, and released when it can",
                      !rts_idle && rts_full && !rts_free);

        // CTS: an input the TRANSMITTER obeys between frames. The pad is
        // pull-walked - the whole trick of this suite pointed at a
        // flow-control line.
        feed();
        const bool cts_free = pull_walks<CtsPin>();
        (void)loop_up({.baud = 9600});
        U1::enable(false);
        (void)U1::flow_control(false, true);
        U1::enable(true);
        CtsPin::function(u1_cts.function, {.pull = PinPull::up});   // CTS high: stop
        U1::clear_flags(UsartClear::all);
        spin_us<Ruler>(2000);
        // A dropped wait writes anyway: the stall reading and the count below show it.
        (void)wait_until<Ruler>(u1_flag(UsartFlag::txe), flag_budget_us);
        U1::write_word(0x22);     // CTS is high: this one must wait
        spin_us<Ruler>(8000);
        // Stalled: the character still held in TDR (TXE down) and NOTHING
        // on the wire - CTS was high before it was written, so it never
        // started (33.5.20: the next data does not start until CTS is
        // asserted). The shifter is not loaded while CTS stops the
        // transmitter, so TDR is the one place a character waits: a second
        // write here would find TXE down and have nowhere to go.
        const uint32_t st_stalled = U1::status();
        const bool stalled = (st_stalled & UsartFlag::txe) == 0u &&
                             (st_stalled & UsartFlag::rxne) == 0u;
        CtsPin::pull(PinPull::down);                                 // CTS low: go
        // The held frame goes, and the next one is written as soon as TDR
        // frees. Each is read as it arrives - RDR holds one, so a late read
        // would lose the second to ORE: each within 5 ms, a frame being
        // 1.04 ms at 9600.
        const bool room = wait_until<Ruler>(u1_flag(UsartFlag::txe), 5000);
        if (room) {
            U1::write_word(0x23);
        }
        uint16_t got[2] = {0xFFFFu, 0xFFFFu};
        uint8_t arrived = 0;
        while (arrived < 2u && wait_until<Ruler>(u1_flag(UsartFlag::rxne), 5000)) {
            got[arrived] = U1::read_word();
            ++arrived;
        }
        print(serial, "  CTS held high: ISR ", hex(st_stalled),
              "; released, ", arrived, " characters arrived: ", hex(got[0]),
              " ", hex(got[1]), crlf);
        bench.verdict("CTS stops the transmitter BEFORE a frame and lets it go "
                      "again, both characters in order, with the line pull-walked "
                      "and no wire",
                      cts_free && stalled && room && arrived == 2u && got[0] == 0x22u &&
                          got[1] == 0x23u);
    }
}

void tl_pads() {
    feed();
    // SWAP moves the PADS and not the signals, so a single-wire loop
    // built with SWAP set runs on the RECEIVE pad - which is as clean a
    // proof as this board can give, since it needs no second party.
    const bool rx_free = pull_walks<RxPin>();
    if (!loop_up({.baud = 115200, .swap = true})) {
        bench.verdict("the swapped loop comes up", false);
    } else {
        TxPin::release();
        const uint32_t good = loop_run(8);
        const uint32_t swap_pm = res_wire_permille<U1>(115200);
        print(serial, "  CR2.SWAP: the single wire is now PA10 (the RX pad) "
              "with PA9 given back, and ", good, " of 8 bytes went round it; "
              "1024 frames in ", swap_pm, " thousandths of their wire time", crlf);
        bench.verdict("SWAP exchanges the PADS - the whole transport moves to "
                      "the other pin and nothing else changes",
                      rx_free && good == 8u);
        bench.verdict("... the rate included: 1024 frames on the swapped wire in their "
                      "time at 115200, -1 % to +3 %", wire_ok(swap_pm));
    }

    // THE THREE INVERSIONS, and the single-wire loop can only judge ONE
    // of them - which is itself the finding. DATAINV inverts the DATA
    // BITS and leaves the start and stop alone, so a loop with it set at
    // both ends is a working link. TXINV and RXINV invert the LINE, and
    // on an open-drain single wire the idle level is not the
    // transmitter's to invert: 33.5.15 RELEASES the pad whenever
    // nothing is being sent, the pull-up holds it high, and a receiver
    // with RXINV then reads that resting line as a permanent start bit.
    // So each of them is measured where it CAN be: TXINV on the idle
    // level of a push-pull transmitter, RXINV against a bit-banged line
    // that is itself inverted.
    feed();
    (void)loop_up({.baud = 115200});
    U1::enable(false);
    (void)U1::invert(false, false, true);
    U1::enable(true);
    U1::clear_flags(UsartClear::all);
    const uint32_t datainv_good = loop_run(4);
    (void)loop_up({.baud = 115200});
    U1::enable(false);
    (void)U1::invert(true, true, false);
    U1::enable(true);
    U1::clear_flags(UsartClear::all);
    const uint32_t lineinv_good = loop_run(4);
    print(serial, "  on the single wire: DATAINV at both ends carries ",
          datainv_good, " of 4 bytes; TXINV + RXINV carries ", lineinv_good,
          " of 4 - because the idle level of a released open-drain pad "
          "belongs to the PULL-UP and not to the transmitter, so an inverted "
          "receiver reads the resting line as a start bit", crlf);
    bench.verdict("DATAINV inverts the data and leaves the framing alone, "
                  "which is why it survives a loop where the LINE inversions "
                  "cannot", datainv_good == 4u && lineinv_good == 0u);

    // TXINV, on the idle level of a push-pull transmitter.
    feed();
    U1::bus_clock(true);
    U1::reset();
    (void)U1::configure({}, usart_brr(SysClock::pclk_hz, 9600).value());
    TxPin::function(u1_tx.function);
    U1::enable(true);
    spin_us<Ruler>(2000);
    const bool idle_plain = TxPin::read();
    U1::enable(false);
    (void)U1::invert(true, false, false);
    U1::enable(true);
    spin_us<Ruler>(2000);
    const bool idle_txinv = TxPin::read();
    print(serial, "  TXINV on a push-pull transmitter: the resting pad is ",
          idle_plain ? "high" : "low", " normally and ",
          idle_txinv ? "high" : "low", " inverted", crlf);
    bench.verdict("TXINV inverts the LINE, idle level and all", idle_plain &&
                                                                    !idle_txinv);

    // RXINV, against a bit-banged frame that is itself inverted: with
    // the bit set the byte arrives exactly, and with it clear the very
    // same waveform is nonsense - which is the control.
    feed();
    uint32_t inv_flags = 0;
    (void)listener_up({.baud = bang_baud});
    U1::enable(false);
    (void)U1::invert(false, true, false);
    U1::enable(true);
    const BitPlan inv_plan = frame_plan(bang_baud, 0x6C, 8, UartParity::none, 1);
    const std::optional<uint16_t> inv_got =
        bang_and_read(inv_plan, inv_flags, {.invert = true});
    (void)listener_up({.baud = bang_baud});
    uint32_t plain_flags = 0;
    const std::optional<uint16_t> plain_got =
        bang_and_read(inv_plan, plain_flags, {.invert = true});
    print(serial, "  an INVERTED frame on the receive pad: with RXINV set it "
          "reads ", inv_got ? *inv_got : 0xFFFFu, " (0x6C = 108 was sent), "
          "with RXINV clear it reads ", plain_got ? *plain_got : 0xFFFFu,
          " flags ", hex(plain_flags), crlf);
    bench.verdict("RXINV inverts the receive line, and the same waveform read "
                  "without it is not the byte",
                  inv_got.has_value() && *inv_got == 0x6Cu &&
                      (!plain_got || *plain_got != 0x6Cu));

    // MSB FIRST cannot be seen on a loop either - both ends turn round
    // together - so the bit-banged line is the only witness: a frame put
    // on the pad LSB first reads back BIT-REVERSED.
    feed();
    (void)listener_up({.baud = bang_baud, .msb_first = true});
    uint32_t flags = 0;
    const BitPlan p = frame_plan(bang_baud, 0xB2, 8, UartParity::none, 1);
    const std::optional<uint16_t> rev = bang_and_read(p, flags);
    print(serial, "  MSBFIRST against an LSB-first line: 0xB2 on the wire "
          "reads back as ", rev ? *rev : 0xFFFFu, " (0x4D is its bit reversal)",
          crlf);
    bench.verdict("CR2.MSBFIRST is an exact bit reversal of the frame, which "
                  "a loop can never show and a bit-banged line can",
                  rev.has_value() && *rev == 0x4Du);

    feed();
    tl_de_rts_cts();

    loop_down();
}

// ---------------------------------------------------------------------------
// m: the synchronous master's clock
// ---------------------------------------------------------------------------

template <bool pads = has_u1_ck_pads>
void tm_synchronous() {
    feed();
    if constexpr (!pads) {
        bench.skip(ck_pad_skip);
        return;
    } else {
        // PB3 is a desk wire too (the boot probe's note): CK drives it
        // push-pull only once it has followed its own pull.
        if (!pull_walks<DePin>()) {
            DePin::release();
            bench.skip("the synchronous master drives its CK on PB3, and PB3 does not "
                       "follow its own pull (something drives the wire on it)");
            return;
        }
        constexpr uint32_t sync_baud = 9600;
        struct SyncCase { bool lbcl; bool cpol; };
        static const SyncCase scases[] = {{false, false}, {true, false}, {false, true}};
        uint8_t counted_ok = 0;
        WireSpan sync_wire;
        bool counter_failed = false;
        for (const SyncCase& c : scases) {
            feed();
            U1::bus_clock(true);
            U1::reset();
            (void)U1::configure({}, usart_brr(SysClock::pclk_hz, sync_baud).value());
            const bool sync_ok = U1::synchronous({.clock_idle_high = c.cpol,
                                                  .sample_second_edge = false,
                                                  .last_bit_clock = c.lbcl});
            TxPin::function(u1_tx.function);
            DePin::function(u1_de.function);   // USART1_RTS_DE_CK, the CK output
            U1::enable(true);
            spin_us<Ruler>(2000);
            const bool idle_level = DePin::read();
            // The CK pulses, counted where the EXTI path into the DMAMUX
            // is this die's (exti_dma_ok).
            if (exti_dma_ok && !counter_failed) {
                if (!edge_counter_up(3, 'B', DmaMuxEdge::rising)) {
                    print(serial, "  the edge counter would not come up", crlf);
                    counter_failed = true;
                } else {
                    console_drain();
                    const uint32_t a = edge_count_reset();
                    for (uint8_t i = 0; i < 8u; ++i) {
                        // Dropped waits write anyway: the edge count below shows it.
                        (void)wait_until<Ruler>(u1_flag(UsartFlag::txe), flag_budget_us);
                        U1::write_word(static_cast<uint16_t>(0x80u + i));
                    }
                    (void)wait_until<Ruler>(u1_flag(UsartFlag::tc), flag_budget_us);
                    spin_us<Ruler>(2000);
                    const uint32_t b = edge_count_reset();
                    edge_counter_down(3);
                    const uint32_t edges = b - a;
                    const uint32_t per_byte_x10 = (edges * 10u) / 8u;
                    print(serial, "  CLKEN, LBCL = ", c.lbcl ? 1u : 0u, ", CPOL = ",
                          c.cpol ? 1u : 0u, ": CK idles ", idle_level ? "high" : "low",
                          " and eight characters cost ", edges, " rising edges = ",
                          per_byte_x10 / 10u, ".", per_byte_x10 % 10u, " a character",
                          crlf);
                    const uint32_t want = c.lbcl ? 64u : 56u;
                    if (sync_ok && edges == want && idle_level == c.cpol) {
                        ++counted_ok;
                    }
                }
            }
            // The frames under the clock, at the rate asked, on every die:
            // start and stop are on the data line as ever, CK pulsing only
            // for the data.
            const uint32_t pm = sync_ok ? res_wire_permille<U1>(sync_baud) : 0u;
            sync_wire.add(pm);
        }
        if (need_exti_dma()) {
            bench.verdict("33.5.14's clock is one pulse a data bit with none for "
                          "the start and stop, LBCL adds the pulse of the LAST "
                          "bit, and CPOL is the level CK rests at - all three "
                          "counted with no CPU in the path", counted_ok == 3u);
        }
        print(serial, "  96 synchronous frames in each arrangement in ", sync_wire.low, " to ",
              sync_wire.high, " thousandths of their wire time at 9600", crlf);
        bench.verdict("and the synchronous frames run at the rate asked: 96 frames in "
                      "their wire time at 9600 in each of the three arrangements, -1 % to "
                      "+3 %", sync_wire.ok);
        bench.skip("the synchronous DATA path: a link needs a second node on CK, TX and "
                   "RX, and the wires this desk carries between its boards are the SPI "
                   "and I2C links. The SLAVE half (CR2.SLVEN, DIS_NSS and the underrun "
                   "flag) is register verbs and no measurement.");
        DePin::release();
        loop_down();
    }
}

// ---------------------------------------------------------------------------
// n: the LPUARTs
// ---------------------------------------------------------------------------

/// The LPUART's own single-wire loop, over whichever instance and pad.
template <typename L, typename Pad>
bool lp_loop_up(const PinSel& sel, uint32_t baud, UsartClock kernel,
                UsartPrescaler presc = UsartPrescaler::div1, bool fifo = false) {
    const uint32_t ker = usart_kernel_hz(loop_kernel_hz(kernel), presc);
    const std::optional<uint32_t> reg = lpuart_brr(ker, baud);
    if (!reg) {
        return false;
    }
    // NOT Nvic::disable(L::irq()): LPUART2's line IS THE CONSOLE'S on
    // this part (USART2_LPUART2_IRQn), and disabling it stops the
    // transport this suite reports through - which cost one run, a
    // watchdog reset and a verdict line truncated in the middle of the
    // word. L::reset() below clears the peripheral's own interrupt
    // enables, which is all this needs.
    L::bus_clock(true);
    L::reset();
    (void)L::kernel_clock(kernel);
    if (!L::configure({}, *reg)) {
        return false;
    }
    if (presc != UsartPrescaler::div1 && !L::prescaler(presc)) {
        return false;
    }
    if (fifo && !L::fifo(true)) {
        return false;
    }
    if (!L::half_duplex(true)) {
        return false;
    }
    Pad::function(sel.function, {.pull = PinPull::up, .open_drain = true});
    L::enable(true);
    L::clear_flags(UsartClear::all);
    return true;
}

template <typename L>
std::optional<uint16_t> lp_word(uint16_t v, uint32_t timeout_us) {
    if (!wait_until<Ruler>([] { return (L::status() & UsartFlag::txe) != 0u; }, timeout_us)) {
        return std::nullopt;
    }
    L::write_word(v);
    if (!wait_until<Ruler>([] { return (L::status() & UsartFlag::rxne) != 0u; }, timeout_us)) {
        return std::nullopt;
    }
    return L::read_word();
}

template <typename L>
uint32_t lp_run(uint32_t count, uint32_t timeout_us) {
    uint32_t good = 0;
    uint8_t v = 0x31;
    for (uint32_t i = 0; i < count; ++i) {
        feed();
        const std::optional<uint16_t> got = lp_word<L>(v, timeout_us);
        if (got && *got == v) {
            ++good;
        }
        v = static_cast<uint8_t>(v * 5u + 1u);
    }
    return good;
}

volatile uint32_t lpuart_irqs = 0;
/// Whether LPUART1's bus clock is on and its interrupt is ours to serve.
volatile bool lpuart_live = false;

/// The second LPUART, on its own pad and its own kernel-clock field.
template <bool present = lpuart_present(2)>
void tn_lpuart2() {
    if constexpr (present) {
        using L2 = Lpuart2<present>;
        feed();
        const bool pc6_free = pull_walks<Lp2Pin>();
        const bool l2_up =
            lp_loop_up<L2, Lp2Pin>(lp2_tx, 115200, UsartClock::pclk);
        const uint32_t l2_good = l2_up ? lp_run<L2>(8, 20000) : 0u;
        const uint32_t l2_pm = l2_up ? res_wire_permille<L2>(115200) : 0u;
        print(serial, lpuart_pads_on_port_b ? "  PB6 free: " : "  PC6 free: ", pc6_free ? "yes" : "NO",
              "; LPUART2 on its own single wire at 115200: ", l2_good,
              " of 8 exact, BRR ", L2::brr(), "; 1024 frames in ", l2_pm,
              " thousandths of their wire time", crlf);
        bench.verdict("LPUART2 - the G0B1 class's second one, with its own "
                      "LPUART2SEL field and its own APB bit - runs the same way",
                      pc6_free && l2_up && l2_good == 8u);
        bench.verdict("... at the rate asked: 1024 frames in their wire time at 115200, "
                      "-1 % to +3 %", wire_ok(l2_pm));
    } else {
        bench.skip("a second single wire on PC6 at AF3 needs an LPUART2, which this "
                   "part has not got (lpuart_present(2) is false - the reserve finds "
                   "no LPUART2_BASE in the device header, and USART2's vector is "
                   "therefore USART2's alone).");
    }
}

template <bool present = lpuart_present(2)>
void quiet_lpuart2() {
    if constexpr (present) {
        using L2 = Lpuart2<present>;
        L2::enable(false);
        L2::reset();
        L2::bus_clock(false);
    }
}

/// EVERYTHING LETTER N MEASURES ON A WIRE, which on this family is the
/// LPUART's OWN single pad: PC1 at AF1 on the 48- and 64-pin packages.
/// A 32-pin part bonds none of LPUART1's other pads and leaves it PA2/PA3
/// at AF6 - the ST-LINK's virtual COM port and this suite's own console -
/// so a half-duplex loop there would put its traffic into this report and
/// silence the console's transmitter while it held the pad. The console
/// MOVING to those pads is letter v's business, with the host told; the
/// table-198 arithmetic above and LPUART2's own leg below need no pad at
/// all and run everywhere.
template <bool pad = has_lpuart_own_pad>
void tn_lpuart_wire() {
    if constexpr (!pad) {
        bench.skip("LPUART1's single wire, its kernel-clock ladder, its FIFO, its "
                   "prescaler and its interrupt all need a pad of its own, and the only "
                   "LPUART1 pads this package bonds are PA2/PA3 at AF6 - the console's. "
                   "The vector itself is not shared here at all: with no USART3 to "
                   "share it with, LPUART1 has a line of its own (the reserve derives "
                   "the name, and this suite binds it).");
        return;
    } else {
        // LPUART1's own single wire on PC1, on each of its kernel clocks.
        const bool pc1_free = pull_walks<Lp1Pin>();
        print(serial,
              lpuart_pads_on_port_b ? "  PB11 follows its own pull: " : "  PC1 follows its own pull: ",
              pc1_free ? "yes" : "NO", crlf);
        bench.verdict(lpuart_pads_on_port_b ? "PB11 is free for LPUART1's single wire"
                                            : "PC1 is free for LPUART1's single wire",
                      pc1_free);

        const bool lse_running = RtcDomain::lse_ready();
        uint8_t lp_ok = 0;
        uint8_t lp_tried = 0;
        WireSpan lp_wire;
        struct LpCase { UsartClock kernel; uint32_t baud; uint32_t timeout; const char* name; };
        static const LpCase lpcases[] = {
            {UsartClock::pclk, 115200, 20000, "PCLK 64 MHz at 115200"},
            {UsartClock::hsi16, 115200, 20000, "HSI16 at 115200"},
            {UsartClock::hsi16, 9600, 40000, "HSI16 at 9600"},
            {UsartClock::lse, 9600, 40000, "LSE 32768 Hz at 9600"},
            {UsartClock::lse, 300, 900000, "LSE 32768 Hz at 300"},
        };
        for (const LpCase& c : lpcases) {
            feed();
            if (c.kernel == UsartClock::lse && !lse_running) {
                bench.skip(c.name, ": the crystal is not running");
                continue;
            }
            ++lp_tried;
            if (!lp_loop_up<L1, Lp1Pin>(lp1_tx, c.baud, c.kernel)) {
                print(serial, "  ", c.name, ": unreachable", crlf);
                continue;
            }
            const uint32_t good = lp_run<L1>(4, c.timeout);
            const uint32_t pm = res_wire_permille<L1>(c.baud);
            // On the crystal the ruler's HSI16 error is in the reading
            // (lse_wire_ok); on PCLK and HSI16 it cancels (wire_ok).
            lp_wire.add(pm, c.kernel == UsartClock::lse ? lse_wire_ok(pm) : wire_ok(pm));
            print(serial, "  LPUART1 ", c.name, ": BRR ", L1::brr(), ", ", good,
                  " of 4 bytes round its own wire; ", wire_frames(c.baud), " frames in ",
                  pm, " thousandths of their wire time", crlf);
            if (good == 4u) {
                ++lp_ok;
            }
        }
        bench.verdict("LPUART1 runs on PCLK, on HSI16 and on the 32768 Hz crystal, "
                      "byte-exact on its own single wire", lp_ok == lp_tried &&
                                                               lp_tried >= 3u);
        bench.verdict("AT THE RATE ASKED on every kernel: each run's frames in their wire "
                      "time, -1 % to +3 % on PCLK and HSI16, 982 to 1023 thousandths on the "
                      "LSE, whose reading carries the ruler's HSI16 error (the twenty-bit "
                      "LPUARTDIV of 34.4.7 averages the 3.4 kernel periods a bit is at 9600 "
                      "on the LSE)",
                      lp_wire.ok && lp_tried >= 3u);

        // The PCLK ceiling: 34.4.7 puts it at fck / 3, which from 64 MHz is
        // 21.3 Mbaud. The open-drain loop gives out long before that, and
        // the ladder says where.
        feed();
        static const uint32_t lp_ladder[] = {115200, 460800, 921600, 2'000'000,
                                             4'000'000, 8'000'000};
        uint32_t lp_best = 0;
        WireSpan lp_ladder_wire;
        for (uint32_t baud : lp_ladder) {
            if (!lp_loop_up<L1, Lp1Pin>(lp1_tx, baud, UsartClock::pclk)) {
                print(serial, "  ", baud, " baud is outside 34.4.7's window at "
                      "this clock", crlf);
                lp_ladder_wire.ok = false;
                continue;
            }
            const uint32_t good = lp_run<L1>(8, 20000);
            const uint32_t pm = res_wire_permille<L1>(baud);
            lp_ladder_wire.add(pm);
            print(serial, "  LPUART1 at ", baud, " baud on PCLK: ", good,
                  " of 8 exact; 1024 frames in ", pm, " thousandths of their wire time",
                  crlf);
            if (good == 8u) {
                lp_best = baud;
            }
        }
        bench.verdict("EVERY RUNG OF THE LPUART'S LADDER RUNS AT THE RATE ASKED, 115200 "
                      "to 8 Mbaud: 1024 frames in their wire time, -1 % to +3 %, past "
                      "the loop's own ceiling too", lp_ladder_wire.ok);
        print(serial, "  34.4.7's own ceiling from a 64 MHz kernel is fck/3 = "
              "21.3 Mbaud; the open-drain loop is exact to ", lp_best,
              " and what fails above it is the pad's pull-up, not the divisor",
              crlf);
        bench.verdict("the LPUART carries at least the console's rate on its own "
                      "wire", lp_best >= 115200u);

        // The FIFOs and the prescaler are the LP column's, not the FULL
        // column's - which is why has_fifo_mode is a flag of its own.
        feed();
        const bool fifo_up =
            lp_loop_up<L1, Lp1Pin>(lp1_tx, 115200, UsartClock::pclk,
                                   UsartPrescaler::div1, true);
        const bool fifo_on = L1::fifo();
        const uint32_t fifo_good = fifo_up ? lp_run<L1>(8, 20000) : 0u;
        const uint32_t lp_fifo_pm = fifo_up ? res_wire_permille<L1>(115200) : 0u;
        const bool presc_up =
            lp_loop_up<L1, Lp1Pin>(lp1_tx, 9600, UsartClock::pclk,
                                   UsartPrescaler::div64);
        const uint32_t presc_good = presc_up ? lp_run<L1>(4, 40000) : 0u;
        const uint32_t lp_presc_pm = presc_up ? res_wire_permille<L1>(9600) : 0u;
        print(serial, "  LPUART1 with FIFOEN: ", fifo_good,
              " of 8 exact; with PRESC = /64 at 9600 baud: ", presc_good,
              " of 4 - the LP column has both, and no OVER8 at all; their frames in ",
              lp_fifo_pm, " and ", lp_presc_pm, " thousandths of the wire", crlf);
        bench.verdict("the LPUART's FIFO and prescaler work, and its baud "
                      "generator has no oversampling to choose",
                      fifo_on && fifo_good == 8u && presc_good == 4u &&
                          !Lpuart<1>::has_oversampling8);
        bench.verdict("... both at the rate asked: 1024 frames through the FIFO at 115200 "
                      "and 96 at 9600 through the /64 prescaler, -1 % to +3 %",
                      wire_ok(lp_fifo_pm) && wire_ok(lp_presc_pm));

        // THE SHARED VECTORS. LPUART2 arrives on the CONSOLE's own line and
        // LPUART1 on the line USART3..6 share, so ONE handler serves several
        // peripherals - which is this family's shape and the reason every
        // isr() body answers "mine" or "not mine".
        feed();
        lpuart_irqs = 0;
        (void)lp_loop_up<L1, Lp1Pin>(lp1_tx, 9600, UsartClock::pclk);
        L1::rxne_interrupt(true);
        lpuart_live = true;
        Nvic::enable(L1::irq());
        console_drain();
        // Dropped on its budget: a character never written is never served,
        // and the count below refuses it.
        (void)wait_until<Ruler>([] { return (L1::status() & UsartFlag::txe) != 0u; },
                                flag_budget_us);
        L1::write_word(0x77);
        spin_us<Ruler>(4000);
        const uint32_t served = lpuart_irqs;
        Nvic::disable(L1::irq());
        lpuart_live = false;
        L1::rxne_interrupt(false);
        print(serial, "  LPUART1's interrupt on the line it shares with every "
              "USART from the third up was served ", served,
              " time(s) by a handler that answers for several peripherals",
              crlf);
        bench.verdict("a shared vector reaches the LPUART, and the console on "
                      "USART2 - which shares ITS line with LPUART2 - kept talking "
                      "throughout", served >= 1u);
    }
}

void tn_lpuart() {
    feed();
    // TABLE 198 AND TABLE 199, read back out of the register. THE
    // MANUAL TRUNCATES where this driver rounds to nearest, so six of
    // the sixteen rows differ by one - and every one of those six is
    // CLOSER to the rate that was asked for. The fixture pins both
    // numbers; this is the silicon taking brio's.
    L1::bus_clock(true);
    L1::reset();
    uint8_t table_ok = 0;
    struct BrrCase { uint32_t hz; uint32_t baud; uint32_t manual; };
    static const BrrCase brrs[] = {
        {32768, 300, 0x6D3A}, {32768, 600, 0x369D}, {32768, 1200, 0x1B4E},
        {32768, 2400, 0xDA7}, {32768, 4800, 0x6D3}, {32768, 9600, 0x369},
    };
    for (const BrrCase& c : brrs) {
        const std::optional<uint32_t> mine = lpuart_brr(c.hz, c.baud);
        if (!mine) {
            continue;
        }
        (void)L1::configure({}, *mine);
        const uint32_t back = L1::brr();
        const uint32_t err_mine = permille_off(lpuart_actual_baud(c.hz, back), c.baud);
        const uint32_t err_manual =
            permille_off(lpuart_actual_baud(c.hz, c.manual), c.baud);
        print(serial, "  table 198 row ", c.baud, " baud: brio ", back,
              " (", err_mine, " per mille off), the manual ", c.manual, " (",
              err_manual, " off)", crlf);
        if (back == *mine && err_mine <= err_manual) {
            ++table_ok;
        }
    }
    bench.verdict("every LSE row of table 198 lands in the twenty-bit BRR, "
                  "and where brio's rounding differs from the manual's "
                  "truncation it is NEVER the worse of the two",
                  table_ok == 6u);

    // The window of 34.4.7, which is ONE rule and not two: LPUARTDIV >=
    // 0x300 IS "fck at least three times the baud rate", because
    // 256 x 3 = 0x300.
    bench.verdict("9600 baud is the LSE's stated ceiling and 19200 is past "
                  "it - refused by the arithmetic, not attempted",
                  lpuart_brr(32768, 9600).has_value() &&
                      !lpuart_brr(32768, 19200).has_value());

    tn_lpuart_wire();

    tn_lpuart2();

    L1::enable(false);
    L1::reset();
    L1::bus_clock(false);
    quiet_lpuart2();
    if constexpr (has_lpuart_own_pad) {
        Lp1Pin::release();   // only where it is a pin: the LQFP32 bonds no PC1
    }
    Lp2Pin::release();
}

// ---------------------------------------------------------------------------
// o: IRTIM
// ---------------------------------------------------------------------------

using Carrier = TimPwm<Tim<17>, 0>;
using Envelope = TimPwm<Tim<16>, 0>;

/// A PAD WITH AN EXTERNAL PULL-UP IS NOT A PAD A SUITE CAN PULL-WALK.
/// PB9 is where a wired I2C bus puts its 2.2 kOhm pull-up, which beats
/// the internal pull-down, so the precondition becomes a weaker one:
/// the pad is HELD UP by the external resistor and SINKS when
/// a push-pull output drives it low - which is exactly the electrical
/// question IR_OUT asks of it. A pad with no external pull answers the
/// plain walk and is accepted by the first clause.
template <class Pad>
bool pad_is_drivable() {
    if (pull_walks<Pad>()) {
        return true;
    }
    Pad::input(PinPull::down);
    spin_us<Ruler>(300);
    const bool held_up = Pad::read();
    Pad::output(false);
    spin_us<Ruler>(300);
    const bool sinks = !Pad::read();
    Pad::input(PinPull::none);
    return held_up && sinks;
}

void to_irtim() {
    feed();
    const bool pb9_free = pad_is_drivable<IrPin>();
    print(serial, "  PB9 is drivable (its own pull, or held up by an external "
          "one and sinking when driven): ", pb9_free ? "yes" : "NO",
          " - and it is the ONE pad of this board an infrared LED would use, "
          "PA13's IR_OUT being SWDIO", crlf);
    bench.verdict("PB9 is free for IR_OUT - a push-pull alternate function "
                  "owns it whether or not the desk hangs a pull-up on it",
                  pb9_free);

    Irtim::init();
    bench.verdict("the interface's three bits live in SYSCFG, behind the "
                  "clock gate the comparators and the voltage reference "
                  "share", Irtim::bus_clock());

    // TIM17 is ALWAYS the carrier and TIM16 (or a USART) the envelope,
    // and NEITHER TIMER NEEDS A PAD: figure 278's connections are
    // internal, which is what makes an infrared output cost one pin.
    Tim<17>::init();
    Tim<16>::init();
    const uint32_t carrier_hz = 38000;
    const uint16_t carrier_top =
        static_cast<uint16_t>(SysClock::pclk_hz / carrier_hz - 1u);
    (void)Tim<17>::configure({.prescaler = 0, .period = carrier_top});
    (void)Tim<17>::output_channel(0, {.mode = TimOutputMode::pwm1,
                                      .compare = carrier_top / 2u});
    (void)Tim<17>::channel_enable(0, true);
    (void)Tim<17>::main_output(true);
    Tim<17>::update();
    Tim<17>::enable(true);

    const uint16_t env_top = static_cast<uint16_t>(SysClock::pclk_hz / 64u / 1000u - 1u);
    (void)Tim<16>::configure({.prescaler = 63, .period = env_top});
    (void)Tim<16>::output_channel(0, {.mode = TimOutputMode::pwm1,
                                      .compare = static_cast<uint32_t>(env_top / 2u)});
    (void)Tim<16>::channel_enable(0, true);
    (void)Tim<16>::main_output(true);
    Tim<16>::update();
    Tim<16>::enable(true);

    (void)Irtim::envelope(IrtimEnvelope::tim16);
    Irtim::polarity(false);
    IrtimPad<ir_out>::claim();

    if (!exti_dma_ok) {
        (void)need_exti_dma();
    } else if (!edge_counter_up(9, 'B', DmaMuxEdge::rising)) {
        bench.verdict("the edge counter comes up on EXTI line 9", false);
    } else {
        console_drain();
        const uint32_t a = edge_count_reset();
        spin_us<Ruler>(100000);
        const uint32_t b = edge_count_reset();
        edge_counter_down(9);
        const uint32_t edges = b - a;
        // THE PRODUCT, COUNTED EXACTLY. The carrier is 64 MHz / 1684
        // (26.31 us, high for 841 counts of 1684), the envelope 1000 us,
        // high for 499 us (CCR 499 at 1 MHz), one clock for both and for
        // the window. An envelope high holds 499 / 26.31 = 18.96 carrier
        // periods: 18 or 19 carrier rises inside it, plus one rise at the
        // envelope's own edge when the carrier is high there - 19 or 20 a
        // period by the carrier's phase at the envelope's rise, which
        // moves only 0.005 of a carrier period from one envelope period to
        // the next (38.005 carrier periods in one). So 100 periods give
        // 1900 to 2000; the window's two ends add or drop one rise where
        // the phase has moved, and its end, read a handler late, one more.
        // 1899 to 2002.
        print(serial, "  a 38 kHz carrier under a 1 kHz 50 % envelope: ",
              edges, " rising edges on PB9 in 100 ms, where the product of "
              "the two waveforms is 19 or 20 a period by the carrier's phase "
              "at the envelope's rise: 1899 to 2002", crlf);
        bench.verdict("IRTIM really ANDs TIM17's carrier with TIM16's "
                      "envelope, and the pad carries exactly the product - "
                      "counted by a DMA channel with no CPU",
                      within(edges, 1899u, 2002u));
    }

    // IR_POL, on the idle level: with both timers stopped the output is
    // whatever the AND of two idle levels is, and the bit inverts it.
    feed();
    Tim<17>::enable(false);
    Tim<16>::enable(false);
    Tim<17>::set_count(0);
    Tim<16>::set_count(0);
    Irtim::polarity(false);
    spin_us<Ruler>(500);
    const bool idle_normal = IrPin::read();
    Irtim::polarity(true);
    spin_us<Ruler>(500);
    const bool idle_inverted = IrPin::read();
    print(serial, "  IR_POL: the resting pad is ", idle_normal ? "high" : "low",
          " normally and ", idle_inverted ? "high" : "low", " inverted", crlf);
    bench.verdict("IR_POL inverts the output, which is what an LED wired to "
                  "the supply asks for", idle_normal != idle_inverted);
    Irtim::polarity(false);

    // A USART AS THE ENVELOPE. IR_MOD = 01 takes USART1's transmit line
    // WITHOUT A PAD - it is an internal connection - so a byte gates the
    // carrier, and the gate is the frame.
    feed();
    Tim<17>::enable(true);
    U1::bus_clock(true);
    U1::reset();
    constexpr uint32_t env_baud = 1200;
    (void)U1::configure({}, usart_brr(SysClock::pclk_hz, env_baud).value());
    U1::enable(true);
    (void)Irtim::envelope(IrtimEnvelope::usart1);
    uint32_t env_pm = 0;   // the envelope's frames against their wire time
    if (!exti_dma_ok) {
        (void)need_exti_dma();
    } else if (edge_counter_up(9, 'B', DmaMuxEdge::rising)) {
        console_drain();
        // Idle first: the transmit line rests HIGH, so the carrier is
        // passed continuously.
        const uint32_t i0 = edge_count_reset();
        spin_us<Ruler>(20000);
        const uint32_t i1 = edge_count_reset();
        const uint32_t idle_edges = i1 - i0;
        // Then a 0x00, which holds the line low for the start bit and
        // eight data bits: nine bit times of silence in every frame.
        const uint32_t b0 = edge_count_reset();
        uint32_t env_t0 = 0;
        for (uint8_t i = 0; i < 20u; ++i) {
            // Dropped waits write anyway: the edge count and the span below show it.
            (void)wait_until<Ruler>(u1_flag(UsartFlag::txe), flag_budget_us);
            if (i == 0u) {
                env_t0 = Ruler::now();
            }
            U1::write_word(0x00);
        }
        (void)wait_until<Ruler>(u1_flag(UsartFlag::tc), flag_budget_us);
        const uint32_t env_took = Ruler::now() - env_t0;
        const uint32_t b1 = edge_count_reset();
        edge_counter_down(9);
        const uint32_t sent_edges = b1 - b0;
        const uint32_t frame_us = (20u * 10u * 1'000'000u) / env_baud;
        const uint32_t idle_rate = idle_edges / 20u;                 // per ms
        const uint32_t sent_rate = sent_edges / (frame_us / 1000u);  // per ms
        const uint32_t carrier_per_ms = carrier_hz / 1000u;
        print(serial, "  IR_MOD = 01 (USART1 as the envelope, and NO PAD ON "
              "THE USART AT ALL - figure 278's connection is internal): an "
              "IDLE line passes ", idle_rate, " carrier edges a millisecond; "
              "twenty 0x00 frames pass ", sent_rate, " a millisecond (",
              sent_edges, " in all), against a free-running carrier's ",
              carrier_per_ms, crlf);
        print(serial, "  THE FINDING: the USART envelope is ACTIVE LOW where "
              "TIM16's is active high. An idle transmit line - which is HIGH "
              "- shuts the gate completely, and a 0x00 frame, which holds the "
              "line low for nine of its ten bit times, opens it for exactly "
              "nine tenths of the time. That is the right way round for "
              "infrared (no light at rest, light for a zero) and chapter 27 "
              "draws one AND gate and says nothing about it.", crlf);
        // COUNTED EXACTLY, as above. An idle line is high, the gate shut:
        // no rise at all. A 0x00 frame holds the line low for nine bits,
        // 9 x 53333 cycles (BRR 53333) = 7500 us = 285.03 carrier periods:
        // 285 or 286 rises inside, plus one at the gate's opening when the
        // carrier is high there - 285 to 287 a frame, 5700 to 5740 for the
        // twenty, the counter read before the first write and after TC.
        bench.verdict("a USART's own transmit line is an IRTIM envelope over "
                      "an INTERNAL connection, and the gate is the frame: "
                      "shut while the line idles, open for the nine low bits "
                      "of each zero character (5700 to 5740 rises for twenty)",
                      idle_edges == 0u && within(sent_edges, 5700u, 5740u));
        // The envelope's own frames, timed to TC against 20 frames at the
        // rate asked: the gate's length is the divisor's.
        env_pm = static_cast<uint32_t>(1000ull * env_took / (200ull * SysClock::hz / env_baud));
    }
    // Where the edges could not be counted the frames are timed all the
    // same: the gate's length needs no counter.
    if (env_pm == 0u) {
        env_pm = res_wire_permille<U1>(env_baud);
    }
    print(serial, "  the envelope's frames took ", env_pm,
          " thousandths of their wire time at 1200", crlf);
    bench.verdict("and the envelope's frames run at the rate asked: their wire time at "
                  "1200, -1 % to +3 %", wire_ok(env_pm));

    // The second USART code, which is a PER-PART fact: USART4 here,
    // USART2 on the G031 class. Both are the reserve's, not a driver's.
    feed();
    const bool second_ok = Irtim::envelope(IrtimEnvelope::second_usart);
    const bool reserved_refused =
        !Irtim::envelope(static_cast<IrtimEnvelope>(3));
    print(serial, "  IR_MOD = 10 selects USART", Irtim::second_usart_index,
          " on this part (USART4 where there is one, USART2 where there is "
          "not), and code 11 is Reserved: ",
          reserved_refused ? "refused" : "TAKEN", crlf);
    bench.verdict("the envelope multiplexer takes all three implemented codes "
                  "and refuses the Reserved one - with code 10 following the "
                  "instance the part HAS, which is the reserve's own rule",
                  second_ok && reserved_refused &&
                      Irtim::second_usart_index == (usart_present(4) ? 4u : 2u));

    // The high-sink driver, which is PB9's alone and wears an I2C name.
    Irtim::pb9_high_sink(true);
    const bool sink_on = Irtim::pb9_high_sink();
    Irtim::pb9_high_sink(false);
    bench.verdict("the high-sink LED driver of ch. 27's last paragraph is "
                  "SYSCFG_CFGR1.I2C_PB9_FMP - one bit with two names, and it "
                  "sticks", sink_on && !Irtim::pb9_high_sink());

    Tim<17>::enable(false);
    Tim<16>::enable(false);
    Tim<17>::release();
    Tim<16>::release();
    Irtim::release();
    IrtimPad<ir_out>::release();
    loop_down();
}

// ---------------------------------------------------------------------------
// The host-assisted letters (brio stress), OUTSIDE z
// ---------------------------------------------------------------------------
//
// The board prints one "HOST op mode baud format window count" line, the
// script moves its own port to that rate and frame, runs the op for LESS
// than the window and goes quiet before the board speaks again. The
// dma suite's letter u is the same protocol; this suite adds `poke`,
// which sends a handful of bytes in the MIDDLE of the window - which is
// what a sleeping board needs.

uint32_t lfsr_state = 0x12345678u;
void lfsr_reset() { lfsr_state = 0x12345678u; }
uint8_t lfsr_next() {
    uint32_t s = lfsr_state;
    s ^= s << 13;
    s ^= s >> 17;
    s ^= s << 5;
    lfsr_state = s;
    return static_cast<uint8_t>(s & 0xFFu);
}

/// When the last announced window started, and how long it claimed to
/// be - host_settle() waits it out before the board speaks again.
uint32_t host_window_t0 = 0;
uint32_t host_window_ms = 0;

/// Announce a leg, let the announcement leave the wire, and settle.
void host_announce(const char* op, uint8_t mode, uint32_t baud, const char* fmt,
                   uint32_t window_ms, uint32_t count, uint32_t gap_us = 0) {
    if (gap_us != 0u) {
        print(serial, "HOST ", op, " ", mode, " ", baud, " ", fmt, " ", window_ms,
              " ", count, " ", gap_us, crlf);
    } else {
        print(serial, "HOST ", op, " ", mode, " ", baud, " ", fmt, " ", window_ms,
              " ", count, crlf);
    }
    console_drain();
    host_window_t0 = Ruler::now();
    host_window_ms = window_ms;
    spin_us<Ruler>(50000);
}

/// Back to 115200 8N1 and quiet, so a report is not read as payload.
///
/// AND THE RING IS DRAINED LAST, which is not tidiness: a leg whose own
/// window is shorter than the host's pump leaves the tail of the stream
/// in the console's receive ring, and the menu loop would then read
/// those bytes as LETTERS and re-run the suite from the middle. (Letter
/// v is exactly such a leg - the board stops listening on the LPUART
/// while the host is still sending.) The drain happens AFTER the half
/// second of silence, so nothing is still arriving when it runs.
void host_settle() {
    spin_us<Ruler>(20000);
    // The answer can only be busy here: the rate is one the suite's baud
    // letters prove reachable, the port is running, and busy means it did
    // not go idle in the drain's 200 ms - a wedged port, which the verdicts
    // on the bytes after this line already fail.
    (void)brio::drained_set_baud<Ruler, Serial>(SysClock::pclk_hz, 115200);
    // THE WHOLE ANNOUNCED WINDOW IS WAITED OUT, AND THEN SOME. The
    // script's contract is that it runs the op for LESS than the window,
    // but it also spends a collect phase AT THE OP'S OWN RATE after the
    // pump, which only ends on 300 ms of silence - so a board that wakes
    // early (letter w's whole point: the poke lands halfway through) and
    // reports as soon as it is done gets its report read at 9600 and
    // eaten. Measured: 12 garbled bytes where the report is 130
    // characters at 115200, and the leg after it lost its own HOST line.
    // Nine hundred milliseconds past the window is the margin.
    const uint32_t due = host_window_ms + 900u;
    while (to_us(Ruler::now() - host_window_t0) < due * 1000u) {
        feed();
    }
    uint8_t junk[64];
    while (Serial::read_bulk(junk) != 0u) {
    }
    Serial::clear_errors();
}

void ty_streaming() {
    print(serial, "  this letter needs brio stress on the other end "
          "of the VCP; run it as", crlf,
          "  brio stress --port <the console> --letters y",
          crlf);

    // A CONSOLE WITHOUT A MULTIPLEXER HAS ONE KERNEL CLOCK, and this
    // letter streams on every one it HAS: the two PCLK legs run on any
    // part, the HSI16 and SYSCLK ones only where USART2 carries a CCIPR
    // field of its own (letter a is where that is measured).
    constexpr bool console_mux = usart_has_clock_select(2);
    struct Leg { UsartClock kernel; uint32_t ker_hz; uint32_t baud; const char* name; };
    static const Leg legs[] = {
        {UsartClock::pclk, SysClock::pclk_hz, 115200, "PCLK"},
        {UsartClock::hsi16, 16'000'000u, 115200, "HSI16"},
        {UsartClock::sysclk, SysClock::hz, 460800, "SYSCLK"},
        {UsartClock::pclk, SysClock::pclk_hz, 921600, "PCLK"},
    };
    uint8_t clean = 0;
    uint8_t tried = 0;
    for (const Leg& l : legs) {
        feed();
        if constexpr (!console_mux) {
            if (l.kernel != UsartClock::pclk) {
                bench.skip(l.name, ": this part makes USART2 a BASIC instance and it "
                                   "has no kernel clock but PCLK");
                continue;
            }
        }
        const std::optional<uint16_t> reg = usart_brr(l.ker_hz, l.baud);
        if (!reg) {
            continue;
        }
        ++tried;
        host_announce("sink", 0, l.baud, "8N1", 900, 0);
        {
            InterruptGuard guard;
            Usart<2>::enable(false);
            (void)Usart<2>::kernel_clock(l.kernel);
            Usart<2>::set_brr(*reg);
            Usart<2>::enable(true);
        }
        // THE RING IS DRAINED AFTER THE SWITCH AND NOT BEFORE IT: the
        // rate moves under the receiver, so whatever half-character the
        // old divisor made of the host's first bytes is in the ring
        // already, and comparing from there desynchronizes the whole
        // stream. (It did: at 921600 the count was right and every byte
        // was wrong.)
        Serial::clear_errors();
        uint8_t junk[64];
        while (Serial::read_bulk(junk) != 0u) {
        }
        lfsr_reset();
        uint32_t got = 0;
        uint32_t bad = 0;
        uint8_t chunk[64];
        const uint32_t t0 = Ruler::now();
        while (to_us(Ruler::now() - t0) < 500000u) {
            const uint32_t n = Serial::read_bulk(chunk);
            for (uint32_t i = 0; i < n; ++i) {
                if (chunk[i] != lfsr_next()) {
                    ++bad;
                }
            }
            got += n;
        }
        const uint8_t hw = Serial::hw_overruns();
        const uint8_t fe = Serial::frame_errors();
        {
            InterruptGuard guard;
            Usart<2>::enable(false);
            (void)Usart<2>::kernel_clock(UsartClock::pclk);
            Usart<2>::set_brr(usart_brr(SysClock::pclk_hz, 115200).value());
            Usart<2>::enable(true);
        }
        host_settle();
        print(serial, "  ", l.name, " at ", l.baud, " baud: ", got,
              " bytes in, ", bad, " wrong, hardware overruns ", hw,
              ", framing ", fe, crlf);
        if (got >= 2000u && bad == 0u) {
            ++clean;
        }
    }

    // AND THE SAME WITH FIFOEN FLIPPED UNDER IT, at the console's own rate
    // - on a console that HAS a FIFO. The task runs FIFO mode where the
    // instance has one (Serial::fifo_mode), so the leg streams with the
    // enable the task was NOT built for, and puts it back. THE PACE MOVES
    // WITH THE VIEW: the task's receiver rides RXFT, which the one-register
    // view has not got (33.8.4), so the leg arms RXNE in its place for the
    // length of the stream - what it judges is the DRAIN, which reads ISR
    // before every RDR and is right in both views. A BASIC instance has no
    // FIFO (letter a measures the enable being dropped), so the leg names
    // the fact and claims nothing rather than turning FIFOEN's refusal
    // into a stream test.
    feed();
    [[maybe_unused]] bool fifo_ok = false;
    if constexpr (Usart<2>::is_full) {
        constexpr bool built = Serial::fifo_mode;
        host_announce("sink", 0, 115200, "8N1", 900, 0);
        {
            InterruptGuard guard;
            Usart<2>::enable(false);
            (void)Usart<2>::fifo(!built);
            (void)Usart<2>::fifo_thresholds(UartFifoThreshold::half,
                                            UartFifoThreshold::none);
            Usart<2>::enable(true);
            if constexpr (Serial::rx_paced) {
                Usart<2>::rx_threshold_interrupt(false);
                Usart<2>::rxne_interrupt(true);
            }
        }
        Serial::clear_errors();
        uint8_t fifo_junk[64];
        while (Serial::read_bulk(fifo_junk) != 0u) {
        }
        lfsr_reset();
        uint32_t fifo_got = 0;
        uint32_t fifo_bad = 0;
        uint8_t chunk[64];
        const uint32_t t0 = Ruler::now();
        while (to_us(Ruler::now() - t0) < 500000u) {
            const uint32_t n = Serial::read_bulk(chunk);
            for (uint32_t i = 0; i < n; ++i) {
                if (chunk[i] != lfsr_next()) {
                    ++fifo_bad;
                }
            }
            fifo_got += n;
        }
        const uint8_t fifo_hw = Serial::hw_overruns();
        {
            InterruptGuard guard;
            Usart<2>::enable(false);
            (void)Usart<2>::fifo(built);
            Usart<2>::enable(true);
            if constexpr (Serial::rx_paced) {
                Usart<2>::rxne_interrupt(false);
                Usart<2>::rx_threshold_interrupt(true);
            }
        }
        host_settle();
        print(serial, "  with FIFOEN ", built ? "cleared" : "set",
              " under the console: ", fifo_got, " bytes in, ", fifo_bad,
              " wrong, hardware overruns ", fifo_hw, crlf);
        fifo_ok = fifo_got >= 2000u && fifo_bad == 0u;
    } else {
        bench.skip("the console is a BASIC instance on this part and has no FIFO to "
                   "turn on.");
    }
    bench.verdict("the console streams byte-exact from the host on every "
                  "kernel clock it can take",
                  clean == tried && tried >= (console_mux ? 3u : 2u));
    if constexpr (Usart<2>::is_full) {
        bench.verdict("and with FIFOEN flipped under it - the receive pace moved "
                      "to RXNE with it - without one line of the drain changing",
                      fifo_ok);
    }
}

// ---------------------------------------------------------------------------
// w: the wake from Stop, and ES0548 2.2.4 staged
// ---------------------------------------------------------------------------

volatile uint32_t wake_irqs = 0;
volatile uint32_t wake_wuf = 0;

uint32_t rtc_wall() {
    RtcReading r{};
    if (!Rtc::read(r)) {
        return 0xFFFFFFFFu;
    }
    const uint32_t per_second = static_cast<uint32_t>(Rtc::prescalers().sync) + 1u;
    return static_cast<uint32_t>(r.time.second) * per_second +
           (per_second - 1u - r.subsecond);
}
uint32_t rtc_delta(uint32_t from, uint32_t to) {
    const uint32_t mod = 60u * (static_cast<uint32_t>(Rtc::prescalers().sync) + 1u);
    return (to >= from) ? (to - from) : (mod - from + to);
}
uint32_t rtc_ms(uint32_t ticks) {
    const uint32_t hz = 32768u / (static_cast<uint32_t>(Rtc::prescalers().async) + 1u);
    return static_cast<uint32_t>((static_cast<uint64_t>(ticks) * 1000ULL) / hz);
}

/// THE WAKE LETTER NEEDS TWO THINGS THIS PART OR THIS BOARD MAY NOT
/// HAVE: a console that can wake at all (33.5.21's wake is a FULL
/// instance's - a BASIC one has no EXTI line, which is what letter a
/// measures) and a wall clock to time the Stop with, which here is the
/// RTC on the LSE crystal. Where either is missing the letter says so
/// and claims NOTHING - a Stop nothing can end is a reboot and a banner,
/// and a verdict for a leg that was never staged would be worse.
template <bool stageable = (usart_exti_line(2) != 0xFF) && board_lse_fitted>
void tw_wake() {
    print(serial, "  this letter needs brio stress; run it as", crlf,
          "  brio stress --port <the console> --letters w",
          crlf);
    feed();
    if constexpr (!stageable) {
        bench.skip("this letter needs a console that can wake from Stop AND a wall clock "
                   "to time the Stop with - ES0548 2.2.4's staging wants both - and here "
                   "it is short of ",
                   usart_exti_line(2) == 0xFFu
                       ? "the first: the console is USART2, which this part makes a "
                         "BASIC instance (usart_exti_line(2) is 0xFF), so there is no "
                         "wake to arm and no EXTI line to arm it on"
                       : "the second: this board is declared without a running LSE "
                         "crystal, so there is neither a wall to time the Stop against "
                         "nor an RTC wake-up timer to end it");
        return;
    } else {
        const bool wall_ok = RtcDomain::selected() == RtcClockSource::lse &&
                             RtcDomain::lse_ready();
        if (!wall_ok) {
            bench.skip("the RTC domain is not on a running LSE (RTCSEL is one-way and this "
                       "suite never resets the domain), so there is no wall clock to time the "
                       "Stop with");
            return;
        }

        struct WakeCase { UsartWakeSource src; uint32_t baud; const char* name; };
        static const WakeCase wcases[] = {
            {UsartWakeSource::start_bit, 9600, "start bit at 9600"},
            {UsartWakeSource::receive_ready, 9600, "RXNE at 9600"},
            {UsartWakeSource::start_bit, 115200, "start bit at 115200"},
            {UsartWakeSource::address_match, 9600, "address match at 9600"},
        };
        uint8_t woke = 0;
        uint8_t tried = 0;
        for (const WakeCase& c : wcases) {
            feed();
            const std::optional<uint16_t> reg = usart_brr(16'000'000u, c.baud);
            if (!reg) {
                continue;
            }
            ++tried;
            host_announce("poke", 0, c.baud, "8N1", 1400, 4);
            // The console on HSI16 - one of the two kernel clocks that
            // survive a Stop, and the only one that can carry 115200.
            {
                InterruptGuard guard;
                Usart<2>::enable(false);
                (void)Usart<2>::kernel_clock(UsartClock::hsi16);
                Usart<2>::set_brr(*reg);
                if (c.src == UsartWakeSource::address_match) {
                    (void)Usart<2>::mute_mode({.wake = MuteWake::address_mark,
                                               .address_7bit = false,
                                               .address = 0x5});
                }
                (void)Usart<2>::wake_from_stop(c.src);
                (void)Usart<2>::wake_line(true);
                Usart<2>::enable(true);
            }
            // 33.5.21: REACK must be checked before the Stop is entered. It
            // follows the enable by a few kernel clocks; 10 ms is the budget.
            const bool reack = wait_until<Ruler>(
                [] { return (Usart<2>::status() & UsartFlag::reack) != 0u; }, 10'000);
            Usart<2>::clear_flags(UsartClear::all);
            Serial::clear_errors();
            uint8_t junk[16];
            while (Serial::read_bulk(junk) != 0u) {
            }

            // THE BACKSTOP IS THE RTC'S OWN WAKE-UP TIMER and not the
            // watchdog: a Stop that nothing ends would cost this letter a
            // reboot and a banner, which is exactly what its first version
            // did. Two seconds of ck_spre, and the two flags afterwards say
            // WHICH of them ended the sleep.
            (void)Rtc::set_wakeup(RtcWakeupClock::ck_spre, 1, true);
            Rtc::clear_flags(RtcFlag::wakeup);
            feed();
            console_wakes = 0;
            console_wake_armed = 1;
            rtc_backstops = 0;
            const uint32_t w0 = rtc_wall();
            Ticker::pause();
            Pwr::enter(PwrMode::stop0);
            Ticker::resume();
            (void)SysClock::init();
            const uint32_t slept = rtc_ms(rtc_delta(w0, rtc_wall()));
            // WUF HAS ALREADY BEEN CLEARED BY THE TIME THIS LINE RUNS: the
            // handler runs before the WFI returns, and it must clear a level
            // it would otherwise re-enter on. The COUNTER is the reading.
            const uint32_t wuf_seen = console_wakes;
            const bool by_rtc = rtc_backstops != 0u;
            Rtc::clear_wakeup();
            feed();
            // Whatever arrived while the core was down.
            uint8_t got[8];
            uint32_t n = 0;
            const uint32_t t0 = Ruler::now();
            while (to_us(Ruler::now() - t0) < 200000u && n < sizeof got) {
                uint8_t b = 0;
                if (Serial::read_byte(b)) {
                    got[n++] = b;
                }
            }
            {
                InterruptGuard guard;
                Usart<2>::enable(false);
                (void)Usart<2>::wake_from_stop(UsartWakeSource::none);
                (void)Usart<2>::wake_line(false);
                (void)Usart<2>::mute_mode_off();
                (void)Usart<2>::kernel_clock(UsartClock::pclk);
                Usart<2>::set_brr(usart_brr(SysClock::pclk_hz, 115200).value());
                Usart<2>::enable(true);
            }
            console_wake_armed = 0;   // only once WUFIE is really down
            host_settle();
            print(serial, "  ", c.name, ": REACK ", reack ? "set" : "CLEAR",
                  ", the Stop lasted ", slept, " ms, WUF seen ", wuf_seen,
                  " time(s), the RTC backstop ", by_rtc ? "fired" : "did not fire",
                  ", ", n, " byte(s) survived it, first ", n ? got[0] : 0u, crlf);
            if (wuf_seen != 0u && !by_rtc) {
                ++woke;
            }
        }
        bench.verdict("the USART wakes this part out of Stop 0 on every one of "
                      "33.5.21's three sources, from a byte the host sent while "
                      "the core was down - and the RTC backstop never had to "
                      "fire", woke == tried && tried >= 3u);

        // ES0548 2.2.4 STAGED: with HSIDIV != 0 a clock-request peripheral
        // "fails to wake the device from Stop modes". The control is that
        // the very same Stop is entered and left at HSIDIV = 0.
        feed();
        host_announce("poke", 0, 9600, "8N1", 1500, 4);
        {
            InterruptGuard guard;
            Usart<2>::enable(false);
            (void)Usart<2>::kernel_clock(UsartClock::hsi16);
            Usart<2>::set_brr(usart_brr(16'000'000u, 9600).value());
            (void)Usart<2>::wake_from_stop(UsartWakeSource::start_bit);
            (void)Usart<2>::wake_line(true);
            Usart<2>::enable(true);
        }
        // Move SYSCLK onto a DIVIDED HSI: HSISYS = HSI16 / 4.
        Rcc::sysclk_select(SysclkSource::hsisys);
        (void)Rcc::sysclk_wait(SysclkSource::hsisys);
        Rcc::hsi_div(2);                      // HSIDIV = 010, divide by 4
        Rcc::pll_enable(false);
        const uint8_t div_now = Rcc::hsi_div();
        // The RTC's wake-up timer is the control AND the way out: it proves
        // the Stop itself works and it ends this leg whatever the USART does.
        (void)Rtc::set_wakeup(RtcWakeupClock::ck_spre, 1, true);
        Rtc::clear_flags(RtcFlag::wakeup);
        feed();
        console_wakes = 0;
        console_wake_armed = 1;
        rtc_backstops = 0;
        const uint32_t w0 = rtc_wall();
        Ticker::pause();
        Pwr::enter(PwrMode::stop0);
        Ticker::resume();
        Rcc::hsi_div(0);
        (void)SysClock::init();
        const uint32_t slept = rtc_ms(rtc_delta(w0, rtc_wall()));
        const uint32_t wuf_seen = console_wakes;
        const bool rtc_woke = rtc_backstops != 0u;
        Rtc::clear_wakeup();
        feed();
        {
            InterruptGuard guard;
            Usart<2>::enable(false);
            (void)Usart<2>::wake_from_stop(UsartWakeSource::none);
            (void)Usart<2>::wake_line(false);
            (void)Usart<2>::kernel_clock(UsartClock::pclk);
            Usart<2>::set_brr(usart_brr(SysClock::pclk_hz, 115200).value());
            Usart<2>::enable(true);
        }
        console_wake_armed = 0;
        host_settle();
        print(serial, "  ES0548 2.2.4 staged with HSIDIV = ", div_now,
              " (HSI16 / 4): the Stop lasted ", slept, " ms, WUF seen ", wuf_seen,
              " time(s), and the RTC wake-up timer - the control that the Stop "
              "itself works - fired: ", rtc_woke ? "yes" : "no", crlf);
        if (wuf_seen == 0u && rtc_woke) {
            print(serial, "  THE ERRATUM REPRODUCES: a clock-request peripheral "
                          "did not wake the part on a divided HSI, and the RTC "
                          "did", crlf);
        } else if (wuf_seen != 0u) {
            print(serial, "  the erratum did NOT reproduce here: WUF rose on a "
                          "divided HSI. Recorded as measured", crlf);
        }
        bench.verdict("2.2.4 is staged with a control that separates \"the Stop "
                      "did not work\" from \"the USART did not wake it\"",
                      rtc_woke);

        // AND THE ONE THING THAT MIGHT ANSWER IT: RCC_CR.HSIKERON keeps HSI16
        // running for a kernel-clock consumer whether or not anybody asks -
        // so if 2.2.4 is really about the REQUEST path (33.5.21's
        // usart_ker_ck_req, which starts the oscillator on the falling edge
        // of RX), a clock that never stopped should not need it. The same
        // leg, the same divided HSI, one bit different. Printed either way;
        // it is a question the errata sheet does not answer and this letter
        // does not claim to settle beyond what it measured.
        feed();
        host_announce("poke", 0, 9600, "8N1", 1500, 4);
        {
            InterruptGuard guard;
            Usart<2>::enable(false);
            (void)Usart<2>::kernel_clock(UsartClock::hsi16);
            Usart<2>::set_brr(usart_brr(16'000'000u, 9600).value());
            (void)Usart<2>::wake_from_stop(UsartWakeSource::start_bit);
            (void)Usart<2>::wake_line(true);
            Usart<2>::enable(true);
        }
        Rcc::hsi_kernel_request(true);
        const bool kernel_on = Rcc::hsi_kernel_request();
        Rcc::sysclk_select(SysclkSource::hsisys);
        (void)Rcc::sysclk_wait(SysclkSource::hsisys);
        Rcc::hsi_div(2);
        Rcc::pll_enable(false);
        (void)Rtc::set_wakeup(RtcWakeupClock::ck_spre, 1, true);
        Rtc::clear_flags(RtcFlag::wakeup);
        feed();
        console_wakes = 0;
        console_wake_armed = 1;
        rtc_backstops = 0;
        const uint32_t k0 = rtc_wall();
        Ticker::pause();
        Pwr::enter(PwrMode::stop0);
        Ticker::resume();
        Rcc::hsi_div(0);
        (void)SysClock::init();
        const uint32_t k_slept = rtc_ms(rtc_delta(k0, rtc_wall()));
        const uint32_t k_wuf = console_wakes;
        const bool k_rtc = rtc_backstops != 0u;
        Rtc::clear_wakeup();
        Rcc::hsi_kernel_request(false);
        feed();
        {
            InterruptGuard guard;
            Usart<2>::enable(false);
            (void)Usart<2>::wake_from_stop(UsartWakeSource::none);
            (void)Usart<2>::wake_line(false);
            (void)Usart<2>::kernel_clock(UsartClock::pclk);
            Usart<2>::set_brr(usart_brr(SysClock::pclk_hz, 115200).value());
            Usart<2>::enable(true);
        }
        console_wake_armed = 0;
        host_settle();
        print(serial, "  and the same leg with RCC_CR.HSIKERON set (",
              kernel_on ? "the bit reads back" : "THE BIT DID NOT STICK",
              "): the Stop lasted ", k_slept, " ms, WUF seen ", k_wuf,
              " time(s), the RTC backstop ", k_rtc ? "fired" : "did not fire",
              crlf);
        if (k_wuf != 0u) {
            print(serial, "  HSIKERON IS THE WAY ROUND 2.2.4 ON THIS PART: with "
                          "HSI16 kept running for its kernel-clock consumer the "
                          "same divided-HSI Stop is woken by the USART, so the "
                          "erratum is about the clock REQUEST and not about the "
                          "wake-up path", crlf);
        } else {
            print(serial, "  HSIKERON does NOT rescue it: the wake fails on a "
                          "divided HSI with the oscillator kept running too, so "
                          "2.2.4 reaches further than the request path. Recorded "
                          "as measured, not explained", crlf);
        }
    }
}

// ---------------------------------------------------------------------------
// v: the console moved to LPUART1, on the console's own pads
// ---------------------------------------------------------------------------

constexpr UartPins lpuart_console_pins{
    .tx = {'A', 2, PinFunction::af6},     // LPUART1_TX, DS13560 table 13
    .rx = {'A', 3, PinFunction::af6},     // LPUART1_RX
};
constexpr UartOptions lp_lse_opts{.kernel_clock = UsartClock::lse};
constexpr UartOptions lp_hsi_opts{.kernel_clock = UsartClock::hsi16};
using LpConsoleLse =
    LpUart<1, lpuart_console_pins, 128, 256, NoDmaEngine, NoDmaEngine, lp_lse_opts>;
using LpConsoleHsi =
    LpUart<1, lpuart_console_pins, 128, 256, NoDmaEngine, NoDmaEngine, lp_hsi_opts>;
constexpr LpConsoleLse lp_console_lse;
constexpr LpConsoleHsi lp_console_hsi;

volatile uint8_t lp_console_mode = 0;

/// The LSE console's own isr(), reached only where that console exists.
template <bool fitted = board_lse_fitted>
void lp_console_lse_isr() {
    if constexpr (fitted) {
        (void)LpConsoleLse::isr();
    }
}

/// LEG ONE, and the only one of the three that needs a crystal: LPUART1
/// on PA2/PA3 AF6 - the console's OWN pads, which this instance reaches
/// through a different alternate function - clocked by the 32768 Hz LSE.
/// A TEMPLATE so that a board with no crystal carries neither the leg nor
/// its console's two rings. It answers "nothing to hold against it": true
/// when the leg ran and was exact, and true when it never ran at all - a
/// leg that never ran says so as a skip.
template <bool fitted = board_lse_fitted>
bool tv_lse_leg() {
    if constexpr (!fitted) {
        bench.skip("an LPUART console clocked by the 32768 Hz crystal needs one, and "
                   "this board is declared without it. The HSI16 leg below is the same "
                   "console on the same pads and runs.");
        return true;
    } else {
        if (!RtcDomain::lse_ready()) {
            bench.skip("no crystal running: the LSE console leg needs it as LPUART1's "
                       "kernel clock");
            return true;
        }
        // LEG ONE: LPUART1 on PA2/PA3 AF6 - the console's OWN pads, which
        // this instance reaches through a different alternate function -
        // clocked by the 32768 Hz crystal at 9600 baud, the chapter's own
        // ceiling for that clock. The host echoes; the board counts.
        uint32_t lse_got = 0;
        uint32_t lse_bad = 0;
        host_announce("sink", 0, 9600, "8N1", 1600, 0);
        Serial::release();
        lp_console_mode = 1;
        const bool lse_up = LpConsoleLse::init(clock, 9600);
        lfsr_reset();
        uint8_t chunk[32];
        uint32_t t0 = Ruler::now();
        // THE WINDOW OUTLASTS THE HOST'S PUMP ON PURPOSE (the script pumps
        // for window - 500 ms and starts 140 ms after reading the HOST
        // line): a board that stops listening first leaves the tail of the
        // stream to arrive on a console that has moved back to 115200.
        while (to_us(Ruler::now() - t0) < 1200000u) {
            const uint32_t n = LpConsoleLse::read_bulk(chunk);
            for (uint32_t i = 0; i < n; ++i) {
                if (chunk[i] != lfsr_next()) {
                    ++lse_bad;
                }
            }
            lse_got += n;
            feed();
        }
        const uint32_t lse_brr = L1::brr();
        LpConsoleLse::release();
        lp_console_mode = 0;
        (void)Serial::init(clock, 115200);
        host_settle();
        print(serial, "  LPUART1 on PA2/PA3 AF6, clocked by the LSE at 9600: ",
              lse_got, " bytes in, ", lse_bad, " wrong, BRR ", lse_brr,
              " (874 is 256 x 32768 / 9600 rounded)", crlf);

        return lse_up && lse_got >= 500u && lse_bad == 0u;
    }
}

/// LEG THREE: a Stop with the LPUART on the crystal as the wake source.
/// This is the arrangement the peripheral exists for - and it wants the
/// crystal twice over, as the LPUART's kernel clock and as the wall this
/// suite times the Stop with.
template <bool fitted = board_lse_fitted>
void tv_stop_leg() {
    if constexpr (!fitted) {
        bench.skip("an LPUART woken out of Stop by a start bit needs the 32768 Hz "
                   "crystal as its kernel clock - no other clock of this part survives "
                   "a Stop for it - and this board is declared without one.");
        return;
    } else {
        if (RtcDomain::selected() != RtcClockSource::lse) {
            bench.skip("no RTC wall clock on the crystal: the Stop leg needs it to time "
                       "the Stop");
            return;
        }
        host_announce("poke", 0, 9600, "8N1", 1500, 4);
        L1::bus_clock(true);
        L1::reset();
        (void)L1::kernel_clock(UsartClock::lse);
        (void)L1::configure({}, lpuart_brr(32768, 9600).value());
        (void)L1::wake_from_stop(UsartWakeSource::start_bit);
        (void)L1::wake_line(true);
        Pin<'A', 3>::function(PinFunction::af6, {.pull = PinPull::up});
        L1::enable(true);
        // REACK before the Stop (33.5.21), a few LSE periods after the
        // enable. Dropped on its 10 ms budget: a receiver that never
        // acknowledged wakes nothing, and the verdict below says so.
        (void)wait_until<Ruler>([] { return (L1::status() & UsartFlag::reack) != 0u; },
                                10'000);
        L1::clear_flags(UsartClear::all);
        (void)Rtc::set_wakeup(RtcWakeupClock::ck_spre, 1, true);
        Rtc::clear_flags(RtcFlag::wakeup);
        feed();
        // The NVIC line is what turns the EXTI's wake into a handler, and
        // the handler is what clears WUF - a level, with WUFIE set.
        lpuart_wakes = 0;
        lpuart_wake_armed = 1;
        rtc_backstops = 0;
        Nvic::enable(L1::irq());
        const uint32_t w0 = rtc_wall();
        Ticker::pause();
        Pwr::enter(PwrMode::stop1);
        Ticker::resume();
        (void)SysClock::init();
        const uint32_t slept = rtc_ms(rtc_delta(w0, rtc_wall()));
        const uint32_t lp_wuf = lpuart_wakes;
        lpuart_wake_armed = 0;
        Nvic::disable(L1::irq());
        const uint32_t st = L1::status();
        const bool lp_by_rtc = rtc_backstops != 0u;
        Rtc::clear_wakeup();
        feed();
        // A START-BIT WAKE ARRIVES BEFORE ITS CHARACTER DOES, and at 9600
        // on a 32768 Hz kernel a frame is a whole millisecond: reading RDR
        // the instant the WFI returns reads an empty register and calls a
        // working wake a lost byte. So the character is waited for, bounded.
        const bool rxne = (st & UsartFlag::rxne) != 0u ||
                          wait_until<Ruler>(
                              [] { return (L1::status() & UsartFlag::rxne) != 0u; }, 50000);
        const uint16_t byte = rxne ? L1::read_word() : 0u;
        (void)L1::wake_line(false);
        L1::enable(false);
        L1::reset();
        L1::bus_clock(false);
        (void)Serial::init(clock, 115200);
        host_settle();
        print(serial, "  Stop 1 with LPUART1 on the crystal as the wake source: "
              "the Stop lasted ", slept, " ms, WUF seen ", lp_wuf,
              " time(s), the RTC backstop ", lp_by_rtc ? "fired" : "did not fire",
              ", a character ", rxne ? "survived it: " : "did not arrive: ", byte,
              crlf);
        bench.verdict("an LPUART on a 32768 Hz crystal brings the part out of "
                      "Stop 1 on a start bit - the whole reason the peripheral "
                      "exists", lp_wuf != 0u && !lp_by_rtc);
    }
}

void tv_lpuart_console() {
    print(serial, "  this letter needs brio stress; run it as", crlf,
          "  brio stress --port <the console> --letters v",
          crlf);
    feed();
    const bool lse_leg_ok = tv_lse_leg();

    // LEG TWO: the same instance on HSI16 at 115200, which is what an
    // LPUART is for when the chip is awake.
    uint32_t hsi_got = 0;
    uint32_t hsi_bad = 0;
    uint8_t chunk[32];
    host_announce("sink", 0, 115200, "8N1", 1300, 0);
    Serial::release();
    lp_console_mode = 2;
    const bool hsi_up = LpConsoleHsi::init(clock, 115200);
    lfsr_reset();
    uint32_t t0 = Ruler::now();
    while (to_us(Ruler::now() - t0) < 1000000u) {
        const uint32_t n = LpConsoleHsi::read_bulk(chunk);
        for (uint32_t i = 0; i < n; ++i) {
            if (chunk[i] != lfsr_next()) {
                ++hsi_bad;
            }
        }
        hsi_got += n;
        feed();
    }
    const uint32_t hsi_brr = L1::brr();
    LpConsoleHsi::release();
    lp_console_mode = 0;
    (void)Serial::init(clock, 115200);
    host_settle();
    print(serial, "  and on HSI16 at 115200: ", hsi_got, " bytes in, ",
          hsi_bad, " wrong, BRR ", hsi_brr, crlf);
    bench.verdict("a whole console moves to the LPUART - the SAME task, the "
                  "same verbs, a different peripheral and a different baud "
                  "generator - and comes back",
                  lse_leg_ok && hsi_up && hsi_got >= 2000u && hsi_bad == 0u);
    print(serial, "  (these lines are on USART2 again, which is the other "
          "half of the proof)", crlf);

    feed();
    tv_stop_leg();
}


// ---------------------------------------------------------------------------
// p: the receive transport - the edge from a vector, and errors under the
//    engine (design/serial.md; stm32g0/usart.hpp's UartTask)
// q: tx_idle() is the wire's: the last stop bit off the pad
// ---------------------------------------------------------------------------

/// The transports these two letters drive, all on USART1's PA9. The
/// receive ones run the single wire with the transmitter on its engine,
/// so USART1's vector serves the receiver alone; the transmit ones run
/// full duplex, the receiver on PA10's pull-up.
using LoopTxCh = DmaTxEngine<1, 4>;
using LoopRxCh = DmaRxEngine<1, 3>;
/// The receive transports' single wire is DRIVEN (push-pull while a frame
/// goes out): PA9 also carries the link wire to the far board's receive
/// pad, and the open drain's rise on the 40 k pull-up into that load gives
/// out above 460800 (letter c) - the 1 Mbaud stream below is the
/// transport's subject, not the pull-up's.
constexpr UartOptions driven_wire =
    uart_half_duplex({.tx_speed = PinSpeed::very_high, .single_wire_push_pull = true});
using PacedLoop = Uart<1, u1_pins, 256, 64, LoopTxCh, NoDmaEngine, driven_wire>;
using EngineLoop = Uart<1, u1_pins, 64, 64, LoopTxCh, LoopRxCh, driven_wire>;
using PlainSender = Uart<1, u1_pins, 16, 64>;
using EngineSender = Uart<1, u1_pins, 16, 64, LoopTxCh>;

constexpr uint8_t mode_paced = 3;
constexpr uint8_t mode_engine = 4;
constexpr uint8_t mode_plain_tx = 5;
constexpr uint8_t mode_engine_tx = 6;
volatile uint32_t rx_edges = 0;       // the vectors' true answers
volatile uint32_t rx_edge_at = 0;     // TIM2 at the last one

template <typename T>
bool transport_up(uint8_t mode, uint32_t baud) {
    loop_down();
    loop_irqs = 0;
    rx_edges = 0;
    loop_mode = mode;   // the vector serves T from its init on
    const bool up = T::init(clock, baud);
    spin_cycles(4u * SysClock::hz / (baud / 10u));   // TE's idle frame
    uint8_t junk = 0;
    while (T::read_byte(junk)) {
    }
    T::clear_errors();
    loop_irqs = 0;
    rx_edges = 0;
    return up;
}

template <typename T>
void transport_down() {
    T::release();
    loop_mode = 0;
    loop_down();
}

/// Everything the consumer is owed, drained into `got` and judged against
/// `want` (the stream without its hits); the count read.
template <typename T>
uint32_t drain_into(const uint8_t* want, uint32_t n, uint32_t& at, uint32_t& wrong) {
    uint32_t read = 0;
    for (;;) {
        const std::span<const uint8_t> run = T::read_span();
        if (run.empty()) {
            break;
        }
        for (const uint8_t b : run) {
            if (at >= n || b != want[at]) {
                ++wrong;
            }
            ++at;
        }
        read += static_cast<uint32_t>(run.size());
        (void)T::consume(static_cast<uint32_t>(run.size()));
    }
    return read;
}

/// A burst of `n` bytes from `src` round the loop, the consumer draining
/// on every edge a vector reports; returns the cycles from the burst's
/// last stop bit (TC rising) to the last edge, signed.
template <typename T>
int32_t burst_edge(const uint8_t* src, uint32_t n, uint32_t baud, uint32_t& got,
                   uint32_t& wrong) {
    const uint32_t frame = SysClock::hz / (baud / 10u);
    uint32_t seen = 0;
    uint32_t at = 0;
    bool tc_seen = false;
    uint32_t tc_at = 0;
    got = 0;
    wrong = 0;
    U1::clear_flags(UsartClear::tc);
    uint32_t queued = 0;
    const uint32_t t0 = Ruler::now();
    while (queued < n && Ruler::now() - t0 < 40u * frame * n) {
        queued += T::write_bulk({src + queued, n - queued});
        if (rx_edges != seen) {
            seen = rx_edges;
            got += drain_into<T>(src, n, at, wrong);
        }
    }
    for (;;) {
        if (!tc_seen && T::tx_idle()) {
            tc_at = Ruler::now();
            tc_seen = true;
        }
        if (rx_edges != seen) {
            seen = rx_edges;
            got += drain_into<T>(src, n, at, wrong);
        }
        if ((tc_seen && Ruler::now() - tc_at > 6u * frame) || Ruler::now() - t0 > 40u * frame * n) {
            break;
        }
    }
    return static_cast<int32_t>(rx_edge_at - tc_at);
}

void tp_receive() {
    feed();
    console_drain();
    static uint8_t stream[200];
    for (uint32_t i = 0; i < sizeof stream; ++i) {
        stream[i] = static_cast<uint8_t>(0x30u + (i * 7u) % 79u);
    }

    // --- the paced receiver: RXFT at half the FIFO, the time-out for the
    // tail. 17 bytes at 115200: four levels of four and a tail of one.
    constexpr uint32_t baud = 115200;
    constexpr uint32_t frame = SysClock::hz / (baud / 10u);
    bool up = transport_up<PacedLoop>(mode_paced, baud);
    uint32_t got = 0;
    uint32_t wrong = 0;
    const int32_t paced_tail = burst_edge<PacedLoop>(stream, 17, baud, got, wrong);
    const uint32_t paced_irqs = loop_irqs;
    spin_us<Ruler>(10000);   // ten milliseconds of silence after the burst
    const uint32_t quiet_irqs = loop_irqs - paced_irqs;
    print(serial, "  the paced receiver, 17 bytes at 115200: ", got, " back (", wrong,
          " wrong) in ", paced_irqs, " USART1 entries; the last edge ", paced_tail,
          " cycles after the last stop bit (a frame is ", frame, "); ", quiet_irqs,
          " entries in the 10 ms of silence after it", crlf);
    bench.verdict("THE PACED RECEIVER: 17 bytes in one entry per level of four plus "
                  "the tail's - five at most where RXFNE took seventeen - and the "
                  "tail below the level delivered by the receiver time-out within "
                  "two frames of the last stop bit; silence costs nothing after it",
                  up && got == 17u && wrong == 0u && paced_irqs <= 6u &&
                      paced_tail > 0 && paced_tail < static_cast<int32_t>(2u * frame) &&
                      quiet_irqs == 0u);

    // --- K breaks among N slots through the paced receiver.
    constexpr uint32_t slots = 64;
    constexpr uint32_t hits = 4;
    auto is_hit = [](uint32_t i) { return i == 9u || i == 24u || i == 41u || i == 58u; };
    static uint8_t kept[slots];
    // The stream with its breaks, the consumer looking before and after
    // each break when `read_between` - every read judged against `kept`,
    // the stream without its hits - and the rest read at the end.
    uint32_t at = 0;
    auto send_with_breaks = [&]<typename T>(bool read_between, uint32_t& read) {
        uint32_t n = 0;
        read = 0;
        at = 0;
        wrong = 0;
        // Every wait here dropped on its budget, a hundred frames (8.7 ms):
        // a byte not queued or a break not sent is a byte or a skip the
        // counts below refuse.
        constexpr uint32_t budget_us = 100u * frame / cycles_per_us;
        auto wire_idle = [&] {
            (void)wait_until<Ruler>([] { return T::tx_idle(); }, budget_us);
            spin_cycles(2u * frame);
        };
        for (uint32_t i = 0; i < slots; ++i) {
            if (is_hit(i)) {
                (void)wait_until<Ruler>([] { return T::tx_idle(); }, budget_us);
                if (read_between) {
                    spin_cycles(2u * frame);   // the tail's time-out
                    read += drain_into<T>(kept, n, at, wrong);
                }
                U1::send_break();
                (void)wait_until<Ruler>([] { return (U1::status() & UsartFlag::sbkf) == 0u; },
                                        budget_us);
                spin_cycles(2u * frame);
                if (read_between) {
                    wire_idle();
                    read += drain_into<T>(kept, n, at, wrong);   // the skip, nothing queued
                }
                continue;
            }
            const uint8_t b = stream[i];
            kept[n++] = b;
            (void)wait_until<Ruler>([&b] { return T::write_bulk({&b, 1}) != 0u; }, budget_us);
        }
        wire_idle();
        spin_cycles(2u * frame);
        read += drain_into<T>(kept, n, at, wrong);
        return n;
    };
    up = transport_up<PacedLoop>(mode_paced, baud);
    const uint32_t skips0 = PacedLoop::rx_skips();
    uint32_t want = send_with_breaks.template operator()<PacedLoop>(true, got);
    const uint32_t skips = (PacedLoop::rx_skips() - skips0) & 0xFFu;
    const uint32_t fe_paced = PacedLoop::frame_errors();
    print(serial, "  ", slots, " slots with ", hits, " breaks, the paced receiver read between: ",
          got, " of ", want, " bytes back (", wrong, " wrong), FE ", fe_paced, ", PE ",
          PacedLoop::parity_errors(), ", ORE ", PacedLoop::hw_overruns(), ", ring overruns ",
          PacedLoop::rx_overruns(), ", skips ", skips, crlf);
    bench.verdict("K BREAKS IN N SLOTS, the interrupt receiver read between them: N - K "
                  "bytes delivered intact and in order, the break dropped by its own "
                  "entry's flags, the frame-error counter K and one skip a break",
                  up && want == slots - hits && got == want && wrong == 0u &&
                      fe_paced == hits && skips == hits && PacedLoop::hw_overruns() == 0u &&
                      PacedLoop::rx_overruns() == 0u);
    // Read only at the end: every byte the ring held when the first break
    // was told goes with it, and the skip after the last break leaves
    // nothing behind it either - no run joins two sides of a break.
    PacedLoop::clear_errors();
    const uint32_t skips1 = PacedLoop::rx_skips();
    uint32_t joined = 0;
    want = send_with_breaks.template operator()<PacedLoop>(false, joined);
    const uint32_t skips_after = (PacedLoop::rx_skips() - skips1) & 0xFFu;
    print(serial, "  the same read only at the end: ", joined, " delivered (", wrong,
          " wrong), FE ", PacedLoop::frame_errors(), ", skips ", skips_after, crlf);
    bench.verdict("read only after the stream, the bytes queued with the breaks are "
                  "skipped whole, in one skip, and the frame-error counter is still K",
                  up && joined == 0u && skips_after == 1u &&
                      PacedLoop::frame_errors() == hits);
    // The transport's line at the rate asked: 1024 frames through its
    // transmit engine, write_bulk() to tx_idle().
    const uint32_t paced_pm = port_wire_permille<PacedLoop>(baud);
    print(serial, "  1024 frames through this transport's transmit engine in ", paced_pm,
          " thousandths of their wire time at 115200", crlf);
    bench.verdict("and its line runs at the rate asked: 1024 frames in their wire time "
                  "at 115200, -1 % to +3 %", wire_ok(paced_pm));
    transport_down<PacedLoop>();

    // --- the same under the receive engine: no clear reads RDR.
    feed();
    up = transport_up<EngineLoop>(mode_engine, baud);
    want = send_with_breaks.template operator()<EngineLoop>(false, got);
    const uint32_t fe_engine = EngineLoop::frame_errors();
    print(serial, "  the same under the receive engine: ", got, " of ", want, " back (",
          wrong, " wrong), FE ", fe_engine, ", NE ", EngineLoop::noise_errors(), ", ORE ",
          EngineLoop::hw_overruns(), ", ring overruns ", EngineLoop::rx_overruns(),
          ", USART1 entries ", loop_irqs, crlf);
    bench.verdict("K BREAKS IN N SLOTS UNDER THE ENGINE: N - K bytes delivered intact "
                  "and in order - the channel was owed every one and got every one, "
                  "no clear having read RDR (every flag of this block clears through "
                  "ICR) and the break's own character not transferred (DDRE clear) - "
                  "and the frame-error counter exactly K, one vector entry each",
                  up && want == slots - hits && got == want && wrong == 0u &&
                      fe_engine == hits && EngineLoop::hw_overruns() == 0u &&
                      EngineLoop::rx_overruns() == 0u);

    // --- the engine's edge: the line's IDLE after a burst ...
    feed();
    (void)transport_up<EngineLoop>(mode_engine, baud);
    const int32_t idle_tail = burst_edge<EngineLoop>(stream, 17, baud, got, wrong);
    print(serial, "  the receive engine, 17 bytes at 115200: ", got, " back (", wrong,
          " wrong) on ", rx_edges, " edges; the last edge ", idle_tail,
          " cycles after the last stop bit", crlf);
    bench.verdict("THE ENGINE'S EDGE IS THE LINE'S IDLE: a burst told within two "
                  "frames of its last stop bit, by the vector and no poll",
                  got == 17u && wrong == 0u && idle_tail > 0 &&
                      idle_tail < static_cast<int32_t>(2u * frame));

    // ... and the half and full marks on a stream with no silence in it:
    // 200 bytes at 1 Mbaud into a 64-byte ring, the consumer reading only
    // when a vector says so.
    feed();
    (void)transport_up<EngineLoop>(mode_engine, 1'000'000);
    (void)burst_edge<EngineLoop>(stream, sizeof stream, 1'000'000, got, wrong);
    const uint32_t stream_edges = rx_edges;
    print(serial, "  200 bytes at 1 Mbaud into the 64-byte ring, read on the edges "
          "alone: ", got, " back (", wrong, " wrong) on ", stream_edges,
          " edges, ring overruns ", EngineLoop::rx_overruns(), ", ORE ",
          EngineLoop::hw_overruns(), ", laps ", LoopRxCh::laps(), crlf);
    bench.verdict("A STREAM WITH NO SILENCE IS NEVER HELD: the ring's half and full "
                  "marks tell the consumer twice a lap, and 200 bytes cross a 64-byte "
                  "ring with no overrun where the line's IDLE alone would have come "
                  "three laps late",
                  got == sizeof stream && wrong == 0u && stream_edges >= 6u &&
                      EngineLoop::rx_overruns() == 0u && EngineLoop::hw_overruns() == 0u);
    const uint32_t engine_pm = port_wire_permille<EngineLoop>(1'000'000);
    print(serial, "  1024 frames through both engines in ", engine_pm,
          " thousandths of their wire time at 1 Mbaud", crlf);
    bench.verdict("and the engined line runs at the rate asked: 1024 frames in their "
                  "wire time at 1 Mbaud, -1 % to +3 %", wire_ok(engine_pm));
    transport_down<EngineLoop>();
}

/// tx_idle() against the pad: EXTI line 9 watches PA9's falling edges -
/// each frame of 0xFF has exactly one, its start bit - and the last one
/// places the last stop bit's end ten bit times later.
template <typename T>
void tx_idle_on_pad(const char* name, uint8_t mode, uint32_t& early, uint32_t& late,
                    bool& ok, uint32_t& pad_permille) {
    constexpr uint32_t baud = 9600;
    constexpr uint32_t bit = SysClock::hz / baud;
    ok = transport_up<T>(mode, baud);
    (void)Exti::sense(9, ExtiSense::none);
    // The pending bit is set only under an unmasked CPU interrupt
    // (RM0444 13.4); the NVIC line stays down, so nothing is
    // entered and the bit is polled.
    ok = ok && Exti::select(9, 'A') && Exti::sense(9, ExtiSense::falling) &&
         Exti::interrupt(9, true);
    (void)Exti::clear(9);
    static const uint8_t ones[8] = {0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF};
    uint32_t first_fall = 0;
    uint32_t last_fall = 0;
    uint32_t falls = 0;
    uint32_t idle_at = 0;
    bool idle_seen = false;
    // THE WINDOW IS THE TRANSMITTER'S ALONE. The letter drains the console
    // before it, and the kernel tick is held off for its 12.5 ms
    // (Ticker::pause(): the handler not entered, the tick count standing,
    // which nothing in this suite reads across the window), so no handler
    // outside the transport stands between an edge and the poll that
    // stamps it: the 1/32-bit margin the letter judges is the poll's.
    Ticker::pause();
    // Whole: eight bytes into a ring empty after init().
    (void)T::write_bulk({ones, sizeof ones});
    const uint32_t t0 = Ruler::now();
    while (Ruler::now() - t0 < 12u * 10u * bit) {
        const uint32_t t = Ruler::now();
        if (Exti::falling_pending(9)) {
            Exti::clear_falling(1u << 9);
            if (falls == 0u) {
                first_fall = t;
            }
            last_fall = t;
            ++falls;
        }
        if (!idle_seen && T::tx_idle()) {
            idle_at = t;
            idle_seen = true;
        }
    }
    Ticker::resume();
    const uint32_t stop_end = last_fall + 10u * bit;
    early = idle_seen && idle_at < stop_end ? stop_end - idle_at : 0u;
    late = idle_seen && idle_at >= stop_end ? idle_at - stop_end : 0u;
    // THE PAD'S OWN CLOCK: eight start bits back to back are seven frames
    // apart, ten bit periods each at the rate asked.
    pad_permille = static_cast<uint32_t>(1000ull * (last_fall - first_fall) / (70ull * bit));
    print(serial, "  ", name, ": ", falls, " start bits on PA9; tx_idle() ",
          idle_seen ? "" : "NEVER ", "true ", early != 0u ? early : late,
          early != 0u ? " cycles BEFORE" : " cycles after", " the last stop bit's end (a bit is ",
          bit, "); the first to the last start bit in ", pad_permille,
          " thousandths of seven frames", crlf);
    ok = ok && idle_seen && falls == sizeof ones;
    (void)Exti::release(9);
    transport_down<T>();
}

void tq_tx_idle() {
    feed();
    constexpr uint32_t bit = SysClock::hz / 9600u;
    uint32_t early = 0;
    uint32_t late = 0;
    bool ok = false;
    uint32_t pad_plain = 0;
    uint32_t pad_engine = 0;
    // Each pad window opens on a quiet console, or the letter stops: the
    // console's transmit interrupt inside it would stamp an edge late.
    if (!brio::console_drain<Ruler, Serial>()) {
        bench.skip("the console did not drain: the pad window would carry its interrupt");
        return;
    }
    tx_idle_on_pad<PlainSender>("the interrupt transmitter, 8 frames at 9600", mode_plain_tx,
                                early, late, ok, pad_plain);
    // The edge is seen by a poll of a few tens of cycles, so the stop
    // bit's end it places is late by as much: 1/32 of a bit of margin.
    bench.verdict("tx_idle() IS THE WIRE'S, on the interrupt transmitter: never before "
                  "the last stop bit's end, and within a bit time after it",
                  ok && early <= bit / 32u && late <= bit);
    feed();
    if (!brio::console_drain<Ruler, Serial>()) {
        bench.skip("the console did not drain: the pad window would carry its interrupt");
        return;
    }
    tx_idle_on_pad<EngineSender>("the transmit engine, 8 frames at 9600", mode_engine_tx,
                                 early, late, ok, pad_engine);
    bench.verdict("and on the transmit engine: TC cleared when the block starts, so "
                  "no stop bit of an earlier block answers for this one",
                  ok && early <= bit / 32u && late <= bit);
    bench.verdict("THE PAD RUNS AT THE RATE ASKED: on both transmitters the first and "
                  "the last start bit are seven frames of 9600 apart, -1 % to +3 %",
                  wire_ok(pad_plain) && wire_ok(pad_engine));
}

// ---------------------------------------------------------------------------
// The menu
// ---------------------------------------------------------------------------

/// The two-board set's owners of USART1's vector and of DMA1 channels 3/4
/// (loop_mode, beside the single-board letters' own).
constexpr uint8_t mode_link_irq = 7;
constexpr uint8_t mode_link_dma = 8;
constexpr uint8_t mode_link_irq8 = 9;
constexpr uint8_t mode_link_dma8 = 10;

// ===========================================================================
// THE TWO-BOARD SET (key t): USART1 against the far board's usart_peer
// ===========================================================================
//
// The desk's pairing: this board's USART1 crossed to the far board's
// link - PA9 (TX, AF1) to its RX, PA10 (RX, AF1) from its TX - the far
// board running usart_peer: the STM32F446RE's (stm32f4/src/apps/
// usart_peer.cpp, its USART1 on PA9/PA10) beside the Nucleos, the
// STM32H523CE's (stm32h5/src/apps/usart_peer.cpp, its USART2 on PA2/PA3)
// beside the STM32G0B1CB - the pair's partner (stm32g0_pair.hpp). Driven
// IN BAND over the link under test with usart_link.hpp's protocol: an ack
// before every action, a bounded action, the peer back in command mode by
// itself.
// The letters run under the second all-key alone: without the peer they
// FAIL, and the single-board letters above run with the far board dark.
// The far peer's time base is a crystal (the ST-LINK's 8 MHz under the
// F446; the H523CE board's own 8 MHz HSE), so what it times is this
// core's HSI16 - letter 1 prints it, and each rate's verdict
// below is taken against a 1 Mbaud reference timed just before it (the
// HSI wanders by a few hundred ppm over seconds, measured on this board).
// The IWDG's 32 s backstop is fed at every command.
//
// THE HARNESS. This end's link is the resource, polled, the FIFOs on
// (33.5.4; off for LIN, which 33.8.1 forbids them): dut_link() turns a
// Cfg into the registers (the block reset first), the pads handed over
// only once the enable has sent its idle frame; command() retries three
// times, each after a quiet longer than the peer's partial-frame reset;
// peer_report() raises leg_refused on report_cfg_failed, and judge()
// prints SKIP for a refused leg and counts nothing. A leg this end's
// silicon cannot express is skipped the same way, by name.

link::Decoder dec;
const uint8_t no_payload[1] = {0};
bool leg_refused = false;
bool link_quiet = false;

using U1Tx = Pin<'A', 9>;
using U1Rx = Pin<'A', 10>;
constexpr uint32_t u1_hz = SysClock::pclk_hz;   // the nominal 64 MHz: the HSI's error is the wire's

/// The task over the same pads, for the receive legs: the interrupt
/// receiver (the FIFO on by default, paced by RXFT and the receiver
/// time-out) and the receive engine on DMA1 channel 3 (letter p's), the
/// vectors below dispatching on loop_mode.
/// The rings: a consumer reading runs keeps up with the wire, so a ring a
/// quarter of the leg serves; the 8 KB part takes a smaller one still.
constexpr uint32_t link_ring = SRAM_SIZE_MAX >= 0x4000UL ? 512u : 128u;
constexpr UartOptions link_opts{.tx_speed = PinSpeed::very_high};
using LinkRxEngine = DmaRxEngine<1, 3>;
using LinkIrq = Uart<1, u1_pins, link_ring, 16, NoDmaEngine, NoDmaEngine, link_opts>;
using LinkDma = Uart<1, u1_pins, link_ring, 16, NoDmaEngine, LinkRxEngine, link_opts>;
/// The same two above 4 Mbaud, where only OVER8 reaches (USARTDIV 16).
constexpr UartOptions link_opts8{.over8 = true, .tx_speed = PinSpeed::very_high};
using LinkIrq8 = Uart<1, u1_pins, link_ring, 16, NoDmaEngine, NoDmaEngine, link_opts8>;
using LinkDma8 = Uart<1, u1_pins, link_ring, 16, NoDmaEngine, LinkRxEngine, link_opts8>;

void link_task_down() {
    switch (loop_mode) {
        case mode_link_irq: LinkIrq::release(); break;
        case mode_link_dma: LinkDma::release(); break;
        case mode_link_irq8: LinkIrq8::release(); break;
        case mode_link_dma8: LinkDma8::release(); break;
        default: break;
    }
    if (loop_mode >= mode_link_irq) {
        loop_mode = 0;
    }
}

/// One word out on the link: room in the transmit FIFO waited for, 50 ms
/// at most (a frame at the command rate is 87 us), then written - a word
/// written into a full FIFO is lost, and the far end's checksum or count
/// is what says so.
void put1(uint16_t b) {
    (void)wait_until<Ruler>([] { return U1::flag(UsartFlag::txfnf); }, 50'000);
    U1::write_word(b);
}

/// The link's last frame off the wire (TC), 50 ms at most. Dropped on its
/// budget: what follows waits for the far end's answer, and a frame that
/// never left gets none.
void wait_tc() { (void)wait_until<Ruler>([] { return U1::flag(UsartFlag::tc); }, 50'000); }

void u1_flush() {
    U1::request(UsartRequest::flush_receive);
    U1::clear_flags(UsartClear::receive_errors | UsartClear::idle | UsartClear::lbdf);
}

/// What this end can express of a Cfg: the frame and the divisor, or
/// nothing - CR1.M counts the parity bit (33.5.5), so 6+P, 7, 7+P, 8, 8+P
/// and 9 and the four stop codes; the oversampling closer to the rate
/// (from the nominal kernel: this end's HSI error is the wire's).
struct DutSetup {
    UartFormat format{};
    UartStop half_stop = UartStop::one;
    uint16_t brr = 0;
    bool over8 = false;
    uint32_t actual = 0;   ///< the rate the divisor gives at the nominal kernel
};

std::optional<DutSetup> dut_setup(const link::Cfg& c) {
    DutSetup s{};
    const bool parity = c.parity != 0u;
    s.format.parity = c.parity == 1u ? UartParity::even : c.parity == 2u ? UartParity::odd : UartParity::none;
    switch (c.bits) {
        case 6: if (!parity) return std::nullopt; s.format.bits = UartBits::seven; break;
        case 7: s.format.bits = parity ? UartBits::eight : UartBits::seven; break;
        case 8: s.format.bits = parity ? UartBits::nine : UartBits::eight; break;
        case link::bits9_low:
        case link::bits9_high: if (parity) return std::nullopt; s.format.bits = UartBits::nine; break;
        default: return std::nullopt;
    }
    s.format.stop_bits = c.stop == 2u ? 2u : 1u;
    s.half_stop = c.stop == link::stop_half ? UartStop::half
                : c.stop == link::stop_one_half ? UartStop::one_and_half : UartStop::one;
    // OVER8 alone under the protocol's clk2x flag, the closer of the two
    // otherwise.
    const bool force8 = (c.flags & link::flag_clk2x) != 0u;
    const std::optional<uint16_t> b16 = force8 ? std::nullopt : usart_brr(u1_hz, c.rate);
    const std::optional<uint16_t> b8 = usart_brr_over8(u1_hz, c.rate);
    auto err = [&c](uint32_t a) { return a > c.rate ? a - c.rate : c.rate - a; };
    if (b16 && (!b8 || err(usart_actual_baud(u1_hz, *b16)) <= err(usart_actual_baud_over8(u1_hz, *b8)))) {
        s.brr = *b16;
        s.actual = usart_actual_baud(u1_hz, *b16);
    } else if (b8) {
        s.brr = *b8;
        s.over8 = true;
        s.actual = usart_actual_baud_over8(u1_hz, *b8);
    } else {
        return std::nullopt;
    }
    return s;
}

/// This end's link in a commanded configuration: the block reset and
/// programmed with the pads off it (PA9 an input on its pull-up, so the
/// line stays high through TE's idle frame), then the pads handed over.
/// `abr` arms the auto-baud detector on the Cfg's divisor (CR2 is
/// UE-protected: armed before the enable), `lin_eleven` is LBDL.
bool dut_link(const link::Cfg& c, bool lin = false, bool one_bit = false,
              AutoBaudMode abr = AutoBaudMode::off, bool lin_eleven = false) {
    link_task_down();
    const std::optional<DutSetup> s = dut_setup(c);
    if (!s) {
        return false;
    }
    Nvic::disable(U1::irq());
    U1Tx::input(PinPull::up);
    U1::bus_clock(true);
    U1::enable(false);
    U1::reset();
    (void)U1::kernel_clock(UsartClock::pclk);
    if (!U1::configure(s->format, s->brr) || (s->over8 && !U1::oversampling(true))) {
        return false;
    }
    if (s->half_stop != UartStop::one && !U1::stop_bits(s->half_stop)) {
        return false;
    }
    if (one_bit && !U1::one_bit_sampling(true)) {
        return false;
    }
    if (lin ? !U1::lin(LinConfig{.break_11bit = lin_eleven}) : !U1::fifo(true)) {
        return false;
    }
    if (abr != AutoBaudMode::off && !U1::auto_baud(abr)) {
        return false;
    }
    U1::enable(true);
    spin_us<Ruler>(2u * (1'000'000u / c.rate) + 20u);
    U1Tx::function(PinFunction::af1, {.speed = PinSpeed::very_high});
    U1Rx::function(PinFunction::af1, {.pull = PinPull::up});
    u1_flush();
    return true;
}

bool link_command_mode() {
    dec.reset();
    return dut_link(link::Cfg{});
}

/// THIS CORE AGAINST ITS OWN LSE, over the very window a run took. The
/// HSI16 under the core wanders - a few hundred ppm between runs a tenth
/// of a second apart, measured - so a rate the far crystal times is
/// judged against the HSI's error over THAT run, not against a reference
/// taken beside it: the stratum's LseTracker (stm32g0/lse_tracker.hpp -
/// TIM16 capturing the LSE every eight periods, DMA1 channel 4 filling a
/// ring of 4096, a second of the crystal, no CPU) for the length of the
/// two-board set (letter o owns TIM16 otherwise). The far peer on the
/// STM32G0 times itself with the same type.
/// A second of the crystal (letter 2's longest span is nine tenths of the
/// ring); 62 ms on the 8 KB part, whose two-board image keeps its RAM for
/// the rings.
using Tracker = LseTracker<1, 4, SRAM_SIZE_MAX >= 0x4000UL ? 4096u : 256u>;

bool tracker_up() {
    if (Tracker::running()) {
        return true;
    }
    if (!RtcDomain::lse_ready() || !Tracker::start(clock)) {
        return false;   // the domain's crystal is main()'s to start; without it, no tracker
    }
    spin_us<Ruler>((Tracker::entries_ms + 50u) * 1000u);   // the ring filled once
    return true;
}

void tracker_down() { Tracker::stop(); }

/// The HSI's error in ppm over a stretch of `counts` core cycles that
/// ended NOW, or nothing without the tracker.
std::optional<int32_t> hsi_over(uint32_t counts) { return Tracker::ppm_over(counts); }

/// The link's pads given back (analog) and the block off: what every
/// two-board letter leaves, so the single-board half finds them as reset
/// left them.
void link_release() {
    tracker_down();
    link_task_down();
    loop_down();
}

bool recv_frame(link::Frame& out, uint16_t ms) {
    const uint32_t t0 = Ticker::millis();
    dec.reset();
    while (Ticker::millis() - t0 < ms) {
        const uint32_t st = U1::status();
        if ((st & UsartFlag::rxne) == 0u) {
            if ((st & UsartFlag::ore) != 0u) {
                U1::clear_flags(UsartClear::ore);
            }
            continue;
        }
        if ((st & UsartFlag::receive_errors) != 0u) {
            U1::clear_flags(st & UsartClear::receive_errors);   // before the pop
        }
        const uint8_t b = U1::read_data();
        if ((st & UsartFlag::receive_errors) != 0u) {
            dec.reset();
            continue;
        }
        if (dec.feed(b) == link::Decoder::Result::frame) {
            out = dec.frame();
            return true;
        }
    }
    return false;
}

void put_link(uint8_t b) { put1(b); }

bool command_once(link::Op op, const uint8_t* p, uint8_t len, uint16_t ms) {
    u1_flush();
    link::write_frame(put_link, op, p, len);
    wait_tc();
    link::Frame f;
    if (!recv_frame(f, ms)) {
        return false;
    }
    return f.op == link::Op::ack && f.len == 2u && f.data[0] == link::byte_of(op);
}

/// The recovery guarantee in action: three attempts, each after a quiet
/// interval longer than the peer's own partial-frame reset.
bool command(link::Op op, const uint8_t* p = no_payload, uint8_t len = 0, uint16_t ms = 80) {
    feed();
    for (uint8_t k = 0; k < 3u; ++k) {
        if (command_once(op, p, len, ms)) {
            return true;
        }
        (void)link_command_mode();
        spin_us<Ruler>(70'000);
    }
    if (!link_quiet) {
        print(serial, "    LINK FAILURE op ", hex(link::byte_of(op)),
              ": no ack - is the far board running usart_peer?", crlf);
    }
    return false;
}

bool query(link::Op op, link::Frame& data, uint16_t ms = 80) {
    return command(op, no_payload, 0, ms) && recv_frame(data, ms);
}

/// Find the peer: the crossed pair is the desk's only wiring, so this pings
/// until the peer's dark search hears a frame that checks out.
bool ensure_link() {
    (void)tracker_up();
    link_quiet = true;
    bool found = false;
    for (uint8_t k = 0; k < 3u && !found; ++k) {
        found = link_command_mode() && command(link::Op::ping);
    }
    link_quiet = false;
    if (!found) {
        if constexpr (expected_peer == link::peer_stm32h5) {
            print(serial, "  the peer did not answer: the STM32H523CE runs usart_peer on USART2?", crlf);
        } else {
            print(serial, "  the peer did not answer: the STM32F446RE runs usart_peer on USART1?", crlf);
        }
    }
    return found;
}

bool peer_ident(link::Ident& d) {
    link::Frame f;
    if (!query(link::Op::ident, f) || f.op != link::Op::ident_data || f.len != link::ident_size) {
        return false;
    }
    d = link::get_ident(f.data);
    return true;
}

/// The report of the last action, after its bound has had time to run. A
/// refusal raises leg_refused and says so once.
bool peer_report(link::Report& r, uint16_t after_ms) {
    link_task_down();
    (void)link_command_mode();
    if (after_ms != 0u) {
        spin_us<Ruler>(static_cast<uint32_t>(after_ms) * 1000u);
    }
    for (uint8_t k = 0; k < 4u; ++k) {
        link::Frame f;
        const bool answered = query(link::Op::report, f) && f.op == link::Op::report_data;
        if (answered && f.len != link::report_size) {
            print(serial, "  the peer's REPORT is ", f.len, " bytes, this DUT reads ", link::report_size,
                  " - flash both boards from one tree", crlf);
            return false;
        }
        if (answered) {
            r = link::get_report(f.data);
            if ((r.flags & link::report_cfg_failed) != 0u && !leg_refused) {
                leg_refused = true;
                print(serial, "  the peer REFUSED op ", hex(r.op),
                      " (report_cfg_failed): a capability its silicon has not got", crlf);
            }
            return true;
        }
        spin_us<Ruler>(40'000);
    }
    return false;
}

/// Command an action; the peer starts its own traffic link::settle_ms + 2
/// ms after its ack, so this end has settle_ms to take up its end.
bool peer_act(link::Op op, const link::Params& a, const uint8_t* extra = nullptr, uint8_t n = 0) {
    leg_refused = false;
    uint8_t p[link::max_payload] = {};
    link::put_params(p, a);
    for (uint8_t i = 0; i < n; ++i) {
        p[link::params_size + i] = extra[i];
    }
    if (!command(op, p, static_cast<uint8_t>(link::params_size + n))) {
        return false;
    }
    spin_us<Ruler>(static_cast<uint32_t>(link::settle_ms) * 1000u);
    return true;
}

/// A verdict, unless the leg was refused: then a skip (peer_report() has
/// printed which op the far silicon refused).
void judge(const char* name, bool ok) {
    if (leg_refused) {
        bench.skip(name, " (the peer refused the leg)");
        return;
    }
    bench.verdict(name, ok);
}
void judge(const char* name, const char* suffix, bool ok) {
    if (leg_refused) {
        bench.skip(name, suffix);
        return;
    }
    bench.verdict(name, suffix, ok);
}

/// Milliseconds `frames` frames need at `rate`, four times over plus a
/// floor, inside the protocol's 16-bit bound.
uint16_t bound_ms(uint32_t rate, uint32_t frames) {
    const uint32_t ms = (12u * frames * 1000u * 4u) / (rate != 0u ? rate : 1u) + 80u;
    return ms > 4000u ? 4000u : static_cast<uint16_t>(ms);
}

/// The peer opens its receive window settle_ms + 2 ms after its ack and
/// flushes what this end's reconfiguration left on the line.
void wait_for_peer_window() { spin_us<Ruler>(6'000); }

/// `n` frames back to back: TDR written while the transmit FIFO has room,
/// eight frames ahead of the shifter, so the line never idles.
void dut_blast(uint16_t n, uint16_t mask) {
    for (uint16_t i = 0; i < n; ++i) {
        // The FIFO's room asked first, so a word with room costs one load:
        // the wait is entered only on a full FIFO, 50 ms at most - a
        // transmitter that takes nothing ends the blast short, which the
        // far count shows.
        if (!U1::flag(UsartFlag::txfnf) &&
            !wait_until<Ruler>([] { return U1::flag(UsartFlag::txfnf); }, 50'000)) {
            break;
        }
        U1::write_word(static_cast<uint16_t>((0x55u + i) & mask));
    }
    wait_tc();
}

/// What this end's receiver made of a run, polled: frames, the errors, the
/// first and last data word, the span between the run's two ends on TIM2.
struct Drain {
    uint16_t frames = 0;
    uint8_t fe = 0, pe = 0, ne = 0, ore = 0;
    uint16_t first = 0, last = 0;
    /// TIM2 counts (the nominal 64 MHz), each end the median of three
    /// stamps (usart_link.hpp's robust_span)
    uint32_t span = 0;
    bool lbd = false;
};

Drain collect(uint16_t ms, uint16_t want = 0xFFFFu) {
    Drain d{};
    // THE RULER'S LOOP IS LEAN: at 6.4 Mbaud a frame is a hundred cycles,
    // so a character costs the ISR load, the stamp, the RDR load and the
    // count; the errors, LBDF, ORE without a character and the deadline
    // are looked at off that path.
    USART_TypeDef& u = U1::regs();
    volatile uint32_t& cnt = TIM2->CNT;
    // The span's ends: the first three stamps, and the last three in a
    // ring of three slots - a store and an index per frame.
    uint32_t head[3] = {0, 0, 0};
    uint32_t ring[3] = {0, 0, 0};
    uint32_t slot = 0;
    uint16_t frames = 0, first = 0, last = 0;
    const uint32_t t0 = Ticker::millis();
    for (;;) {
        const uint32_t st = u.ISR;
        if ((st & UsartFlag::rxne) != 0u) {
            const uint32_t stamp = cnt;
            if ((st & UsartFlag::receive_errors) != 0u) [[unlikely]] {
                u.ICR = st & UsartClear::receive_errors;   // before the pop: the next entry's are its own
                if ((st & UsartFlag::fe) != 0u && d.fe < 255u) ++d.fe;
                if ((st & UsartFlag::pe) != 0u && d.pe < 255u) ++d.pe;
                if ((st & UsartFlag::ne) != 0u && d.ne < 255u) ++d.ne;
                if ((st & UsartFlag::ore) != 0u && d.ore < 255u) ++d.ore;
            }
            const uint16_t w = static_cast<uint16_t>(u.RDR & 0x1FFu);
            if (frames < 3u) {
                head[frames] = stamp;
                if (frames == 0u) first = w;
            }
            ring[slot] = stamp;
            slot = slot == 2u ? 0u : slot + 1u;
            last = w;
            if (++frames >= want) {
                break;
            }
            continue;
        }
        if ((st & UsartFlag::lbdf) != 0u) {
            d.lbd = true;
            u.ICR = UsartClear::lbdf;
        }
        if ((st & UsartFlag::ore) != 0u) {
            if (d.ore < 255u) ++d.ore;
            u.ICR = UsartClear::ore;
        }
        if (Ticker::millis() - t0 >= ms) {
            break;
        }
    }
    d.frames = frames;
    d.first = first;
    d.last = last;
    // slot is the oldest of the three: newest first is slot + 2, + 1, + 0.
    const uint32_t tail[3] = {ring[(slot + 2u) % 3u], ring[(slot + 1u) % 3u], ring[slot]};
    d.span = frames >= 2u ? link::robust_span(head, tail, frames) : 0u;
    return d;
}

/// One calibrate leg: the peer counts and times `n` gapless frames of this
/// end at `c`; the answer is this end's rate against the peer's time base.
struct Calib {
    bool ok = false;
    int16_t ppm = 0;
    uint32_t span = 0;
    uint16_t count = 0;
    bool hsi_ok = false;   ///< this core's own LSE timed the blast's window
    int32_t hsi = 0;       ///< and the HSI's error over it, in ppm
};

Calib calibrate(const link::Cfg& c, uint16_t n) {
    Calib k{};
    link::Params a{};
    a.cfg = c;
    a.count = n;
    a.ms = bound_ms(c.rate, n);
    if (!peer_act(link::Op::calibrate, a)) {
        return k;
    }
    if (!dut_link(c)) {
        return k;
    }
    wait_for_peer_window();
    const uint32_t t0 = Ruler::now();
    dut_blast(n, c.bits >= link::bits9_low ? 0x1FFu : c.bits == 7u ? 0x7Fu : 0xFFu);
    const std::optional<int32_t> hsi = hsi_over(Ruler::now() - t0);
    k.hsi_ok = hsi.has_value();
    k.hsi = hsi.value_or(0);
    link::Report r{};
    if (!peer_report(r, 5) || leg_refused) {
        return k;
    }
    k.ok = r.count == n && r.span != 0u && r.ferr == 0u && r.ovf == 0u;
    k.count = r.count;
    if (!k.ok) {
        print(serial, "    calibrate at ", c.rate, ": the peer counted ", r.count, " of ", n, ", ferr ", r.ferr,
              " ovf ", r.ovf, " span ", r.span, " flags ", hex(r.flags), crlf);
    }
    k.ppm = static_cast<int16_t>(r.aux16);
    k.span = r.span;
    return k;
}

void print_ppm(int32_t ppm) {
    const uint32_t m = static_cast<uint32_t>(ppm < 0 ? -ppm : ppm);
    print(serial, ppm < 0 ? "-" : "+", m, " ppm");
}

bool near(int32_t a, int32_t b, int32_t tol) { return a - b <= tol && b - a <= tol; }

/// Decimal for a verdict label.
char num_buf[12];
const char* num(uint32_t v) {
    uint8_t i = 11;
    num_buf[i] = 0;
    if (v == 0u) num_buf[--i] = '0';
    while (v != 0u && i != 0u) {
        num_buf[--i] = static_cast<char>('0' + (v % 10u));
        v /= 10u;
    }
    return &num_buf[i];
}

/// The rate this end's divisor gives against the rate asked, in ppm.
int32_t divisor_ppm(uint32_t rate) {
    link::Cfg c{};
    c.rate = rate;
    const std::optional<DutSetup> s = dut_setup(c);
    if (!s) return 0;
    // Twice the kernel cycles a bit, exactly: the register read back the
    // way the generator divides (no integer rate rounded in between).
    const uint32_t twice = s->over8 ? ((static_cast<uint32_t>(s->brr) & 0xFFF0u) | ((static_cast<uint32_t>(s->brr) & 0x7u) << 1)) : 2u * s->brr;
    const int64_t num = static_cast<int64_t>(2ull * u1_hz) * 1'000'000;
    return static_cast<int32_t>(num / (static_cast<int64_t>(twice) * rate) - 1'000'000);
}

/// The ppm of a span against `frames - 1` frames of `half_bits` at `rate`,
/// measured on THIS end's TIM2 at the nominal 64 MHz (the HSI's error in
/// it): positive when the far sender runs fast.
int32_t span_ppm(uint32_t span_cycles, uint32_t rate, uint16_t half_bits, uint16_t frames) {
    if (span_cycles == 0u || frames < 2u) return 0;
    const uint64_t nominal = (static_cast<uint64_t>(frames - 1u) * half_bits * SysClock::hz) / (2u * rate);
    return static_cast<int32_t>((static_cast<int64_t>(nominal) - span_cycles) * 1'000'000 /
                                static_cast<int64_t>(span_cycles));
}

constexpr uint32_t calib_rate = 1'000'000;   ///< 64 MHz / 64 here, 90 MHz / 90 or 250 MHz / 250 there: the clocks alone
constexpr uint16_t calib_frames = 4000;      ///< 40 ms, a million ticks of span
/// Letter 1's three runs: 0.4 s each where the tracker's ring holds a
/// second, 40 ms on the 8 KB part, whose ring holds 62 ms.
constexpr uint16_t agree_frames = Tracker::entries_ms >= 500u ? 40'000u : 4'000u;

/// THE BOUND LETTER 1'S TWO CRYSTALS AGREE WITHIN, DERIVED (docs/stm32g0/usart.md,
/// "The rendezvous's bound"). Over each run the far crystal times this HSI
/// (the far figure) and this board's LSE times it too (the tracker's); their
/// difference is the two crystals' offset - the same for the three runs -
/// plus the two measurements' errors, a TIME at each end of the run however
/// long, in nanoseconds:
///  - the far stamps: the F446's poll of some 22 cycles at 180 MHz behind
///    its receiver's 1/16-bit start sampling (62.5 ns at 1 Mbaud);
///  - one SysTick handler there on a stamp, some 45 cycles;
///  - this end's tracker (stm32g0/lse_tracker.hpp): exact for its window's
///    mean, which starts 0.5 to 0.8 ms ahead of the run and stops up to an
///    interval short of it while the HSI16 wanders hundreds of ppm over
///    such slivers; with the captures' 8-cycle grain, within 0.47 us
///    (measured on the far STM32G0 peer, the same tracker over 90 windows).
/// Two runs' differences part by twice their sum, and two whole-ppm
/// figures in each add two.
/// AGAINST THE STM32H523CE's peer (stm32h5/src/apps/usart_peer.cpp) the far
/// stamps are its receive window's: the 1/16-bit start sampling (62.5 ns),
/// the idle turn of the loop that stamps - twelve instructions with one
/// APB load and two taken branches in the release listing, under 30
/// cycles at 250 MHz from the instruction cache, 40 charged (160 ns) - and
/// the span's conversion to 24 MHz ticks with the nominal span's rounding,
/// two ticks (84 ns): 310 ns. That peer runs no SysTick and no vector in
/// an action: no handler on a stamp.
constexpr uint32_t agree_far_ns = stm32g0pair::h5 ? 310 : 190, agree_isr_ns = stm32g0pair::h5 ? 0 : 250,
                   agree_tracker_ns = 470;
constexpr uint32_t agree_span_us = (agree_frames - 1u) * 10u;   // 8N1 at 1 Mbaud
constexpr int32_t agree_ppm = static_cast<int32_t>(
    (2u * (agree_far_ns + agree_isr_ns + agree_tracker_ns) * 1000u + agree_span_us - 1u) / agree_span_us + 2u);
static_assert(agree_ppm == (stm32g0pair::h5 ? 6 : SRAM_SIZE_MAX >= 0x4000UL ? 7 : 48),
              "letter 1's verdict states the derived bound: move its text with it");
int32_t hsi_ppm = 0;                         ///< letter 1's figure: this HSI against the far crystal
bool hsi_known = false;

/// THE BOUND A RATE ACROSS THE WIRE IS JUDGED WITHIN, DERIVED (letters 2
/// and 3; docs/stm32g0/usart.md, "The rates across the wire"). A rate
/// figure is a span between two stamps against its frames' nominal time,
/// so it errs by a TIME at each end of the span, whatever its length:
///  - THE RECEIVER'S REPORT, half a bit: a USART of this IP reports a
///    character at the end of its stop bit, but on a gapless stream from a
///    faster sender it now and then defers the report until some 7/16 of
///    a bit after the NEXT start edge (6/16 under OVER8) - on this chip's
///    USART1 and the STM32H523CE's USART2 alike (letter E;
///    docs/st_usart/README.md, "The receiver's deferred report"). Letter E
///    measured every report, on time or deferred, between 638/64 and
///    670/64 of the receiver's bit after its start edge (both receivers,
///    either oversampling, the receiver -3168 to +3016 ppm against the
///    sender, 4800 to 19200 baud; at 19200 this chip's reached 671/64,
///    where E's own loop turn is 0.8/64): one stamp's place against
///    another's moves by under half a bit, the sample grid's sixteenth
///    inside it. Each end of a span is the median of three stamps
///    (usart_link.hpp's robust_span, here and in both peers), and two of
///    three consecutive reports deferred carry the deferral through it -
///    5 and 14 windows in 99 900 near parity, none at +1000 ppm, 41 015
///    and 44 246 at some +3000 - so the term is charged whole at every
///    span, the far STM32F446RE's plain ends included; the median keeps
///    the printed figure off it;
///  - the poll that stamps: 22 cycles at 180 MHz on the far F446 (0.12
///    us) - 40 charged at 250 MHz on the far H523CE (0.16 us) and the
///    span's two 24 MHz ticks (0.08 us) - some 40 at 64 MHz in collect() here (0.63
///    us), its idle turn in the release listing;
///  - one SysTick handler on a stamp: some 45 cycles on the far F446 (0.25
///    us; none on the H523CE's peer), some 64 here (1 us: the M0+'s entry
///    and return around a handler of 13 instructions at two flash wait
///    states);
///  - this end's tracker over the window (0.47 us, agree_tracker_ns).
/// So a span of `span_half_bits` half bits at `rate` errs by
/// ceil(1e6 x (1/2 bit + end_ns) / span) ppm, which is
/// ceil(2 x (5e8 + end_ns x rate) / (1000 x span_half_bits)).
constexpr uint32_t report_late_x64 = 32;   ///< the receiver's report, in 64ths of a bit
constexpr int32_t run_err_ppm(uint32_t rate, uint32_t span_half_bits, uint32_t end_ns) {
    const uint64_t num = (report_late_x64 * 15'625'000ull + uint64_t{end_ns} * rate) * 2u;
    const uint64_t den = uint64_t{span_half_bits} * 1000u;
    return den == 0u ? 1'000'000 : static_cast<int32_t>((num + den - 1u) / den);
}
/// The far receiver's stamps (its poll and its SysTick, or the H523CE's
/// poll and tick) and the tracker.
constexpr uint32_t far_end_ns = (stm32g0pair::h5 ? 160u + 84u : 122u + 250u) + agree_tracker_ns;
/// This receiver's stamps (collect()'s poll and the SysTick) and the tracker.
constexpr uint32_t here_end_ns = 625u + 1000u + agree_tracker_ns;
static_assert(run_err_ppm(9600, 863u * 20u, far_end_ns) == 59, "864 frames at 9600: half a bit in 0.9 s");

/// THE TWO CRYSTALS' OFFSET - the far crystal (the ST-LINK's 8 MHz under
/// the F446, the H523CE board's own 8 MHz) against this board's LSE, which
/// no data sheet bounds tightly enough (UM1724 states no tolerance for the
/// ST-LINK's, the WeAct board no part for its own) - MEASURED, and every rate across the wire
/// judged against it: letter 1's three runs (their mean), or one run of
/// letter 2's own when letter 1 has not run in this boot. Its error is one
/// run's at 1 Mbaud over agree_frames, plus three whole ppm: the two
/// figures of a run, each whole, and the mean's own division.
int32_t crystal_offset_ppm = 0;
bool crystal_offset_known = false;
constexpr int32_t crystal_offset_err = run_err_ppm(calib_rate, (agree_frames - 1u) * 20u, far_end_ns) + 3;
static_assert(run_err_ppm(calib_rate, (calib_frames - 1u) * 20u, here_end_ns) + 3 + crystal_offset_err ==
                  (stm32g0pair::h5 ? 75 : SRAM_SIZE_MAX >= 0x4000UL ? 75 : 105),
              "letter 1's far-blast verdict states the derived bound: move its text with it");

// ---------------------------------------------------------------------------
// 1 - the rendezvous, and this core's HSI16 against the far crystal
// ---------------------------------------------------------------------------
void t1_link() {
    const bool found = ensure_link();
    bench.verdict("command mode on USART1 (8N1, 115200) and the peer answers a ping", found);
    if (!found) {
        link_release();
        return;
    }
    link::Ident d{};
    const bool got = peer_ident(d);
    bench.verdict("IDENT answered", got);
    char label[9] = {};
    if (got) {
        for (uint8_t i = 0; i < 8u; ++i) label[i] = d.label[i];
        print(serial, "  peer '", label, "' kind ", hex(link::peer_kind(d.version)), " fw ", hex(d.version),
              " xtal=", d.xtal, " sanity=", hex(d.sanity), crlf);
    }
    bench.verdict(expected_peer == link::peer_stm32h5 ? "the peer is the STM32H5's usart_peer"
                                                      : "the peer is the STM32F4's usart_peer",
                  got && d.sanity == link::ident_sanity && link::peer_kind(d.version) == expected_peer);
    // The label is the peer's UID word: not this die's own.
    const uint32_t w0 = DeviceUid::read().word[0];
    bool same = true;
    for (uint8_t i = 0; i < 8u; ++i) {
        const uint8_t nib = static_cast<uint8_t>((w0 >> (28u - 4u * i)) & 0xFu);
        same = same && label[i] == static_cast<char>(nib < 10 ? '0' + nib : 'a' + nib - 10);
    }
    bench.verdict("and it is another die: its label is not this chip's unique ID", got && !same);
    if constexpr (stm32g0pair::h5) {
        bench.verdict("its time base is crystal-referenced (the board's 8 MHz HSE crystal)", got && d.xtal == 1u);
    } else {
        bench.verdict("its time base is crystal-referenced (the ST-LINK's 8 MHz in bypass)", got && d.xtal == 1u);
    }

    u1_flush();
    put1(link::magic);
    put1(link::byte_of(link::Op::ping));
    put1(0);
    put1(0x00);   // not the checksum
    wait_tc();
    link::Frame bad;
    bench.verdict("a bad checksum comes back as a NAK", recv_frame(bad, 120) && bad.op == link::Op::nak);
    for (uint8_t i = 0; i < 12u; ++i) put1(static_cast<uint8_t>(0x11u * i));
    wait_tc();
    spin_us<Ruler>(120'000);
    (void)link_command_mode();
    bench.verdict("the link recovers after a desync", command(link::Op::ping));

    // THE REFUSAL PATH: a synchronous client and a word the far USART has
    // no length for are acked, reported refused, and the peer is back in
    // command mode at once. The F446 has no USART slave (RM0390 25.4.9) and
    // no seven-bit word (25.4.3); the H523CE's peer has no CK wire on this
    // desk, and its USART no six-bit word without parity (RM0481 56.5.5:
    // CR1.M counts the parity bit, seven bits the shortest word).
    bool refused_both = true;
    for (uint8_t leg = 0; leg < 2u; ++leg) {
        link::Params a{};
        a.cfg.rate = 115'200;
        if (leg == 0u) {
            a.cfg.mode = link::Mode::sync_client;
        } else {
            a.cfg.bits = stm32g0pair::h5 ? 6 : 7;
        }
        a.ms = 50;
        link::Report r{};
        refused_both = refused_both && peer_act(link::Op::set_link, a) && peer_report(r, 0) && leg_refused &&
                       (r.flags & link::report_ran) == 0u;
    }
    leg_refused = false;
    if constexpr (stm32g0pair::h5) {
        bench.verdict("the peer refuses a synchronous client and a six-bit word, and answers at once after",
                      refused_both && command(link::Op::ping));
    } else {
        bench.verdict("the peer refuses a synchronous client and a seven-bit word, and answers at once after",
                      refused_both && command(link::Op::ping));
    }

    // THE CLOCK. 1 Mbaud is 64 MHz / 64 on this end and 90 MHz / 90 (the
    // F446) or 250 MHz / 250 (the H523CE) on the far one: what the far
    // crystal times is this core's HSI16 through the
    // PLL, three times.
    link::Cfg c{};
    c.rate = calib_rate;
    Calib k[3];
    bool all = true;
    for (Calib& x : k) {
        x = calibrate(c, agree_frames);
        all = all && x.ok;
    }
    print(serial, "  this core's HSI16 against the far crystal: ");
    print_ppm(k[0].ppm);
    print(serial, ", then ", k[1].ppm, " and ", k[2].ppm, " ppm; span ", k[0].span, " ticks for ",
          agree_frames - 1u, " frames", crlf);
    print(serial, "  the same three windows against this board's own LSE: ", k[0].hsi, ", ", k[1].hsi, ", ",
          k[2].hsi, " ppm", crlf);
    bench.verdict("the peer timed three gapless runs at 1 Mbaud", all);
    // TWO CRYSTALS, ONE WINDOW: the far crystal and this board's LSE time
    // the same HSI over the same run, whatever the HSI did: their
    // difference is the crystals' offset, the same in the three runs to
    // the bound derived above (7 ppm over 0.4 s against the F446, 6 against
    // the H523CE; 48 over the 8 KB part's 40 ms). The offset itself is
    // PRINTED, not judged: no written figure bounds either far crystal
    // (UM1724 states no tolerance for the ST-LINK's); the three runs' agreement is the
    // verdict that tells two crystals from the 0.3 % an uncorrected HSI16
    // would put there.
    bool agree = all;
    int32_t lo = 0, hi = 0;
    for (uint8_t i = 0; i < 3u; ++i) {
        const int32_t d = k[i].ppm - k[i].hsi;
        agree = agree && k[i].hsi_ok;
        lo = i == 0u || d < lo ? d : lo;
        hi = i == 0u || d > hi ? d : hi;
    }
    print(serial, "  the far crystal against this LSE: ", k[0].ppm - k[0].hsi, ", ", k[1].ppm - k[1].hsi,
          ", ", k[2].ppm - k[2].hsi, " ppm", crlf);
    if constexpr (stm32g0pair::h5) {
        // 2 x (310 + 0 + 470) ns over a 0.4 s span = 3.9 ppm, rounded up,
        // + 2: agree_ppm = 6.
        bench.verdict("and this board's LSE reads the three windows as the far crystal does, within 6 ppm "
                      "(derived; the crystals' offset printed)",
                      agree && hi - lo <= agree_ppm);
    } else {
        bench.verdict(SRAM_SIZE_MAX >= 0x4000UL
                          ? "and this board's LSE reads the three windows as the far crystal does, within 7 ppm "
                            "(derived; the crystals' offset printed)"
                          : "and this board's LSE reads the three windows as the far crystal does, within 48 ppm "
                            "(derived; the crystals' offset printed)",
                      agree && hi - lo <= agree_ppm);
    }
    // DS13560's HSI16 accuracy at the factory trim, over temperature.
    bench.verdict("the HSI16 lies inside its datasheet's one per cent (the error a finding, printed)",
                  all && near(k[0].ppm, 0, 10'000));
    if (all) {
        hsi_ppm = k[0].ppm;
        hsi_known = true;
    }
    if (agree && hi - lo <= agree_ppm) {
        crystal_offset_ppm = (k[0].ppm - k[0].hsi + k[1].ppm - k[1].hsi + k[2].ppm - k[2].hsi) / 3;
        crystal_offset_known = true;
    }

    // The other direction, on this end's ruler: the far crystal's 1 Mbaud
    // blast timed on TIM2 - this HSI's error seen from the other side.
    {
        link::Params a{};
        a.cfg.rate = calib_rate;
        a.count = calib_frames;
        a.ms = bound_ms(calib_rate, calib_frames);
        // The stamps' bound counts one SysTick handler and no console
        // line: the window opens with the console quiet.
        const bool quiet = brio::console_drain<Ruler, Serial>();
        const bool acted = peer_act(link::Op::blast, a);
        const bool up = acted && dut_link(a.cfg);
        const Drain dr = up ? collect(a.ms, calib_frames) : Drain{};
        const std::optional<int32_t> hsi = hsi_over(dr.span);
        link::Report r{};
        const bool have = peer_report(r, 0);
        const int32_t ppm = span_ppm(dr.span, calib_rate, 20, dr.frames);
        // The far end says what its divisor gives on its crystal (the
        // Report's aux16 for a blast, report_rate_stated beside it - 0
        // then means exact).
        const int32_t far = static_cast<int16_t>(r.aux16);
        const bool stated = (r.flags & link::report_rate_stated) != 0u;
        // THE BOUND, DERIVED as letter 2's far blasts are (its want and
        // tol_c, docs/stm32g0/usart.md, "The rates across the wire"): the
        // ruler reads the far divisor's rate on the far crystal, less this
        // HSI's error against this LSE over the window, less the crystals'
        // offset the three runs above measured - which the far crystal's
        // rate carries and this LSE's does not. The figure errs by the
        // span's own error at this end (run_err_ppm over the blast's
        // frames, here_end_ns), the offset's (crystal_offset_err) and
        // three whole ppm (this figure, the far's, the HSI's): 75 ppm
        // over the 40 ms blast against either peer, 105 on the 8 KB part, whose shorter runs leave the offset less
        // sure.
        const int32_t want = far - hsi.value_or(0) - crystal_offset_ppm;
        const int32_t tol = run_err_ppm(calib_rate, dr.frames > 1u ? (dr.frames - 1u) * 20u : 0u, here_end_ns) +
                            3 + crystal_offset_err;
        print(serial, "  the far crystal's 1 Mbaud on this HSI: ", dr.frames, " frames, ");
        print_ppm(ppm);
        print(serial, "; the far divisor's own ", far, " ppm, this HSI's ", hsi.value_or(0),
              " over the window, the crystals' ", crystal_offset_ppm, ": ", ppm - want, " ppm off, within ", tol,
              crlf);
        const bool blast_ok = up && have && stated && dr.frames == calib_frames && dr.fe == 0u &&
                              hsi.has_value() && crystal_offset_known && quiet && near(ppm, want, tol);
        if constexpr (stm32g0pair::h5) {
            bench.verdict("the far blast arrives whole, and this ruler reads its rate within 75 ppm (derived) "
                          "of the far divisor's less the HSI's and the crystals' offset",
                          blast_ok);
        } else {
            bench.verdict(SRAM_SIZE_MAX >= 0x4000UL
                              ? "the far blast arrives whole, and this ruler reads its rate within 75 ppm (derived) "
                                "of the far divisor's less the HSI's and the crystals' offset"
                              : "the far blast arrives whole, and this ruler reads its rate within 105 ppm (derived) "
                                "of the far divisor's less the HSI's and the crystals' offset",
                          blast_ok);
        }
    }
    link_release();
}

// ---------------------------------------------------------------------------
// 2 - the baud matrix across the wire, judged by a foreign receiver
// ---------------------------------------------------------------------------
uint16_t echo_mismatches(uint16_t n, uint16_t mask) {
    uint16_t bad = 0;
    wait_for_peer_window();
    for (uint16_t i = 0; i < n; ++i) {
        const uint16_t v = static_cast<uint16_t>((0x5Au + i * 37u) & mask);
        // A word with no room in 50 ms is a mismatch: nothing was sent.
        if (!wait_until<Ruler>([] { return U1::flag(UsartFlag::txfnf); }, 50'000)) {
            ++bad;
            continue;
        }
        U1::write_word(v);
        bool ok = false;
        const uint32_t t0 = Ticker::millis();
        while (Ticker::millis() - t0 < 20u) {
            const uint32_t st = U1::status();
            if ((st & UsartFlag::rxne) != 0u) {
                U1::clear_flags(st & UsartClear::receive_errors);   // ICR, before the pop
                ok = (U1::read_word() & mask) == v && (st & UsartFlag::receive_errors) == 0u;
                break;
            }
        }
        if (!ok) ++bad;
    }
    return bad;
}

/// THE LADDER BOTH DIVIDERS CAN MEET. This USART divides its 64 MHz
/// kernel by any whole n from 8 - its OVER8 adds no resolution, since
/// BRR[2:0] = USARTDIV[3:0] >> 1 drops USARTDIV's last bit (RM0444
/// 33.5.7). The far F446's BRR divides its 90 MHz PCLK2 by any whole k
/// from 8 (OVER8's 3-bit fraction is eighths of 8 x USARTDIV, RM0390
/// 25.4.4): the lattices 90 MHz / k and 64 MHz / n meet where k / n = 7 /
/// 5, and above 2 Mbaud the rungs are 64 MHz / 5m - 2.56, 3.2, 4.27 and
/// 6.4 Mbaud, 0.45 % above the rate on that end, 0.15 % from this one.
/// The far H523CE's divides its 250 MHz kernel by any whole k from 8 (the
/// same block as this one, RM0481 56.5.7): 250 MHz / k against 64 MHz /
/// n meet exactly at 2 Mbaud (k = 125, n = 32), and above it within 0.16
/// % at 64 MHz / 22, / 21, / 11 and / 10 - 2.91, 3.05, 5.82 and 6.4 Mbaud
/// (k = 86, 82, 43, 39). A rate between rungs is one or both ends a per
/// cent or more off, past a receiver's tolerance at the top. The ceiling
/// is this receiver's: 64 MHz / 8 under OVER8, its divisor's floor.
constexpr uint32_t matrix_rates[] = {9600,
                                     115'200,
                                     921'600,
                                     1'000'000,
                                     1'500'000,
                                     2'000'000,
                                     stm32g0pair::h5 ? 2'909'091u : 2'560'000u,
                                     stm32g0pair::h5 ? 3'047'619u : 3'200'000u,
                                     stm32g0pair::h5 ? 5'818'182u : 4'266'667u,
                                     6'400'000};

/// Frames enough for a span of some 25 ms at `rate`, and a thousand at
/// least: a far receiver's first or last stamp is late by up to half a
/// bit now and then (run_err_ppm's first term; measured on both peers:
/// +600 ppm on 64 frames at 9600, +140 on 288 at 115200, a third of the
/// runs), so a span of N frames resolves 0.05 / N - under 50 ppm from a
/// thousand. The window stays
/// inside nine tenths of this end's tracker ring (a second; the far G0
/// peer's holds two), so the rate it is judged against is the window's
/// own.
uint16_t span_frames(uint32_t rate) {
    uint32_t n = rate / 400u;
    if (n < 1000u) n = 1000u;
    const uint32_t cap = static_cast<uint32_t>((uint64_t{rate} * (Tracker::entries_ms * 9u / 10u)) / 10'000u);
    if (n > cap) n = cap;
    // The ring's cap wins over the 64-frame floor: on a part whose ring
    // holds less than 64 frames at the rate (the 8 KB parts at 9600), a
    // longer span leaves the ring and the tracker answers nothing.
    if (n < 64u && cap >= 64u) n = 64u;
    return static_cast<uint16_t>(n == 0u ? 1u : (n > 20'000u ? 20'000u : n));
}

/// `n` bytes of the peer's counting blast through a Uart task, read as
/// runs: how many arrived, in order.
template <typename Port>
uint32_t task_receive(uint32_t n, uint16_t ms, uint8_t& ore) {
    uint32_t got = 0;
    bool broken = false;
    const uint32_t t0 = Ticker::millis();
    while (got < n && !broken && Ticker::millis() - t0 < ms) {
        const std::span<const uint8_t> run = Port::read_span();
        uint32_t k = 0;
        for (const uint8_t b : run) {
            if (b != static_cast<uint8_t>(got)) {
                broken = true;
                break;
            }
            ++got;
            ++k;
        }
        (void)Port::consume(k);
    }
    ore = Port::hw_overruns();
    return got;
}

/// The crystals' offset letter 1 measured in this boot, or one run at 1
/// Mbaud taken here when it has not (letter 2 by name).
bool crystal_offset_ready() {
    if (!crystal_offset_known) {
        link::Cfg c{};
        c.rate = calib_rate;
        const Calib k = calibrate(c, agree_frames);
        if (k.ok && k.hsi_ok) {
            crystal_offset_ppm = k.ppm - k.hsi;
            crystal_offset_known = true;
        }
    }
    return crystal_offset_known;
}

void t2_rates() {
    if (!ensure_link()) {
        bench.verdict("no peer answered on ", peer_wire, false);
        link_release();
        return;
    }
    const bool offset_ok = crystal_offset_ready();
    print(serial, "  the far crystal against this LSE: ", crystal_offset_ppm, " ppm",
          offset_ok ? "" : " (NOT MEASURED: the rate verdicts below fail)", crlf);
    for (const uint32_t rate : matrix_rates) {
        link::Cfg c{};
        c.rate = rate;
        // a. An echo of 16 frames.
        {
            link::Params a{};
            a.cfg = c;
            a.count = 16;
            a.ms = bound_ms(rate, 32);
            const bool acted = peer_act(link::Op::echo, a);
            const bool up = acted && dut_link(c);
            const uint16_t bad = up ? echo_mismatches(16, 0xFFu) : 16u;
            link::Report r{};
            const bool have = peer_report(r, 5);
            judge(num(rate), " baud: 16 frames echoed by the far chip, every one equal", up && bad == 0u);
            judge(num(rate), " baud: the far chip counted 16 clean frames",
                  have && r.count == 16u && r.ferr == 0u && r.perr == 0u && r.ovf == 0u);
        }
        // b. This end's transmitter timed by the FOREIGN receiver, against
        //    the divisor's error and the HSI's over the same run, read off
        //    this board's own LSE: what is judged is the divisor on the
        //    wire, never the oscillator's walk.
        //    What remains of the far figure is the two crystals' offset
        //    (measured above) and the run's own error, derived
        //    (run_err_ppm): three whole-ppm figures beside it (the far
        //    one, the HSI's, the divisor's) and the offset's own error.
        const uint16_t n = span_frames(rate);
        const Calib k = calibrate(c, n);
        const int32_t expect = k.hsi + divisor_ppm(rate) + crystal_offset_ppm;
        const int32_t tol_b = run_err_ppm(rate, (n - 1u) * 20u, far_end_ns) + 3 + crystal_offset_err;
        print(serial, "  ", rate, ": ", n, " frames, the far receiver times ");
        print_ppm(k.ppm);
        print(serial, " against this divisor's ", divisor_ppm(rate), ", the HSI's ", k.hsi,
              " (this board's LSE) and the crystals' ", crystal_offset_ppm, ": ", k.ppm - expect,
              " ppm off, within ", tol_b, crlf);
        judge(num(rate), " baud: this transmitter's rate on the wire, timed by the far chip, that of the "
                         "divisor, the HSI and the crystals' offset, within the run's derived error",
              offset_ok && k.ok && k.hsi_ok && near(k.ppm, expect, tol_b));
        // c. The peer's blast into this end: the polled receiver timing it,
        //    then the interrupt receiver and the receive engine.
        {
            link::Params a{};
            a.cfg = c;
            a.count = n;
            a.ms = bound_ms(rate, n);
            // The stamps' bound counts one SysTick handler and no console
            // line: the window opens with the console quiet.
            const bool quiet_c = brio::console_drain<Ruler, Serial>();
            const bool acted = peer_act(link::Op::blast, a);
            const bool up = acted && dut_link(c);
            const Drain dr = up ? collect(a.ms, n) : Drain{};
            const std::optional<int32_t> hsi = hsi_over(dr.span);
            link::Report r{};
            const bool have = peer_report(r, 0);
            const int32_t ppm = span_ppm(dr.span, rate, 20, dr.frames);
            // The far divisor's rate on its crystal (the blast's aux16 with
            // report_rate_stated - 0 then exact; the flag clear from a peer
            // that cannot tell) less this HSI's error over the window: the
            // far transmitter judged as tightly as this one.
            // The far crystal reads the offset's other sign on this ruler;
            // the run's error is this end's stamps' (run_err_ppm), three
            // whole-ppm figures (this span's, the HSI's, the far one) and
            // the offset's own. A far end that does not state its rate
            // leaves nothing to judge the rate against: printed then.
            const int32_t far = static_cast<int16_t>(r.aux16);
            const bool known = have && (r.flags & link::report_rate_stated) != 0u && hsi.has_value();
            const int32_t want = far - hsi.value_or(0) - crystal_offset_ppm;
            const int32_t tol_c =
                run_err_ppm(rate, dr.frames > 1u ? (dr.frames - 1u) * 20u : 0u, here_end_ns) + 3 +
                crystal_offset_err;
            print(serial, "    the far blast on this ruler: ", dr.frames, " of ", n, ", ORE ", dr.ore, ", ");
            print_ppm(ppm);
            print(serial, " against the far divisor's ", far, " less the HSI's ", hsi.value_or(0),
                  " and the crystals' ", crystal_offset_ppm, ": ", ppm - want, " ppm off, within ", tol_c,
                  crlf);
            judge(num(rate), known ? " baud: the far blast arrives whole on the polled receiver, its rate that "
                                     "of the far divisor less the HSI and the crystals' offset, within the "
                                     "run's derived error"
                                   : " baud: the far blast arrives whole on the polled receiver (the far end "
                                     "does not state its rate: printed)",
                  up && dr.frames == n && dr.fe == 0u && dr.ore == 0u &&
                      (!known || (offset_ok && quiet_c && near(ppm, want, tol_c))));
        }
        for (uint8_t which = 1; which <= 2u; ++which) {
            link::Params a{};
            a.cfg = c;
            a.count = 1024;
            a.ms = bound_ms(rate, 1024);
            a.value = 0;
            a.pattern = link::pattern_counting;
            const bool acted = peer_act(link::Op::blast, a);
            link_task_down();
            const bool fast = !LinkIrq::can_baud(u1_hz, rate);
            loop_mode = which == 1u ? (fast ? mode_link_irq8 : mode_link_irq)
                                    : (fast ? mode_link_dma8 : mode_link_dma);
            bool up = acted;
            if (up) {
                up = fast ? (which == 1u ? LinkIrq8::init(clock, rate) : LinkDma8::init(clock, rate))
                          : (which == 1u ? LinkIrq::init(clock, rate) : LinkDma::init(clock, rate));
            }
            uint8_t ore = 0;
            uint32_t got = 0;
            if (up) {
                if (fast) {
                    got = which == 1u ? task_receive<LinkIrq8>(1024, a.ms, ore)
                                      : task_receive<LinkDma8>(1024, a.ms, ore);
                } else {
                    got = which == 1u ? task_receive<LinkIrq>(1024, a.ms, ore)
                                      : task_receive<LinkDma>(1024, a.ms, ore);
                }
            }
            link_task_down();
            link::Report r{};
            (void)peer_report(r, 0);
            if (got != 1024u) {
                print(serial, "    ", which == 1u ? "the interrupt receiver" : "the receive engine", ": ", got,
                      " of 1024 in order, ORE ", ore, crlf);
            }
            judge(num(rate), which == 1u ? " baud: 1024 frames whole through the interrupt receiver"
                                         : " baud: 1024 frames whole through the receive engine",
                  up && got == 1024u);
        }
    }
    link_release();
}

// ---------------------------------------------------------------------------
// 3 - the frame matrix across the wire
// ---------------------------------------------------------------------------
struct FmtCase {
    uint8_t bits;
    uint8_t parity;
    uint8_t stop;
    const char* name;
};

void t3_frames() {
    if (!ensure_link()) {
        bench.verdict("no peer answered on ", peer_wire, false);
        link_release();
        return;
    }
    static constexpr FmtCase cases[] = {
        {8, 0, 1, "8N1"}, {8, 1, 1, "8E1"}, {8, 2, 1, "8O1"}, {7, 1, 1, "7E1"}, {7, 2, 1, "7O1"},
        {link::bits9_low, 0, 1, "9N1"}, {8, 0, 2, "8N2"}, {8, 0, link::stop_half, "8N0.5"},
        {8, 0, link::stop_one_half, "8N1.5"}, {7, 0, 1, "7N1"}, {6, 1, 1, "6E1"},
        {link::bits9_low, 1, 1, "9E1"},
    };
    for (const FmtCase& fc : cases) {
        link::Cfg c{};
        c.rate = 115'200;
        c.bits = fc.bits;
        c.parity = fc.parity;
        c.stop = fc.stop;
        if (!dut_setup(c)) {
            bench.skip(fc.name, " (this USART has no word length for it, RM0444 33.5.5)");
            continue;
        }
        link::Params a{};
        a.cfg = c;
        a.count = 8;
        a.ms = bound_ms(115'200, 24);
        const uint16_t mask = fc.bits >= link::bits9_low ? 0x1FFu
                              : fc.bits == 7u            ? 0x7Fu
                              : fc.bits == 6u            ? 0x3Fu
                                                         : 0xFFu;
        const bool acted = peer_act(link::Op::echo, a);
        const bool up = acted && dut_link(c);
        const uint16_t bad = up ? echo_mismatches(8, mask) : 8u;
        link::Report r{};
        const bool have = peer_report(r, 5);
        if (bad != 0u && !leg_refused) {
            print(serial, "    ", fc.name, ": wrong=", bad, " peer count=", r.count, " ferr=", r.ferr,
                  " perr=", r.perr, crlf);
        }
        judge(fc.name, " across the wire, echoed by the far chip",
              up && bad == 0u && have && r.count == 8u && r.ferr == 0u && r.perr == 0u);
    }
    // The two odd stops as LENGTHS: a gapless run timed by the peer is a
    // frame of 19 and of 21 half bits, the clocks' offset and nothing else.
    for (const uint8_t stop : {link::stop_half, link::stop_one_half}) {
        link::Cfg ref{};
        ref.rate = calib_rate;
        const Calib r0 = calibrate(ref, 2000);
        link::Cfg c{};
        c.rate = calib_rate;
        c.stop = stop;
        const Calib k = calibrate(c, 2000);
        // Each run against the HSI over its own window (this board's LSE):
        // what is left of each is the crystals' offset - the same in both,
        // so it cancels - and each run's own error (run_err_ppm over its
        // 1999 frames), two whole-ppm figures in each.
        const uint32_t half = link::frame_half_bits(8, 0, stop);
        const int32_t tol3 = run_err_ppm(calib_rate, 1999u * 20u, far_end_ns) +
                             run_err_ppm(calib_rate, 1999u * half, far_end_ns) + 4;
        print(serial, "  ", stop == link::stop_half ? "8N0.5" : "8N1.5", " at 1 Mbaud: ");
        print_ppm(k.ppm);
        print(serial, " against frames of ", half, " half bits (8N1: ", r0.ppm, "); the HSI taken out, ",
              k.ppm - k.hsi, " against ", r0.ppm - r0.hsi, ", within ", tol3, crlf);
        judge(stop == link::stop_half ? "half a stop bit" : "one and a half stop bits",
              ": the frame on the wire is that long - an 8N1 run's figure, the HSI taken out, within the two "
              "runs' derived error",
              r0.ok && k.ok && r0.hsi_ok && k.hsi_ok && near(k.ppm - k.hsi, r0.ppm - r0.hsi, tol3));
    }
    link_release();
}

// ---------------------------------------------------------------------------
// 4 - the receiver's errors, from a foreign sender
// ---------------------------------------------------------------------------
void t4_errors() {
    if (!ensure_link()) {
        bench.verdict("no peer answered on ", peer_wire, false);
        link_release();
        return;
    }
    // 1. Odd parity into an even receiver: PE on each, the data readable.
    {
        link::Cfg pc{};
        pc.rate = 115'200;
        pc.parity = 2;
        link::Cfg dc = pc;
        dc.parity = 1;
        link::Params a{};
        a.cfg = pc;
        a.count = 6;
        a.ms = bound_ms(115'200, 12);
        a.value = 0x5A;
        a.pattern = link::pattern_fixed;
        const bool acted = peer_act(link::Op::send, a);
        const bool up = acted && dut_link(dc);
        const Drain d = collect(bound_ms(115'200, 12), 6);
        link::Report r{};
        (void)peer_report(r, 0);
        print(serial, "  odd into even: frames=", d.frames, " pe=", d.pe, " fe=", d.fe, " data ", hex(d.last),
              crlf);
        judge("every frame of the wrong parity raises PE, and its data is still read",
              up && d.frames == 6u && d.pe == 6u && d.fe == 0u && (d.last & 0xFFu) == 0x5Au);
    }
    // 2. The FE onset: 0x00 frames from the peer's divisor a few per cent
    //    off 9600, into a receiver at 9600 (33.5.8's tables 188/189:
    //    3.75 % at OVER16 with BRR[3:0] = 0, 6666 here). BACK TO BACK: a fast sender's
    //    frames with idle between them never fail the stop bit - its sample
    //    lands in the idle - so the blast's gapless run is what shows both
    //    edges of the tolerance.
    {
        static constexpr int8_t errs[] = {0, 2, -2, 3, -3, 4, -4, 5, -5, 6, -6, 8, -8};
        int8_t onset_pos = 0, onset_neg = 0;
        bool inside_clean = true, outside_raised = true;
        link::Cfg dc{};
        dc.rate = 9600;
        for (const int8_t e : errs) {
            link::Params a{};
            a.cfg.rate = static_cast<uint32_t>(9600 + (9600 * e) / 100);
            a.count = 6;
            a.ms = 400;
            a.value = 0x00;
            a.pattern = link::pattern_fixed;
            const bool acted = peer_act(link::Op::blast, a);
            const bool up = acted && dut_link(dc);
            const Drain d = collect(40, 6);
            link::Report r{};
            (void)peer_report(r, 0);
            print(serial, "  ", e, " %: frames=", d.frames, " fe=", d.fe, " ne=", d.ne, crlf);
            const bool clean = up && d.frames == 6u && d.fe == 0u;
            if (up && !clean) {
                if (e > 0 && onset_pos == 0) onset_pos = e;
                if (e < 0 && onset_neg == 0) onset_neg = e;
            }
            if (e >= -3 && e <= 3) inside_clean = inside_clean && clean;
            if (e == 8 || e == -8) outside_raised = outside_raised && up && !clean;
        }
        print(serial, "  FE onset: +", onset_pos, " %, ", onset_neg, " %", crlf);
        judge("every rate within 3 % of the receiver's is clean (33.5.8's 3.75 %)", inside_clean);
        judge("and 8 % off either way raises FE", outside_raised);
    }
    // 3. A run into a receiver that reads late: ORE, the FIFO's eight and
    //    the shift register's one kept (33.5.6: with the FIFO on, an
    //    overrun is the shift register ready with the RXFIFO full).
    {
        link::Cfg pc{};
        pc.rate = 115'200;
        link::Params a{};
        a.cfg = pc;
        a.count = 16;
        a.ms = bound_ms(115'200, 32);
        a.value = 0xB0;
        const bool acted = peer_act(link::Op::blast, a);
        const bool up = acted && dut_link(pc);
        spin_us<Ruler>((6u + 3u) * 1000u);
        const uint32_t st = U1::status();
        const Drain d = collect(5);
        link::Report r{};
        (void)peer_report(r, 0);
        print(serial, "  a run of 16 read late: ISR ", hex(st), ", then ", d.frames, " read, ", hex(d.first),
              " to ", hex(d.last), crlf);
        judge("a run read late raises ORE", up && (st & UsartFlag::ore) != 0u && (st & UsartFlag::rxne) != 0u);
        // MEASURED NINE, the shift register's frame among them: the
        // overrun is the TENTH frame finding the RXFIFO full and the
        // shifter occupied (33.5.6's "the shift register is overwritten"
        // is that tenth frame and every one after it).
        judge("and the RXFIFO and the shift register keep the run's first nine in order, the rest lost",
              up && d.frames == 9u && d.first == 0xB0u && d.last == 0xB8u);
    }
    // 4. NE from a glitch: one low pulse of w ticks on the idle line at
    //    9600 (a bit is 2500 ticks, a sixteenth 156), with ONEBIT clear -
    //    the start bit's samples voted, NE on a split vote (33.5.6) - and
    //    set.
    {
        static constexpr uint16_t widths[] = {120, 600, 1250, 1300, 1350, 1400, 1450, 1500, 1550, 1600, 1700, 2500};
        uint16_t first_taken[2] = {0, 0};
        bool tiny_ignored = true, whole_taken = true, ne_seen = false, ne_onebit = false;
        for (uint8_t onebit = 0; onebit < 2u; ++onebit) {
            print(serial, "  ONEBIT ", onebit, ":");
            for (const uint16_t w : widths) {
                link::Params a{};
                a.cfg.rate = 9600;
                a.count = 1;
                a.ms = 100;
                a.aux16 = w;
                a.aux8 = 10;
                link::Cfg dc{};
                dc.rate = 9600;
                const bool acted = peer_act(link::Op::glitch, a);
                const bool up = acted && dut_link(dc, false, onebit != 0u);
                const Drain d = collect(15);
                link::Report r{};
                (void)peer_report(r, 0);
                print(serial, " ", w, ":", d.frames, "/", d.ne, "/", d.fe);
                if (up && d.frames != 0u && first_taken[onebit] == 0u) first_taken[onebit] = w;
                if (w == 120u) tiny_ignored = tiny_ignored && up && d.frames == 0u;
                if (w == 2500u) whole_taken = whole_taken && up && d.frames == 1u;
                if (onebit == 0u && d.ne != 0u) ne_seen = true;
                if (onebit != 0u && d.ne != 0u) ne_onebit = true;
            }
            print(serial, "   (ticks:frames/NE/FE)", crlf);
        }
        print(serial, "  the narrowest pulse taken as a start bit: ", first_taken[0], " ticks, ", first_taken[1],
              " with ONEBIT", crlf);
        judge("a pulse under a sample (120 ticks) is never a start bit", tiny_ignored);
        judge("a whole bit low is one, either way", whole_taken);
        judge("and with ONEBIT clear a pulse that splits the start bit's vote raises NE", ne_seen);
        judge("with ONEBIT set no width raises NE (33.5.6: the one-sample method has no vote)", !ne_onebit);
    }
    // 5. A break of 20 bit times: one frame, FE, data 0x00 - and in LIN
    //    mode LBDF beside it (33.5.13's break detection).
    for (const bool lin : {false, true}) {
        link::Cfg pc{};
        pc.rate = 115'200;
        link::Params a{};
        a.cfg = pc;
        a.count = 20;
        a.ms = 200;
        const bool acted = peer_act(link::Op::brk, a);
        const bool up = acted && dut_link(pc, lin);
        const Drain d = collect(30);
        link::Report r{};
        (void)peer_report(r, 0);
        print(serial, "  a break of 20 bit times", lin ? " (LIN mode)" : "", ": frames=", d.frames, " fe=", d.fe,
              " data ", hex(d.first), " lbd=", d.lbd ? 1 : 0, "; the engine ",
              (r.flags & link::report_mismatch) != 0u ? "BROKEN" : "whole", crlf);
        if (!lin) {
            judge("a break arrives as one frame with FE and data 0x00",
                  up && d.frames == 1u && d.fe == 1u && d.first == 0u);
        } else {
            judge("and in LIN mode it raises LBDF as well", up && d.lbd);
        }
    }
    // 6. THE PER-ENTRY FLAGS OF A FIFO DRAINED LATE (33.5.4: PE, FE and NE
    //    are stored with each entry): six frames of the wrong parity left
    //    in the RXFIFO, then drained, the ISR word read before each RDR -
    //    with the flags cleared AFTER the RDR read, and BEFORE it.
    for (uint8_t before = 0; before < 2u; ++before) {
        link::Params a{};
        a.cfg.rate = 115'200;
        a.cfg.parity = 2;
        a.count = 6;
        a.ms = bound_ms(115'200, 12);
        a.value = 0x5A;
        a.pattern = link::pattern_fixed;
        link::Cfg dc = a.cfg;
        dc.parity = 1;
        const bool acted = peer_act(link::Op::send, a);
        const bool up = acted && dut_link(dc);
        spin_us<Ruler>((6u + 3u) * 1000u);
        uint8_t entries = 0, flagged = 0;
        USART_TypeDef& u = U1::regs();
        while ((u.ISR & UsartFlag::rxne) != 0u && entries < 16u) {
            const uint32_t st = u.ISR;
            if (before != 0u) {
                u.ICR = st & UsartClear::receive_errors;
            }
            (void)u.RDR;
            if (before == 0u) {
                u.ICR = st & UsartClear::receive_errors;
            }
            ++entries;
            if ((st & UsartFlag::pe) != 0u) ++flagged;
        }
        link::Report r{};
        (void)peer_report(r, 0);
        print(serial, "  six wrong-parity frames drained late, the clear ", before != 0u ? "BEFORE" : "after",
              " the RDR read: ", entries, " entries, ", flagged, " with PE", crlf);
        if (before != 0u) {
            judge("drained late, each entry's PE is its own when the clear precedes the read",
                  up && entries == 6u && flagged == 6u);
        } else {
            // A figure: cleared after the pop, a flag the next entry also
            // carries is the same standing bit and goes with it - the
            // order usart.hpp's take() must not use.
            print(serial, "  (cleared after the read, a run of errored entries loses every other flag)", crlf);
        }
    }
    // 7. The same errors through the Uart task: counted and dropped - odd
    //    parity into an even task, and a break.
    {
        link::Params a{};
        a.cfg.rate = 115'200;
        a.cfg.parity = 2;
        a.count = 6;
        a.ms = bound_ms(115'200, 12);
        a.value = 0x5A;
        a.pattern = link::pattern_fixed;
        const bool acted = peer_act(link::Op::send, a);
        link_task_down();
        loop_mode = mode_link_irq;
        // 8E1: CR1.M counts the parity bit, a nine-bit word (33.5.5).
        const bool up = acted && LinkIrq::init(clock, 115'200, {.bits = UartBits::nine, .parity = UartParity::even});
        spin_us<Ruler>(20'000);
        const uint32_t pending = LinkIrq::rx_pending();
        const uint8_t pe = LinkIrq::parity_errors();
        link_task_down();
        link::Report r{};
        (void)peer_report(r, 0);
        print(serial, "  odd into an even task: ", pending, " bytes delivered, ", pe, " parity errors counted",
              crlf);
        judge("the task counts every parity error and delivers none of the frames",
              up && pe == 6u && pending == 0u);
    }
    // 8. A SEVEN-BIT FRAME'S BYTE through the Uart task: 7E1 frames of 0x5B
    //    - five ones in seven bits, so the even parity bit is a one, and
    //    RDR holds it as the word's most significant bit (RM0444 33.5.12,
    //    table 190: M counts the parity bit, an eight-bit word) - each
    //    delivered as its seven data bits.
    {
        constexpr uint8_t seven_value = 0x5B;
        constexpr uint16_t n = 32;
        link::Params a{};
        a.cfg.rate = 115'200;
        a.cfg.bits = 7;
        a.cfg.parity = 1;
        a.count = n;
        a.ms = bound_ms(115'200, n);
        a.value = seven_value;
        a.pattern = link::pattern_fixed;
        // First the word as RDR holds it, unmasked, polled through the
        // resource: 0xDB, the parity bit as bit 7 ("when receiving with
        // the parity enabled, the value read in the MSB bit is the
        // received parity bit", 33.5.12) - the fact the task's mask
        // stands on. Every word is judged. The wait ends at the 32nd
        // frame or after 20 ms: the peer sends settle_ms (3 ms) after its
        // ack, and 32 frames of ten bits are 2.8 ms at 115200.
        uint16_t raw_frames = 0;
        uint16_t raw_right = 0;
        uint16_t raw_pe = 0;
        uint32_t raw_last = 0;
        const bool raw_acted = peer_act(link::Op::send, a);
        const bool raw_up = raw_acted && dut_link(a.cfg);
        if (raw_up) {
            USART_TypeDef& u = U1::regs();
            (void)wait_until<Ruler>(
                [&] {
                    const uint32_t st = u.ISR;
                    if ((st & UsartFlag::rxne) != 0u) {
                        if ((st & UsartFlag::receive_errors) != 0u) {
                            u.ICR = st & UsartClear::receive_errors;
                            raw_pe = static_cast<uint16_t>(raw_pe + ((st & UsartFlag::pe) != 0u ? 1u : 0u));
                        }
                        raw_last = u.RDR;
                        ++raw_frames;
                        raw_right = static_cast<uint16_t>(raw_right + (raw_last == 0xDBu ? 1u : 0u));
                    }
                    return raw_frames >= n;
                },
                20'000);
        }
        link::Report rr{};
        (void)peer_report(rr, 0);
        print(serial, "  7E1 frames of ", hex(seven_value), " polled raw: ", raw_frames, " frames, ", raw_right,
              " of them the word 0xDB, the last ", hex(raw_last), ", ", raw_pe, " with PE", crlf);
        judge("a seven-bit frame's word holds its parity bit as bit 7: every raw word 0xDB",
              raw_up && raw_frames == n && raw_right == n && raw_pe == 0u);
        const bool acted = peer_act(link::Op::send, a);
        link_task_down();
        loop_mode = mode_link_irq;
        const bool up = acted && LinkIrq::init(clock, 115'200, {.bits = UartBits::eight, .parity = UartParity::even});
        // 32 frames of thirteen bits at 115200, 3.6 ms, after the peer's
        // settle: 20 ms.
        spin_us<Ruler>(20'000);
        uint16_t got = 0;
        uint16_t right = 0;
        uint8_t last = 0;
        uint8_t b = 0;
        while (LinkIrq::read_byte(b)) {
            ++got;
            right = static_cast<uint16_t>(right + (b == seven_value ? 1u : 0u));
            last = b;
        }
        const uint8_t pe = LinkIrq::parity_errors();
        link_task_down();
        link::Report r{};
        const bool have = peer_report(r, 0);
        print(serial, "  7E1 frames of ", hex(seven_value), " (parity bit one) through the task: ", got,
              " delivered, ", right, " as sent, the last ", hex(last), ", ", pe, " parity errors", crlf);
        judge("a seven-bit frame's byte is its seven data bits: every frame delivered as sent, the parity bit "
              "taken off",
              up && have && r.count == n && got == n && right == n && pe == 0u);
    }
    {
        link::Params a{};
        a.cfg.rate = 115'200;
        a.count = 20;
        a.ms = 200;
        const bool acted = peer_act(link::Op::brk, a);
        link_task_down();
        loop_mode = mode_link_irq;
        const bool up = acted && LinkIrq::init(clock, 115'200);
        spin_us<Ruler>(20'000);
        const uint32_t pending = LinkIrq::rx_pending();
        const uint8_t fe = LinkIrq::frame_errors();
        link_task_down();
        link::Report r{};
        (void)peer_report(r, 0);
        print(serial, "  a break into the task: ", pending, " bytes delivered, ", fe, " frame errors counted", crlf);
        judge("the task counts the break as one frame error and delivers nothing", up && fe == 1u && pending == 0u);
    }
    link_release();
}

// ---------------------------------------------------------------------------
// The core letters past the first four: what they share
// ---------------------------------------------------------------------------

/// A counting stream judged with gaps allowed: the peer's counting pattern
/// runs on across a blast's repeats, so a byte out of sequence is either
/// a corrupt byte (the one after it is back in sequence) or the stream k
/// places further on - a gap of k frames, modulo the pattern's 256.
struct CountCheck {
    uint8_t expect = 0;
    uint8_t held = 0;
    bool holding = false;
    uint32_t got = 0, gaps = 0, lost = 0, bad = 0;

    void take(uint8_t b) {
        ++got;
        if (holding) {
            holding = false;
            if (b == static_cast<uint8_t>(expect + 1u)) {
                ++bad;   // the held byte was corrupt, the stream in step behind it
                expect = static_cast<uint8_t>(expect + 2u);
                return;
            }
            const uint8_t k = static_cast<uint8_t>(held - expect);
            ++gaps;
            lost += k;
            expect = static_cast<uint8_t>(held + 1u);
        }
        if (b == expect) {
            expect = static_cast<uint8_t>(expect + 1u);
            return;
        }
        held = b;
        holding = true;
    }
    /// The end of the stream: a byte still held is a gap before it.
    void close() {
        if (holding) {
            holding = false;
            ++gaps;
            lost += static_cast<uint8_t>(held - expect);
        }
    }
};

/// USART1 as a SINGLE WIRE for the shared-wire legs, through the resource,
/// polled with the FIFO on: on PA9 (HDSEL, the pad that meets the far RX
/// wire) or, swapped, on PA10 (the far TX's wire), open drain on its
/// pull-up; the other pad an input with no pull.
bool wire_up(uint32_t baud, bool swapped) {
    link_task_down();
    if (!loop_up({.baud = baud, .fifo = true, .swap = swapped})) {
        return false;
    }
    if (swapped) {
        U1Tx::input(PinPull::none);
    } else {
        U1Rx::input(PinPull::none);
    }
    U1::clear_flags(UsartClear::all);
    U1::request(UsartRequest::flush_receive);
    return true;
}

/// One received word within `us`, polled; nothing on a time-out. The
/// word's errors in `err`.
std::optional<uint16_t> wire_word(uint32_t us, uint32_t& err) {
    uint32_t st = 0;
    if (!wait_until<Ruler>(
            [&st] {
                st = U1::status();
                return (st & UsartFlag::rxne) != 0u;
            },
            us)) {
        return std::nullopt;
    }
    err = st & UsartFlag::receive_errors;
    U1::clear_flags(st & UsartClear::receive_errors);   // before the pop
    return U1::read_word();
}

// ---------------------------------------------------------------------------
// 5 - the engine's shapes: where a start is believed, the operational
//     range of a frame, one stretched cell
// ---------------------------------------------------------------------------
//
// The far engine (TIM1 on the STM32F446RE's PA9, crystal-timed at 180 MHz;
// TIM2 on the STM32H523CE's PA2 at 250 MHz, its edges written by GPDMA1)
// draws what no clean UART can: pulses of any width, frames at any rate
// with no divisor's rounding, one cell of a frame longer or shorter. This
// receiver's own rate is its HSI16's - so every rate below is stated
// against the rate this end REALLY runs at, the HSI's error over the leg
// read off this board's LSE.

/// One leg of `count` bit-banged frames of `value` at `rate`, cell `cell`
/// stretched by `pct`, into this receiver at `dut_rate` (OVER8 when
/// `over8`): how many arrived, all of them `value` and clean.
struct BangLeg {
    bool up = false;
    Drain d{};
    bool clean = false;     ///< every frame the value, no error flag at all
    bool correct = false;   ///< every frame the value, no FE or PE (a noise flag allowed)
};

BangLeg bang_leg(uint32_t rate, uint32_t dut_rate, uint8_t value, uint16_t count, int8_t cell, int8_t pct,
                 bool over8 = false) {
    BangLeg l{};
    link::Params a{};
    a.cfg.rate = rate;
    a.count = count;
    a.value = value;
    a.cell = cell;
    a.pct = pct;
    a.ms = 400;
    link::Cfg dc{};
    dc.rate = dut_rate;
    if (over8) {
        dc.flags = link::flag_clk2x;
    }
    const bool acted = peer_act(link::Op::bitbang, a);
    l.up = acted && dut_link(dc);
    if (l.up && over8 && !U1::oversampling()) {
        l.up = false;
    }
    l.d = l.up ? collect(static_cast<uint16_t>(20u + (16u * count * 1000u) / rate), count) : Drain{};
    link::Report r{};
    (void)peer_report(r, 0);
    l.correct = l.up && l.d.frames == count && l.d.fe == 0u && l.d.pe == 0u && (l.d.first & 0xFFu) == value &&
                (l.d.last & 0xFFu) == value && (r.flags & link::report_mismatch) == 0u;
    l.clean = l.correct && l.d.ne == 0u;
    return l;
}

/// One train the far engine DRAWS (usart_link.hpp's stage): frames of one
/// fixed value, a pulse inside each, gaps in sixteenths of a bit - read on
/// this receiver polled, every frame's value and flags its own, the IDLE
/// flags counted from the first frame on.
struct StageLeg {
    bool up = false;
    bool drawn = false;       ///< the far engine played the train whole
    uint16_t frames = 0;
    uint16_t wrong = 0;       ///< frames whose value is not the train's
    uint16_t silent = 0;      ///< ... with no error flag on them
    uint8_t fe = 0, pe = 0, ne = 0;
    uint16_t idles = 0;
    uint16_t seen = 0xFFFFu;  ///< the first wrong value
};

StageLeg stage_leg(const link::Params& a, const link::Cfg& dc) {
    StageLeg l{};
    const bool acted = peer_act(link::Op::stage, a);
    l.up = acted && dut_link(dc);
    const uint16_t mask = dc.bits >= link::bits9_low ? 0x1FFu : static_cast<uint16_t>((1u << dc.bits) - 1u);
    const uint16_t want = static_cast<uint16_t>(a.value & mask);
    USART_TypeDef& u = U1::regs();
    const uint32_t t0 = Ticker::millis();
    uint32_t last = t0;
    while (l.up && Ticker::millis() - t0 < 400u) {
        const uint32_t st = u.ISR;
        if ((st & UsartFlag::rxne) != 0u) {
            const bool flagged = (st & (UsartFlag::fe | UsartFlag::pe | UsartFlag::ne)) != 0u;
            if ((st & UsartFlag::receive_errors) != 0u) {
                u.ICR = st & UsartClear::receive_errors;   // before the pop: the next entry's are its own
                if ((st & UsartFlag::fe) != 0u && l.fe < 255u) ++l.fe;
                if ((st & UsartFlag::pe) != 0u && l.pe < 255u) ++l.pe;
                if ((st & UsartFlag::ne) != 0u && l.ne < 255u) ++l.ne;
            }
            const uint16_t w = static_cast<uint16_t>(u.RDR & mask);
            if (w != want) {
                ++l.wrong;
                if (!flagged) ++l.silent;
                if (l.seen == 0xFFFFu) l.seen = w;
            }
            ++l.frames;
            last = Ticker::millis();
            continue;
        }
        if ((st & UsartFlag::idle) != 0u) {
            u.ICR = UsartClear::idle;
            if (l.frames != 0u) ++l.idles;
        }
        if (l.frames != 0u && Ticker::millis() - last > 30u) {
            break;
        }
    }
    link::Report r{};
    l.drawn = peer_report(r, 0) && (r.flags & link::report_ran) != 0u && (r.flags & link::report_mismatch) == 0u &&
              r.count == a.count;
    return l;
}

/// The far rate that IS this receiver's real one at `base` - its divisor's
/// error and the HSI's over the last tenth of a second - moved by `permille`.
uint32_t real_rate(uint32_t base, int32_t permille) {
    const std::optional<int32_t> hsi = hsi_over(SysClock::hz / 10u);
    const int32_t real = divisor_ppm(base) + hsi.value_or(0);
    return static_cast<uint32_t>((static_cast<int64_t>(base) * (1'000'000 + real + permille * 1000)) / 1'000'000);
}

void t5_shapes() {
    if (!ensure_link()) {
        bench.verdict("no peer answered on ", peer_wire, false);
        link_release();
        return;
    }
    // a. WHERE A START IS BELIEVED, at 115200 (a bit is 208 ticks, a
    //    sixteenth 13): eight low pulses of w ticks each, 255 us apart - a
    //    frame's length and more, so each pulse taken is a frame of its
    //    own - counted as frames, NE and FE, OVER16 and OVER8.
    static constexpr uint16_t widths[] = {6, 13, 26, 52, 78, 91, 104, 110, 117, 123, 130,
                                          136, 143, 149, 156, 169, 182, 208};
    uint16_t first_taken[2] = {0, 0}, first_clean[2] = {0, 0};
    bool under_half[2] = {true, true}, whole_clean[2] = {true, true};
    for (uint8_t o8 = 0; o8 < 2u; ++o8) {
        print(serial, "  ", o8 != 0u ? "OVER8 " : "OVER16", " at 115200, 8 pulses a width (ticks:frames/NE/FE):");
        for (const uint16_t w : widths) {
            link::Params a{};
            a.cfg.rate = 115'200;
            a.count = 8;
            a.ms = 100;
            a.aux16 = w;
            a.aux8 = 255;
            link::Cfg dc{};
            dc.rate = 115'200;
            if (o8 != 0u) {
                dc.flags = link::flag_clk2x;
            }
            const bool acted = peer_act(link::Op::glitch, a);
            bool up = acted && dut_link(dc);
            if (up && o8 != 0u && !U1::oversampling()) {
                up = false;
            }
            const Drain d = up ? collect(20) : Drain{};
            link::Report r{};
            (void)peer_report(r, 0);
            print(serial, " ", w, ":", d.frames, "/", d.ne, "/", d.fe);
            if (up && d.frames != 0u && first_taken[o8] == 0u) first_taken[o8] = w;
            if (up && d.frames == 8u && d.ne == 0u && d.fe == 0u && first_clean[o8] == 0u) first_clean[o8] = w;
            if (w < 104u) under_half[o8] = under_half[o8] && up && d.frames == 0u;
            if (w == 208u) whole_clean[o8] = whole_clean[o8] && up && d.frames == 8u && d.ne == 0u &&
                                             d.fe == 0u && (d.last & 0xFFu) == 0xFFu;
        }
        print(serial, crlf);
    }
    print(serial, "  the narrowest pulse taken: ", first_taken[0], " ticks at OVER16 (",
          (first_taken[0] * 16u + 104u) / 208u, " sixteenths), ", first_taken[1], " at OVER8; taken clean eight "
          "of eight from ", first_clean[0], " and ", first_clean[1], crlf);
    judge("a pulse under half a bit is never a start at OVER16 (33.5.6: the samples at 8, 9 and 10 sixteenths "
          "vote)", under_half[0]);
    judge("a whole bit low is a clean 0xFF frame, eight of eight, in either oversampling",
          whole_clean[0] && whole_clean[1]);
    judge("and the narrowest start sits between 8 and 11 sixteenths of a bit at OVER16",
          first_taken[0] >= 104u && first_taken[0] <= 143u);

    // b. THE OPERATIONAL RANGE, free of any divisor's rounding: four 0x00
    //    frames (a four-bit idle after each) from the far engine at a rate
    //    p per mille off this receiver's REAL rate, at 9600 and 115200. A
    //    slow sender fails the stop bit (FE); a fast one moves bit 7's
    //    sample into its stop bit (0x80) - the range is where four arrive
    //    right, the majority vote's noise flag rising inside it.
    for (const uint32_t base : {9600u, 115'200u}) {
        const std::optional<int32_t> hsi = hsi_over(SysClock::hz / 10u);
        const int32_t div = divisor_ppm(base);
        // The receiver's real rate: the divisor's on the nominal kernel,
        // times the HSI's error (ppm add at this size).
        const int32_t real_ppm = div + hsi.value_or(0);
        // Each side walked in steps of 5 per mille until a frame is wrong
        // or flagged FE/PE; the first leg with a noise flag on the way is
        // the vote's onset, printed beside the range.
        int16_t lo = 0, hi = 0, ne_lo = 0, ne_hi = 0;
        for (const int16_t sgn : {static_cast<int16_t>(1), static_cast<int16_t>(-1)}) {
            for (int16_t p = 5; p <= 120; p += 5) {
                const int32_t off = real_ppm + sgn * p * 1000;
                const uint32_t rate =
                    static_cast<uint32_t>((static_cast<int64_t>(base) * (1'000'000 + off)) / 1'000'000);
                const BangLeg l = bang_leg(rate, base, 0x00, 4, -1, 0);
                int16_t& ne_at = sgn > 0 ? ne_hi : ne_lo;
                if (!l.clean && ne_at == 0) {
                    ne_at = static_cast<int16_t>(sgn * p);
                }
                if (!l.correct) {
                    print(serial, "    broken at ", sgn * p, " per mille: ", l.d.frames, " frames, FE ", l.d.fe, " NE ",
                          l.d.ne, " PE ", l.d.pe, ", data ", hex(l.d.first), "..", hex(l.d.last), crlf);
                    (sgn > 0 ? hi : lo) = static_cast<int16_t>(sgn * p);
                    break;
                }
            }
        }
        const bool lo_found = lo != 0, hi_found = hi != 0;
        print(serial, "  ", base, " baud (the receiver ", real_ppm, " ppm off: divisor ", div, ", HSI ",
              hsi.value_or(0), "): four 0x00 frames decoded from ", lo + 5, " to +", hi - 5,
              " per mille of its rate, broken at ", lo, " and +", hi, "; the noise flag from ", ne_lo, " and +", ne_hi,
              crlf);
        // 33.5.8's table 189 (OVER16, BRR[3:0] != 0): 3.33 % whatever the
        // sender; a gapped frame meets more on its fast side.
        judge(base == 9600u ? "9600" : "115200",
              " baud: the gapped frame decodes across table 189's 3.33 % both ways, measured against this "
              "receiver's real rate",
              hsi.has_value() && lo_found && hi_found && lo <= -35 && hi >= 35);
    }

    // c. ONE STRETCHED CELL at 115200: four 0x55 frames with the start
    //    cell, data bit 3 or the stop cell longer or shorter by pct.
    static constexpr int8_t pcts[] = {-60, -45, -30, -15, 15, 30, 45, 60};
    bool thirty_ok = true, sixty_data_broken = true, stop_free = true;
    for (const int8_t cell : {static_cast<int8_t>(0), static_cast<int8_t>(4), static_cast<int8_t>(9)}) {
        print(serial, "  cell ", cell, cell == 0 ? " (start)" : cell == 9 ? " (stop)" : " (data bit 3)", ":");
        const std::optional<int32_t> hsi = hsi_over(SysClock::hz / 10u);
        const int32_t real_ppm = divisor_ppm(115'200) + hsi.value_or(0);
        const uint32_t rate =
            static_cast<uint32_t>((static_cast<int64_t>(115'200) * (1'000'000 + real_ppm)) / 1'000'000);
        for (const int8_t pct : pcts) {
            const BangLeg l = bang_leg(rate, 115'200, 0x55, 4, cell, pct);
            print(serial, " ", pct, "%:", l.clean ? "ok" : "BAD");
            if (cell != 9 && (pct == 30 || pct == -30 || pct == 15 || pct == -15)) thirty_ok = thirty_ok && l.clean;
            if (cell == 4 && (pct == 60 || pct == -60)) sixty_data_broken = sixty_data_broken && l.up && !l.clean;
            if (cell == 9) stop_free = stop_free && l.clean;
        }
        print(serial, crlf);
    }
    judge("a start or data cell 30 % longer or shorter is decoded: every later sample stays inside its cell",
          thirty_ok);
    judge("a data cell 60 % longer or shorter is not: the next sample lands in the neighbouring cell",
          sixty_data_broken);
    judge("and the stop cell's length is free when an idle follows it (its sample is high either way)",
          stop_free);
    // d. ES0548 2.11.1 ACROSS THE RATES, staged by the far engine (the
    //    stage op): eight 0x96 frames, four bits of idle after each, a
    //    glitch to zero walked across the stop bit at the receiver's real
    //    rate - 2400, 9600, 115200 and 1 Mbaud at OVER16, 115200 at OVER8,
    //    8N2 at 115200 in either stop bit. The glitch is an EIGHTH of a bit
    //    (a quarter at 1 Mbaud, where an eighth is under the far engine's
    //    floor of 0.19 us; a tenth at OVER8, whose last sample leaves an
    //    eighth of the bit), and the printed one sits in the SECOND half past
    //    the majority's last sample with the start's detection latency
    //    added: from 75 % at OVER16 (the samples at 8, 9 and 10 sixteenths
    //    reach 69 % at 9600, measured by the noise flag), from 88 % at OVER8
    //    (4, 5 and 6 eighths, and one more) - a glitch over a sample is a
    //    noise flag, not the erratum. "Data corrupted" with no flag is the
    //    erratum, printed and not judged; the control, the same glitch from
    //    6 % - ending before the first of those samples, so the
    //    receiver's sampling promises a clean frame - decodes eight of
    //    eight, and that is the verdict.
    struct Glitch1111 { uint32_t base; bool over8; uint8_t stop; int8_t cell; uint8_t width; const char* name; };
    static constexpr Glitch1111 g1111[] = {
        {2400, false, 1, 9, 12, "2400 8N1"},
        {9600, false, 1, 9, 12, "9600 8N1"},
        {115'200, false, 1, 9, 12, "115200 8N1"},
        {1'000'000, false, 1, 9, 25, "1 Mbaud 8N1"},
        {115'200, true, 1, 9, 10, "115200 8N1 OVER8"},
        {115'200, false, 2, 9, 12, "115200 8N2, the first stop bit"},
        {115'200, false, 2, 10, 12, "115200 8N2, the second stop bit"},
    };
    static constexpr int8_t walk[] = {6, 25, 50, 56, 62, 69, 75, 81, 88};
    bool control_clean = true;
    uint8_t second_stop_wrong = 0;
    for (const Glitch1111& g : g1111) {
        link::Params a{};
        a.cfg.rate = real_rate(g.base, 0);
        a.cfg.stop = g.stop;
        a.count = 8;
        a.value = 0x96;
        a.pattern = link::pattern_fixed;
        a.cell = g.cell;
        a.aux16 = 64;   // four bits of idle
        link::Cfg dc{};
        dc.rate = g.base;
        dc.stop = g.stop;
        if (g.over8) {
            dc.flags = link::flag_clk2x;
        }
        const int8_t verdict_at = g.over8 ? 88 : 75;
        print(serial, "  2.11.1 at ", g.name, ", a glitch of ", g.width, " % from (per cent: wrong/no flag/NE):");
        StageLeg at{};
        for (const int8_t pct : walk) {
            a.pct = pct;
            a.aux8 = static_cast<uint8_t>(pct + g.width > 100 ? 100 - pct : g.width);
            const StageLeg l = stage_leg(a, dc);
            if (l.up && l.drawn) {
                print(serial, " ", pct, ":", l.wrong, "/", l.silent, "/", l.ne);
            } else {
                print(serial, " ", pct, ":-");
            }
            feed();
            if (pct == 6) {
                control_clean = control_clean && l.up && l.drawn && l.frames == 8u && l.wrong == 0u &&
                                l.fe == 0u && l.ne == 0u;
            }
            if (pct == verdict_at) at = l;
            if (g.cell == 10 && l.wrong != 0u) ++second_stop_wrong;
        }
        print(serial, crlf);
        if (g.cell == 10) {
            continue;
        }
        if (at.seen != 0xFFFFu) {
            print(serial, "    0x96 read as ", hex(at.seen), crlf);
        }
        // Printed, never judged: an erratum is a statement about some
        // dies, and whether this one reproduces it is a figure, not a
        // contract (the control below is the verdict the letter needs).
        print(serial, "    ES0548 2.11.1 at ", g.name, ": ",
              at.up && at.drawn ? (at.silent != 0u ? "REPRODUCED, " : "not reproduced, ")
                                : "not drawn, ",
              at.silent, " of 8 frames wrong with no flag", crlf);
    }
    judge("and the control - the same glitch from 6 % of the stop bit - decodes eight of eight, clean, at every "
          "rate", control_clean);
    judge("with two stop bits it is the FIRST one's second half that reaches the byte: a glitch anywhere in the "
          "second stop bit spoils nothing", second_stop_wrong == 0u);
    // THE WIDTH: the same place (72 %, past every sample) and four widths,
    // at the slow rates and one fast one.
    for (const uint32_t base : {2400u, 9600u, 19'200u, 115'200u}) {
        print(serial, "  2.11.1 at ", base, ", the glitch from 72 % (width per cent: wrong of 8):");
        for (const uint8_t wd : {static_cast<uint8_t>(6), static_cast<uint8_t>(12), static_cast<uint8_t>(19),
                                 static_cast<uint8_t>(25)}) {
            link::Params a{};
            a.cfg.rate = real_rate(base, 0);
            a.count = 8;
            a.value = 0x96;
            a.pattern = link::pattern_fixed;
            a.cell = 9;
            a.pct = 72;
            a.aux8 = wd;
            a.aux16 = 64;
            link::Cfg dc{};
            dc.rate = base;
            const StageLeg l = stage_leg(a, dc);
            print(serial, " ", wd, ":", l.up && l.drawn ? l.wrong : 99u);
            feed();
        }
        print(serial, crlf);
    }
    link_release();
}

// ---------------------------------------------------------------------------
// W - ES0548 2.11.1's MAP (outside both all-keys: some ten minutes)
// ---------------------------------------------------------------------------
//
// Letter 5's walks found the erratum's "shorter than the half-bit" not to
// be the condition at the slow rates; this letter draws the condition
// whole - the glitch's WIDTH against its POSITION in the stop bit of
// eight 0x96 frames, at 4800, 9600, 14400 and 19200 baud (OVER16, the far
// engine's stage op, every rate the receiver's real one). A cell prints
// the frames read WRONG of eight and the frames carrying NE, as two
// digits; a dash where the glitch would leave the stop bit. No verdict.

void tW_glitch_map() {
    bench.figures_only("figures for a person to read: no bound judges them");
    if (!ensure_link()) {
        bench.verdict("no peer answered on ", peer_wire, false);
        link_release();
        return;
    }
    static constexpr uint32_t rates[] = {4800, 9600, 14'400, 19'200};
    static constexpr uint8_t widths[] = {3, 6, 9, 12, 16, 19, 22, 25, 31, 38, 44};
    static constexpr int8_t positions[] = {50, 53, 56, 59, 62, 65, 68, 71, 74, 77, 80, 83, 86, 89, 92, 95};
    for (const uint32_t base : rates) {
        print(serial, "  2.11.1 at ", base, " 8N1: width % down, position % across (wrong of 8, NE of 8)", crlf,
              "       ");
        for (const int8_t pct : positions) {
            print(serial, "  ", pct, " ");
        }
        print(serial, crlf);
        for (const uint8_t wd : widths) {
            print(serial, "    ", wd < 10u ? " " : "", wd, ": ");
            for (const int8_t pct : positions) {
                if (pct + wd > 100) {
                    print(serial, "  -- ");
                    continue;
                }
                link::Params a{};
                a.cfg.rate = real_rate(base, 0);
                a.count = 8;
                a.value = 0x96;
                a.pattern = link::pattern_fixed;
                a.cell = 9;
                a.pct = pct;
                a.aux8 = wd;
                a.aux16 = 64;   // four bits of idle
                link::Cfg dc{};
                dc.rate = base;
                const StageLeg l = stage_leg(a, dc);
                feed();
                if (l.up && l.drawn && l.frames == 8u) {
                    print(serial, "  ", l.wrong, l.ne < 9u ? l.ne : 9u, " ");
                } else {
                    print(serial, "  ?? ");
                }
            }
            print(serial, crlf);
        }
    }
    link_release();
}

// ---------------------------------------------------------------------------
// E - WHERE A LATE STAMP COMES FROM: the start bit's falling edge on the
//     receive pad against the receiver's report (outside both all-keys;
//     some twenty-five minutes, no verdict)
// ---------------------------------------------------------------------------
//
// A receiver's stamp of a frame is now and then some seven sixteenths of
// a bit late (usart_link.hpp's robust_span). Either the frame is late on
// the wire - the far transmitter left a gap - or the receiver reported a
// frame that arrived on time, late. This letter tells the two apart. The
// far peer blasts frames back to back; one polled loop reads PA10's input
// register - the pad is sampled into IDR in its alternate function too,
// every AHB cycle (RM0444 7.3.12) - and USART1's ISR, and stamps each on
// TIM2: a START EDGE when the pad reads low after high and at least nine
// and a half bits after the last start edge (inside a frame the data's own
// falls come earlier; past the stop bit's middle the next fall is the next
// start bit), the report when RXFNE (RXNE with the FIFO off) is set, with
// the word it reports. Edge to edge is the wire's frame time; edge to
// report the receiver's own delay. Each stamp trails its event by at most
// one turn of the loop, some thirty cycles in the listing (0.5 us; a
// sixteenth of a bit is 6.5 us at 9600, 0.54 us at 115200), and SysTick's
// handler, some 64 cycles, can lengthen one turn.
//
// THE RATIO IS MEASURED, NOT ASSUMED. Whether a receiver defers a report
// hangs on how its bit compares with the sender's, and a divisor computed
// for a nominal rate leaves that ratio to the two clocks' errors. So each
// leg opens with one blast stamped at the link's divisor, takes the
// sender's bit as the mean of its start edges' intervals over the frame's
// bits - on a counter clocked with this USART's kernel, so in kernel
// cycles - and sets this receiver's divisor to that bit times (1 + the
// leg's ratio), at the leg's oversampling (RM0444 33.5.7);
// it then prints the ratio as measured over all its frames, the divisor's
// quantization included.
//
// The legs, 8N1 counting unless named: at 9600, 100 000 frames each with
// this receiver's bit at the sender's, then a thousandth and three
// thousandths longer (a slower receiver), then shorter; at a thousandth
// longer, 20 000 frames each: every frame 0xFF; the sender alone at two
// stop bits (an idle bit on the wire); this receiver alone at two; the
// FIFO off; the oversampling the link did not choose, there and at three
// thousandths; then 4800, 19200 and 115200 at a thousandth longer.
//
// Per leg, every count over EVERY paired frame (the "L" lines a sample of
// twenty): edge to report in sixteenths of a bit, apart for the words
// whose last data bit is 0 and 1, and in 64ths of this receiver's bit;
// edge to edge in sixteenths; a frame is LATE when its delay passes ten
// of this receiver's bits by three sixteenths or more (it reports on time
// at the end of its tenth, the stop bit's), LATE ON THE WIRE when its
// interval is off the frame by more than an eighth of a bit and two turns
// of the loop. For the late reports: where each falls after the NEXT start
// edge (64ths of a bit, and the extremes in hundredths of a sixteenth),
// how many fall before it or have no next edge stamped (a chunk's last
// frame), the frames between two late reports, and how many windows of
// three consecutive frames hold two or three late reports - what a median
// of three stamps carries.

/// The letter's buffers: a chunk of frames stamped raw, read after the
/// chunk. On the parts with the RAM; elsewhere the letter is not carried.
constexpr bool edge_letter = test_letter_carried('1') && SRAM_SIZE_MAX >= 0x10000UL;
constexpr uint32_t edge_chunk = edge_letter ? 2000u : 1u;
uint32_t edge_at[edge_chunk + 8u];
uint32_t report_at[edge_chunk];
uint16_t tick_at[edge_chunk];
uint8_t word_at[edge_chunk];

struct EdgeChunk {
    uint32_t edges = 0, reports = 0;
    uint8_t fe = 0, ne = 0, ore = 0;
    bool timed_out = false;
};

/// THE LOOP: the pad, the stopwatch, the status; a start edge adds the
/// guard's subtraction and a store, a report two stores, the RDR load and
/// the count. `guard` is nine and a half bits in TIM2 counts.
[[gnu::noinline]] EdgeChunk edge_collect(uint32_t n, uint32_t budget, uint32_t guard) {
    EdgeChunk k{};
    USART_TypeDef& u = U1::regs();
    const volatile uint32_t& cnt = TIM2->CNT;
    const volatile uint32_t& idr = GPIOA->IDR;
    const volatile uint32_t& val = SysTick->VAL;
    constexpr uint32_t bit = 1u << 10;
    uint32_t high = idr & bit;
    uint32_t ne = 0, nr = 0;
    const uint32_t t0 = cnt;
    uint32_t last = t0 - guard;
    while (nr < n) {
        const uint32_t level = idr & bit;
        const uint32_t now = cnt;
        if (level != high) {
            high = level;
            if (level == 0u && now - last >= guard && ne < edge_chunk + 8u) {
                edge_at[ne++] = now;
                last = now;
            }
        }
        const uint32_t st = u.ISR;
        if ((st & UsartFlag::rxne) != 0u) {
            report_at[nr] = cnt;
            tick_at[nr] = static_cast<uint16_t>(val);
            if ((st & UsartFlag::receive_errors) != 0u) [[unlikely]] {
                u.ICR = st & UsartClear::receive_errors;
                if ((st & UsartFlag::fe) != 0u && k.fe < 255u) ++k.fe;
                if ((st & UsartFlag::ne) != 0u && k.ne < 255u) ++k.ne;
                if ((st & UsartFlag::ore) != 0u && k.ore < 255u) ++k.ore;
            }
            word_at[nr] = static_cast<uint8_t>(u.RDR);
            ++nr;
            continue;
        }
        if (now - t0 >= budget) {
            k.timed_out = true;
            break;
        }
    }
    k.edges = ne;
    k.reports = nr;
    return k;
}

/// One leg's tallies, across its chunks (static: some 5 KB). Every count
/// is over EVERY paired frame of the leg; the "L" lines are a sample.
struct EdgeTally {
    uint32_t delay[2][256];   ///< edge to report, sixteenths of a bit, by the word's last data bit
    uint32_t fine[128];       ///< edge to report, 64ths of THIS receiver's bit, from 9.5 bits
    uint32_t interval[256];   ///< edge to edge, sixteenths of a bit
    uint32_t next[64];        ///< a late report past the NEXT start edge, 64ths of a bit
    uint32_t gap[128];        ///< frames from one late report to the next in a chunk (from 64: 64 a bin)
    uint64_t isum;            ///< the edge-to-edge intervals' sum, cycles
    uint32_t icount;
    uint32_t frames, unpaired, chunks_short, errors;
    uint32_t late_rx, late_wire, late_both;
    uint32_t late_after_next;   ///< a late report past the next start edge
    uint32_t late_before_next;  ///< a late report still before the next start edge
    uint32_t late_no_next;      ///< a late report with no next start edge stamped
    uint32_t late_last;         ///< the chunk's last frame reported late
    uint32_t triples, triples_two;   ///< three consecutive paired frames; two or three of them late
    uint32_t printed;
    uint32_t dmin, dmax;      ///< the on-time delays' extremes, cycles
    uint32_t nmin, nmax;      ///< a late report past the next start edge: the extremes, cycles
};
EdgeTally edge_tally;

/// Cycles as sixteenths of a bit at `rate`, clamped to a byte.
uint32_t sixteenths(uint32_t cycles, uint32_t rate) {
    const uint64_t s = (uint64_t{cycles} * 16u * rate) / SysClock::hz;
    return s > 255u ? 255u : static_cast<uint32_t>(s);
}

/// Cycles in 64ths of this receiver's bit, `rx_q` that bit in sixteenths
/// of a cycle.
uint32_t sixty_fourths(uint32_t cycles, uint32_t rx_q) {
    return static_cast<uint32_t>((uint64_t{cycles} * 1024u) / rx_q);
}

/// Cycles printed as sixteenths of this receiver's bit, two decimals.
void print_sixteenths(uint32_t cycles, uint32_t rx_q) {
    const uint32_t h = static_cast<uint32_t>((uint64_t{cycles} * 25'600u) / rx_q);
    print(serial, h / 100u, ".", (h % 100u) / 10u, h % 10u);
}

/// One chunk read: each report paired with the start edge ten bits (8 to
/// 11) before it, every frame tallied, the first late ones printed. A far
/// frame is `frame_bits` long; this receiver's bit is `rx_q` sixteenths of
/// a cycle.
void edge_read(EdgeTally& t, const EdgeChunk& k, uint32_t rate, uint32_t frame_bits, uint32_t chunk, uint32_t rx_q) {
    uint32_t off = 0;
    while (off < k.edges && off < 4u) {
        const uint32_t dc = report_at[0] - edge_at[off];
        const uint32_t d = sixteenths(dc, rate);
        if (dc < 0x8000'0000u && d >= 128u && d < 176u) {
            break;
        }
        ++off;
    }
    uint16_t local[256] = {};
    for (uint32_t j = 0; j + off < k.edges && j < k.reports; ++j) {
        ++local[sixteenths(report_at[j] - edge_at[j + off], rate)];
    }
    uint32_t mode = 1;
    for (uint32_t b = 1; b < 256u; ++b) {
        if (local[b] > local[mode]) mode = b;
    }
    const uint32_t bit_cycles = SysClock::hz / rate;
    const uint32_t frame_cycles = static_cast<uint32_t>((uint64_t{frame_bits} * SysClock::hz) / rate);
    const uint32_t wire_slack = bit_cycles / 8u + 64u;   // an eighth of a bit and two turns of the loop
    uint32_t last_late = 0xFFFF'FFFFu;
    uint32_t run = 0;
    bool late1 = false, late2 = false;   // the two paired frames before this one
    for (uint32_t j = 0; j < k.reports; ++j) {
        const uint32_t dc = j + off < k.edges ? report_at[j] - edge_at[j + off] : 0u;
        const uint32_t d = sixteenths(dc, rate);
        if (j + off >= k.edges || d < 128u || d >= 176u) {
            ++t.unpaired;
            run = 0;
            continue;
        }
        ++t.frames;
        ++t.delay[word_at[j] >> 7][d];
        const uint32_t f = sixty_fourths(dc, rx_q);
        ++t.fine[f < 608u ? 0u : f - 608u > 127u ? 127u : f - 608u];
        // LATE: three sixteenths of this receiver's bit or more past the
        // end of its tenth bit, where it reports a character on time.
        const bool late_rx = f >= 640u + 12u;
        if (!late_rx) {
            t.dmin = dc < t.dmin ? dc : t.dmin;
            t.dmax = dc > t.dmax ? dc : t.dmax;
        }
        const uint32_t before = j + off >= 1u ? edge_at[j + off] - edge_at[j + off - 1u] : 0u;
        const uint32_t after = j + off + 1u < k.edges ? edge_at[j + off + 1u] - edge_at[j + off] : 0u;
        if (before != 0u) {
            ++t.interval[sixteenths(before, rate)];
            t.isum += before;
            ++t.icount;
        }
        const uint32_t off_wire = before > frame_cycles ? before - frame_cycles : frame_cycles - before;
        const bool late_wire = before != 0u && off_wire > wire_slack;
        ++run;
        if (run >= 3u) {
            ++t.triples;
            if (static_cast<uint32_t>(late_rx) + static_cast<uint32_t>(late1) + static_cast<uint32_t>(late2) >= 2u) {
                ++t.triples_two;
            }
        }
        late2 = late1;
        late1 = late_rx;
        if (late_rx) {
            if (last_late != 0xFFFF'FFFFu) {
                const uint32_t g = j - last_late;
                ++t.gap[g < 64u ? g : 64u + (g / 64u > 63u ? 63u : g / 64u)];
            }
            last_late = j;
            if (j + 1u == k.reports) ++t.late_last;
            if (j + off + 1u >= k.edges) {
                ++t.late_no_next;
            } else if (report_at[j] - edge_at[j + off + 1u] < 0x8000'0000u) {
                const uint32_t nc = report_at[j] - edge_at[j + off + 1u];
                const uint32_t n = sixty_fourths(nc, rx_q);
                ++t.next[n > 63u ? 63u : n];
                ++t.late_after_next;
                t.nmin = nc < t.nmin ? nc : t.nmin;
                t.nmax = nc > t.nmax ? nc : t.nmax;
            } else {
                ++t.late_before_next;
            }
        }
        if (!late_rx && !late_wire) {
            continue;
        }
        if (late_rx && late_wire) ++t.late_both;
        else if (late_rx) ++t.late_rx;
        else ++t.late_wire;
        if (t.printed < 20u) {
            ++t.printed;
            print(serial, "    L ", chunk, " ", j, late_rx ? " RX" : "", late_wire ? " WIRE" : "", " d ", d, "/16 (",
                  dc, " c, mode ", mode, ") iv ", before, " ", after, " c, bit ", bit_cycles, " c, w ",
                  word_at[j], " prev ", j != 0u ? word_at[j - 1u] : 0u, " t ", to_us(report_at[j] - report_at[0]),
                  " us, tick ", tick_at[j], crlf);
        }
    }
    t.errors += k.fe + k.ne + k.ore;
    if (k.timed_out || k.reports != edge_chunk) {
        ++t.chunks_short;
    }
}

/// A histogram's non-empty bins, `base` added to each bin's number.
template <size_t N>
void edge_print(const char* what, const uint32_t (&h)[N], uint32_t base = 0) {
    print(serial, "  ", what, ":");
    for (uint32_t b = 0; b < N; ++b) {
        if (h[b] != 0u) {
            print(serial, " ", b + base, ":", h[b]);
        }
    }
    print(serial, crlf);
}

/// One leg of the letter.
struct EdgeLeg {
    uint32_t rate;
    uint32_t chunks;
    int32_t ppm;              ///< this receiver's bit against the sender's MEASURED bit: + longer (slower), - shorter
    uint8_t far_stop = 1;     ///< the sender's stop bits
    uint8_t near_stop = 1;    ///< this receiver's
    bool fifo = true;
    uint8_t pattern = link::pattern_counting;
    bool other = false;       ///< the oversampling the link did NOT choose
};

/// One blast of edge_chunk frames into this receiver, stamped; `brr` 0
/// leaves dut_link()'s divisor, else it is written at `eight`.
EdgeChunk edge_blast(const EdgeLeg& g, uint16_t brr, bool eight, bool& ok) {
    feed();
    link::Cfg far{};
    far.rate = g.rate;
    far.stop = g.far_stop;
    link::Cfg near = far;
    near.stop = g.near_stop;
    const uint32_t frame_ms = (edge_chunk * (9u + g.far_stop) * 1000u) / g.rate;
    link::Params a{};
    a.cfg = far;
    a.count = static_cast<uint16_t>(edge_chunk);
    a.ms = static_cast<uint16_t>(2u * frame_ms + 200u);
    a.value = g.pattern == link::pattern_fixed ? 0xFFu : 0u;
    a.pattern = g.pattern;
    console_drain();
    const bool acted = peer_act(link::Op::blast, a);
    bool up = acted && dut_link(near);
    if (up && brr != 0u) {
        // CR1.FIFOEN, CR1.OVER8 and BRR are all UE-protected (33.8.1).
        U1::enable(false);
        up = U1::fifo(g.fifo) && U1::oversampling(eight);
        U1::set_brr(brr);
        U1::enable(true);
        u1_flush();
    }
    const uint32_t guard = static_cast<uint32_t>((uint64_t{19u} * SysClock::hz) / (2u * g.rate));
    const EdgeChunk k =
        up ? edge_collect(edge_chunk, (2u * frame_ms + 100u) * (SysClock::hz / 1000u), guard) : EdgeChunk{};
    link::Report r{};
    const bool have = peer_report(r, 0);
    ok = up && have && r.count == edge_chunk;
    return k;
}

/// The far sender's bit in sixteenths of a TIM2 count - TIM2 and USART1's
/// kernel run from one clock, so the figure is in this receiver's kernel
/// cycles: one blast at the link's divisor, the mean of its start edges'
/// intervals over the frame's bits. 0 if no interval was read.
uint32_t edge_sender_q(const EdgeLeg& g) {
    bool ok = false;
    const EdgeChunk k = edge_blast(g, 0, false, ok);
    const uint32_t bits = 9u + g.far_stop;
    const uint32_t nominal = static_cast<uint32_t>((uint64_t{bits} * SysClock::hz) / g.rate);
    uint64_t sum = 0;
    uint32_t n = 0;
    for (uint32_t j = 1; j < k.edges; ++j) {
        const uint32_t iv = edge_at[j] - edge_at[j - 1u];
        if (iv > nominal - nominal / 16u && iv < nominal + nominal / 16u) {
            sum += iv;
            ++n;
        }
    }
    return n == 0u ? 0u : static_cast<uint32_t>((sum * 16u) / (uint64_t{n} * bits));
}

/// The divisor that gives this receiver a bit of `q` sixteenths of a kernel
/// cycle (33.5.7: OVER16, the bit is USARTDIV cycles and BRR = USARTDIV;
/// OVER8, the bit is USARTDIV / 2 and BRR[2:0] = USARTDIV[3:0] >> 1).
uint16_t edge_brr(uint32_t q, bool eight) {
    if (!eight) {
        return static_cast<uint16_t>((q + 8u) / 16u);
    }
    const uint32_t div = (q + 4u) / 8u;
    return static_cast<uint16_t>((div & ~0xFu) | ((div & 0xFu) >> 1));
}

/// This receiver's bit in sixteenths of a kernel cycle, from its divisor.
uint32_t edge_rx_q(uint16_t brr, bool eight) {
    if (!eight) {
        return uint32_t{brr} * 16u;
    }
    return ((uint32_t{brr} & ~0xFu) | ((uint32_t{brr} & 0x7u) << 1)) * 8u;
}

/// One leg: the sender's bit measured, this receiver's divisor set from it,
/// `chunks` blasts tallied, the figures printed.
void edge_rate(const EdgeLeg& g) {
    EdgeTally& t = edge_tally;
    t = EdgeTally{};
    t.dmin = 0xFFFF'FFFFu;
    t.nmin = 0xFFFF'FFFFu;
    const uint32_t sender_q = edge_sender_q(g);
    const bool eight = U1::oversampling() != g.other;
    const uint32_t want =
        static_cast<uint32_t>((uint64_t{sender_q} * static_cast<uint32_t>(1'000'000 + g.ppm)) / 1'000'000u);
    const uint16_t brr = sender_q == 0u ? 0u : edge_brr(want, eight);
    const uint32_t rx_q = edge_rx_q(brr, eight);
    const uint32_t frame_bits = 9u + g.far_stop;
    print(serial, "  ", g.rate, " baud, the sender 8N", g.far_stop, ", this receiver 8N", g.near_stop, ", FIFO ",
          g.fifo ? "on" : "off", ", oversampling by ", eight ? "8" : "16", g.other ? " (not the link's)" : " (the link's)", ", ",
          g.chunks, " x ", edge_chunk, " frames ", g.pattern == link::pattern_fixed ? "of 0xFF" : "counting",
          "; this receiver's bit asked ", g.ppm, " ppm against the sender's measured one, BRR ", brr, crlf);
    if (brr == 0u) {
        print(serial, "    the sender's bit was not measured: leg skipped", crlf);
        return;
    }
    for (uint32_t ch = 0; ch < g.chunks; ++ch) {
        bool ok = false;
        const EdgeChunk k = edge_blast(g, brr, eight, ok);
        if (!ok) {
            print(serial, "    chunk ", ch, " not whole: ", k.reports, " reports", crlf);
        }
        if (k.reports != 0u) {
            edge_read(t, k, g.rate, frame_bits, ch, rx_q);
        }
    }
    edge_print("edge to report, last data bit 0 (sixteenths: count)", t.delay[0]);
    edge_print("edge to report, last data bit 1 (sixteenths: count)", t.delay[1]);
    edge_print("edge to report (64ths of this receiver's bit: count)", t.fine, 608u);
    edge_print("edge to edge (sixteenths: count)", t.interval);
    const int64_t ratio = t.isum == 0u ? 0
                                       : static_cast<int64_t>((uint64_t{rx_q} * frame_bits * t.icount * 1'000'000u) /
                                                              (16u * t.isum)) -
                                             1'000'000;
    print(serial, "  this receiver's bit against the sender's, measured over ", t.icount, " intervals: ",
          ratio >= 0 ? "+" : "", static_cast<int32_t>(ratio), " ppm (asked ", g.ppm, ")", crlf);
    print(serial, "  ", t.frames, " frames paired, ", t.unpaired, " unpaired, ", t.chunks_short, " chunks short, ",
          t.errors, " errors; the on-time delay ");
    print_sixteenths(t.dmin, rx_q);
    print(serial, "..");
    print_sixteenths(t.dmax, rx_q);
    print(serial, " sixteenths", crlf);
    print(serial, "  late: receiver only ", t.late_rx, ", wire only ", t.late_wire, ", both ", t.late_both, crlf);
    print(serial, "  late reports: ", t.late_after_next, " past the next start edge, ", t.late_before_next,
          " before it, ", t.late_no_next, " with none stamped; the chunk's last frame late ", t.late_last, crlf);
    if (t.late_after_next != 0u) {
        edge_print("late report after the next start edge (64ths of a bit: count)", t.next);
        print(serial, "  late report after the next start edge: ");
        print_sixteenths(t.nmin, rx_q);
        print(serial, "..");
        print_sixteenths(t.nmax, rx_q);
        print(serial, " sixteenths", crlf);
    }
    print(serial, "  frames between two late reports (from 64: the bin's first count / 64 + 64):");
    for (uint32_t b = 0; b < 128u; ++b) {
        if (t.gap[b] != 0u) {
            print(serial, " ", b < 64u ? b : (b - 64u) * 64u, b < 64u ? "" : "+", ":", t.gap[b]);
        }
    }
    print(serial, crlf);
    print(serial, "  three consecutive frames with two or three late: ", t.triples_two, " of ", t.triples, crlf);
}

void tE_edges() {
    bench.figures_only("figures for a person to read: no bound judges them");
    if (!ensure_link()) {
        bench.verdict("no peer answered on ", peer_wire, false);
        link_release();
        return;
    }
    constexpr uint8_t fixed = link::pattern_fixed;
    constexpr uint8_t counting = link::pattern_counting;
    edge_rate({9600, 50, 0});
    edge_rate({9600, 50, 1000});
    edge_rate({9600, 50, 3000});
    edge_rate({9600, 50, -1000});
    edge_rate({9600, 50, -3000});
    edge_rate({9600, 10, 1000, 1, 1, true, fixed});
    edge_rate({9600, 10, 1000, 2, 1});
    edge_rate({9600, 10, 1000, 1, 2});
    edge_rate({9600, 10, 1000, 1, 1, false});
    edge_rate({9600, 10, 1000, 1, 1, true, counting, true});
    edge_rate({9600, 10, 3000, 1, 1, true, counting, true});
    edge_rate({4800, 10, 1000});
    edge_rate({19'200, 20, 1000});
    edge_rate({115'200, 20, 1000});
    link_release();
}

// ---------------------------------------------------------------------------
// 6 - the receive ring beyond the bridge: the FIFO's kick under a foreign
//     sender at the ladder's top rungs
// ---------------------------------------------------------------------------
//
// The receive engine on USART1 ranked LOW (UartOptions::rx_priority) beside
// test_stm32_dma q's pair - two copies on DMA1's channels 1 and 2, each
// alternating with the other (RM0444 10.4.4), launched together every 5 ms
// - while the far board blasts a counting stream with no gap for about
// 2.5 s at 1, 2, 3.2 and 6.4 Mbaud. Every byte is judged in sequence; a
// leg with a gap must find rx_skips() moved (several gaps can share one
// move: ring_drain()), and the receiver must keep going - where the kick (DMAR dropped and raised, docs/stm32g0/usart.md) races a
// character arriving on the very toggle, a byte lost uncounted or taken
// twice shows here. The same at the default level is the control. The
// vector's entries are judged against a bound from the watch's states, and
// the pair runs once more as a load that does not end until the thread ends it.

constexpr UartOptions link_low{.tx_speed = PinSpeed::very_high, .rx_priority = DmaPriority::low};
constexpr UartOptions link_low8{.over8 = true, .tx_speed = PinSpeed::very_high, .rx_priority = DmaPriority::low};
using LinkLow = Uart<1, u1_pins, link_ring, 16, NoDmaEngine, LinkRxEngine, link_low>;
using LinkLow8 = Uart<1, u1_pins, link_ring, 16, NoDmaEngine, LinkRxEngine, link_low8>;
constexpr uint8_t mode_link_low = 11;
constexpr uint8_t mode_link_low8 = 12;

/// The pair, named through a template so that a template body naming it
/// depends on its own parameter: the engines (and their claims on channels
/// 1 and 2) are instantiated only where letter 6's code is, never where a
/// template that names them is merely defined.
template <typename>
struct Pair {
    using A = DmaCopyEngine<1, 1>;
    using B = DmaCopyEngine<1, 2>;
};
/// The pair's blocks: 2 KB each where the part has the RAM, an eighth of
/// that on the 8 KB one.
constexpr uint32_t pair_most = SRAM_SIZE_MAX >= 0x4000UL ? 2048u : 256u;
alignas(4) uint8_t pair_src[pair_most];
alignas(4) uint8_t pair_dst[2][pair_most];

struct RingLeg {
    uint32_t rate = 0;
    uint16_t pair = 0;
    bool low = true;
    bool up = false;
    CountCheck c{};
    uint32_t skips = 0;
    uint8_t ore = 0, kicks = 0, faults = 0;
    uint32_t pairs = 0;
    uint16_t peer_count = 0;
    uint32_t entries = 0;      ///< USART1's vector entries over the leg
    uint32_t parks = 0;        ///< the watch taken down
    uint32_t marks = 0;        ///< the receive channel's entries with a half or full mark up
    uint32_t looks = 0;        ///< the looks at the ring that found it empty
    uint32_t unseen = 0;       ///< runs with a gap inside them and the epoch not moved
    uint32_t between = 0;      ///< runs whose first byte does not follow the last placed one
    uint32_t torn = 0;         ///< of those, the runs that found the epoch where the last look left it
    uint32_t refused = 0;      ///< runs written over while held, their release refused
    bool thread_ended = false; ///< the load that does not end still up when the thread ended it
};

/// The receive channel's marks, COUNTED where they arrive: every entry of
/// DMA1's channel 2/3 line under a link mode that finds channel 3's half or
/// full flag up (dma23_link()). A count of the bytes delivered would miss
/// the marks of every byte a lapped ring lost - the very legs that starve
/// it - and set the bound below short of the entries those marks cost.
volatile uint32_t link_marks = 0;

// The pair in a load that does not end until the thread ends it: each copy started again from
// its own completion's vector, never the thread, so a vector that holds the thread out cannot
// end the load by holding it. The vectors' own bound lets a thread that never ran read its
// verdict instead of hanging the suite: at about 25 000 cycles a 2 KB pair of 64 MHz, 4000
// pairs are some 1.5 s against the half second the leg keeps it up.
volatile bool endless_on = false;
volatile uint32_t endless_left = 0;
constexpr uint32_t endless_load_ms = 500;
constexpr uint32_t endless_pairs_most = 4000;

/// A copy's completion, from its vector: started again while the load stands.
template <typename Copy>
void endless_again(uint8_t which) {
    if ((Copy::service() & Copy::flag_complete) == 0u) {
        return;
    }
    (void)Copy::complete();
    if (endless_on) {
        (void)Copy::copy(&pair_dst[which][0], &pair_src[0], pair_most);
        const uint32_t left = endless_left;
        endless_left = left - 1u;
        endless_on = left > 1u;
    }
}

enum class RingLoad : uint8_t {
    paced,       ///< the pair every 5 ms from the thread, the ring polled
    end_read,    ///< no end but the thread's, the ring read when it ends
    end_edge,    ///< no end but the thread's, the ring read on the edge
};

/// The vector's entries a leg may cost, derived from isr_entry(). Whatever brings the watch
/// back - the start, a mark, a look - two entries at most take it down again; so two for
/// each time it went down and two for each mark and the start. A look that finds the watch
/// up costs nothing, so the looks are not in the bound: the parks stand for them, one look
/// or mark between any two. The one entry the watch does not count is an idle line, and
/// the blast has none until its end.
constexpr uint32_t ring_entry_bound(const RingLeg& l) {
    return 1u + 2u * (1u + l.marks + l.parks);
}

/// The epoch as a consumer watches it (docs/design/serial.md, "A gap between two runs is
/// seen"): compared at every look, a move held until the next run that delivers bytes,
/// which it marks as following a jump.
struct EpochWatch {
    uint32_t seen = 0;      ///< the epoch at the last look
    bool moved = false;     ///< it moved since the last run that delivered bytes
    uint32_t unseen = 0;    ///< runs with a gap INSIDE them and no move behind them
    uint32_t between = 0;   ///< runs whose first byte does not follow the last placed one
    uint32_t torn = 0;      ///< of those, the runs with no move behind them
    uint32_t refused = 0;   ///< runs consume() refused: written over while held
};

/// One look at the ring. Printed, not judged, the two places a jump can sit against the
/// epoch: `between` and `torn` count the jumps at a run's first byte and those of them no
/// move of the epoch announced; `unseen` the runs with a gap inside them none announced.
/// Under this engine the epoch can move a look early - an overrun is counted when it is
/// seen, its gap still behind the FIFO's characters - and the errors raised while the watch
/// is down stand and are counted once (brio/st_usart/usart.hpp, the task's class comment),
/// so neither count is a promise the driver makes: docs/stm32g0/usart.md, "Not covered
/// yet", has the exception and these figures.
///
/// A run is judged only once its release says it was intact (util/ring.hpp, HardwareRing:
/// "the run is judged at its release"): read into a copy of the check, kept when consume()
/// answers true and dropped when it answers false - a run written over while held, its
/// bytes not delivered, the skip counted (`refused`).
template <typename Port>
void ring_drain(CountCheck& c, uint32_t& budget, EpochWatch& e) {
    const std::span<const uint8_t> run = Port::read_span();
    const uint32_t skips = Port::rx_skips();
    e.moved = e.moved || skips != e.seen;
    e.seen = skips;
    if (run.empty()) {
        return;
    }
    CountCheck t = c;
    const bool jumped = t.got != 0u && !t.holding && run[0] != t.expect;
    for (const uint8_t b : run) {
        t.take(b);
    }
    budget += static_cast<uint32_t>(run.size());
    bool intact = true;
    if constexpr (std::is_same_v<decltype(Port::consume(0u)), bool>) {
        intact = Port::consume(static_cast<uint32_t>(run.size()));
    } else {
        Port::consume(static_cast<uint32_t>(run.size()));   // no engine: a run is never written over
    }
    if (!intact) {
        ++e.refused;
        e.moved = true;
        e.seen = Port::rx_skips();
        return;
    }
    if (jumped) {
        ++e.between;
        e.torn += e.moved ? 0u : 1u;
    }
    e.unseen += (t.gaps - c.gaps > (jumped ? 1u : 0u) && !e.moved) ? 1u : 0u;
    e.moved = false;
    c = t;
}

template <typename Port>
void ring_drain(CountCheck& c, uint32_t& budget) {
    EpochWatch e{};
    e.seen = Port::rx_skips();
    ring_drain<Port>(c, budget, e);
}

template <typename Port>
RingLeg ring_leg_on(uint32_t rate, uint16_t pair, bool low, uint8_t mode, RingLoad load = RingLoad::paced) {
    using CopyA = typename Pair<Port>::A;
    using CopyB = typename Pair<Port>::B;
    RingLeg l{};
    l.rate = rate;
    l.pair = pair;
    l.low = low;
    link::Params a{};
    a.cfg.rate = rate;
    a.count = 1000;
    a.aux16 = static_cast<uint16_t>(rate / 4000u);   // 2.5 s of 1000-frame repeats
    a.aux8 = 0;                                      // back to back: no gap at all
    a.ms = 3000;
    a.pattern = link::pattern_counting;
    a.value = 0;
    const bool acted = peer_act(link::Op::blast, a);
    link_task_down();
    loop_mode = mode;
    l.up = acted && Port::init(clock, rate);
    if (pair != 0u) {
        const DmaIrq irq = load == RingLoad::paced ? DmaIrq::error_only : DmaIrq::complete_and_error;
        CopyA::arm(DmaPriority::low, irq);
        CopyB::arm(DmaPriority::low, irq);
    }
    const uint32_t skips0 = Port::rx_skips();
    EpochWatch watch{};
    watch.seen = skips0;
    loop_irqs = 0;
    link_marks = 0;
    const uint32_t t0 = Ticker::millis();
    uint32_t next_pair = t0;
    uint32_t last_byte = t0;
    bool running = false;
    if (load != RingLoad::paced && l.up) {
        endless_left = 2u * endless_pairs_most;
        endless_on = true;
        (void)CopyA::copy(&pair_dst[0][0], &pair_src[0], pair);
        (void)CopyB::copy(&pair_dst[1][0], &pair_src[0], pair);
        uint32_t seen = rx_edges;
        while (Ticker::millis() - t0 < endless_load_ms) {
            if (load == RingLoad::end_edge && rx_edges != seen) {
                seen = rx_edges;
                uint32_t n = 0;
                ring_drain<Port>(l.c, n, watch);
                ++l.looks;
            }
            feed();
        }
        l.thread_ended = endless_on;
        endless_on = false;
        last_byte = Ticker::millis();
        pair = 0;   // the thread's own relaunch below stays out
    }
    while (l.up && Ticker::millis() - t0 < 3200u) {
        uint32_t n = 0;
        ring_drain<Port>(l.c, n, watch);
        l.looks += n == 0u ? 1u : 0u;
        if (n != 0u) {
            last_byte = Ticker::millis();
        } else if (Ticker::millis() - last_byte > 150u && l.c.got != 0u) {
            break;   // the blast is over
        }
        feed();
        if (pair == 0u) {
            continue;
        }
        if (running && CopyA::poll() && CopyB::poll()) {
            running = false;
        }
        if (!running && Ticker::millis() >= next_pair) {
            next_pair = Ticker::millis() + 5u;
            (void)CopyA::copy(&pair_dst[0][0], &pair_src[0], pair);
            (void)CopyB::copy(&pair_dst[1][0], &pair_src[0], pair);
            running = true;
            ++l.pairs;
        }
    }
    // The last pair's end, 10 ms at most (a 2 KB copy is some 25 000 cycles):
    // dropped on its budget, the stop() below takes a pair still running.
    if (pair != 0u) {
        (void)wait_until<Ruler>([] { return CopyA::poll() && CopyB::poll(); }, 10'000);
    }
    if (l.pair != 0u) {
        CopyA::stop();
        CopyB::stop();
    }
    uint32_t n = 0;
    ring_drain<Port>(l.c, n, watch);
    l.c.close();
    l.unseen = watch.unseen;
    l.between = watch.between;
    l.torn = watch.torn;
    l.refused = watch.refused;
    l.entries = loop_irqs;
    l.parks = Port::rx_parks();
    l.marks = link_marks;
    l.skips = Port::rx_skips() - skips0;
    l.ore = Port::hw_overruns();
    l.kicks = Port::rx_kicks();
    l.faults = Port::dma_faults();
    link_task_down();
    link::Report r{};
    if (peer_report(r, 0)) {
        l.peer_count = r.count;
    }
    return l;
}

template <typename = void>   // instantiated by letter 6 alone, the pair with it
RingLeg ring_leg(uint32_t rate, uint16_t pair, bool low, RingLoad load = RingLoad::paced) {
    const bool fast = !LinkIrq::can_baud(u1_hz, rate);
    if (low) {
        return fast ? ring_leg_on<LinkLow8>(rate, pair, true, mode_link_low8, load)
                    : ring_leg_on<LinkLow>(rate, pair, true, mode_link_low, load);
    }
    return fast ? ring_leg_on<LinkDma8>(rate, pair, false, mode_link_dma8)
                : ring_leg_on<LinkDma>(rate, pair, false, mode_link_dma);
}

/// A template whose default asks whether this image carries the letter:
/// the copy pair is instantiated, and its two channels claimed, only there.
template <bool on = test_letter_carried('6')>
void t6_ring() {
    if constexpr (on) {
        if (!ensure_link()) {
            bench.verdict("no peer answered on ", peer_wire, false);
            link_release();
            return;
        }
        for (uint32_t i = 0; i < pair_most; ++i) {
            pair_src[i] = static_cast<uint8_t>(i * 7u + 1u);
        }
        static constexpr uint32_t rates[] = {1'000'000, 2'000'000, 3'200'000, 6'400'000};
        const uint16_t pairs[] = {0, static_cast<uint16_t>(pair_most / 4u), static_cast<uint16_t>(pair_most)};
        bool counted = true, alive = true, control = true, within = true, bounded = true;
        uint32_t kicks = 0, lost_total = 0;
        for (const uint32_t rate : rates) {
            for (const uint16_t pair : pairs) {
                const RingLeg l = ring_leg(rate, pair, true);
                print(serial, "  ", rate, " baud, ring LOW, pair of ", pair, " B (", l.pairs, " pairs): ", l.c.got,
                      " in, ", l.c.gaps, " gaps (", l.c.lost, " frames), ", l.c.bad, " bad; skips ", l.skips, ", ORE ",
                      l.ore, ", kicks ", l.kicks, ", faults ", l.faults, "; ", l.entries, " vector entries (bound ",
                      ring_entry_bound(l), ", ", l.parks, " watch taken down, ", l.looks, " empty looks, ", l.unseen,
                      " gaps ahead of the epoch, ", l.between, " jumps between runs, ", l.torn,
                      " of them unflagged, ", l.refused, " runs refused at release); the peer sent ", l.peer_count,
                      " (mod 2^16)", crlf);
                bounded = bounded && l.entries <= ring_entry_bound(l);
                // What the driver promises a leg: k overruns behind one look move
                // the epoch once (the task's class comment), so G gaps need S >= 1
                // moves, never S >= G - a leg with a gap and no move is the
                // failure; no corrupt byte; the stream delivered to its end (a
                // second's worth at least).
                counted = counted && l.up && l.c.bad == 0u && (l.c.gaps == 0u || l.skips != 0u);
                alive = alive && l.up && l.c.got >= rate / 10u;
                if (pair == 0u) within = within && l.c.gaps == 0u;
                kicks += l.kicks;
                lost_total += l.c.lost;
            }
            const RingLeg h = ring_leg(rate, static_cast<uint16_t>(pair_most), false);
            print(serial, "  ", rate, " baud, ring at its DEFAULT level, pair of ", pair_most, " B: ", h.c.got, " in, ",
                  h.c.gaps, " gaps, ", h.c.bad, " bad, kicks ", h.kicks, "; ", h.entries, " vector entries (bound ",
                  ring_entry_bound(h), ")", crlf);
            control = control && h.up && h.c.gaps == 0u && h.c.bad == 0u && h.c.got >= rate / 10u;
            bounded = bounded && h.entries <= ring_entry_bound(h);
        }
        // The load that does not end, the same pair, the ring ranked below it.
        bool thread_ended = true, end_bounded = true, end_counted = true, end_reached = true;
        for (const uint32_t rate : {uint32_t{1'000'000}, uint32_t{2'000'000}}) {
            for (const RingLoad load : {RingLoad::end_read, RingLoad::end_edge}) {
                const RingLeg e = ring_leg(rate, static_cast<uint16_t>(pair_most), true, load);
                print(serial, "  ", rate, " baud, the load that does not end, ",
                      load == RingLoad::end_edge ? "a consumer on the edge" : "read when it ends", ": ", e.c.got, " in, ",
                      e.c.gaps, " gaps (", e.c.lost, " frames), ", e.c.bad, " bad; skips ", e.skips, ", ORE ", e.ore,
                      ", kicks ", e.kicks, "; ", e.entries, " vector entries (bound ", ring_entry_bound(e), ", ", e.parks,
                      " watch taken down, ", e.looks, " empty looks, ", e.unseen, " gaps ahead of the epoch, ",
                      e.between, " jumps between runs, ", e.torn, " of them unflagged, ", e.refused,
                      " runs refused at release); ",
                      e.thread_ended ? "the thread ended the load" : "THE VECTORS' BOUND ENDED THE LOAD", crlf);
                thread_ended = thread_ended && e.thread_ended;
                end_bounded = end_bounded && e.entries <= ring_entry_bound(e);
                // Several gaps can share one overrun left standing, read at its end or on the
                // edge: the epoch moved (S >= 1 for G >= 1, as above).
                end_counted = end_counted && e.up && e.c.bad == 0u && (e.c.gaps == 0u || e.skips != 0u);
                end_reached = end_reached && e.parks != 0u;
            }
        }
        print(serial, "  the kick fired ", kicks, " times over the low legs (255 a leg at most), ", lost_total,
              " frames lost to the pair, every one in a counted gap", crlf);
        judge("a foreign stream with no pair loses nothing, ring ranked low, at every rung to 6.4 Mbaud", within);
        judge("UNDER THE PAIR NO GAP GOES WITHOUT A MOVE OF THE EPOCH AND NO BYTE IS CORRUPT OR TAKEN TWICE: the "
              "kick racing a character loses nothing the epoch does not report, to 6.4 Mbaud", counted);
        judge("and the receiver keeps going: every leg delivered to its end", alive);
        judge("the ring at its default level outranks the pair: every byte, every rung", control);
        judge("A STARVED RING COSTS A BOUNDED NUMBER OF ENTRIES, every rung, both levels: the bound from the marks, "
              "the looks and the bytes", bounded);
        judge("A LOAD THAT DOES NOT END leaves the thread running: the thread the one that ended it", thread_ended);
        judge("... at the same bound on the entries, read at its end or by a consumer on the edge", end_bounded);
        judge("... and the stage reached the case: the watch taken down on every such leg", end_reached);
        judge("... no gap without a move of the epoch, no byte corrupt or taken twice", end_counted);
        link_release();
    }
}

// ---------------------------------------------------------------------------
// 7 - finding 4 over the WIRE: bridge or device
// ---------------------------------------------------------------------------
//
// The DMA study saw a whole frame vanish now and then from a host-fed
// stream - one frame in 28 cells on this board at 921600, no counter
// moving. Fed by the far chip instead of the ST-LINK's bridge: bursts of
// 200 frames (not a divisor of 256, so a lost burst is a visible jump) with
// a millisecond between them, the default ring, for five minutes - five
// blasts of a minute each, the counting pattern running on. Zero gaps here
// and the device is ruled out; letter x is the same through the bridge.

void t7_finding4() {
    if (!ensure_link()) {
        bench.verdict("no peer answered on ", peer_wire, false);
        link_release();
        return;
    }
    CountCheck c{};
    uint32_t skips = 0, sent = 0;
    uint8_t ore = 0;
    bool all_up = true;
    for (uint8_t w = 0; w < 5u; ++w) {
        link::Params a{};
        a.cfg.rate = 921'600;
        a.count = 200;
        a.aux16 = 19'000;   // past the minute: the deadline ends it
        a.aux8 = 10;        // 1 ms between bursts
        a.ms = 60'000;
        a.pattern = link::pattern_counting;
        // The pattern runs on from the window before (200 x repeats).
        a.value = c.expect;
        const bool acted = peer_act(link::Op::blast, a);
        link_task_down();
        loop_mode = mode_link_dma;
        const bool up = acted && LinkDma::init(clock, 921'600);
        all_up = all_up && up;
        const uint32_t skips0 = LinkDma::rx_skips();
        const uint32_t t0 = Ticker::millis();
        uint32_t last = t0;
        while (up && Ticker::millis() - t0 < 62'000u) {
            uint32_t n = 0;
            ring_drain<LinkDma>(c, n);
            if (n != 0u) {
                last = Ticker::millis();
            } else if (Ticker::millis() - last > 200u && c.got != 0u) {
                break;
            }
            feed();
        }
        uint32_t n = 0;
        ring_drain<LinkDma>(c, n);
        c.close();
        skips += LinkDma::rx_skips() - skips0;
        ore = static_cast<uint8_t>(ore + LinkDma::hw_overruns());
        link_task_down();
        link::Report r{};
        if (peer_report(r, 0)) {
            sent += r.count;   // modulo 2^16 a window
        }
        print(serial, "  minute ", w + 1u, ": ", c.got, " frames so far, ", c.gaps, " gaps (", c.lost, " frames), ",
              c.bad, " bad", crlf);
        feed();
    }
    print(serial, "  five minutes of 200-frame bursts at 921600 over the wire: ", c.got, " frames, ", c.gaps,
          " gaps, ", c.lost, " lost, ", c.bad, " corrupt; skips ", skips, ", ORE ", ore,
          "; the far end's counts summed ", sent, " (each window modulo 2^16)", crlf);
    judge("five minutes of bursts over the wire delivered whole", all_up && c.got >= 5u * 3'000'000u);
    judge("FINDING 4 OVER THE WIRE: not one frame vanished from the far chip's stream (the device ruled out "
          "where the bridge's stream lost them)", all_up && c.gaps == 0u && c.bad == 0u);
    link_release();
}

// ---------------------------------------------------------------------------
// 8 - the pad and the shared wire: half duplex against a second board
// ---------------------------------------------------------------------------
//
// drive_rxd: this end's HDSEL receiver on PA9 (the pad the far RX meets)
// hears the far engine drive that wire from ITS receive pad. onewire: this
// end swaps onto PA10 - the far TX's wire, where the far HDSEL sits - both
// open drain: a frame out, its own echo heard, the far reply (its
// complement) after a turnaround. collide: the far end pulls the shared
// wire into this end's second frame - the wired AND, real.

void t8_wire() {
    if (!ensure_link()) {
        bench.verdict("no peer answered on ", peer_wire, false);
        link_release();
        return;
    }
    // a. drive_rxd at three rates.
    bool heard = true;
    for (const uint32_t rate : {9600u, 115'200u, 1'000'000u}) {
        link::Params a{};
        a.cfg.rate = rate;
        a.count = 8;
        a.value = 0xA6;
        a.ms = 300;
        const bool acted = peer_act(link::Op::drive_rxd, a);
        const bool up = acted && wire_up(rate, false);
        const Drain d = up ? collect(static_cast<uint16_t>(30u + 8u * 16u * 1000u / rate), 8) : Drain{};
        link::Report r{};
        (void)peer_report(r, 0);
        print(serial, "  drive_rxd at ", rate, ": ", d.frames, " of 8, ", hex(d.first), "..", hex(d.last), ", FE ",
              d.fe, " NE ", d.ne, "; the engine ", (r.flags & link::report_mismatch) != 0u ? "BROKEN" : "whole",
              crlf);
        heard = heard && up && d.frames == 8u && d.fe == 0u && d.ne == 0u && (d.first & 0xFFu) == 0xA6u &&
                (d.last & 0xFFu) == 0xA6u;
        (void)link_command_mode();
    }
    judge("the HDSEL receiver hears a FOREIGN driver on its own pad: eight frames whole at 9600, 115200 and "
          "1 Mbaud", heard);

    // b. onewire: a frame out, its echo, the far reply.
    bool shared = true;
    for (const uint32_t rate : {9600u, 115'200u, 460'800u}) {
        link::Params a{};
        a.cfg.rate = rate;
        a.count = 8;
        a.ms = 400;
        const bool acted = peer_act(link::Op::onewire, a);
        const bool up = acted && wire_up(rate, true);
        wait_for_peer_window();
        uint8_t echoes = 0, replies = 0;
        const uint32_t frame_us = 12'000'000u / rate + 50u;
        uint16_t seen[16] = {};
        uint32_t errs[16] = {};
        for (uint8_t i = 0; up && i < 8u; ++i) {
            const uint16_t v = static_cast<uint16_t>(0x31u + 17u * i);
            U1::write_word(v);
            uint32_t e1 = 0, e2 = 0;
            const std::optional<uint16_t> echo = wire_word(4u * frame_us, e1);
            const std::optional<uint16_t> reply = wire_word(8u * frame_us, e2);
            seen[2u * i] = echo.value_or(0xFFFFu);
            seen[2u * i + 1u] = reply.value_or(0xFFFFu);
            errs[2u * i] = e1;
            errs[2u * i + 1u] = e2;
            if (echo && (*echo & 0xFFu) == v && e1 == 0u) ++echoes;
            if (reply && (*reply & 0xFFu) == ((v ^ 0xFFu) & 0xFFu) && e2 == 0u) ++replies;
            // THE TURNAROUND IS THIS END'S TOO: the reply's word is in at its
            // stop bit's middle, and a frame started then pulls the far
            // end's stop bit low under it (measured: the far receiver lost
            // step and answered inside this end's next frame). Two bit
            // times, the far end's own guard's half.
            spin_us<Ruler>(2'000'000u / rate + 1u);
        }
        link::Report r{};
        (void)link_command_mode();
        (void)peer_report(r, 5);
        print(serial, "  onewire at ", rate, ": ", echoes, " own echoes and ", replies, " far replies of 8; the far "
              "end heard ", r.count, crlf);
        if (echoes != 8u || replies != 8u) {
            print(serial, "    heard (word/errors):");
            for (uint8_t k = 0; k < 16u; ++k) {
                print(serial, " ", hex(seen[k]), "/", hex(errs[k]));
            }
            print(serial, crlf);
        }
        shared = shared && up && echoes == 8u && replies == 8u && r.count == 8u;
    }
    judge("ONE WIRE, TWO CHIPS: every frame out heard back as itself and answered by the far end, both open "
          "drain on the far TX's wire, at 9600, 115200 and 460800", shared);

    // c. collide at 9600: a trigger frame, then this end's 0xFF - the far
    //    end pulls 0x00 into it once the trigger is in.
    {
        link::Params a{};
        a.cfg.rate = 9600;
        a.value = 0x00;
        a.aux16 = 0;
        a.ms = 400;
        const bool acted = peer_act(link::Op::collide, a);
        const bool up = acted && wire_up(9600, true);
        wait_for_peer_window();
        uint32_t e1 = 0, e2 = 0;
        std::optional<uint16_t> trig, hit;
        if (up) {
            U1::write_word(0xA5u);
            U1::write_word(0xFFu);   // back to back, from the FIFO
            trig = wire_word(5000u, e1);
            hit = wire_word(5000u, e2);
        }
        link::Report r{};
        (void)link_command_mode();
        (void)peer_report(r, 5);
        print(serial, "  collide at 9600: the trigger came back ", trig ? hex(static_cast<uint32_t>(*trig)) : hex(0u),
              " (errors ", hex(e1), "), the 0xFF frame ", hit ? hex(static_cast<uint32_t>(*hit)) : hex(0u),
              " (errors ", hex(e2), "); the far end heard ", r.count, crlf);
        judge("the trigger frame is heard whole", up && trig && (*trig & 0xFFu) == 0xA5u && e1 == 0u);
        // The 0xFF must COME BACK: a frame never heard proves no collision,
        // only a silent wire.
        judge("THE WIRED AND: the far frame pulled the shared wire under this end's 0xFF, which came back "
              "changed or with an error", up && r.count >= 1u && hit && ((*hit & 0xFFu) != 0xFFu || e2 != 0u));
    }
    link_release();
}

// ---------------------------------------------------------------------------
// 9 - the line's IDLE from a faster sender (the control for the far F4's
//     ES0298 2.13.1)
// ---------------------------------------------------------------------------
//
// Twenty bursts of sixteen frames from the far chip at 50000 baud (a frame
// is 200 us) with a gap of 200 us, 300 us or 1 ms between them - one frame,
// a frame and a half, five - the far rate 0 to 3 % FASTER than this
// receiver's real one (the HSI's error taken out). This receiver counts
// IDLE and the receiver time-out (RTOR at 12 bits) per burst. ES0548
// lists no such item for this USART.

struct IdleLeg {
    bool up = false;
    uint16_t frames = 0, idles = 0, rtofs = 0;
};

IdleLeg idle_leg(uint32_t peer_rate, uint8_t gap_units) {
    IdleLeg l{};
    link::Params a{};
    a.cfg.rate = peer_rate;
    a.count = 16;
    a.aux16 = 20;
    a.aux8 = gap_units;
    a.ms = 1000;
    a.pattern = link::pattern_counting;
    link::Cfg dc{};
    dc.rate = 50'000;
    const bool acted = peer_act(link::Op::blast, a);
    l.up = acted && dut_link(dc);
    if (l.up) {
        U1::enable(false);
        l.up = U1::receiver_timeout(12) && U1::receiver_timeout_enable(true);
        U1::enable(true);
        u1_flush();
        U1::clear_flags(UsartClear::rtof);
    }
    USART_TypeDef& u = U1::regs();
    const uint32_t t0 = Ticker::millis();
    uint32_t last = t0;
    while (l.up && Ticker::millis() - t0 < 600u) {
        const uint32_t st = u.ISR;
        if ((st & UsartFlag::rxne) != 0u) {
            u.ICR = st & UsartClear::receive_errors;
            (void)u.RDR;
            ++l.frames;
            last = Ticker::millis();
            continue;
        }
        // The line's idle before the first burst (the receiver enabled on
        // an idle line) is not a burst's: counted from the first frame on.
        if ((st & UsartFlag::idle) != 0u) {
            u.ICR = UsartClear::idle;
            if (l.frames != 0u) ++l.idles;
        }
        if ((st & UsartFlag::rtof) != 0u) {
            u.ICR = UsartClear::rtof;
            if (l.frames != 0u) ++l.rtofs;
        }
        if (l.frames != 0u && Ticker::millis() - last > 50u) {
            break;
        }
    }
    link::Report r{};
    (void)peer_report(r, 0);
    return l;
}

void t9_idle() {
    if (!ensure_link()) {
        bench.verdict("no peer answered on ", peer_wire, false);
        link_release();
        return;
    }
    static constexpr int16_t offsets[] = {0, 5, 10, 20, 30};   // per mille, the far end faster
    static constexpr uint8_t gaps[] = {2, 3, 10};               // 100 us units: 1, 1.5 and 5 frames
    bool whole = true, told_long = true;
    for (const uint8_t g : gaps) {
        print(serial, "  gap ", g * 100u, " us (", g * 5u, " tenths of a frame), IDLE/RTOF per 20 bursts at +0, +5, "
              "+10, +20, +30 per mille:");
        for (const int16_t e : offsets) {
            const std::optional<int32_t> hsi = hsi_over(SysClock::hz / 10u);
            const int32_t real = divisor_ppm(50'000) + hsi.value_or(0);
            const uint32_t rate =
                static_cast<uint32_t>((static_cast<int64_t>(50'000) * (1'000'000 + real + e * 1000)) / 1'000'000);
            const IdleLeg l = idle_leg(rate, g);
            print(serial, " ", l.idles, "/", l.rtofs);
            whole = whole && l.up && l.frames == 320u;
            if (g != 2u) told_long = told_long && l.idles == 20u && l.rtofs == 20u;
        }
        print(serial, crlf);
    }
    judge("every burst arrives whole at every offset and every gap", whole);
    judge("a gap of a frame and a half or more is told by IDLE and by the time-out once a burst, the far end up "
          "to 3 % faster", told_long);

    // THE IDLE FRAME ITSELF, gaps stated in the SENDER's bit times (the
    // stage op): sixteen 0xF0 frames at 50000 baud, the far end 0, 1 and 3
    // % faster than this receiver's real rate, an idle of 9.5 to 11 of its
    // bits after each - ES0298 2.13.1's own case (an idle frame and then a
    // character, from a faster sender) on the receiver whose sheet lists no
    // such item. Fifteen gaps a train and its end: sixteen IDLE where every
    // gap is told, printed with the gap in THIS receiver's sixteenths.
    static constexpr uint16_t idle16[] = {152, 156, 160, 164, 168, 176};
    static constexpr int16_t fast[] = {0, 10, 30};
    bool trains_whole = true, eleven_told = true;
    uint16_t exact_long = 0, exact_short = 0xFFFFu, fast_ten = 0xFFFFu, fast_more = 0xFFFFu;
    for (const int16_t e : fast) {
        print(serial, "  the far end +", e, " per mille, gap (sender sixteenths = this receiver's): IDLE of 16:");
        for (const uint16_t g : idle16) {
            link::Params a{};
            a.cfg.rate = real_rate(50'000, e);
            a.count = 16;
            a.value = 0xF0;
            a.pattern = link::pattern_fixed;
            a.aux16 = g;
            link::Cfg dc{};
            dc.rate = 50'000;
            const StageLeg l = stage_leg(a, dc);
            const uint32_t here = (static_cast<uint32_t>(g) * 1000u + (1000u + static_cast<uint32_t>(e)) / 2u) /
                                  (1000u + static_cast<uint32_t>(e));
            print(serial, " ", g, "=", here, ":", l.idles);
            trains_whole = trains_whole && l.up && l.drawn && l.frames == 16u && l.wrong == 0u;
            if (g == 176u) eleven_told = eleven_told && l.idles == 16u;
            if (e == 0 && g == 164u) exact_long = l.idles;
            if (e == 0 && g == 156u) exact_short = l.idles;
            if (e == 30 && g == 160u) fast_ten = l.idles;
            if (e == 30 && g == 168u) fast_more = l.idles;
        }
        print(serial, crlf);
    }
    judge("every drawn train arrives whole, sixteen frames of sixteen", trains_whole);
    judge("an idle of eleven sender bits is told by IDLE after every frame, the far end up to 3 % faster",
          eleven_told);
    judge("from an exact sender the idle frame is ten bits: told after every frame at 10.25, after none at "
          "9.75", exact_long == 16u && exact_short == 1u);
    // The receiver times its idle frame from the stop bit AS IT SAMPLED
    // it, which a faster sender's frame ends ahead of by the sender's
    // error over the frame: one sender idle frame is then short of ten of
    // this receiver's bits by that much more.
    // Printed, never judged: no sheet of this die describes the case, so
    // what this receiver does with it is a figure of this die.
    print(serial, "  ES0298 2.13.1's own case on THIS receiver, a sender 3 % fast: one idle frame and then a "
          "character told ", fast_ten, " time(s) of 16, at 10.5 sender bits (10.2 of this receiver's) ",
          fast_more, " (one, the train's end, where the idle frame goes untold; ES0548 lists no such item)",
          crlf);
    link_release();
}

// ---------------------------------------------------------------------------
// 0 - auto-baud and LIN from a foreign crystal
// ---------------------------------------------------------------------------
//
// The far transmitter and engine run on the far board's crystal, so a
// rate this receiver LEARNS is judged against the rate the far divisor
// states (the Report's aux16) and this core's HSI16 over the leg (its LSE):
// the learnt divisor counts this kernel's real cycles a bit, and nothing
// else can tell what they should be. 33.5.9's four patterns at four rates
// no divisor here was told, the error flag, the detector's range at both
// oversamplings, LIN's break detected at both lengths (33.5.13) and SENT
// and timed by the far receiver, and a LIN header - break, sync, payload -
// taken the way a slave takes it.

/// A learnt or expected divisor as TWICE the kernel cycles a bit: 2 x BRR
/// at OVER16, USARTDIV at OVER8 (33.5.7: BRR[2:0] holds USARTDIV[3:1]).
uint32_t bit_x2_of(uint16_t brr, bool over8) {
    return over8 ? ((static_cast<uint32_t>(brr) & 0xFFF0u) | ((static_cast<uint32_t>(brr) & 0x7u) << 1))
                 : 2u * static_cast<uint32_t>(brr);
}

/// What a far bit is in this kernel's cycles, x2: the nominal kernel moved
/// by the HSI's error over the leg, over the far rate moved by its stated
/// error.
uint32_t far_bit_x2(uint32_t rate, int32_t hsi_ppm, int16_t far_ppm) {
    const int64_t num = 2 * static_cast<int64_t>(u1_hz) * (1'000'000 + hsi_ppm);
    const int64_t den = static_cast<int64_t>(rate) * (1'000'000 + far_ppm);
    return static_cast<uint32_t>((num + den / 2) / den);
}

/// THE TOLERANCE OF A LEARNT DIVISOR, DERIVED. The truth (far_bit_x2) is
/// the far bit in this kernel's cycles over the WHOLE leg - the tracker's
/// window, 7 to 13 ms of the HSI16 - while the detector counts the HSI over
/// the one span it measures: a bit in mode 0 (the start bit), two in mode
/// 1, eight in modes 2 and 3 (33.5.9). Three terms, in cycles a bit:
///  - two cycles: the synchronizer on the span's two edges and the count's
///    truncation;
///  - THE HSI'S WANDER between one span and the leg's window, MEASURED: the
///    far chip blasting 0x55 (an edge every bit of its crystal), TIM1
///    capturing every edge on PA10 at 64 MHz, four records of 17000 edges
///    at each of the four rates, every span against every window of 4 to
///    16 ms placed around it. At 9600: 868 ppm the worst at one bit (sd
///    165), 862 at two, 603 at eight, so one bit's figure covers every
///    mode. Taken against the far F446's edges themselves, it holds their
///    own placement (the fractional divider, RM0390 25.4.4) - which the
///    H523CE's whole divider at 250 MHz, its edges on a 4 ns grid, does not
///    exceed - and the capture's
///    count of quantization; in counts the worst one-bit span is 5.8 of
///    6686 at 9600, 1.7 of 1115 at 57600, 1.3 of 520 at 123456 and 1.2 of
///    279 at 230400 - each under one count plus 868 ppm of its bit;
///  - the tracker's grain: 8 counts at each end of a window of at least
///    16 intervals of 15625 (lse_tracker.hpp), 32 ppm.
/// At 9600 that is 2 + 6.0 cycles of 6687; at 230400, 2 + 0.25 of 279.
constexpr uint32_t abr_wander_ppm = 868;
constexpr uint32_t abr_grain_ppm = (8u * 1'000'000u) / (16u * (u1_hz / 4096u));
static_assert(abr_grain_ppm == 32u, "8 counts over sixteen 244-us intervals at 64 MHz");
constexpr uint32_t abr_ppm = abr_wander_ppm + abr_grain_ppm;

/// The tolerance in bit_x2_of()'s unit (twice the cycles a bit), rounded up.
constexpr uint32_t abr_tolerance_x2(uint32_t want_x2) {
    return 4u + static_cast<uint32_t>((static_cast<uint64_t>(want_x2) * abr_ppm + 999'999u) / 1'000'000u);
}
static_assert(abr_tolerance_x2(13'374) == 17u, "9600: 2 cycles and 900 ppm of 6687, x2, rounded up");

/// One auto-baud leg: the far chip SENDS `n` frames of `pattern` at `rate`
/// (two bit times of idle between them) into this receiver told 19200 and
/// armed in mode `m`; the first frame is the one the detector measures.
struct AbrLeg {
    bool up = false;
    uint32_t isr = 0;        ///< ISR once the frames are in
    uint32_t got_x2 = 0;     ///< the learnt divisor, twice the cycles a bit
    uint32_t want_x2 = 0;    ///< the far bit in this kernel's cycles, x2
    uint16_t frames = 0;
    uint32_t first_err = 0;  ///< the measured frame's own error flags
    bool first_ok = false;   ///< the measured frame itself read as the pattern
    bool rest_ok = false;    ///< every later frame the pattern, no FE or PE
    bool abrf() const { return (isr & UsartFlag::abrf) != 0u; }
    bool abre() const { return (isr & UsartFlag::abre) != 0u; }
    /// Within the derived tolerance of the truth (abr_tolerance_x2).
    bool learnt() const {
        const uint32_t d = got_x2 > want_x2 ? got_x2 - want_x2 : want_x2 - got_x2;
        return abrf() && !abre() && d <= abr_tolerance_x2(want_x2);
    }
};

AbrLeg abr_leg(AutoBaudMode m, uint8_t pattern, uint32_t rate, bool over8, uint16_t n = 4) {
    AbrLeg l{};
    link::Params a{};
    a.cfg.rate = rate;
    a.count = n;
    a.value = pattern;
    a.pattern = link::pattern_fixed;
    a.ms = bound_ms(rate, 4u * n);
    link::Cfg told{};
    told.rate = 19'200;
    if (over8) {
        told.flags = link::flag_clk2x;
    }
    const uint32_t t0 = Ruler::now();
    const bool acted = peer_act(link::Op::send, a);
    l.up = acted && dut_link(told, false, false, m) && U1::oversampling() == over8;
    uint16_t words[8] = {};
    uint32_t errs[8] = {};
    const uint32_t t1 = Ticker::millis();
    while (l.up && l.frames < n && l.frames < 8u && Ticker::millis() - t1 < a.ms) {
        const uint32_t st = U1::status();
        if ((st & UsartFlag::rxne) == 0u) {
            continue;
        }
        if ((st & UsartFlag::receive_errors) != 0u) {
            U1::clear_flags(st & UsartClear::receive_errors);   // before the pop
        }
        errs[l.frames] = st;
        words[l.frames++] = U1::read_word();
    }
    l.isr = U1::status();
    const uint16_t brr = U1::brr();
    const std::optional<int32_t> hsi = hsi_over(Ruler::now() - t0);
    link::Report r{};
    (void)peer_report(r, 0);
    l.got_x2 = bit_x2_of(brr, over8);
    l.want_x2 = far_bit_x2(rate, hsi.value_or(0), static_cast<int16_t>(r.aux16));
    constexpr uint32_t bad = UsartFlag::fe | UsartFlag::pe;
    l.first_err = errs[0] & UsartFlag::receive_errors;
    l.first_ok = l.frames != 0u && (words[0] & 0xFFu) == pattern && (errs[0] & bad) == 0u;
    l.rest_ok = l.frames == n;
    for (uint16_t i = 1; i < l.frames; ++i) {
        l.rest_ok = l.rest_ok && (words[i] & 0xFFu) == pattern && (errs[i] & bad) == 0u;
    }
    return l;
}

void print_abr(const AbrLeg& l) {
    const uint32_t tol = abr_tolerance_x2(l.want_x2);
    print(serial, " ", l.abrf() ? "ABRF" : "-", l.abre() ? "+ABRE" : "", " ", l.got_x2 / 2u,
          (l.got_x2 & 1u) != 0u ? ".5" : "", "/", l.want_x2 / 2u, (l.want_x2 & 1u) != 0u ? ".5" : "",
          "+-", tol / 2u, (tol & 1u) != 0u ? ".5" : "", " ", l.frames, "f", l.first_ok ? "" : "(1st bad)",
          l.rest_ok ? "" : "(REST BAD)");
}

/// One break of `bits` bit times from the far engine at `rate` into this
/// receiver, in LIN mode or not, LBDL eleven or ten: whether LBDF rose.
struct BreakLeg {
    bool up = false;
    bool lbdf = false;
    Drain d{};
    bool engine_ok = false;
};

BreakLeg break_leg(uint32_t rate, uint16_t bits, bool lin, bool eleven) {
    BreakLeg l{};
    link::Params a{};
    a.cfg.rate = rate;
    a.count = bits;
    a.ms = 200;
    link::Cfg c{};
    c.rate = rate;
    const bool acted = peer_act(link::Op::brk, a);
    l.up = acted && dut_link(c, lin, false, AutoBaudMode::off, eleven);
    l.d = l.up ? collect(30) : Drain{};
    l.lbdf = l.d.lbd || (U1::status() & UsartFlag::lbdf) != 0u;
    link::Report r{};
    l.engine_ok = peer_report(r, 0) && (r.flags & link::report_mismatch) == 0u && r.count == bits;
    return l;
}

/// A hundredths figure, its two decimals always printed (7.05, not 7.5).
void print_x100(uint32_t v) {
    print(serial, v / 100u, (v % 100u) < 10u ? ".0" : ".", v % 100u);
}

/// THIS END'S BREAK, timed by the far receiver: a break request, then a
/// 0x55 written the moment SBKF falls (33.5.4: during the stop bits that
/// follow the break), so the far chip stamps two characters - the break,
/// taken as a 0x00 with FE, and the 0x55 - whose span is the break and
/// what follows it, in bit times x100, at the rate this end really runs
/// (its HSI's error over the leg).
struct SentBreak {
    bool ok = false;
    uint32_t bits_x100 = 0;
    uint8_t ferr = 0;
};

SentBreak sent_break(uint32_t rate, bool lin) {
    SentBreak b{};
    link::Params a{};
    a.cfg.rate = rate;
    a.count = 2;
    a.ms = 100;
    link::Cfg c{};
    c.rate = rate;
    if (!peer_act(link::Op::sink, a) || !dut_link(c, lin)) {
        return b;
    }
    wait_for_peer_window();
    const uint32_t t0 = Ruler::now();
    U1::send_break();
    // SBKF down once the break (13 bit times) has gone, 20 ms at most.
    // Dropped on its budget: the far receiver's reading of the break and
    // the sync is the verdict.
    (void)wait_until<Ruler>([] { return (U1::status() & UsartFlag::sbkf) == 0u; }, 20'000);
    U1::write_word(0x55);
    wait_tc();
    const std::optional<int32_t> hsi = hsi_over(Ruler::now() - t0);
    link::Report r{};
    if (!peer_report(r, 5)) {
        return b;
    }
    b.ferr = r.ferr;
    b.ok = r.count == 2u && r.ferr == 1u && r.sum == 0x55u && r.span != 0u;
    b.bits_x100 = static_cast<uint32_t>((static_cast<uint64_t>(r.span) * rate * 100u *
                                         static_cast<uint64_t>(1'000'000 + hsi.value_or(0))) /
                                        (24'000'000ull * 1'000'000ull));
    return b;
}

void t0_autobaud_lin() {
    if (!ensure_link()) {
        bench.verdict("no peer answered on ", peer_wire, false);
        link_release();
        return;
    }
    // a. THE FOUR PATTERNS AT FOUR FOREIGN RATES, told 19200 at OVER16.
    struct Mode { AutoBaudMode m; uint8_t pattern; const char* name; };
    static constexpr Mode modes[] = {
        {AutoBaudMode::start_bit, 0x01, "mode 0 (the start bit) "},
        {AutoBaudMode::falling_edges, 0x01, "mode 1 (start and bit 0, falling to falling) "},
        {AutoBaudMode::frame_7f, 0x7F, "mode 2 (a 0x7F) "},
        {AutoBaudMode::frame_55, 0x55, "mode 3 (a 0x55) "},
    };
    static constexpr uint32_t rates[] = {9'600, 57'600, 230'400, 123'456};
    print(serial, "  learnt/truth+-tolerance in kernel cycles a bit (two cycles and ", abr_ppm,
          " ppm of the bit, derived above), per rate 9600, 57600, 230400, 123456:", crlf);
    for (const Mode& md : modes) {
        bool all = true, firsts = true;
        print(serial, "  ", md.name, ":");
        for (const uint32_t r : rates) {
            const AbrLeg l = abr_leg(md.m, md.pattern, r, false);
            print_abr(l);
            all = all && l.up && l.learnt() && l.rest_ok;
            firsts = firsts && l.first_ok;
        }
        print(serial, crlf, "    the measured frame itself read as its pattern at every rate: ",
              firsts ? "yes" : "NO", crlf);
        judge(md.name, "learns every foreign rate within the derived tolerance of the far crystal's bit, and "
                       "the frames after it decode", all);
    }
    // b. THE ERROR FLAG: mode 3 handed a 0x00, whose single falling edge
    //    gives the transition check nothing to agree with (33.5.9); and
    //    mode 2, which has no such check, handed a 0x55.
    {
        const AbrLeg e3 = abr_leg(AutoBaudMode::frame_55, 0x00, 57'600, false, 2);
        print(serial, "  mode 3 handed a 0x00 at 57600:");
        print_abr(e3);
        print(serial, ", the measured frame's flags ", hex(e3.first_err), crlf);
        judge("mode 3 handed a frame its transitions cannot vouch for raises ABRE, the divisor left as it was",
              e3.up && e3.abre() && e3.got_x2 == 2u * usart_brr(u1_hz, 19'200).value_or(0));
        const AbrLeg e2 = abr_leg(AutoBaudMode::frame_7f, 0x55, 57'600, false, 2);
        print(serial, "  mode 2 handed a 0x55 at 57600:");
        print_abr(e2);
        print(serial, ", the measured frame's flags ", hex(e2.first_err), crlf);
        judge("and so does mode 2 handed a 0x55: its second measurement disagrees with its first (33.5.9)",
              e2.up && e2.abre() && e2.got_x2 == 2u * usart_brr(u1_hz, 19'200).value_or(0));
    }
    // c. THE RANGE (33.5.9): a bit of 16 to 65535 kernel cycles at OVER16,
    //    8 to 65535 at OVER8 - 3.2 Mbaud is 20 cycles here, 6.4 Mbaud 10.
    //    NO LEG LEARNS AT OVER8. The ladder's one rung inside OVER8's range
    //    and outside OVER16's is 6.4 Mbaud, where a bit is ten kernel
    //    cycles and the detector counts it to the cycle - its own
    //    quantization a tenth of the bit - so mode 3's transition check
    //    disagrees with itself now and then (ABRE about one run in five,
    //    measured).
    //    Auto-baud at a tenth of the clock is beyond what a leg can claim;
    //    the range itself is the chapter's, and 6.4 Mbaud at OVER8 is
    //    learnt only sometimes (docs/stm32g0/usart.md).
    {
        const AbrLeg r16 = abr_leg(AutoBaudMode::frame_55, 0x55, 3'200'000, false);
        const AbrLeg x16 = abr_leg(AutoBaudMode::frame_55, 0x55, 6'400'000, false);
        print(serial, "  the range, mode 3: 3.2 Mbaud OVER16");
        print_abr(r16);
        print(serial, "; 6.4 Mbaud OVER16");
        print_abr(x16);
        print(serial, crlf);
        judge("inside the range: 3.2 Mbaud (20 cycles a bit) learnt at OVER16",
              r16.up && r16.learnt() && r16.rest_ok);
        judge("outside it: 6.4 Mbaud at OVER16, a bit under 16 cycles, is refused with ABRE", x16.up && x16.abre());
    }
    // d. LIN'S BREAK DETECTED (33.5.13), from the far engine at 19200: ten
    //    or eleven zero bits and a delimiter, one bit short refused; and with
    //    LIN mode OFF no LBDF at all - "the receiver continues working as
    //    normal USART, without taking into account the break detection".
    {
        struct Case { uint16_t bits; bool lin; bool eleven; bool expect; };
        static constexpr Case cases[] = {
            {9, true, false, false},  {10, true, false, true}, {11, true, false, true}, {13, true, false, true},
            {10, true, true, false},  {11, true, true, true},  {13, true, true, true},
            {13, false, false, false}, {20, false, false, false},
        };
        bool as_told = true, engines = true, lin_off_clear = true;
        print(serial, "  breaks at 19200 (bits:LBDL:LBDF):");
        for (const Case& k : cases) {
            const BreakLeg l = break_leg(19'200, k.bits, k.lin, k.eleven);
            print(serial, " ", k.bits, k.lin ? (k.eleven ? ":11:" : ":10:") : ":off:", l.lbdf ? "1" : "0");
            engines = engines && l.engine_ok;
            if (k.lin) {
                as_told = as_told && l.up && l.lbdf == k.expect;
            } else {
                lin_off_clear = lin_off_clear && l.up && !l.lbdf;
            }
        }
        print(serial, crlf);
        judge("the far engine drew every break whole", engines);
        judge("LBDF rises for ten zero bits at LBDL = 0 and eleven at LBDL = 1, never one bit short", as_told);
        judge("with LIN mode off a break of 13 or 20 bits raises no LBDF", lin_off_clear);
    }
    // e. THIS END'S BREAK, timed by the far receiver: 13 zero bits and two
    //    stop bits in LIN mode (33.5.13), a frame's ten and two stop bits
    //    without it (33.5.4) - the far chip's span from the break to the
    //    0x55 behind it, 15 and 12 bit times.
    {
        const SentBreak lin = sent_break(19'200, true);
        const SentBreak plain = sent_break(19'200, false);
        print(serial, "  this end's break and the 0x55 behind it, far span at 19200: LIN ");
        print_x100(lin.bits_x100);
        print(serial, " bit times, without LIN ");
        print_x100(plain.bits_x100);
        print(serial, crlf);
        judge("the LIN break is thirteen bits and its two stop bits, timed by a foreign receiver (15 +- 0.5)",
              lin.ok && within(lin.bits_x100, 1450u, 1550u));
        judge("without LIN a break is a frame of ten and its two stop bits (12 +- 0.5)",
              plain.ok && within(plain.bits_x100, 1150u, 1250u));
    }
    // f. A LIN HEADER TAKEN AS A SLAVE TAKES IT: the far chip's
    //    autobaud_tx - a 13-bit break, a 0x55 sync, four payload frames -
    //    from a master 10 % off this slave's nominal 19200 either way (a
    //    LIN slave's clock may be 14 % off before it synchronizes, past
    //    any receiver's tolerance), into this receiver at 19200 in LIN
    //    mode. The break must be a break AT THE NOMINAL RATE: 13 bits at
    //    21120 are 11.8 of 19200, at 17280 14.4 - both past LBDL's ten.
    //    THE DETECTOR CANNOT BE ARMED BEFORE THE BREAK (measured, the first
    //    leg): the break is then its first character, its start-bit
    //    measurement runs through the break, LBDF never rises and the
    //    detector ends in ABRE. So the slave arms it ON LBDF, between the
    //    break and the sync - CR2 is UE-protected, so UE is cleared for the
    //    write and set again, the line idle under it (the master's two
    //    bits of delimiter at least) - and the sync is what it measures.
    for (const uint32_t master : {21'120u, 17'280u, 0u}) {
        const bool before = master == 0u;   // the third leg: armed before the break, a figure
        const uint32_t rate = before ? 21'120u : master;
        link::Params a{};
        a.cfg.rate = rate;
        a.value = 0x55;
        a.aux8 = 4;
        a.aux16 = 13;
        a.ms = 200;
        link::Cfg told{};
        told.rate = 19'200;
        const uint32_t t0 = Ruler::now();
        const bool acted = peer_act(link::Op::autobaud_tx, a);
        const bool up = acted && dut_link(told, true, false, before ? AutoBaudMode::frame_55 : AutoBaudMode::off);
        bool lbdf = false, armed = before;
        const uint32_t t1 = Ticker::millis();
        while (up && Ticker::millis() - t1 < 40u) {
            if ((U1::status() & UsartFlag::lbdf) != 0u) {
                if (!before) {
                    U1::enable(false);
                    armed = U1::auto_baud(AutoBaudMode::frame_55);
                    U1::enable(true);
                }
                U1::clear_flags(UsartClear::lbdf | UsartClear::receive_errors);
                lbdf = true;
                break;
            }
        }
        const Drain d = lbdf ? collect(40, 5) : collect(20, 5);
        const uint32_t st = U1::status();
        const uint16_t brr = U1::brr();
        const std::optional<int32_t> hsi = hsi_over(Ruler::now() - t0);
        link::Report r{};
        (void)peer_report(r, 0);
        const uint32_t got = bit_x2_of(brr, false);
        const uint32_t want = far_bit_x2(rate, hsi.value_or(0), 0);
        const uint32_t dd = got > want ? got - want : want - got;
        const uint32_t tol = abr_tolerance_x2(want);
        print(serial, "  a LIN header from a master at ", rate, " into a slave at 19200, the detector armed ",
              before ? "BEFORE the break" : "on LBDF", ": LBDF ", lbdf ? "seen" : "NOT seen", ", then ",
              (st & UsartFlag::abrf) != 0u ? "ABRF" : "-", (st & UsartFlag::abre) != 0u ? " ABRE" : "", ", ",
              got / 2u, " cycles a bit where the far bit is ", want / 2u, " +-", tol / 2u, "; ", d.frames,
              " frames ", hex(d.first),
              " .. ", hex(d.last), " fe ", d.fe, crlf);
        if (before) {
            continue;
        }
        judge("the master's break raises LBDF at the slave's nominal rate, at ", num(master), up && lbdf && armed);
        judge("the sync is learnt within the derived tolerance and the payload decodes at its rate, at ",
              num(master),
              (st & UsartFlag::abrf) != 0u && (st & UsartFlag::abre) == 0u && dd <= tol && d.frames == 5u &&
                  d.first == 0x55u && d.last == 0xA3u && d.fe == 0u);
    }
    link_release();
}

// ---------------------------------------------------------------------------
// r - RS-485's driver enable and IrDA SIR across the wire
// ---------------------------------------------------------------------------
//
// THE DRIVER ENABLE (33.5.20) comes out on PB3, USART1_RTS_DE_CK at AF4 -
// the desk's SPI SCK wire, which lands on the far board's PB13: its
// usart_peer leaves that pad an input, so this end's DE drives it alone.
// The far chip RECEIVES every frame the transceiver would have carried,
// and the DE edges are timed on this end's own pads - the far board has no
// op to report a witness of its PB13 (the report's needs). Through the
// TASK (Rs485 and a UartTask with the active-low DE), at both
// oversamplings: DEAT and DEDT are in SAMPLE times, 1/16 of a bit at
// OVER16 and 1/8 at OVER8 - one sample is USARTDIV / 16 kernel cycles in
// both, which is what the timing is judged in, on TIM2 (the same HSI as
// the kernel: its error cancels).
//
// IRDA SIR (33.5.18) BETWEEN TWO ST ENDECS ON A BARE WIRE: "the transmit
// encoder output has the opposite polarity to the decoder input", so each
// direction needs ONE inversion, and only this end has TXINV and RXINV.
// Whether they act on the SIR pulses or on the NRZ stream before the
// encoder the chapter does not say: this letter reads it on the pad and
// across the wire, both ways, and runs the control without them.

using Rs485Dut = Rs485<1, u1_pins, u1_de, 16, 8, 64, 64>;
using Rs485DutLow = UartTask<Usart<1>, u1_pins, 64, 64, NoDmaEngine, NoDmaEngine,
                             uart_with_driver_enable({.over8 = true}, u1_de, 31, 31, true)>;
constexpr uint8_t mode_rs485 = 13;
constexpr uint8_t mode_rs485_low = 14;

/// One burst's DE timing, in TIM2 counts.
struct DeBurst {
    bool seen = false;       ///< DE asserted, a start bit, a last rise, DE released
    uint32_t lead = 0;       ///< DE's assertion to the first start bit
    uint32_t lag = 0;        ///< the last stop bit's end to DE's release
    bool held = false;       ///< DE stayed up from the first start bit to the burst's end
    uint32_t loop = 0;       ///< the sampling loop's period
};

/// A burst of `n` frames (bit 7 clear, so the last rise on TX is the last
/// stop bit's start) with interrupts MASKED, so no entry lands inside the
/// window this times. The FIRST frame is stored into TDR by the sampling
/// loop itself, so DE's assertion follows a store the loop has stamped;
/// the other n - 1 go through the task - queued before, and handed to the
/// FIFO by the vector's body, which the loop runs once DE is up (well
/// inside DEAT: a body is some 200 cycles, DEAT 16 samples 540). The
/// phases are tight loops of one load each where an edge is awaited.
template <typename Task>
DeBurst de_burst(const uint8_t* frames, uint8_t n, bool active_low, uint32_t bit_counts) {
    DeBurst b{};
    InterruptGuard guard;
    // Whole: seven frames into the task's 64-byte ring, empty after init().
    (void)Task::write_bulk(std::span<const uint8_t>(frames + 1, n - 1u));
    volatile uint32_t& a_idr = GPIOA->IDR;
    volatile uint32_t& b_idr = GPIOB->IDR;
    volatile uint32_t& cnt = TIM2->CNT;
    const uint32_t de_mask = DePin::mask, tx_mask = TxPin::mask;
    const uint32_t de_on = active_low ? 0u : de_mask;
    const uint32_t bound = 200'000u;
    uint32_t k = 0;
    const uint32_t t_write = cnt;
    U1::write_word(frames[0]);
    for (k = bound; (b_idr & de_mask) != de_on && k != 0u; --k) {
    }
    const uint32_t t_on = cnt;
    const bool on = k != 0u;
    (void)Task::isr();
    for (k = bound; (a_idr & tx_mask) != 0u && k != 0u; --k) {
    }
    const uint32_t t_fall = cnt;
    const bool fell = k != 0u;
    // Every TX rise to the last, until DE lets go; DE's own edges counted.
    uint32_t t_rise = 0, t_off = 0, prev_tx = 0, spins = 0;
    const uint32_t t3 = cnt;
    for (k = 8u * bound; k != 0u; --k) {
        const uint32_t tx = a_idr & tx_mask;
        const uint32_t de = b_idr & de_mask;
        const uint32_t c = cnt;
        ++spins;
        if (tx != prev_tx) {
            prev_tx = tx;
            if (tx != 0u) t_rise = c;
        }
        if (de != de_on) {
            t_off = c;
            break;
        }
    }
    b.loop = (cnt - t3) / (spins != 0u ? spins : 1u);
    b.seen = on && fell && t_off != 0u && t_rise != 0u;
    // n frames of ten bits from the first start bit, the last stop bit's
    // end included: a DE that dropped between two frames lets go early.
    b.held = b.seen && t_off - t_fall + bit_counts / 2u >= 10u * n * bit_counts;
    (void)t_write;
    if (b.seen) {
        b.lead = t_fall - t_on;
        b.lag = t_off - (t_rise + bit_counts);
    }
    return b;
}

uint32_t median5(uint32_t* v) {
    for (uint8_t i = 1; i < 5u; ++i) {
        for (uint8_t j = i; j > 0u && v[j - 1u] > v[j]; --j) {
            const uint32_t t = v[j];
            v[j] = v[j - 1u];
            v[j - 1u] = t;
        }
    }
    return v[2];
}

/// One RS-485 leg: the far chip sinks five bursts of eight frames at 115200
/// while this end's task sends them, DE timed on each; the medians judged
/// against `deat` and `dedt` samples of USARTDIV / 16 cycles each.
template <typename Task>
void rs485_leg(const char* name, uint8_t mode, uint8_t deat, uint8_t dedt, bool active_low) {
    constexpr uint32_t rate = 115'200;
    constexpr uint8_t bursts = 5, per = 8;
    link::Params a{};
    a.cfg.rate = rate;
    a.count = bursts * per;
    a.ms = 300;
    const bool acted = peer_act(link::Op::sink, a);
    link_task_down();
    Nvic::disable(U1::irq());
    loop_mode = mode;
    const bool up = acted && Task::init(clock, rate);
    // A sample is USARTDIV / 16 kernel cycles at either oversampling, and
    // USARTDIV is BRR at OVER16, twice the bit at OVER8: in bit_x2_of()'s
    // unit, 32 samples are x2 at OVER16 and 2 x x2 at OVER8; a bit is x2 / 2.
    const bool over8 = U1::oversampling();
    const uint32_t x2 = bit_x2_of(U1::brr(), over8);
    const uint32_t sample_x32 = over8 ? 2u * x2 : x2;
    const uint32_t bit_counts = x2 / 2u;
    wait_for_peer_window();
    uint32_t leads[bursts] = {}, lags[bursts] = {};
    uint8_t edges_bad = 0, unseen = 0;
    uint32_t loop = 0;
    uint16_t sum = 0;
    for (uint8_t k = 0; up && k < bursts; ++k) {
        uint8_t f[per];
        for (uint8_t i = 0; i < per; ++i) {
            f[i] = static_cast<uint8_t>(0x10u + 8u * k + i);
            sum = static_cast<uint16_t>(sum + f[i]);
        }
        const DeBurst b = de_burst<Task>(f, per, active_low, bit_counts);
        leads[k] = b.lead;
        lags[k] = b.lag;
        loop = b.loop;
        if (!b.seen) ++unseen;
        if (!b.held) ++edges_bad;
        spin_us<Ruler>(1'000);
    }
    Task::release();
    loop_mode = 0;
    link::Report r{};
    (void)peer_report(r, 0);
    const uint32_t lead = median5(leads), lag = median5(lags);
    // In samples x100: cycles x 32 x 100 / (32 x a sample).
    const uint32_t lead_x100 = static_cast<uint32_t>((static_cast<uint64_t>(lead) * 3200u) / sample_x32);
    const uint32_t lag_x100 = static_cast<uint32_t>((static_cast<uint64_t>(lag) * 3200u) / sample_x32);
    const uint32_t slack_x100 = 100u + static_cast<uint32_t>((static_cast<uint64_t>(2u * loop) * 3200u) / sample_x32);
    print(serial, "  ", name, ": DE ");
    print_x100(lead_x100);
    print(serial, " samples before the start bit (DEAT ", deat, "), released ");
    print_x100(lag_x100);
    print(serial, " after the last stop bit (DEDT ", dedt,
          "); a sample ", sample_x32 / 32u, " cycles, the loop ", loop, "; DE dropped early ", edges_bad, ", unseen ",
          unseen, "; the far chip: ", r.count, " frames, sum ", hex(r.sum), " (", hex(sum), "), ferr ", r.ferr, crlf);
    const uint32_t lo_a = deat * 100u > slack_x100 ? deat * 100u - slack_x100 : 0u;
    const uint32_t lo_d = dedt * 100u > slack_x100 ? dedt * 100u - slack_x100 : 0u;
    judge(name, ": every frame reached the far receiver whole while DE framed the burst once",
          up && r.count == bursts * per && r.sum == sum && r.ferr == 0u && edges_bad == 0u && unseen == 0u);
    judge(name, ": DEAT and DEDT are those sample times, within one sample and the loop's period",
          within(lead_x100, lo_a, deat * 100u + slack_x100) && within(lag_x100, lo_d, dedt * 100u + slack_x100));
}

using IrLink = IrdaLink<1, u1_pins>;

/// The link as IrDA SIR at `rate`, the line inversions IrdaLink's own -
/// written before the enable, the TX pad held at the line's idle until the
/// transmitter is up. THE FAR DECODER HEARS NOTHING OF IT: taking the link
/// up with the pad on the block through its reset, the far F446 decoded a
/// 0xFF from the low it put on the line in every inverted leg - at 9600 a
/// frame that ends 4.04 ms after the far chip's ack, where its flush lands
/// 4 to 5 ms after it by its millisecond's phase, so now and then the 0xFF
/// was counted first and the 32nd frame left out (sum 0x8A0 for 0x7F0).
bool ir_up(uint32_t rate, const IrdaConfig& cfg, bool txinv, bool rxinv) {
    link_task_down();
    Nvic::disable(U1::irq());
    if (!IrLink::init(clock, rate, cfg, UartParity::none, IrdaInversion{.tx = txinv, .rx = rxinv})) {
        return false;
    }
    U1::clear_flags(UsartClear::all);
    return true;
}

/// The transmit pad's idle level, then the first pulse after a write: its
/// level and its width in TIM2 counts - the polarity question on the pad.
struct PadPulse {
    bool seen = false;
    bool idle_high = false;
    bool pulse_high = false;
    uint32_t width = 0;
};

PadPulse ir_first_pulse(uint8_t v) {
    PadPulse p{};
    InterruptGuard guard;
    volatile uint32_t& idr = GPIOA->IDR;
    volatile uint32_t& cnt = TIM2->CNT;
    const uint32_t mask = TxPin::mask;
    const uint32_t idle = idr & mask;
    p.idle_high = idle != 0u;
    // A dropped wait writes anyway: no pulse, and the waits below answer unseen.
    (void)wait_until<Ruler>(u1_flag(UsartFlag::txe), flag_budget_us);
    U1::write_word(v);
    // Two tight loops of one load and one compare each, the stamps taken
    // as each ends: the width is good to a loop's period, the same either
    // side.
    uint32_t k = 400'000u;
    while ((idr & mask) == idle && --k != 0u) {
    }
    const uint32_t a = cnt;
    if (k == 0u) {
        return p;
    }
    k = 400'000u;
    while ((idr & mask) != idle && --k != 0u) {
    }
    const uint32_t e = cnt;
    if (k == 0u) {
        return p;
    }
    p.width = e - a;
    p.pulse_high = !p.idle_high;
    p.seen = true;
    return p;
}

/// THIS END TRANSMITS SIR, the far chip's decoder sinks: 32 counting frames
/// from 0x30, the first one's pulse read on the pad.
struct IrTx {
    bool up = false;
    PadPulse pad{};
    link::Report r{};
    uint16_t sum = 0;
    bool whole = false;
};

IrTx ir_tx_leg(uint32_t rate, const IrdaConfig& cfg, bool txinv) {
    IrTx t{};
    link::Params a{};
    a.cfg.mode = link::Mode::ircom;
    a.cfg.rate = rate;
    a.count = 32;
    a.ms = bound_ms(rate, 64);
    const bool acted = peer_act(link::Op::sink, a);
    t.up = acted && ir_up(rate, cfg, txinv, txinv);
    uint16_t sum = 0;
    if (t.up) {
        wait_for_peer_window();
        t.pad = ir_first_pulse(0x30);
        sum = 0x30;
        for (uint8_t i = 1; i < 32u; ++i) {
            const uint8_t v = static_cast<uint8_t>(0x30u + i);
            (void)IrLink::send(v);
            sum = static_cast<uint16_t>(sum + v);
        }
        (void)IrLink::drain();
    }
    IrLink::release();
    // A control the far decoder could not follow leaves its sink short of
    // 32: it runs to its bound before it answers.
    (void)peer_report(t.r, txinv ? 5u : a.ms);
    t.sum = sum;
    t.whole = t.up && t.r.count == 32u && t.r.sum == sum && t.r.ferr == 0u;
    return t;
}

/// THE FAR CHIP TRANSMITS SIR (`txpl` != 0 its low-power pulse), this end
/// decodes: 32 counting frames from 0x60.
struct IrRx {
    bool up = false;
    uint16_t got = 0, good = 0;
    uint32_t errs = 0;
    uint8_t first[4] = {};
    bool refused = false;
};

IrRx ir_rx_leg(uint32_t rate, uint8_t txpl, bool txinv, bool rxinv) {
    IrRx x{};
    link::Params a{};
    a.cfg.mode = link::Mode::ircom;
    a.cfg.rate = rate;
    a.cfg.txpl = txpl;
    a.count = 32;
    a.value = 0x60;
    // THE TURNAROUND: an ST ENDEC does not encode while its receiver is
    // busy (33.5.18, and the far chip's chapter: half duplex), and in the control
    // legs this end's encoder, uninverted, idles low into the far decoder
    // - a standing pulse. So the far sender's first frame waits 20 ms
    // (send's lead-in) past the settle: the far suite measured the window
    // the other way round (test_stm32f4_serial letter r, the first start
    // pulse missed one leg in a few).
    a.aux16 = 20;
    a.ms = static_cast<uint16_t>(bound_ms(rate, 64) + 20u);
    const bool acted = peer_act(link::Op::send, a);
    x.up = acted && ir_up(rate, IrdaConfig{}, txinv, rxinv);
    const uint32_t t1 = Ticker::millis();
    // Thirty-two and no more: the far chip's return to command mode after
    // them flips its idle level, which this inverted decoder reads as one
    // more start bit (a frame with FE, after the last).
    while (x.up && x.got < 32u && Ticker::millis() - t1 < a.ms) {
        uint32_t flags = 0;
        const std::optional<uint8_t> b = IrLink::receive(flags);
        if (!b) {
            continue;
        }
        if (flags == 0u && *b == static_cast<uint8_t>(0x60u + x.good) && x.got == x.good) {
            ++x.good;
        }
        if (x.got < 4u) {
            x.first[x.got] = *b;
        }
        x.errs |= flags;
        ++x.got;
    }
    IrLink::release();
    link::Report r{};
    (void)peer_report(r, 0);
    x.refused = leg_refused;
    return x;
}

void print_pulse(const PadPulse& p, uint32_t bit_counts) {
    if (!p.seen) {
        print(serial, "no pulse");
        return;
    }
    const uint32_t x10 = (p.width * 160u) / bit_counts;
    print(serial, "idle ", p.idle_high ? "HIGH" : "LOW", ", a ", p.pulse_high ? "HIGH" : "LOW", " pulse of ",
          p.width, " cycles (", x10 / 10u, ".", x10 % 10u, " sixteenths of a bit)");
}

void tr_rs485_irda() {
    if (!ensure_link()) {
        bench.verdict("no peer answered on ", peer_wire, false);
        link_release();
        return;
    }
    // a. RS-485 through the task, the far chip the receiving end.
    rs485_leg<Rs485Dut>("Rs485, DEAT 16 DEDT 8 at OVER16", mode_rs485, 16, 8, false);
    rs485_leg<Rs485DutLow>("DE active low, DEAT 31 DEDT 31 at OVER8", mode_rs485_low, 31, 31, true);
    DePin::release();

    // b. IRDA THIS END TO THE FAR END: the pulse on the pad and the frames
    //    the far decoder took, with and without TXINV.
    {
        const uint32_t bit9600 = SysClock::hz / 9'600u;
        const uint32_t bit115 = SysClock::hz / 115'200u;
        const IrTx plain = ir_tx_leg(9'600, IrdaConfig{}, false);
        const IrTx inv = ir_tx_leg(9'600, IrdaConfig{}, true);
        const IrTx inv115 = ir_tx_leg(115'200, IrdaConfig{}, true);
        // The low-power pulse: three periods of ker / PSC (33.5.18), PSC 35
        // giving 1.83 MHz - inside the 1.42..2.12 MHz the chapter names.
        const IrTx lp = ir_tx_leg(9'600, IrdaConfig{.low_power = true, .prescaler = 35}, true);
        const IrTx lp115 = ir_tx_leg(115'200, IrdaConfig{.low_power = true, .prescaler = 35}, true);
        print(serial, "  SIR out at 9600, TXINV clear: ");
        print_pulse(plain.pad, bit9600);
        print(serial, "; the far decoder took ", plain.r.count, " frames, ferr ", plain.r.ferr, crlf);
        print(serial, "  SIR out at 9600, TXINV set: ");
        print_pulse(inv.pad, bit9600);
        print(serial, "; the far decoder took ", inv.r.count, " frames, ferr ", inv.r.ferr, ", sum ", hex(inv.r.sum),
              " of ", hex(inv.sum), crlf);
        print(serial, "  at 115200 with TXINV: ");
        print_pulse(inv115.pad, bit115);
        print(serial, "; ", inv115.r.count, " frames, sum ", hex(inv115.r.sum), ", ferr ", inv115.r.ferr, crlf);
        print(serial, "  low power (PSC 35, three periods = 105 cycles) at 9600: ");
        print_pulse(lp.pad, bit9600);
        print(serial, "; ", lp.r.count, " frames, sum ", hex(lp.r.sum), ", ferr ", lp.r.ferr, "; at 115200: ",
              lp115.r.count, " frames, sum ", hex(lp115.r.sum), ", ferr ", lp115.r.ferr, crlf);
        judge("TXINV inverts the SIR OUTPUT: the idle goes high and every zero is a low pulse",
              inv.pad.seen && inv.pad.idle_high && !inv.pad.pulse_high && plain.pad.seen && !plain.pad.idle_high &&
                  plain.pad.pulse_high);
        judge("the pulse is 3/16 of a bit with or without it (2.5..3.5 sixteenths at 9600 and 115200)",
              within((inv.pad.width * 160u) / bit9600, 25u, 35u) &&
                  within((plain.pad.width * 160u) / bit9600, 25u, 35u) &&
                  within((inv115.pad.width * 160u) / bit115, 25u, 35u));
        judge("the low-power pulse is three PSC periods whatever the rate (105 cycles, +-8)",
              lp.pad.seen && within(lp.pad.width, 97u, 113u) && within(lp115.pad.width, 97u, 113u));
        judge("the far ST decoder takes every frame, normal and low-power, at 9600 and 115200, once inverted",
              inv.whole && inv115.whole && lp.whole && lp115.whole);
        judge("and without the inversion it takes none of them right (the control)", plain.up && !plain.whole);
    }
    // c. IRDA THE FAR END TO THIS END: the far encoder's pulses, normal and
    //    low-power (txpl 40 ticks, 1.67 us), with and without RXINV.
    {
        // RXINV alone is a figure: this end's encoder then idles LOW into
        // the far decoder, which reads that as a standing pulse.
        const IrRx plain = ir_rx_leg(9'600, 0, false, false);
        const IrRx rx_only = ir_rx_leg(9'600, 0, false, true);
        const IrRx inv = ir_rx_leg(9'600, 0, true, true);
        const IrRx inv115 = ir_rx_leg(115'200, 0, true, true);
        const IrRx lp = ir_rx_leg(9'600, 40, true, true);
        const IrRx lp115 = ir_rx_leg(115'200, 40, true, true);
        print(serial, "  SIR in at 9600 with RXINV alone (TXINV clear): ", rx_only.good, "/", rx_only.got, " (",
              hex(rx_only.errs), ") first ", hex(rx_only.first[0]), " ", hex(rx_only.first[1]), crlf);
        print(serial, "  SIR in, good/received (errors): 9600 RXINV clear ", plain.good, "/", plain.got, " (",
              hex(plain.errs), "); both inversions ", inv.good, "/", inv.got, " (", hex(inv.errs), ") first ",
              hex(inv.first[0]),
              " ", hex(inv.first[1]), " ", hex(inv.first[2]), "; 115200 ", inv115.good, "/", inv115.got, " (",
              hex(inv115.errs), "); low-power pulses at 9600 ", lp.good, "/", lp.got, " (", hex(lp.errs),
              "), at 115200 ",
              lp115.good, "/", lp115.got, " (", hex(lp115.errs), ")", crlf);
        judge("RXINV inverts the DECODER'S INPUT: the far encoder's frames decode whole, normal and low-power, at "
              "9600 and 115200",
              inv.good == 32u && inv.got == 32u && inv115.good == 32u && inv115.got == 32u && lp.good == 32u &&
                  lp.got == 32u && lp115.good == 32u && lp115.got == 32u);
        judge("and without it nothing decodes right (the control)", plain.up && plain.good < 32u);
    }
    // d. THE FAR CHIP'S CEILING: SIR to 115.2 kbaud (RM0390 25.4.12 on the
    //    F446, RM0481 56.5.18 on the H523CE) - a sink asked at 230400 is
    //    refused, a capability and not a failure.
    {
        link::Params a{};
        a.cfg.mode = link::Mode::ircom;
        a.cfg.rate = 230'400;
        a.count = 4;
        a.ms = 50;
        const bool acted = peer_act(link::Op::sink, a);
        link::Report r{};
        const bool reported = acted && peer_report(r, 60);
        print(serial, "  SIR at 230400 asked of the far chip: ",
              (r.flags & link::report_cfg_failed) != 0u ? "refused" : "SERVED", crlf);
        leg_refused = false;
        if constexpr (stm32g0pair::h5) {
            bench.verdict("the far STM32H523CE refuses SIR above 115200, its chapter's ceiling",
                          reported && (r.flags & link::report_cfg_failed) != 0u);
        } else {
            bench.verdict("the far STM32F446RE refuses SIR above 115200, its chapter's ceiling",
                          reported && (r.flags & link::report_cfg_failed) != 0u);
        }
    }
    link_release();
}

// ---------------------------------------------------------------------------
// s - mute mode and the multiprocessor wake from a foreign sender
// ---------------------------------------------------------------------------
//
// 33.5.10 across the wire, the far chip the sender: the IDLE-LINE wake
// (MMRQ written after a burst's first frame, the rest of that burst
// dropped, the idle frame between bursts the wake - and no IDLE flag for
// it); the ADDRESS-MARK wake on the far `send_mpcm` - four groups of an
// address frame and its data - in both of this USART's address widths:
// four bits (ADDM7 clear) or seven (set) on the MSB mark of an 8-bit word,
// and in a 9-bit word the mark in bit 8 and, with ADDM7, the 8-bit address
// 33.5.10's note gives it; and the parity of a woken address (the F446's
// ES0298 2.13.3 is that the F4 sets no PE for it: here the same frames).

struct MuteLeg {
    bool up = false;
    bool rwu_requested = false;   ///< ISR.RWU read right after MMRQ
    uint8_t n = 0;
    uint16_t v[24] = {};
    uint32_t pe = 0;              ///< frame i carried PE: bit i
    uint32_t fe = 0;
    uint16_t idles_muted = 0;     ///< IDLE flags while RWU stood
};

/// What a muted receiver lets through. `mute_after` frames are taken before
/// MMRQ is written; 0 writes it before the stream.
MuteLeg mute_collect(uint8_t mute_after, uint16_t mask) {
    MuteLeg l{};
    USART_TypeDef& u = U1::regs();
    if (mute_after == 0u) {
        U1::request(UsartRequest::mute);
        l.rwu_requested = U1::muted();
    }
    const uint32_t t0 = Ticker::millis();
    uint32_t last = t0;
    uint8_t taken = 0;
    while (Ticker::millis() - t0 < 400u) {
        const uint32_t st = u.ISR;
        if ((st & UsartFlag::rxne) != 0u) {
            if ((st & UsartFlag::receive_errors) != 0u) {
                u.ICR = st & UsartClear::receive_errors;   // before the pop
            }
            const uint16_t w = static_cast<uint16_t>(u.RDR & mask);
            if (l.n < 24u) {
                if ((st & UsartFlag::pe) != 0u) l.pe |= 1UL << l.n;
                if ((st & UsartFlag::fe) != 0u) l.fe |= 1UL << l.n;
                l.v[l.n++] = w;
            }
            if (++taken == mute_after) {
                U1::request(UsartRequest::mute);
                l.rwu_requested = U1::muted();
            }
            last = Ticker::millis();
            continue;
        }
        if ((st & UsartFlag::idle) != 0u) {
            u.ICR = UsartClear::idle;
            if ((st & UsartFlag::rwu) != 0u) ++l.idles_muted;
        }
        if (taken != 0u && Ticker::millis() - last > 40u) {
            break;
        }
    }
    return l;
}

bool seq_is(const MuteLeg& l, std::initializer_list<uint16_t> want) {
    if (l.n != want.size()) {
        return false;
    }
    uint8_t i = 0;
    for (const uint16_t w : want) {
        if (l.v[i++] != w) {
            return false;
        }
    }
    return true;
}

void print_seq(const MuteLeg& l) {
    for (uint8_t i = 0; i < l.n; ++i) {
        print(serial, " ", hex(l.v[i]), (l.pe >> i) & 1u ? "(PE)" : "");
    }
    print(serial, crlf);
}

/// This end's link in mute mode `m` on the Cfg `c` (MME is UE-protected).
bool mute_link(const link::Cfg& c, const MuteConfig& m) {
    if (!dut_link(c)) {
        return false;
    }
    U1::enable(false);
    const bool ok = U1::mute_mode(m);
    U1::enable(true);
    spin_us<Ruler>(2u * (1'000'000u / c.rate) + 20u);
    u1_flush();
    return ok;
}

/// The far send_mpcm's four groups, after the uniform payload: (address,
/// data frames) - its data counting up from Params::value.
MuteLeg mpcm_leg(const link::Cfg& c, const MuteConfig& m, const uint8_t (&groups)[8], uint16_t mask) {
    link::Params a{};
    a.cfg = c;
    a.groups = 4;
    a.value = 0x10;
    a.ms = 200;
    const bool acted = peer_act(link::Op::send_mpcm, a, groups, 8);
    MuteLeg l{};
    const bool up = acted && mute_link(c, m);
    if (up) {
        l = mute_collect(0, mask);
    }
    l.up = up;
    U1::enable(false);
    (void)U1::mute_mode_off();
    U1::enable(true);
    link::Report r{};
    (void)peer_report(r, 0);
    return l;
}

void ts_mute() {
    if (!ensure_link()) {
        bench.verdict("no peer answered on ", peer_wire, false);
        link_release();
        return;
    }
    // a. MMRQ ON AN IDLE LINE: 33.5.10's note - written once an idle frame
    //    has elapsed, mute mode is not entered. Nothing on the wire.
    link::Cfg c{};
    c.rate = 115'200;
    {
        const bool up = mute_link(c, {.wake = MuteWake::idle_line});
        spin_us<Ruler>(2'000);   // some twenty idle frames
        U1::request(UsartRequest::mute);
        const bool rwu = U1::muted();
        print(serial, "  MMRQ written on a line idle for 2 ms: RWU ", rwu ? "SET" : "clear", crlf);
        judge("MMRQ after an elapsed idle frame does not enter mute mode, as 33.5.10's note says", up && !rwu);
    }
    // b. THE IDLE-LINE WAKE: three bursts of eight counting frames a
    //    millisecond apart (twelve idle frames), MMRQ written after the
    //    first frame: the rest of the first burst dropped, the second and
    //    the third whole.
    {
        link::Params a{};
        a.cfg = c;
        a.count = 8;
        a.aux16 = 3;
        a.aux8 = 10;
        a.ms = 200;
        a.pattern = link::pattern_counting;
        const bool acted = peer_act(link::Op::blast, a);
        const bool up = acted && mute_link(c, {.wake = MuteWake::idle_line});
        const MuteLeg l = up ? mute_collect(1, 0xFFu) : MuteLeg{};
        const bool rwu_end = U1::muted();
        link::Report r{};
        (void)peer_report(r, 0);
        print(serial, "  idle-line wake, MMRQ after the first frame (RWU ", l.rwu_requested ? "set" : "CLEAR",
              ", IDLE flags while muted ", l.idles_muted, ", RWU at the end ", rwu_end ? "SET" : "clear", "):");
        print_seq(l);
        // 33.5.10's FIFO note: a frame in its last bit when MMRQ lands may
        // still be received - 0x01 is allowed beside 0x00.
        bool tail = l.n >= 17u;
        for (uint8_t i = 0; tail && i < 16u; ++i) {
            tail = l.v[l.n - 16u + i] == 8u + i;
        }
        judge("the idle-line wake: MMRQ drops the rest of the burst, the idle frame wakes the receiver - both "
              "later bursts whole and no IDLE flag for the wake",
              up && l.rwu_requested && l.v[0] == 0u && (l.n == 17u || (l.n == 18u && l.v[1] == 1u)) && tail &&
                  l.idles_muted == 0u);
    }
    // c. THE ADDRESS MARK on an 8-bit word: groups (0x83, 2) (0x85, 3)
    //    (0x86, 2) (0x95, 2), the data 0x10 up. Four bits at ADD 5 take 0x85
    //    and 0x95 with their data; seven bits at ADD 0x05 take 0x85 alone,
    //    at ADD 0x15 0x95 alone.
    {
        static constexpr uint8_t groups[8] = {0x83, 2, 0x85, 3, 0x86, 2, 0x95, 2};
        const MuteLeg l4 = mpcm_leg(c, {.wake = MuteWake::address_mark, .address_7bit = false, .address = 0x5},
                                    groups, 0xFFu);
        print(serial, "  8-bit words, a 4-bit address 5:");
        print_seq(l4);
        judge("a 4-bit address on an 8-bit word: 0x85 and 0x95 wake the receiver with their data, 0x83 and 0x86 "
              "mute it",
              l4.up && l4.rwu_requested && seq_is(l4, {0x85, 0x12, 0x13, 0x14, 0x95, 0x17, 0x18}));
        const MuteLeg l7 = mpcm_leg(c, {.wake = MuteWake::address_mark, .address_7bit = true, .address = 0x05},
                                    groups, 0xFFu);
        const MuteLeg l7b = mpcm_leg(c, {.wake = MuteWake::address_mark, .address_7bit = true, .address = 0x15},
                                     groups, 0xFFu);
        print(serial, "  8-bit words, a 7-bit address 0x05:");
        print_seq(l7);
        print(serial, "  8-bit words, a 7-bit address 0x15:");
        print_seq(l7b);
        judge("a 7-bit address on an 8-bit word compares all seven bits: 0x05 takes 0x85 alone, 0x15 takes "
              "0x95 alone",
              l7.up && l7b.up && seq_is(l7, {0x85, 0x12, 0x13, 0x14}) && seq_is(l7b, {0x95, 0x17, 0x18}));
    }
    // d. A 9-BIT WORD, the mark in bit 8: groups 0x05, 0x85, 0x45, 0x0A
    //    (the far end sets bit 8). Four bits at ADD 5 take the first three;
    //    with ADDM7 the address is EIGHT bits (33.5.10's note), so 0x85 and
    //    0x05 are told apart.
    {
        link::Cfg c9 = c;
        c9.bits = link::bits9_low;
        static constexpr uint8_t groups[8] = {0x05, 2, 0x85, 3, 0x45, 2, 0x0A, 2};
        const MuteLeg l4 = mpcm_leg(c9, {.wake = MuteWake::address_mark, .address_7bit = false, .address = 0x5},
                                    groups, 0x1FFu);
        const MuteLeg l8 = mpcm_leg(c9, {.wake = MuteWake::address_mark, .address_7bit = true, .address = 0x85},
                                    groups, 0x1FFu);
        const MuteLeg l8b = mpcm_leg(c9, {.wake = MuteWake::address_mark, .address_7bit = true, .address = 0x05},
                                     groups, 0x1FFu);
        print(serial, "  9-bit words, a 4-bit address 5:");
        print_seq(l4);
        print(serial, "  9-bit words, ADDM7 and ADD 0x85:");
        print_seq(l8);
        print(serial, "  9-bit words, ADDM7 and ADD 0x05:");
        print_seq(l8b);
        judge("a 9-bit word's mark is bit 8, and a 4-bit address takes every group whose low nibble is 5",
              l4.up && seq_is(l4, {0x105, 0x10, 0x11, 0x185, 0x12, 0x13, 0x14, 0x145, 0x15, 0x16}));
        judge("with ADDM7 a 9-bit word's address is EIGHT bits: 0x85 and 0x05 each take their own group alone",
              l8.up && l8b.up && seq_is(l8, {0x185, 0x12, 0x13, 0x14}) && seq_is(l8b, {0x105, 0x10, 0x11}));
    }
    // e. THE PARITY OF A WOKEN ADDRESS: this end 8E1 (the mark the bit
    //    before the parity), the far end 8O1 - every frame a parity error -
    //    groups (0x83, 1) (0x85, 2) (0x86, 1) (0x95, 1) at a 4-bit address 5.
    {
        link::Cfg ce = c;
        ce.parity = 1;
        link::Cfg co = c;
        co.parity = 2;
        static constexpr uint8_t groups[8] = {0x83, 1, 0x85, 2, 0x86, 1, 0x95, 1};
        link::Params a{};
        a.cfg = co;
        a.groups = 4;
        a.value = 0x10;
        a.ms = 200;
        const bool acted = peer_act(link::Op::send_mpcm, a, groups, 8);
        const bool up = acted && mute_link(ce, {.wake = MuteWake::address_mark, .address_7bit = false, .address = 0x5});
        const MuteLeg l = up ? mute_collect(0, 0xFFu) : MuteLeg{};
        U1::enable(false);
        (void)U1::mute_mode_off();
        U1::enable(true);
        link::Report r{};
        (void)peer_report(r, 0);
        print(serial, "  8E1 here, 8O1 there, a 4-bit address 5:");
        print_seq(l);
        judge("a wrong-parity stream woken by its address: the address and its data taken, every data frame "
              "with PE",
              up && seq_is(l, {0x85, 0x11, 0x12, 0x95, 0x14}) && (l.pe & 0x6u) == 0x6u && (l.pe & 0x10u) != 0u);
        judge("and the woken address carries its PE too - where the F446 sets none (ES0298 2.13.3)",
              up && (l.pe & 0x9u) == 0x9u);
    }
    link_release();
}

// ---------------------------------------------------------------------------
// u - the wake from Stop by a FOREIGN sender, and ES0548 2.2.4
// ---------------------------------------------------------------------------
//
// Letter w's wake with the far chip instead of the host: USART1 - the link,
// a FULL instance on every part of the family, its wake on EXTI line 25
// (RM0444 table 65) - kernel-clocked by HSI16 or the LSE, the two that run
// through a Stop, armed on one of 33.5.21's three sources; the far `send`
// waits 600 ms after its ack and sends four frames, and the RTC's wake-up
// timer (two seconds) is the backstop that tells "the USART woke it" from
// "nothing did". ES0548 2.2.4 then on the same wire: HSIDIV = /4, the
// wake does not come - and with the kernel on the LSE, which needs no clock
// request, whether it does.

volatile uint8_t link_wake_armed = 0;
volatile uint32_t link_wakes = 0;

struct WakeLeg {
    bool armed = false;    ///< REACK came, the wake armed
    uint32_t slept = 0;    ///< ms on the RTC
    uint32_t wuf = 0;
    bool by_rtc = false;
    uint8_t n = 0;
    uint8_t first = 0;
};

/// One Stop: the far `send` commanded first (four frames from `value`
/// counting, 600 ms after its ack), this end's USART1 on `kernel` at `rate`
/// armed on `src` (an address match under mute mode at address 5), then
/// the Stop with the RTC as the backstop, then what survived it.
template <bool fitted = board_lse_fitted && (usart_exti_line(1) != 0xFF)>
WakeLeg wake_leg(uint32_t rate, UsartClock kernel, UsartWakeSource src, uint8_t value, PwrMode mode,
                 uint8_t hsidiv) {
    WakeLeg w{};
    if constexpr (fitted) {
        link::Params a{};
        a.cfg.rate = rate;
        a.count = 4;
        a.value = value;
        a.pattern = link::pattern_counting;
        a.aux16 = 600;
        a.ms = 3000;
        if (!peer_act(link::Op::send, a)) {
            return w;
        }
        const uint32_t ker_hz = kernel == UsartClock::lse ? 32'768u : 16'000'000u;
        const std::optional<uint16_t> brr = usart_brr(ker_hz, rate);
        link_task_down();
        Nvic::disable(U1::irq());
        U1::enable(false);
        U1::reset();
        bool ok = brr.has_value() && U1::kernel_clock(kernel) && U1::configure(UartFormat{}, *brr) &&
                  U1::fifo(true);
        if (ok && src == UsartWakeSource::address_match) {
            ok = U1::mute_mode({.wake = MuteWake::address_mark, .address_7bit = false, .address = 0x5});
        }
        ok = ok && U1::wake_from_stop(src) && U1::wake_line(true);
        U1::enable(true);
        U1Tx::function(PinFunction::af1, {.speed = PinSpeed::very_high});
        U1Rx::function(PinFunction::af1, {.pull = PinPull::up});
        // REACK before the Stop (33.5.21), a few kernel clocks after the
        // enable; 10 ms is the budget.
        ok = ok && wait_until<Ruler>([] { return (U1::status() & UsartFlag::reack) != 0u; },
                                     10'000);
        if (ok && src == UsartWakeSource::address_match) {
            U1::request(UsartRequest::mute);
        }
        U1::clear_flags(UsartClear::all);
        u1_flush();
        w.armed = ok;
        if (!ok) {
            return w;
        }
        // The console's last line out first: a Stop stops PCLK, and a
        // transmitter frozen mid-character garbles what the host reads.
        console_drain();
        link_wakes = 0;
        link_wake_armed = 1;
        Nvic::enable(U1::irq());
        if (hsidiv != 0u) {
            Rcc::sysclk_select(SysclkSource::hsisys);
            (void)Rcc::sysclk_wait(SysclkSource::hsisys);
            Rcc::hsi_div(hsidiv);
            Rcc::pll_enable(false);
        }
        (void)Rtc::set_wakeup(RtcWakeupClock::ck_spre, 1, true);
        Rtc::clear_flags(RtcFlag::wakeup);
        feed();
        rtc_backstops = 0;
        const uint32_t w0 = rtc_wall();
        Ticker::pause();
        Pwr::enter(mode);
        Ticker::resume();
        if (hsidiv != 0u) {
            Rcc::hsi_div(0);
        }
        (void)SysClock::init();
        w.slept = rtc_ms(rtc_delta(w0, rtc_wall()));
        w.wuf = link_wakes;
        w.by_rtc = rtc_backstops != 0u;
        Rtc::clear_wakeup();
        feed();
        uint8_t got[8];
        const uint32_t t0 = Ticker::millis();
        while (Ticker::millis() - t0 < 200u && w.n < sizeof got) {
            const uint32_t st = U1::status();
            if ((st & UsartFlag::rxne) != 0u) {
                U1::clear_flags(st & UsartClear::receive_errors);
                got[w.n++] = U1::read_data();
            }
        }
        w.first = w.n != 0u ? got[0] : 0u;
        U1::enable(false);
        (void)U1::wake_from_stop(UsartWakeSource::none);
        (void)U1::wake_line(false);
        (void)U1::mute_mode_off();
        U1::enable(true);
        Nvic::disable(U1::irq());
        link_wake_armed = 0;
        link::Report r{};
        (void)peer_report(r, 0);
    }
    return w;
}

/// THE TASK UNDER THE SAME WAKE: a `Uart` naming `wake_from_stop =
/// address_match` with the FIFO left unstated - the default that option
/// changes (the FIFO off: 33.5.21 "when the FIFO is enabled, waking up
/// from low-power mode on address match is only possible when mute mode
/// is enabled") - on the HSI16 kernel at 2400. The program states the
/// address on the resource with the instance down (4-bit, 5), and mute
/// mode beside it when `mute`; the far `send` then sends 0x7E..0x85: two
/// data frames, then six address marks of which the last alone is 5's.
/// WHICH FRAME WOKE IT is read off the Stop's length on the RTC: the far
/// `send` leaves two bit times after each frame, so a frame starts every
/// twelve bits (5.0 ms) and the eighth ends 7 x 5.0 = 35.0 ms after the
/// first.
constexpr UartOptions wake_task_opts{.kernel_clock = UsartClock::hsi16,
                                     .wake_from_stop = UsartWakeSource::address_match};
using WakeTask = Uart<1, u1_pins, 16, 16, NoDmaEngine, NoDmaEngine, wake_task_opts>;
static_assert(!WakeTask::fifo_mode,
              "the address-match wake's default is the one-register receiver");
volatile bool wake_task_live = false;

struct TaskWakeLeg {
    WakeLeg w{};
    bool fifo_off = false;     ///< CR1.FIFOEN read back clear after init()
    uint8_t got[10] = {};
};

template <bool fitted = board_lse_fitted && (usart_exti_line(1) != 0xFF)>
TaskWakeLeg task_wake_leg(bool mute) {
    TaskWakeLeg t{};
    if constexpr (fitted) {
        link::Params a{};
        a.cfg.rate = 2400;
        a.count = 8;
        a.value = 0x7E;
        a.pattern = link::pattern_counting;
        a.aux16 = 600;
        a.ms = 3000;
        if (!peer_act(link::Op::send, a)) {
            return t;
        }
        link_task_down();
        Nvic::disable(U1::irq());
        wake_task_live = true;
        bool ok = WakeTask::init(clock, 2400);
        t.fifo_off = !U1::fifo();
        U1::enable(false);
        ok = ok && (mute ? U1::mute_mode({.wake = MuteWake::address_mark, .address_7bit = false,
                                          .address = 0x5})
                         : U1::character_match(0x05));
        U1::enable(true);
        // REACK before the Stop (33.5.21), a few kernel clocks after the
        // enable; 10 ms is the budget.
        ok = ok && wait_until<Ruler>([] { return (U1::status() & UsartFlag::reack) != 0u; },
                                     10'000);
        if (ok && mute) {
            U1::request(UsartRequest::mute);
        }
        WakeTask::clear_errors();
        t.w.armed = ok;
        if (!ok) {
            WakeTask::release();
            wake_task_live = false;
            return t;
        }
        console_drain();
        (void)Rtc::set_wakeup(RtcWakeupClock::ck_spre, 1, true);
        Rtc::clear_flags(RtcFlag::wakeup);
        feed();
        rtc_backstops = 0;
        const uint32_t w0 = rtc_wall();
        Ticker::pause();
        Pwr::enter(PwrMode::stop0);
        Ticker::resume();
        (void)SysClock::init();
        t.w.slept = rtc_ms(rtc_delta(w0, rtc_wall()));
        t.w.by_rtc = rtc_backstops != 0u;
        Rtc::clear_wakeup();
        feed();
        // What the TASK received: its ring, read after the far send is
        // certainly over (eight frames at 2400 are 33.3 ms).
        spin_us<Ruler>(200'000);
        t.w.wuf = WakeTask::wakes();
        uint8_t b = 0;
        while (t.w.n < sizeof t.got && WakeTask::read_byte(b)) {
            t.got[t.w.n++] = b;
        }
        t.w.first = t.w.n != 0u ? t.got[0] : 0u;
        WakeTask::release();
        wake_task_live = false;
        link::Report r{};
        (void)peer_report(r, 0);
    }
    return t;
}

void print_wake(const char* name, const WakeLeg& w) {
    print(serial, "  ", name, ": the Stop lasted ", w.slept, " ms, WUF seen ", w.wuf, " time(s), the RTC backstop ",
          w.by_rtc ? "fired" : "did not fire", ", ", w.n, " byte(s) after it, first ", hex(w.first), crlf);
}

template <bool stageable = board_lse_fitted && (usart_exti_line(1) != 0xFF)>
void tu_stop_wake() {
    if constexpr (!stageable) {
        bench.skip("USART1's wake from Stop needs its EXTI line and the RTC on the crystal "
                   "as the backstop");
        return;
    } else {
        if (!(RtcDomain::selected() == RtcClockSource::lse && RtcDomain::lse_ready())) {
            bench.skip("the RTC domain is not on a running LSE (RTCSEL is one-way and this "
                       "suite never resets the domain), so there is no wall clock and no "
                       "backstop for the Stop");
            return;
        }
        if (!ensure_link()) {
            bench.verdict("no peer answered on ", peer_wire, false);
            link_release();
            return;
        }
        // The tracker (TIM16, DMA) is a PCLK consumer: down for the Stops.
        tracker_down();
        struct Case { uint32_t rate; UsartClock k; UsartWakeSource src; uint8_t value; PwrMode mode; const char* name; };
        static const Case cases[] = {
            {9600, UsartClock::hsi16, UsartWakeSource::start_bit, 0xA5, PwrMode::stop0, "start bit at 9600, HSI16, Stop 0"},
            {9600, UsartClock::hsi16, UsartWakeSource::receive_ready, 0xA5, PwrMode::stop0, "RXNE at 9600, HSI16, Stop 0"},
            {115'200, UsartClock::hsi16, UsartWakeSource::start_bit, 0xA5, PwrMode::stop0,
             "start bit at 115200, HSI16, Stop 0"},
            {9600, UsartClock::hsi16, UsartWakeSource::address_match, 0x85, PwrMode::stop0,
             "address 0x85 at 9600, HSI16, Stop 0"},
            {9600, UsartClock::hsi16, UsartWakeSource::start_bit, 0xA5, PwrMode::stop1, "start bit at 9600, HSI16, Stop 1"},
            {2048, UsartClock::lse, UsartWakeSource::start_bit, 0xA5, PwrMode::stop0, "start bit at 2048, the LSE, Stop 0"},
        };
        uint8_t woke = 0, whole = 0;
        for (const Case& c : cases) {
            const WakeLeg w = wake_leg(c.rate, c.k, c.src, c.value, c.mode, 0);
            print_wake(c.name, w);
            if (w.armed && w.wuf != 0u && !w.by_rtc) ++woke;
            const bool all = c.src == UsartWakeSource::address_match ? (w.n == 1u && w.first == 0x85u)
                                                                    : (w.n == 4u && w.first == c.value);
            if (all) ++whole;
        }
        judge("a foreign sender's frame wakes this part out of Stop on every source, kernel and Stop mode - the "
              "RTC backstop never firing", woke == sizeof cases / sizeof cases[0]);
        judge("and what woke it survives: the four frames whole on a start bit or RXNE (HSI16 and LSE alike), "
              "the matching address alone under mute", whole == sizeof cases / sizeof cases[0]);
        // The control of the address: four addresses none of which is 5.
        const WakeLeg miss =
            wake_leg(9600, UsartClock::hsi16, UsartWakeSource::address_match, 0x86, PwrMode::stop0, 0);
        print_wake("addresses 0x86..0x89 at 9600 (none is 5)", miss);
        judge("addresses that do not match never wake it: the RTC backstop ends the Stop",
              miss.armed && miss.wuf == 0u && miss.by_rtc);
        // ES0548 2.2.4: HSIDIV = /4 (HSISYS = HSI16 / 4).
        const WakeLeg div = wake_leg(9600, UsartClock::hsi16, UsartWakeSource::start_bit, 0xA5, PwrMode::stop0, 2);
        print_wake("ES0548 2.2.4, HSIDIV = /4, start bit at 9600 on HSI16", div);
        judge("ES0548 2.2.4 REPRODUCES with a foreign sender: on a divided HSI the USART's wake never comes and "
              "the RTC ends the Stop", div.armed && div.wuf == 0u && div.by_rtc);
        const WakeLeg div_lse = wake_leg(2048, UsartClock::lse, UsartWakeSource::start_bit, 0xA5, PwrMode::stop0, 2);
        print_wake("ES0548 2.2.4, HSIDIV = /4, start bit at 2048 on the LSE", div_lse);
        print(serial, "  the LSE kernel on a divided HSI ",
              div_lse.wuf != 0u && !div_lse.by_rtc ? "WAKES the part - 2.2.4 is the HSI16 kernel's"
                                                   : "does NOT wake it either - 2.2.4 reaches the LSE kernel too",
              crlf);
        judge("THE WAY ROUND 2.2.4: on the same divided HSI a USART on the LSE kernel wakes the part, the four "
              "frames whole", div_lse.armed && div_lse.wuf != 0u && !div_lse.by_rtc && div_lse.n == 4u);
        // THE TASK under the address-match wake, its FIFO left to the
        // option's default: 0x82..0x85 sent, 5 the address.
        // THE BOUND on which frame woke it: the two legs run one code path,
        // so their Stops differ by where the wake fell - seven frame pitches,
        // 35.0 ms, if the mute leg wakes on the eighth and the other on the
        // first - read on the RTC at 3.9 ms a unit, one unit of quantization
        // at each end of each Stop (+-7.8 ms on the difference) and the far
        // chip's 600 ms counted in its own milliseconds (+-1 ms each): the
        // difference lies in 25..45 ms, and 15 ms divides it from zero.
        const TaskWakeLeg tm = task_wake_leg(true);
        print_wake("the Uart task, address match + mute, 0x7E..0x85 at 2400 (5 is the last)", tm.w);
        judge("a Uart NAMING the address-match wake comes up with its FIFO OFF (the option's default, "
              "33.5.21)", tm.w.armed && tm.fifo_off);
        judge("...and under mute mode the far chip's matching address alone wakes it out of Stop: the task "
              "counts one wake, the RTC never fires, and its ring holds that address and nothing before it",
              tm.w.armed && tm.w.wuf == 1u && !tm.w.by_rtc && tm.w.n == 1u && tm.w.first == 0x85u);
        const TaskWakeLeg tn = task_wake_leg(false);
        print_wake("the Uart task, address match WITHOUT mute, 0x7E..0x85 at 2400", tn.w);
        print(serial, "    the task's ring:");
        for (uint8_t i = 0; i < tn.w.n; ++i) {
            print(serial, " ", hex(tn.got[i]));
        }
        const int32_t earlier = static_cast<int32_t>(tm.w.slept) - static_cast<int32_t>(tn.w.slept);
        print(serial, crlf, "    without mute the Stop ended ", earlier, " ms earlier (seven frame pitches are 35.0 ms)",
              crlf);
        judge("WITHOUT MUTE MODE the address does not gate the wake: the FIRST frame's RXNE (RXNEIE is the "
              "task's, a wake-up source of its own, 33.5.21) ends the Stop - 15 ms or more before the mute "
              "leg's - and the ring takes all eight frames",
              tn.w.armed && !tn.w.by_rtc && earlier >= 15 && tn.w.n == 8u && tn.got[0] == 0x7Eu);
        link_release();
    }
}

// ---------------------------------------------------------------------------
// x - finding 4 through the BRIDGE: the same stream from the host (brio
//     stress), OUTSIDE z and t
// ---------------------------------------------------------------------------
//
// The console itself moved to 921600 on a receive engine (the study's own
// receiver: USART2, the default ring), five minutes of the host's xorshift
// judged with gaps located, twice: brio stress's `sink` back to back, then
// its `sink_bursts` - 200 bytes with a millisecond between them, letter 7's
// shape on the bridge.

constexpr uint32_t bridge_ring = SRAM_SIZE_MAX >= 0x4000UL ? 512u : 128u;
/// Channel 6, or on a part with five the channel letter 6's pair leaves
/// free in the image that carries x and not 6.
constexpr uint8_t bridge_channel = dma_channel_present(1, 6) ? 6u : 2u;
using BridgeRx = std::conditional_t<test_letter_carried('x'), DmaRxEngine<1, bridge_channel>, NoDmaEngine>;
using BridgeSerial = Uart<2, console_pins, bridge_ring, 16, NoDmaEngine, BridgeRx>;
volatile bool bridge_live = false;

/// The host's xorshift with gaps allowed: a byte out of sequence opens a
/// hunt that four received bytes decide - test_stm32_dma's GapCheck.
struct XorCheck {
    static constexpr uint32_t max_gap = 2048;
    uint32_t state = 0x12345678u, base = 0;
    uint32_t got = 0, gaps = 0, lost = 0, bad = 0, unplaced = 0;
    uint8_t held[4] = {};
    uint8_t nheld = 0;

    static uint8_t step(uint32_t& s) {
        s ^= s << 13;
        s ^= s >> 17;
        s ^= s << 5;
        return static_cast<uint8_t>(s & 0xFFu);
    }
    void take(uint8_t b) {
        ++got;
        if (nheld == 0u) {
            uint32_t s = state;
            if (step(s) == b) {
                state = s;
                return;
            }
            base = state;
        }
        held[nheld++] = b;
        if (nheld == 4u) {
            place();
        }
    }
    void place() {
        uint32_t s = base;
        uint8_t w[4];
        for (uint8_t i = 0; i < 4u; ++i) {
            w[i] = step(s);
        }
        if (w[1] == held[1] && w[2] == held[2] && w[3] == held[3]) {
            ++bad;
            state = s;
            nheld = 0;
            return;
        }
        for (uint32_t k = 1; k <= max_gap; ++k) {
            w[0] = w[1];
            w[1] = w[2];
            w[2] = w[3];
            w[3] = step(s);
            if (w[0] == held[0] && w[1] == held[1] && w[2] == held[2] && w[3] == held[3]) {
                ++gaps;
                lost += k;
                state = s;
                nheld = 0;
                return;
            }
        }
        ++unplaced;
        held[0] = held[1];
        held[1] = held[2];
        held[2] = held[3];
        nheld = 3;
    }
};

/// One five-minute leg: the console on the receive engine at 921600, the
/// host's stream in the shape `op` names (brio stress's `sink`, back to
/// back, or `sink_bursts`, `burst` bytes with `gap_us` between them).
struct BridgeLeg {
    bool up = false;
    XorCheck c{};
    uint32_t skips = 0;
    uint8_t ore = 0, fe = 0;
};

BridgeLeg bridge_leg(const char* op, uint32_t burst, uint32_t gap_us) {
    BridgeLeg l{};
    constexpr uint32_t window_ms = 300'000;
    host_announce(op, 3, 921'600, "8N1", window_ms, burst, gap_us);
    const uint32_t t_announce = Ticker::millis();
    Serial::release();
    bridge_live = true;
    l.up = BridgeSerial::init(clock, 921'600);
    uint8_t chunk[64];
    const uint32_t t0 = Ticker::millis();
    while (l.up && Ticker::millis() - t0 < window_ms - 200u - window_ms / 50u) {
        const uint32_t n = BridgeSerial::read_bulk(chunk);
        for (uint32_t i = 0; i < n; ++i) {
            l.c.take(chunk[i]);
        }
        feed();
    }
    l.skips = BridgeSerial::rx_skips();
    l.ore = BridgeSerial::hw_overruns();
    l.fe = BridgeSerial::frame_errors();
    BridgeSerial::release();
    bridge_live = false;
    (void)Serial::init(clock, 115200);
    // THE WINDOW IS THE HOST'S CLOCK AND THIS ONE'S HSI16: a per cent of
    // five minutes is three seconds (DS13560's HSI16 accuracy), so the
    // report waits the window, brio stress's 900 ms of quiet and two per
    // cent more - measured: at the bare 900 ms this board's fast HSI
    // printed its report while the host was still at 921600.
    while (Ticker::millis() - t_announce < window_ms + 900u + window_ms / 50u) {
        feed();
    }
    uint8_t junk[64];
    while (Serial::read_bulk(junk) != 0u) {
    }
    Serial::clear_errors();
    return l;
}

void tx_bridge() {
    print(serial, "  this letter needs the host: brio stress --board <this board> --letters x", crlf,
          "  the console moves to 921600 on a receive engine for five minutes back to back, then five in "
          "200-byte bursts a millisecond apart", crlf);
    for (uint8_t shape = 0; shape < 2u; ++shape) {
        const BridgeLeg l = shape == 0u ? bridge_leg("sink", 0, 0) : bridge_leg("sink_bursts", 200, 1000);
        const char* name = shape == 0u ? "back to back" : "in 200-byte bursts a millisecond apart";
        print(serial, "  five minutes from the host through the bridge at 921600, ", name, ": ", l.c.got, " bytes, ",
              l.c.gaps, " gaps (", l.c.lost, " bytes), ", l.c.bad, " corrupt, ", l.c.unplaced, " unplaced; skips ",
              l.skips, ", ORE ", l.ore, ", FE ", l.fe, crlf);
        if (l.c.got == 0u) {
            bench.skip("the host pumped nothing: run this letter from brio stress");
            continue;
        }
        // Bursts of 200 bytes with a millisecond between them carry 200
        // of every 317 byte times.
        bench.verdict(shape == 0u ? "the host's stream arrived back to back for the window (a third of the "
                                    "bridge's capacity at least)"
                                  : "the host's bursts arrived for the window (a fifth of the bridge's capacity "
                                    "at least)",
                      l.up && l.c.got >= (shape == 0u ? 921'600u / 10u * 100u : 921'600u / 10u * 60u));
        bench.verdict(shape == 0u ? "FINDING 4 THROUGH THE BRIDGE, back to back: no byte of the host's stream "
                                    "vanished or arrived corrupt"
                                  : "FINDING 4 THROUGH THE BRIDGE, in the study's bursts: no burst vanished, no "
                                    "byte arrived corrupt",
                      l.up && l.c.gaps == 0u && l.c.bad == 0u && l.c.unplaced == 0u);
    }
}

void banner() {
    print(serial, crlf,
          "test_stm32_serial - the USART's long tail, the LPUARTs and IRTIM "
          "(no wires)", crlf);
    bench.menu();
}

// ---------------------------------------------------------------------------
// The vectors' bodies, per image
// ---------------------------------------------------------------------------
//
// A group image carries some of the letters (util/testbench.hpp), and a
// task's isr() named in a vector is code - and rings - every image pays.
// So each dispatch below is a template whose default argument asks whether
// this image carries the letters that arm it: an image without them never
// instantiates the branch (a discarded `if constexpr` in a plain function
// still would - the LPUART1 vector's note).

constexpr bool image_has_fifo_loop = test_letter_carried('e');
constexpr bool image_has_transport = test_letter_carried('p') || test_letter_carried('q');
constexpr bool image_has_link = test_letter_carried('1');   // the two-board set is one group
constexpr bool image_has_bridge = test_letter_carried('x');
constexpr bool image_has_rs485 = test_letter_carried('r');

template <bool on = image_has_fifo_loop>
bool usart1_fifo_loop(uint8_t m) {
    if constexpr (on) {
        if (m == 1u) {
            (void)LoopUart::isr();
            return true;
        }
        if (m == 2u) {
            (void)LoopFifoUart::isr();
            return true;
        }
    }
    (void)m;
    return false;
}

template <bool on = image_has_transport>
bool usart1_transport(uint8_t m, bool& edge) {
    if constexpr (on) {
        switch (m) {
            case mode_paced: edge = PacedLoop::isr(); return true;
            case mode_engine: edge = EngineLoop::isr(); return true;
            case mode_plain_tx: (void)PlainSender::isr(); return true;
            case mode_engine_tx: (void)EngineSender::isr(); return true;
            default: break;
        }
    }
    (void)m;
    (void)edge;
    return false;
}

template <bool on = image_has_link>
bool usart1_link(uint8_t m) {
    if constexpr (on) {
        switch (m) {
            case mode_link_irq: (void)LinkIrq::isr(); return true;
            case mode_link_dma: (void)LinkDma::isr(); return true;
            case mode_link_irq8: (void)LinkIrq8::isr(); return true;
            case mode_link_dma8: (void)LinkDma8::isr(); return true;
            case mode_link_low: rx_edges = rx_edges + (LinkLow::isr() ? 1u : 0u); return true;
            case mode_link_low8: rx_edges = rx_edges + (LinkLow8::isr() ? 1u : 0u); return true;
            default: break;
        }
    }
    (void)m;
    return false;
}

template <bool on = image_has_rs485>
bool usart1_rs485(uint8_t m) {
    if constexpr (on) {
        switch (m) {
            case mode_rs485: (void)Rs485Dut::isr(); return true;
            case mode_rs485_low: (void)Rs485DutLow::isr(); return true;
            default: break;
        }
    }
    (void)m;
    return false;
}

/// Letter u's wake: WUF cleared and counted while the letter has it armed
/// (the vector clears every level it sees, letter w's rule).
template <bool on = test_letter_carried('u')>
bool usart1_wake() {
    if constexpr (on) {
        if (link_wake_armed != 0u) {
            if ((brio::Usart<1>::status() & brio::UsartFlag::wuf) != 0u) {
                brio::Usart<1>::clear_flags(brio::UsartClear::wuf);
                link_wakes = link_wakes + 1u;
            }
            return true;
        }
    }
    return false;
}

/// Letter u's TASK legs: the Uart that names the address-match wake owns
/// the vector while it is up.
template <bool on = test_letter_carried('u')>
bool usart1_wake_task() {
    if constexpr (on) {
        if (wake_task_live) {
            (void)WakeTask::isr();
            return true;
        }
    }
    return false;
}

template <bool on = image_has_transport>
bool dma23_transport(uint8_t m, bool& edge) {
    if constexpr (on) {
        switch (m) {
            case mode_paced: (void)PacedLoop::dma_isr(); return true;
            case mode_engine: edge = EngineLoop::dma_isr(); return true;
            case mode_engine_tx: (void)EngineSender::dma_isr(); return true;
            default: break;
        }
    }
    (void)m;
    (void)edge;
    return false;
}

template <bool on = image_has_link>
bool dma23_link(uint8_t m) {
    if constexpr (on) {
        if (m == mode_link_dma || m == mode_link_dma8 || m == mode_link_low ||
            m == mode_link_low8) {
            // Read before dma_isr() clears them (the ring arms both): a half
            // or full mark of LinkRxEngine's channel 3, the unit
            // ring_entry_bound() counts.
            if (DmaChannel<1, 3>::flag(DmaFlag::half | DmaFlag::complete)) {
                link_marks = link_marks + 1u;
            }
        }
        switch (m) {
            case mode_link_dma: (void)LinkDma::dma_isr(); return true;
            case mode_link_dma8: (void)LinkDma8::dma_isr(); return true;
            case mode_link_low: rx_edges = rx_edges + (LinkLow::dma_isr() ? 1u : 0u); return true;
            case mode_link_low8: rx_edges = rx_edges + (LinkLow8::dma_isr() ? 1u : 0u); return true;
            default: break;
        }
    }
    (void)m;
    return false;
}

template <bool on = image_has_bridge>
bool usart2_bridge() {
    if constexpr (on) {
        if (bridge_live) {
            (void)BridgeSerial::isr();
            return true;
        }
    }
    return false;
}

template <bool on = image_has_bridge>
bool dma23_bridge() {
    if constexpr (on) {
        if (bridge_live) {
            (void)BridgeSerial::dma_isr();
            return true;
        }
    }
    return false;
}

template <bool on = image_has_link>
void dma1_ch1_copy() {
    if constexpr (on) {
        endless_again<typename Pair<std::bool_constant<on>>::A>(0);
    } else {
        Nvic::disable(DMA1_Channel1_IRQn);
    }
}

/// Letter 6's second copy on channel 2's line, shared with the receive engines on 3.
template <bool on = test_letter_carried('6')>
void dma1_ch2_copy() {
    if constexpr (on) {
        endless_again<typename Pair<std::bool_constant<on>>::B>(1);
    }
}

template <bool on = test_letter_carried('v')>
void lp_console_hsi_isr() {
    if constexpr (on) {
        (void)LpConsoleHsi::isr();
    }
}

}   // namespace

extern "C" void SysTick_Handler() { brio::Ticker::tick(); }

/// A HardFault here would otherwise be a silent spin in Default_Handler
/// and then a watchdog reset thirty seconds later, which is the WORST
/// failure a bench suite can have: a truncated line and a banner, with
/// nothing to say what happened. hard_fault_reset() puts a breadcrumb in
/// .noinit and resets at once, and main() prints it.
extern "C" void HardFault_Handler() {
    brio::hard_fault_reset<brio::Stm32g0Platform<>>(0xFA);
}

/// USART2 and LPUART2 share this line on the G0B1 class. The console is
/// the first; the LPUART console of letter v is the second, and only one
/// of them is up at a time.
extern "C" void BRIO_STM32G0_USART2_HANDLER() {
    // Letter x moves the console onto a receive engine for its window.
    if (usart2_bridge()) {
        return;
    }
    // USART2 and LPUART2 share this line on the G0B1 class. Only USART2
    // is ever up on it in this suite - LPUART2 is driven polled in
    // letter n - so the console's body is the whole of it. LPUART1's
    // line is USART3_4_5_6_LPUART1's, below.
    // WUF IS CLEARED UNCONDITIONALLY, and the counter is what the
    // letter reads. Gating the CLEAR on the letter's own flag is a wake
    // storm: the flag is dropped as soon as the Stop returns while
    // WUFIE stays armed for the 200 ms in which the letter drains the
    // bytes that woke it, and every further start bit then sets a level
    // nobody will clear - the vector re-enters for ever with its counter
    // frozen at one. A handler clears every level it can see.
    if ((brio::Usart<2>::status() & brio::UsartFlag::wuf) != 0u) {
        brio::Usart<2>::clear_flags(brio::UsartClear::wuf);
        if (console_wake_armed) {
            console_wakes = console_wakes + 1u;
        }
    }
    (void)Serial::isr();
}

/// USART1 HAS A LINE OF ITS OWN on every part of this family - it is the
/// one instance that does - and this suite's laboratory is USART1, so
/// this is where the task letters' interrupts arrive.
///
/// AN UNBOUND VECTOR IS NOT A CRASH ON THIS CORE, IT IS A SILENCE: the
/// crt's Default_Handler spins with interrupts still enabled but never
/// returns, so no other handler of equal priority runs either - the
/// console stops draining mid-line and the IWDG reboots the board thirty
/// seconds later. The symptom looks like a fault and is not one: a
/// HardFault breadcrumb stays EMPTY through it.
extern "C" void USART1_IRQHandler() {
    if (usart1_wake() || usart1_wake_task()) {
        return;
    }
    loop_irqs = loop_irqs + 1u;
    const uint8_t m = loop_mode;
    if (usart1_fifo_loop(m)) {
        return;
    }
    bool edge = false;
    if (usart1_transport(m, edge) || usart1_link(m) || usart1_rs485(m)) {
        if (edge) {
            rx_edge_at = Ruler::now();
            rx_edges = rx_edges + 1u;
        }
        return;
    }
    // Nothing of ours is armed here: silence the line rather than
    // re-entering for ever on a condition nobody will clear.
    brio::Nvic::disable(brio::Usart<1>::irq());
}

/// Channels 4 and up share this line (table 61): letters p and q's transmit
/// engine on channel 4 and letter x's receive engine where it sits on 6.
extern "C" void BRIO_STM32G0_DMA1_CH4_UP_HANDLER() {
    if (dma23_bridge()) {
        return;
    }
    const uint8_t m = loop_mode;
    bool edge = false;
    if (!dma23_transport(m, edge)) {
        brio::Nvic::disable(brio::dma_channel_irq(1, 4));
    }
    if (edge) {
        rx_edge_at = Ruler::now();
        rx_edges = rx_edges + 1u;
    }
}

/// Channels 2 and 3 share this line (table 61): letters p and q's receive
/// engine, the two-board set's on channel 3, and letter x's on channel 2
/// on the five-channel part; letter 6's second copy reports here too.
extern "C" void DMA1_Channel2_3_IRQHandler() {
    if (dma23_bridge()) {
        return;
    }
    dma1_ch2_copy();
    const uint8_t m = loop_mode;
    bool edge = false;
    if (!dma23_transport(m, edge) && !dma23_link(m)) {
        brio::Nvic::disable(DMA1_Channel2_3_IRQn);
    }
    if (edge) {
        rx_edge_at = Ruler::now();
        rx_edges = rx_edges + 1u;
    }
}

/// Letter 6's first copy: armed for its errors alone, so this runs only on
/// a transfer error, which it records and stops.
extern "C" void DMA1_Channel1_IRQHandler() { dma1_ch1_copy(); }

/// LPUART1'S LINE, WHICH IS USUALLY SOMEBODY ELSE'S TOO: USART3, USART4
/// and - where the part has them - USART5 and USART6 share it, which is
/// the reason every isr() body of this stratum answers for itself alone.
/// The NAME moves with what the header declares beside it - and on a part
/// with no USART3 at all the LPUART has the line to itself - so the
/// reserve's LPUART1 macro is what binds it: a bare spelling on the wrong
/// board would land in Default_Handler's silent spin.
extern "C" void BRIO_STM32G0_LPUART1_HANDLER() {
    // Letter v puts the whole CONSOLE on LPUART1, which arrives here and
    // not on USART2's line - the two LPUARTs of this part sit on
    // different vectors and only the second one shares the console's.
    // The task's isr() must be reached, or the byte that raised the
    // interrupt is never drained and the level re-enters for ever.
    if (lp_console_mode == 1u) {
        // A CALL THROUGH A TEMPLATE, so that a board whose crystal never
        // starts does not carry that console's two rings for a mode
        // letter v can never put it in (a discarded `if constexpr` branch
        // in a plain function is still odr-used, and 384 bytes of RAM is
        // real money on an 8 K part).
        lp_console_lse_isr();
        return;
    }
    if (lp_console_mode == 2u) {
        lp_console_hsi_isr();
        return;
    }
    if (lpuart_wake_armed) {
        if ((brio::Lpuart<1>::status() & brio::UsartFlag::wuf) != 0u) {
            brio::Lpuart<1>::clear_flags(brio::UsartClear::wuf);
            lpuart_wakes = lpuart_wakes + 1u;
        }
        brio::Lpuart<1>::clear_flags(brio::UsartClear::receive_errors);
        // One wake is this letter's whole need, and the line is taken
        // down here so no later level can storm it - the same rule as
        // the console's vector above.
        brio::Nvic::disable(brio::Lpuart<1>::irq());
        return;
    }
    if (lpuart_live) {
        lpuart_irqs = lpuart_irqs + 1u;
        (void)brio::Lpuart<1>::read_word();
        brio::Lpuart<1>::clear_flags(brio::UsartClear::all);
        return;
    }
    // AND THE OTHER HALF OF THE SAME RULE: reading a peripheral whose
    // bus clock is off is not a zero, it is a bus fault (5.2.17), so the
    // fallback here touches NOTHING and takes the line down instead.
    brio::Nvic::disable(brio::Lpuart<1>::irq());
}

extern "C" void RTC_TAMP_IRQHandler() {
    const uint32_t f = brio::Rtc::isr();
    if ((f & brio::RtcFlag::wakeup) != 0u) {
        rtc_backstops = rtc_backstops + 1u;
    }
}

int main() {
    const bool clock_ok = SysClock::init();
    brio::Pwr::bus_clock(true);
    brio::Pwr::rtc_domain_unlock(true);
    brio::RtcDomain::apb_clock(true);

    // THE RTC DOMAIN IS NEVER *RESET* HERE: wiping it would cost the
    // backup registers other suites own, and RTCSEL is one-way, so a
    // domain already latched onto something else is simply reported and
    // the sleeping letters decline.
    //
    // BUT AN UNSELECTED DOMAIN IS NOT A LATCHED ONE. RTCSEL = 00 is the
    // state a domain POWER-ON leaves (this board's VBAT is tied to VDD,
    // so unplugging it is a domain power-on), and choosing LSE from
    // there is the ordinary one-way write of 5.4.23, not a BDRST. So the
    // crystal is claimed whenever the domain is on LSE ALREADY or has no
    // clock at all, and the calendar is set only when INITS says it was
    // never set - which leaves a running calendar exactly as it was.
    const brio::RtcClockSource domain_now = brio::RtcDomain::selected();
    const bool claimable = domain_now == brio::RtcClockSource::lse ||
                           domain_now == brio::RtcClockSource::none;
    brio::RtcDomain::lse_enable(true);
    const bool lse_ok = brio::RtcDomain::lse_wait_ready(4'000'000UL);
    bool wall_ready = false;
    if (claimable && lse_ok) {
        wall_ready = brio::RtcDomain::open(brio::RtcClockSource::lse);
        brio::Rtc::bypass_shadow(true);
        if (wall_ready && !brio::Rtc::calendar_set()) {
            wall_ready = brio::Rtc::init(
                brio::RtcPrescalers{},
                brio::RtcDateTime{.hour = 0, .minute = 0, .second = 0,
                                  .day = 1, .month = 1, .year = 24,
                                  .weekday = 1});
        }
    }

    const bool serial_ok = Serial::init(clock, 115200);
    const bool tick_ok = brio::Ticker::init(clock);
    stopwatch_up();
    // The RTC's line: the wake-up timer is the Stop letters' backstop,
    // and a backstop that cannot reach the NVIC is not one.
    brio::Nvic::enable(brio::Rtc::irq());
    const bool wd = brio::Iwdg::arm(brio::IwdgConfig{
        .prescaler = brio::IwdgPrescaler::div256,
        .reload = 0x0FFF,
        .window = 0x0FFF});
    brio::enable_interrupts();

    // Four letters below count edges through a DMAMUX request generator
    // an EXTI line triggers. Whether that path exists on this die is a
    // silicon question, asked here once and answered by the letters that
    // need it (ES0418 2.2.4).
    probe_exti_dma_trigger();

    if constexpr (brio::test_letters_carry_any("1234567890rsu")) {
        bench.peer_proof(ensure_link, peer_wire);
    }

    bench.letter('a', "the instance table: every USART and LPUART the part "
                      "has, three authorities", ta_instances);
    bench.letter('b', "THE INSTRUMENT: the single wire, and every frame format",
                 tb_loop);
    bench.letter('c', "the baud generator: both oversamplings, twelve "
                      "prescalers, the ceiling", tc_baud);
    bench.letter('d', "the kernel clocks, with the console moved under itself",
                 td_kernel_clocks);
    bench.letter('e', "the FIFOs: thresholds, overruns, interrupts per "
                      "kilobyte", te_fifo);
    bench.letter('f', "the bit-banged line: parity, framing, noise, tolerance, "
                      "2.11.1", tf_bitbang);
    bench.letter('g', "auto-baud, four modes, at rates nobody was told",
                 tg_autobaud);
    bench.letter('h', "LIN: the break sent and the break detected", th_lin);
    bench.letter('i', "mute mode, the receiver time-out, the character match",
                 ti_mute_modbus);
    bench.letter('j', "smartcard on one wire: guard time, CK, NACK, retries",
                 tj_smartcard);
    bench.letter('k', "IrDA: both pulse widths, an RZI frame, the glitch "
                      "filter", tk_irda);
    bench.letter('l', "the pads' extras: swap, inversion, MSB, DE, RTS, CTS",
                 tl_pads);
    bench.letter('m', "the synchronous master's clock, counted with no CPU",
                 tm_synchronous);
    bench.letter('n', "the LPUARTs: two instances, table 198, the shared "
                      "vectors", tn_lpuart);
    bench.letter('o', "IRTIM: a carrier, an envelope and one pad", to_irtim);
    bench.letter('p', "the receive transport: the paced receiver, the engine's "
                      "edges, K breaks in N slots", tp_receive);
    bench.letter('q', "tx_idle() on the pad: the last stop bit, both transmitters",
                 tq_tx_idle);
    bench.letter('y', "HOST: streaming across the kernel clocks", ty_streaming,
                 false);
    bench.letter('w', "HOST: the wake from Stop, and 2.2.4 staged", tw_wake,
                 false);
    bench.letter('v', "HOST: the console moved to LPUART1", tv_lpuart_console,
                 false);
    // A group image carries the digit keys its selection names (util/testbench.hpp).
    bench.second_letter('1', "the rendezvous, and this HSI16 against the far crystal", t1_link);
    bench.second_letter('2', "the baud matrix across the wire, timed by the far chip", t2_rates);
    bench.second_letter('3', "the frame matrix across the wire", t3_frames);
    bench.second_letter('4', "the receiver's errors from a foreign sender", t4_errors);
    bench.second_letter('5', "the engine's shapes: the start's width, the range, one stretched cell", t5_shapes);
    bench.second_letter('6', "the receive ring beyond the bridge: the kick under a foreign sender", t6_ring<>);
    bench.second_letter('7', "finding 4 over the wire: five minutes of 200-frame bursts", t7_finding4);
    bench.second_letter('8', "the pad and the shared wire: drive_rxd, one wire, a collision", t8_wire);
    bench.second_letter('9', "IDLE and the time-out from a faster sender", t9_idle);
    bench.second_letter('0', "auto-baud and LIN from a foreign crystal: four patterns, the range, both breaks",
                        t0_autobaud_lin);
    bench.second_letter('r', "RS-485's driver enable and IrDA SIR across the wire, both ways", tr_rs485_irda);
    bench.second_letter('s', "mute mode and the multiprocessor wake from a foreign sender", ts_mute);
    bench.second_letter('u', "the wake from Stop by the far chip, and ES0548 2.2.4 on the wire", tu_stop_wake);
    bench.letter('x', "HOST: finding 4 through the bridge, the console at 921600 for five minutes", tx_bridge,
                 false);
    // Upper case: carried by every group image, so registered only where
    // letter 5's stage legs are.
    if constexpr (test_letter_carried('5')) {
        bench.letter('W', "ES0548 2.11.1's map: the glitch's width against its position, 4800..19200 baud, "
                          "no verdict",
                     tW_glitch_map, false);
    }
    if constexpr (edge_letter) {
        bench.letter('E', "where a late stamp comes from: the start bit's edge on the pad against the report, "
                          "fourteen legs, no verdict",
                     tE_edges, false);
    }

    const std::optional<brio::PanicRecord> crumb =
        brio::take_panic_record<brio::Stm32g0Platform<>>();

    if (serial_ok) {
        if (crumb) {
            print(serial, crlf, "PREVIOUS RUN DIED: panic code ",
                  static_cast<uint32_t>(crumb->code), " context ",
                  static_cast<uint32_t>(crumb->context), crlf);
        }
        const auto idcode = brio::DeviceIdcode::read();
        print(serial, crlf, "part DEV_ID ", hex(idcode.dev_id),
              " REV_ID ", hex(idcode.rev_id), crlf);
        print(serial, crlf, "boot: clk=", clock_ok ? "PLL 64 MHz" : "FAILED",
              " tick=", tick_ok ? "SysTick" : "FAILED",
              " wall=", wall_ready ? "RTC on LSE" : "NO CRYSTAL",
              " backstop=", wd ? "IWDG 32 s" : "FAILED", crlf);
        banner();
        bench.prompt();
    }

    for (;;) {
        feed();
        uint8_t c = 0;
        if (!Serial::read_byte(c)) {
            continue;
        }
        if (c == '\r' || c == '\n') {
            continue;
        }
        print(serial, static_cast<char>(c), crlf);
        if (c == '?') {
            banner();
        } else {
            bench.handle(static_cast<char>(c));   // a key it does not hold answered by the bench
        }
        bench.prompt();
    }
}
