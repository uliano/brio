/*
 * i2c.hpp
 *
 * The I2C of the CH32V203 and the CH32V303 (RM ch. 19, which carries no
 * device-class note: the same block on every class of this stratum) as a
 * bus for a program: a sensor or a memory read and written from an
 * active object (a component of a brio program with its own event
 * queue, served one event at a time by the kernel,
 * docs/learn/introduction.md) through the arbiter of util/i2c_bus.hpp
 * (the active object that runs the posted requests one after another and
 * replies to each with an event, util/bus_master.hpp), or this chip as a
 * target another controller addresses. A tenure is one use of the bus,
 * from the START to the STOP; a request's buffers are lent, which is to
 * say the sender keeps them untouched and in scope until the reply
 * arrives (kernel/borrowed.hpp). Up to two instances, host and client,
 * 7- and 10-bit addresses, dual addressing and the general call, two
 * speeds with fast mode's two duty shapes, clock stretching, PEC and the
 * SMBus bits, two DMA requests per instance - the STM32F1's I2C under
 * WCH's register names, an event machine (SB, ADDR, BTF, ADD10, STOPF,
 * RxNE, TxE and the errors) over two vectors per instance, one for
 * events and one for errors. Three layers, the shape brio's SPI and I2C
 * drivers share:
 *
 *  - `I2c<n>` is the resource: the register block, its gate and reset,
 *    the clock arithmetic, the flags and the sequences that clear them,
 *    the control bits as verbs. It decides nothing.
 *  - `I2cHost<n, pins, TxEngine, RxEngine>` is the host util/
 *    i2c_bus.hpp's I2cBus drives: the Request holds addr, tx and tx_len, rx
 *    and rx_len, reply, speed and engine, one bus tenure that is a write, a
 *    read, a write-then-read with a repeated START, or the empty probe. The
 *    outcome vocabulary is i2c_bus.hpp's (a NACK on the address, a NACK on a byte, arbitration
 *    lost, a bus error), with one code of the engine's own beside it,
 *    i2c_dma_fault.
 *  - `I2cClient<n, pins>` is the target side: a polled surface and two
 *    ISR bodies, deliberately thin, because a client is a protocol and
 *    which protocol is the application's.
 *
 * The smallest use, a register write-then-read through the arbiter
 * (docs/ch32vx03/i2c.md, its opening):
 *
 *     using Bus = brio::I2cHost<1>;                       // PB6 SCL, PB7 SDA, no engines
 *     using Arb = brio::I2cBus<Bus, P, 4, brio::BusPassThrough,
 *                              brio::ticks_from_ms<P>(20)>;
 *
 *     BRIO_CH32_VECTOR(i2c1_ev_handler) {
 *         if (Bus::isr()) { brio::post<Arb>(brio::TransferDone{Bus::status()}); }
 *     }
 *     BRIO_CH32_VECTOR(i2c1_er_handler) {
 *         if (Bus::error_isr()) { brio::post<Arb>(brio::TransferDone{Bus::status()}); }
 *     }
 *
 *     // In main(), after the clock task's init() and before the kernel runs:
 *     if (!Bus::init(clock)) {                            // PB1 must be 4..60 MHz
 *         // no timing at this PB1, or a column the part refuses: no bus
 *     }
 *
 *     // In a handler of Probe. out and in are lent until I2cDone.
 *     brio::post<Arb>(Bus::Request{.addr = 0x2C,
 *                                  .tx = brio::lend<brio::Lease::reply>(out), .tx_len = 4,
 *                                  .rx = brio::lend<brio::Lease::reply>(in),  .rx_len = 2,
 *                                  .reply = brio::reply_to<Probe, brio::I2cDone>(),
 *                                  .speed = brio::I2cSpeed::fast_400k});
 *
 *     // In Probe's dispatch, the reply: in holds the two bytes only on i2c_ok.
 *     brio::match(e, [](const brio::I2cDone& done) {
 *         if (done.status != brio::i2c_ok) {
 *             // a code of util/i2c_bus.hpp: what the wire did instead
 *         }
 *     });
 *
 * where `P` is the platform, `clock` the clock task's tag, `out` and `in`
 * the caller's static byte arrays and `Probe` the active object the I2cDone
 * goes to; `4` is the arbiter's pending_depth (how many requests wait
 * behind the one on the wire), `BusPassThrough` its policy and the last
 * argument its per-bus timeout in ticks (util/i2c_bus.hpp and
 * util/bus_master.hpp define all three), which must sit above the longest
 * request the program posts: a write-then-read of 255 + 255 bytes is 46 ms of
 * wire at 100 kHz. PB1 is the peripheral bus whose clock, PCLK1, the
 * peripheral counts. `Arb` is listed in the program's Tenuto (the kernel's
 * scheduler, kernel/tenuto.hpp), and the bindings use the startup code's names
 * for the instance's two vectors (ch32vx03/src/glue/startup_ch32vx03.S) with
 * BRIO_CH32_VECTOR (pfic.hpp).
 *
 * Who calls what, and from where. init(), release(), unstick() and
 * recover() are setup and recovery verbs, main context: init() once in
 * main(), after the clock task's init() (the timing is solved from the
 * PB1 rate the clock type claims, not from the hardware); start() and
 * release() time their bounded waits on the STK and unstick() its half
 * bits, so they want the ticker running by then (without it each bound is
 * a count of polls, longer than named), init() does not. The arbiter calls
 * recover() from its own dispatch on a timed-out tenure. init() waits for
 * nothing beyond the RCC's reset pulse; release() waits, bounded by
 * stop_drain_us, for the last tenure's STOP to leave CTLR1 before it
 * disables the block. start() is
 * called by the arbiter from its dispatch, main context, and waits
 * there, bounded, for the last tenure's STOP to leave CTLR1
 * (stop_drain_us, 5 ms) and then for BUSY to clear (bus_free_us,
 * 100 us), both timed on the STK at the rate the clock type claims -
 * with the counter stopped each is a count of polls.
 * When the first runs out start() writes nothing, answers the request
 * i2c_timeout and returns true: no START, no event vector, and the arbiter
 * free for the next request. When the second runs out wait_bus_free()
 * judges the lines over it: a BUSY left standing over an idle wire is
 * reset and the START set; the lines moving answer the request
 * i2c_bus_busy and the lines still with one low i2c_line_held, both with
 * nothing written; and with BUSY clear a line read low answers
 * i2c_line_held too (util/i2c_bus.hpp). isr(), error_isr() and dma_isr() are the vectors' bodies:
 * the program's handlers call them and nothing else does; each runs to
 * completion. In the entry that clears ADDR, isr() polls TxE in up to
 * two waits of at most txe_polls STAR1 reads each (before the first
 * byte, then before the second byte or the repeated START), leaving the
 * byte to the buffer interrupt (TxE under ITBUFEN, served by the same
 * event vector) when a bound runs out; and a read of three bytes or more
 * on the event vector ends, after its second BTF, with a wait
 * for the last byte's RxNE of at most 100 000 STAR1 polls
 * (wait_until()) - a bound that runs out ends the tenure i2c_bus_error,
 * that byte unread, and whether a case reaches it is not recorded. dma_isr() waits too, bounded, when
 * a write's completion finds BTF up (end_behind()). unstick() spins
 * its half bits on delay_us(), nine pulses and a STOP at most. The
 * Request's two buffers are lent from the post to the I2cDone the
 * arbiter replies with: the vectors read and write them in place, so
 * they stay untouched and in scope until then, which nothing checks.
 * status() and busy() are one load each, legal from any context;
 * commit() is a DynamicClock's, after a prepare() that found the bus idle. The client's
 * polled verbs are the loop's; its service() and error_service() are
 * the vectors' bodies for a client whose interrupts are armed, and a
 * polled client calls service() from its loop (docs/ch32vx03/i2c.md's
 * polled target). Without engines nothing here masks interrupts but the
 * host's fail_over(), around a decision of a few instructions, and the
 * client's commit(), around one load and one store (their comments). With
 * them, init(), recover() and release() stop the channels, and wherever
 * a DMA block starts or ends - those three verbs, and the vectors as a
 * block starts or completes - a channel taken into or given back from
 * the count of active bus masters is counted under an InterruptGuard of
 * a few instructions (ch32vx03/dma.hpp's count() and uncount(),
 * ch32vx03/bus_activity.hpp). init(), unstick() and recover() turn the
 * instance's two PFIC lines off while they work, release() turns them
 * off for good, and an init() that answers false leaves them off. A
 * request posted after an init() refused at the timing finds no valid
 * timing for its speed and start() answers it i2c_rejected at once; a
 * re-init refused at the AFIO step keeps the earlier init()'s table, so
 * start() does not refuse such a request (the controller reset, its two
 * lines off).
 *
 * The machine this chapter prescribes is a set of software sequences,
 * each stretching SCL low until it completes (19.3's notes): EVT5 (SB
 * up: read STAR1, write the address), EVT6 (ADDR up: read STAR1 then
 * STAR2), EVT8 (TxE: write DATAR), EVT8_2 (TxE and BTF: the last byte
 * is out, STOP or repeated START), EVT7 (RxNE: read DATAR) - and a
 * receive procedure that depends on the count: one byte wants ACK
 * cleared before ADDR is cleared and STOP set right after; two bytes
 * want POS set with ACK, ACK cleared after ADDR, and the pair read
 * after one BTF; three or more run on RxNE until three remain, then
 * wait for BTF twice - the first clears ACK and reads N-2, the second
 * sets STOP and reads N-1 and N. All of it is in `isr()`, phase by
 * phase, and the reason the ITBUFEN enable is switched on and off
 * during a tenure: TxE and RxNE interrupt only while the byte pump
 * needs them, BTF (under ITEVTEN alone) carries the rest. ITEVTEN
 * itself is on from start() to the completion and off between tenures:
 * the BTF a write's STOP is requested on stands until that STOP is on
 * the wire, and a vector left on re-enters for all that time (isr()
 * says what was measured). A DMA block takes it down as well: the
 * channel's completion ends the block, and the event vector has nothing
 * to serve in it. The entry that clears ADDR loads the
 * first two bytes itself (the data register and the shifter), so a write
 * of one or two bytes and a register index take no per-byte interrupt;
 * CTLR2's enables move in one store each time (control2()).
 *
 * The repeated START of a write-then-read is requested while the last
 * written byte is still going out, on the TxE that says it went into
 * the shifter - the peripheral generating it at the end of that byte -
 * and not on the BTF after it. Measured on the CH32V303VCT6 with its two
 * controllers on one bus: requested after BTF, with the host holding
 * SCL low past the byte's acknowledge, the target never raised RxNE for
 * that last byte - it acknowledged it and lost it, in silence, at every
 * count from one to four and at both speeds, I2C1 or I2C2 as the
 * target - where a write closed by a STOP delivered every byte; with the
 * START requested a byte earlier (WCH's own example does it there)
 * every byte arrives. A register write followed by a read of it is
 * exactly this shape, and such a target would lose the register number.
 * A CH32V203C8T6 target on another board did not lose it under a
 * CH32V303VCT6 host, at one to four bytes with the START requested at BTF
 * and 20 us past it (docs/ch32vx03/i2c.md), so the loss wants one core
 * serving both ends - the CH32V303VCT6's own two controllers here, and
 * the CH32V203C8T6's self-link below. The DMA
 * path does the same: the transmit block's completion arms the TxE that
 * says its last byte left the data register. A TxE served later than one
 * byte time falls back to the BTF order - which a target of another
 * family takes, and a CH32V203C8T6 target too. The same loss was measured
 * on the CH32V203C8T6's own self-link (its I2C2 the target, polled by the
 * loop): the BTF order loses the last written byte there too, where a
 * target served from its own vector takes it in both orders.
 *
 * This is not the chapter's order, and it has a price in the error path.
 * 19.3 ends a write at EVT8_2 ("TxE=1, BTF=1, request to set the stop
 * bit", figure 19-4), and 19.12.1's START bit says nothing of a START
 * held to the end of the byte under way (its STOP bit does say so). With
 * the START requested on the TxE and the target refusing that last byte,
 * the NACK arrives with the START still pending: answered as an address
 * NACK and with STOP set beside the standing START, it was misreported as
 * i2c_nack_addr and left the controller master with both bits up
 * (measured; the CH32V00x's twin wedged its next tenure at 400 kHz). So
 * the phase between that request and SB is its own (`restart`), and a
 * NACK there is i2c_nack_data. The repeated START is not withdrawn: the
 * controller generates it after the refused byte all the same, and a
 * CTLR1 store at the NACK that clears START and sets STOP - START is a
 * bit "the user code" may clear (19.12.1) - races that generation. The
 * race is won with the core at 48 MHz and above and lost at 8 MHz: at
 * 100 kHz every refusal left STOP standing over a controller still
 * master of the bus (CTLR1 0x201, STAR2 MSL|BUSY|TRA) and the next tenure
 * parked (measured on the CH32V203C8T6's self-link, docs/ch32vx03/i2c.md).
 * So the refusal touches nothing at the NACK: the Sr is let out, and its
 * SB closes the tenure with the one sequence EVT5 allows (19.3) - the
 * address with the WRITE bit, and STOP requested behind it, "after the
 * current byte transfer" (19.12.1) - a void write, Sr A P on the wire,
 * its ADDR cleared or its own NACK taken before the tenure reports
 * i2c_nack_data. 19.5.2's STOP after a NACK is that STOP, behind the Sr
 * the controller sent of its own accord.
 *
 * The bus clock is PB1 and the chapter puts a ceiling on it. CTLR2's
 * FREQ states that clock in whole megahertz and 19.12.2 confines the
 * field to 000100b..111100b, 4 to 60 MHz: the number has to fit, so a
 * PB1 above 60 MHz has no legal FREQ and init() refuses it. The
 * stratum's PB1 ceiling is 72 MHz (clock.hpp), so this is the one
 * chapter whose peripheral cannot be used at the top of the tree - a
 * program that wants I2C keeps PB1 at or below 60 MHz, which is an HCLK
 * of 60 MHz or less, undivided, or one above 72 and up to 120 MHz
 * through the /2 prescaler (clock.hpp's pclk1_hz_at(); an HCLK above 60
 * and up to 72 MHz is PB1's own rate and is refused too, and an HCLK
 * above 120 MHz - the family's ceiling of 144 MHz among them - gives
 * PB1 more than 60 MHz through the same /2, 72 MHz at 144, refused as
 * well). The rise-time register says the same thing from the other
 * side: standard mode's TRISE is (1000 ns x Fpclk) + 1 and its six bits
 * overflow just past 60 MHz.
 *
 * There is a rise-time register here, unlike on the CH32V00x: RTR
 * (19.12.9), six bits, reset 0x02, which 19.12.9 says can be set only
 * with PE clear - measured, it takes a write with PE set, as CKCFGR and
 * FREQ do (docs/ch32vx03/i2c.md), and timing() writes it with PE clear
 * all the same - holding the longest rise the block must plan for as (rise / Tpclk) + 1. The
 * SCL timing is therefore three registers - CTLR2.FREQ, CKCFGR (CCR
 * under F/S and DUTY) and RTR - and `i2c_timing_for()` solves all
 * three, taking the wire's rise time in nanoseconds as an argument
 * because the wire is not a property of the silicon: a bench pulled up
 * by a peer's 40 kOhm internal pulls rises in about a microsecond where
 * 4.7 kOhm resistors take a tenth of that, and the block's data setup
 * and hold times are generated from what it has been told. Told
 * nothing, it is told the mode's own maximum - 1000 ns in standard
 * mode, 300 ns in fast mode, the two numbers the I2C specification
 * states.
 *
 * The CCR arithmetic is the F1's: standard mode divides by 2 x CCR,
 * fast mode by 3 x CCR at DUTY 2 and 25 x CCR at DUTY 16/9, rounded up
 * here so a bus never runs faster than asked.
 *
 * The DMA requests are channels (dma_engine.hpp, table 11-5): I2C1
 * transmits on 6 and receives on 7, I2C2 on 4 and 5. On this family the
 * channel is the request, so an engine slot naming any other channel is
 * refused at compile time. Which mechanism moves a request's data is the
 * program's to name, per request (Request::engine, util/i2c_bus.hpp's
 * I2cEngine): `interrupt`, the default, moves every byte from the event
 * vector, one entry a byte, and touches no channel; `dma` puts every data
 * half on the engines at any length - the bytes written on the transmit
 * block, the bytes read on the receive block - and asks for engines
 * bound, or start() answers i2c_rejected with nothing on the wire. The
 * address, the repeated START and the end stay the event vector's either
 * way. No length is beyond the engines on this block: 19.9 sets none on
 * either direction, a read of three bytes or more has CTLR2.LAST NACK the
 * block's last byte (19.12.2), a read of two has POS set with ACK and ACK
 * cleared after ADDR's clear (19.12.1's note on POS), and a read of one has
 * its NACK prepared before the address and its STOP set right after ADDR's
 * clear (19.3's EVT6_1), as the event vector's own procedures have, the
 * channel moving the bytes alone.
 *
 * LAST's NACK follows the channel: it lands on the byte after the one the
 * channel moved next to last (19.9's EOT_1). A channel held off through the
 * last byte's acknowledge leaves that byte acknowledged, and the target clocks
 * one more out when the channel comes back; the reply is exact, and that byte
 * is gone from a target whose reads have an effect. So a read of three or more
 * under `dma` can lose one byte off the target when a block above the channel
 * starts while the second-last byte is on the wire and lasts past the last
 * (measured, docs/ch32vx03/i2c.md). POS sets a read of two's NACK before any
 * byte moves, so that read cannot. A launch
 * the engine refuses leaves that half on the event vector (I2cHost's
 * comment). In sleep the bus matrix serves the core alone (this stratum's
 * finding, docs/ch32vx03/README.md): a DMA channel enabled is counted as
 * a working bus master (ch32vx03/bus_activity.hpp) and the kernel's idle
 * path does not sleep while one is, so a `dma` tenure holds the program
 * awake for its block, exactly as usart.hpp's engines do. Which engine
 * costs the core less at which length, and what `dma` costs a program
 * that would sleep, is docs/ch32vx03/i2c.md's guidance; nothing here
 * reads it.
 *
 * BUSY is the wire, and it can be left standing. 19.12.7 defines BUSY as
 * "SDA or SCL has a low level", cleared when a STOP is detected. A START
 * set while the bus is busy waits - for the STOP, or for the controller's
 * own tick, whichever comes first: with SCL standing high and SDA held
 * low it reaches the wire about 85 us after the edge that made the bus
 * busy, or a multiple of 80 us after that (measured on the CH32V303VCT6,
 * and a CH32V203C8T6's START left on the same beat), which is why a
 * tenure into a line a stuck target holds is answered and not parked. A
 * START set on a free bus, or pending when a STOP frees it, is committed
 * and reaches SDA some 5 us later whatever the wire does meanwhile - which
 * is how two controllers' STARTs meet and the arbitration decides
 * (docs/ch32vx03/i2c.md). And a tenure that ends without the peripheral
 * seeing its own STOP leaves BUSY standing over an idle wire. That is
 * 19.12.1's own case for SWRST ("when no stop condition is detected on
 * the bus but the busy bit is 1"), a hand staging makes it (measured),
 * and `start()` answers it: when BUSY has stood for the whole of
 * bus_free_us and no read in that time found either line low
 * (wait_bus_free()), the chapter's reset is taken and the whole
 * configuration written again, so a bus another controller is clocking does
 * not pass; a foreign clock whose high phase is longer than the bound is
 * taken for an idle wire (docs/ch32vx03/i2c.md).
 *
 * The pads are a column (afio.hpp, table 10-34). I2C1 has two: the
 * default PB6/PB7 and code 1's PB8/PB9. I2C2 has no remap field - one
 * column, PB10/PB11, from the datasheet's pin table. `I2cPins` carries
 * the code and init() writes it, refused where the part bonds no pad of
 * it. The SMBus alert pad does not move with the column (PB5 for I2C1,
 * PB12 for I2C2, datasheet 3.2) and is the application's to claim: no
 * verb here drives it.
 *
 * How many instances a part has is `device::i2c_count` and nothing else
 * (the datasheets' tables 2-1 and 2-1-1): the CH32V203F6 has none at all
 * - I2C1 lives on PB6/PB7 and that package bonds neither - the parts up
 * to the CH32V203K8 have I2C1 alone, and the CH32V203C8 and RB and all
 * four CH32V303 parts have both. An instance a part has not got does not
 * compile.
 *
 * Not covered yet: 10-bit addressing on the host side (the resource has
 * the mode and the client matches such an address; the host's header
 * sequence, EVT9, has no user - i2c_bus.hpp's Request carries a 7-bit
 * address on every stratum); PEC as a tenure shape (the resource has
 * the enable and the register, no Request asks for it); the SMBus
 * protocols above the bits (ARP, the host notify, the alert response) -
 * there is no SMBus device on this bench; a wake from a sleep on an
 * address match, which this family's PWR chapter does not offer.
 */

#pragma once

#include <stdint.h>

#include <optional>
#include <span>
#include <type_traits>

#include "ch32vx03/afio.hpp"
#include "ch32vx03/clock.hpp"
#include "ch32vx03/delay.hpp"
#include "ch32vx03/device.hpp"
#include "ch32vx03/dma_engine.hpp"
#include "ch32vx03/pfic.hpp"
#include "ch32vx03/pin.hpp"
#include "kernel/borrowed.hpp"
#include "kernel/post.hpp"
#include "util/clock.hpp"
#include "util/i2c_bus.hpp"
#include "util/vector_need.hpp"

namespace brio {

// =============================================================================
// The registers (tables 19-1 and 19-2): sixteen bits at a four-byte stride
// =============================================================================

struct I2cRegs {
    volatile uint16_t CTLR1;    ///< 0x00
    uint16_t RESERVED0;
    volatile uint16_t CTLR2;    ///< 0x04
    uint16_t RESERVED1;
    volatile uint16_t OADDR1;   ///< 0x08
    uint16_t RESERVED2;
    volatile uint16_t OADDR2;   ///< 0x0c
    uint16_t RESERVED3;
    volatile uint16_t DATAR;    ///< 0x10
    uint16_t RESERVED4;
    volatile uint16_t STAR1;    ///< 0x14
    uint16_t RESERVED5;
    volatile uint16_t STAR2;    ///< 0x18
    uint16_t RESERVED6;
    volatile uint16_t CKCFGR;   ///< 0x1c
    uint16_t RESERVED7;
    volatile uint16_t RTR;      ///< 0x20 the rise time
    uint16_t RESERVED8;
};

constexpr uint32_t i2c_base_for(uint8_t n) {
    return n == 1 ? pb1_base + 0x5400 : n == 2 ? pb1_base + 0x5800 : 0;
}

/// Both instances hang on PB1, which is their gate, their reset line and
/// the clock CTLR2.FREQ must state.
constexpr Bus i2c_bus_for(uint8_t) { return Bus::pb1; }

constexpr uint32_t i2c_gate_for(uint8_t n) {
    return n == 1 ? rcc_pb1_i2c1 : n == 2 ? rcc_pb1_i2c2 : 0;
}

constexpr Irq i2c_event_irq_for(uint8_t n) { return n == 1 ? Irq::i2c1_ev : Irq::i2c2_ev; }
constexpr Irq i2c_error_irq_for(uint8_t n) { return n == 1 ? Irq::i2c1_er : Irq::i2c2_er; }

/// Does THIS PART have that instance (datasheet table 2-1)?
constexpr bool i2c_present(uint8_t n) { return n >= 1u && n <= device::i2c_count; }

/// Table 11-5's two rows per instance, read through dma_engine.hpp so
/// that the slots live in exactly one place - and the channel numbers of
/// those slots, which is what a message prints.
constexpr DmaSlot i2c_dma_tx_slot(uint8_t n) {
    return dma_request_channel(n == 1 ? DmaRequest::i2c1_tx : DmaRequest::i2c2_tx);
}
constexpr DmaSlot i2c_dma_rx_slot(uint8_t n) {
    return dma_request_channel(n == 1 ? DmaRequest::i2c1_rx : DmaRequest::i2c2_rx);
}
constexpr uint8_t i2c_dma_tx_channel(uint8_t n) { return i2c_dma_tx_slot(n).channel; }
constexpr uint8_t i2c_dma_rx_channel(uint8_t n) { return i2c_dma_rx_slot(n).channel; }

// CTLR1 (19.12.1)
inline constexpr uint16_t i2c_pe        = 1u << 0;
inline constexpr uint16_t i2c_smbus     = 1u << 1;
inline constexpr uint16_t i2c_smbtype   = 1u << 3;
inline constexpr uint16_t i2c_enarp     = 1u << 4;
inline constexpr uint16_t i2c_enpec     = 1u << 5;
inline constexpr uint16_t i2c_engc      = 1u << 6;
inline constexpr uint16_t i2c_nostretch = 1u << 7;
inline constexpr uint16_t i2c_start     = 1u << 8;
inline constexpr uint16_t i2c_stop      = 1u << 9;
inline constexpr uint16_t i2c_ack       = 1u << 10;
inline constexpr uint16_t i2c_pos       = 1u << 11;
inline constexpr uint16_t i2c_pec       = 1u << 12;
inline constexpr uint16_t i2c_alert     = 1u << 13;
inline constexpr uint16_t i2c_swrst     = 1u << 15;
/// The CTLR1 bits a PE clear takes down that are the PROGRAM'S SETTINGS
/// rather than one transfer's. 19.12.1 names five bits the hardware
/// clears with PE - ACK, ALERT, PEC, POS and START (its sentence for ACK
/// and ALERT reads "when PE is set", the F1 lineage's "when PE=0" garbled;
/// PE clear takes ACK down, measured on the CH32V203C8 and the CH32V303CB
/// (docs/ch32vx03/i2c.md, "Bench findings"), ALERT not measured - and the
/// write-back is right either way, an OR of what was read). ACK
/// decides whether the next address match and the bytes received after
/// it are answered, and ALERT holds the SMBus alert line low until the
/// program lets it go: those two are settings. START and PEC are requests
/// of the transfer under way, and POS is the two-byte receive's
/// arrangement, written at each controller receive: a PE cycle may drop
/// those three. A PE cycle (I2c::pe_cycle()) puts the two settings back
/// as it found them.
inline constexpr uint16_t i2c_pe_settings = i2c_ack | i2c_alert;
// CTLR2 (19.12.2)
inline constexpr uint16_t i2c_freq_mask = 0x3Fu;
inline constexpr uint16_t i2c_iterren   = 1u << 8;
inline constexpr uint16_t i2c_itevten   = 1u << 9;
inline constexpr uint16_t i2c_itbufen   = 1u << 10;
inline constexpr uint16_t i2c_dmaen     = 1u << 11;
inline constexpr uint16_t i2c_last      = 1u << 12;
// OADDR1 (19.12.3). The F1 lineage's "bit 14 must be kept at one" is NOT
// in this register description: 14:10 are reserved here.
inline constexpr uint16_t i2c_addmode   = 1u << 15;
// OADDR2 (19.12.4)
inline constexpr uint16_t i2c_endual    = 1u << 0;
// STAR1 (19.12.6)
inline constexpr uint16_t i2c_sb        = 1u << 0;
inline constexpr uint16_t i2c_addr      = 1u << 1;
inline constexpr uint16_t i2c_btf       = 1u << 2;
inline constexpr uint16_t i2c_add10     = 1u << 3;
inline constexpr uint16_t i2c_stopf     = 1u << 4;
inline constexpr uint16_t i2c_rxne      = 1u << 6;
inline constexpr uint16_t i2c_txe       = 1u << 7;
inline constexpr uint16_t i2c_berr      = 1u << 8;
inline constexpr uint16_t i2c_arlo      = 1u << 9;
inline constexpr uint16_t i2c_af        = 1u << 10;
inline constexpr uint16_t i2c_ovr       = 1u << 11;
inline constexpr uint16_t i2c_pecerr    = 1u << 12;
/// SMBus's 25 ms clock-low flag. NOT util/i2c_bus.hpp's `i2c_timeout`,
/// which is the ARBITER's status code: this one is a bit in STAR1.
inline constexpr uint16_t i2c_smbus_timeout = 1u << 14;
inline constexpr uint16_t i2c_smbalert  = 1u << 15;
/// The five an I2C tenure can meet.
inline constexpr uint16_t i2c_errors    = i2c_berr | i2c_arlo | i2c_af | i2c_ovr | i2c_pecerr;
/// The two more that only SMBus mode raises (19.12.6): the 25 ms clock
/// low and the alert pin. ITERREN routes them to the same vector.
inline constexpr uint16_t i2c_smbus_errors = i2c_smbus_timeout | i2c_smbalert;
inline constexpr uint16_t i2c_all_errors = i2c_errors | i2c_smbus_errors;
// STAR2 (19.12.7)
inline constexpr uint16_t i2c_msl        = 1u << 0;
inline constexpr uint16_t i2c_busy       = 1u << 1;
inline constexpr uint16_t i2c_tra        = 1u << 2;
inline constexpr uint16_t i2c_gencall    = 1u << 4;
inline constexpr uint16_t i2c_smbdefault = 1u << 5;
inline constexpr uint16_t i2c_smbhost    = 1u << 6;
inline constexpr uint16_t i2c_dualf      = 1u << 7;
inline constexpr uint16_t i2c_pec_shift  = 8;
// CKCFGR (19.12.8)
inline constexpr uint16_t i2c_ccr_mask  = 0x0FFFu;
inline constexpr uint16_t i2c_duty      = 1u << 14;
inline constexpr uint16_t i2c_fs        = 1u << 15;
// RTR (19.12.9)
inline constexpr uint16_t i2c_trise_mask = 0x3Fu;

// =============================================================================
// The vocabulary
// =============================================================================

/// The two speeds 19.1 names.
enum class I2cSpeed : uint8_t { standard_100k = 0, fast_400k = 1 };

inline constexpr uint8_t i2c_speed_count = 2;

constexpr uint32_t i2c_speed_hz(I2cSpeed s) {
    return s == I2cSpeed::fast_400k ? 400'000UL : 100'000UL;
}

/// What the I2C specification allows SCL to rise in, per mode - what the
/// block is told when the caller does not measure the wire.
constexpr uint16_t i2c_default_rise_ns(I2cSpeed s) {
    return s == I2cSpeed::fast_400k ? 300u : 1000u;
}

/// Fast mode's two duty shapes (CKCFGR.DUTY): Tlow/Thigh = 2, or 16/9.
enum class I2cDuty : uint8_t { ratio_2 = 0, ratio_16_9 = 1 };

/// What the three timing registers hold for one speed at one bus clock.
struct I2cTiming {
    uint8_t freq_mhz = 0;    ///< CTLR2.FREQ, the bus clock in whole MHz
    uint16_t ckcfgr = 0;     ///< CCR with F/S and DUTY
    uint8_t trise = 0;       ///< RTR, (rise / Tpclk) + 1
};

/// 19.12.2's window for FREQ: the field is six bits and the chapter
/// confines it further, to 4..60 MHz.
inline constexpr uint32_t i2c_min_hz = 4'000'000UL;
inline constexpr uint32_t i2c_max_hz = 60'000'000UL;

/**
 * The chapter's arithmetic: standard mode SCL = pclk / (2 x CCR), fast
 * mode pclk / (3 x CCR) at DUTY 2 and pclk / (25 x CCR) at DUTY 16/9,
 * CCR rounded UP - a bus at most as fast as asked - with the floors the
 * vendor's own init keeps (4 in standard mode, 1 in fast). RTR is
 * (rise_ns x Fpclk) + 1 truncated, the register's own example
 * (19.12.9), and `rise_ns` = 0 means the mode's maximum.
 *
 * Nullopt outside FREQ's window, when CCR would not fit its twelve bits,
 * or when RTR would not fit its six.
 */
constexpr std::optional<I2cTiming> i2c_timing_for(uint32_t pclk, I2cSpeed speed,
                                                  I2cDuty duty = I2cDuty::ratio_2,
                                                  uint16_t rise_ns = 0) {
    if (pclk < i2c_min_hz || pclk > i2c_max_hz) {
        return {};
    }
    const uint32_t hz = i2c_speed_hz(speed);
    uint32_t ccr = 0;
    uint16_t bits = 0;
    if (speed == I2cSpeed::standard_100k) {
        const uint32_t div = 2UL * hz;
        ccr = (pclk + div - 1UL) / div;
        if (ccr < 4UL) {
            ccr = 4UL;
        }
    } else {
        const uint32_t div = (duty == I2cDuty::ratio_16_9 ? 25UL : 3UL) * hz;
        ccr = (pclk + div - 1UL) / div;
        if (ccr < 1UL) {
            ccr = 1UL;
        }
        bits = static_cast<uint16_t>(i2c_fs | (duty == I2cDuty::ratio_16_9 ? i2c_duty : 0u));
    }
    if (ccr > i2c_ccr_mask) {
        return {};
    }
    const uint32_t rise = rise_ns != 0u ? rise_ns : i2c_default_rise_ns(speed);
    const uint32_t trise = (rise * (pclk / 1'000'000UL)) / 1000UL + 1UL;
    if (trise > i2c_trise_mask) {
        return {};
    }
    return I2cTiming{static_cast<uint8_t>(pclk / 1'000'000UL),
                     static_cast<uint16_t>(bits | static_cast<uint16_t>(ccr)),
                     static_cast<uint8_t>(trise)};
}

/// What a timing really produces, for the record.
constexpr uint32_t i2c_scl_hz(uint32_t pclk, I2cTiming t) {
    const uint32_t ccr = t.ckcfgr & i2c_ccr_mask;
    if (ccr == 0u) {
        return 0;
    }
    if ((t.ckcfgr & i2c_fs) == 0u) {
        return pclk / (2UL * ccr);
    }
    return pclk / (((t.ckcfgr & i2c_duty) != 0u ? 25UL : 3UL) * ccr);
}

/// The rate of the bus the instances hang on, out of a static or a
/// dynamic clock - the one number FREQ states and CCR divides.
// clock-lint: a rate helper - it returns the rate in force and keeps nothing; its callers are judged
template <typename C>
constexpr uint32_t i2c_bus_hz(C clock) {
    if constexpr (C::is_static) {
        (void)clock;
        return C::pclk1_hz;
    } else {
        (void)clock;
        return C::pclk1_hz();
    }
}

/// The same answer from an HCLK, which is what a dynamic clock hands a
/// user it asks or tells (the arithmetic of the bus rate, never a read of
/// the prescalers, which hold the rate being left at prepare()).
constexpr uint32_t i2c_bus_hz_at(uint32_t hclk) { return pclk1_hz_at(hclk); }

/// Which pads carry the two lines, and the REMAP CODE that puts the
/// peripheral on them (afio.hpp, table 10-34): init() writes the code.
/// The SMBus alert pad is not here - it does not move with the column
/// and no verb of this file drives it.
struct I2cPins {
    Pad scl{};
    Pad sda{};
    uint8_t remap = 0;
};

/// How many columns an instance has: I2C1's two, and I2C2's one (no
/// remap field exists for it).
constexpr uint8_t i2c_column_count(uint8_t n) { return n == 1 ? afio_i2c1_codes : 1u; }

/// The pads of column `code` on that instance.
constexpr I2cPins i2c_pins_for(uint8_t n, uint8_t code) {
    const I2cPadSet p = n == 1 ? afio_i2c1_pads(code) : afio_i2c2_pad_set;
    return I2cPins{.scl = p.scl, .sda = p.sda,
                   .remap = static_cast<uint8_t>(n == 1 ? code : 0u)};
}

/// The default for `I2cHost<n>` and `I2cClient<n>`: each instance's own
/// first column.
template <uint8_t n>
inline constexpr I2cPins i2c_default_pins = i2c_pins_for(n, 0);

/**
 * Is that column usable on this part, for that instance? A bus needs
 * both lines, they must be distinct, the code must be a column the
 * instance has, and both pads must be ones the package brings out
 * (afio.hpp's tables are the series', the bonding is the part's).
 */
constexpr bool i2c_pins_valid(uint8_t n, const I2cPins& p) {
    return p.scl.valid() && p.sda.valid() && !(p.scl == p.sda) &&
           p.remap < i2c_column_count(n) && pad_bonded(p.scl) && pad_bonded(p.sda);
}

/// A target's addresses (19.4): one 7- or 10-bit own address, an
/// optional second 7-bit one (ENDUAL), the general call.
struct I2cAddressConfig {
    uint16_t own = 0;            ///< 7 bits, or 10 with ten_bit
    bool ten_bit = false;
    std::optional<uint8_t> second{};   ///< OADDR2: a second 7-bit address
    bool general_call = false;
};

constexpr bool i2c_address_config_valid(const I2cAddressConfig& a) {
    if (a.ten_bit) {
        return a.own <= 0x3FFu && !a.second;   // ENDUAL is a 7-bit arrangement
    }
    return a.own <= 0x7Fu && (!a.second || *a.second <= 0x7Fu);
}

namespace detail {
/// Whether instance `n` holds a configured TARGET: an own address in
/// OADDR1, a second one (OADDR2.ENDUAL) or the general call (CTLR1.ENGC).
/// I2c<n>::addresses() alone writes the three; a host's init() writes none
/// and the block's reset clears them (19.12.1, 19.12.3, 19.12.4: reset value
/// 0). A closed gate reads all three as zero. What the two clock users of
/// one instance tell each other apart by (I2cHost and I2cClient below).
template <uint8_t n>
bool i2c_holds_target();
}  // namespace detail

// =============================================================================
// The resource
// =============================================================================

/**
 * I2c<n>: the register block and its verbs.
 *
 *   using Bus = brio::I2c<1>;
 *   Bus::bus_clock(true);
 *   Bus::reset();
 *   Bus::timing(*brio::i2c_timing_for(48'000'000, brio::I2cSpeed::fast_400k));
 *   Bus::enable();
 *
 * Every verb is one of the chapter's sequences or one bit; the phases
 * are the engine's.
 */
template <uint8_t n>
struct I2c {
    static_assert(i2c_base_for(n) != 0, "brio I2c: this family has I2C1 and I2C2");
    static_assert(i2c_present(n),
                  "brio I2c: this part does not offer that instance - the CH32V203F6 has "
                  "no I2C at all and every part below the CH32V203C8 has I2C1 alone "
                  "(datasheet table 2-1, parts/<part>.hpp)");

    I2c() = delete;

    static constexpr uint8_t number = n;
    static constexpr Bus bus = i2c_bus_for(n);
    /// Table 11-5: the two channels this instance's requests reach.
    static constexpr DmaSlot dma_tx_slot = i2c_dma_tx_slot(n);
    static constexpr DmaSlot dma_rx_slot = i2c_dma_rx_slot(n);
    static constexpr uint8_t dma_tx_channel = dma_tx_slot.channel;
    static constexpr uint8_t dma_rx_channel = dma_rx_slot.channel;

    static I2cRegs& regs() { return *reinterpret_cast<I2cRegs*>(i2c_base_for(n)); }
    static constexpr Irq event_irq() { return i2c_event_irq_for(n); }
    static constexpr Irq error_irq() { return i2c_error_irq_for(n); }
    static volatile void* data_address() { return &regs().DATAR; }

    static void bus_clock(bool on) {
        if (on) {
            Rcc::enable(bus, i2c_gate_for(n));
        } else {
            Rcc::disable(bus, i2c_gate_for(n));
        }
    }
    /// The RCC reset pulse: every register back to its reset value.
    static void reset() { Rcc::reset(bus, i2c_gate_for(n)); }

    /// The instance's own bus rate out of the application's clock tag.
    // clock-lint: a rate helper - it returns the rate in force and keeps nothing; its callers are judged
    template <typename C>
    static constexpr uint32_t bus_hz(C clock) {
        return i2c_bus_hz<C>(clock);
    }

    /// Put the column this instance's pads come from into AFIO. I2C2 has
    /// no remap field, so only code 0 is accepted for it.
    static bool remap(uint8_t code) {
        if constexpr (n == 1) {
            return Afio::remap(Remap::i2c1, code);
        } else {
            return code == 0u;
        }
    }

    /// The timing, with PE clear on the way in: FREQ, CKCFGR and RTR are
    /// written with the peripheral disabled (19.3's order, and 19.12.9's
    /// own rule for RTR).
    static void timing(I2cTiming t) {
        regs().CTLR1 = static_cast<uint16_t>(regs().CTLR1 & ~i2c_pe);
        regs().CTLR2 =
            static_cast<uint16_t>((regs().CTLR2 & ~i2c_freq_mask) | (t.freq_mhz & i2c_freq_mask));
        regs().CKCFGR = t.ckcfgr;
        regs().RTR = static_cast<uint16_t>(t.trise & i2c_trise_mask);
    }

    /// The own addresses, refused by i2c_address_config_valid().
    static bool addresses(const I2cAddressConfig& a) {
        if (!i2c_address_config_valid(a)) {
            return false;
        }
        uint16_t o1 = 0;
        if (a.ten_bit) {
            o1 |= i2c_addmode | static_cast<uint16_t>(a.own & 0x3FFu);
        } else {
            o1 |= static_cast<uint16_t>(static_cast<uint16_t>(a.own & 0x7Fu) << 1);
        }
        regs().OADDR1 = o1;
        regs().OADDR2 =
            a.second ? static_cast<uint16_t>(i2c_endual |
                                             (static_cast<uint16_t>(*a.second & 0x7Fu) << 1))
                     : uint16_t{0};
        general_call(a.general_call);
        return true;
    }

    static void enable() { regs().CTLR1 = static_cast<uint16_t>(regs().CTLR1 | i2c_pe); }
    static void disable() { regs().CTLR1 = static_cast<uint16_t>(regs().CTLR1 & ~i2c_pe); }
    static bool enabled() { return (regs().CTLR1 & i2c_pe) != 0u; }

    /// A PE CYCLE THAT KEEPS THE PROGRAM'S SETTINGS: PE cleared and set
    /// again, which resets the state machines and the status flags while
    /// CTLR2, both own addresses, CKCFGR and RTR keep what they hold
    /// (measured, docs/ch32vx03/i2c.md), and then the bits of
    /// i2c_pe_settings (ACK, ALERT) written back as they stood before,
    /// once PE is up again. The PE-low window -
    /// PE's read-modify-write down and its read-modify-write up - and the
    /// settings' read-modify-write after it, six accesses to the block, run
    /// with interrupts masked: a handler taken inside the window from main
    /// context would hold PE down for its own length, the target deaf
    /// meanwhile, and one taken between PE's rise and the write-back would
    /// run with PE up and ACK still down (19.12.1 has the hardware clear ACK
    /// with PE, and measured so), the target refusing its address meanwhile.
    /// The settings' read before the masked span is not masked: a write to
    /// CTLR1 from a vector between that read and the mask is undone, as
    /// with any read-modify-write of the register. Waits for nothing.
    /// FOR A TARGET BETWEEN TENURES, AT A READ'S CLOSING NACK: never with a
    /// controller tenure of this block in flight (PE clear drops START and
    /// the state machine, and the host's vector then waits for events that
    /// will not come), and on a target it cuts whatever tenure is open, the
    /// lines released mid-byte.
    static void pe_cycle() {
        const uint16_t kept = static_cast<uint16_t>(regs().CTLR1 & i2c_pe_settings);
        InterruptGuard guard;   // the PE-low window and the write-back, nothing else
        disable();
        enable();
        regs().CTLR1 = static_cast<uint16_t>(regs().CTLR1 | kept);
    }

    /// SWRST: the state machines and the flags back to reset, and CTLR2
    /// with them (measured, docs/ch32vx03/i2c.md); which other register
    /// survives is not measured, so a caller writes again everything it
    /// configured, as the host's recovery does - 19.12.1's verb for a bus
    /// that shows BUSY with no STOP in sight. Pulsed here: set, then
    /// cleared.
    static void software_reset() {
        regs().CTLR1 = static_cast<uint16_t>(regs().CTLR1 | i2c_swrst);
        regs().CTLR1 = static_cast<uint16_t>(regs().CTLR1 & ~i2c_swrst);
    }

    // ---- the control bits ----------------------------------------------------

    [[gnu::always_inline]] static void start() { ctlr1(i2c_start, true); }
    [[gnu::always_inline]] static bool starting() { return (regs().CTLR1 & i2c_start) != 0u; }
    [[gnu::always_inline]] static void stop() { ctlr1(i2c_stop, true); }
    [[gnu::always_inline]] static bool stopping() { return (regs().CTLR1 & i2c_stop) != 0u; }
    [[gnu::always_inline]] static void ack(bool on) { ctlr1(i2c_ack, on); }
    /// POS: the ACK bit governs the NEXT byte to arrive rather than the
    /// current one - the two-byte receive's arrangement.
    [[gnu::always_inline]] static void pos(bool on) { ctlr1(i2c_pos, on); }
    static void general_call(bool on) { ctlr1(i2c_engc, on); }
    static void no_stretch(bool on) { ctlr1(i2c_nostretch, on); }
    /// ENPEC: the CRC-8 over every byte of the tenure, address included.
    static void pec(bool on) { ctlr1(i2c_enpec, on); }
    /// PEC: the byte under way IS the checksum (transfer) or is to be
    /// compared against it (receive). Hardware clears it at the
    /// transfer's end.
    static void pec_next(bool on) { ctlr1(i2c_pec, on); }
    /// SMBus mode, and which kind of device this end claims to be.
    static void smbus(bool on, bool host_type = false) {
        uint16_t v = static_cast<uint16_t>(regs().CTLR1 & ~(i2c_smbus | i2c_smbtype));
        if (on) {
            v |= i2c_smbus;
        }
        if (host_type) {
            v |= i2c_smbtype;
        }
        regs().CTLR1 = v;
    }
    static void arp(bool on) { ctlr1(i2c_enarp, on); }
    /// The SMBus alert line, driven low by this end (the PAD is the
    /// application's to claim: it is not in the remap column).
    static void alert(bool on) { ctlr1(i2c_alert, on); }
    static void dma(bool on, bool last = false) {
        uint16_t v = static_cast<uint16_t>(regs().CTLR2 & ~(i2c_dmaen | i2c_last));
        if (on) {
            v |= i2c_dmaen;
        }
        if (last) {
            v |= i2c_last;
        }
        regs().CTLR2 = v;
    }

    // ---- data and status -----------------------------------------------------

    [[gnu::always_inline]] static void data(uint8_t v) { regs().DATAR = v; }
    [[gnu::always_inline]] static uint8_t data() { return static_cast<uint8_t>(regs().DATAR); }
    [[gnu::always_inline]] static uint16_t status1() { return regs().STAR1; }
    [[gnu::always_inline]] static uint16_t status2() { return regs().STAR2; }
    [[gnu::always_inline]] static bool flag(uint16_t mask) { return (regs().STAR1 & mask) != 0u; }
    [[gnu::always_inline]] static bool busy() { return (regs().STAR2 & i2c_busy) != 0u; }
    static bool host() { return (regs().STAR2 & i2c_msl) != 0u; }
    /// TRA: this side is transmitting in the tenure under way.
    static bool transmitting() { return (regs().STAR2 & i2c_tra) != 0u; }
    static bool second_address_matched() { return (regs().STAR2 & i2c_dualf) != 0u; }
    static bool general_call_matched() { return (regs().STAR2 & i2c_gencall) != 0u; }
    static bool smbus_host_matched() { return (regs().STAR2 & i2c_smbhost) != 0u; }
    static bool smbus_default_matched() { return (regs().STAR2 & i2c_smbdefault) != 0u; }
    /// STAR2's upper half: the running PEC, valid while ENPEC is set.
    static uint8_t pec_value() { return static_cast<uint8_t>(regs().STAR2 >> i2c_pec_shift); }

    /// EVT6/EVT1: ADDR is cleared by reading STAR1 then STAR2, in that
    /// order. Returns STAR2, which tells the direction (TRA) and which
    /// address matched.
    [[gnu::always_inline]] static uint16_t clear_addr() {
        (void)regs().STAR1;
        return regs().STAR2;
    }
    /// EVT4: STOPF is cleared by reading STAR1 then writing CTLR1.
    static void clear_stopf() {
        (void)regs().STAR1;
        regs().CTLR1 = regs().CTLR1;
    }
    /// The error flags are write-zero-to-clear.
    static void clear_errors(uint16_t mask) {
        regs().STAR1 = static_cast<uint16_t>(~(mask & i2c_all_errors));
    }

    // ---- interrupts ----------------------------------------------------------

    static void event_interrupt(bool on) { ctlr2(i2c_itevten, on); }
    /// ITBUFEN: TxE and RxNE reach the event vector too.
    static void buffer_interrupt(bool on) { ctlr2(i2c_itbufen, on); }
    static void error_interrupt(bool on) { ctlr2(i2c_iterren, on); }

    /// CTLR2 in ONE store: FREQ as the timing in force states it, and the
    /// three interrupt enables with DMAEN and LAST as `enables` names them.
    /// What an engine switches inside a tenure is three of these bits at
    /// once, and three read-modify-writes would be six bus accesses where
    /// this is one.
    [[gnu::always_inline]] static void control2(uint8_t freq_mhz, uint16_t enables) {
        regs().CTLR2 = static_cast<uint16_t>(
            (freq_mhz & i2c_freq_mask) |
            (enables & (i2c_iterren | i2c_itevten | i2c_itbufen | i2c_dmaen | i2c_last)));
    }

private:
    [[gnu::always_inline]] static void ctlr1(uint16_t bit, bool on) {
        if (on) {
            regs().CTLR1 = static_cast<uint16_t>(regs().CTLR1 | bit);
        } else {
            regs().CTLR1 = static_cast<uint16_t>(regs().CTLR1 & ~bit);
        }
    }
    static void ctlr2(uint16_t bit, bool on) {
        if (on) {
            regs().CTLR2 = static_cast<uint16_t>(regs().CTLR2 | bit);
        } else {
            regs().CTLR2 = static_cast<uint16_t>(regs().CTLR2 & ~bit);
        }
    }
};

// =============================================================================
// The host engine
// =============================================================================

/// A DMA block the engines could not finish: the engine's own code, in
/// the range util/bus_master.hpp leaves to engines and above the four
/// engine codes i2c_bus.hpp holds (i2c_nack_addr, i2c_nack_data,
/// i2c_arb_lost, i2c_bus_error; the arbiter's i2c_ok, i2c_rejected and
/// i2c_timeout sit beside them).
inline constexpr uint8_t i2c_dma_fault = bus_engine_status + 4;

/**
 * I2cHost<n, pins, TxEngine, RxEngine>
 *
 * The engine I2cBus (util/i2c_bus.hpp = BusMaster) drives. One Request
 * is one bus tenure: START, the address, tx_len bytes written, then - if
 * rx_len is not zero - a repeated START, the address again with the read
 * bit and rx_len bytes taken with the last one NACKed, then STOP. Both
 * spans empty is the PROBE: START, address, STOP - the ACK on the
 * address is the answer. Every outcome the wire can give comes back as
 * i2c_bus.hpp's codes through TransferDone{status()}.
 *
 * `speed` names a row of the timing table init() solves for the bus
 * clock; a speed the clock cannot produce, and an address outside
 * 0x08..0x77 (util/i2c_bus.hpp), and `I2cEngine::dma` on a host with no
 * engines bound, are answered i2c_rejected inside start(), no byte moved,
 * and a STOP still standing at the end of stop_drain_us i2c_timeout there:
 * the two synchronous completions of this engine, and the arbiter replies
 * with status() for each.
 *
 * THE ENGINE SLOTS: the instance's own two channels, both or neither, and
 * dma_isr() bound to both channels' vectors. Under `I2cEngine::interrupt`
 * - what a Request that names nothing gets - the event vector moves every
 * byte: the entry that clears ADDR loads the first two written, then one
 * entry a byte, and the four receive procedures by count. Under
 * `I2cEngine::dma` a write half runs on the transmit engine and a read
 * half on the receive engine, at any length (the file header), each with
 * the event vector down: BTF is a level that stands whenever a channel is
 * behind a byte's end, with SCL held low, and the channel's next move lets
 * the wire go. The transmit block's completion turns the requests off,
 * raises the event vector and leaves the end to it - BTF for a plain write,
 * the TxE of the last byte in the shifter for a repeated START - and the
 * receive block's completion ends the read, STOP after it (before it, from
 * the ADDR entry, for a read of one byte).
 *
 * A CHANNEL THAT NEVER SERVES is answered by the arbiter's per-bus timeout
 * and its recover() alone, in both directions: no flag tells that channel
 * from one a block above it holds. With `timeout_ticks` 0 nothing answers
 * the tenure: the requester's reply never comes, the arbiter takes no other
 * request and the host holds SCL low.
 *
 * A LAUNCH THE ENGINE REFUSES leaves its half on the event vector, and
 * the request completes. Both launches happen in the entry that takes
 * ADDR, before ADDR is cleared and with SCL held (19.3's note 1), so
 * nothing has moved yet: the channel is started first and DMAEN raised
 * only when it took the block. The one refusal a correct program meets is
 * on the CH32V303's DMA1, ch32vx03/dma.hpp's 64 KB rule: a run across a 64 KB
 * boundary, which a written half kept in flash can be and a read half in SRAM
 * can be on a CH32V303RC or VC whose option bytes give it more than 64 KB of
 * SRAM (RM 32.4.6, FLASH_OBR's split). A read is primed for both paths
 * alike. The host never asks whether its engines are free: their channels
 * are this instance's for the whole image (the claims below), and every way
 * a tenure ends gives them back (complete(), abandon(), stop()).
 */
template <uint8_t n, I2cPins pins = i2c_default_pins<n>, typename TxEngine = NoDmaEngine,
          typename RxEngine = NoDmaEngine>
class I2cHost {
    using S = I2c<n>;

    static_assert(sizeof(TxEngine) > 0 && sizeof(RxEngine) > 0,
                  "the engine slots must name a complete type: a DmaTxEngine / "
                  "DmaRxEngine from ch32vx03/dma.hpp, or NoDmaEngine (the default)");
    static_assert(TxEngine::present == RxEngine::present,
                  "brio I2cHost: name both DMA engines or neither - a write-then-read "
                  "tenure needs both directions inside one tenure");
    static_assert(dma_engines_distinct<TxEngine, RxEngine>(),
                  "brio I2cHost: the two engines must ride two different DMA channels");
    static_assert([] {
        if constexpr (TxEngine::present) {
            return dma_engine_slot<TxEngine>() == S::dma_tx_slot &&
                   dma_engine_slot<RxEngine>() == S::dma_rx_slot;
        } else {
            return true;
        }
    }(), "brio I2cHost: on this family the channel IS the request (RM table 11-5) - I2C1 "
         "transmits on DMA channel 6 and receives on 7, I2C2 on 4 and 5");
    // Each engine's slot is this instance's request's for the whole image
    // (docs/design/dma.md, "The ownership rule"): another owner on either
    // channel - USART2's on 6 and 7, USART1's or SPI2's on 4 and 5 - does
    // not compile.
    static_assert(dma_engine_claim<TxEngine, DmaOwner<DmaPeriph::i2c, n, DmaSignal::tx>>());
    static_assert(dma_engine_claim<RxEngine, DmaOwner<DmaPeriph::i2c, n, DmaSignal::rx>>());
    static_assert(i2c_pins_valid(n, pins),
                  "brio I2cHost: these I2C pads are not a bus on this part - SCL and SDA must "
                  "both be named, distinct and BONDED, and the remap code must be a column "
                  "the instance has (afio.hpp's table 10-34)");

    using SclPin = Pin<pins.scl.port, pins.scl.pin>;
    using SdaPin = Pin<pins.sda.port, pins.sda.pin>;

public:
    I2cHost() = delete;

    using Resource = S;

    /// What a wire shared with another host asks of the arbiter
    /// (util/i2c_bus.hpp's OnSharedWire): a timeout. A START set while
    /// BUSY stands waits in this block for the bus to be free
    /// (docs/design/i2c-bus.md, "A wire that is not free"), so a foreign
    /// START taken between start()'s read of BUSY and CTLR1.START leaves
    /// the request behind a tenure: it goes out after that tenure's STOP,
    /// and where none comes only the arbiter's timeout answers it.
    static constexpr bool shared_wire_needs_timeout = true;
    static constexpr I2cPins pin_pads = pins;
    static constexpr bool has_engines = TxEngine::present;
    /// The name util/i2c_bus.hpp's I2cEngine speaks of: are DMA engines
    /// bound? A Request naming `I2cEngine::dma` on a host where this is
    /// false is answered i2c_rejected by start(); a program that depends
    /// on the engines may `static_assert(Bus::has_dma)` instead.
    static constexpr bool has_dma = has_engines;

    struct Request {
        /// The 7-bit client address, unshifted: 0x08 to 0x77
        /// (util/i2c_bus.hpp, i2c_address_in_range), any other
        /// answered i2c_rejected by start() with nothing on the wire.
        uint8_t addr;
        /// Bytes written after START, LENT until the reply lands (may be
        /// null if tx_len == 0).
        Borrowed<const uint8_t, Lease::reply> tx;
        uint8_t tx_len;
        /// Where the bytes read after the (repeated) START+R land; LENT
        /// until the reply lands.
        Borrowed<uint8_t, Lease::reply> rx;
        uint8_t rx_len;
        ReplyTo<I2cDone> reply;
        I2cSpeed speed = I2cSpeed::standard_100k;
        /// Which mechanism moves the data halves (util/i2c_bus.hpp):
        /// `interrupt`, the default, the event vector at any length; `dma`
        /// the engines at any length, answered i2c_rejected with nothing on
        /// the wire where has_dma is false. The byte sits in the padding
        /// after `speed`: the Request is 28 bytes with it and without it.
        I2cEngine engine = I2cEngine::interrupt;
    };
    static_assert(std::is_trivially_copyable_v<Request>);
    static_assert(sizeof(Request) == 28u,
                  "the engine field must stay in the padding after the speed");

    // ---- lifecycle ----------------------------------------------------------

    /// Bring the instance up as a bus host. `clock` is the app's Clock
    /// tag, whose PB1 rate is the one truth of the bus clock. `duty` is
    /// fast mode's shape and `rise_ns` the WIRE's rise time (0 = each
    /// mode's own maximum). Both speeds are solved here and at commit();
    /// one the clock cannot produce is marked unreachable (speed_ok())
    /// and a Request naming it is answered i2c_rejected. False when not
    /// even standard_100k is legal - which is every PB1 outside
    /// 19.12.2's 4..60 MHz window, or a `rise_ns` whose TRISE does not
    /// fit RTR's six bits - or when the part's AFIO refuses the column;
    /// the two PFIC lines then stay off. Setup's verb: once in main(),
    /// after the clock task's init() - the PB1 rate is the one the clock
    /// type claims, so a host brought up while the chip still runs at its
    /// reset rate clocks SCL at the ratio of the two PB1 rates until the
    /// clock moves (derived from the CCR arithmetic, not measured) - and
    /// before the first request is posted. Waits for nothing beyond the
    /// RCC's reset pulse.
    template <typename Clock>
    static bool init(Clock clock, I2cDuty duty = I2cDuty::ratio_2, uint16_t rise_ns = 0) {
        static_assert(clock_follows<Clock, I2cHost>(),
                      "this I2cHost is initialized with a DynamicClock that does not "
                      "list it among its Users: its timing table would go stale on a "
                      "clock change");
        wait_ = &delay_bound<Clock>;                 // unstick()'s half bits, on this clock's own record
        fall_per_us_ = delay_fall_per_us<Clock>();   // poll_for_us()'s floor through a crystal's fall
        Pfic::disable(S::event_irq());
        Pfic::disable(S::error_irq());
        duty_ = duty;
        rise_ns_ = rise_ns;
        S::bus_clock(true);
        S::reset();
        if (!S::remap(pins.remap)) {
            return false;
        }
        retime(clock_hz(clock));
        if (!valid_[0]) {
            return false;
        }
        applied_ = I2cSpeed::standard_100k;
        S::timing(table_[0]);
        S::enable();
        S::ack(false);
        if constexpr (has_engines) {
            // BOTH AT HIGH (DmaPriority's rule): the host does not overrun.
            // A byte its receive channel has not taken leaves RxNE up and the
            // next one in the shift register, BTF, and the host holds SCL low
            // until DATAR is read, and a byte not given leaves SCL low the same
            // way, so a starved channel stretches the bus and loses nothing of
            // the request (19.3's notes).
            [[maybe_unused]] static constexpr NeedsVector<static_cast<uint32_t>(TxEngine::irq_line)>
                vector_need_tx{};   // util/vector_need.hpp
            TxEngine::arm(S::data_address(), DmaPriority::high);
            [[maybe_unused]] static constexpr NeedsVector<static_cast<uint32_t>(RxEngine::irq_line)>
                vector_need_rx{};   // util/vector_need.hpp
            RxEngine::arm(S::data_address(), DmaPriority::high);
        }
        // The pads go to the peripheral only now. OPEN DRAIN is the
        // definition of the bus, and this family's pad has no pull in
        // any output mode (pin.hpp): the far end's pull-ups own the idle
        // level.
        SclPin::function(PinDrive::open_drain);
        SdaPin::function(PinDrive::open_drain);
        t_.status = i2c_ok;
        t_.phase = Phase::idle;
        // The error vector on, the event vector OFF until a tenure starts
        // (isr()'s comment says why).
        S::control2(t_.freq, idle_enables);
        [[maybe_unused]] static constexpr NeedsVector<static_cast<uint32_t>(S::event_irq())>
            vector_need_event{};   // util/vector_need.hpp
        Pfic::enable(S::event_irq());
        [[maybe_unused]] static constexpr NeedsVector<static_cast<uint32_t>(S::error_irq())>
            vector_need_error{};   // util/vector_need.hpp
        Pfic::enable(S::error_irq());
        return true;
    }

    /// The HCLK changed (a DynamicClock's commit): the bus rate is derived
    /// from it, both rows solved again and the applied one rewritten.
    /// THE BUS MUST BE IDLE.
    /// The ClockUser trio (util/clock.hpp): serves() is the rate alone -
    /// PB1 inside 19.12.2's 4..60 MHz window, outside which FREQ has no
    /// legal value and no row can be made, checked at compile time for
    /// every rate of the pack; inside it a SPEED the new rate cannot make
    /// is refused per request afterwards (speed_ok()); prepare() answers
    /// busy while a transfer is in flight on an engine and ready otherwise,
    /// never waiting, so a commit() that follows a ready prepare() finds
    /// the bus idle; commit() is the body below, after the switch, and
    /// fail_over() the forced commit after a crystal's failure, which ends
    /// a transfer it finds.
    static constexpr bool serves(uint32_t hz) {
        const uint32_t pb1 = i2c_bus_hz_at(hz);
        return pb1 >= i2c_min_hz && pb1 <= i2c_max_hz;
    }
    /// On an instance that holds a configured TARGET (the client's block,
    /// commit() below) the host is not running: ready, whatever a phase
    /// a released host left behind says.
    static ClockReady prepare(uint32_t) {
        if (detail::i2c_holds_target<n>()) {
            return ClockReady::ready;
        }
        return busy() ? ClockReady::busy : ClockReady::ready;
    }
    /// The forced commit after a crystal's failure (util/clock.hpp's
    /// fail_over): a transfer in flight is claimed under the mask (its
    /// state set idle, so a completion racing the claim ends nothing),
    /// then silenced by recover() outside it and owed
    /// its requester the answer clock_lost_status, told once by
    /// clock_lost(); then commit(), which now finds the bus idle. Main
    /// context; recover()'s own bounded waits. On the client's block
    /// nothing: no recover() over a target.
    static bool fail_over(uint32_t hz) {
        if (detail::i2c_holds_target<n>()) {
            return true;
        }
        bool cut = false;
        {
            // The decision under the mask, the work after it: a completion
            // that lands once the engine's state reads idle is no completion
            // (the vector tests that state before it ends a transfer), so
            // the transfer gets one answer, clock_lost_status, never two.
            InterruptGuard guard;
            cut = busy();
            if (cut) {
                // The event, buffer and error vectors down with the
                // claim, in one CTLR2 store: a flag the cut transfer
                // leaves standing (SB, BTF, TxE, RxNE) would otherwise
                // enter the vector before recover() disables the lines.
                t_.phase = Phase::idle;
                S::control2(t_.freq, 0u);
            }
        }
        if (cut) {
            (void)recover();
            clock_lost_ = true;
        }
        commit(hz);
        return true;
    }
    /// True once after fail_over() ended a transfer: the program then posts
    /// TransferDone{clock_lost_status} to the bus object that waits for it.
    static bool clock_lost() {
        const bool lost = clock_lost_;
        clock_lost_ = false;
        return lost;
    }
    static inline bool clock_lost_ = false;

private:
    /// Every figure the bus rate decides, for HCLK `hz` - the bus rate,
    /// both rows and whether each is legal, FREQ, the delay rate start()'s two
    /// bounded waits count at (never unstick()'s half bit) - and the applied
    /// row rewritten on an enabled block where it is legal. A
    /// speed with no row at the rate keeps its last row, so at a rate with
    /// no row at all no register is written and the copies describe the
    /// registers, every request then refused by speed_ok(). init() and
    /// commit() reach it.
    static void retime(uint32_t hz) {
        pclk_hz_ = i2c_bus_hz_at(hz);
        for (uint8_t i = 0; i < i2c_speed_count; ++i) {
            const auto t =
                i2c_timing_for(pclk_hz_, static_cast<I2cSpeed>(i), duty_, rise_ns_);
            valid_[i] = t.has_value();
            // A speed with no row at this rate keeps the row it had - the
            // registers' own, for the applied one - and FREQ's copy with
            // it (FREQ is PB1's, the same on both rows): recover(), the
            // unwedge and every control2() store then write back what the
            // block holds, so a rate the block cannot take moves no
            // register, and speed_ok() refuses every request at it
            // (docs/design/clock.md, "A rate the driver cannot make is
            // refused before the switch").
            if (t) {
                table_[i] = *t;
                t_.freq = t->freq_mhz;
            }
        }
        core_rate_ = delay_rate(hz);
        if (S::enabled() && valid_[static_cast<uint8_t>(applied_)]) {
            S::timing(table_[static_cast<uint8_t>(applied_)]);
            S::enable();
        }
    }

public:
    /// The rate reached: every figure re-derived and the applied row
    /// rewritten (retime()) - unless the instance holds a configured TARGET
    /// (detail::i2c_holds_target(): an own address, ENDUAL or ENGC), which
    /// is the client's block and not this host's: then nothing, so a clock
    /// that lists both roles of one instance re-times only the one running.
    /// A host a program made addressable by hand through the resource
    /// (I2c<n>::addresses() on a host's block) is taken for a target and
    /// not re-timed: such a program re-runs init() after a round.
    static void commit(uint32_t hz) {
        if (detail::i2c_holds_target<n>()) {
            return;
        }
        retime(hz);
    }

    static bool speed_ok(I2cSpeed s) { return valid_[static_cast<uint8_t>(s)]; }
    static I2cTiming timing_of(I2cSpeed s) { return table_[static_cast<uint8_t>(s)]; }
    static uint32_t scl_hz(I2cSpeed s) {
        return i2c_scl_hz(pclk_hz_, table_[static_cast<uint8_t>(s)]);
    }
    static uint32_t reference_hz() { return pclk_hz_; }

    // ---- the transfer -------------------------------------------------------

    /// Begin a tenure (I2cBus calls it from main context). False
    /// whenever the wire moves: the tenure completes on the event vector
    /// and a TransferDone{status()} follows. True when it answers the
    /// request itself, nothing of it on the wire, through status(): a speed
    /// the clock cannot produce, an address outside 0x08..0x77
    /// (i2c_address_in_range), or `I2cEngine::dma` on a host with no engines
    /// bound, i2c_rejected; the last tenure's STOP still standing after
    /// stop_drain_us, i2c_timeout; a bus not free for a START, i2c_bus_busy
    /// or i2c_line_held (wait_bus_free(), and both pads read high with BUSY
    /// clear) - the I2cHost contract (docs/design/i2c-bus.md). The arbiter's verb, from its dispatch in
    /// main context; it waits there, bounded, for the last STOP to leave
    /// CTLR1 and for BUSY, and the comments below say what each bound
    /// running out does. The Request's buffers are read and written in
    /// place by the vectors until the tenure completes.
    static bool start(const Request& r) {
        if (!speed_ok(r.speed) || !i2c_address_in_range(r.addr) ||
            (!has_engines && r.engine == I2cEngine::dma)) {
            t_.status = i2c_rejected;
            t_.phase = Phase::idle;
            return true;
        }
        // The fields a tenure walks, and nothing else of the Request: the
        // reply is the arbiter's, and a pointer and a count are what the
        // handlers advance.
        t_.addr = r.addr;
        t_.tx = r.tx.get();
        t_.tx_left = r.tx_len;
        t_.rx = r.rx.get();
        t_.rx_len = r.rx_len;
        t_.rx_left = r.rx_len;
        if constexpr (has_engines) {
            t_.dma = r.engine == I2cEngine::dma;
        }
        t_.status = i2c_ok;
        t_.phase = (r.tx_len == 0u && r.rx_len != 0u) ? Phase::start_rx : Phase::start_tx;
        // The last tenure's STOP may still be on its way out: STOP stands
        // in CTLR1 until the condition is on the wire - about a bit period
        // after the completion edge, which comes when the STOP is
        // REQUESTED, and longer when a client stretches the clock after the
        // last acknowledge. CTLR1 must not be written while STOP stands - a
        // second STOP request otherwise, the F1 lineage's rule - and no
        // event marks a controller's own STOP leaving (STOPF is the client
        // half's), so this block cannot queue the START behind it: it is
        // waited for here, before anything writes CTLR1, a speed change's
        // PE cycle included, BOUNDED IN TIME (stop_drain_us). A clock held
        // past the bound answers this request here, with nothing written:
        // the arbiter is free for the next one, with or without a per-bus
        // timeout, and the STOP, still requested, goes out when the client
        // lets go. What the wait costs a tenure started at once is
        // docs/ch32vx03/i2c.md's figure.
        if (!wait_for_us([] { return !S::stopping(); }, stop_drain_us)) {
            t_.status = i2c_timeout;
            t_.phase = Phase::idle;
            return true;
        }
        // STAR1 is read before STAR2 and the CTLR1 store below: a STOPF or
        // an ADDR the client half raised while the event vector was off
        // between tenures is cleared by those accesses - the chapter's own
        // sequences - instead of entering the vector under the START.
        // BUSY clears a moment after our STOP is seen; a bus still busy
        // after bus_free_us is someone else's or a held line's, and a START
        // set into it would wait for the STOP that frees it or for the
        // controller's tick (the file header), with no bound of its own - so
        // none is set there.
        (void)S::status1();
        // THE WIRE BEFORE THE START (util/i2c_bus.hpp, i2c_bus_busy and
        // i2c_line_held): BUSY standing is judged over bus_free_us
        // (wait_bus_free()), and with BUSY clear both pads must read high (INDR,
        // the pads left in their function) - a line low in the instant BUSY
        // has not yet followed. Either answers the request here, nothing
        // written; a free bus costs the BUSY load and one pad load.
        if (S::busy() || !lines_high()) [[unlikely]] {
            const uint8_t wire = wait_bus_free();
            if (wire != i2c_ok) {
                t_.status = wire;
                t_.phase = Phase::idle;
                return true;
            }
        }
        apply(r.speed);
        // The event vector on, the buffer vector and the DMA requests off:
        // one store. Then ACK and POS down and START up: one
        // read-modify-write.
        S::control2(t_.freq, idle_enables | i2c_itevten);
        I2cRegs& reg = S::regs();
        reg.CTLR1 = static_cast<uint16_t>((reg.CTLR1 & ~(i2c_ack | i2c_pos)) | i2c_start);
        return false;
    }

    /// How many times start() has reset a BUSY standing over an idle wire
    /// (wait_bus_free()) - a count, not a promise, and what a suite prints to
    /// say the case is real on this silicon.
    static uint16_t unwedges() { return unwedged_; }

    /// Both lines read high at their pads (INDR, whoever drives them): one
    /// load when the two share a port. start() asks it before a START;
    /// a program may ask it from any context.
    static bool lines_high() { return line_bits() == line_bits_high; }

    /// The engine's completion status, for the TransferDone payload.
    static uint8_t status() { return t_.status; }

    /// Is a tenure in flight? What a sleep site asks on a family whose
    /// bus matrix serves the core alone while it sleeps.
    static bool busy() { return t_.phase != Phase::idle; }

    /**
     * The EVENT vector's body - call from the instance's event handler,
     * and from nowhere else. Returns true when the tenure just completed:
     * the edge the app's glue posts TransferDone on. It runs to
     * completion, masks nothing, and waits only where first_bytes() polls
     * TxE (txe_polls STAR1 reads) and where receive_step() waits for a
     * read's last byte (wait_until()'s 100 000 polls; the bound running
     * out ends the tenure i2c_bus_error).
     *
     * THE EVENT VECTOR IS ON FROM start() TO THE COMPLETION AND OFF
     * BETWEEN TENURES. Its flags are levels, and BTF - on which a write's
     * STOP is requested - stands until that STOP is on the wire: on a
     * vector left on it re-entered the handler four times at 100 kHz after
     * every write (measured: a timeline of the vectors' entries, one every
     * 250 cycles at 120 MHz until the client saw the STOP), the thread
     * starved for that bit period. finish() takes ITEVTEN down with the
     * buffer vector and the DMA requests in one CTLR2 store, and start()
     * raises it; a DMA block runs with it down, in either direction.
     *
     * An address phase that finds no ADDR leaves the switch for
     * unserved(), which ends the tenure when ADD10, SB or BTF stands there
     * instead (address_strays) - a level that phase could otherwise
     * re-enter on for ever.
     */
    [[gnu::always_inline]] static bool isr() {
        const uint16_t s1 = S::status1();
        // STOPF is the CLIENT half's flag - a STOP seen after a START
        // this host did not issue: another master's, or the one unstick()
        // makes by hand - and left standing it re-enters this vector
        // (measured on the CH32V00x: the storm after an unstick). Its
        // sequence ends in a CTLR1 write, which must not happen while
        // START or STOP stands, so it waits for them to leave.
        if ((s1 & i2c_stopf) != 0u && !S::starting() && !S::stopping()) {
            S::clear_stopf();
        }
        switch (t_.phase) {
            case Phase::idle:
                // Nothing in flight: an ADDR here is the client half's
                // too, and its sequence (STAR1 read above, then STAR2)
                // writes nothing. Whatever brought the vector here, the
                // vector is a tenure's and none is open: the event and
                // buffer enables go down to their rest (one CTLR2 store),
                // since SB, BTF, TxE and RxNE clear only by data-register
                // accesses no idle bus may make, and a level left armed
                // re-enters for ever.
                if ((s1 & i2c_addr) != 0u) {
                    (void)S::status2();
                }
                S::control2(t_.freq, idle_enables);
                return false;

            case Phase::start_tx:
                // EVT5: STAR1 read above, then the address into DATAR.
                if ((s1 & i2c_sb) == 0u) {
                    return false;
                }
                S::data(static_cast<uint8_t>(t_.addr << 1));
                t_.phase = Phase::addr_tx;
                return false;

            case Phase::start_rx:
            case Phase::restart:
            case Phase::refused:
                if ((s1 & i2c_sb) == 0u) {
                    return false;
                }
                if (t_.phase == Phase::refused ||
                    (t_.phase == Phase::restart && (s1 & i2c_af) != 0u)) {
                    return close_refused();
                }
                prime_receive();
                S::data(static_cast<uint8_t>((t_.addr << 1) | 1u));
                t_.phase = Phase::addr_rx;
                return false;

            case Phase::addr_tx:
                if ((s1 & i2c_addr) == 0u) {
                    break;   // unserved(), below the switch
                }
                if (t_.tx_left == 0u) {
                    // The probe: acknowledged, and that was the question.
                    // STAR1 was read above, so STAR2 alone clears ADDR.
                    (void)S::status2();
                    S::stop();
                    return finish(i2c_ok);
                }
                if constexpr (has_engines) {
                    // The write half on the transmit engine, the channel
                    // started before DMAEN raises its request, the event vector
                    // down in the same store for dma_isr() to raise at the
                    // block's end (I2cHost's comment). A launch the
                    // engine refuses (I2cHost's comment) leaves DMAEN down
                    // and the half to the event vector below - ADDR not yet
                    // cleared, SCL still held. The busy flag and the launch
                    // are spelt as two verbs, not one call: in start()'s
                    // shape gcc took the launch out of this entry on the
                    // CH32V303's images, a call and four saved registers a
                    // tenure (a write of 16's ADDR entry 194 cycles,
                    // measured on the CH32V303VCT6, against 164 inline),
                    // where these two stay inline. (A launch that refuses
                    // takes the flag down itself.)
                    if (t_.dma) {
                        TxEngine::mark_busy();
                        if (TxEngine::launch(std::span<const uint8_t>(t_.tx, t_.tx_left))) {
                            S::control2(t_.freq, idle_enables | i2c_dmaen);
                            (void)S::status2();
                            t_.phase = Phase::tx_dma;
                            return false;
                        }
                    }
                }
                (void)S::status2();   // ADDR cleared: EVT8_1 follows
                return first_bytes();

            case Phase::tx:
                return transmit_step(s1);

            case Phase::addr_rx:
                if ((s1 & i2c_addr) == 0u) {
                    break;   // unserved(), below the switch
                }
                return begin_receive();

            case Phase::rx:
                return receive_step(s1);

            case Phase::tx_dma:
            case Phase::rx_dma:
                return false;   // the event vector is down: dma_isr() ends the block

            case Phase::closing:
                // The void write's address acknowledged: ADDR cleared (STAR1
                // read above, then STAR2), and the STOP requested behind it
                // goes out.
                if ((s1 & i2c_addr) == 0u) {
                    break;   // unserved(), below the switch
                }
                (void)S::status2();
                return finish(i2c_nack_data);
        }
        return unserved(s1);
    }

    /// The ERROR vector's body - call from the instance's error handler,
    /// and from nowhere else; it waits for nothing and masks nothing.
    /// Every error ends the tenure with its i2c_bus.hpp code; a NACK is
    /// on the address or on a byte by the phase it landed in. True when
    /// the tenure just completed.
    [[gnu::always_inline]] static bool error_isr() {
        const uint16_t s1 = S::status1();
        const uint16_t errs = s1 & i2c_all_errors;
        if (errs == 0u) {
            return false;
        }
        S::clear_errors(errs);
        if (t_.phase == Phase::idle) {
            return false;
        }
        uint8_t st = i2c_bus_error;
        if ((errs & i2c_af) != 0u && t_.phase == Phase::restart) {
            // The LAST WRITTEN byte refused, its repeated START already
            // requested (request_restart()): the NACK is the byte's, and
            // the Sr the controller generates anyway is waited for - its SB
            // closes the tenure (close_refused(), the file header). Nothing
            // is written here, so nothing races the controller.
            t_.phase = Phase::refused;
            return false;
        }
        if ((errs & i2c_af) != 0u && t_.phase == Phase::closing) {
            // The void write's address refused too: its STOP is requested.
            return finish(i2c_nack_data);
        }
        if ((errs & i2c_af) != 0u) {
            const bool on_address = t_.phase == Phase::addr_tx || t_.phase == Phase::addr_rx ||
                                    t_.phase == Phase::start_tx || t_.phase == Phase::start_rx;
            st = on_address ? i2c_nack_addr : i2c_nack_data;
            S::stop();   // 19.5.2: the host must generate the STOP
        } else if ((errs & i2c_arlo) != 0u) {
            st = i2c_arb_lost;   // the hardware released the bus already
        } else {
            S::stop();   // BERR in master mode: 19.5.1 leaves the abort to us
        }
        if constexpr (has_engines) {
            put_engines_away();
        }
        return finish(st);
    }

    /// The DMA channels' interrupt body - call from BOTH channels'
    /// vectors. The receive block completing ends a read phase (STOP
    /// after it, unless a one-byte read set it at its ADDR). The transmit
    /// block completing turns the DMA requests off, raises the event vector
    /// and leaves the end to it: BTF for a plain write, or -
    /// a read half to follow - the TxE that says the last byte went into
    /// the shifter, where the repeated START is requested. A transfer
    /// error ends the tenure with i2c_dma_fault. True when the tenure just
    /// completed. Waits for nothing and masks nothing.
    [[gnu::always_inline]] static bool dma_isr() {
        if constexpr (has_engines) {
            const uint8_t tx = TxEngine::service();
            if ((tx & TxEngine::flag_error) != 0u && t_.phase != Phase::idle) {
                put_engines_away();
                S::stop();
                return finish(i2c_dma_fault);
            }
            if ((tx & TxEngine::flag_complete) != 0u) {
                (void)TxEngine::complete();
                if (t_.phase == Phase::tx_dma) {
                    t_.tx_left = 0;
                    t_.phase = Phase::tx;
                    // BTF already up says nothing of the last byte: end_behind().
                    if ((S::status1() & i2c_btf) != 0u) {
                        return end_behind();
                    }
                    S::control2(t_.freq, idle_enables | i2c_itevten |
                                             (t_.rx_len != 0u ? i2c_itbufen : 0u));
                }
            }
            const uint8_t rx = RxEngine::service();
            if ((rx & RxEngine::flag_error) != 0u && t_.phase != Phase::idle) {
                put_engines_away();
                S::stop();
                return finish(i2c_dma_fault);
            }
            if ((rx & RxEngine::flag_complete) != 0u && t_.phase == Phase::rx_dma) {
                // EN stays set after a completed block, and a channel left
                // enabled holds the bus-master count that keeps the core
                // awake (ch32vx03/bus_activity.hpp).
                RxEngine::complete();
                if (t_.rx_len != 1u) {
                    S::stop();   // a one-byte read's STOP stands since its ADDR
                }
                return finish(i2c_ok);   // and the DMA requests off with the vectors
            }
        }
        return false;
    }

    /// The classic bus unstick: nine SCL pulses and a STOP, by hand,
    /// open-drain, with the pads reclaimed from the peripheral for the
    /// duration. RECOVER() FIXES THE PERIPHERAL, THIS FIXES THE WIRE.
    /// Returns the pulses it took a stuck client to release SDA (0 = the
    /// wire was never stuck), i2c_unstick_clock_held when SCL read low
    /// before a pulse or at a release (no STOP), or i2c_unstick_short (0xFF) when
    /// nine pulses and a STOP left SDA low - a short, not a client
    /// (util/i2c_bus.hpp) -, or i2c_unstick_untimed when a half bit could not be
    /// timed. A healthy wire is left alone.
    ///
    /// THE HALF BIT IS delay_us(clock, 5) on the clock init() bound
    /// (half_bit()): the wait that starts again when the rate moves under
    /// it. A half bit it refuses - the STK not running, the rate not
    /// settled - is answered and not spent as a pulse of no length: judged
    /// before the pads move, i2c_unstick_untimed with nothing touched. None
    /// is refused once the pulses began while the STK runs: a switch or a failure under them
    /// runs to its end before this context resumes, so the rate is
    /// settled again, and five microseconds lie inside one tick at every rate
    /// of this family. The answer is read all the same: were it a refusal, both
    /// pads would be released and handed back, no STOP, the same answer.
    static uint8_t unstick() {
        if (!wait_(half_bit_us, false)) {
            return i2c_unstick_untimed;   // judged before anything moves
        }
        Pfic::disable(S::event_irq());
        Pfic::disable(S::error_irq());
        SclPin::output(true, PinDrive::open_drain);
        SdaPin::output(true, PinDrive::open_drain);

        const uint8_t answer = unstick_wire();

        SclPin::function(PinDrive::open_drain);
        SdaPin::function(PinDrive::open_drain);
        S::clear_errors(i2c_all_errors);
        [[maybe_unused]] static constexpr NeedsVector<static_cast<uint32_t>(S::event_irq())>
            vector_need_event{};   // util/vector_need.hpp
        Pfic::enable(S::event_irq());
        [[maybe_unused]] static constexpr NeedsVector<static_cast<uint32_t>(S::error_irq())>
            vector_need_error{};   // util/vector_need.hpp
        Pfic::enable(S::error_irq());
        return answer;
    }

    /// Put the ENGINE back where start() is legal - the verb a timed
    /// I2cBus calls on a tenure that never answered: the engines put
    /// away, SWRST pulsed (the chapter's own verb for a controller stuck
    /// BUSY), the timing rewritten, PE back. The WIRE stays the
    /// application's (unstick()).
    static bool recover() {
        Pfic::disable(S::event_irq());
        Pfic::disable(S::error_irq());
        if constexpr (has_engines) {
            put_engines_away();
        }
        t_.phase = Phase::idle;
        S::software_reset();
        S::timing(table_[static_cast<uint8_t>(applied_)]);
        S::enable();
        S::ack(false);
        S::control2(t_.freq, idle_enables);   // the event vector waits for start()
        [[maybe_unused]] static constexpr NeedsVector<static_cast<uint32_t>(S::event_irq())>
            vector_need_event{};   // util/vector_need.hpp
        Pfic::enable(S::event_irq());
        [[maybe_unused]] static constexpr NeedsVector<static_cast<uint32_t>(S::error_irq())>
            vector_need_error{};   // util/vector_need.hpp
        Pfic::enable(S::error_irq());
        return true;
    }

    /// Give the instance back: the engines stopped, the two interrupt lines
    /// off, the block disabled and its bus clock gated, the pads released to
    /// the wire's resistors. Main context. It first waits, bounded by
    /// stop_drain_us as start() is, for the STOP the last tenure requested
    /// to reach the wire: most tenures are reported complete before their
    /// STOP is out, and pads given back in those microseconds let SDA and SCL
    /// rise together, which is no STOP condition (docs/ch32vx03/i2c.md, "A tenure
    /// completes before its STOP is on the wire"). When the bound runs out -
    /// a target holding SCL low that long - the block is disabled anyway and
    /// that STOP never goes out; nothing reports it.
    static void release() {
        (void)wait_for_us([] { return !S::stopping(); }, stop_drain_us);
        if constexpr (has_engines) {
            TxEngine::stop();
            RxEngine::stop();
        }
        Pfic::disable(S::event_irq());
        Pfic::disable(S::error_irq());
        S::disable();
        // NO RESET HERE: a request DMAEN raised is held through DMAEN and PE
        // cleared - a tenure abandoned mid-block leaves one - and the gate
        // closed below freezes it on the channel's OR. The channels are this
        // instance's requests' for the whole image (docs/design/dma.md, "The
        // ownership rule"), so only this host's own next init() meets it,
        // and that init() pulses the block's reset before anything else
        // (docs/design/dma.md, "The release contract").
        S::bus_clock(false);
        SclPin::release();
        SdaPin::release();
    }

private:
    /// `restart`: the repeated START requested behind the last written
    /// byte, SB not yet seen - the phase in which a NACK is that byte's.
    /// `refused`: that NACK taken, the Sr still coming; `closing`: the void
    /// write that ends a refused tenure, its address out and its STOP
    /// requested (close_refused()).
    enum class Phase : uint8_t {
        idle, start_tx, start_rx, restart, refused, closing, addr_tx, addr_rx, tx, tx_dma, rx,
        rx_dma,
    };

    static_assert([] {
        if constexpr (TxEngine::present) {
            return sizeof(typename TxEngine::element) <= 2u &&
                   sizeof(typename RxEngine::element) <= 2u;
        } else {
            return true;
        }
    }(), "brio I2cHost: the DMA engines bind DATAR, a 16-bit register whose data is a "
         "byte - an element of uint8_t or uint16_t, the runs moving bytes either way");

    /// What CTLR2 holds between tenures besides FREQ: the error vector
    /// alone. A tenure adds the event vector, and inside it the buffer
    /// vector or the DMA requests (control2(), one store each time).
    static constexpr uint16_t idle_enables = i2c_iterren;

    /// How many STAR1 reads the entry that cleared ADDR spends waiting for
    /// TxE before it leaves the byte to the buffer vector: several times
    /// what was measured.
    static constexpr uint8_t txe_polls = 16;

    /// The tenure is over: the status, the phase, and CTLR2 back to the
    /// error vector alone - the event and buffer vectors and the DMA
    /// requests down in one store, so the BTF a STOP leaves standing does
    /// not re-enter the vector.
    [[gnu::always_inline]] static bool finish(uint8_t st) {
        t_.status = st;
        t_.phase = Phase::idle;
        S::control2(t_.freq, idle_enables);
        return true;
    }

    /**
     * The event flags the address phases (addr_tx, addr_rx, closing) do
     * not serve. With ITEVTEN alone - ITBUFEN is down from the START to
     * the ADDR, so TxE and RxNE do not interrupt there - the event vector
     * is entered by SB, ADDR, ADD10, STOPF and BTF (19.8, figure 19-4).
     * STOPF is the client half's and is cleared above every phase; ADDR is
     * the answer the phase waits for. That leaves three: ADD10 (below),
     * SB, which the address store cleared before the phase began, and
     * BTF, which needs a data byte and none has moved. Any of them
     * standing here is a level this phase cannot clear, and on a vector
     * left waiting for ADDR it would re-enter the handler without end.
     */
    static constexpr uint16_t address_strays = i2c_add10 | i2c_sb | i2c_btf;

    /**
     * An entry of an address phase (addr_tx, addr_rx, closing) that found
     * no ADDR comes here, below isr()'s switch and out of line. Nothing of
     * address_strays standing is an entry to ignore, as it always was;
     * anything of it ends the tenure: i2c_bus_error, the STOP requested,
     * and the event, buffer and DMA enables down in finish()'s one CTLR2
     * store. No engine block is in flight in an address phase - a phase's
     * block starts at its ADDR, and a write half's has completed before
     * the repeated START that leads to addr_rx - so there is nothing to
     * put away.
     *
     * THE CASE IT EXISTS FOR IS ADD10. This machine has no addressing
     * mode of its own as a controller: the byte written at SB decides,
     * and one of the form 1111 0xx0 is sent as a 10-bit header - ADD10
     * where a 7-bit address raises ADDR, the controller holding SCL low
     * for the second address byte (19.3) - which is a 7-bit address of
     * 0x78 to 0x7B. start() refuses those before the wire
     * (i2c_address_in_range), so this branch is the engine's own
     * guarantee and not the contract: whatever stands in the address
     * phase, the vector ends the tenure instead of spinning on it. The
     * STOP goes out at once - "after the current byte transfer or the
     * current start condition is issued" (19.12.1), and the header's
     * transfer is over.
     *
     * THE STOP DOES NOT CLEAR ADD10, and a DATAR store after it does,
     * with nothing on the wire. 19.12.6's table clears the flag with a
     * STAR1 read followed by a CTLR1 write, 19.3's text with a DATAR
     * write of the second address byte; measured on the CH32V303VCT6, a
     * CH32V203C8T6 acknowledging 0x7A: with the STOP alone - an STAR1 read
     * and a CTLR1 write - ADD10 stood on, and the next tenure's START never
     * came out (STAR2 0: neither MSL nor BUSY) while its event vector
     * re-entered on ADD10 until the per-bus timeout's recover(); with the
     * STOP requested FIRST and the store behind it, ADD10 read 0 after,
     * the peer took no byte, and the next tenures were sound - every shape
     * at both speeds. The stored byte stays in DATAR, and the next
     * tenure's address replaces it at SB.
     *
     * Out of line and cold, it costs a tenure's path nothing: in the
     * release listing every address phase's test of ADDR is the two
     * instructions it was, and the call is made only from an address-phase
     * entry that found no ADDR (docs/ch32vx03/i2c.md, the cost).
     */
    [[gnu::noinline, gnu::cold]] static bool unserved(uint16_t s1) {
        if ((s1 & address_strays) == 0u) {
            return false;   // nothing standing: an entry the address phase ignores
        }
        S::stop();
        S::data(0x00);   // after the STOP request, never before: ADD10's clear
        return finish(i2c_bus_error);
    }

    /// TxE within a bound of STAR1 reads.
    [[gnu::always_inline]] static bool txe_soon() {
        for (uint8_t i = 0; i < txe_polls; ++i) {
            if (S::flag(i2c_txe)) {
                return true;
            }
        }
        return false;
    }

    /// The repeated START of a write-then-read, requested while the last
    /// written byte is still in the shifter: the peripheral generates it
    /// at the end of that byte (19.12.1's START bit). The buffer vector
    /// goes down, the TxE that brought this here having no more to say -
    /// and on this silicon BTF stays down behind the pending START, the
    /// next event being SB (measured: polled, no BTF between the request
    /// and SB; and no entry of the event vector there in the timeline), so
    /// nothing is stored into DATAR to hold it.
    [[gnu::always_inline]] static void request_restart() {
        S::control2(t_.freq, idle_enables | i2c_itevten);
        t_.phase = Phase::restart;
        S::start();
    }

    /// EVT5 of the Sr behind a refused last byte: the address with the
    /// WRITE bit, which clears SB, and STOP requested behind it - "after the
    /// current byte transfer" (19.12.1) - so the wire carries a void write
    /// and the controller is left as a plain write leaves it. AF is cleared
    /// here too, for the case in which this vector saw it first.
    [[gnu::always_inline]] static bool close_refused() {
        S::clear_errors(i2c_af);
        S::data(static_cast<uint8_t>(t_.addr << 1));
        S::stop();
        t_.phase = Phase::closing;
        return false;
    }

    /**
     * EVT8_1, in the entry that cleared ADDR. TxE is up within 47 cycles
     * of the clear and again of the first byte's store, as that byte moves
     * into the shifter (measured), so the data register and the shifter
     * take the first TWO bytes here with no interrupt for either, and a
     * one-byte index before a read has its repeated START requested here
     * too. What follows comes on TxE - one entry a byte, the silicon's,
     * the data register being one byte deep.
     */
    [[gnu::always_inline]] static bool first_bytes() {
        t_.phase = Phase::tx;
        if (!txe_soon()) {
            // Not seen in the bound: the buffer vector takes the byte.
            S::control2(t_.freq, idle_enables | i2c_itevten | i2c_itbufen);
            return false;
        }
        S::data(*t_.tx++);
        --t_.tx_left;
        if (t_.tx_left != 0u) {
            if (txe_soon()) {
                S::data(*t_.tx++);
                --t_.tx_left;
            }
        } else if (t_.rx_len != 0u && txe_soon()) {
            request_restart();
            return false;
        }
        if (t_.tx_left != 0u || t_.rx_len != 0u) {
            // TxE: the next byte, or the repeated START behind the last.
            S::control2(t_.freq, idle_enables | i2c_itevten | i2c_itbufen);
        }
        // Otherwise every byte is in and BTF (the event vector) ends it.
        return false;
    }

    /// EVT8 on the buffer vector, and EVT8_2 on the event vector. A read
    /// half to follow has its repeated START requested on the TxE that
    /// says the last byte went into the shifter, while it is still going
    /// out - a CH32V303VCT6 target loses that byte when the START is
    /// requested after BTF instead (the file header) - and a TxE served
    /// after its byte's end, with BTF up, takes the same act.
    [[gnu::always_inline]] static bool transmit_step(uint16_t s1) {
        if ((s1 & i2c_txe) == 0u) {
            return false;   // BTF implies TxE
        }
        if (t_.tx_left != 0u) {
            S::data(*t_.tx++);
            --t_.tx_left;
            if (t_.tx_left == 0u && t_.rx_len == 0u) {
                // BTF carries the end.
                S::control2(t_.freq, idle_enables | i2c_itevten);
            }
            return false;
        }
        if (t_.rx_len != 0u) {
            request_restart();
            return false;
        }
        if ((s1 & i2c_btf) != 0u) {
            S::stop();   // EVT8_2
            return finish(i2c_ok);
        }
        return false;
    }

    /**
     * The transmit block's completion with BTF up. 19.3 clears BTF by a read of
     * STAR1 followed by a store into DATAR, and a channel's store has no read
     * before it: once the channel has fallen behind a byte's end BTF stays up
     * across the block's remaining bytes, whose stores do let SCL go (the
     * measurement in docs/ch32vx03/i2c.md). The same flag comes from this vector
     * served after the last byte's end. So here BTF proves nothing about the last
     * byte, and on the event line it is a level that would re-enter the vector
     * until a START or a STOP clears it.
     *
     * The end is therefore waited for in this entry with the event line down,
     * about two bytes at most from a live client (180 us at 100 kHz, 45 at 400),
     * each wait bounded by wait_until(). TxE says the last byte is in the shifter,
     * and a STOP or a repeated START requested then goes out behind it (19.12.1).
     * A plain write waits for the STOP to leave CTLR1, which it does once on the
     * wire, and only then is AF the last byte's verdict: a refusal is
     * i2c_nack_data, and the error vector behind this entry finds nothing in
     * flight. A read to follow waits for SB, and the event line carries on from
     * there as the pump's does (`restart`), a refusal taken by the error vector. A
     * client holding SCL past a bound ends the tenure i2c_dma_fault, the verdict
     * unknown. Cold, and reached only behind a late channel or a late vector.
     */
    [[gnu::noinline, gnu::cold]] static bool end_behind() {
        S::control2(t_.freq, idle_enables);
        const bool in_shifter = wait_until([] { return S::flag(i2c_txe); });
        if (in_shifter && t_.rx_len != 0u) {
            t_.phase = Phase::restart;
            S::start();
            if (wait_until([] { return S::flag(i2c_sb); })) {
                S::control2(t_.freq, idle_enables | i2c_itevten);
                return false;
            }
            S::stop();
            return finish(i2c_dma_fault);
        }
        S::stop();
        if (!in_shifter || !wait_until([] { return !S::stopping(); })) {
            return finish(i2c_dma_fault);
        }
        return finish(S::flag(i2c_af) ? i2c_nack_data : i2c_ok);
    }

    /// The ACK/POS arrangement the read phase's length wants, set BEFORE
    /// the address goes out (19.3's receive procedures), in one CTLR1
    /// read-modify-write (START is down: SB is what brought us here). A
    /// read of one has ACK down - its NACK is the byte's own (EVT6_1) - a read of
    /// three or more ACK up, and a read of two POS with ACK (19.12.1's note), on
    /// the event vector and on the channel alike.
    [[gnu::always_inline]] static void prime_receive() {
        uint16_t bits = t_.rx_len != 1u ? i2c_ack : uint16_t{0};
        if (t_.rx_len == 2u) {
            bits = static_cast<uint16_t>(bits | i2c_pos);
        }
        I2cRegs& reg = S::regs();
        reg.CTLR1 = static_cast<uint16_t>((reg.CTLR1 & ~(i2c_ack | i2c_pos)) | bits);
    }

    /// EVT6 on a read: the procedure by count. STAR1 was read by the
    /// entry, so STAR2 alone clears ADDR.
    [[gnu::always_inline]] static bool begin_receive() {
        if constexpr (has_engines) {
            if (dma_serves_rx()) {
                // The channel started first, then DMAEN - with LAST from three
                // bytes, the block's last byte NACKed; a pair's NACK is POS with
                // ACK cleared behind ADDR's clear; a single byte's is ACK,
                // cleared before the address. THE EVENT
                // VECTOR GOES DOWN for the block, in the same store:
                // dma_isr() ends the phase and the event vector has nothing
                // to serve in it - and over a channel that does not serve
                // its request RxNE and BTF stand and would re-enter it for
                // ever, the thread and the bus's timeout starved (measured:
                // a request held on channel 7 by a released USART2). The
                // error vector stays.
                if (RxEngine::start(t_.rx, t_.rx_len)) {
                    const uint16_t last = t_.rx_len > 2u ? i2c_last : uint16_t{0};
                    S::control2(t_.freq, static_cast<uint16_t>(idle_enables | i2c_dmaen | last));
                    (void)S::status2();
                    if (t_.rx_len == 1u) {
                        S::stop();   // EVT6_1: STOP right after ADDR's clear
                    } else if (t_.rx_len == 2u) {
                        S::ack(false);   // the note on POS: right after ADDR's clear
                    }
                    t_.phase = Phase::rx_dma;
                    return false;
                }
                // Refused (I2cHost's comment): the event vector takes the
                // half, ADDR not yet cleared.
            }
        }
        t_.phase = Phase::rx;
        if (t_.rx_len == 1u) {
            // ACK is already clear (prime_receive): clear ADDR, then STOP
            // at once; the byte lands on RxNE.
            (void)S::status2();
            S::stop();
            S::control2(t_.freq, idle_enables | i2c_itevten | i2c_itbufen);
            return false;
        }
        if (t_.rx_len == 2u) {
            // POS and ACK were set: clear ADDR, then ACK off - the NACK
            // lands on the second byte; one BTF delivers both. POS stays up
            // until the next start() takes it down with ACK.
            (void)S::status2();
            S::ack(false);
            return false;
        }
        (void)S::status2();
        if (t_.rx_len > 3u) {
            // RxNE while more than three remain.
            S::control2(t_.freq, idle_enables | i2c_itevten | i2c_itbufen);
        }
        return false;
    }

    /// The receive pump, per the count's procedure.
    [[gnu::always_inline]] static bool receive_step(uint16_t s1) {
        if (t_.rx_len == 1u) {
            if ((s1 & i2c_rxne) == 0u) {
                return false;
            }
            *t_.rx = S::data();
            return finish(i2c_ok);
        }
        if (t_.rx_len == 2u) {
            if ((s1 & i2c_btf) == 0u) {
                return false;
            }
            S::stop();
            t_.rx[0] = S::data();
            t_.rx[1] = S::data();
            return finish(i2c_ok);
        }
        if (t_.rx_left > 3u) {
            if ((s1 & i2c_rxne) != 0u) {
                *t_.rx++ = S::data();
                --t_.rx_left;
                if (t_.rx_left == 3u) {
                    // BTF from here on.
                    S::control2(t_.freq, idle_enables | i2c_itevten);
                }
            }
            return false;
        }
        if ((s1 & i2c_btf) == 0u) {
            return false;
        }
        if (t_.rx_left == 3u) {
            // N-2 in DATAR, N-1 in the shifter: NACK the one to come,
            // read N-2, which lets N in.
            S::ack(false);
            *t_.rx++ = S::data();
            --t_.rx_left;
            return false;
        }
        // Two left: N-1 in DATAR, N in the shifter.
        S::stop();
        *t_.rx++ = S::data();
        // N moves into DATAR as N-1 is read: its RxNE is waited for, at
        // most wait_until()'s 100 000 polls. A bound that runs out ends the
        // tenure i2c_bus_error with N unread - the STOP is requested, the
        // byte the target was clocking never arrived - and the buffer's last
        // byte is left as it was: no read of DATAR stands for a byte that
        // did not come.
        if (!wait_until([] { return S::flag(i2c_rxne); })) {
            return finish(i2c_bus_error);
        }
        *t_.rx = S::data();
        return finish(i2c_ok);
    }

    /// Does the receive engine carry this tenure's read half? Under
    /// `I2cEngine::dma`, at any length (the file header).
    static bool dma_serves_rx() {
        if constexpr (has_engines) {
            return t_.dma;
        } else {
            return false;
        }
    }
    static void put_engines_away() {
        if constexpr (has_engines) {
            S::dma(false, false);
            (void)TxEngine::abandon();
            RxEngine::stop();
        }
    }

    static void apply(I2cSpeed s) {
        if (s == applied_) {
            return;
        }
        applied_ = s;
        S::timing(table_[static_cast<uint8_t>(s)]);
        S::enable();
    }

    /// How long start() waits for the last tenure's STOP to leave the
    /// wire. A STOP takes a bit period; what can hold it longer is a slow
    /// client stretching the clock after the last acknowledge while it
    /// digests a write, and five milliseconds - a fifth of SMBus's 25 ms
    /// clock-low limit - is the bound. What start() spends here is the
    /// kernel dispatch's time, which is why it is bounded at all.
    static constexpr uint16_t stop_drain_us = 5'000;

    /// How long start() then waits for BUSY to clear, and watches the lines
    /// while it does: our STOP seen by the bus takes a moment, a bit at
    /// 100 kHz, another controller's traffic takes longer. A hundred
    /// microseconds is twice SMBus's 50 us ceiling on a clock's high phase, so
    /// a clock within that ceiling shows a low line inside the bound.
    static constexpr uint16_t bus_free_us = 100;

    /// The least a poll of wait_for_us() can take: its loop is more than
    /// eight instructions, a peripheral load among them, on a core that
    /// retires one a cycle at most. The poll budget below rests on it.
    static constexpr uint32_t poll_min_cycles = 8;

    /// Poll `pred` for at least `us` microseconds; true as soon as it holds.
    /// The first look is here, in line and on no counter: the path that
    /// finds the bus free costs that one read.
    template <typename Pred>
    [[gnu::always_inline]] static bool wait_for_us(Pred pred, uint16_t us) {
        return pred() || poll_for_us(pred, us);
    }

    /// The time on the STK's counter (the QingKe V4 manual ch. 5), which runs at HCLK from
    /// Ticker::init() on, in main and in a handler, masked or not: each poll
    /// adds what the counter's low half moved since the last, and where it
    /// restarted from zero what it counted since: at the compare that leaves
    /// out the few cycles between the last poll and the restart, and at a
    /// commit of the ticker - a crystal's failure, which zeroes the count
    /// anywhere in a period - it credits nothing that did not run. The bound may span many
    /// ticks. A gap of a whole period or more between two polls, a handler
    /// that long, is lost from the sum and the wait ends later, never
    /// earlier. THE BUDGET is what ends it where the counter does not move,
    /// before Ticker::init(): it allows the time asked at poll_min_cycles a
    /// poll, so it cannot run out first while the counter runs, and a program
    /// that calls start() before the ticker waits longer than asked, by the
    /// poll's real length over poll_min_cycles (docs/ch32vx03/i2c.md has it measured). Out of
    /// line and cold, reached only on a bus not free, with every call of its
    /// poll inlined.
    ///
    /// CYCLES, NOT TIME: `us` is converted at the faster of the rate the last
    /// commit recorded and fall_per_us_, the bare HSI's 8 MHz a crystal's
    /// failure drops the core to (RM 3.3.6; slower yet under a standing
    /// HPRE; 0 under a static clock, whose failure is a panic). Between a
    /// fall and the forced commit the recorded rate is the crystal's, and a
    /// fall that lands inside the wait moves the core under it; the core
    /// never runs faster than the larger of the two. The price: under a
    /// dynamic clock at a rate below 8 MHz each bound lasts 8 MHz over that
    /// rate times as long.
    template <typename Pred>
    [[gnu::noinline, gnu::cold, gnu::flatten]] static bool poll_for_us(Pred pred, uint16_t us) {
        const uint32_t per_us = core_rate_.cycles_per_us > fall_per_us_ ? core_rate_.cycles_per_us : fall_per_us_;
        const uint32_t cycles = us * per_us;
        uint32_t polls = cycles / poll_min_cycles;
        uint32_t last = stk()->CNTL;
        uint32_t elapsed = 0;
        while (elapsed < cycles && polls != 0u) {
            if (pred()) {
                return true;
            }
            --polls;
            const uint32_t now = stk()->CNTL;
            elapsed += now >= last ? now - last : now;   // restarted from zero: what it counted since
            last = now;
        }
        return pred();
    }

    /// The two lines as bits of one word - the port's input register masked
    /// to the two pads when they share a port (one load), else SCL in bit 0
    /// and SDA in bit 1 - and the value of both high.
    static constexpr bool lines_share_port = pins.scl.port == pins.sda.port;
    static constexpr uint32_t line_bits_high = lines_share_port ? (SclPin::mask | SdaPin::mask) : 3u;
    [[gnu::always_inline]] static uint32_t line_bits() {
        if constexpr (lines_share_port) {
            return SclPin::P::in() & line_bits_high;
        } else {
            return (SclPin::read() ? 1u : 0u) | (SdaPin::read() ? 2u : 0u);
        }
    }

    /**
     * BUSY found up at start(): the wait for it, with both lines watched
     * through the whole bound, and 19.12.1's own case at its end. SWRST "can
     * reset the I2C module when no stop condition is detected on the bus but
     * the busy bit is 1", and the same row asks first: "Before reset, make sure
     * that the pins of the I2C bus are released and the bus is idle". That
     * state is real on this silicon - a hand staging leaves both lines high and
     * BUSY standing (docs/ch32vx03/i2c.md) - and a START issued into it is held
     * by the hardware for ever. One read cannot tell it from a tenure another
     * controller is clocking: both lines read high there too, in SCL's high
     * phase on a 1. So the reset is taken only when BUSY stood for the whole of
     * bus_free_us and no read in that time found either line low. A low phase
     * shorter than a poll can fall between two reads; the bound spans many polls
     * and a tenure many low phases (docs/ch32vx03/i2c.md measures the poll and
     * what it can miss). SWRST TAKES CTLR2 WITH IT, the two interrupt enables
     * included: the whole configuration is written again (start() raises the
     * event vector after this). Cold, and it writes nothing unless it resets.
     *
     * WHAT IT ANSWERS (util/i2c_bus.hpp's i2c_bus_busy and i2c_line_held).
     * This BUSY rises on a line low as well as on a START, so BUSY alone
     * cannot tell another controller's tenure from a held line: the lines
     * over the bound can. start() calls it when BUSY stands or a pad reads
     * low; with BUSY clear the pads alone answer (a line low in the instant
     * BUSY has not yet followed, i2c_line_held). i2c_ok when BUSY fell with
     * both lines high, or when it stood over an idle wire and was reset (the
     * case above) - the START may go;
     * i2c_bus_busy when the lines moved while BUSY stood - a tenure another
     * controller clocks, whose SCL moves every half bit, far inside the
     * bound; i2c_line_held when they stood still with a line low for all of
     * it - a client holding SDA, or a clock held longer than the bound,
     * which no START can move. start() answers the request with either, and
     * a START is never set into a BUSY bus.
     */
    [[gnu::noinline, gnu::cold]] static uint8_t wait_bus_free() {
        // Entered with BUSY clear (a pad read low), the poll's first look,
        // in line, finds it so and the pads alone answer below.
        const uint32_t first = line_bits();
        bool moved = false;
        const bool freed = poll_for_us(
            [first, &moved] {
                if (!S::busy()) {
                    return true;
                }
                if (line_bits() != first) {
                    moved = true;
                }
                return false;
            },
            bus_free_us);
        if (freed) {
            return lines_high() ? i2c_ok : i2c_line_held;
        }
        if (moved) {
            return i2c_bus_busy;   // the lines moving: another controller's tenure
        }
        if (first != line_bits_high) {
            return i2c_line_held;   // a line low and still for the whole bound
        }
            S::software_reset();
            S::timing(table_[static_cast<uint8_t>(applied_)]);
            S::enable();
            S::ack(false);
            S::control2(t_.freq, idle_enables);
            ++unwedged_;
        return i2c_ok;
    }

    /// Poll `pred` at most 100 000 times - a bound in polls, not in time;
    /// true as soon as it holds.
    template <typename Pred>
    [[gnu::always_inline]] static bool wait_until(Pred pred) {
        for (uint32_t spins = 100'000u; spins != 0u; --spins) {
            if (pred()) {
                return true;
            }
        }
        return false;
    }

    /// unstick()'s walk of the wire, both pads already released GPIO, its
    /// answer returned with both released again.
    static uint8_t unstick_wire() {
        // THE CLOCK FIRST (util/i2c_bus.hpp, i2c_unstick_clock_held): both
        // pads released, half a bit for the pull-up, then SCL read - low, it
        // is held by something no pulse of ours moves, and nothing is driven.
        if (!half_bit()) {
            return i2c_unstick_untimed;
        }
        if (!SclPin::read()) {
            return i2c_unstick_clock_held;
        }
        if (SdaPin::read()) {
            return 0u;   // nothing stuck: no pulse
        }
        uint8_t released_at = 0;   // the pulse that freed SDA, 0 while none has
        for (uint8_t pulses = 1; pulses <= 9u && released_at == 0u; ++pulses) {
            SclPin::clear();
            const bool low = half_bit();
            SclPin::set();
            if (!low || !half_bit()) {
                return i2c_unstick_untimed;   // both pads released: SDA is not ours here
            }
            if (!SclPin::read()) {   // held at a release: not ours to clock
                return i2c_unstick_clock_held;
            }
            if (SdaPin::read()) {
                released_at = pulses;
            }
        }
        // A STOP: SDA low while SCL is high, then SDA released.
        SdaPin::clear();
        const bool timed = half_bit() && half_bit();
        const bool held = !SclPin::read();   // held under the STOP: no STOP was made
        SdaPin::set();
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

    /// Half a standard-mode bit, unstick()'s unit: delay_us(clock, 5)
    /// through the wait init() bound.
    static constexpr uint32_t half_bit_us = 5;
    static bool half_bit() { return wait_(half_bit_us, true); }

    /// The tenure in flight as the handlers walk it, and CTLR2's FREQ, in
    /// ONE object: a handler forms one base address and reaches every
    /// field by an offset from it.
    struct Tenure {
        const uint8_t* tx;    ///< the next byte to write
        uint8_t* rx;          ///< where the next byte read lands
        uint8_t tx_left;
        uint8_t rx_len;       ///< the read phase's length: its procedure
        uint8_t rx_left;
        uint8_t addr;
        uint8_t freq;         ///< CTLR2.FREQ in force
        volatile uint8_t status;   ///< written by the vectors, read by the thread
        volatile Phase phase;
        bool dma;             ///< the request named I2cEngine::dma, engines bound
    };
    static inline Tenure t_{nullptr, nullptr, 0, 0, 0, 0, 0, i2c_ok, Phase::idle, false};
    // The configuration.
    static inline I2cSpeed applied_ = I2cSpeed::standard_100k;
    static inline I2cDuty duty_ = I2cDuty::ratio_2;
    static inline uint16_t rise_ns_ = 0;
    static inline uint16_t unwedged_ = 0;
    static inline uint32_t pclk_hz_ = 0;
    static inline I2cTiming table_[i2c_speed_count]{};
    static inline bool valid_[i2c_speed_count]{};
    /// The core's rate at the last commit, and the rate a crystal's failure
    /// drops it to (init()): poll_for_us()'s two figures.
    static inline DelayRate core_rate_{};
    static inline uint8_t fall_per_us_ = 0;
    /// unstick()'s half-bit wait, bound by init() to its clock
    /// (qingke/delay.hpp's delay_bound); every wait refused until then.
    static inline DelayBound wait_ = &delay_unbound;
};

template <uint8_t n>
bool detail::i2c_holds_target() {
    using S = I2c<n>;
    return S::regs().OADDR1 != 0u || (S::regs().OADDR2 & i2c_endual) != 0u ||
           (S::regs().CTLR1 & i2c_engc) != 0u;
}

// =============================================================================
// The client task
// =============================================================================

/// What the client's ISR body reports: one thing per call, the app's
/// glue acts on it.
enum class I2cClientEvent : uint8_t {
    none,
    addressed,       ///< ADDR: a tenure opened on one of the own addresses
    byte_received,   ///< RxNE: take() it
    byte_wanted,     ///< TxE: give() the next
    stop,            ///< STOPF: a STOP after a write to this target - or after a START
                     ///< and a STOP with no clock between them, no tenure open
    nacked,          ///< AF: the host refused a byte this client gave - the end of a read
    error,           ///< BERR, ARLO or OVR
};

/// What a client is beyond its addresses. `interrupts` false leaves the
/// three enables down for a POLLED client, which is what an instrument
/// that must spend a commanded hold inside a tenure needs: the flags
/// then belong to the loop alone.
struct I2cClientOptions {
    bool no_stretch = false;
    bool interrupts = true;
};

/**
 * I2cClient<n, pins>
 *
 * The target side. The peripheral matches the own address(es), ACKs it,
 * raises ADDR and STRETCHES SCL until the sequence that clears it runs
 * (19.4); every byte then comes on RxNE or is asked for on TxE, with the
 * clock stretched while the flag stands unless NOSTRETCH. A read tenure
 * ends with the host's NACK (AF, on the error vector); a write tenure
 * with STOPF.
 *
 *   BRIO_CH32_VECTOR(i2c1_ev_handler) { act(Peer::service()); }
 *   BRIO_CH32_VECTOR(i2c1_er_handler) { act(Peer::error_service()); }
 */
template <uint8_t n, I2cPins pins = i2c_default_pins<n>>
class I2cClient {
    using S = I2c<n>;

    static_assert(i2c_pins_valid(n, pins),
                  "brio I2cClient: these I2C pads are not a bus on this part - SCL and SDA "
                  "must both be named, distinct and BONDED, and the remap code must be a "
                  "column the instance has (afio.hpp's table 10-34)");

    using SclPin = Pin<pins.scl.port, pins.scl.pin>;
    using SdaPin = Pin<pins.sda.port, pins.sda.pin>;

public:
    I2cClient() = delete;

    using Resource = S;
    static constexpr I2cPins pin_pads = pins;

    /// Bring the instance up as a bus target. FREQ must still state the
    /// bus clock (the block generates its data setup and hold times from
    /// it even as a target), so 19.12.2's window applies here too and a
    /// PB1 outside it is refused.
    template <typename Clock>
    static bool init(Clock clock, const I2cAddressConfig& addr,
                     const I2cClientOptions& opts = {}) {
        static_assert(clock_follows<Clock, I2cClient>(),
                      "this I2cClient is initialized with a DynamicClock that does not "
                      "list it among its Users: FREQ, which times its data setup and hold, "
                      "would go stale on a clock change");
        Pfic::disable(S::event_irq());
        Pfic::disable(S::error_irq());
        S::bus_clock(true);
        S::reset();
        if (!S::remap(pins.remap)) {
            return false;
        }
        const auto t = i2c_timing_for(i2c_bus_hz(clock), I2cSpeed::standard_100k);
        if (!t) {
            return false;
        }
        S::timing(*t);
        if (!S::addresses(addr)) {
            return false;
        }
        S::no_stretch(opts.no_stretch);
        S::enable();
        S::ack(true);   // answer the own address
        SclPin::function(PinDrive::open_drain);
        SdaPin::function(PinDrive::open_drain);
        S::event_interrupt(opts.interrupts);
        S::buffer_interrupt(opts.interrupts);
        S::error_interrupt(opts.interrupts);
        if (opts.interrupts) {
            Pfic::enable(S::event_irq());
            Pfic::enable(S::error_irq());
        }
        return true;
    }

    /**
     * THE CLOCK USER (util/clock.hpp's ClockUser; docs/design/clock.md, "The
     * I2C target"). Of what init() writes, FREQ alone matters to a target:
     * the block times its data setup and hold from it (19.12.2), while
     * CKCFGR's CCR and RTR's TRISE time SCL, which only a controller drives
     * (19.12.8, 19.12.9). FREQ follows PB1, and 19.12.2 puts no condition on
     * its write but its range, 4..60 MHz - none on PE, where RTR's
     * (19.12.9) asks PE low. So the round touches nothing else:
     *  - serves(hz) is that range, from the solver init() uses
     *    (i2c_timing_for()'s standard row, which exists exactly there): the
     *    rate alone decides, at compile time for every rate of the pack, and
     *    the client never answers `cannot` (no fail_over() needed);
     *  - prepare() answers ready and reads nothing: the far host's traffic is
     *    not this client's to hold, and FREQ's write disturbs no tenure, no
     *    flag and no control bit;
     *  - commit(hz) writes FREQ for the new PB1, PE up, one load and one
     *    store of CTLR2 under the interrupt mask, its interrupt and DMA
     *    enables kept, when THIS client is running; ACK, POS, PEC, ALERT,
     *    the flags and an unread event are
     *    left as they stand. A rate serves() refuses leaves the register as
     *    it was. CKCFGR and RTR keep init()'s words, which no target reads.
     * FREQ takes a write with PE set and reads it back (measured,
     * docs/ch32vx03/i2c.md); what the block does with the new value inside
     * a tenure in flight across the switch is not measured.
     *
     * THIS CLIENT IS RUNNING when its bus gate is open, PE is set and the
     * block is a configured target - an own address in OADDR1, a second
     * one (ENDUAL) or the general call (ENGC): addresses() alone writes
     * them, a host's init() writes none and the block's reset clears them
     * (19.12.1, 19.12.3, 19.12.4), so a host on the same instance is not
     * taken for a running client; and the host's commit() stands down on
     * the same test, so a clock listing both roles of one instance re-times
     * the one running. A client whose only address is a 7-bit 0x00 - the
     * general call's, which no brio host addresses - reads as not running
     * and is not followed (docs/ch32vx03/i2c.md's driver gaps). Main
     * context; the commit masks interrupts across its two accesses.
     */
    static constexpr bool serves(uint32_t hz) {
        return i2c_timing_for(i2c_bus_hz_at(hz), I2cSpeed::standard_100k).has_value();
    }
    static ClockReady prepare(uint32_t) { return ClockReady::ready; }
    static void commit(uint32_t hz) {
        const auto t = i2c_timing_for(i2c_bus_hz_at(hz), I2cSpeed::standard_100k);
        if (!t || !running()) {
            return;   // a rate serves() refuses, or not this client's block
        }
        // The read and the store under the mask, the two accesses alone: a
        // vector of the program's that moves CTLR2's enables between them
        // would otherwise have its store undone.
        InterruptGuard guard;
        S::regs().CTLR2 = static_cast<uint16_t>((S::regs().CTLR2 & ~i2c_freq_mask) |
                                                (t->freq_mhz & i2c_freq_mask));
    }

    // ---- the protocol surface, polled -----------------------------------------

    /// An address match is pending (SCL held meanwhile, unless
    /// NOSTRETCH).
    static bool addressed() { return S::flag(i2c_addr); }
    /// Answer the match and release the clock: EVT1's STAR1-then-STAR2
    /// read. Returns true when the host READS (this side transmits).
    static bool answer_address() { return (S::clear_addr() & i2c_tra) != 0u; }
    /// Valid after answer_address(): which own address matched.
    static bool second_address_matched() { return S::second_address_matched(); }
    static bool general_call_matched() { return S::general_call_matched(); }
    /// Host write: a byte has arrived.
    static bool data_ready() { return S::flag(i2c_rxne); }
    static uint8_t take() { return S::data(); }
    /// Host read: the shifter wants the next byte.
    static bool data_wanted() { return S::flag(i2c_txe); }
    static void give(uint8_t v) { S::data(v); }
    /// Whether to ACK the bytes that arrive from here on.
    static void acknowledge(bool on) { S::ack(on); }
    /// A STOP arrived - the end of a write tenure.
    static bool stop_seen() { return S::flag(i2c_stopf); }
    static void clear_stop() { S::clear_stopf(); }
    /// The host refused a byte this client gave: the end of a read tenure
    /// (19.5.2: the hardware released the bus).
    static bool host_nacked() { return S::flag(i2c_af); }
    static void clear_nack() { S::clear_errors(i2c_af); }
    static bool overrun() { return S::flag(i2c_ovr); }
    static void clear_overrun() { S::clear_errors(i2c_ovr); }
    static uint16_t flags() { return S::status1(); }

    /**
     * THROW AWAY A BYTE THE HOST NEVER TOOK. A target transmitter is
     * asked for one byte more than the controller takes: DATAR empties
     * into the shifter and TxE rises again, so the byte standing in
     * DATAR when the closing NACK arrives is never clocked out and would
     * be the FIRST byte of the next read tenure. The chapter has no verb
     * that discards it; a PE cycle does, because clearing PE resets the
     * state machines, the communication control bits and the status bits
     * while CTLR2, OADDR1, OADDR2, CKCFGR and RTR keep what they hold -
     * so the address and the timing survive and only the loaded byte is
     * lost. ACK and ALERT, which 19.12.1 has the cycle take down (not
     * measured), come back AS THEY WERE (I2c::pe_cycle()): a client told acknowledge(false) stays deaf
     * to its address after a flush until the program says otherwise.
     *
     * True when there was a byte to drop; false when DATAR was already
     * empty (TxE standing). THE FLAG CANNOT TELL THE TWO APART ON AN
     * IDLE CLIENT of this silicon: measured, TxE reads DOWN in a client
     * nobody is addressing, with or without a byte in DATAR, so this
     * verb belongs where the question is real - the moment after the
     * host's closing NACK - and not to a program polling an idle port.
     */
    static bool flush() {
        if (S::flag(i2c_txe)) {
            return false;
        }
        S::pe_cycle();
        return true;
    }

    // ---- the ISR bodies -----------------------------------------------------

    /// The EVENT vector's body: one event per call, the flag consumed
    /// where the chapter's sequence consumes it (ADDR and STOPF here;
    /// RxNE by take(), TxE by give(), which the glue owes).
    [[gnu::always_inline]] static I2cClientEvent service() {
        const uint16_t s1 = S::status1();
        if ((s1 & i2c_addr) != 0u) {
            host_reads_ = answer_address();
            return I2cClientEvent::addressed;
        }
        if ((s1 & i2c_stopf) != 0u) {
            S::clear_stopf();
            return I2cClientEvent::stop;
        }
        if ((s1 & i2c_rxne) != 0u) {
            return I2cClientEvent::byte_received;
        }
        if ((s1 & i2c_txe) != 0u) {
            return I2cClientEvent::byte_wanted;
        }
        return I2cClientEvent::none;
    }

    /// The ERROR vector's body: the host's NACK (the normal end of a
    /// read) or a real error, the flag cleared.
    [[gnu::always_inline]] static I2cClientEvent error_service() {
        const uint16_t s1 = S::status1();
        const uint16_t errs = s1 & i2c_all_errors;
        if (errs == 0u) {
            return I2cClientEvent::none;
        }
        S::clear_errors(errs);
        return (errs & i2c_af) != 0u ? I2cClientEvent::nacked : I2cClientEvent::error;
    }

    /// The direction of the tenure the last `addressed` opened: true =
    /// the host reads, this side transmits.
    static bool host_reads() { return host_reads_; }

    static void release() {
        Pfic::disable(S::event_irq());
        Pfic::disable(S::error_irq());
        S::disable();
        S::bus_clock(false);
        SclPin::release();
        SdaPin::release();
    }

private:
    /// The client is running: its bus gate open, PE set, and the block a
    /// configured target - an own address, a second one or the general
    /// call (detail::i2c_holds_target(), the clock-user comment above). The
    /// gate is read first: a closed one reads every register as zero.
    static bool running() {
        return Rcc::enabled(S::bus, i2c_gate_for(n)) && S::enabled() && detail::i2c_holds_target<n>();
    }

    static inline volatile bool host_reads_ = false;   ///< written by the event vector
};

// =============================================================================
// The chapter's own arithmetic, pinned at compile time
// =============================================================================

// At 48 MHz of PB1: standard mode CCR = 240 (48e6 / 200e3), fast mode
// CCR = 40 at DUTY 2 (48e6 / 1.2e6) and 5 at 16/9 (48e6 / 10e6 rounded
// up); TRISE = 1000 ns x 48 + 1 = 49 in standard mode and 300 ns x 48 + 1
// = 15 in fast mode.
static_assert(i2c_timing_for(48'000'000UL, I2cSpeed::standard_100k)->ckcfgr == 240u);
static_assert(i2c_timing_for(48'000'000UL, I2cSpeed::standard_100k)->freq_mhz == 48u);
static_assert(i2c_timing_for(48'000'000UL, I2cSpeed::standard_100k)->trise == 49u);
static_assert(i2c_timing_for(48'000'000UL, I2cSpeed::fast_400k)->ckcfgr == (i2c_fs | 40u));
static_assert(i2c_timing_for(48'000'000UL, I2cSpeed::fast_400k)->trise == 15u);
static_assert(i2c_timing_for(48'000'000UL, I2cSpeed::fast_400k, I2cDuty::ratio_16_9)->ckcfgr ==
              (i2c_fs | i2c_duty | 5u));
static_assert(i2c_scl_hz(48'000'000UL, *i2c_timing_for(48'000'000UL, I2cSpeed::standard_100k)) ==
              100'000UL);
static_assert(i2c_scl_hz(48'000'000UL, *i2c_timing_for(48'000'000UL, I2cSpeed::fast_400k)) ==
              400'000UL);
// A MEASURED wire: a microsecond of rise told to fast mode is TRISE = 49,
// the same number standard mode's maximum gives.
static_assert(i2c_timing_for(48'000'000UL, I2cSpeed::fast_400k, I2cDuty::ratio_2, 1000)->trise ==
              49u);
// Rounded UP: at 8 MHz fast mode wants 6.67 -> 7 (381 kHz).
static_assert(i2c_timing_for(8'000'000UL, I2cSpeed::fast_400k)->ckcfgr == (i2c_fs | 7u));
static_assert(i2c_scl_hz(8'000'000UL, *i2c_timing_for(8'000'000UL, I2cSpeed::fast_400k)) ==
              380'952UL);
// The window (19.12.2): below 4 MHz and above 60 MHz nothing is legal,
// which is what refuses the stratum's own PB1 ceiling of 72 MHz.
static_assert(!i2c_timing_for(3'000'000UL, I2cSpeed::standard_100k).has_value());
static_assert(!i2c_timing_for(72'000'000UL, I2cSpeed::standard_100k).has_value());
static_assert(i2c_timing_for(60'000'000UL, I2cSpeed::standard_100k)->trise == 61u);
static_assert(i2c_timing_for(4'000'000UL, I2cSpeed::standard_100k)->ckcfgr == 20u);

// The pads of the two columns I2C1 has and the one I2C2 has (table
// 10-34 and the datasheet's pin table).
static_assert(i2c_pins_for(1, 0).scl == Pad{'B', 6} && i2c_pins_for(1, 0).sda == Pad{'B', 7});
static_assert(i2c_pins_for(1, 1).scl == Pad{'B', 8} && i2c_pins_for(1, 1).sda == Pad{'B', 9} &&
              i2c_pins_for(1, 1).remap == 1u);
static_assert(i2c_pins_for(2, 0).scl == Pad{'B', 10} && i2c_pins_for(2, 0).sda == Pad{'B', 11} &&
              i2c_pins_for(2, 0).remap == 0u);
// I2C2 has one column: a code of 1 is not a remap but a name for
// nothing.
static_assert(i2c_column_count(1) == 2u && i2c_column_count(2) == 1u);
static_assert(!i2c_pins_valid(2, I2cPins{.scl = {'B', 10}, .sda = {'B', 11}, .remap = 1}));
static_assert(!i2c_pins_valid(1, I2cPins{.scl = {'B', 6}, .sda = {'B', 6}}));
static_assert(!i2c_pins_valid(1, I2cPins{.scl = {'B', 6}}));

static_assert(i2c_address_config_valid(I2cAddressConfig{.own = 0x48}));
static_assert(!i2c_address_config_valid(I2cAddressConfig{.own = 0x80}));
static_assert(!i2c_address_config_valid(
    I2cAddressConfig{.own = 0x123, .ten_bit = true, .second = 0x10}));
static_assert(i2c_address_config_valid(I2cAddressConfig{.own = 0x123, .ten_bit = true}));

} // namespace brio
