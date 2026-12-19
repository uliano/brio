/*
 * i2c.hpp
 *
 * The I2C of the CH32X035 (RM V1.8 ch. 15) as a bus for a program: a
 * sensor or a memory read and written from an active object (a
 * component of a brio program with its own event queue, served one
 * event at a time by the kernel, docs/design/kernel.md) through the
 * arbiter of util/i2c_bus.hpp (the active object that runs the posted
 * requests one after another and replies to each with an event), or
 * this chip as a target another controller addresses. A tenure is one
 * use of the bus, from the START to the STOP; a request's buffers are
 * lent, which is to say the sender keeps them untouched and in scope
 * until the reply arrives (kernel/borrowed.hpp). One instance, host and
 * client, 7- and 10-bit
 * addresses, dual addressing and the general call, two speeds with fast
 * mode's two duty shapes, clock stretching, PEC, two DMA requests - the
 * STM32F1's I2C under WCH's register names, an event machine (SB, ADDR,
 * BTF, ADD10, STOPF, RxNE, TxE and five errors) over two vectors, events
 * on table 7-1's entry 30 and errors on 31. Three layers, the shape every
 * bus driver of brio has:
 *
 *  - `I2c<n>` is the resource: the register block, its gate and reset,
 *    the column, the clock arithmetic, the flags and the sequences that
 *    clear them, the control bits as verbs. It decides nothing.
 *  - `I2cHost<n, pins, TxEngine, RxEngine, Placement>` is the host util/
 *    i2c_bus.hpp's I2cBus drives: the Request holds addr, tx and tx_len, rx
 *    and rx_len, reply, speed and engine, one bus tenure that is a write, a
 *    read, a write-then-read with a repeated START, or the empty probe. The
 *    outcome vocabulary is i2c_bus.hpp's.
 *  - `I2cClient<n, pins>` is the target side: a polled surface and two
 *    interrupt bodies, deliberately thin, because a client is a protocol
 *    and which protocol is the application's.
 *
 * The smallest use, a register read from a sensor, is written out at
 * I2cHost below: `using Bus = brio::I2cHost<1>` over the part's default
 * column, `I2cBus<Bus, P, ...>` as the arbiter in the program's Tenuto,
 * `Bus::init(clock)` after the clock task, the two vectors bound to
 * isr() and error_isr() with BRIO_CH32_VECTOR, then a Request posted
 * to the arbiter with its buffers lent until the reply.
 *
 * Who calls what, and from where. init(), release(), unstick() and
 * recover() are setup and recovery verbs, main context (the arbiter
 * calls recover() from its own dispatch on a timed-out tenure); init()
 * waits for nothing beyond the gate, and release() waits, bounded by
 * stop_drain_us, for the last tenure's STOP to leave CTLR1 before it
 * disables the block. start() is called by the arbiter
 * from its dispatch, main context, and waits, bounded, for the last
 * tenure's STOP to leave CTLR1 (5 ms at most) and for BUSY (100 us):
 * what it spends is the dispatch's time. isr(), error_isr() and
 * dma_isr() are the three vectors' bodies: the program's handlers call
 * them and nothing else does; each runs to completion, masks nothing,
 * and the first ends a tenure with a bounded poll of TxE (a few STAR1
 * reads) and, on the last byte of a read of three or more, a wait for
 * its RxNE of at most 100 000 polls: when the bound runs out the tenure
 * ends i2c_bus_error, that byte unread (receive_step() and wait_until()). At that
 * point the byte is already in the shifter, so a target stretching SCL
 * cannot hold it back; whether a measured case reaches the bound is not
 * recorded (docs/ch32x035/i2c.md lists it as open). dma_isr() waits too, bounded, when a
 * write's completion finds BTF up (end_behind()).
 * The Request's two buffers are lent from the post to the I2cDone the
 * arbiter replies with: untouched and in scope until then, which nothing
 * checks. The client's polled verbs are the loop's, its service() and
 * error_service() the vectors' bodies. Nothing here masks interrupts.
 *
 * The block may not be there. The datasheet (V1.7, table 2-1's note 3 and
 * the note of 1.4.16) withdraws the I2C from every lot "with a 0 in the
 * penultimate 5 digits of the lot number", and no register names a die's
 * lot. So `I2c<n>::present()` asks the block itself - a CKCFGR value
 * written with PE clear and read back - and both `init()`s refuse a block
 * that does not hold what they wrote into it (docs/ch32x035/i2c.md has
 * the bench die's answer).
 *
  * The machine this chapter prescribes is a set of software sequences,
 * each stretching SCL low until it completes (15.3's notes to figures 15-3
 * and 15-4): EVT5 (SB up: read STAR1, write the address), EVT6 (ADDR up:
 * read STAR1 then STAR2), EVT8_1 and EVT8 (TxE: write DATAR), EVT8_2 (TxE
 * and BTF: the last byte is out, STOP), EVT7 (RxNE: read DATAR) - and a
 * receive procedure that depends on the count: one byte wants ACK cleared
 * before ADDR is cleared and STOP set right after (EVT6_1); two bytes want
 * POS set with ACK (15.9.1's note on POS), ACK cleared after ADDR, and the
 * pair read after one BTF; three or more run on RxNE until three remain,
 * then wait for BTF twice - the first clears ACK and reads N-2, the
 * second sets STOP and reads N-1 and N. All of it is in `isr()`, phase by
 * phase, and the reason ITBUFEN is switched on and off during a tenure:
 * TxE and RxNE interrupt only while the byte pump needs them, BTF (under
 * ITEVTEN alone, 15.9.2) carries the rest. ITEVTEN itself is the tenure's:
 * BTF stands until the STOP requested on it is on the wire (15.9.6: the
 * hardware clears it "after initiating a start or stop event"), and the
 * client half's STOPF and ADDR would enter the vector between tenures, so
 * the event line is raised by start() and dropped at the completion in
 * the same CTLR2 store as the buffer line and the DMA requests
 * (`control2()`). A DMA block takes it down too, in either direction: the
 * channel's completion ends the block.
 *
 * The entry that clears ADDR loads the first two bytes itself. EVT8_1 is
 * "TxE=1, shift register empty, data register empty, write DR" and EVT8
 * follows it as the first byte moves into the shifter (figure 15-3), so
 * the data register and the shifter take two bytes in that one entry -
 * TxE polled for a bounded count of STAR1 reads, the buffer line raised
 * if it does not come - and a one- or two-byte write, or a register index
 * before a read, takes no TxE interrupt at all.
 *
 * The repeated START of a write-then-read is requested while the last
 * written byte is still going out, on the TxE that says it went into the
 * shifter: 15.9.1's START bit, in master mode, is "repeated start
 * generation", and set while a byte shifts it goes out as that byte ends.
 * It is not the chapter's own end of a write - figure 15-3 ends one at
 * EVT8_2, with SCL held low past the last acknowledge. No delivery on this
 * part depends on the order: the BTF order's one loss was measured with a
 * target polled by the core that also serves the host, a target on its own
 * vector or on another board keeping the byte (docs/ch32vx03/i2c.md), and the
 * CH32V006's polled twi_peer took every written byte in this order, one to
 * four before a read, at both speeds, pump and engines (measured,
 * docs/ch32x035/i2c.md). It saves the BTF entry. The price is in the
 * error path: the START is requested before the last byte's acknowledge
 * is known, so the phase between the request and SB is its own
 * (`restart`) and a NACK in it is the byte's - i2c_nack_data. The
 * repeated START is not withdrawn: the controller generates it after the
 * refused byte all the same, and a CTLR1 store that clears START and sets
 * STOP races that generation (lost at 400 kHz on the CH32V006 and with
 * the core at 8 MHz on the CH32V203, the bus left held). So the refusal
 * lets the Sr out and closes the tenure from its SB with the one sequence
 * EVT5 allows: the address with the WRITE bit and STOP requested behind
 * it - a void write, Sr A P on the wire - its ADDR cleared or its own
 * NACK taken before the tenure reports i2c_nack_data.
 *
 * There is no rise-time register. Table 15-1 ends at CKCFGR (0x1C) and so
 * does the chapter's prose: the SCL timing is CTLR2.FREQ and CKCFGR (CCR
 * under F/S and DUTY), and FREQ "must be set between 000100b and
 * 111100b", 4 to 60 MHz (15.9.2). HCLK runs to 48 MHz on this series and
 * every bus runs at HCLK, so the window's ceiling is never reached and
 * its floor is: an HCLK under 4 MHz - 3 MHz and below on the HPRE ladder -
 * has no legal timing and init() refuses it. The CCR arithmetic is the
 * F1's, stated by WCH's own I2C_Init (the register description gives
 * none): standard mode divides by 2 x CCR, fast mode by 3 x CCR at DUTY 2
 * and 25 x CCR at DUTY 16/9 - rounded up here so a bus never runs faster
 * than asked, where the vendor's library rounds down.
 *
 * The DMA requests are channels 6 (transmit) and 7 (receive), figure 9-1
 * (ch32x035/dma_engine.hpp's table): the channel is the request, so an
 * engine slot on any other channel is refused at compile time. Channel 6
 * is also USART2's receive request and channel 7 its transmit - an OR of
 * the two peripherals' requests on each, so an image gives those two
 * channels to one block or the other, the compiler refusing both
 * (ch32x035/dma_engine.hpp, one owner a channel).
 *
 * Which mechanism moves a request's data is the program's to name, per
 * request (Request::engine, util/i2c_bus.hpp's I2cEngine): `interrupt`,
 * the default, moves every byte from the event vector - the first two of
 * a write in the entry that clears ADDR (below) - and touches no channel;
 * `dma` puts every data half on the engines at any length, the bytes
 * written on the transmit block and the bytes read on the receive block,
 * and asks for engines bound, or start() answers i2c_rejected with nothing
 * on the wire. The address, the repeated START and the end stay the event
 * vector's either way. No half is beyond the engines on this block: the
 * chapter sets no length on DMAEN's requests (15.9.2), a read of three
 * bytes or more has CTLR2.LAST NACK the block's last byte, a read of two has
 * POS set with ACK and ACK cleared after ADDR's clear (15.9.1's note on POS),
 * and a read of one has its NACK prepared before the address and its STOP
 * set right after ADDR's clear (EVT6_1, figure 15-4), as the pump's have, the
 * channel moving the bytes alone.
 *
 * LAST's NACK follows the channel: it lands on the byte after the one the
 * channel moved next to last. A channel held off through the last byte's
 * acknowledge leaves that byte acknowledged, and the target clocks one more
 * out when the channel comes back; the reply is exact, and that byte is gone
 * from a target whose reads have an effect. So a read of three or more under
 * `dma` can lose one byte off the target when a block above the channel starts
 * while the second-last byte is on the wire and lasts past the last
 * (measured, docs/ch32x035/i2c.md). POS sets a read of two's NACK before any
 * byte moves, so that read cannot.
 *
 * Both DMA blocks run with the event line down: BTF is a level that stands
 * whenever a channel is behind a byte's end, with SCL held low, and the
 * channel's next move lets the wire go (15.6). The transmit block's completion interrupt hands
 * its half back to the event vector, DMAEN down and the event line up: a plain write then ends
 * on BTF, and a write before a read
 * requests its repeated START on the TxE of its last byte, the buffer line
 * raised for it - never together with DMAEN, since both answer the same
 * TxE (15.9.2) and the entry would race the channel for DATAR. The
 * receive block's completion ends a read. Which engine costs the core less at which length, and what a
 * working channel costs a program that would sleep (idle() does not sleep
 * while one works, qingke/platform.hpp), is docs/ch32x035/i2c.md's
 * guidance; nothing here reads it.
 *
 * A channel that never serves is answered by the arbiter's per-bus timeout and
 * its recover() alone, in both directions: no flag tells that channel from one
 * a block above it holds. With `timeout_ticks` 0 nothing answers the tenure:
 * the requester's reply never comes, the arbiter takes no other request and the
 * host holds SCL low.
 *
 * BUSY is the wire (15.9.7: "low level present in SDA or SCL"), still
 * updated with PE clear, and a tenure that ends without the peripheral
 * seeing its STOP can leave it standing over an idle wire - 15.9.1's own
 * case for SWRST, "when no stop condition is detected on the bus but the
 * busy bit is 1". `start()` takes the reset when BUSY has stood for the whole
 * of bus_free_us and no read in that time found either line low
 * (wait_bus_free()), and counts it (`unwedges()`), so a bus another controller
 * is clocking does not pass; a foreign clock whose high phase is longer than
 * the bound is taken for an idle wire (docs/ch32x035/i2c.md).
 *
 * A START into a held line is not refused by this die (measured,
 * docs/ch32x035/i2c.md): set by a peripheral that saw another device take
 * SDA, it raises SB some 40 us later at 100 kHz with the line still held, and
 * the address written behind it loses arbitration at its first one bit; set
 * by a block brought up over a line already held, it stays pending with BUSY
 * standing, and only the per-bus timeout answers. So start() sets none
 * there: BUSY standing over bus_free_us is judged by the lines
 * (wait_bus_free()) - moving, i2c_bus_busy; still with one low,
 * i2c_line_held - and with BUSY clear a line read low answers i2c_line_held,
 * each with nothing written (util/i2c_bus.hpp). And the client half raises STOPF on a STOP it was not addressed in, ACK
 * clear or set, which isr() and unstick() clear by EVT4.
 *
 * The pads are a column (afio.hpp, I2C1_RM[2:0]): six columns, PA10/PA11,
 * PA13/PA14, the USB pads PC16/PC17 in both orders and the debug port's
 * PC18/PC19 in both orders. A pad under I2C1's alternate function is open
 * drain by itself (8.2.8, table 8-5): this series has no open-drain GPIO
 * at all, and the pull-ups are the wire's. Three refusals come from the
 * package and the board. A column whose pads this part does not bond, or
 * whose pads share a package pin with another (the datasheet's notes 4 to
 * 7 forbid such a pad as an output - PC16 and PC17 on every package but
 * the QFN20), does not compile. A column on the debug port's pads is
 * refused by init() while the two-wire port is still the probe's, as the
 * USARTs' are. And a column on PC16/PC17 is refused while AFIO_CTLR's
 * USB_IOEN gives those pads to the USB transceiver (8.3.2.4). Which
 * column a part has outside the debug port is its own: the CH32X035R8,
 * C8 and the CH32X033F8 have PA10/PA11, the CH32X035F8 PC16/PC17 alone,
 * and the F7 and the two 28-pin parts none - their default column is the
 * debug port's (`i2c1_default_pins`). AFIO_CTLR's pull-up modes for PC16
 * and PC17 (8.3.2.4) do not act under the alternate function (measured):
 * the wire's resistors are the only pull-ups an I2C on those pads has. And
 * they cannot go to the supply: PC17 high at power-up selects WCH's boot
 * loader (the evaluation board's reference V1.3, section 5), so they hang
 * from a pad the program drives high once it runs (docs/ch32x035/i2c.md).
 *
 * What the register description names and the bits do not have. CTLR1
 * carries ENARP (bit 4) and its STOP bit is "set by hardware when a
 * timeout error is detected", ITERREN lists TIMEOUT and SMBAlert, and the
 * datasheet's feature list says "support SMBus/PMBus" - but CTLR1 has no
 * SMBUS or SMBTYPE bit (3:1 reserved) and STAR1 no TIMEOUT or SMBALERT
 * (15:13 reserved): the SMBus mode is declined, and ENARP is a verb of the
 * resource with no engine behind it (docs/ch32x035/vendor/README.md).
 *
 * The event pump is one function of its placement, the host's last
 * template parameter (util/placement.hpp): its vector calls the
 * placement's trampoline, the entry's whole path flattened into it - in
 * the flash by default, in SRAM under InRam, where an entry takes a
 * fraction of what it takes behind the flash's two wait states at 48 MHz
 * (RM 20.3.1). The wire does not move either way (SCL stretches while an
 * entry runs); the core's share of a tenure does, and so does the longest
 * handler the image's other hosts wait behind (docs/ch32x035/i2c.md).
 *
 * Not covered yet: 10-bit addressing on the host side (the resource has
 * the mode and the client matches such an address; EVT9 has no user -
 * i2c_bus.hpp's Request carries a 7-bit address on every stratum); PEC as
 * a tenure shape; a wake from a sleep on an address match, which this
 * stratum's power chapter does not offer.
 */

#pragma once

#include <stdint.h>

#include <optional>
#include <span>
#include <type_traits>

#include "ch32x035/afio.hpp"
#include "ch32x035/clock.hpp"
#include "ch32x035/delay.hpp"
#include "ch32x035/device.hpp"
#include "ch32x035/dma_engine.hpp"
#include "ch32x035/pfic.hpp"
#include "ch32x035/pin.hpp"
#include "kernel/borrowed.hpp"
#include "kernel/post.hpp"
#include "ch32x035/platform.hpp"
#include "util/clock.hpp"
#include "util/i2c_bus.hpp"
#include "util/placement.hpp"
#include "util/vector_need.hpp"

namespace brio {

// =============================================================================
// The registers (table 15-1): sixteen bits at a four-byte stride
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
    volatile uint16_t CKCFGR;   ///< 0x1c - the last register of the block
    uint16_t RESERVED7;
};

/// I2C1 on PB1 at 0x40005400 (table 15-1); the series has no second.
inline constexpr uint32_t i2c1_base = pb1_base + 0x5400;

constexpr uint32_t i2c_base_for(uint8_t n) { return n == 1 ? i2c1_base : 0; }

// CTLR1 (15.9.1)
inline constexpr uint16_t i2c_pe        = 1u << 0;
inline constexpr uint16_t i2c_enarp     = 1u << 4;
inline constexpr uint16_t i2c_enpec     = 1u << 5;
inline constexpr uint16_t i2c_engc      = 1u << 6;
inline constexpr uint16_t i2c_nostretch = 1u << 7;
inline constexpr uint16_t i2c_start     = 1u << 8;
inline constexpr uint16_t i2c_stop      = 1u << 9;
inline constexpr uint16_t i2c_ack       = 1u << 10;
inline constexpr uint16_t i2c_pos       = 1u << 11;
inline constexpr uint16_t i2c_pec       = 1u << 12;
inline constexpr uint16_t i2c_swrst     = 1u << 15;
/// The CTLR1 bits a PE clear takes down that are the PROGRAM'S SETTINGS
/// rather than one transfer's (15.9.1, which has ACK, PEC, POS and START
/// cleared by the hardware with PE): ACK alone, which decides whether the
/// next address match and the bytes received after it are answered.
/// START and PEC are requests of the transfer under way, and POS is the
/// two-byte receive's arrangement, written at each controller receive: a
/// PE cycle may drop those three. This register has no ALERT (bits 14:13
/// reserved). A PE cycle (I2c::pe_cycle()) puts ACK back as it found it.
inline constexpr uint16_t i2c_pe_settings = i2c_ack;
// CTLR2 (15.9.2)
inline constexpr uint16_t i2c_freq_mask = 0x3Fu;
inline constexpr uint16_t i2c_iterren   = 1u << 8;
inline constexpr uint16_t i2c_itevten   = 1u << 9;
inline constexpr uint16_t i2c_itbufen   = 1u << 10;
inline constexpr uint16_t i2c_dmaen     = 1u << 11;
inline constexpr uint16_t i2c_last      = 1u << 12;
// OADDR1 (15.9.3): 14:10 reserved - no "bit 14 kept at one" here.
inline constexpr uint16_t i2c_addmode   = 1u << 15;
// OADDR2 (15.9.4)
inline constexpr uint16_t i2c_endual    = 1u << 0;
// STAR1 (15.9.6)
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
/// The five errors STAR1 has - all of ITERREN's sources the register
/// description gives a bit (the header: no TIMEOUT, no SMBALERT).
inline constexpr uint16_t i2c_errors    = i2c_berr | i2c_arlo | i2c_af | i2c_ovr | i2c_pecerr;
// STAR2 (15.9.7)
inline constexpr uint16_t i2c_msl       = 1u << 0;
inline constexpr uint16_t i2c_busy      = 1u << 1;
inline constexpr uint16_t i2c_tra       = 1u << 2;
inline constexpr uint16_t i2c_gencall   = 1u << 4;
inline constexpr uint16_t i2c_dualf     = 1u << 7;
inline constexpr uint16_t i2c_pec_shift = 8;
// CKCFGR (15.9.8)
inline constexpr uint16_t i2c_ccr_mask  = 0x0FFFu;
inline constexpr uint16_t i2c_duty      = 1u << 14;
inline constexpr uint16_t i2c_fs        = 1u << 15;

// =============================================================================
// The vocabulary
// =============================================================================

/// The two speeds 15.1 names.
enum class I2cSpeed : uint8_t { standard_100k = 0, fast_400k = 1 };

inline constexpr uint8_t i2c_speed_count = 2;

constexpr uint32_t i2c_speed_hz(I2cSpeed s) {
    return s == I2cSpeed::fast_400k ? 400'000UL : 100'000UL;
}

/// Fast mode's two duty shapes (CKCFGR.DUTY): Tlow/Thigh = 2, or 16/9.
enum class I2cDuty : uint8_t { ratio_2 = 0, ratio_16_9 = 1 };

/// What CTLR2.FREQ and CKCFGR hold for one speed at one bus clock.
struct I2cTiming {
    uint8_t freq_mhz = 0;    ///< CTLR2.FREQ, the bus clock in whole MHz
    uint16_t ckcfgr = 0;     ///< CCR with F/S and DUTY
};

/// 15.9.2's window for FREQ: 000100b..111100b.
inline constexpr uint32_t i2c_min_hz = 4'000'000UL;
inline constexpr uint32_t i2c_max_hz = 60'000'000UL;

/**
 * The F1 arithmetic (the file header): standard mode SCL = pclk /
 * (2 x CCR), fast mode pclk / (3 x CCR) at DUTY 2 and pclk / (25 x CCR)
 * at DUTY 16/9. CCR is rounded up - a bus at most as fast as asked - with
 * the floors WCH's I2C_Init keeps (4 in standard mode, 1 in fast). FREQ is
 * the clock's whole megahertz, truncated as that function truncates it.
 * Nullopt outside FREQ's window, or when CCR would not fit its twelve
 * bits.
 */
constexpr std::optional<I2cTiming> i2c_timing_for(uint32_t pclk, I2cSpeed speed,
                                                  I2cDuty duty = I2cDuty::ratio_2) {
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
    return I2cTiming{static_cast<uint8_t>(pclk / 1'000'000UL),
                     static_cast<uint16_t>(bits | static_cast<uint16_t>(ccr))};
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

/// Which pads carry the two lines, and the remap code that puts the
/// peripheral on them (afio.hpp's I2C1 columns): init() writes the code.
struct I2cPins {
    Pad scl{};
    Pad sda{};
    uint8_t remap = 0;
};

/// The pins of column `code`.
constexpr I2cPins i2c1_pins_for(uint8_t code) {
    const I2cPadSet p = afio_i2c1_pads(code);
    return I2cPins{.scl = p.scl, .sda = p.sda, .remap = code};
}

/**
 * Is that column a bus on this part? Both lines named and distinct, the
 * code one of the field's, and both pads ones the package brings out
 * alone on their pins - a pad that shares its package pin with another is
 * forbidden as an output by the datasheet (notes 4 to 7), and an I2C pad
 * is an alternate output.
 */
constexpr bool i2c_pins_valid(const I2cPins& p) {
    return p.scl.valid() && p.sda.valid() && !(p.scl == p.sda) && p.remap < afio_i2c1_codes &&
           afio_i2c1_pads(p.remap).scl == p.scl && afio_i2c1_pads(p.remap).sda == p.sda &&
           pad_can_drive(p.scl) && pad_can_drive(p.sda);
}

/// Does the column put a line on the debug port's pads (device.hpp)?
constexpr bool i2c_pins_on_debug_port(const I2cPins& p) {
    const Pad dio{debug_swdio_port, debug_swdio_pin};
    const Pad clk{debug_swclk_port, debug_swclk_pin};
    return p.scl == dio || p.scl == clk || p.sda == dio || p.sda == clk;
}

/// Does the column use the USB pads PC16/PC17 (AFIO_CTLR's USB_IOEN)?
constexpr bool i2c_pins_on_usb_pads(const I2cPins& p) {
    const auto usb = [](Pad x) { return x.port == 'C' && (x.pin == 16u || x.pin == 17u); };
    return usb(p.scl) || usb(p.sda);
}

/// The lowest code that is a bus on this part off the debug port, or -
/// on a part with none - the lowest that is a bus at all (the debug
/// port's, which init() refuses while the probe owns it); 0 when there is
/// no column at all, which no part of the series is.
constexpr uint8_t i2c1_first_column() {
    for (uint8_t c = 0; c < afio_i2c1_codes; ++c) {
        if (i2c_pins_valid(i2c1_pins_for(c)) && !i2c_pins_on_debug_port(i2c1_pins_for(c))) {
            return c;
        }
    }
    for (uint8_t c = 0; c < afio_i2c1_codes; ++c) {
        if (i2c_pins_valid(i2c1_pins_for(c))) {
            return c;
        }
    }
    return 0;
}

/// The default for `I2cHost<1>` and `I2cClient<1>`: the part's first
/// column (the file header) - PC16/PC17 on the CH32X035F8.
inline constexpr I2cPins i2c1_default_pins = i2c1_pins_for(i2c1_first_column());

/// A target's addresses (15.4): one 7- or 10-bit own address, an
/// optional second 7-bit one (ENDUAL), the general call.
struct I2cAddressConfig {
    uint16_t own = 0;                  ///< 7 bits, or 10 with ten_bit
    bool ten_bit = false;
    std::optional<uint8_t> second{};   ///< OADDR2: a second 7-bit address
    bool general_call = false;
};

constexpr bool i2c_address_config_valid(const I2cAddressConfig& a) {
    if (a.ten_bit) {
        return a.own <= 0x3FFu && !a.second;   // ENDUAL is a 7-bit arrangement (15.4)
    }
    return a.own <= 0x7Fu && (!a.second || *a.second <= 0x7Fu);
}

// =============================================================================
// The resource
// =============================================================================

/**
 * I2c<n>: the register block and its verbs. Every verb is one of the
 * chapter's sequences or one bit; the phases are the engine's.
 *
 *   using Bus = brio::I2c<1>;
 *   Bus::bus_clock(true);
 *   Bus::reset();
 *   Bus::timing(*brio::i2c_timing_for(48'000'000, brio::I2cSpeed::fast_400k));
 *   Bus::enable();
 */
template <uint8_t n>
struct I2c {
    static_assert(i2c_base_for(n) != 0, "brio I2c: this series has I2C1 alone (RM ch. 15)");

    I2c() = delete;

    static constexpr uint8_t number = n;
    /// Figure 9-1: the two channels this instance's requests reach.
    static constexpr uint8_t dma_tx_channel = dma_request_channel(DmaRequest::i2c1_tx);
    static constexpr uint8_t dma_rx_channel = dma_request_channel(DmaRequest::i2c1_rx);

    static I2cRegs& regs() { return *reinterpret_cast<I2cRegs*>(i2c_base_for(n)); }
    static constexpr Irq event_irq() { return Irq::i2c1_ev; }
    static constexpr Irq error_irq() { return Irq::i2c1_er; }
    static volatile void* data_address() { return &regs().DATAR; }

    /// The gate (RCC_APB1PCENR bit 21). Every bus runs at HCLK, so the
    /// gate is the instance's whole clock.
    static void bus_clock(bool on) {
        if (on) {
            Rcc::enable(Bus::pb1, rcc_pb1_i2c1);
        } else {
            Rcc::disable(Bus::pb1, rcc_pb1_i2c1);
        }
    }
    /// The RCC reset pulse (RCC_APB1PRSTR bit 21): every register back to
    /// its reset value, a raised DMA request withdrawn.
    static void reset() { (void)Rcc::reset(Bus::pb1, rcc_pb1_i2c1); }

    /// Put the column into AFIO's I2C1_RM. False, and nothing written, for
    /// a code this part has no pad of (afio.hpp).
    static bool remap(uint8_t code) { return Afio::remap(Remap::i2c1, code); }

    /// The timing, with PE clear on the way in: FREQ and CKCFGR are
    /// written with the peripheral disabled (15.3's order of steps).
    static void timing(I2cTiming t) {
        regs().CTLR1 = static_cast<uint16_t>(regs().CTLR1 & ~i2c_pe);
        regs().CTLR2 =
            static_cast<uint16_t>((regs().CTLR2 & ~i2c_freq_mask) | (t.freq_mhz & i2c_freq_mask));
        regs().CKCFGR = t.ckcfgr;
    }

    /**
     * Is the block there? The lot note's question (the file header), put
     * to the registers: the gate opened, the block reset, a CKCFGR value
     * no reset leaves written with PE clear and read back, and the block
     * reset again. True when the register held it.
     */
    static bool present() {
        bus_clock(true);
        reset();
        regs().CKCFGR = static_cast<uint16_t>(i2c_fs | 0x0A5u);
        const bool held = regs().CKCFGR == static_cast<uint16_t>(i2c_fs | 0x0A5u);
        reset();
        return held;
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

    /// Whether the instance's bus gate is open (a closed gate reads every
    /// register as zero).
    static bool bus_clock() { return Rcc::enabled(Bus::pb1, rcc_pb1_i2c1); }
    /// Whether the block holds a configured TARGET: an own address in
    /// OADDR1, a second one (OADDR2's ENDUAL) or the general call (CTLR1's
    /// ENGC). addresses() alone writes the three and the RCC reset clears
    /// them (15.9.1, 15.9.3, 15.9.4: reset value 0), so a block a
    /// controller configured from that reset reads all three as zero. The
    /// one fact I2cHost tells an I2cClient of the same instance apart by; a
    /// target given the own address 0x00 and nothing else is not told
    /// apart from a host.
    static bool holds_target() {
        return regs().OADDR1 != 0u || (regs().OADDR2 & i2c_endual) != 0u || (regs().CTLR1 & i2c_engc) != 0u;
    }

    static void enable() { regs().CTLR1 = static_cast<uint16_t>(regs().CTLR1 | i2c_pe); }
    static void disable() { regs().CTLR1 = static_cast<uint16_t>(regs().CTLR1 & ~i2c_pe); }
    static bool enabled() { return (regs().CTLR1 & i2c_pe) != 0u; }

    /// A PE CYCLE THAT KEEPS THE PROGRAM'S SETTINGS: PE cleared and set
    /// again, which resets TxE, RxNE, BTF and the flags (15.9.6's "or by
    /// hardware when PE is 0") while the addresses and the timing stay,
    /// and then ACK (i2c_pe_settings) written back as it stood before -
    /// with PE up, since 15.9.1 has the hardware clear it when PE is 0. The PE-low window -
    /// PE's read-modify-write down and its read-modify-write up - and the
    /// settings' read-modify-write after it, six accesses to the block, run
    /// with interrupts masked: a handler taken inside the window from main
    /// context would hold PE down for its own length, the target deaf
    /// meanwhile, and one taken between PE's rise and the write-back would
    /// run with PE up and ACK still down (15.9.1 has the hardware clear ACK
    /// with PE; not measured), the target refusing its address meanwhile.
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

    /// SWRST: the state machines and the flags back to reset - 15.9.1's
    /// verb for a bus that shows BUSY with no STOP in sight. Pulsed: set,
    /// then cleared.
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
    /// current one - the two-byte receive's arrangement (15.9.1).
    [[gnu::always_inline]] static void pos(bool on) { ctlr1(i2c_pos, on); }
    static void general_call(bool on) { ctlr1(i2c_engc, on); }
    static void no_stretch(bool on) { ctlr1(i2c_nostretch, on); }
    /// ENPEC: the CRC-8 over every byte of the tenure, address included
    /// (15.8).
    static void pec(bool on) { ctlr1(i2c_enpec, on); }
    /// PEC: the byte under way IS the checksum (transmit) or is compared
    /// against it (receive); hardware clears it at the transfer's end.
    static void pec_next(bool on) { ctlr1(i2c_pec, on); }
    /// ENARP, as the register description names it (the file header: no
    /// SMBus mode bit beside it).
    static void arp(bool on) { ctlr1(i2c_enarp, on); }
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
    /// The five error flags are write-zero-to-clear (RW0, 15.9.6).
    static void clear_errors(uint16_t mask) {
        regs().STAR1 = static_cast<uint16_t>(~(mask & i2c_errors));
    }

    // ---- interrupts ----------------------------------------------------------

    static void event_interrupt(bool on) { ctlr2(i2c_itevten, on); }
    /// ITBUFEN: TxE and RxNE reach the event vector too.
    static void buffer_interrupt(bool on) { ctlr2(i2c_itbufen, on); }
    static void error_interrupt(bool on) { ctlr2(i2c_iterren, on); }

    /// CTLR2 in one store: FREQ as the timing in force states it, and the
    /// three interrupt enables with DMAEN and LAST as `enables` names
    /// them. What an engine switches inside a tenure is several of these
    /// bits at once, and one read-modify-write each would be two bus
    /// accesses a bit where this is one store.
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

/// The column's refusals at run time, shared by the two init()s: a
/// column on the debug port's pads while the probe owns them, or on the
/// USB pads while the USB transceiver does (the file header). True when
/// the column may be taken.
template <I2cPins pins>
inline bool i2c_column_free() {
    if constexpr (i2c_pins_on_debug_port(pins)) {
        if (Afio::debug_port_enabled()) {
            return false;
        }
    }
    if constexpr (i2c_pins_on_usb_pads(pins)) {
        if (Afio::usb_pads_taken()) {
            return false;
        }
    }
    return true;
}

// =============================================================================
// The host engine
// =============================================================================

/// A DMA block the engines could not finish: the engine's own code, in
/// the range util/bus_master.hpp leaves to engines and above the four
/// engine codes i2c_bus.hpp holds (i2c_nack_addr, i2c_nack_data,
/// i2c_arb_lost, i2c_bus_error; i2c_ok, i2c_rejected and i2c_timeout
/// are the arbiter's).
inline constexpr uint8_t i2c_dma_fault = bus_engine_status + 4;

/**
 * I2cHost<n, pins, TxEngine, RxEngine, Placement>
 *
 * The host I2cBus (util/i2c_bus.hpp = BusMaster) drives. One Request
 * is one bus tenure: START, the address, tx_len bytes written, then - if
 * rx_len is not zero - a repeated START, the address again with the read
 * bit and rx_len bytes taken with the last one NACKed, then STOP. Both
 * spans empty is the probe: START, address, STOP - the ACK on the
 * address is the answer. Every outcome the wire can give comes back as
 * i2c_bus.hpp's codes through TransferDone{status()}.
 *
 *   using Bus = brio::I2cHost<1>;   // the part's first column
 *   using I2c = brio::I2cBus<Bus, P, 4, brio::BusPassThrough, brio::ticks_from_ms<P>(20)>;
 *   if (!Bus::init(clock)) {        // after the clock task
 *       // an HCLK under 4 MHz, a column the probe or USB owns, no I2C: no bus
 *   }
 *
 * I2cBus's arguments: the engine, the platform, how many requests may
 * wait their turn (the next is answered i2c_rejected), the completion
 * policy, and the per-bus timeout in kernel ticks - the one that answers
 * a tenure gone silent with i2c_timeout (util/bus_master.hpp), which must sit
 * above the longest tenure the program asks for (20 ms fits some 200 bytes
 * at 100 kHz, and the longest request, a write-then-read of 255 + 255 bytes,
 * is 46 ms of wire there). `clock` is the
 * clock task's tag object (ch32x035/clock.hpp). With the engines named,
 * dma1_channel6_handler and dma1_channel7_handler call dma_isr() too.
 *
 *   // In a handler of Sensor. The two buffers are static: they are lent until I2cDone.
 *   static uint8_t reg = 0x00;
 *   static uint8_t value[2];
 *   Bus::Request r{};
 *   r.addr = 0x48;
 *   r.tx = brio::lend<brio::Lease::reply>(&reg); r.tx_len = 1;
 *   r.rx = brio::lend<brio::Lease::reply>(value); r.rx_len = 2;   // write-then-read
 *   r.reply = brio::reply_to<Sensor, brio::I2cDone>();
 *   brio::post<I2c>(r);
 *
 *   // In Sensor's dispatch, the reply: value holds the two bytes only on i2c_ok.
 *   brio::match(e, [](const brio::I2cDone& done) {
 *       if (done.status != brio::i2c_ok) {
 *           // a code of util/i2c_bus.hpp: what the wire did instead
 *       }
 *   });
 *
 *   BRIO_CH32_VECTOR(i2c1_ev_handler) {
 *       if (Bus::isr()) { brio::post<I2c>(brio::TransferDone{Bus::status()}); }
 *   }
 *   BRIO_CH32_VECTOR(i2c1_er_handler) {
 *       if (Bus::error_isr()) { brio::post<I2c>(brio::TransferDone{Bus::status()}); }
 *   }
 *
 * `speed` names a row of the timing table init() solves for the bus
 * clock; a speed the clock cannot produce, and an address outside
 * 0x08..0x77 (util/i2c_bus.hpp), are answered i2c_rejected inside
 * start(), no byte moved, and a STOP still standing at the end of
 * stop_drain_us i2c_timeout there: the two synchronous completions of this
 * engine, and the arbiter replies with status() for each.
 *
 * The engine slots: `DmaTxEngine<6>` and `DmaRxEngine<7>`, both or
 * neither (the file header says what each carries), and dma_isr() bound
 * to both channels' vectors.
 *
 * Neither launch can refuse. Each engine refuses only an empty run, one past
 * 65535 elements or one off its beat, none of which a half of 1 to 255 bytes
 * is. The host's own engines take no run-time claim: the channels are this
 * host's alone, checked when the program is compiled (arm()'s owner), and it
 * runs one tenure at a time, so busy() of the transmit engine stays false
 * across its blocks.
 */
template <uint8_t n, I2cPins pins = i2c1_default_pins, typename TxEngine = NoDmaEngine,
          typename RxEngine = NoDmaEngine, typename Placement = InFlash>
class I2cHost {
    using S = I2c<n>;
    /// The requests the engines serve, the owners they claim their channels
    /// for (dma_engine.hpp's file header).
    using TxOwner = DmaOwner<DmaPeriph::i2c, n, DmaSignal::tx>;
    using RxOwner = DmaOwner<DmaPeriph::i2c, n, DmaSignal::rx>;

    static_assert(HotPlacement<Placement, Ch32x035Platform<>>,
                  "brio I2cHost: the placement is util/placement.hpp's InFlash (the default) or InRam");

    static_assert(sizeof(TxEngine) > 0 && sizeof(RxEngine) > 0,
                  "the engine slots must name a complete type: a DmaTxEngine / "
                  "DmaRxEngine from ch32x035/dma.hpp, or NoDmaEngine (the default)");
    static_assert(TxEngine::present == RxEngine::present,
                  "brio I2cHost: name both DMA engines or neither - a write-then-read "
                  "tenure needs both directions inside one tenure");
    static_assert(dma_engines_distinct<TxEngine, RxEngine>(),
                  "brio I2cHost: the two engines must ride two different DMA channels");
    static_assert(dma_engine_channel<TxEngine>() == 0u ||
                      (dma_engine_channel<TxEngine>() == S::dma_tx_channel &&
                       dma_engine_channel<RxEngine>() == S::dma_rx_channel),
                  "brio I2cHost: on this series the channel IS the request (RM figure 9-1) - "
                  "I2C1 transmits on DMA channel 6 and receives on channel 7");
    static_assert(i2c_pins_valid(pins),
                  "brio I2cHost: these I2C pads are not a bus on this part - SCL and SDA must "
                  "be one column of I2C1_RM (afio.hpp), both bonded by this package and "
                  "neither sharing its pin with another pad (parts/<part>.hpp)");

    using SclPin = Pin<pins.scl.port, pins.scl.pin>;
    using SdaPin = Pin<pins.sda.port, pins.sda.pin>;

public:
    I2cHost() = delete;

    using Resource = S;
    /// What a wire shared with another host asks of the arbiter
    /// (util/i2c_bus.hpp's OnSharedWire): a timeout. CTLR1.START set while
    /// the block is not yet the bus's host generates the START "when the
    /// bus is free" (RM 15.9.1), so a foreign START taken between start()'s
    /// read of BUSY and CTLR1.START leaves the request behind a tenure: it
    /// goes out after that tenure's STOP, and where none comes only the
    /// arbiter's timeout answers it (docs/design/i2c-bus.md, "A wire that
    /// is not free").
    static constexpr bool shared_wire_needs_timeout = true;
    static constexpr I2cPins pin_pads = pins;
    /// Are DMA engines bound (both slots name one)? A Request naming
    /// `I2cEngine::dma` on a host where this is false is answered
    /// i2c_rejected by start(); a program that depends on the engines may
    /// static_assert it instead.
    static constexpr bool has_dma = TxEngine::present;

    struct Request {
        /// The 7-bit client address, unshifted: 0x08 to 0x77
        /// (util/i2c_bus.hpp, i2c_address_in_range), any other
        /// answered i2c_rejected by start() with nothing on the wire.
        uint8_t addr;
        /// Bytes written after START, lent until the reply lands (may be
        /// null if tx_len == 0).
        Borrowed<const uint8_t, Lease::reply> tx;
        uint8_t tx_len;
        /// Where the bytes read after the (repeated) START+R land; lent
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

    /**
     * Bring the instance up as a bus host: a setup verb, main(), after the
     * clock task and before interrupts are enabled globally. `clock` is
     * the app's Clock tag, the one truth of the bus clock (HCLK: every bus
     * runs at it on this series; the timing is computed from the rate the
     * type claims, nothing is read from the hardware). `duty` is fast
     * mode's shape. Both speeds are solved here and at commit(); one the
     * clock cannot produce is marked unreachable (speed_ok()) and a
     * Request naming it is answered i2c_rejected. The pads are handed to
     * the peripheral here and the two PFIC lines enabled; the vectors are
     * the program's to bind.
     *
     * False, and the pads untouched, when not even standard_100k is legal
     * - every HCLK under 4 MHz (15.9.2) -, when the column is refused at
     * run time (the debug port's pads with the probe on them, the USB pads
     * under USB_IOEN), or when the block does not hold what was written
     * into it (the lot note, the file header).
     */
    template <typename Clock>
    static bool init(Clock clock, I2cDuty duty = I2cDuty::ratio_2) {
        static_assert(clock_follows<Clock, I2cHost>(),
                      "this I2cHost is initialized with a DynamicClock that does not "
                      "list it among its Users: its timing table would go stale on a "
                      "clock change");
        if (!i2c_column_free<pins>()) {
            return false;
        }
        wait_ = &delay_bound<Clock>;   // unstick()'s half bits, on this clock's own record
        Pfic::disable(S::event_irq());
        Pfic::disable(S::error_irq());
        duty_ = duty;
        S::bus_clock(true);
        S::reset();
        retime(clock_hz(clock));
        if (!valid_[0]) {
            S::bus_clock(false);
            return false;
        }
        applied_ = I2cSpeed::standard_100k;
        S::timing(table_[0]);
        if (S::regs().CKCFGR != table_[0].ckcfgr) {
            S::bus_clock(false);   // no block behind the address: the lot note
            return false;
        }
        (void)S::remap(pins.remap);
        S::enable();
        S::ack(false);
        if constexpr (has_dma) {
            // Both at high (DmaPriority's rule): the host does not overrun.
            // A byte its receive channel has not taken leaves RxNE up and
            // the next one in the shifter, BTF, and SCL held low until DATAR
            // is read, and a byte not given leaves SCL low the same way, so a
            // starved channel stretches the bus and loses nothing of the
            // request (15.6). Both interrupt on completion and on error: the
            // transmit block's completion hands a write half back to the
            // event vector (the file header), the receive block's ends a read.
            [[maybe_unused]] static constexpr NeedsVector<static_cast<uint32_t>(TxEngine::irq_line)>
                vector_need_tx{};   // util/vector_need.hpp
            TxEngine::template arm<TxOwner>(S::data_address(), DmaPriority::high);
            [[maybe_unused]] static constexpr NeedsVector<static_cast<uint32_t>(RxEngine::irq_line)>
                vector_need_rx{};   // util/vector_need.hpp
            RxEngine::template arm<RxOwner>(S::data_address(), DmaPriority::high);
        }
        // The pads go to the peripheral only now, open drain by themselves
        // (8.2.8): the wire's pull-ups own the idle level.
        SclPin::function();
        SdaPin::function();
        t_.status = i2c_ok;
        t_.phase = Phase::idle;
        // The error vector on, the event vector OFF until a tenure starts.
        S::control2(t_.freq, idle_enables);
        [[maybe_unused]] static constexpr NeedsVector<static_cast<uint32_t>(S::event_irq())>
            vector_need_event{};   // util/vector_need.hpp
        Pfic::enable(S::event_irq());
        [[maybe_unused]] static constexpr NeedsVector<static_cast<uint32_t>(S::error_irq())>
            vector_need_error{};   // util/vector_need.hpp
        Pfic::enable(S::error_irq());
        return true;
    }

    /// The bus clock changed (a DynamicClock's commit): both rows solved
    /// again and the applied one rewritten. The bus must be idle.
    /// The ClockUser trio (util/clock.hpp): serves() is true for every
    /// rate (a speed the new rate cannot make is refused per request
    /// afterwards); prepare() answers busy while a transfer is in flight
    /// on an engine and ready otherwise, never waiting, so a commit() that
    /// follows a ready prepare() finds the bus idle; commit() is the body
    /// below, after the switch, and fail_over() the forced commit after a
    /// crystal's failure, which ends a transfer it finds. A host that does
    /// not hold the block (holds_block(): never brought up, released, or
    /// the instance an I2cClient's) is not running: prepare() answers
    /// ready, and commit() and fail_over() touch neither the block nor a
    /// figure.
    static constexpr bool serves(uint32_t) { return true; }
    static ClockReady prepare(uint32_t) {
        if (!holds_block()) {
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
    /// context; recover()'s own bounded waits.
    static bool fail_over(uint32_t hz) {
        if (!holds_block()) {
            return true;   // not running: nothing to cut, nothing to follow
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
                t_.phase = Phase::idle;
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
    static void commit(uint32_t hz) {
        if (holds_block()) {
            retime(hz);
        }
    }
private:
    /// commit()'s body, which init() runs as it is - the rate a constant
    /// there, so the solver folds (docs/design/clock.md, "One solver,
    /// three callers") - and commit() behind its test.
    [[gnu::always_inline]] static void retime(uint32_t hz) {
        pclk_hz_ = hz;
        for (uint8_t i = 0; i < i2c_speed_count; ++i) {
            const auto t = i2c_timing_for(hz, static_cast<I2cSpeed>(i), duty_);
            valid_[i] = t.has_value();
            // A speed with no row at this rate keeps the row it had - the
            // registers' own, for the applied one - and FREQ's copy with
            // it (FREQ is HCLK's, the same on both rows): recover(), the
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

    static bool speed_ok(I2cSpeed s) { return valid_[static_cast<uint8_t>(s)]; }
    static I2cTiming timing_of(I2cSpeed s) { return table_[static_cast<uint8_t>(s)]; }
    static uint32_t scl_hz(I2cSpeed s) {
        return i2c_scl_hz(pclk_hz_, table_[static_cast<uint8_t>(s)]);
    }
    static uint32_t reference_hz() { return pclk_hz_; }

    // ---- the transfer -------------------------------------------------------

    /// Begin a tenure (I2cBus calls it from main context). False whenever
    /// the wire moves: the tenure completes on the event vector and a
    /// TransferDone{status()} follows. True when it answers the request
    /// itself, nothing of it on the wire, through status(): a speed the clock
    /// cannot produce, an address outside 0x08..0x77 (i2c_address_in_range),
    /// or `I2cEngine::dma` on a host with no engines bound, i2c_rejected; the
    /// last tenure's STOP still standing after stop_drain_us, i2c_timeout; a
    /// bus not free for a START, i2c_bus_busy or i2c_line_held
    /// (wait_bus_free(), and both pads read high with BUSY clear) - the
    /// I2cHost contract (docs/design/i2c-bus.md). It waits, bounded: up to
    /// stop_drain_us for that STOP, then up to bus_free_us for BUSY, and it
    /// masks nothing.
    static bool start(const Request& r) {
        if (!speed_ok(r.speed) || !i2c_address_in_range(r.addr) ||
            (!has_dma && r.engine == I2cEngine::dma)) {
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
        if constexpr (has_dma) {
            t_.dma = r.engine == I2cEngine::dma;   // read only where engines are bound
        }
        t_.status = i2c_ok;
        t_.phase = (r.tx_len == 0u && r.rx_len != 0u) ? Phase::start_rx : Phase::start_tx;
        // The last tenure's STOP may still be on its way out: STOP stands in
        // CTLR1 until the condition is on the wire ("cleared by hardware
        // when a Stop condition is detected", 15.9.1) - about a bit after
        // the completion edge (measured) - and a client that stretches the
        // clock after the last acknowledge holds it there.
        // No CTLR1 write may land while it stands - the F1 lineage's rule,
        // kept though a read-modify-write under it left no trace on this die
        // (measured, docs/ch32x035/i2c.md): the wait costs a bit - and no
        // flag marks a host's own STOP leaving (STOPF is the client half's),
        // so it is waited for here, before anything writes CTLR1, a speed
        // change's PE cycle included, bounded in time (stop_drain_us). A clock held past the
        // bound answers this request here, with nothing written: the arbiter is
        // free for the next one, with or without a per-bus timeout, and the
        // STOP, still requested, goes out when the client lets go.
        if (!wait_for_us([] { return !S::stopping(); }, stop_drain_us)) {
            t_.status = i2c_timeout;
            t_.phase = Phase::idle;
            return true;
        }
        // STAR1 is read before STAR2 and the CTLR1 store below: a STOPF or
        // an ADDR the client half raised while the event vector was off is
        // cleared by those accesses - the chapter's own sequences - instead
        // of entering the vector under the START. BUSY clears a moment
        // after our STOP is seen; a bus still busy after bus_free_us is
        // someone else's, a held line's, or the peripheral's own stuck bit
        // (wait_bus_free()) - and a START set into it goes out at the block's
        // own pace or stays pending (the file header), so none is set there.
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
        // one store. Then ACK and POS down and START up: one read-modify-
        // write.
        S::control2(t_.freq, idle_enables | i2c_itevten);
        I2cRegs& reg = S::regs();
        reg.CTLR1 = static_cast<uint16_t>((reg.CTLR1 & ~(i2c_ack | i2c_pos)) | i2c_start);
        return false;
    }

    /// How many times start() has reset a BUSY standing over an idle wire
    /// (wait_bus_free()) - a count, not a promise, and what a suite prints to
    /// say whether the case is real on this silicon.
    static uint16_t unwedges() { return unwedged_; }

    /// Both lines read high at their pads (INDR, whoever drives them): one
    /// load when the two share a port. start() asks it before a START;
    /// a program may ask it from any context.
    static bool lines_high() { return line_bits() == line_bits_high; }

    /// The engine's completion status, for the TransferDone payload: read
    /// in the vector right after isr() or error_isr() answered true, or
    /// after a synchronous start().
    static uint8_t status() { return t_.status; }

    /// Is a tenure in flight? The engine's phase, not the wire's - what a
    /// sleep site asks.
    static bool busy() { return t_.phase != Phase::idle; }

    /// The event vector's body - call from i2c1_ev's handler, from nowhere else. Returns true
    /// when the tenure just completed: the edge the app's glue posts
    /// TransferDone on. The vector calls the placement's trampoline (the
    /// file header). An address phase that finds no ADDR leaves the
    /// switch for unserved(), which ends the tenure when ADD10, SB or BTF
    /// stands there instead - a level that phase could otherwise re-enter
    /// on for ever.
    [[gnu::always_inline]] static bool isr() {
        return Hot<Placement>::run([] { return event_entry(); });
    }

private:
    /// The block is this host's: its bus gate open (init() opens it,
    /// release() closes it) and no target configured in it
    /// (I2c<n>::holds_target()). Every bit a controller sets - PE, FREQ,
    /// CKCFGR, ACK, the interrupt enables - a target sets too, so the host
    /// is told by what it leaves at the reset value of zero: init() starts
    /// from the RCC's reset line and writes none of the three own-address
    /// fields. A program that makes a host's block addressable by hand
    /// through the resource is taken for a target and not re-timed.
    static bool holds_block() { return S::bus_clock() && !S::holds_target(); }

    /// The event entry's path, written once: isr() runs it through the
    /// host's placement.
    [[gnu::always_inline]] static bool event_entry() {
        const uint16_t s1 = S::status1();
        // STOPF is the client half's flag - a STOP seen after a START this
        // host did not issue: another master's, or the one unstick() makes
        // by hand. Its sequence (EVT4) ends in a CTLR1 write, which must not
        // land while START or STOP stands, so it waits for them to leave.
        if ((s1 & i2c_stopf) != 0u && !S::starting() && !S::stopping()) {
            S::clear_stopf();
        }
        switch (t_.phase) {
            case Phase::idle:
                // Nothing in flight: an ADDR here is the client half's too,
                // and its sequence (STAR1 read above, then STAR2) writes
                // nothing.
                if ((s1 & i2c_addr) != 0u) {
                    (void)S::status2();
                }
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
                if constexpr (has_dma) {
                    // The write half on the transmit engine, the channel
                    // started before DMAEN raises its request, ADDR not yet
                    // cleared and SCL still held; the event vector down in the
                    // same store, for dma_isr() to raise at the block's end
                    // (the file header). The launch cannot refuse.
                    if (t_.dma) {
                        (void)TxEngine::launch(std::span<const uint8_t>(t_.tx, t_.tx_left));
                        S::control2(t_.freq, idle_enables | i2c_dmaen);
                        (void)S::status2();
                        t_.phase = Phase::tx_dma;
                        return false;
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

public:
    /// The error vector's body - call from i2c1_er's handler, from nowhere else. Every error
    /// ends the tenure with its i2c_bus.hpp code; a NACK is on the address
    /// or on a byte by the phase it landed in. True when the tenure just
    /// completed.
    [[gnu::always_inline]] static bool error_isr() {
        const uint16_t s1 = S::status1();
        const uint16_t errs = s1 & i2c_errors;
        if (errs == 0u) {
            return false;
        }
        S::clear_errors(errs);
        if (t_.phase == Phase::idle) {
            return false;
        }
        uint8_t st = i2c_bus_error;
        if ((errs & i2c_af) != 0u && t_.phase == Phase::restart) {
            // The last written byte refused, its repeated START already
            // requested (request_restart()): the NACK is the byte's, and the
            // Sr the controller generates anyway is waited for - its SB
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
            S::stop();   // 15.5.2: in master mode the software generates the STOP
        } else if ((errs & i2c_arlo) != 0u) {
            st = i2c_arb_lost;   // 15.5.3: the hardware released the bus already
        } else {
            S::stop();   // BERR in master mode: 15.5.1 leaves the abort to the user code
        }
        if constexpr (has_dma) {
            put_engines_away();
        }
        return finish(st);
    }

    /// The DMA channels' interrupt body - call from BOTH channels'
    /// vectors. The transmit block completing raises the event vector and
    /// hands its half back to it (the file header); the receive block completing ends a
    /// read phase, STOP after it unless a one-byte read set it at ADDR. A
    /// transfer error ends the tenure with i2c_dma_fault. INTFR is read
    /// once for both. True when the tenure just completed. It masks nothing. It waits only when a write's completion finds BTF up:
    /// end_behind() polls in this vector, each poll bounded, some 180 us at 100 kHz from a live
    /// client, and no other interrupt enters meanwhile.
    [[gnu::always_inline]] static bool dma_isr() {
        if constexpr (has_dma) {
            const uint32_t intfr = RxEngine::block_flags();
            const uint8_t tx = TxEngine::service(intfr);
            const uint8_t rx = RxEngine::service(intfr);
            if (((tx & TxEngine::flag_error) | (rx & RxEngine::flag_error)) != 0u &&
                t_.phase != Phase::idle) {
                put_engines_away();
                S::stop();
                return finish(i2c_dma_fault);
            }
            if ((tx & TxEngine::flag_complete) != 0u && t_.phase == Phase::tx_dma) {
                // The last byte is in DATAR: DMAEN down and the event line up,
                // then the pump's end in one store - a plain write's BTF on the
                // event line, or, a read to follow, the TxE of the last byte on
                // the buffer line, where the repeated START is requested
                // (transmit_step()). BTF already up says nothing of that byte:
                // end_behind() takes it.
                (void)TxEngine::complete();
                t_.tx_left = 0;
                t_.phase = Phase::tx;
                if ((S::status1() & i2c_btf) != 0u) {
                    return end_behind();
                }
                S::control2(t_.freq, idle_enables | i2c_itevten |
                                         (t_.rx_len != 0u ? i2c_itbufen : uint16_t{0}));
            }
            if ((rx & RxEngine::flag_complete) != 0u && t_.phase == Phase::rx_dma) {
                // The block's last byte NACKed - by LAST, by POS for a pair,
                // or for a single byte by ACK cleared before the address, its STOP already
                // standing. The DMA requests go down with the vectors in
                // finish()'s store.
                if (t_.rx_len != 1u) {
                    S::stop();
                }
                return finish(i2c_ok);
            }
        }
        return false;
    }

    /**
     * The classic bus unstick: up to nine SCL pulses and a STOP, by hand,
     * with the pads reclaimed from the peripheral for the duration.
     * recover() fixes the peripheral, this fixes the wire. This series has
     * no open-drain GPIO (8.3.1.1), so a line is driven low as a push-pull
     * output over a clear output bit and released as a floating input - a
     * line is never driven high, so a client holding it low is never
     * fought. Returns the pulses it took a stuck client to release SDA
     * (0 = the wire was never stuck), i2c_unstick_clock_held when SCL read
     * low before a pulse or at a release (no STOP), or i2c_unstick_short (0xFF)
     * when nine pulses and a STOP left SDA low - a short, not a client
     * (util/i2c_bus.hpp) -, or i2c_unstick_untimed when a half bit could not
     * be timed. A healthy wire is left alone.
     *
     * THE HALF BIT IS delay_us(clock, 5) on the clock init() bound
     * (half_bit()): the wait that starts again when the rate moves under
     * it. A half bit it refuses - the STK not running, the rate not
     * settled - is answered and not spent as a pulse of no length: judged
     * before the pads move, i2c_unstick_untimed with nothing touched. None
     * is refused once the pulses began while the STK runs: a switch that begins under them
     * runs to its end before this context resumes, so the rate is
     * settled again, and five microseconds lie inside one tick at every rate
     * of this family. The answer is read all the same: were it a refusal, both
     * pads would be released and handed back, no STOP, the same answer.
     */
    static uint8_t unstick() {
        if (!wait_(half_bit_us, false)) {
            return i2c_unstick_untimed;   // judged before anything moves
        }
        Pfic::disable(S::event_irq());
        Pfic::disable(S::error_irq());
        (void)SclPin::input();
        (void)SdaPin::input();

        const uint8_t answer = unstick_wire();

        SclPin::function();
        SdaPin::function();
        S::clear_errors(i2c_errors);
        // The START and STOP made by hand are seen by the instance's own
        // client half, which may raise STOPF with nothing in flight; its
        // sequence clears it here (EVT4), START and STOP down.
        if (S::flag(i2c_stopf)) {
            S::clear_stopf();
        }
        [[maybe_unused]] static constexpr NeedsVector<static_cast<uint32_t>(S::event_irq())>
            vector_need_event{};   // util/vector_need.hpp
        Pfic::enable(S::event_irq());
        [[maybe_unused]] static constexpr NeedsVector<static_cast<uint32_t>(S::error_irq())>
            vector_need_error{};   // util/vector_need.hpp
        Pfic::enable(S::error_irq());
        return answer;
    }

    /// Put the engine back where start() is legal - the verb a timed I2cBus
    /// calls on a tenure that never answered: the engines put away, SWRST
    /// pulsed (the chapter's own verb for a controller stuck BUSY), the
    /// timing rewritten, PE back. The wire stays the application's
    /// (unstick()).
    static bool recover() {
        Pfic::disable(S::event_irq());
        Pfic::disable(S::error_irq());
        if constexpr (has_dma) {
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

    /**
     * The block given back: the engines' channels stopped, both vectors
     * off, PE cleared, the gate closed, the pads floating. No reset: the
     * next init() starts from the block's reset line, before it configures
     * and before it arms a channel (docs/design/dma.md, the release
     * contract). On this die a raised DMA request can outlive its
     * peripheral's DMA enable, its enable and a closed gate unless the
     * block is reset (measured on USART3 and on the timers,
     * docs/ch32x035/dma.md, "A released requester"); this block's own
     * request, raised under DMAEN by a read stalled over a dead channel,
     * measured not to outlive its gate (docs/ch32x035/i2c.md). Either way
     * the pulse at init() withdraws it. Main context. It first waits,
     * bounded by stop_drain_us as start() is, for the STOP the last tenure
     * requested to reach the wire: most tenures are reported complete before
     * their STOP is out, and pads given back in those microseconds let SDA
     * and SCL rise together, which is no STOP condition (docs/ch32x035/i2c.md, "A
     * tenure completes before its STOP is on the wire"). When the bound runs
     * out - a target holding SCL low that long - the block is disabled
     * anyway and that STOP never goes out; nothing reports it.
     */
    static void release() {
        (void)wait_for_us([] { return !S::stopping(); }, stop_drain_us);
        if constexpr (has_dma) {
            TxEngine::stop();
            RxEngine::stop();
        }
        Pfic::disable(S::event_irq());
        Pfic::disable(S::error_irq());
        S::disable();
        S::bus_clock(false);
        t_.phase = Phase::idle;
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
            return std::is_same_v<typename TxEngine::element, uint8_t> &&
                   std::is_same_v<typename RxEngine::element, uint8_t>;
        } else {
            return true;
        }
    }(), "brio I2cHost: the DMA engines must carry uint8_t elements - DATAR's data is a "
         "byte (15.9.5)");

    /// What CTLR2 holds between tenures besides FREQ: the error vector
    /// alone. A tenure adds the event vector, and inside it the buffer
    /// vector or the DMA requests (control2(), one store each time).
    static constexpr uint16_t idle_enables = i2c_iterren;

    /// How many STAR1 reads the entry that cleared ADDR spends waiting for
    /// TxE before it leaves the byte to the buffer vector. Enough on this
    /// die: a one- and a two-byte write take three entries and a register
    /// index before a read none of its own, both bytes loaded in the ADDR
    /// entry (measured, docs/ch32x035/i2c.md).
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
     * is entered by SB, ADDR, ADD10, STOPF and BTF (15.7, figure 15-7).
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
     * no ADDR comes here, below the event entry's switch and out of line.
     * Nothing of address_strays standing is an entry to ignore, as it
     * always was; anything of it ends the tenure: i2c_bus_error, the STOP
     * requested, and the event, buffer and DMA enables down in finish()'s
     * one CTLR2 store. No engine block is in flight in an address phase -
     * the transmit block starts at the write's ADDR and has ended before a
     * repeated START is requested, the receive block starts at the read's
     * ADDR - so there is nothing to put away.
     *
     * THE CASE IT EXISTS FOR IS ADD10. This machine has no addressing
     * mode of its own as a controller: the byte written at SB decides,
     * and one of the form 1111 0xx0 is sent as a 10-bit header - ADD10
     * where a 7-bit address raises ADDR, the controller waiting for the
     * second address byte (15.3) - which is a 7-bit address of 0x78 to
     * 0x7B. start() refuses those before the wire (i2c_address_in_range),
     * so this branch is the engine's own guarantee and not the contract:
     * whatever stands in the address phase, the vector ends the tenure
     * instead of spinning on it. The STOP goes out at once - "after the
     * current byte transfer or after the current Start condition is
     * sent" (15.9.1), and the header's transfer is over. ADD10 is cleared
     * by a STAR1 read followed by a DATAR write (15.9.6) - this entry's
     * first access, and a store made AFTER the STOP request, never
     * before it. On the CH32V303 and the STM32F446 the STOP alone left ADD10
     * standing and the next tenure's START never came out, and the store
     * behind the STOP cleared the flag with no byte on the wire (measured,
     * docs/ch32vx03/i2c.md). Not measured on this part: no suite reaches
     * this branch (docs/ch32x035/i2c.md lists it as not bench-verified). The
     * stored byte stays in DATAR, and the next tenure's address replaces it
     * at SB.
     *
     * Out of line and cold, it costs a tenure's path nothing: the call is
     * made only from an address-phase entry that found no ADDR, below the
     * switch.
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
    /// written byte is still in the shifter: the peripheral generates it at
    /// the end of that byte (15.9.1's START bit). The buffer vector goes
    /// down, the TxE that brought this here having no more to say.
    [[gnu::always_inline]] static void request_restart() {
        S::control2(t_.freq, idle_enables | i2c_itevten);
        t_.phase = Phase::restart;
        S::start();
    }

    /// EVT5 of the Sr behind a refused last byte: the address with the
    /// WRITE bit, which clears SB, and STOP requested behind it - "after
    /// the current byte transfer" (15.9.1) - so the wire carries a void
    /// write and the controller is left as a plain write leaves it. AF is
    /// cleared here too, for the case in which this vector saw it first.
    [[gnu::always_inline]] static bool close_refused() {
        S::clear_errors(i2c_af);
        S::data(static_cast<uint8_t>(t_.addr << 1));
        S::stop();
        t_.phase = Phase::closing;
        return false;
    }

    /// EVT8_1 and EVT8 in the entry that cleared ADDR (the file header):
    /// the data register and the shifter take the first two bytes, and a
    /// one-byte index before a read has its repeated START requested here.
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
    /// half to follow has its repeated START requested on the TxE that says
    /// the last byte went into the shifter, and a TxE served after its
    /// byte's end, with BTF up, takes the same act.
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
     * The transmit block's completion with BTF up. 15.3 clears BTF by a read of
     * STAR1 followed by a store into DATAR, and a channel's store has no read
     * before it: once the channel has fallen behind a byte's end BTF stays up
     * across the block's remaining bytes, whose stores do let SCL go (the
     * reasoning and its measurement in docs/ch32x035/i2c.md). The same flag comes
     * from this vector served after the last byte's end. So here BTF proves
     * nothing about the last byte, and on the event line it is a level that would
     * re-enter the vector until a START or a STOP clears it.
     *
     * The end is therefore waited for in this entry with the event line down,
     * about two bytes at most from a live client (180 us at 100 kHz, 45 at 400),
     * each wait bounded by wait_until(). TxE says the last byte is in the shifter,
     * and a STOP or a repeated START requested then goes out behind it (15.9.1). A
     * plain write waits for the STOP to leave CTLR1, which it does once on the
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

    /// The ACK/POS arrangement the read phase's length wants, set before
    /// the address goes out (15.3's receive procedures), in one CTLR1
    /// read-modify-write (START is down: SB is what brought us here). A read of
    /// two has POS on the pump and on the channel alike (15.9.1's note on POS).
    [[gnu::always_inline]] static void prime_receive() {
        uint16_t bits = t_.rx_len != 1u ? i2c_ack : uint16_t{0};
        if (t_.rx_len == 2u) {
            bits = static_cast<uint16_t>(bits | i2c_pos);
        }
        I2cRegs& reg = S::regs();
        reg.CTLR1 = static_cast<uint16_t>((reg.CTLR1 & ~(i2c_ack | i2c_pos)) | bits);
    }

    /// EVT6 on a read: the procedure by count. STAR1 was read by the entry,
    /// so STAR2 alone clears ADDR.
    [[gnu::always_inline]] static bool begin_receive() {
        if constexpr (has_dma) {
            if (dma_serves_rx()) {
                // LAST from three bytes: the block's last byte is NACKed; a
                // pair's NACK is POS with ACK cleared behind ADDR's clear; a
                // single byte's is ACK, cleared before the address
                // (prime_receive()), and its STOP follows ADDR's clear
                // (EVT6_1). The event vector goes down for the block:
                // dma_isr() ends the phase and the event vector has nothing
                // to serve in it - and over a channel that does not serve its
                // request RxNE and BTF would stand and re-enter it for ever,
                // the thread and the bus's timeout starved. The error vector
                // stays. The launch cannot refuse (the class comment).
                S::control2(t_.freq, idle_enables | i2c_dmaen |
                                         (t_.rx_len > 2u ? i2c_last : uint16_t{0}));
                (void)RxEngine::start(std::span<uint8_t>(t_.rx, t_.rx_len));
                (void)S::status2();
                if (t_.rx_len == 1u) {
                    S::stop();
                } else if (t_.rx_len == 2u) {
                    S::ack(false);   // the note on POS: right after ADDR's clear
                }
                t_.phase = Phase::rx_dma;
                return false;
            }
        }
        t_.phase = Phase::rx;
        if (t_.rx_len == 1u) {
            // EVT6_1: ACK is already clear (prime_receive): clear ADDR, then
            // STOP at once; the byte lands on RxNE.
            (void)S::status2();
            S::stop();
            S::control2(t_.freq, idle_enables | i2c_itevten | i2c_itbufen);
            return false;
        }
        if (t_.rx_len == 2u) {
            // POS and ACK were set: clear ADDR, then ACK off - the NACK lands
            // on the second byte; one BTF delivers both. POS stays up until
            // the next start() takes it down with ACK.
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
            // N-2 in DATAR, N-1 in the shifter: NACK the one to come, read
            // N-2, which lets N in.
            S::ack(false);
            *t_.rx++ = S::data();
            --t_.rx_left;
            return false;
        }
        // Two left: N-1 in DATAR, N in the shifter. N's RxNE is waited for,
        // at most wait_until()'s 100 000 polls; a bound that runs out ends the
        // tenure i2c_bus_error with N unread and the buffer's last byte left
        // as it was: no read of DATAR stands for a byte that did not come.
        S::stop();
        *t_.rx++ = S::data();
        if (!wait_until([] { return S::flag(i2c_rxne); })) {
            return finish(i2c_bus_error);
        }
        *t_.rx = S::data();
        return finish(i2c_ok);
    }

    /// Does the receive engine carry this tenure's read half? Under
    /// `I2cEngine::dma`, at any length (the file header).
    static bool dma_serves_rx() {
        if constexpr (has_dma) {
            return t_.dma;
        } else {
            return false;
        }
    }
    /// The block this tenure has in flight thrown away, and the
    /// controller's requests dropped: only the phase's own block, since an
    /// error behind a write's completion finds no block on the transmit
    /// engine and must count no fault. The binding stands: the next start()
    /// needs no arm().
    static void put_engines_away() {
        if constexpr (has_dma) {
            S::dma(false, false);
            if (t_.phase == Phase::tx_dma) {
                (void)TxEngine::abandon();
            } else if (t_.phase == Phase::rx_dma) {
                RxEngine::stop();
            }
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

    /// How long start() and release() wait for the last tenure's STOP to
    /// leave the wire. A STOP takes a bit period; what can hold it longer is a slow client
    /// stretching the clock after the last acknowledge while it digests a
    /// write, and five milliseconds - a fifth of SMBus's 25 ms clock-low
    /// limit - is the bound. What start() spends here is the kernel
    /// dispatch's time, which is why it is bounded at all.
    static constexpr uint16_t stop_drain_us = 5'000;

    /// How long start() then waits for BUSY to clear, and watches the lines
    /// while it does: our STOP seen by the bus takes a moment, a bit at 100 kHz,
    /// another controller's traffic takes longer. A hundred microseconds is
    /// twice SMBus's 50 us ceiling on a clock's high phase, so a clock within
    /// that ceiling shows a low line inside the bound.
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

    /// The time on the STK's counter (RM 7.5.5), which runs at HCLK from
    /// Ticker::init() on, in main and in a handler, masked or not: each poll
    /// adds what the counter's low half moved since the last, and where it
    /// restarted from zero what it counted since: at the compare that leaves
    /// out the few cycles between the last poll and the restart, and at a
    /// commit of the ticker, which zeroes the count
    /// anywhere in a period, it credits nothing that did not run. The bound may span many
    /// ticks. A gap of a whole period or more between two polls, a handler
    /// that long, is lost from the sum and the wait ends later, never
    /// earlier. THE BUDGET is what ends it where the counter does not move,
    /// before Ticker::init(): it allows the time asked at poll_min_cycles a
    /// poll, so it cannot run out first while the counter runs, and a program
    /// that calls start() before the ticker waits longer than asked, by the
    /// poll's real length over poll_min_cycles (docs/ch32x035/i2c.md has it measured). Out of
    /// line and cold, reached only on a bus not free, with every call of its
    /// poll inlined.
    template <typename Pred>
    [[gnu::noinline, gnu::cold, gnu::flatten]] static bool poll_for_us(Pred pred, uint16_t us) {
        const uint32_t cycles = us * core_rate_.cycles_per_us;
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
     * through the whole bound, and 15.9.1's own case at its end. SWRST "resets
     * the I2C module when no stop condition is detected on the bus but the
     * busy bit is 1", and the same row asks "Make sure the pins of the I2C bus
     * are released and the bus is idle before the reset". One read cannot say
     * that: both lines read high at some instant of a tenure another controller
     * is clocking, in SCL's high phase on a 1. So the reset is taken only when
     * BUSY stood for the whole of bus_free_us and no read in that time found
     * either line low. A low phase shorter than a poll can fall between two
     * reads; the bound spans many polls and a tenure many low phases
     * (docs/ch32x035/i2c.md measures the poll and what it can miss). SWRST takes
     * CTLR2 with it, so the whole configuration is written again. Cold, and it
     * writes nothing unless it resets.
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
            SclPin::output(false);
            const bool low = half_bit();
            (void)SclPin::input();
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
        // A START and a STOP with SCL standing high: SDA pulled low (every
        // client resets at the START) and released (the STOP).
        SdaPin::output(false);
        const bool timed = half_bit();
        const bool held = !SclPin::read();   // held under the STOP: no STOP was made
        (void)SdaPin::input();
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
        bool dma;             ///< the request named I2cEngine::dma (written where engines are bound)
        /// Written by the vectors and read by the thread: volatile, or a
        /// thread that polls a completion flag and then reads status() may
        /// be handed the value start() stored before the tenure (measured:
        /// a refused byte reported i2c_ok once start() was inlined into a
        /// polling caller).
        volatile uint8_t status;
        volatile Phase phase;
    };
    static inline Tenure t_{nullptr, nullptr, 0, 0, 0, 0, 0, false, i2c_ok, Phase::idle};
    // The configuration.
    static inline I2cSpeed applied_ = I2cSpeed::standard_100k;
    static inline I2cDuty duty_ = I2cDuty::ratio_2;
    static inline uint16_t unwedged_ = 0;
    static inline uint32_t pclk_hz_ = 0;
    static inline I2cTiming table_[i2c_speed_count]{};
    static inline bool valid_[i2c_speed_count]{};
    /// The core's rate at the last commit: poll_for_us()'s.
    static inline DelayRate core_rate_{};
    /// unstick()'s half-bit wait, bound by init() to its clock
    /// (qingke/delay.hpp's delay_bound); every wait refused until then.
    static inline DelayBound wait_ = &delay_unbound;
};

// =============================================================================
// The client task
// =============================================================================

/// What the client's ISR body reports: one thing per call, the app's glue
/// acts on it.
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
/// three enables down for a polled client, which is what an instrument
/// that must spend a commanded hold inside a tenure needs: the flags then
/// belong to the loop alone.
struct I2cClientOptions {
    bool no_stretch = false;
    bool interrupts = true;
};

/**
 * I2cClient<n, pins>
 *
 * The target side. The peripheral matches the own address(es), ACKs it,
 * raises ADDR and stretches SCL until the sequence that clears it runs
 * (15.4, EVT1); every byte then comes on RxNE or is asked for on TxE, with
 * the clock stretched while the flag stands unless NOSTRETCH (15.6). A
 * read tenure ends with the host's NACK (AF, on the error vector, EVT3_2);
 * a write tenure with STOPF (EVT4).
 *
 *   BRIO_CH32_VECTOR(i2c1_ev_handler) { act(Peer::service()); }
 *   BRIO_CH32_VECTOR(i2c1_er_handler) { act(Peer::error_service()); }
 */
template <uint8_t n, I2cPins pins = i2c1_default_pins>
class I2cClient {
    using S = I2c<n>;

    static_assert(i2c_pins_valid(pins),
                  "brio I2cClient: these I2C pads are not a bus on this part - SCL and SDA must "
                  "be one column of I2C1_RM (afio.hpp), both bonded by this package and "
                  "neither sharing its pin with another pad (parts/<part>.hpp)");

    using SclPin = Pin<pins.scl.port, pins.scl.pin>;
    using SdaPin = Pin<pins.sda.port, pins.sda.pin>;

public:
    I2cClient() = delete;

    using Resource = S;
    static constexpr I2cPins pin_pads = pins;

    /// Bring the instance up as a bus target. FREQ must still state the
    /// bus clock (the block's own timing comes from it even as a target),
    /// so 15.9.2's window applies here too. False under the host's three
    /// run-time refusals (the clock, the column, the block not there).
    template <typename Clock>
    static bool init(Clock clock, const I2cAddressConfig& addr,
                     const I2cClientOptions& opts = {}) {
        if (!i2c_column_free<pins>()) {
            return false;
        }
        Pfic::disable(S::event_irq());
        Pfic::disable(S::error_irq());
        S::bus_clock(true);
        S::reset();
        const auto t = i2c_timing_for(clock_hz(clock), I2cSpeed::standard_100k);
        if (!t) {
            S::bus_clock(false);
            return false;
        }
        S::timing(*t);
        if (S::regs().CKCFGR != t->ckcfgr || !S::addresses(addr)) {
            S::bus_clock(false);
            return false;
        }
        (void)S::remap(pins.remap);
        S::no_stretch(opts.no_stretch);
        S::enable();
        S::ack(true);   // answer the own address
        SclPin::function();
        SdaPin::function();
        S::event_interrupt(opts.interrupts);
        S::buffer_interrupt(opts.interrupts);
        S::error_interrupt(opts.interrupts);
        if (opts.interrupts) {
            Pfic::enable(S::event_irq());
            Pfic::enable(S::error_irq());
        }
        return true;
    }

    // ---- the protocol surface, polled -----------------------------------------

    /// An address match is pending (SCL held meanwhile, unless NOSTRETCH).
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
    /// (15.5.2: the hardware released the bus).
    static bool host_nacked() { return S::flag(i2c_af); }
    static void clear_nack() { S::clear_errors(i2c_af); }
    static bool overrun() { return S::flag(i2c_ovr); }
    static void clear_overrun() { S::clear_errors(i2c_ovr); }
    static uint16_t flags() { return S::status1(); }

    /**
     * Throw away a byte the host never took. A target transmitter is
     * asked for one byte more than the controller takes: DATAR empties
     * into the shifter and TxE rises again, so the byte standing in DATAR
     * when the closing NACK arrives is never clocked out and would be the
     * first byte of the next read tenure. The chapter has no verb that
     * discards it; a PE cycle does - PE clear resets TxE, RxNE, BTF and
     * the flags (15.9.6's "or by hardware when PE is 0") while the
     * addresses and the timing stay - and ACK, which PE clear clears too
     * (15.9.1), comes back AS IT WAS (I2c::pe_cycle()): a client told
     * acknowledge(false) stays deaf to its address after a flush until the
     * program says otherwise. True when there was a byte to drop;
     * false when DATAR was already empty (TxE standing). Asked at the
     * moment after the host's closing NACK, where the question is real.
     */
    static bool flush() {
        if (S::flag(i2c_txe)) {
            return false;
        }
        S::pe_cycle();
        return true;
    }

    // ---- the ISR bodies -----------------------------------------------------

    /// The event vector's body: one event per call, the flag consumed where
    /// the chapter's sequence consumes it (ADDR and STOPF here; RxNE by
    /// take(), TxE by give(), which the glue owes).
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

    /// The error vector's body: the host's NACK (the normal end of a read)
    /// or a real error, the flag cleared.
    [[gnu::always_inline]] static I2cClientEvent error_service() {
        const uint16_t s1 = S::status1();
        const uint16_t errs = s1 & i2c_errors;
        if (errs == 0u) {
            return I2cClientEvent::none;
        }
        S::clear_errors(errs);
        return (errs & i2c_af) != 0u ? I2cClientEvent::nacked : I2cClientEvent::error;
    }

    /// The direction of the tenure the last `addressed` opened: true = the
    /// host reads, this side transmits.
    static bool host_reads() { return host_reads_; }

    /// The block given back, the reset line before the gate. The client
    /// takes no DMA engine, so docs/design/dma.md's release contract does
    /// not reach it: the pulse leaves the block at its reset values for the
    /// instance's next user.
    static void release() {
        Pfic::disable(S::event_irq());
        Pfic::disable(S::error_irq());
        S::disable();
        S::reset();
        S::bus_clock(false);
        SclPin::release();
        SdaPin::release();
    }

private:
    static inline bool host_reads_ = false;
};

// =============================================================================
// The chapter's own arithmetic, pinned at compile time
// =============================================================================

// At 48 MHz: standard mode CCR = 240 (48e6 / 200e3), fast mode CCR = 40
// at DUTY 2 (48e6 / 1.2e6) and 5 at 16/9 (48e6 / 10e6 rounded up).
static_assert(i2c_timing_for(48'000'000UL, I2cSpeed::standard_100k)->ckcfgr == 240u);
static_assert(i2c_timing_for(48'000'000UL, I2cSpeed::standard_100k)->freq_mhz == 48u);
static_assert(i2c_timing_for(48'000'000UL, I2cSpeed::fast_400k)->ckcfgr == (i2c_fs | 40u));
static_assert(i2c_timing_for(48'000'000UL, I2cSpeed::fast_400k, I2cDuty::ratio_16_9)->ckcfgr ==
              (i2c_fs | i2c_duty | 5u));
static_assert(i2c_scl_hz(48'000'000UL, *i2c_timing_for(48'000'000UL, I2cSpeed::standard_100k)) ==
              100'000UL);
static_assert(i2c_scl_hz(48'000'000UL, *i2c_timing_for(48'000'000UL, I2cSpeed::fast_400k)) ==
              400'000UL);
// The reset HCLK, 8 MHz: CCR 40 and 7 (381 kHz, rounded up from 6.67).
static_assert(i2c_timing_for(8'000'000UL, I2cSpeed::standard_100k)->ckcfgr == 40u);
static_assert(i2c_timing_for(8'000'000UL, I2cSpeed::fast_400k)->ckcfgr == (i2c_fs | 7u));
// The window (15.9.2): 4 MHz is legal, 3 MHz - the HPRE ladder's next rung
// down - is not.
static_assert(i2c_timing_for(4'000'000UL, I2cSpeed::standard_100k)->ckcfgr == 20u);
static_assert(!i2c_timing_for(3'000'000UL, I2cSpeed::standard_100k).has_value());

// The six columns (8.3.2.1).
static_assert(i2c1_pins_for(2).scl == Pad{'C', 16} && i2c1_pins_for(2).sda == Pad{'C', 17});
static_assert(i2c1_pins_for(4).scl == Pad{'C', 17} && i2c1_pins_for(6).sda == Pad{'C', 16});
static_assert(i2c1_pins_for(3).scl == Pad{'C', 19} && i2c1_pins_for(7).scl == Pad{'C', 18});
static_assert(i2c_pins_on_debug_port(i2c1_pins_for(3)) && i2c_pins_on_debug_port(i2c1_pins_for(5)));
static_assert(!i2c_pins_on_debug_port(i2c1_pins_for(2)) && i2c_pins_on_usb_pads(i2c1_pins_for(4)));
static_assert(!i2c_pins_valid(I2cPins{.scl = {'C', 16}, .sda = {'C', 16}, .remap = 2}));
static_assert(!i2c_pins_valid(I2cPins{.scl = {'C', 17}, .sda = {'C', 16}, .remap = 2}));

static_assert(i2c_address_config_valid(I2cAddressConfig{.own = 0x48}));
static_assert(!i2c_address_config_valid(I2cAddressConfig{.own = 0x80}));
static_assert(!i2c_address_config_valid(
    I2cAddressConfig{.own = 0x123, .ten_bit = true, .second = 0x10}));
static_assert(i2c_address_config_valid(I2cAddressConfig{.own = 0x123, .ten_bit = true}));

} // namespace brio
