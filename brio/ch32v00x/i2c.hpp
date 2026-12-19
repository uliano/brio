/*
 * i2c.hpp
 *
 * The I2C of the CH32V00x (RM ch. 15; the CH32V003's ch. 13 is the same
 * block word for word): a program talks to I2C devices - a sensor, an
 * EEPROM, a converter - with the part as the bus host, or makes the part
 * a client another host addresses. One instance, host and client, 7- and
 * 10-bit addresses, dual addressing and the general call, two speeds,
 * clock stretching, PEC, two DMA requests: an event machine (SB, ADDR,
 * TxE, RxNE, BTF, STOPF and the five errors) over two vectors, one for
 * events and one for errors - the STM32F1's register description under
 * WCH's names. Three layers, the arrangement every brio I2C driver has:
 *
 *  - `I2c<n>` is the resource: the register block, its gate and reset,
 *    the clock arithmetic, the flags and the sequences that clear them,
 *    the control bits as verbs. It decides nothing.
 *  - `I2cHost<n, pins, TxEngine, RxEngine>` is the host util/
 *    i2c_bus.hpp's I2cBus drives. Its Request holds addr, tx and tx_len, rx
 *    and rx_len, reply, speed and engine: one bus tenure (one START to its
 *    STOP, the bus held for one request) that is a write, a read, a
 *    write-then-read with a repeated START, or the empty probe. The
 *    outcome vocabulary is i2c_bus.hpp's (a NACK, the receiver's refusal
 *    of a byte, on the address or on a byte; arbitration lost; a bus
 *    error).
 *  - `I2cClient<n, pins>` is the target side: a polled surface and two
 *    ISR bodies, deliberately thin, because a client is a protocol and
 *    which protocol is the application's; polled or on its vectors
 *    (`I2cClientOptions`), with `flush()` for the byte a target
 *    transmitter is asked beyond the host's closing NACK.
 *
 * The smallest use, a register read through the arbiter, an excerpt whose
 * setup docs/ch32v00x/i2c.md states at its opening:
 *
 *     using Bus = brio::I2cHost<1>;                          // PC2 SCL, PC1 SDA
 *     using I2c = brio::I2cBus<Bus, P, 4, brio::BusPassThrough, brio::ticks_from_ms<P>(20)>;
 *
 *     BRIO_CH32_VECTOR(i2c1_ev_handler) {
 *         if (Bus::isr()) { brio::post<I2c>(brio::TransferDone{Bus::status()}); }
 *     }
 *     BRIO_CH32_VECTOR(i2c1_er_handler) {
 *         if (Bus::error_isr()) { brio::post<I2c>(brio::TransferDone{Bus::status()}); }
 *     }
 *
 *     // In main(), after the clock task's init() and before the kernel runs:
 *     if (!Bus::init(clock)) {                               // both speeds solved at 48 MHz
 *         // a clock under 8 MHz: no speed is legal, no bus
 *     }
 *
 *     // In a handler of Sensor. The two buffers are static: they are lent until I2cDone.
 *     static uint8_t reg = 0x00;
 *     static uint8_t value[2];
 *     Bus::Request r{};
 *     r.addr = 0x48;
 *     r.tx = brio::lend<brio::Lease::reply>(&reg); r.tx_len = 1;
 *     r.rx = brio::lend<brio::Lease::reply>(value); r.rx_len = 2;   // write-then-read
 *     r.speed = brio::I2cSpeed::fast_400k;
 *     r.reply = brio::reply_to<Sensor, brio::I2cDone>();
 *     brio::post<I2c>(r);
 *
 *     // In Sensor's dispatch, the reply: value holds the two bytes only on i2c_ok.
 *     brio::match(e, [](const brio::I2cDone& done) {
 *         if (done.status != brio::i2c_ok) {
 *             // a code of util/i2c_bus.hpp: what the wire did instead
 *         }
 *     });
 *
 * `I2c` is the arbiter (util/bus_master.hpp's BusMaster): an active
 * object of the program - a component with its own event queue, served
 * one event at a time by the kernel - that takes the requests of the
 * requesters (the active objects that post them) one at a time in arrival order, calls the host's start() for each and
 * replies to the sender with the outcome; `BusPassThrough` is its failure
 * policy (no retry) and the last argument its per-bus timeout, the one
 * answer to a client (a device on the wire) that holds the clock through a
 * tenure, which must sit above the longest tenure the program asks for: 20 ms fits some 200 bytes
 * at 100 kHz, and the longest request, a write-then-read of 255 + 255 bytes, is
 * 46 ms of wire there. `Sensor` is the program's active object that
 * sent this request.
 *
 * Who calls what. init() runs in main, after the clock task (the timing
 * is computed from the rate the clock type claims) and before the
 * kernel's run(). start() is the arbiter's, called in its own dispatch:
 * outside the DMA vector's end_behind() it is the one place on the host's request path that waits - for the last
 * tenure's STOP to leave CTLR1 (stop_drain_us, 5 ms), then for BUSY to clear
 * (bus_free_us, 100 us), each timed on the STK and bounded by a count of
 * polls where the STK is not running - and it masks nothing. isr()
 * and error_isr() are the bodies of the event and the error vectors,
 * dma_isr() the body of both DMA channels' vectors; the program binds
 * each under the crt's name and calls it nowhere else, and an unbound
 * vector lands in the crt's spin. The request's buffers are lent
 * (Lease::reply): from the post until the I2cDone reply the host reads
 * `tx` and writes `rx`, and the sender keeps away from both - nothing
 * checks it. Inside the event vector one wait remains: the last byte of
 * a pumped read of three bytes or more is waited for after the read of
 * the one before it (receive_step(), up to 100 000 polls of RxNE), and if
 * that bound runs out the tenure ends i2c_bus_error, that byte unread.
 * unstick(), recover() and release() are for main or the
 * arbiter, with no tenure in flight; release() waits, bounded by
 * stop_drain_us, for the last tenure's STOP to leave CTLR1 before it
 * disables the block.
 *
 * The machine this chapter prescribes is a set of software sequences,
 * each stretching SCL low until it completes (15.3's notes): EVT5 (SB
 * up: read STAR1, write the address), EVT6 (ADDR up: read STAR1 then
 * STAR2), EVT8 (TxE: write DATAR), EVT8_2 (TxE and BTF: the last byte is
 * out, STOP or repeated START), EVT7 (RxNE: read DATAR) - and a
 * receive procedure that depends on the count: one byte wants ACK
 * cleared before ADDR is cleared and STOP set right after; two bytes
 * want POS set with ACK, ACK cleared after ADDR, and the pair read
 * after one BTF; three or more run on RxNE until three remain, then
 * wait for BTF twice - the first clears ACK and reads N-2, the second
 * sets STOP and reads N-1 and N. All of it is in `isr()`, phase by
 * phase, and the reason the ITBUFEN enable is switched on and off
 * during a tenure: TxE and RxNE interrupt only while the byte pump (the
 * vector moving one byte an entry past a write's first two) needs them,
 * BTF (under ITEVTEN alone) carries the rest. ITEVTEN is the tenure's in
 * turn - raised by
 * start(), dropped at its end - because the BTF a STOP leaves standing
 * until the condition is out (15.10.6) and the slave half's STOPF would
 * otherwise enter the vector between tenures for nothing; a DMA block
 * drops it too, the channel's completion ending the block: a read's in
 * begin_receive(), a write's in the ADDR entry (the class comment).
 *
 * The entry that clears ADDR loads a write's first two bytes (first_bytes()).
 * TxE stands at ADDR and after its clear, EVT8_1: the first store goes
 * through the data register into the empty shifter, TxE is up again on the
 * next read of STAR1, EVT8, and the data register takes the second (measured,
 * docs/ch32v00x/i2c.md). So a write of one or two bytes, that read finding TxE
 * up, never raises the buffer line: three entries, SB, ADDR and BTF, with the
 * STOP at BTF, once the last byte's acknowledge is known. A NACK of the first byte leaves the
 * second in the data register, which never reaches the wire: the STOP goes
 * out and the next tenure's address replaces it at SB (measured).
 *
 * The repeated START of a write-then-read is requested while the last
 * written byte is still going out, on the TxE that says it went into the
 * shifter - for a one-byte index, in the entry that stored it: 15.10.1's
 * START bit, set in master mode, makes the controller
 * repeat the start condition, and requested while a byte shifts it goes
 * out as that byte ends (measured: every written byte taken, and no BTF
 * entering the vector behind it). It is not the chapter's own end of a write - 15.3 ends a write at
 * EVT8_2 (TxE and BTF, figure 15-4), with SCL held low past the last
 * acknowledge - and it is the order WCH's interrupt example uses, with no
 * BTF entry of its own. No delivery on this part depends on
 * it (docs/ch32v00x/i2c.md). The price is in the error path: the START
 * is requested before the last byte's acknowledge is known, so the phase
 * between the request and SB is its own (`restart`), and a NACK in it is
 * the byte's - i2c_nack_data. The repeated START is not withdrawn: the
 * controller generates it after the refused byte all the same (measured
 * raw: SB rises 834 cycles after AF at 100 kHz and 414 at 400 kHz), and a
 * CTLR1 store that clears START and sets STOP
 * races that generation - won at 100 kHz, lost at 400 kHz, where it left
 * STOP standing over a master holding the bus and the next tenure stalled
 * (measured, docs/ch32v00x/i2c.md). So the refusal lets the Sr go out and
 * closes the tenure from its SB with the one sequence EVT5 allows: the
 * address with the write bit and STOP requested behind it - a void write,
 * Sr A P on the wire - its ADDR cleared or its own NACK taken before the
 * tenure reports i2c_nack_data. Nothing else of the controller is touched,
 * so nothing races it.
 * The write half of a write-then-read keeps that order on the engines
 * too: the transmit block's completion interrupt hands the half back to
 * the event vector with DMAEN down and the buffer line up - 15.8 allows
 * no ITBUFEN under DMA, so never both at once - and the TxE that says the
 * last byte went into the shifter requests the repeated START as the
 * pump's does.
 *
 * BUSY is the wire (15.10.7: "low level exists in SDA or SCL"), a STOP is
 * what takes it down, and a line that went low with no STOP behind it leaves
 * it standing over both lines high: 15.10.1's own case for SWRST. A client
 * holding the clock past the per-bus timeout leaves it (recover() runs under
 * the low SCL), and so does a restart that takes the pull-ups down and up.
 * start() takes the reset when BUSY has stood for the whole of bus_free_us
 * and no read in that time found either line low (wait_bus_free()), so a bus
 * another controller is clocking does not pass; a foreign clock whose high
 * phase is longer than the bound is taken for an idle wire
 * (docs/ch32v00x/i2c.md has the measurement and what the watch can miss).
 * BUSY standing with the lines moving is another controller's tenure and
 * answers the request i2c_bus_busy; with them still and a line low, a held
 * line, i2c_line_held; and with BUSY clear a line read low answers
 * i2c_line_held too - in no case is a START set into a bus that is not free
 * (util/i2c_bus.hpp).
 *
 * There is no rise-time register, on either part. 15.3's text names an
 * "R16_I2C1_RTR" the register list (table 15-1) does not carry - the
 * CH32V003's manual does the same in its 13.3 against its table 13-1
 * - and the vendor's own headers end the block at CKCFGR on both: the
 * SCL timing is CKCFGR alone
 * (CCR under F/S and DUTY), and FREQ in CTLR2 must state the bus clock
 * in MHz, 8 to 48 (15.10.2) - below 8 MHz no speed is legal and init()
 * refuses. The CCR arithmetic is the F1's: standard mode divides by
 * 2 x CCR, fast mode by 3 x CCR at DUTY 2 and 25 x CCR at DUTY 16/9,
 * rounded up here so a bus never runs faster than asked.
 *
 * The DMA requests are channels 6 (transmit) and 7 (receive), table
 * 8-2 of both manuals, and an engine on any other channel is refused.
 * Which mechanism moves a request's data is the program's to name, per
 * request (Request::engine, util/i2c_bus.hpp's I2cEngine): `interrupt`,
 * the default, moves every byte from the event vector, one entry a byte,
 * and touches no channel; `dma` puts every data half on the engines at
 * any length - the bytes written on the transmit block, the bytes read on
 * the receive block - and asks for engines bound, or start() answers
 * i2c_rejected with nothing on the wire. The address, the repeated START
 * and the end stay the event vector's either way. No half is beyond the
 * engines on this block: 15.8 sets no length on a DMA transfer, a read of
 * three bytes or more has CTLR2.LAST NACK the block's last byte (15.10.2),
 * a read of two has POS set with ACK and ACK cleared after ADDR's clear
 * (15.10.1's note on POS), and a read of one has its NACK prepared before
 * the address and its STOP set right after ADDR's clear (15.3's one-byte
 * procedure), as the pump's have, the channel moving the bytes alone.
 *
 * LAST's NACK follows the channel: it lands on the byte after the one the
 * channel moved next to last (15.8's EOT_1). A channel held off through
 * the last byte's acknowledge leaves that byte acknowledged, and the
 * target clocks one more out when the channel comes back; the reply is
 * exact, and that byte is gone from a target whose reads have an effect.
 * So a read of three or more under `dma` can lose one byte off the target
 * when a block above the channel starts in the second-last byte and lasts
 * past the last (measured, docs/ch32v00x/i2c.md). POS sets a read of two's
 * NACK before any byte moves, so that read cannot. Which engine costs the core
 * less at which length, and what `dma` costs a CH32V003 that would sleep,
 * is docs/ch32v00x/i2c.md's guidance; nothing here reads it.
 *
 * The event pump takes no placement (util/placement.hpp), unlike this
 * family's SPI host and USART: it is inline in the vector that binds it,
 * and a program that wants it in SRAM places that vector (`.fast_text`),
 * which carries the whole body; a body in SRAM behind a vector in the flash
 * would still pay the trip through the flash's two wait states (RM 18.3.1,
 * docs/ch32v00x/i2c.md).
 *
 * Not covered yet: 10-bit addressing on the host side (the resource
 * has the mode and the client matches such an address; the host's
 * header-byte sequence, EVT9, has no user); PEC (the resource has the
 * enable, no tenure shape asks for it); the general call as a host
 * verb; a wake from Standby on an address match, which this family's
 * PWR chapter does not offer.
 */

#pragma once

#include <stdint.h>

#include <optional>
#include <span>
#include <type_traits>

#include "ch32v00x/afio.hpp"
#include "ch32v00x/delay.hpp"
#include "ch32v00x/device.hpp"
#include "ch32v00x/dma_engine.hpp"
#include "ch32v00x/pfic.hpp"
#include "ch32v00x/pin.hpp"
#include "kernel/borrowed.hpp"
#include "kernel/post.hpp"
#include "util/clock.hpp"
#include "util/i2c_bus.hpp"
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
    volatile uint16_t CKCFGR;   ///< 0x1c
    uint16_t RESERVED7;
};

inline constexpr uint32_t i2c1_base = pb1_base + 0x5400;

constexpr uint32_t i2c_base_for(uint8_t instance) {
    return instance == 1 ? i2c1_base : 0;
}

// CTLR1 (15.10.1)
inline constexpr uint16_t i2c_pe        = 1u << 0;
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
/// rather than one transfer's. The CH32V003's 13.11.1 has ACK, PEC, POS
/// and START cleared by the hardware with PE; the CH32V006's 15.10.1 names
/// the same four, its sentence for ACK the garbled "when the PE bit is set,
/// it can be cleared by hardware" (not measured: the write-back below is
/// right either way). The setting among them is ACK
/// alone, which decides whether the next address match and the bytes
/// received after it are answered. START and PEC are requests of the
/// transfer under way, and POS is the two-byte receive's arrangement,
/// written at each controller receive: a PE cycle may drop those three.
/// This register has no ALERT. A PE cycle (I2c::pe_cycle()) puts ACK
/// back as it found it.
inline constexpr uint16_t i2c_pe_settings = i2c_ack;
// CTLR2 (15.10.2)
inline constexpr uint16_t i2c_freq_mask = 0x3Fu;
inline constexpr uint16_t i2c_iterren   = 1u << 8;
inline constexpr uint16_t i2c_itevten   = 1u << 9;
inline constexpr uint16_t i2c_itbufen   = 1u << 10;
inline constexpr uint16_t i2c_dmaen     = 1u << 11;
inline constexpr uint16_t i2c_last      = 1u << 12;
// OADDR1 (15.10.3). The F1 lineage's "bit 14 must be kept at one" is
// not here: 15.10.3 lists the bit as reserved and it reads back zero
// whatever is written (measured), so nothing writes it.
inline constexpr uint16_t i2c_addmode      = 1u << 15;
// OADDR2 (15.10.4)
inline constexpr uint16_t i2c_endual    = 1u << 0;
// STAR1 (15.10.6)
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
inline constexpr uint16_t i2c_errors    = i2c_berr | i2c_arlo | i2c_af | i2c_ovr | i2c_pecerr;
// STAR2 (15.10.7)
inline constexpr uint16_t i2c_msl       = 1u << 0;
inline constexpr uint16_t i2c_busy      = 1u << 1;
inline constexpr uint16_t i2c_tra       = 1u << 2;
inline constexpr uint16_t i2c_gencall   = 1u << 4;
inline constexpr uint16_t i2c_dualf     = 1u << 7;
// CKCFGR (15.10.8)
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

/// What CKCFGR and CTLR2.FREQ hold for one speed at one bus clock.
struct I2cTiming {
    uint8_t freq_mhz = 0;    ///< CTLR2.FREQ, the bus clock in whole MHz
    uint16_t ckcfgr = 0;     ///< CCR with F/S and DUTY
};

/// 15.10.2's window for FREQ.
inline constexpr uint32_t i2c_min_hz = 8'000'000UL;
inline constexpr uint32_t i2c_max_hz = 48'000'000UL;

/// The chapter's arithmetic (the F1 lineage's, stated by the vendor's
/// own init and not by the register description): standard mode SCL =
/// pclk / (2 x CCR), fast mode pclk / (3 x CCR) at DUTY 2 and
/// pclk / (25 x CCR) at DUTY 16/9. CCR is rounded UP - a bus at most as
/// fast as asked - with the floors the vendor keeps (4 in standard
/// mode, 1 in fast). Nullopt outside FREQ's window, or when CCR would
/// not fit its twelve bits.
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

/// Which pads carry the two lines, and the remap code (the column of
/// pads one AFIO code selects) that puts the peripheral on them
/// (afio.hpp's table 7-13-1): init() writes it.
struct I2cPins {
    Pad scl{};
    Pad sda{};
    uint8_t remap = 0;
};

/// The pins of remap column `code`.
constexpr I2cPins i2c1_pins_for(uint8_t code) {
    const I2cPadSet p = afio_i2c1_pads(code);
    return I2cPins{.scl = p.scl, .sda = p.sda, .remap = code};
}

/// I2C1's default pads on the CH32V006 (DS table 2-1-1): SCL PC2, SDA
/// PC1.
inline constexpr I2cPins i2c1_default_pins = i2c1_pins_for(0);

constexpr bool i2c_pins_valid(const I2cPins& p) {
    return p.scl.valid() && p.sda.valid() && !(p.scl == p.sda) && p.remap < 8u;
}

/// Does THIS package let the bus drive both pads - bonded, and neither
/// sharing its package pin with another (pin.hpp's pad_can_drive)? A
/// column the package leaves a pad of out is refused at compile time by
/// the host and the client.
constexpr bool i2c_pins_bonded(const I2cPins& p) { return pad_can_drive(p.scl) && pad_can_drive(p.sda); }

/// A target's addresses (15.4): one 7- or 10-bit own address, an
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

// =============================================================================
// The resource
// =============================================================================

/**
 * I2c<n>: the register block and its verbs. Every verb is one of the
 * chapter's sequences or one bit; the phases are the engine's.
 */
template <uint8_t n>
struct I2c {
    static_assert(i2c_base_for(n) != 0, "brio I2c: this family has I2C1 alone");

    I2c() = delete;

    static constexpr uint8_t number = n;
    /// Table 8-2: the two channels this instance's requests reach.
    static constexpr uint8_t dma_tx_channel = 6;
    static constexpr uint8_t dma_rx_channel = 7;

    static I2cRegs& regs() { return *reinterpret_cast<I2cRegs*>(i2c_base_for(n)); }
    static constexpr Irq event_irq() { return Irq::i2c1_ev; }
    static constexpr Irq error_irq() { return Irq::i2c1_er; }
    static volatile void* data_address() { return &regs().DATAR; }

    static void bus_clock(bool on) {
        if (on) { rcc()->PB1PCENR |= rcc_pb1_i2c1; } else { rcc()->PB1PCENR &= ~rcc_pb1_i2c1; }
    }
    /// The RCC reset pulse: every register back to its reset value.
    static void reset() {
        rcc()->PB1PRSTR |= rcc_pb1_i2c1;
        rcc()->PB1PRSTR &= ~rcc_pb1_i2c1;
    }

    /// The timing, with PE clear on the way in: FREQ and CKCFGR are
    /// written with the peripheral disabled (15.3's order).
    static void timing(I2cTiming t) {
        regs().CTLR1 = static_cast<uint16_t>(regs().CTLR1 & ~i2c_pe);
        regs().CTLR2 = static_cast<uint16_t>((regs().CTLR2 & ~i2c_freq_mask) | (t.freq_mhz & i2c_freq_mask));
        regs().CKCFGR = t.ckcfgr;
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
        regs().OADDR2 = a.second ? static_cast<uint16_t>(i2c_endual | (static_cast<uint16_t>(*a.second & 0x7Fu) << 1))
                                 : uint16_t{0};
        general_call(a.general_call);
        return true;
    }

    /// Whether the instance's bus gate is open (a closed gate reads every
    /// register as zero).
    static bool bus_clock() { return (rcc()->PB1PCENR & rcc_pb1_i2c1) != 0u; }
    /// Whether the block holds a configured TARGET: an own address in
    /// OADDR1, a second one (OADDR2's ENDUAL) or the general call (CTLR1's
    /// ENGC). addresses() alone writes the three and the RCC reset clears
    /// them (15.10.1, 15.10.3, 15.10.4: reset value 0), so a block a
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
    /// again, which resets the state machines and the status flags
    /// (15.10.6's "or by hardware when PE is 0") while CTLR2, both own
    /// addresses and CKCFGR keep what they hold, and then ACK
    /// (i2c_pe_settings) written back as it stood before, once PE is up
    /// again. The PE-low window -
    /// PE's read-modify-write down and its read-modify-write up - and the
    /// settings' read-modify-write after it, six accesses to the block, run
    /// with interrupts masked: a handler taken inside the window from main
    /// context would hold PE down for its own length, the target deaf
    /// meanwhile, and one taken between PE's rise and the write-back would
    /// run with PE up and ACK still down (13.11.1 and 15.10.1 have the hardware
    /// clear ACK with PE; not measured), the target refusing its address meanwhile.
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

    /// SWRST: the state machines and the flags back to reset, and CTLR1,
    /// CTLR2 and CKCFGR with them (read back zero after it, measured,
    /// docs/ch32v00x/i2c.md), so a caller writes again everything it
    /// configured, as the host's recovery does (reset_block()) - 15.10.1's
    /// verb for a bus that shows BUSY with no STOP in sight. Pulsed here:
    /// set, then cleared.
    static void software_reset() {
        regs().CTLR1 = static_cast<uint16_t>(regs().CTLR1 | i2c_swrst);
        regs().CTLR1 = static_cast<uint16_t>(regs().CTLR1 & ~i2c_swrst);
    }

    // ---- the control bits ----------------------------------------------------

    static void start() { ctlr1(i2c_start, true); }
    static bool starting() { return (regs().CTLR1 & i2c_start) != 0u; }
    static void stop() { ctlr1(i2c_stop, true); }
    static bool stopping() { return (regs().CTLR1 & i2c_stop) != 0u; }
    static void ack(bool on) { ctlr1(i2c_ack, on); }
    /// POS: the ACK bit governs the NEXT byte to arrive rather than the
    /// current one - the two-byte receive's arrangement.
    static void pos(bool on) { ctlr1(i2c_pos, on); }
    static void general_call(bool on) { ctlr1(i2c_engc, on); }
    static void no_stretch(bool on) { ctlr1(i2c_nostretch, on); }
    static void pec(bool on) { ctlr1(i2c_enpec, on); }
    static void dma(bool on, bool last = false) {
        uint16_t v = static_cast<uint16_t>(regs().CTLR2 & ~(i2c_dmaen | i2c_last));
        if (on) { v |= i2c_dmaen; }
        if (last) { v |= i2c_last; }
        regs().CTLR2 = v;
    }

    // ---- data and status -----------------------------------------------------

    static void data(uint8_t v) { regs().DATAR = v; }
    static uint8_t data() { return static_cast<uint8_t>(regs().DATAR); }
    static uint16_t status1() { return regs().STAR1; }
    static uint16_t status2() { return regs().STAR2; }
    static bool flag(uint16_t mask) { return (regs().STAR1 & mask) != 0u; }
    [[gnu::always_inline]] static bool busy() { return (regs().STAR2 & i2c_busy) != 0u; }
    static bool host() { return (regs().STAR2 & i2c_msl) != 0u; }
    /// TRA: this side is transmitting in the tenure under way.
    static bool transmitting() { return (regs().STAR2 & i2c_tra) != 0u; }
    static bool second_address_matched() { return (regs().STAR2 & i2c_dualf) != 0u; }
    static bool general_call_matched() { return (regs().STAR2 & i2c_gencall) != 0u; }

    /// EVT6/EVT1: ADDR is cleared by reading STAR1 then STAR2, in that
    /// order. Returns STAR2, which tells the direction (TRA) and which
    /// address matched.
    static uint16_t clear_addr() {
        (void)regs().STAR1;
        return regs().STAR2;
    }
    /// EVT4: STOPF is cleared by reading STAR1 then writing CTLR1.
    static void clear_stopf() {
        (void)regs().STAR1;
        regs().CTLR1 = regs().CTLR1;
    }
    /// The five error flags are write-zero-to-clear.
    static void clear_errors(uint16_t mask) {
        regs().STAR1 = static_cast<uint16_t>(~(mask & i2c_errors));
    }

    // ---- interrupts ----------------------------------------------------------

    /// CTLR1's control bits, some set and some cleared, in one store
    /// (i2c_start, i2c_stop, i2c_ack, i2c_pos ...): what a tenure's start
    /// writes at once. No CTLR1 write may land while START or STOP stands
    /// (the F1 lineage's rule, 15.10.1), and this is one write.
    static void control(uint16_t set, uint16_t clear) {
        regs().CTLR1 = static_cast<uint16_t>((regs().CTLR1 & ~clear) | set);
    }
    /// CTLR2's interrupt enables the same way (i2c_itevten, i2c_itbufen,
    /// i2c_iterren): one store.
    static void interrupts(uint16_t set, uint16_t clear) {
        regs().CTLR2 = static_cast<uint16_t>((regs().CTLR2 & ~clear) | set);
    }

    static void event_interrupt(bool on) { ctlr2(i2c_itevten, on); }
    /// ITBUFEN: TxE and RxNE reach the event vector too.
    static void buffer_interrupt(bool on) { ctlr2(i2c_itbufen, on); }
    static void error_interrupt(bool on) { ctlr2(i2c_iterren, on); }

private:
    static void ctlr1(uint16_t bit, bool on) {
        if (on) { regs().CTLR1 = static_cast<uint16_t>(regs().CTLR1 | bit); }
        else { regs().CTLR1 = static_cast<uint16_t>(regs().CTLR1 & ~bit); }
    }
    static void ctlr2(uint16_t bit, bool on) {
        if (on) { regs().CTLR2 = static_cast<uint16_t>(regs().CTLR2 | bit); }
        else { regs().CTLR2 = static_cast<uint16_t>(regs().CTLR2 & ~bit); }
    }
};

// =============================================================================
// The wire's watch
// =============================================================================

/**
 * I2cWire<n, pins>
 *
 * What start() reads of the wire before a START (util/i2c_bus.hpp,
 * i2c_bus_busy and i2c_line_held), and the bounded poll its waits run on,
 * written once for an instance and its pads so that every host type over
 * them - one with engines and one without, as a program or a suite may hold
 * both - carries one copy of the cold path: on the CH32V003's 16 KB that
 * copy is what an image of two such hosts could not afford twice.
 */
template <uint8_t n, I2cPins pins>
struct I2cWire {
    I2cWire() = delete;

    using S = I2c<n>;
    using SclPin = Pin<pins.scl.port, pins.scl.pin>;
    using SdaPin = Pin<pins.sda.port, pins.sda.pin>;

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
    /// Both lines read high at their pads (INDR, whoever drives them).
    [[gnu::always_inline]] static bool lines_high() { return line_bits() == line_bits_high; }

    /// The least a poll of poll() can take: its loop is more than eight
    /// instructions, a peripheral load among them, on a core that retires
    /// one a cycle at most. The poll budget rests on it.
    static constexpr uint32_t poll_min_cycles = 8;

    /// Poll `pred` for at least `cycles` HCLK cycles; true as soon as it
    /// holds, the first look before any counter is read. The time on the
    /// STK's counter (RM 6.5.4), which runs at HCLK from Ticker::init() on,
    /// in main and in a handler, masked or not: each poll adds what the
    /// counter moved since the last, and where it
    /// restarted from zero what it counted since: at the compare that leaves
    /// out the few cycles between the last poll and the restart, and at a
    /// commit of the ticker - a crystal's failure, which zeroes the count
    /// anywhere in a period - it credits nothing that did not run. The bound may span many ticks. A gap of a
    /// whole period or more between two polls, a handler that long, is lost
    /// from the sum and the wait ends later, never earlier. THE BUDGET is
    /// what ends it where the counter does not move, before Ticker::init():
    /// it allows the time asked at poll_min_cycles a poll, so it cannot run
    /// out first while the counter runs, and a program that calls start()
    /// before the ticker waits longer than asked, by the poll's real length
    /// over poll_min_cycles (docs/ch32v00x/i2c.md has it measured). Out of
    /// line and cold, reached only on a bus not free, with every call of its
    /// poll inlined, since the poll's length is the watch's resolution.
    template <typename Pred>
    [[gnu::noinline, gnu::cold, gnu::flatten]] static bool poll(Pred pred, uint32_t cycles) {
        uint32_t polls = cycles / poll_min_cycles;
        uint32_t last = stk()->CNT;
        uint32_t elapsed = 0;
        while (elapsed < cycles && polls != 0u) {
            if (pred()) {
                return true;
            }
            --polls;
            const uint32_t now = stk()->CNT;
            elapsed += now >= last ? now - last : now;   // restarted from zero: what it counted since
            last = now;
        }
        return pred();
    }

    /// judge()'s answer for BUSY standing over an idle wire for the whole
    /// bound: 15.10.1's case, which the host answers with its reset.
    static constexpr uint8_t stood_idle = 0xFF;

    /// BUSY standing, or a pad read low, judged over `cycles` with both lines
    /// watched (the host's wait_bus_free() says what each answer means):
    /// i2c_ok when BUSY falls with both lines high, i2c_bus_busy when the
    /// lines moved while it stood, i2c_line_held when they stood still with
    /// one low or read low with BUSY clear, stood_idle when they stood still
    /// and high. Entered with BUSY clear, the poll's first look finds it so
    /// and the pads alone answer. Cold, and it writes nothing.
    [[gnu::noinline, gnu::cold]] static uint8_t judge(uint32_t cycles) {
        const uint32_t first = line_bits();
        bool moved = false;
        const bool freed = poll(
            [first, &moved] {
                if (!S::busy()) {
                    return true;
                }
                if (line_bits() != first) {
                    moved = true;
                }
                return false;
            },
            cycles);
        if (freed) {
            return lines_high() ? i2c_ok : i2c_line_held;
        }
        if (moved) {
            return i2c_bus_busy;   // the lines moving: another controller's tenure
        }
        if (first != line_bits_high) {
            return i2c_line_held;   // a line low and still for the whole bound
        }
        return stood_idle;
    }
};

// =============================================================================
// The host engine
// =============================================================================

/// A DMA block the engines could not finish: the engine's own code, in
/// the range util/bus_master.hpp leaves to engines and above the four
/// i2c_bus.hpp holds.
inline constexpr uint8_t i2c_dma_fault = bus_engine_status + 4;

/**
 * I2cHost<n, pins, TxEngine, RxEngine>
 *
 * The engine I2cBus (util/i2c_bus.hpp = BusMaster) drives. One
 * Request is one bus tenure: START, the address, tx_len bytes written,
 * then - if rx_len is not zero - a repeated START, the address again
 * with the read bit and rx_len bytes taken with the last one NACKed,
 * then STOP. Both spans empty is the PROBE: START, address, STOP - the
 * ACK on the address is the answer. Every outcome the wire can give
 * comes back as i2c_bus.hpp's codes through TransferDone{status()}.
 *
 * `speed` names a row of the timing table init() solves for the bus
 * clock; a speed the clock cannot produce, and an address outside
 * 0x08..0x77 (util/i2c_bus.hpp), are answered i2c_rejected inside
 * start(), no byte moved, and a STOP still standing at the end of
 * stop_drain_us is answered i2c_timeout there: the two synchronous
 * completions of this engine, and the arbiter replies with status() for
 * each.
 *
 * The engine slots: `DmaTxEngine<6>` and `DmaRxEngine<7>`, both or
 * neither, and dma_isr() bound to both channels' vectors. Under
 * `I2cEngine::dma` a write half runs on the transmit engine and a read
 * half on the receive engine, at any length (the file header). The
 * transmit block runs with the event line down, like the receive block:
 * BTF is a level that stands whenever the channel is behind a byte's end,
 * with SCL held low, and the channel's store lets the wire go (letter y of
 * test_ch32_i2c). Its completion interrupt hands the half back to the
 * event vector, DMAEN down and the event line up: a plain write then ends
 * on BTF, a write before a read requests its repeated START on the TxE of
 * its last byte, as the pump does. The receive block's completion ends the
 * read, STOP after it (before it, from the ADDR entry, for a read of one
 * byte).
 *
 * A channel that never serves is answered by the arbiter's per-bus timeout
 * and its recover() alone, in both directions: no flag tells that channel
 * from one a block above it holds. With `timeout_ticks` 0 nothing answers
 * the tenure: the requester's reply never comes, the arbiter takes no other
 * request and the host holds SCL low.
 *
 * Neither launch can refuse. Each engine refuses only an empty run, one past
 * 65535 elements or one off its beat, none of which a half of 1 to 255 bytes
 * is. The host's own engines take no run-time claim: the channels are this
 * host's alone, checked when the program is compiled (arm()'s owner), and it
 * runs one tenure at a time, so busy() of the transmit engine stays false
 * across its blocks.
 */
template <uint8_t n, I2cPins pins = i2c1_default_pins, typename TxEngine = NoDmaEngine,
          typename RxEngine = NoDmaEngine>
class I2cHost {
    using S = I2c<n>;
    /// The requests the engines serve, the owners they claim their channels
    /// for (dma_engine.hpp's file header).
    using TxOwner = DmaOwner<DmaPeriph::i2c, n, DmaSignal::tx>;
    using RxOwner = DmaOwner<DmaPeriph::i2c, n, DmaSignal::rx>;

    static_assert(sizeof(TxEngine) > 0 && sizeof(RxEngine) > 0,
                  "the engine slots must name a complete type: a DmaTxEngine / "
                  "DmaRxEngine from ch32v00x/dma.hpp, or NoDmaEngine (the default)");
    static_assert(TxEngine::present == RxEngine::present,
                  "brio I2cHost: name both DMA engines or neither - a write-then-read "
                  "tenure needs both directions inside one tenure");
    static_assert(dma_engines_distinct<TxEngine, RxEngine>(),
                  "brio I2cHost: the two engines must ride two different DMA channels");
    static_assert([] {
        if constexpr (TxEngine::present) {
            return TxEngine::channel == S::dma_tx_channel && RxEngine::channel == S::dma_rx_channel;
        } else {
            return true;
        }
    }(), "brio I2cHost: on this family the channel IS the request (RM table 8-2) - I2C1 "
         "transmits on DMA channel 6 and receives on channel 7");
    static_assert(i2c_pins_valid(pins),
                  "brio I2cHost: these I2C pads are not a bus - SCL and SDA must both be "
                  "named and distinct");
    static_assert(i2c_pins_bonded(pins),
                  "brio I2cHost: this part's package does not bring out both pads of that "
                  "column alone on their pins (parts/<part>.hpp's port_pins and port_twinned)");

    using SclPin = Pin<pins.scl.port, pins.scl.pin>;
    using SdaPin = Pin<pins.sda.port, pins.sda.pin>;
    /// The wire's watch, shared by every host type over this instance and
    /// these pads (I2cWire below the resource).
    using Wire = I2cWire<n, pins>;

public:
    I2cHost() = delete;

    using Resource = S;
    /// What a wire shared with another host asks of the arbiter
    /// (util/i2c_bus.hpp's OnSharedWire): a timeout. CTLR1.START set while
    /// the block is not yet the bus's host generates the START "when the
    /// bus is idle" (RM 15.10.1; the CH32V003's 13.11.1), so a foreign
    /// START taken between start()'s read of BUSY and CTLR1.START leaves
    /// the request behind a tenure: it goes out after that tenure's STOP,
    /// and where none comes only the arbiter's timeout answers it
    /// (docs/design/i2c-bus.md, "A wire that is not free").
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

    /// Bring the instance up as a bus host. `clock` is the app's Clock
    /// tag, the one truth of the bus clock (HCLK: no APB prescaler on
    /// this family). `duty` is fast mode's shape. Both speeds are solved
    /// here and at commit(); one the clock cannot produce is marked
    /// unreachable (speed_ok()) and a Request naming it is answered
    /// i2c_rejected. False when not even standard_100k is legal - which
    /// is every clock below 8 MHz (15.10.2). From main, after the clock
    /// task and before run(): the gate opened, the block's reset pulsed,
    /// the remap code written, the engines armed, the pads handed over
    /// open-drain (the pull-ups are the wire's: such a pad has no internal
    /// pull on this family) and both PFIC lines enabled. It waits for
    /// nothing.
    template <typename Clock>
    static bool init(Clock clock, I2cDuty duty = I2cDuty::ratio_2) {
        static_assert(clock_follows<Clock, I2cHost>(),
                      "this I2cHost is initialized with a DynamicClock that does not "
                      "list it among its Users: its timing table would go stale on a "
                      "clock change");
        wait_ = &delay_bound<Clock>;   // unstick()'s half bits, on this clock's own record
        Pfic::disable(S::event_irq());
        Pfic::disable(S::error_irq());
        duty_ = duty;
        S::bus_clock(true);
        S::reset();
        Afio::remap_i2c1(pins.remap);
        retime(clock_hz(clock));
        if (!valid_[0]) {
            return false;
        }
        applied_ = I2cSpeed::standard_100k;
        S::timing(table_[0]);
        S::enable();
        S::ack(false);
        if constexpr (has_dma) {
            // Both blocks interrupt on completion and on error: the
            // transmit block's completion hands a write half back to the
            // event vector (the class comment), the receive block's ends a
            // read. Both at HIGH (DmaPriority's rule): the host does not
            // overrun - a byte a starved channel has not moved leaves BTF up
            // and SCL held low until it is, in either direction, stretching
            // the bus and losing nothing of the request (15.3's notes).
            [[maybe_unused]] static constexpr NeedsVector<static_cast<uint32_t>(TxEngine::irq_line)>
                vector_need_tx{};   // util/vector_need.hpp
            TxEngine::template arm<TxOwner>(S::data_address(), DmaPriority::high);
            [[maybe_unused]] static constexpr NeedsVector<static_cast<uint32_t>(RxEngine::irq_line)>
                vector_need_rx{};   // util/vector_need.hpp
            RxEngine::template arm<RxOwner>(S::data_address(), DmaPriority::high);
        }
        // The pads go to the peripheral only now. OPEN DRAIN is the
        // definition of the bus: the pull-ups own the idle level.
        SclPin::function(PinDrive::open_drain);
        SdaPin::function(PinDrive::open_drain);
        status_ = i2c_ok;
        phase_ = Phase::idle;
        // At rest the error line alone: the event line is a tenure's,
        // raised by its start() and dropped by its end (the class
        // comment).
        S::interrupts(i2c_iterren, i2c_itevten | i2c_itbufen);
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
    /// not hold the block (never brought up, released, or the instance an
    /// I2cClient's) is not running: its own state is idle - release()
    /// leaves it so - so prepare() answers ready and fail_over() cuts
    /// nothing, and commit() touches neither the block nor a figure
    /// (holds_block(), asked there alone: the host's own state answers for
    /// the other two).
    static constexpr bool serves(uint32_t) { return true; }
    static ClockReady prepare(uint32_t) { return phase_ != Phase::idle ? ClockReady::busy : ClockReady::ready; }
    /// The forced commit after a crystal's failure (util/clock.hpp's
    /// fail_over): a transfer in flight is claimed under the mask (its
    /// state set idle, so a completion racing the claim ends nothing),
    /// then silenced by recover() outside it and owed
    /// its requester the answer clock_lost_status, told once by
    /// clock_lost(); then commit(), which now finds the bus idle. Main
    /// context; recover()'s own bounded waits.
    static bool fail_over(uint32_t hz) {
        bool cut = false;
        {
            // The decision under the mask, the work after it: a completion
            // that lands once the engine's state reads idle is no completion
            // (the vector tests that state before it ends a transfer), so
            // the transfer gets one answer, clock_lost_status, never two.
            InterruptGuard guard;
            cut = phase_ != Phase::idle;
            if (cut) {
                // The event, buffer and error vectors down with the
                // claim, in one CTLR2 store: a flag the cut transfer
                // leaves standing (SB, BTF, TxE, RxNE) would otherwise
                // enter the vector before recover() disables the lines.
                phase_ = Phase::idle;
                S::interrupts(0u, i2c_itevten | i2c_itbufen | i2c_iterren);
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
            // registers' own, for the applied one: recover() and the
            // unwedge (reset_block()) then write back what the block holds,
            // so a rate the block cannot take moves no register, and
            // speed_ok() refuses every request at it (docs/design/clock.md,
            // "A rate the driver cannot make is refused before the switch").
            if (t) {
                table_[i] = *t;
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
    static uint32_t scl_hz(I2cSpeed s) { return i2c_scl_hz(pclk_hz_, table_[static_cast<uint8_t>(s)]); }
    static uint32_t reference_hz() { return pclk_hz_; }

    // ---- the transfer -------------------------------------------------------

    /// Begin a tenure (I2cBus calls it from main context, in its own
    /// dispatch; a program never does). The Request's fields are copied
    /// and its buffers stay lent until the tenure's TransferDone. False
    /// whenever the wire moves: the tenure completes on the event
    /// vector and a TransferDone{status()} follows. True when it answers
    /// the request itself, nothing of it on the wire, through status(): a
    /// speed the clock cannot produce, an address outside 0x08..0x77
    /// (i2c_address_in_range), or `I2cEngine::dma` on a host with no engines
    /// bound, i2c_rejected; the last tenure's STOP still standing after
    /// stop_drain_us, i2c_timeout; a bus not free for a START, i2c_bus_busy
    /// or i2c_line_held (wait_bus_free(), and both pads read high with BUSY
    /// clear) - the I2cHost contract (docs/design/i2c-bus.md). It waits,
    /// bounded: up to stop_drain_us for that STOP, which stays requested and
    /// goes out when the client lets go, no recover() under the hold; then up
    /// to bus_free_us for BUSY, resetting a BUSY that stood over an idle wire
    /// for all of it (wait_bus_free()). It masks nothing.
    static bool start(const Request& r) {
        // What the tenure's entries read, and nothing else of the Request:
        // the reply and the speed are the arbiter's and start()'s.
        t_.tx = r.tx;
        t_.rx = r.rx;
        t_.addr = r.addr;
        t_.tx_len = r.tx_len;
        t_.rx_len = r.rx_len;
        if constexpr (has_dma) {
            t_.dma = r.engine == I2cEngine::dma;   // read only where engines are bound
        }
        pos_ = 0;
        if (!speed_ok(r.speed) || !i2c_address_in_range(r.addr) ||
            (!has_dma && r.engine == I2cEngine::dma)) {
            status_ = i2c_rejected;
            phase_ = Phase::idle;
            return true;
        }
        status_ = i2c_ok;
        phase_ = (r.tx_len == 0u && r.rx_len != 0u) ? Phase::start_rx : Phase::start_tx;
        // The last tenure's STOP may still be on its way out: STOP stands
        // in CTLR1 until the condition is on the wire, and a client that
        // stretches the clock after the last acknowledge holds it there.
        // CTLR1 must not be written while STOP stands - a second STOP
        // request otherwise, the F1 lineage's rule - so it is waited for
        // before anything writes CTLR1, a speed change's PE cycle
        // included, bounded in time (stop_drain_us). A clock held past
        // the bound answers this request here, with nothing written: the
        // arbiter is free for the next one, with or without a per-bus timeout,
        // and the STOP goes out when the client lets go.
        if (!wait_for_us([] { return !S::stopping(); }, stop_drain_us)) {
            status_ = i2c_timeout;
            phase_ = Phase::idle;
            return true;
        }
        // BUSY clears a moment after our STOP is seen; on a bus still busy
        // the wait is out of line. A START set into a bus still busy is not
        // a bounded thing on this block: into a held line it was answered
        // ARLO, into a tenure another controller clocks it waits for that
        // tenure's STOP, whenever it comes and if it comes
        // (docs/ch32v00x/i2c.md) - so none is set there.
        // THE WIRE BEFORE THE START (util/i2c_bus.hpp, i2c_bus_busy and
        // i2c_line_held): BUSY standing is judged over bus_free_us
        // (wait_bus_free()), and with BUSY clear both pads must read high (INDR,
        // the pads left in their function) - a line low in the instant BUSY
        // has not yet followed. Either answers the request here, nothing
        // written; a free bus costs the BUSY load and one pad load.
        if (S::busy() || !lines_high()) [[unlikely]] {
            const uint8_t wire = wait_bus_free();
            if (wire != i2c_ok) {
                status_ = wire;
                phase_ = Phase::idle;
                return true;
            }
        }
        apply(r.speed);
        // One CTLR1 store: START, with POS and ACK down for the address
        // phase. Read after STAR1, it is also the second half of a stale
        // STOPF's clear (15.10.6: STAR1 read, then a CTLR1 write) - the
        // slave half's, which nothing between two tenures takes, the
        // event line being down at rest. Then the tenure's event line.
        (void)S::status1();
        S::control(i2c_start, i2c_pos | i2c_ack);
        S::interrupts(i2c_itevten, i2c_itbufen);
        return false;
    }

    /// How many times start() has reset a BUSY standing over an idle wire:
    /// a count, what a suite prints to say whether the case was reached.
    static uint16_t unwedges() { return unwedged_; }

    /// Both lines read high at their pads (INDR, whoever drives them): one
    /// load when the two share a port. start() asks it before a START;
    /// a program may ask it from any context.
    static bool lines_high() { return Wire::lines_high(); }

    /// The engine's completion status, for the TransferDone payload:
    /// i2c_ok or one of i2c_bus.hpp's codes, or i2c_dma_fault. Read it in
    /// the vector that just reported the tenure complete, as the glue
    /// does.
    static uint8_t status() { return status_; }

    /// The event vector's body - call from i2c1_ev's handler and
    /// nowhere else. Returns true when the tenure just completed: the
    /// edge the app's glue posts TransferDone on. It masks nothing; the
    /// one wait inside it is the last byte of a pumped read of three or
    /// more (receive_step(), the file header). An address phase that finds
    /// no ADDR leaves the switch for unserved(), which ends the tenure when
    /// ADD10, SB or BTF stands there instead - a level that phase could
    /// otherwise re-enter on for ever.
    [[gnu::always_inline]] static bool isr() {
        const uint16_t s1 = S::status1();
        // STOPF is the slave half's flag - a STOP seen after a START this
        // host did not issue: another master's, or the one unstick()
        // makes by hand - and ITEVTEN routes it here in every phase.
        // Left standing it re-enters this vector without end (measured:
        // the storm after an unstick). Its sequence ends in a CTLR1
        // write, which must not happen while START or STOP stands, so it
        // waits for them to leave - a bit time at most.
        if ((s1 & i2c_stopf) != 0u && !S::starting() && !S::stopping()) {
            S::clear_stopf();
        }
        switch (phase_) {
            case Phase::idle:
                // Nothing in flight: an ADDR here is the slave half's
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
                S::interrupts(0u, i2c_itevten | i2c_itbufen);
                return false;

            case Phase::start_tx:
            case Phase::start_rx:
            case Phase::restart:
            case Phase::refused:
                if ((s1 & i2c_sb) == 0u) {
                    return false;
                }
                if (phase_ == Phase::refused || (phase_ == Phase::restart && (s1 & i2c_af) != 0u)) {
                    return close_refused();
                }
                // EVT5: the address, with the direction bit.
                if (phase_ != Phase::start_tx) {
                    prime_receive();
                    S::data(static_cast<uint8_t>((t_.addr << 1) | 1u));
                    phase_ = Phase::addr_rx;
                } else {
                    S::data(static_cast<uint8_t>(t_.addr << 1));
                    phase_ = Phase::addr_tx;
                }
                return false;

            case Phase::addr_tx:
                if ((s1 & i2c_addr) == 0u) {
                    break;   // unserved(), below the switch
                }
                if (t_.tx_len == 0u) {
                    // The probe: acknowledged, and that was the question.
                    (void)S::clear_addr();
                    S::stop();
                    return finish(i2c_ok);
                }
                if constexpr (has_dma) {
                    // The write half on the transmit engine, the channel
                    // started before DMAEN raises its request, ADDR not yet
                    // cleared and SCL still held; the event line down in the
                    // same store, for dma_isr() to raise at the block's end
                    // (the class comment). The launch cannot refuse.
                    if (t_.dma) {
                        (void)TxEngine::launch(std::span<const uint8_t>(t_.tx.get(), t_.tx_len));
                        S::interrupts(i2c_dmaen, i2c_itevten | i2c_last);
                        (void)S::clear_addr();
                        phase_ = Phase::tx_dma;
                        return false;
                    }
                }
                (void)S::status2();   // STAR1 was read above: this read clears ADDR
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
                return false;   // the event line is down: dma_isr() ends the block

            case Phase::closing:
                // The void write's address acknowledged: ADDR cleared, and
                // the STOP requested behind it goes out.
                if ((s1 & i2c_addr) == 0u) {
                    break;   // unserved(), below the switch
                }
                (void)S::clear_addr();
                return finish(i2c_nack_data);
        }
        return unserved(s1);
    }

    /// The error vector's body - call from i2c1_er's handler and
    /// nowhere else. Every
    /// error ends the tenure with its i2c_bus.hpp code; a NACK is on
    /// the address or on a byte by the phase it landed in. True when
    /// the tenure just completed.
    [[gnu::always_inline]] static bool error_isr() {
        const uint16_t s1 = S::status1();
        const uint16_t errs = s1 & i2c_errors;
        if (errs == 0u) {
            return false;
        }
        S::clear_errors(errs);
        if (phase_ == Phase::idle) {
            return false;
        }
        uint8_t st = i2c_bus_error;
        if ((errs & i2c_af) != 0u && phase_ == Phase::restart) {
            // The last written byte refused, its repeated START already
            // requested (request_restart()): the NACK is the byte's, and
            // the Sr the controller generates anyway is waited for - its
            // SB closes the tenure (close_refused(), the class comment).
            phase_ = Phase::refused;
            return false;
        }
        if ((errs & i2c_af) != 0u && phase_ == Phase::closing) {
            // The void write's address refused too: its STOP is requested.
            return finish(i2c_nack_data);
        }
        if ((errs & i2c_af) != 0u) {
            const bool on_address = phase_ == Phase::addr_tx || phase_ == Phase::addr_rx ||
                                    phase_ == Phase::start_tx || phase_ == Phase::start_rx;
            st = on_address ? i2c_nack_addr : i2c_nack_data;
            S::stop();   // 15.5.2: the host must generate the STOP
        } else if ((errs & i2c_arlo) != 0u) {
            st = i2c_arb_lost;   // the hardware released the bus already
        } else {
            S::stop();   // BERR in master mode: 15.5.1 leaves the abort to us
        }
        if constexpr (has_dma) {
            put_engines_away();
        }
        return finish(st);
    }

    /// The DMA channels' interrupt body - call from BOTH channels'
    /// vectors. The transmit block completing raises the event line and
    /// hands its half back to that vector (the class comment); the receive block completing ends
    /// a read phase, STOP after it unless a one-byte read set it at ADDR.
    /// A transfer error ends the tenure with i2c_dma_fault. INTFR is read
    /// once for both. True when the tenure just completed. It masks nothing. It waits only when a write's completion finds BTF up:
    /// end_behind() polls in this vector, each poll bounded, some 180 us at 100 kHz from a live
    /// client, and no other interrupt enters meanwhile.
    [[gnu::always_inline]] static bool dma_isr() {
        if constexpr (has_dma) {
            const uint32_t intfr = RxEngine::block_flags();
            const uint8_t tx = TxEngine::service(intfr);
            if ((tx & TxEngine::flag_error) != 0u && phase_ != Phase::idle) {
                put_engines_away();
                S::stop();
                return finish(i2c_dma_fault);
            }
            if ((tx & TxEngine::flag_complete) != 0u && phase_ == Phase::tx_dma) {
                // The last byte is in DATAR: DMAEN down and the event line up
                // in one store, then the pump's end - a plain write's BTF on
                // the event line, or, a read to follow, the TxE of the last
                // byte on the buffer line, where the repeated START is
                // requested (transmit_step()). BTF already up says nothing
                // of that byte: end_behind() takes it.
                (void)TxEngine::complete();
                pos_ = t_.tx_len;
                phase_ = Phase::tx;
                if ((S::status1() & i2c_btf) != 0u) {
                    return end_behind();
                }
                S::interrupts(t_.rx_len != 0u ? uint16_t{i2c_itevten | i2c_itbufen} : i2c_itevten,
                              i2c_dmaen | i2c_last);
            }
            const uint8_t rx = RxEngine::service(intfr);
            if ((rx & RxEngine::flag_error) != 0u && phase_ != Phase::idle) {
                put_engines_away();
                S::stop();
                return finish(i2c_dma_fault);
            }
            if ((rx & RxEngine::flag_complete) != 0u && phase_ == Phase::rx_dma) {
                S::dma(false, false);
                if (t_.rx_len != 1u) {
                    S::stop();   // a one-byte read's STOP stands since its ADDR
                }
                return finish(i2c_ok);
            }
        }
        return false;
    }

    /// The classic bus unstick: nine SCL pulses and a STOP, by hand,
    /// open-drain, with the pads reclaimed from the peripheral for the
    /// duration. recover() fixes the peripheral, this fixes the wire.
    /// From main or the arbiter with no tenure in flight; it spins half
    /// a standard-mode bit per edge, a few hundred microseconds at most.
    /// Returns the pulses it took a stuck client to release SDA (0 =
    /// the wire was never stuck), i2c_unstick_clock_held when SCL read low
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
    /// is refused once the pulses began while the STK runs: a crystal's failure under them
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
        S::clear_errors(i2c_errors);
        // The STOP made by hand is seen by the instance's own slave half,
        // which raises STOPF with nothing in flight (measured); cleared
        // here, its sequence's two halves (15.10.6).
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

    /// Put the engine back where start() is legal - the verb a timed
    /// I2cBus calls on a tenure that never answered: the engines put
    /// away, SWRST pulsed (the chapter's own verb for a controller
    /// stuck BUSY), the timing rewritten, PE back. The WIRE stays the
    /// application's (unstick()).
    static bool recover() {
        Pfic::disable(S::event_irq());
        Pfic::disable(S::error_irq());
        if constexpr (has_dma) {
            put_engines_away();
        }
        phase_ = Phase::idle;
        S::buffer_interrupt(false);
        reset_block();
        [[maybe_unused]] static constexpr NeedsVector<static_cast<uint32_t>(S::event_irq())>
            vector_need_event{};   // util/vector_need.hpp
        Pfic::enable(S::event_irq());
        [[maybe_unused]] static constexpr NeedsVector<static_cast<uint32_t>(S::error_irq())>
            vector_need_error{};   // util/vector_need.hpp
        Pfic::enable(S::error_irq());
        return true;
    }

    /// Hand the instance back: the engines' channels stopped, both vectors
    /// off, PE cleared, the gate closed, the pads floating. Main context.
    /// It first waits, bounded by stop_drain_us as start() is, for the STOP
    /// the last tenure requested to reach the wire: most tenures are
    /// reported complete before their STOP is out, and pads given back in those
    /// microseconds let SDA and SCL rise together, which is no STOP
    /// condition (docs/ch32v00x/i2c.md, "A tenure completes before its STOP
    /// is on the wire"). When the bound runs out - a target holding SCL low
    /// that long - the block is disabled anyway and that STOP never goes
    /// out; nothing reports it.
    static void release() {
        (void)wait_for_us([] { return !S::stopping(); }, stop_drain_us);
        if constexpr (has_dma) {
            TxEngine::stop();
            RxEngine::stop();
        }
        Pfic::disable(S::event_irq());
        Pfic::disable(S::error_irq());
        S::disable();
        // No reset here: the next init() starts from the reset line, before
        // it configures and before it arms a channel (docs/design/dma.md,
        // the release contract). This block's own request, raised by a read
        // stalled over a dead channel, measured not to outlive its gate,
        // where a timer's compare request does (docs/ch32v00x/i2c.md); the
        // pulse at init() withdraws one either way.
        S::bus_clock(false);
        SclPin::release();
        SdaPin::release();
        phase_ = Phase::idle;   // released, the host vetoes no clock round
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

    /// `restart`: the repeated START requested behind the last written
    /// byte, SB not yet seen - the phase in which a NACK is that byte's.
    /// `refused`: that NACK taken, the Sr still coming; `closing`: the
    /// void write that ends a refused tenure, its address out and its STOP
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
    }(), "brio I2cHost: the DMA engines must carry uint8_t elements");

    /// The one exit: the status set, the phase idled, and the event line
    /// dropped with the buffer one, in one store. A STOP requested at BTF
    /// leaves BTF standing until the condition goes out on the wire
    /// (15.10.6: the hardware clears it "after initiating a start or stop
    /// event"), and with the line up that is a vector re-entered for
    /// nothing until then - measured, one entry at 400 kHz and two at
    /// 100 kHz on every write tenure.
    static bool finish(uint8_t st) {
        status_ = st;
        phase_ = Phase::idle;
        S::interrupts(0, i2c_itevten | i2c_itbufen);
        return true;
    }

    /**
     * The event flags the address phases (addr_tx, addr_rx, closing) do
     * not serve. With ITEVTEN alone - ITBUFEN is down from the START to
     * the ADDR, so TxE and RxNE do not interrupt there - the event vector
     * is entered by SB, ADDR, ADD10, STOPF and BTF (15.7, figure 15-8).
     * STOPF is the slave half's and is cleared above every phase; ADDR is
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
     * and the event and buffer enables down (finish()). No engine block is
     * in flight in an address phase - the transmit block starts at the
     * write's ADDR and has ended before a repeated START is requested, the
     * receive block starts at the read's ADDR - so there is nothing to put
     * away.
     *
     * THE CASE IT EXISTS FOR IS ADD10. This machine has no addressing
     * mode of its own as a controller: the byte written at SB decides,
     * and one of the form 1111 0xx0 is sent as a 10-bit header - ADD10
     * where a 7-bit address raises ADDR, the controller waiting for the
     * second address byte (15.3) - which is a 7-bit address of 0x78 to
     * 0x7B: CTLR1 and OADDR1 carry no controller addressing mode, so the
     * header can only be told by its pattern, as on the STM32F1's peripheral
     * the chapter follows. On this part no suite reaches this branch
     * (docs/ch32v00x/i2c.md lists it as not bench-verified, and
     * docs/ch32vx03/i2c.md has the measurement on the CH32V303's same
     * machine). start() refuses those addresses
     * before the wire (i2c_address_in_range), so this branch is the
     * engine's own guarantee and not the contract: whatever stands in the
     * address phase, the vector ends the tenure instead of spinning on it.
     * The STOP goes out at once - "after the current byte transfer"
     * (15.10.1), and the header's transfer is over.
     *
     * ADD10 IS CLEARED BY A DATAR STORE MADE AFTER THE STOP REQUEST.
     * 15.10.6's table names a STAR1 read followed by a CTLR1 write, 15.3's
     * text a DATAR write of the second address byte. The CH32V303's
     * chapter says the same, and there the STOP alone - a STAR1 read and a
     * CTLR1 write - left ADD10 standing and the next tenure's START never
     * came out, while the store behind the STOP cleared it with no byte on
     * the wire (measured, docs/ch32vx03/i2c.md). Not measured on this part.
     * The stored byte stays in DATAR, and the next tenure's address replaces
     * it at SB.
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

    /// EVT8_1 and EVT8 in the entry that cleared ADDR (the file header). The
    /// first byte goes straight through the data register into the empty
    /// shifter, and one read of STAR1, not a loop, asks whether TxE is up
    /// again: then the data register takes the second byte, or a one-byte
    /// index before a read has its repeated START requested. A TxE not seen
    /// leaves that step to the buffer vector, raised whenever a byte or a
    /// repeated START remains; a write whose bytes are all in ends on BTF
    /// with that vector never raised.
    [[gnu::always_inline]] static bool first_bytes() {
        const uint8_t* const tx = t_.tx.get();
        const uint8_t len = t_.tx_len;
        uint8_t pos = 1;
        phase_ = Phase::tx;
        S::data(tx[0]);
        if (S::flag(i2c_txe)) {
            if (len != 1u) {
                S::data(tx[1]);
                pos = 2;
            } else if (t_.rx_len != 0u) {
                phase_ = Phase::restart;   // the buffer vector is down already
                S::start();
                return false;
            }
        }
        pos_ = pos;
        if (pos < len || t_.rx_len != 0u) {
            S::buffer_interrupt(true);
        }
        return false;
    }

    /**
     * The transmit block's completion with BTF up. 15.3 clears BTF by a read of
     * STAR1 followed by a store into DATAR, and a channel's store has no read
     * before it: once the channel has fallen behind a byte's end BTF stays up
     * across the block's remaining bytes, whose stores do let SCL go (measured:
     * STAR1 0x0004, BTF with TxE down, the last byte still in DATAR). The same
     * flag comes from this vector served after the last byte's end. So here BTF
     * proves nothing about the last byte, and on the event line it is a level
     * that would re-enter the vector until a START or a STOP clears it.
     *
     * The end is therefore waited for in this entry with the event line down,
     * about two bytes at most from a live client (180 us at 100 kHz, 45 at 400),
     * each wait bounded by wait_until(). TxE says the last byte is in the shifter,
     * and a STOP or a repeated START requested then goes out behind it (15.10.1).
     * A plain write waits for the STOP to leave CTLR1, which it does once on the
     * wire, and only then is AF the last byte's verdict: a refusal is
     * i2c_nack_data, and the error vector behind this entry finds nothing in
     * flight. A read to follow waits for SB, and the event line carries on from
     * there as the pump's does (`restart`), a refusal taken by the error vector. A
     * client holding SCL past a bound ends the tenure i2c_dma_fault, the
     * verdict unknown. Cold, and reached only behind a late channel or a late vector.
     */
    [[gnu::noinline, gnu::cold]] static bool end_behind() {
        S::interrupts(0, i2c_dmaen | i2c_last);
        const bool in_shifter = wait_until([] { return S::flag(i2c_txe); });
        if (in_shifter && t_.rx_len != 0u) {
            phase_ = Phase::restart;
            S::start();
            if (wait_until([] { return S::flag(i2c_sb); })) {
                S::interrupts(i2c_itevten, 0);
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

    /// EVT8 on the buffer vector, and EVT8_2 on the event vector. A plain
    /// write drops the buffer vector with its last byte and ends on BTF; a
    /// read half to follow keeps it, and the TxE that says the last byte
    /// went into the shifter - or one served later, with BTF up - requests
    /// the repeated START (the class comment).
    [[gnu::always_inline]] static bool transmit_step(uint16_t s1) {
        if ((s1 & i2c_txe) == 0u) {
            return false;   // BTF implies TxE
        }
        if (pos_ < t_.tx_len) {
            S::data(t_.tx.get()[pos_]);
            ++pos_;
            if (pos_ >= t_.tx_len && t_.rx_len == 0u) {
                S::buffer_interrupt(false);   // BTF carries the end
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

    /// The repeated START of a write-then-read, requested while the last
    /// written byte is still in the shifter: the controller generates it at
    /// the end of that byte (15.10.1's START bit). The buffer vector goes
    /// down first, the TxE that brought this here having no more to say.
    [[gnu::always_inline]] static void request_restart() {
        S::interrupts(0, i2c_itbufen);
        phase_ = Phase::restart;
        S::start();
    }

    /// EVT5 of the Sr behind a refused last byte: the address with the
    /// WRITE bit, which clears SB, and STOP requested behind it - "after the
    /// current byte transfer" (15.10.1) - so the wire carries a void write
    /// and the controller is left as a plain write leaves it. AF is cleared
    /// here too, for the case in which this vector saw it first.
    [[gnu::always_inline]] static bool close_refused() {
        S::clear_errors(i2c_af);
        S::data(static_cast<uint8_t>(t_.addr << 1));
        S::stop();
        phase_ = Phase::closing;
        return false;
    }

    /// The ACK/POS arrangement the read phase's length wants, set
    /// BEFORE the address goes out (15.3's receive procedures). A read of two
    /// has POS on the pump and on the channel alike (15.10.1's note on POS).
    static void prime_receive() {
        if (t_.rx_len == 2u) {
            S::pos(true);
            S::ack(true);
        } else {
            S::ack(t_.rx_len != 1u);
        }
    }

    /// EVT6 on a read: the procedure by count.
    static bool begin_receive() {
        if constexpr (has_dma) {
            if (dma_serves_rx()) {
                // DMAEN - with LAST from three bytes, the block's last byte
                // NACKed; a pair's NACK is POS with ACK cleared behind ADDR's
                // clear, and a single byte's is ACK cleared before the address
                // (prime_receive()) - and the event line down, in one
                // store: dma_isr() ends the phase and the event
                // vector has nothing to serve in it, while over a channel
                // that does not serve its request RxNE and BTF would stand
                // and re-enter it for ever, the thread and the bus's
                // timeout starved. The error line stays. The launch cannot
                // refuse (the class comment).
                const uint16_t last = t_.rx_len > 2u ? i2c_last : uint16_t{0};
                S::interrupts(static_cast<uint16_t>(i2c_dmaen | last),
                              static_cast<uint16_t>(i2c_itevten | (i2c_last & ~last)));
                (void)RxEngine::start(std::span<uint8_t>(t_.rx.get(), t_.rx_len));
                (void)S::clear_addr();
                if (t_.rx_len == 1u) {
                    S::stop();   // 15.3's one-byte procedure: STOP right after ADDR
                } else if (t_.rx_len == 2u) {
                    S::ack(false);   // the note on POS: right after ADDR's clear
                }
                phase_ = Phase::rx_dma;
                return false;
            }
        }
        pos_ = 0;
        if (t_.rx_len == 1u) {
            // ACK is already clear (prime_receive): clear ADDR, then STOP
            // at once; the byte lands on RxNE.
            (void)S::clear_addr();
            S::stop();
            phase_ = Phase::rx;
            S::buffer_interrupt(true);
            return false;
        }
        if (t_.rx_len == 2u) {
            // POS and ACK were set: clear ADDR, then ACK off - the NACK
            // lands on the second byte; one BTF delivers both.
            (void)S::clear_addr();
            S::ack(false);
            phase_ = Phase::rx;
            return false;
        }
        (void)S::clear_addr();
        phase_ = Phase::rx;
        S::buffer_interrupt(t_.rx_len > 3u);   // RxNE while more than three remain
        return false;
    }

    /// The receive pump, per the count's procedure.
    [[gnu::always_inline]] static bool receive_step(uint16_t s1) {
        uint8_t* out = t_.rx.get();
        if (t_.rx_len == 1u) {
            if ((s1 & i2c_rxne) == 0u) {
                return false;
            }
            out[0] = S::data();
            return finish(i2c_ok);
        }
        if (t_.rx_len == 2u) {
            if ((s1 & i2c_btf) == 0u) {
                return false;
            }
            S::stop();
            out[0] = S::data();
            out[1] = S::data();
            S::pos(false);
            return finish(i2c_ok);
        }
        const uint8_t remaining = static_cast<uint8_t>(t_.rx_len - pos_);
        if (remaining > 3u) {
            if ((s1 & i2c_rxne) != 0u) {
                out[pos_] = S::data();
                ++pos_;
                if (t_.rx_len - pos_ == 3u) {
                    S::buffer_interrupt(false);   // BTF from here on
                }
            }
            return false;
        }
        if ((s1 & i2c_btf) == 0u) {
            return false;
        }
        if (remaining == 3u) {
            // N-2 in DATAR, N-1 in the shifter: NACK the one to come,
            // read N-2, which lets N in.
            S::ack(false);
            out[pos_] = S::data();
            ++pos_;
            return false;
        }
        // remaining == 2: N-1 in DATAR, N in the shifter.
        S::stop();
        out[pos_] = S::data();
        ++pos_;
        // N's RxNE follows N-1's read, N being in the shifter already, so a
        // client holding SCL cannot hold it back. It is waited for here,
        // inside the vector, up to wait_until()'s 100 000 polls. If the bound
        // runs out the tenure ends i2c_bus_error with N unread and the
        // buffer's last byte left as it was: no read of DATAR stands for a
        // byte that did not come.
        if (!wait_until([] { return S::flag(i2c_rxne); })) {
            return finish(i2c_bus_error);
        }
        out[pos_] = S::data();
        ++pos_;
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
            if (phase_ == Phase::tx_dma) {
                (void)TxEngine::abandon();
            } else if (phase_ == Phase::rx_dma) {
                RxEngine::stop();
            }
            S::dma(false, false);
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
    /// leave the wire. A STOP takes a bit period; what can hold it longer is a
    /// slow client stretching the clock after the last acknowledge while
    /// it digests a write, and five milliseconds, a fifth of SMBus's 25 ms
    /// clock-low limit, is the bound. What start() spends here is the
    /// kernel dispatch's time, which is why it is bounded at all.
    static constexpr uint16_t stop_drain_us = 5'000;

    /// How long start() then waits for BUSY to clear, and watches the lines
    /// while it does: our STOP seen by the bus takes a moment, a bit at
    /// 100 kHz, and another controller's traffic takes longer. A hundred
    /// microseconds is twice SMBus's 50 us ceiling on a clock's high phase,
    /// so a clock within that ceiling shows a low line inside the bound.
    static constexpr uint16_t bus_free_us = 100;

    /// The least a poll of wait_for_us() can take: its loop is more than
    /// eight instructions, a peripheral load among them, on a core that
    /// retires one a cycle at most. The poll budget below rests on it.
    static constexpr uint32_t poll_min_cycles = I2cWire<n, pins>::poll_min_cycles;

    /// Poll `pred` for at least `us` microseconds; true as soon as it holds.
    /// The first look is here, in line and on no counter: the path that
    /// finds the bus free costs that one read.
    template <typename Pred>
    [[gnu::always_inline]] static bool wait_for_us(Pred pred, uint16_t us) {
        return pred() || poll_for_us(pred, us);
    }

    /// The time on the STK's counter (RM 6.5.4), which runs at HCLK from
    /// Ticker::init() on, in main and in a handler, masked or not: each poll
    /// adds what the counter moved since the last, and where it
    /// restarted from zero what it counted since: at the compare that leaves
    /// out the few cycles between the last poll and the restart, and at a
    /// commit of the ticker - a crystal's failure, which zeroes the count
    /// anywhere in a period - it credits nothing that did not run. The bound may span many ticks. A
    /// gap of a whole period or more between two polls, a handler that long,
    /// is lost from the sum and the wait ends later, never earlier. THE
    /// BUDGET is what ends it where the counter does not move, before
    /// Ticker::init(): it allows the time asked at poll_min_cycles a poll,
    /// so it cannot run out first while the counter runs, and a program that
    /// calls start() before the ticker waits longer than asked, by the
    /// poll's real length over poll_min_cycles (docs/ch32v00x/i2c.md has it
    /// measured). Out of line and cold, reached only on a bus not free, with
    /// every call of its poll inlined, since the poll's length is the watch's
    /// resolution (wait_bus_free()).
    template <typename Pred>
    [[gnu::always_inline]] static bool poll_for_us(Pred pred, uint16_t us) {
        return Wire::poll(pred, us * core_rate_.cycles_per_us);
    }

    /**
     * BUSY found up at start(): the wait for it, with both lines watched
     * through the whole bound, and 15.10.1's own case at its end. SWRST
     * "can reset the I2C module when the stop condition is not detected on
     * the bus but the bus bit is 1", and the same paragraph asks first that
     * "the pin of the I2C bus is released and the bus is idle". One read
     * cannot say that: both lines read high at some instant of a tenure
     * another controller is clocking, in SCL's high phase on a 1. So the
     * reset is taken only when BUSY stood for the whole of bus_free_us and
     * no read in that time found either line low. A low phase shorter than
     * a poll can fall between two reads; the bound spans many polls and a
     * tenure many low phases (docs/ch32v00x/i2c.md derives what that can
     * miss). Cold, and it writes nothing unless it resets.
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
        const uint8_t wire = Wire::judge(uint32_t{bus_free_us} * core_rate_.cycles_per_us);
        if (wire != Wire::stood_idle) {
            return wire;
        }
        reset_block();
        ++unwedged_;
        return i2c_ok;
    }

    /// SWRST pulsed and everything it takes put back: it clears CTLR1, the
    /// enable with it, CTLR2's FREQ and enables, and the timing (measured,
    /// docs/ch32v00x/i2c.md). At rest the error line alone, as init() leaves
    /// it.
    static void reset_block() {
        S::software_reset();
        S::timing(table_[static_cast<uint8_t>(applied_)]);
        S::enable();
        S::ack(false);
        S::interrupts(i2c_iterren, i2c_itevten | i2c_itbufen);
    }

    template <typename Pred>
    static bool wait_until(Pred pred) {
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

    /// The tenure's own copy of the Request's fields its entries read.
    struct Tenure {
        Borrowed<const uint8_t, Lease::reply> tx;
        Borrowed<uint8_t, Lease::reply> rx;
        uint8_t addr;
        uint8_t tx_len;
        uint8_t rx_len;
        bool dma;   ///< the request named I2cEngine::dma (written where engines are bound)
    };
    static inline Tenure t_{};
    static inline uint8_t pos_ = 0;
    static inline volatile Phase phase_ = Phase::idle;
    static inline volatile uint8_t status_ = i2c_ok;   ///< written by the vectors, read by the thread
    static inline I2cSpeed applied_ = I2cSpeed::standard_100k;
    static inline uint16_t unwedged_ = 0;
    static inline I2cDuty duty_ = I2cDuty::ratio_2;
    static inline uint32_t pclk_hz_ = 0;
    static inline I2cTiming table_[i2c_speed_count]{};
    static inline bool valid_[i2c_speed_count]{};
    /// The core's rate at the last commit: poll_for_us()'s. A crystal's
    /// failure leaves the core at that rate or below it - the HSI is never
    /// faster than the root it replaces (DynamicClock::failure_isr() checks
    /// it), over the same divider - so a fall only lengthens those bounds.
    static inline DelayRate core_rate_{};
    /// unstick()'s half-bit wait, bound by init() to its clock
    /// (qingke/delay.hpp's delay_bound); every wait refused until then.
    static inline DelayBound wait_ = &delay_unbound;
};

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

/// What a client is beyond its addresses. `no_stretch` gives up the clock
/// stretch (NOSTRETCH, 15.10.1), and with it the guarantee against OVR.
/// `interrupts` false leaves the three enables and the two PFIC lines
/// down for a polled client, which is what an instrument that must spend
/// a commanded hold inside a tenure needs: the flags then belong to the
/// loop alone.
struct I2cClientOptions {
    bool no_stretch = false;
    bool interrupts = true;
};

/**
 * I2cClient<n, pins>
 *
 * The target side. The peripheral matches the own address(es), ACKs it,
 * raises ADDR and stretches SCL until the sequence that clears it runs
 * (15.4); every byte then comes on RxNE or is asked for on TxE, with
 * the clock stretched while the flag stands unless NOSTRETCH. A read
 * tenure ends with the host's NACK (AF, on the error vector); a write
 * tenure with STOPF.
 *
 *   BRIO_CH32_VECTOR(i2c1_ev_handler) { act(Peer::service()); }
 *   BRIO_CH32_VECTOR(i2c1_er_handler) { act(Peer::error_service()); }
 */
template <uint8_t n, I2cPins pins = i2c1_default_pins>
class I2cClient {
    using S = I2c<n>;

    static_assert(i2c_pins_valid(pins),
                  "brio I2cClient: these I2C pads are not a bus - SCL and SDA must both "
                  "be named and distinct");
    static_assert(i2c_pins_bonded(pins),
                  "brio I2cClient: this part's package does not bring out both pads of that "
                  "column alone on their pins (parts/<part>.hpp's port_pins and port_twinned)");

    using SclPin = Pin<pins.scl.port, pins.scl.pin>;
    using SdaPin = Pin<pins.sda.port, pins.sda.pin>;

public:
    I2cClient() = delete;

    using Resource = S;
    static constexpr I2cPins pin_pads = pins;

    /// Bring the instance up as a bus target. FREQ must still state the
    /// bus clock (the peripheral's own timing needs it even as a
    /// target), so the same 8 MHz floor applies. The enables are raised
    /// only for a client on its vectors (`I2cClientOptions`).
    template <typename Clock>
    static bool init(Clock clock, const I2cAddressConfig& addr, const I2cClientOptions& opts = {}) {
        Pfic::disable(S::event_irq());
        Pfic::disable(S::error_irq());
        S::bus_clock(true);
        S::reset();
        Afio::remap_i2c1(pins.remap);
        const auto t = i2c_timing_for(clock_hz(clock), I2cSpeed::standard_100k);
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
        if (opts.interrupts) {
            S::event_interrupt(true);
            S::buffer_interrupt(true);
            S::error_interrupt(true);
            Pfic::enable(S::event_irq());
            Pfic::enable(S::error_irq());
        }
        return true;
    }

    // ---- the protocol surface, polled -----------------------------------------

    /// An address match is pending (SCL held meanwhile, unless
    /// NOSTRETCH).
    static bool addressed() { return S::flag(i2c_addr); }
    /// Answer the match and release the clock: EVT1's STAR1-then-STAR2
    /// read. Returns true when the host reads (this side transmits).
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
    /// The host refused a byte this client gave: the end of a read
    /// tenure (15.5.2: the hardware released the bus).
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
     * discards it; a PE cycle does - with PE clear the hardware clears
     * TxE, RxNE, BTF, ADDR, STOPF and the error flags (15.10.6) and ACK
     * (15.10.1), while CTLR2, OADDR1, OADDR2 and CKCFGR keep what they
     * hold - so the addresses and the timing survive and only the loaded
     * byte is lost. ACK comes back AS IT WAS (I2c::pe_cycle()): a client
     * told acknowledge(false) stays deaf to its address after a flush
     * until the program says otherwise.
     *
     * True when there was a byte to drop; false when DATAR was already
     * empty (TxE standing). Asked at the moment after the host's closing
     * NACK, where the question is real: TxE is a transmitter's flag, and
     * a client nobody is reading says nothing about DATAR through it.
     */
    static bool flush() {
        if (S::flag(i2c_txe)) {
            return false;
        }
        S::pe_cycle();
        return true;
    }

    // ---- the ISR bodies -----------------------------------------------------

    /// The event vector's body: one event per call, the flag consumed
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
        const uint16_t errs = s1 & i2c_errors;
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
static_assert(i2c_scl_hz(48'000'000UL, *i2c_timing_for(48'000'000UL, I2cSpeed::standard_100k)) == 100'000UL);
static_assert(i2c_scl_hz(48'000'000UL, *i2c_timing_for(48'000'000UL, I2cSpeed::fast_400k)) == 400'000UL);
// Rounded UP: at 24 MHz fast mode wants 20; at 8 MHz, 6.67 -> 7 (381 kHz).
static_assert(i2c_timing_for(8'000'000UL, I2cSpeed::fast_400k)->ckcfgr == (i2c_fs | 7u));
static_assert(i2c_scl_hz(8'000'000UL, *i2c_timing_for(8'000'000UL, I2cSpeed::fast_400k)) == 380'952UL);
// The window: below 8 MHz nothing is legal (15.10.2).
static_assert(!i2c_timing_for(6'000'000UL, I2cSpeed::standard_100k).has_value());
static_assert(!i2c_timing_for(3'000'000UL, I2cSpeed::fast_400k).has_value());
static_assert(i2c_timing_for(8'000'000UL, I2cSpeed::standard_100k)->ckcfgr == 40u);

static_assert(i2c_pins_valid(i2c1_default_pins) && i2c_pins_valid(i2c1_pins_for(1)));
// Each part's remap table (afio.hpp): code 1 is PD1/PD0 on both.
static_assert(i2c1_pins_for(1).scl == Pad{'D', 1} && i2c1_pins_for(1).sda == Pad{'D', 0});
static_assert(device::part == Ch32Part::v003 ? i2c1_pins_for(2).sda == Pad{'C', 6}
                                             : i2c1_pins_for(5).sda == Pad{'D', 1});
static_assert(!i2c_pins_valid(I2cPins{.scl = {'C', 2}, .sda = {'C', 2}}));
static_assert(i2c_address_config_valid(I2cAddressConfig{.own = 0x48}));
static_assert(!i2c_address_config_valid(I2cAddressConfig{.own = 0x80}));
static_assert(!i2c_address_config_valid(I2cAddressConfig{.own = 0x123, .ten_bit = true, .second = 0x10}));
static_assert(i2c_address_config_valid(I2cAddressConfig{.own = 0x123, .ten_bit = true}));

} // namespace brio
