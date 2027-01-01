/*
 * fdcan_v1.hpp
 *
 * ST's FDCAN block, version 1: what a program uses to be a CAN or CAN FD
 * node - the bit timing computed from the clock and the rate asked, frames
 * put and read through FIFOs, the filters, and the loop-back modes that run
 * the whole thing with no transceiver and no second node. The block is ST's
 * arrangement of the Bosch M_CAN core with a message RAM of a fixed layout.
 * The STM32G0B1 and G0C1, the STM32G4 and the STM32H5 carry it, and one
 * driver serves them: a template over the chip's table
 * (FdcanV1Chip below). A program includes its family's header
 * (brio/stm32g0/fdcan.hpp, brio/stm32g4/fdcan.hpp, brio/stm32h5/fdcan.hpp)
 * and uses the names that header gives:
 *
 *   Fdcan<n>             one CAN module: every register, the message RAM it
 *                        reads and writes, the INIT/CCE state machine that
 *                        gates the whole configuration, the filters, the two
 *                        receive FIFOs, the three transmit buffers, the
 *                        transmit event FIFO, the timestamp and timeout
 *                        counters, the error machine and the two interrupt
 *                        lines;
 *   FdcanPad<sel>        one pad handed to FDCANn_RX or FDCANn_TX.
 *
 * The smallest use, one module in internal loop-back, storing one
 * identifier and sending a frame to itself, on a chip whose FDCAN kernel
 * clock is 64 MHz:
 *
 *   using Can = brio::Fdcan<1>;
 *   constexpr brio::FdcanConfig cfg{
 *       .nominal = *brio::fdcan_bit_timing_for(64'000'000, 500'000, 875),
 *       .mode = brio::FdcanMode::internal_loop_back,
 *       .non_matching_standard = brio::FdcanNonMatching::reject,
 *       .non_matching_extended = brio::FdcanNonMatching::reject,
 *       .standard_filters = 1,
 *   };
 *   Can::bus_clock(true);
 *   Can::reset();                            // one reset for every module
 *   (void)Can::kernel_clock(brio::FdcanClock::pclk);   // the family's sources
 *   Can::enter<cfg>();                       // RAM, timing, modes; INIT kept
 *   Can::standard_filter(0, {.type = brio::FdcanFilterType::classic,
 *                            .action = brio::FdcanFilterAction::store_fifo0,
 *                            .id1 = 0x123, .id2 = 0x7FF});
 *   Can::start();                            // INIT cleared, on the bus
 *   (void)Can::tx_put({.id = 0x123, .length = 2, .data = {0xCA, 0xFE}});
 *   ...
 *   brio::FdcanFrame got;
 *   if (Can::rx_read(0, got)) { ... }        // later: the frame has come back
 *
 * No task is built here. A CAN bus active object (an object the kernel
 * serves one event at a time, each handler run to completion from the
 * main loop) and the policy that goes with it are a util design question
 * (docs/design/can.md), and `FdcanFrame` below is deliberately this
 * block's own and says so.
 *
 * Section numbers are RM0440's (STM32G4); 44.x.n is 36.x.n in RM0444
 * (STM32G0) and 60.x.n in RM0481 (STM32H5).
 *
 * Who calls what. Configuration is setup's, in main(): `enter()`,
 * `start()` and `stop()` go through `init_mode()`, which waits, bounded
 * (`sync_spins` reads of CCCR), for the INIT bit to cross into the kernel
 * clock's domain and reports false when it does not; every other verb
 * returns at once. Frames move by copy: `tx_put()` writes the caller's
 * FdcanFrame into the message RAM and the caller's storage is free when
 * it returns; `rx_read()` copies an element out into the caller's
 * frame and acknowledges it. The registers are plain bus reads and
 * writes with no read-modify-write hazard between a handler and the
 * loop except in CCCR, IE and ILS, which are read-modify-written here:
 * configure in setup, and treat IR (cleared by writing ones) and the
 * acknowledge registers as the only registers a handler touches. The two
 * interrupt bodies, `isr0()` and `isr1()`, are the vectors', and each
 * clears exactly the flags it returns; what to do with a served flag is
 * the program's handler's. Nothing in this file masks interrupts. Two
 * registers destroy what they report when read - PSR sets LEC and DLEC to
 * 7 and clears RESI, RBRS, REDL and PXE, ECR clears CEL - so `status()`
 * and `error_counters()` read each of them exactly once per call and hand
 * back the whole decoded picture.
 *
 * Six facts of the block shape everything below.
 *
 * 1. One clock, one reset, one divider for every instance of the chip. The
 *    gate, the reset and the kernel clock's selector are the RCC's and the
 *    table's; the divider, CKDIV, is FDCAN1's register and divides the
 *    kernel clock for all (44.4.37's note). So `reset()` asked for through
 *    one instance takes the others down with it.
 *
 * 2. INIT and CCE are the whole configuration gate (44.3.4). A
 *    protected register is writable only with CCCR.INIT and CCCR.CCE
 *    both set, so every configuring verb here is a refusal outside that
 *    state: false, and nothing written. Three corollaries the chapter
 *    states and this file enforces: CCE can only be set while INIT is set
 *    and is cleared by hardware when INIT is cleared; setting CCE resets
 *    eight status registers and holds both handlers idle; and TXBAR/TXBCR
 *    are writable only with CCE clear, which is why requesting a
 *    transmission is not a configuring verb. INIT itself crosses a clock
 *    domain: 44.4.6's note says to read it back before writing it again,
 *    so `init_mode()` waits, bounded, and reports.
 *
 * 3. The message RAM is a fixed map and its content at reset is
 *    undefined (44.3.6): 212 words per instance, described in
 *    brio/st/regs/fdcan_v1.hpp. Nothing in the silicon clears it, so
 *    `enter()` zeroes the instance's words before it configures anything.
 *    The RAM is ordinary memory to the core, which is what makes an
 *    element codec possible - and what makes 44.3.7's warning real:
 *    reading an element out of turn is legal, acknowledging it is not.
 *
 * 4. The loop-back modes need no transceiver. External loop-back
 *    (TEST.LBCK alone) feeds the transmitter back to the receiver
 *    inside, ignores acknowledge errors and still drives the transmit
 *    pad; internal loop-back (LBCK + CCCR.MON) disconnects the receive pin
 *    and holds the transmit one recessive. TEST.TX = 01 puts the sample
 *    point on the transmit pad, which turns a pad into a bit-rate meter.
 *    Writing the test register at all needs CCCR.TEST, and clearing
 *    CCCR.TEST returns the whole register to its reset value (44.4.4).
 *
 * 5. The interrupt line select is seven groups and not one bit a flag
 *    (44.4.17), so `interrupt_line()` speaks groups and `fdcan_group_of()`
 *    says which group a flag belongs to. A family may put several outputs
 *    on one vector, so each body returns the mask it served, clears exactly
 *    that, and a handler calls every body that can be on the line.
 *
 * 6. A refusal is always a `false` with nothing written, and `enter()`
 *    has a compile-time twin whose static_assert names the rule that was
 *    broken. `fdcan_config_valid()` is the one place the chapter's
 *    configuration rules are written down.
 */

#pragma once

#include <stddef.h>
#include <stdint.h>

#include <concepts>
#include <optional>

#include "st/chip.hpp"
#include "st/regs/fdcan_v1.hpp"
#include "util/can.hpp"
#include "util/register.hpp"

namespace brio {

// =============================================================================
// The protocol arithmetic - a property of CAN, not of an instance
// =============================================================================

/// FDCAN_CKDIV.PDIV (44.4.37): the SUBSYSTEM's kernel-clock divider,
/// /1 and then the even numbers to /30. The value is the code, the
/// divisor is `fdcan_divider_value()`.
enum class FdcanClockDivider : uint8_t {
    div1 = 0, div2 = 1, div4 = 2, div6 = 3, div8 = 4, div10 = 5,
    div12 = 6, div14 = 7, div16 = 8, div18 = 9, div20 = 10, div22 = 11,
    div24 = 12, div26 = 13, div28 = 14, div30 = 15,
};

/// What the code divides by. Code 0 is /1; every other code n is /2n.
constexpr uint8_t fdcan_divider_value(FdcanClockDivider d) {
    const uint8_t code = static_cast<uint8_t>(d);
    return code == 0u ? 1u : static_cast<uint8_t>(2u * code);
}

/// The operating mode a configuration asks for (44.3.4). `restricted`
/// is ASM alone; the two loop-backs are TEST.LBCK, the internal one
/// with CCCR.MON beside it.
enum class FdcanMode : uint8_t {
    normal,               ///< event-driven CAN, the reset behaviour
    bus_monitor,          ///< MON: receives and acknowledges nothing, TX held recessive
    restricted,           ///< ASM: receives and acknowledges, never sends a dominant bit
    external_loop_back,   ///< TEST.LBCK: own frames received, ack errors ignored, TX PAD DRIVEN
    internal_loop_back,   ///< TEST.LBCK + MON: RX pin disconnected, TX pad held recessive
};

/// CCCR.FDOE and CCCR.BRSE, the two knobs of 44.3.6's table of frame formats as one choice.
enum class FdcanFd : uint8_t {
    off = 0,                    ///< classic CAN only; FDF and BRS in a Tx element are ignored
    on = 1,                     ///< FDOE: FD frames, one bit rate throughout
    on_with_bit_rate_switch = 2 ///< FDOE + BRSE: a Tx element's BRS switches to the data timing
};

/// FDCAN_TEST.TX[1:0] (44.4.4): what drives the FDCANn_TX pad.
enum class FdcanTxPin : uint8_t {
    core = 0,           ///< the CAN core's serial output (the reset value)
    sample_point = 1,   ///< the sample point signal: the bit-rate meter of a board with no bus
    dominant = 2,
    recessive = 3,
};

/// FDCAN_TSCC.TSS. Codes 00 and 11 both mean "always zero" (44.4.8).
enum class FdcanTimestamp : uint8_t {
    off = 0,            ///< the counter reads 0x0000
    internal = 1,       ///< incremented every TCP CAN bit times
    external_tim3 = 2,  ///< TIM3's counter, tim3_cnt[15:0]: the one external source
};

/// FDCAN_TOCC.TOS: what starts and reloads the timeout counter.
enum class FdcanTimeoutMode : uint8_t {
    continuous = 0,
    tx_event_fifo = 1,
    rx_fifo0 = 2,
    rx_fifo1 = 3,
};

/// RXGFC.ANFS / RXGFC.ANFE: what happens to a frame no filter matched.
/// Codes 10 and 11 both reject (44.4.19).
enum class FdcanNonMatching : uint8_t {
    fifo0 = 0,
    fifo1 = 1,
    reject = 2,
};

/// A standard filter element's SFT (44.3.11). `disabled` is 11, which
/// the chapter says behaves exactly like SFEC = 000.
enum class FdcanFilterType : uint8_t {
    range = 0,     ///< id1 .. id2
    dual = 1,      ///< id1 or id2
    classic = 2,   ///< id1 = value, id2 = mask
    disabled = 3,
};

/// An extended filter element's EFT (44.3.12). Its code 11 is not
/// "disabled" but a SECOND range filter - the one that does NOT apply
/// XIDAM to the received identifier first.
enum class FdcanExtFilterType : uint8_t {
    range = 0,          ///< id1 .. id2, XIDAM applied first
    dual = 1,
    classic = 2,
    range_no_mask = 3,  ///< id1 .. id2, XIDAM NOT applied
};

/// SFEC / EFEC (44.3.11, 44.3.12), the same seven codes for both
/// lists. Code 111 is "not used" and is not spelled.
enum class FdcanFilterAction : uint8_t {
    disabled = 0,
    store_fifo0 = 1,
    store_fifo1 = 2,
    reject = 3,
    priority = 4,           ///< raise IR.HPM, store nothing
    priority_fifo0 = 5,
    priority_fifo1 = 6,
};

/// PSR.ACT: what the module is doing on the bus right now.
enum class FdcanActivity : uint8_t {
    synchronizing = 0,
    idle = 1,
    receiver = 2,
    transmitter = 3,
};

/// PSR.LEC / PSR.DLEC (44.4.13): the protocol's eight codes, the shared
/// vocabulary's `CanError` under this chapter's name. `none` is what a
/// successful transfer leaves; `no_change` is 7, which every READ of PSR
/// writes back; the chapter's BIT1 is `bit_recessive` and its BIT0
/// `bit_dominant` - which is also the bus-off recovery marker.
using FdcanError = CanError;

/// HPMS.MSI: where a high-priority match put the frame.
enum class FdcanHighPriorityStorage : uint8_t {
    none = 0,
    overrun = 1,
    fifo0 = 2,
    fifo1 = 3,
};

// ---- FDCAN_IR / FDCAN_IE, one name per bit (44.4.15) ------------------------

/// The interrupt register's flags. Edge-sensitive and rc_w1: a body
/// clears exactly what it serves.
namespace FdcanFlag {
constexpr uint32_t rx_fifo0_new = FdcanV1Regs::Ir::rf0n;
constexpr uint32_t rx_fifo0_full = FdcanV1Regs::Ir::rf0f;
constexpr uint32_t rx_fifo0_lost = FdcanV1Regs::Ir::rf0l;
constexpr uint32_t rx_fifo1_new = FdcanV1Regs::Ir::rf1n;
constexpr uint32_t rx_fifo1_full = FdcanV1Regs::Ir::rf1f;
constexpr uint32_t rx_fifo1_lost = FdcanV1Regs::Ir::rf1l;
constexpr uint32_t high_priority = FdcanV1Regs::Ir::hpm;
constexpr uint32_t transmission_completed = FdcanV1Regs::Ir::tc;
constexpr uint32_t cancellation_finished = FdcanV1Regs::Ir::tcf;
constexpr uint32_t tx_fifo_empty = FdcanV1Regs::Ir::tfe;
constexpr uint32_t tx_event_new = FdcanV1Regs::Ir::tefn;
constexpr uint32_t tx_event_full = FdcanV1Regs::Ir::teff;
constexpr uint32_t tx_event_lost = FdcanV1Regs::Ir::tefl;
constexpr uint32_t timestamp_wrap = FdcanV1Regs::Ir::tsw;
constexpr uint32_t ram_access_failure = FdcanV1Regs::Ir::mraf;
constexpr uint32_t timeout = FdcanV1Regs::Ir::too;
constexpr uint32_t error_logging_overflow = FdcanV1Regs::Ir::elo;
constexpr uint32_t error_passive = FdcanV1Regs::Ir::ep;
constexpr uint32_t warning = FdcanV1Regs::Ir::ew;
constexpr uint32_t bus_off = FdcanV1Regs::Ir::bo;
constexpr uint32_t watchdog = FdcanV1Regs::Ir::wdi;
constexpr uint32_t protocol_error_arbitration = FdcanV1Regs::Ir::pea;
constexpr uint32_t protocol_error_data = FdcanV1Regs::Ir::ped;
constexpr uint32_t reserved_address = FdcanV1Regs::Ir::ara;
constexpr uint32_t all = FdcanV1Regs::Ir::reg.defined();
} // namespace FdcanFlag

/// FDCAN_ILS's seven GROUPS (44.4.17). This is the whole of the line
/// select on this silicon: a group's flags go to line 1 when its bit is
/// set and to line 0 when it is clear.
namespace FdcanGroup {
constexpr uint32_t rx_fifo0 = FdcanV1Regs::Ils::rxfifo0;
constexpr uint32_t rx_fifo1 = FdcanV1Regs::Ils::rxfifo1;
constexpr uint32_t status_message = FdcanV1Regs::Ils::smsg;   ///< TCF, TC, HPM
constexpr uint32_t tx_fifo_error = FdcanV1Regs::Ils::tferr;    ///< TEFL, TEFF, TEFN, TFE
constexpr uint32_t misc = FdcanV1Regs::Ils::misc;             ///< TOO, MRAF, TSW
constexpr uint32_t bit_line_error = FdcanV1Regs::Ils::berr;   ///< EP, ELO
constexpr uint32_t protocol_error = FdcanV1Regs::Ils::perr;   ///< ARA, PED, PEA, WDI, BO, EW
constexpr uint32_t all = FdcanV1Regs::Ils::reg.defined();
} // namespace FdcanGroup

/// Which ILS group an IR flag belongs to - 44.4.17's own lists, read
/// the other way round. 0 for a bit that is not a flag.
constexpr uint32_t fdcan_group_of(uint32_t flag) {
    if ((flag & (FdcanFlag::rx_fifo0_new | FdcanFlag::rx_fifo0_full |
                 FdcanFlag::rx_fifo0_lost)) != 0u) {
        return FdcanGroup::rx_fifo0;
    }
    if ((flag & (FdcanFlag::rx_fifo1_new | FdcanFlag::rx_fifo1_full |
                 FdcanFlag::rx_fifo1_lost)) != 0u) {
        return FdcanGroup::rx_fifo1;
    }
    if ((flag & (FdcanFlag::high_priority | FdcanFlag::transmission_completed |
                 FdcanFlag::cancellation_finished)) != 0u) {
        return FdcanGroup::status_message;
    }
    if ((flag & (FdcanFlag::tx_fifo_empty | FdcanFlag::tx_event_new |
                 FdcanFlag::tx_event_full | FdcanFlag::tx_event_lost)) != 0u) {
        return FdcanGroup::tx_fifo_error;
    }
    if ((flag & (FdcanFlag::timestamp_wrap | FdcanFlag::ram_access_failure |
                 FdcanFlag::timeout)) != 0u) {
        return FdcanGroup::misc;
    }
    if ((flag & (FdcanFlag::error_logging_overflow |
                 FdcanFlag::error_passive)) != 0u) {
        return FdcanGroup::bit_line_error;
    }
    if ((flag & (FdcanFlag::warning | FdcanFlag::bus_off | FdcanFlag::watchdog |
                 FdcanFlag::protocol_error_arbitration |
                 FdcanFlag::protocol_error_data |
                 FdcanFlag::reserved_address)) != 0u) {
        return FdcanGroup::protocol_error;
    }
    return 0;
}

/// The flags of one group, found by the compiler: a constant.
template <uint32_t group>
constexpr uint32_t fdcan_group_flags = [] {
    uint32_t mask = 0;
    for (uint8_t bit = 0; bit < 24; ++bit) {
        mask |= fdcan_group_of(1u << bit) == group ? 1u << bit : 0u;
    }
    return mask;
}();

/// Every IR flag that belongs to the groups in `groups`. The inverse of
/// fdcan_group_of(), and what an ISR body needs to split the register:
/// seven tests over seven constants.
constexpr uint32_t fdcan_flags_of(uint32_t groups) {
    uint32_t mask = 0;
    const auto add = [&]<uint32_t group> {
        mask |= (groups & group) != 0u ? fdcan_group_flags<group> : 0u;
    };
    add.template operator()<FdcanGroup::rx_fifo0>();
    add.template operator()<FdcanGroup::rx_fifo1>();
    add.template operator()<FdcanGroup::status_message>();
    add.template operator()<FdcanGroup::tx_fifo_error>();
    add.template operator()<FdcanGroup::misc>();
    add.template operator()<FdcanGroup::bit_line_error>();
    add.template operator()<FdcanGroup::protocol_error>();
    return mask;
}

// ---- DLC coding (44.3.4, "CAN FD operation") -------------------------------------------------

/// How many DATA BYTES a DLC codes. Codes 0..8 are the byte count in
/// both formats; codes 9..15 are eight bytes in classic CAN and
/// 12/16/20/24/32/48/64 in FD.
constexpr uint8_t fdcan_dlc_to_length(uint8_t dlc, bool fd) {
    if (dlc <= 8u) {
        return dlc;
    }
    if (!fd) {
        return 8u;
    }
    switch (dlc) {
        case 9: return 12;
        case 10: return 16;
        case 11: return 20;
        case 12: return 24;
        case 13: return 32;
        case 14: return 48;
        default: return 64;
    }
}

/// The DLC that codes exactly `length` bytes, or 0xFF when no DLC does -
/// 13 bytes is not a CAN FD frame and never will be.
constexpr uint8_t fdcan_length_to_dlc(uint8_t length) {
    if (length <= 8u) {
        return length;
    }
    switch (length) {
        case 12: return 9;
        case 16: return 10;
        case 20: return 11;
        case 24: return 12;
        case 32: return 13;
        case 48: return 14;
        case 64: return 15;
        default: return 0xFF;
    }
}

constexpr bool fdcan_length_valid(uint8_t length) {
    return fdcan_length_to_dlc(length) != 0xFF;
}

// ---- bit timing (44.3.3, 44.4.3, 44.4.7) ------------------------------------

/// One phase's bit timing as the REGISTER holds it: every field is the
/// programmed value, one less than the thing it counts (44.4.7 -
/// "the actual interpretation by the hardware is such that one more than
/// the value programmed here is used"). `nominal` and `data` differ only
/// in their field widths, which is why one struct serves both and the
/// validators take a flag.
struct FdcanBitTiming {
    uint16_t brp = 0;    ///< NBRP 0..511 / DBRP 0..31 - tq = (brp + 1) / fdcan_tq_ck
    uint8_t tseg1 = 0;   ///< NTSEG1 0..255 / DTSEG1 0..31 - tBS1 = (tseg1 + 1) tq
    uint8_t tseg2 = 0;   ///< NTSEG2 0..127 / DTSEG2 0..15 - tBS2 = (tseg2 + 1) tq
    uint8_t sjw = 0;     ///< NSJW 0..127 / DSJW 0..15 - tSJW = (sjw + 1) tq

    /// SYNC_SEG + BS1 + BS2, in time quanta.
    constexpr uint32_t tq_per_bit() const {
        return 1u + (static_cast<uint32_t>(tseg1) + 1u) +
               (static_cast<uint32_t>(tseg2) + 1u);
    }
    /// Where the sample point sits, in parts per thousand of the bit.
    constexpr uint16_t sample_point_permille() const {
        return static_cast<uint16_t>(
            ((1u + static_cast<uint32_t>(tseg1) + 1u) * 1000u) / tq_per_bit());
    }
    /// Kernel-clock periods per bit: the divider times the quanta.
    constexpr uint32_t clocks_per_bit() const {
        return (static_cast<uint32_t>(brp) + 1u) * tq_per_bit();
    }
};

/// 44.4.7: "The CAN bit time can be programed in the range of 4 to
/// 81 x tq" - the nominal phase's window.
constexpr uint32_t fdcan_nominal_tq_min = 4;
constexpr uint32_t fdcan_nominal_tq_max = 81;

/// The data phase has no printed window of its own; 44.3.4 states its
/// floor ("the shortest configurable bit time of four time quanta") and
/// the register widths give the ceiling (1 + 32 + 16).
constexpr uint32_t fdcan_data_tq_min = 4;
constexpr uint32_t fdcan_data_tq_max = 49;

/// Whether a timing fits the NOMINAL registers and 44.4.7's window.
constexpr bool fdcan_nominal_timing_valid(const FdcanBitTiming& t) {
    // NTSEG1 is eight bits and NSJW/NTSEG2 seven, so `tseg1 <= 255` is a
    // tautology on a uint8_t and only the two narrower fields need a
    // range check at all - the widths are named in the struct.
    return t.brp <= 511u && t.tseg2 <= 127u && t.sjw <= 127u &&
           t.sjw <= t.tseg2 &&
           t.tq_per_bit() >= fdcan_nominal_tq_min &&
           t.tq_per_bit() <= fdcan_nominal_tq_max;
}

/// Whether a timing fits the DATA registers and 44.3.4's floor.
constexpr bool fdcan_data_timing_valid(const FdcanBitTiming& t) {
    return t.brp <= 31u && t.tseg1 <= 31u && t.tseg2 <= 15u && t.sjw <= 15u &&
           t.sjw <= t.tseg2 &&
           t.tq_per_bit() >= fdcan_data_tq_min &&
           t.tq_per_bit() <= fdcan_data_tq_max;
}

/// The bit rate a timing gives from a time-quantum clock of `tq_hz`.
constexpr uint32_t fdcan_bit_hz(uint32_t tq_hz, const FdcanBitTiming& t) {
    const uint32_t per_bit = t.clocks_per_bit();
    return per_bit == 0u ? 0u : tq_hz / per_bit;
}

namespace detail {

/// The shared chooser. THE RULE, and it is a choice this driver makes
/// rather than one the chapter states: the bit rate must come out EXACT
/// (tq_hz divisible by bit_hz, and the quotient divisible by the
/// prescaler), and among the prescalers that admit an exact bit the
/// SMALLEST is taken - the smallest prescaler is the finest time
/// quantum, which is the most tq in the bit and therefore the finest
/// grid the sample point can be placed on. The sample point is then put
/// at the nearest whole tq to the requested one and the answer is
/// REFUSED if that lands further than 1 % away, so a caller never gets a
/// silently different sample point. SJW is min(BS2, 4) - the four time
/// quanta 44.3.3's own text names - which is always legal because SJW
/// may not exceed BS2.
constexpr std::optional<FdcanBitTiming> timing_for(uint32_t tq_hz, uint32_t bit_hz,
                                                   uint16_t sample_permille,
                                                   uint16_t brp_max, uint16_t tseg1_max,
                                                   uint8_t tseg2_max, uint8_t sjw_max,
                                                   uint32_t tq_min, uint32_t tq_max) {
    if (tq_hz == 0u || bit_hz == 0u || sample_permille < 500u || sample_permille > 950u) {
        return std::nullopt;
    }
    if ((tq_hz % bit_hz) != 0u) {
        return std::nullopt;
    }
    const uint32_t total = tq_hz / bit_hz;
    for (uint32_t brp = 0; brp <= brp_max; ++brp) {
        const uint32_t divider = brp + 1u;
        if ((total % divider) != 0u) {
            continue;
        }
        const uint32_t n = total / divider;
        if (n < tq_min || n > tq_max) {
            continue;
        }
        // ts1 counts SYNC_SEG's neighbour: the sample point is after
        // (1 + ts1) quanta of the bit.
        uint32_t ts1 = (n * sample_permille + 500u) / 1000u;
        if (ts1 < 2u) {
            ts1 = 2u;
        }
        ts1 -= 1u;
        if (ts1 + 2u > n) {
            ts1 = n - 2u;
        }
        const uint32_t ts2 = n - 1u - ts1;
        if (ts1 < 1u || ts2 < 1u || (ts1 - 1u) > tseg1_max || (ts2 - 1u) > tseg2_max) {
            continue;
        }
        const uint32_t got = ((1u + ts1) * 1000u) / n;
        const uint32_t off = got > sample_permille ? got - sample_permille
                                                   : sample_permille - got;
        if (off > 10u) {
            return std::nullopt;
        }
        uint32_t sjw = ts2 < 4u ? ts2 : 4u;
        if (sjw - 1u > sjw_max) {
            sjw = static_cast<uint32_t>(sjw_max) + 1u;
        }
        return FdcanBitTiming{static_cast<uint16_t>(brp),
                              static_cast<uint8_t>(ts1 - 1u),
                              static_cast<uint8_t>(ts2 - 1u),
                              static_cast<uint8_t>(sjw - 1u)};
    }
    return std::nullopt;
}

} // namespace detail

/// The NOMINAL bit timing for `bit_hz` off a time-quantum clock of
/// `tq_hz`, with the sample point at `sample_permille` parts per
/// thousand. Empty when no exact answer exists (see detail::timing_for).
constexpr std::optional<FdcanBitTiming> fdcan_bit_timing_for(
    uint32_t tq_hz, uint32_t bit_hz, uint16_t sample_permille = 875) {
    return detail::timing_for(tq_hz, bit_hz, sample_permille, 511u, 255u, 127u, 127u,
                              fdcan_nominal_tq_min, fdcan_nominal_tq_max);
}

/// The same for the DATA phase, whose fields are far narrower.
constexpr std::optional<FdcanBitTiming> fdcan_data_timing_for(
    uint32_t tq_hz, uint32_t bit_hz, uint16_t sample_permille = 875) {
    return detail::timing_for(tq_hz, bit_hz, sample_permille, 31u, 31u, 15u, 15u,
                              fdcan_data_tq_min, fdcan_data_tq_max);
}

// ---- the frame, and why it is target-local ----------------------------------

/**
 * One CAN frame as this driver speaks it.
 *
 * The FD superset, this stratum's. The classic frame every controller
 * shares is util/can.hpp's `CanFrame` (docs/design/can.md); this one is
 * what this block adds to it - sixty-four bytes, the FD flags, the
 * marker, the non-matching flag - and it stays here until a second FD
 * controller exists to write the shared FD frame against.
 *
 * `id` is the natural identifier, right aligned: 0..0x7FF for a standard
 * frame and 0..0x1FFF_FFFF for an extended one. The element's own ID
 * field stores a standard identifier in ID[28:18] (44.3.8) and the
 * codecs below do that shift, because the filters speak the natural
 * 11-bit number (SFID1[10:0]) and a caller made to shift for one and not
 * the other would get it wrong.
 *
 * `length` is bytes and not a DLC. The DLC is the wire's coding of it
 * and is computed on the way out; a length no DLC codes is refused.
 */
struct FdcanFrame {
    uint32_t id = 0;                 ///< natural identifier, right aligned
    uint8_t length = 0;              ///< 0..64 DATA BYTES (not the DLC); of a remote frame, what it asks for
    bool extended = false;           ///< XTD: a 29-bit identifier
    bool remote = false;             ///< RTR: a remote frame carries no data
    bool fd = false;                 ///< FDF: the FD frame format
    bool bit_rate_switch = false;    ///< BRS: switch to the data timing after it
    bool error_state_indicator = false;  ///< ESI (Tx: force recessive; Rx: what was seen)
    bool store_event = true;         ///< T1.EFC - write a Tx event FIFO element
    uint8_t marker = 0;              ///< T1.MM, copied into the Tx event element
    // Rx only, ignored on the way out.
    bool non_matching = false;       ///< R1.ANMF - no filter matched this frame
    uint8_t filter_index = 0;        ///< R1.FIDX - which element did match; means nothing with non_matching
    uint16_t timestamp = 0;          ///< R1.RXTS - the counter at start of frame
    uint8_t data[64] = {};
};

/// One Tx event FIFO element (44.3.10): the transmit status
/// of a frame, decoupled from the buffer that carried it.
struct FdcanTxEvent {
    uint32_t id = 0;
    uint8_t length = 0;
    bool extended = false;
    bool remote = false;
    bool fd = false;
    bool bit_rate_switch = false;
    bool error_state_indicator = false;
    uint8_t marker = 0;
    uint8_t event_type = 0;   ///< E1.ET: 01 Tx event, 10 transmission in spite of cancellation
    uint16_t timestamp = 0;
};

/// The whole of FDCAN_PSR, decoded in ONE read (the register destroys
/// four of its own fields when read - 44.4.13's rc_r and rs marks).
struct FdcanStatus {
    FdcanActivity activity = FdcanActivity::synchronizing;
    FdcanError last_error = FdcanError::no_change;
    FdcanError data_last_error = FdcanError::no_change;
    bool bus_off = false;
    bool warning = false;
    bool error_passive = false;
    bool received_esi = false;    ///< RESI
    bool received_brs = false;    ///< RBRS
    bool received_fd = false;     ///< REDL
    bool protocol_exception = false;  ///< PXE
    uint8_t tdcv = 0;             ///< the secondary sample point, in mtq; means nothing after stop()
};

/// FDCAN_ECR in one read - and CEL is cleared BY that read (44.4.12).
struct FdcanErrorCounters {
    uint8_t transmit = 0;      ///< TEC 0..255; > 255 is bus-off
    uint8_t receive = 0;       ///< REC 0..127
    bool receive_passive = false;  ///< RP: REC has reached 128
    uint8_t logging = 0;       ///< CEL, and reading this struct has just zeroed it
};

/// FDCAN_HPMS: what the last "set priority" filter match did.
struct FdcanHighPriority {
    bool extended_list = false;   ///< FLST
    uint8_t filter_index = 0;     ///< FIDX
    FdcanHighPriorityStorage storage = FdcanHighPriorityStorage::none;
    uint8_t buffer_index = 0;     ///< BIDX, valid only when a FIFO was named
};

/// A standard message ID filter element (44.3.11) - one RAM word.
struct FdcanStandardFilter {
    FdcanFilterType type = FdcanFilterType::disabled;
    FdcanFilterAction action = FdcanFilterAction::disabled;
    uint16_t id1 = 0;   ///< SFID1[10:0]: the ID, the range start, or the value
    uint16_t id2 = 0;   ///< SFID2[10:0]: the second ID, the range end, or the mask
};

/// An extended message ID filter element (44.3.12) - two RAM words.
struct FdcanExtendedFilter {
    FdcanExtFilterType type = FdcanExtFilterType::range;
    FdcanFilterAction action = FdcanFilterAction::disabled;
    uint32_t id1 = 0;   ///< EFID1[28:0]
    uint32_t id2 = 0;   ///< EFID2[28:0]
};

// ---- the element codecs (44.3.8 to 44.3.10) -----------------------------------

/// A message RAM element as words. An Rx or Tx element is at most
/// eighteen; `count` is how many this frame actually occupies, which is
/// two headers plus one word per four data bytes.
struct FdcanElementWords {
    uint32_t w[FdcanV1Ram::element_words] = {};
    uint8_t count = 0;
};

/// Frame -> Tx buffer element (44.3.9). Empty when the
/// length is not one a DLC codes.
constexpr std::optional<FdcanElementWords> fdcan_encode_tx(const FdcanFrame& f) {
    const uint8_t dlc = fdcan_length_to_dlc(f.length);
    if (dlc == 0xFF) {
        return std::nullopt;
    }
    if (!f.fd && f.length > 8u) {
        return std::nullopt;
    }
    using Ram = FdcanV1Ram;
    FdcanElementWords e{};
    e.w[0] = (f.extended ? Ram::Head::id.of(f.id) : Ram::Head::standard_id.of(f.id)) |
             (f.remote ? Ram::Head::rtr : 0u) |
             (f.extended ? Ram::Head::xtd : 0u) |
             (f.error_state_indicator ? Ram::Head::esi : 0u);
    e.w[1] = Ram::Format::dlc.of(dlc) |
             (f.bit_rate_switch ? Ram::Format::brs : 0u) |
             (f.fd ? Ram::Format::fdf : 0u) |
             (f.store_event ? Ram::ToSend::efc : 0u) |
             Ram::ToSend::mm.of(f.marker);
    const uint8_t data_words = static_cast<uint8_t>((f.length + 3u) / 4u);
    for (uint8_t i = 0; i < data_words; ++i) {
        uint32_t word = 0;
        for (uint8_t b = 0; b < 4u; ++b) {
            const uint8_t k = static_cast<uint8_t>(4u * i + b);
            if (k < f.length) {
                word |= static_cast<uint32_t>(f.data[k]) << (8u * b);
            }
        }
        e.w[2 + i] = word;
    }
    e.count = static_cast<uint8_t>(2u + data_words);
    return e;
}

/// Rx FIFO element -> frame (44.3.8). The caller supplies as
/// many words as the element's DLC needs; anything beyond `count` is
/// read as zero, which is what makes the fixture's hand-built words a
/// complete test of the decode.
constexpr FdcanFrame fdcan_decode_rx(const FdcanElementWords& e) {
    using Ram = FdcanV1Ram;
    FdcanFrame f{};
    const uint32_t r0 = e.w[0];
    const uint32_t r1 = e.w[1];
    f.extended = (r0 & Ram::Head::xtd) != 0u;
    f.remote = (r0 & Ram::Head::rtr) != 0u;
    f.error_state_indicator = (r0 & Ram::Head::esi) != 0u;
    f.id = f.extended ? Ram::Head::id.in(r0) : Ram::Head::standard_id.in(r0);
    f.timestamp = static_cast<uint16_t>(Ram::Received::rxts.in(r1));
    const uint8_t dlc = static_cast<uint8_t>(Ram::Format::dlc.in(r1));
    f.bit_rate_switch = (r1 & Ram::Format::brs) != 0u;
    f.fd = (r1 & Ram::Format::fdf) != 0u;
    f.filter_index = static_cast<uint8_t>(Ram::Received::fidx.in(r1));
    f.non_matching = (r1 & Ram::Received::anmf) != 0u;
    f.length = fdcan_dlc_to_length(dlc, f.fd);
    // A remote frame has a length, the one it asks for, and no data.
    const uint8_t data_words = f.remote ? uint8_t{0} : static_cast<uint8_t>((f.length + 3u) / 4u);
    for (uint8_t i = 0; i < data_words; ++i) {
        const uint32_t word = (2u + i) < Ram::element_words ? e.w[2 + i] : 0u;
        for (uint8_t b = 0; b < 4u; ++b) {
            const uint8_t k = static_cast<uint8_t>(4u * i + b);
            if (k < f.length) {
                f.data[k] = static_cast<uint8_t>((word >> (8u * b)) & 0xFFu);
            }
        }
    }
    return f;
}

/// Tx event FIFO element -> event (44.3.10).
constexpr FdcanTxEvent fdcan_decode_event(uint32_t e0, uint32_t e1) {
    using Ram = FdcanV1Ram;
    FdcanTxEvent ev{};
    ev.extended = (e0 & Ram::Head::xtd) != 0u;
    ev.remote = (e0 & Ram::Head::rtr) != 0u;
    ev.error_state_indicator = (e0 & Ram::Head::esi) != 0u;
    ev.id = ev.extended ? Ram::Head::id.in(e0) : Ram::Head::standard_id.in(e0);
    ev.timestamp = static_cast<uint16_t>(Ram::Event::txts.in(e1));
    ev.bit_rate_switch = (e1 & Ram::Format::brs) != 0u;
    ev.fd = (e1 & Ram::Format::fdf) != 0u;
    ev.event_type = static_cast<uint8_t>(Ram::Event::et.in(e1));
    ev.marker = static_cast<uint8_t>(Ram::Event::mm.in(e1));
    ev.length = fdcan_dlc_to_length(static_cast<uint8_t>(Ram::Format::dlc.in(e1)), ev.fd);
    return ev;
}

/// Standard filter -> its one RAM word (44.3.11).
constexpr uint32_t fdcan_standard_filter_word(const FdcanStandardFilter& f) {
    using S = FdcanV1Ram::Standard;
    return S::sft.of(static_cast<uint32_t>(f.type)) | S::sfec.of(static_cast<uint32_t>(f.action)) |
           S::sfid1.of(f.id1) | S::sfid2.of(f.id2);
}

/// Extended filter -> its two RAM words (44.3.12).
constexpr uint32_t fdcan_extended_filter_word0(const FdcanExtendedFilter& f) {
    using E = FdcanV1Ram::Extended;
    return E::efec.of(static_cast<uint32_t>(f.action)) | E::efid1.of(f.id1);
}
constexpr uint32_t fdcan_extended_filter_word1(const FdcanExtendedFilter& f) {
    using E = FdcanV1Ram::Extended;
    return E::eft.of(static_cast<uint32_t>(f.type)) | E::efid2.of(f.id2);
}

// ---- the configuration ------------------------------------------------------

/**
 * Everything `Fdcan<n>::enter()` writes between setting INIT + CCE and
 * clearing them again.
 *
 * ASM is its own bit, so `restricted` is its own flag rather than a
 * value of `mode`: the silicon can be told to hold back its dominant
 * bits on top of normal or bus-monitoring operation, and it enters the
 * mode by itself when the Tx handler cannot read the message RAM in
 * time (44.3.4). `FdcanMode::restricted` is the ordinary way to ask for
 * it alone; the flag is the way to ask for it on top of something else,
 * and 44.3.4's note - "restricted operation mode must not be combined
 * with the loop-back mode" - is what `fdcan_config_valid()` refuses.
 *
 * The clock divider is not here. CKDIV is the subsystem's one register
 * of the chip's instances, and 44.4.37's note says it "must be modified before
 * configuring the other FDCAN instances" - a program-wide act with a
 * verb of its own, not a per-instance configuration field.
 */
struct FdcanConfig {
    FdcanBitTiming nominal{};
    FdcanBitTiming data{};                  ///< only written when `fd` is not off
    bool transmitter_delay_compensation = false;  ///< DBTP.TDC
    uint8_t tdc_offset = 0;                 ///< TDCR.TDCO 0..127 mtq
    uint8_t tdc_filter = 0;                 ///< TDCR.TDCF 0..127 mtq
    FdcanMode mode = FdcanMode::normal;
    bool restricted = false;                ///< CCCR.ASM on top of `mode`
    FdcanFd fd = FdcanFd::off;
    bool non_iso = false;                   ///< CCCR.NISO - Bosch V1.0 instead of ISO 11898-1
    bool disable_auto_retransmit = false;   ///< CCCR.DAR
    bool protocol_exception_disable = false;  ///< CCCR.PXHD
    bool edge_filtering = false;            ///< CCCR.EFBI - see edge_filtering() for its erratum
    bool transmit_pause = false;            ///< CCCR.TXP - two bit times between frames
    bool tx_queue = false;                  ///< TXBC.TFQM: false = FIFO, true = queue
    bool rx_fifo0_overwrite = false;        ///< RXGFC.F0OM
    bool rx_fifo1_overwrite = false;        ///< RXGFC.F1OM
    FdcanNonMatching non_matching_standard = FdcanNonMatching::fifo0;
    FdcanNonMatching non_matching_extended = FdcanNonMatching::fifo0;
    bool reject_remote_standard = false;    ///< RXGFC.RRFS
    bool reject_remote_extended = false;    ///< RXGFC.RRFE
    uint8_t standard_filters = 0;           ///< RXGFC.LSS 0..28
    uint8_t extended_filters = 0;           ///< RXGFC.LSE 0..8
    uint32_t extended_mask = 0x1FFFFFFFu;   ///< XIDAM - all ones is "not active"
    FdcanTimestamp timestamp = FdcanTimestamp::off;
    uint8_t timestamp_prescaler = 1;        ///< TSCC.TCP, 1..16 CAN bit times
    FdcanTimeoutMode timeout_mode = FdcanTimeoutMode::continuous;
    bool timeout_enable = false;            ///< TOCC.ETOC
    uint16_t timeout_period = 0xFFFF;       ///< TOCC.TOP
    uint8_t ram_watchdog = 0;               ///< RWD.WDC, 0 = disabled
};

/// Every configuration rule of chapter 36 in one place. False means
/// `enter()` writes nothing at all.
constexpr bool fdcan_config_valid(const FdcanConfig& c) {
    // 44.3.4's note: restricted operation must not be combined with
    // either loop-back. The two loop-backs are values of `mode`, so the
    // illegal pairing can only be built through the ASM flag.
    if (c.restricted && (c.mode == FdcanMode::external_loop_back ||
                         c.mode == FdcanMode::internal_loop_back)) {
        return false;
    }
    if (!fdcan_nominal_timing_valid(c.nominal)) {
        return false;
    }
    if (c.fd != FdcanFd::off) {
        if (!fdcan_data_timing_valid(c.data)) {
            return false;
        }
        // 44.4.3's note: "the data phase bit rate must be higher than or
        // equal to the nominal bit rate". Both phases count the SAME
        // time-quantum clock, so the comparison needs no frequency.
        if (c.data.clocks_per_bit() > c.nominal.clocks_per_bit()) {
            return false;
        }
    }
    if (c.tdc_offset > 127u || c.tdc_filter > 127u) {
        return false;
    }
    if (c.standard_filters > FdcanV1Ram::standard_filters || c.extended_filters > FdcanV1Ram::extended_filters) {
        return false;
    }
    if (c.extended_mask > 0x1FFFFFFFu) {
        return false;
    }
    if (c.timestamp_prescaler < 1u || c.timestamp_prescaler > 16u) {
        return false;
    }
    return true;
}

/// Whether a standard filter element is one the silicon can store: the
/// two identifiers are eleven bits and the "not used" action code does
/// not exist.
constexpr bool fdcan_standard_filter_valid(const FdcanStandardFilter& f) {
    return f.id1 <= 0x7FFu && f.id2 <= 0x7FFu &&
           static_cast<uint8_t>(f.action) <= 6u;
}

constexpr bool fdcan_extended_filter_valid(const FdcanExtendedFilter& f) {
    return f.id1 <= 0x1FFFFFFFu && f.id2 <= 0x1FFFFFFFu &&
           static_cast<uint8_t>(f.action) <= 6u;
}

// =============================================================================
// The chip's table
// =============================================================================

/**
 * What the driver asks of a chip beside StChip (brio/st/chip.hpp): which
 * instances there are and where, their message RAM, and the clock, the
 * reset and the divider they all share. A family states it once
 * (brio/stm32g0/fdcan.hpp, brio/stm32g4/fdcan.hpp, brio/stm32h5/fdcan.hpp),
 * the host for its model (brio/host/sim_fdcan_v1.hpp).
 */
template <typename C>
concept FdcanV1Chip = StChip<C> && requires(typename C::FdcanClock clock, typename C::PinPull pull) {
    /// A pad's pull, in the family's word.
    { typename C::PinPull{pull} };
    { C::template present<1>() } -> std::same_as<bool>;
    { C::template regs<1>() } -> std::same_as<FdcanV1Regs::Block<typename C::Word>&>;
    /// The first word of the instance's slice of the message RAM.
    { C::template ram<1>() } -> std::same_as<typename C::Word*>;
    /// The interrupt lines the instance's outputs 0 and 1 reach.
    { C::template irq<1>(uint8_t{0}) } -> std::same_as<typename C::Irq>;
    /// The gate and the reset, ONE of each for every instance.
    C::fdcan_clock(true);
    { C::fdcan_clock() } -> std::same_as<bool>;
    C::fdcan_reset();
    /// The kernel clock's selector, one for every instance too: false, and
    /// nothing written, for a source that does not run. What it reads back is
    /// the selector's code.
    { C::kernel_clock(clock) } -> std::same_as<bool>;
    { C::kernel_clock() } -> std::same_as<uint8_t>;
};

// =============================================================================
// The pads
// =============================================================================

/**
 * One pad handed to an FDCAN signal, from setup. Which pads carry one, and
 * under which alternate function number, is the data sheet's: the family's
 * page lists them, and nothing here can check the claim.
 *
 * The receive pad's pull is what a board with no transceiver has for a bus.
 * A pad under an input alternate function still follows its pull, so
 * `PinPull::up` gives the receiver a recessive line and `PinPull::down` a
 * stuck dominant one.
 */
template <typename C, typename C::PinSel sel>
struct FdcanV1Pad {
    FdcanV1Pad() = delete;

    static_assert(FdcanV1Chip<C>);
    static_assert(sel.valid(),
                  "brio FdcanPad: this device has no such pad (port absent, or a pin "
                  "number past 15, or a pad the package does not bond)");

    using pin = typename C::template Pad<sel>;
    static constexpr typename C::PinSel selection = sel;

    /// The transmit pad: an output alternate function. `speed` matters at the
    /// megabit rates the data phase reaches.
    static void claim_tx(typename C::PinSpeed speed = C::PinSpeed::very_high) {
        pin::function(sel.function, {.speed = speed});
    }
    /// The receive pad, with the pull that decides what an unconnected line
    /// reads: up = recessive, down = dominant.
    static void claim_rx(typename C::PinPull pull = C::PinPull::up) {
        pin::function(sel.function, {.pull = pull});
    }
    static void pull(typename C::PinPull p) { pin::pull(p); }
    static void release() { pin::release(); }
};

// =============================================================================
// The resource
// =============================================================================

/**
 * FdcanV1<C, n>, a program's Fdcan<n>: one CAN module, and through it what
 * it shares with the chip's others.
 *
 * Every verb that writes a protected register refuses unless
 * `configurable()` - CCCR.INIT and CCCR.CCE both set - and writes
 * nothing when it refuses. `enter()` is the whole sequence in one call;
 * `start()` and `stop()` are the two ends of it afterwards.
 */
template <typename C, uint8_t n>
struct FdcanV1 {
    static_assert(FdcanV1Chip<C>);
    static_assert(C::template present<n>(),
                  "brio Fdcan: this device has no such FDCAN instance (the device header "
                  "declares no FDCANn_BASE for it)");

    FdcanV1() = delete;

    static constexpr uint8_t index = n;

    using Regs = FdcanV1Regs;
    using Ram = FdcanV1Ram;
    using Word = typename C::Word;
    using Block = Regs::Block<Word>;
    using KernelClock = typename C::FdcanClock;   ///< the kernel clock's sources, the family's

    using Cccr = Regs::Cccr;
    using Nbtp = Regs::Nbtp;
    using Dbtp = Regs::Dbtp;
    using Tdcr = Regs::Tdcr;
    using Test = Regs::Test;
    using Rwd = Regs::Rwd;
    using Tscc = Regs::Tscc;
    using Tocc = Regs::Tocc;
    using Ecr = Regs::Ecr;
    using Psr = Regs::Psr;
    using Ile = Regs::Ile;
    using Rxgfc = Regs::Rxgfc;
    using Hpms = Regs::Hpms;
    using Rxf0s = Regs::Rxf0s;   ///< and Rxf1s, whose fields sit at the same bits
    using Txbc = Regs::Txbc;
    using Txfqs = Regs::Txfqs;
    using Txefs = Regs::Txefs;

    // ---- the message RAM map (44.3.6) ---------------------------------------
    // Word offsets inside this instance's 212-word slice. The map is fixed:
    // nothing in this version of the block configures it.
    static constexpr uint16_t ram_words = Ram::words;
    static constexpr uint8_t element_words = Ram::element_words;   ///< one Rx or Tx element
    static constexpr uint8_t event_words = Ram::event_words;       ///< one Tx event element
    static constexpr uint8_t fifo_depth = Ram::depth;
    static constexpr uint8_t standard_filter_count = Ram::standard_filters;
    static constexpr uint8_t extended_filter_count = Ram::extended_filters;
    static constexpr uint16_t standard_filter_start = Ram::flssa;
    static constexpr uint16_t extended_filter_start = Ram::flesa;
    static constexpr uint16_t rx_fifo0_start = Ram::f0sa;
    static constexpr uint16_t rx_fifo1_start = Ram::f1sa;
    static constexpr uint16_t tx_event_start = Ram::efsa;
    static constexpr uint16_t tx_buffer_start = Ram::tbsa;
    static constexpr uint8_t tx_buffers = Ram::depth;

    /// How many reads of CCCR a cross-domain handshake is given before a
    /// verb reports failure. 44.4.6's note asks for a readback and gives no
    /// bound, so this file supplies one: a wait of some milliseconds, far
    /// above the handshake at any kernel clock that runs.
    static constexpr uint32_t sync_spins = 200000;

    [[gnu::always_inline]] static Block& regs() { return C::template regs<n>(); }
    /// The instance's message RAM, as words.
    [[gnu::always_inline]] static Word* ram() { return C::template ram<n>(); }

    /// The interrupt lines the instance's two outputs reach.
    static constexpr typename C::Irq irq0() { return C::template irq<n>(0); }
    static constexpr typename C::Irq irq1() { return C::template irq<n>(1); }

    // ---- the subsystem's clock and reset ------------------------------------

    /// The bus clock's gate: ONE bit for every instance and the message RAM.
    static void bus_clock(bool on) { C::fdcan_clock(on); }
    static bool bus_clock() { return C::fdcan_clock(); }

    /// The reset, pulsed. IT RESETS EVERY INSTANCE of the chip - there is one
    /// reset bit for all - so calling it through Fdcan<2> takes FDCAN1's
    /// registers back to their reset values too. It does not clear the
    /// message RAM, whose content is undefined either way.
    static void reset() { C::fdcan_reset(); }

    /// The kernel clock, one selector for every instance, from the family's
    /// sources. False, and nothing written, for a source that is not running:
    /// a block without its kernel clock never answers the INIT handshake.
    static bool kernel_clock(KernelClock c) { return C::kernel_clock(c); }
    /// The code the selector holds.
    static uint8_t kernel_clock() { return C::kernel_clock(); }

    /// CKDIV.PDIV. The register is FDCAN1's and the divider is everybody's
    /// (44.4.37's note), so this moves the time quantum of every instance,
    /// and it is FDCAN1's INIT and CCE that open it, whichever instance the
    /// verb is asked through: false, and nothing written, while they are not
    /// both set. 44.4.37 asks for it before the other instances are
    /// configured.
    static bool clock_divider(FdcanClockDivider d) {
        if (!FdcanV1<C, 1>::configurable()) {
            return false;
        }
        C::template regs<1>().CKDIV = Regs::Ckdiv::pdiv.of(static_cast<uint32_t>(d));
        return true;
    }
    static FdcanClockDivider clock_divider() {
        return static_cast<FdcanClockDivider>(Regs::Ckdiv::pdiv.in(C::template regs<1>().CKDIV));
    }

    /// The time-quantum clock a bit timing is counted in: the kernel clock,
    /// whose rate the caller states, after CKDIV.
    static uint32_t tq_hz(uint32_t kernel_hz) {
        return kernel_hz / fdcan_divider_value(clock_divider());
    }

    // ---- the INIT / CCE state machine (44.3.4, 44.4.6) ----------------------

    static bool in_init() { return (regs().CCCR & Cccr::init) != 0u; }
    static bool configuration() { return (regs().CCCR & Cccr::cce) != 0u; }
    /// The state every protected register needs: both bits set.
    static bool configurable() {
        const uint32_t c = regs().CCCR;
        return (c & (Cccr::init | Cccr::cce)) ==
               (Cccr::init | Cccr::cce);
    }

    /// Write CCCR.INIT and WAIT for the readback, because the bit
    /// crosses into the kernel clock domain and 44.4.6's note says the
    /// previous value must be seen before a new one is written. False on
    /// the bounded timeout, with the bit written.
    static bool init_mode(bool on) {
        Block& r = regs();
        r.CCCR = on ? (r.CCCR | Cccr::init) : (r.CCCR & ~Cccr::init);
        for (uint32_t i = 0; i < sync_spins; ++i) {
            if (((r.CCCR & Cccr::init) != 0u) == on) {
                return true;
            }
        }
        return false;
    }

    /// CCCR.CCE. Setting it needs INIT already standing (44.3.4) and is
    /// REFUSED otherwise; clearing it is always legal. Setting it also
    /// resets FDCAN_HPMS, both RXFnS, TXFQS, TXBRP, TXBTO, TXBCF and
    /// TXEFS, presets the timeout counter to TOCC.TOP and holds both
    /// handlers idle - which is why `enter()` sets it before it writes
    /// a filter or a Tx buffer.
    static bool configuration(bool on) {
        Block& r = regs();
        if (on && !in_init()) {
            return false;
        }
        r.CCCR = on ? (r.CCCR | Cccr::cce) : (r.CCCR & ~Cccr::cce);
        return true;
    }

    // ---- bit timing ---------------------------------------------------------

    /// FDCAN_NBTP. Protected, and the window of 44.4.7 is checked.
    static bool nominal_timing(const FdcanBitTiming& t) {
        if (!configurable() || !fdcan_nominal_timing_valid(t)) {
            return false;
        }
        regs().NBTP = Nbtp::nsjw.of(t.sjw) |
                      Nbtp::nbrp.of(t.brp) |
                      Nbtp::ntseg1.of(t.tseg1) |
                      Nbtp::ntseg2.of(t.tseg2);
        return true;
    }
    static FdcanBitTiming nominal_timing() {
        const uint32_t v = regs().NBTP;
        return FdcanBitTiming{
            static_cast<uint16_t>(Nbtp::nbrp.in(v)),
            static_cast<uint8_t>(Nbtp::ntseg1.in(v)),
            static_cast<uint8_t>(Nbtp::ntseg2.in(v)),
            static_cast<uint8_t>(Nbtp::nsjw.in(v))};
    }

    /// FDCAN_DBTP, and DBTP.TDC beside it: the transceiver delay
    /// compensation lives in the DATA timing register because it only
    /// acts in the data phase (44.3.4).
    static bool data_timing(const FdcanBitTiming& t, bool delay_compensation = false) {
        if (!configurable() || !fdcan_data_timing_valid(t)) {
            return false;
        }
        regs().DBTP = (delay_compensation ? Dbtp::tdc : 0u) |
                      Dbtp::dbrp.of(t.brp) |
                      Dbtp::dtseg1.of(t.tseg1) |
                      Dbtp::dtseg2.of(t.tseg2) |
                      Dbtp::dsjw.of(t.sjw);
        return true;
    }
    static FdcanBitTiming data_timing() {
        const uint32_t v = regs().DBTP;
        return FdcanBitTiming{
            static_cast<uint16_t>(Dbtp::dbrp.in(v)),
            static_cast<uint8_t>(Dbtp::dtseg1.in(v)),
            static_cast<uint8_t>(Dbtp::dtseg2.in(v)),
            static_cast<uint8_t>(Dbtp::dsjw.in(v))};
    }
    static bool delay_compensation() { return (regs().DBTP & Dbtp::tdc) != 0u; }

    /// FDCAN_TDCR: where the secondary sample point sits inside the
    /// received bit, and the filter window that keeps a glitch in the
    /// FDF bit from ending the measurement early. Both in mtq.
    static bool delay_compensation_offsets(uint8_t offset, uint8_t filter) {
        if (!configurable() || offset > 127u || filter > 127u) {
            return false;
        }
        regs().TDCR = Tdcr::tdco.of(offset) |
                      Tdcr::tdcf.of(filter);
        return true;
    }

    // ---- the mode bits (44.3.4, 44.4.6) -------------------------------------

    /// CCCR.MON. 44.3.4: set only with INIT + CCE, cleared at any time.
    static bool bus_monitor(bool on) {
        if (on && !configurable()) {
            return false;
        }
        write_cccr(Cccr::mon, on);
        return true;
    }
    static bool bus_monitor() { return (regs().CCCR & Cccr::mon) != 0u; }

    /// CCCR.ASM, the restricted operation mode. Same gate as MON - and
    /// REFUSED while TEST.LBCK stands, because 44.3.4 forbids the
    /// combination and this is the only road to it once a mode has been
    /// entered. The hardware sets ASM by itself when the Tx handler
    /// cannot read the RAM in time, and clearing it is how a program
    /// leaves that state.
    static bool restricted(bool on) {
        if (on && (!configurable() || loop_back())) {
            return false;
        }
        write_cccr(Cccr::asm_, on);
        return true;
    }
    static bool restricted() { return (regs().CCCR & Cccr::asm_) != 0u; }

    /// CCCR.DAR - "disable automatic retransmission". Both directions
    /// need INIT + CCE (44.3.4). The verb is spelled the way an
    /// application thinks: `auto_retransmit(false)` sets DAR.
    static bool auto_retransmit(bool on) {
        if (!configurable()) {
            return false;
        }
        write_cccr(Cccr::dar, !on);
        return true;
    }
    static bool auto_retransmit() { return (regs().CCCR & Cccr::dar) == 0u; }

    /// CCCR.TEST: what opens FDCAN_TEST for writing. Clearing it puts
    /// that whole register back to its reset value (44.4.4), which is
    /// what takes a loop-back down.
    static bool test_mode(bool on) {
        if (on && !configurable()) {
            return false;
        }
        write_cccr(Cccr::test, on);
        return true;
    }
    static bool test_mode() { return (regs().CCCR & Cccr::test) != 0u; }

    /// CCCR.FDOE and CCCR.BRSE, the two knobs of an FD frame. Protected.
    static bool fd_mode(FdcanFd f) {
        if (!configurable()) {
            return false;
        }
        write_cccr(Cccr::fdoe, f != FdcanFd::off);
        write_cccr(Cccr::brse, f == FdcanFd::on_with_bit_rate_switch);
        return true;
    }
    static FdcanFd fd_mode() {
        const uint32_t c = regs().CCCR;
        if ((c & Cccr::fdoe) == 0u) {
            return FdcanFd::off;
        }
        return (c & Cccr::brse) != 0u ? FdcanFd::on_with_bit_rate_switch
                                           : FdcanFd::on;
    }

    /// CCCR.NISO - the Bosch V1.0 frame format instead of ISO 11898-1's
    /// (they differ in the CRC's initialization and stuff-bit count, so
    /// two nodes that disagree cannot talk).
    static bool non_iso(bool on) {
        if (!configurable()) {
            return false;
        }
        write_cccr(Cccr::niso, on);
        return true;
    }
    static bool non_iso() { return (regs().CCCR & Cccr::niso) != 0u; }

    /// CCCR.TXP: two CAN bit times of silence after every successful
    /// transmission, so a burst from one node cannot starve the bus.
    static bool transmit_pause(bool on) {
        if (!configurable()) {
            return false;
        }
        write_cccr(Cccr::txp, on);
        return true;
    }
    static bool transmit_pause() { return (regs().CCCR & Cccr::txp) != 0u; }

    /// CCCR.EFBI: two consecutive dominant tq required before an edge is
    /// taken for hard synchronization. The errata sheets put an obligation on
    /// this bit and no reason to refuse it (ES0548 2.13.1 on the STM32G0B1,
    /// ES0621 2.18.1 on the STM32H523): with edge filtering enabled
    /// an FD frame whose integration phase ends on a falling RX edge can
    /// be received with its first bit wrong, which the CRC catches and
    /// an error frame answers. The workaround is to leave the bit clear
    /// or to accept the retransmission; nothing a driver can do.
    static bool edge_filtering(bool on) {
        if (!configurable()) {
            return false;
        }
        write_cccr(Cccr::efbi, on);
        return true;
    }
    static bool edge_filtering() { return (regs().CCCR & Cccr::efbi) != 0u; }

    /// CCCR.PXHD: with protocol exception handling DISABLED a recessive
    /// res bit is answered with a form error instead of a silent
    /// re-integration (44.3.4).
    static bool protocol_exception_disable(bool on) {
        if (!configurable()) {
            return false;
        }
        write_cccr(Cccr::pxhd, on);
        return true;
    }
    static bool protocol_exception_disable() {
        return (regs().CCCR & Cccr::pxhd) != 0u;
    }

    // ---- the test register (44.4.4) -----------------------------------------

    /// TEST.LBCK. Needs CCCR.TEST; refused otherwise, and refused while
    /// ASM stands (44.3.4's note, the other direction of restricted()).
    static bool loop_back(bool on) {
        if (!test_mode() || (on && restricted())) {
            return false;
        }
        Block& r = regs();
        r.TEST = on ? (r.TEST | Test::lbck) : (r.TEST & ~Test::lbck);
        return true;
    }
    static bool loop_back() { return (regs().TEST & Test::lbck) != 0u; }

    /// TEST.TX: what drives the pad. `sample_point` is the bench's
    /// bit-rate meter (44.3.4, "Test modes"). Needs CCCR.TEST.
    static bool tx_pin(FdcanTxPin p) {
        if (!test_mode()) {
            return false;
        }
        Block& r = regs();
        r.TEST = (r.TEST & ~Test::tx) |
                 Test::tx.of(static_cast<uint32_t>(p));
        return true;
    }
    static FdcanTxPin tx_pin() {
        return static_cast<FdcanTxPin>(Test::tx.in(regs().TEST));
    }

    /// TEST.RX: the level on FDCANn_RX as the core sees it, after the
    /// synchronizer - so it lags a pad change by a few APB periods
    /// (44.4.4's own note). True is recessive.
    static bool rx_pin() { return (regs().TEST & Test::rx) != 0u; }

    // ---- power-down (44.3.4) ------------------------------------------------

    /// CCCR.CSR, the clock stop REQUEST: the module finishes what it is
    /// transmitting, waits for bus idle, sets INIT itself and then
    /// acknowledges. Legal at any time - it is not a configuration bit.
    static void power_down(bool on) { write_cccr(Cccr::csr, on); }
    static bool power_down() { return (regs().CCCR & Cccr::csr) != 0u; }
    /// CCCR.CSA, read-only: the clocks may now be stopped.
    static bool power_down_acked() { return (regs().CCCR & Cccr::csa) != 0u; }

    // ---- the message RAM ----------------------------------------------------

    /// One word of this instance's slice, by WORD offset (0..211).
    static uint32_t ram_word(uint16_t offset) {
        return offset < ram_words ? ram()[offset] : 0u;
    }
    static bool set_ram_word(uint16_t offset, uint32_t value) {
        if (offset >= ram_words) {
            return false;
        }
        ram()[offset] = value;
        return true;
    }
    /// Zero all 212 words. The RAM's content after a reset is undefined
    /// (44.3.6), so this is not decoration: an un-zeroed filter list is
    /// 28 elements of whatever the last program left.
    static void clear_ram() {
        Word* m = ram();
        for (uint16_t i = 0; i < ram_words; ++i) {
            m[i] = 0;
        }
    }

    /// FDCAN_RWD.WDC: the message RAM watchdog's start value, counted
    /// down in fdcan_pclk periods from every RAM access and reloaded
    /// when the RAM answers. 0 disables it. Protected.
    static bool ram_watchdog(uint8_t count) {
        if (!configurable()) {
            return false;
        }
        regs().RWD = count;
        return true;
    }
    static uint8_t ram_watchdog() {
        return static_cast<uint8_t>(Rwd::wdc.in(regs().RWD));
    }
    /// RWD.WDV, the live counter.
    static uint8_t ram_watchdog_value() {
        return static_cast<uint8_t>(Rwd::wdv.in(regs().RWD));
    }

    // ---- filters (44.3.11, 44.3.12, 44.4.19, 44.4.20) -----------------------

    /// One standard filter element, written into the message RAM.
    /// THE RAM IS NOT A PROTECTED REGISTER: 44.3.6 says the list is
    /// executed from element #0 at every frame, so editing an element
    /// while the module runs is legal and takes effect at the next
    /// frame. What IS protected is how many elements the list has
    /// (RXGFC.LSS), which is why `filter_lists()` refuses and this does
    /// not.
    static bool standard_filter(uint8_t index, const FdcanStandardFilter& f) {
        if (index >= standard_filter_count || !fdcan_standard_filter_valid(f)) {
            return false;
        }
        ram()[standard_filter_start + index] = fdcan_standard_filter_word(f);
        return true;
    }
    static uint32_t standard_filter(uint8_t index) {
        return index < standard_filter_count ? ram()[standard_filter_start + index] : 0u;
    }

    /// One extended filter element, which is two words. It is switched off
    /// while the second is written, so a frame that arrives between two of
    /// the stores meets the old element, none, or the new one. What is left
    /// is a store falling inside the module's own reading of the two words,
    /// which 44.3.12 does not describe: a program that cannot accept one
    /// frame judged by half of each stop()s the module first.
    static bool extended_filter(uint8_t index, const FdcanExtendedFilter& f) {
        if (index >= extended_filter_count || !fdcan_extended_filter_valid(f)) {
            return false;
        }
        Word* m = ram() + extended_filter_start +
                               static_cast<uint16_t>(2u * index);
        m[0] = 0;   // EFEC 000: the element is disabled
        m[1] = fdcan_extended_filter_word1(f);
        m[0] = fdcan_extended_filter_word0(f);
        return true;
    }

    /// RXGFC.LSS and RXGFC.LSE - how many elements of each list are
    /// evaluated. 44.4.19: values above 28 and 8 "are interpreted as"
    /// the maximum, so the silicon clamps rather than refuses; this verb
    /// refuses instead, because a program that asks for 31 standard
    /// filters has a bug and a clamp hides it.
    static bool filter_lists(uint8_t standard, uint8_t extended) {
        if (!configurable() || standard > standard_filter_count ||
            extended > extended_filter_count) {
            return false;
        }
        Block& r = regs();
        r.RXGFC = (r.RXGFC & ~(Rxgfc::lss | Rxgfc::lse)) |
                  Rxgfc::lss.of(standard) |
                  Rxgfc::lse.of(extended);
        return true;
    }
    static uint8_t standard_filter_list() {
        return static_cast<uint8_t>(Rxgfc::lss.in(regs().RXGFC));
    }
    static uint8_t extended_filter_list() {
        return static_cast<uint8_t>(Rxgfc::lse.in(regs().RXGFC));
    }

    /// RXGFC.ANFS / RXGFC.ANFE: where a frame no filter matched goes.
    static bool non_matching(FdcanNonMatching standard, FdcanNonMatching extended) {
        if (!configurable()) {
            return false;
        }
        Block& r = regs();
        r.RXGFC = (r.RXGFC & ~(Rxgfc::anfs | Rxgfc::anfe)) |
                  Rxgfc::anfs.of(static_cast<uint32_t>(standard)) |
                  Rxgfc::anfe.of(static_cast<uint32_t>(extended));
        return true;
    }

    /// RXGFC.RRFS / RXGFC.RRFE: reject every remote frame before the
    /// filter list is even reached (44.3.6).
    static bool reject_remote(bool standard, bool extended) {
        if (!configurable()) {
            return false;
        }
        Block& r = regs();
        uint32_t v = r.RXGFC & ~(Rxgfc::rrfs | Rxgfc::rrfe);
        v |= standard ? Rxgfc::rrfs : 0u;
        v |= extended ? Rxgfc::rrfe : 0u;
        r.RXGFC = v;
        return true;
    }

    /// RXGFC.F0OM / F1OM: blocking (the reset behaviour) or overwrite.
    static bool fifo_overwrite(bool fifo0, bool fifo1) {
        if (!configurable()) {
            return false;
        }
        Block& r = regs();
        uint32_t v = r.RXGFC & ~(Rxgfc::f0om | Rxgfc::f1om);
        v |= fifo0 ? Rxgfc::f0om : 0u;
        v |= fifo1 ? Rxgfc::f1om : 0u;
        r.RXGFC = v;
        return true;
    }
    static bool fifo_overwrite(uint8_t fifo) {
        const uint32_t bit = fifo == 0u ? Rxgfc::f0om.mask : Rxgfc::f1om.mask;
        return (regs().RXGFC & bit) != 0u;
    }
    static uint32_t global_filter_config() { return regs().RXGFC; }

    /// FDCAN_XIDAM, AND-ed with every received 29-bit identifier before
    /// the extended list runs - except for a range filter whose EFT is
    /// 11 (44.3.6).
    static bool extended_mask(uint32_t mask) {
        if (!configurable() || mask > 0x1FFFFFFFu) {
            return false;
        }
        regs().XIDAM = mask;
        return true;
    }
    static uint32_t extended_mask() { return regs().XIDAM & 0x1FFFFFFFu; }

    /// FDCAN_HPMS, updated by every "set priority" match.
    static FdcanHighPriority high_priority() {
        const uint32_t v = regs().HPMS;
        FdcanHighPriority h{};
        h.extended_list = (v & Hpms::flst) != 0u;
        h.filter_index = static_cast<uint8_t>(Hpms::fidx.in(v));
        h.storage = static_cast<FdcanHighPriorityStorage>(
            Hpms::msi.in(v));
        h.buffer_index = static_cast<uint8_t>(Hpms::bidx.in(v));
        return h;
    }

    // ---- receiving (44.3.7, 44.3.8, 44.4.22 .. 44.4.25) ---------------------

    static uint32_t rx_status(uint8_t fifo) {
        return fifo == 0u ? regs().RXF0S : regs().RXF1S;
    }
    /// FnFL, the fill level: how many elements are waiting.
    static uint8_t rx_available(uint8_t fifo) {
        return static_cast<uint8_t>(Rxf0s::f0fl.in(rx_status(fifo)));
    }
    static bool rx_full(uint8_t fifo) {
        return (rx_status(fifo) & Rxf0s::f0f) != 0u;
    }
    /// RFnL: at least one frame was dropped because the FIFO was full.
    /// A copy of the IR flag, and cleared with it.
    static bool rx_lost(uint8_t fifo) {
        return (rx_status(fifo) & Rxf0s::rf0l) != 0u;
    }
    static uint8_t rx_get_index(uint8_t fifo) {
        return static_cast<uint8_t>(Rxf0s::f0gi.in(rx_status(fifo)));
    }
    static uint8_t rx_put_index(uint8_t fifo) {
        return static_cast<uint8_t>(Rxf0s::f0pi.in(rx_status(fifo)));
    }

    /// Read the element at `slot` WITHOUT acknowledging it. 44.3.7's own
    /// warning applies: reading out of turn is legal, but the
    /// acknowledge index must then NOT be written, or the get index
    /// jumps and the older elements are lost.
    static bool rx_peek(uint8_t fifo, uint8_t slot, FdcanFrame& out) {
        if (fifo > 1u || slot >= fifo_depth) {
            return false;
        }
        const uint16_t base = static_cast<uint16_t>(
            (fifo == 0u ? rx_fifo0_start : rx_fifo1_start) +
            static_cast<uint16_t>(slot) * element_words);
        Word* m = ram() + base;
        FdcanElementWords e{};
        e.w[0] = m[0];
        e.w[1] = m[1];
        const bool fd = (e.w[1] & Ram::Format::fdf) != 0u;
        const bool remote = (e.w[0] & Ram::Head::rtr) != 0u;
        const uint8_t len = fdcan_dlc_to_length(static_cast<uint8_t>(Ram::Format::dlc.in(e.w[1])), fd);
        const uint8_t words = remote ? uint8_t{0} : static_cast<uint8_t>((len + 3u) / 4u);
        for (uint8_t i = 0; i < words; ++i) {
            e.w[2 + i] = m[2 + i];
        }
        e.count = static_cast<uint8_t>(2u + words);
        out = fdcan_decode_rx(e);
        return true;
    }

    /// FDCAN_RXFnA: set the get index to `slot` + 1 and recompute the
    /// fill level. 44.3.7: after a SEQUENCE of reads it is enough to
    /// write the index of the LAST element read.
    static bool rx_acknowledge(uint8_t fifo, uint8_t slot) {
        if (fifo > 1u || slot >= fifo_depth) {
            return false;
        }
        if (fifo == 0u) {
            regs().RXF0A = slot;
        } else {
            regs().RXF1A = slot;
        }
        return true;
    }

    /// The ordinary read: the element at the get index, copied into
    /// `out` and acknowledged. False when the FIFO is empty, `out`
    /// untouched. Does not wait.
    static bool rx_read(uint8_t fifo, FdcanFrame& out) {
        if (fifo > 1u || rx_available(fifo) == 0u) {
            return false;
        }
        const uint8_t slot = rx_get_index(fifo);
        if (!rx_peek(fifo, slot, out)) {
            return false;
        }
        return rx_acknowledge(fifo, slot);
    }

    /// THE OVERWRITE MODE'S OWN READ (44.3.6, "Rx FIFO overwrite mode").
    /// When the FIFO is full and the module may overwrite, reading at
    /// the get index races the put index onto the same element - so the
    /// chapter says to start "at least at get index + 1". This verb is
    /// that rule as code; it is only different from rx_read() while the
    /// FIFO is full, and it acknowledges the element it actually read. So a
    /// FIFO FOUND FULL COSTS ITS OLDEST FRAME, which is skipped and given
    /// back unread, and nothing tells of it. The level, the index and the
    /// full flag come from one read of the status; ONE frame may then
    /// arrive while the element is copied, a second overwrites it under the
    /// copy.
    static bool rx_read_overwrite(uint8_t fifo, FdcanFrame& out) {
        if (fifo > 1u) {
            return false;
        }
        const uint32_t status = rx_status(fifo);
        if (Rxf0s::f0fl.in(status) == 0u) {
            return false;
        }
        uint8_t slot = static_cast<uint8_t>(Rxf0s::f0gi.in(status));
        if ((status & Rxf0s::f0f) != 0u) {
            slot = static_cast<uint8_t>((slot + 1u) % fifo_depth);
        }
        if (!rx_peek(fifo, slot, out)) {
            return false;
        }
        return rx_acknowledge(fifo, slot);
    }

    // ---- transmitting (44.3.9, 44.4.26 .. 44.4.34) --------------------------

    /// TXBC.TFQM: false is a FIFO (insertion order), true is a QUEUE
    /// (lowest identifier first, lowest buffer number on a tie).
    /// Protected.
    static bool tx_queue_mode(bool queue) {
        if (!configurable()) {
            return false;
        }
        Block& r = regs();
        r.TXBC = queue ? (r.TXBC | Txbc::tfqm) : (r.TXBC & ~Txbc::tfqm);
        return true;
    }
    static bool tx_queue_mode() { return (regs().TXBC & Txbc::tfqm) != 0u; }

    /// TXFQS.TFFL: how many consecutive buffers are free from the get
    /// index. READ AS ZERO IN QUEUE MODE (44.4.27) - so a queue's room
    /// is `!tx_full()`, not this.
    static uint8_t tx_free() {
        return static_cast<uint8_t>(Txfqs::tffl.in(regs().TXFQS));
    }
    static bool tx_full() { return (regs().TXFQS & Txfqs::tfqf) != 0u; }
    /// Where the next frame goes. After a tx_request() it moves only once
    /// the request is taken, which a running Tx scan delays (44.4.27):
    /// until TXBAR reads zero it still names the buffer just requested.
    static uint8_t tx_put_index() {
        return static_cast<uint8_t>(Txfqs::tfqpi.in(regs().TXFQS));
    }
    /// TXFQS.TFGI, also read as zero in queue mode.
    static uint8_t tx_get_index() {
        return static_cast<uint8_t>(Txfqs::tfgi.in(regs().TXFQS));
    }

    /// Write a frame into Tx buffer `index` WITHOUT requesting it - the
    /// half of `tx_put()` a caller needs when it adds several frames and
    /// requests them with one TXBAR write (44.3.6, "Tx FIFO").
    static bool tx_put_buffer(uint8_t index, const FdcanFrame& f) {
        if (index >= tx_buffers) {
            return false;
        }
        const auto e = fdcan_encode_tx(f);
        if (!e) {
            return false;
        }
        Word* m = ram() + tx_buffer_start +
                               static_cast<uint16_t>(index) * element_words;
        for (uint8_t i = 0; i < e->count; ++i) {
            m[i] = e->w[i];
        }
        return true;
    }

    /// FDCAN_TXBAR: request the buffers named in `mask`. WRITABLE ONLY
    /// WITH CCE CLEAR (44.3.4) - so this refuses while the module is
    /// configurable, which is the one place in this file where a verb
    /// refuses because a gate is OPEN.
    static bool tx_request(uint8_t mask) {
        if (configuration() || mask >= (1u << tx_buffers)) {
            return false;
        }
        regs().TXBAR = mask;
        return true;
    }

    /// The ordinary transmit: write at the put index and request it.
    /// Empty when the FIFO/queue is full, when the length is not one a
    /// DLC codes, or when CCE still stands; and while the request before
    /// this one waits in TXBAR for a Tx scan to end, because the put index
    /// still names that frame's buffer (44.4.27, 44.4.29). A frame is
    /// pending then, as it is when the FIFO is full: ask again, or when a
    /// transmission completes. The frame is copied into the message RAM,
    /// so the caller's storage is free when this returns; the buffer
    /// number comes back so a Tx event, or in queue mode a cancellation,
    /// can name it. Does not wait.
    static std::optional<uint8_t> tx_put(const FdcanFrame& f) {
        if (regs().TXBAR != 0u) {
            return std::nullopt;
        }
        // After TXBAR: with no request left there, this is up to date.
        const uint32_t status = regs().TXFQS;
        if ((status & Txfqs::tfqf) != 0u || configuration()) {
            return std::nullopt;
        }
        const uint8_t index = static_cast<uint8_t>(Txfqs::tfqpi.in(status));
        if (!tx_put_buffer(index, f)) {
            return std::nullopt;
        }
        if (!tx_request(static_cast<uint8_t>(1u << index))) {
            return std::nullopt;
        }
        return index;
    }

    /// FDCAN_TXBCR, the same CCE rule as TXBAR. A cancellation of a
    /// transmission already on the wire is finished at the END of it,
    /// successful or not (44.4.28). FOR THE QUEUE: 44.3.6 does not intend
    /// it for the FIFO, whose get index moves on only when the buffer
    /// cancelled is the one it names. Nothing here refuses it there.
    static bool tx_cancel(uint8_t mask) {
        if (configuration() || mask >= (1u << tx_buffers)) {
            return false;
        }
        regs().TXBCR = mask;
        return true;
    }

    static uint8_t tx_pending() { return static_cast<uint8_t>(Regs::Txbrp::trp.in(regs().TXBRP)); }
    static uint8_t tx_occurred() { return static_cast<uint8_t>(Regs::Txbto::to.in(regs().TXBTO)); }
    static uint8_t tx_cancelled() { return static_cast<uint8_t>(Regs::Txbcf::cf.in(regs().TXBCF)); }
    static uint8_t tx_cancel_requested() {
        return static_cast<uint8_t>(Regs::Txbcr::cr.in(regs().TXBCR));
    }

    /// TXBTIE / TXBCIE: which buffers raise IR.TC and IR.TCF. Not
    /// protected - a program may arm a buffer at any time. TCF is for a
    /// cancellation asked with `tx_cancel()`: a frame given up because
    /// `disable_auto_retransmit` forbids a second attempt shows in
    /// `tx_cancelled()` and as a protocol error, and raises no TCF.
    static bool tx_buffer_interrupts(uint8_t mask) {
        if (mask >= (1u << tx_buffers)) {
            return false;
        }
        regs().TXBTIE = mask;
        return true;
    }
    static uint8_t tx_buffer_interrupts() {
        return static_cast<uint8_t>(Regs::Txbtie::tie.in(regs().TXBTIE));
    }
    static bool tx_cancel_interrupts(uint8_t mask) {
        if (mask >= (1u << tx_buffers)) {
            return false;
        }
        regs().TXBCIE = mask;
        return true;
    }
    static uint8_t tx_cancel_interrupts() {
        return static_cast<uint8_t>(Regs::Txbcie::cfie.in(regs().TXBCIE));
    }

    // ---- the Tx event FIFO (44.3.10, 44.4.35, 44.4.36) ----------------------

    static uint8_t events_available() {
        return static_cast<uint8_t>(Txefs::effl.in(regs().TXEFS));
    }
    static bool events_full() { return (regs().TXEFS & Txefs::eff) != 0u; }
    static bool events_lost() { return (regs().TXEFS & Txefs::tefl) != 0u; }
    static uint8_t event_get_index() {
        return static_cast<uint8_t>(Txefs::efgi.in(regs().TXEFS));
    }
    static uint8_t event_put_index() {
        return static_cast<uint8_t>(Txefs::efpi.in(regs().TXEFS));
    }

    /// The element at the get index, acknowledged. Its two words are at
    /// EFSA + 2 x get index (44.3.6).
    static bool event_read(FdcanTxEvent& out) {
        if (events_available() == 0u) {
            return false;
        }
        const uint8_t slot = event_get_index();
        Word* m = ram() + tx_event_start +
                               static_cast<uint16_t>(slot) * event_words;
        out = fdcan_decode_event(m[0], m[1]);
        regs().TXEFA = slot;
        return true;
    }

    // ---- timestamp and timeout (44.3.4, 44.4.8 .. 44.4.11) ------------------

    /// FDCAN_TSCC. `prescaler` is in CAN BIT TIMES, 1..16, and only
    /// means anything for the internal source. Protected.
    static bool timestamp(FdcanTimestamp source, uint8_t prescaler = 1) {
        if (!configurable() || prescaler < 1u || prescaler > 16u) {
            return false;
        }
        regs().TSCC = Tscc::tcp.of(prescaler - 1u) |
                      static_cast<uint32_t>(source);
        return true;
    }
    static FdcanTimestamp timestamp() {
        return static_cast<FdcanTimestamp>(Tscc::tss.in(regs().TSCC));
    }
    static uint8_t timestamp_prescaler() {
        return static_cast<uint8_t>(
            Tscc::tcp.in(regs().TSCC) + 1u);
    }
    static uint16_t timestamp_value() {
        return static_cast<uint16_t>(regs().TSCV & 0xFFFFu);
    }
    /// A write of any value puts the internal counter back to zero; with
    /// the external source it has no effect (44.4.9).
    static void reset_timestamp() { regs().TSCV = 0; }

    /// FDCAN_TOCC: the down-counter, its reload and what starts it.
    /// Protected, and it "can only be started while INIT is cleared".
    static bool timeout(FdcanTimeoutMode mode, uint16_t period, bool enable) {
        if (!configurable()) {
            return false;
        }
        regs().TOCC = Tocc::top.of(period) |
                      Tocc::tos.of(static_cast<uint32_t>(mode)) |
                      (enable ? Tocc::etoc : 0u);
        return true;
    }
    static bool timeout_enabled() { return (regs().TOCC & Tocc::etoc) != 0u; }
    static FdcanTimeoutMode timeout_mode() {
        return static_cast<FdcanTimeoutMode>(Tocc::tos.in(regs().TOCC));
    }
    static uint16_t timeout_period() {
        return static_cast<uint16_t>(Tocc::top.in(regs().TOCC));
    }
    static uint16_t timeout_value() { return static_cast<uint16_t>(regs().TOCV & 0xFFFFu); }
    /// In CONTINUOUS mode a write presets the counter to TOP and keeps
    /// counting; under a FIFO it has no effect (44.3.4).
    static void reset_timeout() { regs().TOCV = 0; }

    // ---- status and errors (44.3.5, 44.4.12, 44.4.13) -----------------------

    /// ONE read of FDCAN_PSR, decoded. The read is destructive by
    /// design: LEC and DLEC are `rs` (they read back as 7 afterwards)
    /// and RESI/RBRS/REDL/PXE are `rc_r`. So a caller that wants both
    /// the error code and the activity must take them from ONE call -
    /// which is why this returns a struct and there is no per-field
    /// accessor.
    static FdcanStatus status() {
        const uint32_t v = regs().PSR;
        FdcanStatus s{};
        s.activity = static_cast<FdcanActivity>(Psr::act.in(v));
        s.last_error = static_cast<FdcanError>(Psr::lec.in(v));
        s.data_last_error = static_cast<FdcanError>(Psr::dlec.in(v));
        s.bus_off = (v & Psr::bo) != 0u;
        s.warning = (v & Psr::ew) != 0u;
        s.error_passive = (v & Psr::ep) != 0u;
        s.received_esi = (v & Psr::resi) != 0u;
        s.received_brs = (v & Psr::rbrs) != 0u;
        s.received_fd = (v & Psr::redl) != 0u;
        s.protocol_exception = (v & Psr::pxe) != 0u;
        s.tdcv = static_cast<uint8_t>(Psr::tdcv.in(v));
        return s;
    }

    /// ONE read of FDCAN_ECR - and the read CLEARS CEL (44.4.12's
    /// rc_r), which is why the logging counter comes back in the same
    /// struct and not from a verb of its own.
    static FdcanErrorCounters error_counters() {
        const uint32_t v = regs().ECR;
        FdcanErrorCounters e{};
        e.transmit = static_cast<uint8_t>(Ecr::tec.in(v));
        e.receive = static_cast<uint8_t>(Ecr::rec.in(v));
        e.receive_passive = (v & Ecr::rp) != 0u;
        e.logging = static_cast<uint8_t>(Ecr::cel.in(v));
        return e;
    }

    /// The two read-only identity registers. CREL is the core's release
    /// and date; ENDN must read 0x87654321 or the bus is byte-swapped
    /// (44.4.2's own note).
    static uint32_t core_release() { return regs().CREL; }
    static uint32_t endianness() { return regs().ENDN; }

    // ---- interrupts (44.4.15 .. 44.4.18) ------------------------------------

    static uint32_t flags() { return regs().IR & FdcanFlag::all; }
    /// rc_w1: writing a one clears, writing a zero does nothing.
    static void clear_flags(uint32_t mask) { regs().IR = mask & FdcanFlag::all; }

    static bool interrupts(uint32_t mask, bool on) {
        if ((mask & ~FdcanFlag::all) != 0u) {
            return false;
        }
        Block& r = regs();
        r.IE = on ? (r.IE | mask) : (r.IE & ~mask);
        return true;
    }
    static uint32_t interrupts() { return regs().IE; }

    /// FDCAN_ILS: which LINE a GROUP of flags is signalled on - seven
    /// groups and not thirty flags on this silicon. `line` 0
    /// leaves the group's bit clear, `line` 1 sets it.
    static bool interrupt_line(uint32_t groups, uint8_t line) {
        if ((groups & ~FdcanGroup::all) != 0u || line > 1u) {
            return false;
        }
        Block& r = regs();
        r.ILS = line == 1u ? (r.ILS | groups) : (r.ILS & ~groups);
        return true;
    }
    static uint32_t interrupt_line() { return regs().ILS & FdcanGroup::all; }

    /// FDCAN_ILE: the two lines themselves.
    static void interrupt_lines(bool line0, bool line1) {
        regs().ILE = (line0 ? Ile::eint0 : 0u) | (line1 ? Ile::eint1 : 0u);
    }
    static bool interrupt_line_enabled(uint8_t line) {
        const uint32_t bit = line == 0u ? Ile::eint0.mask : Ile::eint1.mask;
        return (regs().ILE & bit) != 0u;
    }

    /// Every IR flag currently routed to `line` by ILS.
    static uint32_t flags_on_line(uint8_t line) {
        const uint32_t on_one = fdcan_flags_of(regs().ILS & FdcanGroup::all);
        return line == 1u ? on_one : (FdcanFlag::all & ~on_one);
    }

    /**
     * The ISR body, one per line, called from the line's vector. A family
     * may give several instances, or another peripheral, the same vector,
     * so the body serves only the flags that are enabled, on its line, and
     * clears exactly what it returns (0 means "not mine"). A program's
     * handler calls every body that can be on the line and each answers for
     * its own; what to do with a served flag - read a FIFO, note an error -
     * is that handler's.
     */
    [[gnu::always_inline]] static uint32_t isr(uint8_t line) {
        Block& r = regs();
        const uint32_t served = r.IR & r.IE & flags_on_line(line) & FdcanFlag::all;
        if (served != 0u) {
            r.IR = served;
        }
        return served;
    }
    [[gnu::always_inline]] static uint32_t isr0() { return isr(0); }
    [[gnu::always_inline]] static uint32_t isr1() { return isr(1); }

    // ---- the whole sequence -------------------------------------------------

    /**
     * Clock the subsystem, zero the message RAM, take the
     * module into INIT + CCE and write every protected register of the
     * configuration. The module is left in INIT: filters and Tx buffers
     * are written next, and `start()` puts it on the bus. Setup's verb,
     * in main(); it waits, bounded, for the INIT handshake
     * (`init_mode()`) and for nothing else, and `c` is read once and
     * may go when it returns.
     *
     * NOT `reset()`: this verb does NOT pulse the subsystem reset,
     * because one reset serves every instance, and a program bringing up
     * two would destroy the first while entering the second. `Fdcan<n>::reset()` is the caller's, once,
     * before either `enter()`.
     *
     * False, with nothing written, when the configuration breaks a rule,
     * and false when the handshake times out.
     */
    static bool enter(const FdcanConfig& c) {
        if (!fdcan_config_valid(c)) {
            return false;
        }
        bus_clock(true);
        // A clock stop asked for in an earlier life (power_down()): while it
        // stands INIT cannot be cleared (44.3.4), and start() would fail.
        power_down(false);
        if (!init_mode(true) || !configuration(true)) {
            return false;
        }
        clear_ram();

        if (!nominal_timing(c.nominal)) {
            return false;
        }
        if (c.fd != FdcanFd::off) {
            if (!data_timing(c.data, c.transmitter_delay_compensation)) {
                return false;
            }
            if (!delay_compensation_offsets(c.tdc_offset, c.tdc_filter)) {
                return false;
            }
        }

        // The mode bits, all in CCCR, written as ONE store so a
        // half-configured module never exists between two writes.
        uint32_t cccr = regs().CCCR &
                        ~(Cccr::niso | Cccr::txp | Cccr::efbi |
                          Cccr::pxhd | Cccr::brse | Cccr::fdoe |
                          Cccr::test | Cccr::dar | Cccr::mon |
                          Cccr::asm_);
        const bool loopback = c.mode == FdcanMode::external_loop_back ||
                              c.mode == FdcanMode::internal_loop_back;
        const bool monitor = c.mode == FdcanMode::bus_monitor ||
                             c.mode == FdcanMode::internal_loop_back;
        const bool asm_bit = c.restricted || c.mode == FdcanMode::restricted;
        cccr |= c.non_iso ? Cccr::niso : 0u;
        cccr |= c.transmit_pause ? Cccr::txp : 0u;
        cccr |= c.edge_filtering ? Cccr::efbi : 0u;
        cccr |= c.protocol_exception_disable ? Cccr::pxhd : 0u;
        cccr |= c.fd == FdcanFd::on_with_bit_rate_switch ? Cccr::brse : 0u;
        cccr |= c.fd != FdcanFd::off ? Cccr::fdoe : 0u;
        cccr |= loopback ? Cccr::test : 0u;
        cccr |= c.disable_auto_retransmit ? Cccr::dar : 0u;
        cccr |= monitor ? Cccr::mon : 0u;
        cccr |= asm_bit ? Cccr::asm_ : 0u;
        regs().CCCR = cccr;
        // FDCAN_TEST is only writable now that CCCR.TEST stands.
        regs().TEST = loopback ? Test::lbck : 0u;

        if (!filter_lists(c.standard_filters, c.extended_filters) ||
            !non_matching(c.non_matching_standard, c.non_matching_extended) ||
            !reject_remote(c.reject_remote_standard, c.reject_remote_extended) ||
            !fifo_overwrite(c.rx_fifo0_overwrite, c.rx_fifo1_overwrite) ||
            !extended_mask(c.extended_mask) ||
            !tx_queue_mode(c.tx_queue) ||
            !timestamp(c.timestamp, c.timestamp_prescaler) ||
            !timeout(c.timeout_mode, c.timeout_period, c.timeout_enable) ||
            !ram_watchdog(c.ram_watchdog)) {
            return false;
        }
        clear_flags(FdcanFlag::all);
        return true;
    }

    /// The compile-time twin (the lptim.hpp / reset.hpp spelling): the
    /// same sequence, with the rule a bad configuration broke named in
    /// the assertion.
    template <FdcanConfig c>
    static bool enter() {
        static_assert(fdcan_config_valid(c),
                      "brio Fdcan: illegal configuration - restricted operation (ASM) "
                      "must not be combined with either loop-back (44.3.4); the "
                      "nominal bit time must fit NBTP's fields and 44.4.7's 4..81 tq "
                      "window with SJW no longer than BS2; a data bit time must fit "
                      "DBTP's narrower fields, 44.3.4's 4 tq floor, and must not be "
                      "SLOWER than the nominal one (44.4.3); TDCO and TDCF are seven "
                      "bits; the filter lists hold at most 28 and 8 elements "
                      "(44.4.19); XIDAM is 29 bits; and the timestamp prescaler "
                      "counts 1..16 bit times (44.4.8)");
        return enter(c);
    }

    /// Clear INIT: the bit stream processor synchronizes on eleven
    /// consecutive recessive bits and the module is on the bus. CCE is
    /// cleared BY HARDWARE with it, which is what makes TXBAR writable.
    static bool start() { return init_mode(false); }

    /// Set INIT: transfers stop, TX goes recessive, the error counters
    /// are UNCHANGED and no configuration register moves (44.3.4).
    static bool stop() { return init_mode(true); }

    /// Off the bus, every interrupt masked and every group back on line 0;
    /// the rest of the configuration stands. The clock gate STAYS OPEN: it
    /// is every instance's, and closing it would stop another one in the
    /// middle of a frame. A program that has released all of them closes it
    /// with `bus_clock(false)`. Does NOT pulse the reset, for the reason
    /// `enter()` does not. The pads are the program's, and given back with
    /// `FdcanPad<sel>::release()`.
    static void release() {
        stop();
        regs().IE = 0;
        regs().ILE = 0;
        regs().ILS = 0;
    }

private:
    static void write_cccr(uint32_t bit, bool on) {
        Block& r = regs();
        r.CCCR = on ? (r.CCCR | bit) : (r.CCCR & ~bit);
    }
};

} // namespace brio
