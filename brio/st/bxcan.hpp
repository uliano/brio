/*
 * bxcan.hpp
 *
 * ST's bxCAN, the Basic Extended CAN controller: what a program uses to put
 * a node on a classic CAN bus, or to test one with no bus at all in
 * loop-back. One driver, a template over the chip's table (BxcanChip
 * below), for every chip that carries the block. A program includes its
 * family's header (brio/stm32f4/can.hpp) and uses the names that header
 * gives: `Can<n>` is an instance, and `CanFrame`, `CanTiming`, `CanFilter`,
 * `CanOptions` and `CanPins` are its vocabulary. The smallest use, a node at
 * 500 kbit/s on an STM32F4 (docs/st/bxcan.md has every other):
 *
 *     using Bus = brio::Can<1>;
 *     constexpr brio::CanPins pads{.rx = {'A', 11, brio::PinFunction::af9},
 *                                  .tx = {'A', 12, brio::PinFunction::af9}};
 *     constexpr auto timing = brio::can_timing_for(brio::apb_hz(clock, false), 500'000);
 *     static_assert(brio::can_timing_valid(timing), "no exact 500 kbit/s from this PCLK1");
 *
 *     Bus::clock(true);
 *     Bus::filter_clock(true);
 *     Bus::claim_pads<pads>();
 *     (void)Bus::init_mode(true);
 *     (void)Bus::options({.auto_bus_off = true});
 *     (void)Bus::timing(timing);
 *     (void)Bus::filter_init(true);
 *     (void)Bus::filter(brio::can_filter_accept_all(0));
 *     (void)Bus::filter_init(false);
 *     if (!Bus::start()) {
 *         // eleven recessive bits never came: the line is held dominant
 *     }
 *
 * Who calls what, and from where. Every verb is a register verb with no
 * guard of its own, and nothing here masks interrupts: the configuring
 * ones are setup calls or an active object's, never two contexts at once
 * on one instance. What waits: init_mode(), start(), sleep() and
 * request_bus_off_recovery() wait for the controller's acknowledge, bounded
 * at `ack_spins` reads of the status register, and answer false when the
 * bound runs out. transmit() and receive() never wait: transmit() answers
 * nothing when no mailbox is free and copies the frame into the mailbox, so
 * the caller's frame is free when it returns; receive() copies the output
 * mailbox and releases it. tx_isr(), rx_isr(fifo) and sce_isr() are the
 * bodies of the program's handlers for the vectors tx_irq(), rx_irq(fifo)
 * and sce_irq() name, and nothing else calls them. The bit time is computed
 * from the rate of the bus clock, so the clock is configured first.
 *
 * The vocabulary is shared, a bus active object is not offered. `CanFrame`,
 * `CanTiming` and `CanError` are util/can.hpp's; this file binds BTR's field
 * widths into the shared search and keeps what is the bxCAN's alone, the
 * filter banks with their four shapes and the mailbox's outcome
 * (docs/design/can.md says why there is no task above it).
 *
 * Section and figure numbers are RM0090's (STM32F405 to F439); 32.x is 30.x
 * in RM0390 (STM32F446). What shapes the file:
 *
 * 1. Three modes, each a request with an acknowledge (32.4). INRQ and SLEEP
 *    are asked for in MCR; INAK and SLAK in MSR say it has arrived, after
 *    the frame on the bus has ended. Leaving either mode also costs a
 *    synchronization, eleven consecutive recessive bits on the receive pad,
 *    and in loop-back too. The state after a reset is sleep, not normal.
 *
 * 2. The bit time is counted in periods of the bus clock (32.7.7): the
 *    quantum is (BRP + 1) of them, the bit 1 + TS1 + TS2 quanta, the sample
 *    point after the first 1 + TS1. BTR opens in initialization mode only
 *    (32.9.1), and the two test-mode bits live in it.
 *
 * 3. Three transmit mailboxes and two orders (32.7.1): the lowest
 *    identifier first, ties by mailbox number, or the order of the requests
 *    with TXFP. A mailbox may be written only while it is empty (32.9.1),
 *    so transmit() takes the frame whole and refuses without room.
 *
 * 4. Two receive FIFOs three frames deep, and the overrun policy is a
 *    choice (32.7.3): with RFLM clear a fourth frame overwrites the last one
 *    stored, with it set the fourth is dropped.
 *
 * 5. The filter banks (32.7.4) are one 32-bit filter or two 16-bit ones
 *    each, a mask or a list, for one FIFO or the other. Their shape opens
 *    only under FINIT, which stops reception; a bank's two values open while
 *    the bank is inactive too (32.9.1). The filter match index a received
 *    frame carries numbers the filters of its FIFO in the order of their
 *    banks and counts the filters of inactive banks too.
 *
 * 6. Two instances can share one table of banks, the first one's: the
 *    second then filters through registers of the first and needs the
 *    first's clock on, which is what filter_clock() is for.
 */

#pragma once

#include <stdint.h>

#include <concepts>
#include <optional>

#include "st/chip.hpp"
#include "st/regs/bxcan.hpp"
#include "util/can.hpp"
#include "util/register.hpp"

namespace brio {

// =============================================================================
// Vocabulary
// =============================================================================

/// What BTR holds of a timing (32.9.2): a ten-bit BRP, TS1 four bits, TS2
/// three, SJW two - a bit of three to twenty-five quanta.
inline constexpr CanTimingLimits can_timing_limits{1024, 16, 8, 4, 3, 25};

/**
 * THE TIMING SEARCH for this block, at compile time: the EXACT
 * `bitrate_hz` from `pclk_hz`, the rate of the bus the block sits on
 * (32.7.7), with the sample point as close to `sample_permille` as the
 * segment limits allow. It is util/can.hpp's search under this block's
 * limits, and an empty timing when the clock cannot divide into the rate
 * exactly.
 */
constexpr CanTiming can_timing_for(uint32_t pclk_hz, uint32_t bitrate_hz, uint16_t sample_permille = 875) {
    return can_timing_search(pclk_hz, bitrate_hz, can_timing_limits, sample_permille);
}

/// Whether a timing fits BTR.
constexpr bool can_timing_valid(const CanTiming& t) {
    return can_timing_fits(t, can_timing_limits);
}

// ---- filters -----------------------------------------------------------------

/// FS1R: one 32-bit filter a bank, or two 16-bit ones.
enum class CanFilterScale : uint8_t { dual16 = 0, single32 = 1 };

/// FM1R: the bank's two registers are an identifier and a mask, or two
/// (four, at 16 bits) identifiers to match exactly.
enum class CanFilterMode : uint8_t { mask = 0, list = 1 };

/**
 * One filter bank's whole configuration. `r1` and `r2` are the bank's two
 * 32-bit registers, laid out as figure 342 says for the scale and mode
 * chosen: can_filter32() and can_filter16_pair() build them.
 */
struct CanFilter {
    uint8_t bank = 0;
    CanFilterScale scale = CanFilterScale::single32;
    CanFilterMode mode = CanFilterMode::mask;
    uint8_t fifo = 0;
    uint32_t r1 = 0;
    uint32_t r2 = 0;
    bool active = true;
};

/**
 * A 32-bit filter word (figure 342, "one 32-bit filter"): a standard
 * identifier or an extended one's upper eleven bits in 31:21, the lower
 * eighteen in 20:3, IDE in bit 2, RTR in bit 1, bit 0 zero. The same layout
 * serves as the IDENTIFIER and as the MASK: a mask word is built by passing
 * the bits that must match, so can_filter32(0x7FF, false, false) looks at
 * the whole standard identifier and lets IDE and RTR through.
 */
constexpr uint32_t can_filter32(uint32_t id, bool extended, bool remote) {
    const uint32_t body = extended ? (id << 3) : (id << 21);
    return body | (extended ? (1u << 2) : 0u) | (remote ? (1u << 1) : 0u);
}

/// The IDE and RTR bits alone, for a mask that asks for them whatever the
/// identifier.
constexpr uint32_t can_filter32_flags_mask(bool match_ide, bool match_rtr) {
    return (match_ide ? (1u << 2) : 0u) | (match_rtr ? (1u << 1) : 0u);
}

/**
 * A 16-bit filter half (figure 342, the 16-bit rows): the upper eleven
 * identifier bits in 15:5, RTR in bit 4, IDE in bit 3, an extended
 * identifier's bits 17 to 15 in 2:0. A 16-bit filter sees only the top of
 * an extended identifier, the price of having four of them in one bank.
 */
constexpr uint16_t can_filter16(uint32_t id, bool extended, bool remote) {
    const uint32_t stid = extended ? (id >> 18) : id;
    const uint32_t ext_high = extended ? ((id >> 15) & 0x7u) : 0u;
    return static_cast<uint16_t>(((stid & 0x7FFu) << 5) | (remote ? (1u << 4) : 0u) | (extended ? (1u << 3) : 0u) |
                                 ext_high);
}

/// Two 16-bit halves into one bank register: the LOW half is the lower
/// filter number, the high half the next one. In a mask bank the low half
/// is the identifier and the high half its mask.
constexpr uint32_t can_filter16_pair(uint16_t low, uint16_t high) {
    return (static_cast<uint32_t>(high) << 16) | low;
}

/// The bank every program starts with: one 32-bit mask filter with a mask
/// of zero, which admits every frame to `fifo`.
constexpr CanFilter can_filter_accept_all(uint8_t bank, uint8_t fifo = 0) {
    return CanFilter{bank, CanFilterScale::single32, CanFilterMode::mask, fifo, 0u, 0u, true};
}

// ---- the rest of the vocabulary ------------------------------------------------

/// What a transmit mailbox's flags say once RQCP stands (32.9.2).
struct CanTxResult {
    bool completed = false;          ///< RQCP: the request, to send or to abort, is done
    bool ok = false;                 ///< TXOK: it was sent and acknowledged
    bool arbitration_lost = false;   ///< ALST
    bool error = false;              ///< TERR
};

/// The bits of IER: the register is a flat set of enables (32.9.2).
enum class CanInterrupt : uint32_t {
    tx_mailbox_empty = BxcanRegs::Ier::tmeie,
    fifo0_pending = BxcanRegs::Ier::fmpie0,
    fifo0_full = BxcanRegs::Ier::ffie0,
    fifo0_overrun = BxcanRegs::Ier::fovie0,
    fifo1_pending = BxcanRegs::Ier::fmpie1,
    fifo1_full = BxcanRegs::Ier::ffie1,
    fifo1_overrun = BxcanRegs::Ier::fovie1,
    error_warning = BxcanRegs::Ier::ewgie,
    error_passive = BxcanRegs::Ier::epvie,
    bus_off = BxcanRegs::Ier::bofie,
    last_error_code = BxcanRegs::Ier::lecie,
    error = BxcanRegs::Ier::errie,
    wakeup = BxcanRegs::Ier::wkuie,
    sleep_ack = BxcanRegs::Ier::slkie,
};

/// The two pads of a node, a program's CanPins, each with the alternate
/// function the data sheet gives the signal there.
template <typename Sel>
struct BxcanPins {
    Sel rx;
    Sel tx;
};

template <typename Sel>
constexpr bool can_pins_valid(const BxcanPins<Sel>& p) {
    return p.rx.valid() && p.tx.valid() && !(p.rx.port == p.tx.port && p.rx.pin == p.tx.pin);
}

/**
 * MCR's behaviour bits, as one configuration (32.9.2). The defaults are the
 * register's reset values, so a program states only what it wants changed.
 */
struct CanOptions {
    bool time_triggered = false;     ///< TTCM: the 16-bit timer and the time stamps
    bool auto_bus_off = false;       ///< ABOM: leave bus-off without software
    bool auto_wakeup = false;        ///< AWUM: leave sleep on bus activity
    bool no_retransmit = false;      ///< NART: one attempt per request
    bool fifo_locked = false;        ///< RFLM: on overrun keep the three oldest
    bool tx_fifo_priority = false;   ///< TXFP: transmit in request order, not by identifier
    bool debug_freeze = true;        ///< DBF: stop with the core halted
};

/// Where an instance's filter banks are: the instance whose registers hold
/// them, how many there are (0: the chip's table does not know, and every
/// filter verb refuses), and whether two instances share them, the owner
/// the lower ones and the other those from CAN2SB up.
struct BxcanFilterBlock {
    uint8_t owner;
    uint8_t banks;
    bool shared;
};

/**
 * What a chip's table says of its instances (StChip in st/chip.hpp is the
 * part every block asks for).
 */
template <typename C>
concept BxcanChip = StChip<C> && requires(typename C::PinPull pull) {
    /// A pad's pull, in the family's word.
    { typename C::PinPull{pull} };
    { C::template present<1>() } -> std::same_as<bool>;
    { C::template regs<1>() } -> std::same_as<BxcanRegs::Block<typename C::Word>&>;
    /// The four vectors of an instance: the mailboxes', one a FIFO, the
    /// errors' and the status changes'.
    { C::template tx_irq<1>() } -> std::same_as<typename C::Irq>;
    { C::template rx_irq<1>(uint8_t{0}) } -> std::same_as<typename C::Irq>;
    { C::template sce_irq<1>() } -> std::same_as<typename C::Irq>;
    /// The instance's own clock gate and its own reset.
    C::template can_clock<1>(true);
    { C::template can_clock<1>() } -> std::same_as<bool>;
    C::template can_reset<1>();
    { C::template filters<1>() } -> std::same_as<BxcanFilterBlock>;
    /// Whether the time-triggered mode may be set: false where an erratum
    /// forbids it.
    { C::time_triggered_works } -> std::convertible_to<bool>;
    /// The speed of a transmit pad whose program names none.
    { C::can_tx_speed } -> std::convertible_to<typename C::PinSpeed>;
};

// =============================================================================
// The instance
// =============================================================================

/**
 * One bxCAN instance, a program's Can<n>. The opening comment has the whole
 * sequence that brings one up.
 *
 * The pads are the application's: `CanPins` names the two with the
 * alternate function the data sheet gives them and claim_pads() configures
 * them. A loop-back self-test needs the receive pad alone, held recessive
 * by its own pull-up.
 */
template <typename C, uint8_t n>
struct Bxcan {
    static_assert(BxcanChip<C>);
    static_assert(C::template present<n>(), "brio Can: this device has no such bxCAN instance (its family's page "
                                            "says which part has which)");

    Bxcan() = delete;

private:
    using R = BxcanRegs;
    static constexpr BxcanFilterBlock block = C::template filters<n>();
    static_assert(block.banks <= R::banks_most);

public:
    static constexpr uint8_t instance = n;

    [[gnu::always_inline]] static auto& regs() { return C::template regs<n>(); }

    /// The instance whose registers hold the filter banks this one filters
    /// through, and that instance's registers.
    static constexpr uint8_t filter_master = block.owner;
    [[gnu::always_inline]] static auto& filter_regs() { return C::template regs<filter_master>(); }

    /// How many banks those registers have, and 0 where the chip's table
    /// does not know: every filter verb then refuses.
    static constexpr uint8_t filter_banks = block.banks;

    /// The four vectors (32.8).
    static constexpr auto tx_irq() { return C::template tx_irq<n>(); }
    static constexpr auto rx_irq(uint8_t fifo) { return C::template rx_irq<n>(fifo); }
    static constexpr auto sce_irq() { return C::template sce_irq<n>(); }

    /// Whether MCR.TTCM may be set on this chip: false where an erratum
    /// forbids it.
    static constexpr bool time_triggered_supported() { return C::time_triggered_works; }

    /// A bounded wait's budget, in reads of MSR. The longest wait of a sound
    /// bus is the rest of a frame, 160 bit times at most, or eleven recessive
    /// bits.
    static constexpr uint32_t ack_spins = 200'000u;

    // ---- the clock gates -----------------------------------------------------

    /// This instance's own gate.
    static void clock(bool on) { C::template can_clock<n>(on); }
    static bool clock() { return C::template can_clock<n>(); }

    /// The gate of the instance that holds this one's FILTER banks: the same
    /// gate, unless this is the second of a pair. A filter write with it
    /// shut is lost without a sign.
    static void filter_clock(bool on) { C::template can_clock<filter_master>(on); }
    static bool filter_clock() { return C::template can_clock<filter_master>(); }

    /// The instance's reset line: every register of it back to its reset
    /// value, and with the first of a pair the filter banks both share.
    static void reset_block() { C::template can_reset<n>(); }

    // ---- the pads ------------------------------------------------------------

    /**
     * Both pads into their alternate function, the transmitter's push-pull,
     * the receiver's with the pull the caller names: a transceiver drives
     * it, so `none` is right with one attached, and `up` holds it recessive
     * with nothing attached.
     */
    template <BxcanPins<typename C::PinSel> pins>
    static void claim_pads(typename C::PinPull rx_pull = C::PinPull::none,
                           typename C::PinSpeed tx_speed = C::can_tx_speed) {
        static_assert(can_pins_valid(pins), "brio Can: the two pads must be on ports this package bonds, and must "
                                            "not be the same pad");
        C::template Pad<pins.tx>::function(pins.tx.function, {.speed = tx_speed});
        C::template Pad<pins.rx>::function(pins.rx.function, {.pull = rx_pull});
    }

    /// The receiver's pad alone: what a node in loop-back or one that only
    /// listens needs.
    template <typename C::PinSel rx>
    static void claim_rx_pad(typename C::PinPull pull = C::PinPull::up) {
        static_assert(rx.valid(), "brio Can: that pad is not on a port this package bonds");
        C::template Pad<rx>::function(rx.function, {.pull = pull});
    }

    // ---- the three modes (32.4) -----------------------------------------------

    static bool in_init() { return (regs().MSR & R::Msr::inak) != 0u; }
    static bool in_sleep() { return (regs().MSR & R::Msr::slak) != 0u; }
    /// Neither acknowledged: the block takes part in bus activity.
    static bool in_normal() { return (regs().MSR & (R::Msr::inak | R::Msr::slak)) == 0u; }

    /**
     * Enter or leave initialization mode, and wait for INAK to agree.
     * Entering also clears SLEEP: 32.4.3 has software "setting INRQ and
     * clearing the SLEEP bit" to go from sleep to initialization. A frame
     * being sent or received ends first (32.9.2).
     */
    static bool init_mode(bool on) {
        if (on) {
            regs().MCR = (regs().MCR & ~R::Mcr::sleep) | R::Mcr::inrq;
        } else {
            regs().MCR = regs().MCR & ~R::Mcr::inrq;
        }
        return wait(R::Msr::inak, on);
    }

    /// Leave initialization mode and take part in the bus: init_mode(false)
    /// under the name the sequence deserves. It costs eleven recessive bits
    /// on the receive pad, and false says that they did not come.
    static bool start() { return init_mode(false); }

    /// MCR.SLEEP, from normal mode and back: the block's clock stopped, its
    /// mailboxes still readable. Waits for SLAK. Leaving sleep synchronizes
    /// as leaving initialization does.
    static bool sleep(bool on) {
        if (on) {
            regs().MCR = regs().MCR | R::Mcr::sleep;
        } else {
            regs().MCR = regs().MCR & ~R::Mcr::sleep;
        }
        return wait(R::Msr::slak, on);
    }

    /// MCR.RESET: the block's own reset. MCR and the FIFOs' counts go back
    /// to their reset values and the block sleeps (32.9.2); the bit clears
    /// itself. The transmit status SURVIVES it: a mailbox that had completed
    /// still says so, and an enable set then enters the transmit vector at
    /// once. clear_result() a mailbox, or reset_block(), takes that down.
    static void master_reset() { regs().MCR = regs().MCR | R::Mcr::reset; }

    /**
     * The behaviour bits of MCR, all at once. REFUSED WHOLE (false, nothing
     * written) when `time_triggered` is asked for on a chip whose erratum
     * forbids it.
     */
    static bool options(const CanOptions& o) {
        if (o.time_triggered && !time_triggered_supported()) {
            return false;
        }
        uint32_t v = regs().MCR & (R::Mcr::inrq | R::Mcr::sleep);
        v |= o.time_triggered ? R::Mcr::ttcm : 0u;
        v |= o.auto_bus_off ? R::Mcr::abom : 0u;
        v |= o.auto_wakeup ? R::Mcr::awum : 0u;
        v |= o.no_retransmit ? R::Mcr::nart : 0u;
        v |= o.fifo_locked ? R::Mcr::rflm : 0u;
        v |= o.tx_fifo_priority ? R::Mcr::txfp : 0u;
        v |= o.debug_freeze ? R::Mcr::dbf : 0u;
        regs().MCR = v;
        return true;
    }

    /// What MCR holds now.
    static CanOptions options() {
        const uint32_t v = regs().MCR;
        return CanOptions{(v & R::Mcr::ttcm) != 0u, (v & R::Mcr::abom) != 0u, (v & R::Mcr::awum) != 0u,
                          (v & R::Mcr::nart) != 0u, (v & R::Mcr::rflm) != 0u, (v & R::Mcr::txfp) != 0u,
                          (v & R::Mcr::dbf) != 0u};
    }

    // ---- the bit timing and the test modes (32.9.2, 32.5) -----------------------

    /**
     * BTR: the bit time and the two test-mode bits, one register and so one
     * write. REFUSED unless the block is in initialization mode, where alone
     * the register opens (32.9.1), or when the timing does not fit it.
     */
    static bool timing(const CanTiming& t, bool loopback = false, bool silent = false) {
        if (!can_timing_valid(t) || !in_init()) {
            return false;
        }
        regs().BTR = R::Btr::brp.of(t.brp - 1u) | R::Btr::ts1.of(t.ts1 - 1u) | R::Btr::ts2.of(t.ts2 - 1u) |
                     R::Btr::sjw.of(t.sjw - 1u) | (loopback ? R::Btr::lbkm : 0u) | (silent ? R::Btr::silm : 0u);
        return true;
    }

    /// What BTR holds now, in the same units.
    static CanTiming timing() {
        const uint32_t v = regs().BTR;
        CanTiming t{};
        t.brp = static_cast<uint16_t>(R::Btr::brp.in(v) + 1u);
        t.ts1 = static_cast<uint8_t>(R::Btr::ts1.in(v) + 1u);
        t.ts2 = static_cast<uint8_t>(R::Btr::ts2.in(v) + 1u);
        t.sjw = static_cast<uint8_t>(R::Btr::sjw.in(v) + 1u);
        return t;
    }

    static bool loopback() { return (regs().BTR & R::Btr::lbkm) != 0u; }
    static bool silent() { return (regs().BTR & R::Btr::silm) != 0u; }

    // ---- transmission (32.7.1, 32.9.3) -------------------------------------------

    /// Mailbox `mb` (0 to 2) holds no pending request and may be written.
    static bool mailbox_empty(uint8_t mb) {
        return mb < R::mailboxes && (regs().TSR & (R::Tsr::tme0 << mb)) != 0u;
    }

    /// TSR.CODE: the number of the next free mailbox, or, with all three
    /// pending, of the one that will be sent last.
    static uint8_t next_mailbox() { return static_cast<uint8_t>(R::Tsr::code.in(regs().TSR)); }

    /// How many of the three are free.
    static uint8_t free_mailboxes() {
        const uint32_t tsr = regs().TSR;
        return static_cast<uint8_t>(R::Tsr::tme0.in(tsr) + R::Tsr::tme1.in(tsr) + R::Tsr::tme2.in(tsr));
    }

    /// TSR.LOWx: of several pending, this mailbox will be sent last. False
    /// when only one is pending (32.9.2).
    static bool lowest_priority(uint8_t mb) {
        return mb < R::mailboxes && (regs().TSR & (R::Tsr::low0 << mb)) != 0u;
    }

    /**
     * Put a frame in a free mailbox and request its transmission; the
     * mailbox number, or nothing when all three are pending or the frame is
     * malformed.
     *
     * The length and the data go first and the identifier LAST, with TXRQ in
     * the same store: the request ends the mailbox's emptiness, and with it
     * the right to write there (32.7.1). The length register is written
     * whole: its other two fields serve the time-triggered mode, and after a
     * reset what it holds is undefined (32.9.3).
     */
    static std::optional<uint8_t> transmit(const CanFrame& f) {
        if (!can_frame_valid(f)) {
            return std::nullopt;
        }
        const uint32_t tsr = regs().TSR;
        const uint32_t mb = R::Tsr::code.in(tsr);
        if ((tsr & R::Tsr::tme0 << mb & all_empty) == 0u) {
            return std::nullopt;
        }
        auto& box = regs().tx[mb];
        box.TDTR = f.length;
        box.TDLR = static_cast<uint32_t>(f.data[0]) | (static_cast<uint32_t>(f.data[1]) << 8) |
                   (static_cast<uint32_t>(f.data[2]) << 16) | (static_cast<uint32_t>(f.data[3]) << 24);
        box.TDHR = static_cast<uint32_t>(f.data[4]) | (static_cast<uint32_t>(f.data[5]) << 8) |
                   (static_cast<uint32_t>(f.data[6]) << 16) | (static_cast<uint32_t>(f.data[7]) << 24);
        box.TIR = (f.extended ? ((f.id << 3) | R::Tir::ide) : (f.id << 21)) | (f.remote ? R::Tir::rtr : 0u) |
                  R::Tir::txrq;
        return static_cast<uint8_t>(mb);
    }

    /// TSR.ABRQx: give up on a pending request. A mailbox not yet on the
    /// wire empties at once, one being sent when its frame ends, with the
    /// outcome that frame had (32.7.1).
    static bool abort(uint8_t mb) {
        if (mb >= R::mailboxes) {
            return false;
        }
        regs().TSR = R::Tsr::abrq0 << (R::mailbox_flags_each * mb);
        return true;
    }

    /// RQCP and the three flags it governs, for one mailbox.
    static CanTxResult result(uint8_t mb) {
        return mb < R::mailboxes ? outcome(regs().TSR, mb) : CanTxResult{};
    }

    /// Clear RQCP, which clears TXOK, ALST and TERR of that mailbox too
    /// (32.9.2). A store of the one bit: the others are cleared by ones.
    static bool clear_result(uint8_t mb) {
        if (mb >= R::mailboxes) {
            return false;
        }
        regs().TSR = R::Tsr::rqcp0 << (R::mailbox_flags_each * mb);
        return true;
    }

    // ---- reception (32.7.3, 32.9.3) ------------------------------------------------

    /// FMP: how many frames wait in FIFO `fifo`, 0 to 3.
    static uint8_t pending(uint8_t fifo) { return static_cast<uint8_t>(R::Rfr::fmp.in(fifo_reg(fifo))); }
    /// FULL: three are.
    static bool full(uint8_t fifo) { return (fifo_reg(fifo) & R::Rfr::full) != 0u; }
    /// FOVR: a fourth arrived and one frame was lost, which one is
    /// `fifo_locked`'s choice.
    static bool overrun(uint8_t fifo) { return (fifo_reg(fifo) & R::Rfr::fovr) != 0u; }

    static void clear_full(uint8_t fifo) { fifo_reg(fifo) = R::Rfr::full; }
    static void clear_overrun(uint8_t fifo) { fifo_reg(fifo) = R::Rfr::fovr; }

    /// The FIFO's oldest frame WITHOUT releasing it, for a handler that
    /// wants to look before it takes.
    static std::optional<CanFrame> peek(uint8_t fifo) {
        if (fifo >= R::fifos || pending(fifo) == 0u) {
            return std::nullopt;
        }
        auto& box = regs().rx[fifo];
        const uint32_t rir = box.RIR;
        const uint32_t rdtr = box.RDTR;
        CanFrame f{};
        f.extended = (rir & R::Rir::ide) != 0u;
        f.id = f.extended ? (rir >> 3) : (rir >> 21);
        f.remote = (rir & R::Rir::rtr) != 0u;
        f.length = static_cast<uint8_t>(R::Rdtr::dlc.in(rdtr));
        f.filter_index = static_cast<uint8_t>(R::Rdtr::fmi.in(rdtr));
        f.timestamp = static_cast<uint16_t>(R::Rdtr::time.in(rdtr));
        const uint32_t low = box.RDLR;
        const uint32_t high = box.RDHR;
        f.data[0] = static_cast<uint8_t>(low);
        f.data[1] = static_cast<uint8_t>(low >> 8);
        f.data[2] = static_cast<uint8_t>(low >> 16);
        f.data[3] = static_cast<uint8_t>(low >> 24);
        f.data[4] = static_cast<uint8_t>(high);
        f.data[5] = static_cast<uint8_t>(high >> 8);
        f.data[6] = static_cast<uint8_t>(high >> 16);
        f.data[7] = static_cast<uint8_t>(high >> 24);
        return f;
    }

    /// RFOM: let the oldest frame go, so that the next can be read. On an
    /// empty FIFO it has no effect (32.9.2).
    static bool release(uint8_t fifo) {
        if (fifo >= R::fifos) {
            return false;
        }
        fifo_reg(fifo) = R::Rfr::rfom;
        return true;
    }

    /// The common case: take the oldest frame and release it.
    static std::optional<CanFrame> receive(uint8_t fifo) {
        const auto f = peek(fifo);
        if (f) {
            (void)release(fifo);
        }
        return f;
    }

    // ---- errors (32.7.6, 32.9.2) ----------------------------------------------------

    /// The transmit error counter's low byte: the counter is nine bits wide
    /// and the register carries eight, so a node that has just gone off the
    /// bus (above 255) reads a SMALL number here.
    static uint8_t tec() { return static_cast<uint8_t>(R::Esr::tec.in(regs().ESR)); }
    static uint8_t rec() { return static_cast<uint8_t>(R::Esr::rec.in(regs().ESR)); }

    /// EWGF: a counter has reached 96. EPVF: one has passed 127 and the node
    /// is error passive. BOFF: the transmit counter passed 255 and the node
    /// is off the bus, sending and receiving nothing.
    static bool error_warning() { return (regs().ESR & R::Esr::ewgf) != 0u; }
    static bool error_passive() { return (regs().ESR & R::Esr::epvf) != 0u; }
    static bool bus_off() { return (regs().ESR & R::Esr::boff) != 0u; }

    /// The three flags folded into the vocabulary's one state, and the two
    /// counters as its pair: one read of ESR each.
    static CanErrorState error_state() {
        const uint32_t esr = regs().ESR;
        return can_error_state((esr & R::Esr::ewgf) != 0u, (esr & R::Esr::epvf) != 0u, (esr & R::Esr::boff) != 0u);
    }
    static CanErrorCounters error_counters() {
        const uint32_t esr = regs().ESR;
        return CanErrorCounters{static_cast<uint8_t>(R::Esr::tec.in(esr)), static_cast<uint8_t>(R::Esr::rec.in(esr))};
    }

    static CanError last_error() { return static_cast<CanError>(R::Esr::lec.in(regs().ESR)); }
    /// Write the "set by software" code, so that a later read tells a new
    /// error from an old one. LEC is the one writable field of ESR.
    static void mark_error() { regs().ESR = R::Esr::lec.of(static_cast<uint32_t>(CanError::no_change)); }

    /**
     * Ask for the bus-off recovery a node without `auto_bus_off` needs: set
     * and clear INRQ (32.7.6). The 128 times 11 recessive bits the standard
     * demands are counted AFTER that, in normal mode, for in initialization
     * mode the block does not watch the pad: this verb starts the recovery
     * and bus_off() says when it has ended.
     */
    static bool request_bus_off_recovery() { return init_mode(true) && start(); }

    // ---- the master status register (32.9.2) ------------------------------------

    /// The level of the receive pad now, and at the last sample point: a bus
    /// stuck dominant reads 0 here with no frame to say so.
    static bool rx_level() { return (regs().MSR & R::Msr::rx) != 0u; }
    static bool last_sample() { return (regs().MSR & R::Msr::samp) != 0u; }
    static bool receiving() { return (regs().MSR & R::Msr::rxm) != 0u; }
    static bool transmitting() { return (regs().MSR & R::Msr::txm) != 0u; }

    /// The three event flags of MSR: an enabled error condition was raised,
    /// a start of frame was seen in sleep, sleep was entered.
    static bool error_flag() { return (regs().MSR & R::Msr::erri) != 0u; }
    static bool wakeup_flag() { return (regs().MSR & R::Msr::wkui) != 0u; }
    static bool sleep_ack_flag() { return (regs().MSR & R::Msr::slaki) != 0u; }
    static void clear_error_flag() { regs().MSR = R::Msr::erri; }
    static void clear_wakeup_flag() { regs().MSR = R::Msr::wkui; }
    static void clear_sleep_ack_flag() { regs().MSR = R::Msr::slaki; }

    // ---- interrupts (32.8, 32.9.2) -----------------------------------------------

    static void interrupt(CanInterrupt i, bool on) {
        const uint32_t m = static_cast<uint32_t>(i);
        regs().IER = on ? (regs().IER | m) : (regs().IER & ~m);
    }
    static bool interrupt(CanInterrupt i) { return (regs().IER & static_cast<uint32_t>(i)) != 0u; }
    /// Every enable off.
    static void interrupts_off() { regs().IER = 0; }

    // ---- the filter banks (32.7.4, 32.9.4) ---------------------------------------

    /// FMR.FINIT, the window the banks' shape is written in. WHILE IT STANDS
    /// NOTHING IS RECEIVED, on either instance of a pair (32.4.1): a window
    /// and not a mode to live in.
    static bool filter_init(bool on) {
        if (filter_banks == 0u) {
            return false;
        }
        auto& f = filter_regs();
        f.FMR = on ? (f.FMR | R::Fmr::finit) : (f.FMR & ~R::Fmr::finit);
        return true;
    }
    static bool filter_initializing() { return filter_banks != 0u && (filter_regs().FMR & R::Fmr::finit) != 0u; }

    /**
     * FMR.CAN2SB, the bank where the first instance's filters end and the
     * second's begin, the one number a pair has to agree on: 14 after a
     * reset, the number of banks to give the second none. REFUSED where
     * there is no pair, and outside filter initialization: with FINIT clear
     * the silicon keeps the old split without a sign (measured on an
     * STM32F446: 20 written, 14 read back). The verb does not open the
     * window itself, for it stops reception on both instances and only the
     * caller knows when that will do.
     */
    static bool start_bank(uint8_t bank) {
        if (!block.shared || bank > filter_banks || !filter_initializing()) {
            return false;
        }
        auto& f = filter_regs();
        f.FMR = (f.FMR & ~R::Fmr::can2sb) | R::Fmr::can2sb.of(bank);
        return true;
    }
    /// The split now, and 0 where there is no pair.
    static uint8_t start_bank() {
        return block.shared ? static_cast<uint8_t>(R::Fmr::can2sb.in(filter_regs().FMR)) : uint8_t{0};
    }

    /// The first bank THIS instance's frames are filtered through, and the
    /// one after its last.
    static uint8_t first_bank() { return n == filter_master ? uint8_t{0} : start_bank(); }
    static uint8_t bank_limit() { return block.shared && n == filter_master ? start_bank() : filter_banks; }
    /// Whether `bank` is this instance's. The split is enforced here because
    /// the silicon does not: a write to a bank on the other side of it
    /// lands, and the frames it admits arrive at the other instance.
    static bool bank_ok(uint8_t bank) { return bank < bank_limit() && bank >= first_bank(); }

    /**
     * One filter bank, whole: the scale, the mode, the FIFO, the two values
     * and whether it is in use. REFUSED, and nothing written, when the bank
     * is not this instance's, when the FIFO is not 0 or 1, and outside
     * filter initialization when the bank does not already have the scale,
     * the mode and the FIFO asked for: those open only under FINIT (32.9.1).
     * The two values open with the bank inactive too, so new identifiers for
     * a bank of the same shape need no window and stop no reception.
     */
    static bool filter(const CanFilter& c) {
        if (!bank_ok(c.bank) || c.fifo >= R::fifos) {
            return false;
        }
        auto& f = filter_regs();
        const uint32_t b = 1uL << c.bank;
        const uint32_t scale = c.scale == CanFilterScale::single32 ? b : 0u;
        const uint32_t mode = c.mode == CanFilterMode::list ? b : 0u;
        const uint32_t fifo = c.fifo == 1u ? b : 0u;
        if (filter_initializing()) {
            f.FA1R = f.FA1R & ~b;
            f.FS1R = (f.FS1R & ~b) | scale;
            f.FM1R = (f.FM1R & ~b) | mode;
            f.FFA1R = (f.FFA1R & ~b) | fifo;
        } else {
            if ((f.FS1R & b) != scale || (f.FM1R & b) != mode || (f.FFA1R & b) != fifo) {
                return false;
            }
            f.FA1R = f.FA1R & ~b;
        }
        f.bank[c.bank].FR1 = c.r1;
        f.bank[c.bank].FR2 = c.r2;
        if (c.active) {
            f.FA1R = f.FA1R | b;
        }
        return true;
    }

    /// What a bank holds now, whatever wrote it.
    static std::optional<CanFilter> filter(uint8_t bank) {
        if (!bank_ok(bank)) {
            return std::nullopt;
        }
        auto& f = filter_regs();
        const uint32_t b = 1uL << bank;
        CanFilter c{};
        c.bank = bank;
        c.scale = (f.FS1R & b) != 0u ? CanFilterScale::single32 : CanFilterScale::dual16;
        c.mode = (f.FM1R & b) != 0u ? CanFilterMode::list : CanFilterMode::mask;
        c.fifo = (f.FFA1R & b) != 0u ? 1u : 0u;
        c.r1 = f.bank[bank].FR1;
        c.r2 = f.bank[bank].FR2;
        c.active = (f.FA1R & b) != 0u;
        return c;
    }

    /// Whether a bank is in use, on its own: the cheap way to silence a
    /// filter without rewriting it. It needs no window.
    static bool filter_active(uint8_t bank, bool on) {
        if (!bank_ok(bank)) {
            return false;
        }
        auto& f = filter_regs();
        const uint32_t b = 1uL << bank;
        f.FA1R = on ? (f.FA1R | b) : (f.FA1R & ~b);
        return true;
    }
    static bool filter_active(uint8_t bank) {
        return bank_ok(bank) && (filter_regs().FA1R & (1uL << bank)) != 0u;
    }

    /// Every bank of THIS instance out of use.
    static bool filters_off() {
        if (filter_banks == 0u) {
            return false;
        }
        const uint32_t mine = (1uL << bank_limit()) - (1uL << first_bank());
        filter_regs().FA1R = filter_regs().FA1R & ~mine;
        return true;
    }

    // ---- the handlers' bodies ------------------------------------------------------

    /// What the transmit vector found: the three mailboxes' outcomes, taken
    /// from one read, with RQCP cleared for each that had completed.
    struct CanTxEvent {
        CanTxResult mailbox[R::mailboxes];
    };

    [[gnu::always_inline]] static CanTxEvent tx_isr() {
        const uint32_t tsr = regs().TSR;
        CanTxEvent e{};
        for (uint8_t mb = 0; mb < R::mailboxes; ++mb) {
            e.mailbox[mb] = outcome(tsr, mb);
        }
        const uint32_t clear = tsr & (R::Tsr::rqcp0 | R::Tsr::rqcp1 | R::Tsr::rqcp2);
        if (clear != 0u) {
            regs().TSR = clear;
        }
        return e;
    }

    /// What a receive vector found. The FRAMES are not taken here: they are
    /// the handler's to read with receive(), as many as `pending` says. FULL
    /// and FOVR are cleared, for nothing else would take them down and the
    /// vector would be entered again at once.
    struct CanRxEvent {
        uint8_t pending = 0;
        bool full = false;
        bool overrun = false;
    };

    [[gnu::always_inline]] static CanRxEvent rx_isr(uint8_t fifo) {
        CanRxEvent e{};
        if (fifo >= R::fifos) {
            return e;
        }
        const uint32_t r = fifo_reg(fifo);
        e.pending = static_cast<uint8_t>(R::Rfr::fmp.in(r));
        e.full = (r & R::Rfr::full) != 0u;
        e.overrun = (r & R::Rfr::fovr) != 0u;
        const uint32_t clear = r & (R::Rfr::full | R::Rfr::fovr);
        if (clear != 0u) {
            fifo_reg(fifo) = clear;
        }
        return e;
    }

    /// What the error and status vector found: the error picture as ESR
    /// holds it, and the two events that share the vector. MSR's three flags
    /// are cleared; ESR's own bits are states, which end with their
    /// condition.
    struct CanStatusEvent {
        bool error = false;
        bool wakeup = false;
        bool sleep_ack = false;
        bool warning = false;
        bool passive = false;
        bool bus_off = false;
        CanError last_error = CanError::none;
        uint8_t tec = 0;
        uint8_t rec = 0;
    };

    [[gnu::always_inline]] static CanStatusEvent sce_isr() {
        const uint32_t msr = regs().MSR;
        CanStatusEvent e{};
        e.error = (msr & R::Msr::erri) != 0u;
        e.wakeup = (msr & R::Msr::wkui) != 0u;
        e.sleep_ack = (msr & R::Msr::slaki) != 0u;
        const uint32_t clear = msr & (R::Msr::erri | R::Msr::wkui | R::Msr::slaki);
        if (clear != 0u) {
            regs().MSR = clear;
        }
        const uint32_t esr = regs().ESR;
        e.warning = (esr & R::Esr::ewgf) != 0u;
        e.passive = (esr & R::Esr::epvf) != 0u;
        e.bus_off = (esr & R::Esr::boff) != 0u;
        e.last_error = static_cast<CanError>(R::Esr::lec.in(esr));
        e.tec = static_cast<uint8_t>(R::Esr::tec.in(esr));
        e.rec = static_cast<uint8_t>(R::Esr::rec.in(esr));
        return e;
    }

    // ---- teardown -------------------------------------------------------------------

    /// This instance asleep with every interrupt off (master_reset() says
    /// what that leaves standing) and its clock off. The FILTER banks are
    /// not touched: a second instance may be using them.
    static void release_instance() {
        interrupts_off();
        master_reset();
        clock(false);
    }

private:
    static constexpr uint32_t all_empty = R::Tsr::tme0 | R::Tsr::tme1 | R::Tsr::tme2;

    [[gnu::always_inline]] static auto& fifo_reg(uint8_t fifo) { return regs().RFR[fifo == 0u ? 0u : 1u]; }

    [[gnu::always_inline]] static CanTxResult outcome(uint32_t tsr, uint8_t mb) {
        const uint32_t v = tsr >> (R::mailbox_flags_each * mb);
        return CanTxResult{(v & R::Tsr::rqcp0) != 0u, (v & R::Tsr::txok0) != 0u, (v & R::Tsr::alst0) != 0u,
                           (v & R::Tsr::terr0) != 0u};
    }

    static bool wait(uint32_t acknowledge, bool set) {
        for (uint32_t spins = 0; spins < ack_spins; ++spins) {
            if (((regs().MSR & acknowledge) != 0u) == set) {
                return true;
            }
        }
        return false;
    }
};

} // namespace brio
