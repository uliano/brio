/*
 * i2c_v1.hpp (st)
 *
 * ST's I2C, version 1: the block whose transfers advance by sequences of
 * software, a status register read and another register written, with one
 * byte of buffer and no byte counter. The STM32F4 carries it as I2C1 to
 * I2C3. One driver over a table each family writes (I2cV1Chip, below): a
 * program includes its family's header (stm32f4/i2c.hpp) and uses the names
 * that header gives - I2c<n>, I2cHost<...>, I2cClient<...>. Section numbers
 * are RM0090's; docs/st/i2c_v1.md has the other manuals'.
 *
 * The layers are those of every brio bus driver (docs/design/i2c-bus.md),
 * and the target role beside them:
 *
 *   I2c<n>          the resource: one instance's registers as verbs, in both
 *                   roles, its clock gate and its reset, and the SMBus half.
 *                   It decides nothing;
 *   I2cHost<...>    the transfer task util/i2c_bus.hpp drives: one Request
 *                   is one bus tenure, the wire held from a START to the
 *                   STOP that ends it;
 *   I2cClient<...>  the target role: a polled surface and two ISR bodies. A
 *                   client is a protocol, and the protocol is the
 *                   application's.
 *
 * and under them the arithmetic of the clock registers, pure functions a
 * program may evaluate at compile time.
 *
 * Who calls what. init(), commit(), unstick(), recover() and release() are
 * called from the main context. start() belongs to the bus active object (an
 * object the kernel serves one event at a time from the main loop). isr(),
 * error_isr() and dma_isr() are the bodies of the event vector, the error
 * vector and the two DMA channels' vectors; each returns true on the edge that
 * ends the tenure, and the vector's body posts TransferDone{status()} there. A
 * Request's buffers are loans (kernel/borrowed.hpp): the requester keeps
 * them valid and unchanged until the reply lands.
 *
 * What waits, and for how long. start() waits in its caller, for the last
 * tenure's STOP to leave the wire (stop_drain_us) and for BUSY to fall
 * (bus_free_us); release() and a crystal's fail_over() wait for that STOP too.
 * unstick() spins 5 us a half bit, nine pulses and a STOP at most. In a
 * handler nothing waits but a few looks at one flag (settle_polls), and a bit's
 * time where a DMA channel has failed two bytes from a read's end. No verb
 * masks interrupts for longer than one decision, but I2c<n>::pe_cycle(),
 * which says why it does for nine register accesses.
 *
 * THE MACHINE the chapter prescribes is a set of software sequences, each of
 * which holds SCL low until it completes (27.3.2 and 27.3.3): SB up, read SR1
 * and write the address into DR (EV5); ADDR up, read SR1 then SR2 (EV6); TXE,
 * write DR (EV8); TXE and BTF, the last byte is out, STOP or a repeated START
 * (EV8_2); RXNE, read DR (EV7). A controller that receives has a procedure
 * per length: one byte wants ACK cleared before ADDR is, and STOP set right
 * after; two want POS set with ACK, ACK cleared after ADDR, and the pair read
 * behind one BTF; three or more run on RXNE until three remain, then wait for
 * BTF twice, the first clearing ACK and reading byte N-2, the second setting
 * STOP and reading N-1 and N. TXE and RXNE interrupt only while the byte pump
 * needs them (ITBUFEN); BTF, under ITEVTEN alone, carries the rest.
 *
 * What the silicon asks of the code:
 *
 *  - CR1 IS NOT WRITTEN WHILE START, STOP OR PEC STANDS (27.6.1's note: "a
 *    risk of setting a second STOP, START or PEC request"). A tenure is
 *    complete when its STOP is REQUESTED, and nothing marks a controller's
 *    own STOP leaving - STOPF is the target's flag - so the next start() waits
 *    for the bit before it touches CR1.
 *
 *  - THE EVENT FLAGS ARE LEVELS THAT OUTLIVE A TENURE: BTF stands until the
 *    STOP requested behind it is on the wire. So ITEVTEN is up from start() to
 *    the completion and down between tenures, and down too while a DMA channel
 *    carries a phase, where a late channel leaves BTF up with nothing for the
 *    vector to do.
 *
 *  - A controller's BERR is no evidence. "Detection of bus error has no effect
 *    on the I2C-bus transfer in controller mode and the communication can
 *    continue normally" (ES0206 2.10.1, which says it may also rise where
 *    there was none), and 27.3.4 says the same of a real one. The host clears
 *    it, counts it (spurious_bus_errors()) and lets the tenure run on.
 *
 *  - A START may not come out after a misplaced STOP, and the workaround is
 *    SWRST (ES0206 2.10.3): recover() is that reset, so a tenure that never
 *    answers and is timed out by the arbiter comes back through it.
 *
 *  - The set-up time of a repeated START may be violated in standard mode
 *    between 88 and 100 kHz (ES0206 2.10.4). A write-then-read Request makes
 *    one: repeated_start_setup_at_risk(speed) says when, and the workaround,
 *    fast mode or a slower standard mode, is the program's to take.
 *
 *  - The bus clock is stated three times over: FREQ carries it in whole
 *    megahertz (2 to 50, 27.6.2), CCR divides it into the SCL period, and
 *    TRISE bounds the loop that watches SCL rise. i2c_v1_timing_for() solves
 *    the three for a register value; CCR is rounded up, so the bus never runs
 *    faster than asked, and the wire's rise times are arguments, because they
 *    are the wire's.
 *
 * The errata numbers are ES0206's; the same six items are in the errata sheet
 * of every STM32F4 (docs/st/i2c_v1.md lists them).
 */

#pragma once

#include <stdint.h>

#include <concepts>
#include <optional>
#include <span>
#include <type_traits>

#include "kernel/borrowed.hpp"
#include "kernel/post.hpp"
#include "st/chip.hpp"
#include "st/regs/i2c_v1.hpp"
#include "util/clock.hpp"
#include "util/delay_rate.hpp"
#include "util/i2c_bus.hpp"
#include "util/register.hpp"
#include "util/vector_need.hpp"

namespace brio {

// =============================================================================
// The vocabulary
// =============================================================================

/// The SR1 bits (27.6.6).
struct I2cV1Flag {
    I2cV1Flag() = delete;
    static constexpr uint32_t start_bit = I2cV1Regs::Sr1::sb;
    static constexpr uint32_t address = I2cV1Regs::Sr1::addr;
    static constexpr uint32_t byte_finished = I2cV1Regs::Sr1::btf;
    static constexpr uint32_t header10 = I2cV1Regs::Sr1::add10;
    static constexpr uint32_t stop = I2cV1Regs::Sr1::stopf;
    static constexpr uint32_t rx_not_empty = I2cV1Regs::Sr1::rxne;
    static constexpr uint32_t tx_empty = I2cV1Regs::Sr1::txe;
    static constexpr uint32_t bus_error = I2cV1Regs::Sr1::berr;
    static constexpr uint32_t arbitration_lost = I2cV1Regs::Sr1::arlo;
    static constexpr uint32_t ack_failure = I2cV1Regs::Sr1::af;
    static constexpr uint32_t overrun = I2cV1Regs::Sr1::ovr;
    static constexpr uint32_t pec_error = I2cV1Regs::Sr1::pecerr;
    static constexpr uint32_t timeout = I2cV1Regs::Sr1::timeout;
    static constexpr uint32_t smb_alert = I2cV1Regs::Sr1::smbalert;
    /// What ITERREN puts on the error vector: the seven that fall by writing 0.
    static constexpr uint32_t errors =
        bus_error | arbitration_lost | ack_failure | overrun | pec_error | timeout | smb_alert;
};

/// The CR2 bits an engine moves in one store (I2cV1::control2()).
struct I2cV1Enable {
    I2cV1Enable() = delete;
    static constexpr uint32_t error = I2cV1Regs::Cr2::iterren;
    static constexpr uint32_t event = I2cV1Regs::Cr2::itevten;
    static constexpr uint32_t buffer = I2cV1Regs::Cr2::itbufen;
    static constexpr uint32_t dma = I2cV1Regs::Cr2::dmaen;
    static constexpr uint32_t dma_last = I2cV1Regs::Cr2::last;
    static constexpr uint32_t all = error | event | buffer | dma | dma_last;
};

/// The CR1 bits PE = 0 clears that are the PROGRAM'S SETTINGS rather than
/// one transfer's. 27.6.1 names five bits the hardware clears with PE: ALERT,
/// PEC, POS, ACK and START. ACK decides whether the next address match and
/// the bytes after it are answered, and ALERT holds the SMBA pad low until the
/// program lets it go: settings both. The other three are requests of the
/// transfer under way, and a PE cycle may drop them.
inline constexpr uint32_t i2c_v1_pe_settings = I2cV1Regs::Cr1::ack | I2cV1Regs::Cr1::alert;

/// The two speeds 27.1 names; the block has no Fast-mode Plus.
enum class I2cV1Speed : uint8_t { standard_100k = 0, fast_400k = 1 };

inline constexpr uint8_t i2c_v1_speed_count = 2;

constexpr uint32_t i2c_v1_speed_hz(I2cV1Speed s) {
    return s == I2cV1Speed::fast_400k ? 400'000UL : 100'000UL;
}

/// Fast mode's two duty shapes (CCR.DUTY): low to high 2, or 16 to 9.
enum class I2cV1Duty : uint8_t { ratio_2 = 0, ratio_16_9 = 1 };

/// What the three timing registers hold for one speed at one bus clock.
struct I2cV1Timing {
    uint8_t freq_mhz = 0;   ///< CR2.FREQ, the bus clock in whole MHz
    uint16_t ccr = 0;       ///< CCR with FS and DUTY
    uint8_t trise = 0;      ///< TRISE, the rise time in bus periods plus one

    constexpr bool operator==(const I2cV1Timing&) const = default;
};

/// 27.6.2's window for FREQ, and 27.3.2's floor per mode.
inline constexpr uint32_t i2c_v1_min_pclk_hz = 2'000'000UL;
inline constexpr uint32_t i2c_v1_min_fast_pclk_hz = 4'000'000UL;
inline constexpr uint32_t i2c_v1_max_pclk_hz = 50'000'000UL;

/// CCR is twelve bits with a floor of 4, of 1 in fast mode's 16/9 duty
/// (27.6.8); TRISE is six bits.
inline constexpr uint16_t i2c_v1_ccr_mask = static_cast<uint16_t>(I2cV1Regs::Ccr::ccr.mask);
inline constexpr uint16_t i2c_v1_ccr_min_standard = 4;
inline constexpr uint16_t i2c_v1_ccr_min_fast = 1;
inline constexpr uint8_t i2c_v1_trise_mask = static_cast<uint8_t>(I2cV1Regs::Trise::trise.mask);

/// The I2C specification's longest SCL rise times, from which TRISE is set
/// when the program states nothing else.
inline constexpr uint16_t i2c_v1_standard_rise_ns = 1000;
inline constexpr uint16_t i2c_v1_fast_rise_ns = 300;

/**
 * 27.6.8's arithmetic: SCL = pclk / (2 x CCR) in standard mode, pclk / (3 x
 * CCR) in fast mode at duty 2 and pclk / (25 x CCR) at duty 16/9, with CCR
 * ROUNDED UP - a bus at most as fast as asked - and kept at the chapter's
 * floor. TRISE is `rise_ns` in whole bus periods plus one (27.6.9), the
 * specification's own rise time when it is 0.
 *
 * Nullopt outside FREQ's window (2 to 50 MHz, from 4 MHz for fast mode), and
 * when CCR would not fit its twelve bits or TRISE its six.
 */
constexpr std::optional<I2cV1Timing> i2c_v1_timing_for(uint32_t pclk, I2cV1Speed speed,
                                                       I2cV1Duty duty = I2cV1Duty::ratio_2, uint16_t rise_ns = 0) {
    if (pclk < i2c_v1_min_pclk_hz || pclk > i2c_v1_max_pclk_hz) {
        return {};
    }
    const bool fast = speed == I2cV1Speed::fast_400k;
    if (fast && pclk < i2c_v1_min_fast_pclk_hz) {
        return {};
    }
    if (rise_ns == 0u) {
        rise_ns = fast ? i2c_v1_fast_rise_ns : i2c_v1_standard_rise_ns;
    }
    const uint32_t hz = i2c_v1_speed_hz(speed);
    const uint32_t div = fast ? (duty == I2cV1Duty::ratio_16_9 ? 25UL : 3UL) * hz : 2UL * hz;
    uint32_t ccr = (pclk + div - 1UL) / div;
    const uint32_t floor = fast && duty == I2cV1Duty::ratio_16_9 ? i2c_v1_ccr_min_fast : i2c_v1_ccr_min_standard;
    if (ccr < floor) {
        ccr = floor;   // slower than asked, never faster
    }
    if (ccr > i2c_v1_ccr_mask) {
        return {};
    }
    // Nanoseconds times hertz: 1000 x 50e6 overflows 32 bits.
    const uint32_t trise = static_cast<uint32_t>((static_cast<uint64_t>(rise_ns) * pclk) / 1'000'000'000ULL) + 1UL;
    if (trise > i2c_v1_trise_mask) {
        return {};
    }
    uint32_t bits = ccr;
    if (fast) {
        bits |= I2cV1Regs::Ccr::fs;
        if (duty == I2cV1Duty::ratio_16_9) {
            bits |= I2cV1Regs::Ccr::duty;
        }
    }
    return I2cV1Timing{static_cast<uint8_t>(pclk / 1'000'000UL), static_cast<uint16_t>(bits),
                       static_cast<uint8_t>(trise)};
}

/// What a timing produces by the arithmetic; the rise time and the input
/// filters lengthen it a little on the wire (27.6.8's closing note).
constexpr uint32_t i2c_v1_scl_hz(uint32_t pclk, I2cV1Timing t) {
    const uint32_t ccr = t.ccr & i2c_v1_ccr_mask;
    if (ccr == 0u) {
        return 0;
    }
    if ((t.ccr & I2cV1Regs::Ccr::fs) == 0u) {
        return pclk / (2UL * ccr);
    }
    return pclk / (((t.ccr & I2cV1Regs::Ccr::duty) != 0u ? 25UL : 3UL) * ccr);
}

/// ES0206 2.10.4: the set-up time of a REPEATED START may be violated in
/// controller standard mode between 88 and 100 kHz, whatever the bus clock,
/// where the target stretches the clock or SCL rises in more than 300 ns.
constexpr bool i2c_v1_repeated_start_at_risk(I2cV1Speed speed, uint32_t scl_hz_in_force) {
    return speed == I2cV1Speed::standard_100k && scl_hz_in_force > 88'000UL;
}

/// The two noise filters (27.6.10), on a chip whose block has FLTR. The
/// defaults are the reset state.
struct I2cV1Filter {
    bool analog = true;     ///< ANOFF inverted
    uint8_t digital = 0;    ///< DNF[3:0] in bus periods, 0 = off

    constexpr bool operator==(const I2cV1Filter&) const = default;
};

/// Table 122's ceiling on DNF: the longest digital filter that keeps the data
/// hold time inside the bus specification with the analog filter off. ADVICE
/// and not a refusal: 27.3.5 allows more "if the system can support maximum
/// hold time violation". Zero below the band the table starts at.
constexpr uint8_t i2c_v1_digital_filter_max(uint32_t pclk, I2cV1Speed speed) {
    const bool fast = speed == I2cV1Speed::fast_400k;
    if (pclk < 2'000'000UL) {
        return 0;
    }
    if (pclk <= 5'000'000UL) {
        return fast ? 0 : 2;
    }
    if (pclk <= 10'000'000UL) {
        return fast ? 0 : 12;
    }
    if (pclk <= 20'000'000UL) {
        return fast ? 1 : 15;
    }
    if (pclk <= 30'000'000UL) {
        return fast ? 7 : 15;
    }
    if (pclk <= 40'000'000UL) {
        return fast ? 13 : 15;
    }
    return 15;
}

/// A target's addresses (27.3.2): one 7- or 10-bit own address, a second
/// 7-bit one (ENDUAL), the general call.
struct I2cV1AddressConfig {
    uint16_t own = 0;                 ///< 7 bits unshifted, or 10 with ten_bit
    bool ten_bit = false;
    std::optional<uint8_t> second{};  ///< OAR2: a second 7-bit address
    bool general_call = false;
};

constexpr bool i2c_v1_address_config_valid(const I2cV1AddressConfig& a) {
    if (a.ten_bit) {
        return a.own <= 0x3FFu && !a.second;   // OAR2 is 7-bit addressing's (27.6.4)
    }
    return a.own <= 0x7Fu && (!a.second || *a.second <= 0x7Fu);
}

/// SMBus, as 27.3.7 configures it: the mode, which of the two device types
/// this side is, and the address resolution protocol.
struct I2cV1SmbusConfig {
    bool enabled = false;
    bool host = false;   ///< SMBTYPE: false = SMBus device, true = SMBus host
    bool arp = false;    ///< ENARP
};

enum class I2cV1Signal : uint8_t { scl, sda, smba };

/**
 * The two lines and the SMBus alert, each a pad with the alternate function
 * the part's data sheet gives it, and `speed`, the slew class of the pads
 * this end drives low: medium by default, because an open drain's rising
 * edge is the pull-up's whatever the class, and a flying wire is never driven
 * at the fastest one. `smba` may be left out: it is claimed only by a program
 * that uses the alert (claim_smba_pad()).
 */
template <typename Sel, typename Speed>
struct I2cV1Pins {
    Sel scl{};
    Sel sda{};
    Sel smba{};
    Speed speed = Speed::medium;
};

template <typename C>
using I2cV1PinsOf = I2cV1Pins<typename C::PinSel, typename C::PinSpeed>;

/// Both lines named, each pad one its chip can route the signal to, and no
/// two signals on one pad.
template <typename C>
constexpr bool i2c_v1_pins_valid(uint8_t n, const I2cV1PinsOf<C>& p) {
    if (!p.scl.valid() || !p.sda.valid() || !C::pad_carries(n, I2cV1Signal::scl, p.scl) ||
        !C::pad_carries(n, I2cV1Signal::sda, p.sda)) {
        return false;
    }
    const auto same = [](const auto& a, const auto& b) { return a.port == b.port && a.pin == b.pin; };
    if (same(p.scl, p.sda)) {
        return false;
    }
    if (!p.smba.valid()) {
        return true;
    }
    return C::pad_carries(n, I2cV1Signal::smba, p.smba) && !same(p.scl, p.smba) && !same(p.sda, p.smba);
}

// =============================================================================
// The chip's table
// =============================================================================

/**
 * What a chip tells the drivers about its I2Cs, beside StChip (st/chip.hpp).
 * A family writes one table (Stm32f4I2c in stm32f4/i2c.hpp), and the host's
 * model another (brio/host/sim_i2c_v1.hpp). `n` is the instance's number.
 *
 * On a chip with DMA engines also, checked where a program names an engine:
 *
 *     static constexpr bool engine_carries<n, Engine, transmit>()
 *                                                   its beats are bytes and it can take the instance's request
 *     static void engine_start<Tx>(std::span<const uint8_t>)   the channel known idle: no test
 */
template <typename C>
concept I2cV1Chip = StChip<C> && std::same_as<typename C::Regs, I2cV1Regs> &&
                    requires(const typename C::PinSel sel, uint32_t hz, bool on) {
    typename C::PinPull;
    { C::PinPull::none } -> std::convertible_to<typename C::PinPull>;
    { C::PinPull::up } -> std::convertible_to<typename C::PinPull>;
    /// The instance: is it there, where are its registers, its event line and
    /// its error line.
    { C::template present<1>() } -> std::same_as<bool>;
    { C::template regs<1>() } -> std::same_as<typename C::Regs::template Block<typename C::Word>&>;
    { C::template event_irq<1>() } -> std::same_as<typename C::Irq>;
    { C::template error_irq<1>() } -> std::same_as<typename C::Irq>;
    /// Its bus clock gate, written and read, its reset pulse, and the rate of
    /// that bus when the core runs at `hz`: the clock the block divides.
    C::template bus_clock<1>(on);
    { C::template bus_clock<1>() } -> std::same_as<bool>;
    C::template reset<1>();
    { C::bus_hz(hz) } -> std::same_as<uint32_t>;
    /// Whether the block has FLTR, the noise filters.
    { C::has_filter } -> std::convertible_to<bool>;
    /// Whether a pad carries a signal of the instance.
    { C::pad_carries(uint8_t{1}, I2cV1Signal::scl, sel) } -> std::same_as<bool>;
    /// The two DMA request numbers, on a controller that has such.
    { C::template dma_rx_request<1>() } -> std::convertible_to<uint8_t>;
    { C::template dma_tx_request<1>() } -> std::convertible_to<uint8_t>;
};

// =============================================================================
// The resource
// =============================================================================

/**
 * One instance's registers as verbs: a family's I2c<n>. Each verb stores what
 * it names and nothing else; one whose combination the chapter declares
 * wrong, or whose register this chip has not, refuses (false, nothing
 * written). They are register accesses a program makes from setup or from the
 * context that owns the instance, never from two at once, and none waits. The
 * verbs that write CR1 want START, STOP and PEC down (27.6.1): the caller's to
 * see to (starting(), stopping(), pec_pending()).
 */
template <I2cV1Chip C, uint8_t n>
struct I2cV1 {
    static_assert(C::template present<n>(),
                  "brio I2c: this device has no I2C instance of that number (the family's device_tables.hpp says which)");

    I2cV1() = delete;

    using Chip = C;
    using Regs = I2cV1Regs;
    using Cr1 = Regs::Cr1;
    using Cr2 = Regs::Cr2;
    using Sr2 = Regs::Sr2;

    static constexpr uint8_t number = n;
    static constexpr typename C::Irq event_irq = C::template event_irq<n>();
    static constexpr typename C::Irq error_irq = C::template error_irq<n>();
    /// Whether the block has the noise filters' register.
    static constexpr bool has_filter = C::has_filter;

    [[gnu::always_inline]] static auto& regs() { return C::template regs<n>(); }
    static constexpr uint8_t dma_rx_request() { return C::template dma_rx_request<n>(); }
    static constexpr uint8_t dma_tx_request() { return C::template dma_tx_request<n>(); }

    // ---- the gate and the reset ------------------------------------------------
    static void bus_clock(bool on) { C::template bus_clock<n>(on); }
    static bool bus_clock() { return C::template bus_clock<n>(); }
    /// The RCC's pulse: every register at its reset value.
    static void reset() { C::template reset<n>(); }

    // ---- the timing -----------------------------------------------------------
    /// FREQ, CCR and TRISE, with PE cleared on the way in: the last two "must be
    /// configured only when the I2C is disabled" (27.6.8, 27.6.9). PE is left
    /// DOWN: the caller raises it when the whole configuration stands.
    static void timing(I2cV1Timing t) {
        auto& r = regs();
        r.CR1 = r.CR1 & ~Cr1::pe;
        r.CR2 = (r.CR2 & ~Cr2::freq.mask) | Cr2::freq.of(t.freq_mhz);
        r.CCR = t.ccr;
        r.TRISE = t.trise;
    }
    static I2cV1Timing timing() {
        auto& r = regs();
        return I2cV1Timing{static_cast<uint8_t>(Cr2::freq.in(r.CR2)), static_cast<uint16_t>(r.CCR),
                           static_cast<uint8_t>(Regs::Trise::trise.in(r.TRISE))};
    }

    /// The two noise filters (27.3.5). Refused where the block has no FLTR,
    /// where the length would not fit its four bits, and while PE stands
    /// (27.6.10).
    static bool filter(const I2cV1Filter& f) {
        if constexpr (has_filter) {
            if (f.digital > 15u || enabled()) {
                return false;
            }
            regs().FLTR = (f.analog ? 0u : uint32_t{Regs::Fltr::anoff}) | Regs::Fltr::dnf.of(f.digital);
            return true;
        } else {
            (void)f;
            return false;
        }
    }
    static I2cV1Filter filter() {
        if constexpr (has_filter) {
            const uint32_t v = regs().FLTR;
            return I2cV1Filter{(v & Regs::Fltr::anoff) == 0u, static_cast<uint8_t>(Regs::Fltr::dnf.in(v))};
        } else {
            return I2cV1Filter{};
        }
    }

    // ---- the own addresses ------------------------------------------------------
    /// OAR1, OAR2 and ENGC, refused by i2c_v1_address_config_valid()'s rules.
    /// OAR1's bit 14 "should always be kept at 1 by software" (27.6.3).
    static bool addresses(const I2cV1AddressConfig& a) {
        if (!i2c_v1_address_config_valid(a)) {
            return false;
        }
        const uint32_t own = a.own;
        regs().OAR1 = Regs::Oar1::bit14 | (a.ten_bit ? Regs::Oar1::addmode | own : own << 1);
        regs().OAR2 = a.second ? Regs::Oar2::endual | Regs::Oar2::add2.of(*a.second) : 0u;
        general_call(a.general_call);
        return true;
    }

    /// Whether the block holds a configured TARGET: an own address in OAR1
    /// (bit 14 alone makes it non-zero), a second one, or the general call.
    /// addresses() alone writes the three and each resets to zero, so a block a
    /// controller brought up from its reset reads all three as zero: the fact
    /// by which the host and the client of one instance tell each other apart.
    static bool holds_target() {
        auto& r = regs();
        return r.OAR1 != 0u || (r.OAR2 & Regs::Oar2::endual) != 0u || (r.CR1 & Cr1::engc) != 0u;
    }

    // ---- the peripheral -----------------------------------------------------------
    static void enable() { cr1(Cr1::pe, true); }
    /// 27.6.1: "in controller mode, this bit must not be reset before the end
    /// of the communication".
    static void disable() { cr1(Cr1::pe, false); }
    static bool enabled() { return (regs().CR1 & Cr1::pe) != 0u; }

    /**
     * A PE CYCLE THAT KEEPS THE PROGRAM'S SETTINGS: PE cleared, held down
     * across three reads of CR1, set again, and ACK and ALERT
     * (i2c_v1_pe_settings) written back as they stood. PE down resets the
     * state machines and the status flags and leaves CR2, the addresses and
     * the clock registers.
     *
     * The three reads are the window, both of whose bounds are measured
     * (docs/stm32f4/i2c.md): two stores next to each other are not always seen
     * as a level by the block, and a window of a microsecond makes a target
     * deaf to a controller that opens its next tenure at once. So the window
     * and the write-back, nine accesses, run with interrupts masked: a handler
     * inside would hold PE down for its own length, or run with ACK still down.
     *
     * FOR A TARGET, AT A READ'S CLOSING NACK. It cuts whatever tenure is open,
     * the lines released mid-byte, and is never for a controller's tenure.
     */
    static void pe_cycle() {
        const uint32_t kept = regs().CR1 & i2c_v1_pe_settings;
        typename C::Guard guard;   // the PE-low window and the write-back
        disable();
        (void)enabled();
        (void)enabled();
        (void)enabled();
        enable();
        regs().CR1 = regs().CR1 | kept;
    }

    /// SWRST, set and cleared: the block under reset, its state machines and
    /// its flags, and its registers with them (measured, docs/stm32f4/i2c.md),
    /// so the caller writes again everything it configured. 27.6.1's verb for
    /// a BUSY no STOP will clear, and ES0206 2.10.3's for a START that does not
    /// come out. Two whole stores: CR1 reads zero after it whatever stood.
    static void software_reset() {
        regs().CR1 = Cr1::swrst;
        regs().CR1 = 0u;
    }

    // ---- the control bits ---------------------------------------------------------
    [[gnu::always_inline]] static void start() { cr1(Cr1::start, true); }
    [[gnu::always_inline]] static bool starting() { return (regs().CR1 & Cr1::start) != 0u; }
    [[gnu::always_inline]] static void stop() { cr1(Cr1::stop, true); }
    [[gnu::always_inline]] static bool stopping() { return (regs().CR1 & Cr1::stop) != 0u; }
    [[gnu::always_inline]] static void ack(bool on) { cr1(Cr1::ack, on); }
    static bool acknowledging() { return (regs().CR1 & Cr1::ack) != 0u; }
    /// POS: ACK speaks of the NEXT byte to arrive and not of the current one,
    /// the two-byte reception's arrangement and for it alone (27.6.1).
    [[gnu::always_inline]] static void pos(bool on) { cr1(Cr1::pos, on); }
    /// ACK and POS as named, and a START or a STOP with them, one
    /// read-modify-write.
    [[gnu::always_inline]] static void acknowledge_as(uint32_t bits) {
        auto& r = regs();
        r.CR1 = (r.CR1 & ~(Cr1::ack | Cr1::pos)) | bits;
    }
    static void general_call(bool on) { cr1(Cr1::engc, on); }
    static void no_stretch(bool on) { cr1(Cr1::nostretch, on); }

    // ---- SMBus and PEC (27.3.7, 27.3.9) --------------------------------------------
    static void smbus(const I2cV1SmbusConfig& s) {
        uint32_t v = regs().CR1 & ~(Cr1::smbus | Cr1::smbtype | Cr1::enarp);
        if (s.enabled) {
            v |= Cr1::smbus;
        }
        if (s.host) {
            v |= Cr1::smbtype;
        }
        if (s.arp) {
            v |= Cr1::enarp;
        }
        regs().CR1 = v;
    }
    static bool smbus() { return (regs().CR1 & Cr1::smbus) != 0u; }
    /// ALERT drives the SMBA pad low and has the alert response address
    /// acknowledged.
    static void alert(bool on) { cr1(Cr1::alert, on); }
    static void pec(bool on) { cr1(Cr1::enpec, on); }
    static bool pec() { return (regs().CR1 & Cr1::enpec) != 0u; }
    /// The next frame is the PEC: set after the TXE of the last byte sent, or
    /// after the RXNE that makes the PEC the byte to come (27.3.9).
    static void pec_transfer() { cr1(Cr1::pec, true); }
    static bool pec_pending() { return (regs().CR1 & Cr1::pec) != 0u; }
    /// The internal PEC, in SR2's upper half: 27.6.7's warning on reading SR2
    /// holds (clear_addr()).
    static uint8_t pec_value() { return static_cast<uint8_t>(Sr2::pec.in(regs().SR2)); }

    // ---- DMA ------------------------------------------------------------------------
    /// DMAEN and LAST. LAST has the block refuse the byte after the channel's
    /// last but one, so a controller's last byte is refused without the CPU
    /// (27.3.8). DMAEN goes up before the ADDR event or during it.
    static void dma(bool on, bool last = false) {
        regs().CR2 = (regs().CR2 & ~(Cr2::dmaen | Cr2::last)) | (on ? uint32_t{Cr2::dmaen} : 0u) |
                     (last ? uint32_t{Cr2::last} : 0u);
    }
    static volatile void* data_address() { return &regs().DR; }

    // ---- data and status -------------------------------------------------------------
    [[gnu::always_inline]] static void data(uint8_t v) { regs().DR = v; }
    [[gnu::always_inline]] static uint8_t data() { return static_cast<uint8_t>(regs().DR); }
    [[gnu::always_inline]] static uint32_t status1() { return regs().SR1; }
    [[gnu::always_inline]] static uint32_t status2() { return regs().SR2; }
    [[gnu::always_inline]] static bool flag(uint32_t mask) { return (regs().SR1 & mask) != 0u; }
    [[gnu::always_inline]] static bool busy() { return (regs().SR2 & Sr2::busy) != 0u; }
    /// This side is the bus controller of the tenure under way.
    static bool host() { return (regs().SR2 & Sr2::msl) != 0u; }
    /// This side sends the data of the tenure under way.
    static bool transmitting() { return (regs().SR2 & Sr2::tra) != 0u; }
    static bool second_address_matched() { return (regs().SR2 & Sr2::dualf) != 0u; }
    static bool general_call_matched() { return (regs().SR2 & Sr2::gencall) != 0u; }
    static bool smbus_host_matched() { return (regs().SR2 & Sr2::smbhost) != 0u; }
    static bool smbus_default_matched() { return (regs().SR2 & Sr2::smbdefault) != 0u; }

    /// ADDR falls by reading SR1, then SR2 (EV1, EV6). Returns SR2, which says
    /// the direction (TRA) and which address matched. Reading SR2 after SR1
    /// clears an ADDR that rose between the two (27.6.7), so SR2 is read where
    /// ADDR was seen, or with STOPF down.
    [[gnu::always_inline]] static uint32_t clear_addr() {
        touch(regs().SR1);
        return regs().SR2;
    }
    /// STOPF falls by reading SR1, then writing CR1 (EV4).
    static void clear_stopf() {
        touch(regs().SR1);
        const uint32_t as_it_stands = regs().CR1;
        regs().CR1 = as_it_stands;
    }
    /// The error flags named fall, each by a 0 written to it. A 1 leaves the
    /// others as they are, whatever they are by then, and no reserved bit is
    /// written 1.
    static void clear_errors(uint32_t mask) { regs().SR1 = I2cV1Flag::errors & ~mask; }

    // ---- interrupts (27.4) --------------------------------------------------------------
    static void event_interrupt(bool on) { cr2(Cr2::itevten, on); }
    /// ITBUFEN: TXE and RXNE reach the event vector too, with ITEVTEN. Not
    /// while a DMA channel serves the same direction (27.3.8).
    static void buffer_interrupt(bool on) { cr2(Cr2::itbufen, on); }
    static void error_interrupt(bool on) { cr2(Cr2::iterren, on); }

    /// CR2 in ONE store: FREQ as the timing in force states it, and
    /// `enables`, of I2cV1Enable's bits. An engine moves up to three of them
    /// at once.
    [[gnu::always_inline]] static void control2(uint8_t freq_mhz, uint32_t enables) {
        regs().CR2 = freq_mhz | enables;
    }

private:
    [[gnu::always_inline]] static void cr1(uint32_t bit, bool on) {
        regs().CR1 = on ? regs().CR1 | bit : regs().CR1 & ~bit;
    }
    static void cr2(uint32_t bit, bool on) { regs().CR2 = on ? regs().CR2 | bit : regs().CR2 & ~bit; }
};

// =============================================================================
// The host task
// =============================================================================

/// Two engines on one bus must not name one stream: it moves data one way.
template <typename Tx, typename Rx>
constexpr bool i2c_v1_engines_distinct() {
    if constexpr (Tx::present && Rx::present) {
        return Tx::controller != Rx::controller || Tx::stream != Rx::stream;
    } else {
        return true;
    }
}

/// A DMA block the engines could not finish: the engine's own status, in the
/// range util/bus_master.hpp leaves to engines.
inline constexpr uint8_t i2c_v1_dma_fault = bus_engine_status + 4;

/// What a host's init() takes besides the clock. Every field has the value a
/// plain 100 kHz bus wants.
struct I2cV1HostConfig {
    I2cV1Duty duty = I2cV1Duty::ratio_2;
    uint16_t standard_rise_ns = i2c_v1_standard_rise_ns;
    uint16_t fast_rise_ns = i2c_v1_fast_rise_ns;
    I2cV1Filter filter{};
    /// The pads' own pull-ups, some 40 kOhm: enough for a short wire at the
    /// standard speed, and no substitute for a bus's resistors. On them SDA must
    /// not be the slower wire: where SCL was held the block lets it go a set-up
    /// time behind SDA, which FREQ alone decides (27.6.2).
    bool internal_pull_up = false;
};

/// What a client's init() takes besides the clock and the addresses.
struct I2cV1ClientConfig {
    bool no_stretch = false;
    I2cV1Filter filter{};
    bool internal_pull_up = false;   ///< as I2cV1HostConfig's
};

/**
 * A family's I2cHost<n, pins, TxEngine, RxEngine>: the engine I2cBus
 * (util/i2c_bus.hpp) drives. One Request is one bus tenure: START, the
 * address, tx_len bytes written, then - if rx_len is not zero - a repeated
 * START, the address with the read bit and rx_len bytes taken with the last
 * one refused, then STOP. Both lengths zero is the PROBE: START, address,
 * STOP, the acknowledge on the address the answer.
 *
 * A TENURE IS COMPLETE WHEN ITS STOP IS REQUESTED, about a bit before the
 * condition is on the wire (the file header): a program that needs the STOP
 * out, to gate a clock or to sleep, reads Resource::stopping().
 *
 * WHAT A BYTE COSTS. The data register is one byte deep, so the pump is one
 * interrupt a data byte. The entry that clears ADDR loads a write's first two
 * bytes, one into the shifter and one behind it, so a write of one or two
 * bytes and a register index take no interrupt for a byte; the repeated START
 * is requested while the last written byte shifts (27.3.3's note), so the
 * peripheral turns the bus around by itself; CR2's enables move in one store.
 *
 * A REFUSED LAST BYTE IS CLOSED FROM THE REPEATED START, not at the NACK. The
 * NACK of the byte behind which the repeated START was requested finds START
 * standing, and 27.6.1 forbids any write of CR1 until the hardware clears it,
 * while 27.3.4 lets a refused controller answer with a repeated START. So
 * nothing is written at the NACK: the controller sends the repeated START, and
 * its SB is answered with the address, the write bit and a STOP behind them -
 * a void write - and the tenure reports i2c_nack_data once that address is
 * acknowledged or refused. ARBITRATION LOST with that START standing ends the
 * same way: the START goes out when the other controller's tenure is over
 * (27.6.1), the void write closes it, and the answer is i2c_arb_lost.
 *
 * THE PROGRAM NAMES THE MECHANISM of every Request (Request::engine,
 * util/i2c_bus.hpp). `interrupt`, the default, runs both phases on the
 * vectors at any length. `dma` puts every phase with a length on the engine
 * slots, one byte included: the transmit channel is fed on TXE, and a receive
 * run ends with LAST, which has the block refuse its last byte (27.3.8). A read
 * of two alone takes no channel (launch_rx() says why). `dma` on a host with no
 * engines bound is refused, i2c_rejected with nothing on the wire. Name both
 * engines or neither: a write-then-read tenure needs both directions.
 *
 * Both engines arm at the level of a channel that only slows when starved
 * (docs/design/dma.md): a byte the transmit channel has not written, or the
 * receive channel not taken, leaves BTF up and SCL low until the data register
 * is served (27.3.3), so a late channel slows the bus and loses no byte. On a
 * read of one there is no next byte to hold: the wire ends by itself and the
 * answer follows when the channel is served, or the arbiter's timeout answers
 * for one never served.
 */
template <I2cV1Chip C, uint8_t n, I2cV1PinsOf<C> pins, typename TxEngine = typename C::NoEngine,
          typename RxEngine = typename C::NoEngine>
class I2cV1Host {
    using S = I2cV1<C, n>;
    using Cr1 = I2cV1Regs::Cr1;

    static_assert(sizeof(TxEngine) > 0 && sizeof(RxEngine) > 0,
                  "the engine slots must name a complete type: a DmaTxEngine / DmaRxEngine from the "
                  "family's dma.hpp, or NoDmaEngine (the default)");
    static_assert(TxEngine::present == RxEngine::present,
                  "brio I2cHost: name both DMA engines or neither - a write-then-read tenure needs "
                  "both directions inside one tenure");
    static_assert(i2c_v1_engines_distinct<TxEngine, RxEngine>(),
                  "brio I2cHost: the transmit and receive engines must use DIFFERENT DMA streams - a "
                  "stream carries one direction");
    static_assert([] {
        if constexpr (TxEngine::present && RxEngine::present) {
            return C::template engine_carries<n, TxEngine, true>() && C::template engine_carries<n, RxEngine, false>();
        } else {
            return true;
        }
    }(), "brio I2cHost: an engine cannot carry this I2C's request - its beats must be bytes and, on a "
         "controller whose requests are wired to its streams, its place must be the request's own");
    static_assert(C::template engine_claimed<TxEngine, DmaOwner<DmaPeriph::i2c, n, DmaSignal::tx>>());
    static_assert(C::template engine_claimed<RxEngine, DmaOwner<DmaPeriph::i2c, n, DmaSignal::rx>>());
    static_assert(i2c_v1_pins_valid<C>(n, pins),
                  "brio I2cHost: these pads are not a bus - SCL and SDA must both be named, and they and an SMBA "
                  "when named must be bonded pads that carry the signal, no two of them one pad");

    using SclPin = typename C::template Pad<pins.scl>;
    using SdaPin = typename C::template Pad<pins.sda>;
    using SmbaPin = typename C::template Pad<(pins.smba.valid() ? pins.smba : pins.scl)>;
    using PinPull = typename C::PinPull;
    using EventLine = StLine<typename C::Chip, S::event_irq>;
    using ErrorLine = StLine<typename C::Chip, S::error_irq>;

public:
    I2cV1Host() = delete;

    using Resource = S;
    using Config = I2cV1HostConfig;

    /// What a wire shared with another host asks of the arbiter
    /// (util/i2c_bus.hpp's OnSharedWire): a timeout. A foreign START taken
    /// between start()'s read of BUSY and the START this host sets parks that
    /// START until the bus is free (docs/design/i2c-bus.md, "The per-bus
    /// timeout"): a tenure that never ends leaves the request to the arbiter's
    /// timeout.
    static constexpr bool shared_wire_needs_timeout = true;
    static constexpr I2cV1PinsOf<C> pin_sel = pins;
    /// Are DMA engines bound (both slots name one)?
    static constexpr bool has_engines = TxEngine::present;
    /// Can this host run a request on the engines? The contract's name for
    /// has_engines: `dma` where this is false is answered i2c_rejected.
    static constexpr bool has_dma = has_engines;

    /// One bus tenure, in the shape every target's I2cHost takes. The two
    /// buffers are loans: the requester keeps them valid, and the tx bytes
    /// unchanged, until the reply lands.
    struct Request {
        /// The 7-bit client address, unshifted: 0x08 to 0x77
        /// (i2c_address_in_range), any other answered i2c_rejected by
        /// start() with nothing on the wire.
        uint8_t addr;
        /// Bytes written after START (may be null when tx_len is 0).
        Borrowed<const uint8_t, Lease::reply> tx;
        uint8_t tx_len;
        /// Where the bytes read after the (repeated) START land.
        Borrowed<uint8_t, Lease::reply> rx;
        uint8_t rx_len;
        ReplyTo<I2cDone> reply;
        I2cV1Speed speed = I2cV1Speed::standard_100k;
        /// Which mechanism moves the data phases (the class comment). In the
        /// padding after `speed`.
        I2cEngine engine = I2cEngine::interrupt;
    };
    static_assert(std::is_trivially_copyable_v<Request>);
    static_assert(sizeof(void*) != 4u || sizeof(Request) == 28u, "the engine field must stay in the padding after the speed");

    // ---- lifecycle ----------------------------------------------------------------

    /**
     * Bring the instance up as a bus host. Main context, after the clock
     * task's init(); it waits for nothing and leaves the two interrupt lines
     * enabled with the errors alone armed.
     *
     * Both speeds are solved here and at commit() for the instance's own bus
     * clock; one the clock cannot produce is marked unreachable (speed_ok())
     * and a Request naming it is answered i2c_rejected. False when not even
     * standard mode is legal, which is every bus clock outside 2 to 50 MHz or
     * a rise time TRISE cannot hold, and when a filter is asked of a block
     * that has none.
     *
     * With the internal pull-ups the lines take some microseconds to rise and
     * nothing waits for them. A request made before is judged over bus_free_us
     * (judge_wire()): i2c_line_held with a line low throughout, i2c_bus_busy
     * with one that rises within the watch, BUSY standing, though no other
     * controller is there. Over lines already risen it pays the watch and goes.
     */
    template <typename Clock>
    static bool init(Clock clock, const Config& cfg = {}) {
        static_assert(StChipClock<C, Clock>);
        static_assert(clock_follows<Clock, I2cV1Host>(),
                      "this I2cHost is initialized with a DynamicClock that does not list it "
                      "among its Users: its timing table would go stale on a clock change");
        wait_ = C::template delay_bound<Clock>;      // unstick()'s half bits, on this clock's own record
        fall_per_us_ = delay_fall_per_us<Clock>();   // polls_of()'s floor through a crystal's fall
        t_.phase = Phase::idle;                      // from here on a vector of a former life ends nothing
        cfg_ = cfg;
        S::bus_clock(true);
        S::reset();
        solve(clock_hz(clock));
        if (!valid_[0]) {
            return false;
        }
        // THE PADS GO OVER BEFORE ANYTHING IS CONFIGURED. BUSY is set "on
        // detection of SDA or SCL low" and cleared by a STOP (27.6.7), and the
        // level it watches is the block's input, which reads low while no pad
        // is routed to it: a block set up before its pads comes up BUSY over an
        // idle wire. So the pads first, then the software reset, which takes
        // BUSY with the lines already real.
        claim_pads();
        applied_ = I2cV1Speed::standard_100k;
        if (!configure()) {
            return false;
        }
        if constexpr (has_engines) {
            C::template arm_engine<TxEngine>(S::data_address(), S::dma_tx_request(), C::dma_level_waits, C::dma_irq_end);
            C::template arm_engine<RxEngine>(S::data_address(), S::dma_rx_request(), C::dma_level_waits, C::dma_irq_end);
        }
        t_.tx_dma = false;
        t_.rx_dma = false;
        t_.status = i2c_ok;
        [[maybe_unused]] static constexpr NeedsVector<static_cast<uint32_t>(S::event_irq)> event_vector{};
        [[maybe_unused]] static constexpr NeedsVector<static_cast<uint32_t>(S::error_irq)> error_vector{};
        EventLine::take(event_line_);
        ErrorLine::take(error_line_);
        return true;
    }

    /// The ClockUser verbs (util/clock.hpp), for a host a DynamicClock lists.
    /// serves() is true for every rate: a speed the new rate cannot make is
    /// refused per request afterwards (speed_ok()). A host that does not hold
    /// the block (never brought up, released, or the instance an I2cClient's)
    /// is not running: prepare() answers ready, and commit() and fail_over()
    /// touch neither the block nor a figure.
    static constexpr bool serves(uint32_t) { return true; }
    /// Busy while a tenure is in flight and while the STOP it asked for is
    /// still to leave, which commit()'s PE cycle would cut (27.6.1); ready
    /// otherwise, never waiting.
    static ClockReady prepare(uint32_t) {
        if (!holds_block()) {
            return ClockReady::ready;
        }
        return !idle() || S::stopping() ? ClockReady::busy : ClockReady::ready;
    }
    /// The core has reached `hz`: both speeds solved again and the one in force
    /// applied, a PE cycle, which is why the bus must be idle (prepare()'s
    /// ready). At a rate with no value for it the registers keep the old one
    /// and speed_ok() answers false. Main context.
    static void commit(uint32_t hz) {
        if (!holds_block()) {
            return;
        }
        solve(hz);
        if (S::enabled() && speed_ok(applied_)) {
            write_row(applied_);
            S::enable();
        }
    }
    /// The forced commit after a crystal's failure (util/clock.hpp's
    /// fail_over): a transfer in flight is claimed under the mask (its state
    /// set idle, so a completion racing the claim ends nothing), then silenced
    /// by recover() outside it and owed its requester the answer
    /// clock_lost_status, told once by clock_lost(); then commit(). A STOP a
    /// finished tenure asked for is given stop_drain_us to leave, and
    /// recover() takes the block when it does not. Main context.
    static bool fail_over(uint32_t hz) {
        if (!holds_block()) {
            return true;   // not running: nothing to cut, nothing to follow
        }
        bool cut = false;
        {
            // The decision under the mask, the work after it: the vectors test
            // the phase before they end a transfer, so it gets one answer.
            typename C::Guard guard;
            cut = !idle();
            if (cut) {
                t_.phase = Phase::idle;
                S::control2(t_.freq, 0u);   // no flag it leaves enters a vector meanwhile
            }
        }
        if (cut) {
            (void)recover();
            clock_lost_ = true;
        } else if (!stop_leaves()) {
            (void)recover();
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

    /// Can this bus clock produce that speed at all?
    static bool speed_ok(I2cV1Speed s) { return valid_[static_cast<uint8_t>(s)]; }
    static I2cV1Timing timing_of(I2cV1Speed s) { return table_[static_cast<uint8_t>(s)]; }
    /// What a speed runs at by the arithmetic: the fastest any wire makes.
    static uint32_t scl_hz(I2cV1Speed s) { return i2c_v1_scl_hz(pclk_hz_, timing_of(s)); }
    /// The rate FREQ states and CCR divides: the instance's bus clock.
    static uint32_t reference_hz() { return pclk_hz_; }
    /// The longest digital filter table 122 allows at the clock in force.
    static uint8_t digital_filter_max(I2cV1Speed s) { return i2c_v1_digital_filter_max(pclk_hz_, s); }
    /// ES0206 2.10.4: whether a repeated START at this speed sits in the
    /// window where its set-up time may be violated.
    static bool repeated_start_setup_at_risk(I2cV1Speed s) { return i2c_v1_repeated_start_at_risk(s, scl_hz(s)); }

    /// Between tenures: the last one's STOP may still be on its way out.
    static bool idle() { return t_.phase == Phase::idle; }
    /// The bus errors seen, none of which ended a tenure (the file header): a
    /// counter.
    static uint32_t spurious_bus_errors() { return berr_; }
    static void clear_spurious_bus_errors() { berr_ = 0; }
    /// How many times start() has reset a BUSY standing over an idle wire
    /// (judge_wire()): a counter.
    static uint16_t unwedges() { return unwedged_; }

    /// Hand the SMBA pad to the peripheral, for a program that has put the
    /// resource in SMBus mode; the host's tenures never use it.
    static void claim_smba_pad(bool on) {
        if constexpr (pins.smba.valid()) {
            if (on) {
                SmbaPin::function(pins.smba.function, {.pull = pull(), .open_drain = true, .speed = pins.speed});
            } else {
                SmbaPin::release();
            }
        } else {
            (void)on;
        }
    }

    // ---- the transfer ---------------------------------------------------------------

    /// How long start() waits for the last tenure's STOP to leave the wire. A
    /// STOP takes a bit; what holds it longer is a target stretching the clock
    /// after the last acknowledge, and five milliseconds, a fifth of SMBus's
    /// 25 ms clock-low limit, is the bound. At least: the wait is counted in
    /// polls (polls_of()).
    static constexpr uint16_t stop_drain_us = 5'000;
    /// How long start() then watches a standing BUSY: twenty half bits of
    /// standard mode (docs/design/i2c-bus.md, "A wire that is not free").
    static constexpr uint16_t bus_free_us = 100;

    /**
     * Begin one tenure (I2cBus, main context, one at a time). False whenever
     * the wire moves: a TransferDone{status()} follows from a vector. True for
     * what moves nothing, through status():
     *   i2c_rejected    a speed the bus clock cannot produce, an address
     *                   outside 0x08..0x77, `dma` with no engines;
     *   i2c_timeout     the last tenure's STOP still standing after
     *                   stop_drain_us: it goes out when the target lets SCL
     *                   go, and the next request finds it gone;
     *   i2c_bus_busy    another controller's tenure on the wire;
     *   i2c_line_held   a line low that no START can move.
     * The Request's buffers stay loans until the reply; the other fields are
     * copied, so the Request may go once this returns.
     */
    static bool start(const Request& r) {
        // One compare refuses both `dma` with no engines and a value outside
        // the enumeration.
        if (!speed_ok(r.speed) || !i2c_address_in_range(r.addr) || static_cast<uint8_t>(r.engine) > engine_last) {
            return refuse(i2c_rejected);
        }
        // THE LAST TENURE'S STOP: no write of CR1 while it stands, a change of
        // speed's PE cycle included, so it is waited for before any of them.
        if (!stop_leaves()) {
            return refuse(i2c_timeout);
        }
        // THE WIRE BEFORE THE START. BUSY falls a moment after our STOP is
        // seen; standing here it is judged over a bound (judge_wire()), and
        // 27.3.3's START, which waits for it to fall, is never set into it.
        // BUSY clear, both pads must read high: a line fallen in the instant
        // BUSY has not yet followed. SR1 is read before SR2, so an ADDR the
        // target half raised between tenures, where a program's own use of the
        // resource left ACK up (last_stop()), is cleared by the pair; a STOPF
        // of it goes first, because SR2 is not read under one (27.6.7).
        if ((S::status1() & I2cV1Flag::stop) != 0u) [[unlikely]] {
            S::clear_stopf();
        }
        if (S::busy() || !lines_high()) [[unlikely]] {
            const uint8_t wire = judge_wire();
            if (wire != i2c_ok) {
                return refuse(wire);
            }
        }
        t_.addr = r.addr;
        t_.tx = r.tx.get();
        t_.tx_left = r.tx_len;
        t_.rx = r.rx.get();
        t_.rx_len = r.rx_len;
        t_.rx_left = r.rx_len;
        t_.dma = r.engine == I2cEngine::dma;   // never true here on an engineless host
        t_.status = i2c_ok;
        apply(r.speed);
        t_.phase = (r.tx_len == 0u && r.rx_len != 0u) ? Phase::start_rx : Phase::start_tx;
        // The event vector on, the buffer vector and the DMA requests off, one
        // store; then ACK and POS down and START up, one read-modify-write.
        S::control2(t_.freq, idle_enables | I2cV1Enable::event);
        S::acknowledge_as(Cr1::start);
        return false;
    }

    /// The completion status, read by the glue for TransferDone.
    static uint8_t status() { return t_.status; }

    /// Both lines read high at their pads, whoever drives them. start() asks it
    /// before a START; a program may ask it from any context.
    [[gnu::always_inline]] static bool lines_high() { return SclPin::read() && SdaPin::read(); }

    /**
     * The EVENT vector's body. True when the tenure just completed.
     *
     * It is entered from start() to the completion alone, and not while a DMA
     * channel carries a phase (the file header): finish() takes the enables
     * down, begin_receive() and the write's ADDR entry take ITEVTEN down for a
     * channel, whose completion raises it again. An address phase that finds no
     * ADDR leaves the switch for unserved(), which ends the tenure where a flag
     * stands that the phase could re-enter on for ever.
     */
    [[gnu::always_inline]] static bool isr() {
        const uint32_t s1 = S::status1();
        // STOPF is the TARGET half's flag, a STOP seen while this block was
        // addressed, and left standing it re-enters. Its sequence ends in a
        // write of CR1, which must wait for START and STOP to leave.
        if ((s1 & I2cV1Flag::stop) != 0u && !S::starting() && !S::stopping()) {
            S::clear_stopf();
        }
        switch (t_.phase) {
            case Phase::idle:
                // No tenure: whatever brought the vector here, its enables go
                // down, since the event flags fall only by accesses an idle bus
                // must not make. An ADDR is the target half's too, and its
                // sequence writes nothing.
                if ((s1 & I2cV1Flag::address) != 0u) {
                    (void)S::status2();
                }
                S::control2(t_.freq, idle_enables);
                return false;

            case Phase::start_tx:
                // EV5: SR1 read above, then the address into DR clears SB.
                if ((s1 & I2cV1Flag::start_bit) == 0u) {
                    return false;
                }
                S::data(static_cast<uint8_t>(t_.addr << 1));
                t_.phase = Phase::addr_tx;
                return false;

            case Phase::start_rx:
            case Phase::restart:
            case Phase::refused:
                if ((s1 & I2cV1Flag::start_bit) == 0u) {
                    return false;
                }
                if (t_.phase == Phase::refused || (s1 & (I2cV1Flag::ack_failure | I2cV1Flag::arbitration_lost)) != 0u) {
                    return close_refused(s1);
                }
                launch_rx();
                // The acknowledge the read's length wants, set before the
                // address goes out (27.3.3).
                S::acknowledge_as(t_.rx_len == 1u   ? 0u
                                  : t_.rx_len == 2u ? uint32_t{Cr1::ack} | Cr1::pos
                                                    : uint32_t{Cr1::ack});
                S::data(static_cast<uint8_t>((t_.addr << 1) | 1u));
                t_.phase = Phase::addr_rx;
                return false;

            case Phase::addr_tx:
                if ((s1 & I2cV1Flag::address) == 0u) {
                    break;   // unserved(), below the switch
                }
                if (t_.tx_left == 0u) {
                    // The probe: acknowledged, and that was the question. SR1
                    // was read above, so SR2 alone clears ADDR.
                    (void)S::status2();
                    S::stop();
                    return finish(i2c_ok);
                }
                if constexpr (has_engines) {
                    // The channel started first, DMAEN after it, both before
                    // ADDR is cleared (27.3.8).
                    if (t_.dma) {
                        C::template engine_start<TxEngine>(std::span<const uint8_t>(t_.tx, t_.tx_left));
                        t_.tx_dma = true;
                        S::control2(t_.freq, idle_enables | I2cV1Enable::dma);
                        (void)S::status2();
                        t_.phase = Phase::tx_dma;
                        return false;
                    }
                }
                (void)S::status2();   // ADDR cleared: EV8_1 follows
                return first_bytes();

            case Phase::tx:
                return transmit_step(s1);

            case Phase::tx_dma:
                return transmit_dma_step(s1);

            case Phase::addr_rx:
                if ((s1 & I2cV1Flag::address) == 0u) {
                    break;   // unserved(), below the switch
                }
                return begin_receive();

            case Phase::rx:
                return receive_step(s1);

            case Phase::rx_dma:
                return false;   // dma_isr() ends it

            case Phase::rx_fault:
                if ((s1 & I2cV1Flag::rx_not_empty) == 0u) {
                    return false;
                }
                S::stop();   // the byte behind this one is refused (dma_fault())
                (void)S::data();
                return finish(i2c_v1_dma_fault);

            case Phase::closing:
                // The void write's address acknowledged: ADDR cleared, and the
                // STOP requested behind it goes out.
                if ((s1 & I2cV1Flag::address) == 0u) {
                    break;   // unserved(), below the switch
                }
                (void)S::status2();
                return finish(t_.status);
        }
        return unserved(s1);
    }

    /**
     * The ERROR vector's body. True when the tenure just completed.
     *
     * A NACK ends the tenure with i2c_nack_addr or i2c_nack_data by the phase
     * it landed in, and the STOP is the controller's to send (27.3.4). Lost
     * arbitration ends it with the bus released by the hardware. A bus error
     * does NOT end it (the file header). The other four, an overrun, a PEC
     * error, an SMBus time-out and an alert, cannot arise in a tenure of this
     * host; behind a program's own use of the resource they end it
     * i2c_bus_error.
     */
    [[gnu::always_inline]] static bool error_isr() {
        const uint32_t errs = S::status1() & I2cV1Flag::errors;
        if (errs == 0u) {
            return false;
        }
        S::clear_errors(errs);
        if ((errs & I2cV1Flag::bus_error) != 0u) {
            berr_ = berr_ + 1u;
        }
        const Phase phase = t_.phase;
        if (phase == Phase::idle || (errs & ~I2cV1Flag::bus_error) == 0u) {
            return false;
        }
        if ((errs & I2cV1Flag::arbitration_lost) != 0u) {
            if (S::starting()) {
                // The repeated START requested behind the byte that lost
                // stands, and 27.6.1 sends it when the bus is free: its SB is
                // waited for, and close_refused() ends the tenure there.
                t_.status = i2c_arb_lost;
                t_.phase = Phase::refused;
                return false;
            }
            engines_back();
            if (!S::stopping()) {
                S::ack(false);   // last_stop()'s reason
            }
            return finish(i2c_arb_lost);   // no STOP is ours: the block is a target now
        }
        if ((errs & I2cV1Flag::ack_failure) != 0u) {
            if (phase == Phase::restart) {
                // The LAST WRITTEN byte refused, its repeated START requested
                // already (the class comment): nothing is written here.
                t_.status = i2c_nack_data;
                t_.phase = Phase::refused;
                return false;
            }
            if (phase == Phase::closing) {
                return finish(t_.status);   // the void write's address refused too: its STOP is requested
            }
        }
        if ((errs & I2cV1Flag::timeout) == 0u) {
            last_stop();   // a time-out's STOP the hardware has set already (27.6.1)
        }
        engines_back();
        if ((errs & I2cV1Flag::ack_failure) == 0u) {
            return finish(i2c_bus_error);
        }
        const bool on_address = phase == Phase::addr_tx || phase == Phase::addr_rx;
        return finish(on_address ? i2c_nack_addr : i2c_nack_data);
    }

    /**
     * The DMA channels' body - call from both channels' vectors. Compiles
     * away on a host with no engines. The receive block's end ends a read, the
     * STOP after it, and nothing else answers one short of an error: every byte
     * is in memory by then, a late channel stretches the bus or, on a read of
     * one, finishes behind the wire, and a late entry here holds the bus with
     * no further byte clocked. The transmit block's end takes the DMA requests
     * off and has the event vector wait for BTF (a plain write's end) or, with
     * a read half to follow, for the TXE that says the last byte went into the
     * shifter, where the repeated START is requested. A transfer error ends the
     * tenure i2c_v1_dma_fault, a read's from the event vector (dma_fault()).
     * True when the tenure just completed.
     */
    [[gnu::always_inline]] static bool dma_isr() {
        if constexpr (has_engines) {
            const uint8_t tx = TxEngine::service();
            const uint8_t rx = RxEngine::service();
            // An error with no tenure in flight is not this host's to end: a
            // STOP requested then would stand until a tenure's.
            if (((tx & TxEngine::flag_error) | (rx & RxEngine::flag_error)) != 0u && t_.phase != Phase::idle) {
                return dma_fault();
            }
            if ((tx & TxEngine::flag_complete) != 0u) {
                (void)TxEngine::complete();
                t_.tx_dma = false;
                if (t_.phase == Phase::tx_dma) {
                    S::control2(t_.freq, idle_enables | I2cV1Enable::event | (t_.rx_len != 0u ? I2cV1Enable::buffer : 0u));
                }
            }
            if ((rx & RxEngine::flag_complete) != 0u && t_.phase == Phase::rx_dma) {
                // A one-byte read's STOP was requested at ADDR's clear
                // (begin_receive()), and CR1 takes no second store while it
                // stands (27.6.1).
                if (t_.rx_len != 1u) {
                    last_stop();
                }
                t_.rx_dma = false;
                return finish(i2c_ok);   // the DMA requests off with the enables
            }
        }
        return false;
    }

    /// The bus unstick: nine SCL pulses and a STOP by hand, open drain, the
    /// pads reclaimed for the duration. recover() fixes the peripheral, this
    /// the wire. Main context, no tenure in flight; it spins (5 us a half
    /// bit) with the block's interrupts disabled at the block. Returns the
    /// pulses a stuck client took to release SDA (0: never stuck, and then
    /// nothing is pulsed), i2c_unstick_clock_held when SCL read low before a
    /// pulse or at a release, i2c_unstick_short when SDA is still low after
    /// nine and a STOP, or i2c_unstick_untimed when a half bit could not be
    /// timed (util/i2c_bus.hpp): judged before the pads move, and again at
    /// every half bit, a refusal there stopping the pulses with both pads
    /// released.
    static uint8_t unstick() {
        if (!wait_(half_bit_us, false)) {
            return i2c_unstick_untimed;   // judged before anything moves
        }
        S::control2(t_.freq, 0u);
        SclPin::output(true, {.pull = pull(), .open_drain = true, .speed = pins.speed});
        SdaPin::output(true, {.pull = pull(), .open_drain = true, .speed = pins.speed});
        const uint8_t answer = unstick_wire();
        claim_pads();
        S::clear_errors(I2cV1Flag::errors);
        S::control2(t_.freq, idle_enables);
        return answer;
    }

    /// Back to where start() is legal - the verb a timed I2cBus calls on a
    /// tenure that never answered. Main context; the tenure is dropped without
    /// a TransferDone and its channels stopped, then SWRST (the file header)
    /// and the configuration written again. The WIRE stays the program's
    /// (unstick()). Always true: nothing in it can fail.
    static bool recover() {
        t_.phase = Phase::idle;   // first: a channel's completion that raced the stop then finds no tenure
        S::control2(t_.freq, 0u);
        engines_back();
        (void)configure();
        return true;
    }

    /// Everything given back: the lines, the channels, the block (disabled,
    /// gated) and the pads to analog. Main context. It first waits, bounded by
    /// stop_drain_us, for the STOP the last tenure requested to reach the wire:
    /// a clock gated or pads given back before leave the far end no STOP. When
    /// the bound runs out the block is disabled anyway and that STOP never goes
    /// out; nothing reports it. A tenure still in flight is dropped.
    static void release() {
        const bool open = S::bus_clock();
        if (open) {
            (void)stop_leaves();
        }
        t_.phase = Phase::idle;
        EventLine::give(event_line_);
        ErrorLine::give(error_line_);
        if constexpr (has_engines) {
            TxEngine::stop();
            RxEngine::stop();
            t_.tx_dma = false;
            t_.rx_dma = false;
        }
        if (open) {
            S::control2(t_.freq, 0u);   // DMAEN with the rest: no request stands behind a closed gate
            S::disable();
            S::bus_clock(false);
        }
        SclPin::release();
        SdaPin::release();
        if constexpr (pins.smba.valid()) {
            SmbaPin::release();
        }
    }

private:
    /// `restart`: the repeated START requested behind the last written byte,
    /// SB not yet seen, the phase in which a NACK is that byte's. `refused`:
    /// that NACK, or an arbitration lost there, taken, the START still to come,
    /// and its answer in t_.status already; `closing`: the void write that ends
    /// such a tenure, its address out and its STOP requested; `rx_fault`: a read
    /// whose stream failed, on its way to a refused byte.
    enum class Phase : uint8_t {
        idle, start_tx, start_rx, restart, refused, closing, addr_tx, addr_rx, tx, tx_dma, rx, rx_dma, rx_fault,
    };

    /// What CR2 holds between tenures besides FREQ: the error vector alone.
    static constexpr uint32_t idle_enables = I2cV1Enable::error;
    static constexpr uint8_t engine_last = static_cast<uint8_t>(has_engines ? I2cEngine::dma : I2cEngine::interrupt);

    /// How many reads of SR1 the ADDR entry spends waiting for TXE before it
    /// leaves the byte to the buffer vector: several times what the flag takes
    /// (docs/stm32f4/i2c.md).
    static constexpr uint8_t txe_polls = 10;
    /// How many reads of SR1 a read's last byte is given to move from the
    /// shifter to DR, where it stands complete (BTF): the same move as TXE's,
    /// with a wider margin, because running out here is an error.
    static constexpr uint8_t settle_polls = 64;
    /// A bit of standard mode and half as much for the wire's rise.
    static constexpr uint16_t longest_bit_us = 15;

    /// The block is this host's: brought up (a rate recorded), its bus clock
    /// open and no target configured in it.
    static bool holds_block() { return pclk_hz_ != 0u && S::bus_clock() && !S::holds_target(); }

    static PinPull pull() { return cfg_.internal_pull_up ? PinPull::up : PinPull::none; }
    static void claim_pads() {
        SclPin::function(pins.scl.function, {.pull = pull(), .open_drain = true, .speed = pins.speed});
        SdaPin::function(pins.sda.function, {.pull = pull(), .open_drain = true, .speed = pins.speed});
    }

    /// SWRST and the whole configuration again, PE up and the errors armed.
    /// False when a filter was asked of a block that has none.
    static bool configure() {
        S::software_reset();
        write_row(applied_);
        const bool ok = S::filter(cfg_.filter) || cfg_.filter == I2cV1Filter{};
        S::enable();
        S::control2(t_.freq, idle_enables);
        return ok;
    }

    static bool refuse(uint8_t status) {
        t_.status = status;
        t_.phase = Phase::idle;
        return true;
    }

    /// The one exit of a tenure: the status, the phase, and CR2 back to the
    /// error vector alone, one store, so that no flag a STOP or a repeated
    /// START leaves standing enters the vector again.
    [[gnu::always_inline]] static bool finish(uint8_t st) {
        t_.status = st;
        t_.phase = Phase::idle;
        S::control2(t_.freq, idle_enables);
        return true;
    }

    /// The STOP of a tenure that may have ACK up, which goes down in the same
    /// store: no CR1 is written behind it (the file header), and with ACK up
    /// between tenures the block answers another controller's general call, OAR1
    /// at zero having no enable, and holds SCL at its ADDR.
    [[gnu::always_inline]] static void last_stop() { S::acknowledge_as(Cr1::stop); }

    // ---- the phases -----------------------------------------------------------------

    /**
     * An address phase (addr_tx, addr_rx, closing) entered with no ADDR.
     * TXE and RXNE are not set in the address phase (27.6.6) and STOPF is
     * cleared above every phase. What is left is SB, which the address store
     * cleared, BTF, which needs a data byte, and ADD10. Nothing of the three
     * standing is an entry to ignore; any of them would re-enter for ever, and
     * ends the tenure i2c_bus_error.
     *
     * THE CASE IT EXISTS FOR IS ADD10. The block has no addressing mode of its
     * own as a controller: the byte written at SB decides, and one of the form
     * 1111 0xx0 goes out as a 10-bit header, ADD10 rising where a 7-bit address
     * raises ADDR and SCL held low until a second address byte is written
     * (27.3.3). start() refuses those addresses before the wire, so this is the
     * engine's own guarantee. THE STOP DOES NOT CLEAR ADD10 (measured,
     * docs/stm32f4/i2c.md), and a store into DR after it does, with nothing on
     * the wire; the byte is replaced by the next tenure's address.
     */
    [[gnu::noinline, gnu::cold]] static bool unserved(uint32_t s1) {
        if ((s1 & (I2cV1Flag::header10 | I2cV1Flag::start_bit | I2cV1Flag::byte_finished)) == 0u) {
            return false;
        }
        if (t_.phase != Phase::closing) {   // there its STOP is requested already
            last_stop();
        }
        S::data(0x00);   // after the STOP request, never before
        engines_back();
        return finish(i2c_bus_error);
    }

    [[gnu::always_inline]] static bool seen_within(uint32_t polls, uint32_t mask) {
        for (; polls != 0u; --polls) {
            if (S::flag(mask)) {
                return true;
            }
        }
        return false;
    }

    /**
     * The repeated START of a write-then-read, requested while the last
     * written byte is in the shifter: the block generates it "at the end of
     * the current byte transfer" (27.3.3's note). A DUMMY BYTE stored into DR
     * right after keeps TXE and BTF down until SB: with DR empty, BTF rises at
     * the end of that byte and stands until the repeated START is out, a level
     * that re-enters the vector all that while (docs/stm32f4/i2c.md). The byte
     * never goes out: the address stored at SB takes its place. The two stores
     * are next to each other, and SB is at least SCL's high phase and the
     * START's hold away from the first. `shifting` false is a TXE served after
     * its byte's end, BTF already up: the START leaves at once and no dummy is
     * stored.
     */
    [[gnu::always_inline]] static void request_restart(bool shifting) {
        S::control2(t_.freq, idle_enables | I2cV1Enable::event);
        t_.phase = Phase::restart;
        S::start();
        if (shifting) {
            S::data(0x00);
        }
    }

    /// The SB of the repeated START behind a refused last byte, or behind one
    /// that lost arbitration: the address with the WRITE bit into DR, which
    /// clears SB and takes the dummy's place, and STOP requested behind it,
    /// "after the current byte transfer" (27.6.1; START is down by SB). The two
    /// flags are read and cleared here too, for the case in which this vector
    /// saw them first.
    [[gnu::noinline, gnu::cold]] static bool close_refused(uint32_t s1) {
        if (t_.phase != Phase::refused) {
            t_.status = (s1 & I2cV1Flag::arbitration_lost) != 0u ? i2c_arb_lost : i2c_nack_data;
        }
        S::clear_errors(I2cV1Flag::ack_failure | I2cV1Flag::arbitration_lost);
        S::data(static_cast<uint8_t>(t_.addr << 1));
        S::stop();
        t_.phase = Phase::closing;
        return false;
    }

    /// EV8_1, in the entry that cleared ADDR. TXE rises some cycles after the
    /// clear and again some cycles after the first byte's store, as that byte
    /// moves into the shifter, so the first TWO bytes go in here with no
    /// interrupt for either, and a one-byte index before a read has its repeated
    /// START requested here too. What follows comes on TXE, one entry a byte.
    [[gnu::always_inline]] static bool first_bytes() {
        t_.phase = Phase::tx;
        if (!seen_within(txe_polls, I2cV1Flag::tx_empty)) {
            // Not seen in the bound: the buffer vector takes the byte.
            S::control2(t_.freq, idle_enables | I2cV1Enable::event | I2cV1Enable::buffer);
            return false;
        }
        S::data(*t_.tx++);
        --t_.tx_left;
        if (t_.tx_left != 0u) {
            if (seen_within(txe_polls, I2cV1Flag::tx_empty)) {
                S::data(*t_.tx++);
                --t_.tx_left;
            }
        } else if (t_.rx_len != 0u && seen_within(txe_polls, I2cV1Flag::tx_empty)) {
            request_restart(true);
            return false;
        }
        if (t_.tx_left != 0u || t_.rx_len != 0u) {
            // TXE: the next byte, or the repeated START behind the last.
            S::control2(t_.freq, idle_enables | I2cV1Enable::event | I2cV1Enable::buffer);
        }
        return false;   // otherwise every byte is in and BTF ends it
    }

    /// EV8 on the buffer vector, and EV8_2 on the event vector.
    [[gnu::always_inline]] static bool transmit_step(uint32_t s1) {
        if ((s1 & I2cV1Flag::tx_empty) == 0u) {
            return false;   // BTF implies TXE
        }
        if (t_.tx_left != 0u) {
            S::data(*t_.tx++);
            --t_.tx_left;
            if (t_.tx_left == 0u && t_.rx_len == 0u) {
                S::control2(t_.freq, idle_enables | I2cV1Enable::event);   // BTF carries the end
            }
            return false;
        }
        if (t_.rx_len != 0u) {
            // The last byte is in the shifter, or, a TXE served after its
            // byte's end, out with BTF up.
            request_restart((s1 & I2cV1Flag::byte_finished) == 0u);
            return false;
        }
        if ((s1 & I2cV1Flag::byte_finished) != 0u) {
            S::stop();   // EV8_2
            return finish(i2c_ok);
        }
        return false;
    }

    /// The engine's write phase on the event vector, up since the block's end:
    /// BTF, or, with a read half to follow, the TXE of the last byte in the
    /// shifter.
    [[gnu::always_inline]] static bool transmit_dma_step(uint32_t s1) {
        if constexpr (has_engines) {
            if ((s1 & I2cV1Flag::tx_empty) == 0u || t_.tx_dma) {
                return false;   // a TXE before the block's end is the channel's
            }
            const bool finished = (s1 & I2cV1Flag::byte_finished) != 0u;
            if (t_.rx_len != 0u) {
                request_restart(!finished);
                return false;
            }
            if (finished) {
                S::stop();
                return finish(i2c_ok);
            }
        } else {
            (void)s1;
        }
        return false;
    }

    /// EV6 on a read: the procedure by count. SR1 was read by the entry, so
    /// SR2 alone clears ADDR.
    [[gnu::always_inline]] static bool begin_receive() {
        if constexpr (has_engines) {
            if (t_.rx_dma) {
                // The channel runs since the SB (launch_rx()); DMAEN before
                // ADDR's clear (27.3.8). LAST has the block refuse the run's last
                // byte; a run of one had ACK cleared at its SB and takes its STOP
                // after ADDR's clear.
                S::control2(t_.freq, idle_enables | I2cV1Enable::dma | (t_.rx_len != 1u ? I2cV1Enable::dma_last : 0u));
                (void)S::status2();
                if (t_.rx_len == 1u) {
                    S::stop();
                }
                t_.phase = Phase::rx_dma;
                return false;
            }
        }
        t_.phase = Phase::rx;
        (void)S::status2();
        if (t_.rx_len == 1u) {
            // ACK is clear already: STOP at once, and the byte lands on RXNE.
            S::stop();
        } else if (t_.rx_len == 2u) {
            // POS and ACK were set: ACK off now, and the refusal lands on the
            // second byte; one BTF delivers both. POS stays up until the next
            // start() takes it down.
            S::ack(false);
            return false;
        } else if (t_.rx_len == 3u) {
            return false;   // BTF from the first byte on
        }
        S::control2(t_.freq, idle_enables | I2cV1Enable::event | I2cV1Enable::buffer);
        return false;
    }

    /// The receive pump, by the count's procedure.
    [[gnu::always_inline]] static bool receive_step(uint32_t s1) {
        if (t_.rx_left > 3u) {
            if ((s1 & I2cV1Flag::rx_not_empty) != 0u) {
                *t_.rx++ = S::data();
                --t_.rx_left;
                if (t_.rx_left == 3u) {
                    S::control2(t_.freq, idle_enables | I2cV1Enable::event);   // BTF from here on
                }
            }
            return false;
        }
        if (t_.rx_len == 1u) {
            if ((s1 & I2cV1Flag::rx_not_empty) == 0u) {
                return false;
            }
            *t_.rx = S::data();
            return finish(i2c_ok);
        }
        if ((s1 & I2cV1Flag::byte_finished) == 0u) {
            return false;
        }
        if (t_.rx_left == 3u) {
            // N-2 in DR, N-1 in the shifter: refuse the one to come, then read
            // N-2, which lets N in.
            S::ack(false);
            *t_.rx++ = S::data();
            --t_.rx_left;
            return false;
        }
        // The last two, one in DR and one in the shifter, refused: the STOP,
        // then the pair.
        S::stop();
        t_.rx[0] = S::data();
        if (!seen_within(settle_polls, I2cV1Flag::rx_not_empty)) {
            return finish(i2c_bus_error);   // a block that stopped receiving
        }
        t_.rx[1] = S::data();
        return finish(i2c_ok);
    }

    // ---- the engines ----------------------------------------------------------------

    /// At the read's SB, before the address goes out: under `dma` the receive
    /// channel started on the read phase's buffer, waiting for DMAEN (raised at
    /// ADDR). Its answer is not read: the channel is this host's alone and its
    /// last block ended with its last tenure.
    ///
    /// A read of two starts none. LAST acts once the channel has taken the byte
    /// before the last (27.3.8), here the first: a channel late past the second
    /// byte's acknowledge leaves that byte acknowledged and BTF up, and its read
    /// of the first lets a third byte in, the one LAST then refuses. 27.3.3's
    /// two-byte procedure holds the wire at BTF whatever the load, and costs the
    /// one entry the channel's completion would.
    [[gnu::always_inline]] static void launch_rx() {
        if constexpr (has_engines) {
            if (t_.dma && t_.rx_len != 2u) {
                (void)RxEngine::start(std::span<uint8_t>(t_.rx, t_.rx_len));
                t_.rx_dma = true;
            }
        }
    }

    /// The tenure's channels put away, the DMA requests off first: a block cut
    /// short, or one a transfer error stopped, is stopped with its binding
    /// kept, and nothing is counted - a NACK's untransmitted tail is the wire's
    /// answer. Nothing for a tenure that started none.
    static void engines_back() {
        if constexpr (has_engines) {
            if (t_.tx_dma || t_.rx_dma) {
                S::dma(false);
            }
            if (t_.tx_dma) {
                TxEngine::stop();
                t_.tx_dma = false;
            }
            if (t_.rx_dma) {
                RxEngine::stop();
                t_.rx_dma = false;
            }
        }
    }

    /**
     * A channel's transfer error mid-tenure. A write ends with STOP alone: DR
     * empty, it goes out after the byte in flight.
     *
     * A READ must refuse a byte before its STOP: after an acknowledged one the
     * target drives the next byte's first bit, and holds SDA low where that is
     * a zero. So ACK goes down first. Whether the byte in flight has had its
     * acknowledge by then no flag tells, so the STOP waits for one more byte: DR
     * is read, which lets a byte held behind it in, and the next RXNE sets the
     * STOP (Phase::rx_fault), behind a byte that began with ACK down.
     *
     * At a run's end that byte may not come, because LAST has refused the last
     * one and the wire waits for the STOP (27.3.8). The count tells how near the
     * end is, but for one: the item that failed may be in it or not. At one or
     * none, no byte is acknowledged any more and the STOP is set at once. At
     * two, DR may hold the last byte, and it is not thrown away: its RXNE sets
     * the STOP. It is another's if a second byte stands or gets whole behind it
     * (BTF), for which the longest bit is waited here.
     *
     * A read of one asked for its STOP at ADDR.
     */
    [[gnu::noinline, gnu::cold]] static bool dma_fault() {
        if (t_.phase != Phase::rx_dma) {
            engines_back();
            S::stop();
            return finish(i2c_v1_dma_fault);
        }
        if (t_.rx_len == 1u) {
            engines_back();
            return finish(i2c_v1_dma_fault);
        }
        S::ack(false);   // before LAST goes with the requests
        const uint32_t left = RxEngine::remaining();
        engines_back();
        if (left <= 1u) {
            S::stop();
            (void)S::data();
            return finish(i2c_v1_dma_fault);
        }
        if (left > 2u || seen_within(polls_of(longest_bit_us), I2cV1Flag::byte_finished)) {
            (void)S::data();
        }
        t_.phase = Phase::rx_fault;
        S::control2(t_.freq, idle_enables | I2cV1Enable::event | I2cV1Enable::buffer);
        return false;
    }

    // ---- the timing -----------------------------------------------------------------

    /// A speed's values into FREQ, CCR and TRISE, PE left down, and FREQ's
    /// copy with them, the one every control2() writes back.
    static void write_row(I2cV1Speed s) {
        S::timing(timing_of(s));
        t_.freq = timing_of(s).freq_mhz;
    }

    /// A change of speed is a PE cycle, cached, so a run of requests at one
    /// speed costs a compare.
    [[gnu::always_inline]] static void apply(I2cV1Speed s) {
        if (s != applied_) {
            change_speed(s);
        }
    }
    [[gnu::noinline]] static void change_speed(I2cV1Speed s) {
        applied_ = s;
        write_row(s);
        S::enable();
    }

    static void solve(uint32_t core_hz) {
        pclk_hz_ = C::bus_hz(core_hz);
        core_rate_ = delay_rate(core_hz);
        for (uint8_t i = 0; i < i2c_v1_speed_count; ++i) {
            const auto s = static_cast<I2cV1Speed>(i);
            const auto t = i2c_v1_timing_for(pclk_hz_, s, cfg_.duty,
                                             s == I2cV1Speed::fast_400k ? cfg_.fast_rise_ns : cfg_.standard_rise_ns);
            valid_[i] = t.has_value();
            // Kept where the solver found none, so that what recover() writes
            // again is what the registers held, never zeros.
            if (t) {
                table_[i] = *t;
            }
        }
    }

    // ---- the waits and the wire ---------------------------------------------------------

    /// `us` microseconds as a count of polls: at least that long whatever a
    /// poll costs above C::poll_turn_cycles, counted at the faster of the core
    /// rate last committed and the rate a crystal's failure drops the core to
    /// (util/delay_rate.hpp's delay_fall_per_us(); 0 for a static clock).
    /// Between a fall and the forced commit the recorded rate is the crystal's,
    /// and neither rate can run the count out early. No timer is read: a
    /// tickless platform's may be off.
    static uint32_t polls_of(uint16_t us) {
        const uint32_t per_us = core_rate_.cycles_per_us > fall_per_us_ ? core_rate_.cycles_per_us : fall_per_us_;
        return us * per_us / C::poll_turn_cycles + 1u;
    }

    /// No STOP stands, waited for at least stop_drain_us.
    [[gnu::always_inline]] static bool stop_leaves() { return !S::stopping() || stop_drained(); }
    [[gnu::noinline, gnu::cold]] static bool stop_drained() {
        for (uint32_t polls = polls_of(stop_drain_us); polls != 0u; --polls) {
            if (!S::stopping()) {
                return true;
            }
        }
        return false;
    }

    /**
     * BUSY standing, or a pad read low, at start(). BUSY rises on a line low as
     * well as on a START and falls on a STOP (27.6.7), so BUSY alone cannot
     * tell another controller's tenure from a held line; both lines watched for
     * bus_free_us can. With BUSY clear, at once or within the watch, the pads
     * alone answer: i2c_ok when both are high, and the START may go. Standing
     * for all of it: the lines moving are another controller's tenure,
     * i2c_bus_busy; a line low and still is held, i2c_line_held; both high and
     * still are a BUSY no tenure explains, a line that went low and back with no
     * STOP behind it, and SWRST clears it here, in place, counted in unwedges():
     * left standing it would answer every request, since a synchronous answer
     * arms no timeout and no recover() would come. Cold; it writes nothing but
     * that reset.
     */
    [[gnu::noinline, gnu::cold]] static uint8_t judge_wire() {
        const auto bits = [] { return (SclPin::read() ? 1u : 0u) | (SdaPin::read() ? 2u : 0u); };
        const uint32_t first = bits();
        bool moved = false;
        for (uint32_t polls = polls_of(bus_free_us); polls != 0u; --polls) {
            if (!S::busy()) {
                return lines_high() ? i2c_ok : i2c_line_held;
            }
            if (bits() != first) {
                moved = true;
            }
        }
        if (moved) {
            return i2c_bus_busy;
        }
        if (first != 3u) {
            return i2c_line_held;
        }
        (void)configure();
        unwedged_ = static_cast<uint16_t>(unwedged_ + 1u);
        return i2c_ok;
    }

    /// unstick()'s walk of the wire, the pads already open-drain outputs with
    /// both released, its answer returned with both released again.
    static uint8_t unstick_wire() {
        // THE CLOCK FIRST: both pads released, half a bit for the pull-up, then
        // SCL read - low, it is held by something no pulse of ours moves, and
        // nothing is driven.
        if (!half_bit()) {
            return i2c_unstick_untimed;
        }
        if (!SclPin::read()) {
            return i2c_unstick_clock_held;
        }
        if (SdaPin::read()) {
            return 0u;   // nothing stuck: no pulse
        }
        uint8_t released_at = 0;
        for (uint8_t pulses = 1; pulses <= 9u && released_at == 0u; ++pulses) {
            SclPin::clear();
            const bool low = half_bit();
            SclPin::set();
            if (!low || !half_bit()) {
                return i2c_unstick_untimed;
            }
            if (!SclPin::read()) {   // held at a release: not ours to clock
                return i2c_unstick_clock_held;
            }
            if (SdaPin::read()) {
                released_at = pulses;
            }
        }
        // The STOP, with SCL high throughout: SDA pulled low, then let go. No
        // clock is given for it. The pulses end at the first high SDA, which may
        // be a one inside the byte the target was left in, and one more fall of
        // SCL would have it drive its next bit: a zero there holds SDA low where
        // the STOP should rise. To the target this is a START and a STOP out of
        // place, at which it lets both lines go.
        SdaPin::clear();
        const bool data_low = half_bit();
        const bool held = !SclPin::read();   // held under the STOP: no STOP was made
        SdaPin::set();
        if (!data_low) {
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

    /// Half a standard-mode bit, unstick()'s unit, through the wait init()
    /// bound to the program's clock.
    static constexpr uint32_t half_bit_us = 5;
    static bool half_bit() { return wait_(half_bit_us, true); }

    /// The tenure in flight as the handlers walk it, and CR2's FREQ, in ONE
    /// object: a handler loads one base address and reaches every field by an
    /// offset from it.
    struct Tenure {
        const uint8_t* tx;         ///< the next byte to write
        uint8_t* rx;               ///< where the next byte read lands
        uint8_t tx_left;
        uint8_t rx_len;            ///< the read phase's length: its procedure
        uint8_t rx_left;
        uint8_t addr;
        uint8_t freq;              ///< CR2.FREQ in force
        volatile uint8_t status;   ///< written by the vectors, read by the thread
        volatile Phase phase;
        bool dma;                  ///< the Request named I2cEngine::dma
        volatile bool tx_dma;      ///< the write phase's channel started; recover() reads it
        volatile bool rx_dma;      ///< the read phase's channel started; recover() reads it
    };
    static inline Tenure t_{nullptr, nullptr, 0, 0, 0, 0, 0, i2c_ok, Phase::idle, false, false, false};
    static inline I2cV1Speed applied_ = I2cV1Speed::standard_100k;
    static inline Config cfg_{};
    static inline uint32_t pclk_hz_ = 0;
    static inline volatile uint32_t berr_ = 0;   // bumped by error_isr(), read by the thread
    static inline uint16_t unwedged_ = 0;
    static inline I2cV1Timing table_[i2c_v1_speed_count]{};
    static inline bool valid_[i2c_v1_speed_count]{};
    static inline DelayRate core_rate_{};
    static inline uint32_t fall_per_us_ = 0;
    static inline bool clock_lost_ = false;
    static inline bool event_line_ = false;   ///< StLine's marks: this host holds the line
    static inline bool error_line_ = false;
    /// unstick()'s half-bit wait, bound by init() to its clock; every wait
    /// refused until then.
    static inline DelayBound wait_ = &delay_unbound;
};

// =============================================================================
// The client task
// =============================================================================

/// What a client's ISR bodies found: one thing a call.
enum class I2cV1ClientEvent : uint8_t {
    none,            ///< nothing is up
    addressed,       ///< the address matched; the clock released, the direction in host_reads()
    byte_received,   ///< a byte waits for take()
    byte_wanted,     ///< the data register wants give()
    stop,            ///< a STOP ended the tenure
    nacked,          ///< the controller refused the last byte sent, a read's close: flush() is owed
    error,           ///< a bus error, a lost arbitration or an overrun, cleared
};

/**
 * A family's I2cClient<n, pins>: the target role, thin on purpose - a client
 * is a protocol and the protocol is the application's. The block matches the
 * own address, acknowledges it, raises ADDR and holds SCL low until the
 * sequence that clears it runs (27.3.2); every byte then comes on RXNE or is
 * asked for on TXE, the clock held where the flag was not served in time. A
 * write tenure ends with STOPF, a read with the controller's refusal (AF, on
 * the error vector).
 *
 * EVERY READ'S REFUSAL OWES A flush(): the block asks for one byte more than
 * the controller takes, and what stays inside goes out first in the next read,
 * or wedges it (flush()).
 *
 * BYTE_WANTED IS A LEVEL A PROGRAM MUST ANSWER with give(), or take the buffer
 * vector down for (Resource::buffer_interrupt()): TXE stands after a read's
 * last byte until the refusal is flushed.
 *
 * NO STRETCH IS A CHOICE WITH A PRICE. With NOSTRETCH a byte not in DR when
 * its first clock falls goes out as the one before it, a byte not taken when
 * the next is whole is lost, both under OVR (27.3.4); and ES0206 2.10.5 says a
 * target transmitter may then violate the data valid time with no flag at all.
 */
template <I2cV1Chip C, uint8_t n, I2cV1PinsOf<C> pins>
class I2cV1Client {
    using S = I2cV1<C, n>;

    static_assert(i2c_v1_pins_valid<C>(n, pins),
                  "brio I2cClient: these pads are not a bus - SCL and SDA must both be named, and they and an SMBA "
                  "when named must be bonded pads that carry the signal, no two of them one pad");

    using SclPin = typename C::template Pad<pins.scl>;
    using SdaPin = typename C::template Pad<pins.sda>;
    using PinPull = typename C::PinPull;
    using EventLine = StLine<typename C::Chip, S::event_irq>;
    using ErrorLine = StLine<typename C::Chip, S::error_irq>;

public:
    I2cV1Client() = delete;

    using Resource = S;
    using Config = I2cV1ClientConfig;
    static constexpr I2cV1PinsOf<C> pin_sel = pins;

    /**
     * Bring the instance up as a bus target, every interrupt of the block
     * armed. Main context, after the clock task's init(); it waits for nothing.
     * FREQ must state the bus clock here too (the block derives a target's data
     * set-up and hold times from it, 27.6.2), so the 2 to 50 MHz window
     * applies. False outside it, for addresses the block cannot hold and for a
     * filter it has not. Under a DynamicClock the client must be one of the
     * clock's Users.
     */
    template <typename Clock>
    static bool init(Clock clock, const I2cV1AddressConfig& addr, const Config& cfg) {
        static_assert(clock_follows<Clock, I2cV1Client>(),
                      "this I2cClient is initialized with a DynamicClock that does not list it "
                      "among its Users: FREQ, the data setup and hold times it gives the bus, "
                      "would go stale on a clock change");
        S::bus_clock(true);
        S::reset();
        const auto t = i2c_v1_timing_for(C::bus_hz(clock_hz(clock)), I2cV1Speed::standard_100k);
        if (!t) {
            return false;
        }
        // The pads first, then the software reset: the host's init() says why.
        const PinPull pull = cfg.internal_pull_up ? PinPull::up : PinPull::none;
        SclPin::function(pins.scl.function, {.pull = pull, .open_drain = true, .speed = pins.speed});
        SdaPin::function(pins.sda.function, {.pull = pull, .open_drain = true, .speed = pins.speed});
        S::software_reset();
        S::timing(*t);
        if (!S::addresses(addr) || !(S::filter(cfg.filter) || cfg.filter == I2cV1Filter{})) {
            return false;
        }
        S::no_stretch(cfg.no_stretch);
        S::enable();
        S::ack(true);   // after PE, which clears it: answer the own address
        S::control2(t->freq_mhz, I2cV1Enable::event | I2cV1Enable::buffer | I2cV1Enable::error);
        EventLine::take(event_line_);
        ErrorLine::take(error_line_);
        return true;
    }
    template <typename Clock>
    static bool init(Clock clock, const I2cV1AddressConfig& addr, bool no_stretch = false) {
        return init(clock, addr, Config{.no_stretch = no_stretch});
    }

    // ---- the clock round -------------------------------------------------------------

    /// The ClockUser verbs (util/clock.hpp), for a client a DynamicClock
    /// lists. What the rate decides for a target is FREQ alone: CCR and TRISE
    /// are the controller's (27.6.8, 27.6.9), and a round leaves them as
    /// init() wrote them.
    ///
    /// serves(hz): whether FREQ can state the bus clock at core rate `hz`, the
    /// rate alone deciding, so a DynamicClock checks it for every rate of its
    /// pack at compile time.
    static constexpr bool serves(uint32_t hz) {
        return i2c_v1_timing_for(C::bus_hz(hz), I2cV1Speed::standard_100k).has_value();
    }
    /// Always ready, reading nothing: commit() writes one field with the
    /// block up and clears no flag, so nothing the program has not read yet and
    /// no tenure under way stands in a round's way. Main context.
    static ClockReady prepare(uint32_t) { return ClockReady::ready; }
    /// The core has reached `hz`: CR2's FREQ written for it, PE left up -
    /// 27.6.2 puts no condition on PE on it, as 27.6.8 and 27.6.9 do on CCR
    /// and TRISE - and nothing else touched. A tenure under way keeps running,
    /// its bytes after the write at the new set-up and hold times. A client not
    /// running is left as it is. Main context; it masks interrupts for one
    /// read-modify-write.
    static void commit(uint32_t hz) {
        if (!running()) {
            return;
        }
        const auto t = i2c_v1_timing_for(C::bus_hz(hz), I2cV1Speed::standard_100k);
        if (!t) {
            return;   // serves() keeps every listed rate out of here
        }
        auto& r = S::regs();
        // A program's vector moves ITBUFEN in this register.
        typename C::Guard guard;
        r.CR2 = (r.CR2 & ~I2cV1Regs::Cr2::freq.mask) | I2cV1Regs::Cr2::freq.of(t->freq_mhz);
    }

    // ---- the protocol surface, polled --------------------------------------------

    /// An address match is pending, SCL held meanwhile unless NOSTRETCH.
    static bool addressed() { return S::flag(I2cV1Flag::address); }
    /// Answer the match and release the clock. True when the controller READS,
    /// so this side transmits.
    static bool answer_address() { return (S::clear_addr() & I2cV1Regs::Sr2::tra) != 0u; }
    /// Which own address matched, valid from answer_address() to the tenure's
    /// STOP or the next START.
    static bool second_address_matched() { return S::second_address_matched(); }
    static bool general_call_matched() { return S::general_call_matched(); }
    /// The controller writes: a byte has arrived.
    static bool data_ready() { return S::flag(I2cV1Flag::rx_not_empty); }
    static uint8_t take() { return S::data(); }
    /// The controller reads: the data register is free for the next byte.
    static bool data_wanted() { return S::flag(I2cV1Flag::tx_empty); }
    /// Inside a read tenure alone: a byte given outside one wedges the next
    /// read (measured, docs/stm32f4/i2c.md).
    static void give(uint8_t v) { S::data(v); }
    /// Whether to acknowledge the bytes, and the address, from here on.
    static void acknowledge(bool on) { S::ack(on); }
    /// A STOP arrived, the end of a write tenure.
    static bool stop_seen() { return S::flag(I2cV1Flag::stop); }
    static void clear_stop() { S::clear_stopf(); }
    /// The controller refused a byte this client gave: the end of a read
    /// tenure, the lines released by the hardware (27.3.4).
    static bool host_nacked() { return S::flag(I2cV1Flag::ack_failure); }
    static void clear_nack() { S::clear_errors(I2cV1Flag::ack_failure); }
    static bool overrun() { return S::flag(I2cV1Flag::overrun); }
    static void clear_overrun() { S::clear_errors(I2cV1Flag::overrun); }
    static uint32_t flags() { return S::status1(); }

    /**
     * THROW AWAY A BYTE THE CONTROLLER NEVER TOOK. DR empties into the shifter
     * and TXE rises again before the byte's acknowledge, so a byte given then
     * is never clocked out when the controller refuses, and would be the FIRST
     * byte of the next read. The chapter has no verb that discards it; a PE
     * cycle does (Resource::pe_cycle(): the addresses and the timing survive it,
     * and ACK and ALERT come back as they were, so a client told
     * acknowledge(false) stays deaf).
     *
     * CALLED AT THE CLOSE OF EVERY READ TENURE, whatever TXE says: the flag
     * does not see the shifter. True when DR was visibly full before it, a count
     * a program may keep and never a reason to skip the call. From main context
     * or the error vector, at the closing refusal and not inside a tenure.
     */
    static bool flush() {
        const bool had_one = !S::flag(I2cV1Flag::tx_empty);
        S::pe_cycle();
        return had_one;
    }

    // ---- the ISR bodies ------------------------------------------------------------

    /**
     * The EVENT vector's body: one event a call, the flag consumed where the
     * chapter's sequence consumes it: ADDR, STOPF and the refusal here, RXNE by
     * take() and TXE by give(), which the program owes. A program late enough
     * to find the end of one tenure beside the match of the next is told in the
     * order of the wire: the last byte, the end, then the match. After a
     * refusal found that late the match is lost all the same: the flush() a
     * refusal owes is a PE cycle, which cuts the tenure already matched. Its
     * controller sees a written byte refused, or ones for the bytes it reads,
     * and has to ask again.
     */
    [[gnu::always_inline]] static I2cV1ClientEvent service() {
        const uint32_t s1 = S::status1();
        if ((s1 & I2cV1Flag::rx_not_empty) != 0u) {
            return I2cV1ClientEvent::byte_received;
        }
        if ((s1 & (I2cV1Flag::stop | I2cV1Flag::address)) != 0u) {
            if ((s1 & I2cV1Flag::ack_failure) != 0u) {   // the read before it, its error vector still to come
                clear_nack();
                return I2cV1ClientEvent::nacked;
            }
            if ((s1 & I2cV1Flag::stop) != 0u) {
                clear_stop();
                return I2cV1ClientEvent::stop;
            }
            host_reads_ = answer_address();
            return I2cV1ClientEvent::addressed;
        }
        if ((s1 & I2cV1Flag::tx_empty) != 0u) {
            return I2cV1ClientEvent::byte_wanted;
        }
        return I2cV1ClientEvent::none;
    }

    /// The ERROR vector's body: the controller's refusal, the normal end of a
    /// read, or a real error, the flags cleared.
    [[gnu::always_inline]] static I2cV1ClientEvent error_service() {
        const uint32_t errs = S::status1() & I2cV1Flag::errors;
        if (errs == 0u) {
            return I2cV1ClientEvent::none;
        }
        S::clear_errors(errs);
        return (errs & I2cV1Flag::ack_failure) != 0u ? I2cV1ClientEvent::nacked : I2cV1ClientEvent::error;
    }

    /// The direction of the tenure the last `addressed` opened: true when the
    /// controller reads.
    static bool host_reads() { return host_reads_; }

    /// Everything given back: the lines, the block (disabled, gated) and the
    /// pads to analog. Main context.
    static void release() {
        EventLine::give(event_line_);
        ErrorLine::give(error_line_);
        if (S::bus_clock()) {
            S::disable();
            S::bus_clock(false);
        }
        SclPin::release();
        SdaPin::release();
    }

private:
    /// The block is this client's: its bus clock open and an address the
    /// target can answer in it (Resource::holds_target()), which init() writes
    /// and no host does.
    static bool running() { return S::bus_clock() && S::holds_target(); }

    static inline volatile bool host_reads_ = false;
    static inline bool event_line_ = false;
    static inline bool error_line_ = false;
};

// =============================================================================
// Compile-time pins of the chapter's arithmetic
// =============================================================================

namespace i2c_v1_checks {

inline constexpr uint32_t fs = I2cV1Regs::Ccr::fs;
inline constexpr uint32_t duty = I2cV1Regs::Ccr::duty;
inline constexpr auto sm = I2cV1Speed::standard_100k;
inline constexpr auto fm = I2cV1Speed::fast_400k;

// 45 MHz: standard mode is exact at CCR 225; fast mode wants 38 at duty 2
// (45e6 / 1.2e6 = 37.5, rounded UP) and 5 at 16/9.
static_assert(i2c_v1_timing_for(45'000'000UL, sm) == I2cV1Timing{45, 225, 46});
static_assert(i2c_v1_scl_hz(45'000'000UL, *i2c_v1_timing_for(45'000'000UL, sm)) == 100'000UL);
static_assert(i2c_v1_timing_for(45'000'000UL, fm) == I2cV1Timing{45, static_cast<uint16_t>(fs | 38u), 14});
static_assert(i2c_v1_scl_hz(45'000'000UL, *i2c_v1_timing_for(45'000'000UL, fm)) == 394'736UL);
static_assert(i2c_v1_timing_for(45'000'000UL, fm, I2cV1Duty::ratio_16_9)->ccr == (fs | duty | 5u));
// 27.6.8's note, "must be a multiple of 10 MHz to reach the 400 kHz maximum",
// is about duty 16/9, whose divisor is 25 x CCR; at duty 2 what comes out
// exact is a multiple of 1.2 MHz.
static_assert(i2c_v1_timing_for(40'000'000UL, fm, I2cV1Duty::ratio_16_9)->ccr == (fs | duty | 4u));
static_assert(i2c_v1_scl_hz(40'000'000UL, *i2c_v1_timing_for(40'000'000UL, fm, I2cV1Duty::ratio_16_9)) == 400'000UL);
static_assert(i2c_v1_timing_for(42'000'000UL, fm)->ccr == (fs | 35u));
static_assert(i2c_v1_scl_hz(42'000'000UL, *i2c_v1_timing_for(42'000'000UL, fm)) == 400'000UL);
static_assert(i2c_v1_timing_for(50'000'000UL, sm) == I2cV1Timing{50, 250, 51});
// 27.6.9's own example: 1000 ns at 8 MHz is 0x09.
static_assert(i2c_v1_timing_for(8'000'000UL, sm)->trise == 9u);
// A rise time the program states, and one that would not fit six bits.
static_assert(i2c_v1_timing_for(45'000'000UL, sm, I2cV1Duty::ratio_2, 250)->trise == 12u);
static_assert(!i2c_v1_timing_for(45'000'000UL, sm, I2cV1Duty::ratio_2, 1500).has_value());
// FREQ's window (27.6.2) and 27.3.2's floor per mode, inside which CCR's own
// floors never bind.
static_assert(!i2c_v1_timing_for(1'999'999UL, sm).has_value());
static_assert(i2c_v1_timing_for(2'000'000UL, sm)->ccr == 10u);
static_assert(!i2c_v1_timing_for(3'999'999UL, fm).has_value());
static_assert(i2c_v1_timing_for(4'000'000UL, fm)->ccr == (fs | 4u));
static_assert(i2c_v1_timing_for(4'000'000UL, fm, I2cV1Duty::ratio_16_9)->ccr == (fs | duty | 1u));
static_assert(!i2c_v1_timing_for(50'000'001UL, sm).has_value());

static_assert(i2c_v1_repeated_start_at_risk(sm, 100'000UL));
static_assert(!i2c_v1_repeated_start_at_risk(sm, 88'000UL));
static_assert(!i2c_v1_repeated_start_at_risk(fm, 400'000UL));

// Table 122, band by band.
static_assert(i2c_v1_digital_filter_max(1'999'999UL, sm) == 0u);
static_assert(i2c_v1_digital_filter_max(5'000'000UL, sm) == 2u && i2c_v1_digital_filter_max(5'000'000UL, fm) == 0u);
static_assert(i2c_v1_digital_filter_max(10'000'000UL, sm) == 12u && i2c_v1_digital_filter_max(10'000'000UL, fm) == 0u);
static_assert(i2c_v1_digital_filter_max(20'000'000UL, sm) == 15u && i2c_v1_digital_filter_max(20'000'000UL, fm) == 1u);
static_assert(i2c_v1_digital_filter_max(30'000'000UL, fm) == 7u);
static_assert(i2c_v1_digital_filter_max(40'000'000UL, fm) == 13u);
static_assert(i2c_v1_digital_filter_max(50'000'000UL, fm) == 15u);

static_assert(i2c_v1_address_config_valid({.own = 0x7F}) && !i2c_v1_address_config_valid({.own = 0x80}));
static_assert(i2c_v1_address_config_valid({.own = 0x41, .second = 0x7F}));
static_assert(!i2c_v1_address_config_valid({.own = 0x41, .second = 0x80}));
static_assert(i2c_v1_address_config_valid({.own = 0x3FF, .ten_bit = true}));
static_assert(!i2c_v1_address_config_valid({.own = 0x400, .ten_bit = true}));
static_assert(!i2c_v1_address_config_valid({.own = 0x123, .ten_bit = true, .second = 0x10}));

} // namespace i2c_v1_checks

} // namespace brio
