/*
 * lpuart_v4.hpp
 *
 * ST's low-power UART, the one that comes with version 4 of the USART: a
 * serial port that costs little - one that runs off the 32.768 kHz LSE
 * crystal with every other oscillator stopped, or one that brings the
 * chip out of Stop on an incoming character. One driver for every chip
 * that carries it (the STM32G0's LPUART1 and LPUART2, LPUART1 of the
 * STM32G4 and of the STM32H5), over the chip's table of its LPUARTs, which
 * is checked against UsartV4Chip as the table of its USARTs is
 * (st/usart_v4.hpp). Section numbers are RM0444's chapter 34: 34.n is
 * 41.n in RM0440, 57.n in RM0481, whose registers after CR3 are numbered
 * one higher (57.7.(n+1) from 34.7.5 on).
 *
 *  LpuartV4<Chip, n>      the resource; a family keeps the name
 *                         `Lpuart<n>`;
 *  UsartV4Uart<LpuartV4, ...>
 *                         the task, st/usart_v4.hpp's own, named over
 *                         this resource (a family's `LpUart<n, pins,
 *                         ...>`). One implementation, two peripherals.
 *
 * Why this is a resource of its own and not a template argument of the
 * USART's. The LPUART chapter (RM0444 ch. 34) is the USART
 * chapter with three differences, and only one of them is small:
 *
 *  1. The baud generator is another arithmetic altogether (34.4.7):
 *     baud = 256 x lpuart_ker_ck_pres / LPUARTDIV, LPUARTDIV a twenty-bit
 *     number in LPUART_BRR, values below 0x300 forbidden, and fck must
 *     sit between 3 x and 4096 x the baud rate. That is not "the USART's
 *     divisor with a factor": it is a fixed-point divisor with a legal
 *     window, and getting it wrong is a link that does not run.
 *  2. The feature set is the low-power column of the implementation
 *     table, the same in the three manuals: no synchronous mode, no
 *     smartcard, no IrDA, no LIN, no auto-baud, no receiver time-out, no
 *     Modbus - and no OVER8, because with 256 sub-steps there is nothing
 *     for it to do. What is there, and is the point of the peripheral:
 *     the FIFOs, the prescaler, the kernel-clock multiplexer and the wake
 *     from Stop - a serial port that keeps working while the rest of the
 *     chip is stopped.
 *  3. Every LPUART has a kernel-clock multiplexer, where among the
 *     STM32G0's USARTs only the full ones do.
 *
 * Everything else - the register layout, the enable rule, the flags in
 * both views, the ICR twins, the ORE storm (the handler that re-enters
 * for ever on an overrun it did not clear), the FIFO's per-entry error
 * flags, single-wire half-duplex, mute mode, character match, driver
 * enable and flow control - is the USART's, and is reused rather than
 * copied: this file includes st/usart_v4.hpp for the vocabulary and
 * the task, and the resource below answers the same questions the other
 * one does.
 *
 * Who calls what is the USART's (st/usart_v4.hpp's opening comment):
 * the resource's configuring verbs are setup verbs that refuse while UE
 * stands (false, nothing written), its interrupt enables mask interrupts
 * for their read-modify-write, its flag and data verbs are single loads
 * and stores from any context.
 *
 * One erratum bears on the LPUART's arithmetic and is not the driver's to
 * cure: ES0565 2.17.2 on the STM32H562, ES0430 2.17.1 on the STM32G4, a
 * transmitter whose kernel clock is between three and four times the baud
 * rate, and not an integer multiple of it, jitters enough to lose a
 * receiver - which is exactly 9600 baud on the 32.768 kHz LSE (a ratio of
 * 3.41).
 */

#pragma once

#include <stdint.h>
#include <optional>
#include <string_view>

#include "st/regs/lpuart_v4.hpp"
#include "st/usart_v4.hpp"

namespace brio {

// ---- baud arithmetic (34.4.7) --------------------------------------------------

/// The lowest and highest LPUARTDIV the chapter allows. The floor is
/// stated ("it is forbidden to write values lower than 0x300"); the
/// ceiling is the field's own twenty bits.
constexpr uint32_t lpuart_div_min = 0x300u;
constexpr uint32_t lpuart_div_max = 0x000F'FFFFu;

/// LPUARTDIV for `baud` at kernel clock `hz` (already through the
/// prescaler): LPUARTDIV = 256 x hz / baud, rounded to nearest.
///
/// Nothing when the result leaves the legal window, which is the SAME
/// statement as 34.4.7's other rule - fck must be between 3 x and
/// 4096 x the baud rate - because 256 x 3 = 768 = 0x300 and
/// 256 x 4096 = 0x100000, one past the field. So the two constraints of
/// that section are ONE constraint, and this function is it.
constexpr std::optional<uint32_t> lpuart_brr(uint32_t hz, uint32_t baud) {
    if (hz == 0u || baud == 0u) {
        return std::nullopt;
    }
    // 256 x hz overflows 32 bits above 16.7 MHz, so the multiplication
    // is done in 64 bits - once, at compile time for a static clock.
    const uint64_t num = (static_cast<uint64_t>(hz) << 8) + (baud / 2u);
    const uint64_t div = num / baud;
    if (div < lpuart_div_min || div > lpuart_div_max) {
        return std::nullopt;
    }
    return static_cast<uint32_t>(div);
}

/// What the generator really produces for an LPUARTDIV value.
constexpr uint32_t lpuart_actual_baud(uint32_t hz, uint32_t brr) {
    if (brr < lpuart_div_min) {
        return 0;
    }
    return static_cast<uint32_t>((static_cast<uint64_t>(hz) << 8) / brr);
}

/// The lowest kernel clock that still reaches `baud`: 3 x it (34.4.7).
constexpr uint32_t lpuart_min_hz(uint32_t baud) { return baud * 3u; }
/// And the highest: 4096 x it.
constexpr uint32_t lpuart_max_hz(uint32_t baud) { return baud * 4096u; }

// ---- the fields the two descriptions share ----------------------------------------

namespace detail {

/// Whether every field of a register of the LPUART is the USART's field
/// of the same name: the same bits, the same access.
constexpr bool lpuart_v4_fields_shared(const Register& low, const Register& full) {
    for (uint8_t i = 0; i < low.field_count; ++i) {
        const Field& f = low.fields[i];
        bool found = false;
        for (uint8_t k = 0; k < full.field_count; ++k) {
            const Field& g = full.fields[k];
            found = found || (std::string_view{f.name} == g.name && f.mask == g.mask && f.access == g.access);
        }
        if (!found) {
            return false;
        }
    }
    return true;
}

/// The same of every register but BRR, whose divisor is another number.
constexpr bool lpuart_v4_shares_usart_fields() {
    for (const Register& low : LpuartV4Regs::registers) {
        bool found = low.offset == LpuartV4Regs::Brr::reg.offset;
        for (const Register& full : UsartV4Regs::registers) {
            found = found || (low.offset == full.offset && lpuart_v4_fields_shared(low, full));
        }
        if (!found) {
            return false;
        }
    }
    return true;
}

} // namespace detail

/// Why UsartV4Uart, UsartFlag, UsartClear and UsartInterrupt, written in
/// the USART's field names, serve this block as well.
static_assert(detail::lpuart_v4_shares_usart_fields());

// ---- the resource -------------------------------------------------------------

/**
 * LpuartV4<Chip, n>: the instance, LPUARTn of the family `Chip` names
 * (the family's alias is `Lpuart<n>`). The same surface UsartV4 offers - the task
 * above both of them asks nothing else - with this chapter's answers,
 * and under the same rules: a configuring verb is a setup verb, refused
 * (false, nothing written) while the instance is enabled; an interrupt
 * enable masks interrupts for its read-modify-write; a flag or data verb
 * is one load or store, from any context. A verb for a feature the LP
 * column has not got accepts only the value that means "off".
 */
template <UsartV4Chip C, uint8_t n>
struct LpuartV4 {
    static_assert(C::template present<n>(),
                  "brio Lpuart: this device has no such LPUART instance (the family's "
                  "device header declares no base address for it)");

    LpuartV4() = delete;

    /// The registers' fields, by the manual's names (st/regs/lpuart_v4.hpp).
    using Cr1 = LpuartV4Regs::Cr1;
    using Cr2 = LpuartV4Regs::Cr2;
    using Cr3 = LpuartV4Regs::Cr3;
    using Brr = LpuartV4Regs::Brr;
    using Presc = LpuartV4Regs::Presc;

    /// The family's facts, for the task above this resource.
    using Chip = C;
    static constexpr UsartV4Features features = C::template features<n>();

    static constexpr uint8_t index = n;
    /// The kind a DMA claim names this instance's requests by
    /// (util/dma_owner.hpp): LPUARTn's transmit is DmaOwner<lpuart, n, tx>.
    static constexpr DmaPeriph dma_periph = DmaPeriph::lpuart;
    /// Every LPUART has one, unlike the STM32G0's
    /// USARTs; the kernel_clock() verb below writes it unasked.
    static constexpr bool has_clock_select = features.clock_select;

    /// The implementation table's low-power column (RM0444 table 184,
    /// RM0440 table 370, RM0481 table 625, the same rows), as the flags the shared task asks
    /// for.
    static constexpr bool is_full = false;        ///< it is LP, not full
    static constexpr bool has_prescaler = true;   ///< PRESC exists here
    static constexpr bool has_fifo_mode = true;   ///< and so do the 8-deep FIFOs
    /// No LPUART has a CK output at all - where on the STM32G0 even a basic USART
    /// has synchronous mode.
    static constexpr bool has_synchronous_mode = false;
    static constexpr bool has_receiver_timeout = false;
    static constexpr bool has_lin_mode = false;
    static constexpr bool has_oversampling8 = false;
    static constexpr bool has_smartcard_mode = false;
    static constexpr bool has_irda_mode = false;
    static constexpr bool has_auto_baud_mode = false;
    static constexpr uint8_t fifo_depth = 8;      ///< characters, each way
    static constexpr uint8_t exti_line = features.exti_line;
    static constexpr bool is_lpuart = true;

    static auto& regs() { return C::template regs<n>(); }
    static constexpr typename C::Irq irq() { return C::template irq<n>(); }

    /// The bus clock of the block, gated in the family's RCC (on the
    /// STM32G0 both LPUARTs sit on APBENR1, LPUART1 at bit 20 and LPUART2
    /// at bit 7). A setup verb: dead registers without it.
    static void bus_clock(bool on) { C::template bus_clock<n>(on); }

    /// The multiplexer's code written; false, and nothing written, for a
    /// code the family does not offer.
    static bool kernel_clock(typename C::KernelClock c) {
        return C::template select_kernel_clock<n>(c);
    }
    static typename C::KernelClock kernel_clock() {
        return C::template kernel_clock<n>();
    }

    static bool enabled() { return (regs().CR1 & Cr1::ue) != 0u; }
    static void enable(bool on) {
        regs().CR1 = on ? (regs().CR1 | Cr1::ue) : (regs().CR1 & ~Cr1::ue);
    }

    /// The frame and the divisor, written with UE clear (false, nothing
    /// written, otherwise). BRR is twenty bits here, so it is not a
    /// uint16_t - which is why brr() and set_brr() below are wider than
    /// the USART's and why the shared task stores what brr_for() hands it
    /// without narrowing.
    static bool configure(const UartFormat& f, uint32_t brr) {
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
        r.CR1 = cr1;
        r.CR2 = f.stop_bits == 2 ? Cr2::stop.of(2u) : 0u;
        r.CR3 = 0;
        r.PRESC = 0;
        r.BRR = brr & Brr::brr;
        return true;
    }

    static uint32_t brr() { return regs().BRR & Brr::brr; }
    static void set_brr(uint32_t v) { regs().BRR = v & Brr::brr; }

    /// The shared task's four arithmetic questions, answered by 34.4.7.
    /// The `_over8` siblings exist so the task compiles; they can never
    /// be reached, because the task static_asserts OVER8 away on an
    /// instance whose has_oversampling8 is false.
    static constexpr std::optional<uint32_t> brr_for(uint32_t ker_hz, uint32_t baud) {
        return lpuart_brr(ker_hz, baud);
    }
    static constexpr std::optional<uint32_t> brr_for_over8(uint32_t, uint32_t) {
        return std::nullopt;
    }
    static constexpr uint32_t baud_for(uint32_t ker_hz, uint32_t reg) {
        return lpuart_actual_baud(ker_hz, reg);
    }
    static constexpr uint32_t baud_for_over8(uint32_t, uint32_t) { return 0; }
    static constexpr uint32_t min_hz_for(uint32_t baud) { return lpuart_min_hz(baud); }
    static constexpr uint32_t min_hz_for_over8(uint32_t baud) { return lpuart_min_hz(baud); }

    // ---- the fields chapter 34 shares with chapter 33 ---------------------------
    //
    // The register layout is the same and so are the enable rules; what
    // differs is only which of them EXIST, and the refusals below are
    // the LP column of table 184.

    static bool oversampling(bool over8) { return !over8; }   // there is none
    static bool oversampling() { return false; }

    static bool fifo(bool on) {
        if (enabled()) {
            return false;
        }
        regs().CR1 = on ? (regs().CR1 | Cr1::fifoen)
                        : (regs().CR1 & ~Cr1::fifoen);
        return true;
    }
    static bool fifo() { return (regs().CR1 & Cr1::fifoen) != 0u; }

    static bool fifo_thresholds(UartFifoThreshold rx, UartFifoThreshold tx) {
        if (enabled() || !uart_fifo_threshold_valid(rx) ||
            !uart_fifo_threshold_valid(tx)) {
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

    static bool prescaler(UsartPrescaler p) {
        if (enabled() || !usart_prescaler_valid(p)) {
            return false;
        }
        regs().PRESC = static_cast<uint32_t>(p);
        return true;
    }
    static UsartPrescaler prescaler() {
        return static_cast<UsartPrescaler>(regs().PRESC & Presc::prescaler);
    }

    static bool swap(bool on) {
        if (enabled()) {
            return false;
        }
        regs().CR2 = on ? (regs().CR2 | Cr2::swap) : (regs().CR2 & ~Cr2::swap);
        return true;
    }
    static bool swap() { return (regs().CR2 & Cr2::swap) != 0u; }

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

    static bool msb_first(bool on) {
        if (enabled()) {
            return false;
        }
        regs().CR2 = on ? (regs().CR2 | Cr2::msbfirst)
                        : (regs().CR2 & ~Cr2::msbfirst);
        return true;
    }

    static bool half_duplex(bool on) {
        if (enabled()) {
            return false;
        }
        regs().CR3 = on ? (regs().CR3 | Cr3::hdsel)
                        : (regs().CR3 & ~Cr3::hdsel);
        return true;
    }
    static bool half_duplex() { return (regs().CR3 & Cr3::hdsel) != 0u; }

    /// 34.4.6: the LPUART's receiver samples once per bit by
    /// construction - there is no three-sample majority and so no
    /// ONEBIT bit and no noise flag to lose. The verb exists so the
    /// shared task compiles; it accepts only the truth.
    static bool one_bit_sampling(bool on) { return !on; }

    static bool overrun_disable(bool on) {
        if (enabled()) {
            return false;
        }
        regs().CR3 = on ? (regs().CR3 | Cr3::ovrdis)
                        : (regs().CR3 & ~Cr3::ovrdis);
        return true;
    }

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

    static bool character_match(uint8_t ch) {
        if (enabled()) {
            return false;
        }
        regs().CR2 = (regs().CR2 & ~Cr2::add) |
                     Cr2::add.of(static_cast<uint32_t>(ch));
        return true;
    }

    /// 34.4.14: UESM + WUS + WUFIE, and the direct EXTI line. The same
    /// obligations the USART's carries, and one more that matters more
    /// here: on LSE this instance can serve a whole frame with the rest
    /// of the chip stopped, which is the reason the peripheral exists.
    static bool wake_from_stop(UsartWakeSource s) {
        if (enabled()) {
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
    static bool wake_line(bool on) {
        if constexpr (exti_line == 0xFF) {
            return false;
        } else {
            return C::wake_line(exti_line, on);
        }
    }
    static bool wake_line() {
        if constexpr (exti_line == 0xFF) {
            return false;
        } else {
            return C::wake_line(exti_line);
        }
    }

    // ---- requests, data, flags ----------------------------------------------------

    static void request(UsartRequest r) { regs().RQR = static_cast<uint32_t>(r); }
    static void send_break() { request(UsartRequest::send_break); }

    static uint32_t status() { return regs().ISR; }
    static bool flag(uint32_t mask) { return (regs().ISR & mask) != 0u; }
    static void clear_flags(uint32_t icr_mask) { regs().ICR = icr_mask; }
    static uint8_t read_data() { return static_cast<uint8_t>(regs().RDR); }
    static uint16_t read_word() { return static_cast<uint16_t>(regs().RDR & 0x1FFu); }
    static void write_data(uint8_t b) { regs().TDR = b; }
    static void write_word(uint16_t v) { regs().TDR = v & 0x1FFu; }

    static volatile void* tx_data_address() { return &regs().TDR; }
    static volatile void* rx_data_address() { return &regs().RDR; }

    /// CR3.DMAT / CR3.DMAR (34.7.4): no "only when UE = 0" clause on
    /// either, so both are written with the instance running - Usart's
    /// verbs, the same guard for the same shared register.
    static void dma_transmit(bool on) {
        typename C::Guard guard;
        regs().CR3 = on ? (regs().CR3 | Cr3::dmat) : (regs().CR3 & ~Cr3::dmat);
    }
    static void dma_receive(bool on) {
        typename C::Guard guard;
        regs().CR3 = on ? (regs().CR3 | Cr3::dmar) : (regs().CR3 & ~Cr3::dmar);
    }
    /// DMAR dropped and raised again (Usart::rx_request_restart()): the
    /// receive engine's kick. The wedge it cures was measured on a USART;
    /// the LPUART's receive FIFO and its request take the kick by reading
    /// (docs/stm32g0/lpuart.md).
    static void rx_request_restart() {
        typename C::Guard guard;
        const uint32_t cr3 = regs().CR3;
        regs().CR3 = cr3 & ~Cr3::dmar;
        regs().CR3 = cr3;
    }

    /// The request lines this instance publishes on the family's DMA
    /// (on the STM32G0 LPUART1's rows of RM0444 table 55 are the ones the
    /// table calls `LPUART_RX` and `LPUART_TX` without an index, far from
    /// the USARTs' block - the family's table carries the numbers).
    static constexpr uint8_t dma_rx_request() {
        return C::template dma_rx_request<n>();
    }
    static constexpr uint8_t dma_tx_request() {
        return C::template dma_tx_request<n>();
    }

    static void rxne_interrupt(bool on) {
        typename C::Guard guard;
        regs().CR1 = on ? (regs().CR1 | Cr1::rxneie)
                        : (regs().CR1 & ~Cr1::rxneie);
    }
    static void txe_interrupt(bool on) {
        typename C::Guard guard;
        regs().CR1 = on ? (regs().CR1 | Cr1::txeie)
                        : (regs().CR1 & ~Cr1::txeie);
    }
    static bool txe_interrupt() { return (regs().CR1 & Cr1::txeie) != 0u; }

    static void interrupts(uint32_t cr1_mask, bool on) {
        typename C::Guard guard;
        regs().CR1 = on ? (regs().CR1 | cr1_mask) : (regs().CR1 & ~cr1_mask);
    }
    static uint32_t interrupts() { return regs().CR1; }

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
    /// EIE and RXFTIE in one store: the receive engine's watch, as on the USART.
    static void rx_watch_interrupts(bool on) {
        typename C::Guard guard;
        constexpr uint32_t watch = Cr3::eie | Cr3::rxftie;
        regs().CR3 = on ? (regs().CR3 | watch) : (regs().CR3 & ~watch);
    }
    static void tx_threshold_interrupt(bool on) {
        typename C::Guard guard;
        regs().CR3 = on ? (regs().CR3 | Cr3::txftie) : (regs().CR3 & ~Cr3::txftie);
    }

    static void reset() { C::template reset<n>(); }
};

} // namespace brio
