/*
 * lpuart.hpp
 *
 * ST's low-power UART, written once for every family that carries it
 * (the STM32G0's LPUART1 and LPUART2, the STM32H5's LPUART1): a serial
 * port that costs little - one that runs off the 32.768 kHz LSE crystal
 * with every other oscillator stopped, or one that brings the chip out
 * of Stop on an incoming character. Part of the IP stratum st_usart/
 * (st_usart/usart.hpp's opening comment, docs/st_usart/README.md), and
 * like the rest of it this file knows no chip: the family's traits type,
 * checked against StUsartChip, answers every per-instance question with
 * the kind `lpuart`.
 *
 *  StLpuart<Chip, n>      the resource; a family keeps the name
 *                         `Lpuart<n>`;
 *  UartTask<StLpuart, ...>
 *                         the task, st_usart/usart.hpp's own, named over
 *                         this resource (a family's `LpUart<n, pins,
 *                         ...>`). One implementation, two peripherals.
 *
 * Why this is a resource of its own and not a template argument of the
 * USART's. The LPUART chapter (RM0444 ch. 34, RM0481 ch. 57) is the USART
 * chapter with three differences, and only one of them is small:
 *
 *  1. The baud generator is another arithmetic altogether (34.4.7):
 *     baud = 256 x lpuart_ker_ck_pres / LPUARTDIV, LPUARTDIV a twenty-bit
 *     number in LPUART_BRR, values below 0x300 forbidden, and fck must
 *     sit between 3 x and 4096 x the baud rate. That is not "the USART's
 *     divisor with a factor": it is a fixed-point divisor with a legal
 *     window, and getting it wrong is a link that does not run.
 *  2. The feature set is the low-power column of the implementation
 *     table, the same on both families: no synchronous mode, no
 *     smartcard, no IrDA, no LIN, no auto-baud, no receiver time-out, no
 *     Modbus - and no OVER8, because with 256 sub-steps there is nothing
 *     for it to do. What is there, and is the point of the peripheral:
 *     the FIFOs, the prescaler, the kernel-clock multiplexer and the wake
 *     from Stop - a serial port that keeps working while the rest of the
 *     chip is stopped.
 *  3. Every LPUART has a kernel-clock multiplexer, where among the STM32G0's
 *     USARTs only the full ones do.
 *
 * Everything else - the register layout, the enable rule, the flags in
 * both views, the ICR twins, the ORE storm (the handler that re-enters
 * for ever on an overrun it did not clear), the FIFO's per-entry error
 * flags, single-wire half-duplex, mute mode, character match, driver
 * enable and flow control - is the USART's, and is reused rather than
 * copied: this file includes st_usart/usart.hpp for the vocabulary and
 * the task, and the resource below answers the same questions the other
 * one does.
 *
 * Who calls what is the USART's (st_usart/usart.hpp's opening comment):
 * the resource's configuring verbs are setup verbs that refuse while UE
 * stands (false, nothing written), its interrupt enables mask interrupts
 * for their read-modify-write, its flag and data verbs are single loads
 * and stores from any context.
 *
 * One erratum of the STM32H5 bears on the LPUART's arithmetic and is not
 * the driver's to cure: ES0565 2.17.2, a transmitter whose kernel clock
 * is between three and four times the baud rate, and not an integer
 * multiple of it, jitters enough to lose a receiver - which is exactly
 * 9600 baud on the 32.768 kHz LSE (a ratio of 3.41).
 */

#pragma once

#include <stdint.h>
#include <optional>

#include "st_usart/usart.hpp"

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

// ---- the resource -------------------------------------------------------------

/**
 * StLpuart<Chip, n>: the instance, LPUARTn of the family `Chip` names
 * (the family's alias is `Lpuart<n>`). The same surface StUsart offers - the task
 * above both of them asks nothing else - with this chapter's answers,
 * and under the same rules: a configuring verb is a setup verb, refused
 * (false, nothing written) while the instance is enabled; an interrupt
 * enable masks interrupts for its read-modify-write; a flag or data verb
 * is one load or store, from any context. A verb for a feature the LP
 * column has not got accepts only the value that means "off".
 */
template <StUsartChip C, uint8_t n>
struct StLpuart {
    static_assert(C::template present<StUsartKind::lpuart, n>(),
                  "brio Lpuart: this device has no such LPUART instance (the family's "
                  "device header declares no base address for it)");

    StLpuart() = delete;

    /// The family's facts, for the task above this resource.
    using Chip = C;
    using Regs = typename C::Regs;
    static constexpr StUsartKind kind = StUsartKind::lpuart;
    static constexpr StUsartFeatures features = C::template features<StUsartKind::lpuart, n>();

    static constexpr uint8_t index = n;
    /// The kind a DMA claim names this instance's requests by
    /// (util/dma_owner.hpp): LPUARTn's transmit is DmaOwner<lpuart, n, tx>.
    static constexpr DmaPeriph dma_periph = DmaPeriph::lpuart;
    /// Every LPUART has one on both families, unlike the STM32G0's
    /// USARTs; the kernel_clock() verb below writes it unasked.
    static constexpr bool has_clock_select = features.clock_select;

    /// The implementation table's low-power column (RM0444 table 184,
    /// RM0481 table 625, the same rows), as the flags the shared task asks
    /// for.
    static constexpr bool is_full = false;        ///< it is LP, not full
    static constexpr bool has_prescaler = true;   ///< PRESC exists here
    static constexpr bool has_fifo_mode = true;   ///< and so do the 8-deep FIFOs
    /// No LPUART has a CK output at all, on either family (RM0444 table
    /// 184, RM0481 table 625) - where on the STM32G0 even a basic USART
    /// has synchronous mode.
    static constexpr bool has_synchronous_mode = false;
    static constexpr bool has_receiver_timeout = false;
    static constexpr bool has_lin_mode = false;
    static constexpr bool has_oversampling8 = false;
    static constexpr bool has_smartcard_mode = false;
    static constexpr bool has_irda_mode = false;
    static constexpr bool has_auto_baud_mode = false;
    static constexpr uint8_t fifo_depth = C::fifo_depth;
    static constexpr uint8_t exti_line = features.exti_line;
    static constexpr bool is_lpuart = true;

    static Regs& regs() { return C::template regs<StUsartKind::lpuart, n>(); }
    static constexpr typename C::Irq irq() { return C::template irq<StUsartKind::lpuart, n>(); }

    /// The header's own answers, at run time - the second opinion the
    /// bench compares the table above against.
    static bool has_fifo() { return header<StUsartHeaderFact::fifo>(); }
    static bool has_half_duplex() { return header<StUsartHeaderFact::half_duplex>(); }
    static bool has_flow_control() { return header<StUsartHeaderFact::flow_control>(); }
    static bool has_driver_enable() { return header<StUsartHeaderFact::driver_enable>(); }
    static bool has_wake_from_stop() { return header<StUsartHeaderFact::wake_from_stop>(); }
    /// And the four the LP column has not got, so a caller reading the
    /// resource sees the whole answer in one place.
    static bool has_autobaud() { return false; }
    static bool has_lin() { return false; }
    static bool has_synchronous() { return header<StUsartHeaderFact::synchronous>(); }
    static bool has_irda() { return false; }
    static bool has_smartcard() { return false; }

    /// The bus clock of the block, gated in the family's RCC (on the
    /// STM32G0 both LPUARTs sit on APBENR1, LPUART1 at bit 20 and LPUART2
    /// at bit 7). A setup verb: dead registers without it.
    static void bus_clock(bool on) { C::template bus_clock<StUsartKind::lpuart, n>(on); }

    /// The multiplexer's code written; false, and nothing written, for a
    /// code the family does not offer.
    static bool kernel_clock(typename C::KernelClock c) {
        return C::template select_kernel_clock<StUsartKind::lpuart, n>(c);
    }
    static typename C::KernelClock kernel_clock() {
        return C::template kernel_clock<StUsartKind::lpuart, n>();
    }

    static bool enabled() { return (regs().CR1 & UsartBits::cr1_ue) != 0u; }
    static void enable(bool on) {
        regs().CR1 = on ? (regs().CR1 | UsartBits::cr1_ue) : (regs().CR1 & ~UsartBits::cr1_ue);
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
        Regs& r = regs();
        uint32_t cr1 = UsartBits::cr1_te | UsartBits::cr1_re;
        switch (f.bits) {
            case UartBits::seven: cr1 |= UsartBits::cr1_m1; break;
            case UartBits::nine: cr1 |= UsartBits::cr1_m0; break;
            default: break;
        }
        if (f.parity != UartParity::none) {
            cr1 |= UsartBits::cr1_pce;
            if (f.parity == UartParity::odd) {
                cr1 |= UsartBits::cr1_ps;
            }
        }
        r.CR1 = cr1;
        r.CR2 = f.stop_bits == 2 ? UsartBits::cr2_stop_1 : 0u;
        r.CR3 = 0;
        r.PRESC = 0;
        r.BRR = brr & UsartBits::brr_lpuart;
        return true;
    }

    static uint32_t brr() { return regs().BRR & UsartBits::brr_lpuart; }
    static void set_brr(uint32_t v) { regs().BRR = v & UsartBits::brr_lpuart; }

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
        regs().CR1 = on ? (regs().CR1 | UsartBits::cr1_fifoen)
                        : (regs().CR1 & ~UsartBits::cr1_fifoen);
        return true;
    }
    static bool fifo() { return (regs().CR1 & UsartBits::cr1_fifoen) != 0u; }

    static bool fifo_thresholds(UartFifoThreshold rx, UartFifoThreshold tx) {
        if (enabled() || !uart_fifo_threshold_valid(rx) ||
            !uart_fifo_threshold_valid(tx)) {
            return false;
        }
        uint32_t cr3 = regs().CR3;
        if (rx != UartFifoThreshold::none) {
            cr3 = (cr3 & ~UsartBits::cr3_rxftcfg) |
                  (static_cast<uint32_t>(rx) << UsartBits::cr3_rxftcfg_pos);
        }
        if (tx != UartFifoThreshold::none) {
            cr3 = (cr3 & ~UsartBits::cr3_txftcfg) |
                  (static_cast<uint32_t>(tx) << UsartBits::cr3_txftcfg_pos);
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
        return static_cast<UsartPrescaler>(regs().PRESC & UsartBits::presc_prescaler_msk);
    }

    static bool swap(bool on) {
        if (enabled()) {
            return false;
        }
        regs().CR2 = on ? (regs().CR2 | UsartBits::cr2_swap) : (regs().CR2 & ~UsartBits::cr2_swap);
        return true;
    }
    static bool swap() { return (regs().CR2 & UsartBits::cr2_swap) != 0u; }

    static bool invert(bool tx, bool rx, bool data) {
        if (enabled()) {
            return false;
        }
        uint32_t cr2 = regs().CR2 &
                       ~(UsartBits::cr2_txinv | UsartBits::cr2_rxinv | UsartBits::cr2_datainv);
        if (tx) { cr2 |= UsartBits::cr2_txinv; }
        if (rx) { cr2 |= UsartBits::cr2_rxinv; }
        if (data) { cr2 |= UsartBits::cr2_datainv; }
        regs().CR2 = cr2;
        return true;
    }

    static bool msb_first(bool on) {
        if (enabled()) {
            return false;
        }
        regs().CR2 = on ? (regs().CR2 | UsartBits::cr2_msbfirst)
                        : (regs().CR2 & ~UsartBits::cr2_msbfirst);
        return true;
    }

    static bool half_duplex(bool on) {
        if (enabled()) {
            return false;
        }
        regs().CR3 = on ? (regs().CR3 | UsartBits::cr3_hdsel)
                        : (regs().CR3 & ~UsartBits::cr3_hdsel);
        return true;
    }
    static bool half_duplex() { return (regs().CR3 & UsartBits::cr3_hdsel) != 0u; }

    /// 34.4.6: the LPUART's receiver samples once per bit by
    /// construction - there is no three-sample majority and so no
    /// ONEBIT bit and no noise flag to lose. The verb exists so the
    /// shared task compiles; it accepts only the truth.
    static bool one_bit_sampling(bool on) { return !on; }

    static bool overrun_disable(bool on) {
        if (enabled()) {
            return false;
        }
        regs().CR3 = on ? (regs().CR3 | UsartBits::cr3_ovrdis)
                        : (regs().CR3 & ~UsartBits::cr3_ovrdis);
        return true;
    }

    static bool driver_enable(const DriverEnableConfig& c) {
        if (enabled() || !driver_enable_valid(c)) {
            return false;
        }
        regs().CR1 = (regs().CR1 & ~(UsartBits::cr1_deat | UsartBits::cr1_dedt)) |
                     (static_cast<uint32_t>(c.assertion) << UsartBits::cr1_deat_pos) |
                     (static_cast<uint32_t>(c.deassertion) << UsartBits::cr1_dedt_pos);
        uint32_t cr3 = regs().CR3 | UsartBits::cr3_dem;
        cr3 = c.active_low ? (cr3 | UsartBits::cr3_dep) : (cr3 & ~UsartBits::cr3_dep);
        regs().CR3 = cr3;
        return true;
    }
    static bool driver_enable_off() {
        if (enabled()) {
            return false;
        }
        regs().CR3 = regs().CR3 & ~UsartBits::cr3_dem;
        return true;
    }

    static bool flow_control(bool rts, bool cts) {
        if (enabled()) {
            return false;
        }
        uint32_t cr3 = regs().CR3 & ~(UsartBits::cr3_rtse | UsartBits::cr3_ctse);
        if (rts) { cr3 |= UsartBits::cr3_rtse; }
        if (cts) { cr3 |= UsartBits::cr3_ctse; }
        regs().CR3 = cr3;
        return true;
    }

    static bool mute_mode(const MuteConfig& c) {
        if (enabled()) {
            return false;
        }
        uint32_t cr1 = regs().CR1 | UsartBits::cr1_mme;
        cr1 = c.wake == MuteWake::address_mark ? (cr1 | UsartBits::cr1_wake)
                                               : (cr1 & ~UsartBits::cr1_wake);
        regs().CR1 = cr1;
        uint32_t cr2 = regs().CR2 & ~(UsartBits::cr2_add | UsartBits::cr2_addm7);
        if (c.address_7bit) {
            cr2 |= UsartBits::cr2_addm7;
        }
        regs().CR2 = cr2 | (static_cast<uint32_t>(c.address) << UsartBits::cr2_add_pos);
        return true;
    }
    static bool mute_mode_off() {
        if (enabled()) {
            return false;
        }
        regs().CR1 = regs().CR1 & ~UsartBits::cr1_mme;
        return true;
    }
    static bool muted() { return (regs().ISR & UsartFlag::rwu) != 0u; }

    static bool character_match(uint8_t ch) {
        if (enabled()) {
            return false;
        }
        regs().CR2 = (regs().CR2 & ~UsartBits::cr2_add) |
                     (static_cast<uint32_t>(ch) << UsartBits::cr2_add_pos);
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
            regs().CR1 = regs().CR1 & ~UsartBits::cr1_uesm;
            regs().CR3 = regs().CR3 & ~(UsartBits::cr3_wus | UsartBits::cr3_wufie);
            return true;
        }
        regs().CR1 = regs().CR1 | UsartBits::cr1_uesm;
        regs().CR3 = (regs().CR3 & ~UsartBits::cr3_wus) | UsartBits::cr3_wufie |
                     (static_cast<uint32_t>(s) << UsartBits::cr3_wus_pos);
        return true;
    }
    static bool wake_line(bool on) { return C::Wake::interrupt(exti_line, on); }
    static bool wake_line() { return C::Wake::interrupt(exti_line); }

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
        regs().CR3 = on ? (regs().CR3 | UsartBits::cr3_dmat) : (regs().CR3 & ~UsartBits::cr3_dmat);
    }
    static void dma_receive(bool on) {
        typename C::Guard guard;
        regs().CR3 = on ? (regs().CR3 | UsartBits::cr3_dmar) : (regs().CR3 & ~UsartBits::cr3_dmar);
    }
    /// DMAR dropped and raised again (Usart::rx_request_restart()): the
    /// receive engine's kick. The wedge it cures was measured on a USART;
    /// the LPUART's receive FIFO and its request take the kick by reading
    /// (docs/stm32g0/lpuart.md).
    static void rx_request_restart() {
        typename C::Guard guard;
        const uint32_t cr3 = regs().CR3;
        regs().CR3 = cr3 & ~UsartBits::cr3_dmar;
        regs().CR3 = cr3;
    }

    /// The request lines this instance publishes on the family's DMA
    /// (on the STM32G0 LPUART1's rows of RM0444 table 55 are the ones the
    /// table calls `LPUART_RX` and `LPUART_TX` without an index, far from
    /// the USARTs' block - the family's traits carry the numbers).
    static constexpr typename C::DmaRequest dma_rx_request() {
        return C::template dma_rx_request<StUsartKind::lpuart, n>();
    }
    static constexpr typename C::DmaRequest dma_tx_request() {
        return C::template dma_tx_request<StUsartKind::lpuart, n>();
    }

    static void rxne_interrupt(bool on) {
        typename C::Guard guard;
        regs().CR1 = on ? (regs().CR1 | UsartBits::cr1_rxneie_rxfneie)
                        : (regs().CR1 & ~UsartBits::cr1_rxneie_rxfneie);
    }
    static void txe_interrupt(bool on) {
        typename C::Guard guard;
        regs().CR1 = on ? (regs().CR1 | UsartBits::cr1_txeie_txfnfie)
                        : (regs().CR1 & ~UsartBits::cr1_txeie_txfnfie);
    }
    static bool txe_interrupt() { return (regs().CR1 & UsartBits::cr1_txeie_txfnfie) != 0u; }

    static void interrupts(uint32_t cr1_mask, bool on) {
        typename C::Guard guard;
        regs().CR1 = on ? (regs().CR1 | cr1_mask) : (regs().CR1 & ~cr1_mask);
    }
    static uint32_t interrupts() { return regs().CR1; }

    static void error_interrupt(bool on) {
        typename C::Guard guard;
        regs().CR3 = on ? (regs().CR3 | UsartBits::cr3_eie) : (regs().CR3 & ~UsartBits::cr3_eie);
    }
    static void cts_interrupt(bool on) {
        typename C::Guard guard;
        regs().CR3 = on ? (regs().CR3 | UsartBits::cr3_ctsie) : (regs().CR3 & ~UsartBits::cr3_ctsie);
    }
    static void rx_threshold_interrupt(bool on) {
        typename C::Guard guard;
        regs().CR3 = on ? (regs().CR3 | UsartBits::cr3_rxftie) : (regs().CR3 & ~UsartBits::cr3_rxftie);
    }
    /// EIE and RXFTIE in one store: the receive engine's watch, as on the USART.
    static void rx_watch_interrupts(bool on) {
        typename C::Guard guard;
        constexpr uint32_t watch = UsartBits::cr3_eie | UsartBits::cr3_rxftie;
        regs().CR3 = on ? (regs().CR3 | watch) : (regs().CR3 & ~watch);
    }
    static void tx_threshold_interrupt(bool on) {
        typename C::Guard guard;
        regs().CR3 = on ? (regs().CR3 | UsartBits::cr3_txftie) : (regs().CR3 & ~UsartBits::cr3_txftie);
    }

    static void reset() { C::template reset<StUsartKind::lpuart, n>(); }

private:
    template <StUsartHeaderFact f>
    [[gnu::always_inline]] static bool header() {
        return C::template header_has<StUsartKind::lpuart, n, f>();
    }
};

} // namespace brio
