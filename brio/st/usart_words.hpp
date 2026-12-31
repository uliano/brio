/*
 * usart_words.hpp
 *
 * The words that mean one thing in every version of ST's USART: the parity,
 * the stop bits' codes, how a muted receiver wakes, a LIN break's detection,
 * and the divisor with sixteen samples a bit. They are stated here once so
 * that two versions' drivers (brio/st/usart_v2.hpp, brio/st/usart_v4.hpp)
 * can stand in one program, as they do in the tests on a PC. What a version
 * spells in its own way - whether a word length counts the parity bit, the
 * divisor with eight samples a bit, its flags - is that version's.
 *
 * Types, constants and arithmetic alone: nothing here touches a register.
 */

#pragma once

#include <stdint.h>

#include <optional>

namespace brio {

enum class UartParity : uint8_t { none, even, odd };

/// CR2.STOP, all four codes. The half and the one-and-a-half belong to the
/// smartcard mode (RM0390 25.4.2, RM0444 33.5.17).
enum class UartStop : uint8_t { one = 0, half = 1, two = 2, one_and_half = 3 };

/// CR1.WAKE (RM0390 25.4.6, RM0444 33.5.10): how a muted receiver comes back:
/// at an idle frame, or at a character whose most significant bit marks it as
/// an address and which carries this node's.
enum class MuteWake : uint8_t { idle_line = 0, address_mark = 1 };

/// LIN mode (RM0390 25.4.8, RM0444 33.5.13): how long a break has to be to be
/// detected, and whether it interrupts.
struct LinConfig {
    bool break_11bit = false;   ///< LBDL: 11-bit detection instead of 10
    bool break_interrupt = false;
};

/// BRR for `baud` at the clock `hz` the generator divides, with OVER8 = 0:
/// hz / baud, which is USARTDIV in sixteenths where a version's register has
/// a mantissa and a fraction (RM0390 25.4.4) and USARTDIV itself where it has
/// one field (RM0444 33.5.7). Rounded to nearest; nothing when the rate is out
/// of reach: below 16, or past the register's sixteen bits.
constexpr std::optional<uint16_t> usart_brr(uint32_t hz, uint32_t baud) {
    if (hz == 0u || baud == 0u) {
        return std::nullopt;
    }
    const uint32_t div = (hz + baud / 2u) / baud;
    if (div < 16u || div > 0xFFFFu) {
        return std::nullopt;
    }
    return static_cast<uint16_t>(div);
}

/// What the generator really produces for that BRR value.
constexpr uint32_t usart_actual_baud(uint32_t hz, uint16_t brr) {
    return brr == 0u ? 0u : hz / brr;
}

/// The lowest clock that still reaches `baud`: sixteen of its periods a bit.
constexpr uint32_t usart_min_hz(uint32_t baud) { return baud * 16u; }
/// Half of it, which is what OVER8 buys.
constexpr uint32_t usart_min_hz_over8(uint32_t baud) { return baud * 8u; }

} // namespace brio
