// A recording as the text of a VCD file (IEEE 1364's value change dump),
// for the PC: the programs that show waves and decode a UART, an SPI or an
// I2C read it, and nothing here does their work.
//
//     partner::VcdLines v{samples, sys_hz};
//     while (v.next(line)) { ... }              // one line at a time, no end of line in it

#pragma once

#include <stdint.h>

#include <string_view>

#include "command.hpp"
#include "recorder.hpp"

namespace partner {

/// The ten nets by name, one time unit a picosecond, a line at a time.
/// `sys_hz` is the clk_sys that sampled; the samples' memory must stand still
/// until the last line.
class VcdLines {
public:
    constexpr VcdLines() = default;
    constexpr VcdLines(const Samples& s, uint32_t sys_hz) : samples_(s), sys_hz_(sys_hz) {}

    /// The next line into `line`; false after the last.
    constexpr bool next(Answer& line) {
        line.clear();
        if (head_ < head_lines) {
            const uint8_t n = static_cast<uint8_t>(head_++ - 2u);
            if (n < net_count) {
                line.put("$var wire 1 ").put(letter(n)).put(" ").put(name_of(static_cast<Net>(n))).put(" $end");
            } else {
                line.put(head_ == 1u               ? "$timescale 1ps $end"
                         : head_ == 2u             ? "$scope module harness $end"
                         : head_ == head_lines     ? "$enddefinitions $end"
                                                   : "$upscope $end");
            }
            return true;
        }
        if (changed_ == 0u) {
            for (; at_ < samples_.size(); ++at_) {
                const uint16_t now = samples_.at(at_);
                if (at_ == 0u || now != last_) {
                    changed_ = at_ == 0u ? all : static_cast<uint16_t>(now ^ last_);
                    last_ = now;
                    line.put("#").put(picoseconds(at_, samples_.every, sys_hz_));
                    ++at_;
                    return true;
                }
            }
            return false;
        }
        const uint8_t n = static_cast<uint8_t>(__builtin_ctz(changed_));
        changed_ = static_cast<uint16_t>(changed_ & (changed_ - 1u));
        line.put(((last_ >> n) & 1u) != 0u ? "1" : "0").put(letter(n));
        return true;
    }

    /// The time of sample `i`. A legal recording lasts past 2^64 / 10^12
    /// cycles, 0.12 s at 150 MHz, so the product is taken in three parts:
    /// seconds, their microseconds, and the picoseconds of the rest.
    static constexpr uint64_t picoseconds(uint32_t i, uint32_t every, uint32_t sys_hz) {
        const uint64_t cycles = static_cast<uint64_t>(i) * every;
        const uint64_t micro = cycles % sys_hz * 1'000'000u;
        return cycles / sys_hz * 1'000'000'000'000u + micro / sys_hz * 1'000'000u + micro % sys_hz * 1'000'000u / sys_hz;
    }

private:
    static constexpr uint16_t all = (1u << net_count) - 1u;
    static constexpr uint8_t head_lines = 2u + net_count + 2u;
    static constexpr std::string_view letter(uint8_t n) { return first(beyond("abcdefghij", n), 1); }

    Samples samples_{};
    uint32_t sys_hz_ = 1;
    uint32_t at_ = 0;
    uint16_t last_ = 0;
    uint16_t changed_ = 0;         ///< nets whose new level is still to say
    uint8_t head_ = 0;
};

} // namespace partner
