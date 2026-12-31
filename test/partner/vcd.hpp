// A recording as the text of a VCD file (IEEE 1364's value change dump),
// for the PC: the programs that show waves and decode a UART, an SPI or an
// I2C read it, and nothing here does their work.

#pragma once

#include <stdint.h>

#include <string>

#include "recorder.hpp"

namespace partner {

/// The ten nets by name, one time unit a picosecond. `sys_hz` is the clk_sys
/// that sampled.
inline std::string vcd(const Samples& s, uint32_t sys_hz) {
    std::string t = "$timescale 1ps $end\n$scope module harness $end\n";
    for (uint8_t n = 0; n < net_count; ++n) {
        t += "$var wire 1 " + std::string(1, static_cast<char>('a' + n)) + " " + name_of(static_cast<Net>(n)) + " $end\n";
    }
    t += "$upscope $end\n$enddefinitions $end\n";
    // A legal recording lasts past 2^64 / 10^12 cycles, 0.12 s at 150 MHz, so the
    // product takes 128 bits; the quotient is back in 64.
    const auto picoseconds = [&](uint32_t i) {
        return static_cast<uint64_t>(static_cast<unsigned __int128>(uint64_t{i} * s.every) * 1'000'000'000'000u / sys_hz);
    };
    uint16_t last = 0;
    for (uint32_t i = 0; i < s.size(); ++i) {
        const uint16_t now = s.at(i);
        if (i != 0u && now == last) {
            continue;
        }
        t += "#" + std::to_string(picoseconds(i)) + "\n";
        for (uint8_t n = 0; n < net_count; ++n) {
            if (i == 0u || (((now ^ last) >> n) & 1u) != 0u) {
                t += ((now >> n) & 1u) != 0u ? '1' : '0';
                t += static_cast<char>('a' + n);
                t += '\n';
            }
        }
        last = now;
    }
    return t;
}

} // namespace partner
