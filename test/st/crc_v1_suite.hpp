/*
 * crc_v1_suite.hpp
 *
 * The test suite of ST's CRC calculation unit, version 1
 * (brio/st/crc_v1.hpp): one set of letters for every chip that carries the
 * unit, and for its model on a PC. It judges the driver against the unit's
 * description, the manual's (RM0390 chapter 4) and the registers'
 * (brio/st/regs/crc_v1.hpp), and it needs no wire.
 *
 * THE JUDGES are the published check value of CRC-32/MPEG-2 and util/crc.hpp's
 * software CRC-32, which computes the same function; the latter is held to
 * the former here.
 *
 * THE DESK is what every suite asks (test/st/suite_tools.hpp) and `Chip`, the
 * chip's table of the unit (CrcV1Chip), and `bench`, a TestBench or anything
 * with its verdicts' verbs.
 */

#pragma once

#include <stddef.h>
#include <stdint.h>

#include <array>

#include "st/crc_v1.hpp"
#include "util/crc.hpp"
#include "util/print.hpp"

#include "suite_tools.hpp"

namespace brio {

template <typename Desk>
class CrcV1Suite : SuiteTools<Desk> {
    using Tools = SuiteTools<Desk>;
    using Tools::say;
    using Tools::word;

    using Regs = CrcV1Regs;
    using Unit = CrcV1<typename Desk::Chip>;
    /// Whether the chip has a reset line for the unit: without one only a
    /// reset of the system clears CRC_IDR.
    static constexpr bool line = requires { Unit::reset_block(); };

public:
    CrcV1Suite() = delete;

    static void letters() {
        auto& b = Desk::bench;
        b.letter('a', line ? "the registers against their description, the gate, the two resets"
                           : "the registers against their description, the gate, the reset", registers);
        b.letter('b', "checksums against the software CRC-32, whole and in pieces", checksums);
        b.letter('c', "what a word costs the core", costs);
    }

private:
    static constexpr size_t most = 256;
    static inline std::array<uint32_t, most> data{};
    static void fill() {
        for (size_t i = 0; i < most; ++i) {
            data[i] = word(static_cast<uint32_t>(i));
        }
    }
    static bool at_reset() {
        auto& r = Unit::regs();
        return r.DR == Regs::Dr::reg.reset && r.IDR == Regs::Idr::reg.reset && r.CR == Regs::Cr::reg.reset;
    }

    // ---- a - the registers -----------------------------------------------------------

    static void registers() {
        auto& b = Desk::bench;
        Unit::clock(false);
        b.verdict("the clock gate closes", !Unit::clock());
        Unit::init();
        b.verdict("init() opens it, and the calculator is at its initial value",
                  Unit::clock() && Unit::value() == 0xFFFF'FFFFu);
        if constexpr (line) {
            Unit::reset_block();
            b.verdict("the reset line leaves every register at the description's reset value", at_reset());
        } else {
            b.verdict("CRC_CR reads the description's reset value", Unit::regs().CR == Regs::Cr::reg.reset);
        }

        // CR.RESET over a running value: how many reads it takes to show, and
        // that a word fed right after reset() is not lost.
        Unit::feed(word(1));
        const uint8_t spins = Unit::reset();
        b.verdict("reset() returns with the initial value in place, inside its bound",
                  spins < Unit::reset_spins && Unit::value() == 0xFFFF'FFFFu);
        say("the reset landed after ", spins, " extra reads of CRC_DR");
        Unit::feed(word(2));
        (void)Unit::reset();
        Unit::feed(word(3));
        b.verdict("a word fed right after it counts", Unit::value() == crc32_ethernet_word(crc32_ethernet_init, word(3)));

        bool keeps = true;
        for (const uint8_t v : {uint8_t{0x5A}, uint8_t{0xA5}}) {
            Unit::idr(v);
            keeps = keeps && Unit::idr() == v;
            (void)Unit::reset();
            keeps = keeps && Unit::idr() == v;
        }
        b.verdict("CRC_IDR keeps a byte, and CR.RESET leaves it (4.4.2)", keeps);
        if constexpr (line) {
            Unit::feed(word(4));
            Unit::reset_block();
            b.verdict("the reset line clears it, and the running value", at_reset());
        }

        Unit::feed(word(4));
        Unit::idr(0x3C);
        Unit::init();
        b.verdict("init() resets a calculator already in use, and leaves CRC_IDR",
                  Unit::value() == 0xFFFF'FFFFu && Unit::idr() == 0x3Cu);
        b.verdict("a copy engine is pointed at CRC_DR", Unit::data_address() == &Unit::regs().DR);

        // The gate closed in the middle of a checksum, nothing touched through
        // it: the unit stands still and goes on from there.
        Unit::feed(word(5));
        Unit::clock(false);
        Unit::clock(true);
        Unit::feed(word(6));
        b.verdict("a gate closed and opened again keeps the calculation",
                  Unit::value() == crc32_ethernet_word(crc32_ethernet_word(crc32_ethernet_init, word(5)), word(6)));
    }

    // ---- b - the checksums -------------------------------------------------------------

    static void checksums() {
        auto& b = Desk::bench;
        Unit::init();
        fill();
        // The catalogue's check value is over nine bytes, which this unit cannot
        // take; it pins the software judge.
        static constexpr std::array<uint8_t, 9> check{'1', '2', '3', '4', '5', '6', '7', '8', '9'};
        b.verdict("the judge gives the catalogue's CRC-32/MPEG-2 of \"123456789\"",
                  crc32_ethernet_bytes(check.data(), 9) == 0x0376'E6E7u);
        (void)Unit::reset();
        Unit::feed_bytes('1', '2', '3', '4');
        Unit::feed(word_be('5', '6', '7', '8'));
        b.verdict("the first eight of them, packed most significant first",
                  Unit::value() == crc32_ethernet_bytes(check.data(), 8));

        b.verdict("an empty message is the initial value", Unit::compute(data.data(), 0) == 0xFFFF'FFFFu);
        bool lengths = true;
        for (size_t n = 1; n <= 17u; ++n) {
            lengths = lengths && Unit::compute(data.data(), n) == crc32_ethernet(data.data(), n);
        }
        b.verdict("1 to 17 words, each after the last", lengths);
        const uint32_t whole = Unit::compute(data.data(), most);
        b.verdict("256 words", whole == crc32_ethernet(data.data(), most));

        (void)Unit::reset();
        bool running = true;
        size_t done = 0;
        for (const size_t n : {size_t{1}, size_t{100}, size_t{0}, size_t{55}, most - 156u}) {
            Unit::feed(data.data() + done, n);
            done += n;
            running = running && Unit::value() == crc32_ethernet(data.data(), done);
        }
        b.verdict("the same in five pieces, the running value read after each", running && Unit::value() == whole);
    }

    // ---- c - the cost --------------------------------------------------------------------

    static void costs() {
        auto& b = Desk::bench;
        Unit::init();
        fill();
        const uint32_t t0 = Desk::cycles();
        const uint32_t sum = Unit::compute(data.data(), most);
        const uint32_t took = Desk::cycles() - t0;
        b.verdict("the sum timed is the sum", sum == crc32_ethernet(data.data(), most));
        say("256 words in ", took, " cycles of the desk's counter, the reset included; the unit's own are four of HCLK "
            "a word (4.2)");
    }
};

} // namespace brio
