/*
 * crc_v3_suite.hpp
 *
 * The test suite of ST's CRC calculation unit, version 3
 * (brio/st/crc_v3.hpp): one set of letters for every chip that carries the
 * unit, and for its model on a PC. It judges the driver against the unit's
 * description, the manual's (RM0481 chapter 19, RM0444 chapter 14, RM0440
 * chapter 16) and the registers' (brio/st/regs/crc_v3.hpp), and it needs no
 * wire. The section numbers are RM0481's.
 *
 * THE JUDGES are three, and none is the driver: the check values of the
 * published catalogue of CRC algorithms over the nine characters
 * "123456789"; the manual's own examples of the reversals; and a remainder
 * computed here in software, bit by bit, for every setting no catalogue
 * lists. util/crc.hpp's two checksums are held against the same numbers.
 *
 * THE DESK is what every suite asks (test/st/suite_tools.hpp) and two things
 * more:
 *
 *     struct Desk {
 *         using Chip = ...;                  // the chip's table of the unit (CrcV3Chip)
 *         static inline ... bench;           // a TestBench, or anything with its verdicts' verbs
 *         // where a DMA channel is at hand, move `bytes` from `from` into `to`, an
 *         // address that does not advance, by beats of 1, 2 or 4 bytes, wait for the
 *         // end with a bound, and say whether it came:
 *         static bool feed_by_dma(volatile void* to, const void* from, uint32_t bytes, uint8_t beat);
 *     };
 *
 * A desk without feed_by_dma() skips the letter that needs it, and a part
 * without the swaps (19.3) skips theirs.
 */

#pragma once

#include <stddef.h>
#include <stdint.h>

#include <array>
#include <concepts>
#include <span>

#include "st/crc_v3.hpp"
#include "util/crc.hpp"
#include "util/print.hpp"

#include "suite_tools.hpp"

namespace brio {

template <typename Desk>
class CrcV3Suite : SuiteTools<Desk> {
    using Tools = SuiteTools<Desk>;
    using Tools::say;
    using Tools::word;

    using C = typename Desk::Chip;
    using Regs = CrcV3Regs;
    using Cr = Regs::Cr;
    using Unit = CrcV3<C>;

    static constexpr bool has_dma = requires(volatile void* to, const void* from) {
        { Desk::feed_by_dma(to, from, uint32_t{4}, uint8_t{4}) } -> std::same_as<bool>;
    };

public:
    CrcV3Suite() = delete;

    static void letters() {
        auto& b = Desk::bench;
        b.letter('a', "the registers against their description, the gate, release()", registers);
        b.letter('b', "the catalogue's check values and the manual's reversals", catalogue);
        b.letter('c', "every size, reversal and width of access against the definition", matrix);
        b.letter('d', "byte streams: every alignment and length, in one piece and in several", streams);
        b.letter('e', "what is refused, and that a refusal writes nothing", refusals);
        b.letter('f', "a calculation abandoned: configure(), restart(), reset()", abandoned);
        b.letter('g', "fed by a DMA channel, in words, half-words and bytes", dma);
        b.letter('h', "the half-word and byte swaps", swaps);
        b.letter('i', "what a byte costs the core", costs);
    }

private:
    // =============================================================================
    // The instruments
    // =============================================================================

    static constexpr std::array<uint8_t, 9> check{'1', '2', '3', '4', '5', '6', '7', '8', '9'};

    /// One polynomial a size, none of them a palindrome, and an initial value
    /// that is not all ones where the size is narrow: a byte processed in the
    /// wrong order, or a load of the wrong register, moves the sum.
    static constexpr std::array<CrcConfig, 4> sizes{
        CrcConfig{.polynomial = 0x04C1'1DB7u, .size = CrcWidth::w32, .init = 0xC3A5'0F17u},
        CrcConfig{.polynomial = 0x8005u, .size = CrcWidth::w16, .init = 0x1D0Fu},
        CrcConfig{.polynomial = 0x31u, .size = CrcWidth::w8, .init = 0xA6u},
        CrcConfig{.polynomial = 0x09u, .size = CrcWidth::w7, .init = 0x5Au},
    };
    static constexpr std::array<CrcReverse, 4> reversals{CrcReverse::none, CrcReverse::byte, CrcReverse::halfword,
                                                         CrcReverse::word};

    static constexpr size_t most = 1027;   ///< not a whole number of words
    alignas(4) static inline std::array<uint8_t, most + 5u> data{};
    static const uint32_t* words() { return reinterpret_cast<const uint32_t*>(data.data()); }

    static void fill() {
        for (size_t i = 0; i < data.size(); ++i) {
            data[i] = static_cast<uint8_t>(word(static_cast<uint32_t>(i)) >> 24);
        }
    }

    /// The definition, one bit of the message at a time: the remainder of the
    /// message so far, times X, plus the bit, modulo the polynomial.
    struct Remainder {
        uint32_t value;
        uint32_t polynomial;
        uint8_t bits;

        explicit Remainder(const CrcConfig& c)
            : value(c.init & crc_width_mask(c.size)), polynomial(c.polynomial), bits(crc_width_bits(c.size)) {}

        void bit(bool one) {
            const bool out = ((value >> (bits - 1u)) & 1u) != 0u;
            value = (bits == 32u ? value << 1 : (value << 1) & ((1u << bits) - 1u));
            if (out != one) {
                value ^= polynomial;
            }
        }
        /// A datum of `width` bits, whose bits enter in the order the reversal
        /// gives them (19.4.3): the most significant first, or the least within
        /// each group of 8, 16 or 32.
        void datum(uint32_t v, uint8_t width, CrcReverse how) {
            const uint8_t group = how == CrcReverse::none ? uint8_t{1}
                                                          : static_cast<uint8_t>(4u << static_cast<uint8_t>(how));
            for (uint8_t i = 0; i < width; ++i) {
                const uint8_t at = static_cast<uint8_t>(width - 1u - i);   // from the top
                const uint8_t base = static_cast<uint8_t>(at / group * group);
                bit(((v >> (base + (group - 1u - at % group))) & 1u) != 0u);
            }
        }
        uint32_t result(bool reversed) const {
            if (!reversed) {
                return value;
            }
            uint32_t r = 0;
            for (uint8_t i = 0; i < bits; ++i) {
                r |= ((value >> i) & 1u) << (bits - 1u - i);
            }
            return r;
        }
    };

    static uint32_t soft_bytes(const uint8_t* p, size_t n, const CrcConfig& c) {
        Remainder r{c};
        for (size_t i = 0; i < n; ++i) {
            r.datum(p[i], 8, c.reverse_in);
        }
        return r.result(c.reverse_out);
    }
    static uint32_t unit_bytes(const uint8_t* p, size_t n, const CrcConfig& c) {
        if (!Unit::configure(c) || !Unit::feed(std::span<const uint8_t>(p, n))) {
            return ~soft_bytes(p, n, c);   // no answer is a wrong answer
        }
        return Unit::value_masked();
    }

    static bool at_reset() {
        auto& r = Unit::regs();
        return r.DR == Regs::Dr::reg.reset && r.IDR == Regs::Idr::reg.reset && r.CR == Regs::Cr::reg.reset &&
               r.INIT == Regs::Init::reg.reset && r.POL == Regs::Pol::reg.reset;
    }
    /// The whole configuration as the unit holds it, by the driver's reads.
    static bool holds(const CrcConfig& c) {
        return Unit::polynomial() == c.polynomial && Unit::initial() == c.init && Unit::width() == c.size &&
               Unit::reverse_in() == c.reverse_in && Unit::reverse_out() == c.reverse_out &&
               Unit::control() == crc_cr_bits(c);
    }

    // =============================================================================
    // a - the registers
    // =============================================================================

    static void registers() {
        auto& b = Desk::bench;
        Unit::release();
        b.verdict("release() leaves the clock gate closed", !Unit::bus_clock());
        Unit::init();
        b.verdict("init() opens it", Unit::bus_clock());
        b.verdict("every register holds the description's reset value", at_reset());

        // Storage, both ways: every bit of the three registers that are nothing
        // else. POL and INIT are put back before anything is fed.
        auto& r = Unit::regs();
        bool stores = true;
        for (const uint32_t pattern : {0xA5C3'3C5Au, 0x5A3C'C3A5u}) {
            r.POL = pattern;
            r.INIT = pattern;
            Unit::scratch(pattern);
            stores = stores && r.POL == pattern && r.INIT == pattern && Unit::scratch() == pattern;
        }
        b.verdict("POL, INIT and IDR keep 32 bits each", stores);
        r.INIT = 0x1234'5678u;
        b.verdict("a write of CRC_INIT loads CRC_DR (19.4.3)", Unit::value() == 0x1234'5678u);

        const CrcConfig every{.polynomial = 0x8005u,
                              .size = CrcWidth::w16,
                              .init = 0x1D0Fu,
                              .reverse_in = CrcReverse::halfword,
                              .reverse_out = true};
        b.verdict("configure() leaves the whole configuration in the registers", Unit::configure(every) && holds(every));
        b.verdict("and the data register at the initial value, reversed as every result is",
                  Unit::value_masked() == Remainder{every}.result(true));
        b.verdict("the scratch register outlives it (19.5.2)", Unit::scratch() == 0x5A3C'C3A5u);

        // The gate closed in the middle of a calculation, and nothing touched
        // through it: the unit stands still and goes on from there.
        (void)Unit::configure(crc32_mpeg2_config);
        Unit::feed(word(1));
        Unit::bus_clock(false);
        const bool shut = !Unit::bus_clock();
        Unit::bus_clock(true);
        Unit::feed(word(2));
        b.verdict("a gate closed and opened again keeps the calculation",
                  shut && Unit::value() == crc32_ethernet_word(crc32_ethernet_word(crc32_ethernet_init, word(1)), word(2)));

        (void)Unit::configure(every);
        Unit::release();
        b.verdict("release() closes an open gate", !Unit::bus_clock());
        Unit::bus_clock(true);
        b.verdict("release() resets the unit, the scratch register with it", at_reset());
        b.verdict("and the driver with it: bytes are admitted, 32 bits read",
                  Unit::narrowest_access() == 1u && Unit::value_masked() == 0xFFFF'FFFFu);
        (void)Unit::configure(every);
        Unit::init();
        b.verdict("init() resets a unit already in use", at_reset() && Unit::narrowest_access() == 1u);
    }

    // =============================================================================
    // b - the published values
    // =============================================================================

    static void catalogue() {
        auto& b = Desk::bench;
        Unit::init();
        struct Standard {
            const char* name;
            CrcConfig config;
            uint32_t finish;   ///< the final XOR, which the unit has no register for
            uint32_t check;
        };
        static constexpr std::array<Standard, 11> standards{{
            {"CRC-32/MPEG-2, the preset", crc32_mpeg2_config, 0, 0x0376'E6E7u},
            {"CRC-32/ISO-HDLC, the preset", crc32_ieee_config, 0xFFFF'FFFFu, 0xCBF4'3926u},
            {"CRC-16/CCITT-FALSE, the preset", crc_ccitt_false_config, 0, 0x29B1u},
            {"CRC-8/SMBUS, the preset", crc8_smbus_config, 0, 0xF4u},
            {"CRC-7/MMC, the preset", crc7_mmc_config, 0, 0x75u},
            {"CRC-32C",
             {.polynomial = 0x1EDC'6F41u, .reverse_in = CrcReverse::byte, .reverse_out = true},
             0xFFFF'FFFFu,
             0xE306'9283u},
            {"CRC-32/BZIP2", {}, 0xFFFF'FFFFu, 0xFC89'1918u},
            {"CRC-16/ARC",
             {.polynomial = 0x8005u,
              .size = CrcWidth::w16,
              .init = 0,
              .reverse_in = CrcReverse::byte,
              .reverse_out = true},
             0,
             0xBB3Du},
            {"CRC-16/MODBUS",
             {.polynomial = 0x8005u,
              .size = CrcWidth::w16,
              .init = 0xFFFFu,
              .reverse_in = CrcReverse::byte,
              .reverse_out = true},
             0,
             0x4B37u},
            {"CRC-16/XMODEM", {.polynomial = 0x1021u, .size = CrcWidth::w16, .init = 0}, 0, 0x31C3u},
            {"CRC-8/MAXIM-DOW",
             {.polynomial = 0x31u,
              .size = CrcWidth::w8,
              .init = 0,
              .reverse_in = CrcReverse::byte,
              .reverse_out = true},
             0,
             0xA1u},
        }};
        for (const Standard& s : standards) {
            b.verdict("the check value of ", s.name, (unit_bytes(check.data(), check.size(), s.config) ^ s.finish) == s.check);
        }
        (void)Unit::template configure<crc32_ieee_config>();
        (void)Unit::feed(std::span<const uint8_t>(check));
        b.verdict("crc32_ieee_finish() is the final XOR of the reflected CRC-32",
                  crc32_ieee_finish(Unit::value()) == 0xCBF4'3926u);
        b.verdict("util/crc.hpp's crc16() and crc32_ethernet_bytes() give the same two numbers",
                  crc16(check.data(), 9) == 0x29B1u && crc32_ethernet_bytes(check.data(), 9) == 0x0376'E6E7u);

        // 19.4.3's examples. A word fed under a reversal is the reversed word fed
        // under none.
        struct Turn {
            const char* name;
            CrcReverse how;
            uint32_t turned;
        };
        static constexpr std::array<Turn, 3> turns{{{"byte", CrcReverse::byte, 0x58D4'3CB2u},
                                                    {"half-word", CrcReverse::halfword, 0xD458'B23Cu},
                                                    {"word", CrcReverse::word, 0xB23C'D458u}}};
        for (const Turn& t : turns) {
            (void)Unit::configure(CrcConfig{.reverse_in = t.how});
            Unit::feed(0x1A2B'3C4Du);
            const uint32_t with = Unit::value();
            (void)Unit::configure(CrcConfig{});
            Unit::feed(t.turned);
            b.verdict("0x1A2B3C4D reversed as the manual's example, by ", t.name, with == Unit::value());
        }
        (void)Unit::configure(CrcConfig{.init = 0x1122'3344u, .reverse_out = true});
        b.verdict("0x11223344 read out as 0x22CC4488", Unit::value() == 0x22CC'4488u);
    }

    // =============================================================================
    // c - every setting
    // =============================================================================

    static void matrix() {
        auto& b = Desk::bench;
        Unit::init();
        fill();
        constexpr uint32_t some = 64;   // words, and as many bytes and half-words
        for (const CrcConfig& base : sizes) {
            bool by_word = true;
            bool by_run = true;
            bool by_half = true;
            bool by_byte = true;
            bool full = true;
            for (const CrcReverse in : reversals) {
                for (const bool out : {false, true}) {
                    CrcConfig c = base;
                    c.reverse_in = in;
                    c.reverse_out = out;

                    Remainder soft{c};
                    (void)Unit::configure(c);
                    for (uint32_t i = 0; i < some; ++i) {
                        Unit::feed(words()[i]);
                        soft.datum(words()[i], 32, in);
                    }
                    by_word = by_word && Unit::value_masked() == soft.result(out);
                    full = full && Unit::value_masked_now() == soft.result(out);

                    // The run of words, in every length its loop is unrolled by.
                    for (uint32_t n = 0; n < 10u; ++n) {
                        Remainder part{c};
                        for (uint32_t i = 0; i < n; ++i) {
                            part.datum(words()[i], 32, in);
                        }
                        Unit::restart();
                        Unit::feed(std::span<const uint32_t>(words(), n));
                        by_run = by_run && Unit::value_masked() == part.result(out);
                    }

                    if (in != CrcReverse::word) {
                        Remainder half{c};
                        Unit::restart();
                        for (uint32_t i = 0; i < some; ++i) {
                            const uint16_t v = static_cast<uint16_t>(word(i));
                            by_half = Unit::feed16(v) && by_half;
                            half.datum(v, 16, in);
                        }
                        by_half = by_half && Unit::value_masked() == half.result(out);
                    }
                    if (in == CrcReverse::none || in == CrcReverse::byte) {
                        Remainder byte{c};
                        Unit::restart();
                        for (uint32_t i = 0; i < some; ++i) {
                            by_byte = Unit::feed8(data[i]) && by_byte;
                            byte.datum(data[i], 8, in);
                        }
                        by_byte = by_byte && Unit::value_masked() == byte.result(out);
                    }
                }
            }
            const char* name = base.size == CrcWidth::w32   ? "32 bits"
                               : base.size == CrcWidth::w16 ? "16 bits"
                               : base.size == CrcWidth::w8  ? "8 bits"
                                                            : "7 bits";
            b.verdict("words, under every reversal, a remainder of ", name, by_word);
            b.verdict("the same with the width read off the unit, ", name, full);
            b.verdict("runs of 0 to 9 words, ", name, by_run);
            b.verdict("half-words, under every reversal that admits them, ", name, by_half);
            b.verdict("bytes, under every reversal that admits them, ", name, by_byte);
        }
    }

    // =============================================================================
    // d - byte streams
    // =============================================================================

    static void streams() {
        auto& b = Desk::bench;
        Unit::init();
        fill();
        // Every start in a word against every length up to two turns of the
        // unrolled loop and more: the head, the words and the tail in every
        // combination.
        bool plain = true;
        bool turned = true;
        for (size_t at = 0; at < 4u; ++at) {
            for (size_t n = 0; n <= 40u; ++n) {
                const uint8_t* p = data.data() + at;
                plain = plain && unit_bytes(p, n, crc32_mpeg2_config) == crc32_ethernet_bytes(p, n);
                turned = turned && unit_bytes(p, n, crc32_ieee_config) == soft_bytes(p, n, crc32_ieee_config);
            }
        }
        b.verdict("0 to 40 bytes from each of the four alignments", plain);
        b.verdict("the same reflected", turned);
        bool narrow = true;
        for (const CrcConfig& c : sizes) {
            narrow = narrow && unit_bytes(data.data() + 1, most, c) == soft_bytes(data.data() + 1, most, c);
        }
        b.verdict("1027 bytes from an odd address, in every size", narrow);

        // The running value carried from run to run, cut where no word begins,
        // and read in between.
        (void)Unit::configure(crc_ccitt_false_config);
        size_t done = 0;
        bool running = true;
        for (const size_t n : {size_t{5}, size_t{1}, size_t{0}, size_t{18}, size_t{3}, size_t{33}, size_t{7}}) {
            running = Unit::feed(std::span<const uint8_t>(data.data() + done, n)) && running;
            done += n;
            running = running && Unit::value_masked() == crc16(data.data(), static_cast<uint16_t>(done));
        }
        b.verdict("a stream in seven pieces, the sum right after each", running);

        // The same bytes as little-endian words under REV_IN word.
        (void)Unit::configure(CrcConfig{.reverse_in = CrcReverse::word, .reverse_out = true});
        Unit::feed(std::span<const uint32_t>(words(), 256));
        b.verdict("little-endian words under REV_IN word are the reflected byte stream",
                  Unit::value() == soft_bytes(data.data(), 1024, crc32_ieee_config));
    }

    // =============================================================================
    // e - the refusals
    // =============================================================================

    static void refusals() {
        auto& b = Desk::bench;
        Unit::init();
        fill();
        const CrcConfig kept{.polynomial = 0x8005u, .size = CrcWidth::w16, .init = 0x1D0Fu, .reverse_out = true};
        const auto refuses = [&](const CrcConfig& bad) {
            (void)Unit::configure(kept);
            Unit::feed(word(3));
            Remainder soft{kept};
            soft.datum(word(3), 32, kept.reverse_in);
            return !Unit::configure(bad) && holds(kept) && Unit::value_masked() == soft.result(true);
        };
        b.verdict("an even polynomial (19.4.3), the calculation standing",
                  refuses({.polynomial = 0x8004u, .size = CrcWidth::w16}));
        b.verdict("a polynomial of 17 bits in 16", refuses({.polynomial = 0x1'8005u, .size = CrcWidth::w16}));
        b.verdict("one of 9 in 8", refuses({.polynomial = 0x107u, .size = CrcWidth::w8}));
        b.verdict("one of 8 in 7", refuses({.polynomial = 0x89u, .size = CrcWidth::w7}));
        b.verdict("a swap and a reversal of the input together",
                  refuses({.reverse_in = CrcReverse::byte, .swap_in = CrcSwap::bytes}));
        b.verdict("a swap and a reversal of the output together",
                  refuses({.reverse_out = true, .swap_out = CrcSwap::halfwords}));
        if constexpr (!Unit::has_reverse_type) {
            b.verdict("a swap of the input on a part without RTYPE (19.3)", refuses({.swap_in = CrcSwap::bytes}));
            b.verdict("a swap of the output there", refuses({.swap_out = CrcSwap::halfwords}));
        }

        // The narrow feeds, under the reversals wider than they are: false, and
        // the calculation where it was.
        struct Admits {
            CrcReverse how;
            uint8_t narrowest;
        };
        for (const Admits a : {Admits{CrcReverse::none, 1}, Admits{CrcReverse::byte, 1},
                               Admits{CrcReverse::halfword, 2}, Admits{CrcReverse::word, 4}}) {
            const CrcConfig c{.reverse_in = a.how};
            (void)Unit::configure(c);
            Unit::feed(word(4));
            const uint32_t before = Unit::value();
            bool ok = Unit::narrowest_access() == a.narrowest;
            if (a.narrowest > 1u) {
                ok = ok && !Unit::feed8(0xA7u) && !Unit::feed(std::span<const uint8_t>(data.data(), 8)) &&
                     Unit::value() == before;
            }
            if (a.narrowest > 2u) {
                ok = ok && !Unit::feed16(0xA7C3u) && Unit::value() == before;
            }
            b.verdict("the narrowest access admitted, and the narrower refused, REV_IN ",
                      a.how == CrcReverse::none       ? "none"
                      : a.how == CrcReverse::byte     ? "byte"
                      : a.how == CrcReverse::halfword ? "half-word"
                                                      : "word",
                      ok);
        }
    }

    // =============================================================================
    // f - a calculation abandoned
    // =============================================================================

    static void abandoned() {
        auto& b = Desk::bench;
        Unit::init();
        fill();
        // From each size to each, a calculation left in the middle with its
        // result unread, which is where the polynomial may not move (19.4.3).
        bool clean = true;
        for (const CrcConfig& from : sizes) {
            for (const CrcConfig& to : sizes) {
                (void)Unit::configure(from);
                Unit::feed(word(5));
                clean = clean && unit_bytes(check.data(), check.size(), to) == soft_bytes(check.data(), check.size(), to);
            }
        }
        b.verdict("configure() over a running calculation starts a clean one, every size to every size", clean);

        (void)Unit::configure(sizes[1]);
        Unit::scratch(0x0BAD'CAFEu);
        Unit::feed(word(6));
        Unit::restart();
        b.verdict("restart() puts the initial value back", Unit::value_masked() == sizes[1].init);
        b.verdict("and leaves the configuration and the scratch register", holds(sizes[1]) && Unit::scratch() == 0x0BAD'CAFEu);
        (void)Unit::feed(std::span<const uint8_t>(check));
        b.verdict("the next checksum is right", Unit::value_masked() == soft_bytes(check.data(), check.size(), sizes[1]));

        (void)Unit::configure({.polynomial = 0x09u, .size = CrcWidth::w7, .reverse_in = CrcReverse::word});
        Unit::feed(word(7));
        Unit::reset();
        b.verdict("reset() is the CRC-32/MPEG-2 again, bytes admitted",
                  Unit::feed(std::span<const uint8_t>(check)) && Unit::value_masked() == 0x0376'E6E7u);
    }

    // =============================================================================
    // g - fed by a DMA channel
    // =============================================================================

    static void dma() {
        auto& b = Desk::bench;
        if constexpr (!has_dma) {
            b.skip("the desk names no DMA channel");
        } else {
            Unit::init();
            fill();
            // The same 1024 bytes, little-endian in memory, by the three widths of
            // beat: reversed by the width of the beat, each is the reflected byte
            // stream.
            const uint32_t expected = soft_bytes(data.data(), 1024, crc32_ieee_config);
            struct Beat {
                const char* name;
                uint8_t bytes;
                CrcReverse how;
            };
            for (const Beat& k : {Beat{"words", 4, CrcReverse::word}, Beat{"half-words", 2, CrcReverse::halfword},
                                  Beat{"bytes", 1, CrcReverse::byte}}) {
                (void)Unit::configure(CrcConfig{.reverse_in = k.how, .reverse_out = true});
                const uint32_t t0 = Desk::cycles();
                const bool ended = Desk::feed_by_dma(Unit::data_address(), data.data(), 1024, k.bytes);
                const uint32_t took = Desk::cycles() - t0;
                b.verdict("1024 bytes into CRC_DR by a channel, in ", k.name, ended && Unit::value() == expected);
                say(took, " cycles, the channel's set-up included");
            }
        }
    }

    // =============================================================================
    // h - the swaps
    // =============================================================================

    static void swaps() {
        auto& b = Desk::bench;
        if constexpr (!Unit::has_reverse_type) {
            b.skip("this part has no RTYPE (19.3)");
        } else {
            Unit::init();
            fill();
            // 19.4.3's examples, the input's fed and the output's read.
            const auto fed = [](uint32_t v, const CrcConfig& c) {
                (void)Unit::configure(c);
                Unit::feed(v);
                return Unit::value();
            };
            b.verdict("0x1A2B3C4D fed with its half-words swapped is 0x3C4D1A2B",
                      fed(0x1A2B'3C4Du, {.swap_in = CrcSwap::halfwords}) == fed(0x3C4D'1A2Bu, {}));
            b.verdict("with its bytes swapped, 0x4D3C2B1A",
                      fed(0x1A2B'3C4Du, {.swap_in = CrcSwap::bytes}) == fed(0x4D3C'2B1Au, {}));
            (void)Unit::configure(CrcConfig{.init = 0x1122'3344u, .swap_out = CrcSwap::halfwords});
            b.verdict("0x11223344 read with its half-words swapped is 0x33441122", Unit::value() == 0x3344'1122u);
            (void)Unit::configure(CrcConfig{.init = 0x1122'3344u, .swap_out = CrcSwap::bytes});
            b.verdict("with its bytes swapped, 0x44332211", Unit::value() == 0x4433'2211u);

            // REV_IN and REV_OUT hold the swaps' codes here, and no reversal is
            // configured (19.5.3).
            bool told = true;
            for (const CrcSwap in : {CrcSwap::none, CrcSwap::halfwords, CrcSwap::bytes}) {
                for (const CrcSwap out : {CrcSwap::none, CrcSwap::halfwords, CrcSwap::bytes}) {
                    const CrcConfig c{.swap_in = in, .swap_out = out};
                    told = Unit::configure(c) && holds(c) && told;
                }
            }
            b.verdict("a swap does not read back as a reversal of the bits", told);

            (void)Unit::configure(CrcConfig{.swap_in = CrcSwap::bytes});
            Unit::feed(std::span<const uint32_t>(words(), 16));
            b.verdict("little-endian words with their bytes swapped are the byte stream",
                      Unit::value() == crc32_ethernet_bytes(data.data(), 64));
            const uint32_t before = Unit::value();
            b.verdict("bytes and half-words are refused under a swapped input, which ignores them",
                      Unit::narrowest_access() == 4u && !Unit::feed8(1) && !Unit::feed16(1) &&
                          !Unit::feed(std::span<const uint8_t>(data.data(), 8)) && Unit::value() == before);
            (void)Unit::configure(CrcConfig{.swap_out = CrcSwap::bytes});
            b.verdict("and admitted under a swapped output", Unit::narrowest_access() == 1u && Unit::feed8(1));
            Unit::release();
        }
    }

    // =============================================================================
    // i - the cost
    // =============================================================================

    static void costs() {
        auto& b = Desk::bench;
        Unit::init();
        fill();
        constexpr uint32_t n = 1024;
        const auto timed = [](auto&& run) {
            (void)Unit::configure(crc32_mpeg2_config);
            const uint32_t t0 = Desk::cycles();
            run();
            const uint32_t sum = Unit::value();
            const uint32_t took = Desk::cycles() - t0;
            return std::array<uint32_t, 2>{sum, took};
        };
        const auto bytes = timed([] { (void)Unit::feed(std::span<const uint8_t>(data.data(), n)); });
        const auto offset = timed([] { (void)Unit::feed(std::span<const uint8_t>(data.data() + 1, n)); });
        const auto run = timed([] { Unit::feed(std::span<const uint32_t>(words(), n / 4u)); });
        const auto single = timed([] {
            for (uint32_t i = 0; i < n; ++i) {
                (void)Unit::feed8(data[i]);
            }
        });
        b.verdict("1024 bytes at once and one by one give one sum",
                  bytes[0] == single[0] && bytes[0] == crc32_ethernet_bytes(data.data(), n));
        say("cycles of the desk's counter for 1024 bytes, 1024 of them the unit's own (19.4.3)");
        say("feed(span of bytes), from a word: ", bytes[1], "; from an odd address: ", offset[1]);
        say("feed(span of words): ", run[1], "; feed8() in a loop: ", single[1]);
        Unit::release();
    }
};

} // namespace brio
