// test_stm32h5_crc - the reference bench suite for the STM32H5's CRC
// calculation unit (stm32h5/crc.hpp, RM0481 ch. 19).
//
// A test_<target>_<subject> suite is a menu of single-letter tests over
// the console, judged by brio's "ALL: N pass, M fail" grammar
// (util/testbench.hpp owns that grammar). It is a REFERENCE test: it is
// meant to keep passing through every later restructuring of the code
// under it.
//
// NOTHING TO WIRE. The console is USART1 on PA9/PA10, the WeAct
// MiniDebug's virtual COM port. THE JUDGE of every checksum is software:
// util/crc.hpp's CRC-16/CCITT-FALSE and CRC-32/MPEG-2 where they apply,
// and a generic bitwise CRC written here from the catalogue's definition
// (width, polynomial, initial value, reflection) for every other setting,
// with the unit's input reversal modelled at the access width.
//
// What is exercised, letter by letter:
//   a  the block: the reset values once the gate is open, CRC_IDR across a
//      RESET and a reconfiguration, 19.4.3's three REV_IN examples, the
//      narrow accesses under the wider reversals (a byte and a half-word
//      feeding zero bits, every width)
//   b  the catalogue's check values over "123456789": CRC-16/CCITT-FALSE,
//      CRC-32/MPEG-2, CRC-32/ISO-HDLC, CRC-8/SMBUS, CRC-7/MMC
//   c  EVERY SIZE AND REVERSAL: four widths x four input reversals x two
//      output reversals, 1027 pseudo-random bytes through feed(span) where
//      bytes are admitted and 256 words through feed(words) under every
//      reversal, each against the generic software CRC; spans starting off
//      a word with the unaligned-access trap on
//   d  what it costs: cycles per byte through feed(span of bytes) (the
//      word path, big-endian assembly; from a word and from offset 1),
//      feed(span of words), the half-word and the byte path, and
//      util/crc.hpp's bitwise loop, at 250 MHz beside the unit's store
//      rate and RM0481's figure of one byte per HCLK cycle; the same store
//      loop aimed at another AHB1 register and run with the instruction
//      cache off (printed: whose the store rate's cycles are)
//   e  the rules no register enforces: an even polynomial and one wider
//      than its size refused and nothing written; a swap refused on a part
//      without RTYPE (19.3)
//
// build: boards = h562rg,h562vg,h523ce
// build: monitor_speed = 115200

#include <stdint.h>

#include <span>

#include "board.hpp"
#include "stm32h5/clock.hpp"
#include "stm32h5/crc.hpp"
#include "stm32h5/dma.hpp"
#include "stm32h5/dwt.hpp"
#include "stm32h5/icache.hpp"
#include "stm32h5/nvic.hpp"
#include "stm32h5/platform.hpp"
#include "stm32h5/reset.hpp"
#include "stm32h5/ticker.hpp"
#include "stm32h5/usart.hpp"
#include "util/crc.hpp"
#include "util/print.hpp"
#include "util/testbench.hpp"

using SysClock = board::Clock;
constexpr SysClock clock;

namespace {

using namespace brio;

constexpr UartPins console_pins{.tx = board::console_tx, .rx = board::console_rx};
using Serial = Uart<board::console_usart, console_pins>;
constexpr Serial serial;

TestBench<Serial> bench;

constexpr uint8_t check_string[9] = {'1', '2', '3', '4', '5', '6', '7', '8', '9'};

/// The suite's payload: 1027 bytes (a length the word path cannot cover
/// alone) from a fixed linear congruential sequence, aligned for the word
/// feeds.
alignas(4) uint8_t payload[4096];

void fill_payload() {
    uint32_t x = 0x1234'5678u;
    for (uint8_t& b : payload) {
        x = x * 1664525u + 1013904223u;
        b = static_cast<uint8_t>(x >> 24);
    }
}

// ---- the software judge ------------------------------------------------------

constexpr uint32_t reflect(uint32_t v, uint8_t bits) {
    uint32_t r = 0;
    for (uint8_t i = 0; i < bits; ++i) {
        r = (r << 1) | ((v >> i) & 1u);
    }
    return r;
}

/// One datum of `bits` (8, 16 or 32) into a running CRC of `width`, MSB
/// first, after the unit's input reversal at that access width: none, per
/// byte, per half-word, or across the access (19.4.3). For a byte access
/// the three reversals are one thing - there is nothing above a byte to
/// reorder.
uint32_t soft_feed(uint32_t crc, uint32_t datum, uint8_t bits, const CrcConfig& c) {
    switch (c.reverse_in) {
        case CrcReverse::none: break;
        case CrcReverse::byte: {
            uint32_t r = 0;
            for (uint8_t k = 0; k < bits; k = static_cast<uint8_t>(k + 8)) {
                r |= reflect((datum >> k) & 0xFFu, 8) << k;
            }
            datum = r;
            break;
        }
        case CrcReverse::halfword:
            if (bits == 8) {
                datum = reflect(datum, 8);
            } else {
                uint32_t r = 0;
                for (uint8_t k = 0; k < bits; k = static_cast<uint8_t>(k + 16)) {
                    r |= reflect((datum >> k) & 0xFFFFu, 16) << k;
                }
                datum = r;
            }
            break;
        case CrcReverse::word: datum = reflect(datum, bits); break;
    }
    const uint8_t w = crc_width_bits(c.size);
    const uint32_t mask = crc_width_mask(c.size);
    for (int8_t i = static_cast<int8_t>(bits - 1); i >= 0; --i) {
        const uint32_t in = (datum >> i) & 1u;
        const uint32_t top = ((crc >> (w - 1u)) & 1u) ^ in;
        crc = (crc << 1) & mask;
        if (top != 0u) {
            crc ^= c.polynomial;
        }
    }
    return crc;
}

uint32_t soft_finish(uint32_t crc, const CrcConfig& c) {
    return c.reverse_out ? reflect(crc, crc_width_bits(c.size)) : crc;
}

uint32_t soft_bytes(const uint8_t* p, size_t n, const CrcConfig& c) {
    uint32_t crc = c.init & crc_width_mask(c.size);
    for (size_t i = 0; i < n; ++i) {
        crc = soft_feed(crc, p[i], 8, c);
    }
    return soft_finish(crc, c);
}

uint32_t soft_words(const uint32_t* p, size_t n, const CrcConfig& c) {
    uint32_t crc = c.init & crc_width_mask(c.size);
    for (size_t i = 0; i < n; ++i) {
        crc = soft_feed(crc, p[i], 32, c);
    }
    return soft_finish(crc, c);
}

uint32_t hw_bytes(const uint8_t* p, size_t n, const CrcConfig& c) {
    (void)Crc::configure(c);
    (void)Crc::feed(std::span<const uint8_t>(p, n));
    return Crc::value_masked();
}

// =============================================================================
// a - the block
// =============================================================================
void ta_block() {
    Crc::init();
    print(serial, "  reset: DR=", hex(Crc::value()), " POL=", hex(Crc::polynomial()), " INIT=",
          hex(Crc::initial()), " CR=", hex(Crc::control()), " IDR=", hex(Crc::scratch()), crlf);
    bench.verdict("the reset values are table 163's (DR, INIT all ones, POL 0x04C11DB7, CR, IDR 0)",
                  Crc::value() == 0xFFFFFFFFu && Crc::initial() == 0xFFFFFFFFu &&
                      Crc::polynomial() == 0x04C11DB7u && Crc::control() == 0u &&
                      Crc::scratch() == 0u);
    Crc::scratch(0xA5C3'3C5Au);
    Crc::restart();
    const bool after_reset = Crc::scratch() == 0xA5C3'3C5Au;
    (void)Crc::configure(crc_ccitt_false_config);
    bench.verdict("CRC_IDR survives a RESET and a reconfiguration (19.5.2)",
                  after_reset && Crc::scratch() == 0xA5C3'3C5Au);

    // 19.4.3's examples: 0x1A2B3C4D reversed by byte, half-word, word. The
    // reversed word fed with REV_IN none must give the same sum as the
    // original fed with the reversal on.
    const uint32_t expected[3] = {0x58D43CB2u, 0xD458B23Cu, 0xB23CD458u};
    const CrcReverse rev[3] = {CrcReverse::byte, CrcReverse::halfword, CrcReverse::word};
    bool all = true;
    for (uint8_t i = 0; i < 3u; ++i) {
        (void)Crc::configure(CrcConfig{.reverse_in = rev[i]});
        Crc::feed(0x1A2B3C4Du);
        const uint32_t with = Crc::value();
        (void)Crc::configure(CrcConfig{});
        Crc::feed(expected[i]);
        const uint32_t pre = Crc::value();
        print(serial, "  REV_IN ", static_cast<uint32_t>(rev[i]), ": ", hex(with), " vs pre-reversed ",
              hex(pre), crlf);
        all = all && with == pre;
    }
    bench.verdict("19.4.3's three REV_IN examples are what the unit does", all);

    // The narrow accesses under the wider reversals, written raw through
    // the data register's address (the driver refuses them): a byte under
    // REV_IN half-word and word, a half-word under REV_IN word. Each sum is
    // compared with the same reversal fed the datum and fed zero bits.
    volatile uint8_t* const dr8 = static_cast<volatile uint8_t*>(Crc::data_address());
    volatile uint16_t* const dr16 = static_cast<volatile uint16_t*>(Crc::data_address());
    const auto run8 = [&](CrcReverse r, uint8_t v) {
        (void)Crc::configure(CrcConfig{.reverse_in = r});
        *dr8 = v;
        return Crc::value();
    };
    const auto run16 = [&](CrcReverse r, uint16_t v) {
        (void)Crc::configure(CrcConfig{.reverse_in = r});
        *dr16 = v;
        return Crc::value();
    };
    const uint32_t b_half = run8(CrcReverse::halfword, 0xA7);
    const uint32_t b_word = run8(CrcReverse::word, 0xA7);
    const uint32_t b_refl = run8(CrcReverse::byte, 0xA7);
    const uint32_t b_zero = run8(CrcReverse::none, 0x00);
    const uint32_t h_word = run16(CrcReverse::word, 0xA7C3);
    const uint32_t h_refl = run16(CrcReverse::halfword, 0xA7C3);
    const uint32_t h_zero = run16(CrcReverse::none, 0x0000);
    print(serial, "  byte 0xA7: REV_IN half ", hex(b_half), " word ", hex(b_word), " | reflected ", hex(b_refl),
          " zero ", hex(b_zero), crlf, "  half 0xA7C3: REV_IN word ", hex(h_word), " | reflected ",
          hex(h_refl), " zero ", hex(h_zero), crlf);
    bench.verdict("a byte under REV_IN half-word or word feeds eight zero bits (the driver refuses it)",
                  b_half == b_zero && b_word == b_zero && b_refl != b_zero);
    print(serial, "  a half-word under REV_IN word feeds ",
          h_word == h_zero ? "sixteen zero bits" : (h_word == h_refl ? "the half-word reflected" : "neither"),
          crlf);
    bench.verdict("a half-word under REV_IN word feeds sixteen zero bits, not the half-word reflected (the "
                  "driver refuses it)",
                  h_word == h_zero && h_word != h_refl);

    // Every width: a run of bytes stored raw under REV_IN half-word and word
    // gives the sum of as many zero bytes fed with no reversal.
    const CrcConfig widths[4] = {
        CrcConfig{.polynomial = 0x04C11DB7u, .size = CrcWidth::w32, .init = 0xFFFFFFFFu},
        CrcConfig{.polynomial = 0x8005u, .size = CrcWidth::w16, .init = 0x1D0Fu},
        CrcConfig{.polynomial = 0x31u, .size = CrcWidth::w8, .init = 0xFFu},
        CrcConfig{.polynomial = 0x09u, .size = CrcWidth::w7, .init = 0x5Au},
    };
    const auto run_bytes = [&](CrcConfig c, CrcReverse r, bool zeros) {
        c.reverse_in = r;
        (void)Crc::configure(c);
        for (uint8_t i = 0; i < 7u; ++i) {
            *dr8 = zeros ? uint8_t{0} : static_cast<uint8_t>(0x5Bu + 37u * i);
        }
        return Crc::value_masked();
    };
    bool zero_streams = true;
    for (const CrcConfig& c : widths) {
        const uint32_t z = run_bytes(c, CrcReverse::none, true);
        const uint32_t h = run_bytes(c, CrcReverse::halfword, false);
        const uint32_t w = run_bytes(c, CrcReverse::word, false);
        const uint32_t d = run_bytes(c, CrcReverse::none, false);
        print(serial, "  width ", crc_width_bits(c.size), ": seven bytes under REV_IN half ", hex(h), " word ",
              hex(w), " | seven zeros ", hex(z), " the bytes ", hex(d), crlf);
        zero_streams = zero_streams && h == z && w == z && d != z;
    }
    bench.verdict("every width: seven bytes under REV_IN half-word or word give the sum of seven zero bytes",
                  zero_streams);
}

// =============================================================================
// b - the catalogue's check values
// =============================================================================
void tb_catalogue() {
    Crc::init();
    const uint32_t ccitt = hw_bytes(check_string, 9, crc_ccitt_false_config);
    const uint32_t mpeg2 = hw_bytes(check_string, 9, crc32_mpeg2_config);
    const uint32_t ieee = crc32_ieee_finish(hw_bytes(check_string, 9, crc32_ieee_config));
    const uint32_t smbus = hw_bytes(check_string, 9, crc8_smbus_config);
    const uint32_t mmc = hw_bytes(check_string, 9, crc7_mmc_config);
    print(serial, "  CCITT-FALSE ", hex(ccitt), " MPEG-2 ", hex(mpeg2), " ISO-HDLC ", hex(ieee),
          " SMBUS ", hex(smbus), " MMC ", hex(mmc), crlf);
    bench.verdict("CRC-16/CCITT-FALSE 0x29B1 = util's crc16()",
                  ccitt == 0x29B1u && ccitt == crc16(check_string, 9));
    bench.verdict("CRC-32/MPEG-2 0x0376E6E7 = util's crc32_ethernet_bytes()",
                  mpeg2 == 0x0376E6E7u && mpeg2 == crc32_ethernet_bytes(check_string, 9));
    bench.verdict("CRC-32/ISO-HDLC 0xCBF43926 (reflected, finished)", ieee == 0xCBF43926u);
    bench.verdict("CRC-8/SMBUS 0xF4", smbus == 0xF4u);
    bench.verdict("CRC-7/MMC 0x75", mmc == 0x75u);
}

// =============================================================================
// c - every size and reversal
// =============================================================================
void tc_matrix() {
    Crc::init();
    constexpr size_t n = 1027;
    const CrcConfig bases[4] = {
        CrcConfig{.polynomial = 0x04C11DB7u, .size = CrcWidth::w32, .init = 0xFFFFFFFFu},
        CrcConfig{.polynomial = 0x8005u, .size = CrcWidth::w16, .init = 0x1D0Fu},
        CrcConfig{.polynomial = 0x31u, .size = CrcWidth::w8, .init = 0xFFu},
        CrcConfig{.polynomial = 0x09u, .size = CrcWidth::w7, .init = 0x5Au},
    };
    uint32_t mismatches = 0;
    uint32_t cases = 0;
    for (const CrcConfig& base : bases) {
        for (uint8_t r = 0; r < 4u; ++r) {
            for (uint8_t o = 0; o < 2u; ++o) {
                CrcConfig c = base;
                c.reverse_in = static_cast<CrcReverse>(r);
                c.reverse_out = o != 0u;
                ++cases;
                if (r >= 2u) {
                    // No byte access under these two (fact 2): the stream is refused.
                    (void)Crc::configure(c);
                    if (Crc::feed(std::span<const uint8_t>(payload, n)) || Crc::feed8(0x55u)) {
                        ++mismatches;
                        print(serial, "  bytes accepted under rev_in ", r, crlf);
                    }
                } else {
                    const uint32_t hw = hw_bytes(payload, n, c);
                    const uint32_t sw = soft_bytes(payload, n, c);
                    if (hw != sw) {
                        ++mismatches;
                        print(serial, "  bytes width ", crc_width_bits(c.size), " rev_in ", r, " rev_out ", o,
                              ": hw ", hex(hw), " sw ", hex(sw), crlf);
                    }
                }
                // The word path, every reversal: 256 words read as data.
                (void)Crc::configure(c);
                const auto* words = reinterpret_cast<const uint32_t*>(payload);
                Crc::feed(std::span<const uint32_t>(words, 256));
                const uint32_t hww = Crc::value_masked();
                const uint32_t sww = soft_words(words, 256, c);
                ++cases;
                if (hww != sww) {
                    ++mismatches;
                    print(serial, "  words width ", crc_width_bits(c.size), " rev_in ", r, " rev_out ", o,
                          ": hw ", hex(hww), " sw ", hex(sww), crlf);
                }
            }
        }
    }
    print(serial, "  ", cases, " cases, ", mismatches, " mismatches", crlf);
    bench.verdict("every width x REV_IN x REV_OUT: the unit = the software definition (bytes where admitted, words always)",
                  mismatches == 0u);
    // The half-word path, where the reversal stays inside a byte.
    (void)Crc::configure(crc32_ieee_config);
    for (size_t i = 0; i + 2u <= n - 1u; i += 2u) {
        (void)Crc::feed16(static_cast<uint16_t>((payload[i] << 8) | payload[i + 1]));
    }
    (void)Crc::feed8(payload[n - 1u]);
    const uint32_t hw16 = Crc::value();
    const uint32_t sw = soft_bytes(payload, n, crc32_ieee_config);
    bench.verdict("half-words then a byte, REV_IN byte: the same sum as the byte stream", hw16 == sw);
    // Little-endian words under REV_IN word: the per-byte reflected stream
    // (the use the wider reversals exist for), 1024 bytes.
    (void)Crc::configure(CrcConfig{.reverse_in = CrcReverse::word, .reverse_out = true});
    Crc::feed(std::span<const uint32_t>(reinterpret_cast<const uint32_t*>(payload), 256));
    const uint32_t le = Crc::value();
    bench.verdict("little-endian words under REV_IN word = the reflected CRC-32 of the byte stream",
                  le == soft_bytes(payload, 1024, crc32_ieee_config));
    // Spans starting off a word, under CCR.UNALIGN_TRP: the feed aligns its
    // loads (a fault here would end in the crt's HardFault, the board
    // silent).
    Faults::unaligned_trap(true);
    bool offsets = true;
    for (size_t k = 1; k < 4u; ++k) {
        for (size_t len : {size_t{2}, size_t{5}, n - k}) {
            const uint32_t hw = hw_bytes(payload + k, len, crc32_mpeg2_config);
            offsets = offsets && hw == soft_bytes(payload + k, len, crc32_mpeg2_config);
        }
    }
    Faults::unaligned_trap(false);
    bench.verdict("spans at offsets 1..3 under UNALIGN_TRP: no fault, the software sum", offsets);
    (void)Crc::configure(crc_ccitt_false_config);
    (void)Crc::feed(std::span<const uint8_t>(payload, sizeof payload));
    const uint32_t big = Crc::value_masked();
    bench.verdict("4096 bytes through crc_ccitt_false_config = util's crc16()",
                  big == crc16(payload, static_cast<uint16_t>(sizeof payload)));
}

// =============================================================================
// d - what it costs
// =============================================================================
void td_cost() {
    Crc::init();
    constexpr uint32_t n = sizeof payload;
    const auto* words = reinterpret_cast<const uint32_t*>(payload);
    uint32_t t0 = 0;
    uint32_t cyc_bytes_word = 0;
    uint32_t cyc_bytes_offset = 0;
    uint32_t cyc_words = 0;
    uint32_t cyc_half = 0;
    uint32_t cyc_byte = 0;
    uint32_t cyc_soft = 0;
    uint32_t cyc_store = 0;
    {
        InterruptGuard g;
        (void)Crc::configure(crc32_mpeg2_config);
        t0 = CycleCounter::now();
        (void)Crc::feed(std::span<const uint8_t>(payload, n));
        (void)Crc::value();
        cyc_bytes_word = CycleCounter::now() - t0;

        (void)Crc::configure(crc32_mpeg2_config);
        t0 = CycleCounter::now();
        (void)Crc::feed(std::span<const uint8_t>(payload + 1, n - 4u));
        (void)Crc::value();
        cyc_bytes_offset = CycleCounter::now() - t0;

        (void)Crc::configure(crc32_mpeg2_config);
        t0 = CycleCounter::now();
        Crc::feed(std::span<const uint32_t>(words, n / 4u));
        (void)Crc::value();
        cyc_words = CycleCounter::now() - t0;

        (void)Crc::configure(crc32_mpeg2_config);
        t0 = CycleCounter::now();
        for (uint32_t i = 0; i < n; i += 2u) {
            (void)Crc::feed16(static_cast<uint16_t>((payload[i] << 8) | payload[i + 1u]));
        }
        (void)Crc::value();
        cyc_half = CycleCounter::now() - t0;

        (void)Crc::configure(crc32_mpeg2_config);
        t0 = CycleCounter::now();
        for (uint32_t i = 0; i < n; ++i) {
            (void)Crc::feed8(payload[i]);
        }
        (void)Crc::value();
        cyc_byte = CycleCounter::now() - t0;

        // The unit's own store rate: 1024 back-to-back word stores of one
        // register, eight to a turn, no load between them.
        (void)Crc::configure(crc32_mpeg2_config);
        t0 = CycleCounter::now();
        for (uint32_t i = 0; i < 128u; ++i) {
            Crc::feed(i); Crc::feed(i); Crc::feed(i); Crc::feed(i);
            Crc::feed(i); Crc::feed(i); Crc::feed(i); Crc::feed(i);
        }
        (void)Crc::value();
        cyc_store = CycleCounter::now() - t0;

        t0 = CycleCounter::now();
        const volatile uint32_t s = crc32_ethernet_bytes(payload, n);
        (void)s;
        cyc_soft = CycleCounter::now() - t0;
    }
    // Whose are the store rate's cycles, the unit's or the path's? The same
    // 1024 stores, unrolled alike, (1) to another AHB1 peripheral's
    // register - GPDMA2 channel 7's CSAR, a plain register of a channel
    // that is off (16.8.14), behind the same bus as the CRC (RM0481 2.3.2,
    // table 3) - and (2) to the CRC with the instruction cache off, the
    // loop then fetched from the flash.
    Dma<2>::init();
    volatile uint32_t& other = DmaChannel<2, 7>::regs().CSAR;
    const uint32_t other_before = other;
    uint32_t cyc_other = 0;
    uint32_t cyc_uncached = 0;
    {
        InterruptGuard g;
        t0 = CycleCounter::now();
        for (uint32_t i = 0; i < 128u; ++i) {
            other = i; other = i; other = i; other = i;
            other = i; other = i; other = i; other = i;
        }
        __DSB();
        cyc_other = CycleCounter::now() - t0;
        other = other_before;
        (void)Icache::disable();
        (void)Crc::configure(crc32_mpeg2_config);
        t0 = CycleCounter::now();
        for (uint32_t i = 0; i < 128u; ++i) {
            Crc::feed(i); Crc::feed(i); Crc::feed(i); Crc::feed(i);
            Crc::feed(i); Crc::feed(i); Crc::feed(i); Crc::feed(i);
        }
        (void)Crc::value();
        cyc_uncached = CycleCounter::now() - t0;
        (void)Icache::enable();
    }
    // Hundredths of a cycle per byte.
    const auto per100 = [](uint32_t cycles) { return (cycles * 100u) / n; };
    print(serial, "  per 4096 bytes at 250 MHz: bytes via words ", cyc_bytes_word, " (", per100(cyc_bytes_word),
          "/100 a byte), words ", cyc_words, " (", per100(cyc_words), "), half-words ", cyc_half, " (",
          per100(cyc_half), "), bytes ", cyc_byte, " (", per100(cyc_byte), "), software ", cyc_soft, " (",
          per100(cyc_soft), ")", crlf, "  1024 back-to-back word stores: ", cyc_store, " cycles (",
          (cyc_store * 100u) / 1024u, "/100 a store); 4092 bytes from offset 1: ", cyc_bytes_offset, " cycles",
          crlf, "  the same 1024 stores to GPDMA2 channel 7's CSAR: ", cyc_other, " cycles (",
          (cyc_other * 100u) / 1024u, "/100 a store); to the CRC with the instruction cache off: ", cyc_uncached,
          " cycles (", (cyc_uncached * 100u) / 1024u, "/100 a store) - printed, to tell the path's share of the "
          "store rate from the unit's",
          crlf);
    bench.verdict("the instruction cache back on after the uncached run", Icache::enabled());
    // The unit's ceiling: 4 HCLK per word with the input buffer (19.4.3),
    // one cycle a byte - 4096 cycles. The loop cannot beat it; a CPU feed
    // within 2x of it (8192) is the store rate the bus allows a word loop.
    // Both word loops store 1024 words, four to a turn, so their floor is
    // the unit's own store rate (the unrolled constant stores above). The
    // bound adds one cycle a word for what the stores cannot hide (the
    // load, and in the byte stream the REV, one cycle each on this core
    // when the store waits for the unit) and the turn's add, compare and
    // branch spread over four words: 1 + 3/4 < 2 cycles a word.
    bench.verdict("the word feed costs at most the unit's store rate plus 2 cycles a word",
                  cyc_words <= cyc_store + 2u * (n / 4u));
    bench.verdict("the byte stream's word path costs at most the store rate plus 2 cycles a word",
                  cyc_bytes_word <= cyc_store + 2u * (n / 4u));
    // From offset 1: three head bytes, 1022 words and a byte of tail. The
    // three byte stores and the alignment test cost a few tens of cycles
    // over the aligned stream's 4096 bytes less one word; 64 is the bound.
    bench.verdict("a span off a word costs the aligned stream plus at most 64 cycles",
                  cyc_bytes_offset <= cyc_bytes_word + 64u);
    bench.verdict("the hardware's word path is at least 20x util's bitwise loop",
                  cyc_bytes_word * 20u <= cyc_soft);
}

// =============================================================================
// e - the rules no register enforces
// =============================================================================
void te_rules() {
    Crc::init();
    (void)Crc::configure(crc_ccitt_false_config);
    const uint32_t cr = Crc::control();
    const uint32_t pol = Crc::polynomial();
    const bool even = Crc::configure(CrcConfig{.polynomial = 0x1020u, .size = CrcWidth::w16});
    const bool wide = Crc::configure(CrcConfig{.polynomial = 0x11021u, .size = CrcWidth::w16});
    bench.verdict("an even polynomial and one wider than its size are refused, nothing written",
                  !even && !wide && Crc::control() == cr && Crc::polynomial() == pol);
    const bool swap = Crc::configure(CrcConfig{.swap_in = CrcSwap::bytes});
    bench.verdict(crc_has_reverse_type ? "the byte swap is accepted where the part has RTYPE"
                                       : "the byte swap is refused on a part without RTYPE (19.3)",
                  swap == crc_has_reverse_type);
}

void banner() {
    print(serial, crlf, "test_stm32h5_crc - the CRC unit: reset values, the catalogue, every size and "
          "reversal, the cost per byte, the refusals", crlf);
    bench.menu();
}

} // namespace

extern "C" void USART1_IRQHandler() { (void)Serial::isr(); }
extern "C" void SysTick_Handler() { brio::Ticker::tick(); }

int main() {
    const bool clock_ok = SysClock::init();
    (void)brio::CycleCounter::init();
    const bool serial_ok = Serial::init(clock, 115200);
    (void)brio::Ticker::init(clock);
    brio::enable_interrupts();
    fill_payload();

    bench.letter('a', "the block: reset values, IDR, the REV_IN examples", ta_block);
    bench.letter('b', "the catalogue's check values", tb_catalogue);
    bench.letter('c', "every size and reversal against the software definition", tc_matrix);
    bench.letter('d', "the cost per byte of each feed", td_cost);
    bench.letter('e', "the refusals", te_rules);

    if (serial_ok) {
        brio::print(serial, brio::crlf, "boot: clk=", clock_ok ? "PLL1" : "FAILED", brio::crlf);
        banner();
        bench.prompt();
    }
    for (;;) {
        uint8_t c = 0;
        if (!Serial::read_byte(c) || c == '\r' || c == '\n') {
            continue;
        }
        brio::print(serial, static_cast<char>(c), brio::crlf);
        if (c == '?') {
            banner();
        } else {
            bench.handle(static_cast<char>(c));   // a key it does not hold answered by the bench
        }
        bench.prompt();
    }
}
