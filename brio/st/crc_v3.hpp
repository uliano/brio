/*
 * crc_v3.hpp
 *
 * ST's CRC calculation unit, version 3: what a program uses for a checksum
 * computed by the hardware - of a buffer, of a packet, of the program's own
 * flash - and, with a DMA channel feeding it, with no CPU in the loop. One
 * AHB peripheral with five registers, no interrupt and no DMA request of
 * its own.
 *
 * One driver for every chip that carries this version of the unit: the
 * STM32G0, the STM32G4 and the STM32H5, whose manuals describe it in the
 * same words (RM0444 ch. 14, RM0440 ch. 16, RM0481 ch. 19). The section
 * numbers below are RM0481's: 19.4.3 is 14.3.3 and 16.3.3 in the other two,
 * and 19.5.n is 14.4.n and 16.4.n. What a chip decides around the unit - its
 * address, its clock gate, whether it has the swaps - comes from the chip's
 * table, the parameter `C` (CrcV3Chip). A program names neither: it includes
 * its family's crc.hpp, which gives the driver the name every brio target
 * uses:
 *
 *  Crc     the resource, a monostate (a class with static state and no
 *          instances): every part has exactly one unit. There is no task
 *          above it - a checksum has no ordering rule of its own to hide.
 *
 * The smallest use, the CCITT-16 of a buffer:
 *
 *     brio::Crc::init();
 *     (void)brio::Crc::configure(brio::crc_ccitt_false_config);
 *     (void)brio::Crc::feed(std::span{payload});
 *     const uint16_t sum = static_cast<uint16_t>(brio::Crc::value_masked());
 *
 * Who calls what. init() is called once, from main(), and opens the
 * unit's bus clock. A checksum is a sequence - configure() or restart(),
 * the feeds, the read - and the unit holds one calculation at a time, so
 * a sequence belongs to one context from start to end: setup, or the
 * handler of the one active object (an object the kernel serves one event
 * at a time) that owns the unit for it; a second context feeding between
 * another's feeds corrupts both sums, and nothing in this file guards
 * against that. No verb spins, blocks or masks interrupts: a feed is one
 * store and a read one load. feed(span) reads the caller's span for the
 * call alone; the memory a DMA channel reads into data_address() stays the
 * caller's until that channel's block completes, by the engine's own rule.
 *
 * Six facts shape this file.
 *
 * 1. The data register is the only one with narrow accesses (19.4.3,
 *    19.5): CRC_DR takes words, right-aligned half-words and right-aligned
 *    bytes, every other register words only - so feed(), feed16() and
 *    feed8() reach one address by three widths of store. A word costs 4
 *    HCLK cycles of computation, a half-word 2, a byte 1, and an input
 *    buffer lets the next write land without a wait-state (19.4.3): one
 *    byte per HCLK cycle, whatever the width fed, by the manual's figures.
 *    docs/st/crc_v3.md has the measured ones.
 *
 * 2. What a write feeds depends on REV_IN, and the narrow accesses do not
 *    survive every reversal. A word is processed most significant byte
 *    first; REV_IN reverses bits by byte, by half-word or across the word
 *    before that happens (19.4.3's 0x1A2B3C4D example, measured). The
 *    chapter does not say what a BYTE written under REV_IN half-word or word
 *    feeds, and two chips were measured to differ: an STM32H562 feeds eight
 *    zero bits, not the byte, an STM32G0B1 the byte reflected
 *    (docs/st/crc_v3.md). A half-word under REV_IN word feeds sixteen zero
 *    bits on the STM32H562.
 *    So the narrowest access a configuration admits is part of its
 *    state, one rule on every chip: bytes under none and byte, half-words
 *    under half-word, words under word. feed8() and feed16() refuse below
 *    it, and feed(span of bytes) - big-endian words, then the tail as bytes,
 *    which is the byte stream's own computation under none and byte -
 *    refuses under the two wider reversals. The refusal has a price on a chip
 *    that takes the byte reflected: there the unit alone could finish with
 *    bytes a run fed as words under REV_IN word, and this driver does not let
 *    it. A little-endian run fed as words under REV_IN word is the per-byte
 *    reflected stream, the use the wider settings exist for; when its length
 *    is no multiple of four, what works on every chip is the whole words
 *    first, REV_OUT off, then the last bytes under a second configure(),
 *    REV_IN by byte and the running value as `init`:
 *
 *        (void)Crc::configure({.reverse_in = CrcReverse::word});
 *        Crc::feed(words);
 *        CrcConfig rest = crc32_ieee_config;     // REV_IN by byte, REV_OUT on
 *        rest.init = Crc::value();
 *        (void)Crc::configure(rest);
 *        (void)Crc::feed(last_bytes);            // true: bytes are admitted now
 *        const uint32_t sum = crc32_ieee_finish(Crc::value());
 *
 * 3. The polynomial may not change mid-calculation (19.4.3: "the
 *    application must either reset it or perform a CRC_DR read before
 *    changing the polynomial"), so configure() resets first and last.
 *
 * 4. Even polynomials do not exist (19.4.3), and one wider than the size
 *    it declares does not fit "the least significant bits" 19.5.5 asks for:
 *    crc_config_valid() refuses both, since no register does.
 *
 * 5. The STM32H543/H553 carry more (19.3): RTYPE_IN and RTYPE_OUT turn the
 *    reversals into half-word or byte SWAPS within a word, REV_OUT becomes
 *    two bits wide, and with RTYPE_IN set "non-word accesses to CRC_DR
 *    register are ignored" (19.4.3). The chip's table says which part has
 *    them (has_reverse_type); CrcConfig's swaps are refused at compile time
 *    and by configure() where it is false, and under a swapped input the
 *    byte and half-word feeds are refused rather than written into a
 *    register that ignores them.
 *
 * 6. CRC_IDR is not a CRC register: 32 bits of storage "not affected by
 *    CRC resets generated by the RESET bit" (19.5.2). The feature list
 *    calls it "8-bit"; the register description gives 32, and scratch() is
 *    32 bits.
 *
 * util/crc.hpp is not replaced and not hooked: its bitwise CRC-16 and
 * CRC-32/MPEG-2 are portable, constexpr and the suite's judges; pointing a
 * util service at this block is a design question about the util level.
 */

#pragma once

#include <stddef.h>
#include <stdint.h>

#include <concepts>
#include <span>

#include "st/chip.hpp"
#include "st/regs/crc_v3.hpp"
#include "util/register.hpp"

namespace brio {

// =============================================================================
// Vocabulary
// =============================================================================

/// CRC_CR.POLYSIZE (19.5.3): the enumerator's VALUE is the register's code.
enum class CrcWidth : uint8_t {
    w32 = 0,
    w16 = 1,
    w8 = 2,
    w7 = 3,
};

constexpr uint8_t crc_width_bits(CrcWidth w) {
    switch (w) {
        case CrcWidth::w32: return 32;
        case CrcWidth::w16: return 16;
        case CrcWidth::w8: return 8;
        case CrcWidth::w7: return 7;
    }
    return 32;
}

/// The bits a result of that width occupies (19.4.3: "read from the least
/// significant bits of the CRC_DR register").
constexpr uint32_t crc_width_mask(CrcWidth w) {
    const uint8_t bits = crc_width_bits(w);
    return bits >= 32u ? 0xFFFFFFFFu : static_cast<uint32_t>((1UL << bits) - 1UL);
}

/// CRC_CR.REV_IN with RTYPE_IN clear: at which granularity the INPUT's bit
/// order is reversed before the computation sees it.
enum class CrcReverse : uint8_t {
    none = 0,
    byte = 1,
    halfword = 2,
    word = 3,
};

/// The H543/H553's swaps (RTYPE_x set, 19.5.3): the half-words of a word
/// exchanged (code 01), or its four bytes reversed (code 10).
enum class CrcSwap : uint8_t {
    none = 0,
    halfwords = 1,
    bytes = 2,
};

/// Everything about the unit that is not a datum. The defaults ARE the
/// reset values (19.5.3 .. 19.5.5): the CRC-32 (Ethernet) polynomial, no
/// reversal - not a standard CRC-32 by itself (crc32_ieee_config is).
struct CrcConfig {
    uint32_t polynomial = 0x04C11DB7u;          ///< CRC_POL
    CrcWidth size = CrcWidth::w32;              ///< CRC_CR.POLYSIZE
    uint32_t init = 0xFFFFFFFFu;                ///< CRC_INIT
    CrcReverse reverse_in = CrcReverse::none;   ///< CRC_CR.REV_IN, RTYPE_IN = 0
    bool reverse_out = false;                   ///< CRC_CR.REV_OUT = 01, RTYPE_OUT = 0
    /// The H543/H553's input and output swaps (fact 5). A swap replaces
    /// the bit reversal on its side: swap_in with reverse_in != none, or
    /// swap_out with reverse_out, is refused.
    CrcSwap swap_in = CrcSwap::none;
    CrcSwap swap_out = CrcSwap::none;
};

/**
 * The rules no register enforces (facts 4 and 5): the polynomial is odd
 * and fits its width (the implicit X^n term is never written: a 16-bit
 * 0x1021 is CCITT's whole X^16+X^12+X^5+1), and a swap is asked for only
 * where the part has RTYPE and never together with a bit reversal on the
 * same side - one field (REV_IN or REV_OUT) cannot say both. A program calls
 * its family's crc_config_valid(c), which knows whether the part has RTYPE.
 */
constexpr bool crc_config_valid(const CrcConfig& c, bool has_reverse_type) {
    if ((c.polynomial & 1u) == 0u) {
        return false;
    }
    if ((c.polynomial & ~crc_width_mask(c.size)) != 0u) {
        return false;
    }
    if (c.swap_in != CrcSwap::none || c.swap_out != CrcSwap::none) {
        if (!has_reverse_type) {
            return false;
        }
        if (c.swap_in != CrcSwap::none && c.reverse_in != CrcReverse::none) {
            return false;
        }
        if (c.swap_out != CrcSwap::none && c.reverse_out) {
            return false;
        }
    }
    return true;
}

/// CR's value for a configuration (RESET clear). REV_OUT is written 01
/// for a bit reversal, as the one-bit REV_OUT of the parts without RTYPE
/// reads it.
constexpr uint32_t crc_cr_bits(const CrcConfig& c) {
    using Cr = CrcV3Regs::Cr;
    uint32_t cr = Cr::polysize.of(static_cast<uint32_t>(c.size));
    if (c.swap_in != CrcSwap::none) {
        cr |= Cr::rev_in.of(static_cast<uint32_t>(c.swap_in)) | Cr::rtype_in;
    } else {
        cr |= Cr::rev_in.of(static_cast<uint32_t>(c.reverse_in));
    }
    if (c.swap_out != CrcSwap::none) {
        cr |= Cr::rev_out.of(static_cast<uint32_t>(c.swap_out)) | Cr::rtype_out;
    } else if (c.reverse_out) {
        cr |= Cr::rev_out.of(1);
    }
    return cr;
}

/// The narrowest CRC_DR access that feeds data under a configuration, in
/// bytes (fact 2): 1 under REV_IN none or byte, 2 under half-word, 4 under
/// word or a swapped input (fact 5, "non-word accesses ... are ignored").
constexpr uint8_t crc_narrowest_access(const CrcConfig& c) {
    if (c.swap_in != CrcSwap::none || c.reverse_in == CrcReverse::word) {
        return 4;
    }
    return c.reverse_in == CrcReverse::halfword ? uint8_t{2} : uint8_t{1};
}

// ---- the named standards -----------------------------------------------------

/// CRC-16/CCITT-FALSE: polynomial 0x1021, initial value 0xFFFF, no
/// reversal, no final XOR - what util/crc.hpp's crc16() computes.
/// "123456789" gives 0x29B1.
constexpr CrcConfig crc_ccitt_false_config{
    .polynomial = 0x1021u,
    .size = CrcWidth::w16,
    .init = 0xFFFFu,
};

/// CRC-32/MPEG-2: the reset configuration, what util/crc.hpp's
/// crc32_ethernet() computes. "123456789" gives 0x0376E6E7.
constexpr CrcConfig crc32_mpeg2_config{};

/// CRC-32/ISO-HDLC (IEEE 802.3, zip): input reflected per byte, output
/// reflected - AND A FINAL XOR THE HARDWARE DOES NOT DO (crc32_ieee_finish).
/// "123456789" finished gives 0xCBF43926.
constexpr CrcConfig crc32_ieee_config{
    .reverse_in = CrcReverse::byte,
    .reverse_out = true,
};

/// The final XOR of the reflected CRC-32: one operation the unit has no
/// register for.
constexpr uint32_t crc32_ieee_finish(uint32_t v) { return v ^ 0xFFFFFFFFu; }

/// CRC-8/SMBUS: polynomial 0x07, initial value 0, no reversal - the PEC
/// of SMBus. "123456789" gives 0xF4.
constexpr CrcConfig crc8_smbus_config{
    .polynomial = 0x07u,
    .size = CrcWidth::w8,
    .init = 0u,
};

/// CRC-7/MMC: polynomial 0x09, initial value 0 - the SD card's command
/// CRC. "123456789" gives 0x75.
constexpr CrcConfig crc7_mmc_config{
    .polynomial = 0x09u,
    .size = CrcWidth::w7,
    .init = 0u,
};

// =============================================================================
// The chip's part
// =============================================================================

/// What the driver asks of a chip beside StChip. The unit is one a chip, so
/// nothing here is a template over an instance.
template <typename C>
concept CrcV3Chip = StChip<C> && requires(bool on) {
    { C::regs() } -> std::same_as<CrcV3Regs::Block<typename C::Word>&>;
    /// Its bus clock gate, written and read, and its reset pulse.
    C::bus_clock(on);
    { C::bus_clock() } -> std::same_as<bool>;
    C::reset();
    /// Whether CR has RTYPE_IN, RTYPE_OUT and a REV_OUT of two bits (fact 5).
    { C::has_reverse_type } -> std::convertible_to<bool>;
};

// =============================================================================
// The resource
// =============================================================================

/// The unit: a family's Crc.
template <CrcV3Chip C>
struct CrcV3 {
    CrcV3() = delete;

    using Chip = C;
    using Regs = CrcV3Regs;
    using Cr = Regs::Cr;

    static constexpr bool has_reverse_type = C::has_reverse_type;

    [[gnu::always_inline]] static auto& regs() { return C::regs(); }

    // ---- the bus clock and the reset ------------------------------------------

    static void bus_clock(bool on) { C::bus_clock(on); }
    static bool bus_clock() { return C::bus_clock(); }
    /// Every register back to its reset value (19.5.6), the configuration
    /// with them: the CRC-32/MPEG-2.
    static void reset() {
        C::reset();
        mask_ = crc_width_mask(CrcWidth::w32);
        narrowest_ = 1;
    }

    /// Clock on, then reset. Once, from main().
    static void init() {
        bus_clock(true);
        reset();
    }

    /// Block reset and its clock closed. A DMA channel still feeding the
    /// unit is its owner's to stop first.
    static void release() {
        reset();
        bus_clock(false);
    }

    // ---- configuration (19.4.3, 19.5.3 .. 19.5.5) -----------------------------

    /**
     * Write the whole configuration and START A FRESH CALCULATION. False,
     * nothing written, for a configuration crc_config_valid() refuses.
     * The order is fact 3's: RESET first (no calculation ongoing when the
     * polynomial changes), CR, POL, INIT (whose write loads DR, 19.4.3),
     * and RESET again so the datapath starts from INIT whatever the
     * stores between did. Five word stores.
     */
    static bool configure(const CrcConfig& c) {
        if (!crc_config_valid(c, has_reverse_type)) {
            return false;
        }
        const uint32_t cr = crc_cr_bits(c);
        auto& r = regs();
        r.CR = Cr::reset;
        r.CR = cr;
        r.POL = c.polynomial;
        r.INIT = c.init;
        r.CR = cr | Cr::reset;
        mask_ = crc_width_mask(c.size);
        narrowest_ = crc_narrowest_access(c);
        return true;
    }

    /// Compile-time twin.
    template <CrcConfig c>
    static bool configure() {
        static_assert(crc_config_valid(c, has_reverse_type),
                      "CrcConfig: the polynomial must be odd and fit its width (RM0481 "
                      "19.4.3, 19.5.5); a swap needs a part with RTYPE (the STM32H543/H553, "
                      "19.3) and replaces the bit reversal on its side");
        return configure(c);
    }

    /// CR.RESET alone: DR back to INIT, the configuration left standing.
    static void restart() { regs().CR = regs().CR | Cr::reset; }

    /// The configuration as the registers hold it.
    static CrcWidth width() { return static_cast<CrcWidth>(Cr::polysize.in(regs().CR)); }
    /// The reversals of the bits: none under a swap (fact 5), whose code the
    /// same field holds; control() has it.
    static CrcReverse reverse_in() {
        const uint32_t cr = regs().CR;
        if constexpr (has_reverse_type) {
            if ((cr & Cr::rtype_in) != 0u) {
                return CrcReverse::none;
            }
        }
        return static_cast<CrcReverse>(Cr::rev_in.in(cr));
    }
    static bool reverse_out() {
        const uint32_t cr = regs().CR;
        if constexpr (has_reverse_type) {
            if ((cr & Cr::rtype_out) != 0u) {
                return false;
            }
        }
        return Cr::rev_out.in(cr) != 0u;
    }
    static uint32_t polynomial() { return regs().POL; }
    static uint32_t initial() { return regs().INIT; }
    static uint32_t control() { return regs().CR; }

    // ---- feeding (19.4.3) ----------------------------------------------------

    /// One 32-bit datum: 4 HCLK cycles of computation behind the input
    /// buffer (fact 1).
    [[gnu::always_inline]] static void feed(uint32_t v) { regs().DR = v; }

    /// One right-aligned half-word, 2 HCLK cycles; false and nothing
    /// written where the configuration's narrowest access is a word
    /// (REV_IN word, fact 2; a swapped input, fact 5).
    [[nodiscard, gnu::always_inline]] static bool feed16(uint16_t v) {
        if (narrowest_ > 2u) {
            return false;
        }
        store16(regs().DR, v);
        return true;
    }

    /// One right-aligned byte, 1 HCLK cycle; false and nothing written
    /// under REV_IN half-word or word, or a swapped input (facts 2, 5).
    [[nodiscard, gnu::always_inline]] static bool feed8(uint8_t v) {
        if (narrowest_ > 1u) {
            return false;
        }
        store8(regs().DR, v);
        return true;
    }

    /**
     * A BYTE STREAM, in stream order: the head as bytes up to the first
     * word-aligned address, then words while four bytes remain, assembled
     * big-endian (fact 2), the tail as bytes - 19.4.3's own advice to
     * "minimize the number of write accesses". Every word load is aligned,
     * so the feed runs on a core that has no unaligned load (Cortex-M0+),
     * under the unaligned-access trap of one that has, and from any memory,
     * at the price of one test per call and at most three byte stores for a
     * span that does not start on a word. False, nothing fed, where the
     * configuration admits no byte access (REV_IN half-word or word, a
     * swapped input): feed words there. The loop is a load, a byte reverse
     * and a store per word (docs/st/crc_v3.md, "What it costs").
     */
    [[nodiscard]] static bool feed(std::span<const uint8_t> data) {
        if (narrowest_ != 1u) {
            return false;
        }
        auto* r = &regs();
        C::hold(r);
        const uint8_t* p = data.data();
        size_t n = data.size();
        // The head: bytes until p is word-aligned, at most three.
        size_t head = (uintptr_t{0} - reinterpret_cast<uintptr_t>(p)) & 3u;
        if (head > n) {
            head = n;
        }
        for (size_t i = 0; i < head; ++i) {
            store8(r->DR, *p++);
        }
        n -= head;
        const uint8_t* const quads_end = p + (n & ~static_cast<size_t>(15u));
        const uint8_t* const words_end = p + (n & ~static_cast<size_t>(3u));
        const uint8_t* const end = p + n;
        while (p != quads_end) {   // four words a turn: the branch paid once per 16 bytes
            r->DR = be_word(p);
            r->DR = be_word(p + 4);
            r->DR = be_word(p + 8);
            r->DR = be_word(p + 12);
            p += 16;
        }
        while (p != words_end) {
            r->DR = be_word(p);
            p += 4;
        }
        while (p != end) {
            store8(r->DR, *p++);
        }
        return true;
    }

    /// A run of 32-bit data as data: every word written whole, the
    /// caller owning what its byte order means.
    static void feed(std::span<const uint32_t> data) {
        auto* r = &regs();
        C::hold(r);
        const uint32_t* p = data.data();
        const uint32_t* const quads_end = p + (data.size() & ~static_cast<size_t>(3u));
        const uint32_t* const end = p + data.size();
        while (p != quads_end) {   // four a turn, as the byte stream's loop
            r->DR = p[0];
            r->DR = p[1];
            r->DR = p[2];
            r->DR = p[3];
            p += 4;
        }
        while (p != end) {
            r->DR = *p++;
        }
    }

    // ---- reading ---------------------------------------------------------------

    /// CRC_DR, whole. The chapter does not say what the bits above a narrow
    /// result hold.
    static uint32_t value() { return regs().DR; }
    /// The result of the configured width (19.4.3's least significant bits).
    static uint32_t value_masked() { return regs().DR & mask_; }
    /// The same, with the width read off POLYSIZE.
    static uint32_t value_masked_now() { return regs().DR & crc_width_mask(width()); }
    /// The narrowest access the configuration admits, in bytes (fact 2).
    static uint8_t narrowest_access() { return narrowest_; }

    /// CRC_DR's address, for a memory-to-memory DMA channel (source
    /// incrementing, destination fixed): the CRC has no request line. The
    /// width of the channel's beats is the caller's, and fact 2's rule with
    /// it: nothing refuses a beat narrower than narrowest_access().
    static volatile void* data_address() { return &regs().DR; }

    // ---- the scratch register (19.5.2) ----------------------------------------

    static void scratch(uint32_t v) { regs().IDR = v; }
    static uint32_t scratch() { return regs().IDR; }

private:
    /// Four bytes at a word-aligned address as a big-endian word: one load
    /// and one byte reverse. Written here rather than through util/wire.hpp's
    /// load_be32(), which -Os outlines into a call per word inside the
    /// unrolled loop.
    [[gnu::always_inline]] static uint32_t be_word(const uint8_t* p) {
        uint32_t w;
        __builtin_memcpy(&w, __builtin_assume_aligned(p, 4), 4);
        return __builtin_bswap32(w);
    }

    /// The configured width's mask and narrowest access: remembered, so
    /// value_masked() is one AND and a feed's refusal one compare.
    static inline uint32_t mask_ = 0xFFFF'FFFFu;
    static inline uint8_t narrowest_ = 1;
};

} // namespace brio
