/*
 * crc_v1.hpp
 *
 * ST's CRC calculation unit, version 1, for a program that wants a 32-bit
 * checksum over a block of memory computed by the hardware: `Crc`, a
 * monostate resource (a class of static members standing for the one unit
 * the chip has) over the whole chapter - which is three registers and no
 * options at all. The smallest use:
 *
 *     brio::Crc::init();                       // the gate, then a reset
 *     const uint32_t sum = brio::Crc::compute(words, count);
 *
 * The STM32F4 carries this version, in four manuals that describe it in the
 * same words (chapter 4 of RM0390, RM0090, RM0383 and RM0386), so the
 * section numbers below are any of theirs. So do WCH's CH32V203 and CH32V303
 * (CH32FV2x_V3xRM chapter 5), whose unit has no reset line. The version with a programmable
 * polynomial is another design and another driver, brio/st/crc_v3.hpp. What
 * the chip decides around the unit - its address and its clock gate - comes
 * from the chip's table, the parameter `C` (CrcV1Chip); a program includes
 * its family's crc.hpp, which gives the driver the name Crc.
 *
 * Who calls what. Every verb is a few register accesses, callable from
 * main, an active object's handler or an interrupt handler; none masks
 * interrupts, and the one that waits is reset() (with init() and
 * compute(), which call it), for at most `reset_spins` extra reads of
 * CRC_DR. A word array handed to feed() or compute() is read during the
 * call and free when it returns. The running result lives in the unit
 * and nothing guards it: two contexts checksumming at once corrupt each
 * other's answer with no flag to show for it, and there is nothing in the
 * silicon to arbitrate with. A program that checksums from an interrupt as
 * well as from the loop owns the arrangement (a critical section around the
 * run, or the unit reserved for one context).
 *
 * What this block is. A hardware CRC-32 with the Ethernet polynomial
 * 0x04C11DB7 wired in: no polynomial register, no initial-value register,
 * no reversal and no final XOR. What it computes is therefore exactly one
 * function, the one catalogued as CRC-32/MPEG-2: initial value 0xFFFFFFFF,
 * most significant bit first, no reflection of input or output, no final
 * inversion. `crc32_ethernet()` is that same function in constexpr C++ and
 * lives in util/crc.hpp, beside the CRC-16 the records use, because more
 * than one target carries a block with this one polynomial wired in.
 *
 * Five facts that shape the file.
 *
 * 1. The data register is the operation. One register, CRC_DR: a write
 *    feeds a 32-bit word into the calculator, a read returns the running
 *    result. There is no start bit and no ready flag - "the write
 *    operation is stalled until the end of the CRC computation" (4.3), so
 *    back-to-back writes and a read right after a write are correct by
 *    construction, and the four AHB cycles the computation takes are paid
 *    by the bus and not by a poll.
 *
 * 2. A word is the grain, and the program decides its byte order. 4.3:
 *    "CRC computation is done on the whole 32-bit data word, and not byte
 *    per byte", and 4.4 adds that the registers "have to be accessed by
 *    words (32 bits)", so a byte stream has no direct answer here.
 *    `word_be()` packs four bytes most-significant-first, which is the
 *    packing that makes the unit's result equal CRC-32/MPEG-2 over those
 *    bytes in that order; a stream whose length is not a multiple of four
 *    is the caller's to pad, and the padding is part of the checksum's
 *    definition.
 *
 * 3. The reset bit is the only control - and it is not instant. CRC_CR has
 *    one bit, RESET, which clears itself and puts CRC_DR back to 0xFFFFFFFF
 *    (4.4.3). There is nothing else to configure, so `reset()` is what
 *    starts every checksum and `init()` is the clock gate plus that. What
 *    the chapter does not say, and a bench measured, is that the reset takes
 *    effect a few cycles after the store: a read of CRC_DR in the next
 *    instruction returns the old running value, and a word written in the
 *    next instruction is swallowed. `reset()` therefore waits for the
 *    initial value to appear before it returns.
 *
 * 4. CRC_IDR is not part of the checksum. Eight bits of storage that the
 *    RESET bit deliberately does not touch (4.3, 4.4.2) - the block's one
 *    piece of state a program can use to remember something across a
 *    checksum. The peripheral's RCC reset line clears it, which is the
 *    difference between `reset()` and `reset_block()`; on a chip whose RCC
 *    has no such line there is no `reset_block()`, and the byte stays until
 *    a reset of the system.
 *
 * 5. No interrupt, no DMA request, no event: a bulk checksum is a loop of
 *    stores and nothing else. What a DMA channel can do is memory-to-memory
 *    into CRC_DR, at data_address(), with the destination not incremented.
 */

#pragma once

#include <stddef.h>
#include <stdint.h>

#include <concepts>

#include "st/chip.hpp"
#include "st/regs/crc_v1.hpp"
#include "util/crc.hpp"
#include "util/register.hpp"

namespace brio {

/// Four bytes as the word that makes the unit's answer the byte stream's:
/// `b0` is the first byte of the stream and the word's most significant.
constexpr uint32_t word_be(uint8_t b0, uint8_t b1, uint8_t b2, uint8_t b3) {
    return (static_cast<uint32_t>(b0) << 24) | (static_cast<uint32_t>(b1) << 16) |
           (static_cast<uint32_t>(b2) << 8) | static_cast<uint32_t>(b3);
}

/// What the driver asks of a chip beside StChip. The unit is one a chip, so
/// nothing here is a template over an instance.
template <typename C>
concept CrcV1Chip = StChip<C> && requires(bool on) {
    { C::regs() } -> std::same_as<CrcV1Regs::Block<typename C::Word>&>;
    /// Its bus clock gate, written and read.
    C::bus_clock(on);
    { C::bus_clock() } -> std::same_as<bool>;
    /// And reset(), a pulse of its reset line, where the chip has one: it
    /// gives the driver its reset_block().
};

/// The unit: a family's Crc.
template <CrcV1Chip C>
struct CrcV1 {
    CrcV1() = delete;

    using Chip = C;
    using Regs = CrcV1Regs;

    [[gnu::always_inline]] static auto& regs() { return C::regs(); }

    /// Every verb below needs the gate open: with it shut the unit does not
    /// answer.
    static void clock(bool on) { C::bus_clock(on); }
    static bool clock() { return C::bus_clock(); }

    /// The gate open and the calculator at its initial value - what a
    /// program calls once before its first checksum. Waits as reset()
    /// does, and discards its count.
    static void init() {
        clock(true);
        (void)reset();
    }

    /// How many extra reads of CRC_DR `reset()` will spend waiting for the
    /// reset to land before it gives up. A bound and not an expectation:
    /// the measured cost is one.
    static constexpr uint8_t reset_spins = 8;

    /**
     * CRC_CR.RESET (4.4.3): CRC_DR back to 0xFFFFFFFF, CRC_IDR left alone.
     * The bit clears itself, so the store is a plain one and never a
     * read-modify-write.
     *
     * The reset is not instant (fact 3), so the verb waits, by reading CRC_DR
     * until it shows the initial value, and returns the number of extra reads
     * that took: a figure a caller can ignore. The wait is bounded by
     * `reset_spins`: a return equal to it means the initial value had not
     * appeared when the bound ran out, and the verb returns regardless.
     * Over a running result that is already 0xFFFFFFFF the first read ends
     * the wait: that read is as long as the reset was measured to take.
     */
    static uint8_t reset() {
        regs().CR = Regs::Cr::reset;
        uint8_t spins = 0;
        while (regs().DR != crc32_ethernet_init) {
            if (++spins >= reset_spins) {
                break;
            }
        }
        return spins;
    }

    /// The peripheral's RCC reset line: the whole block to its reset state,
    /// CRC_IDR included, which `reset()` does not do.
    static void reset_block()
        requires requires { C::reset(); }
    {
        C::reset();
    }

    // ---- the calculation (4.3) -----------------------------------------------

    /// One 32-bit word into the calculator. The store stalls until the
    /// computation is done, so there is nothing to wait for and nothing to
    /// poll - the next store or the next read is already correct.
    [[gnu::always_inline]] static void feed(uint32_t word) { regs().DR = word; }

    /// A run of words, in order. `count == 0` leaves the running value
    /// alone, which is what makes an empty message's checksum the initial
    /// value.
    static void feed(const uint32_t* words, size_t count) {
        auto* r = &regs();
        C::hold(r);
        for (size_t i = 0; i < count; ++i) {
            r->DR = words[i];
        }
    }

    /// Four bytes as one word, most significant first (see `word_be`).
    static void feed_bytes(uint8_t b0, uint8_t b1, uint8_t b2, uint8_t b3) {
        regs().DR = word_be(b0, b1, b2, b3);
    }

    /// The running result. Reading does not consume it: the next `feed()`
    /// continues from here, which is what lets a checksum be taken in
    /// pieces.
    static uint32_t value() { return regs().DR; }

    /// A whole checksum in one call: reset, feed, read. `words` is read
    /// during the call only; the wait is reset()'s.
    static uint32_t compute(const uint32_t* words, size_t count) {
        (void)reset();
        feed(words, count);
        return value();
    }

    /**
     * The same over a byte array whose length the compiler knows, four bytes
     * a word, the first the most significant (word_be). A length that is not
     * a whole number of words does not compile: the unit has no byte grain
     * (fact 2), and padding is part of what a checksum means.
     */
    template <size_t N>
    static uint32_t compute_bytes(const uint8_t (&bytes)[N]) {
        static_assert(N % 4u == 0u,
                      "brio Crc: the unit takes whole 32-bit words and has no byte grain "
                      "(RM0390 4.3), so a byte run must be a multiple of four: pad it, or use "
                      "util/crc.hpp's crc32_ethernet_bytes() in software");
        (void)reset();
        for (size_t i = 0; i < N; i += 4u) {
            feed_bytes(bytes[i], bytes[i + 1u], bytes[i + 2u], bytes[i + 3u]);
        }
        return value();
    }

    /// CRC_DR's address, for a memory-to-memory DMA channel (source
    /// incrementing, destination fixed, beats of a word).
    static volatile void* data_address() { return &regs().DR; }

    // ---- the scratch register (4.4.2) -----------------------------------------

    /// CRC_IDR, eight bits of general-purpose storage in the peripheral,
    /// written and read by the word as 4.4 asks. It survives `reset()` by
    /// design and dies with `reset_block()`.
    static void idr(uint8_t v) { regs().IDR = v; }
    static uint8_t idr() { return static_cast<uint8_t>(Regs::Idr::idr.in(regs().IDR)); }
};

} // namespace brio
