/*
 * sim_crc_v3.hpp
 *
 * ST's CRC calculation unit, version 3, made of RAM: the peripheral that
 * brio/st/crc_v3.hpp drives. Beside it SimCrc, the chip's table that puts
 * the driver on it.
 *
 *     using Crc = brio::CrcV3<brio::SimCrc<>>;
 *     brio::SimCrc<>::power({.access = 2});             // the machine at time zero
 *     Crc::init();                                      // the driver, unchanged
 *
 * The model is written from the manual (RM0481 chapter 19, whose text is
 * RM0444's chapter 14 and RM0440's chapter 16 but for the swaps) over the
 * register description the driver uses. It computes the remainder one bit at
 * a time from the definition: the register shifted left, the bit that leaves
 * it added to the bit that comes in, the polynomial subtracted when the sum
 * is one. It shares no code with the driver, which computes nothing, nor
 * with the suite, whose judge is another writing of the same definition.
 *
 * WHAT IT REPORTS as a breach, beside what the registers' description
 * forbids (brio/host/sim_registers.hpp): any access with the clock gate
 * closed; the polynomial or its size changed while a calculation is ongoing,
 * that is with data fed since the last reset or read of CRC_DR (19.4.3); data
 * fed under an even polynomial (19.4.3) or one wider than its size (19.5.5);
 * a byte or a half-word fed under a reversal wider than itself; a narrow
 * access under RTYPE_IN, which is "ignored"; one of the bits 8 to 10 of
 * CRC_CR written on a part that has not got them (19.3).
 *
 * WHAT IT CHOOSES where the manual is silent, each time against the driver:
 * the bits of CRC_DR above a narrow result read as ones; a byte or a
 * half-word under a wider reversal feeds as many zero bits, as the
 * STM32H562 was measured to do (docs/st/crc_v3.md).
 *
 * WHAT IT DOES NOT DO: the computation takes no time. The bus stalls a write
 * the input buffer has no room for and a read that comes too early (19.4.3),
 * so no program sees the cycles but in its own duration.
 *
 * The static state of SimCrc is one machine; power() first in every test.
 */

#pragma once

#include <stdint.h>

#include <string>

#include "host/sim_bus.hpp"
#include "host/sim_chip.hpp"
#include "host/sim_registers.hpp"
#include "st/crc_v3.hpp"
#include "st/regs/crc_v3.hpp"

namespace brio {

class SimCrcV3 {
public:
    using Regs = CrcV3Regs;
    using Cr = Regs::Cr;

    SimCrcV3(const char* name, bool with_swaps) : has_swaps(with_swaps), regs_(Regs::block, name) { power_on(); }
    SimCrcV3(const SimCrcV3&) = delete;
    SimCrcV3& operator=(const SimCrcV3&) = delete;

    const bool has_swaps;

    /// The registers as the driver sees them.
    Regs::Block<SimWord> block{};

    // ---- what a test may ask -------------------------------------------------

    /// Stores to CRC_DR since power_on(), by their width in bytes.
    struct Counts {
        uint32_t words = 0;
        uint32_t halves = 0;
        uint32_t bytes = 0;
    };
    const Counts& counts() const { return counts_; }

    // ---- the RCC's side --------------------------------------------------------

    void bus_clock(bool on) { gate_ = on; }
    bool bus_clock() const { return gate_; }
    void reset() {
        regs_.reset();
        load();
    }
    void power_on() {
        gate_ = false;
        reset();
        counts_ = {};
    }

    // ---- the bus's side ----------------------------------------------------------

    uint32_t read(uint32_t offset, uint8_t bytes) {
        if (!open("read")) {
            return 0;
        }
        if (offset != Regs::Dr::reg.offset) {
            return regs_.software_read(offset);
        }
        ongoing_ = false;
        const uint32_t value = result();
        return bytes == 4u ? value : value & ((1u << (8u * bytes)) - 1u);
    }

    void write(uint32_t offset, uint32_t value, uint8_t bytes) {
        if (!open("written")) {
            return;   // the store is lost (RM0444 5.2.17)
        }
        if (offset == Regs::Dr::reg.offset) {
            feed(value, bytes);
            return;
        }
        if (offset == Regs::Cr::reg.offset) {
            control(value, bytes);
            return;
        }
        const uint32_t before = regs_.get(Regs::Pol::reg);
        regs_.software_write(offset, value, bytes);
        if (offset == Regs::Init::reg.offset) {
            load();   // 19.4.3: DR "is automatically initialized upon CRC_INIT register write access"
        } else if (regs_.get(Regs::Pol::reg) != before) {
            polynomial_moved();
        }
    }

    uint64_t next() const { return SimBus::never; }
    void run() {}

private:
    uint8_t width() const {
        switch (regs_.get(Cr::reg, Cr::polysize)) {
            case 0: return 32;
            case 1: return 16;
            case 2: return 8;
            default: return 7;
        }
    }
    uint32_t mask() const { return width() == 32u ? 0xFFFF'FFFFu : (1u << width()) - 1u; }

    bool open(const char* how) {
        if (!gate_) {
            regs_.breach(std::string(how) + " with the bus clock closed");
        }
        return gate_;
    }
    void load() {
        sum_ = regs_.get(Regs::Init::reg) & mask();
        ongoing_ = false;
    }
    void polynomial_moved() {
        if (ongoing_) {
            regs_.breach("the polynomial changed during a calculation (19.4.3)");
            sum_ = ~sum_ & mask();   // no number the chapter promises
        }
    }

    void control(uint32_t value, uint8_t bytes) {
        constexpr uint32_t swap_bits = Cr::rtype_in | Cr::rtype_out | (2u << Cr::rev_out.pos);
        if (!has_swaps && (value & swap_bits) != 0u) {
            regs_.breach("CR written with a bit of the swaps, which this part has not got (19.3)");
            value &= ~swap_bits;
        }
        const uint32_t before = regs_.get(Cr::reg, Cr::polysize);
        regs_.software_write(Cr::reg.offset, value, bytes);
        if (regs_.has(Cr::reg, Cr::reset)) {
            regs_.set(Cr::reg, Cr::reset, 0);   // "automatically cleared by hardware"
            load();
        } else if (regs_.get(Cr::reg, Cr::polysize) != before) {
            polynomial_moved();
            sum_ &= mask();
        }
    }

    /// `bits` of `v`, the first last.
    static uint32_t turned(uint32_t v, uint8_t bits) {
        uint32_t out = 0;
        for (uint8_t i = 0; i < bits; ++i) {
            out |= ((v >> i) & 1u) << (bits - 1u - i);
        }
        return out;
    }
    /// The bits of a datum of `bits`, turned round in groups of `group`.
    static uint32_t turned_by(uint32_t v, uint8_t bits, uint8_t group) {
        uint32_t out = 0;
        for (uint8_t at = 0; at < bits; at = static_cast<uint8_t>(at + group)) {
            const uint32_t part = group == 32u ? v : (v >> at) & ((1u << group) - 1u);
            out |= turned(part, group) << at;
        }
        return out;
    }
    static uint32_t half_words_swapped(uint32_t v) { return (v << 16) | (v >> 16); }
    static uint32_t bytes_swapped(uint32_t v) {
        return (v << 24) | ((v & 0xFF00u) << 8) | ((v >> 8) & 0xFF00u) | (v >> 24);
    }

    void feed(uint32_t value, uint8_t bytes) {
        ++(bytes == 4u ? counts_.words : bytes == 2u ? counts_.halves : counts_.bytes);
        const uint32_t pol = regs_.get(Regs::Pol::reg);
        if ((pol & 1u) == 0u) {
            regs_.breach("data fed under an even polynomial (19.4.3)");
        }
        if ((pol & ~mask()) != 0u) {
            regs_.breach("data fed under a polynomial wider than its size (19.5.5)");
        }
        const uint8_t bits = static_cast<uint8_t>(8u * bytes);
        const uint32_t rev = regs_.get(Cr::reg, Cr::rev_in);
        if (regs_.has(Cr::reg, Cr::rtype_in)) {
            if (bytes != 4u) {
                regs_.breach("DR written by less than a word under RTYPE_IN: ignored (19.4.3)");
                return;
            }
            value = rev == 1u ? half_words_swapped(value) : rev == 2u ? bytes_swapped(value) : value;
        } else if (rev != 0u) {
            const uint8_t group = static_cast<uint8_t>(4u << rev);   // 8, 16, 32
            if (group > bits) {
                regs_.breach("DR written by less than the reversal turns");
                value = 0;
            } else {
                value = turned_by(value, bits, group);
            }
        }
        ongoing_ = true;
        const uint8_t top = static_cast<uint8_t>(width() - 1u);
        for (uint8_t i = bits; i-- != 0u;) {
            const bool out = (((sum_ >> top) ^ (value >> i)) & 1u) != 0u;
            sum_ = (sum_ << 1) & mask();
            if (out) {
                sum_ ^= pol & mask();
            }
        }
    }

    uint32_t result() const {
        uint32_t value = sum_;
        const uint32_t rev = regs_.get(Cr::reg, Cr::rev_out);
        if (regs_.has(Cr::reg, Cr::rtype_out)) {
            value = rev == 1u ? half_words_swapped(value) : rev == 2u ? bytes_swapped(value) : value;
            return value;
        }
        if (rev == 1u) {
            value = turned(value, width());
        }
        return value | ~mask();
    }

    SimRegisters regs_;
    bool gate_ = false;
    bool ongoing_ = false;   // data fed since the last reset or read
    uint32_t sum_ = 0;
    Counts counts_{};
};

/// A chip with one such unit (CrcV3Chip): `swaps` as the STM32H543 has them.
template <bool swaps = false>
struct SimCrc : SimChip {
    static SimCrcV3& model() { return model_; }

    static CrcV3Regs::Block<SimWord>& regs() { return model_.block; }
    static void bus_clock(bool on) {
        SimBus::idle();
        model_.bus_clock(on);
    }
    static bool bus_clock() {
        SimBus::idle();
        return model_.bus_clock();
    }
    static void reset() {
        SimBus::idle();
        model_.reset();
    }
    static constexpr bool has_reverse_type = swaps;

    /// The machine at time zero, the unit on its bus.
    static void power(const SimPace& pace = {}, const SimDmaPace& dma = {}) {
        SimChip::reset(pace, dma);
        model_.power_on();
        SimBus::attach(model_, &model_.block, sizeof model_.block);
    }

private:
    static inline SimCrcV3 model_{"CRC", swaps};
};

static_assert(CrcV3Chip<SimCrc<false>> && CrcV3Chip<SimCrc<true>>);

} // namespace brio
