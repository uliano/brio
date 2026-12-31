/*
 * register.hpp
 *
 * The words a peripheral's registers are described in: a field, a
 * register, a block of registers, and the two ways to reach one (a word
 * of memory-mapped silicon here, a word of a model on the host).
 *
 * A driver for a peripheral that several chips carry is written against a
 * DESCRIPTION of that peripheral, one file per version of the hardware
 * (brio/st/regs/spi_v3.hpp is the model to read): which registers there
 * are, at which offsets, what each holds after a reset, and for each field
 * its position, its width, what software may do to it and when it must
 * leave it alone. The description is data, and four readers use the same
 * one:
 *
 *  - the driver, for every bit it writes or tests:
 *
 *        regs().CR1 = regs().CR1 | Cr1::spe;             // one bit set
 *        if ((regs().SR & Sr::rxne) != 0u) { ... }       // one bit tested
 *        regs().CR1 = cr1 | Cr1::br.of(3);               // a value placed in its field
 *        const uint32_t level = Sr::frlvl.in(regs().SR); // a field read out of a word
 *
 *  - the host's model of the peripheral (brio/host/sim_registers.hpp),
 *    which keeps the reset values and the access rules and reports a
 *    driver that breaks one;
 *  - the bench suite, which reads the same reset values and the same
 *    writable bits back from the silicon;
 *  - the comparison with the vendor's own files (test/st_registers), which
 *    holds every field against the device headers and the SVD files.
 *
 * Everything here is a compile-time constant. A Field converts to its mask
 * at compile time and is never an object in memory: naming one in an
 * expression costs what the vendor's macro costs. of() and in() are
 * a shift and a mask. The four narrow accesses (load8, load16, store8,
 * store16) and touch() are one bus access each. Any context may use any
 * of it; nothing waits and nothing masks interrupts.
 */

#pragma once

#include <stddef.h>
#include <stdint.h>

namespace brio {

/// What software may do to a field, in the letters the reference manuals
/// print under each bit.
enum class Access : uint8_t {
    rw,      ///< written and read back
    r,       ///< read only: a write changes nothing
    w,       ///< write only: it reads as zero
    rc_w0,   ///< set by the hardware, cleared by writing 0; writing 1 changes nothing
    rc_w1,   ///< set by the hardware, cleared by writing 1; writing 0 changes nothing
    rs,      ///< set by writing 1, cleared by the hardware; writing 0 changes nothing
    t,       ///< inverted by writing 1; writing 0 changes nothing
    port,    ///< a door to a queue: what is read is not what was written
};

/// When software must leave a field alone: while any bit of `mask` stands
/// in the register at `offset`. Most peripherals freeze their
/// configuration under their enable bit, and the manual says so field by
/// field; the field's description carries the same rule. A block may turn it
/// round, its configuration open only while a mode of its own stands: there
/// `opens` is set, the field is writable while EVERY bit of `mask` stands, and
/// a write outside that state is lost.
struct Lock {
    const char* name;    ///< the bit that locks (or opens), as the manual spells it
    uint16_t offset;
    uint32_t mask;
    bool opens = false;
};

/// One field of a register: where it is, what software may do to it, what
/// locks it.
struct Field {
    const char* name;    ///< as the manual spells it, without the register's name
    uint8_t pos;
    uint8_t width;
    Access access;
    const Lock* lock;    ///< null: writable at any time
    uint32_t mask;

    consteval Field(const char* field_name, uint8_t position, uint8_t bits = 1, Access how = Access::rw,
                    const Lock* locked = nullptr)
        : name(field_name), pos(position), width(bits), access(how), lock(locked),
          mask((bits >= 32u ? 0xFFFF'FFFFu : ((1u << bits) - 1u)) << position) {}
    consteval Field(const char* field_name, uint8_t position, uint8_t bits, const Lock& locked)
        : Field(field_name, position, bits, Access::rw, &locked) {}

    /// The field's mask, where an expression wants a word.
    consteval operator uint32_t() const { return mask; }

    /// `value` placed in the field, what does not fit cut off.
    [[gnu::always_inline]] constexpr uint32_t of(uint32_t value) const { return (value << pos) & mask; }
    /// The field's value in a word read from its register.
    [[gnu::always_inline]] constexpr uint32_t in(uint32_t word) const { return (word & mask) >> pos; }
};

/// A register the block repeats (a DMA's channels, a timer's captures):
/// `count` copies, `stride` bytes apart, numbered from `first` in the
/// manual's names.
struct Repeat {
    uint8_t count = 1;
    uint16_t stride = 0;
    uint8_t first = 1;
};

/// One register: its place in the block, what it holds after a reset, and
/// its fields. The bits no field names are reserved: software leaves them
/// at their reset value.
struct Register {
    const char* name;
    uint16_t offset;
    uint32_t reset;
    const Field* fields;
    uint8_t field_count;
    Repeat repeat;
    /// Null, or which reading of a register already described this one is:
    /// a register whose bits mean two things by a mode set elsewhere (a
    /// timer's capture and compare modes) is described once per meaning.
    const char* view;

    template <size_t N>
    consteval Register(const char* register_name, uint16_t at, uint32_t after_reset, const Field (&list)[N],
                       Repeat copies = {}, const char* second_view = nullptr)
        : name(register_name), offset(at), reset(after_reset), fields(list), field_count(N), repeat(copies),
          view(second_view) {}

    /// The bits of every field software may use in this way.
    constexpr uint32_t bits(Access how) const {
        uint32_t m = 0;
        for (uint8_t i = 0; i < field_count; ++i) {
            m |= fields[i].access == how ? fields[i].mask : 0u;
        }
        return m;
    }
    /// The bits some field names; the rest is reserved.
    constexpr uint32_t defined() const {
        uint32_t m = 0;
        for (uint8_t i = 0; i < field_count; ++i) {
            m |= fields[i].mask;
        }
        return m;
    }
};

/// A whole block: its registers, in the order of their offsets, and how
/// many bytes they span.
struct RegisterBlock {
    const char* name;    ///< the version's name: "spi_v3"
    const Register* registers;
    uint8_t register_count;
    uint16_t size;

    template <size_t N>
    consteval RegisterBlock(const char* block_name, uint16_t bytes, const Register (&list)[N])
        : name(block_name), registers(list), register_count(N), size(bytes) {}
};

/// Whether a description is one a register block can have: no two fields
/// of a register overlap, every field fits its 32 bits, every offset is a
/// word's inside the block, and no two registers sit at one offset but as
/// two views of it. A description asserts it beside its RegisterBlock.
consteval bool well_formed(const RegisterBlock& block) {
    for (uint8_t i = 0; i < block.register_count; ++i) {
        const Register& r = block.registers[i];
        uint32_t seen = 0;
        for (uint8_t f = 0; f < r.field_count; ++f) {
            const Field& x = r.fields[f];
            if (x.width == 0u || x.pos + x.width > 32u || (seen & x.mask) != 0u) {
                return false;
            }
            seen |= x.mask;
        }
        if (r.repeat.count == 0u || (r.repeat.count > 1u && r.repeat.stride == 0u)) {
            return false;
        }
        for (uint8_t c = 0; c < r.repeat.count; ++c) {
            const uint32_t at = r.offset + static_cast<uint32_t>(c) * r.repeat.stride;
            if (at % 4u != 0u || at + 4u > block.size) {
                return false;
            }
            bool described = false;
            for (uint8_t j = 0; j < i; ++j) {
                const Register& before = block.registers[j];
                for (uint8_t k = 0; k < before.repeat.count; ++k) {
                    described = described || at == before.offset + static_cast<uint32_t>(k) * before.repeat.stride;
                }
            }
            if (described != (r.view != nullptr)) {
                return false;
            }
        }
    }
    return true;
}

// ---- the silicon's word ---------------------------------------------------------

/// One memory-mapped register. A description's `Block<Word>` template is
/// laid over a peripheral's base address with this word, and over a model
/// with the model's.
using MmioWord = volatile uint32_t;

/// The block of registers at a base address.
template <typename Block>
[[gnu::always_inline]] inline Block& block_at(uintptr_t base) {
    return *reinterpret_cast<Block*>(base);
}

/// A register reached by a byte or a half-word access, where the width of
/// the access means something to the peripheral (a data register whose
/// queue takes one frame or two). The address goes through an integer: the
/// narrow access is asked of the bus, not of the C++ object.
[[gnu::always_inline]] inline uint8_t load8(MmioWord& word) {
    return *reinterpret_cast<volatile uint8_t*>(reinterpret_cast<uintptr_t>(&word));
}
[[gnu::always_inline]] inline uint16_t load16(MmioWord& word) {
    return *reinterpret_cast<volatile uint16_t*>(reinterpret_cast<uintptr_t>(&word));
}
[[gnu::always_inline]] inline void store8(MmioWord& word, uint8_t value) {
    *reinterpret_cast<volatile uint8_t*>(reinterpret_cast<uintptr_t>(&word)) = value;
}
[[gnu::always_inline]] inline void store16(MmioWord& word, uint16_t value) {
    *reinterpret_cast<volatile uint16_t*>(reinterpret_cast<uintptr_t>(&word)) = value;
}

/// A read made for what it does, its value dropped: the sequences that clear
/// a flag by reading a register. (Naming a volatile reference in a void
/// expression reads nothing, which is why this is a verb.)
[[gnu::always_inline]] inline void touch(MmioWord& word) {
    [[maybe_unused]] const uint32_t dropped = word;
}

} // namespace brio
