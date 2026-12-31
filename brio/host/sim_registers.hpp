/*
 * sim_registers.hpp
 *
 * The registers of a simulated peripheral, kept by its description
 * (util/register.hpp): what each holds after a reset, which bits software
 * may write and how, and when it must leave a field alone. A model of a
 * peripheral holds one of these and writes only what its peripheral does;
 * the rules of the register map come from the same description the driver
 * is written against.
 *
 *     brio::SimRegisters regs{brio::SpiV3Regs::block, "SPI1"};
 *     regs.software_write(offset, value, bytes);     // an access of the driver's, judged
 *     if (regs.has(Cr1::reg, Cr1::spe)) { ... }      // the model's own look
 *     regs.set(Sr::reg, Sr::rxne, true);             // the model's own hand
 *
 * What is a breach (brio/host/sim_bus.hpp), the write performed all the
 * same as silicon performs it: a reserved bit written with anything but
 * its reset value; a field changed while the bit that locks it stands (or
 * while the state that opens it does not, where the write is lost too); a
 * register that is no queue written by less than the word the drivers
 * use. A write to a read-only field is none: the manuals say it does
 * nothing.
 */

#pragma once

#include <stddef.h>
#include <stdint.h>

#include <string>
#include <vector>

#include "host/sim_bus.hpp"
#include "util/register.hpp"

namespace brio {

class SimRegisters {
public:
    SimRegisters(const RegisterBlock& block, std::string instance)
        : block_(&block), instance_(std::move(instance)), word_(block.size / 4u) {
        reset();
    }

    void reset() {
        for (uint32_t& w : word_) {
            w = 0;
        }
        for (uint8_t i = 0; i < block_->register_count; ++i) {
            const Register& r = block_->registers[i];
            for (uint8_t c = 0; c < r.repeat.count; ++c) {
                word_[(r.offset + static_cast<size_t>(c) * r.repeat.stride) / 4u] = r.reset;
            }
        }
    }

    // ---- the model's own access: no rule applies ----------------------------

    uint32_t get(const Register& r, uint8_t copy = 0) const { return word_[index(r, copy)]; }
    uint32_t get(const Register& r, const Field& f, uint8_t copy = 0) const { return f.in(get(r, copy)); }
    bool has(const Register& r, const Field& f, uint8_t copy = 0) const { return (get(r, copy) & f.mask) != 0u; }
    void put(const Register& r, uint32_t word, uint8_t copy = 0) { word_[index(r, copy)] = word; }
    void set(const Register& r, const Field& f, uint32_t value, uint8_t copy = 0) {
        uint32_t& w = word_[index(r, copy)];
        w = (w & ~f.mask) | f.of(value);
    }

    // ---- software's ---------------------------------------------------------

    /// What a read gives: the write-only bits as zero. The caller has
    /// brought the status bits up to date.
    uint32_t software_read(uint32_t offset) const {
        const Register* r = at(offset);
        return r == nullptr ? 0u : word_[offset / 4u] & ~r->bits(Access::w);
    }

    /// Judge a write and perform it, field by field as the description
    /// says. A `port` field is left to the caller: the queue behind it is the
    /// model's.
    void software_write(uint32_t offset, uint32_t value, uint8_t bytes) {
        const Register* r = at(offset);
        if (r == nullptr) {
            breach("offset " + std::to_string(offset) + " written, where no register is described");
            return;
        }
        const bool queue = r->bits(Access::port) != 0u;
        if (bytes != 4u && !queue) {
            breach(std::string(r->name) + " written " + std::to_string(bytes) + " bytes wide");
        }
        uint32_t& word = word_[offset / 4u];
        if (!queue && ((value ^ r->reset) & ~r->defined()) != 0u) {
            breach(std::string(r->name) + " written with a reserved bit moved from its reset value");
        }
        uint32_t next = word;
        for (uint8_t i = 0; i < r->field_count; ++i) {
            const Field& f = r->fields[i];
            const uint32_t given = value & f.mask;
            const uint32_t held = word & f.mask;
            switch (f.access) {
                case Access::rw:
                case Access::w:
                    if (given != held && locked(f, *r, offset)) {
                        breach(std::string(r->name) + "." + f.name + " changed with " + f.lock->name +
                               (f.lock->opens ? " clear" : " set"));
                        if (f.lock->opens) {
                            break;   // the block takes no such write
                        }
                    }
                    next = (next & ~f.mask) | given;
                    break;
                case Access::rc_w0:
                    next &= ~f.mask | given;
                    break;
                case Access::rc_w1:
                    next &= ~given;
                    break;
                case Access::rs:
                    next |= given;
                    break;
                case Access::t:
                    next ^= given;
                    break;
                case Access::r:
                case Access::port:
                    break;
            }
        }
        word = next;
    }

    void breach(const std::string& what) const { SimBus::breach(instance_ + ": " + what); }
    const std::string& instance() const { return instance_; }

private:
    size_t index(const Register& r, uint8_t copy) const {
        return (r.offset + static_cast<size_t>(copy) * r.repeat.stride) / 4u;
    }
    const Register* at(uint32_t offset) const {
        for (uint8_t i = 0; i < block_->register_count; ++i) {
            const Register& r = block_->registers[i];
            for (uint8_t c = 0; c < r.repeat.count; ++c) {
                if (offset == r.offset + static_cast<uint32_t>(c) * r.repeat.stride) {
                    return &r;
                }
            }
        }
        return nullptr;
    }
    /// Whether a field's lock stands: the bit that locks it is set, or the
    /// bits that open it are not all set. A copy of a repeated register is
    /// locked by the same copy of the register its lock names, when that one is
    /// repeated at the same step (a DMA channel's registers under that
    /// channel's enable).
    bool locked(const Field& f, const Register& r, uint32_t offset) const {
        if (f.lock == nullptr) {
            return false;
        }
        uint32_t from = f.lock->offset;
        const Register* holder = at(from);
        if (holder != nullptr && holder->repeat.count > 1u && holder->repeat.stride == r.repeat.stride) {
            from += offset - r.offset;
        }
        const uint32_t standing = word_[from / 4u] & f.lock->mask;
        return f.lock->opens ? standing != f.lock->mask : standing != 0u;
    }

    const RegisterBlock* block_;
    std::string instance_;
    std::vector<uint32_t> word_;
};

} // namespace brio
