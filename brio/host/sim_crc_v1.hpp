/*
 * sim_crc_v1.hpp
 *
 * ST's CRC calculation unit, version 1, made of RAM: the peripheral that
 * brio/st/crc_v1.hpp drives. Beside it SimCrcFixed, the chip's table that
 * puts the driver on it, and SimCrcNoLine, the same of a chip whose RCC has no
 * reset line for the unit.
 *
 *     using Crc = brio::CrcV1<brio::SimCrcFixed>;
 *     brio::SimCrcFixed::power({.access = 2});          // the machine at time zero
 *     Crc::init();                                      // the driver, unchanged
 *
 * The model is written from the manual (RM0390 chapter 4) and from what was
 * measured where the manual is silent (docs/st/crc_v1.md): CR.RESET lands
 * `landing` cycles after its store, a read before that gives the old running
 * value and a word written before it is lost. It computes the remainder one
 * bit at a time from the polynomial's definition.
 *
 * WHAT IT REPORTS as a breach, beside what the registers' description
 * forbids (brio/host/sim_registers.hpp): any access with the clock gate
 * closed; CRC_DR reached by less than a word (4.4); a word written while a
 * reset is landing, which nothing would report on a chip.
 *
 * WHAT IT DOES NOT DO: the computation takes no time. The bus stalls the
 * write that comes too early (4.3), so no program sees the four cycles but
 * in its own duration.
 */

#pragma once

#include <stdint.h>

#include <string>

#include "host/sim_bus.hpp"
#include "host/sim_chip.hpp"
#include "host/sim_registers.hpp"
#include "st/crc_v1.hpp"
#include "st/regs/crc_v1.hpp"

namespace brio {

class SimCrcV1 {
public:
    using Regs = CrcV1Regs;

    explicit SimCrcV1(const char* name) : regs_(Regs::block, name) { power_on(); }
    SimCrcV1(const SimCrcV1&) = delete;
    SimCrcV1& operator=(const SimCrcV1&) = delete;

    /// The registers as the driver sees them.
    Regs::Block<SimWord> block{};

    /// Cycles from the store of CR.RESET to its effect: two, so that a core
    /// making an access a cycle finds the old value once, as measured.
    uint64_t landing = 2;

    // ---- the RCC's side --------------------------------------------------------

    void bus_clock(bool on) { gate_ = on; }
    bool bus_clock() const { return gate_; }
    void reset() {
        regs_.reset();
        sum_ = Regs::Dr::reg.reset;
        due_ = SimBus::never;
    }
    void power_on() {
        gate_ = false;
        landing = 2;
        reset();
    }

    // ---- the bus's side ----------------------------------------------------------

    uint32_t read(uint32_t offset, uint8_t bytes) {
        if (!open("read")) {
            return 0;
        }
        if (offset != Regs::Dr::reg.offset) {
            return regs_.software_read(offset);
        }
        whole(bytes);
        return sum_;
    }

    void write(uint32_t offset, uint32_t value, uint8_t bytes) {
        if (!open("written")) {
            return;
        }
        if (offset != Regs::Dr::reg.offset) {
            regs_.software_write(offset, value, bytes);
            if (regs_.has(Regs::Cr::reg, Regs::Cr::reset)) {
                regs_.set(Regs::Cr::reg, Regs::Cr::reset, 0);   // "automatically cleared by hardware"
                due_ = SimBus::now() + landing;
            }
            return;
        }
        whole(bytes);
        if (due_ != SimBus::never) {
            regs_.breach("DR written while a reset lands: the word is lost");
            return;
        }
        for (uint8_t i = 32; i-- != 0u;) {
            const bool out = (((sum_ >> 31) ^ (value >> i)) & 1u) != 0u;
            sum_ = (sum_ << 1) ^ (out ? polynomial : 0u);
        }
    }

    uint64_t next() const { return due_; }
    void run() {
        due_ = SimBus::never;
        sum_ = Regs::Dr::reg.reset;
    }

private:
    /// X26 + X23 + X22 + X16 + X12 + X11 + X10 + X8 + X7 + X5 + X4 + X2 + X + 1,
    /// the X32 implied (4.2).
    static constexpr uint32_t polynomial = 1u << 26 | 1u << 23 | 1u << 22 | 1u << 16 | 1u << 12 | 1u << 11 |
                                           1u << 10 | 1u << 8 | 1u << 7 | 1u << 5 | 1u << 4 | 1u << 2 | 1u << 1 | 1u;

    bool open(const char* how) {
        if (!gate_) {
            regs_.breach(std::string(how) + " with the bus clock closed");
        }
        return gate_;
    }
    void whole(uint8_t bytes) {
        if (bytes != 4u) {
            regs_.breach("DR reached by less than a word (4.4)");
        }
    }

    SimRegisters regs_;
    bool gate_ = false;
    uint32_t sum_ = 0;
    uint64_t due_ = SimBus::never;   // when the reset asked for lands
};

/// A chip with one such unit (CrcV1Chip), with a reset line for it or without.
template <bool has_line>
struct SimCrcOne : SimChip {
    static SimCrcV1& model() { return model_; }

    static CrcV1Regs::Block<SimWord>& regs() { return model_.block; }
    static void bus_clock(bool on) {
        SimBus::idle();
        model_.bus_clock(on);
    }
    static bool bus_clock() {
        SimBus::idle();
        return model_.bus_clock();
    }
    static void reset()
        requires has_line
    {
        SimBus::idle();
        model_.reset();
    }

    /// The machine at time zero, the unit on its bus.
    static void power(const SimPace& pace = {}) {
        SimChip::reset(pace);
        model_.power_on();
        SimBus::attach(model_, &model_.block, sizeof model_.block);
    }

private:
    static inline SimCrcV1 model_{"CRC"};
};

using SimCrcFixed = SimCrcOne<true>;
using SimCrcNoLine = SimCrcOne<false>;
static_assert(CrcV1Chip<SimCrcFixed> && CrcV1Chip<SimCrcNoLine>);

} // namespace brio
