/*
 * sim_gpio_v2.hpp
 *
 * ST's GPIO port, version 2, made of RAM: the registers brio/st/gpio_v2.hpp
 * drives, acting on the simulated pads and wires (brio/host/sim_pads.hpp),
 * so that a pin configured by the real driver pulls, drives and reads a wire
 * on a PC. Beside it SimGpio, the chip's table that puts the driver on a few
 * such ports.
 *
 *     using Chip = brio::SimGpio<brio::sim_gpio_analog>;
 *     using Led = brio::GpioV2Pin<Chip, 'C', 6>;
 *     Chip::reset({.access = 2});                       // the machine at time zero
 *     brio::SimPads::join({'C', 6}, {'A', 3});          // the jumper
 *     Led::output(true);                                // the driver, unchanged
 *     CHECK(brio::SimPads::level({'A', 3}));
 *
 * The model is written from the manual (RM0481 chapter 13 and the same
 * chapter of the RM0440, RM0444 and RM0090) over the register description
 * the driver uses. The wires stay SimPads': the port says what each of its
 * pads does, and reads IDR off the wire. A peripheral's model reaches a pad
 * by SimPads::route(), as it does under the pads of sim_chip.hpp.
 *
 * WHAT IT REPORTS as a breach, beside what the registers' description
 * forbids (brio/host/sim_registers.hpp):
 *
 *  - an access with the port's clock off: a store is lost, a load reads 0;
 *  - a pull of the reserved code 3 (13.4.4), and a pad put in analog mode with
 *    a pull still on, a combination table 36 of the RM0090 calls reserved. A
 *    pull written while the pad is still analog is none, since the manual's
 *    own order writes the mode last (13.3.2): at_rest() finds the ones left
 *    standing;
 *  - a pad the package does not bond moved from its reset value (13.4);
 *  - a bit of HSLVR set, which with a supply above 2.7 V "may be destructive"
 *    (13.4.12);
 *  - an access where this chip's port has no register: BRR, HSLVR, SECCFGR.
 *
 * A write to a frozen pad's field is none: the manual says it does nothing,
 * and the suite makes one to see that.
 *
 * WHAT IT DOES NOT DO: a pad's slew, whose class is only kept; the input's
 * delay of an AHB cycle or two; the pull-down the STM32H5 can keep in analog
 * mode (13.3.11); SECCFGR, which reads 0 as with TrustZone off.
 */

#pragma once

#include <stddef.h>
#include <stdint.h>

#include <array>
#include <string>

#include "host/sim_bus.hpp"
#include "host/sim_chip.hpp"
#include "host/sim_pads.hpp"
#include "host/sim_registers.hpp"
#include "st/gpio_v2.hpp"
#include "st/regs/gpio_v2.hpp"

namespace brio {

/// What tells one chip's ports from another's.
struct SimGpioKind {
    bool has_brr;
    bool has_hslvr;
    bool sel_asks_bonding;      ///< whether PinSel::valid() asks for the bonding
    uint16_t dead_battery;      ///< port B's pads that hold a Type-C pull-down after a reset
    GpioV2Reset a, b, other;    ///< the configuration after a reset: ports A and B, and every other
};

/// A port as the STM32H5 has it, and one as the STM32F4 has it: the two ends
/// of the version.
inline constexpr SimGpioKind sim_gpio_analog{.has_brr = true,
                                             .has_hslvr = true,
                                             .sel_asks_bonding = true,
                                             .dead_battery = (1u << 13) | (1u << 14),
                                             .a = {0xABFFFFFFu, 0x0C000000u, 0x64000000u},
                                             .b = {0xFFFFFEBFu, 0x000000C0u, 0x00000100u},
                                             .other = {0xFFFFFFFFu, 0u, 0u}};
inline constexpr SimGpioKind sim_gpio_input{.has_brr = false,
                                            .has_hslvr = false,
                                            .sel_asks_bonding = false,
                                            .dead_battery = 0,
                                            .a = {0xA8000000u, 0x0C000000u, 0x64000000u},
                                            .b = {0x00000280u, 0x000000C0u, 0x00000100u},
                                            .other = {0u, 0u, 0u}};

class SimGpioV2 {
public:
    using Regs = GpioV2Regs;

    SimGpioV2(char letter, uint16_t bonded, const GpioV2Reset& reset, bool has_brr, bool has_hslvr)
        : letter_(letter), bonded_(bonded), reset_(reset), has_brr_(has_brr), has_hslvr_(has_hslvr),
          regs_(Regs::block, std::string("GPIO") + letter) {}
    SimGpioV2(const SimGpioV2&) = delete;
    SimGpioV2& operator=(const SimGpioV2&) = delete;

    /// The registers as the driver sees them.
    Regs::Block<SimWord> block{};

    void clock(bool on) { clocked_ = on; }
    bool clock() const { return clocked_; }

    /// The port's reset: every register at its value, the lock gone, the pads
    /// as those values leave them.
    void reset() {
        regs_.reset();
        regs_.put(Regs::Moder::reg, reset_.moder);
        regs_.put(Regs::Ospeedr::reg, reset_.ospeedr);
        regs_.put(Regs::Pupdr::reg, reset_.pupdr);
        key_ = 0;
        apply(0xFFFFu);
    }

    /// Nothing the manual calls reserved is left standing.
    void at_rest() const {
        for (uint8_t p = 0; p < 16u; ++p) {
            if (((bonded_ >> p) & 1u) != 0u && mode(p) == analog && pull(p) != 0u) {
                regs_.breach("pad " + std::to_string(p) + " left analog with a pull");
            }
        }
    }

    /// A field as the pad holds it, for a test: no access, no time.
    uint32_t mode(uint8_t p) const { return Regs::Moder::pad.in(p, regs_.get(Regs::Moder::reg)); }
    uint32_t pull(uint8_t p) const { return Regs::Pupdr::pad.in(p, regs_.get(Regs::Pupdr::reg)); }
    uint32_t function(uint8_t p) const {
        return p < 8u ? Regs::Afrl::pad.in(p, regs_.get(Regs::Afrl::reg))
                      : Regs::Afrh::pad.in(static_cast<uint8_t>(p - 8u), regs_.get(Regs::Afrh::reg));
    }

    // ---- SimDevice ------------------------------------------------------------

    uint32_t read(uint32_t offset, uint8_t) {
        if (!reachable(offset, "read")) {
            return 0;
        }
        if (offset == Regs::Idr::reg.offset) {
            return inputs();
        }
        if (offset == Regs::Lckr::reg.offset && key_ != 0u) {
            const uint32_t before = regs_.software_read(offset);   // the key's own read still says 0
            regs_.set(Regs::Lckr::reg, Regs::Lckr::lckk, key_ == 3u ? 1u : 0u);
            key_ = 0;
            return before;
        }
        return offset == Regs::Seccfgr::reg.offset ? 0u : regs_.software_read(offset);
    }

    void write(uint32_t offset, uint32_t value, uint8_t bytes) {
        if (!reachable(offset, "written")) {
            return;
        }
        if (offset == Regs::Bsrr::reg.offset || offset == Regs::Brr::reg.offset) {
            regs_.software_write(offset, value, bytes);
            const uint32_t set = offset == Regs::Bsrr::reg.offset ? value & 0xFFFFu : 0u;
            const uint32_t clear = offset == Regs::Bsrr::reg.offset ? value >> Regs::Bsrr::reset_pos : value;
            const uint32_t odr = regs_.get(Regs::Odr::reg);
            put_out((odr & ~clear) | set);   // the set half wins (13.4.7)
            return;
        }
        if (offset == Regs::Odr::reg.offset) {
            regs_.software_write(offset, value, bytes);
            put_out(value & 0xFFFFu);
            return;
        }
        if (offset == Regs::Lckr::reg.offset) {
            turn_key(value, bytes);
            return;
        }
        if (offset == Regs::Hslvr::reg.offset && value != 0u) {
            regs_.breach("HSLVR set: destructive with a supply above 2.7 V");
        }
        configure(offset, value, bytes);
    }

    uint64_t next() const { return SimBus::never; }
    void run() {}

private:
    static constexpr uint32_t analog = static_cast<uint32_t>(PinMode::analog);

    bool reachable(uint32_t offset, const char* how) const {
        if (!clocked_) {
            regs_.breach(std::string("offset ") + std::to_string(offset) + " " + how + " with the port's clock off");
            return false;
        }
        const bool there = offset < Regs::Brr::reg.offset || (offset == Regs::Brr::reg.offset && has_brr_) ||
                           (offset > Regs::Brr::reg.offset && has_hslvr_);
        if (!there) {
            regs_.breach(std::string("offset ") + std::to_string(offset) + " " + how +
                         ", where this chip's port has no register");
        }
        return there;
    }

    /// The bits a pad has in a register of `width` bits a pad, `first` its
    /// lowest one's pad.
    static uint32_t field(uint8_t p, uint8_t width, uint8_t first) {
        return p < first || (p - first) * width >= 32 ? 0u
                                                     : ((1u << width) - 1u) << (static_cast<uint32_t>(p - first) * width);
    }

    /// A write to one of the registers the lock freezes.
    void configure(uint32_t offset, uint32_t value, uint8_t bytes) {
        const Register& r = *described(offset);
        const uint8_t width = offset == Regs::Afrl::reg.offset || offset == Regs::Afrh::reg.offset     ? 4u
                              : offset == Regs::Otyper::reg.offset || offset >= Regs::Hslvr::reg.offset ? 1u
                                                                                                       : 2u;
        const uint8_t first = offset == Regs::Afrh::reg.offset ? 8u : 0u;
        const uint32_t before = regs_.get(r);
        const uint32_t frozen = regs_.has(Regs::Lckr::reg, Regs::Lckr::lckk) ? regs_.get(Regs::Lckr::reg) & 0xFFFFu : 0u;
        uint32_t kept = 0;
        uint16_t moved = 0;
        for (uint8_t p = 0; p < 16u; ++p) {
            const uint32_t bits = field(p, width, first);
            if (((frozen >> p) & 1u) != 0u) {
                kept |= bits;
                continue;
            }
            if (((value ^ before) & bits) == 0u) {
                continue;
            }
            moved = static_cast<uint16_t>(moved | (1u << p));
            if (((bonded_ >> p) & 1u) == 0u) {
                regs_.breach(std::string(r.name) + ": pad " + std::to_string(p) + ", which is not bonded, moved");
            }
            if (offset == Regs::Pupdr::reg.offset && Regs::Pupdr::pad.in(p, value) == 3u) {
                regs_.breach("PUPDR: the reserved code on pad " + std::to_string(p));
            }
            if (offset == Regs::Moder::reg.offset && Regs::Moder::pad.in(p, value) == analog && pull(p) != 0u) {
                regs_.breach("pad " + std::to_string(p) + " put in analog mode with a pull on");
            }
        }
        regs_.software_write(offset, (value & ~kept) | (before & kept), bytes);
        apply(moved);
    }

    /// LCKR (13.4.8): the key is three word writes, LCKK 1, 0, 1, with one
    /// value of the LCKy bits, and a read; anything else aborts it, a read in
    /// the middle too, of which the manual says nothing. That read is a step:
    /// the RM0440, RM0444 and RM0090 list it before the one that confirms, the
    /// RM0481 the second alone. An STM32H562 was measured to lock at the first
    /// read, which answers LCKK 0, and to answer 1 from the second on.
    void turn_key(uint32_t value, uint8_t bytes) {
        if (regs_.has(Regs::Lckr::reg, Regs::Lckr::lckk)) {
            return;   // "locked until the next MCU reset or peripheral reset"
        }
        const uint32_t pads = value & 0xFFFFu;
        const bool lckk = (value & Regs::Lckr::lckk.mask) != 0u;
        const bool follows = bytes == 4u && key_ < 3u && (key_ == 0u || pads == regs_.get(Regs::Lckr::reg)) &&
                             lckk == (key_ != 1u);
        regs_.software_write(Regs::Lckr::reg.offset, pads, bytes);   // LCKK stands only at the end of the key
        if ((pads & ~static_cast<uint32_t>(bonded_)) != 0u) {
            regs_.breach("LCKR: a pad that is not bonded");
        }
        key_ = follows ? static_cast<uint8_t>(key_ + 1u) : uint8_t{0};
    }

    uint32_t inputs() const {
        uint32_t in = 0;
        for (uint8_t p = 0; p < 16u; ++p) {
            if (((bonded_ >> p) & 1u) != 0u && mode(p) != analog && SimPads::level({letter_, p})) {
                in |= 1u << p;
            }
        }
        return in;
    }

    void put_out(uint32_t odr) {
        const uint32_t before = regs_.get(Regs::Odr::reg);
        regs_.put(Regs::Odr::reg, odr);
        for (uint8_t p = 0; p < 16u; ++p) {
            if ((((odr ^ before) & bonded_) >> p) & 1u) {
                SimPads::output_level({letter_, p}, ((odr >> p) & 1u) != 0u);
            }
        }
    }

    /// The pads of `which` as the registers now say.
    void apply(uint16_t which) {
        for (uint8_t p = 0; p < 16u; ++p) {
            if (((which & bonded_) >> p) & 1u) {
                constexpr SimPadMode modes[]{SimPadMode::input, SimPadMode::output, SimPadMode::function,
                                             SimPadMode::analog};
                const SimPull pulled = pull(p) == 1u ? SimPull::up : pull(p) == 2u ? SimPull::down : SimPull::none;
                SimPads::output_level({letter_, p}, ((regs_.get(Regs::Odr::reg) >> p) & 1u) != 0u);
                SimPads::configure({letter_, p}, modes[mode(p)], pulled,
                                   ((regs_.get(Regs::Otyper::reg) >> p) & 1u) != 0u, static_cast<uint8_t>(function(p)));
            }
        }
    }

    static const Register* described(uint32_t offset) {
        for (const Register& r : Regs::registers) {
            if (r.offset == offset) {
                return &r;
            }
        }
        return nullptr;
    }

    const char letter_;
    const uint16_t bonded_;
    const GpioV2Reset reset_;
    const bool has_brr_;
    const bool has_hslvr_;
    SimRegisters regs_;
    bool clocked_ = false;
    uint8_t key_ = 0;       ///< how many words of the key were right so far
};

/**
 * The chip's table: ports A, B and C of sixteen pads, and H with two, as a
 * small package leaves it; what `kind` says of the rest. One machine for each
 * kind; reset() first in every test.
 */
template <SimGpioKind kind>
struct SimGpio : SimChip {
    static constexpr bool has_brr = kind.has_brr;
    static constexpr bool has_hslvr = kind.has_hslvr;
    static constexpr bool sel_asks_bonding = kind.sel_asks_bonding;

    static constexpr bool port_present(char letter) { return (letter >= 'A' && letter <= 'C') || letter == 'H'; }
    static constexpr uint16_t bonded_pads(char letter) {
        return !port_present(letter) ? uint16_t{0} : letter == 'H' ? uint16_t{0x0003u} : uint16_t{0xFFFFu};
    }
    static constexpr GpioV2Reset reset_state(char letter) {
        return letter == 'A' ? kind.a : letter == 'B' ? kind.b : kind.other;
    }

    template <char L>
    static SimGpioV2& model() {
        static_assert(port_present(L));
        return ports_[L == 'H' ? 3 : L - 'A'];
    }
    template <char L>
    static GpioV2Regs::Block<SimWord>& regs() { return model<L>().block; }
    /// The enable and the read-back that follows it.
    template <char L>
    static void clock(bool on) {
        SimBus::idle();
        model<L>().clock(on);
        SimBus::idle();
    }
    template <char L>
    static bool clock() {
        SimBus::idle();
        return model<L>().clock();
    }

    static constexpr uint16_t dead_battery_pads(char letter) { return letter == 'B' ? kind.dead_battery : uint16_t{0}; }
    template <char L>
    static void release_dead_battery() {
        static_assert(dead_battery_pads(L) != 0u, "asked for a port that has no such pad");
        SimBus::idle();
        ++releases;
        hold_dead_battery(false);
    }
    /// How many times the driver asked for the release.
    static inline uint32_t releases = 0;

    /// The machine at time zero: the pads as a reset leaves them, the debug
    /// port's handed to it, and the Type-C pull-downs holding their wires. Here
    /// they hold them as an output would, so a pad driven or pulled high under
    /// one shows.
    static void reset(const SimPace& pace = {}) {
        SimChip::reset(pace);
        releases = 0;
        constexpr SimPadName debug_pads[]{{'A', 13}, {'A', 14}, {'A', 15}, {'B', 3}, {'B', 4}};
        for (size_t i = 0; i < debug_.size(); ++i) {
            SimPads::route(debug_pads[i], 0, debug_[i]);
        }
        for (SimGpioV2& p : ports_) {
            SimBus::attach(p, &p.block, sizeof p.block);
            p.clock(false);
            p.reset();
        }
        hold_dead_battery(true);
    }
    /// Every port left as the manual allows; a test asks at its end.
    static void at_rest() {
        for (const SimGpioV2& p : ports_) {
            p.at_rest();
        }
    }

private:
    static void hold_dead_battery(bool on) {
        for (uint8_t p = 0; p < 16u; ++p) {
            if (((kind.dead_battery >> p) & 1u) != 0u) {
                if (on) {
                    SimPads::drive({'B', p}, false);
                } else {
                    SimPads::let_go({'B', p});
                }
            }
        }
    }

    static inline std::array<SimSignal, 5> debug_{};
    static inline std::array<SimGpioV2, 4> ports_{{
        {'A', bonded_pads('A'), reset_state('A'), kind.has_brr, kind.has_hslvr},
        {'B', bonded_pads('B'), reset_state('B'), kind.has_brr, kind.has_hslvr},
        {'C', bonded_pads('C'), reset_state('C'), kind.has_brr, kind.has_hslvr},
        {'H', bonded_pads('H'), reset_state('H'), kind.has_brr, kind.has_hslvr}}};
};

static_assert(GpioV2Chip<SimGpio<sim_gpio_analog>> && GpioV2Chip<SimGpio<sim_gpio_input>>);

} // namespace brio
