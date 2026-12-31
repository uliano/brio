/*
 * gpio_v2.hpp
 *
 * ST's GPIO port, version 2: what a program uses to drive an LED, read a
 * button, or hand a pad to a peripheral. The STM32F4, STM32G0, STM32G4 and
 * STM32H5 carry the same block (brio/st/regs/gpio_v2.hpp describes its
 * registers), and one driver serves the four. A program includes its
 * family's pin.hpp and writes the names that header gives; docs/st/gpio_v2.md
 * is the page. Section numbers are RM0481's (STM32H5); the other families'
 * chapters have the same text under their own numbers.
 *
 * A pin is a type, `Pin<'B', 2>` for PB2, with the letter and the number
 * fixed when the program is compiled; its functions configure the pin and
 * drive or read it. Two faces:
 *
 *  Port<'A'>       the port as a resource - one GPIOx block: 16-bit mask
 *                  operations on the output and input registers, the bus
 *                  clock that gates the block, and the mode, type, speed,
 *                  pull and alternate function written for a mask of pins
 *                  at once;
 *  Pin<'B', 2>     the per-pin face: direction and value, the configuring
 *                  functions, the hand-over to a peripheral, a PwmChannel
 *                  (util/pwm_channel.hpp: one dimmable output, here of one
 *                  step) and a PinRef factory.
 *
 *   using Led = brio::Pin<'B', 2>;
 *   Led::output(false);                     // push-pull, starting low
 *   Led::toggle();
 *   Key::input(brio::PinPull::down);
 *   Tx::function(brio::PinFunction::af7);   // the number is the data sheet's
 *
 * WHICH CONTEXT MAY CALL WHAT. set and clear are one store of a constant to
 * a write-one register, read is one load: atomic by the silicon (13.3.4)
 * and safe from any context. toggle is a load of the output register and
 * one store that writes its own pin alone, so a handler that drives another
 * pin of the port in between loses nothing, while two contexts toggling the
 * SAME pin can lose one toggle. The configuring functions (output, input,
 * analog, function, release, pull, configure_mask) read and rewrite
 * registers the sixteen pins share and that have no set and clear twins, so
 * two of them racing on one port from two contexts can lose a field: call
 * them from setup and from an active object's handler (an active object is
 * a component of a brio program with its own event queue, served one event
 * at a time by the kernel, kernel/active_object.hpp), never from an
 * interrupt handler that may interrupt another configuring call. None of
 * them waits beyond the read-back that follows the port clock's enable, and
 * none masks interrupts.
 *
 * WHAT THE SILICON DECIDES.
 *
 * 1. The port has a clock, off at reset, and with it off the port's
 *    registers cannot be used: a store is lost. So every configuring
 *    function but pull() opens the port's clock first. pull() rewrites one
 *    field of a pin configured before it, and the value functions rely on a
 *    configured pin's port being clocked. Nothing here closes a port's
 *    clock, which a second pin of the port would lose too:
 *    Port<L>::clock(false) is a decision of the whole program.
 * 2. The input buffer is on in input, output and alternate modes and off in
 *    analog mode (13.3.8 to 13.3.11), so read() reads the pad whenever the
 *    pin is not analog, and 0 when it is. Analog is the lowest-power state,
 *    where release() leaves a pad.
 * 3. A pad reaches a peripheral by a number, the alternate function
 *    (13.3.2). Which signal a number is on a given pad is a table of the
 *    data sheet and is in no device header: nothing here can check it.
 * 4. Some pads come out of a reset holding a USB Type-C "dead battery"
 *    pull-down, stronger than the port's own pull-up. The chip's table names
 *    them, and every function that configures one releases the pull-down
 *    first. The choice is made when the program compiles: a pin on any other
 *    pad carries no code for it. The value functions never touch it. What
 *    the release writes, and which contexts that adds to the rule above, is
 *    the chip's (the family's pin.hpp).
 *
 * The port's interrupts are not here: an edge on a pad is the EXTI's.
 */

#pragma once

#include <stdint.h>

#include <concepts>

#include "st/regs/gpio_v2.hpp"
#include "util/pwm_channel.hpp"

namespace brio {

// ---- the vocabulary (13.4.1 to 13.4.10) ------------------------------------------

/// MODER, two bits per pin.
enum class PinMode : uint8_t { input = 0, output = 1, alternate = 2, analog = 3 };

/// PUPDR. The reserved code 3 is not spelled.
enum class PinPull : uint8_t { none = 0, up = 1, down = 2 };

/// OSPEEDR: the output driver's slew class. The data sheet gives the
/// frequency each reaches for a load and a supply.
enum class PinSpeed : uint8_t { low = 0, medium = 1, high = 2, very_high = 3 };

/// AFRL and AFRH: the alternate function's NUMBER.
enum class PinFunction : uint8_t {
    af0 = 0, af1, af2, af3, af4, af5, af6, af7,
    af8, af9, af10, af11, af12, af13, af14, af15,
};

/// What a configuring verb writes besides the mode. Open drain applies to
/// output and alternate modes (13.4.2); the pull to any mode but analog,
/// where it is kept off.
struct PinConfig {
    PinPull pull = PinPull::none;
    bool open_drain = false;
    PinSpeed speed = PinSpeed::low;
};

// ---- what the driver asks of a chip ------------------------------------------------

/// What a port's configuration registers hold after a reset (13.4.1,
/// 13.4.3, 13.4.4); every other register of a port comes up at zero.
struct GpioV2Reset {
    uint32_t moder;
    uint32_t ospeedr;
    uint32_t pupdr;
};

/**
 * The chip's table for this block. It stands below brio/<family>/chip.hpp,
 * which takes the pads' types from here, so it is no StChip.
 */
template <typename C>
concept GpioV2Chip = requires(char letter, bool on) {
    /// One register: MmioWord on a chip, the model's word on a PC.
    typename C::Word;
    /// Whether the port has BRR; without it a pin is cleared through the
    /// upper half of BSRR.
    { C::has_brr } -> std::convertible_to<bool>;
    /// Whether the port has HSLVR. The driver leaves that register alone; the
    /// suite reads that it does.
    { C::has_hslvr } -> std::convertible_to<bool>;
    /// Whether the part has the port at all, and which of its pads the
    /// build's package brings out (all sixteen where the package is not
    /// known).
    { C::port_present(letter) } -> std::same_as<bool>;
    { C::bonded_pads(letter) } -> std::same_as<uint16_t>;
    /// Whether PinSel::valid() asks for the bonding too. True where the
    /// family's drivers refuse a host on an unbonded pad by asking it; false
    /// where they leave the refusal to the Pin they form.
    { C::sel_asks_bonding } -> std::convertible_to<bool>;
    /// The port's configuration after a reset.
    { C::reset_state(letter) } -> std::same_as<GpioV2Reset>;
    /// The block, and its bus clock: the enable is followed by the read-back
    /// that covers its delay.
    { C::template regs<'A'>() } -> std::same_as<GpioV2Regs::Block<typename C::Word>&>;
    C::template clock<'A'>(on);
    { C::template clock<'A'>() } -> std::same_as<bool>;
    /// The pads that come out of a reset holding a Type-C pull-down, and what
    /// lets go of the ones of a port.
    { C::dead_battery_pads(letter) } -> std::same_as<uint16_t>;
    C::template release_dead_battery<'A'>();
};

// ---- a pin carried by value --------------------------------------------------------

/// Runtime pin descriptor: lets a pin chosen at compile time travel inside
/// a request event (the CS/DC of a SPI transaction, asserted by the bus
/// active object and not by its client). A null PinRef (the default) means
/// "no such pin": set and clear do nothing, so an optional pin costs one
/// branch. Build one with Pin<...>::ref(). Legal from any context.
///
/// The two edges are forced inline: left to -Os, gcc keeps the body behind
/// its call sites, and an edge would cost a call and a return on top of its
/// few instructions, four times a transaction on the SPI host. Inline, an
/// edge is the port pointer's load, the null test, the mask's load and one
/// store to a write-one register (13.4.7, 13.4.11).
template <typename C>
struct GpioV2PinRef {
    GpioV2Regs::Block<typename C::Word>* port = nullptr;
    uint32_t mask = 0;

    [[gnu::always_inline]] void set() const {
        if (port != nullptr) {
            port->BSRR = mask;
        }
    }
    [[gnu::always_inline]] void clear() const {
        if (port != nullptr) {
            if constexpr (C::has_brr) {
                port->BRR = mask;
            } else {
                port->BSRR = mask << GpioV2Regs::Bsrr::reset_pos;
            }
        }
    }
    constexpr bool valid() const { return port != nullptr; }
};

/// A pin claim a peripheral driver can carry in a constexpr config: the
/// port letter, the pin number and the alternate function the data sheet
/// gives that signal on that pad. valid() says whether the part has the
/// port and, where the chip's table asks for it, whether the package bonds
/// the pad; a default-made one is no pad and is not valid. Where the table
/// does not ask, an unbonded pad is valid here and is refused where a driver
/// forms its Pin.
template <typename C>
struct GpioV2PinSel {
    char port = 0;
    uint8_t pin = 0;
    PinFunction function = PinFunction::af0;

    constexpr bool valid() const {
        return C::port_present(port) && pin < 16u &&
               (!C::sel_asks_bonding || ((C::bonded_pads(port) >> pin) & 1u) != 0u);
    }
};

// ---- the port resource -------------------------------------------------------------

/// Port<'A'>: one GPIOx block - the mask operations a single pin cannot
/// express and the field writes every Pin delegates to.
template <typename C, char L>
struct GpioV2Port {
    static_assert(GpioV2Chip<C>);
    static_assert(C::port_present(L),
                  "brio Port: this device has no GPIO port of that letter (the device header "
                  "declares no GPIOx_BASE for it)");

    using Regs = GpioV2Regs;
    using Block = Regs::Block<typename C::Word>;

    GpioV2Port() = delete;

    static constexpr char letter = L;

    /// The pads of this port the build's package bonds (all sixteen where
    /// the package was not read).
    static constexpr uint16_t bonded = C::bonded_pads(L);

    /// The pads of this port that come out of a reset holding a Type-C
    /// dead-battery pull-down (fact 4).
    static constexpr uint16_t dead_battery_pads = C::dead_battery_pads(L);

    [[gnu::always_inline]] static Block& regs() { return C::template regs<L>(); }

    // ---- the bus clock ---------------------------------------------------------
    static void clock(bool on) { C::template clock<L>(on); }
    static bool clock() { return C::template clock<L>(); }

    // ---- values ----------------------------------------------------------------
    static uint32_t in() { return regs().IDR; }
    static uint32_t out() { return regs().ODR; }
    static void out_set(uint32_t m) { regs().BSRR = m & 0xFFFFu; }
    static void out_clear(uint32_t m) {
        if constexpr (C::has_brr) {
            regs().BRR = m & 0xFFFFu;
        } else {
            regs().BSRR = (m & 0xFFFFu) << Regs::Bsrr::reset_pos;
        }
    }
    /// One BSRR store: the set half carries the pins now low, the reset half
    /// the pins now high - atomic against a handler touching OTHER pins,
    /// unlike a read-modify-write of ODR.
    static void out_toggle(uint32_t m) {
        const uint32_t odr = regs().ODR;
        regs().BSRR = ((odr & m) << Regs::Bsrr::reset_pos) | (~odr & m & 0xFFFFu);
    }

    // ---- the configuration of a mask -------------------------------------------
    /// The whole configuration of a mask of pins in `mode`: the alternate
    /// function first (13.3.2's order, so the pad never spends a cycle on the
    /// wrong function), then type, speed and pull, and the mode LAST, the
    /// store that hands the pad over. Opens the port's clock first. A mask
    /// that names one of this port's dead-battery pads releases their
    /// pull-down before any of that (fact 4): the mask is a value here, so on
    /// a port that has such pads the test is made when the verb runs, a test
    /// and a branch, gone where the call is inlined with a constant mask; on
    /// every other port it is not compiled at all.
    [[gnu::always_inline]] static void configure_mask(uint32_t pins, PinMode mode, const PinConfig& cfg,
                                                      PinFunction fn = PinFunction::af0) {
        if constexpr (dead_battery_pads != 0u) {
            if ((pins & dead_battery_pads) != 0u) {
                C::template release_dead_battery<L>();
            }
        }
        configure_fields(pins, mode, cfg, fn);
    }

private:
    template <typename, char, uint8_t>
    friend struct GpioV2Pin;

    /// Write a 2-bit field (MODER, OSPEEDR, PUPDR) for every pin in `pins`,
    /// one read-modify-write of the register. Private, as the field writes
    /// below are: a pad is configured through the verbs, which release its
    /// dead-battery pull-down (fact 4).
    static void write_field2(typename C::Word& reg, uint32_t pins, uint8_t code) {
        uint32_t clear = 0, set = 0;
        for (uint8_t p = 0; p < 16; ++p) {
            if ((pins & (1u << p)) != 0u) {
                clear |= Regs::Moder::pad.mask(p);
                set |= Regs::Moder::pad.of(p, code);
            }
        }
        reg = (reg & ~clear) | set;
    }

    /// configure_mask() without the release: the field writes alone, which a
    /// Pin reaches after it has decided the release at compile time.
    static void configure_fields(uint32_t pins, PinMode mode, const PinConfig& cfg, PinFunction fn) {
        clock(true);
        Block& g = regs();
        if (mode == PinMode::alternate) {
            uint32_t lo_clear = 0, lo_set = 0, hi_clear = 0, hi_set = 0;
            for (uint8_t p = 0; p < 16; ++p) {
                if ((pins & (1u << p)) == 0u) {
                    continue;
                }
                const uint8_t slot = p & 7u;
                const uint32_t nibble = Regs::Afrl::pad.of(slot, static_cast<uint32_t>(fn));
                if (p < 8) {
                    lo_clear |= Regs::Afrl::pad.mask(slot);
                    lo_set |= nibble;
                } else {
                    hi_clear |= Regs::Afrh::pad.mask(slot);
                    hi_set |= nibble;
                }
            }
            if (lo_clear != 0u) {
                g.AFRL = (g.AFRL & ~lo_clear) | lo_set;
            }
            if (hi_clear != 0u) {
                g.AFRH = (g.AFRH & ~hi_clear) | hi_set;
            }
        }
        const uint32_t p16 = pins & 0xFFFFu;
        g.OTYPER = cfg.open_drain ? (g.OTYPER | p16) : (g.OTYPER & ~p16);
        write_field2(g.OSPEEDR, p16, static_cast<uint8_t>(cfg.speed));
        write_field2(g.PUPDR, p16, static_cast<uint8_t>(mode == PinMode::analog ? PinPull::none : cfg.pull));
        write_field2(g.MODER, p16, static_cast<uint8_t>(mode));
    }
};

// ---- the per-pin face --------------------------------------------------------------

template <typename C, char PortLetter, uint8_t PinNum>
struct GpioV2Pin {
    static_assert(PinNum < 16, "an STM32 GPIO port has 16 pins");
    static_assert(!C::port_present(PortLetter) || PinNum >= 16 || ((C::bonded_pads(PortLetter) >> PinNum) & 1u) != 0u,
                  "brio Pin: the build's package does not bond this pad (the family's device_tables.hpp, "
                  "package_port_pads(), and its port.md say which pads each package has)");
    using P = GpioV2Port<C, PortLetter>;
    using Regs = GpioV2Regs;

    GpioV2Pin() = delete;

    static constexpr char port_letter = PortLetter;
    static constexpr uint8_t pin_number = PinNum;
    static constexpr uint32_t mask = 1u << PinNum;

    [[gnu::always_inline]] static typename P::Block& port() { return P::regs(); }

    /// Runtime descriptor for events (see GpioV2PinRef).
    static GpioV2PinRef<C> ref() { return {&port(), mask}; }

    /// PwmChannel role: a pin is a one-step dimmer.
    static constexpr uint16_t max = 1;
    static void duty(uint16_t v) { if (v) set(); else clear(); }

    // ---- values (any context) --------------------------------------------------
    /// Drive the pad high or low, or read it: one store or one load. toggle()
    /// is a load of ODR and one store: safe against another context driving
    /// OTHER pins of the port, not the same pin. The port must have been
    /// configured first (its clock is then open); a store into an unclocked
    /// port is lost.
    static void set() { port().BSRR = mask; }
    static void clear() {
        if constexpr (C::has_brr) {
            port().BRR = mask;
        } else {
            port().BSRR = mask << Regs::Bsrr::reset_pos;
        }
    }
    static void toggle() { P::out_toggle(mask); }
    [[gnu::always_inline]] static bool read() { return (port().IDR & mask) != 0u; }
    static bool read_out() { return (port().ODR & mask) != 0u; }
    static bool is_output() { return Regs::Moder::pad.in(PinNum, port().MODER) == static_cast<uint32_t>(PinMode::output); }

    /// Whether this pad comes out of a reset holding a Type-C dead-battery
    /// pull-down (fact 4): every configuring verb below then releases it
    /// first, and on every other pad that release is not compiled.
    static constexpr bool dead_battery = (P::dead_battery_pads & mask) != 0u;

    // ---- configuration (setup / kernel time) -----------------------------------
    /// Push-pull output, low speed, no pull, driving whatever ODR holds (zero
    /// on a pad nothing has written). Opens the port's clock; a
    /// read-modify-write of the port's registers, so setup or an active
    /// object's handler, not an interrupt handler racing another configuring
    /// call (the header comment says why).
    static void output(const PinConfig& cfg = {}) { configure(PinMode::output, cfg); }
    /// Output that starts at a known level: the port's clock is opened first,
    /// then the level written before the mode switches, so the pad never
    /// glitches through the old one. The second clock(true) inside
    /// output(cfg) changes nothing.
    static void output(bool level, const PinConfig& cfg = {}) {
        P::clock(true);
        if (level) set(); else clear();
        output(cfg);
    }
    static void input(PinPull p = PinPull::none) { configure(PinMode::input, {.pull = p}); }
    /// Analog mode: input buffer off, no pull, the lowest-power state.
    static void analog() { configure(PinMode::analog, {}); }
    /// Hand the pad to a peripheral: alternate function `fn`, with the driver
    /// options in `cfg` (an open-drain I2C line, a fast SPI clock). The number
    /// is the data sheet's for that signal on that pad and nothing here can
    /// check it; a peripheral's input reads a pad that is not in this mode as
    /// low, whatever its level (docs/st/gpio_v2.md).
    static void function(PinFunction fn, const PinConfig& cfg = {}) { configure(PinMode::alternate, cfg, fn); }
    /// Give the pad up: analog, no pull. On the STM32F4 that is not the state
    /// it came out of a reset in, a floating input. A dead-battery pull-down
    /// released before stays released.
    static void release() { analog(); }
    static bool has_function() {
        return Regs::Moder::pad.in(PinNum, port().MODER) == static_cast<uint32_t>(PinMode::alternate);
    }
    /// The pad's pull alone, on a pin configured before: it opens no clock.
    static void pull(PinPull p) {
        if constexpr (dead_battery) {
            C::template release_dead_battery<PortLetter>();
        }
        P::write_field2(port().PUPDR, mask, static_cast<uint8_t>(p));
    }

private:
    [[gnu::always_inline]] static void configure(PinMode mode, const PinConfig& cfg, PinFunction fn = PinFunction::af0) {
        if constexpr (dead_battery) {
            C::template release_dead_battery<PortLetter>();
        }
        P::configure_fields(mask, mode, cfg, fn);
    }
};

/// A compile-time set of pins of possibly different ports: configure() is
/// one configure_mask() for each pin, the grouping a program uses for
/// "these lines, all inputs now".
template <typename... Pins>
struct GpioV2PinSet {
    static void configure(PinMode mode, const PinConfig& cfg = {}) {
        (Pins::P::configure_mask(Pins::mask, mode, cfg), ...);
    }
};

} // namespace brio
