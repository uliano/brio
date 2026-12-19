/*
 * pin.hpp
 *
 * The STM32G0's I/O pins (GPIO, RM0444 ch. 7): what a program uses to
 * drive an LED, read a button, or hand a pad to a peripheral. A pin is a
 * type, `Pin<'A', 5>` for PA5, with the letter and the number fixed when
 * the program is compiled; its functions configure the pin and drive or
 * read it. The header has the two faces every target's pin header
 * offers:
 *
 *  Port<'A'>       the port as a resource - one GPIOx block: 16-bit mask
 *                  operations on ODR/IDR through the atomic BSRR/BRR
 *                  set/reset registers, the bus clock that gates the
 *                  block, and the per-pin mode/type/speed/pull/AF fields
 *                  written for a mask of pins at once;
 *  Pin<'A', 5>     the per-pin face: direction and value, the
 *                  configuring functions, the alternate-function
 *                  handoff, a PwmChannel (max 1) and a PinRef factory.
 *
 *   using Led = brio::Pin<'A', 5>;    // PA5, LD4 on the Nucleo-64
 *   Led::output();
 *   Led::toggle();
 *   Button::input(brio::PinPull::up);
 *   Tx::function(brio::PinFunction::af1);   // USART2_TX
 *
 * Which context may call what. The value functions (set, clear, toggle,
 * read) are single BSRR/BRR stores or IDR loads, atomic by the silicon,
 * and are safe from any context: an interrupt handler may toggle a pin
 * while the main loop drives another of the same port, which is what
 * PinRef's set()/clear() inside a bus active object's request depend
 * on (an active object is a component of a brio program with its own
 * event queue, served one event at a time by the kernel,
 * kernel/active_object.hpp). The configuring functions (output, input, analog, function,
 * release, pull, configure_mask) are read-modify-write sequences on
 * MODER/OTYPER/OSPEEDR/PUPDR/AFR, registers with no set/clear twins, so
 * two of them racing on one port from two contexts (a handler and the
 * loop) can lose a field: call them from setup and from an active
 * object's handler, never from an interrupt handler that may interrupt
 * another configuring call. None of them waits beyond the port clock's
 * two-cycle enable readback, and none masks interrupts.
 *
 * A verb on one of the four dead-battery pads (fact 4) also WRITES two
 * shared registers, at every call - the strobe is write-only, so there
 * is nothing to read first: RCC_APBENR2, SYSCFG's clock gate opened by a
 * read-modify-write with its read-back, and SYSCFG_CFGR1, the instance's
 * strobe set by a read-modify-write. Who else writes them: APBENR2 is the
 * clock gate of every driver on it (TIM1, TIM14 to TIM17, SPI1, USART1,
 * the ADC, each from its init(), and SYSCFG's own gate from vref.hpp,
 * comp.hpp, irtim.hpp and the I2C hosts' Fm+ verbs); CFGR1's other fields
 * are irtim.hpp's and the I2C hosts' Fm+ drive bits - all from main
 * context, and no brio handler body writes either register. What a race
 * loses: the strobe bits read 0, so a write-back of CFGR1 writes them as
 * 0, which does nothing, and no write-back undoes a release. Once
 * SYSCFGEN stands - after the first release, and nothing in brio clears
 * it - a release in a handler writes back to both registers what it read
 * (the strobe aside), so a main-context read-modify-write it lands inside
 * keeps its own result and nothing is lost. Before that, a handler's
 * FIRST release landing inside main's read-modify-write of APBENR2 (a
 * driver's init()) has SYSCFGEN cleared again by main's stale store - the
 * strobe written and the pull-down released all the same, the gate opened
 * again by the next release. And a handler's write of either register
 * landing inside a main-context release is undone by the release's
 * store. So the first configuring verb on a block's pad is made in main
 * context, as every driver's init() makes it.
 *
 * Three facts of this silicon shape everything below.
 *
 * 1. The port has a clock, and it is off at reset. RCC_IOPENR.GPIOxEN
 *    gates the whole block (5.2.17): with it clear every register of the
 *    port reads as zero and ignores writes, silently. So every
 *    configuring function here switches the port's clock on first (an
 *    idempotent read-modify-write of one RCC bit plus the readback that
 *    covers the two-cycle enable delay); the value functions (set/clear/
 *    toggle/read) do not, because a pin one has configured has a clocked
 *    port by construction. Nothing here ever turns a port clock off - a
 *    second pin of the same port would lose its block; releasing a port
 *    is a program-wide decision (Port<L>::clock(false) exists for it).
 * 2. The input buffer is always on in input, output and AF modes and off
 *    in analog mode (7.3.1). No enable bit to remember: read() reads
 *    the pad whenever the pin is not analog. Analog mode is the reset
 *    state of every pin except PA13/PA14 (SWD) and is also the
 *    low-power parking state.
 * 3. There is no pin interrupt in GPIO. Edge and level senses are the
 *    EXTI's (ch. 13), reached through its own multiplexer, and
 *    stm32g0/exti.hpp is what owns them. Alternate functions are a
 *    per-pin 4-bit number (AFRL/AFRH), and which peripheral signal AFn
 *    means on a given pad is a table of the datasheet (DS13560 tables
 *    13..24), not of the reference manual: a peripheral driver's pin
 *    claim names the AF and the app's static_asserts cannot check it
 *    against a header symbol, because the device header does not carry
 *    the pin table at all. The bench is the check.
 * 4. Four pads come out of a power-on holding a Type-C pull-down. On a
 *    part with a UCPD (the G071, G081, G0B1 and G0C1) PA8 and PB15 are
 *    UCPD1's CC1 and CC2 and PD0 and PD2 are UCPD2's, and a "dead
 *    battery" pull-down resistor Rd is connected to them "upon power on"
 *    (8.1.1) - a few kilohms against the tens of kilohms of the port's own
 *    pull - until SYSCFG_CFGR1's strobe bit of the instance lets go of it
 *    (8.1.1). It stands unless the pad's arming pad (PA9, PA10, PD1, PD3:
 *    DS13560 table 12, note 4) is held low (docs/stm32g0/port.md, "Bench
 *    findings"). The
 *    chapter's advice for a program without a UCPD driver is to release
 *    it at startup, and this stratum has no UCPD driver: so every verb
 *    here that CONFIGURES one of those pads - output, input, analog,
 *    function, release, pull, and configure_mask and PinSet for a mask
 *    that names one - sets its instance's strobe first. Where the pad is
 *    a type the choice is made when the program compiles: a Pin on any
 *    other pad, or on a part with no UCPD, carries no code for it. The
 *    strobe acts on the instance, so configuring PA8 releases PB15 too
 *    (and PD0 releases PD2). The value verbs never touch it. A pad no
 *    verb configures keeps the reset state, pull-down included. A
 *    power-on connects a released pull-down again, and a system reset
 *    does not, whatever DS13560 table 12's note 4 says with "upon reset":
 *    measured on the STM32G0B1CB (the same section). The cost, read in the
 *    release listing: a call to a shared body of 13 instructions, three
 *    loads and two stores of peripheral registers, at every configuring
 *    verb on one of the pads - the strobe is write-only, so nothing can be
 *    read first. That Rd is what a Type-C source powers a board through:
 *    on a board whose only Rd on a CC line is this one - the line tied to
 *    the CC pad and to its arming pad - configuring ANY pad of the
 *    instance cuts the supply, and the board resets in a loop on its
 *    Type-C port (docs/stm32g0/port.md, "A board powered from its Type-C
 *    port resets in a loop").
 *
 * Which pads exist is two facts, both stm32g0/device_tables.hpp's. The
 * PORTS are the device header's: A, B, C, D and F on every part, E only
 * on the G0B1/G0C1 class. Which PINS of a present port are bonded is the
 * package's, which the header does not know and the build names (the
 * part number's pin-count letter, stm32g0/cmake/stm32g0-parts.cmake): a
 * Pin on a pad the build's package does not bond is refused at compile
 * time - PC0 on the 48-pin G0B1, PB10 on the 32-pin G031 - where it
 * would configure a register nobody wired. A build that names no package
 * is checked at the port level alone.
 */

#pragma once

#include <stdint.h>

#include "stm32g0xx.h"

#include "stm32g0/clock.hpp"
#include "stm32g0/device_tables.hpp"
#include "util/pwm_channel.hpp"

namespace brio {

/// Whether this device bonds out GPIO port `letter` at all (the device
/// header's GPIOx_BASE is the authority; stm32g0/device_tables.hpp).
constexpr bool port_exists(char letter) { return gpio_port_present(letter); }

/// Runtime pin descriptor: lets a pin chosen at compile time travel
/// inside a request event (the CS/DC of a SPI transaction, asserted by
/// the bus AO and not by its client). A null PinRef (the default) means
/// "no such pin": set/clear are no-ops, so an optional pin costs one
/// branch. Build one with Pin<...>::ref(). The stores are BSRR/BRR:
/// atomic on the silicon, legal from any context.
///
/// The two edges are forced inline: left to -Os, gcc keeps the body
/// behind its call sites, and an edge costs a BL and a return on top of
/// its six instructions - four times a transaction on the SPI host,
/// counted in the release listing (docs/stm32g0/spi.md). Inline, an
/// edge is the port pointer's load, the null test, the mask's load and
/// one BSRR or BRR store (7.4.7, 7.4.11: write-one registers, so no
/// read and no window); the null test stays a predictable branch,
/// which is what makes an absent D/C pin cost one branch and not a
/// verb.
struct PinRef {
    GPIO_TypeDef* port = nullptr;
    uint32_t mask = 0;

    [[gnu::always_inline]] void set() const {
        if (port != nullptr) {
            port->BSRR = mask;
        }
    }
    [[gnu::always_inline]] void clear() const {
        if (port != nullptr) {
            port->BRR = mask;
        }
    }
    constexpr bool valid() const { return port != nullptr; }
};

// ---- pin configuration vocabulary (7.4.1 .. 7.4.11) ---------------------------

/// GPIOx_MODER, two bits per pin.
enum class PinMode : uint8_t { input = 0, output = 1, alternate = 2, analog = 3 };

/// GPIOx_PUPDR. Reserved code 3 is not spelled.
enum class PinPull : uint8_t { none = 0, up = 1, down = 2 };

/// GPIOx_OSPEEDR: the output driver's slew class (the datasheet's
/// tables give the frequency each reaches per load and supply). `low`
/// is the reset value of every pin but PA13.
enum class PinSpeed : uint8_t { low = 0, medium = 1, high = 2, very_high = 3 };

/// GPIOx_AFRL/AFRH: the alternate function NUMBER. Which signal it is on
/// a given pad is the datasheet's table, not this enum's business.
enum class PinFunction : uint8_t {
    af0 = 0, af1, af2, af3, af4, af5, af6, af7,
    af8, af9, af10, af11, af12, af13, af14, af15,
};

/// What a configuring verb writes besides the mode. Open-drain applies to
/// output and alternate modes (7.4.2); the pull to any mode but analog,
/// where the chapter says it is left to the user to keep it off.
struct PinConfig {
    PinPull pull = PinPull::none;
    bool open_drain = false;
    PinSpeed speed = PinSpeed::low;
};

/// A pin claim a peripheral driver can carry in a constexpr config: the
/// port letter, the pin number and the AF the datasheet gives that
/// signal on that pad.
struct PinSel {
    char port = 0;
    uint8_t pin = 0;
    PinFunction function = PinFunction::af0;

    constexpr bool valid() const { return port_exists(port) && pin < 16u; }
};

// ---- the dead-battery release (fact 4) ----------------------------------------

/// Set SYSCFG_CFGR1's UCPD strobe `bit` (stm32g0/device_tables.hpp's
/// ucpd_strobe_bit()): with the UCPD disabled - always, in this stratum -
/// it lets go of the instance's two dead-battery pull-downs (8.1.1). It
/// opens SYSCFG's clock gate first, since the register is behind it
/// (5.2.17), and leaves it open, as vref.hpp's init() does. A
/// read-modify-write of CFGR1, so configuration time, like the verbs that
/// call it. The strobe bits are write-only: they read back nothing, and
/// writing them as 0 in a later read-modify-write does nothing.
inline void ucpd_strobe(uint32_t bit) {
    Rcc::apb2_clock(RCC_APBENR2_SYSCFGEN, true);
    SYSCFG->CFGR1 = SYSCFG->CFGR1 | bit;
}

// ---- the port resource ------------------------------------------------------

/// Port<'A'>: one GPIOx block - the mask operations a single pin cannot
/// express and the field engine every Pin<L, n> delegates to.
template <char L>
struct Port {
    static_assert(port_exists(L),
                  "brio Port: this device has no GPIO port of that letter (the device "
                  "header declares no GPIOx_BASE for it; ports A..D and F exist on every "
                  "STM32G0, E only on the G0B1/G0C1 class)");

    Port() = delete;

    static constexpr char letter = L;

    /// The pads of this port the build's package bonds (all sixteen where
    /// the package was not read).
    static constexpr uint16_t bonded = package_port_pads(L);

    /// The pads of this port that carry a Type-C dead-battery pull-down
    /// out of a power-on (fact 4): PA8, PB15, PD0 and PD2 on a part with
    /// a UCPD and a package that bonds them, none anywhere else.
    static constexpr uint16_t dead_battery_pads = ucpd_dead_battery_pads(L);

    static GPIO_TypeDef& regs() { return *reinterpret_cast<GPIO_TypeDef*>(gpio_port_base(L)); }

    // ---- the bus clock (RCC_IOPENR, 5.2.17) ------------------------------------
    static void clock(bool on) { Rcc::io_clock(L, on); }
    static bool clock() { return Rcc::io_clock(L); }

    // ---- values ---------------------------------------------------------------
    static uint32_t in() { return regs().IDR; }
    static uint32_t out() { return regs().ODR; }
    static void out_set(uint32_t m) { regs().BSRR = m & 0xFFFFu; }
    static void out_clear(uint32_t m) { regs().BRR = m & 0xFFFFu; }
    /// One BSRR store: the set half carries the pins currently low, the
    /// reset half the pins currently high - atomic against a handler
    /// touching OTHER pins, unlike an ODR read-modify-write.
    static void out_toggle(uint32_t m) {
        const uint32_t odr = regs().ODR;
        regs().BSRR = ((odr & m) << 16) | (~odr & m & 0xFFFFu);
    }

    // ---- the configuration of a mask --------------------------------------------
    /// The whole configuration of a mask of pins in `mode`: AF nibble
    /// first (7.4.9's note: the AF is selected before the mode switches,
    /// so the pad never spends a cycle on the wrong function), then
    /// type, speed, pull, and the mode LAST - the store that hands the
    /// pad over. Turns the port clock on first. A mask that names one of
    /// this port's dead-battery pads releases its pull-down before any
    /// of that (fact 4). The mask is a value here, so on port A, B or D of
    /// a part with a UCPD the test is made when the verb runs - a test
    /// and a branch, gone where the call is inlined with a constant mask;
    /// on every other port the test is not compiled at all.
    [[gnu::always_inline]] static void configure_mask(uint32_t pins, PinMode mode, const PinConfig& cfg,
                                                      PinFunction fn = PinFunction::af0) {
        if constexpr (dead_battery_pads != 0u) {
            if ((pins & dead_battery_pads) != 0u) {
                release_dead_battery();
            }
        }
        configure_fields(pins, mode, cfg, fn);
    }

private:
    template <char, uint8_t>
    friend struct Pin;

    /// The strobe of the UCPD instance this port's dead-battery pads
    /// belong to (one instance per port, stm32g0/device_tables.hpp).
    static void release_dead_battery() { ucpd_strobe(ucpd_strobe_bit(ucpd_dead_battery_instance(L))); }

    /// Write a 2-bit field (MODER/OSPEEDR/PUPDR layout) for every pin in
    /// `pins`. One read-modify-write per register. Private, as the field
    /// writes below are: a pad is configured through the verbs, which
    /// release its dead-battery pull-down (fact 4).
    static void write_field2(volatile uint32_t& reg, uint32_t pins, uint8_t code) {
        uint32_t clear = 0, set = 0;
        for (uint8_t p = 0; p < 16; ++p) {
            if ((pins & (1u << p)) != 0u) {
                clear |= 0x3u << (2u * p);
                set |= static_cast<uint32_t>(code & 0x3u) << (2u * p);
            }
        }
        reg = (reg & ~clear) | set;
    }

    /// configure_mask() without the release: the field writes alone, which
    /// Pin<L, n> reaches after it has decided the release at compile time.
    static void configure_fields(uint32_t pins, PinMode mode, const PinConfig& cfg, PinFunction fn) {
        clock(true);
        GPIO_TypeDef& g = regs();
        if (mode == PinMode::alternate) {
            uint32_t lo_clear = 0, lo_set = 0, hi_clear = 0, hi_set = 0;
            for (uint8_t p = 0; p < 16; ++p) {
                if ((pins & (1u << p)) == 0u) {
                    continue;
                }
                const uint32_t shift = 4u * (p & 7u);
                const uint32_t nibble = static_cast<uint32_t>(fn) << shift;
                if (p < 8) {
                    lo_clear |= 0xFu << shift;
                    lo_set |= nibble;
                } else {
                    hi_clear |= 0xFu << shift;
                    hi_set |= nibble;
                }
            }
            if (lo_clear != 0u) {
                g.AFR[0] = (g.AFR[0] & ~lo_clear) | lo_set;
            }
            if (hi_clear != 0u) {
                g.AFR[1] = (g.AFR[1] & ~hi_clear) | hi_set;
            }
        }
        const uint32_t p16 = pins & 0xFFFFu;
        g.OTYPER = cfg.open_drain ? (g.OTYPER | p16) : (g.OTYPER & ~p16);
        write_field2(g.OSPEEDR, p16, static_cast<uint8_t>(cfg.speed));
        write_field2(g.PUPDR, p16, static_cast<uint8_t>(mode == PinMode::analog ? PinPull::none : cfg.pull));
        write_field2(g.MODER, p16, static_cast<uint8_t>(mode));
    }
};

// ---- the per-pin face ---------------------------------------------------------

template <char PortLetter, uint8_t PinNum>
struct Pin {
    static_assert(PinNum < 16, "an STM32 GPIO port has 16 pins");
    static_assert(!port_exists(PortLetter) || pad_bonded(PortLetter, PinNum),
                  "brio Pin: the build's package does not bond this pad (stm32g0/device_tables.hpp, "
                  "package_port_pads: the LQFP48 of the G0B1 bonds of ports C, D and F only PC6, "
                  "PC7, PC13..PC15, PD0..PD3 and PF0..PF2; the LQFP64 has no PD7, PD10..PD15, no "
                  "PF3 up and no port E; the LQFP32 of the G031 has no PB10..PB15 and no port D)");
    using P = Port<PortLetter>;

    Pin() = delete;

    static constexpr char port_letter = PortLetter;
    static constexpr uint8_t pin_number = PinNum;
    static constexpr uint32_t mask = 1u << PinNum;

    static GPIO_TypeDef& port() { return P::regs(); }

    /// Runtime descriptor for events (see PinRef).
    static PinRef ref() { return {&port(), mask}; }

    /// PwmChannel role: a pin is a one-step dimmer.
    static constexpr uint16_t max = 1;
    static void duty(uint16_t v) { if (v) set(); else clear(); }

    // ---- values (BSRR/BRR: atomic, any context) ----------------------------------
    /// Drive the pad high / low / the other way, or read it: one store or
    /// one load, atomic, from any context. The port must have been
    /// configured first (its clock is then open); a store into an
    /// unclocked port is dropped in silence.
    static void set()    { port().BSRR = mask; }
    static void clear()  { port().BRR = mask; }
    static void toggle() { P::out_toggle(mask); }
    static bool read()   { return (port().IDR & mask) != 0u; }
    static bool read_out() { return (port().ODR & mask) != 0u; }
    static bool is_output() {
        return ((port().MODER >> (2u * PinNum)) & 0x3u) == static_cast<uint32_t>(PinMode::output);
    }

    /// Whether this pad carries a Type-C dead-battery pull-down out of a
    /// power-on (fact 4): every configuring verb below then releases it
    /// first, and on every other pad that release is not compiled.
    static constexpr bool dead_battery = (P::dead_battery_pads & mask) != 0u;

    // ---- configuration (setup / kernel time) ------------------------------------
    /// Push-pull output, low speed, no pull, driving whatever ODR holds.
    /// Opens the port's clock; a read-modify-write of the port's
    /// registers, so setup or an active object's handler, not an
    /// interrupt handler racing another configuring call (the header
    /// comment says why).
    static void output(const PinConfig& cfg = {}) {
        if constexpr (dead_battery) {
            P::release_dead_battery();
        }
        P::configure_fields(mask, PinMode::output, cfg, PinFunction::af0);
    }
    /// Output that starts at a known level: the port's clock is opened
    /// first (a BSRR/BRR store into an unclocked port is dropped in
    /// silence, 5.2.17 - fact 1 above), then the value is written before
    /// the mode switches, so the pad never glitches through the old ODR.
    /// The second clock(true) inside output(cfg) is idempotent.
    static void output(bool level, const PinConfig& cfg = {}) {
        P::clock(true);
        if (level) set(); else clear();
        output(cfg);
    }
    static void input(PinPull p = PinPull::none) {
        if constexpr (dead_battery) {
            P::release_dead_battery();
        }
        P::configure_fields(mask, PinMode::input, {.pull = p}, PinFunction::af0);
    }
    /// Analog mode: input buffer off, the reset and lowest-power state.
    static void analog() {
        if constexpr (dead_battery) {
            P::release_dead_battery();
        }
        P::configure_fields(mask, PinMode::analog, {}, PinFunction::af0);
    }
    /// Hand the pad to a peripheral: AF `fn`, with the driver options in
    /// `cfg` (an open-drain I2C line, a fast SPI clock). The number is
    /// the datasheet's for that signal on that pad and nothing here can
    /// check it; a peripheral's input reads a pad that is not in this
    /// mode as low, whatever its level (docs/stm32g0/port.md).
    static void function(PinFunction fn, const PinConfig& cfg = {}) {
        if constexpr (dead_battery) {
            P::release_dead_battery();
        }
        P::configure_fields(mask, PinMode::alternate, cfg, fn);
    }
    /// Give the pad back to its reset state (analog, no pull). A
    /// dead-battery pull-down released before stays released (fact 4).
    static void release() { analog(); }
    static bool has_function() {
        return ((port().MODER >> (2u * PinNum)) & 0x3u) == static_cast<uint32_t>(PinMode::alternate);
    }
    /// The pad's pull alone (PUPDR), on a port already configured.
    static void pull(PinPull p) {
        if constexpr (dead_battery) {
            P::release_dead_battery();
        }
        P::write_field2(port().PUPDR, mask, static_cast<uint8_t>(p));
    }

};

/**
 * The explicit release, for a pad no verb configures.
 *
 * Every configuring verb above releases the pull-down of the pad it
 * configures (fact 4). This verb is for the program that wants the
 * pull-down gone from a pad it does NOT configure - left analog, its
 * reset state, with nothing on it. `instance` is the manual's own
 * 1-based UCPD numbering; `on` false sets that instance's strobe. False,
 * and nothing written, for `on` true (the strobe only ever releases: only
 * a power-on connects the pull-down again, 7.3.16 and 8.1.1) and for an
 * instance this part has not got.
 *
 * The verb lives with the pads because this stratum has no UCPD driver.
 * The day one is built, the UCPD's own sequence takes these pads - its
 * Rd or Rp programmed BEFORE the strobe, 7.3.16 - and the strobe moves
 * there (docs/stm32g0/port.md, "Not covered yet").
 */
inline bool ucpd_dead_battery(uint8_t instance, bool on) {
    const uint32_t bit = ucpd_strobe_bit(instance);
    if (on || bit == 0u) {
        return false;
    }
    ucpd_strobe(bit);
    return true;
}

/// A compile-time set of pins of possibly different ports - the mask
/// form is per port, so this is the per-port grouping helper the bus
/// drivers use for "these lines, all inputs now".
template <typename... Pins>
struct PinSet {
    static void configure(PinMode mode, const PinConfig& cfg = {}) {
        (Pins::P::configure_mask(Pins::mask, mode, cfg), ...);
    }
};

} // namespace brio
