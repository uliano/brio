/*
 * pin.hpp
 *
 * The STM32H5's I/O pins (GPIO, RM0481 ch. 13): what a program uses to
 * drive an LED, read a button, or hand a pad to a peripheral. A pin is a
 * type, `Pin<'B', 2>` for PB2, with the letter and the number fixed when
 * the program is compiled; its functions configure the pin and drive or
 * read it. The header has the two faces every target's pin header offers:
 *
 *  Port<'A'>       the port as a resource - one GPIOx block: 16-bit mask
 *                  operations on ODR/IDR through the write-only BSRR/BRR
 *                  set/reset registers, the bus clock that gates the block,
 *                  and the per-pin mode/type/speed/pull/AF fields written
 *                  for a mask of pins at once;
 *  Pin<'B', 2>     the per-pin face: direction and value, the configuring
 *                  functions, the alternate-function hand-over, a
 *                  PwmChannel (max 1) and a PinRef factory.
 *
 *   using Led = brio::Pin<'B', 2>;          // the WeAct boards' blue LED
 *   Led::output(false);                     // push-pull, starting dark
 *   Led::toggle();
 *   Key::input(brio::PinPull::down);        // PC13, pressed = high
 *   Tx::function(brio::PinFunction::af7);   // USART1_TX on PA9
 *
 * Which context may call what. set and clear are single BSRR/BRR stores
 * and read a single IDR load, atomic by the silicon and safe from any
 * context; toggle is an ODR load and a BSRR store that writes only its
 * own pin, so it is atomic against a handler that drives another pin of
 * the port, but two contexts toggling the SAME pin can lose one toggle.
 * An interrupt handler may therefore toggle a pin while the main loop
 * drives another of the same port. The configuring functions (output,
 * input, analog, function, release, pull, configure_mask) are
 * read-modify-write sequences on MODER, OTYPER,
 * OSPEEDR, PUPDR and AFR, registers with no set/clear twins, so two of
 * them racing on one port from two contexts can lose a field: call them
 * from setup and from an active object's handler (an active object is a
 * component of a brio program with its own event queue, served one event
 * at a time by the kernel, kernel/active_object.hpp), never from an
 * interrupt handler that may interrupt another configuring call. None of
 * them waits beyond the port clock's enable readback, and none masks
 * interrupts.
 *
 * A verb on PB13 or PB14 (fact 6) also READS PWR_UCPDR, which needs no
 * clock gate, and writes it only while UCPD_DBDIS is clear - the first
 * configuring verb on either pad, or the first after a program cleared
 * the bit: the value read, with the bit set. After that a verb writes
 * nothing. Nothing else in brio writes the register (its other bit,
 * UCPD_STBY, belongs to a UCPD driver, which this stratum has not got). A
 * handler's release landing inside main's sets the same bit twice and
 * loses nothing. What a race can lose is a program's own write of the
 * register - clearing the bit to give the behaviour back - against a
 * release in another context: whichever store comes last stands. So such
 * a write, like the first configuring verb on PB13 or PB14, is made in
 * main context; a later verb, in any context, writes nothing and races
 * nothing.
 *
 * The facts of this silicon that shape everything below (RM0481 13.3,
 * 13.4; DS14258 4.1 for the STM32H562 and H563, DS14540 4.1 for the
 * STM32H523):
 *
 * 1. The port has a clock, and it is off at reset. RCC_AHB2ENR's GPIOxEN
 *    gates the whole block (11.8.27), and "when the peripheral clock is
 *    not active, read or write accesses to the peripheral registers are
 *    not supported" (11.4.16). So every configuring function here but
 *    pull() switches the port's clock on first (an idempotent
 *    read-modify-write of one RCC bit plus the readback that covers
 *    11.4.16's two cycles); pull() rewrites the pin's PUPDR field alone
 *    and, like the value functions, opens nothing, because a pin one has
 *    configured has a clocked port by construction - on a port nothing has
 *    opened yet it writes into a register that is not there. Nothing here turns a port clock off - a second pin of
 *    the same port would lose its block (Port<L>::clock(false) exists for a
 *    program-wide decision).
 * 2. Out of reset every pad is analog (input buffer off, the lowest-power
 *    state) except the debug port's: PA13 (SWDIO), PA14 (SWCLK), PA15
 *    (JTDI), PB3 (JTDO/SWO) and PB4 (NJTRST) are in their alternate
 *    function (13.4.1's reset values 0xABFFFFFF and 0xFFFFFEBF). The input
 *    buffer is on in input, output and alternate modes, so read() reads
 *    the pad whenever the pin is not analog.
 * 3. There is no pin interrupt in GPIO: edges are the EXTI's, a chapter
 *    of its own (RM0481 ch. 18). Alternate functions are a per-pin 4-bit
 *    number (AFRL/AFRH), and which peripheral signal AFn means on a given
 *    pad is a table of the data sheet (DS14258 tables 15 and 16, DS14540
 *    tables 14 and 15), not of
 *    the reference manual and not of the device header: a peripheral
 *    driver's pin claim names the AF, and nothing at compile time can
 *    check it. The bench is the check.
 * 4. THE PACKAGE decides which pads exist, finer than the port: the
 *    STM32H562's header declares ports A to I for every package, and the
 *    LQFP64 bonds 49 pads of them, the LQFP100 80 (DS14258 figures 5 and
 *    8); the STM32H523's declares ports A to H, and its LQFP48 bonds 35
 *    (DS14540 figure 5). The build names its package (stm32h5/device_tables.hpp), and a
 *    Pin on a pad the package has not got is refused at compile time, a
 *    PinSel answers valid() false: a register write to an unbonded pad
 *    would succeed and drive nothing.
 * 5. PC13, PC14 and PC15 are supplied through the backup domain's power
 *    switch, which sinks little: as outputs they run at 2 MHz at most into
 *    30 pF and must never source current, an LED's for one (DS14258 table
 *    14, note 3; DS14540 table 13, note 2); PC14/PC15 carry the LSE
 *    crystal on boards that fit one. Nothing here refuses them: a key on
 *    PC13, or an LED it sinks, is the WeAct boards' own use. And a pad a
 *    package does not bond is "configured as an output tied to VSS"
 *    (DS14258 table 14, note 2; DS14540 table 13, note 1) - the reason
 *    fact 4 refuses it.
 * 6. Two pads can come out of a reset holding a Type-C pull-down. PB13
 *    and PB14 are UCPD1's CC1 and CC2 (DS14258 table 14, DS14540 table
 *    13), and after every reset the "dead battery" behaviour is enabled,
 *    which "may have a pull-down effect" on them (RM0481 10.11.10),
 *    stronger than the port's own 30..50 kOhm pull (DS14258 table 58),
 *    until PWR_UCPDR.UCPD_DBDIS is set; 10.11.10 recommends setting it in
 *    every case, and this stratum has no UCPD driver. So every verb here
 *    that CONFIGURES one of those pads - output, input, analog, function,
 *    release, pull, and configure_mask and PinSet for a mask that names
 *    one - sets UCPD_DBDIS first. Where the pad is a type the choice is
 *    made when the program compiles: a Pin on any other pad, or on the
 *    H503, whose header has no UCPD, carries no code for it. The bit acts
 *    on both pads, so configuring PB13 releases PB14 too. The value verbs
 *    never touch it. A pad no verb configures keeps the reset state;
 *    a system reset clears the bit and gives the behaviour back (a
 *    Standby exit leaves it, 10.11.10). The cost, read in the release
 *    listing: a call to a shared body of seven instructions, one load of
 *    PWR_UCPDR and one branch, the store made only while the bit is
 *    clear. That Rd is what a Type-C source powers a board through: on a
 *    board whose only Rd on a CC line is this one - the line tied to PB13
 *    or PB14 and to its arming pad (PA9 for CC1, while the option bit
 *    USBPD_DIS reads 0; PC9 for CC2) - configuring EITHER pad cuts the
 *    supply, and the board resets in a loop on its Type-C port
 *    (docs/stm32h5/port.md, "A board powered from its Type-C port resets
 *    in a loop").
 *
 * What this header declines, with the reason (docs/stm32h5/port.md has
 * the whole inventory): the I/O compensation cell (SBS, RM0481 14.3.4) - it
 * trims the output stage's slew against process, voltage and temperature
 * to lower supply noise, the output-timing table DS14258 table 63 is
 * stated without it, and the peripheral timing tables that do assume it
 * (SPI, OCTOSPI, SDMMC, FMC) make it the business of the first such
 * peripheral's driver, not of a pin; HSLVR, the high-speed low-voltage
 * mode (for a supply below 2.7 V; the boards run at 3.3 V); LCKR, the
 * configuration lock (born with its first user); SECCFGR (TrustZone is
 * out of this stratum).
 */

#pragma once

#include <stdint.h>

#include "stm32h5xx.h"

#include "stm32h5/clock.hpp"
#include "stm32h5/device_tables.hpp"
#include "util/pwm_channel.hpp"

namespace brio {

/// Whether this device has GPIO port `letter` at all (the device header's
/// GPIOx_BASE is the authority; stm32h5/device_tables.hpp).
constexpr bool port_exists(char letter) { return gpio_port_present(letter); }

/// Runtime pin descriptor: lets a pin chosen at compile time travel inside
/// a request event (the CS/DC of a SPI transaction, asserted by the bus AO
/// and not by its client). A null PinRef (the default) means "no such
/// pin": set/clear are no-ops, so an optional pin costs one branch. Build
/// one with Pin<...>::ref(). The stores are BSRR/BRR: write-one registers
/// (13.4.7, 13.4.11), atomic on the silicon, legal from any context; the
/// two edges are forced inline so an edge is a load, a test and a store,
/// never a call.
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

// ---- pin configuration vocabulary (13.4.1 .. 13.4.11) ----------------------------

/// GPIOx_MODER, two bits per pin.
enum class PinMode : uint8_t { input = 0, output = 1, alternate = 2, analog = 3 };

/// GPIOx_PUPDR. Reserved code 3 is not spelled.
enum class PinPull : uint8_t { none = 0, up = 1, down = 2 };

/// GPIOx_OSPEEDR: the output driver's slew class (DS14258 table 63 gives
/// the frequency each reaches per load and supply). `low` is the reset
/// value of every pin but the debug port's.
enum class PinSpeed : uint8_t { low = 0, medium = 1, high = 2, very_high = 3 };

/// GPIOx_AFRL/AFRH: the alternate function NUMBER. Which signal it is on a
/// given pad is the data sheet's table, not this enum's business.
enum class PinFunction : uint8_t {
    af0 = 0, af1, af2, af3, af4, af5, af6, af7,
    af8, af9, af10, af11, af12, af13, af14, af15,
};

/// What a configuring verb writes besides the mode. Open-drain applies to
/// output and alternate modes (13.4.2); the pull to any mode but analog,
/// where it is kept off.
struct PinConfig {
    PinPull pull = PinPull::none;
    bool open_drain = false;
    PinSpeed speed = PinSpeed::low;
};

/// A pin claim a peripheral driver can carry in a constexpr config: the
/// port letter, the pin number and the AF the data sheet gives that signal
/// on that pad. valid() is false on a pad the build's package does not
/// bond.
struct PinSel {
    char port = 0;
    uint8_t pin = 0;
    PinFunction function = PinFunction::af0;

    constexpr bool valid() const { return pad_bonded(port, pin); }
};

// ---- the dead-battery release (fact 6) ----------------------------------------

/// See that PWR_UCPDR.UCPD_DBDIS (stm32h5/device_tables.hpp's
/// ucpd_dead_battery_bit) stands set: the dead-battery pull-down
/// behaviour leaves PB13 and PB14 (RM0481 10.11.10). The register sits
/// in PWR, which is always clocked. The bit is READ first, and where it
/// stands nothing is written; where it is clear it is set, the value
/// read written back with the bit. So after the first configuring verb
/// a later one costs a load and a branch and writes nothing (fact 6
/// says what that buys). Called only where ucpd_dead_battery_bit is
/// not 0.
inline void ucpd_dead_battery_disable() {
    volatile uint32_t& ucpdr = *reinterpret_cast<volatile uint32_t*>(ucpd_dead_battery_register);
    const uint32_t now = ucpdr;
    if ((now & ucpd_dead_battery_bit) == 0u) {
        ucpdr = now | ucpd_dead_battery_bit;
    }
}

// ---- the port resource ------------------------------------------------------

/// Port<'A'>: one GPIOx block - the mask operations a single pin cannot
/// express and the field engine every Pin<L, n> delegates to.
template <char L>
struct Port {
    static_assert(port_exists(L),
                  "brio Port: this device has no GPIO port of that letter (the device header "
                  "declares no GPIOx_BASE for it)");

    Port() = delete;

    static constexpr char letter = L;

    /// The pads of this port the build's package bonds (all sixteen where
    /// the package was not read).
    static constexpr uint16_t bonded = package_port_pads(L);

    /// The pads of this port that carry the Type-C dead-battery pull-down
    /// (fact 6): PB13 and PB14 on a part with a UCPD, none anywhere else.
    static constexpr uint16_t dead_battery_pads = ucpd_dead_battery_pads(L);

    static GPIO_TypeDef& regs() { return *reinterpret_cast<GPIO_TypeDef*>(gpio_port_base(L)); }

    // ---- the bus clock (RCC_AHB2ENR, 11.8.27) -------------------------------------
    static void clock(bool on) { Rcc::ahb2_clock(gpio_port_enable_bit(L), on); }
    static bool clock() { return Rcc::ahb2_clock(gpio_port_enable_bit(L)); }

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
    /// The whole configuration of a mask of pins in `mode`: the AF nibble
    /// first (so the pad never spends a cycle on the wrong function once
    /// the mode switches), then type, speed, pull, and the mode LAST - the
    /// store that hands the pad over. Turns the port clock on first. A
    /// mask that names PB13 or PB14 releases their dead-battery pull-down
    /// before any of that (fact 6). The mask is a value here, so on port B
    /// of a part with a UCPD the test is made when the verb runs - a test
    /// and a branch, gone where the call is inlined with a constant mask;
    /// on every other port the test is not compiled at all.
    [[gnu::always_inline]] static void configure_mask(uint32_t pins, PinMode mode, const PinConfig& cfg,
                                                      PinFunction fn = PinFunction::af0) {
        if constexpr (dead_battery_pads != 0u) {
            if ((pins & dead_battery_pads) != 0u) {
                ucpd_dead_battery_disable();
            }
        }
        configure_fields(pins, mode, cfg, fn);
    }

private:
    template <char, uint8_t>
    friend struct Pin;

    /// Write a 2-bit field (MODER/OSPEEDR/PUPDR layout) for every pin in
    /// `pins`. One read-modify-write per register. Private, as the field
    /// writes below are: a pad is configured through the verbs, which
    /// release its dead-battery pull-down (fact 6).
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
                  "brio Pin: the build's package does not bond this pad (DS14258 4.1: the LQFP64 "
                  "has no PB9, PB11, PD0..PD1, PD3..PD15 and no port E; the LQFP100 has no PB11 "
                  "and no PE1; DS14540 4.1: the STM32H523's LQFP48 has no PB9, PB11, PC0..PC12 "
                  "and no port D or E)");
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
    /// configured first (its clock is then open).
    static void set()    { port().BSRR = mask; }
    static void clear()  { port().BRR = mask; }
    static void toggle() { P::out_toggle(mask); }
    static bool read()   { return (port().IDR & mask) != 0u; }
    static bool read_out() { return (port().ODR & mask) != 0u; }
    static bool is_output() {
        return ((port().MODER >> (2u * PinNum)) & 0x3u) == static_cast<uint32_t>(PinMode::output);
    }

    /// Whether this pad carries the Type-C dead-battery pull-down (fact 6):
    /// every configuring verb below then releases it first, and on every
    /// other pad that release is not compiled.
    static constexpr bool dead_battery = (P::dead_battery_pads & mask) != 0u;

    // ---- configuration (setup / kernel time) ------------------------------------
    /// Push-pull output, low speed, no pull, driving whatever ODR holds.
    /// Opens the port's clock; a read-modify-write of the port's registers,
    /// so setup or an active object's handler, not an interrupt handler
    /// racing another configuring call (the header comment says why).
    static void output(const PinConfig& cfg = {}) {
        if constexpr (dead_battery) {
            ucpd_dead_battery_disable();
        }
        P::configure_fields(mask, PinMode::output, cfg, PinFunction::af0);
    }
    /// Output that starts at a known level: the port's clock is opened
    /// first, then the value is written before the mode switches, so the
    /// pad never glitches through the old ODR.
    static void output(bool level, const PinConfig& cfg = {}) {
        P::clock(true);
        if (level) set(); else clear();
        output(cfg);
    }
    static void input(PinPull p = PinPull::none) {
        if constexpr (dead_battery) {
            ucpd_dead_battery_disable();
        }
        P::configure_fields(mask, PinMode::input, {.pull = p}, PinFunction::af0);
    }
    /// Analog mode: input buffer off, the reset and lowest-power state.
    static void analog() {
        if constexpr (dead_battery) {
            ucpd_dead_battery_disable();
        }
        P::configure_fields(mask, PinMode::analog, {}, PinFunction::af0);
    }
    /// Hand the pad to a peripheral: AF `fn`, with the driver options in
    /// `cfg`. The number is the data sheet's for that signal on that pad
    /// and nothing here can check it; a peripheral's input reads a pad that
    /// is not in this mode as low, whatever its level.
    static void function(PinFunction fn, const PinConfig& cfg = {}) {
        if constexpr (dead_battery) {
            ucpd_dead_battery_disable();
        }
        P::configure_fields(mask, PinMode::alternate, cfg, fn);
    }
    /// Give the pad back to its reset state (analog, no pull). A
    /// dead-battery pull-down released before stays released until the
    /// next reset (fact 6).
    static void release() { analog(); }
    static bool has_function() {
        return ((port().MODER >> (2u * PinNum)) & 0x3u) == static_cast<uint32_t>(PinMode::alternate);
    }
    /// The pad's pull alone (PUPDR), on a port already configured.
    static void pull(PinPull p) {
        if constexpr (dead_battery) {
            ucpd_dead_battery_disable();
        }
        P::write_field2(port().PUPDR, mask, static_cast<uint8_t>(p));
    }

};

/// A compile-time set of pins of possibly different ports - the mask form
/// is per port, so this is the per-port grouping helper the bus drivers
/// use for "these lines, all inputs now".
template <typename... Pins>
struct PinSet {
    static void configure(PinMode mode, const PinConfig& cfg = {}) {
        (Pins::P::configure_mask(Pins::mask, mode, cfg), ...);
    }
};

/**
 * The explicit release, for a pad no verb configures.
 *
 * Every configuring verb above releases the pull-down of the pad it
 * configures (fact 6). This verb is for the program that wants it gone
 * from PB13 or PB14 while it does NOT configure them - left analog, their
 * reset state. It sets PWR_UCPDR.UCPD_DBDIS and answers whether the bit
 * reads back set; false, and nothing written, on a part whose header has
 * no UCPD. The option bit USBPD_DIS (FLASH_OPTSR2, programmed through
 * RM0481 7.11.24 and read back in 7.11.23) is a second switch, kept
 * across resets and power-ons until the option bytes are programmed
 * again, that stops the behaviour on CC1 (PB13) alone; this stratum
 * reads and writes no option byte for it.
 *
 * The verb lives with the pads because this stratum has no UCPD driver.
 * The day one is built, the UCPD's own sequence takes these pads - its
 * Rd or Rp programmed BEFORE the bit is set, RM0481 62.4.6 - and the
 * release moves there (docs/stm32h5/port.md, "Not covered yet").
 */
inline bool ucpd_dead_battery_release() {
    if constexpr (ucpd_dead_battery_bit == 0u) {
        return false;
    } else {
        ucpd_dead_battery_disable();
        return (*reinterpret_cast<volatile uint32_t*>(ucpd_dead_battery_register) & ucpd_dead_battery_bit) != 0u;
    }
}

} // namespace brio
