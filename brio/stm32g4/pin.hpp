/*
 * pin.hpp
 *
 * The STM32G4's I/O pins (GPIO, RM0440 ch. 9): what a program uses to
 * drive an LED, read a button, or hand a pad to a peripheral. A pin is a
 * type, `Pin<'C', 6>` for PC6, with the letter and the number fixed when
 * the program is compiled; its functions configure the pin and drive or
 * read it. The header has the two faces every target's pin header
 * offers:
 *
 *  Port<'A'>       the port as a resource - one GPIOx block: 16-bit mask
 *                  operations on ODR/IDR through the atomic BSRR/BRR
 *                  set/reset registers, the bus clock that gates the
 *                  block, and the per-pin mode/type/speed/pull/AF fields
 *                  written for a mask of pins at once;
 *  Pin<'C', 6>     the per-pin face: direction and value, the
 *                  configuring functions, the alternate-function
 *                  handoff, a PwmChannel (max 1) and a PinRef factory.
 *
 *   using Led = brio::Pin<'C', 6>;    // the WeAct board's blue LED
 *   using Key = brio::Pin<'C', 13>;   // its key, pressed high
 *   using Tx = brio::Pin<'A', 2>;     // the console's TX
 *   Led::output();
 *   Led::toggle();
 *   Key::input(brio::PinPull::down);
 *   Tx::function(brio::PinFunction::af7);   // USART2_TX on PA2
 *
 * Which context may call what. set, clear and read are single BSRR/BRR
 * stores or IDR loads, atomic by the silicon; toggle is a load of ODR and
 * one BSRR store, so a handler driving the SAME pin between the two is
 * undone, while one driving any OTHER pin of the port is not. All four
 * are safe from any context in that sense: an interrupt handler may
 * toggle a pin while the main loop drives another of the same port,
 * which is what
 * PinRef's set()/clear() inside a bus active object's request depend
 * on (an active object is a component of a brio program with its own
 * event queue, served one event at a time by the kernel,
 * kernel/active_object.hpp). The configuring functions (output, input,
 * analog, function, release, pull, configure_mask) are read-modify-write
 * sequences on MODER/OTYPER/OSPEEDR/PUPDR/AFR, registers with no
 * set/clear twins, so two of them racing on one port from two contexts
 * (a handler and the loop) can lose a field: call them from setup and
 * from an active object's handler, never from an interrupt handler that
 * may interrupt another configuring call. None of them waits beyond the
 * port clock's enable readback, and none masks interrupts.
 *
 * A verb on PB4 or PB6 (below) also READS RCC_APB1ENR1 and PWR_CR3, and
 * writes them only while PWR's clock gate (APB1ENR1.PWREN) or
 * UCPD1_DBDIS is clear - the first configuring verb on either pad, or the
 * first after ucpd_dead_battery(true): the gate opened by a
 * read-modify-write of APB1ENR1 with its read-back, the bit set by one of
 * PWR_CR3. After that a verb writes neither. Who else writes them:
 * APB1ENR1 is the clock gate of every driver on that bus (USART2 to 5,
 * TIM2 to 7, SPI2 and SPI3, the I2Cs, each from its init()) and of the
 * power verbs (stm32g4/pwr.hpp, the clock task's), all from main context;
 * no brio handler body writes it (the clock's restore(), which a wake's
 * handler may call, reaches Pwr's verbs, and sets PWREN alone, which the
 * release sets too). PWR_CR3 is written by the release and
 * ucpd_dead_battery() alone. What a race loses: a handler's FIRST release
 * landing inside main's read-modify-write of APB1ENR1 (a driver's init())
 * has PWREN cleared again by main's stale store - the bit already set and
 * kept, and every PWR verb opens the gate again; one landing inside
 * main's ucpd_dead_battery(true) is undone, the pull-downs back; and a
 * handler's write of either register landing inside main's first release
 * is undone by the release's store. So the first configuring verb on PB4
 * or PB6 is made in main context, as every driver's init() makes it, and
 * so is ucpd_dead_battery(); a later verb, in any context, writes no
 * shared register and races nothing.
 *
 * Three facts of this silicon shape everything below.
 *
 * 1. The port has a clock, and it is off at reset. RCC_AHB2ENR.GPIOxEN
 *    gates the whole block (RM0440 7.4.15, reset value 0): with it clear
 *    the port's registers are not accessible (the register's note: "read
 *    or write access is not supported"). So every configuring function
 *    here switches the port's clock on first (an idempotent
 *    read-modify-write of one RCC bit plus the readback that covers the
 *    enable delay); the value functions (set/clear/toggle/read) do not,
 *    because a pin one has configured has a clocked port by
 *    construction. Nothing here ever turns a port clock off - a second
 *    pin of the same port would lose its block; releasing a port is a
 *    program-wide decision (Port<L>::clock(false) exists for it).
 * 2. The input buffer is on in input, output and AF modes and off in
 *    analog mode (9.3.1). Analog mode is the reset state of every pin but
 *    the debug pads (PA13, PA14, PA15, PB3, PB4: 9.4.1's reset value of
 *    GPIOA_MODER and GPIOB_MODER) and is also the low-power parking
 *    state.
 * 3. There is no pin interrupt in GPIO. Edge and level senses are the
 *    EXTI's, reached through SYSCFG's multiplexer, and no EXTI driver
 *    exists on this stratum yet. Alternate functions are a per-pin 4-bit
 *    number (AFRL/AFRH), and which peripheral signal AFn means on a given
 *    pad is a table of the data sheet (DS12288 table 13), not of the
 *    reference manual: a peripheral driver's pin claim names the AF and
 *    nothing can check it against a header symbol, because the device
 *    header does not carry the pin table at all. The bench is the check.
 *
 * Which pads exist is two facts, both stm32g4/device_tables.hpp's. The
 * PORTS are the device header's: A to G on every part. Which PINS of a
 * present port are bonded is the package's, which the header does not
 * know and the build names (stm32g4/cmake/stm32g4-parts.cmake): a Pin on
 * a pad the build's package does not bond is refused at compile time -
 * PC6 on the LQFP48, PD3 on the LQFP64 - where it would configure a
 * register nobody wired. A build that names no package is checked at the
 * port level alone.
 *
 * The pads that are not plain GPIOs out of reset (docs/stm32g4/port.md
 * has the table): the debug port (PA13 SWDIO, PA14 SWCLK, PA15 JTDI, PB3
 * JTDO, PB4 NJTRST - in their AF0 with pulls at reset, 9.3.1); PB4 and PB6,
 * which carry the UCPD's dead-battery pull-downs (the next paragraph); PB8, which is
 * BOOT0 at reset when the option bit nSWBOOT0 is set; PG10, which is NRST
 * unless the option bits NRST_MODE make it a GPIO; PF0/PF1 (the HSE's
 * pads) and PC14/PC15 (the LSE's), which the oscillators take over when
 * they run.
 *
 * The dead-battery pull-downs. PB6 and PB4 are UCPD1's CC1 and CC2, and
 * out of every reset each may carry a 5.1 kOhm pull-down (the Type-C
 * "dead battery" Rd) - switched on by a HIGH level on another pad: PA9
 * (UCPD1_DBCC1) for PB6, PA10 (UCPD1_DBCC2) for PB4 (DS12288 table 12,
 * note 6; RM0440 47.4.3) - against the port's own 25..55 kOhm pull
 * (DS12288 table 54). A UART's idle line on PA9 or PA10 is enough to arm
 * it. PWR_CR3.UCPD1_DBDIS, set, removes both until a system reset (RM0440
 * 6.4.3, whose advice is to set it in every case), and this stratum has
 * no UCPD driver. So every verb here that CONFIGURES PB4 or PB6 - output,
 * input, analog, function, release, pull, and configure_mask and PinSet
 * for a mask that names one - sets UCPD1_DBDIS first. Where the pad is a
 * type the choice is made when the program compiles: a Pin on any other
 * pad, or on the G411 or G414, whose headers have no such bit, carries no
 * code for it. The bit acts on both pads, so configuring PB6 releases PB4
 * too. The value verbs never touch it. A pad no verb configures keeps
 * the reset state; a system reset clears the bit and gives the
 * pull-downs back (a Standby exit leaves it, 6.4.3). The cost, read in
 * the release listing: the first verb calls a shared body that reads the
 * gate and the bit, opens the gate and sets the bit - some twenty
 * instructions, five loads and two stores of peripheral registers; every
 * later verb calls it to two loads and two branches, ten instructions,
 * and no store. PB4 is also the JTAG's NJTRST (AF0 out of reset): a
 * program debugged over JTAG rather than SWD leaves PB4 to the debug
 * port and so never configures it, and with PA10 high the pull-down holds
 * the TAP in reset - such a program calls ucpd_dead_battery(false) at
 * boot (RM0440 47.4.3). That Rd is what a Type-C source powers a board
 * through: on a board whose only Rd on a CC line is this one - the line
 * tied to PB4 or PB6 and to its arming pad - configuring EITHER pad cuts
 * the supply, and the board resets in a loop on its Type-C port
 * (docs/stm32g4/port.md, "A board powered from its Type-C port resets in
 * a loop").
 */

#pragma once

#include <stdint.h>

#include "stm32g4xx.h"

#include "stm32g4/clock.hpp"
#include "stm32g4/device_tables.hpp"
#include "util/pwm_channel.hpp"

namespace brio {

/// Whether this device bonds out GPIO port `letter` at all (the device
/// header's GPIOx_BASE is the authority; stm32g4/device_tables.hpp).
constexpr bool port_exists(char letter) { return gpio_port_present(letter); }

/// Runtime pin descriptor: lets a pin chosen at compile time travel
/// inside a request event (the CS/DC of a SPI transaction, asserted by
/// the bus AO and not by its client). A null PinRef (the default) means
/// "no such pin": set/clear are no-ops, so an optional pin costs one
/// branch. Build one with Pin<...>::ref(). The stores are BSRR/BRR:
/// atomic on the silicon, legal from any context.
///
/// The two edges are forced inline: left to -Os, gcc may keep the body
/// behind its call sites, and an edge would cost a BL and a return on
/// top of its few instructions. Inline, an edge is the port pointer's load, the null test, the mask's load and
/// one BSRR or BRR store (9.4.7, 9.4.11: write-one registers, so no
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

// ---- pin configuration vocabulary (9.4.1 .. 9.4.11) ---------------------------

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
/// output and alternate modes (9.4.2); the pull to any mode but analog,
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

// ---- the dead-battery release (the header comment's last paragraph) ---------------

/// See that PWR_CR3.UCPD1_DBDIS (stm32g4/device_tables.hpp's
/// ucpd_dead_battery_bit) stands set: the dead-battery pull-downs leave
/// PB4 and PB6 (RM0440 6.4.3). The bit is READ first, and where it
/// stands nothing is written; PWR's registers cannot be read with its
/// bus clock off (7.2.17), so the read is made only where
/// RCC_APB1ENR1.PWREN stands too. Where either is clear, PWR's clock is
/// opened, with its read-back (stm32g4/pwr.hpp), and the bit set by a
/// read-modify-write. So after the first configuring verb a later one
/// costs two loads and two branches and writes no shared register (the
/// header comment says what that buys). Called only where the bit is
/// not 0.
inline void ucpd_dead_battery_disable() {
    if ((RCC->APB1ENR1 & RCC_APB1ENR1_PWREN) != 0u && (PWR->CR3 & ucpd_dead_battery_bit) != 0u) {
        return;
    }
    Pwr::clock_on();
    PWR->CR3 = PWR->CR3 | ucpd_dead_battery_bit;
}

// ---- the port resource ------------------------------------------------------

/// Port<'A'>: one GPIOx block - the mask operations a single pin cannot
/// express and the field engine every Pin<L, n> delegates to.
template <char L>
struct Port {
    static_assert(port_exists(L),
                  "brio Port: this device has no GPIO port of that letter (the device "
                  "header declares no GPIOx_BASE for it; ports A..G exist on every STM32G4)");

    Port() = delete;

    static constexpr char letter = L;

    /// The pads of this port the build's package bonds (all sixteen where
    /// the package was not read).
    static constexpr uint16_t bonded = package_port_pads(L);

    /// The pads of this port that carry a UCPD dead-battery pull-down (the
    /// header comment): PB4 and PB6 on a part with the bit, none anywhere
    /// else.
    static constexpr uint16_t dead_battery_pads = ucpd_dead_battery_pads(L);

    static GPIO_TypeDef& regs() { return *reinterpret_cast<GPIO_TypeDef*>(gpio_port_base(L)); }

    // ---- the bus clock (RCC_AHB2ENR, 7.4.15) ------------------------------------
    static void clock(bool on) { Rcc::ahb2_clock(gpio_port_clock_mask(L), on); }
    static bool clock() { return (RCC->AHB2ENR & gpio_port_clock_mask(L)) != 0u; }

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
    /// first (the AF is selected before the mode switches,
    /// so the pad never spends a cycle on the wrong function), then
    /// type, speed, pull, and the mode LAST - the store that hands the
    /// pad over. Turns the port clock on first. A mask that names PB4 or
    /// PB6 releases their dead-battery pull-downs before any of that (the
    /// header comment). The mask is a value here, so on port B of a part
    /// with the bit the test is made when the verb runs - a test and a
    /// branch, gone where the call is inlined with a constant mask; on
    /// every other port the test is not compiled at all.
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
    /// release its dead-battery pull-down.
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
                  "brio Pin: the build's package does not bond this pad (stm32g4/device_tables.hpp, "
                  "package_port_pads, from DS12288 table 12: the UFQFPN48 bonds of port C only PC4, "
                  "PC6, PC10, PC11 and PC13..PC15, the LQFP48 only PC13..PC15, neither has port D "
                  "or E; the LQFP64 bonds of port D PD2 alone)");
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
    /// Drive the pad high / low, or read it: one store or one load, atomic,
    /// from any context. toggle() is a load of ODR and one BSRR store: safe
    /// against another context driving OTHER pins of the port, not the
    /// same pin. The port must have been
    /// configured first (its clock is then open); a store into an
    /// unclocked port is dropped in silence.
    static void set()    { port().BSRR = mask; }
    static void clear()  { port().BRR = mask; }
    static void toggle() { P::out_toggle(mask); }
    [[gnu::always_inline]] static bool read() { return (port().IDR & mask) != 0u; }
    static bool read_out() { return (port().ODR & mask) != 0u; }
    static bool is_output() {
        return ((port().MODER >> (2u * PinNum)) & 0x3u) == static_cast<uint32_t>(PinMode::output);
    }

    /// Whether this pad carries a UCPD dead-battery pull-down (the header
    /// comment): every configuring verb below then releases it first, and
    /// on every other pad that release is not compiled.
    static constexpr bool dead_battery = (P::dead_battery_pads & mask) != 0u;

    // ---- configuration (setup / kernel time) ------------------------------------
    /// Push-pull output, low speed, no pull, driving whatever ODR holds.
    /// Opens the port's clock; a read-modify-write of the port's
    /// registers, so setup or an active object's handler, not an
    /// interrupt handler racing another configuring call (the header
    /// comment says why).
    static void output(const PinConfig& cfg = {}) {
        if constexpr (dead_battery) {
            ucpd_dead_battery_disable();
        }
        P::configure_fields(mask, PinMode::output, cfg, PinFunction::af0);
    }
    /// Output that starts at a known level: the port's clock is opened
    /// first (a BSRR/BRR store into an unclocked port is dropped in
    /// silence - fact 1 above), then the value is written before
    /// the mode switches, so the pad never glitches through the old ODR.
    /// The second clock(true) inside output(cfg) is idempotent.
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
    /// `cfg` (an open-drain I2C line, a fast SPI clock). The number is
    /// the datasheet's for that signal on that pad and nothing here can
    /// check it; a peripheral's input reads a pad that is not in this
    /// mode as low, whatever its level.
    static void function(PinFunction fn, const PinConfig& cfg = {}) {
        if constexpr (dead_battery) {
            ucpd_dead_battery_disable();
        }
        P::configure_fields(mask, PinMode::alternate, cfg, fn);
    }
    /// Give the pad back to its reset state (analog, no pull). A
    /// dead-battery pull-down released before stays released until the
    /// next reset.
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

/**
 * The explicit verb, for a pad no verb configures.
 *
 * Every configuring verb above releases the pull-downs of the pad it
 * configures (the header comment). This verb is for the program that
 * wants them gone from PB4 or PB6 while it does NOT configure them -
 * left in their reset state - and for the one that wants them back.
 * `on == false` releases them (UCPD1_DBDIS set); `on == true` gives them
 * back (the bit cleared) until a verb configures PB4 or PB6 again. False,
 * and nothing written, on a part whose device header has no such bit (the
 * G411 and the G414: stm32g4/device_tables.hpp's ucpd_dead_battery_bit).
 *
 * The verb lives with the pads because this stratum has no UCPD driver.
 * The day one is built, the UCPD's own sequence takes these pads - its
 * Rd or Rp programmed BEFORE the bit is set, RM0440 46.4.6 - and the
 * verb moves there (docs/stm32g4/port.md, "Not covered yet").
 */
inline bool ucpd_dead_battery(bool on) {
    if constexpr (ucpd_dead_battery_bit == 0u) {
        (void)on;
        return false;
    } else {
        if (on) {
            Pwr::clock_on();
            PWR->CR3 &= ~ucpd_dead_battery_bit;
        } else {
            ucpd_dead_battery_disable();
        }
        return true;
    }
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
