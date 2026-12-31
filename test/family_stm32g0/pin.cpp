// Pin family smoke TU: ports A..D and F exist on every STM32G0 (the
// device header's GPIOx_BASE, read through the reserve), so this TU
// instantiates one pin of each; port E is the G0B1 class's and is
// neg/pin_port_e_off_the_g0b1.cpp's business.
#include <type_traits>

#include <stddef.h>

#include "stm32g0/pin.hpp"

using namespace brio;

static_assert(port_exists('A') && port_exists('B') && port_exists('C') &&
              port_exists('D') && port_exists('F'));
static_assert(!port_exists('G') && !port_exists('Z'));
static_assert(gpio_port_clock_mask('A') == RCC_IOPENR_GPIOAEN);
static_assert(gpio_port_clock_mask('Z') == 0);

// THE PACKAGED VARIANTS: the family sweep builds this TU for the packages
// the bench carries too, and a `Pin` on a pad the build's package does
// not bond is refused (stm32g0/device_tables.hpp, pad_bonded()). A pad
// below that a package does not bond is replaced there by the same pin
// number on port A, which every package bonds whole.
template <char P, uint8_t N>
using Bonded = std::conditional_t<pad_bonded(P, N), Pin<P, N>, Pin<'A', N>>;

using Led = Pin<'A', 5>;
using Tx = Pin<'A', 2>;
using B0 = Pin<'B', 0>;
using C13 = Bonded<'C', 13>;
using D2 = Bonded<'D', 2>;
using F1 = Bonded<'F', 1>;

static_assert(Led::mask == (1u << 5));
static_assert(Led::max == 1);
static_assert(PinSel{'A', 2, PinFunction::af1}.valid());
static_assert(!PinSel{'A', 16, PinFunction::af1}.valid());
static_assert(!PinSel{'G', 0, PinFunction::af1}.valid());

// THE DEAD-BATTERY PADS (stm32g0/pin.hpp, fact 4): the configuring verbs
// release a Type-C pull-down on exactly PA8 and PB15 (UCPD1) and PD0 and
// PD2 (UCPD2) - DS13560 and DS12232 table 12 - on a part with the UCPD
// (the G071, G081, G0B1 and G0C1: the device header's UCPD1_BASE), where the build's package
// bonds them, and on no other pad of any port. The list below is written
// from the data sheets, not from the reserve, so a pad the reserve got
// wrong fails here.
constexpr bool cc_pad(char l, uint8_t p) {
    return (l == 'A' && p == 8u) || (l == 'B' && p == 15u) || (l == 'D' && (p == 0u || p == 2u));
}
constexpr int dead_battery_pads_selected() {
    int n = 0;
    for (char l = 'A'; l <= 'F'; ++l) {
        for (uint8_t p = 0; p < 16u; ++p) {
            if (ucpd_dead_battery_pad(l, p)) {
                if (!cc_pad(l, p) || !pad_bonded(l, p)) {
                    return -1;   // a pad that is not a CC pad of this package
                }
                ++n;
            }
        }
    }
    return n;
}
#if defined(UCPD1_BASE)
inline constexpr bool part_has_ucpd = true;
#else
inline constexpr bool part_has_ucpd = false;
#endif
// The G0 parts have both instances or neither (every header that
// declares UCPD1_BASE declares UCPD2_BASE), and every package read bonds
// all four pads where the part has them (the LQFP64's PD0 and PD2, the
// LQFP48's PD0..PD3; the LQFP32 is the G031's, which has no UCPD). The
// stm32g070xx.h and stm32g0b0xx.h headers declare the strobe bits and no
// UCPD1_BASE: nothing is selected there.
static_assert(ucpd_present(1) == part_has_ucpd && ucpd_present(2) == part_has_ucpd);
static_assert(dead_battery_pads_selected() == (part_has_ucpd ? 4 : 0));
static_assert(Pin<'A', 8>::dead_battery == part_has_ucpd);
static_assert(!Pin<'A', 9>::dead_battery && !Pin<'A', 10>::dead_battery && !Pin<'A', 5>::dead_battery);
static_assert(Port<'C'>::dead_battery_pads == 0u && Port<'F'>::dead_battery_pads == 0u);
// WHICH STROBE a port's pads set, written from RM0444 8.1.1 (SYSCFG_CFGR1:
// bit 9 UCPD1_STROBE, the strobe of PA8 and PB15; bit 10 UCPD2_STROBE, of
// PD0 and PD2) as numbers, not from the header's macros: a port mapped to
// the wrong instance, or an instance to the wrong bit, fails here.
static_assert(ucpd_strobe_bit(ucpd_dead_battery_instance('A')) == (part_has_ucpd ? (1u << 9) : 0u));
static_assert(ucpd_strobe_bit(ucpd_dead_battery_instance('B')) == (part_has_ucpd ? (1u << 9) : 0u));
static_assert(ucpd_strobe_bit(ucpd_dead_battery_instance('D')) == (part_has_ucpd ? (1u << 10) : 0u));
static_assert(ucpd_dead_battery_instance('C') == 0u && ucpd_dead_battery_instance('E') == 0u &&
              ucpd_dead_battery_instance('F') == 0u);

// THE GPIO DRIVER'S TABLE, the reset values written from RM0444 7.5.1,
// 7.5.3 and 7.5.4 as numbers.
static_assert(Stm32g0Gpio::has_brr && !Stm32g0Gpio::has_hslvr);
static_assert(Stm32g0Gpio::reset_state('A').moder == 0xEBFFFFFFu && Stm32g0Gpio::reset_state('A').ospeedr == 0x0C000000u &&
              Stm32g0Gpio::reset_state('A').pupdr == 0x24000000u);
static_assert(Stm32g0Gpio::reset_state('B').moder == 0xFFFFFFFFu && Stm32g0Gpio::reset_state('B').ospeedr == 0u &&
              Stm32g0Gpio::reset_state('B').pupdr == 0u);
static_assert(offsetof(GPIO_TypeDef, BRR) == GpioV2Regs::Brr::reg.offset);

void pin_verbs() {
    Led::output();
    // The level-first output: its contract is that the PORT CLOCK is
    // opened before the level store, so the level lands on a port nothing
    // else has configured yet (a store into an unclocked port is dropped).
    Led::output(true);
    Led::set();
    Led::clear();
    Led::toggle();
    (void)Led::read();
    (void)Led::read_out();
    (void)Led::is_output();
    Led::duty(1);
    Led::input(PinPull::up);
    Led::pull(PinPull::down);
    Led::analog();
    Led::release();
    Tx::function(PinFunction::af1, {.speed = PinSpeed::high});
    (void)Tx::has_function();
    B0::output({.open_drain = true});
    C13::input(PinPull::none);
    D2::output();
    F1::output();
    const PinRef r = Led::ref();
    r.set();
    r.clear();
    (void)r.valid();

    Port<'A'>::clock(true);
    (void)Port<'A'>::clock();
    (void)Port<'A'>::in();
    (void)Port<'A'>::out();
    Port<'A'>::out_set(0x3);
    Port<'A'>::out_clear(0x3);
    Port<'A'>::out_toggle(0x3);
    Port<'A'>::configure_mask(0x3, PinMode::alternate, {.pull = PinPull::up}, PinFunction::af1);
    PinSet<Led, B0>::configure(PinMode::input);

    // The configuring verbs on a dead-battery pad (the release compiled
    // in where the part has the UCPD), the mask form naming one, and the
    // explicit verb, which REFUSES on a part with no UCPD rather than
    // writing a strobe bit that is not there.
    using Cc1 = Pin<'A', 8>;
    Cc1::input(PinPull::up);
    Cc1::pull(PinPull::none);
    Cc1::analog();
    Port<'A'>::configure_mask(Cc1::mask | 0x3u, PinMode::input, {});
    (void)ucpd_dead_battery(1, false);
    (void)ucpd_dead_battery(2, false);
}
