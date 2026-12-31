// Pin family smoke TU: Port and Pin on every header, the package's pads
// where the build names a package. Ports A..D and H exist on every H5;
// the pads used here (PA9, PB2, PC13, PH0) are bonded in every package the
// reserve has read.
#include <stddef.h>

#include "stm32h5/device_tables.hpp"
#include "stm32h5/pin.hpp"

using namespace brio;

static_assert(port_exists('A') && port_exists('B') && port_exists('C') && port_exists('D') && port_exists('H'));
static_assert(!port_exists('J'));

// The package tables (DS14258 figures 5 and 8, DS14540 figure 5): 49 pads
// on the LQFP64, 80 on the LQFP100, 35 on the STM32H523's LQFP48.
constexpr int bonded_pads() {
    int n = 0;
    for (char l = 'A'; l <= 'I'; ++l) {
        const uint16_t m = package_port_pads(l);
        for (int b = 0; b < 16; ++b) {
            n += (m >> b) & 1;
        }
    }
    return n;
}
static_assert(!package_pads_read || package != Package::lqfp64 || bonded_pads() == 49);
static_assert(!package_pads_read || package != Package::lqfp100 || bonded_pads() == 80);
static_assert(!package_pads_read || !pad_bonded('B', 11));
static_assert(!package_pads_read || package != Package::lqfp48 || bonded_pads() == 35);
static_assert(!package_pads_read || package != Package::lqfp48 || !pad_bonded('C', 0));
static_assert(package_code(Package::lqfp64) == 0x00 && package_code(Package::lqfp100) == 0x02);
static_assert(package_code(Package::lqfp48) == 0x05);

using Led = Pin<'B', 2>;
using Key = Pin<'C', 13>;
using Tx = Pin<'A', 9>;
using Osc = Pin<'H', 0>;

constexpr PinSel tx{'A', 9, PinFunction::af7};
static_assert(tx.valid());
static_assert(!PinSel{'J', 0, PinFunction::af0}.valid());

// THE DEAD-BATTERY PADS (stm32h5/pin.hpp, fact 6): the configuring verbs
// release the Type-C pull-down on exactly PB13 (UCPD1_CC1) and PB14
// (UCPD1_CC2) - DS14258 table 14, DS14540 table 13 - on a part with the
// UCPD (every H5 header but the H503's), and on no other pad of any
// port. The pads below are written from the data sheets, not from the
// reserve, so a pad the reserve got wrong fails here.
constexpr int dead_battery_pads_selected() {
    int n = 0;
    for (char l = 'A'; l <= 'I'; ++l) {
        for (uint8_t p = 0; p < 16u; ++p) {
            if (ucpd_dead_battery_pad(l, p)) {
                if (l != 'B' || (p != 13u && p != 14u) || !pad_bonded(l, p)) {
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
// Every package read bonds PB13 and PB14 (the LQFP48, LQFP64 and LQFP100).
static_assert(dead_battery_pads_selected() == (part_has_ucpd ? 2 : 0));
static_assert((ucpd_dead_battery_bit != 0u) == part_has_ucpd);
static_assert((ucpd_dead_battery_register != 0u) == part_has_ucpd);
static_assert(Pin<'B', 13>::dead_battery == part_has_ucpd && Pin<'B', 14>::dead_battery == part_has_ucpd);
static_assert(!Pin<'B', 12>::dead_battery && !Pin<'B', 15>::dead_battery && !Pin<'A', 9>::dead_battery);
static_assert(Port<'A'>::dead_battery_pads == 0u && Port<'C'>::dead_battery_pads == 0u);

// THE GPIO DRIVER'S TABLE, the reset values written from RM0481 13.4.1,
// 13.4.3 and 13.4.4 as numbers. Port B's mode is not the same on every part.
static_assert(Stm32h5Gpio::has_brr && Stm32h5Gpio::has_hslvr);
static_assert(Stm32h5Gpio::reset_state('A').moder == 0xABFFFFFFu && Stm32h5Gpio::reset_state('A').ospeedr == 0x0C000000u &&
              Stm32h5Gpio::reset_state('A').pupdr == 0x64000000u);
#if defined(STM32H523xx) || defined(STM32H533xx)
static_assert(Stm32h5Gpio::reset_state('B').moder == 0xFF3FFEBFu);
#else
static_assert(Stm32h5Gpio::reset_state('B').moder == 0xFFFFFEBFu);
#endif
static_assert(Stm32h5Gpio::reset_state('B').ospeedr == 0x000000C0u && Stm32h5Gpio::reset_state('B').pupdr == 0x00000100u);
static_assert(Stm32h5Gpio::reset_state('C').moder == 0xFFFFFFFFu && Stm32h5Gpio::reset_state('C').pupdr == 0u);
static_assert(offsetof(GPIO_TypeDef, BRR) == GpioV2Regs::Brr::reg.offset);

void pin_verbs() {
    Led::output();
    Led::output(true, {.speed = PinSpeed::very_high});
    Led::set();
    Led::clear();
    Led::toggle();
    (void)Led::read();
    (void)Led::read_out();
    (void)Led::is_output();
    Key::input(PinPull::down);
    Tx::function(PinFunction::af7, {.pull = PinPull::up, .open_drain = true});
    (void)Tx::has_function();
    Tx::pull(PinPull::none);
    Osc::analog();
    Osc::release();
    PinRef r = Led::ref();
    r.set();
    r.clear();
    Port<'A'>::out_toggle(0x3u);
    (void)Port<'A'>::in();
    PinSet<Led, Tx>::configure(PinMode::input);
    using Cc2 = Pin<'B', 14>;
    Cc2::input(PinPull::up);
    Cc2::pull(PinPull::none);
    Cc2::analog();
    Port<'B'>::configure_mask(Cc2::mask | 0x3u, PinMode::input, {});
    (void)ucpd_dead_battery_release();
}
