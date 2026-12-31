// Pin family smoke TU: Port and Pin on every header, the package's pads
// where the build names a package. Ports A..G exist on every G4 header;
// the pads used here (PA2, PA3, PB8, PC13, PF0) are bonded in every
// package the reserve has read.
#include <stddef.h>

#include "stm32g4/device_tables.hpp"
#include "stm32g4/pin.hpp"

using namespace brio;

static_assert(port_exists('A') && port_exists('B') && port_exists('C') && port_exists('F') && port_exists('G'));
static_assert(!port_exists('H'));

// The package tables (DS12288 table 12, the pin counts of its table 2):
// 42 GPIO pads on the UFQFPN48, 38 on the LQFP48, 52 on the LQFP64, 66 on
// the LQFP80, 86 on the LQFP100, 102 on the UFBGA121, 107 on the LQFP128.
constexpr int bonded_pads() {
    int n = 0;
    for (char l = 'A'; l <= 'G'; ++l) {
        const uint16_t m = package_port_pads(l);
        for (int b = 0; b < 16; ++b) {
            n += (m >> b) & 1;
        }
    }
    return n;
}
static_assert(!package_pads_read || package != Package::ufqfpn48 || bonded_pads() == 42);
static_assert(!package_pads_read || package != Package::lqfp48 || bonded_pads() == 38);
static_assert(!package_pads_read || package != Package::lqfp64 || bonded_pads() == 52);
static_assert(!package_pads_read || package != Package::lqfp80 || bonded_pads() == 66);
static_assert(!package_pads_read || package != Package::lqfp100 || bonded_pads() == 86);
static_assert(!package_pads_read || package != Package::ufbga121 || bonded_pads() == 102);
static_assert(!package_pads_read || package != Package::lqfp128 || bonded_pads() == 107);
// The two 48-pin pinouts differ: the UFQFPN48 bonds PC6, the LQFP48 not.
static_assert(!package_pads_read || package != Package::ufqfpn48 || pad_bonded('C', 6));
static_assert(!package_pads_read || package != Package::lqfp48 || !pad_bonded('C', 6));
// PKG[4:0] (RM0440 48.3, category 3; no code is compared elsewhere).
static_assert(rm0440_category != 3 ||
              (package_code(Package::ufqfpn48) == 0x0A && package_code(Package::lqfp48) == 0x0B &&
               package_code(Package::lqfp64) == 0x00 && package_code(Package::lqfp100) == 0x02));
static_assert(rm0440_category == 3 || package_code(Package::ufqfpn48) == 0xFF);

// THE DEAD-BATTERY PADS (stm32g4/pin.hpp's header comment): the
// configuring verbs release the UCPD1 pull-downs on exactly PB6
// (UCPD1_CC1) and PB4 (UCPD1_CC2) - DS12288 table 12, note 6 - on a part
// whose header has PWR_CR3.UCPD1_DBDIS (every G4 but the G411 and the
// G414), and on no other pad of any port. The pads below are written from
// the data sheet, not from the reserve, so a pad the reserve got wrong
// fails here.
constexpr int dead_battery_pads_selected() {
    int n = 0;
    for (char l = 'A'; l <= 'G'; ++l) {
        for (uint8_t p = 0; p < 16u; ++p) {
            if (ucpd_dead_battery_pad(l, p)) {
                if (l != 'B' || (p != 4u && p != 6u) || !pad_bonded(l, p)) {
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
// Every package read bonds port B whole.
static_assert((ucpd_dead_battery_bit != 0u) == part_has_ucpd);
static_assert(dead_battery_pads_selected() == (part_has_ucpd ? 2 : 0));
static_assert(Pin<'B', 6>::dead_battery == part_has_ucpd && Pin<'B', 4>::dead_battery == part_has_ucpd);
static_assert(!Pin<'B', 5>::dead_battery && !Pin<'B', 7>::dead_battery && !Pin<'A', 9>::dead_battery &&
              !Pin<'A', 10>::dead_battery);
static_assert(Port<'A'>::dead_battery_pads == 0u && Port<'C'>::dead_battery_pads == 0u);

// THE GPIO DRIVER'S TABLE, the reset values written from RM0440 9.4.1,
// 9.4.3 and 9.4.4 as numbers.
static_assert(Stm32g4Gpio::has_brr && !Stm32g4Gpio::has_hslvr);
static_assert(Stm32g4Gpio::reset_state('A').moder == 0xABFFFFFFu && Stm32g4Gpio::reset_state('A').ospeedr == 0x0C000000u &&
              Stm32g4Gpio::reset_state('A').pupdr == 0x64000000u);
static_assert(Stm32g4Gpio::reset_state('B').moder == 0xFFFFFEBFu && Stm32g4Gpio::reset_state('B').ospeedr == 0u &&
              Stm32g4Gpio::reset_state('B').pupdr == 0x00000100u);
static_assert(Stm32g4Gpio::reset_state('C').moder == 0xFFFFFFFFu && Stm32g4Gpio::reset_state('C').pupdr == 0u);
static_assert(offsetof(GPIO_TypeDef, BRR) == GpioV2Regs::Brr::reg.offset);

void pin_verbs() {
    using Pa2 = Pin<'A', 2>;
    using Pc13 = Pin<'C', 13>;
    Pa2::output();
    Pa2::set();
    Pa2::clear();
    Pa2::toggle();
    (void)Pa2::read();
    Pc13::input(PinPull::down);
    (void)Pc13::read();
    Pin<'B', 8>::analog();
    Pin<'F', 0>::input(PinPull::none);
    Pin<'A', 3>::function(PinFunction::af7);
    using Cc1 = Pin<'B', 6>;
    Cc1::input(PinPull::up);
    Cc1::pull(PinPull::none);
    Cc1::analog();
    Port<'B'>::configure_mask(Cc1::mask | 0x3u, PinMode::input, {});
    (void)ucpd_dead_battery(false);
    (void)ucpd_dead_battery(true);
}
