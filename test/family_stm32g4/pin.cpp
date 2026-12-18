// Pin family smoke TU: Port and Pin on every header, the package's pads
// where the build names a package. Ports A..G exist on every G4 header;
// the pads used here (PA2, PA3, PB8, PC13, PF0) are bonded in every
// package the reserve has read.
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
    (void)ucpd_dead_battery(false);
}
