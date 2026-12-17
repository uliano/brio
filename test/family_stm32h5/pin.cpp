// Pin family smoke TU: Port and Pin on every header, the package's pads
// where the build names a package. Ports A..D and H exist on every H5;
// the pads used here (PA9, PB2, PC13, PH0) are bonded in every package the
// reserve has read.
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
    (void)ucpd_dead_battery_release();
}
