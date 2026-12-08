// mcu: ch32v203f8 ch32v203g8 ch32v203c6 ch32v203c8 ch32v203rb ch32v303cb ch32v303rb ch32v303rc ch32v303vc
// A TREE THAT FEEDS THE CONTROLLER ITS 48 MHz AND RUNS THE BUS BELOW
// THE FLOOR THIS BLOCK WAS MEASURED AT. On the CH32V303VC it carried an
// enumeration and a whole pour with HCLK at 12 MHz, lost bytes of the
// pour at 6 and carried neither at 1.5: usbfs_min_hclk_hz holds the
// 12 MHz. Endpoint zero's look raises the driver's floor above it
// (usbfs_look_floor_hz(): its path inside a data packet's first byte);
// this tree runs one MHz under usbfs_hclk_floor_hz, above the bus's
// floor, so the look's assert alone refuses it.
//
// The tree is written out by hand for usb_hclk_below_floor.cpp's reason:
// clock.hpp's `Clock` cannot express it, while the register can (HPRE
// divides HCLK under a running PLL, RM 3.4.2).
#include "ch32vx03/clock.hpp"
#include "ch32vx03/platform.hpp"
#include "ch32vx03/usbfs.hpp"
struct DividedBus {
    static constexpr bool is_static = true;
    static constexpr uint32_t hz = brio::usbfs_hclk_floor_hz - 1'000'000UL;
    static constexpr uint32_t usb_hz = brio::usb_required_hz;
};
void f() { (void)brio::Usbfs<>::init<brio::Ch32vx03Platform<>>(DividedBus{}); }
