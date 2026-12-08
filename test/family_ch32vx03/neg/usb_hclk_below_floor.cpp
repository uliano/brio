// mcu: ch32v203f6 ch32v203g6 ch32v203g8 ch32v203k6 ch32v203k8 ch32v203c6 ch32v203c8 ch32v203rb
// A TREE THAT FEEDS THE CONTROLLER ITS 48 MHz AND RUNS THE BUS ONE MHz
// UNDER THE DRIVER'S CLOCK FLOOR. The floor is the higher of two: the
// bus's measured one (the block carries data with HCLK at 96, 48 and 24
// MHz and loses packets at 12: usbd_min_hclk_hz) and the rate from which
// endpoint zero's hand-over window, counted in the release listing, is
// shorter than the host's least gap before its next token
// (usbd_window_floor_hz()), 30 MHz by the release listing's count. init()
// refuses anything under usbd_hclk_floor_hz; this tree, one MHz under it,
// passes the bus's 24 MHz and is refused by the window's assert alone.
//
// The tree is written out here rather than taken from clock.hpp's
// `Clock`, because that task cannot express it: on every PLL tree of
// this family SYSCLK is the rate asked for and HPRE leaves it whole, so
// a Clock whose USB divider makes 48 MHz runs the core at 48, 96 or
// 144. What CAN make this shape is the register - HPRE divides HCLK
// under a running PLL (RM 3.4.2) - and the refusal is stated where the
// driver, not the tree, is the one that knows the floor.
#include "ch32vx03/clock.hpp"
#include "ch32vx03/platform.hpp"
#include "ch32vx03/usb.hpp"
struct DividedBus {
    static constexpr uint32_t hz = brio::usbd_hclk_floor_hz - 1'000'000UL;
    static constexpr uint32_t usb_hz = brio::usb_required_hz;
};
void f() { (void)brio::Usbd<>::init<brio::Ch32vx03Platform<>>(DividedBus{}); }
