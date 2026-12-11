// test_vx03_usbfs48 - test_vx03_usbfs at 48 MHz: the host/device controller
// of RM ch. 23 in device mode under the active-object device and its CDC
// port with the PLL at 48 MHz and the USB divider at one (USBPRE /1, RM
// 3.4.2), where the suite's own image runs 96 MHz with the divider
// halving. Its body is test_vx03_usb.cpp's with the host/device
// controller's letters (test_vx03_usbfs.cpp's header lists them), included
// below with VX03_USB_SUITE_USBFS and VX03_USB_SUITE_48MHZ defined; the
// host's script and every bound are those files'. What this image judges
// is the divider's other code: letter a enumerating, and y and v carrying
// data through it.
//
// THE BOARD: the WeAct CH32V303CBT6 board, its USB-C on PA11/PA12, the
// console on USART1 (PA9/PA10) through the probe.
//
// build: boards = v303cb
// build: monitor_speed = 115200

#define VX03_USB_SUITE_USBFS 1
#define VX03_USB_SUITE_48MHZ 1
#define VX03_USB_SUITE_NAME "test_vx03_usbfs48"
#include "test_vx03_usb.cpp"
