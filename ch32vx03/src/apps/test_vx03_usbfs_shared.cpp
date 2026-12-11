// test_vx03_usbfs_shared - test_vx03_usbfs with the CDC port's bulk IN on
// its bulk OUT's number, which is the port's default (util/usb/cdc_port.hpp)
// and the one shape the suite's own image does not take: there the IN has a
// number of its own, so the OUT is armed for two receptions in the two
// halves of its slot. On a number that carries both directions the
// controller's buffer register places the IN as well (RM 23.2.2.6), so it
// cannot move while an IN may stand offered, and the OUT takes one
// reception (ch32vx03/usbfs.hpp, out_slots_shared). Its body is
// test_vx03_usb.cpp's with the host/device controller's letters, included
// below with VX03_USB_SUITE_USBFS and VX03_USB_SUITE_SHARED_NUMBER
// defined: letter a judges the one credit armed and the one half in use,
// and y and v carry data both ways over the shared number - the
// throughput floor of v a figure of the bus that one reception may miss,
// which would be the shape's finding.
//
// THE BOARD: the WeAct CH32V303CBT6 board, its USB-C on PA11/PA12, the
// console on USART1 (PA9/PA10) through the probe.
//
// build: boards = v303cb
// build: monitor_speed = 115200

#define VX03_USB_SUITE_USBFS 1
#define VX03_USB_SUITE_SHARED_NUMBER 1
#define VX03_USB_SUITE_NAME "test_vx03_usbfs_shared"
#include "test_vx03_usb.cpp"
