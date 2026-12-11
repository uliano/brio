// test_vx03_usb48 - test_vx03_usb at 48 MHz: the CH32V203's USB device
// controller under the active-object device and its CDC port with the PLL
// at 48 MHz and the USB divider at one (USBPRE /1, RM 3.4.2), where the
// suite's own image runs 96 MHz with the divider halving. Its body is
// test_vx03_usb.cpp's, included below with VX03_USB_SUITE_48MHZ defined;
// the letters, the host's script and every bound are that file's (its
// header says which bounds a slower core may miss). What this image
// judges is the divider's other code: letter a enumerating, and y and v
// carrying data through it.
//
// THE BOARD: the WeAct CH32V203C8T6 board, its USB-C on PA11/PA12, the
// console on USART1 (PA9/PA10) through the probe.
//
// build: boards = v203c8
// build: monitor_speed = 115200

#define VX03_USB_SUITE_48MHZ 1
#define VX03_USB_SUITE_NAME "test_vx03_usb48"
#include "test_vx03_usb.cpp"
