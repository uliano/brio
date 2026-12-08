// test_vx03_usbfs - the reference bench suite for the USB host/device
// controller of RM ch. 23 in device mode (ch32vx03/usbfs.hpp) under the
// active-object device (util/usb/usb_device.hpp) and its CDC port
// (util/usb/cdc_port.hpp). Its body is test_vx03_usb.cpp's, included below
// with VX03_USB_SUITE_USBFS defined: the common letters (a, u, o, c, y, j,
// w, v, s) are that file's, described in its header, and so is g, the bulk
// halt from the host (that file's h), and the block's own are
// test_vx03_usbfs_letters.inc's:
//   f  THE FRAME COUNTER, no host action: the vendor's device SOF interrupt
//      (INT_EN bit 7, reserved in the manual) counting the host's frames
//      over 100 ms
//   t  (host: d) THE TOGGLE UNDER A LOST PACKET: the PID the bulk OUT
//      expects flipped under the host's counting pour, one packet dropped by
//      its PID, one jump of one packet in the stream, and the two back in
//      step
//   l  (host: l) THE RECEIVE LENGTH PER ENDPOINT: one RX_LEN
//      register for every endpoint, the bytes the driver filed under the
//      bulk OUT against what the port took and endpoint zero's against the
//      seven bytes of every line coding
//   d  (host: d) THE CORE ASLEEP UNDER THE HOST'S POUR: a bare wfi between
//      the tick's wakes, the ring drained at every wake - the block's DMA
//      writing the host's packets whole with the core asleep
//   n  (host: r) THE CORE ASLEEP THE OTHER WAY: the device pouring a
//      counting stream with the core in a bare wfi between its packets, the
//      host end counting what arrives
//   e  (host: e) ENDPOINT ZERO UNDER A STORM: the host's GET_DESCRIPTORs
//      with a time-out of a millisecond, many abandoned in their data
//      stage, over its pour and the device's echo: holds counted and the
//      longest printed, every hold ended, no answer stale, the worst answer
//      inside 50 ms, every answer's bytes judged at the host and in its
//      exit code
//   b  (host: d) THE AUTOMATIC PAUSE: the vector held off with the pause on
//      (the status byte standing for one transfer) and off (the block
//      taking packets over an unread status) - why the driver sets it
//
// THE BOARD: WCH's CH32V303 evaluation board, its connector P14 on
// PA11/PA12, or the WeAct CH32V303CBT6 board's USB-C on the same pads; the
// console on USART1 (PA9/PA10) through the probe.
//
// build: boards = v303cb,v303vc
// build: monitor_speed = 115200

#define VX03_USB_SUITE_USBFS 1
#include "test_vx03_usb.cpp"
