// spi_link_h5.hpp - what the STM32H5's SPI suite asks of the STM32H5 spi
// peer beyond spi_link.hpp (avrxt/src/apps/spi_link.hpp, the protocol of
// every family's SPI suites, whose frames, rendezvous and dark-listener
// discipline this file keeps). APP-LEVEL BENCH TOOLING: pure encoding, no
// register, shared by the two apps beside it.
//
// The additions ride spi_link's own frame:
//
//  - EXCHANGE FLAGS. Op::exchange's `flags` byte uses bits 0..3; this
//    file gives bits 4..7 a meaning on this peer alone (a foreign peer
//    ignores them and serves a plain exchange, which its report's version
//    byte tells apart):
//      flag_spi6       serve the window on SPI6 (AF8) instead of SPI1 (AF5)
//      flag_ready      serve it with the RDY output on PA8 (SPI1 only),
//                      the client pausing `aux16` microseconds after frame
//                      `aux8` (0: no pause) while its FIFOs fill and empty
//      flag_underrun   write only `aux8` answers and let the client
//                      underrun for the rest, UDRDR = `aux16`
//      flag_repeat     with flag_underrun: UDRCFG = 1, the client repeating
//                      what it received
//    The report's aux0 is SR's low byte after the window, aux1 the
//    milliseconds the run took, aux2 bit 0 the select low after the run,
//    bit 1 the host closed it, bit 2 OVR seen, bit 3 UDR seen; aux3 the
//    frames standing in the receive FIFO at the pause's end (flag_ready).
//
//  - Op watch (0x15): THE INSTRUMENT. The peer releases its SPI and reads
//    PA4 (NSS) and PA5 (SCK) as plain inputs with no pull, stamping every
//    change with its cycle counter, from the select's fall to its rise (or
//    `ms`, or a full buffer; with flags bit 0 the rises inside are counted
//    and only the deadline or the buffer ends it). Params: aux8 the frame's
//    bits; ms the deadline. The Report: count = SCK edges seen, sum =
//    cycles from the select's last fall before the first SCK edge to that
//    edge (saturated), flags bit 7 = the select fell more than once before
//    the first edge (a glitch), mism = the shortest
//    gap between frames (the last edge of a frame to the first of the
//    next), aux0|aux1 << 8 = the longest such gap, idx = the select's rises
//    between the first and the last SCK edge (SSOM's pulses), aux2 = the
//    last SCK pulse's width in four-cycle units, aux3 = the median half
//    period inside the frames in four-cycle units, got = the poll loop's
//    period in cycles (its resolution), exp = the select's first fall to its
//    last fall before the clock in 64-cycle units (0 without a glitch);
//    flags report_timed_out when the select never rose.

#pragma once

#include <stdint.h>

#include "../../../avrxt/src/apps/spi_link.hpp"

namespace h5link {

inline constexpr uint8_t flag_spi6 = 0x10;
inline constexpr uint8_t flag_ready = 0x20;
inline constexpr uint8_t flag_underrun = 0x40;
inline constexpr uint8_t flag_repeat = 0x80;

inline constexpr spilink::Op watch = static_cast<spilink::Op>(0x15);

/// The ops this peer knows beyond spi_link's.
constexpr bool is_command(spilink::Op op) { return op == watch; }

/// The peer's firmware: kind 0x0A, revision 1.
inline constexpr uint16_t firmware_version = static_cast<uint16_t>((spilink::peer_stm32h5 << 8) | 0x01u);

}  // namespace h5link
