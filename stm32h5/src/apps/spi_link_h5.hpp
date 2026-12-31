// spi_link_h5.hpp - what a far board may ask of the STM32H5 spi
// peer beyond spi_link.hpp (avrxt/src/apps/spi_link.hpp, the protocol of
// every family's SPI suites, whose frames, rendezvous and dark-listener
// discipline this file keeps). APP-LEVEL BENCH TOOLING: pure encoding, no
// register, shared by the peer beside it and the board that drives it.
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
//    bit 1 the host closed it, bit 2 OVR seen, bit 3 UDR seen; aux3, under
//    flag_ready, the frames the client had received and not read when its
//    pause ended (TSIZE less CTSIZE less the frames read; no ceiling).
//
//  - The instrument ops, Op::watch and Op::framed, are spi_link.hpp's
//    (every peer that serves them, this one included, reads them there);
//    their names are repeated below for this suite's spelling.

#pragma once

#include <stdint.h>

#include "../../../avrxt/src/apps/spi_link.hpp"

namespace h5link {

inline constexpr uint8_t flag_spi6 = 0x10;
inline constexpr uint8_t flag_ready = 0x20;
inline constexpr uint8_t flag_underrun = 0x40;
inline constexpr uint8_t flag_repeat = 0x80;

inline constexpr spilink::Op watch = spilink::Op::watch;
inline constexpr uint8_t watch_count_pulses = spilink::watch_count_pulses;
inline constexpr uint8_t watch_shortest = spilink::watch_shortest;
inline constexpr uint8_t watch_span = spilink::watch_span;
inline constexpr uint8_t watch_nss_pull = spilink::watch_nss_pull;

inline constexpr spilink::Op framed = spilink::Op::framed;
inline constexpr uint8_t framed_tail_ones = spilink::framed_tail_ones;

/// The ops this peer knows beyond is_command(): the instrument ops.
constexpr bool is_command(spilink::Op op) { return spilink::is_instrument_command(op); }

/// The peer's firmware: kind 0x0A, revision 6 (watch_nss_pull; the command
/// listener armed again after an overrun).
inline constexpr uint16_t firmware_version = static_cast<uint16_t>((spilink::peer_stm32h5 << 8) | 0x06u);

}  // namespace h5link
