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
//    bit 1 the host closed it, bit 2 OVR seen, bit 3 UDR seen; aux3, under
//    flag_ready, the frames the client had received and not read when its
//    pause ended (TSIZE less CTSIZE less the frames read; no ceiling).
//
//  - Op watch (0x15): THE INSTRUMENT. The peer releases its SPI and reads
//    PA4 (NSS) and PA5 (SCK) as plain inputs with no pull (PA4 pulled up
//    under watch_nss_pull), stamping every
//    change with its cycle counter, from the select's fall to its rise (or
//    `ms`, or a full buffer), its interrupts masked meanwhile so a stamp is
//    late by at most one turn of its loop. Params: aux8 the frame's bits; ms the
//    deadline; flags bit 0 (watch_count_pulses) the rises inside are
//    counted and only the deadline or the buffer ends the watch; flags bit
//    1 (watch_shortest) aux2 reports the shortest pulse instead of the
//    last; flags bit 2 (watch_span) sum and mism carry instead the sum of
//    every interval between two edges inside a frame, low and high half
//    of 32 bits, and aux0 and aux1 how many such intervals, low and high
//    byte - the mean half period, which a stamp's lateness spoils by one
//    loop turn a frame rather than one an interval; flags bit 3
//    (watch_nss_pull) PA4's input with its pull-up, the peer's end of the
//    select pulled too. The Report, field by field:
//      count       the SCK edges seen
//      sum         cycles from the select's last fall before the first SCK
//                  edge to that edge (saturated at 0xFFFF)
//      mism        the shortest gap between frames (the last edge of a
//                  frame to the first of the next)
//      aux0, aux1  the longest such gap, low and high byte
//      idx         the select's rises between the first and the last SCK
//                  edge (SSOM's pulses)
//      aux2        the last SCK pulse's width, or under watch_shortest the
//                  shortest interval between two edges inside any frame,
//                  in four-cycle units
//      aux3        the median half period inside the frames, in four-cycle
//                  units
//      got         the poll loop's period in cycles (the resolution)
//      exp         the select's first fall to its last fall before the
//                  clock, in 64-cycle units (0 without a glitch)
//      flags       bit 7 the select fell more than once before the first
//                  edge; report_timed_out when the select never rose.
//
//  - Op framed (0x16): A WINDOW WITH A COMMAND PHASE. The peer serves one
//    SPI1 window of `count` 8-bit frames in mode cfg.mode, answering the
//    seed_b stream, and reads PA8 as the host's D/C line at every frame it
//    receives. Params: aux8 the command frames at the window's head; flags
//    bit 0 (framed_tail_ones) the frames after the command are judged
//    against all-ones (a host request with no tx), else every frame
//    against the seed_a stream. The Report: count, sum, mism, idx, got and
//    exp as an exchange's; aux0 the command frames but the last that read
//    D/C low; aux1 the frames after the command that read D/C high; aux2
//    an exchange's (bit 0 the select still active, bit 1 closed by the
//    host, bit 2 OVR, bit 3 UDR); aux3 the last command frame's D/C read
//    (0 or 1, 0xFF without a command): it races the host's move to the
//    data phase, so it is printed and never judged.

#pragma once

#include <stdint.h>

#include "../../../avrxt/src/apps/spi_link.hpp"

namespace h5link {

inline constexpr uint8_t flag_spi6 = 0x10;
inline constexpr uint8_t flag_ready = 0x20;
inline constexpr uint8_t flag_underrun = 0x40;
inline constexpr uint8_t flag_repeat = 0x80;

inline constexpr spilink::Op watch = static_cast<spilink::Op>(0x15);
inline constexpr uint8_t watch_count_pulses = 0x01;
inline constexpr uint8_t watch_shortest = 0x02;
inline constexpr uint8_t watch_span = 0x04;
inline constexpr uint8_t watch_nss_pull = 0x08;

inline constexpr spilink::Op framed = static_cast<spilink::Op>(0x16);
inline constexpr uint8_t framed_tail_ones = 0x01;

/// The ops this peer knows beyond spi_link's.
constexpr bool is_command(spilink::Op op) { return op == watch || op == framed; }

/// The peer's firmware: kind 0x0A, revision 4 (watch_nss_pull).
inline constexpr uint16_t firmware_version = static_cast<uint16_t>((spilink::peer_stm32h5 << 8) | 0x04u);

}  // namespace h5link
