// twi_link_h5.hpp - what the STM32H5's I2C suite asks of the STM32H5
// twi_peer beyond twi_link.hpp (avrxt/src/apps/twi_link.hpp, the protocol
// of every family's I2C suites, whose frames, command address and
// ack-before-act this file keeps). APP-LEVEL BENCH TOOLING: pure encoding,
// no register, shared by the two apps beside it.
//
// One op rides twi_link's own frame, with twi_link's Params:
//
//  - Op serve_h5 (0x16): `serve` with this silicon's options. count, ms,
//    addr, seed, pattern, hold_us, nack_at and flags mean what they mean
//    for serve; `aux8` carries the options below, `target` the speed row
//    the client's delays are solved for (0 Sm, 1 Fm, 2 Fm+), `aux16` the
//    10-bit own address under opt_ten_bit, and `spare` the DMA options.
//      opt_i2c4        serve on I2C4 (AF6) instead of I2C1 (AF4), same pads
//      opt_ten_bit     own address 1 is `aux16`, a 10-bit address
//      opt_addr_aclr   ADDRACLR: the match never stands, never stretches
//      opt_stop_aclr   STOPFACLR: STOPF never stands
//      opt_no_stretch  NOSTRETCH
//      opt_csi         the client's kernel clock the CSI's 4 MHz, its
//                      delays solved for Sm whatever `target` says
//      opt_wide        own address 2 masked whole and the general call on:
//                      every 7-bit address but the reserved ones, and 0x00,
//                      acknowledged, the matches counted
//      opt_fmp         the Fm+ drive (I2C_CR1.FMP) on the client's pads
//    `spare`:
//      dma_receive     the client lands `count` received bytes on the
//                      GPDMA, one block, the CPU touching no flag until the
//                      block completes or the deadline (the pattern judged
//                      at the end)
//      dma_transmit    the client sends `count` bytes of the pattern on the
//                      GPDMA, one block, TXIS raised by hand first so the
//                      first byte waits in TXDR (53.4.8's NOSTRETCH rule),
//                      the CPU touching no flag until the deadline
//    The Report is serve's, with: mstatus the OVR events seen (polled, or
//    under a DMA option OVR standing at the end: 1), aux0 bytes received,
//    aux1 bytes sent (under dma_transmit the bytes the channel read),
//    sstatus I2C_ISR's low byte at the end, last_addr the last ADDCODE,
//    and under a DMA option `first` 1 when ADDR stood at the end, `stops`
//    1 when STOPF stood at the end, `sum` the received bytes' sum.

#pragma once

#include <stdint.h>

#include "../../../avrxt/src/apps/twi_link.hpp"

namespace h5twi {

inline constexpr twilink::Op serve_h5 = static_cast<twilink::Op>(0x16);

inline constexpr uint8_t opt_i2c4 = 0x01;
inline constexpr uint8_t opt_ten_bit = 0x02;
inline constexpr uint8_t opt_addr_aclr = 0x04;
inline constexpr uint8_t opt_stop_aclr = 0x08;
inline constexpr uint8_t opt_no_stretch = 0x10;
inline constexpr uint8_t opt_csi = 0x20;
inline constexpr uint8_t opt_wide = 0x40;
inline constexpr uint8_t opt_fmp = 0x80;

inline constexpr uint8_t dma_receive = 0x01;
inline constexpr uint8_t dma_transmit = 0x02;

/// The ops this peer serves: twi_link's base and extended sets, and serve_h5.
constexpr bool is_command(twilink::Op op) { return twilink::is_extended_command(op) || op == serve_h5; }
constexpr bool is_action(twilink::Op op) { return twilink::is_extended_action(op) || op == serve_h5; }

/// The peer's firmware: kind 0x0A, revision 2 (hold_sda served).
inline constexpr uint16_t firmware_version = static_cast<uint16_t>((twilink::peer_stm32h5 << 8) | 0x02u);

}  // namespace h5twi
