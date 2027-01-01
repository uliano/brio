/*
 * spi_names.hpp
 *
 * The names a program uses for WCH's SPI, version 1: SpiConfig, SpiClock,
 * spi_rate_for() and their kin, each a name for something brio/wch/spi_v1.hpp
 * or its register description states under the version's own. A family's
 * spi.hpp includes this file and adds what is the family's: Spi<n>, SpiHost,
 * SpiClient, the pads. Two families are never in one program, so the names are
 * one set; a test on a PC, which holds several versions, includes the driver
 * and not this file.
 *
 * SpiRole, SpiMode and spi_dma_fault come from st/spi_words.hpp, and with
 * them the functions spi_cpol(mode) and spi_cpha(mode).
 */

#pragma once

#include <stdint.h>

#include <optional>

#include "wch/spi_v1.hpp"

namespace brio {

using SpiRegs = WchSpiV1Regs::Block<MmioWord>;
using SpiFlag = WchSpiV1Flag;
using SpiClock = WchSpiV1Clock;
using SpiDataSize = WchSpiV1DataSize;
using SpiNss = WchSpiV1Nss;
using SpiDirection = WchSpiV1Direction;
using SpiConfig = WchSpiV1Config;

constexpr bool spi_mode_cpol(SpiMode m) { return spi_cpol(m); }
constexpr bool spi_mode_cpha(SpiMode m) { return spi_cpha(m); }
constexpr uint16_t spi_division(SpiClock c) { return wch_spi_v1_division(c); }
constexpr uint32_t spi_sck_hz(uint32_t bus_hz, SpiClock c) { return wch_spi_v1_sck_hz(bus_hz, c); }
constexpr std::optional<SpiClock> spi_rate_for(uint32_t bus_hz, uint32_t max_hz) {
    return wch_spi_v1_rate_for(bus_hz, max_hz);
}
/// The same as a constant of the program, refused where it is written.
template <uint32_t bus_hz, uint32_t max_hz>
struct SpiRateOf {
    static_assert(spi_rate_for(bus_hz, max_hz).has_value(),
                  "brio SPI: this bus cannot produce an SCK at or below that ceiling - even its slowest code (the "
                  "bus clock over 256) is faster, and a rate is never rounded up");
    static constexpr SpiClock clock = *spi_rate_for(bus_hz, max_hz);
};
constexpr bool spi_frame_is_halfword(SpiDataSize s) { return wch_spi_v1_frame_is_halfword(s); }
constexpr uint8_t spi_data_bits(SpiDataSize s) { return wch_spi_v1_data_bits(s); }
constexpr uint16_t spi_frame_mask(SpiDataSize s) { return wch_spi_v1_frame_mask(s); }
constexpr uint32_t spi_ctlr1_of(const SpiConfig& c) { return wch_spi_v1_ctlr1_of(c); }
constexpr uint32_t spi_ctlr2_of(const SpiConfig& c) { return wch_spi_v1_ctlr2_of(c); }

// The registers' fields as masks (brio/wch/regs/spi_v1.hpp), for a program that
// reads a register through Spi<n>::regs(). CPHA and CPOL are the description's
// alone: spi_cpha and spi_cpol are functions of a mode.
inline constexpr uint16_t spi_mstr = WchSpiV1Regs::Ctlr1::mstr;
inline constexpr uint16_t spi_br_mask = WchSpiV1Regs::Ctlr1::br;
inline constexpr uint16_t spi_br_shift = WchSpiV1Regs::Ctlr1::br.pos;
inline constexpr uint16_t spi_spe = WchSpiV1Regs::Ctlr1::spe;
inline constexpr uint16_t spi_lsbfirst = WchSpiV1Regs::Ctlr1::lsbfirst;
inline constexpr uint16_t spi_ssi = WchSpiV1Regs::Ctlr1::ssi;
inline constexpr uint16_t spi_ssm = WchSpiV1Regs::Ctlr1::ssm;
inline constexpr uint16_t spi_rxonly = WchSpiV1Regs::Ctlr1::rxonly;
inline constexpr uint16_t spi_dff = WchSpiV1Regs::Ctlr1::dff;
inline constexpr uint16_t spi_crcnext = WchSpiV1Regs::Ctlr1::crcnext;
inline constexpr uint16_t spi_crcen = WchSpiV1Regs::Ctlr1::crcen;
inline constexpr uint16_t spi_bidioe = WchSpiV1Regs::Ctlr1::bidioe;
inline constexpr uint16_t spi_bidimode = WchSpiV1Regs::Ctlr1::bidimode;
inline constexpr uint16_t spi_rxdmaen = WchSpiV1Regs::Ctlr2::rxdmaen;
inline constexpr uint16_t spi_txdmaen = WchSpiV1Regs::Ctlr2::txdmaen;
inline constexpr uint16_t spi_ssoe = WchSpiV1Regs::Ctlr2::ssoe;
inline constexpr uint16_t spi_errie = WchSpiV1Regs::Ctlr2::errie;
inline constexpr uint16_t spi_rxneie = WchSpiV1Regs::Ctlr2::rxneie;
inline constexpr uint16_t spi_txeie = WchSpiV1Regs::Ctlr2::txeie;
inline constexpr uint16_t spi_ctlr2_enables = spi_errie | spi_rxneie | spi_txeie;
inline constexpr uint16_t spi_oden = WchSpiV1Regs::Ctlr2::oden;      ///< the CH32X035's
inline constexpr uint16_t spi_rxne = WchSpiV1Regs::Statr::rxne;
inline constexpr uint16_t spi_txe = WchSpiV1Regs::Statr::txe;
inline constexpr uint16_t spi_chside = WchSpiV1Regs::Statr::chside;
inline constexpr uint16_t spi_udr = WchSpiV1Regs::Statr::udr;
inline constexpr uint16_t spi_crcerr = WchSpiV1Regs::Statr::crcerr;
inline constexpr uint16_t spi_modf = WchSpiV1Regs::Statr::modf;
inline constexpr uint16_t spi_ovr = WchSpiV1Regs::Statr::ovr;
inline constexpr uint16_t spi_bsy = WchSpiV1Regs::Statr::bsy;
inline constexpr uint16_t spi_hsrxen = WchSpiV1Regs::Hscr::hsrxen;
inline constexpr uint16_t spi_hsrxen2 = WchSpiV1Regs::Hscr::hsrxen2;

} // namespace brio
