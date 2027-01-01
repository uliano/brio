/*
 * i2c_names.hpp
 *
 * The names a program uses for WCH's I2C, version 1: I2cSpeed, I2cTiming,
 * I2cClientOptions and their kin, each a name for something brio/wch/i2c_v1.hpp
 * or its register description states under the version's own. A family's i2c.hpp
 * includes this file and adds what is the family's: I2c<n>, I2cHost, I2cClient,
 * the pads, i2c_timing_for() over its own window. Two families are never in one
 * program, so the names are one set; a test on a PC, which holds several
 * versions, includes the driver and not this file.
 */

#pragma once

#include <stdint.h>

#include "wch/i2c_v1.hpp"

namespace brio {

using I2cRegs = WchI2cV1Regs::Block<MmioWord>;
using I2cSpeed = WchI2cV1Speed;
using I2cDuty = WchI2cV1Duty;
using I2cTiming = WchI2cV1Timing;
using I2cAddressConfig = WchI2cV1AddressConfig;
using I2cClientOptions = WchI2cV1ClientOptions;
using I2cClientEvent = WchI2cV1ClientEvent;

inline constexpr uint8_t i2c_dma_fault = wch_i2c_v1_dma_fault;
inline constexpr uint8_t i2c_speed_count = wch_i2c_v1_speed_count;

constexpr uint32_t i2c_speed_hz(I2cSpeed s) { return wch_i2c_v1_speed_hz(s); }
constexpr uint16_t i2c_default_rise_ns(I2cSpeed s) { return wch_i2c_v1_default_rise_ns(s); }
constexpr uint32_t i2c_scl_hz(uint32_t pclk, I2cTiming t) { return wch_i2c_v1_scl_hz(pclk, t); }
constexpr bool i2c_address_config_valid(const I2cAddressConfig& a) { return wch_i2c_v1_address_config_valid(a); }

// The registers' fields as masks (brio/wch/regs/i2c_v1.hpp), for a program that
// reads a register through I2c<n>::regs() or asks I2c<n>::flag(). Which of the
// SMBus bits a part has is the description's to say.
inline constexpr uint16_t i2c_pe = WchI2cV1Regs::Ctlr1::pe;
inline constexpr uint16_t i2c_smbus = WchI2cV1Regs::Ctlr1::smbus;
inline constexpr uint16_t i2c_smbtype = WchI2cV1Regs::Ctlr1::smbtype;
inline constexpr uint16_t i2c_enarp = WchI2cV1Regs::Ctlr1::enarp;
inline constexpr uint16_t i2c_enpec = WchI2cV1Regs::Ctlr1::enpec;
inline constexpr uint16_t i2c_engc = WchI2cV1Regs::Ctlr1::engc;
inline constexpr uint16_t i2c_nostretch = WchI2cV1Regs::Ctlr1::nostretch;
inline constexpr uint16_t i2c_start = WchI2cV1Regs::Ctlr1::start;
inline constexpr uint16_t i2c_stop = WchI2cV1Regs::Ctlr1::stop;
inline constexpr uint16_t i2c_ack = WchI2cV1Regs::Ctlr1::ack;
inline constexpr uint16_t i2c_pos = WchI2cV1Regs::Ctlr1::pos;
inline constexpr uint16_t i2c_pec = WchI2cV1Regs::Ctlr1::pec;
inline constexpr uint16_t i2c_alert = WchI2cV1Regs::Ctlr1::alert;
inline constexpr uint16_t i2c_swrst = WchI2cV1Regs::Ctlr1::swrst;
inline constexpr uint16_t i2c_freq_mask = WchI2cV1Regs::Ctlr2::freq;
inline constexpr uint16_t i2c_iterren = WchI2cV1Regs::Ctlr2::iterren;
inline constexpr uint16_t i2c_itevten = WchI2cV1Regs::Ctlr2::itevten;
inline constexpr uint16_t i2c_itbufen = WchI2cV1Regs::Ctlr2::itbufen;
inline constexpr uint16_t i2c_dmaen = WchI2cV1Regs::Ctlr2::dmaen;
inline constexpr uint16_t i2c_last = WchI2cV1Regs::Ctlr2::last;
inline constexpr uint16_t i2c_addmode = WchI2cV1Regs::Oaddr1::addmode;
inline constexpr uint16_t i2c_endual = WchI2cV1Regs::Oaddr2::endual;
inline constexpr uint16_t i2c_sb = WchI2cV1Regs::Star1::sb;
inline constexpr uint16_t i2c_addr = WchI2cV1Regs::Star1::addr;
inline constexpr uint16_t i2c_btf = WchI2cV1Regs::Star1::btf;
inline constexpr uint16_t i2c_add10 = WchI2cV1Regs::Star1::add10;
inline constexpr uint16_t i2c_stopf = WchI2cV1Regs::Star1::stopf;
inline constexpr uint16_t i2c_rxne = WchI2cV1Regs::Star1::rxne;
inline constexpr uint16_t i2c_txe = WchI2cV1Regs::Star1::txe;
inline constexpr uint16_t i2c_berr = WchI2cV1Regs::Star1::berr;
inline constexpr uint16_t i2c_arlo = WchI2cV1Regs::Star1::arlo;
inline constexpr uint16_t i2c_af = WchI2cV1Regs::Star1::af;
inline constexpr uint16_t i2c_ovr = WchI2cV1Regs::Star1::ovr;
inline constexpr uint16_t i2c_pecerr = WchI2cV1Regs::Star1::pecerr;
inline constexpr uint16_t i2c_smbus_timeout = WchI2cV1Regs::Star1::timeout;
inline constexpr uint16_t i2c_smbalert = WchI2cV1Regs::Star1::smbalert;
inline constexpr uint16_t i2c_errors = WchI2cV1Flag::errors;
inline constexpr uint16_t i2c_smbus_errors = WchI2cV1Flag::smbus_errors;
inline constexpr uint16_t i2c_all_errors = i2c_errors | i2c_smbus_errors;
inline constexpr uint16_t i2c_msl = WchI2cV1Regs::Star2::msl;
inline constexpr uint16_t i2c_busy = WchI2cV1Regs::Star2::busy;
inline constexpr uint16_t i2c_tra = WchI2cV1Regs::Star2::tra;
inline constexpr uint16_t i2c_gencall = WchI2cV1Regs::Star2::gencall;
inline constexpr uint16_t i2c_smbdefault = WchI2cV1Regs::Star2::smbdefault;
inline constexpr uint16_t i2c_smbhost = WchI2cV1Regs::Star2::smbhost;
inline constexpr uint16_t i2c_dualf = WchI2cV1Regs::Star2::dualf;
inline constexpr uint16_t i2c_pec_shift = WchI2cV1Regs::Star2::pec.pos;
inline constexpr uint16_t i2c_ccr_mask = WchI2cV1Regs::Ckcfgr::ccr;
inline constexpr uint16_t i2c_duty = WchI2cV1Regs::Ckcfgr::duty;
inline constexpr uint16_t i2c_fs = WchI2cV1Regs::Ckcfgr::fs;
inline constexpr uint16_t i2c_trise_mask = WchI2cV1Regs::Rtr::trise;

} // namespace brio
