/*
 * i2c_v2_names.hpp (st)
 *
 * The names a program uses for the I2C (I2cSpeed, i2c_timing_for() and the
 * rest), given to the vocabulary and the arithmetic of brio/st/i2c_v2.hpp.
 * For a family whose only I2C is that block: its i2c.hpp includes this file.
 * A family that has an older I2C too keeps these names for the older one and
 * names this block's otherwise (stm32f4/fmpi2c.hpp).
 *
 * Include-order contract: brio/st/i2c_v2.hpp first, and the family's
 * `i2c_analog_filter`, the data sheet's figure the arithmetic takes.
 */

#pragma once

namespace brio {

using I2cSpeed = StI2cSpeed;
using I2cAddressMode = StI2cAddressMode;
using I2cOa2Mask = StI2cOa2Mask;
using I2cFlag = StI2cFlag;
using I2cClear = StI2cClear;
using I2cInterrupt = StI2cInterrupt;
using I2cDmaEnable = StI2cDmaEnable;
using I2cFilters = StI2cFilters;
using I2cBusTiming = StI2cBusTiming;
using I2cTiming = StI2cTiming;
using I2cConfig = StI2cConfig;
using I2cAddressConfig = StI2cAddressConfig;
using I2cClientEvent = StI2cClientEvent;

inline constexpr auto& i2c_speed_hz = st_i2c_speed_hz;
inline constexpr auto& i2c_oa2_mask_valid = st_i2c_oa2_mask_valid;
inline constexpr auto& i2c_oa2_compared_bits = st_i2c_oa2_compared_bits;
inline constexpr auto& i2c_filters_valid = st_i2c_filters_valid;
inline constexpr auto& i2c_bus_timing = st_i2c_bus_timing;
inline constexpr auto& i2c_low_min_ns = st_i2c_low_min_ns;
inline constexpr auto& i2c_high_min_ns = st_i2c_high_min_ns;
inline constexpr auto& i2c_data_valid_max_ns = st_i2c_data_valid_max_ns;
inline constexpr auto& i2c_min_kernel_hz = st_i2c_min_kernel_hz;
inline constexpr auto& i2c_timing_valid = st_i2c_timing_valid;
inline constexpr auto& i2c_timingr = st_i2c_timingr;
inline constexpr auto& i2c_timing_of = st_i2c_timing_of;
inline constexpr auto& i2c_scll_cycles = st_i2c_scll_cycles;
inline constexpr auto& i2c_sclh_cycles = st_i2c_sclh_cycles;
inline constexpr auto& i2c_scldel_cycles = st_i2c_scldel_cycles;
inline constexpr auto& i2c_sdadel_cycles = st_i2c_sdadel_cycles;
inline constexpr auto& i2c_scll_ns = st_i2c_scll_ns;
inline constexpr auto& i2c_sclh_ns = st_i2c_sclh_ns;
inline constexpr auto& i2c_scldel_ns = st_i2c_scldel_ns;
inline constexpr auto& i2c_sdadel_ns = st_i2c_sdadel_ns;
inline constexpr auto& i2c_min_stretch_cycles = st_i2c_min_stretch_cycles;
inline constexpr auto& i2c_setup_ok = st_i2c_setup_ok;
inline constexpr auto& i2c_timeout_code_for = st_i2c_timeout_code_for;
inline constexpr auto& i2c_timeout_us = st_i2c_timeout_us;
inline constexpr auto& i2c_transmit_stall_risk = st_i2c_transmit_stall_risk;
inline constexpr auto& i2c_config_valid = st_i2c_config_valid;
inline constexpr auto& i2c_cr1 = st_i2c_cr1;
inline constexpr auto& i2c_address_valid = st_i2c_address_valid;
inline constexpr auto& i2c_address_config_valid = st_i2c_address_config_valid;

inline constexpr uint8_t i2c_smbus_host_address = st_i2c_smbus_host_address;
inline constexpr uint8_t i2c_smbus_device_default = st_i2c_smbus_device_default;
inline constexpr uint8_t i2c_smbus_alert_response = st_i2c_smbus_alert_response;
inline constexpr uint32_t i2c_smbus_timeout_min_us = st_i2c_smbus_timeout_min_us;
inline constexpr uint32_t i2c_smbus_timeout_max_us = st_i2c_smbus_timeout_max_us;
inline constexpr uint8_t i2c_dma_fault = st_i2c_dma_fault;

// The functions the analog filter enters, with this chip's.

constexpr bool i2c_clock_requirements_met(uint32_t kernel_hz, I2cSpeed s, const I2cFilters& f) {
    return st_i2c_clock_requirements_met(i2c_analog_filter, kernel_hz, s, f);
}
constexpr uint32_t i2c_sync_floor_cycles(uint32_t kernel_hz, const I2cFilters& f) {
    return st_i2c_sync_floor_cycles(i2c_analog_filter, kernel_hz, f);
}
constexpr uint32_t i2c_scl_hz(uint32_t kernel_hz, const I2cTiming& t, uint32_t sync_ns) {
    return st_i2c_scl_hz(kernel_hz, t, sync_ns);
}
constexpr uint32_t i2c_scl_hz(uint32_t kernel_hz, const I2cTiming& t, const I2cFilters& f, const I2cBusTiming& bus) {
    return st_i2c_scl_hz(i2c_analog_filter, kernel_hz, t, f, bus);
}
constexpr std::optional<I2cTiming> i2c_timing_for(uint32_t kernel_hz, I2cSpeed s, const I2cFilters& f,
                                                  const I2cBusTiming& bus) {
    return st_i2c_timing_for(i2c_analog_filter, kernel_hz, s, f, bus);
}
constexpr std::optional<I2cTiming> i2c_timing_for(uint32_t kernel_hz, I2cSpeed s, const I2cFilters& f = {}) {
    return st_i2c_timing_for(i2c_analog_filter, kernel_hz, s, f);
}
constexpr bool i2c_hold_ok(uint32_t kernel_hz, const I2cTiming& t, const I2cFilters& f, const I2cBusTiming& bus) {
    return st_i2c_hold_ok(i2c_analog_filter, kernel_hz, t, f, bus);
}
constexpr bool i2c_hold_upper_ok(uint32_t kernel_hz, const I2cTiming& t, const I2cFilters& f, const I2cBusTiming& bus,
                                 I2cSpeed s) {
    return st_i2c_hold_upper_ok(i2c_analog_filter, kernel_hz, t, f, bus, s);
}

} // namespace brio
