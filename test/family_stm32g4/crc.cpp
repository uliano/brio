// CRC family smoke TU: the STM32G4's table for version 3 of ST's CRC
// calculation unit (stm32g4/crc.hpp) on every header the pack ships, and
// every verb of the driver instantiated over it. The unit is the same on
// all of them: no byte or half-word swaps.
#include <stdint.h>

#include <span>

#include "stm32g4/crc.hpp"

using namespace brio;

static_assert(!Crc::has_reverse_type);
static_assert(crc_config_valid(crc_ccitt_false_config));
static_assert(crc_config_valid(crc32_mpeg2_config));
static_assert(crc_config_valid(crc32_ieee_config));
static_assert(!crc_config_valid(CrcConfig{.polynomial = 0x1020u, .size = CrcWidth::w16}));   // even
static_assert(!crc_config_valid(CrcConfig{.polynomial = 0x11021u, .size = CrcWidth::w16}));  // too wide
static_assert(!crc_config_valid(CrcConfig{.swap_in = CrcSwap::bytes}));

void exercise_crc(std::span<const uint8_t> bytes, std::span<const uint32_t> words) {
    Crc::init();
    (void)Crc::configure<crc_ccitt_false_config>();
    (void)Crc::configure(crc32_ieee_config);
    (void)Crc::feed(bytes);
    Crc::feed(words);
    Crc::feed(0x12345678u);
    (void)Crc::feed16(0x1234u);
    (void)Crc::feed8(0x12u);
    Crc::restart();
    volatile uint32_t sink = Crc::value() ^ Crc::value_masked() ^ Crc::value_masked_now() ^
                             Crc::polynomial() ^ Crc::initial() ^ Crc::control() ^
                             static_cast<uint32_t>(Crc::width());
    Crc::scratch(sink);
    sink = Crc::scratch() ^ static_cast<uint32_t>(Crc::bus_clock());
    (void)Crc::data_address();
    Crc::release();
}
