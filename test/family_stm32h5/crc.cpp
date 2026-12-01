// CRC family smoke TU: stm32h5/crc.hpp over every header of the pack -
// the configuration predicate's refusals folded at compile time, every
// verb instantiated, and the swaps of the H543/H553 accepted exactly
// where the reserve says the part has RTYPE.
#include <stdint.h>

#include <span>

#include "stm32h5/crc.hpp"

using namespace brio;

static_assert(crc_config_valid(crc_ccitt_false_config));
static_assert(crc_config_valid(crc32_mpeg2_config));
static_assert(crc_config_valid(crc32_ieee_config));
static_assert(crc_config_valid(crc8_smbus_config));
static_assert(crc_config_valid(crc7_mmc_config));
static_assert(!crc_config_valid(CrcConfig{.polynomial = 0x1020u, .size = CrcWidth::w16}));   // even
static_assert(!crc_config_valid(CrcConfig{.polynomial = 0x11021u, .size = CrcWidth::w16}));  // too wide
static_assert(crc_config_valid(CrcConfig{.swap_in = CrcSwap::bytes}) == crc_has_reverse_type);
static_assert(!crc_config_valid(CrcConfig{.reverse_in = CrcReverse::byte, .swap_in = CrcSwap::bytes}));
static_assert(!crc_config_valid(CrcConfig{.reverse_out = true, .swap_out = CrcSwap::halfwords}));
static_assert(crc_width_mask(CrcWidth::w7) == 0x7Fu);
static_assert(crc_cr_bits(crc32_ieee_config) == ((1u << 5) | (1u << 7)));
static_assert(crc_cr_bits(crc_ccitt_false_config) == (1u << 3));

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
