/*
 * spi_words.hpp
 *
 * The words that mean one thing in every version of ST's SPI: which end of
 * the bus an instance is, the clock's four modes, the frame's two
 * protocols, and what a host asks of a pair of DMA engines. They are stated
 * here once so that two versions' drivers (brio/st/spi_v3.hpp,
 * brio/st/spi_v5.hpp) can stand in one program, as they do in the tests on a
 * PC. What a version spells in its own way - its rates, its frame sizes, its
 * flags - is that version's.
 *
 * Types and constants alone: nothing here runs.
 */

#pragma once

#include <stdint.h>

#include "util/bus_master.hpp"

namespace brio {

/// Which end of the bus this instance is. THERE IS A RUNTIME DEMOTION on
/// this peripheral: a host whose select input goes active raises MODF, and
/// the silicon makes it a client and disables it (RM0444 35.5.11, RM0481
/// 58.5.2).
enum class SpiRole : uint8_t { host = 1, client = 0 };

/// The four clock phase/polarity combinations, spelled the way every
/// target's SpiMode is - bit 1 is CPOL, bit 0 is CPHA - so a device
/// driver names one vocabulary wherever it runs.
enum class SpiMode : uint8_t {
    mode0 = 0,   ///< SCK idle low,  first edge captures
    mode1 = 1,   ///< SCK idle low,  second edge captures
    mode2 = 2,   ///< SCK idle high, first edge captures
    mode3 = 3,   ///< SCK idle high, second edge captures
};

constexpr bool spi_cpol(SpiMode m) { return (static_cast<uint8_t>(m) & 0x02u) != 0; }
constexpr bool spi_cpha(SpiMode m) { return (static_cast<uint8_t>(m) & 0x01u) != 0; }

/// Which protocol the frame is shaped by. TI mode fixes the clock's
/// polarity and phase and takes the select away from every other
/// arrangement (RM0444 35.5.13, RM0481 58.5.1).
enum class SpiFrameFormat : uint8_t { motorola = 0, ti = 1 };

/// Both engines or neither, and never the same channel twice: a bus whose
/// completion is the RECEIVE block's needs the two apart.
template <typename Tx, typename Rx>
constexpr bool spi_engines_distinct() {
    if constexpr (Tx::present && Rx::present) {
        return Tx::controller != Rx::controller || Tx::channel != Rx::channel;
    } else {
        return true;
    }
}

/// A DMA transfer error as a BusDone status: the first code
/// util/bus_master.hpp leaves to the engines. A host with no engines never
/// answers it.
inline constexpr uint8_t spi_dma_fault = bus_engine_status;

} // namespace brio
