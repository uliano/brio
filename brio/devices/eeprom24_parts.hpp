/*
 * eeprom24_parts.hpp (devices)
 *
 * The facts of the 24Cxx serial EEPROMs the driver of devices/eeprom24.hpp
 * knows, one traits type per part: a struct of constexpr constants a
 * template reads, never an object. A board file names its part with one of
 * these (`using Part = brio::Cat24c256;` in its `I2cEeprom`), and the driver takes
 * every size, every time and every ceiling from it, so a program never
 * writes a page size or a write-cycle time of its own. The document is
 * docs/devices/eeprom24.md.
 *
 * Constants only: nothing here includes the kernel or a family, so a board
 * file may include it and stay a file of constants.
 *
 * What a traits type states, each constant citing its place in the part's
 * data sheet:
 *  - `bytes`: the memory's size;
 *  - `page`: the page write buffer - the most bytes one write cycle stores,
 *    and the boundary a page write wraps at (a write past a page's end
 *    starts again at that page's first byte);
 *  - `address_bytes`: the bytes of memory address a write sends after the
 *    device address. Address bits above `8 x address_bytes` ride in the
 *    device address's low bits (the 24C04 to 24C16 and the 1 and 2 Mbit
 *    parts); the driver derives them from `bytes`;
 *  - `write_cycle_ms`: tWR, the self-timed write cycle's maximum, started by
 *    the STOP; the part acknowledges no address while it runs;
 *  - `max_hz`: the fastest SCL the part takes over its full supply range
 *    named beside it - a board whose supply sits in a narrower, slower
 *    range is the program's to keep under (docs/devices/eeprom24.md, "Not
 *    covered yet");
 *  - `cycle_rewrites`: the bytes one write cycle rewrites whatever it was
 *    given - what an endurance count is per, and what a power cut inside the
 *    cycle may spoil beyond the bytes written;
 *  - `wp_nacks_data`: with its write-protect pin high, the part refuses the
 *    first data byte (true) or acknowledges every byte and writes nothing
 *    (false), which the driver can then not tell from a write.
 *
 * Only the parts whose sheets were read are here: the four 256 Kbit parts
 * below. Another density - a 24C02, a 24C512, a 1 Mbit part - is one more
 * struct of the same seven constants, written from its own sheet.
 */

#pragma once

#include <stdint.h>

namespace brio {

/**
 * onsemi CAT24C256, data sheet CAT24C256/D Rev. 16: 32,768 bytes in 512
 * pages of 64 (Write Operations, Page Write), two address bytes, the
 * device address 1010 A2 A1 A0 (Device Addressing).
 */
struct Cat24c256 {
    static constexpr uint32_t bytes = 32'768;        ///< Page Write: 512 pages of 64 bytes
    static constexpr uint16_t page = 64;             ///< Page Write: up to 64 bytes per cycle, wrap-around beyond
    static constexpr uint8_t address_bytes = 2;      ///< Page Write: a two-byte address word
    static constexpr uint8_t write_cycle_ms = 5;     ///< Table 6, tWR: 5 ms maximum
    /// Table 6, FSCL: 1 MHz (Fast-Plus) for VCC 2.5 V to 5.5 V and -40 to
    /// +85 C; 400 kHz from 1.8 V and up to +125 C.
    static constexpr uint32_t max_hz = 1'000'000;
    /// Table 2, note 4: the on-chip ECC covers 4 data bytes, and a single
    /// byte written re-programs its group of 4.
    static constexpr uint16_t cycle_rewrites = 4;
    /// Hardware Write Protection: WP high when the first data byte is
    /// strobed, that byte is not acknowledged and the write is rejected.
    static constexpr bool wp_nacks_data = true;
};

/**
 * The Microchip 24xx256 family, data sheet DS20001203W: 32,768 bytes
 * (Description), 64-byte pages (6.2 Page Write and the note of 6.1), two
 * address bytes (5.0 Device Addressing, Figure 5-2). Its three grades differ
 * in the clock ceiling alone (Device Selection Table, Table 1-2 parameter
 * 1), so the three structs below share this base.
 */
struct Mchp24xx256 {
    static constexpr uint32_t bytes = 32'768;        ///< Description: 32K x 8
    static constexpr uint16_t page = 64;             ///< 6.2: up to 64 bytes; more roll over inside the page
    static constexpr uint8_t address_bytes = 2;      ///< 5.0, Figure 5-2: high byte, then low byte
    static constexpr uint8_t write_cycle_ms = 5;     ///< Table 1-2, parameter 17, TWC: 5 ms, byte or page
    /// 6.1, note: a write of fewer than 64 bytes refreshes the whole page,
    /// and endurance is specified per page.
    static constexpr uint16_t cycle_rewrites = 64;
    /// 6.1 and 6.2: WP high, the part acknowledges the command, starts no
    /// write cycle and takes a new command at once.
    static constexpr bool wp_nacks_data = false;
};

/// 24AA256: 400 kHz for VCC 2.5 V to 5.5 V (100 kHz below 2.5 V; Device
/// Selection Table, note 1; Table 1-2, parameter 1).
struct Mchp24aa256 : Mchp24xx256 {
    static constexpr uint32_t max_hz = 400'000;
};

/// 24LC256: 400 kHz over its whole range, 2.5 V to 5.5 V (Device Selection
/// Table; Table 1-2, parameter 1).
struct Mchp24lc256 : Mchp24xx256 {
    static constexpr uint32_t max_hz = 400'000;
};

/// 24FC256: 1 MHz for VCC 2.5 V to 5.5 V (400 kHz below 2.5 V; Device
/// Selection Table, note 2; Table 1-2, parameter 1).
struct Mchp24fc256 : Mchp24xx256 {
    static constexpr uint32_t max_hz = 1'000'000;
};

}  // namespace brio
