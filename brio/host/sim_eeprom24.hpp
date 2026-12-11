/*
 * sim_eeprom24.hpp
 *
 * A 24Cxx serial EEPROM made of RAM: a device model for the request-level
 * I2C host of host/sim_i2c_host.hpp, so the driver of devices/eeprom24.hpp
 * is judged against a part with no silicon anywhere (test/test_eeprom24;
 * docs/devices/eeprom24.md, "How to use it"). `SimEeprom24<Part, Plat>` takes
 * its sizes, its write-protect behaviour and its write-cycle time from a
 * struct of the traits' constants (`bytes`, `page`, `address_bytes`,
 * `write_cycle_ms`, `wp_nacks_data`): a traits type of
 * devices/eeprom24_parts.hpp, or - so that a driver and its model do not
 * share one reading - a struct a test writes from the data sheet on its own,
 * as test/test_eeprom24 does. Its time is the platform's clock, which a host
 * test advances by hand (host/platform.hpp).
 *
 *     brio::SimEeprom24<brio::Cat24c256> part;     // erased: every byte 0xFF
 *     brio::SimI2cHost<0>::attach(0x50, part);
 *
 * What it models, each from the parts' sheets (the traits' citations):
 *  - the address counter set by a write's address bytes, a sequential read
 *    from it wrapping at the memory's end, the upper memory address bits a
 *    part carries in its device address;
 *  - the page buffer: data bytes latched at the counter's offset inside its
 *    page, a byte past the page's end wrapping to its start, nothing stored
 *    until the STOP; a repeated START or a tenure cut with no STOP discards
 *    the latch;
 *  - the write cycle started by the STOP, `cycle_ticks()` long (tWR by
 *    default; a test makes it shorter or longer), during which the part
 *    acknowledges no address; the cycles counted, in all and per page;
 *  - write protect, both ways the traits name: the first data byte refused
 *    (`wp_nacks_data`), or every byte acknowledged and no cycle started;
 *  - a power cut: inside a write cycle it leaves the whole page being
 *    written neither old nor new - every byte of it changed to a value
 *    unequal to both, the bytes the write did not name included, which is
 *    the design's reading of what neither sheet states; before the STOP it
 *    leaves the page old. Either way the part comes back ready.
 *
 * Contexts: called by the simulated host inside its start() or finish();
 * the test reads and sets it between steps. Storage: the whole memory and a
 * page buffer, in the object (32 KB for a 256 Kbit part: a static, not a
 * stack object).
 */

#pragma once

#include <stdint.h>

#include "devices/eeprom24_parts.hpp"
#include "kernel/platform.hpp"
#include "kernel/time.hpp"
#include "host/platform.hpp"

namespace brio {

template <typename Part, Platform Plat = HostPlatform>
class SimEeprom24 {
    static constexpr uint32_t pages = Part::bytes / Part::page;
    static constexpr uint8_t low_bits = static_cast<uint8_t>(8u * Part::address_bytes);

public:
    SimEeprom24() { erase(); }

    // ---- the device model (host/sim_i2c_host.hpp's six verbs) -------------

    void start() {
        latched_ = 0;            // a repeated START abandons a write in progress
        address_seen_ = 0;
        writing_ = false;
        rejected_ = false;
    }

    bool address(uint8_t a, bool read) {
        if (busy()) {
            ++busy_nacks_;
            return false;
        }
        high_ = static_cast<uint32_t>(a & high_mask()) << low_bits;
        writing_ = !read;
        address_seen_ = 0;
        latched_ = 0;
        rejected_ = false;
        return true;
    }

    bool write(uint8_t b) {
        if (address_seen_ < Part::address_bytes) {
            word_ = static_cast<uint32_t>((address_seen_ == 0 ? 0u : word_ << 8) | b);
            if (++address_seen_ == Part::address_bytes) {
                const uint32_t mask = (1ul << low_bits) - 1u;
                counter_ = ((word_ & mask) | high_) % Part::bytes;
            }
            return true;
        }
        if (wp_ && Part::wp_nacks_data) {
            rejected_ = true;
            return false;
        }
        const uint32_t base = counter_ - counter_ % Part::page;
        const uint32_t at = base + (counter_ % Part::page + latched_) % Part::page;
        buffer_[at - base] = b;
        named_[at - base] = true;
        ++latched_;
        return true;
    }

    uint8_t read(bool) {
        const uint8_t b = mem_[counter_];
        counter_ = (counter_ + 1u) % Part::bytes;
        return b;
    }

    void stop() {
        if (writing_ && latched_ > 0 && !rejected_ && !wp_) {
            commit();
        }
        clear_latch();
    }

    void abort() { clear_latch(); }

    // ---- what a test stages -------------------------------------------------

    /// Every byte 0xFF, as both parts ship; counters and the cycle cleared.
    void erase() {
        for (uint32_t i = 0; i < Part::bytes; ++i) {
            mem_[i] = 0xFF;
        }
        for (uint32_t p = 0; p < pages; ++p) {
            page_cycles_[p] = 0;
        }
        cycles_ = 0;
        busy_nacks_ = 0;
        cycle_end_ = Plat::now();
        cycle_page_ = 0;
        in_cycle_ = false;
        clear_latch();
    }

    /// The write-protect pin, high (true) or low.
    void wp(bool high) { wp_ = high; }

    /// The write cycle's length in ticks of `Plat`: tWR by default.
    void cycle_ticks(uint32_t t) { cycle_ticks_ = t; }
    uint32_t cycle_ticks() const { return cycle_ticks_; }

    /// The supply cut and restored (the file header).
    void power_cut() {
        if (busy()) {
            const uint32_t base = cycle_page_ * Part::page;
            for (uint16_t i = 0; i < Part::page; ++i) {
                const uint8_t was = old_[i];
                const uint8_t now = mem_[base + i];
                uint8_t v = static_cast<uint8_t>(was + 1u);
                while (v == was || v == now) {
                    ++v;
                }
                mem_[base + i] = v;
            }
        }
        in_cycle_ = false;
        cycle_end_ = Plat::now();
        clear_latch();
    }

    // ---- what a test reads ----------------------------------------------------

    /// Whether a write cycle runs now (the part acknowledges no address).
    bool busy() const {
        return in_cycle_ && static_cast<int32_t>(Plat::now() - cycle_end_) < 0;
    }

    uint8_t& at(uint32_t a) { return mem_[a]; }
    const uint8_t* memory() const { return mem_; }
    uint32_t cycles() const { return cycles_; }
    uint16_t page_cycles(uint32_t page) const { return page_cycles_[page]; }
    /// Address bytes refused because a cycle ran.
    uint32_t busy_nacks() const { return busy_nacks_; }

private:
    static constexpr uint8_t high_mask() {
        uint8_t bits = 0;
        uint32_t span = 1ul << low_bits;
        while (span < Part::bytes) {
            span <<= 1;
            ++bits;
        }
        return static_cast<uint8_t>((1u << bits) - 1u);
    }

    void commit() {
        const uint32_t page = counter_ / Part::page;
        const uint32_t base = page * Part::page;
        for (uint16_t i = 0; i < Part::page; ++i) {
            old_[i] = mem_[base + i];
            if (named_[i]) {
                mem_[base + i] = buffer_[i];
            }
        }
        cycle_page_ = page;
        ++cycles_;
        ++page_cycles_[page];
        in_cycle_ = true;
        cycle_end_ = Plat::now() + cycle_ticks_;
        // The counter after a write points past the last byte written, inside the page.
        counter_ = base + (counter_ % Part::page + latched_) % Part::page;
    }

    void clear_latch() {
        latched_ = 0;
        address_seen_ = 0;
        writing_ = false;
        rejected_ = false;
        for (uint16_t i = 0; i < Part::page; ++i) {
            named_[i] = false;
        }
    }

    uint8_t mem_[Part::bytes];
    uint8_t buffer_[Part::page]{};
    bool named_[Part::page]{};
    uint8_t old_[Part::page]{};
    uint16_t page_cycles_[pages]{};
    uint32_t counter_ = 0;
    uint32_t word_ = 0;
    uint32_t high_ = 0;
    uint16_t latched_ = 0;
    uint8_t address_seen_ = 0;
    bool writing_ = false;
    bool rejected_ = false;
    bool wp_ = false;
    bool in_cycle_ = false;
    uint32_t cycle_end_ = 0;
    uint32_t cycle_page_ = 0;
    uint32_t cycle_ticks_ = ticks_from_ms<Plat>(Part::write_cycle_ms);
    uint32_t cycles_ = 0;
    uint32_t busy_nacks_ = 0;
};

}   // namespace brio
