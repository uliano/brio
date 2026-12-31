/*
 * sim_memory.hpp
 *
 * The memory a bus master of a simulated chip reaches: 32-bit bus
 * addresses in front of buffers of a PC's program. A display controller or
 * a pixel engine is given the address of an image as a number in a
 * register, and a pointer of a PC does not fit there; SimMemory gives each
 * buffer a place in the 32-bit map and finds it again for the model that
 * fetches it.
 *
 *     static uint8_t frame[4096];
 *     brio::SimMemory::reset();
 *     const uint32_t at = brio::SimMemory::place(frame, sizeof frame);   // 0x2000'0000 and up
 *     ...                                                 // `at` goes in an address register
 *     uint8_t* p = brio::SimMemory::reach(at + 64, 4);    // the model's side; null: no memory there
 *
 * An address no buffer covers is a bus error, and what comes of one is the
 * master's own business. There is a gap on both sides of every buffer, so a
 * master that runs past an end falls into it instead of into a neighbour.
 * An access here takes no time: the master's model counts its own. What a
 * read costs the CORE is the program's to say, with core_read() beside it:
 * `read_cycles` each, 0 until a test sets it.
 */

#pragma once

#include <stddef.h>
#include <stdint.h>

#include <stdexcept>
#include <vector>

#include "host/sim_bus.hpp"

namespace brio {

struct SimMemory {
    SimMemory() = delete;

    static constexpr uint32_t base = 0x2000'0000;

    /// An empty map.
    static void reset() {
        places_.clear();
        free_ = base;
    }

    /// Give a buffer its place, aligned to 16 bytes as the buffer itself is
    /// asked to be to 4: the address of its first byte.
    static uint32_t place(volatile void* at, size_t bytes) {
        const uint32_t bus = free_;
        places_.push_back({bus, static_cast<uint32_t>(bytes), static_cast<uint8_t*>(const_cast<void*>(at))});
        free_ += (static_cast<uint32_t>(bytes) + 2u * gap) & ~15u;
        return bus;
    }

    /// The bus address of a byte of a buffer that has a place.
    static uint32_t address(const volatile void* at) {
        const uint8_t* p = static_cast<const uint8_t*>(const_cast<const void*>(at));
        for (const Place& m : places_) {
            if (p >= m.host && p < m.host + m.bytes) {
                return m.bus + static_cast<uint32_t>(p - m.host);
            }
        }
        throw std::logic_error("SimMemory: this buffer has no place on the bus (place() it after reset())");
    }

    /// The cycles of the core in one read of a buffer, the loop around it
    /// included. reset() leaves it.
    static inline uint32_t read_cycles = 0;
    static void core_read() {
        if (read_cycles != 0u) {
            SimBus::advance(read_cycles);
        }
    }

    /// The bytes behind a bus address, or null where there is no memory for
    /// all of them.
    static uint8_t* reach(uint32_t bus, uint32_t bytes) {
        for (const Place& m : places_) {
            if (bus >= m.bus && bus - m.bus < m.bytes && bytes <= m.bytes - (bus - m.bus)) {
                return m.host + (bus - m.bus);
            }
        }
        return nullptr;
    }

private:
    struct Place {
        uint32_t bus;
        uint32_t bytes;
        uint8_t* host;
    };
    static constexpr uint32_t gap = 4096;
    static inline std::vector<Place> places_{};
    static inline uint32_t free_ = base;
};

} // namespace brio
