/*
 * sim_bus.hpp
 *
 * A microcontroller's bus on a PC: the registers a driver reads and
 * writes, the time those accesses take, and the interrupts that come in
 * between. A driver of brio/st/ is a template over its chip, and on the
 * host the chip's registers are SimWord (below) in place of memory-mapped
 * words. Every access to one is a call to SimBus, which lets time pass,
 * runs whatever the simulated peripherals do in that time, takes the
 * interrupts they raise, and only then performs the access on the model of
 * the peripheral it belongs to. So the driver under test is the real one,
 * unchanged, and so are its interrupt bodies.
 *
 * The smallest machine, a model `spi` (brio/host/sim_spi_v3.hpp) on line 3
 * of the interrupt controller, its vector bound to a driver's body:
 *
 *     brio::SimBus::reset({.access = 2, .jitter = 3, .seed = 7});
 *     brio::SimBus::attach(spi, &spi.block, sizeof spi.block);
 *     brio::SimBus::wire(3, [](const void* m) { return static_cast<const Model*>(m)->raised(); }, &spi);
 *     brio::SimBus::handler(3, [] { Client::isr(); });
 *     ...                                     // the driver's verbs, which touch spi.block
 *     CHECK(brio::SimBus::breaches().empty());
 *
 * TIME is counted in cycles of the core, 64 bits of them, and passes only
 * at an access, in a wait (advance(), idle()) and at an interrupt's entry:
 * a stretch of code that touches no register takes none. One access costs
 * SimPace::access cycles, the loop around it included, plus up to `jitter`
 * more drawn from a seeded generator, so a test runs one body under a core
 * that keeps up with the wire and under one that does not, and a failure
 * comes back with the same seed.
 *
 * INTERRUPTS follow the NVIC. A line whose level rises becomes pending,
 * and stays so if the level falls again; taking it clears the pending
 * state; a level still up when the handler returns makes it pending once
 * more. A line is taken at the boundary of an access - before it or after
 * it, never inside - when it is enabled, no handler runs (brio nests none)
 * and no critical section is open. That boundary is between the read and
 * the write of a read-modify-write, which is where a race shows.
 *
 * A BREACH is something the driver did that the manual forbids, or that
 * the model has no answer for: a reserved bit written, a field changed
 * under the enable bit that locks it, two outputs on one wire. The model
 * goes on, as silicon does, and the breach is kept in a list that a test
 * expects to find empty.
 *
 * One program at a time, on one thread; everything is static, and a test
 * calls reset() first.
 */

#pragma once

#include <stddef.h>
#include <stdint.h>

#include <algorithm>
#include <array>
#include <concepts>
#include <stdexcept>
#include <string>
#include <utility>
#include <vector>

#include "host/platform.hpp"

namespace brio {

/// One register of a model, at its real offset in the block. It holds no
/// value: its address says which register it is, and reading or writing it
/// is an access on SimBus. An assignment gives nothing back, so that no
/// expression reads a register it only meant to write.
class SimWord {
public:
    SimWord() = default;
    SimWord(const SimWord&) = delete;
    SimWord& operator=(const SimWord&) = delete;

    operator uint32_t() const;
    void operator=(uint32_t value);
    void operator|=(uint32_t bits) { *this = static_cast<uint32_t>(*this) | bits; }
    void operator&=(uint32_t bits) { *this = static_cast<uint32_t>(*this) & bits; }

private:
    [[maybe_unused]] uint32_t place_ = 0;
};
static_assert(sizeof(SimWord) == 4u);

/// The narrow accesses of util/register.hpp, for a model's word.
uint8_t load8(SimWord& word);
uint16_t load16(SimWord& word);
void store8(SimWord& word, uint8_t value);
void store16(SimWord& word, uint16_t value);
void touch(SimWord& word);

/// How fast the core is and how its interrupts arrive.
struct SimPace {
    uint32_t access = 1;    ///< cycles from one register access to the next
    uint32_t jitter = 0;    ///< up to this many more, drawn at each access
    uint32_t entry = 16;    ///< cycles from a line taken to its handler's first instruction
    uint32_t latency = 0;   ///< up to this many cycles between a line's rise and its being taken, drawn at each rise
    uint32_t seed = 1;      ///< of the two draws
};

/// What a model gives the bus: its registers' reads and writes by offset
/// and width, the instant of the next thing it does by itself
/// (SimBus::never when nothing is due), and the doing of it.
template <typename D>
concept SimDevice = requires(D& device, const D& still, uint32_t offset, uint32_t value, uint8_t bytes) {
    { device.read(offset, bytes) } -> std::same_as<uint32_t>;
    device.write(offset, value, bytes);
    { still.next() } -> std::same_as<uint64_t>;
    device.run();
};

namespace sim_detail {

/// A model on the bus, its type erased.
struct Device {
    uintptr_t at;
    size_t bytes;
    void* self;
    uint32_t (*read)(void*, uint32_t, uint8_t);
    void (*write)(void*, uint32_t, uint32_t, uint8_t);
    uint64_t (*next)(const void*);
    void (*run)(void*);
};
/// One interrupt output joined to a line.
struct Source {
    bool (*level)(const void*);
    const void* self;
};
struct Line {
    std::vector<Source> sources{};
    void (*body)() = nullptr;
    bool enabled = false;
    bool pending = false;
    bool up = false;
    uint64_t due = 0;
    uint32_t entries = 0;
};

} // namespace sim_detail

struct SimBus {
    SimBus() = delete;

    static constexpr uint64_t never = ~uint64_t{0};
    static constexpr uint8_t lines = 128;

    /// An empty machine at time zero: no model, no line wired, no breach.
    static void reset(const SimPace& pace = {}) {
        pace_ = pace;
        draw_ = pace.seed != 0u ? pace.seed : 1u;
        now_ = 0;
        accesses_ = 0;
        masked_ = 0;
        masked_most_ = 0;
        storm_ = 0;
        last_beat_ = false;
        from_dma_ = false;
        devices_.clear();
        for (Line& l : line_) {
            l = Line{};
        }
        wired_.clear();
        breaches_.clear();
        HostPlatform::in_isr = false;
        HostPlatform::CriticalSection::depth = 0;
    }
    /// Another speed from here on, the machine as it stands.
    static void pace(const SimPace& pace) {
        pace_ = pace;
        draw_ = pace.seed != 0u ? pace.seed : 1u;
    }

    /// Put a model on the bus. `at` is the first of its SimWords, or null
    /// for a model with none (a DMA made of verbs). Of two due at one
    /// instant the one attached earlier runs first; `ahead` puts this one
    /// before all of them, for a model whose outputs the others must find on
    /// the wires.
    template <SimDevice D>
    static void attach(D& device, const void* at = nullptr, size_t bytes = 0, bool ahead = false) {
        devices_.insert(ahead ? devices_.begin() : devices_.end(), Device{
            reinterpret_cast<uintptr_t>(at), bytes, &device,
            [](void* d, uint32_t offset, uint8_t width) { return static_cast<D*>(d)->read(offset, width); },
            [](void* d, uint32_t offset, uint32_t value, uint8_t width) {
                static_cast<D*>(d)->write(offset, value, width);
            },
            [](const void* d) { return static_cast<const D*>(d)->next(); },
            [](void* d) { static_cast<D*>(d)->run(); }});
    }

    // ---- time ---------------------------------------------------------------

    static uint64_t now() { return now_; }

    /// Let `cycles` pass: every model's events in the order they fall due,
    /// and after each the interrupts it raised. Time spent in a handler is
    /// on top, as it is for the code a handler interrupts.
    static void advance(uint64_t cycles) {
        if (!HostPlatform::in_isr) {
            storm_ = 0;
        }
        uint64_t until = now_ + cycles;
        uint32_t standing = 0;
        for (;;) {
            const Device* due = nullptr;
            uint64_t at = never;
            for (const Device& d : devices_) {
                const uint64_t t = d.next(d.self);
                if (t < at) {
                    at = t;
                    due = &d;
                }
            }
            if (due == nullptr || at > until) {
                break;
            }
            standing = at > now_ ? 0u : standing + 1u;
            if (standing > 100'000u) {
                throw std::logic_error("SimBus: a model keeps running and time does not move");
            }
            now_ = std::max(now_, at);
            due->run(due->self);
            until += deliver();
        }
        now_ = std::max(now_, until);
        (void)deliver();
    }

    /// The time of one access, with no access: what a loop that only waits
    /// for a variable an interrupt writes has to call, since nothing else
    /// in it would let time pass.
    static void idle() { spend(); }

    // ---- accesses -----------------------------------------------------------

    static uint32_t read(const volatile void* at, uint8_t bytes) {
        spend();
        ++accesses_;
        const Device& d = owner(at);
        const uint32_t value = d.read(d.self, offset(d, at), bytes);
        (void)deliver();
        return value;
    }
    static void write(volatile void* at, uint32_t value, uint8_t bytes) {
        spend();
        ++accesses_;
        const Device& d = owner(at);
        d.write(d.self, offset(d, at), value, bytes);
        (void)deliver();
    }

    /// A DMA channel's access: beside the core, so no time of the core's.
    /// `last` is the wire that tells a peripheral its block ends with this
    /// beat; a model reads it as last_beat() while the access runs.
    static uint32_t dma_read(const volatile void* at, uint8_t bytes, bool last) {
        const Device& d = owner(at);
        last_beat_ = last;
        from_dma_ = true;
        const uint32_t value = d.read(d.self, offset(d, at), bytes);
        last_beat_ = false;
        from_dma_ = false;
        return value;
    }
    static void dma_write(volatile void* at, uint32_t value, uint8_t bytes, bool last) {
        const Device& d = owner(at);
        last_beat_ = last;
        from_dma_ = true;
        d.write(d.self, offset(d, at), value, bytes);
        last_beat_ = false;
        from_dma_ = false;
    }
    /// Whether an address is a model's register, for a channel whose two ends
    /// may each be one or plain memory.
    static bool mapped(const volatile void* at) {
        const uintptr_t a = reinterpret_cast<uintptr_t>(at);
        return std::any_of(devices_.begin(), devices_.end(), [a](const Device& d) { return a - d.at < d.bytes; });
    }
    static bool last_beat() { return last_beat_; }
    /// The access that runs is a DMA channel's and not the core's.
    static bool from_dma() { return from_dma_; }
    /// A peripheral's request level, asked by a channel whose next beat is
    /// its `last` or not.
    static bool asked(bool (*level)(const void*), const void* self, bool last) {
        last_beat_ = last;
        const bool up = level(self);
        last_beat_ = false;
        return up;
    }

    /// Register accesses the core made since reset(): what a driver costs
    /// in a unit no core's speed enters.
    static uint64_t accesses() { return accesses_; }
    /// The most cycles one critical section stayed open.
    static uint64_t masked_most() { return masked_most_; }

    // ---- interrupts ---------------------------------------------------------

    using Level = bool (*)(const void*);

    /// Join a model's interrupt output to a line; several share one as on a
    /// chip.
    static void wire(uint8_t line, Level level, const void* self) {
        if (line_[line].sources.empty()) {
            wired_.insert(std::upper_bound(wired_.begin(), wired_.end(), line), line);
        }
        line_[line].sources.push_back({level, self});
    }
    /// The body the line's vector runs.
    static void handler(uint8_t line, void (*body)()) { line_[line].body = body; }

    static void enable(uint8_t line) {
        line_[line].enabled = true;
        (void)deliver();
    }
    /// The same: enable() takes what is pending before it returns.
    static void enable_now(uint8_t line) { enable(line); }
    static void disable(uint8_t line) { line_[line].enabled = false; }
    static bool enabled(uint8_t line) { return line_[line].enabled; }
    static bool pending(uint8_t line) {
        sample();
        return line_[line].pending;
    }
    static void clear_pending(uint8_t line) { line_[line].pending = false; }
    /// A line made pending by software: taken like any other, now if it may be.
    static void set_pending(uint8_t line) {
        line_[line].pending = true;
        line_[line].due = now_;
        (void)deliver();
    }
    /// Whether the line's level is up now.
    static bool raised(uint8_t line) { return level(line_[line]); }
    /// How many times the line was taken.
    static uint32_t entries(uint8_t line) { return line_[line].entries; }

    /// Take what is pending and may be taken; how long that took.
    static uint64_t deliver() {
        const uint64_t from = now_;
        if (HostPlatform::in_isr || HostPlatform::CriticalSection::depth != 0u) {
            sample();
            return 0;
        }
        for (;;) {
            sample();
            const uint8_t taken = first_due();
            if (taken == lines) {
                return now_ - from;
            }
            Line& l = line_[taken];
            l.pending = false;
            if (l.body == nullptr) {
                l.enabled = false;
                breach("line " + std::to_string(taken) + " taken with no handler bound");
                continue;
            }
            if (++storm_ > storm_most) {
                l.enabled = false;
                breach("line " + std::to_string(taken) + " taken without end: its handler leaves the cause standing");
                continue;
            }
            ++l.entries;
            HostPlatform::in_isr = true;
            advance(pace_.entry);
            l.body();
            HostPlatform::in_isr = false;
            l.up = false;   // a level still standing is a rise again
        }
    }

    // ---- breaches -----------------------------------------------------------

    static void breach(std::string what) {
        if (breaches_.size() < 100u) {
            breaches_.push_back(std::move(what));
        }
    }
    static const std::vector<std::string>& breaches() { return breaches_; }
    /// The list, emptied: for a test that provokes one and names it.
    static std::vector<std::string> take_breaches() { return std::exchange(breaches_, {}); }

    /// The next number of the seeded generator, below `bound` + 1.
    static uint32_t draw(uint32_t bound) {
        if (bound == 0u) {
            return 0;
        }
        draw_ ^= draw_ << 13;
        draw_ ^= draw_ >> 17;
        draw_ ^= draw_ << 5;
        return draw_ % (bound + 1u);
    }

private:
    /// Entries in a row with nothing of the program run in between: far
    /// above what a long block costs a core slower than the wire.
    static constexpr uint32_t storm_most = 200'000;

    using Device = sim_detail::Device;
    using Source = sim_detail::Source;
    using Line = sim_detail::Line;

    static void spend() {
        const uint64_t from = now_;
        advance(pace_.access + draw(pace_.jitter));
        if (HostPlatform::CriticalSection::depth != 0u) {
            masked_ += now_ - from;
            masked_most_ = std::max(masked_most_, masked_);
        } else {
            masked_ = 0;
        }
    }

    static bool level(const Line& l) {
        return std::any_of(l.sources.begin(), l.sources.end(), [](const Source& s) { return s.level(s.self); });
    }
    static void sample() {
        for (const uint8_t i : wired_) {
            Line& l = line_[i];
            const bool up = level(l);
            if (up && !l.up) {
                l.pending = true;
                l.due = now_ + draw(pace_.latency);
            }
            l.up = up;
        }
    }
    static uint8_t first_due() {
        for (const uint8_t i : wired_) {   // the lowest number first, the NVIC's order between equals
            if (line_[i].enabled && line_[i].pending && line_[i].due <= now_) {
                return i;
            }
        }
        return lines;
    }

    static const Device& owner(const volatile void* at) {
        const uintptr_t a = reinterpret_cast<uintptr_t>(at);
        for (const Device& d : devices_) {
            if (a - d.at < d.bytes) {
                return d;
            }
        }
        throw std::logic_error("SimBus: no model sits at this address (attach() it after reset())");
    }
    static uint32_t offset(const Device& d, const volatile void* at) {
        return static_cast<uint32_t>(reinterpret_cast<uintptr_t>(at) - d.at);
    }

    static inline SimPace pace_{};
    static inline uint32_t draw_ = 1;
    static inline uint64_t now_ = 0;
    static inline uint64_t accesses_ = 0;
    static inline uint64_t masked_ = 0;
    static inline uint64_t masked_most_ = 0;
    static inline uint32_t storm_ = 0;
    static inline bool last_beat_ = false;
    static inline bool from_dma_ = false;
    static inline std::vector<Device> devices_{};
    static inline std::array<Line, lines> line_{};
    static inline std::vector<uint8_t> wired_{};   // the lines with a source, in their order
    static inline std::vector<std::string> breaches_{};
};

inline SimWord::operator uint32_t() const { return SimBus::read(this, 4); }
inline void SimWord::operator=(uint32_t value) { SimBus::write(this, value, 4); }

inline uint8_t load8(SimWord& word) { return static_cast<uint8_t>(SimBus::read(&word, 1)); }
inline uint16_t load16(SimWord& word) { return static_cast<uint16_t>(SimBus::read(&word, 2)); }
inline void store8(SimWord& word, uint8_t value) { SimBus::write(&word, value, 1); }
inline void store16(SimWord& word, uint16_t value) { SimBus::write(&word, value, 2); }
inline void touch(SimWord& word) { (void)SimBus::read(&word, 4); }

/// The critical section of a simulated chip: HostPlatform's, whose end is
/// also a place where a pending interrupt is taken, as it is on a core.
class SimGuard {
public:
    static constexpr bool masks_interrupts = true;

    SimGuard() {
        ++HostPlatform::CriticalSection::depth;
        ++HostPlatform::CriticalSection::entries;
    }
    ~SimGuard() {
        if (--HostPlatform::CriticalSection::depth == 0u) {
            (void)SimBus::deliver();
        }
    }
    SimGuard(const SimGuard&) = delete;
    SimGuard& operator=(const SimGuard&) = delete;
};

} // namespace brio
