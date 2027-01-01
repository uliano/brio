/*
 * sim_dma.hpp
 *
 * A DMA controller made of RAM, for the engine slots of a transport under
 * test: SimDmaTx<channel, Elem> and SimDmaRx<channel, Elem> have the verbs
 * a driver calls on its family's engines (arm, start, start_fixed,
 * start_discard, service, complete, abandon, stop), and behind them
 * SimDma moves the beats, one at a time, over the simulated bus
 * (brio/host/sim_bus.hpp).
 *
 *     using Tx = brio::SimDmaTx<1, uint16_t>;       // channel 1, beats of two bytes at most
 *     using Rx = brio::SimDmaRx<2, uint16_t>;
 *     brio::SimDma::reset({.beat = 4});
 *     brio::SimDma::request(17, [](const void* m) { return static_cast<const Model*>(m)->dma_tx(); }, &spi);
 *     brio::SimDma::wire(1, 9);                     // channel 1 interrupts on line 9
 *
 * It is a DMA any driver could stand on, not the model of a real one: a
 * transport's own tests ask of its engines only what the contract says,
 * and the drivers of the real controllers have models of their own. What
 * it keeps of all of them: a request is a LEVEL, served while it stands;
 * one beat at a time on the controller, the highest priority first and the
 * lowest channel between equals; a beat takes SimDmaPace::beat cycles from
 * its request to its access, and `jitter` more at most, which is how a test
 * starves a channel; a block's last beat is told to the peripheral; a
 * transfer error stops its channel and raises its flag.
 *
 * A receive channel can also run in a ring: armed over an array it fills it
 * lap after lap, raises a flag at the half and at the end of each lap, and
 * its count is the producer's position a consumer reads (util/ring.hpp's
 * RingCounter), as on the controllers of a serial receiver.
 *
 * fail(channel, beats) makes the channel's next block die after that many
 * beats; hold(channel, on) suspends one and lets it go. Static and
 * single-threaded, like the rest.
 *
 * SimDmaPlayer<channel, Elem> is the engine that plays one table for ever, for
 * a converter's or a timer's stream.
 */

#pragma once

#include <stddef.h>
#include <stdint.h>

#include <array>
#include <cstring>
#include <map>
#include <span>
#include <utility>

#include "host/sim_bus.hpp"
#include "util/ring.hpp"

namespace brio {

/// The empty engine slot, and the words a driver arms an engine with
/// (stm32g0/dma_engine.hpp has the family's own, one for one).
struct SimNoEngine {
    SimNoEngine() = delete;
    static constexpr bool present = false;
};
enum class SimDmaPriority : uint8_t { low, medium, high, very_high };
enum class SimDmaIrq : uint8_t { complete_and_error, error_only };

struct SimDmaPace {
    uint32_t beat = 4;     ///< cycles from a request seen to the beat's access
    uint32_t jitter = 0;   ///< up to this many more, drawn at each beat
};

namespace sim_detail {

/// One channel of SimDma: its binding, its block, its flags.
struct DmaChannel {
    static constexpr uint32_t whole = ~uint32_t{0};   ///< no failure asked for

    bool on = false;
    bool held = false;
    bool to_peripheral = false;
    bool increment = false;
    bool circular = false;          ///< a block's end begins it again
    uint8_t width = 1;
    uint8_t id = 0;
    uint8_t flags = 0;
    uint8_t armed = 0;
    uint8_t line = 0;
    uint8_t priority = 0;
    volatile void* port = nullptr;
    uint8_t* memory = nullptr;
    uint32_t left = 0;
    uint32_t lap = 0;         ///< a ring's length in elements, 0 for a block
    uint32_t length = 0;
    uint32_t fail_after = whole;
    uint64_t beats = 0;

    bool interrupts() const { return (flags & armed) != 0u; }
};

} // namespace sim_detail

struct SimDma {
    SimDma() = delete;

    static constexpr uint8_t channels = 16;
    static constexpr uint8_t flag_complete = 1u << 1;
    static constexpr uint8_t flag_half = 1u << 2;
    static constexpr uint8_t flag_error = 1u << 3;

    using Level = bool (*)(const void*);

    /// Every channel stopped and unwired, no request known; joins the bus,
    /// so it comes after SimBus::reset().
    static void reset(const SimDmaPace& pace = {}) {
        pace_ = pace;
        channel_ = {};
        requests_.clear();
        taken_.clear();
        due_ = SimBus::never;
        SimBus::attach(controller_);
    }
    static void pace(const SimDmaPace& pace) { pace_ = pace; }

    /// The peripheral behind a request number.
    static void request(uint8_t id, Level level, const void* self) { requests_[id] = {level, self}; }
    /// For a peripheral whose request falls because a beat was made and not
    /// because its data register was reached: told after each beat, with
    /// the `self` of request().
    static void taken(uint8_t id, void (*told)(const void*)) { taken_[id] = told; }
    /// The interrupt line a channel reports on.
    static void wire(uint8_t channel, uint8_t line) {
        channel_[channel].line = line;
        SimBus::wire(line, [](const void* c) { return static_cast<const Channel*>(c)->interrupts(); },
                     &channel_[channel]);
    }
    /// The channel's next block ends in a transfer error after `beats`.
    static void fail(uint8_t channel, uint32_t beats) { channel_[channel].fail_after = beats; }
    /// The channel suspended, its block kept and its requests unanswered; or
    /// let go again.
    static void hold(uint8_t channel, bool on) {
        SimBus::idle();
        channel_[channel].held = on;
    }

    /// Beats moved on a channel since reset().
    static uint64_t beats(uint8_t channel) { return channel_[channel].beats; }
    static bool running(uint8_t channel) { return channel_[channel].on; }
    /// Beats the channel's block has still to move: a real channel's counter.
    static uint16_t left(uint8_t channel) {
        SimBus::idle();
        return static_cast<uint16_t>(channel_[channel].left);
    }
    /// The level the channel was bound at.
    static SimDmaPriority priority(uint8_t channel) { return static_cast<SimDmaPriority>(channel_[channel].priority); }
    /// The request number whose beat is on the bus now, `nobody` outside one:
    /// how a peripheral that must know its request answered tells the
    /// controller's access from the core's.
    static constexpr uint8_t nobody = 0xFF;
    static uint8_t serving() { return serving_; }

private:
    template <uint8_t, typename>
    friend class SimDmaTx;
    template <uint8_t, typename>
    friend class SimDmaRx;
    template <uint8_t, typename>
    friend class SimDmaPlayer;

    using Channel = sim_detail::DmaChannel;
    static constexpr uint32_t whole = Channel::whole;

    /// The controller as a device of the bus: no register, only events.
    struct Controller {
        uint32_t read(uint32_t, uint8_t) { return 0; }
        void write(uint32_t, uint32_t, uint8_t) {}
        uint64_t next() const {
            if (first_ready() == channels) {
                due_ = SimBus::never;
            } else if (due_ == SimBus::never) {
                due_ = SimBus::now() + pace_.beat + SimBus::draw(pace_.jitter);
            }
            return due_;
        }
        void run() {
            due_ = SimBus::never;
            const uint8_t c = first_ready();
            if (c != channels) {
                beat(channel_[c]);
            }
        }
    };

    static uint8_t first_ready() {
        uint8_t best = channels;
        for (uint8_t i = 0; i < channels; ++i) {
            const Channel& c = channel_[i];
            if (c.on && !c.held && c.left != 0u && wanted(c) &&
                (best == channels || c.priority > channel_[best].priority)) {
                best = i;
            }
        }
        return best;
    }
    /// The peripheral is asked with the channel's own word on whether the
    /// beat would be its last.
    static bool wanted(const Channel& c) {
        const auto r = requests_.find(c.id);
        return r != requests_.end() && SimBus::asked(r->second.level, r->second.self, c.left == 1u);
    }
    static void beat(Channel& c) {
        if (c.fail_after != whole) {
            if (c.fail_after == 0u) {
                c.fail_after = whole;
                c.flags |= flag_error;
                c.on = false;
                return;
            }
            --c.fail_after;
        }
        const bool last = c.left == 1u;
        serving_ = c.id;
        if (c.to_peripheral) {
            uint32_t value = 0;
            std::memcpy(&value, c.memory, c.width);
            SimBus::dma_write(c.port, value, c.width, last);
        } else {
            const uint32_t value = SimBus::dma_read(c.port, c.width, last);
            std::memcpy(c.memory, &value, c.width);
        }
        serving_ = nobody;
        if (c.increment) {
            c.memory += c.width;
        }
        --c.left;
        ++c.beats;
        if (const auto t = taken_.find(c.id); t != taken_.end()) {
            t->second(requests_[c.id].self);
        }
        if (last) {
            c.flags |= flag_complete;
            if (c.circular) {
                c.left = c.length;
                c.memory -= static_cast<size_t>(c.length) * c.width;
            }
        }
        if (c.lap != 0u) {
            if (c.left == c.lap / 2u) {
                c.flags |= flag_half;
            }
            if (last) {
                c.memory -= static_cast<size_t>(c.lap) * c.width;
                c.left = c.lap;
            }
        }
    }

    // ---- the engines' side ---------------------------------------------------

    static void bind(uint8_t n, volatile void* port, uint8_t id, bool to_peripheral, SimDmaPriority priority,
                     SimDmaIrq irq) {
        Channel& c = channel_[n];
        SimBus::idle();
        c.on = false;
        c.flags = 0;
        c.lap = 0;
        c.circular = false;
        c.port = port;
        c.id = id;
        c.to_peripheral = to_peripheral;
        c.priority = static_cast<uint8_t>(priority);
        c.armed = irq == SimDmaIrq::error_only ? flag_error : flag_complete | flag_error;
        SimBus::enable(c.line);
    }
    static bool run_ok(const void* memory, size_t length, uint8_t width) {
        return memory != nullptr && length != 0u && length <= 0xFFFFu &&
               reinterpret_cast<uintptr_t>(memory) % width == 0u;
    }
    static void start(uint8_t n, const void* memory, size_t length, uint8_t width, bool increment) {
        Channel& c = channel_[n];
        SimBus::idle();
        c.on = false;
        c.flags = 0;
        c.memory = static_cast<uint8_t*>(const_cast<void*>(memory));
        c.left = c.length = static_cast<uint32_t>(length);
        c.width = width;
        c.increment = increment;
        c.on = true;
    }
    static void start_ring(uint8_t n, void* storage, uint32_t length, uint8_t width) {
        channel_[n].lap = length;
        channel_[n].armed = flag_half | flag_complete | flag_error;
        start(n, storage, length, width, true);
    }
    /// The count stays where the channel left it, as the registers a ring's
    /// position is read from do (the STM32H562's CxDAR after a channel's reset,
    /// measured): a stopped engine still shows one.
    static void stop(uint8_t n) {
        SimBus::idle();
        channel_[n].on = false;
        channel_[n].flags = 0;
    }
    static uint8_t service(uint8_t n) {
        SimBus::idle();
        Channel& c = channel_[n];
        const uint8_t f = c.flags & c.armed;
        c.flags = static_cast<uint8_t>(c.flags & ~f);
        return f;
    }

    static inline SimDmaPace pace_{};
    static inline std::array<Channel, channels> channel_{};
    static inline std::map<uint8_t, sim_detail::Source> requests_{};
    static inline std::map<uint8_t, void (*)(const void*)> taken_{};
    static inline uint64_t due_ = SimBus::never;
    static inline uint8_t serving_ = nobody;
    static inline Controller controller_{};
};

/// The transmit engine: memory into a peripheral's data register.
template <uint8_t n, typename Elem = uint8_t>
class SimDmaTx {
public:
    SimDmaTx() = delete;

    static constexpr bool present = true;
    static constexpr uint8_t controller = 1;
    static constexpr uint8_t channel = n;
    using element = Elem;
    static constexpr uint8_t flag_complete = SimDma::flag_complete;
    static constexpr uint8_t flag_half = SimDma::flag_half;
    static constexpr uint8_t flag_error = SimDma::flag_error;

    static void arm(volatile void* data, uint8_t request, SimDmaPriority priority = SimDmaPriority::high,
                    SimDmaIrq irq = SimDmaIrq::complete_and_error) {
        SimDma::bind(n, data, request, true, priority, irq);
        busy_ = false;
        length_ = 0;
    }
    static bool start(std::span<const uint8_t> run) { return begin(run.data(), run.size(), true); }
    static bool start(std::span<const uint16_t> run) { return begin(run.data(), run.size(), true); }
    static bool start(std::span<const uint32_t> run) { return begin(run.data(), run.size(), true); }
    static bool start_fixed(const uint8_t* cell, uint16_t length) { return begin(cell, length, false); }
    static bool start_fixed(const uint16_t* cell, uint16_t length) { return begin(cell, length, false); }
    static bool start_fixed(const uint32_t* cell, uint16_t length) { return begin(cell, length, false); }

    static uint8_t service() { return SimDma::service(n); }
    static uint16_t complete() {
        if (!busy_) {
            return 0;
        }
        busy_ = false;
        return length_;
    }
    static bool busy() { return busy_; }
    /// The channel taken by a caller that has yet to find what to send, and
    /// given back when there was nothing; launch() starts the claimed one.
    static bool claim() { return !std::exchange(busy_, true); }
    static void unclaim() {
        busy_ = false;
        length_ = 0;
    }
    static bool launch(std::span<const uint8_t> run) { return go(run.data(), run.size(), true); }
    static bool abandon() {
        if (!busy_) {
            return false;
        }
        ++faults_;
        stop();
        return true;
    }
    static void stop() {
        SimDma::stop(n);
        busy_ = false;
    }
    static uint32_t faults() { return faults_; }
    static void clear_faults() { faults_ = 0; }

private:
    template <typename T>
    static bool begin(const T* memory, size_t length, bool increment) {
        static_assert(sizeof(T) <= sizeof(Elem), "a beat wider than the engine's element");
        return !busy_ && go(memory, length, increment);
    }
    template <typename T>
    static bool go(const T* memory, size_t length, bool increment) {
        if (!SimDma::run_ok(memory, length, sizeof(T))) {
            return false;
        }
        busy_ = true;
        length_ = static_cast<uint16_t>(length);
        SimDma::start(n, memory, length, sizeof(T), increment);
        return true;
    }

    static inline bool busy_ = false;
    static inline uint16_t length_ = 0;
    static inline uint32_t faults_ = 0;
};

/// The receive engine: a peripheral's data register into memory.
template <uint8_t n, typename Elem = uint8_t>
class SimDmaRx {
public:
    SimDmaRx() = delete;

    static constexpr bool present = true;
    static constexpr uint8_t controller = 1;
    static constexpr uint8_t channel = n;
    using element = Elem;
    static constexpr uint8_t flag_complete = SimDma::flag_complete;
    static constexpr uint8_t flag_half = SimDma::flag_half;
    static constexpr uint8_t flag_error = SimDma::flag_error;

    static void arm(volatile void* data, uint8_t request, SimDmaPriority priority = SimDmaPriority::very_high,
                    SimDmaIrq irq = SimDmaIrq::complete_and_error) {
        SimDma::bind(n, data, request, false, priority, irq);
        length_ = 0;
    }
    /// The ring: every start() runs over `storage` from its first element.
    template <size_t size>
    static void arm(volatile void* data, uint8_t request, Elem (&storage)[size],
                    SimDmaPriority priority = SimDmaPriority::very_high) {
        SimDma::bind(n, data, request, false, priority, SimDmaIrq::complete_and_error);
        ring_ = storage;
        length_ = static_cast<uint16_t>(size);
        laps_ = 0;
    }
    static bool start() {
        if (ring_ == nullptr) {
            return false;
        }
        laps_ = 0;
        SimDma::start_ring(n, ring_, length_, sizeof(Elem));
        return true;
    }
    static bool idle() {
        SimBus::idle();
        return !SimDma::running(n);
    }
    /// The ring's position, for util/ring.hpp's HardwareRing.
    static uint32_t remaining() {
        SimBus::idle();
        return SimDma::channel_[n].left;
    }
    static uint32_t laps() { return laps_; }
    static void count_marks(uint8_t f) {
        laps_ += ring_laps_of_marks((f & flag_half) != 0u, (f & flag_complete) != 0u);
    }
    static bool start(std::span<uint8_t> run) { return begin(run.data(), run.size(), true); }
    static bool start(std::span<uint16_t> run) { return begin(run.data(), run.size(), true); }
    static bool start(std::span<uint32_t> run) { return begin(run.data(), run.size(), true); }
    static bool start_discard(uint8_t* cell, uint16_t length) { return begin(cell, length, false); }
    static bool start_discard(uint16_t* cell, uint16_t length) { return begin(cell, length, false); }
    static bool start_discard(uint32_t* cell, uint16_t length) { return begin(cell, length, false); }

    static uint8_t service() { return SimDma::service(n); }
    static uint16_t complete() { return length_; }
    static bool abandon() {
        ++faults_;
        stop();
        return true;
    }
    static void stop() { SimDma::stop(n); }
    static uint32_t faults() { return faults_; }
    static void clear_faults() { faults_ = 0; }

private:
    template <typename T>
    static bool begin(T* memory, size_t length, bool increment) {
        static_assert(sizeof(T) <= sizeof(Elem), "a beat wider than the engine's element");
        if (!SimDma::run_ok(memory, length, sizeof(T))) {
            return false;
        }
        length_ = static_cast<uint16_t>(length);
        SimDma::start(n, memory, length, sizeof(T), increment);
        return true;
    }

    static inline uint16_t length_ = 0;
    static inline uint32_t faults_ = 0;
    static inline Elem* ring_ = nullptr;
    static inline uint32_t laps_ = 0;
};

/// The loop engine: one table into a peripheral, again and again until
/// stop(), with the core out of the path. service() and complete() only count
/// the laps.
template <uint8_t n, typename Elem = uint8_t>
class SimDmaPlayer {
public:
    SimDmaPlayer() = delete;

    static constexpr bool present = true;
    static constexpr uint8_t controller = 1;
    static constexpr uint8_t channel = n;
    using element = Elem;
    static constexpr uint8_t flag_complete = SimDma::flag_complete;
    static constexpr uint8_t flag_half = SimDma::flag_half;
    static constexpr uint8_t flag_error = SimDma::flag_error;

    static void arm(volatile void* data, uint8_t request, SimDmaPriority priority = SimDmaPriority::high,
                    SimDmaIrq irq = SimDmaIrq::complete_and_error) {
        SimDma::bind(n, data, request, true, priority, irq);
        laps_ = 0;
    }
    static bool start(const volatile Elem* table, uint16_t length) {
        const void* const memory = const_cast<const Elem*>(table);
        if (!SimDma::run_ok(memory, length, sizeof(Elem))) {
            return false;
        }
        laps_ = 0;
        SimDma::channel_[n].circular = true;
        SimDma::start(n, memory, length, sizeof(Elem), true);
        return true;
    }
    static uint8_t service() { return SimDma::service(n); }
    static uint32_t complete() {
        laps_ = laps_ + 1u;
        return laps_;
    }
    static uint32_t laps() { return laps_; }
    static bool running() { return SimDma::running(n); }
    static void stop() { SimDma::stop(n); }

private:
    static inline volatile uint32_t laps_ = 0;
};

} // namespace brio
