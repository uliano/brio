/*
 * sim_chip.hpp
 *
 * SimChip: what the drivers of brio/st/ ask of a chip (StChip,
 * brio/st/chip.hpp), answered by a chip made of RAM. It is the first layer
 * of a chip's table, the same for every peripheral, as
 * brio/stm32g0/chip.hpp is for the STM32G0; the second layer, a block's
 * instances, comes with the model of the block
 * (brio/host/sim_spi_v3.hpp's SimSpi).
 *
 *     using Clock = brio::SimClock<64'000'000>;
 *     brio::SimChip::reset({.access = 2, .jitter = 3});      // time zero: bus, pads, DMA
 *     using Led = brio::SimChip::Pad<brio::SimPinSel{'A', 5}>;
 *     Led::output(true);
 *
 * Its register word is SimWord, its interrupt controller SimBus's, its pads
 * SimPads', its DMA SimDma's, so every access a driver makes takes time on
 * the simulated bus and lets the models and the interrupts run. Core and
 * peripherals run on one clock, as they do on the parts whose bus
 * prescalers brio leaves at one.
 */

#pragma once

#include <stdint.h>

#include "host/platform.hpp"
#include "host/sim_bus.hpp"
#include "host/sim_dma.hpp"
#include "host/sim_pads.hpp"
#include "st/chip.hpp"

namespace brio {

/// A clock that does not move. Only its figure is used: how many cycles a
/// wait in microseconds is.
template <uint32_t rate>
struct SimClock {
    static constexpr bool is_static = true;
    static constexpr uint32_t hz = rate;
};

// ---- the pads' words, spelled as an STM32 family spells them ------------------

enum class SimPinFunction : uint8_t { af0, af1, af2, af3, af4, af5, af6, af7 };
enum class SimPinSpeed : uint8_t { low, medium, high, very_high };

struct SimPinConfig {
    SimPull pull = SimPull::none;
    bool open_drain = false;
    SimPinSpeed speed = SimPinSpeed::low;
};

struct SimPinSel {
    char port = 0;
    uint8_t pin = 0;
    SimPinFunction function = SimPinFunction::af0;

    constexpr bool valid() const { return SimPadName{port, pin}.valid(); }
    constexpr SimPadName name() const { return {port, pin}; }
};

/// An output carried by value: a chip select in a request. Default-made it
/// is no pad, and set() and clear() do nothing.
struct SimPinRef {
    SimPadName pad{};

    void set() const { put(true); }
    void clear() const { put(false); }
    constexpr bool valid() const { return pad.valid(); }

private:
    void put(bool level) const {
        if (pad.valid()) {
            SimBus::idle();
            SimPads::output_level(pad, level);
        }
    }
};

/// One pad as a type. Every verb costs one register access, whatever it
/// costs on a chip.
template <SimPinSel sel>
struct SimPin {
    SimPin() = delete;

    static constexpr SimPadName name = sel.name();
    static constexpr char port_letter = sel.port;
    static constexpr uint8_t pin_number = sel.pin;

    static constexpr SimPinRef ref() { return {name}; }

    static void set() { ref().set(); }
    static void clear() { ref().clear(); }
    static bool read() {
        SimBus::idle();
        return SimPads::level(name);
    }
    static bool read_out() { return SimPads::output_level(name); }

    static void output(bool level = false, const SimPinConfig& cfg = {}) {
        SimBus::idle();
        SimPads::output_level(name, level);
        SimPads::configure(name, SimPadMode::output, cfg.pull, cfg.open_drain, 0);
    }
    static void input(SimPull pull = SimPull::none) {
        SimBus::idle();
        SimPads::configure(name, SimPadMode::input, pull, false, 0);
    }
    static void function(SimPinFunction fn, const SimPinConfig& cfg = {}) {
        SimBus::idle();
        SimPads::configure(name, SimPadMode::function, cfg.pull, cfg.open_drain, static_cast<uint8_t>(fn));
        speed = cfg.speed;
    }
    static void analog() {
        SimBus::idle();
        SimPads::configure(name, SimPadMode::analog, SimPull::none, false, 0);
    }
    static void release() { analog(); }

    /// The slew class the pad was last given: no wire here has a slew, so a
    /// test reads the choice.
    static inline SimPinSpeed speed = SimPinSpeed::low;
};

// ---- the chip -------------------------------------------------------------------

struct SimChip {
    SimChip() = delete;

    using Chip = SimChip;
    using Word = SimWord;
    using Platform = HostPlatform;
    using Guard = SimGuard;
    using Irq = uint8_t;
    using Interrupts = SimBus;

    using PinSel = SimPinSel;
    using PinSpeed = SimPinSpeed;
    using PinRef = SimPinRef;
    template <SimPinSel sel>
    using Pad = SimPin<sel>;

    using NoEngine = SimNoEngine;
    using DmaPriority = SimDmaPriority;
    using DmaIrq = SimDmaIrq;
    template <typename Engine, typename Owner>
    static consteval bool engine_claimed() {
        if constexpr (Engine::present) {
            return dma_claim<DmaSlotId<Engine::controller, Engine::channel>, Owner>;
        } else {
            return true;
        }
    }
    static bool beat_aligned(const volatile void* at, uint8_t bytes) {
        return reinterpret_cast<uintptr_t>(at) % bytes == 0u;
    }

    /// The levels and the interrupts by meaning (host/sim_dma.hpp).
    static constexpr DmaPriority dma_level_loses = DmaPriority::very_high;
    static constexpr DmaPriority dma_level_waits = DmaPriority::high;
    static constexpr DmaPriority dma_level_copy = DmaPriority::low;
    static constexpr DmaIrq dma_irq_end = DmaIrq::complete_and_error;
    static constexpr DmaIrq dma_irq_error = DmaIrq::error_only;
    template <typename Engine>
    static void arm_engine(volatile void* data, uint8_t request, DmaPriority level, DmaIrq irq) {
        Engine::arm(data, request, level, irq);
    }

    /// The busy wait of a clock whose core never stops: it lets the time
    /// pass on the bus. `refuse_waits` makes it the wait of a clock that
    /// cannot serve one.
    template <typename Clock>
    static bool delay(uint32_t us, bool serve) {
        if (refuse_waits) {
            return false;
        }
        if (serve) {
            SimBus::advance(static_cast<uint64_t>(us) * delay_rate(Clock::hz).cycles_per_us);
        }
        return true;
    }
    template <typename Clock>
    static constexpr DelayBound delay_bound = &delay<Clock>;
    static inline bool refuse_waits = false;

    /// A turn of a polling loop is an access here, and the fastest pace a
    /// test may set is one cycle an access: the bound a driver derives from
    /// this is never too short, whatever the pace.
    static constexpr uint32_t poll_turn_cycles = 1;

    template <typename T>
    static void hold(T*&) {}

    /// The whole machine at time zero.
    static void reset(const SimPace& pace = {}, const SimDmaPace& dma = {}) {
        HostPlatform::reset();
        SimBus::reset(pace);
        SimPads::reset();
        SimDma::reset(dma);
        refuse_waits = false;
    }
};

static_assert(StChip<SimChip>);

} // namespace brio
