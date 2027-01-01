/*
 * sim_wch_i2c_v1.hpp
 *
 * The I2C of WCH's CH32 made of RAM: the chip tables that put the driver of
 * brio/wch/i2c_v1.hpp on a PC. The machine itself, a controller and a target
 * clocking real bytes over the simulated pads, is brio/host/sim_i2c_v1.hpp,
 * the same registers and the same sequences; this file says what a CH32 does
 * otherwise, each against its manual or a measurement:
 *
 *  - the registers a part has (brio/wch/regs/i2c_v1.hpp): no rise time and no
 *    SMBus on the CH32V00x, no rise time and ENARP alone on the CH32X035. A
 *    reserved bit written is a breach. With no rise-time register the high
 *    phase of SCL is counted from the sight of its edge, which is the model's
 *    choice: the manuals say nothing;
 *  - the window of FREQ (15.10.2 of the CH32V00x's manual, 19.12.2 of the
 *    CH32V203's), a breach at a START outside it;
 *  - BTF falls by an access of DATAR only behind a read of STAR1 that saw it,
 *    so a DMA channel's store leaves it standing (measured on the CH32V00x,
 *    the CH32V203 and the CH32X035);
 *  - BTF does not rise behind a repeated START asked for (measured on the
 *    CH32V203 and the CH32V303);
 *  - a START and a STOP with no clock between them raise STOPF in a block
 *    nobody addressed (measured on each of the three families);
 *  - PE cleared is seen however short (the driver's flush() measured on the
 *    CH32V203 and the CH32X035);
 *  - one column of the AFIO reaches an instance's lines at a time, and the
 *    pad verbs of a port without open drain (the CH32X035) are an input and a
 *    push-pull output.
 *
 *     using Chip = brio::SimWchI2cChip<brio::SimWchI2cPart::v303>;
 *     using Host = brio::WchI2cV1Host<Chip, 1, Chip::pads(1, 0)>;
 *     Chip::reset({.access = 6});
 *
 * WHAT A TEST MAY SET, besides the machine's own switches (model<n>().choices):
 *
 *   absent        the lot has no block: its registers read zero;
 *   column_held   the probe or the USB has the pads of the second column;
 *   starved       no channel of the DMA is served, as behind one that never
 *                 stops.
 */

#pragma once

#include <stddef.h>
#include <stdint.h>

#include <array>

#include "host/sim_bus.hpp"
#include "host/sim_chip.hpp"
#include "host/sim_dma_wch.hpp"
#include "host/sim_i2c_v1.hpp"
#include "host/sim_pads.hpp"
#include "wch/i2c_v1.hpp"
#include "wch/regs/i2c_v1.hpp"

namespace brio {

/// The three forms of the block: the CH32V003's and CH32V006's, the
/// CH32X035's, the CH32V203's and CH32V303's.
enum class SimWchI2cPart : uint8_t { v00x, x035, v303 };

/// One column of an instance's pads.
struct SimWchI2cPins {
    SimPinSel scl{};
    SimPinSel sda{};
    uint8_t remap = 0;
};

/// The registers of a chip that has no such block.
class SimNoI2c {
public:
    WchI2cV1Regs::Block<SimWord> block{};
    uint32_t read(uint32_t, uint8_t) { return 0; }
    void write(uint32_t, uint32_t, uint8_t) {}
    uint64_t next() const { return SimBus::never; }
    void run() {}
};

template <SimWchI2cPart part>
struct SimWchI2cChip : SimWchDmaChip<part == SimWchI2cPart::v303> {
    static constexpr bool large = part == SimWchI2cPart::v303;
    using Dma = SimWchDmaChip<large>;
    using I2cPins = SimWchI2cPins;
    using Regs = WchI2cV1Regs;

    static constexpr uint8_t instances = large ? 2 : 1;
    static constexpr uint8_t columns = 2;
    /// Cycles of the core in one of the instance's clock.
    static constexpr uint32_t divider = large ? 2 : 1;

    static inline bool absent = false;
    static inline bool column_held = false;
    static inline bool starved = false;

    template <uint8_t n>
    static SimI2cV1& model() {
        static_assert(n >= 1u && n <= instances);
        return models_[n - 1u];
    }

    /// The pads of instance `n`: two columns of the first, one of the second.
    static constexpr I2cPins pads(uint8_t n, uint8_t column) {
        if (n == 2u) {
            return {.scl = {'B', 10}, .sda = {'B', 11}, .remap = 0};
        }
        return column == 0u ? I2cPins{.scl = {'B', 6}, .sda = {'B', 7}, .remap = 0}
                            : I2cPins{.scl = {'C', 8}, .sda = {'D', 9}, .remap = 1};
    }

    // ---- WchI2cV1Chip ----------------------------------------------------------

    template <uint8_t n>
    static constexpr bool present() {
        return n >= 1u && n <= instances;
    }
    template <uint8_t n>
    static Regs::Block<SimWord>& regs() {
        if constexpr (may_be_absent) {
            if (absent) {
                return none_.block;
            }
        }
        return blocks_[n - 1u];
    }
    template <uint8_t n>
    static constexpr uint8_t event_irq() {
        return static_cast<uint8_t>(58u + 2u * n);
    }
    template <uint8_t n>
    static constexpr uint8_t error_irq() {
        return static_cast<uint8_t>(59u + 2u * n);
    }
    template <uint8_t n>
    static void bus_clock(bool on) {
        SimBus::idle();
        model<n>().bus_clock(on);
    }
    template <uint8_t n>
    static bool bus_clock() {
        SimBus::idle();
        return model<n>().bus_clock();
    }
    template <uint8_t n>
    static void reset() {
        SimBus::idle();
        model<n>().reset();
    }
    template <uint8_t n>
    static constexpr uint32_t bus_hz_at(uint32_t hz) {
        return hz / divider;
    }

    template <uint8_t n>
    static bool route(uint8_t column) {
        if (column >= (n == 1u ? columns : 1u)) {
            return false;
        }
        SimBus::idle();
        column_[n - 1u] = column;
        return true;
    }
    template <uint8_t n>
    static constexpr bool pins_valid(const I2cPins& p) {
        if (p.remap >= (n == 1u ? columns : 1u)) {
            return false;
        }
        const I2cPins at = pads(n, p.remap);
        return p.scl.port == at.scl.port && p.scl.pin == at.scl.pin && p.sda.port == at.sda.port && p.sda.pin == at.sda.pin;
    }
    template <I2cPins pins>
    static bool column_free() {
        return !(column_held && pins.remap != 0u);
    }

    /// A pad is the instance's by its column: one configured as a function
    /// while another column is chosen speaks to nobody.
    template <SimPinSel sel>
    static void drive() {
        const bool second = sel.port == 'C' || sel.port == 'D';
        const bool of_two = large && sel.pin >= 10u;
        const bool reached = of_two || (column_[0] == 1u) == second;
        SimBus::idle();
        SimPads::configure(sel.name(), SimPadMode::function, SimPull::none, true, reached ? lines : nobody);
    }
    template <SimPinSel sel>
    static void let_go() {
        if constexpr (part == SimWchI2cPart::x035) {
            SimPin<sel>::input();
        } else {
            SimPin<sel>::output(true, {.open_drain = true});
        }
    }
    template <SimPinSel sel>
    static void pull_low() {
        if constexpr (part == SimWchI2cPart::x035) {
            SimPin<sel>::output(false);
        } else {
            SimPin<sel>::clear();
        }
    }

    static constexpr WchI2cV1Limits limits{
        .min_hz = part == SimWchI2cPart::v00x ? 8'000'000u : 4'000'000u,
        .max_hz = part == SimWchI2cPart::v00x ? 48'000'000u : 60'000'000u,
        .rise_time = large,
    };
    static constexpr bool has_smbus = large;
    static constexpr bool has_arp = part != SimWchI2cPart::v00x;
    static constexpr bool may_be_absent = part == SimWchI2cPart::x035;
    static constexpr bool refuses_rate = large;

    /// The core's cycle counter, which starts again from zero at `counter_top`.
    static uint32_t cycles() {
        SimBus::idle();
        return counter_stands ? 0u : static_cast<uint32_t>(SimBus::now() % counter_top);
    }
    static inline uint32_t counter_top = 48'000;
    static inline bool counter_stands = false;

    /// The channel is the request.
    template <uint8_t n>
    static constexpr uint8_t dma_tx_channel() {
        return n == 1u ? 6 : 4;
    }
    template <uint8_t n>
    static constexpr uint8_t dma_rx_channel() {
        return static_cast<uint8_t>(dma_tx_channel<n>() + 1u);
    }
    template <uint8_t n, typename Engine, bool transmit>
    static constexpr bool engine_carries() {
        if constexpr (Engine::present) {
            return Engine::controller == 1u && Engine::channel == (transmit ? dma_tx_channel<n>() : dma_rx_channel<n>()) &&
                   sizeof(typename Engine::element) == 1u;
        } else {
            return true;
        }
    }
    template <typename Tx, typename Rx>
    static constexpr bool engines_distinct() {
        if constexpr (Tx::present && Rx::present) {
            return Tx::controller != Rx::controller || Tx::channel != Rx::channel;
        } else {
            return true;
        }
    }
    template <typename Engine>
    static void arm_engine(volatile void* data, uint8_t, typename Dma::DmaPriority level, SimDmaIrq irq) {
        (void)Engine::template arm<void>(
            data, irq == SimDmaIrq::error_only ? Engine::flag_error : Engine::flag_complete | Engine::flag_error, level);
    }

    // ---- the machine -------------------------------------------------------------

    static void reset(const SimPace& pace = {}, const SimDmaPace& dma = {}) {
        Dma::reset(pace, dma);
        absent = column_held = starved = counter_stands = false;
        counter_top = 48'000;
        column_ = {};
        SimBus::attach(none_, &none_.block, sizeof none_.block);
        join<1>();
        if constexpr (large) {
            join<2>();
        }
    }

private:
    static constexpr uint8_t lines = 1;    ///< the pads' function that is the instance's
    static constexpr uint8_t nobody = 2;   ///< and the one of a pad whose column is not chosen

    template <uint8_t n>
    static void join() {
        SimI2cV1& m = model<n>();
        for (uint8_t c = 0; c < (n == 1u ? columns : 1u); ++c) {
            const I2cPins p = pads(n, c);
            SimPads::route(p.scl.name(), lines, m.scl);
            SimPads::route(p.sda.name(), lines, m.sda);
            SimPads::route(p.scl.name(), nobody, unheard_[0]);
            SimPads::route(p.sda.name(), nobody, unheard_[1]);
        }
        m.power_on(divider, false);
        SimBus::attach(m, &blocks_[n - 1u], sizeof blocks_[n - 1u]);
        SimBus::wire(event_irq<n>(), [](const void* self) { return static_cast<const SimI2cV1*>(self)->events(); }, &m);
        SimBus::wire(error_irq<n>(), [](const void* self) { return static_cast<const SimI2cV1*>(self)->errors(); }, &m);
        Dma::wire(dma_tx_channel<n>(), [](const void* self) { return !starved && static_cast<const SimI2cV1*>(self)->dma_tx(); },
                  &m);
        Dma::wire(dma_rx_channel<n>(), [](const void* self) { return !starved && static_cast<const SimI2cV1*>(self)->dma_rx(); },
                  &m, [](void* self) {
                      static_cast<SimI2cV1*>(self)->dma_took(
                          static_cast<uint16_t>(Dma::template model<1>().left(dma_rx_channel<n>()) - 1u));
                  });
    }

    static constexpr SimI2cV1::Kind kind{
        .map = large ? &Regs::block : part == SimWchI2cPart::x035 ? &Regs::arp_block : &Regs::small_block,
        .min_mhz = limits.min_hz / 1'000'000u,
        .max_mhz = limits.max_hz / 1'000'000u,
        .wants_bit14 = false,
        .btf_by_sequence = true,
        .start_quiets_btf = true,
        .pe_at_once = true,
        .tells_bare_stop = true,
    };
    static inline std::array<SimI2cV1, 2> models_{{{"I2C1", 5, kind}, {"I2C2", 13, kind}}};
    static inline std::array<Regs::Block<SimWord>, 2> blocks_{};
    static inline SimNoI2c none_{};
    static inline std::array<SimSignal, 2> unheard_{};
    static inline std::array<uint8_t, 2> column_{};
};

static_assert(WchI2cV1Chip<SimWchI2cChip<SimWchI2cPart::v00x>> && WchI2cV1Chip<SimWchI2cChip<SimWchI2cPart::x035>> &&
              WchI2cV1Chip<SimWchI2cChip<SimWchI2cPart::v303>>);

} // namespace brio
