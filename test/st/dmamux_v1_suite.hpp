/*
 * dmamux_v1_suite.hpp
 *
 * The test suite of ST's DMA request multiplexer, version 1
 * (brio/st/dmamux_v1.hpp): one set of letters for every chip that carries the
 * block, and for its model on a PC. It judges the driver against the block's
 * description, the manual's (RM0444 chapter 11; RM0440 chapter 13, the same
 * text) and the registers' (brio/st/regs/dmamux_v1.hpp).
 *
 * NO WIRE. The block has no output but the requests it hands to the DMA
 * controllers, so it is judged by what they move, counted: one channel of the
 * first controller feeds the desk's PORT (the requester of
 * test/st/bdma_v1_suite.hpp, a transmitter alone here for the most part), its
 * multiplexer channel counts two requests and sends an event, and that event
 * is the edge every generator and every synchronized channel waits for
 * (11.4.4, "channel event generation"). The edges are then exactly as many as
 * the suite asks for, two frames apart.
 *
 * An event is a pulse, up and down again, so it cannot tell a rising edge from
 * a falling one. A desk that can hold a level on a trigger input gives it, and
 * the letter that needs one skips itself elsewhere.
 *
 * AN EVENT IS A PULSE OF ONE CYCLE, and 11.4.4 says that a synchronized channel
 * sees an edge only if the level after it lasts more than two; 11.4.5 says the
 * same of a generator, which was measured to take an event's rising edge all
 * the same. So where the desk has a level, the edges a synchronized channel
 * waits for are the level's, and letter `e` alone asks an event to synchronize
 * a channel, or a generator to take its falling edge. Where it has none they
 * are the event's in `d`, `e` and `f`: if those letters alone fail on a chip,
 * that is the first suspect.
 *
 * THE DESK is bdma_v1_suite.hpp's, and
 *
 *     using Chip = ...;                              // BdmaV1Chip and DmamuxV1Chip
 *     template <uint8_t n, uint8_t ch>
 *     static constexpr uint8_t mux_channel = ...;    // the multiplexer's channel of a DMA channel
 *     static constexpr Chip::Irq overrun_line = ...; // where an overrun interrupts
 *     struct Level {                                 // or DmamuxNoLevel
 *         static constexpr bool present = true;
 *         static constexpr uint8_t input = ...;      // the trigger input it drives
 *         static bool open();                        // the level low
 *         static void set(bool high);
 *         static void close();
 *     };
 *
 * The program binds Suite::overrun_isr() to that line, calls Suite::letters()
 * once and drives the bench's menu. No DMA channel interrupts here.
 */

#pragma once

#include <stddef.h>
#include <stdint.h>

#include <array>
#include <atomic>
#include <utility>

#include "st/bdma_v1.hpp"
#include "st/dmamux_v1.hpp"
#include "util/dma_owner.hpp"
#include "util/print.hpp"

#include "suite_tools.hpp"

namespace brio {

struct DmamuxNoLevel {
    static constexpr bool present = false;
};

/// Who the channel under test belongs to, whatever the desk.
struct DmamuxSuiteTag {};

template <typename Desk>
class DmamuxV1Suite : SuiteTools<Desk> {
    using Tools = SuiteTools<Desk>;
    using Tools::pause;
    using Tools::say;
    using Tools::us;

    using C = typename Desk::Chip;
    using Port = typename Desk::Port;
    using Level = typename Desk::Level;
    using Regs = DmamuxV1Regs;
    using Ccr = Regs::Ccr;
    using Rgcr = Regs::Rgcr;
    using Mux = DmamuxV1<C>;
    template <uint8_t x>
    using Generator = DmamuxV1Generator<C, x>;
    using Priority = typename C::DmaPriority;
    using Transfer = BdmaV1Transfer<Priority>;
    template <uint8_t ch>
    using Channel = BdmaV1Channel<C, 1, ch>;
    template <uint8_t ch>
    static constexpr uint8_t mux_of = Desk::template mux_channel<1, ch>;

    static_assert(dma_claim<DmaSlotId<1, 5>, DmamuxSuiteTag>);

    /// The channel that paces, and the event its multiplexer channel sends.
    static constexpr uint8_t pacer = 2;
    static constexpr uint8_t tick = dmamux_trigger_event(mux_of<pacer>);
    /// The channel under test, but where a letter takes them all.
    using Under = Channel<5>;
    static constexpr uint8_t under = mux_of<5>;

public:
    DmamuxV1Suite() = delete;

    static void letters() {
        auto& b = Desk::bench;
        b.letter('a', "the registers against their description, and what is refused", registers);
        b.letter('b', "every channel of every controller gets the request it is routed", routes);
        b.letter('c', "the four generators: batches of 1 to 32 at each edge", batches);
        b.letter('d', "a synchronized channel: held until its edge, then counted", synchronized);
        b.letter('e', "the events of channels 0 to 3, and one channel pacing another", events);
        b.letter('f', "the overruns, their flags and their interrupt", overruns);
        b.letter('g', "the edges, on a level held still", edges);
    }

    /// The vector of the overruns.
    static void overrun_isr() {
        const uint32_t channels = Mux::overruns();
        const uint8_t triggers = static_cast<uint8_t>((Generator<0>::overrun() ? 1u : 0u) | (Generator<1>::overrun() ? 2u : 0u) |
                                                      (Generator<2>::overrun() ? 4u : 0u) | (Generator<3>::overrun() ? 8u : 0u));
        if (channels == 0u && triggers == 0u) {
            return;
        }
        entries_ = entries_ + 1u;
        channel_overruns_ = channel_overruns_ | channels;
        trigger_overruns_ = trigger_overruns_ | triggers;
        Mux::clear_overrun(channels);
        generators([&]<uint8_t x> {
            if ((triggers & (1u << x)) != 0u) {
                Generator<x>::clear_overrun();
            }
        });
    }

private:
    // =============================================================================
    // The instruments
    // =============================================================================

    static inline volatile uint32_t entries_ = 0;
    static inline volatile uint32_t channel_overruns_ = 0;
    static inline volatile uint32_t trigger_overruns_ = 0;

    template <typename Cond>
    static bool wait(Cond cond) {
        const bool came = Tools::wait(cond, us(40'000));
        std::atomic_signal_fence(std::memory_order_seq_cst);
        return came;
    }
    template <typename F>
    static void generators(F f) {
        [&]<uint8_t... x>(std::integer_sequence<uint8_t, x...>) {
            (f.template operator()<x>(), ...);
        }(std::make_integer_sequence<uint8_t, Regs::generators>{});
    }
    template <uint8_t n, typename F>
    static void channels_of(F& f) {
        if constexpr (C::template dma_channels<n>() != 0u) {
            [&]<uint8_t... i>(std::integer_sequence<uint8_t, i...>) {
                (f.template operator()<n, static_cast<uint8_t>(i + 1u)>(), ...);
            }(std::make_integer_sequence<uint8_t, C::template dma_channels<n>()>{});
        }
    }
    /// f<n, ch>() for each DMA channel of the part.
    template <typename F>
    static void channels(F f) {
        channels_of<1>(f);
        channels_of<2>(f);
    }
    template <uint8_t n>
    static void controller_up() {
        if constexpr (C::template dma_channels<n>() != 0u) {
            BdmaV1<C, n>::bus_clock(true);
            BdmaV1<C, n>::reset();
        }
    }

    /// Everything back, by the driver's own verbs: whether a controller's
    /// reset takes the multiplexer with it is the chip's.
    static void quiet() {
        Port::close();
        controller_up<1>();
        controller_up<2>();
        for (uint8_t x = 0; x < Mux::channels; ++x) {
            (void)Mux::release(x);
        }
        generators([]<uint8_t x> {
            Generator<x>::release();
            Generator<x>::clear_overrun();
        });
        Mux::clear_overrun(Mux::overruns());
        C::Interrupts::disable(Desk::overrun_line);
        Desk::clear_pending(Desk::overrun_line);
        entries_ = 0;
        channel_overruns_ = 0;
        trigger_overruns_ = 0;
        target_.fill(0);
    }

    // ---- the edges ---------------------------------------------------------------

    /// Four times the Port's shortest: two frames hold a batch of 32.
    static constexpr uint32_t bit = 4u * Port::shortest_bit;
    /// The events ready: every two requests of the Port's transmitter, served
    /// on channel `ch`, send one.
    template <uint8_t ch = pacer>
    static bool pace_open() {
        const bool ok = Port::open(bit) && Mux::request_counted(mux_of<ch>, Port::tx_request(), 2);
        Port::drain();
        Port::ask_tx(true);
        return ok;
    }
    /// The input a synchronized channel waits on, and `n` edges there: the
    /// desk's level where it has one, held far longer than the block asks
    /// (the file header), or the event.
    static constexpr uint8_t gate = [] {
        if constexpr (Level::present) {
            return static_cast<uint8_t>(Level::input);
        } else {
            return tick;
        }
    }();
    static bool gate_open() {
        if constexpr (Level::present) {
            return Level::open();
        } else {
            return true;
        }
    }
    static void gate_close() {
        if constexpr (Level::present) {
            Level::close();
        }
    }
    static bool gates(uint16_t n) {
        if constexpr (Level::present) {
            for (uint16_t i = 0; i < n; ++i) {
                pause(us(10));   // clear of a register's write, which hides an edge (11.4.4)
                Level::set(true);
                pause(us(10));
                Level::set(false);
            }
            return true;
        } else {
            return pace(n);
        }
    }
    /// `events` of them, and time for the last one's batch.
    template <uint8_t ch = pacer>
    static bool pace(uint16_t events) {
        return frames<ch>(static_cast<uint16_t>(2u * events));
    }
    /// `n` frames sent on channel `ch`, the last one through.
    template <uint8_t ch = pacer>
    static bool frames(uint16_t n) {
        const bool ok = Channel<ch>::load({.peripheral = Port::tx(),
                                           .memory = source_.data(),
                                           .count = n,
                                           .config = {.direction = DmaDirection::memory_to_peripheral,
                                                      .memory_increment = false,
                                                      .priority = static_cast<Priority>(3)}});
        const bool over = ok && wait([] { return Channel<ch>::flag(DmaFlag::complete) && Port::sent(); });
        pause(us(20));
        return over;
    }

    // ---- what a channel moves --------------------------------------------------------

    static constexpr uint16_t most = 200;
    static inline std::array<uint8_t, 4> source_{0x5A, 0, 0, 0};
    static inline std::array<uint8_t, most> target_{};

    /// A block of `most` bytes from one cell, a byte a request.
    static Transfer block() {
        return {.peripheral = source_.data(), .memory = target_.data(), .count = most, .config = {}};
    }
    /// How many requests a channel has served, by its count, and by the bytes
    /// it left when the two agree.
    template <typename Ch>
    static uint16_t served() {
        const uint16_t n = static_cast<uint16_t>(most - Ch::count());
        std::atomic_signal_fence(std::memory_order_seq_cst);
        for (uint16_t i = 0; i < most; ++i) {
            if ((target_[i] != 0u) != (i < n)) {
                return 0xFFFF;
            }
        }
        return n;
    }

    // =============================================================================
    // The letters
    // =============================================================================

    static uint32_t word_of(uint8_t x) { return Mux::regs().CCR[C::dmamux_register(x)]; }

    static void registers() {
        auto& b = Desk::bench;
        quiet();
        bool zero = Mux::overruns() == 0u && Mux::regs().RGSR == 0u;
        for (uint8_t x = 0; x < Mux::channels; ++x) {
            zero &= word_of(x) == 0u;
        }
        generators([&]<uint8_t x> { zero &= Generator<x>::rgcr() == 0u && !Generator<x>::enabled(); });
        b.verdict("release() leaves every register at zero", zero);

        // A word of its own in each, and every field of each kind of word.
        bool ok = true;
        for (uint8_t x = 0; x < Mux::channels; ++x) {
            ok &= Mux::request_counted(x, static_cast<uint8_t>(1u + x % 4u), static_cast<uint8_t>(x + 1u), x % 2u != 0u);
        }
        for (uint8_t x = 0; x < Mux::channels; ++x) {
            const uint32_t due = Ccr::dmareq_id.of(1u + x % 4u) | Ccr::nbreq.of(x) | Ccr::ege |
                                 (x % 2u != 0u ? static_cast<uint32_t>(Ccr::soie) : 0u);
            if (word_of(x) != due) {
                say("channel ", x, ": ", hex(word_of(x)), " for ", hex(due));
                ok = false;
            }
            ok &= Mux::request(x) == 1u + x % 4u;
        }
        b.verdict("request_counted(): each channel its own word", ok);
        // Two inputs the part has, the last one and the one that sets the bits
        // it leaves at zero.
        constexpr uint8_t high = C::dmamux_input_count - 1u;
        constexpr uint8_t low = static_cast<uint8_t>(~high & 0x1Fu);
        static_assert(low < C::dmamux_input_count);
        const uint8_t last = Mux::channels - 1u;
        ok = Mux::request_synchronized(last, 3, {.input = high, .edge = DmaMuxEdge::falling, .requests = 32});
        ok &= word_of(last) == (Ccr::dmareq_id.of(3) | Ccr::se | Ccr::spol.of(2) | Ccr::nbreq.of(31) | Ccr::sync_id.of(high));
        ok &= Mux::request_synchronized(last, 2, {.input = low, .edge = DmaMuxEdge::both, .requests = 9,
                                                  .generate_event = true, .overrun_interrupt = true});
        ok &= word_of(last) == (Ccr::dmareq_id.of(2) | Ccr::se | Ccr::spol.of(3) | Ccr::nbreq.of(8) | Ccr::sync_id.of(low) |
                                Ccr::ege | Ccr::soie);
        b.verdict("request_synchronized(): the edge, the input and the count in one word", ok);
        ok = Mux::request(last, 4) && word_of(last) == Ccr::dmareq_id.of(4) && Mux::release(last) && word_of(last) == 0u &&
             Mux::request(last) == 0u;
        b.verdict("request() after it leaves nothing of it, and release() nothing at all", ok);

        // Nothing written by a refusal.
        const uint32_t before = word_of(0);
        const DmaMuxSync good{.input = 3};
        ok = !Mux::request(Mux::channels, 1) && !Mux::request(0, 0x80) && !Mux::release(Mux::channels) &&
             !Mux::request_counted(Mux::channels, 1, 1) && !Mux::request_counted(0, 0x80, 1) &&
             !Mux::request_counted(0, 1, 0) && !Mux::request_counted(0, 1, 33) &&
             !Mux::request_synchronized(Mux::channels, 1, good) && !Mux::request_synchronized(0, 0x80, good) &&
             !Mux::request_synchronized(0, 1, {.input = C::dmamux_input_count}) &&
             !Mux::request_synchronized(0, 1, {.edge = DmaMuxEdge::none}) &&
             !Mux::request_synchronized(0, 1, {.requests = 0}) && !Mux::request_synchronized(0, 1, {.requests = 33}) &&
             Mux::request(Mux::channels) == 0u && !Mux::overrun(Mux::channels);
        b.verdict("refused: a channel, a request, an input the part has not; a count of 0 or 33; no edge",
                  ok && word_of(0) == before);
        static_assert(Mux::sync_valid({.input = C::dmamux_input_count - 1u, .requests = 32}));

        ok = true;
        generators([&]<uint8_t x> {
            using G = Generator<x>;
            const uint8_t trigger = static_cast<uint8_t>(C::dmamux_input_count - 1u - x);
            const uint32_t due = Rgcr::sig_id.of(trigger) | Rgcr::gpol.of(1u + x % 3u) | Rgcr::gnbreq.of(4u * x + 3u);
            ok &= G::request_id == x + 1u && G::configure(trigger, static_cast<DmaMuxEdge>(1u + x % 3u), static_cast<uint8_t>(4u * x + 4u));
            ok &= G::rgcr() == due;
            G::overrun_interrupt(true);
            ok &= G::rgcr() == (due | Rgcr::oie);
            G::overrun_interrupt(false);
            ok &= G::rgcr() == due;
        });
        generators([&]<uint8_t x> { ok &= Generator<x>::rgcr() != 0u; });
        b.verdict("each generator its own word", ok);
        using G = Generator<1>;
        const uint32_t kept = G::rgcr();
        ok = !G::configure(C::dmamux_input_count, DmaMuxEdge::rising) && !G::configure(0, DmaMuxEdge::none) &&
             !G::configure(0, DmaMuxEdge::rising, 0) && !G::configure(0, DmaMuxEdge::rising, 33);
        G::enable(true);
        ok &= G::enabled() && G::rgcr() == (kept | Rgcr::ge) && !G::configure(0, DmaMuxEdge::rising);
        G::enable(false);
        ok &= !G::enabled() && G::rgcr() == kept;
        b.verdict("refused: an input the part has not, no edge, a count of 0 or 33, and any of it while enabled", ok);
        G::enable(true);
        G::release();
        b.verdict("a generator's release() stops it and leaves nothing", G::rgcr() == 0u && Generator<0>::rgcr() != 0u);
        quiet();
    }

    /// The table's map of DMA channels onto multiplexer channels, and of those
    /// onto registers: each DMA channel moves what the generator gives, and
    /// moves nothing on another's request.
    static void routes() {
        auto& b = Desk::bench;
        bool own = true;
        bool alone = true;
        channels([&]<uint8_t n, uint8_t ch> {
            if constexpr (n == 1u && ch == pacer) {
                return;
            } else {
                using Ch = BdmaV1Channel<C, n, ch>;
                constexpr uint8_t x = Desk::template mux_channel<n, ch>;
                quiet();
                bool ok = pace_open() && Generator<0>::configure(tick, DmaMuxEdge::rising, 3);
                Generator<0>::enable(true);
                C::template dma_route<n, ch>(Generator<0>::request_id);
                ok &= Mux::request(x) == Generator<0>::request_id;
                ok &= Ch::load(block()) && pace(4);
                const uint16_t got = served<Ch>();
                // Another request than the one that is made.
                (void)Ch::enable(false);
                C::template dma_route<n, ch>(Generator<1>::request_id);
                target_.fill(0);
                ok &= Ch::load(block()) && pace(2);
                const uint16_t other = served<Ch>();
                if (!ok || got != 12u || other != 0u) {
                    Tools::say("controller ", n, " channel ", ch, ": ", got, " served for 12, ", other, " for none");
                }
                own &= ok && got == 12u;
                alone &= other == 0u;
            }
        });
        b.verdict("four edges of three requests: twelve transfers on every channel", own);
        b.verdict("and none of another generator's", alone);
        quiet();
    }

    static void batches() {
        auto& b = Desk::bench;
        generators([&]<uint8_t x> {
            using G = Generator<x>;
            bool ok = true;
            for (const uint8_t size : {uint8_t{1}, uint8_t{2}, uint8_t{7}, uint8_t{32}}) {
                quiet();
                ok &= pace_open() && G::configure(tick, DmaMuxEdge::rising, size) && Mux::request(under, G::request_id) &&
                      Under::load(block());
                ok &= pace(2) && served<Under>() == 0u;   // GE is still low
                G::enable(true);
                ok &= pace(5);
                const uint16_t got = served<Under>();
                G::enable(false);
                ok &= pace(1);
                if (got != 5u * size || served<Under>() != got || G::overrun()) {
                    say("generator ", x, ", ", size, " an edge: ", got, " after five edges");
                    ok = false;
                }
            }
            static constexpr std::array<const char*, 4> name{"0", "1", "2", "3"};
            b.verdict("five edges, five batches, and nothing while disabled: generator ", name[x], ok);
        });
        quiet();
    }

    static void synchronized() {
        auto& b = Desk::bench;
        // Requests that stand and wait: a batch of 32 nobody serves yet.
        quiet();
        using G = Generator<2>;
        bool ok = gate_open() && pace_open() && G::configure(tick, DmaMuxEdge::rising, 32);
        G::enable(true);
        ok &= pace(1);
        ok &= Mux::request_synchronized(under, G::request_id, {.input = gate, .requests = 3}) && Under::load(block());
        pause(us(20));
        b.verdict("32 requests stand and the channel moves nothing", ok && served<Under>() == 0u);
        ok = gates(1) && served<Under>() == 3u;
        b.verdict("the first edge lets three through", ok);
        ok = gates(3);
        b.equals("four edges", served<Under>(), 12u);
        b.verdict("with no overrun of the channel's", ok && !Mux::overrun(under));

        // The same requests with the synchronization gone run out at once.
        (void)Under::enable(false);
        ok = Mux::request(under, G::request_id);
        target_.fill(0);
        ok &= Under::load(block()) && wait([] { return Under::count() <= most - 20u; });
        pause(us(20));
        b.verdict("request() without it: the 20 that are left, at once", ok && served<Under>() == 20u);

        // An edge that finds no request is discarded (11.4.4): the receiver's
        // request comes after the edge, and waits for the next.
        quiet();
        ok = pace_open() && Mux::request_synchronized(under, Port::rx_request(), {.input = gate, .requests = 1});
        Transfer t = block();
        t.peripheral = Port::rx();
        Port::ask_rx(true);
        ok &= Under::load(t) && gates(1);
        if constexpr (Level::present) {
            ok &= pace(1);   // the event's own frames ask; the level's edge has none
        }
        b.verdict("an edge before the request is discarded", ok && Under::count() == most);
        // The second of those two frames found the first in the register, and a
        // receiver left overrun asks for nothing (docs/st/gpdma_v1.md). So the
        // register emptied and one frame more, alone: its request stands.
        Port::drain();
        ok = frames(1) && !Port::overrun() && Under::count() == most;
        ok &= gates(1) && Under::count() == most - 1u;
        b.verdict("and the next one lets it through", ok);
        gate_close();
        quiet();
    }

    static void events() {
        auto& b = Desk::bench;
        b.verdict("an event every two requests of channels 0 to 3, on inputs 16 to 19: its rising edge",
                  every_event(DmaMuxEdge::rising));
        b.verdict("and its falling one", every_event(DmaMuxEdge::falling));

        // An event as the edge a synchronized channel waits for.
        quiet();
        bool ok = pace_open() && Generator<0>::configure(tick, DmaMuxEdge::rising, 32);
        Generator<0>::enable(true);
        ok &= pace(1);
        ok &= Mux::request_synchronized(under, Generator<0>::request_id, {.input = tick, .requests = 3}) && Under::load(block());
        ok &= served<Under>() == 0u && pace(2);
        b.verdict("a synchronized channel takes an event for its edge", ok && served<Under>() == 6u);

        // A synchronized channel that sends an event of its own when its count
        // runs out paces a third: edge, two transfers, event, five transfers.
        quiet();
        using Middle = Channel<1>;
        constexpr uint8_t middle = mux_of<1>;
        ok = pace_open() && Generator<0>::configure(tick, DmaMuxEdge::rising, 32) &&
             Generator<1>::configure(dmamux_trigger_event(middle), DmaMuxEdge::rising, 5) &&
             Mux::request(under, Generator<1>::request_id) && Under::load(block());
        Generator<0>::enable(true);
        Generator<1>::enable(true);
        ok &= pace(1);
        ok &= Mux::request_synchronized(middle, Generator<0>::request_id, {.input = tick, .requests = 2, .generate_event = true});
        Transfer t = block();
        t.memory = &source_[3];
        t.config.memory_increment = false;
        ok &= Middle::load(t) && pace(3);
        b.verdict("a chain of two: three edges, six transfers, fifteen",
                  ok && Middle::count() == most - 6u && served<Under>() == 15u);
        source_[3] = 0;
        quiet();
    }

    static bool every_event(DmaMuxEdge edge) {
        bool ok = true;
        [&]<uint8_t... i>(std::integer_sequence<uint8_t, i...>) {
            (
                [&] {
                    constexpr uint8_t ch = i + 1u;
                    if constexpr (mux_of<ch> < 4u) {
                        quiet();
                        bool one = pace_open<ch>() &&
                                   Generator<3>::configure(dmamux_trigger_event(mux_of<ch>), edge, 2) &&
                                   Mux::request(under, Generator<3>::request_id) && Under::load(block());
                        Generator<3>::enable(true);
                        one &= pace<ch>(3);
                        if (!one || served<Under>() != 6u) {
                            Tools::say("multiplexer channel ", mux_of<ch>, ": ", served<Under>(), " for 6");
                            one = false;
                        }
                        ok &= one;
                    }
                }(),
                ...);
        }(std::make_integer_sequence<uint8_t, 4>{});
        return ok;
    }

    static void overruns() {
        auto& b = Desk::bench;
        // A generator whose requests nobody serves: the second edge finds the
        // first batch standing (11.4.5).
        quiet();
        using G = Generator<1>;
        bool ok = pace_open() && G::configure(tick, DmaMuxEdge::rising, 2) && Mux::request(under, G::request_id);
        G::enable(true);
        ok &= pace(1) && !G::overrun();
        ok &= pace(1) && G::overrun() && !Generator<0>::overrun() && !Generator<2>::overrun() && Mux::overruns() == 0u;
        b.verdict("a trigger before the batch is served raises its generator's flag", ok);
        Generator<0>::clear_overrun();
        ok = G::overrun();
        G::clear_overrun();
        b.verdict("clear_overrun() takes that one alone", ok && !G::overrun());
        G::overrun_interrupt(true);
        C::Interrupts::enable(Desk::overrun_line);
        ok = pace(1) && wait([] { return entries_ != 0u; });
        b.verdict("and it interrupts when armed", ok && entries_ == 1u && trigger_overruns_ == 2u && channel_overruns_ == 0u &&
                                                      !G::overrun());

        // A synchronized channel whose DMA channel is down: the second edge
        // finds the first one's requests unserved (11.4.4). The last channel, whose
        // register has not its number on every part.
        constexpr uint8_t last = Mux::channels - 1u;
        quiet();
        ok = gate_open() && pace_open() && G::configure(tick, DmaMuxEdge::rising, 32);
        G::enable(true);
        ok &= pace(1) && Mux::request_synchronized(last, G::request_id, {.input = gate, .requests = 2});
        ok &= gates(1) && !Mux::overrun(last);
        ok &= gates(1) && Mux::overrun(last) && Mux::overruns() == 1u << C::dmamux_register(last) && !Mux::overrun(0) &&
              entries_ == 0u;
        b.verdict("an edge before the count has run out raises its channel's flag", ok);
        Mux::clear_overrun(~(1u << C::dmamux_register(last)) & present());
        ok = Mux::overrun(last);
        Mux::clear_overrun(1u << C::dmamux_register(last));
        b.verdict("clear_overrun() takes the flags of its mask", ok && !Mux::overrun(last));
        ok = Mux::request_synchronized(last, G::request_id, {.input = gate, .requests = 2, .overrun_interrupt = true});
        C::Interrupts::enable(Desk::overrun_line);
        ok &= gates(2) && wait([] { return entries_ != 0u; });
        b.verdict("and it interrupts when armed, on the line they share",
                  ok && channel_overruns_ == 1u << C::dmamux_register(last) && !Mux::overrun(last));
        gate_close();
        quiet();
    }
    static uint32_t present() {
        uint32_t mask = 0;
        for (uint8_t x = 0; x < Mux::channels; ++x) {
            mask |= 1u << C::dmamux_register(x);
        }
        return mask;
    }

    static void edges() {
        auto& b = Desk::bench;
        if constexpr (Level::present) {
            struct Case {
                DmaMuxEdge edge;
                uint8_t up;
                uint8_t down;
                const char* name;
            };
            static constexpr std::array<Case, 3> cases{{{DmaMuxEdge::rising, 1, 0, "rising"},
                                                        {DmaMuxEdge::falling, 0, 1, "falling"},
                                                        {DmaMuxEdge::both, 1, 1, "both"}}};
            // An edge in the three cycles after a register's write is not seen,
            // nor one whose level lasts two or less (11.4.4, 11.4.5): each edge
            // here comes later and lasts longer than that.
            constexpr uint32_t blind = us(1);
            for (const Case& c : cases) {
                quiet();
                using G = Generator<0>;
                bool ok = Level::open() && G::configure(Level::input, c.edge, 4) && Mux::request(under, G::request_id) &&
                          Under::load(block());
                G::enable(true);
                pause(blind);
                uint16_t due = 0;
                for (uint8_t i = 0; i < 4u; ++i) {
                    const bool high = i % 2u == 0u;
                    Level::set(high);
                    pause(us(20));
                    due = static_cast<uint16_t>(due + 4u * (high ? c.up : c.down));
                    ok &= served<Under>() == due;
                }
                b.verdict("a generator on this edge: ", c.name, ok);

                // The same for a synchronized channel, over requests that stand.
                quiet();
                ok = Level::open() && G::configure(Level::input, DmaMuxEdge::rising, 32);
                G::enable(true);
                pause(blind);
                Level::set(true);
                pause(blind);
                Level::set(false);
                ok &= Mux::request_synchronized(under, G::request_id, {.input = Level::input, .edge = c.edge, .requests = 3}) &&
                      Under::load(block());
                pause(blind);
                due = 0;
                for (uint8_t i = 0; i < 4u; ++i) {
                    const bool high = i % 2u == 0u;
                    Level::set(high);
                    pause(us(20));
                    due = static_cast<uint16_t>(due + 3u * (high ? c.up : c.down));
                    ok &= served<Under>() == due;
                }
                b.verdict("a synchronized channel on this edge: ", c.name, ok);
            }
            Level::close();
            quiet();
        } else {
            b.skip("no level this desk can hold on a trigger input");
        }
    }
};

} // namespace brio
