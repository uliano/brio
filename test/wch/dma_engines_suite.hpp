/*
 * dma_engines_suite.hpp
 *
 * The test suite of what WCH's CH32 add to ST's basic DMA: the verbs of
 * brio/wch/dma_engines.hpp, the source of brio/wch/dma_circular_source.hpp,
 * the question of brio/wch/dma_working.hpp, and one fact of the memory map.
 * It is the block's own suite (test/st/bdma_v1_suite.hpp, letters a to q) with
 * letters r to y after it, one set for a board and for the model on a PC
 * (brio/host/sim_dma_wch.hpp); what the desk is, and why no verdict depends on
 * the core, that file says. The desk here answers one or two things more:
 *
 *         static bool line_enabled(Chip::Irq);    // the interrupt controller's enable
 *         static volatile void* silent();         // optional: an address nobody owns whose
 *                                                 // access raises no error
 *         struct Sleeper {                        // optional, on a board: the platform's sleep
 *             static uint32_t ticks();            // the kernel's tick count, and
 *             static constexpr uint32_t tick;     // a tick in cycles
 *             static void idle();                 // the platform's idle(), interrupts masked
 *             static constexpr bool stays_awake;  // the part's DMA stops in Sleep
 *         };
 *
 * The letters that need a peripheral's requests take the block's suite's Port,
 * whose requests a CH32 wires to channels 2 and 3 of the first controller:
 * SPI1's, its MOSI joined to its MISO.
 */

#pragma once

#include <stddef.h>
#include <stdint.h>

#include <algorithm>
#include <iterator>
#include <span>

#include "../st/bdma_v1_suite.hpp"
#include "wch/dma_circular_source.hpp"
#include "wch/dma_engines.hpp"
#include "wch/dma_working.hpp"

namespace brio {

template <typename Desk>
class WchDmaSuite : BdmaV1Suite<Desk> {
    using Block = BdmaV1Suite<Desk>;
    using C = typename Desk::Chip;
    using Port = typename Desk::Port;
    using Ccr = BdmaV1Regs::Ccr;
    using Block::byte, Block::copied, Block::digit, Block::endless, Block::fence, Block::fill, Block::holds,
        Block::link, Block::note, Block::quiet, Block::tempo, Block::untouched, Block::wait, Block::words;
    using Block::entries_, Block::filled_, Block::flags_, Block::from_, Block::lap_, Block::moved_, Block::strays_,
        Block::to_, Block::vector_;
    using Block::copy_channel, Block::ring_size, Block::rx_channel, Block::tx_channel;
    using Block::pause, Block::reach, Block::say, Block::sweep, Block::us;
    using typename Block::One, typename Block::RxCh, typename Block::Transfer, typename Block::TxCh;
    using CopyCh = BdmaV1Channel<C, 1, copy_channel>;

    using Tx = WchDmaTxEngine<C, 1, tx_channel, uint16_t>;
    using Rx = WchDmaRxEngine<C, 1, rx_channel, uint16_t>;
    using Copy = WchDmaCopyEngine<C, 1, copy_channel>;
    using Loop = WchDmaLoopEngine<C, 1, tx_channel, uint16_t>;
    template <typename Elem>
    using Source = WchDmaCircularSource<C, 1, rx_channel, Elem>;

    static constexpr bool has_source = requires { C::dma_pause(); };

public:
    WchDmaSuite() = delete;

    static void letters() {
        Block::letters();
        auto& b = Desk::bench;
        b.letter('r', "the two engines of a transport, by the verbs of these families", transport);
        b.letter('s', "the copy that ends itself", copies);
        b.letter('t', "the player, refused while it plays", player);
        b.letter('u', "a channel by hand: the gate, and what is out of step", by_hand);
        b.letter('v', "whether any channel works", any_working);
        if constexpr (has_source) {
            b.letter('w', "two buffers under one circular channel", source);
        }
        if constexpr (requires { Desk::silent(); }) {
            b.letter('x', "a block to and from a hole of the map", silence);
        }
        if constexpr (requires { typename Desk::Sleeper; }) {
            b.letter('y', "the platform's idle with a channel at work", asleep);
        }
    }
    static void isr() { Block::isr(); }

private:
    static std::span<const uint8_t> out(size_t at, size_t bytes) { return {from_.data() + at, bytes}; }

    // =============================================================================
    // r: a transport's two engines
    // =============================================================================

    /// One word for the two, read once.
    static void on_pair() {
        const uint32_t word = Tx::block_flags();
        const uint8_t t = Tx::service(word);
        const uint8_t r = Rx::service(word);
        note(static_cast<uint32_t>(t) | r);
        if ((t & Tx::flag_complete) != 0u) {
            moved_ = moved_ + Tx::complete();
        }
        if (by_marks_) {
            Rx::count_marks(r);
        } else if ((r & Rx::flag_complete) != 0u) {
            filled_ = true;
            Rx::complete();
        }
    }
    static inline volatile bool by_marks_ = false;

    template <typename Engine, typename Channel>
    static bool arms(volatile void* data, bool (*start)()) {
        bool ok = Engine::arm(data) && Channel::armed() == 0u && Desk::line_enabled(Engine::irq_line);
        ok &= Engine::arm(data, 0u) && !Desk::line_enabled(Engine::irq_line);
        ok &= Engine::arm(data, Engine::flag_error) && Desk::line_enabled(Engine::irq_line);
        // Bits that are no event of a channel's are left out of the word.
        ok &= Engine::arm(data, DmaFlag::all) && start();
        const uint32_t word = Channel::control();
        ok &= Engine::arm(data, 0xFFu) && start() && Channel::control() == word;
        // Refused with a block running, which is put down.
        volatile void* const odd = static_cast<volatile uint8_t*>(data) + 1;
        return ok && Channel::enabled() && !Engine::arm(odd) && !Channel::enabled();
    }

    static void transport() {
        auto& b = Desk::bench;
        quiet();
        bool ok = Port::open(tempo());
        b.verdict("arm(): the line on for an event and off for none, a register out of step refused",
                  arms<Tx, TxCh>(Port::tx(), [] { return Tx::start(from_.data(), 4); }) &&
                      arms<Rx, RxCh>(Port::rx(), [] { return Rx::start(to_.data(), 4); }) && !Tx::busy() && Rx::idle());

        by_marks_ = false;
        filled_ = false;
        vector_ = &on_pair;
        Port::drain();
        // Each events' mask in the word of the block it starts.
        ok &= Tx::arm(Port::tx()) && Rx::arm(Port::rx()) && Rx::start(to_.data(), 8) && Tx::start(from_.data(), 8);
        ok &= TxCh::armed() == (DmaFlag::complete | DmaFlag::error) && RxCh::armed() == (DmaFlag::complete | DmaFlag::error);
        ok &= !Tx::start(from_.data(), 8) && Rx::harvest() == 0u;
        Port::ask_rx(true);
        Port::ask_tx(true);
        ok &= wait([] { return filled_ && !Tx::busy(); }) && copied(0, 8) && moved_ == 8u && strays_ == 0u;
        b.verdict("a run by its address and its length, both engines from one word of flags", ok);
        ok = Rx::harvest() == 8u && Rx::harvest() == 8u && Rx::capacity() == 8u && RxCh::enabled() == !C::dma_tells_running;
        b.verdict("harvest() tells the whole of it, twice, and complete() closes it", ok);

        filled_ = false;
        ok = Rx::start(to_.data(), 12) && Tx::start(from_.data(), 5) && wait([] { return !Tx::busy() && Port::sent(); });
        pause(us(2));
        ok &= Rx::harvest() == 5u && !filled_;
        Rx::stop();
        b.verdict("and the part that has come of one still open, nothing once it is stopped", ok && Rx::harvest() == 0u);

        Port::ask_tx(false);
        ok = Tx::claim() && !Tx::launch(out(0, 0)) && !Tx::busy();
        ok &= Tx::claim() && !Tx::launch(std::span<const uint16_t>(reinterpret_cast<const uint16_t*>(from_.data() + 1), 4)) &&
              !Tx::busy();
        ok &= Tx::claim() && Tx::launch(out(0, 4)) && Tx::busy() && Tx::in_flight() == 4u;
        Tx::stop();
        b.verdict("a launch refused gives the claim back", ok);

        // An owner whose own state says that nothing of its is in flight (an
        // I2C host) launches with no claim, and gives the block up as any
        // other: the engine has to know of it.
        constexpr uint8_t count = std::min<uint8_t>(C::template dma_channels<1>(), BdmaV1Regs::channels_most);
        const uint32_t faults = Tx::faults();
        ok = !Tx::busy() && Tx::launch(out(0, 4)) && Tx::busy() && TxCh::enabled();
        ok &= Tx::abandon() && !Tx::busy() && !TxCh::enabled() && Tx::faults() == faults + 1u;
        ok &= !dma_any_working(C::template dma_regs<1>(), count);
        b.verdict("a launch with no claim is given up like any other: the channel down, one fault", ok);
        Tx::stop();

        ok = Tx::arm(Port::tx(), Tx::flag_error) && Tx::start(from_.data(), 4) && TxCh::armed() == DmaFlag::error &&
             Tx::arm(Port::tx(), 0u) && Tx::start(from_.data(), 4) && TxCh::armed() == 0u;
        ok &= Rx::arm(Port::rx(), Rx::flag_error) && Rx::start(to_.data(), 4) && RxCh::armed() == DmaFlag::error;
        Tx::stop();
        Rx::stop();
        b.verdict("a block interrupts on the events its engine was armed for", ok);

        // The transport's own levels, and any other by name.
        const auto levels = [](uint32_t tx, uint32_t rx) {
            const bool started = Tx::start(from_.data(), 4) && Rx::start(to_.data(), 4);
            const bool same = BdmaV1Regs::Ccr::pl.in(TxCh::control()) == tx && BdmaV1Regs::Ccr::pl.in(RxCh::control()) == rx;
            Tx::stop();
            Rx::stop();
            return started && same;
        };
        ok = Tx::arm(Port::tx(), 0u) && Rx::arm(Port::rx(), 0u) && levels(2, 3);
        ok &= Tx::arm(Port::tx(), 0u, C::dma_level_loses) && Rx::arm(Port::rx(), 0u, C::dma_level_copy) && levels(3, 0);
        b.verdict("and works at the level it was armed at, a receive above a transmit where none is said", ok);

        rings();
        quiet();
    }

    static inline uint8_t ring_[ring_size]{};

    static void rings() {
        auto& b = Desk::bench;
        Port::close();
        bool ok = Port::open(tempo());
        Port::drain();
        auto& whole = *reinterpret_cast<uint8_t(*)[ring_size]>(&ring_[0]);
        volatile void* const odd = static_cast<volatile uint8_t*>(Port::rx()) + 1;
        ok &= Rx::arm(Port::rx(), whole) && !Rx::arm(odd, whole) && !Rx::start() && !Rx::arm_ring(odd, whole) && Rx::idle() &&
              !RxCh::enabled();
        b.verdict("a ring on a register out of step is refused, and nothing is left to start", ok);
        if constexpr (C::template dma_page_bytes<1>() != 0u) {
            uint8_t* const before = const_cast<uint8_t*>(Desk::across()) - ring_size / 2u;
            auto& crossing = *reinterpret_cast<uint8_t(*)[ring_size]>(before);
            ok = !Rx::arm(Port::rx(), crossing) && !Desk::line_enabled(Rx::irq_line) && !Rx::start() &&
                 !Rx::arm_ring(Port::rx(), crossing) && Rx::idle();
            b.verdict("a ring across the end of a page is refused, its line off", ok);
        }

        by_marks_ = true;
        vector_ = &on_pair;
        std::fill(std::begin(ring_), std::end(ring_), uint8_t{0});
        ok = Rx::arm(Port::rx(), whole) && Rx::idle() && Rx::start() && !Rx::idle() && Tx::arm(Port::tx());
        Port::ask_rx(true);
        Port::ask_tx(true);
        ok &= Tx::start(from_.data(), 2u * ring_size + 3u) && wait([] { return !Tx::busy() && Port::sent(); });
        pause(us(2));
        ok &= Rx::laps() == 2u && Rx::remaining() == ring_size - 3u;
        for (size_t i = 0; i < ring_size; ++i) {
            ok &= ring_[i] == byte(i + (i < 3u ? 2u * ring_size : ring_size));
        }
        b.verdict("a ring goes round, its laps counted by the marks", ok);
        ok = Rx::arm_ring(Port::rx(), whole) && !Rx::idle() && Rx::laps() == 0u && Rx::remaining() == ring_size;
        Rx::stop();
        b.verdict("arm_ring() binds it and starts it", ok);
        by_marks_ = false;
        (void)Rx::arm(Port::rx());
    }

    // =============================================================================
    // s, t: the copy and the player
    // =============================================================================

    static void on_copy() { note(use_isr_ ? Copy::isr() : Copy::service()); }
    static inline volatile bool use_isr_ = false;

    /// The end of a copy starts one more.
    static void on_chain() {
        const uint8_t up = Copy::isr();
        note(up);
        if ((up & Copy::flag_complete) != 0u && more_) {
            more_ = false;
            (void)Copy::copy(Block::template at<uint32_t>(to_), static_cast<const uint32_t*>(Block::template at<uint32_t>(from_)),
                             Block::room / 4u);
        }
    }
    static inline volatile bool more_ = false;

    static void copies() {
        auto& b = Desk::bench;
        quiet();
        const uint32_t* const src = Block::template at<uint32_t>(from_);
        uint32_t* const dst = Block::template at<uint32_t>(to_);
        const uint32_t* const nowhere = static_cast<const uint32_t*>(const_cast<const void*>(Desk::reserved()));
        vector_ = &on_copy;
        use_isr_ = false;
        Copy::arm();
        bool ok = Desk::line_enabled(Copy::irq_line) && Copy::copy(dst, src, 8) && wait([] { return entries_ != 0u; }) && !Copy::busy() &&
                  entries_ == 1u && flags_ == DmaFlag::complete && copied(0, 32);
        use_isr_ = true;
        ok &= Copy::fill(dst, src + 1, 8) && wait([] { return entries_ == 2u; }) && !Copy::busy() && to_[31] == byte(7);
        b.verdict("service(), and isr() by its other name, end the block", ok);

        uint32_t faults = Copy::faults();
        ok = Copy::copy(dst, nowhere, 8) && wait([] { return entries_ == 3u; }) && !Copy::busy() && Copy::faults() == faults + 1u &&
             (flags_ & DmaFlag::error) != 0u;
        b.verdict("and count an error", ok);

        quiet();
        Copy::arm(C::dma_level_copy, false);
        ok = !Desk::line_enabled(Copy::irq_line) && Copy::copy(dst, src, 8) &&
             wait([] { return !Copy::busy(); }) && copied(0, 32) && CopyCh::armed() == 0u && CopyCh::flags() == (DmaFlag::half | DmaFlag::global);
        faults = Copy::faults();
        ok &= Copy::copy(dst, nowhere, 8) && wait([] { return !Copy::busy(); }) && Copy::faults() == faults + 1u;
        ok &= Copy::copy(dst, src, 8) && wait([] { return !Copy::busy(); }) && Copy::faults() == faults + 1u && strays_ == 0u;
        b.verdict("armed with no interrupt, busy() finds the end and the error itself", ok);

        // The vector held off, as in a masked section: the poll ends all the same.
        quiet();
        Copy::arm();
        C::Interrupts::disable(Copy::irq_line);
        ok = Copy::copy(dst, src, 8) && wait([] { return !Copy::busy(); }) && copied(0, 32) && !CopyCh::flag(DmaFlag::complete);
        vector_ = &on_copy;
        C::Interrupts::enable(Copy::irq_line);
        pause(us(2));
        b.verdict("a poll before the vector takes the end from it, once", ok && entries_ == 0u && !Copy::busy());

        // The two at once: the poll put from before the end to after it
        // (Sweep). The vector that takes the end starts the next block, which
        // the poll must not end for the last. The blocks are long enough to
        // outlast the return from the call that starts them.
        vector_ = &on_chain;
        constexpr uint16_t most = Block::room / 4u;
        const uint32_t t0 = Desk::cycles();
        ok = Copy::copy(dst, src, most);
        const uint32_t started = Desk::cycles() - t0;
        ok &= wait([] { return entries_ != 0u; });
        const auto steps = sweep(started, Desk::cycles() - t0);
        uint32_t earlier = 0;
        for (uint32_t i = 0; i < steps.steps; ++i) {
            more_ = true;
            ok &= Copy::copy(dst, src, most);
            reach(steps, i);
            earlier += more_ ? 1u : 0u;   // the vector lowers it at the end
            (void)Copy::busy();
            {
                typename C::Guard guard;
                ok &= Copy::busy() || CopyCh::count() == 0u;
            }
            more_ = false;
            ok &= wait([] { return !Copy::busy(); });
        }
        b.verdict("and never ends the block the vector has started", ok);
        say(earlier, " polls before the end, ", steps.steps - earlier, " after");
        b.verdict("asked from before the end to after it", earlier != 0u && earlier != steps.steps);
        quiet();
    }

    static void on_player() {
        const uint8_t t = Loop::service();
        note(t);
        if ((t & Loop::flag_error) != 0u) {
            Loop::fail();
        } else if (t != 0u) {
            Loop::lap();
        }
    }

    static void player() {
        auto& b = Desk::bench;
        quiet();
        bool ok = Port::open(tempo());
        Port::drain();
        vector_ = &on_player;
        const uint16_t* const table = Block::template at<uint16_t>(from_);
        volatile void* const odd = static_cast<volatile uint8_t*>(Port::tx()) + 1;
        ok &= !Loop::arm(odd) && Loop::arm(Port::tx()) && Desk::line_enabled(Loop::irq_line);
        ok &= !Loop::start(reinterpret_cast<const uint16_t*>(from_.data() + 1), 4) && !Loop::running();
        b.verdict("a register or a table out of step is refused", ok);
        ok = Loop::start(table, 4) && Loop::running() && !Loop::start(table + 4, 2) && Loop::length() == 4u;
        Port::ask_tx(true);
        ok &= wait([] { return Loop::laps() >= 3u; });
        const uint32_t laps = Loop::laps();
        ok &= !Loop::start(table + 4, 2) && Loop::running() && Loop::laps() >= laps && Loop::length() == 4u;
        b.verdict("a start while it plays is refused and leaves the stream alone", ok);
        Loop::stop();
        ok = !Loop::running() && Loop::start(table + 4, 2) && Loop::length() == 2u && Loop::laps() <= 1u;
        ok &= wait([] { return Loop::laps() >= 2u; });
        ok &= Loop::arm(Port::tx()) && !Loop::running() && Loop::start(table, 4) && Loop::running();
        ok &= !Loop::arm(odd) && !Loop::running() && Loop::arm(Port::tx());
        b.verdict("and after stop(), or a new arm(), the next table plays", ok);
        quiet();
    }

    // =============================================================================
    // u, v: a channel by hand, and the controller's one question
    // =============================================================================

    static void by_hand() {
        auto& b = Desk::bench;
        using D = BdmaV1<C, 1>;
        using Ch = WchDmaChannel<C, 1, 1>;
        quiet();
        bool ok = true;
        const auto opens = [&](auto verb) {
            D::bus_clock(false);
            verb();
            ok &= D::bus_clock();
        };
        opens([] { (void)Ch::configure({}); });
        opens([] { (void)Ch::set_count(3); });
        opens([] { Ch::set_peripheral(from_.data()); });
        opens([] { Ch::set_memory(to_.data()); });
        opens([] { Ch::arm(DmaFlag::complete, false); });
        opens([] { (void)Ch::enable(false); });
        opens([] { (void)Ch::prepare(words(8)); });
        opens([] { (void)Ch::load(words(8)); });
        opens([] { Ch::stop(); });
        b.verdict("every verb that writes the channel opens the controller's gate", ok);

        // Each field alone, read back, and written again over another word.
        const auto comes_back = [](auto change) {
            typename Ch::Config c{.memory_increment = false};
            change(c);
            bool same = Ch::configure(c);
            const uint32_t word = Ch::control();
            const typename Ch::Config read = Ch::configuration();
            same &= Ch::configure({.memory_increment = false}) && Ch::configure(read);
            return same && Ch::control() == word;
        };
        ok = comes_back([](auto&) {}) && comes_back([](auto& c) { c.direction = DmaDirection::memory_to_peripheral; }) &&
             comes_back([](auto& c) { c.circular = true; }) && comes_back([](auto& c) { c.memory_to_memory = true; }) &&
             comes_back([](auto& c) { c.peripheral_increment = true; }) &&
             comes_back([](auto& c) { c.memory_increment = true; }) &&
             comes_back([](auto& c) { c.peripheral_width = DmaWidth::half; }) &&
             comes_back([](auto& c) { c.memory_width = DmaWidth::word; }) &&
             comes_back([](auto& c) { c.priority = C::dma_level_loses; });
        b.verdict("configuration() reads back what configure() wrote", ok);

        quiet();
        Transfer t = words(4);
        t.peripheral = from_.data() + 2;
        ok = !Ch::prepare(t) && !Ch::load(t);
        t = words(4);
        t.memory = to_.data() + 1;
        ok &= !Ch::prepare(t) && !Ch::load(t) && !Ch::enabled() && One::control() == 0u;
        t.config.memory_width = DmaWidth::byte;
        t.config.peripheral_width = DmaWidth::byte;
        ok &= Ch::load(t) && wait([] { return Ch::flag(DmaFlag::complete); }) && copied(1, 4);
        // Two widths: a byte's end may lie anywhere, a word's may not.
        t = words(4);
        t.config.peripheral_width = DmaWidth::byte;
        t.peripheral = from_.data() + 1;
        ok &= Ch::prepare(t);
        t = words(4);
        t.config.memory_width = DmaWidth::byte;
        t.memory = to_.data() + 1;
        ok &= Ch::prepare(t);
        b.verdict("an end out of step with its own width is refused, and nothing written", ok);
        quiet();
    }

    static void any_working() {
        auto& b = Desk::bench;
        constexpr uint8_t count = std::min<uint8_t>(C::template dma_channels<1>(), BdmaV1Regs::channels_most);
        const auto works = [] { return dma_any_working(C::template dma_regs<1>(), count); };
        quiet();
        bool each = !works();
        Block::template channels<1>([&]<uint8_t ch> {
            using Ch = BdmaV1Channel<C, 1, ch>;
            Transfer t = words(8);
            t.config.memory_to_memory = false;
            each &= Ch::prepare(t) && !works() && Ch::enable(true) && works();
            Ch::stop();
            each &= !works();
        });
        b.verdict("each channel that waits for a request works, and none that is down", each);
        const bool over = One::load(words(8)) && wait([] { return One::flag(DmaFlag::complete); }) && One::enabled() && !works();
        b.verdict("one whose block is over does not, though EN stands", over);

        // A ring of one element: the count is always the one it reloads.
        Transfer t = words(1);
        t.config.memory_to_memory = false;
        t.config.circular = true;
        const bool round = One::load(t) && works();
        One::stop();
        b.verdict("a circular one does", round && !works());
        quiet();
    }

    // =============================================================================
    // w: the circular source
    // =============================================================================

    static constexpr uint16_t length = 8;
    using S = Source<uint8_t>;

    static void on_source() {
        const uint8_t t = Tx::service();
        const uint8_t r = S::service();
        note(static_cast<uint32_t>(t) | r);
        if ((t & Tx::flag_complete) != 0u) {
            moved_ = moved_ + Tx::complete();
        }
        if ((r & S::flag_error) != 0u) {
            S::fail();
        } else if (r != 0u) {
            lap_ = S::complete(r);
        }
    }
    static bool send(size_t from, uint16_t bytes) {
        bool ok = Tx::start(out(from, bytes)) && wait([] { return !Tx::busy() && Port::sent(); });
        pause(us(2));   // the last frame's way through the channel
        return ok;
    }
    /// The same with both vectors held off to the end: one entry finds it all.
    static bool send_unheard(size_t from, uint16_t bytes) {
        C::Interrupts::disable(RxCh::irq());
        C::Interrupts::disable(TxCh::irq());
        const uint32_t laps = S::laps();
        bool ok = Tx::start(out(from, bytes)) && wait([] { return TxCh::flag(DmaFlag::complete) && Port::sent(); });
        pause(us(2));
        ok &= S::laps() == laps;
        C::Interrupts::enable(TxCh::irq());
        C::Interrupts::enable(RxCh::irq());
        return ok && wait([] { return S::pending() != 0u && !Tx::busy(); });
    }
    static uint8_t* one() { return to_.data() + 8; }
    static uint8_t* two() { return one() + length; }

    static void source() {
        if constexpr (has_source) {
            auto& b = Desk::bench;
            using Started = DmaStreamStart;
            quiet();
            bool ok = Port::open(tempo());
            Port::drain();
            vector_ = &on_source;
            Port::ask_rx(true);
            Port::ask_tx(true);
            ok &= Tx::arm(Port::tx());
            volatile void* const odd = static_cast<volatile uint8_t*>(Port::rx()) + 1;
            ok &= !Source<uint16_t>::arm(odd) && S::arm(Port::rx()) && Desk::line_enabled(S::irq_line);
            const uint8_t epoch = S::epoch();
            ok &= S::start(nullptr, two(), length) == Started::run_refused && S::start(one(), one(), length) == Started::run_refused &&
                  S::start(two(), one(), length) == Started::run_refused &&
                  S::start(one(), two() + 1, length) == Started::run_refused && S::start(one(), one(), 0) == Started::run_refused &&
                  S::start(one(), one() + 0x8000, 0x8000) == Started::run_refused;
            ok &= !S::running() && S::epoch() == epoch && S::ready() == nullptr && !S::release() && !S::abandon();
            b.verdict("refused: a register out of step, and what is not one run of two buffers", ok);
            if constexpr (C::template dma_page_bytes<1>() != 0u) {
                uint8_t* const before = const_cast<uint8_t*>(Desk::across()) - 12;
                b.verdict("and a run across the end of a page", S::start(before, before + length, length) == Started::run_refused);
            }

            ok = S::start(one(), two(), length) == Started::started && S::running() && S::length() == length &&
                 S::epoch() == static_cast<uint8_t>(epoch + 1u) && S::ready() == nullptr && S::ready_length() == 0u;
            b.equals("the word: circular, both marks armed", RxCh::control(),
                     Ccr::en | Ccr::tcie | Ccr::htie | Ccr::teie | Ccr::circ | Ccr::minc | Ccr::pl.of(3));
            ok &= Tx::start(out(0, 5u * length));
            for (uint32_t lap = 0; lap < 5u; ++lap) {
                ok &= wait([] { return S::ready() != nullptr; });
                ok &= S::ready() == (lap % 2u == 0u ? one() : two()) && S::ready_length() == length &&
                      holds(S::ready(), lap * length, length) && S::release();
            }
            ok &= wait([] { return !Tx::busy(); }) && S::laps() == 5u && S::overruns() == 0u && S::pending() == 0u && lap_ == length;
            for (size_t i = 0; i < 32u; ++i) {
                ok &= (i >= 8u && i < 24u) || to_[i] == untouched(i);
            }
            b.verdict("five blocks, one buffer then the other, whole and in order", ok);

            // A block held while the channel comes round to it.
            const auto far = [](uint16_t done) {
                const DmaProgress p = S::progress();
                return p.done == done && p.remaining == length - done;
            };
            ok = send(40, 3) && far(3) && send(43, 5) && S::pending() == 1u && !S::release() &&
                  S::pending() == 1u;
            b.verdict("a block nobody has taken is not released", ok);
            ok = S::ready() == two() && holds(two(), 40, length) && send(48, length) && S::pending() == 2u && S::stalled() &&
                 S::overruns() == 1u && S::running();
            ok &= send(56, length) && S::overruns() == 3u && lap_ == 0u && S::pending() == 2u;
            // Both torn already: from here on each block not handed over counts once.
            ok &= send(48, length) && S::overruns() == 4u && send(56, length) && S::overruns() == 5u;
            ok &= S::ready() == two() && !S::release() && S::ready() == one() && !S::release() && S::pending() == 0u && !S::stalled();
            b.verdict("a block held past its time is torn, counted, and its release says so", ok);
            ok = send(64, length) && S::ready() == one() && holds(one(), 64, length) && S::release() && S::overruns() == 5u &&
                 S::laps() == 11u;
            b.verdict("and the stream goes on, in step", ok);

            // Two blocks' ends at one entry.
            ok = S::start(*reinterpret_cast<uint8_t(*)[2u * length]>(one())) == Started::started && S::laps() == 0u && S::overruns() == 0u;
            ok &= send_unheard(80, 2u * length) && S::laps() == 2u && S::overruns() == 1u && S::pending() == 1u;
            ok &= S::ready() == two() && holds(two(), 80u + length, length) && S::release();
            b.verdict("a handler that finds both marks hands over the last block alone, and counts the other", ok);

            // Both marks with a block lent: it was written whole, unseen.
            ok = send(0, length) && S::ready() == one() && send_unheard(8, 2u * length) && S::laps() == 5u && S::overruns() == 3u && S::pending() == 1u && !S::release() && S::pending() == 0u;
            b.verdict("and a block it was lent meanwhile is torn", ok);

            restarts();
            ends();
        }
        quiet();
    }

    static void restarts() {
        auto& b = Desk::bench;
        using Started = DmaStreamStart;
        // A new stream while a block is out.
        bool ok = S::start(one(), two(), length) == Started::started && send(0, 2) && S::progress().done == 2u &&
                  S::progress().remaining == length - 2u && send(2, length - 2u) && S::ready() == one();
        const uint8_t epoch = S::epoch();
        ok &= S::start(one(), two(), length) == Started::started && S::epoch() == static_cast<uint8_t>(epoch + 1u) &&
              S::pending() == 0u && S::ready() == nullptr;
        ok &= send(8, length) && !S::release() && S::pending() == 1u && S::ready() == one() && holds(one(), 8, length) && S::release();
        b.verdict("a start voids the block lent before it, whose release pops nothing", ok);

        // Held until it was written over, then a new stream: its first block
        // is not the torn one.
        ok = S::start(one(), two(), length) == Started::started && send(0, length) && S::ready() == one() &&
             send(8, 2u * length) && S::overruns() != 0u;
        ok &= S::start(one(), two(), length) == Started::started && send(24, length) && S::ready() == one() &&
              holds(one(), 24, length) && S::release();
        b.verdict("and forgets that it was torn", ok);

        // A frame received with no channel to take it stands as a request.
        const auto stale = [] {
            S::stop();
            bool sent = Tx::start(out(100, 1)) && wait([] { return !Tx::busy() && Port::sent(); });
            pause(us(2));
            return sent;
        };
        ok = stale();
        const uint32_t entries = entries_;
        ok &= S::start(one(), two(), length) == Started::started && entries_ == entries && send(16, length) && S::ready() == one() &&
             holds(one(), 16, length) && S::release() && S::overruns() == 0u;
        b.verdict("a request that stood before the stream is not its first element, and interrupts nobody", ok);

        // Who could keep the channel from the bus: enabled, with no request of
        // its own, it takes nothing, but it could have.
        const auto beside = [](auto channel, uint8_t level) {
            using Ch = decltype(channel);
            Transfer t = words(8);
            t.config.memory_to_memory = false;
            t.config.priority = static_cast<typename C::DmaPriority>(level);
            return Ch::Of::load(t);
        };
        using Below = typename Block::template Of1<1>;
        using Above = typename Block::template Of1<4>;
        S::stop();
        ok = beside(Below{}, 3) && S::start(one(), two(), length) == Started::request_undecided && !S::running() && !RxCh::enabled();
        b.verdict("beside a channel that could have won the bus, whether one stood is not known", ok);
        ok = stale() && S::start(one(), two(), length) == Started::started && send(24, length) && S::ready() == one() &&
             holds(one(), 24, length);
        b.verdict("one that was taken is", ok);
        Below::Of::stop();
        S::stop();
        ok = beside(Below{}, 2) && beside(Above{}, 3) && S::start(one(), two(), length) == Started::started;
        Below::Of::stop();
        Above::Of::stop();
        ok &= S::arm(Port::rx(), C::dma_level_copy) && beside(Above{}, 1) &&
              S::start(one(), two(), length) == Started::request_undecided;
        Above::Of::stop();
        ok &= S::start(one(), two(), length) == Started::started && (RxCh::control() & Ccr::pl) == 0u;
        b.verdict("a lower level, or the same on a higher number, could not", ok);
        ok = S::running() && S::arm(Port::rx()) && !S::running() && !RxCh::enabled();
        b.verdict("a new arm() ends the stream", ok);
    }

    static void ends() {
        auto& b = Desk::bench;
        using Started = DmaStreamStart;
        const uint32_t faults = S::faults();
        bool ok = S::start(one(), two(), length) == Started::started && send(0, length + 2u) && S::ready() == one();
        S::stop();
        ok &= !S::running() && !RxCh::enabled() && S::pending() == 1u && S::ready() == one() && S::release() && S::faults() == faults &&
              S::complete(S::flag_marks) == 0u && S::laps() == 1u;
        b.verdict("stop(): the channel down, and what was handed over still to be released", ok);
        ok = S::start(one(), two(), length) == Started::started && S::abandon() && !S::running() && !RxCh::enabled() &&
             S::faults() == faults + 1u && !S::abandon() && S::faults() == faults + 1u;
        b.verdict("abandon() counts a fault, once, and starts nothing", ok);
        ok = S::arm(const_cast<volatile void*>(Desk::reserved())) && S::start(one(), two(), length) == Started::started &&
             Tx::start(out(0, 1)) && wait([] { return !S::running(); }) && S::faults() == faults + 2u && S::pending() == 0u &&
             !RxCh::enabled();
        if constexpr (C::dma_tells_running) {
            ok &= !Desk::template told<1, rx_channel>();
        }
        b.verdict("an error: no longer running, and no block", ok);
        S::clear_faults();
        S::stop();
        (void)wait([] { return Port::sent() && !Tx::busy(); });
        Port::drain();
        b.verdict("clear_faults()", S::faults() == 0u);
    }

    // =============================================================================
    // x: a hole that raises nothing
    // =============================================================================

    static void silence() {
        if constexpr (requires { Desk::silent(); }) {
            auto& b = Desk::bench;
            quiet();
            Transfer t = words(8);
            t.peripheral = Desk::silent();
            bool ok = One::load(t) && wait([] { return One::flags() != 0u && One::count() == 0u; }) &&
                      One::flags() == (DmaFlag::complete | DmaFlag::half | DmaFlag::global) && One::enabled();
            fence();
            for (size_t i = 32; i < 40u; ++i) {
                ok &= to_[i] == untouched(i);
            }
            say("the first word read: ", hex(*at_word()));
            b.verdict("read, it ends as any block does, no error", ok);
            quiet();
            t = words(8);
            t.memory = Desk::silent();
            ok = One::load(t) && wait([] { return One::flags() != 0u && One::count() == 0u; }) &&
                 One::flags() == (DmaFlag::complete | DmaFlag::half | DmaFlag::global) && copied(0, 0);
            b.verdict("written, the same, and nothing of ours moves", ok);
        }
        quiet();
    }
    static uint32_t* at_word() { return Block::template at<uint32_t>(to_); }

    // =============================================================================
    // y: the core's sleep
    // =============================================================================

    /// A copy of half a tick, one cell onto another at six cycles an item (the
    /// controller's own figure on every one of these parts), begun as a tick
    /// begins, the program idling to the copy's own interrupt. Where the DMA
    /// stops while the core sleeps, an idle() that slept over it would come
    /// back at the next tick with the copy still to do.
    static void asleep() {
        if constexpr (requires { typename Desk::Sleeper; }) {
            using Sleeper = typename Desk::Sleeper;
            auto& b = Desk::bench;
            constexpr uint32_t items = std::min<uint32_t>(Sleeper::tick / 12u, 0xFFFFu);
            quiet();
            vector_ = &on_copy;
            use_isr_ = false;
            Transfer t = words(1);
            const auto now = Sleeper::ticks();
            while (Sleeper::ticks() == now) {
            }
            const uint32_t t0 = Desk::cycles();
            t.count = static_cast<uint16_t>(items);
            t.config.peripheral_increment = false;
            t.config.memory_increment = false;
            bool ok = CopyCh::prepare(t);
            CopyCh::arm(DmaFlag::complete, true);
            C::Interrupts::enable(CopyCh::irq());
            ok &= CopyCh::enable(true);
            while (Desk::cycles() - t0 < 4u * Sleeper::tick) {
                typename C::Guard guard;
                if (entries_ != 0u) {
                    break;
                }
                Sleeper::idle();
            }
            const uint32_t took = Desk::cycles() - t0;
            say(items, " items in ", took, " cycles, a tick being ", Sleeper::tick);
            b.verdict("the block ends within the tick it began in", ok && entries_ == 1u && took < Sleeper::tick && copied(0, 4));

            if constexpr (Sleeper::stays_awake) {
                quiet();
                t = words(1);
                t.config.memory_to_memory = false;
                t.config.circular = true;
                ok = One::load(t);
                // An idle() that sleeps comes back at an interrupt: the tick's,
                // and the console's while a line drains, twelve bytes a
                // millisecond at 115200 baud.
                constexpr uint32_t ticks = 4;
                uint32_t turns = 0;
                const auto from = Sleeper::ticks();
                while (Sleeper::ticks() - from < ticks) {
                    typename C::Guard guard;
                    Sleeper::idle();
                    ++turns;
                }
                b.verdict("a ring that waits for a request holds the program awake", ok && turns > 2u * ticks * 13u);
            }
            quiet();
        }
    }
};

} // namespace brio
