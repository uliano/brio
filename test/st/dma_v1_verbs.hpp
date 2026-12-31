/*
 * dma_v1_verbs.hpp
 *
 * Every verb of the names a family's dma.hpp gives to the drivers of ST's
 * basic DMA and DMAMUX, version 1, instantiated: what a family's compile unit
 * (test/family_<family>/dma.cpp) includes after its dma.hpp. Nothing here
 * runs.
 */

#pragma once

#include <stdint.h>

#include <span>
#include <utility>

#include "util/block_stream.hpp"
#include "util/ring.hpp"
#include "util/stream.hpp"

using namespace brio;

// ---- the widths ------------------------------------------------------------
static_assert(dma_width_of<uint8_t>() == DmaWidth::byte);
static_assert(dma_width_of<uint16_t>() == DmaWidth::half);
static_assert(dma_width_of<uint32_t>() == DmaWidth::word);
static_assert(dma_width_bytes(DmaWidth::byte) == 1);
static_assert(dma_width_bytes(DmaWidth::half) == 2);
static_assert(dma_width_bytes(DmaWidth::word) == 4);

// 10.4.5's own rule, said three times in the chapter and enforced once here.
static_assert(!dma_channel_config_valid({.circular = true, .memory_to_memory = true}));
static_assert(dma_channel_config_valid({.circular = true}));
static_assert(dma_channel_config_valid({.memory_to_memory = true}));

// ES0548 2.4.1 made structural: the global flag is not in the clearable set.
static_assert((DmaFlag::all & DmaFlag::global) == 0u,
              "DmaFlag::all must not contain GIFx - clearing it is the erratum");

// ---- every channel of every present controller ------------------------------
namespace {

volatile uint32_t sink;
uint8_t bytes[8];
volatile uint8_t rx_bytes[2][8];
uint16_t halves[8];
volatile uint16_t rx_halves[2][8];
uint32_t words[8];
volatile uint32_t rx_words[2][8];
// The receive engine's circular shape at its three beats: a ring's
// storage each, power-of-two long for the consumer view over it.
uint8_t ring_bytes[16];
uint16_t ring_halves[16];
uint32_t ring_words[16];

template <uint8_t n, uint8_t ch>
void one_channel() {
    using C = DmaChannel<n, ch>;
    static_assert(C::index == ch);
    static_assert(C::controller == n);
    static_assert(C::mux_channel < dmamux_channels());
    (void)C::regs();
    (void)C::irq();
    (void)C::enabled();
    (void)C::enable(false);
    (void)C::configure({});
    (void)C::control();
    (void)C::circular();
    (void)C::memory_to_memory();
    (void)C::set_count(4);
    (void)C::count();
    C::set_peripheral(&sink);
    C::set_memory(bytes);
    (void)C::load(DmaTransfer{.peripheral = &sink, .memory = bytes, .count = 4});
    (void)C::prepare(DmaTransfer{.peripheral = &sink, .memory = bytes, .count = 4});
    (void)C::flags();
    (void)C::flag(DmaFlag::complete);
    C::clear(DmaFlag::all);
    C::arm(DmaFlag::all, true);
    (void)C::armed();
    (void)C::isr();
    (void)C::progress(4);
    C::stop();
}

template <uint8_t n, uint8_t... chs>
void channels_of(std::integer_sequence<uint8_t, chs...>) {
    (one_channel<n, static_cast<uint8_t>(chs + 1u)>(), ...);
}

template <uint8_t n>
void one_controller() {
    using D = Dma<n>;
    static_assert(D::channels == dma_channels(n));
    (void)D::regs();
    D::bus_clock(true);
    (void)D::bus_clock();
    D::reset();
    (void)D::flags();
    (void)D::irq(1);
    channels_of<n>(std::make_integer_sequence<uint8_t, dma_channels(n)>{});
}

template <uint8_t x>
void one_generator() {
    using G = DmaMuxGenerator<x>;
    static_assert(G::request_id == x + 1u);
    (void)static_cast<uint32_t>(G::rgcr());
    (void)G::configure(dmamux_trigger_exti(0), DmaMuxEdge::both, 2);
    G::enable(true);
    (void)G::enabled();
    G::overrun_interrupt(true);
    (void)G::overrun();
    G::clear_overrun();
    G::release();
}

void the_multiplexer() {
    static_assert(DmaMux::channels == dmamux_channels());
    static_assert(DmaMux::generators == 4);
    (void)DmaMux::request(0, 5);
    (void)DmaMux::request(0);
    (void)DmaMux::request_synchronized(
        0, 5, DmaMuxSync{.input = dmamux_trigger_exti(3), .edge = DmaMuxEdge::rising});
    (void)DmaMux::request_counted(0, 5, 4);
    (void)DmaMux::release(0);
    (void)DmaMux::overruns();
    (void)DmaMux::overrun(0);
    DmaMux::clear_overrun(1u);
    one_generator<0>();
    one_generator<1>();
    one_generator<2>();
    one_generator<3>();
    // Table 56, both halves of it.
    static_assert(dmamux_trigger_exti(15) == 15);
    static_assert(dmamux_trigger_event(0) == 16);
    static_assert(dmamux_trigger_event(3) == 19);
}

/// The four engines at one width, on one channel. Every verb touched, so
/// a template that does not compile is caught here and not at a bench.
template <uint8_t n, uint8_t ch, typename Elem, typename Buf>
void engines_at(Elem* table, Buf* a, Buf* b) {
    using Tx = DmaTxEngine<n, ch, Elem>;
    using Rx = DmaRxEngine<n, ch, Elem>;
    using Loop = DmaLoopEngine<n, ch, Elem>;
    using Pong = DmaPingPongEngine<n, ch, Elem>;

    static_assert(Tx::width == dma_width_of<Elem>());
    static_assert(BlockPlayer<Loop>, "DmaLoopEngine must satisfy util's BlockPlayer");
    static_assert(BlockSource<Pong>, "DmaPingPongEngine must satisfy util's BlockSource");
    static_assert(!BlockSource<Loop>, "a player is not a source");
    static_assert(!BlockPlayer<Tx>, "a byte-transport engine is neither");
    static_assert(!BlockSource<Tx>);
    static_assert(!BlockSource<Rx>, "an RX engine hands over no BLOCK - it is asked");

    Tx::arm(&sink, 51);
    (void)Tx::start(std::span<const Elem>(table, 4));
    (void)Tx::start(std::span<const uint8_t>(bytes, 4));
    (void)Tx::start_fixed(table, 4);
    if (Tx::claim() && !Tx::launch(std::span<const Elem>(table, 4))) {
        Tx::unclaim();
    }
    Tx::mark_busy();
    (void)Tx::launch(std::span<const Elem>(table, 4));
    (void)Tx::service();
    (void)Tx::complete();
    (void)Tx::busy();
    (void)Tx::in_flight();
    (void)Tx::progress();
    (void)Tx::abandon();
    (void)Tx::faults();
    Tx::clear_faults();
    Tx::stop();

    Rx::arm(&sink, 50, DmaPriority::high, DmaIrq::error_only);
    (void)Rx::start(std::span<Elem>(table, 4));
    (void)Rx::start(std::span<uint8_t>(bytes, 4));
    (void)Rx::start_discard(table, 4);
    (void)Rx::idle();
    (void)Rx::take();
    (void)Rx::full();
    (void)Rx::capacity();
    (void)Rx::taken();
    (void)Rx::service();
    (void)Rx::abandon();
    (void)Rx::faults();
    Rx::stop();

    Loop::arm(&sink, 31);
    (void)Loop::start(table, 4);
    (void)Loop::complete();
    Loop::fail();
    (void)Loop::laps();
    (void)Loop::faults();
    (void)Loop::running();
    (void)Loop::length();
    (void)Loop::progress();
    (void)Loop::service();
    (void)Loop::abandon();
    Loop::clear_faults();
    Loop::stop();

    Pong::arm(&sink, 37);
    (void)Pong::start(a, b, 4);
    (void)Pong::complete();
    Pong::fail();
    (void)Pong::ready();
    (void)Pong::ready_length();
    (void)Pong::release();
    (void)Pong::laps();
    (void)Pong::overruns();
    (void)Pong::stalled();
    (void)Pong::running();
    (void)Pong::pending();
    (void)Pong::progress();
    (void)Pong::service();
    (void)Pong::abandon();
    (void)Pong::faults();
    Pong::clear_faults();
    Pong::stop();
}

/// The receive engine's CIRCULAR shape over a ring's whole storage, and
/// the consumer view util/ring.hpp builds over it: the engine is the
/// view's RingCounter, and with a byte ring the view is a SpanSource.
template <uint8_t n, uint8_t ch, typename Elem, auto& ring>
void circular_receive() {
    using Rx = DmaRxEngine<n, ch, Elem>;
    using View = HardwareRing<ring, Rx>;
    static_assert(RingCounter<Rx>, "the receive engine counts a ring's producer");
    static_assert(View::size == 16u && View::capacity() == 15u);
    static_assert(SpanSource<View> == (sizeof(typename View::element) == 1u),
                  "a byte ring is a SpanSource; a wider one hands out beats");

    Rx::arm(&sink, 50, ring, DmaPriority::medium);
    (void)Rx::start();
    (void)Rx::remaining();
    (void)Rx::laps();
    (void)Rx::complete();
    (void)Rx::idle();
    (void)Rx::service();
    (void)View::read_span();
    (void)View::consume(1);
    (void)View::pop();
    (void)View::count();
    (void)View::empty();
    (void)View::overruns();
    View::clear_overruns();
    View::clear();
    (void)Rx::start(std::span(&ring[0], 4));   // a one-shot run on the same binding
    (void)Rx::abandon();
    Rx::stop();
}

/// The memory-to-memory engine: every width both ways, both completions.
template <uint8_t n, uint8_t ch>
void copy_engine() {
    using Copy = DmaCopyEngine<n, ch>;
    static_assert(Copy::present && Copy::controller == n && Copy::channel == ch);
    Copy::arm();
    Copy::arm(DmaPriority::very_high, DmaIrq::error_only);
    (void)Copy::copy(bytes, bytes + 4, 4);
    (void)Copy::copy(halves, halves + 4, 4);
    (void)Copy::copy(words, words + 4, 4);
    (void)Copy::fill(bytes, bytes + 7, 4);
    (void)Copy::fill(halves, halves + 7, 4);
    (void)Copy::fill(words, words + 7, 4);
    (void)Copy::busy();
    (void)Copy::service();
    (void)Copy::complete();
    (void)Copy::poll();
    (void)Copy::progress();
    (void)Copy::abandon();
    (void)Copy::faults();
    Copy::clear_faults();
    Copy::stop();
}

} // namespace
