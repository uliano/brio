// The suites of the DMA on a CH32 (test/wch/dma_engines_suite.hpp, and in it
// test/st/bdma_v1_suite.hpp) on a PC chip with
// two controllers, the second of eleven channels, as a CH32V303 has (brio/host/sim_dma_wch.hpp): the
// letters a board runs, under cores of different speeds. A letter must pass on
// all of them, and the driver must break no rule of the manual on the way.

#define DOCTEST_CONFIG_IMPLEMENT_WITH_MAIN
#include <doctest.h>

#include "../wch/sim_dma_desk.hpp"

using namespace brio;

using Desk = SimWchDmaDesk<true>;
using Suite = WchDmaSuite<Desk>;

TEST_CASE("the DMA's suites on a PC chip laid out as a CH32") { sim_run_letters<Desk, Suite>(); }

// =============================================================================
// What only a simulator can stage: a mark at every instant of a verb
// =============================================================================

namespace {

using Chip = SimWchDmaChip<true>;
using Port = Desk::Port;
using Regs = BdmaV1Regs;
using Tx = WchDmaTxEngine<Chip, 1, 3, uint16_t>;
using TxCh = BdmaV1Channel<Chip, 1, 3>;
using Source = WchDmaCircularSource<Chip, 1, 2, uint8_t>;
using SourceCh = BdmaV1Channel<Chip, 1, 2>;
using Copy = WchDmaCopyEngine<Chip, 1, 7>;
using CopyCh = BdmaV1Channel<Chip, 1, 7>;

constexpr uint16_t length = 4;
std::array<uint8_t, 96> out;
alignas(8) std::array<uint8_t, 2u * length> run;
unsigned ends = 0;

bool clean() {
    const auto broken = SimBus::take_breaches();
    INFO(sim_joined(broken));
    CHECK(broken.empty());
    return broken.empty();
}
void body() {
    if ((Tx::service() & Tx::flag_complete) != 0u) {
        ends += Tx::complete() != 0u;
    }
    if (const uint8_t marks = Source::service() & Source::flag_marks; marks != 0u) {
        (void)Source::complete(marks);
    }
}
void begin(uint16_t bytes) {
    Desk::power({.access = 3}, {.beat = 2}, &body);
    ends = 0;
    for (size_t i = 0; i < out.size(); ++i) {
        out[i] = static_cast<uint8_t>(i + 1u);
    }
    run.fill(0);
    REQUIRE(Port::open(16));
    Port::ask_rx(true);
    Port::ask_tx(true);
    REQUIRE(Tx::arm(Port::tx()));
    REQUIRE(Source::arm(Port::rx()));
    REQUIRE(Source::start(run.data(), run.data() + length, length) == DmaStreamStart::started);
    REQUIRE(Tx::start(out.data(), bytes));
}

} // namespace

TEST_CASE("a block whose release() is true was whole while it was held, whenever that was") {
    unsigned whole = 0;
    unsigned torn = 0;
    for (uint32_t held = 0; held < 2'600u; held += 7u) {   // to four blocks of four frames of 160
        begin(static_cast<uint16_t>(out.size()));
        uint8_t last = 0;
        while (Tx::busy()) {
            const volatile uint8_t* const b = Source::ready();
            if (b == nullptr) {
                SimBus::idle();
                continue;
            }
            std::array<uint8_t, length> first;
            for (size_t i = 0; i < length; ++i) {
                first[i] = b[i];
            }
            SimBus::advance(held);
            bool same = true;
            for (size_t i = 0; i < length; ++i) {
                same &= b[i] == first[i];
            }
            if (!Source::release()) {
                ++torn;
                continue;
            }
            ++whole;
            CHECK_MESSAGE(same, "held ", held);
            // A block of the stream, later than the last: never the same twice.
            CHECK_MESSAGE((first[0] % length == 1u && first[0] > last), "held ", held);
            for (size_t i = 1; i < length; ++i) {
                CHECK(first[i] == first[0] + i);
            }
            last = first[0];
        }
        CHECK((Source::overruns() == 0u || held > 400u));
        clean();
    }
    CHECK(whole > 0u);
    CHECK(torn > 0u);
}

TEST_CASE("the source's stop() against a mark, at every instant: no block handed over after it") {
    unsigned handed = 0;
    for (uint32_t at = 0; at < 1'400u; ++at) {
        begin(16);
        SimBus::advance(at);
        const uint8_t before = Source::pending();
        Source::stop();
        const uint8_t after = Source::pending();
        CHECK((after == before || after == before + 1u));
        CHECK_FALSE(Source::running());
        CHECK_FALSE(SourceCh::enabled());
        CHECK_FALSE(Chip::dma_told<1, 2>());
        SimBus::advance(1'000);
        CHECK(Source::pending() == after);
        handed += after;
        clean();
    }
    CHECK(handed > 0u);
}

TEST_CASE("the table is told of each start and each end, abandon() against the completion at every instant") {
    for (uint32_t at = 0; at < 420u; ++at) {
        begin(3);
        SimBus::advance(at);
        (void)Tx::abandon();
        CHECK_MESSAGE((!Chip::dma_told<1, 3>()), "at ", at);
        CHECK(!TxCh::enabled());
        REQUIRE(Tx::start(out.data(), 2));
        CHECK(Chip::dma_told<1, 3>());
        SimBus::advance(600);
        CHECK(!Chip::dma_told<1, 3>());
        clean();
    }
}

TEST_CASE("the copy's end, polled with its interrupt armed: taken once, by the vector or by busy()") {
    unsigned polled = 0;
    static unsigned taken;
    for (uint32_t latency = 0; latency < 60u; ++latency) {
        Desk::power({.access = 3, .latency = latency}, {.beat = 2}, [] { taken += Copy::service() != 0u; });
        taken = 0;
        Copy::clear_faults();
        Copy::arm();
        REQUIRE(Copy::copy(run.data(), static_cast<const uint8_t*>(out.data()), 8));
        while (Copy::busy()) {
            SimBus::idle();
        }
        SimBus::advance(200);
        CHECK(taken <= 1u);
        polled += taken == 0u;
        CHECK(CopyCh::flags() == (DmaFlag::half | DmaFlag::global));
        CHECK(!Chip::dma_told<1, 7>());
        CHECK(Copy::faults() == 0u);
        CHECK(!Copy::abandon());
        clean();
    }
    CHECK(polled > 0u);
    CHECK(polled < 60u);
}

TEST_CASE("the copy with no interrupt: busy() ends it once, at every instant") {
    for (uint32_t at = 0; at < 200u; ++at) {
        Desk::power({.access = 3}, {.beat = 2}, &body);
        Copy::clear_faults();
        Copy::arm(Chip::dma_level_copy, false);
        REQUIRE(Copy::copy(run.data(), static_cast<const uint8_t*>(out.data()), 8));
        SimBus::advance(at);
        CHECK(Chip::dma_told<1, 7>());   // nobody has looked
        while (Copy::busy()) {
            SimBus::idle();
        }
        CHECK(!Chip::dma_told<1, 7>());
        CHECK(CopyCh::count() == 0u);
        CHECK(Copy::faults() == 0u);
        CHECK(!Copy::abandon());
        clean();
    }
}

TEST_CASE("the handler's half with the interrupts masked: a register's change and no more") {
    constexpr uint32_t access = 10;
    Desk::power({.access = access}, {.beat = 2}, &body);
    REQUIRE(Port::open(16));
    REQUIRE(Source::arm(Port::rx()));
    REQUIRE(Source::start(run.data(), run.data() + length, length) == DmaStreamStart::started);
    REQUIRE(Source::abandon());
    REQUIRE(Tx::arm(Port::tx()));
    REQUIRE(Tx::start(out.data(), 8));
    REQUIRE(Tx::abandon());
    CHECK(SimBus::masked_most() <= 2u * access);
}

// =============================================================================
// The model itself: that it reports what it says it reports
// =============================================================================

TEST_CASE("the model reports what a CH32 asks beside the manual's rules") {
    using Ccr = Regs::Ccr;
    Desk::power({}, {.beat = 2}, [] {});
    const auto broken = [] { return !SimBus::take_breaches().empty(); };
    Chip::dma_clock<1>(true);
    Chip::dma_clock<2>(true);
    auto& r = Chip::dma_regs<1>().channel[0];
    r.CPAR = Chip::dma_address(Desk::across() - 16);
    r.CMAR = Chip::dma_address(run.data());
    r.CNDTR = 8;
    CHECK_FALSE(broken());
    r.CCR = Ccr::mem2mem | Ccr::pinc | Ccr::psize.of(2) | Ccr::en;
    CHECK(broken());   // the table was not told
    SimBus::advance(100);
    CHECK(broken());   // and the block ran across the page's end

    // The channels past the eighth keep the rules of the others.
    Chip::dma_running<2, 9>(true);
    auto& far = Chip::DmaApart<2, 9>::regs();
    far.CPAR = Chip::dma_address(out.data());
    far.CMAR = Chip::dma_address(run.data());
    far.CNDTR = 4;
    far.CCR = Ccr::minc | Ccr::en;
    CHECK_FALSE(broken());
    far.CNDTR = 3;
    CHECK(broken());
    CHECK(static_cast<uint32_t>(far.CNDTR) == 4u);
}
