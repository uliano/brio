// The suite of the CH32's SPI (test/wch/spi_v1_suite.hpp) on the model of each
// die that differs (brio/host/sim_wch_spi_v1.hpp), under cores of different
// speeds, in every order; then the questions a board cannot put: every
// instant of a race, a select that rings, what the model itself reports.

#define DOCTEST_CONFIG_IMPLEMENT_WITH_MAIN
#include <doctest.h>

#include "../wch/sim_spi_desk.hpp"

using namespace brio;

namespace {

template <typename Desk>
const std::vector<SimLetter>& letters() {
    if (Desk::bench.letters().empty()) {
        WchSpiV1Suite<Desk>::letters();
    }
    return Desk::bench.letters();
}

template <typename Desk>
void whole_suite(size_t cores) {
    for (const SimLetter& l : letters<Desk>()) {
        for (size_t i = 0; i < cores; ++i) {
            const SimCore& core = sim_cores[i];
            const std::string name = std::string("[") + l.key + "] " + l.title + ", on a core: " + core.name;
            SUBCASE(name.c_str()) {
                Desk::template power<WchSpiV1Suite<Desk>>(core.pace, core.dma);
                (void)sim_exact<Desk>(l);
                // A letter gives back what it took: the next one counts on it.
                CHECK(StLine<typename Desk::Chip::Chip, Desk::Chip::template irq<1>()>::users() == 0u);
            }
        }
    }
}

using V006 = SimWchSpiDesk<SimWchPart::v006>;
using V003 = SimWchSpiDesk<SimWchPart::v003>;
using X035 = SimWchSpiDesk<SimWchPart::x035>;
using V303 = SimWchSpiDesk<SimWchPart::v303>;

} // namespace

TEST_CASE("the suite on a CH32V006's SPI") { whole_suite<V006>(4); }
TEST_CASE("the suite on a CH32V003's SPI") { whole_suite<V003>(2); }
TEST_CASE("the suite on a CH32X035's SPI") { whole_suite<X035>(4); }
TEST_CASE("the suite on a CH32V303's SPI1") { whole_suite<V303>(4); }

TEST_CASE("the letters behind one another, no reset between: twice, last to first, each behind each") {
    // The rates are left out for their length; they stand on their own above.
    (void)letters<X035>();
    const std::string wrong = letter_orders(
        X035::bench, [] { X035::power<WchSpiV1Suite<X035>>(sim_cores[1].pace, sim_cores[1].dma); }, "r");
    CHECK_MESSAGE(wrong.empty(), wrong);
}

TEST_CASE("last to first and again, on the other dies") {
    const auto twice = []<typename Desk>() {
        const auto& all = letters<Desk>();
        Desk::template power<WchSpiV1Suite<Desk>>(sim_cores[1].pace, sim_cores[1].dma);
        for (int again = 0; again < 2; ++again) {
            for (auto l = all.rbegin(); l != all.rend(); ++l) {
                (void)sim_exact<Desk>(*l);
            }
        }
    };
    twice.operator()<V006>();
    twice.operator()<V003>();
    twice.operator()<V303>();
}

TEST_CASE("the suite on a desk with no engines: two letters say so") {
    using Desk = SimWchSpiPlainDesk<SimWchPart::v006>;
    unsigned skipped = 0;
    for (const SimLetter& l : letters<Desk>()) {
        if (l.key != 'r') {
            Desk::power<WchSpiV1Suite<Desk>>(sim_cores[1].pace);
            skipped += sim_exact<Desk>(l).skipped;
        }
    }
    CHECK(skipped == 2u);
}

TEST_CASE("a client under a select that rings: one look in so many reads it high") {
    // Measured, CH32V203C8T6: the pad reads high for a look inside a frame.
    for (const uint32_t every : {5u, 11u, 40u}) {
        for (const SimLetter& l : letters<V303>()) {
            if (l.key == 'm' || l.key == 'n' || l.key == 'o') {
                CAPTURE(every);
                V303::power<WchSpiV1Suite<V303>>(sim_cores[1].pace);
                V303::Chip::glitch_every = every;
                (void)sim_exact<V303>(l);
            }
        }
    }
}

namespace {

// The rest puts its own questions to the driver, on the CH32X035's machine
// unless it says otherwise.

template <typename Desk>
struct Bench {
    using C = typename Desk::Chip;
    using S = WchSpiV1<C, 1>;
    using Host = WchSpiV1Host<C, 1, Desk::pins>;
    using DmaHost = WchSpiV1Host<C, 1, Desk::pins, typename Desk::Tx, typename Desk::Rx>;
    using Client = WchSpiV1Client<C, 1, Desk::pins>;
    using Cs = typename C::template Pad<Desk::cs>;
    using Dc = typename C::template Pad<Desk::dc>;

    static inline std::array<uint8_t, 16> out{};
    static inline std::array<uint8_t, 16> in{};
    static inline unsigned ends = 0;
    static inline void (*on_timer)() = nullptr;

    static void spi_isr() { ends += DmaHost::error_isr() ? 1u : 0u; }
    static void dma_isr() { ends += DmaHost::dma_isr() ? 1u : 0u; }
    static void hand() {
        if (on_timer != nullptr) {
            on_timer();
        }
    }

    static void power(uint32_t access = 3) {
        Desk::template power<Bench>({.access = access}, {.beat = 2});
        ends = 0;
        on_timer = nullptr;
        Cs::output(true);
        Dc::output(true);
        for (uint8_t i = 0; i < out.size(); ++i) {
            out[i] = static_cast<uint8_t>(0x91u + 29u * i);
        }
        in.fill(0);
    }

    template <typename Task>
    static typename Task::Request request(SpiEngine e, uint16_t len = 8, uint8_t cmd = 2) {
        typename Task::Request r{};
        r.cs = Cs::ref();
        r.dc = Dc::ref();
        r.cmd = lend<Lease::reply>(static_cast<const uint8_t*>(out.data()));
        r.tx = lend<Lease::reply>(static_cast<const uint8_t*>(out.data()));
        r.rx = lend<Lease::reply>(in.data());
        r.len = len;
        r.cmd_len = cmd;
        r.engine = e;
        r.clock = WchSpiV1Clock::div8;
        return r;
    }
    static bool lines_high() { return SimPads::level(Desk::cs.name()) && SimPads::level(Desk::dc.name()); }

    /// A request on the engines and one in the loop, both exact.
    static bool well() {
        for (const SpiEngine e : {SpiEngine::dma, SpiEngine::polled}) {
            in.fill(0);
            ends = 0;
            const SpiStart went = DmaHost::start(request<DmaHost>(e, 16));
            for (int k = 0; k < 10'000 && !went.ended && ends == 0u; ++k) {
                SimBus::idle();
            }
            if (DmaHost::status() != spi_ok || in != out || !lines_high() || ends != (e == SpiEngine::dma ? 1u : 0u)) {
                return false;
            }
        }
        return true;
    }
};

bool clean() {
    const auto broken = SimBus::take_breaches();
    INFO("breaches:\n" << sim_lines(broken));
    CHECK(broken.empty());
    return broken.empty();
}

/// How many rules of the model `f` breaks.
template <typename F>
size_t broken_by(F f) {
    (void)SimBus::take_breaches();
    f();
    return SimBus::take_breaches().size();
}

using B = Bench<X035>;

} // namespace

TEST_CASE("recover(), fail_over() and release() under a block, at every instant of it") {
    enum class Cut { recover, fail_over, release };
    for (const Cut cut : {Cut::recover, Cut::fail_over, Cut::release}) {
        unsigned under = 0;
        unsigned after = 0;
        for (uint32_t at = 0; at < 1'400u; at += 5u) {
            CAPTURE(static_cast<int>(cut));
            CAPTURE(at);
            B::power();
            REQUIRE(B::DmaHost::init(X035::clock));
            REQUIRE(!B::DmaHost::start(B::request<B::DmaHost>(SpiEngine::dma)).ended);
            SimBus::advance(at);
            const bool standing = B::ends == 0u;
            switch (cut) {
                case Cut::recover: CHECK(B::DmaHost::recover()); break;
                case Cut::fail_over: CHECK(B::DmaHost::fail_over(X035::Clock::hz)); break;
                case Cut::release: B::DmaHost::release(); break;
            }
            const unsigned told = B::ends;
            CHECK((told == 0u || !standing || cut != Cut::release || told == 1u));
            CHECK(B::lines_high());
            CHECK(!B::DmaHost::busy());
            // A block that had ended leaves its channel as the end left it.
            CHECK(((cut == Cut::fail_over && told != 0u) || X035::Rx::idle()));
            SimBus::advance(4'000);
            CHECK(B::ends == told);
            if (cut == Cut::fail_over) {
                // Told as lost exactly when no end was.
                CHECK(B::DmaHost::clock_lost() == (told == 0u));
            }
            under += told == 0u;
            after += told != 0u;
            if (cut == Cut::release) {
                REQUIRE(B::DmaHost::init(X035::clock));
            }
            CHECK(B::well());
            if (!clean()) {
                return;
            }
        }
        CHECK(under > 50u);
        CHECK(after > 5u);
    }
}

TEST_CASE("a fault at every instant of a block: one end, the next requests exact") {
    unsigned faults = 0;
    for (uint32_t at = 0; at < 1'400u; at += 7u) {
        CAPTURE(at);
        B::power();
        REQUIRE(B::DmaHost::init(X035::clock));
        REQUIRE(!B::DmaHost::start(B::request<B::DmaHost>(SpiEngine::dma)).ended);
        SimBus::advance(at);
        B::S::software_select(true);
        SimBus::advance(4'000);
        CHECK(B::ends == 1u);
        CHECK(B::lines_high());
        faults += B::DmaHost::status() == spi_dma_fault;
        if (B::DmaHost::status() == spi_ok) {
            // The cause came behind the end: the program's own to clear.
            B::S::software_select(false);
            CHECK(B::DmaHost::recover());
        }
        CHECK(B::well());
        clean();
    }
    CHECK(faults > 50u);
}

TEST_CASE("a checksum error left standing does not end a block, nor hold the line up") {
    B::power();
    REQUIRE(B::DmaHost::init(X035::clock));
    auto& r = B::S::regs();
    // One frame and a checksum that is not its own, by hand.
    B::DmaHost::prime(SpiMode::mode0, WchSpiV1Clock::div8);
    (void)B::S::disable();
    r.CTLR1 = r.CTLR1 | WchSpiV1Regs::Ctlr1::crcen;
    B::S::enable();
    SimPads::through_resistor(X035::pins.mosi.name());
    SimPads::drive(X035::pins.miso.name(), true);
    B::S::data(0x12);
    B::S::crc_next();
    SimBus::advance(1'000);
    REQUIRE(B::S::crc_error());
    SimPads::let_go(X035::pins.miso.name());
    (void)B::S::disable();
    r.CTLR1 = r.CTLR1 & ~WchSpiV1Regs::Ctlr1::crcen;
    B::S::enable();
    B::S::flush_rx();
    CHECK(B::well());
    CHECK(!B::S::crc_error());
    CHECK(SimBus::entries(B::S::irq) == 1u);
    clean();
}

TEST_CASE("an error's interrupt with no block standing is put down and answers nothing") {
    B::power();
    REQUIRE(B::DmaHost::init(X035::clock));
    B::S::error_interrupt(true);
    B::S::software_select(true);
    SimBus::advance(500);
    CHECK(B::ends == 0u);
    CHECK(SimBus::entries(B::S::irq) == 1u);
    CHECK((static_cast<uint32_t>(B::S::regs().CTLR2) & WchSpiV1Regs::Ctlr2::errie) == 0u);
    clean();
}

TEST_CASE("every verb of the register that holds the enables, against a vector that drops its own") {
    using Ctlr2 = WchSpiV1Regs::Ctlr2;
    using S = B::S;
    struct Verb {
        const char* name;
        void (*run)();
        uint32_t bits;
    };
    static constexpr Verb verbs[] = {
        {"error_interrupt", [] { S::error_interrupt(true); }, Ctlr2::errie},
        {"txe_interrupt", [] { S::txe_interrupt(false); }, 0},
        {"open_drain", [] { S::open_drain(true); }, Ctlr2::oden},
        {"dma_requests", [] { S::dma_requests(false, true); }, Ctlr2::rxdmaen},
        {"engine_requests", [] { S::engine_requests(false, true); }, Ctlr2::rxdmaen | Ctlr2::errie},
        {"configure", [] { (void)S::configure({.nss = WchSpiV1Nss::hardware_output}); }, Ctlr2::ssoe},
    };
    struct Vector {
        static void spi_isr() {}
        static void dma_isr() {}
        static void hand() {
            S::rxne_interrupt(false);
            SimBus::disable(X035::timer_line);
        }
    };
    for (const Verb& v : verbs) {
        for (uint32_t lead = 0; lead < 60u; ++lead) {
            CAPTURE(v.name);
            CAPTURE(lead);
            X035::power<Vector>({.access = 5, .entry = 4});
            S::bus_clock(true);
            S::rxne_interrupt(true);
            SimBus::advance(X035::hand_cycles - lead - SimBus::now());
            v.run();
            SimBus::advance(200);
            CHECK((static_cast<uint32_t>(S::regs().CTLR2)) == v.bits);
            clean();
        }
    }
}

TEST_CASE("what a verb masks is a register's change and no more") {
    constexpr uint32_t access = 10;
    B::power(access);
    REQUIRE(B::DmaHost::init(X035::clock));
    REQUIRE(B::well());
    // An unmasked access between: the bus adds up masked ones that touch.
    (void)B::S::configure({});
    SimBus::idle();
    B::S::error_interrupt(true);
    SimBus::idle();
    B::S::open_drain(true);
    CHECK(SimBus::masked_most() <= 2u * access);
}

TEST_CASE("a select's setup the clock cannot time: refused before anything moves, or as it begins") {
    B::power();
    REQUIRE(B::Host::init(X035::clock));
    auto r = B::request<B::Host>(SpiEngine::polled);
    r.cs_setup_us = 5;
    SimChip::refuse_waits = true;
    const uint32_t falls = SimPads::falls(X035::cs.name());
    const SpiStart never = B::Host::start(r);
    CHECK((never.ended && never.status == spi_rejected));
    CHECK(SimPads::falls(X035::cs.name()) == falls);

    // The same answer when it turns while the request begins, at any moment.
    for (const bool dma : {false, true}) {
        CAPTURE(dma);
        unsigned late = 0;
        for (uint32_t lead = 0; lead < 60u; ++lead) {
            CAPTURE(lead);
            B::power();
            REQUIRE(B::DmaHost::init(X035::clock));
            auto q = B::request<B::DmaHost>(dma ? SpiEngine::dma : SpiEngine::polled);
            q.cs_setup_us = 5;
            B::on_timer = [] { SimChip::refuse_waits = true; };
            SimBus::advance(X035::hand_cycles - lead - SimBus::now());
            const uint32_t before = B::S::Chip::model<1>().counts().frames;
            const SpiStart went = B::DmaHost::start(q);
            if (went.ended && went.status == spi_rejected) {
                late += SimPads::falls(X035::cs.name()) != 0u;
                CHECK(B::S::Chip::model<1>().counts().frames == before);
                CHECK(B::lines_high());
                CHECK(!B::DmaHost::busy());
            }
            SimBus::advance(4'000);
            B::on_timer = nullptr;
            CHECK(B::well());
            clean();
        }
        // A request that lost its setup with the select down is one refused.
        CHECK(late > 2u);
    }
}

TEST_CASE("a block that dies at any instant of a polled request: spi_stalled in time, the next exact") {
    B::power();
    REQUIRE(B::Host::init(X035::clock));
    const uint32_t t0 = SimBus::now();
    REQUIRE(B::Host::start(B::request<B::Host>(SpiEngine::polled)).status == spi_ok);
    const uint32_t healthy = static_cast<uint32_t>(SimBus::now() - t0);
    static unsigned ticks;
    unsigned stalls = 0;
    // `at` runs over the request from its start: the timer's first beats pass.
    for (uint32_t at = 0; at < healthy + 100u; at += 11u) {
        CAPTURE(at);
        B::power();
        REQUIRE(B::Host::init(X035::clock));
        ticks = ~0u;
        B::on_timer = [] {
            if (ticks-- == 0u) {
                B::S::reset();
            }
        };
        SimBus::advance(2u * X035::hand_cycles - at % X035::hand_cycles - 1u - SimBus::now());
        ticks = at / X035::hand_cycles;
        const uint64_t begun = SimBus::now();
        const SpiStart went = B::Host::start(B::request<B::Host>(SpiEngine::polled));
        const uint64_t took = SimBus::now() - begun;
        B::on_timer = nullptr;
        CHECK(went.ended);
        CHECK(B::lines_high());
        // Twice the frames' time and 256 polls, and a poll is a few accesses.
        CHECK(took < 40u * healthy);
        if (went.status == spi_ok) {
            continue;   // the reset came before the request or behind it
        }
        CHECK(went.status == spi_stalled);
        ++stalls;
        B::in.fill(0);
        CHECK(B::Host::start(B::request<B::Host>(SpiEngine::polled, 16)).status == spi_ok);
        CHECK(B::in == B::out);
        clean();
    }
    CHECK(stalls > 20u);
}

TEST_CASE("an instance on the slower bus: its reference, the core's clock, and a stall no sooner than its frames") {
    using V = Bench<V303>;
    using Host = WchSpiV1Host<V303::Chip, 2, V303::Chip::spi_pins(2, 0)>;
    V::power();
    REQUIRE(Host::init(V303::clock));
    CHECK(Host::reference_hz() == V303::Clock::hz / 2u);
    CHECK(Host::hclk_hz() == V303::Clock::hz);
    auto r = V::request<Host>(SpiEngine::polled, 16, 0);
    r.clock = WchSpiV1Clock::div256;
    Host::prime(r.mode, r.clock, r.bits);
    CHECK(Host::Resource::disable());
    const uint64_t t0 = SimBus::now();
    CHECK(Host::start(r).status == spi_stalled);
    // Sixteen frames of eight bits, two of the core's cycles for one of the bus.
    CHECK(SimBus::now() - t0 >= 16u * 8u * 256u * 2u);
    clean();
}

TEST_CASE("an init() refused over a client that stood lets the interrupt line go") {
    using V = Bench<V006>;
    using Line = StLine<V006::Chip::Chip, V006::Chip::irq<1>()>;
    V::power();
    CHECK(V::Client::init(V006::clock, {.mode = SpiMode::mode3}));
    V::Client::release();
    const auto others = Line::users();   // the types of the tests before this one
    CHECK(V::Client::init(V006::clock, {.mode = SpiMode::mode3}));
    CHECK(V::Client::init(V006::clock, {.mode = SpiMode::mode3}));
    CHECK(Line::users() == others + 1u);
    CHECK(!V::Client::init(V006::clock, {.mode = SpiMode::mode1}));
    CHECK(Line::users() == others);
    V::Client::release();
    CHECK(Line::users() == others);
    clean();
}

TEST_CASE("recover() puts back the column another type has moved") {
    using V = Bench<V303>;
    V::power();
    REQUIRE(V::DmaHost::init(V303::clock));
    REQUIRE(V::well());
    REQUIRE(V::S::remap(V303::pins.remap == 0u ? 1u : 0u));
    CHECK(V::DmaHost::recover());
    CHECK(V::well());
    V::DmaHost::release();   // the line's one count is every desk's
    clean();
}

TEST_CASE("the clock changes behind a mode fault, before its reset: followed") {
    B::power();
    REQUIRE(B::DmaHost::init(X035::clock));
    REQUIRE(!B::DmaHost::start(B::request<B::DmaHost>(SpiEngine::dma)).ended);
    SimBus::advance(300);
    B::S::software_select(true);
    SimBus::advance(4'000);
    REQUIRE(B::DmaHost::status() == spi_dma_fault);
    B::DmaHost::commit(X035::Clock::hz / 2u);
    CHECK(B::DmaHost::reference_hz() == X035::Clock::hz / 2u);
    CHECK(B::well());
    clean();
}

TEST_CASE("a client over what a host left in the block: nothing of it stands") {
    B::power();
    REQUIRE(B::Host::init(X035::clock, {.high_speed_read = true}));
    B::Host::prime(SpiMode::mode0, WchSpiV1Clock::div2);
    REQUIRE(B::S::high_speed_read());
    CHECK(B::Client::init(X035::clock));
    CHECK(!B::S::high_speed_read());
    // An answer no host has clocked out is not the next client's.
    B::Client::enable(0x11);
    REQUIRE(!B::Client::writable());
    CHECK(B::Client::init(X035::clock));
    CHECK(B::Client::writable());
    B::Client::release();
    clean();
}

TEST_CASE("the select rises with a frame's last edge: the frame is the run's, wherever the loop was") {
    using Sck = X035::Chip::Pad<X035::pins.sck>;
    using Select = X035::Chip::Pad<X035::pins.nss>;
    constexpr SpiMode mode = SpiMode::mode0;
    static unsigned edge;
    for (const bool both : {false, true}) {
        for (uint32_t at = 0; at < 200u; ++at) {
            CAPTURE(both);
            CAPTURE(at);
            B::power(1u + at % 10u);
            REQUIRE(B::Client::init(X035::clock, {.mode = mode, .drive_output = both}));
            (void)Sck::input(X035::Pull::down);
            (void)Select::input(X035::Pull::up);
            SimBus::advance(at);
            edge = 0;
            B::on_timer = [] {
                if (edge == 0u) {
                    Select::clear();
                } else if (edge <= 32u) {
                    if (edge % 2u != 0u) {
                        Sck::set();
                    } else {
                        Sck::clear();
                    }
                    if (edge == 31u) {   // the sixteenth bit is sampled here
                        Select::set();
                    }
                }
                ++edge;
            };
            std::array<uint8_t, 4> got{};
            const auto run = both ? B::Client::exchange(std::span<const uint8_t>(B::out.data(), 4),
                                                        std::span<uint8_t>(got), 1'000'000u)
                                  : B::Client::receive(std::span<uint8_t>(got), 1'000'000u);
            B::on_timer = nullptr;
            CHECK(run.count == 2u);
            CHECK(run.end == B::Client::RunEnd::closed);
        }
    }
}

TEST_CASE("a window that opens and closes behind an interrupt: the run that waits for it takes its frame") {
    using Sck = X035::Chip::Pad<X035::pins.sck>;
    using Select = X035::Chip::Pad<X035::pins.nss>;
    static bool done;
    for (const bool both : {false, true}) {
        CAPTURE(both);
        B::power(4);
        REQUIRE(B::Client::init(X035::clock, {.mode = SpiMode::mode0, .drive_output = both}));
        (void)Sck::input(X035::Pull::down);
        (void)Select::input(X035::Pull::up);
        done = false;
        B::on_timer = [] {
            if (done) {
                return;
            }
            done = true;
            Select::clear();
            for (uint8_t bit = 0; bit < 8u; ++bit) {
                SimBus::advance(64);
                Sck::set();
                SimBus::advance(64);
                Sck::clear();
            }
            SimBus::advance(64);
            Select::set();
        };
        std::array<uint8_t, 1> got{};
        const auto run = both ? B::Client::exchange(std::span<const uint8_t>(B::out.data(), 1),
                                                    std::span<uint8_t>(got), 50'000u)
                              : B::Client::receive(std::span<uint8_t>(got), 50'000u);
        B::on_timer = nullptr;
        CHECK(done);
        CHECK(run.count == 1u);
        CHECK(run.end == B::Client::RunEnd::complete);
    }
}

TEST_CASE("every frame in as the select rises: the run is complete, wherever the loop was") {
    // The select rises with the last sampling edge of a run's second and last
    // frame: some looks at the flag miss it and the look at the pad finds the
    // close.
    using Sck = X035::Chip::Pad<X035::pins.sck>;
    using Select = X035::Chip::Pad<X035::pins.nss>;
    static unsigned edge;
    for (const bool both : {false, true}) {
        for (uint32_t at = 0; at < 200u; ++at) {
            CAPTURE(both);
            CAPTURE(at);
            B::power(1u + at % 10u);
            REQUIRE(B::Client::init(X035::clock, {.mode = SpiMode::mode0, .drive_output = both}));
            (void)Sck::input(X035::Pull::down);
            (void)Select::input(X035::Pull::up);
            SimBus::advance(at);
            edge = 0;
            B::on_timer = [] {
                if (edge == 0u) {
                    Select::clear();
                } else if (edge <= 32u) {
                    if (edge % 2u != 0u) {
                        Sck::set();
                    } else {
                        Sck::clear();
                    }
                    if (edge == 31u) {   // the sixteenth bit is sampled here
                        Select::set();
                    }
                }
                ++edge;
            };
            std::array<uint8_t, 2> got{};
            const auto run = both ? B::Client::exchange(std::span<const uint8_t>(B::out.data(), 2),
                                                        std::span<uint8_t>(got), 1'000'000u)
                                  : B::Client::receive(std::span<uint8_t>(got), 1'000'000u);
            B::on_timer = nullptr;
            CHECK(run.count == 2u);
            CHECK(run.end == B::Client::RunEnd::complete);
        }
    }
}

TEST_CASE("a closed clock gate: nothing reaches the block, and the reset stays owed") {
    B::power();
    REQUIRE(B::DmaHost::init(X035::clock));
    REQUIRE(B::well());
    B::S::bus_clock(false);
    CHECK(!B::DmaHost::recover());
    CHECK(B::DmaHost::prepare(1) == ClockReady::ready);
    B::DmaHost::commit(X035::Clock::hz);
    clean();
    B::S::bus_clock(true);
    B::S::reset();
    CHECK(B::well());
    clean();
}

TEST_CASE("BSY falls earlier than the tail allows for: a read behind the write is exact all the same") {
    const auto read_behind = []<typename Desk>() {
        using D = Bench<Desk>;
        unsigned left = 0;
        for (uint32_t lead = 0; lead <= 16u; ++lead) {
            for (const SpiMode m : {SpiMode::mode0, SpiMode::mode3}) {
                for (const WchSpiV1Clock c : {WchSpiV1Clock::div2, WchSpiV1Clock::div64}) {
                    for (const uint8_t cmd : {uint8_t{1}, uint8_t{2}, uint8_t{3}, uint8_t{7}}) {
                        CAPTURE(lead);
                        CAPTURE(static_cast<int>(m));
                        CAPTURE(static_cast<int>(c));
                        CAPTURE(cmd);
                        D::power();
                        SimWchSpiV1::busy_earlier = static_cast<uint8_t>(lead);
                        REQUIRE(D::Host::init(Desk::clock));
                        // The command in the request of the read, then a write of its own.
                        auto r = D::template request<typename D::Host>(SpiEngine::polled, 4, cmd);
                        r.mode = m;
                        r.clock = c;
                        if (lead <= 12u) {
                            // Inside one request the frame has the accesses from
                            // the look at BSY to the flush's DATAR to land in, four
                            // of three cycles; a chip's core has its instructions
                            // between the two phases on top.
                            CHECK(D::Host::start(r).status == spi_ok);
                            CHECK(std::equal(D::in.begin(), D::in.begin() + 4, D::out.begin()));
                        }
                        auto w = r;
                        w.rx = {};
                        CHECK(D::Host::start(w).status == spi_ok);
                        SimBus::advance(32);
                        left += D::S::rxne() ? 1u : 0u;
                        D::in.fill(0);
                        r.cmd_len = 0;
                        CHECK(D::Host::start(r).status == spi_ok);
                        CHECK(std::equal(D::in.begin(), D::in.begin() + 4, D::out.begin()));
                    }
                }
            }
        }
        SimWchSpiV1::busy_earlier = 0;
        CHECK(left > 20u);   // the case was there
    };
    read_behind.operator()<X035>();
    read_behind.operator()<V003>();
}

TEST_CASE("the CH32X035's second ladder: HSRXEN is up at /2 alone, and SCK keeps its rates") {
    B::power(1);
    REQUIRE(B::Host::init(X035::clock));
    for (uint8_t code = 0; code < 8u; ++code) {
        CAPTURE(code);
        auto r = B::request<B::Host>(SpiEngine::polled, 8, 0);
        r.clock = static_cast<WchSpiV1Clock>(code);
        (void)B::Host::start(r);
        CHECK(B::S::high_speed_read() == (code == 0u));
        // Mode 0's eighth rise comes seven periods and a half into the frame.
        const uint32_t rises = SimPads::rises(X035::pins.sck.name());
        B::S::data(0xFF);
        SimBus::advance(2u + 7u * (2u << code));
        const uint32_t before = SimPads::rises(X035::pins.sck.name()) - rises;
        SimBus::advance(2u << code);
        CHECK(before == 7u);
        CHECK(SimPads::rises(X035::pins.sck.name()) - rises == 8u);
        SimBus::advance(16);
        B::S::flush_rx();
    }
    const auto off = B::Host::Config{.high_speed_read = false};
    REQUIRE(B::Host::init(X035::clock, off));
    auto r = B::request<B::Host>(SpiEngine::polled, 8, 0);
    r.clock = WchSpiV1Clock::div2;
    (void)B::Host::start(r);
    CHECK(!B::S::high_speed_read());
    CHECK(!B::Host::high_speed_read());
    clean();
}

TEST_CASE("the model reports what the manual forbids and the driver does not do") {
    using Ctlr1 = WchSpiV1Regs::Ctlr1;
    using S = B::S;
    B::power();
    auto& r = S::regs();
    CHECK(broken_by([&] { (void)static_cast<uint32_t>(r.CTLR1); }) == 1u);  // the gate closed
    S::bus_clock(true);
    CHECK(broken_by([&] { (void)S::configure({.clock = WchSpiV1Clock::div256}); }) == 0u);
    S::enable();
    S::data(1);
    SimBus::advance(8);
    S::data(2);
    CHECK(broken_by([&] { S::data(3); }) == 1u);                               // TXE low
    CHECK(broken_by([&] { r.CTLR1 = r.CTLR1 ^ Ctlr1::dff; }) >= 1u);           // DFF under SPE
    CHECK(broken_by([&] { (void)S::tx_crc(); }) == 1u);                        // BSY up
    CHECK(broken_by([&] { r.CTLR1 = r.CTLR1 & ~Ctlr1::spe; }) >= 1u);          // a frame still in it
    S::reset();
    (void)S::configure({.crc = true});
    S::enable();
    CHECK(broken_by([&] { S::crc_next(); }) == 1u);                            // no frame before it
    S::reset();
    (void)S::configure({.clock = WchSpiV1Clock::div8});
    S::enable();
    S::high_speed_read_raw(true);
    CHECK(broken_by([&] { S::data(1); }) == 1u);                               // HSRXEN off /2
    SimBus::advance(1'000);
    S::reset();
    // A receive request that rises with its channel off, and the block after.
    using Rx = X035::Rx;
    (void)S::configure({.clock = WchSpiV1Clock::div8});
    S::enable();
    (void)Rx::arm(S::data_address());
    S::dma_requests(false, true);
    S::data(1);
    SimBus::advance(1'000);
    CHECK(broken_by([&] {
              static std::array<uint16_t, 1> one;
              (void)Rx::start(std::span<uint16_t>(one));
              SimBus::advance(100);
          }) == 1u);

    // What a CH32V006 does to an answer: read inside the last bit, it is lost.
    using V = Bench<V006>;
    V::power();
    CHECK(!V::Client::init(V006::clock, {.mode = SpiMode::mode1}));
    CHECK(V::Client::init(V006::clock, {.mode = SpiMode::mode1, .drive_output = false}));
    (void)SimBus::take_breaches();
}
