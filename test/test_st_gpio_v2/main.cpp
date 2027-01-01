// The suite of ST's GPIO port, version 2 (test/st/gpio_v2_suite.hpp), on the
// block's model (brio/host/sim_gpio_v2.hpp): the letters a board runs, on two
// chips made of RAM - one whose ports are the STM32H5's, with a BRR and every
// pad analog out of a reset, and one whose ports are the STM32F4's, with no
// BRR and every pad an input - under cores from one that polls a register in
// a cycle to one that takes two hundred. A letter must pass on all of them,
// and the driver must break no rule of the manual on the way: the model
// lists each one broken (SimBus::breaches()).
//
// After the suite, what no board can stage: the order of the writes as the
// wire sees it, a handler at every instant of a verb, the Type-C pull-down
// held until the driver releases it, the count of accesses each verb makes;
// and the model's own rules, broken one by one to see each reported.

#define DOCTEST_CONFIG_IMPLEMENT_WITH_MAIN
#include <doctest.h>

#include <stdint.h>

#include <array>
#include <string>
#include <vector>

#include "host/sim_gpio_v2.hpp"
#include "../st/gpio_v2_suite.hpp"
#include "../st/sim_bench.hpp"

using namespace brio;

namespace {

/// One signal for each function number of the two pads the suite hands over.
std::array<SimSignal, 32> signals;

template <SimGpioKind kind>
struct SimDesk {
    using Chip = SimGpio<kind>;
    using Clock = SimClock<64'000'000>;
    using Sel = GpioV2PinSel<Chip>;
    static constexpr Sel near{'C', 6}, far{'A', 3};
    static constexpr Sel low{'C', 4}, high{'B', 8};
    static constexpr char group_port = 'C';
    static constexpr uint16_t group = 0x000F;
    static constexpr Sel lock{'C', 5};

    static uint32_t cycles() { return static_cast<uint32_t>(SimBus::now()); }
    static void idle() { SimBus::idle(); }

    using Console = SimConsole;
    static inline SimBench bench{};

    /// The machine at time zero, the jumper on it.
    static void power(const SimPace& pace) {
        Chip::reset(pace);
        SimPads::join(near_pad, far_pad);
        for (uint8_t n = 0; n < 16u; ++n) {
            SimPads::route({low.port, low.pin}, n, signals[n]);
            SimPads::route({high.port, high.pin}, n, signals[16u + n]);
        }
        SimPads::route({lock.port, lock.pin}, 15, locked);
    }
    static constexpr SimPadName near_pad{near.port, near.pin}, far_pad{far.port, far.pin};
    static inline SimSignal locked{};
};
using Analog = SimDesk<sim_gpio_analog>;
using Input = SimDesk<sim_gpio_input>;

/// The first desk with nothing to freeze, as a board may have it.
struct NoLock : Analog {
    static constexpr Sel lock{};
    static inline SimBench bench{};
};

/// The first desk with a set of pads that does not begin at pin 0, and the
/// two single pads on one port.
struct Shifted : Analog {
    static constexpr Sel low{'B', 1};
    static constexpr uint16_t group = 0x001E;
    static inline SimBench bench{};

    static void power(const SimPace& pace) {
        Analog::power(pace);
        for (uint8_t n = 0; n < 16u; ++n) {
            SimPads::route({low.port, low.pin}, n, signals[n]);
        }
    }
};

struct Core {
    const char* name;
    SimPace pace;
};
constexpr Core cores[] = {
    {"a register a cycle", {.access = 1}},
    {"a Cortex-M's pace", {.access = 8, .jitter = 3, .latency = 6, .seed = 11}},
    {"slow", {.access = 24, .jitter = 12, .latency = 40, .seed = 5}},
    {"very slow", {.access = 200, .jitter = 50, .seed = 3}},
};

std::string joined(const std::vector<std::string>& lines) {
    std::string all;
    for (const std::string& l : lines) {
        all += "  " + l + "\n";
    }
    return all;
}

/// No rule broken, and nothing reserved left standing.
template <typename Chip>
void clean() {
    Chip::at_rest();
    const auto broken = SimBus::take_breaches();
    INFO("breaches:\n" << joined(broken));
    CHECK(broken.empty());
}

template <typename Desk>
void run_suite() {
    using Suite = GpioV2Suite<Desk>;
    if (Desk::bench.letters().empty()) {
        Suite::letters();
    }
    for (const SimLetter& l : Desk::bench.letters()) {
        for (const Core& core : cores) {
            const std::string name = std::string("[") + l.key + "] " + l.title + ", on a core: " + core.name;
            SUBCASE(name.c_str()) {
                Desk::power(core.pace);
                Suite::note_reset();
                for (int turn = 0; turn < 2; ++turn) {      // a letter leaves the machine fit for itself
                    const SimScore s = Desk::bench.run(l);
                    INFO(s.text);
                    CHECK(s.fail == 0u);
                    CHECK(s.pass > 0u);
                    clean<typename Desk::Chip>();
                }
            }
        }
    }
}

} // namespace

TEST_CASE("the suite of the GPIO, version 2, on ports with a BRR, analog out of a reset") { run_suite<Analog>(); }
TEST_CASE("the suite of the GPIO, version 2, on ports without a BRR, inputs out of a reset") { run_suite<Input>(); }

TEST_CASE("the suite of the GPIO, version 2, with a set of pads that begins above pin 0") { run_suite<Shifted>(); }

TEST_CASE("the lock's letter with no pad to freeze: skipped, and nothing locked") {
    using Suite = GpioV2Suite<NoLock>;
    Suite::letters();
    NoLock::power({});
    for (const SimLetter& l : NoLock::bench.letters()) {
        if (l.key == 'k') {
            const SimScore s = NoLock::bench.run(l);
            CHECK(s.skipped == 1u);
            CHECK(s.pass + s.fail == 0u);
        }
    }
    clean<NoLock::Chip>();
}

// =============================================================================
// What only a simulator can stage
// =============================================================================

TEST_CASE_TEMPLATE("an output starts at its level: the wire makes no other edge", Desk, Analog, Input) {
    using P = GpioV2Pin<typename Desk::Chip, 'C', 6>;
    using Far = GpioV2Pin<typename Desk::Chip, 'A', 3>;
    Desk::power({});
    Far::input(PinPull::down);
    const uint32_t rises = SimPads::rises(Desk::near_pad), falls = SimPads::falls(Desk::near_pad);
    P::output(true);
    CHECK(SimPads::rises(Desk::near_pad) == rises + 1u);
    CHECK(SimPads::falls(Desk::near_pad) == falls);
    // ODR holds a 1 now: the same pin again, starting low on a wire that is low.
    P::input();
    CHECK(!Far::read());
    P::output(false);
    CHECK(SimPads::rises(Desk::near_pad) == rises + 1u);
    clean<typename Desk::Chip>();
}

TEST_CASE_TEMPLATE("a pad handed over never spends an instant on another function, type or pull", Desk, Analog, Input) {
    using Low = GpioV2Pin<typename Desk::Chip, 'C', 4>;
    using High = GpioV2Pin<typename Desk::Chip, 'B', 8>;
    Desk::power({});
    static unsigned told;
    told = 0;
    // AF0, what the registers hold, is told of a wire that is high the
    // instant a pad is handed to it.
    for (const size_t first : {size_t{0}, size_t{16}}) {
        signals[first].moved = [](void*) { ++told; };
    }
    SimPads::drive({'C', 4}, true);
    SimPads::drive({'B', 8}, true);
    Low::function(PinFunction::af7);
    High::function(PinFunction::af9);
    CHECK(told == 0u);
    CHECK(signals[7].seen);
    CHECK(signals[16 + 9].seen);
    // A peripheral that drives high into an open drain: the wire, pulled down
    // from outside by a driven low, never meets a push-pull high.
    Low::analog();
    SimPads::drive({'C', 4}, false);
    SimPads::update(signals[7], true, true);
    Low::function(PinFunction::af7, {.open_drain = true});
    CHECK(!SimPads::level({'C', 4}));
    for (const size_t first : {size_t{0}, size_t{16}}) {
        signals[first].moved = nullptr;
    }
    clean<typename Desk::Chip>();
}

TEST_CASE_TEMPLATE("a handler that drives another pin, at every instant of set(), clear() and toggle()", Desk, Analog,
                   Input) {
    using Mine = GpioV2Pin<typename Desk::Chip, 'C', 0>;
    using Theirs = GpioV2Pin<typename Desk::Chip, 'C', 1>;
    constexpr uint8_t line = 5;
    static bool up;
    static uint64_t at;
    for (uint32_t delay = 0; delay < 24u; ++delay) {
        for (const bool start : {false, true}) {
            Desk::power({.access = 4});
            Mine::output(start);
            Theirs::output(false);
            up = false;
            at = SimBus::now() + delay;
            SimBus::wire(line, [](const void*) { return !up && SimBus::now() >= at; }, nullptr);
            SimBus::handler(line, [] {
                up = true;
                Theirs::toggle();
            });
            SimBus::enable(line);
            Mine::toggle();
            CHECK(Mine::read_out() == !start);
            start ? Mine::set() : Mine::clear();
            CHECK(Mine::read_out() == start);
            while (!up) {
                SimBus::idle();
            }
            CHECK(Theirs::read_out());
            CHECK(SimBus::entries(line) == 1u);
        }
    }
    clean<typename Desk::Chip>();
}

TEST_CASE_TEMPLATE("what each verb costs, in accesses of the bus", Desk, Analog, Input) {
    using P = GpioV2Pin<typename Desk::Chip, 'C', 0>;
    Desk::power({});
    P::output();
    const GpioV2PinRef<typename Desk::Chip> ref = P::ref();
    const GpioV2PinRef<typename Desk::Chip> none{};
    const auto cost = [](auto verb) {
        const uint64_t before = SimBus::accesses();
        verb();
        return SimBus::accesses() - before;
    };
    CHECK(cost([] { P::set(); }) == 1u);
    CHECK(cost([] { P::clear(); }) == 1u);
    CHECK(cost([] { P::toggle(); }) == 2u);
    CHECK(cost([] { (void)P::read(); }) == 1u);
    CHECK(cost([&] { ref.set(); }) == 1u);
    CHECK(cost([&] { ref.clear(); }) == 1u);
    CHECK(cost([&] { none.set(); none.clear(); }) == 0u);
    // A read and a write of OTYPER, OSPEEDR, PUPDR and MODER; one AFR more
    // for a function. The clock gate is the table's, no access of the port's.
    CHECK(cost([] { P::output(); }) == 8u);
    CHECK(cost([] { P::input(); }) == 8u);
    CHECK(cost([] { P::analog(); }) == 8u);
    CHECK(cost([] { GpioV2Port<typename Desk::Chip, 'C'>::configure_mask(0x000F, PinMode::output, {}); }) == 8u);
    CHECK(cost([] { GpioV2Pin<typename Desk::Chip, 'C', 4>::function(PinFunction::af3); }) == 10u);
    CHECK(cost([] { GpioV2Pin<typename Desk::Chip, 'C', 12>::function(PinFunction::af3); }) == 10u);
    CHECK(cost([] { P::pull(PinPull::none); }) == 2u);
}

TEST_CASE_TEMPLATE("every pin of a port, one after another, each with a configuration of its own", Desk, Analog, Input) {
    using Port = GpioV2Port<typename Desk::Chip, 'C'>;
    // A code wider than its field does not reach the next pad's.
    static_assert(GpioV2Regs::Moder::pad.of(1, 7) == 0xCu && GpioV2Regs::Afrl::pad.of(1, 0x1F) == 0xF0u);
    Desk::power({});
    const auto number = [](uint8_t p) { return static_cast<uint8_t>(15u - p); };
    const auto pulled = [](uint8_t p) { return p % 3u; };
    const auto speed = [](uint8_t p) { return (p + 1u) % 4u; };
    static std::array<SimSignal, 16> ends;
    for (uint8_t p = 0; p < 16u; ++p) {
        SimPads::route({'C', p}, number(p), ends[p]);
        Port::configure_mask(1u << p, PinMode::alternate,
                             {.pull = static_cast<PinPull>(pulled(p)), .open_drain = p % 2u == 0u,
                              .speed = static_cast<PinSpeed>(speed(p))},
                             static_cast<PinFunction>(number(p)));
    }
    auto& c = Desk::Chip::template model<'C'>();
    const uint32_t speeds = Port::regs().OSPEEDR;
    for (uint8_t p = 0; p < 16u; ++p) {
        CHECK(c.mode(p) == 2u);
        CHECK(c.function(p) == number(p));
        CHECK(c.pull(p) == pulled(p));
        CHECK(((speeds >> (2u * p)) & 3u) == speed(p));
    }
    CHECK(Port::regs().OTYPER == 0x5555u);
    clean<typename Desk::Chip>();
}

TEST_CASE("a function number goes to the register of its half alone, for a mask of both") {
    using Desk = Analog;
    using Port = GpioV2Port<Desk::Chip, 'B'>;
    static std::array<SimSignal, 2> ends;
    Desk::power({});
    SimPads::route({'B', 2}, 6, ends[0]);
    SimPads::route({'B', 10}, 6, ends[1]);
    Port::configure_mask((1u << 2) | (1u << 10), PinMode::alternate, {.speed = PinSpeed::high}, PinFunction::af6);
    auto& b = Desk::Chip::model<'B'>();
    CHECK(b.function(2) == 6u);
    CHECK(b.function(10) == 6u);
    for (uint8_t p = 0; p < 16u; ++p) {
        CHECK((p == 2u || p == 10u || b.function(p) == 0u));
    }
    CHECK(ends[0].pads.size() == 1u);
    CHECK(ends[1].pads.size() == 1u);
    clean<Desk::Chip>();
}

TEST_CASE("a pad that holds a Type-C pull-down is let go before it is configured, by every verb, and by no other pad") {
    using Chip = Analog::Chip;
    using Cc = GpioV2Pin<Chip, 'B', 13>;
    using Plain = GpioV2Pin<Chip, 'B', 12>;
    using Port = GpioV2Port<Chip, 'B'>;
    static_assert(Cc::dead_battery && !Plain::dead_battery && Port::dead_battery_pads == 0x6000u);
    static_assert(GpioV2Port<Chip, 'C'>::dead_battery_pads == 0u && GpioV2Port<Input::Chip, 'B'>::dead_battery_pads == 0u);
    static SimSignal end;
    static bool early;
    constexpr uint8_t line = 5;

    const auto released_by = [](auto verb) {
        Analog::power({});
        SimPads::route({'B', 13}, 3, end);
        // Rung if the pad's mode or pull moves while the pull-down still stands.
        static const uint32_t pulls_at_reset = Chip::model<'B'>().pull(13);
        early = false;
        SimBus::wire(line, [](const void*) {
            return !early && Chip::releases == 0u &&
                   (Chip::model<'B'>().mode(13) != 3u || Chip::model<'B'>().pull(13) != pulls_at_reset);
        }, nullptr);
        SimBus::handler(line, [] { early = true; });
        SimBus::enable(line);
        verb();
        SimBus::idle();
        CHECK(!early);
        clean<Chip>();
        return Chip::releases;
    };
    CHECK(released_by([] { Cc::output(true); }) == 1u);
    CHECK(SimPads::level({'B', 13}));
    CHECK(released_by([] { Cc::input(PinPull::up); }) == 1u);
    CHECK(Cc::read());
    CHECK(released_by([] { Cc::function(PinFunction::af3); }) == 1u);
    CHECK(released_by([] { Cc::analog(); }) == 1u);
    CHECK(released_by([] { Cc::release(); }) == 1u);
    CHECK(released_by([] {
              Cc::P::clock(true);
              Cc::pull(PinPull::none);
          }) == 1u);
    CHECK(released_by([] { Port::configure_mask(0x7000, PinMode::output, {}); }) == 1u);
    CHECK(released_by([] { GpioV2PinSet<Plain, Cc>::configure(PinMode::input); }) == 1u);

    CHECK(released_by([] { Plain::output(true); }) == 0u);
    CHECK(released_by([] { Port::configure_mask(0x1FE0, PinMode::output, {}); }) == 0u);
    CHECK(released_by([] {
              Cc::P::clock(true);
              Cc::clear();
              Cc::toggle();
              Cc::toggle();
              (void)Cc::read();
          }) == 0u);
}

TEST_CASE("the ports and the pads a small package leaves") {
    using Chip = Analog::Chip;
    static_assert(GpioV2Port<Chip, 'H'>::bonded == 0x0003u && GpioV2Port<Chip, 'A'>::bonded == 0xFFFFu);
    static_assert(GpioV2PinSel<Chip>{'H', 1}.valid() && !GpioV2PinSel<Chip>{'D', 1}.valid());
    // A pad of the port that the package does not bond: no claim where the
    // chip's table asks for the bonding, and one still where it does not, to be
    // refused where a Pin is formed of it.
    using Lax = Input::Chip;
    static_assert(!GpioV2PinSel<Chip>{'H', 5}.valid() && !GpioV2PinSel<Chip>{'H', 16}.valid());
    static_assert(GpioV2PinSel<Lax>{'H', 5}.valid() && !GpioV2PinSel<Lax>{'H', 16}.valid() &&
                  !GpioV2PinSel<Lax>{'D', 1}.valid());
    static_assert(PwmChannel<GpioV2Pin<Chip, 'H', 1>>);
}

// =============================================================================
// The model's own rules
// =============================================================================

namespace {

/// The one rule `act` breaks, on a port with its clock on.
template <typename Desk, typename F>
std::string broken_by(F act) {
    Desk::power({});
    GpioV2Port<typename Desk::Chip, 'C'>::clock(true);
    GpioV2Port<typename Desk::Chip, 'H'>::clock(true);
    act();
    const auto broken = SimBus::take_breaches();
    return broken.size() == 1u ? broken.front() : "not one but " + std::to_string(broken.size()) + ":\n" + joined(broken);
}

} // namespace

TEST_CASE("the model reports what the manual forbids") {
    using C = GpioV2Port<Analog::Chip, 'C'>;
    using H = GpioV2Port<Analog::Chip, 'H'>;
    using OldC = GpioV2Port<Input::Chip, 'C'>;
    const auto says = [](const std::string& what, const char* part) {
        INFO(what);
        CHECK(what.find(part) != std::string::npos);
    };
    says(broken_by<Analog>([] {
             C::clock(false);
             C::regs().BSRR = 1u;
             C::clock(true);
             CHECK(C::out() == 0u);
         }),
         "clock off");
    says(broken_by<Analog>([] { C::regs().PUPDR = 3u; }), "reserved code");
    says(broken_by<Analog>([] {
             C::regs().PUPDR = 1u;
             C::regs().MODER = 0xFFFFFFFCu;
             C::regs().MODER = 0xFFFFFFFFu;
         }),
         "analog mode with a pull on");
    says(broken_by<Analog>([] {
             C::regs().PUPDR = 1u;
             Analog::Chip::at_rest();
         }),
         "left analog");
    says(broken_by<Analog>([] { H::regs().OTYPER = 4u; }), "not bonded");
    says(broken_by<Analog>([] { H::regs().LCKR = 4u; }), "not bonded");
    says(broken_by<Analog>([] { C::regs().HSLVR = 1u; }), "HSLVR");
    says(broken_by<Analog>([] { C::regs().BRR = 0x10000u; }), "reserved bit");
    says(broken_by<Analog>([] { store16(C::regs().ODR, 1u); }), "bytes wide");
    says(broken_by<Input>([] { OldC::regs().BRR = 1u; }), "no register");
    says(broken_by<Input>([] { OldC::regs().HSLVR = 1u; }), "no register");
}

TEST_CASE("the model's lock: its key, step by step, and the reset that ends it") {
    using C = GpioV2Port<Analog::Chip, 'C'>;
    constexpr uint32_t key = 1u << 16, pads = 0x0021u;
    const auto locked = [&](std::vector<uint32_t> words) {
        Analog::power({});
        C::clock(true);
        for (const uint32_t w : words) {
            C::regs().LCKR = w;
        }
        // The read that ends the key answers 0, whatever the words were.
        CHECK((static_cast<uint32_t>(C::regs().LCKR) & key) == 0u);
        const bool stands = (static_cast<uint32_t>(C::regs().LCKR) & key) != 0u;
        CHECK(SimBus::take_breaches().empty());
        return stands;
    };
    CHECK(locked({key | pads, pads, key | pads}));
    CHECK(!locked({key | pads, pads}));
    CHECK(!locked({key | pads, pads, key | pads, pads}));
    CHECK(!locked({pads, key | pads, pads}));
    CHECK(!locked({key | pads, key | pads, key | pads}));
    CHECK(!locked({key | pads, pads | 2u, key | pads}));
    CHECK(!locked({key | pads, pads, key | pads | 2u}));

    // The three words and no read: nothing is frozen yet.
    Analog::power({});
    C::clock(true);
    for (const uint32_t w : {key | pads, pads, key | pads}) {
        C::regs().LCKR = w;
    }
    C::regs().PUPDR = 2u;
    CHECK(C::regs().PUPDR == 2u);

    // What it freezes: the two pads, in the registers of 13.3.5, and no level.
    CHECK(locked({key | pads, pads, key | pads}));
    auto& r = C::regs();
    r.MODER = 0u;
    r.OTYPER = 0xFFFFu;
    r.OSPEEDR = 0xFFFFFFFFu;
    r.PUPDR = 0x55555555u;
    r.AFRL = 0x11111111u;
    r.ODR = 0xFFFFu;
    CHECK(r.MODER == 0x00000C03u);
    CHECK(r.OTYPER == 0xFFDEu);
    CHECK(r.OSPEEDR == 0xFFFFF3FCu);
    CHECK(r.PUPDR == 0x55555154u);
    CHECK(r.AFRL == 0x11011110u);
    CHECK(r.ODR == 0xFFFFu);
    CHECK(SimBus::take_breaches().empty());
    // The port's reset: the lock goes, and everything with it.
    Analog::Chip::model<'C'>().reset();
    CHECK(r.LCKR == 0u);
    CHECK(r.MODER == 0xFFFFFFFFu);
    CHECK(r.ODR == 0u);
    clean<Analog::Chip>();
}
