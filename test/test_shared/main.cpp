// Host tests for kernel/shared.hpp: SharedWord's accesses and their
// guards, what the type refuses at compile time, InFlight's begin and end
// - and its one promise, that of two contexts ending one operation exactly
// one is told it did, checked by an INTERLEAVING EXPLORER: a scripted
// "handler" body runs at every access point of the program's sequence
// (SharedOf words call the platform's interleave_point() at every access),
// never inside a masked window, at one point and then at every pair.
// Run with: ctest --preset host (or ctest --preset host -R test_shared)

#define DOCTEST_CONFIG_IMPLEMENT_WITH_MAIN
#include <doctest.h>

#include <cstdint>
#include <vector>

#include "host/platform.hpp"
#include "kernel/platform.hpp"
#include "kernel/shared.hpp"

using brio::Begun;
using brio::By;
using brio::HostPlatform;
using brio::InFlight;
using brio::SharedOf;
using brio::SharedWord;

namespace {

using Guard = HostPlatform::CriticalSection;

struct NotAGuard {};

static_assert(brio::MasksInterrupts<Guard>);
static_assert(!brio::MasksInterrupts<NotAGuard>);

// ---- what the type allows and refuses -------------------------------------

// The calls the type offers, asked of a type so that an absent one reads
// false instead of failing to compile.
template <typename W>
concept BareLoad = requires(W& w) { w.load(); };
template <typename W>
concept BareStore = requires(W& w) { w.store(typename W::value_type{}); };
template <typename W, typename G>
concept GuardedLoad = requires(W& w, const G& g) { w.load(g); };
template <typename W, typename G>
concept GuardedStore = requires(W& w, const G& g) { w.store(typename W::value_type{}, g); };

// A word within the atomic width: a bare load and store on every side, the
// guarded store where the program shares the writing.
using Narrow = SharedWord<uint32_t, By::both, 4u>;
static_assert(BareLoad<Narrow> && BareStore<Narrow>);
static_assert(GuardedLoad<Narrow, Guard> && GuardedStore<Narrow, Guard>);
// No guarded store on a word only the handler writes: the program has no
// store to make there.
using IsrOnly = SharedWord<uint32_t, By::isr, 4u>;
static_assert(BareStore<IsrOnly> && !GuardedStore<IsrOnly, Guard>);
// A word wider than the platform's atomic width (a 16-bit word on an 8-bit
// core): no bare access at all, on either side.
using Wide = SharedWord<uint16_t, By::isr, 1u>;
static_assert(!BareLoad<Wide> && !BareStore<Wide>);
static_assert(GuardedLoad<Wide, Guard> && GuardedStore<Wide, Guard>);
// Only a guard type is a guard.
static_assert(!GuardedStore<Narrow, NotAGuard> && !GuardedLoad<Narrow, NotAGuard>);
// No assignment, no conversion: a read-modify-write is spelled out.
static_assert(!std::is_copy_assignable_v<Narrow>);
static_assert(!std::is_convertible_v<Narrow, uint32_t>);

TEST_CASE("SharedWord: loads and stores reach the word") {
    static Narrow w{7u};
    CHECK(w.load() == 7u);
    w.store(9u);
    CHECK(w.load() == 9u);
    {
        Guard g;
        w.store(11u, g);
        CHECK(w.load(g) == 11u);
    }
    static Wide wide{uint16_t{0x1234}};
    Guard g;
    CHECK(wide.load(g) == 0x1234u);
    wide.store(uint16_t{0xBEEF}, g);
    CHECK(wide.load(g) == 0xBEEFu);
}

// ---- InFlight, sequentially -----------------------------------------------

enum class Op : uint8_t { idle, writing, reading, closed };

TEST_CASE("InFlight: begin, end, close, reopen") {
    InFlight<Op> t;
    CHECK(t.state() == Op::idle);
    CHECK_FALSE(t.active());
    {
        Guard g;
        CHECK(t.begin(Op::writing, g) == Begun::begun);
        CHECK(t.begin(Op::reading, g) == Begun::busy);   // one operation at a time
    }
    CHECK(t.active());
    t.set(Op::reading);                                   // the handler's phase step
    CHECK(t.state() == Op::reading);
    CHECK(t.end());                                       // the handler ends it
    CHECK_FALSE(t.end());                                 // and only once
    {
        Guard g;
        CHECK_FALSE(t.end(g));                            // nothing left for the program
        CHECK(t.begin(Op::writing, g) == Begun::begun);
        CHECK(t.end(g));                                  // the program abandons it
    }
    t.close();                                            // a transfer error
    CHECK(t.closed());
    CHECK_FALSE(t.active());
    CHECK(t.begin(Op::writing) == Begun::closed);         // the handler's begin too
    {
        Guard g;
        CHECK(t.begin(Op::writing, g) == Begun::closed);
        CHECK(t.reopen(g));                               // the program's bring-up
        CHECK_FALSE(t.reopen(g));
        CHECK(t.begin(Op::writing, g) == Begun::begun);
    }
    CHECK(t.end());
}

TEST_CASE("Tally: differences across the wrap") {
    using brio::Tally;
    CHECK(brio::since(Tally{5}, Tally{3}) == 2u);
    CHECK(brio::since(Tally{2}, Tally{0xFFFE}) == 4u);
    CHECK(brio::since(Tally{0}, Tally{0}) == 0u);
}

// ---- the explorer ----------------------------------------------------------

/// Where the scripted handler runs: at the k-th access point of the
/// program's sequence, never inside a masked window (an interrupt cannot
/// land there) and never nested.
struct Explorer {
    static inline uint32_t point = 0;
    static inline std::vector<uint32_t> inject;
    static inline void (*handler)() = nullptr;
    static inline bool in_handler = false;
    static inline uint32_t ran = 0;

    static void at() {
        const uint32_t here = point++;
        if (in_handler || handler == nullptr || HostPlatform::CriticalSection::depth != 0) {
            return;
        }
        for (uint32_t k : inject) {
            if (k == here) {
                in_handler = true;
                handler();
                ++ran;
                in_handler = false;
                return;
            }
        }
    }
    static void reset(std::vector<uint32_t> at_points, void (*h)()) {
        point = 0;
        inject = std::move(at_points);
        handler = h;
        in_handler = false;
        ran = 0;
    }
};

struct ExplorerPlatform : HostPlatform {
    static void interleave_point() { Explorer::at(); }
};
static_assert(brio::Platform<ExplorerPlatform>);

using Hook = brio::detail::interleave_of<ExplorerPlatform>::type;
using Token = InFlight<Op, Hook>;

Token token;

/// The program's side of an abandon: a look, then the decision under its
/// guard - the shape every recover() takes.
bool program_abandon() {
    if (!token.active()) {
        return false;
    }
    Guard g;
    return token.end(g);
}

/// Points the program's sequence passes when nothing is injected.
uint32_t count_points() {
    Explorer::reset({}, nullptr);
    {
        Guard g;
        (void)token.begin(Op::writing, g);
    }
    Explorer::point = 0;
    (void)program_abandon();
    return Explorer::point;
}

int ends_told = 0;
void handler_end_counting() {
    if (token.end()) {
        ++ends_told;
    }
}

TEST_CASE("InFlight: every interleaving tells exactly one context it ended the operation") {
    const uint32_t points = count_points();
    for (uint32_t a = 0; a <= points; ++a) {
        for (uint32_t b = a; b <= points + 1u; ++b) {
            Explorer::reset({}, nullptr);
            {
                Guard g;
                REQUIRE(token.begin(Op::reading, g) == Begun::begun);
            }
            ends_told = 0;
            std::vector<uint32_t> s{a};
            if (b != a) {
                s.push_back(b);
            }
            Explorer::reset(s, handler_end_counting);
            if (program_abandon()) {
                ++ends_told;
            }
            INFO("points " << a << ", " << b);
            CHECK(ends_told == 1);
            CHECK(token.state() == Op::idle);
        }
    }
}

TEST_CASE("InFlight: the program's begin never takes an operation the handler holds") {
    // The handler begins (a pump relaunching) at some point of the
    // program's begin: the program must answer busy or begun, never both
    // owning it.
    const auto program_begin = [] {
        if (token.active()) {
            return Begun::busy;
        }
        Guard g;
        return token.begin(Op::writing, g);
    };
    Explorer::reset({}, nullptr);
    Explorer::point = 0;
    (void)program_begin();
    const uint32_t points = Explorer::point;
    {
        Guard g;
        (void)token.end(g);
    }
    for (uint32_t k = 0; k <= points; ++k) {
        static Begun handler_got;
        handler_got = Begun::closed;
        Explorer::reset({k}, [] { handler_got = token.begin(Op::reading); });
        const Begun program_got = program_begin();
        const bool handler_ran = Explorer::ran > 0;
        INFO("point " << k);
        if (handler_ran) {
            CHECK(handler_got == Begun::begun);
            CHECK(program_got == Begun::busy);
            CHECK(token.state() == Op::reading);
        } else {
            CHECK(program_got == Begun::begun);
            CHECK(token.state() == Op::writing);
        }
        CHECK(token.end());
    }
}

}  // namespace
