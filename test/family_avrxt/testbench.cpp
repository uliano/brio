// The bench's verdict surface on this family, instantiated over the
// family's console and platform (instantiation only): util/testbench.hpp's
// typed verdicts - each comparison across widths and signedness - what a
// letter owes and its skips, the letter record's verbs (resume_letter(),
// resumes(), deliberate_end(), deliberate_leg()) and util/test_wait.hpp's
// TimedWindow and WindowTally. The core here is the 8-bit core: int and
// unsigned are sixteen bits wide, so 256 and -1 are 16-bit ints there, and
// a bound of 256 against a uint8_t value is the case the exact comparison
// exists for.
#include <stdint.h>
#include <type_traits>
#include <utility>

#include "avrxt/platform.hpp"
#include "avrxt/usart.hpp"
#include "util/test_wait.hpp"
#include "util/testbench.hpp"

using namespace brio;

using Serial = Uart<0, UsartRoute::def>;
using P = AvrPlatform;

/// A ruler at a whole-megahertz rate, declared and never defined: this TU
/// compiles and links nothing.
struct Ruler {
    static uint32_t now();
    static constexpr uint32_t hz() { return 24'000'000; }
};
static_assert(CycleRuler<Ruler>);

// The 8-bit core's limits, where they bite: int is sixteen bits wide, so
// the integer promotions that would decide a mixed comparison differ from
// every 32-bit core's - std::cmp_* decides it exactly instead - and the
// width a typed verdict prints in (32 bits for anything narrower) keeps
// every 16-bit value, signed or not, as given.
static_assert(sizeof(int) == 2u && sizeof(unsigned) == 2u);
static_assert(std::cmp_less(uint8_t{255}, 256));          // 256 is a 16-bit int here
static_assert(!std::cmp_less_equal(uint8_t{255}, 254));
static_assert(std::cmp_greater(0u, -1));                  // -1 is a 16-bit int, never 65535
static_assert(!std::cmp_less(uint16_t{65535}, -1) && std::cmp_greater(uint16_t{65535}, -1));
static_assert(std::cmp_less(int16_t{-1}, 0u) && std::cmp_less(int16_t{-32768}, uint8_t{0}));
static_assert(std::cmp_equal(uint32_t{65536}, 65536L) && !std::cmp_equal(uint16_t{0}, 65536L));
static_assert(std::is_same_v<detail::BoundWord<int>, int32_t> &&
              std::is_same_v<detail::BoundWord<unsigned>, uint32_t> &&
              std::is_same_v<detail::BoundWord<uint8_t>, uint32_t>);
static_assert(static_cast<detail::BoundWord<int>>(-1) == -1 &&
              static_cast<detail::BoundWord<int>>(-32768) == -32768L &&
              static_cast<detail::BoundWord<unsigned>>(65535u) == 65535UL);

TestBench<Serial, 8> typed_bench;

void typed_verdicts() {
    typed_bench.owes(7);
    (void)typed_bench.within("a span", uint32_t{150}, 100, 200, "us");
    (void)typed_bench.at_least("a count", uint8_t{7}, 256);
    (void)typed_bench.at_most("a drift", int16_t{-2}, 3u, "ppm");
    (void)typed_bench.equals("entries", uint16_t{4}, -1);
    (void)typed_bench.within("a wide one", int64_t{-5}, -10, uint64_t{10}, "ns");
    typed_bench.skip("no second part here");
    typed_bench.skip_rest("no peer here");
    typed_bench.reset_tally();
    typed_bench.end_letter();
}

void letter_record() {
    if (TestBench<Serial, 8>::resumes('i')) {
        typed_bench.resume_letter('i', 1, 0, 2);
        typed_bench.owes(2);
        typed_bench.verdict("the resumed half", true);
        typed_bench.end_letter();
    }
    typed_bench.deliberate_end("a reset");
    typed_bench.deliberate_leg("a leg's reset");
}

void timed_window() {
    auto window = TimedWindow<Ruler, Serial, P>::open();
    WindowTally runs;
    (void)runs.add(window.state());
    window.reopen();
    (void)window.ticks();
    (void)window.drained();
}
