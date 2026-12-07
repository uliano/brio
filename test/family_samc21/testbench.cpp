// The bench's verdict surface on this family, instantiated over the
// family's console and platform (instantiation only): util/testbench.hpp's
// typed verdicts - each comparison across widths and signedness - what a
// letter owes and its skips, the letter record's verbs (resume_letter(),
// resumes(), deliberate_end(), deliberate_leg()) and util/test_wait.hpp's
// TimedWindow and WindowTally. The core here is a Cortex-M0+ with no FPU.
#include <stdint.h>
#include <type_traits>
#include <utility>

#include "samc21/platform.hpp"
#include "samc21/sercom.hpp"
#include "util/test_wait.hpp"
#include "util/testbench.hpp"

using namespace brio;

constexpr UartPads pads{
    .tx = SercomPad::pad0,
    .rx = SercomPad::pad1,
    .tx_pin = {'A', 4, PinFunction::d},   // PA04 = SERCOM0/PAD[0], function D
    .rx_pin = {'A', 5, PinFunction::d},   // PA05 = SERCOM0/PAD[1], function D
};
using Serial = Uart<0, pads>;
using P = SamPlatform;

/// A ruler at a whole-megahertz rate, declared and never defined: this TU
/// compiles and links nothing.
struct Ruler {
    static uint32_t now();
    static constexpr uint32_t hz() { return 48'000'000; }
};
static_assert(CycleRuler<Ruler>);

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
