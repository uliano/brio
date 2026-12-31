// test_st_rng_v1 (ch32vx03) - the suite of the random number generator on a
// CH32V303RC or CH32V303VC, the two parts of the family that carry one,
// whose block is ST's version 1.
//
// The letters, what each judges and why no verdict depends on this chip are
// test/st/rng_v1_suite.hpp; the driver under test is brio/st/rng_v1.hpp
// through this family's table (brio/ch32vx03/rng.hpp). The clock, the
// counter and the console are the family's desk (test/st/desk_ch32vx03.hpp).
//
// NOTHING TO WIRE. The letters that stage an error skip themselves: the
// generator is clocked by the core's own clock, and no software makes the
// noise source fail.
//
// build: boards = v303vc
// build: monitor_speed = 115200

#include <stdint.h>

#include "../../../test/st/desk_ch32vx03.hpp"
#include "../../../test/st/rng_v1_suite.hpp"
#include "ch32vx03/rng.hpp"

namespace {

struct Desk : brio::Ch32vx03Desk {
    using Chip = brio::Ch32vx03Rng;
};
using Suite = brio::RngV1Suite<Desk>;

} // namespace

BRIO_CH32_VECTOR(rng_handler) { Suite::isr(); }
BRIO_CH32_VECTOR(usart1_handler) { (void)Desk::Console::isr(); }
BRIO_CH32_VECTOR(systick_handler) { brio::Ticker::tick(); }

int main() {
    Desk::begin("test_st_rng_v1 - the random number generator, ST's version 1, on a CH32V303");
    Suite::letters();
    Desk::serve();
}
