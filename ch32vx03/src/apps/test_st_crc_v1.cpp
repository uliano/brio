// test_st_crc_v1 (ch32vx03) - the suite of the CRC calculation unit on a
// CH32V203 or a CH32V303, whose block is ST's version 1.
//
// The letters, what each judges and why no verdict depends on this chip are
// test/st/crc_v1_suite.hpp; the driver under test is brio/st/crc_v1.hpp
// through this family's table (brio/ch32vx03/crc.hpp). The clock, the
// counter and the console are the family's desk (test/st/desk_ch32vx03.hpp).
//
// NOTHING TO WIRE: the unit has no pad.
//
// build: boards = v203c6,v203c8,v303cb,v303vc
// build: monitor_speed = 115200

#include <stdint.h>

#include "../../../test/st/desk_ch32vx03.hpp"
#include "../../../test/st/crc_v1_suite.hpp"
#include "ch32vx03/crc.hpp"

namespace {

struct Desk : brio::Ch32vx03Desk {
    using Chip = brio::Ch32vx03Crc;
};
using Suite = brio::CrcV1Suite<Desk>;

} // namespace

BRIO_CH32_VECTOR(usart1_handler) { (void)Desk::Console::isr(); }
BRIO_CH32_VECTOR(systick_handler) { brio::Ticker::tick(); }

int main() {
    Desk::begin("test_st_crc_v1 - the CRC calculation unit, ST's version 1, on a CH32V203 or CH32V303");
    Suite::letters();
    Desk::serve();
}
