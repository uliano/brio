// test_st_vrefbuf_v1 (stm32h5) - the suite of ST's voltage reference buffer, on an
// STM32H5.
//
// The letters, what each judges and why no verdict depends on this chip are
// test/st/vrefbuf_v1_suite.hpp; the driver under test is brio/st/vrefbuf_v1.hpp
// through this family's table (brio/stm32h5/vref.hpp). The clock, the counter and the
// console are the family's desk (test/st/desk_stm32h5.hpp).
//
// NOTHING TO WIRE, AND THE BUFFER IS NEVER TURNED ON: every
// board of this family on the bench ties VREF+ to VDDA, as its board file says,
// so the letters that drive the pin skip themselves and are not in the image.
//
// build: boards = h562rg,h562vg,h523ce
// build: monitor_speed = 115200

#include <stdint.h>

#include "board.hpp"

#include "../../../test/st/desk_stm32h5.hpp"
#include "../../../test/st/vrefbuf_v1_suite.hpp"
#include "stm32h5/vref.hpp"

namespace {

using namespace brio;

struct Desk : Stm32h5Desk {
    using Unit = Vref;

    static constexpr VrefPlus vref_plus = board::vref_plus;
    static_assert(vref_plus == VrefPlus::tied_to_vdda,
                  "a board that leaves VREF+ free states enable(), hold() and start_us as well");
};
using Suite = VrefbufV1Suite<Desk>;

} // namespace

extern "C" void USART1_IRQHandler() { (void)Desk::Console::isr(); }
extern "C" void SysTick_Handler() { brio::Ticker::tick(); }

int main() {
    Desk::begin("test_st_vrefbuf_v1 - ST's voltage reference buffer on an STM32H5");
    Suite::letters();
    Desk::serve();
}
