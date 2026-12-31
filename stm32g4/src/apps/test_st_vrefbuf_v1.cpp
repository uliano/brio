// test_st_vrefbuf_v1 (stm32g4) - the suite of ST's voltage reference buffer, on an
// STM32G4.
//
// The letters, what each judges and why no verdict depends on this chip are
// test/st/vrefbuf_v1_suite.hpp; the driver under test is brio/st/vrefbuf_v1.hpp
// through this family's table (brio/stm32g4/vref.hpp). The clock, the counter and the
// console are the family's desk (test/st/desk_stm32g4.hpp).
//
// NOTHING TO WIRE, AND THE BUFFER IS NEVER TURNED ON: the
// board ties VREF+ to VDDA, as its file says,
// so the letters that drive the pin skip themselves and are not in the image.
//
// build: boards = g474ce
// build: monitor_speed = 115200

#include <stdint.h>

#include "board.hpp"

#include "../../../test/st/desk_stm32g4.hpp"
#include "../../../test/st/vrefbuf_v1_suite.hpp"
#include "stm32g4/vref.hpp"

namespace {

using namespace brio;

struct Desk : Stm32g4Desk {
    using Unit = Vref;

    static constexpr VrefPlus vref_plus = board::vref_plus_tied_to_vdda ? VrefPlus::tied_to_vdda : VrefPlus::free;
    static_assert(vref_plus == VrefPlus::tied_to_vdda,
                  "a board that leaves VREF+ free states enable(), hold() and start_us as well");
};
using Suite = VrefbufV1Suite<Desk>;

} // namespace

extern "C" void USART2_IRQHandler() { (void)Desk::Console::isr(); }
extern "C" void SysTick_Handler() { brio::Ticker::tick(); }

int main() {
    Desk::begin("test_st_vrefbuf_v1 - ST's voltage reference buffer on an STM32G4");
    Suite::letters();
    Desk::serve();
}
