// VREFBUF family smoke TU: the reference vocabulary on every header, the buffer
// where the header declares one (not the G411, the G414 and the GBK1CB).
#include <stdint.h>

#include "stm32g4/clock.hpp"
#include "stm32g4/vref.hpp"

using namespace brio;

static_assert(ref_mv(Ref::external) == 0u && ref_mv(Ref::external, 3300) == 3300u);
static_assert(ref_mv(Ref::buffer_2v048) == 2048u && ref_mv(Ref::buffer_2v5) == 2500u &&
              ref_mv(Ref::buffer_2v9) == 2900u);

#if defined(VREFBUF_BASE)
void exercise_vref() {
    Vref::init();
    volatile bool ok = Vref::bus_clock() && Vref::select_scale(VrefScale::v2_9);
    ok = Vref::enable<VrefPlus::free>(VrefScale::v2_9);
    ok = Vref::reference() == Ref::buffer_2v9 && Vref::enabled() && !Vref::high_impedance() && Vref::ready();
    Vref::hold<VrefPlus::free>();
    Vref::disable();
    volatile uint8_t t = Vref::trim();
    (void)ok;
    (void)t;
}
#endif
