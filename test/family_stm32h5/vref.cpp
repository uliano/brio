// VREFBUF family smoke TU: the reference vocabulary on every header, the
// buffer's verbs where the header declares it (not the H503), and the
// compile-time rule that a board tying VREF+ to VDDA, or a package that
// bonds them, never drives the pad (neg/vref_enable_tied_to_vdda.cpp,
// neg/vref_enable_on_lqfp64.cpp).
#include "stm32h5/vref.hpp"

using namespace brio;

static_assert(ref_mv(Ref::buffer_2v5) == 2500u && ref_mv(Ref::buffer_1v8) == 1800u &&
              ref_mv(Ref::external, 3300) == 3300u && ref_mv(Ref::external) == 0u);
static_assert(static_cast<uint8_t>(VrefPlus::tied_to_vdda) == 0u);

#if defined(VREFBUF_BASE) && !defined(STM32H5E4xx) && !defined(STM32H5E5xx) && !defined(STM32H5F4xx) && \
    !defined(STM32H5F5xx)
void use() {
    Vref::init();
    (void)Vref::bus_clock();
    (void)Vref::enabled();
    (void)Vref::high_impedance();
    (void)Vref::ready();
    (void)Vref::scale();
    (void)Vref::external();
    (void)Vref::reference();
    (void)Vref::trim();
    (void)Vref::select_scale(VrefScale::v1_8);
    Vref::disable();
}
#if !defined(BRIO_STM32H5_PACKAGE_PINS) || (BRIO_STM32H5_PACKAGE_PINS != 64 && BRIO_STM32H5_PACKAGE_PINS != 48)
// A board whose VREF+ is free: the buffer modes compile.
void free_board() {
    (void)Vref::enable<VrefPlus::free>(VrefScale::v2_048);
    Vref::hold<VrefPlus::free>();
}
#endif
#endif
