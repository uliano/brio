// mcu: stm32g071xx stm32g031xx
// The STM32G0B1 and G0C1 alone have a TIM4: elsewhere its row of the trigger
// table (RM0444 15.3.1) is an edge that never comes.
#include "stm32g0/adc.hpp"
static_assert(brio::adc_config_valid(
    brio::AdcConfig{.trigger = brio::AdcTrigger::tim4_trgo, .trigger_edge = brio::AdcEdge::rising}));
