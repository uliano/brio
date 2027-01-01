// mcu: ch32v006k8
// The CH32V00x's CTLR2 has no CLKEN (CH32V00XRM 14.8.5 reserves the bits): the
// synchronous clock's verb must be REFUSED on it.
#include "ch32v00x/usart.hpp"

bool f() { return brio::Usart<1>::synchronous({.last_bit_clock = true}); }
