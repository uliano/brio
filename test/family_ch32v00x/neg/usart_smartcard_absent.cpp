// mcu: ch32v006k8
// The CH32V00x's CTLR3 has no SCEN (CH32V00XRM 14.8.6 reserves the bit): the
// smartcard's verb must be REFUSED on it.
#include "ch32v00x/usart.hpp"

bool f() { return brio::Usart<1>::smartcard({}); }
