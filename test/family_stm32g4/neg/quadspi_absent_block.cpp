// The category 2 parts and the G411 have no Quad-SPI interface, and their
// device header declares no QSPI_R_BASE: naming a verb does not compile.
// mcu: stm32g411xb stm32g431xx stm32g441xx
// expect: this part has no Quad-SPI interface
#include "stm32g4/quadspi.hpp"
void f() { (void)brio::Quadspi::busy(); }
