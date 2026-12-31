// The STM32G4's FIFO holds 16 bytes: a threshold the STM32F4 takes is
// refused at compile time by init<cfg>().
// mcu: stm32g474xx stm32g491xx
// expect: the FIFO threshold is 1 byte to the whole FIFO
#include "stm32g4/quadspi.hpp"
constexpr brio::QspiConfig cfg{.fifo_threshold = 17};
void f() { (void)brio::Quadspi::init<cfg>(); }
