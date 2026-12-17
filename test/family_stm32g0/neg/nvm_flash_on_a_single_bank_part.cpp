// mcu: stm32g0b1xx@48/128 stm32g0b1xx@64/256 stm32g071xx@64/128
// The flash store lives in bank 2 of the 512 KB G0B1 (RM0444 3.3.2): the
// 128 KB G0B1 shares its device header and has one bank, the 256 KB one a
// second bank half the size drawn, the G071 one bank - each refused when
// the build names the part.
// expect: brio nvm_flash: the storage is bank 2 of a 512 KB
#include "stm32g0/nvm_flash.hpp"
