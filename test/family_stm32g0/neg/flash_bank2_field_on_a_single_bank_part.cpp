// mcu: stm32g0b1xx@48/128 stm32g0b1xx@64/128
// The 128 KB G0B1 shares its device header with the dual-bank parts and
// has one bank (RM0444 3.3.2, table 12, note 3): a build that names it
// answers bank 2's registers as absent, and SEC_SIZE2, a field of bank 2's
// alone (3.7.21), is no field there. The same line compiles on the bare
// G0B1 header and on the 512 KB part's build (stm32g0b1xx, stm32g0b1xx@64/512).
// expect: brio flash: SEC_SIZE2 is a field of this build
#include "stm32g0/flash.hpp"

static_assert(brio::flash_secr_sec_size2 != 0u, "brio flash: SEC_SIZE2 is a field of this build");
