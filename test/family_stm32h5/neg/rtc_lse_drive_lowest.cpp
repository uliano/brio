// mcu: stm32h562xx stm32h503xx
// ES0565 2.2.17: the LSE's lowest drive (LSEDRV = 00, the backup-domain
// reset value) does not work, so LseDrive has no member for it and asking
// for it does not compile ("'low' is not a member of 'brio::LseDrive'").
#include "stm32h5/clock.hpp"
void f() { (void)brio::Rcc::lse_enable(brio::LseDrive::low); }
