/*
 * reset_flags_stm32g4.hpp (test/st)
 *
 * The STM32G4's reset flags (RM0440 7.4.28), as a watchdog's suite asks for
 * them (test/st/desk_reboot.hpp). The stratum has no driver of them, so these
 * few lines are the test's own: a program has no such verb to call.
 */

#pragma once

#include <stdint.h>

#include "stm32g4xx.h"

namespace brio {

struct Stm32g4ResetFlags {
    static constexpr uint32_t independent_watchdog = RCC_CSR_IWDGRSTF;
    static constexpr uint32_t window_watchdog = RCC_CSR_WWDGRSTF;
    static constexpr uint32_t pin = RCC_CSR_PINRSTF;
    static constexpr uint32_t all = RCC_CSR_LPWRRSTF | RCC_CSR_WWDGRSTF | RCC_CSR_IWDGRSTF | RCC_CSR_SFTRSTF |
                                    RCC_CSR_BORRSTF | RCC_CSR_PINRSTF | RCC_CSR_OBLRSTF;

    /// Read them, then clear them: RMVF set and put back to 0. The other
    /// bits of the register, the LSI's, are kept.
    static uint32_t take_flags() {
        const uint32_t found = RCC->CSR & all;
        RCC->CSR = RCC->CSR | RCC_CSR_RMVF;
        RCC->CSR = RCC->CSR & ~RCC_CSR_RMVF;
        return found;
    }
};

} // namespace brio
