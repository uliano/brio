/*
 * device_tables.hpp
 *
 * What each STM32H5 part has, as constant expressions a driver can test
 * at compile time: the reserve of the stm32h5 stratum. A driver asks
 * `gpio_port_present('E')` or `sysclk_ladder().known` and compiles the
 * branch in or out with `if constexpr`; a program never includes this
 * header for itself, the drivers do. Nothing here reads a register at
 * run time: every answer is folded by the compiler.
 *
 * The rule this file exists for (docs/design/overview.md, "Target
 * strata"): the device header is the authority on what a part HAS, and
 * the only place in the stratum that asks the preprocessor about it -
 * `#if defined(GPIOE_BASE)` - is a probe here that yields a VALUE; a
 * driver then branches on the value with an ordinary `if constexpr`. A
 * driver keeps `#if` only to select per-instance code, never to ask
 * whether a part has something.
 *
 * Three kinds of fact, three sources:
 *
 *  - PRESENCE (ports, instances): the device header, every one of the
 *    twelve in third_party/cmsis-device-h5 - brio check stm32h5 compiles
 *    the stratum against each of them.
 *  - THE PACKAGE: which pads of a present port are bonded. The device
 *    header does not say (one header serves every package of a class), so
 *    the BUILD says which package the image is for -
 *    BRIO_STM32H5_PACKAGE_PINS, which stm32h5/cmake/stm32h5-parts.cmake
 *    derives from the part number - and the pads of the packages whose
 *    pinout was read are stated below, from DS14258's pinout figures. A
 *    build that names no package (the compile fixtures over every header)
 *    is checked at the port level only.
 *  - WHAT ONLY A REFERENCE MANUAL GIVES: the frequency ladder against the
 *    regulator's voltage scales and the flash wait states. Known for the
 *    classes RM0481 covers (STM32H523/533, H543/553, H562, H563/573) and
 *    REFUSED BY NAME on the classes whose manual was not read: the H503
 *    (RM0492) and the H5E4/E5/F4/F5. A Clock above the reset rate on one
 *    of those does not compile (stm32h5/clock.hpp), rather than run on
 *    numbers borrowed from a manual that is not theirs.
 */
#pragma once

#include <stdint.h>

#include "stm32h5xx.h"

namespace brio {

// ---- the class of the part ----------------------------------------------------------

/// The die class of the part, as DBGMCU_IDCODE.DEV_ID names it (RM0481
/// 66.12.4): what family_probe compares with the silicon. Zero for a class
/// whose manual this stratum has not read.
#if defined(STM32H562xx) || defined(STM32H563xx) || defined(STM32H573xx)
inline constexpr uint16_t expected_dev_id = 0x484u;
#elif defined(STM32H523xx) || defined(STM32H533xx)
inline constexpr uint16_t expected_dev_id = 0x478u;
#elif defined(STM32H543xx) || defined(STM32H553xx)
inline constexpr uint16_t expected_dev_id = 0x47Cu;
#else
inline constexpr uint16_t expected_dev_id = 0u;
#endif

/// Whether RM0481 is this part's reference manual (every class but the
/// H503 and the H5Ex/H5Fx).
inline constexpr bool rm0481_class = expected_dev_id != 0u;

// ---- GPIO ports (RM0481 13; the device header) ----------------------------------------

/// Whether the device header declares GPIO port `letter` - the port-level
/// fact: A..D and H on every part, E..G from the H523 class up, I on the
/// H56x/H57x and H5Ex/H5Fx classes.
constexpr bool gpio_port_present(char letter) {
    switch (letter) {
#if defined(GPIOA_BASE)
        case 'A': return true;
#endif
#if defined(GPIOB_BASE)
        case 'B': return true;
#endif
#if defined(GPIOC_BASE)
        case 'C': return true;
#endif
#if defined(GPIOD_BASE)
        case 'D': return true;
#endif
#if defined(GPIOE_BASE)
        case 'E': return true;
#endif
#if defined(GPIOF_BASE)
        case 'F': return true;
#endif
#if defined(GPIOG_BASE)
        case 'G': return true;
#endif
#if defined(GPIOH_BASE)
        case 'H': return true;
#endif
#if defined(GPIOI_BASE)
        case 'I': return true;
#endif
        default: return false;
    }
}

/// The base address of a present port (the Non-secure alias the header
/// selects by default); 0 for an absent one.
constexpr uintptr_t gpio_port_base(char letter) {
    switch (letter) {
#if defined(GPIOA_BASE)
        case 'A': return GPIOA_BASE;
#endif
#if defined(GPIOB_BASE)
        case 'B': return GPIOB_BASE;
#endif
#if defined(GPIOC_BASE)
        case 'C': return GPIOC_BASE;
#endif
#if defined(GPIOD_BASE)
        case 'D': return GPIOD_BASE;
#endif
#if defined(GPIOE_BASE)
        case 'E': return GPIOE_BASE;
#endif
#if defined(GPIOF_BASE)
        case 'F': return GPIOF_BASE;
#endif
#if defined(GPIOG_BASE)
        case 'G': return GPIOG_BASE;
#endif
#if defined(GPIOH_BASE)
        case 'H': return GPIOH_BASE;
#endif
#if defined(GPIOI_BASE)
        case 'I': return GPIOI_BASE;
#endif
        default: return 0u;
    }
}

/// The port's enable bit in RCC_AHB2ENR (RM0481 11.8.27): GPIOAEN is bit
/// 0 and the letters follow in order to GPIOIEN, bit 8.
constexpr uint32_t gpio_port_enable_bit(char letter) {
    return 1u << static_cast<uint32_t>(letter - 'A');
}

// ---- the package (DS14258 4.1, figures 5 and 8) ----------------------------------------

/// The packages this stratum knows by their pin counts, the way the
/// build names them (BRIO_STM32H5_PACKAGE_PINS).
enum class Package : uint8_t { unknown = 0, lqfp64, lqfp100, lqfp144, ufbga169, lqfp176 };

#if defined(BRIO_STM32H5_PACKAGE_PINS)
#if BRIO_STM32H5_PACKAGE_PINS == 64
inline constexpr Package package = Package::lqfp64;
#elif BRIO_STM32H5_PACKAGE_PINS == 100
inline constexpr Package package = Package::lqfp100;
#elif BRIO_STM32H5_PACKAGE_PINS == 144
inline constexpr Package package = Package::lqfp144;
#elif BRIO_STM32H5_PACKAGE_PINS == 169
inline constexpr Package package = Package::ufbga169;
#elif BRIO_STM32H5_PACKAGE_PINS == 176
inline constexpr Package package = Package::lqfp176;
#else
#error "brio stm32h5: BRIO_STM32H5_PACKAGE_PINS names no package this stratum knows (64, 100, 144, 169, 176)"
#endif
#else
inline constexpr Package package = Package::unknown;
#endif

/// Whether the build named a package at all.
inline constexpr bool package_known = package != Package::unknown;

/// The value DBGMCU's package register (PKG[4:0] at 0x08FFF80E, RM0481
/// 67.3) reads for a package: what family_probe compares with the build.
/// 0xFF where there is nothing to compare.
constexpr uint8_t package_code(Package p) {
    switch (p) {
        case Package::lqfp64: return 0x00u;
        case Package::lqfp100: return 0x02u;
        case Package::lqfp144: return 0x04u;
        case Package::ufbga169: return 0x06u;
        case Package::lqfp176: return 0x07u;
        default: return 0xFFu;
    }
}

/// Whether this stratum has READ the bonded pads of the build's package:
/// the LQFP64 and the LQFP100 of DS14258 (the STM32H562 and H563 data
/// sheet), on those two classes only - a package of another class has a
/// pinout of its own.
#if defined(STM32H562xx) || defined(STM32H563xx)
inline constexpr bool package_pads_read = package == Package::lqfp64 || package == Package::lqfp100;
#else
inline constexpr bool package_pads_read = false;
#endif

/// The bonded pads of a port, one bit per pin, in the build's package:
///  - LQFP64 (figure 5): PA0..PA15, PB0..PB15 but PB9 and PB11, PC0..PC15,
///    PD2 alone, PH0 and PH1 - 49 pads, the data sheet's own count;
///  - LQFP100 (figure 8): PA, PC, PD and PE whole but PE1, PB but PB11,
///    PH0 and PH1 - 80 pads.
/// Where the package's pads were not read, every pin of a present port.
constexpr uint16_t package_port_pads(char letter) {
    if (!gpio_port_present(letter)) {
        return 0u;
    }
    if constexpr (!package_pads_read) {
        return 0xFFFFu;
    } else if constexpr (package == Package::lqfp64) {
        switch (letter) {
            case 'A': return 0xFFFFu;
            case 'B': return static_cast<uint16_t>(0xFFFFu & ~((1u << 9) | (1u << 11)));
            case 'C': return 0xFFFFu;
            case 'D': return static_cast<uint16_t>(1u << 2);
            case 'H': return 0x0003u;
            default: return 0u;
        }
    } else {
        switch (letter) {
            case 'A': return 0xFFFFu;
            case 'B': return static_cast<uint16_t>(0xFFFFu & ~(1u << 11));
            case 'C': return 0xFFFFu;
            case 'D': return 0xFFFFu;
            case 'E': return static_cast<uint16_t>(0xFFFFu & ~(1u << 1));
            case 'H': return 0x0003u;
            default: return 0u;
        }
    }
}

/// Whether pad P<letter><pin> is bonded in the build's package (every pin
/// of a present port where the package was not read).
constexpr bool pad_bonded(char letter, uint8_t pin) {
    return pin < 16u && (package_port_pads(letter) & (1u << pin)) != 0u;
}

// ---- the frequency ladder (RM0481 7.3.4 table 48; DS14258 table 20) ---------------------

/// What a reference manual says about running fast on this class: the
/// ceiling of each of the regulator's four Run voltage scales and the
/// flash's wait-state bands under each. `known == false` where the manual
/// was not read: every rate above the reset state is then refused.
struct SysclkLadder {
    bool known = false;
    uint32_t vos3_hz = 0;      ///< the ceiling at VOS3, the reset scale
    uint32_t vos2_hz = 0;
    uint32_t vos1_hz = 0;
    uint32_t vos0_hz = 0;      ///< the part's ceiling
    /// The top of each wait-state band (LATENCY 0..5) at VOS3 and at VOS0,
    /// the two scales the clock uses (stm32h5/clock.hpp says why); a band
    /// that does not exist at that scale is 0.
    uint32_t vos3_band_hz[6] = {};
    uint32_t vos0_band_hz[6] = {};
};

/// Table 48 is one table for every class of RM0481, and DS14258's general
/// operating conditions give the same four ceilings (100, 150, 200 and
/// 250 MHz). The VOS1 and VOS2 columns are stated for completeness and
/// not used (stm32h5/clock.hpp, ES0565 2.2.18).
constexpr SysclkLadder sysclk_ladder() {
    if constexpr (!rm0481_class) {
        return SysclkLadder{};
    } else {
        return SysclkLadder{
            true,
            100'000'000u, 150'000'000u, 200'000'000u, 250'000'000u,
            {20'000'000u, 40'000'000u, 60'000'000u, 80'000'000u, 100'000'000u, 0u},
            {42'000'000u, 84'000'000u, 126'000'000u, 168'000'000u, 210'000'000u, 250'000'000u},
        };
    }
}

// ---- USART, UART and LPUART (RM0481 56.4; the device header) ---------------------------

/// The bus a serial instance's clock gate is on, and its RCC register:
/// RCC_APB1LENR, RCC_APB1HENR, RCC_APB2ENR or RCC_APB3ENR (11.8.29 ..
/// 11.8.32), with the same bit in the matching RSTR.
enum class UsartBus : uint8_t { none, apb1l, apb1h, apb2, apb3 };

struct UsartBusClock {
    UsartBus bus = UsartBus::none;
    uint32_t mask = 0;
};

/// A kernel-clock selector field: RCC_CCIPRn (reg, 1..3) at bit `pos`,
/// three bits wide (11.8.40 .. 11.8.42). reg == 0 where the part has none.
struct UsartClockSelect {
    uint8_t reg = 0;
    uint8_t pos = 0;
};

/// Whether USART/UARTn exists on this part. The H5 numbers USARTs and
/// UARTs in one sequence - USART1, 2, 3, UART4, 5, USART6, UART7, 8, 9,
/// USART10, 11, UART12 - so n alone names the instance.
constexpr bool usart_present(uint8_t n) {
    switch (n) {
#if defined(USART1_BASE)
        case 1: return true;
#endif
#if defined(USART2_BASE)
        case 2: return true;
#endif
#if defined(USART3_BASE)
        case 3: return true;
#endif
#if defined(UART4_BASE)
        case 4: return true;
#endif
#if defined(UART5_BASE)
        case 5: return true;
#endif
#if defined(USART6_BASE)
        case 6: return true;
#endif
#if defined(UART7_BASE)
        case 7: return true;
#endif
#if defined(UART8_BASE)
        case 8: return true;
#endif
#if defined(UART9_BASE)
        case 9: return true;
#endif
#if defined(USART10_BASE)
        case 10: return true;
#endif
#if defined(USART11_BASE)
        case 11: return true;
#endif
#if defined(UART12_BASE)
        case 12: return true;
#endif
        default: return false;
    }
}

constexpr uintptr_t usart_base(uint8_t n) {
    switch (n) {
#if defined(USART1_BASE)
        case 1: return USART1_BASE;
#endif
#if defined(USART2_BASE)
        case 2: return USART2_BASE;
#endif
#if defined(USART3_BASE)
        case 3: return USART3_BASE;
#endif
#if defined(UART4_BASE)
        case 4: return UART4_BASE;
#endif
#if defined(UART5_BASE)
        case 5: return UART5_BASE;
#endif
#if defined(USART6_BASE)
        case 6: return USART6_BASE;
#endif
#if defined(UART7_BASE)
        case 7: return UART7_BASE;
#endif
#if defined(UART8_BASE)
        case 8: return UART8_BASE;
#endif
#if defined(UART9_BASE)
        case 9: return UART9_BASE;
#endif
#if defined(USART10_BASE)
        case 10: return USART10_BASE;
#endif
#if defined(USART11_BASE)
        case 11: return USART11_BASE;
#endif
#if defined(UART12_BASE)
        case 12: return UART12_BASE;
#endif
        default: return 0u;
    }
}

/// The instance's NVIC line; NonMaskableInt_IRQn (never a USART's) for an
/// absent one, which present() refuses first.
constexpr IRQn_Type usart_irq(uint8_t n) {
    switch (n) {
#if defined(USART1_BASE)
        case 1: return USART1_IRQn;
#endif
#if defined(USART2_BASE)
        case 2: return USART2_IRQn;
#endif
#if defined(USART3_BASE)
        case 3: return USART3_IRQn;
#endif
#if defined(UART4_BASE)
        case 4: return UART4_IRQn;
#endif
#if defined(UART5_BASE)
        case 5: return UART5_IRQn;
#endif
#if defined(USART6_BASE)
        case 6: return USART6_IRQn;
#endif
#if defined(UART7_BASE)
        case 7: return UART7_IRQn;
#endif
#if defined(UART8_BASE)
        case 8: return UART8_IRQn;
#endif
#if defined(UART9_BASE)
        case 9: return UART9_IRQn;
#endif
#if defined(USART10_BASE)
        case 10: return USART10_IRQn;
#endif
#if defined(USART11_BASE)
        case 11: return USART11_IRQn;
#endif
#if defined(UART12_BASE)
        case 12: return UART12_IRQn;
#endif
        default: return NonMaskableInt_IRQn;
    }
}

/// RM0481 table 624: USART1, 2, 3, 6, 10 and 11 are full instances, UART4,
/// 5, 7, 8, 9 and 12 basic (the numbering itself says which: a USART is
/// full, a UART basic). Table 625 gives a basic instance of this family
/// everything but the synchronous and smartcard modes.
constexpr bool usart_is_full(uint8_t n) {
    return n == 1 || n == 2 || n == 3 || n == 6 || n == 10 || n == 11;
}

/// The clock gate: USART1 on APB2, UART9 and UART12 on APB1's high
/// register, the rest on its low one (11.8.29 .. 11.8.31).
constexpr UsartBusClock usart_bus_clock(uint8_t n) {
    switch (n) {
#if defined(RCC_APB2ENR_USART1EN)
        case 1: return {UsartBus::apb2, RCC_APB2ENR_USART1EN};
#endif
#if defined(RCC_APB1LENR_USART2EN)
        case 2: return {UsartBus::apb1l, RCC_APB1LENR_USART2EN};
#endif
#if defined(RCC_APB1LENR_USART3EN)
        case 3: return {UsartBus::apb1l, RCC_APB1LENR_USART3EN};
#endif
#if defined(RCC_APB1LENR_UART4EN)
        case 4: return {UsartBus::apb1l, RCC_APB1LENR_UART4EN};
#endif
#if defined(RCC_APB1LENR_UART5EN)
        case 5: return {UsartBus::apb1l, RCC_APB1LENR_UART5EN};
#endif
#if defined(RCC_APB1LENR_USART6EN)
        case 6: return {UsartBus::apb1l, RCC_APB1LENR_USART6EN};
#endif
#if defined(RCC_APB1LENR_UART7EN)
        case 7: return {UsartBus::apb1l, RCC_APB1LENR_UART7EN};
#endif
#if defined(RCC_APB1LENR_UART8EN)
        case 8: return {UsartBus::apb1l, RCC_APB1LENR_UART8EN};
#endif
#if defined(RCC_APB1HENR_UART9EN)
        case 9: return {UsartBus::apb1h, RCC_APB1HENR_UART9EN};
#endif
#if defined(RCC_APB1LENR_USART10EN)
        case 10: return {UsartBus::apb1l, RCC_APB1LENR_USART10EN};
#endif
#if defined(RCC_APB1LENR_USART11EN)
        case 11: return {UsartBus::apb1l, RCC_APB1LENR_USART11EN};
#endif
#if defined(RCC_APB1HENR_UART12EN)
        case 12: return {UsartBus::apb1h, RCC_APB1HENR_UART12EN};
#endif
        default: return {};
    }
}

/// The kernel-clock selector field of each instance (11.8.40, 11.8.41):
/// CCIPR1 for USART1 to USART10, CCIPR2 for USART11 and UART12.
constexpr UsartClockSelect usart_clock_select(uint8_t n) {
    switch (n) {
#if defined(RCC_CCIPR1_USART1SEL_Pos)
        case 1: return {1, RCC_CCIPR1_USART1SEL_Pos};
#endif
#if defined(RCC_CCIPR1_USART2SEL_Pos)
        case 2: return {1, RCC_CCIPR1_USART2SEL_Pos};
#endif
#if defined(RCC_CCIPR1_USART3SEL_Pos)
        case 3: return {1, RCC_CCIPR1_USART3SEL_Pos};
#endif
#if defined(RCC_CCIPR1_UART4SEL_Pos)
        case 4: return {1, RCC_CCIPR1_UART4SEL_Pos};
#endif
#if defined(RCC_CCIPR1_UART5SEL_Pos)
        case 5: return {1, RCC_CCIPR1_UART5SEL_Pos};
#endif
#if defined(RCC_CCIPR1_USART6SEL_Pos)
        case 6: return {1, RCC_CCIPR1_USART6SEL_Pos};
#endif
#if defined(RCC_CCIPR1_UART7SEL_Pos)
        case 7: return {1, RCC_CCIPR1_UART7SEL_Pos};
#endif
#if defined(RCC_CCIPR1_UART8SEL_Pos)
        case 8: return {1, RCC_CCIPR1_UART8SEL_Pos};
#endif
#if defined(RCC_CCIPR1_UART9SEL_Pos)
        case 9: return {1, RCC_CCIPR1_UART9SEL_Pos};
#endif
#if defined(RCC_CCIPR1_USART10SEL_Pos)
        case 10: return {1, RCC_CCIPR1_USART10SEL_Pos};
#endif
#if defined(RCC_CCIPR2_USART11SEL_Pos)
        case 11: return {2, RCC_CCIPR2_USART11SEL_Pos};
#endif
#if defined(RCC_CCIPR2_UART12SEL_Pos)
        case 12: return {2, RCC_CCIPR2_UART12SEL_Pos};
#endif
        default: return {};
    }
}

/// LPUART1, the one low-power instance of every H5 part: APB3, CCIPR3.
constexpr bool lpuart_present(uint8_t n) {
#if defined(LPUART1_BASE)
    return n == 1;
#else
    (void)n;
    return false;
#endif
}
constexpr uintptr_t lpuart_base(uint8_t n) {
#if defined(LPUART1_BASE)
    return n == 1 ? LPUART1_BASE : 0u;
#else
    (void)n;
    return 0u;
#endif
}
constexpr IRQn_Type lpuart_irq(uint8_t n) {
#if defined(LPUART1_BASE)
    return n == 1 ? LPUART1_IRQn : NonMaskableInt_IRQn;
#else
    (void)n;
    return NonMaskableInt_IRQn;
#endif
}
constexpr UsartBusClock lpuart_bus_clock(uint8_t n) {
#if defined(RCC_APB3ENR_LPUART1EN)
    return n == 1 ? UsartBusClock{UsartBus::apb3, RCC_APB3ENR_LPUART1EN} : UsartBusClock{};
#else
    (void)n;
    return UsartBusClock{};
#endif
}
constexpr UsartClockSelect lpuart_clock_select(uint8_t n) {
#if defined(RCC_CCIPR3_LPUART1SEL_Pos)
    return n == 1 ? UsartClockSelect{3, RCC_CCIPR3_LPUART1SEL_Pos} : UsartClockSelect{};
#else
    (void)n;
    return UsartClockSelect{};
#endif
}

} // namespace brio
