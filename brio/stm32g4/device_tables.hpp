/*
 * device_tables.hpp
 *
 * The reserve of the stm32g4 stratum: the table of what each STM32G4 part
 * has, read off the device header and exported as constexpr data. When a
 * driver needs a fact about the part that no register of its own
 * peripheral states - does this part have a UART5, which bit of which RCC
 * register gates USART2, does the build's package bond PC6 - it asks a
 * function or a constant of this file. A program asks the same way when it
 * wants to know what it was built for:
 *
 *     static_assert(brio::usart_present(3), "no USART3 on this part");
 *     static_assert(brio::pad_bonded('C', 6), "the LED's pad is not bonded");
 *
 * Everything here is answered at compile time: the functions are
 * constexpr and read no register, so they may be called from any context
 * and inside a static_assert. Nothing in this file waits or masks
 * interrupts.
 *
 * Why the preprocessor lives in this one file (docs/design/overview.md,
 * "Generalization rule"): a probe that yields a value lives here and is
 * exported as constexpr data; a driver keeps `#ifdef` only to select
 * per-instance code. Every entry is the device header's own symbol where
 * the header has one; where it has none (which manual covers a part, which
 * pads a package bonds, what the package register reads) the entry states
 * the document's fact with its citation.
 *
 * What differs across the STM32G4 headers of cmsis-device-g4 v1.2.6, as
 * far as this stratum reaches:
 *  - WHICH MANUAL. RM0440 Rev 9 covers the category 2 parts (G431, G441),
 *    the category 3 parts (G471, G473, G474, G483, G484) and the category
 *    4 parts (G491, G4A1) - its table 1. The pack also ships the G411xB,
 *    the G411xC, the G414 and the GBK1CB, which RM0440 Rev 9 does not
 *    name: on those `rm0440_part` is false, and the clock refuses anything
 *    above the reset state (stm32g4/clock.hpp) rather than run on a guess.
 *  - WHICH DATA SHEET. DS12288 Rev 6 is the STM32G474's; the HSE's and
 *    the PLL's limits are its tables, so on every other header the clock
 *    runs the HSI16 alone (`ds12288_part`).
 *  - GPIO ports: A..G on every header (the device header's GPIOx_BASE);
 *    which pads of them a package bonds is the data sheet's (below).
 *  - USART instances: USART1 and USART2 and LPUART1 everywhere, USART3
 *    on every header but the G411s and the G414, UART4 on every header
 *    but the GBK1CB, UART5 on the G414 and on categories 3 and 4.
 *  - SPI instances: SPI1 and SPI2 on every header, SPI3 on every header
 *    but the G411s, SPI4 on category 3 alone; the I2S's clock selector on
 *    every header but the G414.
 *  - Timers: TIM1 to TIM4, 6, 7, 8, 15, 16 and 17 on every header, TIM5 on
 *    the G473, G474, G483 and G484, TIM20 on those, the G411xC, the G471
 *    and category 4.
 *  - The package: the data sheet of the build's part. DS12288 Rev 6 (the
 *    STM32G474's) is the one read; a package named on any other header is
 *    REFUSED (package_pads_read below), never checked at the port level
 *    in its place.
 */

#pragma once

#include <stddef.h>
#include <stdint.h>

#include "stm32g4xx.h"

namespace brio {

// ---- the manual -----------------------------------------------------------------

/// Whether RM0440 Rev 9 is this part's manual (table 1: categories 2, 3
/// and 4). False on the G411xB, G411xC, G414 and GBK1CB headers.
#if defined(STM32G431xx) || defined(STM32G441xx) || defined(STM32G471xx) || defined(STM32G473xx) ||        \
    defined(STM32G474xx) || defined(STM32G483xx) || defined(STM32G484xx) || defined(STM32G491xx) ||        \
    defined(STM32G4A1xx)
inline constexpr bool rm0440_part = true;
#else
inline constexpr bool rm0440_part = false;
#endif

/// RM0440's product category (table 1): 2, 3 or 4; 0 where the manual is
/// not the part's. The flash chapter is per category (ch. 3 for category
/// 3, ch. 4 for 4, ch. 5 for 2), and so is the SRAM map (2.4).
#if defined(STM32G431xx) || defined(STM32G441xx)
inline constexpr uint8_t rm0440_category = 2;
#elif defined(STM32G471xx) || defined(STM32G473xx) || defined(STM32G474xx) || defined(STM32G483xx) ||      \
    defined(STM32G484xx)
inline constexpr uint8_t rm0440_category = 3;
#elif defined(STM32G491xx) || defined(STM32G4A1xx)
inline constexpr uint8_t rm0440_category = 4;
#else
inline constexpr uint8_t rm0440_category = 0;
#endif

/// Whether DS12288 Rev 6, the STM32G474's data sheet, is this part's: the
/// HSE's range and the PLL's input, VCO and output windows the clock
/// folds are its tables 39, 41 and 46. The other parts' data sheets were
/// not read, so on them the clock refuses an HSE root and the PLL
/// (stm32g4/clock.hpp), as it refuses every rate where the manual was
/// not read.
#if defined(STM32G474xx)
inline constexpr bool ds12288_part = true;
#else
inline constexpr bool ds12288_part = false;
#endif

/// DBGMCU_IDCODE.DEV_ID for the category (RM0440 47.6.1): 0x468, 0x469,
/// 0x479; 0 where the manual is not the part's.
inline constexpr uint16_t expected_dev_id =
    rm0440_category == 2 ? 0x468u : (rm0440_category == 3 ? 0x469u : (rm0440_category == 4 ? 0x479u : 0u));

// ---- GPIO ports -------------------------------------------------------------------

/// Register block base of GPIO port `letter` (A..G), 0 when the device
/// header declares none.
constexpr uint32_t gpio_port_base(char letter) {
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
        default: return 0;
    }
}

constexpr bool gpio_port_present(char letter) { return gpio_port_base(letter) != 0u; }

/// The port's clock gate in RCC_AHB2ENR (RM0440 7.4.15), 0 for an absent
/// port.
constexpr uint32_t gpio_port_clock_mask(char letter) {
    switch (letter) {
#if defined(RCC_AHB2ENR_GPIOAEN)
        case 'A': return RCC_AHB2ENR_GPIOAEN;
#endif
#if defined(RCC_AHB2ENR_GPIOBEN)
        case 'B': return RCC_AHB2ENR_GPIOBEN;
#endif
#if defined(RCC_AHB2ENR_GPIOCEN)
        case 'C': return RCC_AHB2ENR_GPIOCEN;
#endif
#if defined(RCC_AHB2ENR_GPIODEN)
        case 'D': return RCC_AHB2ENR_GPIODEN;
#endif
#if defined(RCC_AHB2ENR_GPIOEEN)
        case 'E': return RCC_AHB2ENR_GPIOEEN;
#endif
#if defined(RCC_AHB2ENR_GPIOFEN)
        case 'F': return RCC_AHB2ENR_GPIOFEN;
#endif
#if defined(RCC_AHB2ENR_GPIOGEN)
        case 'G': return RCC_AHB2ENR_GPIOGEN;
#endif
        default: return 0;
    }
}

// ---- the package (DS12288 Rev 6, table 12 and section 7) ---------------------------
//
// One device header serves every package of a part (stm32g474xx.h the
// 48-pin to the 128-pin STM32G474), so it says which PORTS exist and never
// which of their pads a package bonds. The BUILD says which package the
// image is for, from stm32g4/cmake/stm32g4-parts.cmake:
// BRIO_STM32G4_PACKAGE_PINS, the pin count, and - for the one count that
// names two pinouts - BRIO_STM32G4_PACKAGE_UFQFPN.
//
// A pin count is not a pinout on this part. The ordering code's pin-count
// letter (section 7) gives C = 48 pins for two packages, the UFQFPN48 and
// the LQFP48, and table 12 gives them DIFFERENT pads: the UFQFPN48 bonds
// PC4, PC6, PC10 and PC11, which the LQFP48 gives to supply pins - 42
// GPIOs against 38 (table 2). M is "80 pins, 81 pins": the LQFP80 and the
// WLCSP81, two pinouts again, told apart by the count. V is the LQFP100
// and the TFBGA100, which bond the same 86 pads. The package letter that
// tells the 48-pin twins apart (T = LQFP, U = UFQFPN) is not in the part
// name a build carries (stm32g474ce), so a 48-pin build names it.

/// The packages of the STM32G474 (DS12288 section 7 and table 12), each a
/// pinout. `lqfp100` stands for the TFBGA100 too: the two bond the same
/// pads.
enum class Package : uint8_t {
    unknown = 0,
    ufqfpn48,
    lqfp48,
    lqfp64,
    lqfp80,
    wlcsp81,
    lqfp100,
    ufbga121,
    lqfp128,
};

#if defined(BRIO_STM32G4_PACKAGE_PINS)
#if BRIO_STM32G4_PACKAGE_PINS == 48
#if !defined(BRIO_STM32G4_PACKAGE_UFQFPN)
#error "brio stm32g4: a 48-pin build names its package: BRIO_STM32G4_PACKAGE_UFQFPN=1 (UFQFPN48) or 0 (LQFP48) - the two bond different pads (DS12288 table 12)"
#elif BRIO_STM32G4_PACKAGE_UFQFPN
inline constexpr Package package = Package::ufqfpn48;
#else
inline constexpr Package package = Package::lqfp48;
#endif
#elif BRIO_STM32G4_PACKAGE_PINS == 64
inline constexpr Package package = Package::lqfp64;
#elif BRIO_STM32G4_PACKAGE_PINS == 80
inline constexpr Package package = Package::lqfp80;
#elif BRIO_STM32G4_PACKAGE_PINS == 81
inline constexpr Package package = Package::wlcsp81;
#elif BRIO_STM32G4_PACKAGE_PINS == 100
inline constexpr Package package = Package::lqfp100;
#elif BRIO_STM32G4_PACKAGE_PINS == 121
inline constexpr Package package = Package::ufbga121;
#elif BRIO_STM32G4_PACKAGE_PINS == 128
inline constexpr Package package = Package::lqfp128;
#else
#error "brio stm32g4: BRIO_STM32G4_PACKAGE_PINS names no package of DS12288 (48, 64, 80, 81, 100, 121, 128)"
#endif
#else
inline constexpr Package package = Package::unknown;
#endif

/// Whether the build named a package at all.
inline constexpr bool package_known = package != Package::unknown;

/// Whether this stratum has READ the pinout of the build's package: every
/// package of the STM32G474, whose data sheet (DS12288) is here, and none
/// of any other part, whose data sheets are not.
#if defined(STM32G474xx)
inline constexpr bool package_pads_read = package_known;
#else
inline constexpr bool package_pads_read = false;
#endif

static_assert(!package_known || package_pads_read,
              "brio stm32g4: the build names a package of a part whose data sheet was not read - the "
              "pads read are the STM32G474's (DS12288); build this part with no package, which checks "
              "its ports alone");

/// What the package data register (PKG[4:0] at 0x1FFF7500, RM0440 48.3)
/// reads for a package on a category 3 part: what a program compares
/// with the build's package. The register gives one code to the WLCSP81
/// and the LQFP80 (5) and one to the LQFP128 and the UFBGA121 (7), and
/// two to the 100-pin pair (2 the LQFP100, 14 the TFBGA100: the second is
/// package_code_alt). 0xFF where there is nothing to compare.
constexpr uint8_t package_code(Package p) {
    if constexpr (rm0440_category != 3) {
        (void)p;
        return 0xFFu;
    } else {
        switch (p) {
            case Package::lqfp64: return 0x00u;
            case Package::lqfp100: return 0x02u;
            case Package::lqfp80: return 0x05u;
            case Package::wlcsp81: return 0x05u;
            case Package::lqfp128: return 0x07u;
            case Package::ufbga121: return 0x07u;
            case Package::ufqfpn48: return 0x0Au;
            case Package::lqfp48: return 0x0Bu;
            default: return 0xFFu;
        }
    }
}

/// The second code of a package whose pinout two bodies share: the
/// TFBGA100's 14 beside the LQFP100's 2 (RM0440 48.3); 0xFF elsewhere.
constexpr uint8_t package_code_alt(Package p) {
    return (rm0440_category == 3 && p == Package::lqfp100) ? 0x0Eu : 0xFFu;
}

/// The bonded pads of a port, one bit per pin, in the build's package
/// (DS12288 table 12, every row read; the totals are table 2's GPIO
/// counts):
///  - UFQFPN48: PA, PB whole, PC4, PC6, PC10, PC11, PC13..PC15, PF0,
///    PF1, PG10 - 42;
///  - LQFP48: PA, PB whole, PC13..PC15, PF0, PF1, PG10 - 38;
///  - LQFP64: PA, PB, PC whole, PD2, PF0, PF1, PG10 - 52;
///  - LQFP80: PA, PB, PC whole, PD0..PD2, PD8..PD10, PE7..PE15, PF0, PF1,
///    PG10 - 66;
///  - WLCSP81: as the LQFP80 with PD11 - 67;
///  - LQFP100 and TFBGA100: PA..PE whole, PF0..PF2, PF9, PF10, PG10 -
///    86;
///  - UFBGA121: PA..PF whole, PG0..PG4, PG10 - 102;
///  - LQFP128: PA..PF whole, PG0..PG10 - 107.
/// Where the package was not named, every pin of a present port.
constexpr uint16_t package_port_pads(char letter) {
    if (!gpio_port_present(letter)) {
        return 0u;
    }
    if constexpr (!package_pads_read) {
        return 0xFFFFu;
    } else {
        constexpr Package p = package;
        switch (letter) {
            case 'A': return 0xFFFFu;
            case 'B': return 0xFFFFu;
            case 'C':
                return p == Package::ufqfpn48 ? 0xEC50u : (p == Package::lqfp48 ? 0xE000u : 0xFFFFu);
            case 'D':
                switch (p) {
                    case Package::lqfp64: return 0x0004u;
                    case Package::lqfp80: return 0x0707u;
                    case Package::wlcsp81: return 0x0F07u;
                    case Package::lqfp100:
                    case Package::ufbga121:
                    case Package::lqfp128: return 0xFFFFu;
                    default: return 0u;
                }
            case 'E':
                switch (p) {
                    case Package::lqfp80:
                    case Package::wlcsp81: return 0xFF80u;
                    case Package::lqfp100:
                    case Package::ufbga121:
                    case Package::lqfp128: return 0xFFFFu;
                    default: return 0u;
                }
            case 'F':
                switch (p) {
                    case Package::lqfp100: return 0x0607u;
                    case Package::ufbga121:
                    case Package::lqfp128: return 0xFFFFu;
                    default: return 0x0003u;
                }
            case 'G':
                switch (p) {
                    case Package::ufbga121: return 0x041Fu;
                    case Package::lqfp128: return 0x07FFu;
                    default: return 0x0400u;
                }
            default: return 0u;
        }
    }
}

/// Whether pad P<letter><pin> is bonded in the build's package (every pin
/// of a present port where no package was named).
constexpr bool pad_bonded(char letter, uint8_t pin) {
    return pin < 16u && (package_port_pads(letter) & (1u << pin)) != 0u;
}

// ---- the flash size the part number promises --------------------------------------

/// The flash the build's part number names (the size letter: B = 128
/// Kbytes, C = 256, E = 512; DS12288 section 7), 0 where the build named
/// no part: what a suite judges the flash size register (RM0440 48.2)
/// against.
#if defined(BRIO_STM32G4_FLASH_KB)
inline constexpr uint32_t part_flash_kbytes = BRIO_STM32G4_FLASH_KB;
#else
inline constexpr uint32_t part_flash_kbytes = 0;
#endif

// ---- USART, UART and LPUART instances (RM0440 40.4, table 370) ----------------------

/// Register block base of USART1..3 and UART4..5 by their number (1..5),
/// 0 when the device does not have it.
constexpr uint32_t usart_base(uint8_t n) {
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
        default: return 0;
    }
}
constexpr bool usart_present(uint8_t n) { return usart_base(n) != 0u; }

/// LPUART1, the one low-power instance (41).
constexpr uint32_t lpuart_base(uint8_t n) {
#if defined(LPUART1_BASE)
    return n == 1u ? LPUART1_BASE : 0u;
#else
    (void)n;
    return 0u;
#endif
}
constexpr bool lpuart_present(uint8_t n) { return lpuart_base(n) != 0u; }

/// Table 370: USART1..3 are the full design (synchronous and smartcard
/// modes), UART4 and UART5 the basic one.
constexpr bool usart_is_full(uint8_t n) { return n >= 1u && n <= 3u; }

/// Which RCC enable register gates an instance (7.4.17 to 7.4.19).
enum class UsartBus : uint8_t { none, apb1r1, apb1r2, apb2 };

struct UsartBusClock {
    UsartBus bus = UsartBus::none;
    uint32_t mask = 0;
};

/// USART1 on APB2, USART2/3 and UART4/5 on APB1's first register, LPUART1
/// on its second.
constexpr UsartBusClock usart_bus_clock(uint8_t n) {
    switch (n) {
#if defined(RCC_APB2ENR_USART1EN)
        case 1: return {UsartBus::apb2, RCC_APB2ENR_USART1EN};
#endif
#if defined(RCC_APB1ENR1_USART2EN)
        case 2: return {UsartBus::apb1r1, RCC_APB1ENR1_USART2EN};
#endif
#if defined(RCC_APB1ENR1_USART3EN)
        case 3: return {UsartBus::apb1r1, RCC_APB1ENR1_USART3EN};
#endif
#if defined(RCC_APB1ENR1_UART4EN)
        case 4: return {UsartBus::apb1r1, RCC_APB1ENR1_UART4EN};
#endif
#if defined(RCC_APB1ENR1_UART5EN)
        case 5: return {UsartBus::apb1r1, RCC_APB1ENR1_UART5EN};
#endif
        default: return {};
    }
}
constexpr UsartBusClock lpuart_bus_clock(uint8_t n) {
#if defined(RCC_APB1ENR2_LPUART1EN)
    if (n == 1u) {
        return {UsartBus::apb1r2, RCC_APB1ENR2_LPUART1EN};
    }
#endif
    (void)n;
    return {};
}

/// The instance's two-bit kernel-clock field in RCC_CCIPR (7.4.26), its
/// bit position; 0xFF where the device header declares none.
constexpr uint8_t usart_clock_select_pos(uint8_t n) {
    switch (n) {
#if defined(RCC_CCIPR_USART1SEL_Pos)
        case 1: return RCC_CCIPR_USART1SEL_Pos;
#endif
#if defined(RCC_CCIPR_USART2SEL_Pos)
        case 2: return RCC_CCIPR_USART2SEL_Pos;
#endif
#if defined(RCC_CCIPR_USART3SEL_Pos)
        case 3: return RCC_CCIPR_USART3SEL_Pos;
#endif
#if defined(RCC_CCIPR_UART4SEL_Pos)
        case 4: return RCC_CCIPR_UART4SEL_Pos;
#endif
#if defined(RCC_CCIPR_UART5SEL_Pos)
        case 5: return RCC_CCIPR_UART5SEL_Pos;
#endif
        default: return 0xFFu;
    }
}
constexpr uint8_t lpuart_clock_select_pos(uint8_t n) {
#if defined(RCC_CCIPR_LPUART1SEL_Pos)
    return n == 1u ? static_cast<uint8_t>(RCC_CCIPR_LPUART1SEL_Pos) : uint8_t{0xFFu};
#else
    (void)n;
    return 0xFFu;
#endif
}

/// The instance's interrupt line: one vector each on this family, shared
/// with nothing (the device header's IRQn list).
constexpr IRQn_Type usart_irq(uint8_t n) {
    switch (n) {
        case 1: return USART1_IRQn;
        case 2: return USART2_IRQn;
#if defined(USART3_BASE)
        case 3: return USART3_IRQn;
#endif
#if defined(UART4_BASE)
        case 4: return UART4_IRQn;
#endif
#if defined(UART5_BASE)
        case 5: return UART5_IRQn;
#endif
        default: return USART1_IRQn;
    }
}
constexpr IRQn_Type lpuart_irq(uint8_t) { return LPUART1_IRQn; }

// ---- SPI / I2S instances (RM0440 ch. 42, 42.4) ---------------------------------------

/// Register block base of SPI1..4 by their number, 0 when the device does
/// not have it: SPI1 and SPI2 on every header, SPI3 on every header but
/// the G411s, SPI4 on category 3 (the G471, G473, G474, G483 and G484).
constexpr uint32_t spi_base(uint8_t n) {
    switch (n) {
#if defined(SPI1_BASE)
        case 1: return SPI1_BASE;
#endif
#if defined(SPI2_BASE)
        case 2: return SPI2_BASE;
#endif
#if defined(SPI3_BASE)
        case 3: return SPI3_BASE;
#endif
#if defined(SPI4_BASE)
        case 4: return SPI4_BASE;
#endif
        default: return 0;
    }
}
constexpr bool spi_present(uint8_t n) { return spi_base(n) != 0u; }

/// Which RCC enable register gates an instance, and which bit: SPI1 and
/// SPI4 sit on APB2 (RCC_APB2ENR, 7.4.19), SPI2 and SPI3 on APB1's first
/// register (RCC_APB1ENR1, 7.4.17). The reset bits sit at the same
/// positions (7.4.13, 7.4.11), so one mask serves both.
struct SpiBusClock {
    bool apb2 = false;
    uint32_t mask = 0;
};

constexpr SpiBusClock spi_bus_clock(uint8_t n) {
    switch (n) {
#if defined(RCC_APB2ENR_SPI1EN)
        case 1: return {true, RCC_APB2ENR_SPI1EN};
#endif
#if defined(RCC_APB1ENR1_SPI2EN)
        case 2: return {false, RCC_APB1ENR1_SPI2EN};
#endif
#if defined(RCC_APB1ENR1_SPI3EN)
        case 3: return {false, RCC_APB1ENR1_SPI3EN};
#endif
#if defined(RCC_APB2ENR_SPI4EN)
        case 4: return {true, RCC_APB2ENR_SPI4EN};
#endif
        default: return {};
    }
}

/// The instance's interrupt line: one vector each on this family, shared
/// with nothing (the device header's IRQn list). NonMaskableInt_IRQn for
/// an instance the device does not have, which Spi<n> refuses first.
constexpr IRQn_Type spi_irq(uint8_t n) {
    switch (n) {
        case 1: return SPI1_IRQn;
        case 2: return SPI2_IRQn;
#if defined(SPI3_BASE)
        case 3: return SPI3_IRQn;
#endif
#if defined(SPI4_BASE)
        case 4: return SPI4_IRQn;
#endif
        default: return NonMaskableInt_IRQn;
    }
}

/// Whether SPIn can also be an I2S: SPI2 and SPI3, never SPI1 nor SPI4
/// (table 390's "I2S support" row). Every header's IS_I2S_ALL_INSTANCE
/// names the same two, or SPI2 alone where there is no SPI3; it compares
/// pointers, so no constant expression can ask it.
constexpr bool spi_has_i2s(uint8_t n) { return (n == 2u || n == 3u) && spi_present(n); }

/// The I2S's two-bit kernel-clock field in RCC_CCIPR (7.4.26, I2S23SEL),
/// its bit position: ONE FIELD FOR BOTH INSTANCES, so what is selected for
/// one is selected for the other. 0xFF for an instance with no I2S, and on
/// the G414, whose header gives SPI2 and SPI3 the I2S and declares no
/// selector.
struct I2sClockSelect {
    uint8_t pos = 0xFF;
};

constexpr I2sClockSelect i2s_clock_select(uint8_t n) {
#if defined(RCC_CCIPR_I2S23SEL_Pos)
    if (spi_has_i2s(n)) {
        return {RCC_CCIPR_I2S23SEL_Pos};
    }
#endif
    (void)n;
    return {};
}

/// The DMAMUX request lines SPIn publishes (table 93), 0 for no such
/// instance. No device header declares them: the numbers are the manual's,
/// so on a header RM0440 does not cover (`rm0440_part` false) they are
/// unchecked.
constexpr uint8_t spi_dma_rx_request(uint8_t n) {
    switch (n) {
        case 1: return 10;
        case 2: return 12;
        case 3: return 14;
        case 4: return 106;
        default: return 0;
    }
}
constexpr uint8_t spi_dma_tx_request(uint8_t n) {
    switch (n) {
        case 1: return 11;
        case 2: return 13;
        case 3: return 15;
        case 4: return 107;
        default: return 0;
    }
}

// ---- DMA and DMAMUX (RM0440 ch. 12, 13) -----------------------------------------

/// Register block base of DMAn, 0 when the part has none.
constexpr uint32_t dma_base(uint8_t n) { return n == 1u ? DMA1_BASE : n == 2u ? DMA2_BASE : 0u; }
constexpr bool dma_present(uint8_t n) { return dma_base(n) != 0u; }

/// How many channels each controller has, counted from the channels the
/// header declares: six on the STM32G431, G441, G411xB and GBK1, eight on
/// the others (RM0440 table 87), both controllers alike.
constexpr uint8_t dma_channels(uint8_t n) {
#if defined(DMA1_Channel8_BASE) && defined(DMA2_Channel8_BASE)
    return dma_present(n) ? 8u : 0u;
#elif !defined(DMA1_Channel7_BASE) && !defined(DMA2_Channel7_BASE)
    return dma_present(n) ? 6u : 0u;
#else
#error "brio: this header declares neither six nor eight channels a DMA controller"
#endif
}

/// DMAn's clock gate and reset bit in RCC_AHB1ENR and RCC_AHB1RSTR (7.4.14,
/// 7.4.8), and the DMAMUX's own beside them.
constexpr uint32_t dma_clock_mask(uint8_t n) {
    return n == 1u ? RCC_AHB1ENR_DMA1EN : n == 2u ? RCC_AHB1ENR_DMA2EN : 0u;
}
constexpr uint32_t dma_reset_mask(uint8_t n) {
    return n == 1u ? RCC_AHB1RSTR_DMA1RST : n == 2u ? RCC_AHB1RSTR_DMA2RST : 0u;
}
inline constexpr uint32_t dmamux_clock_mask = RCC_AHB1ENR_DMAMUX1EN;

/// The interrupt line of a DMA channel: each has its own (RM0440 table 100).
constexpr IRQn_Type dma_channel_irq(uint8_t n, uint8_t ch) {
    if (n == 1u) {
        switch (ch) {
            case 1: return DMA1_Channel1_IRQn;
            case 2: return DMA1_Channel2_IRQn;
            case 3: return DMA1_Channel3_IRQn;
            case 4: return DMA1_Channel4_IRQn;
            case 5: return DMA1_Channel5_IRQn;
#if defined(DMA1_Channel7_BASE)
            case 7: return DMA1_Channel7_IRQn;
#endif
#if defined(DMA1_Channel8_BASE)
            case 8: return DMA1_Channel8_IRQn;
#endif
            default: return DMA1_Channel6_IRQn;
        }
    }
    switch (ch) {
        case 1: return DMA2_Channel1_IRQn;
        case 2: return DMA2_Channel2_IRQn;
        case 3: return DMA2_Channel3_IRQn;
        case 4: return DMA2_Channel4_IRQn;
        case 5: return DMA2_Channel5_IRQn;
#if defined(DMA2_Channel7_BASE)
        case 7: return DMA2_Channel7_IRQn;
#endif
#if defined(DMA2_Channel8_BASE)
        case 8: return DMA2_Channel8_IRQn;
#endif
        default: return DMA2_Channel6_IRQn;
    }
}
/// And the multiplexer's overruns' own.
constexpr IRQn_Type dmamux_irq() { return DMAMUX_OVR_IRQn; }

/// The multiplexer's channels, one behind each DMA channel: DMA1's first,
/// DMA2's after them (13.3.2). 0xFF for a channel the part has not.
constexpr uint8_t dmamux_channels() { return static_cast<uint8_t>(dma_channels(1) + dma_channels(2)); }
constexpr uint8_t dmamux_channel_of(uint8_t n, uint8_t ch) {
    if (ch == 0u || ch > dma_channels(n)) {
        return 0xFFu;
    }
    return static_cast<uint8_t>((n == 1u ? 0u : dma_channels(1)) + ch - 1u);
}
/// Which register of the block, x of CxCR, is channel `channel`'s. Where a
/// controller has six channels the multiplexer's 6 to 11, DMA2's, sit at x = 8
/// to 13 (13.6.1, its footnote; the header's DMAMUX1_Channel6_BASE), and
/// everywhere else the two are one number.
constexpr uint8_t dmamux_register_of(uint8_t channel) {
    return channel < 6u ? channel
                        : static_cast<uint8_t>(channel + (DMAMUX1_Channel6_BASE - DMAMUX1_BASE) / 4u - 6u);
}

// ---- the ADCs (RM0440 ch. 21; DS12288 tables 12 and 66) ---------------------------
//
// Two blocks. ADC1 and ADC2 are a pair on every part, behind ADC12EN; ADC3,
// ADC4 and ADC5 share the second one, behind ADC345EN, where a part has
// them: all three on the G473, G474, G483 and G484, ADC3 alone on the G471,
// G491 and G4A1 (the headers).

/// ADCn's register block, 0 where the header declares none.
constexpr uint32_t adc_base(uint8_t n) {
    switch (n) {
#if defined(ADC1_BASE)
        case 1: return ADC1_BASE;
#endif
#if defined(ADC2_BASE)
        case 2: return ADC2_BASE;
#endif
#if defined(ADC3_BASE)
        case 3: return ADC3_BASE;
#endif
#if defined(ADC4_BASE)
        case 4: return ADC4_BASE;
#endif
#if defined(ADC5_BASE)
        case 5: return ADC5_BASE;
#endif
        default: return 0u;
    }
}
constexpr bool adc_present(uint8_t n) { return adc_base(n) != 0u; }

/// The common block ADCn shares (21.8).
constexpr uint32_t adc_common_base(uint8_t n) {
    switch (n) {
#if defined(ADC12_COMMON_BASE)
        case 1:
        case 2: return ADC12_COMMON_BASE;
#endif
#if defined(ADC345_COMMON_BASE)
        case 3:
        case 4:
        case 5: return ADC345_COMMON_BASE;
#endif
        default: return 0u;
    }
}

/// The gate and reset bit of ADCn's block in RCC_AHB2ENR and RCC_AHB2RSTR
/// (7.4.15, 7.4.9), and the position of its two-bit kernel clock selector
/// in RCC_CCIPR (7.4.26), 0xFF where there is no such block.
constexpr uint32_t adc_clock_mask(uint8_t n) {
#if defined(RCC_AHB2ENR_ADC345EN)
    return n <= 2u ? RCC_AHB2ENR_ADC12EN : RCC_AHB2ENR_ADC345EN;
#else
    return n <= 2u ? RCC_AHB2ENR_ADC12EN : 0u;
#endif
}
constexpr uint32_t adc_reset_mask(uint8_t n) {
#if defined(RCC_AHB2RSTR_ADC345RST)
    return n <= 2u ? RCC_AHB2RSTR_ADC12RST : RCC_AHB2RSTR_ADC345RST;
#else
    return n <= 2u ? RCC_AHB2RSTR_ADC12RST : 0u;
#endif
}
constexpr uint8_t adc_clock_select_pos(uint8_t n) {
#if defined(RCC_CCIPR_ADC345SEL_Pos)
    return n <= 2u ? RCC_CCIPR_ADC12SEL_Pos : RCC_CCIPR_ADC345SEL_Pos;
#else
    return n <= 2u ? RCC_CCIPR_ADC12SEL_Pos : 0xFFu;
#endif
}

/// ADCn's vector: one for ADC1 and ADC2 together, one each for the others.
constexpr IRQn_Type adc_irq(uint8_t n) {
    switch (n) {
#if defined(ADC3_BASE)
        case 3: return ADC3_IRQn;
#endif
#if defined(ADC4_BASE)
        case 4: return ADC4_IRQn;
#endif
#if defined(ADC5_BASE)
        case 5: return ADC5_IRQn;
#endif
        default: return ADC1_2_IRQn;
    }
}

/// The DMAMUX request number (table 93).
constexpr uint8_t adc_dma_request(uint8_t n) {
    return n == 1u ? uint8_t{5} : static_cast<uint8_t>(34u + n);   // 36 to 39 for ADC2 to ADC5
}

/// Whether the pad map of the converters was read: DS12288 table 12, the
/// STM32G474's.
inline constexpr bool adc_pad_map_read = ds12288_part;

/// One pad with an ADC function: the channel it is on each converter, 0
/// where that one does not reach it (channel 0 is on no pad: figures 84 to
/// 88 tie its input to VSSA).
struct AdcPad {
    char port;
    uint8_t pin;
    uint8_t channel[5];   ///< on ADC1 to ADC5
};
inline constexpr AdcPad adc_pads[] = {
    {'A', 0, {1, 1, 0, 0, 0}},      {'A', 1, {2, 2, 0, 0, 0}},      {'A', 2, {3, 0, 0, 0, 0}},
    {'A', 3, {4, 0, 0, 0, 0}},      {'A', 4, {0, 17, 0, 0, 0}},     {'A', 5, {0, 13, 0, 0, 0}},
    {'A', 6, {0, 3, 0, 0, 0}},      {'A', 7, {0, 4, 0, 0, 0}},      {'A', 8, {0, 0, 0, 0, 1}},
    {'A', 9, {0, 0, 0, 0, 2}},      {'B', 0, {15, 0, 12, 0, 0}},    {'B', 1, {12, 0, 1, 0, 0}},
    {'B', 2, {0, 12, 0, 0, 0}},     {'B', 11, {14, 14, 0, 0, 0}},   {'B', 12, {11, 0, 0, 3, 0}},
    {'B', 13, {0, 0, 5, 0, 0}},     {'B', 14, {5, 0, 0, 4, 0}},     {'B', 15, {0, 15, 0, 5, 0}},
    {'C', 0, {6, 6, 0, 0, 0}},      {'C', 1, {7, 7, 0, 0, 0}},      {'C', 2, {8, 8, 0, 0, 0}},
    {'C', 3, {9, 9, 0, 0, 0}},      {'C', 4, {0, 5, 0, 0, 0}},      {'C', 5, {0, 11, 0, 0, 0}},
    {'D', 8, {0, 0, 0, 12, 12}},    {'D', 9, {0, 0, 0, 13, 13}},    {'D', 10, {0, 0, 7, 7, 7}},
    {'D', 11, {0, 0, 8, 8, 8}},     {'D', 12, {0, 0, 9, 9, 9}},     {'D', 13, {0, 0, 10, 10, 10}},
    {'D', 14, {0, 0, 11, 11, 11}},  {'E', 7, {0, 0, 4, 0, 0}},      {'E', 8, {0, 0, 6, 6, 6}},
    {'E', 9, {0, 0, 2, 0, 0}},      {'E', 10, {0, 0, 14, 14, 14}},  {'E', 11, {0, 0, 15, 15, 15}},
    {'E', 12, {0, 0, 16, 16, 16}},  {'E', 13, {0, 0, 3, 0, 0}},     {'E', 14, {0, 0, 0, 1, 0}},
    {'E', 15, {0, 0, 0, 2, 0}},     {'F', 0, {10, 0, 0, 0, 0}},     {'F', 1, {0, 10, 0, 0, 0}},
};

/// The channel pad P<port><pin> is on converter n, 0xFF for none.
constexpr uint8_t adc_pad_channel(uint8_t n, char port, uint8_t pin) {
    if (!adc_pad_map_read || n < 1u || n > 5u) {
        return 0xFFu;
    }
    for (const AdcPad& p : adc_pads) {
        if (p.port == port && p.pin == pin && p.channel[n - 1u] != 0u) {
            return p.channel[n - 1u];
        }
    }
    return 0xFFu;
}

/// The channels that have a negative input, one bit a channel (figures 84
/// to 88's ADCx_INNi): the negative input of channel i is the pad of
/// channel i + 1.
constexpr uint32_t adc_differential_channels(uint8_t n) {
    switch (n) {
        case 1: return 0x0'4FFEu;   // 1 to 11 and 14
        case 2: return 0x0'7FFEu;   // 1 to 14
        case 3: return 0x0'0FFEu;   // 1 to 11
        case 4: return 0x0'FFFEu;   // 1 to 15
        case 5: return 0x0'FFC2u;   // 1 and 6 to 15
        default: return 0u;
    }
}

/// The channel whose NEGATIVE input the pad is on converter n, 0xFF for
/// none.
constexpr uint8_t adc_pad_negative_of(uint8_t n, char port, uint8_t pin) {
    const uint8_t ch = adc_pad_channel(n, port, pin);
    if (ch == 0xFFu || (adc_differential_channels(n) & (1u << (ch - 1u))) == 0u) {
        return 0xFFu;
    }
    return static_cast<uint8_t>(ch - 1u);
}

/// The channels converter `seer` must not convert while `owner`'s DIFSEL is
/// `dif` (21.4.7's caution), one bit a channel. The table is walked only for
/// a `dif` that is not 0.
constexpr uint32_t adc_shadowed_channels(uint8_t owner, uint8_t seer, uint32_t dif) {
    if (!adc_pad_map_read || dif == 0u || owner < 1u || owner > 5u || seer < 1u || seer > 5u) {
        return 0u;
    }
    uint32_t m = 0;
    for (const AdcPad& p : adc_pads) {
        const uint8_t of = adc_pad_negative_of(owner, p.port, p.pin);
        if (of != 0xFFu && (dif & (1u << of)) != 0u && p.channel[seer - 1u] != 0u) {
            m |= 1u << p.channel[seer - 1u];
        }
    }
    return m;
}

// ---- I2C instances (RM0440 ch. 39, 39.3) ----------------------------------------------

/// Register block base of I2C1..4 by their number, 0 when the device does
/// not have it: I2C1 and I2C2 on every header, I2C3 on every header but
/// the G411s, I2C4 on category 3 (the G471, G473, G474, G483 and G484).
constexpr uint32_t i2c_base(uint8_t n) {
    switch (n) {
#if defined(I2C1_BASE)
        case 1: return I2C1_BASE;
#endif
#if defined(I2C2_BASE)
        case 2: return I2C2_BASE;
#endif
#if defined(I2C3_BASE)
        case 3: return I2C3_BASE;
#endif
#if defined(I2C4_BASE)
        case 4: return I2C4_BASE;
#endif
        default: return 0;
    }
}
constexpr bool i2c_present(uint8_t n) { return i2c_base(n) != 0u; }

/// Which of APB1's two enable registers gates an instance, and which bit:
/// I2C1, I2C2 and I2C3 in RCC_APB1ENR1 (7.4.17), I2C4 in RCC_APB1ENR2
/// (7.4.18). The reset bits sit at the same positions (7.4.11, 7.4.12), so
/// one mask serves both.
struct I2cBusClock {
    bool second = false;
    uint32_t mask = 0;
};

constexpr I2cBusClock i2c_bus_clock(uint8_t n) {
    switch (n) {
#if defined(RCC_APB1ENR1_I2C1EN)
        case 1: return {false, RCC_APB1ENR1_I2C1EN};
#endif
#if defined(RCC_APB1ENR1_I2C2EN)
        case 2: return {false, RCC_APB1ENR1_I2C2EN};
#endif
#if defined(RCC_APB1ENR1_I2C3EN)
        case 3: return {false, RCC_APB1ENR1_I2C3EN};
#endif
#if defined(RCC_APB1ENR2_I2C4EN)
        case 4: return {true, RCC_APB1ENR2_I2C4EN};
#endif
        default: return {};
    }
}

/// The instance's two interrupt lines, the events' (which the wake-up line
/// of the EXTI joins) and the errors'. NonMaskableInt_IRQn for an instance
/// the device does not have, which I2c<n> refuses first.
constexpr IRQn_Type i2c_event_irq(uint8_t n) {
    switch (n) {
        case 1: return I2C1_EV_IRQn;
        case 2: return I2C2_EV_IRQn;
#if defined(I2C3_BASE)
        case 3: return I2C3_EV_IRQn;
#endif
#if defined(I2C4_BASE)
        case 4: return I2C4_EV_IRQn;
#endif
        default: return NonMaskableInt_IRQn;
    }
}
constexpr IRQn_Type i2c_error_irq(uint8_t n) {
    switch (n) {
        case 1: return I2C1_ER_IRQn;
        case 2: return I2C2_ER_IRQn;
#if defined(I2C3_BASE)
        case 3: return I2C3_ER_IRQn;
#endif
#if defined(I2C4_BASE)
        case 4: return I2C4_ER_IRQn;
#endif
        default: return NonMaskableInt_IRQn;
    }
}

/// The instance's two-bit kernel-clock field: I2C1SEL to I2C3SEL in
/// RCC_CCIPR (7.4.26), I2C4SEL in RCC_CCIPR2 (7.4.30).
struct I2cClockSelect {
    bool second = false;
    uint8_t pos = 0xFF;
};

constexpr I2cClockSelect i2c_clock_select(uint8_t n) {
    switch (n) {
#if defined(RCC_CCIPR_I2C1SEL_Pos)
        case 1: return {false, RCC_CCIPR_I2C1SEL_Pos};
#endif
#if defined(RCC_CCIPR_I2C2SEL_Pos)
        case 2: return {false, RCC_CCIPR_I2C2SEL_Pos};
#endif
#if defined(RCC_CCIPR_I2C3SEL_Pos)
        case 3: return {false, RCC_CCIPR_I2C3SEL_Pos};
#endif
#if defined(RCC_CCIPR2_I2C4SEL_Pos)
        case 4: return {true, RCC_CCIPR2_I2C4SEL_Pos};
#endif
        default: return {};
    }
}

/// The EXTI's direct line of the instance's wake-up (table 101), 0xFF for
/// no such instance.
constexpr uint8_t i2c_exti_line(uint8_t n) {
    if (!i2c_present(n)) {
        return 0xFF;
    }
    switch (n) {
        case 1: return 23;
        case 2: return 24;
        case 3: return 27;
        default: return 42;
    }
}

/// SYSCFG_CFGR1's bit that gives the pads of instance n the 20 mA drive
/// (10.2.2, I2Cn_FMP: "on I2Cn pins selected through AF selection bits"), 0 for no
/// such instance.
constexpr uint32_t i2c_instance_fmp_bit(uint8_t n) {
    switch (n) {
#if defined(SYSCFG_CFGR1_I2C1_FMP)
        case 1: return SYSCFG_CFGR1_I2C1_FMP;
#endif
#if defined(SYSCFG_CFGR1_I2C2_FMP)
        case 2: return SYSCFG_CFGR1_I2C2_FMP;
#endif
#if defined(SYSCFG_CFGR1_I2C3_FMP)
        case 3: return SYSCFG_CFGR1_I2C3_FMP;
#endif
#if defined(SYSCFG_CFGR1_I2C4_FMP)
        case 4: return SYSCFG_CFGR1_I2C4_FMP;
#endif
        default: return 0;
    }
}

/// The DMAMUX request lines I2Cn publishes (table 93), 0 for no such
/// instance. No device header declares them: the numbers are the manual's,
/// so on a header RM0440 does not cover (`rm0440_part` false) they are
/// unchecked.
constexpr uint8_t i2c_dma_rx_request(uint8_t n) {
    switch (n) {
        case 1: return 16;
        case 2: return 18;
        case 3: return 20;
        case 4: return 22;
        default: return 0;
    }
}
constexpr uint8_t i2c_dma_tx_request(uint8_t n) {
    switch (n) {
        case 1: return 17;
        case 2: return 19;
        case 3: return 21;
        case 4: return 23;
        default: return 0;
    }
}

// ---- the UCPD's dead-battery pull-downs ---------------------------------------

/// PWR_CR3's bit that removes the UCPD1 dead-battery pull-downs on PB4 and
/// PB6 (RM0440 6.4.3, UCPD1_DBDIS; the header spells it UCPD_DBDIS), 0 on
/// a header that declares none (the G411 and the G414).
#if defined(PWR_CR3_UCPD_DBDIS)
inline constexpr uint32_t ucpd_dead_battery_bit = PWR_CR3_UCPD_DBDIS;
#else
inline constexpr uint32_t ucpd_dead_battery_bit = 0u;
#endif

/// The pads of port `letter` that carry the dead-battery pull-down, one
/// bit per pin: PB4 (UCPD1_CC2) and PB6 (UCPD1_CC1) (DS12288 table 12 and
/// its note 6; RM0440 47.4.3 for PB4) on a part with the bit, in the
/// build's package; 0 on every other port and part. stm32g4/pin.hpp
/// releases the pull-down when it configures one of them.
constexpr uint16_t ucpd_dead_battery_pads(char letter) {
    if (ucpd_dead_battery_bit == 0u || letter != 'B') {
        return 0u;
    }
    return static_cast<uint16_t>(((1u << 4) | (1u << 6)) & package_port_pads(letter));
}

/// Whether pad P<letter><pin> carries the dead-battery pull-down on this
/// part and package.
constexpr bool ucpd_dead_battery_pad(char letter, uint8_t pin) {
    return pin < 16u && (ucpd_dead_battery_pads(letter) & (1u << pin)) != 0u;
}

// ---- the timers ------------------------------------------------------------------
//
// Which instances a part has is the device header's to say, and so are the
// addresses, the gates and the vectors. What an instance is - channels, break
// inputs, the slave controller - is one row per kind in stm32g4/tim.hpp. The
// high-resolution timer (HRTIM, ch. 28) is another block and is not here.

/// The base address of TIMn, 0 for an instance the part does not have.
constexpr uint32_t tim_base(uint8_t n) {
    switch (n) {
        case 1: return TIM1_BASE;
        case 2: return TIM2_BASE;
        case 3: return TIM3_BASE;
        case 4: return TIM4_BASE;
#if defined(TIM5_BASE)
        case 5: return TIM5_BASE;
#endif
        case 6: return TIM6_BASE;
        case 7: return TIM7_BASE;
        case 8: return TIM8_BASE;
        case 15: return TIM15_BASE;
        case 16: return TIM16_BASE;
        case 17: return TIM17_BASE;
#if defined(TIM20_BASE)
        case 20: return TIM20_BASE;
#endif
        default: return 0;
    }
}
constexpr bool tim_present(uint8_t n) { return tim_base(n) != 0u; }

/// The timer's bus gate: TIM1, 8, 15, 16, 17 and 20 on APB2 (RCC_APB2ENR,
/// 7.4.19), the others on APB1's first register (RCC_APB1ENR1, 7.4.17). The
/// reset bits sit at the same positions (7.4.13, 7.4.11), so one mask
/// serves both.
struct TimBusClock {
    bool apb2 = false;
    uint32_t mask = 0;
};

constexpr TimBusClock tim_bus_clock(uint8_t n) {
    switch (n) {
        case 1: return {true, RCC_APB2ENR_TIM1EN};
        case 2: return {false, RCC_APB1ENR1_TIM2EN};
        case 3: return {false, RCC_APB1ENR1_TIM3EN};
        case 4: return {false, RCC_APB1ENR1_TIM4EN};
#if defined(TIM5_BASE)
        case 5: return {false, RCC_APB1ENR1_TIM5EN};
#endif
        case 6: return {false, RCC_APB1ENR1_TIM6EN};
        case 7: return {false, RCC_APB1ENR1_TIM7EN};
        case 8: return {true, RCC_APB2ENR_TIM8EN};
        case 15: return {true, RCC_APB2ENR_TIM15EN};
        case 16: return {true, RCC_APB2ENR_TIM16EN};
        case 17: return {true, RCC_APB2ENR_TIM17EN};
#if defined(TIM20_BASE)
        case 20: return {true, RCC_APB2ENR_TIM20EN};
#endif
        default: return {};
    }
}

/// The four vectors of TIM1, TIM8 and TIM20; every other timer answers its
/// one vector for all four.
enum class TimVector : uint8_t { brk, up, trg_com, cc };

/// The vector TIMn raises for `v`. TIM1 shares three of its four: the break's
/// with TIM15, the update's with TIM16, the trigger and commutation's with
/// TIM17; TIM6 and TIM7 share theirs with the DACs' underrun.
constexpr IRQn_Type tim_vector_irq(uint8_t n, TimVector v) {
    switch (n) {
        case 1:
            return v == TimVector::brk ? TIM1_BRK_TIM15_IRQn : v == TimVector::up ? TIM1_UP_TIM16_IRQn
                 : v == TimVector::trg_com ? TIM1_TRG_COM_TIM17_IRQn : TIM1_CC_IRQn;
        case 2: return TIM2_IRQn;
        case 3: return TIM3_IRQn;
        case 4: return TIM4_IRQn;
#if defined(TIM5_BASE)
        case 5: return TIM5_IRQn;
#endif
        case 6: return TIM6_DAC_IRQn;
        // Where the part has no DAC on this line the header calls it
        // TIM7_IRQn and gives this name as an alias of it.
        case 7: return TIM7_DAC_IRQn;
        case 8:
            return v == TimVector::brk ? TIM8_BRK_IRQn : v == TimVector::up ? TIM8_UP_IRQn
                 : v == TimVector::trg_com ? TIM8_TRG_COM_IRQn : TIM8_CC_IRQn;
        case 15: return TIM1_BRK_TIM15_IRQn;
        case 16: return TIM1_UP_TIM16_IRQn;
        case 17: return TIM1_TRG_COM_TIM17_IRQn;
#if defined(TIM20_BASE)
        case 20:
            return v == TimVector::brk ? TIM20_BRK_IRQn : v == TimVector::up ? TIM20_UP_IRQn
                 : v == TimVector::trg_com ? TIM20_TRG_COM_IRQn : TIM20_CC_IRQn;
#endif
        default: return NonMaskableInt_IRQn;
    }
}

/// How many comparators the part has: COMP1 to COMPn are what a break input
/// of a timer can take (tables 269, 270 and 308 list seven).
#if defined(COMP5_BASE)
inline constexpr uint8_t tim_break_comparator_inputs = 7;
#elif defined(COMP4_BASE)
inline constexpr uint8_t tim_break_comparator_inputs = 4;
#else
inline constexpr uint8_t tim_break_comparator_inputs = 3;
#endif

/// Whether the part has a high-resolution timer and a USB device, the two
/// sources of an internal trigger that are no TIM.
#if defined(HRTIM1_BASE)
inline constexpr bool tim_hrtim_link = true;
#else
inline constexpr bool tim_hrtim_link = false;
#endif
#if defined(USB_BASE)
inline constexpr bool tim_usb_sof_link = true;
#else
inline constexpr bool tim_usb_sof_link = false;
#endif

// ---- FDCAN (RM0440 ch. 44) ----------------------------------------------------

/// Register block base of FDCANn, 0 where the device has none: one on the
/// category 2 parts, the G411 and the G414, two on the G471, the G491 and
/// the G4A1, three on the G473, G474, G483 and G484.
constexpr uint32_t fdcan_base(uint8_t n) {
    switch (n) {
#if defined(FDCAN1_BASE)
        case 1: return FDCAN1_BASE;
#endif
#if defined(FDCAN2_BASE)
        case 2: return FDCAN2_BASE;
#endif
#if defined(FDCAN3_BASE)
        case 3: return FDCAN3_BASE;
#endif
        default: return 0u;
    }
}
constexpr bool fdcan_present(uint8_t n) { return fdcan_base(n) != 0u; }

/// Where FDCANn's message RAM starts: the instances' slices, 0x350 bytes
/// each, follow one another from SRAMCAN (44.3.6). 0 where there is none.
constexpr uint32_t fdcan_ram_base(uint8_t n) {
    return fdcan_present(n) ? SRAMCAN_BASE + (n - 1u) * 0x350u : 0u;
}

/// The one enable and the one reset of every instance (RCC_APB1ENR1.FDCANEN,
/// 7.4.17; RCC_APB1RSTR1.FDCANRST, 7.4.11): one mask, the bits sit at the
/// same position.
inline constexpr uint32_t fdcan_gate_mask = RCC_APB1ENR1_FDCANEN;
static_assert(RCC_APB1ENR1_FDCANEN == RCC_APB1RSTR1_FDCANRST);

/// The kernel clock's two-bit field in RCC_CCIPR (7.4.26, FDCANSEL).
inline constexpr uint8_t fdcan_clock_select_pos = RCC_CCIPR_FDCANSEL_Pos;

/// The two interrupt lines of each instance (table 100), `line` 0 or 1.
constexpr IRQn_Type fdcan_irq(uint8_t n, uint8_t line) {
    switch (n) {
#if defined(FDCAN1_BASE)
        case 1: return line == 0u ? FDCAN1_IT0_IRQn : FDCAN1_IT1_IRQn;
#endif
#if defined(FDCAN2_BASE)
        case 2: return line == 0u ? FDCAN2_IT0_IRQn : FDCAN2_IT1_IRQn;
#endif
#if defined(FDCAN3_BASE)
        case 3: return line == 0u ? FDCAN3_IT0_IRQn : FDCAN3_IT1_IRQn;
#endif
        default: return NonMaskableInt_IRQn;
    }
}

// ---- the low-power timer (RM0440 ch. 33) ----------------------------------------------

/// Register block base of LPTIM1, the family's only one (table 326) and in
/// every device header; 0 for any other number.
constexpr uint32_t lptim_base(uint8_t n) {
#if defined(LPTIM1_BASE)
    return n == 1u ? LPTIM1_BASE : 0u;
#else
    (void)n;
    return 0u;
#endif
}
constexpr bool lptim_present(uint8_t n) { return lptim_base(n) != 0u; }

/// Its bit in RCC_APB1ENR1 (7.4.17) and, at the same place, in RCC_APB1RSTR1
/// (7.4.11).
constexpr uint32_t lptim_bus_clock_mask(uint8_t n) { return lptim_present(n) ? RCC_APB1ENR1_LPTIM1EN : 0u; }

/// The position of LPTIM1SEL in RCC_CCIPR (7.4.26): 00 PCLK, 01 LSI, 10
/// HSI16, 11 LSE.
constexpr uint8_t lptim_clock_select_pos(uint8_t n) {
    return lptim_present(n) ? static_cast<uint8_t>(RCC_CCIPR_LPTIM1SEL_Pos) : uint8_t{0xFF};
}

/// Its interrupt line, its own on every part (table 100, position 49).
constexpr IRQn_Type lptim_irq(uint8_t n) { return lptim_present(n) ? LPTIM1_IRQn : NonMaskableInt_IRQn; }

/// The EXTI line of its wake-up, a direct one (table 101).
constexpr uint8_t lptim_exti_line(uint8_t n) { return lptim_present(n) ? uint8_t{37} : uint8_t{0xFF}; }

// ---- the digital-to-analog converters (RM0440 ch. 22) -----------------------------

/// Register block base of DACn (n = 1..4), 0 where the device header
/// declares none: DAC1 and DAC3 on every header, DAC2 and DAC4 on the G414,
/// G473, G474, G483 and G484.
constexpr uint32_t dac_base(uint8_t n) {
    switch (n) {
#if defined(DAC1_BASE)
        case 1: return DAC1_BASE;
#endif
#if defined(DAC2_BASE)
        case 2: return DAC2_BASE;
#endif
#if defined(DAC3_BASE)
        case 3: return DAC3_BASE;
#endif
#if defined(DAC4_BASE)
        case 4: return DAC4_BASE;
#endif
        default: return 0;
    }
}

constexpr bool dac_present(uint8_t n) { return dac_base(n) != 0u; }

/// The channels of DACn (22.3, table 183): DAC2 has one, the others two.
constexpr uint8_t dac_channels(uint8_t n) { return !dac_present(n) ? 0u : n == 2u ? 1u : 2u; }

/// Its bit in RCC_AHB2ENR (7.4.15) and, at the same place, in RCC_AHB2RSTR
/// (7.4.9): 16 to 19.
constexpr uint32_t dac_clock_mask(uint8_t n) { return dac_present(n) ? RCC_AHB2ENR_DAC1EN << (n - 1u) : 0u; }

/// The vector (table 100): TIM6's is DAC1's and DAC3's too, TIM7's DAC2's and
/// DAC4's.
constexpr IRQn_Type dac_irq(uint8_t n) {
#if defined(DAC2_BASE)
    if (n == 2u || n == 4u) {
        return TIM7_DAC_IRQn;
    }
#endif
    return dac_present(n) ? TIM6_DAC_IRQn : NonMaskableInt_IRQn;
}

/// The DMAMUX request line of DACn's channel ch, from 0 (table 93), 0 for one
/// that is not there. No device header declares them.
constexpr uint8_t dac_dma_request(uint8_t n, uint8_t ch) {
    if (ch >= dac_channels(n)) {
        return 0;
    }
    constexpr uint8_t first[] = {6, 41, 102, 104};
    return static_cast<uint8_t>(first[n - 1u] + ch);
}

/// Whether the part has the high-resolution timer, whose signals are among
/// the converters' triggers: the G414, the G474 and the G484.
#if defined(HRTIM1_BASE)
inline constexpr bool hrtim_present = true;
#else
inline constexpr bool hrtim_present = false;
#endif

// ---- the comparators (RM0440 ch. 24) ----------------------------------------------

/// Whether the device has comparator n (1..7), by its header: three on the
/// G411, seven on the G473, G474, G483, G484 and G414, four on the others.
constexpr bool comp_present(uint8_t n) {
    switch (n) {
#if defined(COMP1_BASE)
        case 1: return true;
#endif
#if defined(COMP2_BASE)
        case 2: return true;
#endif
#if defined(COMP3_BASE)
        case 3: return true;
#endif
#if defined(COMP4_BASE)
        case 4: return true;
#endif
#if defined(COMP5_BASE)
        case 5: return true;
#endif
#if defined(COMP6_BASE)
        case 6: return true;
#endif
#if defined(COMP7_BASE)
        case 7: return true;
#endif
        default: return false;
    }
}

/// Register block base of COMPn (n = 1..7), 0 where the device header
/// declares none: one to three on every header, the fourth on all but the
/// G411's, the last three on the G414, G473, G474, G483 and G484.
constexpr uint32_t comp_base(uint8_t n) {
    switch (n) {
#if defined(COMP1_BASE)
        case 1: return COMP1_BASE;
#endif
#if defined(COMP2_BASE)
        case 2: return COMP2_BASE;
#endif
#if defined(COMP3_BASE)
        case 3: return COMP3_BASE;
#endif
#if defined(COMP4_BASE)
        case 4: return COMP4_BASE;
#endif
#if defined(COMP5_BASE)
        case 5: return COMP5_BASE;
#endif
#if defined(COMP6_BASE)
        case 6: return COMP6_BASE;
#endif
#if defined(COMP7_BASE)
        case 7: return COMP7_BASE;
#endif
        default: return 0;
    }
}

/// The EXTI line COMPn's output raises (table 101), 0xFF for a comparator
/// that is not there.
constexpr uint8_t comp_exti_line(uint8_t n) {
    constexpr uint8_t line[] = {21, 22, 29, 30, 31, 32, 33};
    return comp_present(n) ? line[n - 1u] : 0xFFu;
}

/// The vector (table 100): one for COMP1 to COMP3, one for COMP4 to COMP6
/// (COMP4's alone where the part has no COMP5), one for COMP7.
constexpr IRQn_Type comp_irq(uint8_t n) {
#if defined(COMP7_BASE)
    if (n == 7u) {
        return COMP7_IRQn;
    }
#endif
#if defined(COMP5_BASE)
    if (n >= 4u && n <= 6u) {
        return COMP4_5_6_IRQn;
    }
#elif defined(COMP4_BASE)
    if (n == 4u) {
        return COMP4_IRQn;
    }
#endif
    return n >= 1u && n <= 3u && comp_present(n) ? COMP1_2_3_IRQn : NonMaskableInt_IRQn;
}

// ---- QUADSPI (RM0440 ch. 20) ----------------------------------------------------

/// The Quad-SPI interface's registers (QSPI_R_BASE), 0 on a part without
/// the block.
constexpr uint32_t quadspi_base() {
#if defined(QSPI_R_BASE)
    return QSPI_R_BASE;
#else
    return 0u;
#endif
}
constexpr bool quadspi_present() { return quadspi_base() != 0u; }

/// RCC_AHB3ENR.QSPIEN (7.4.16) and RCC_AHB3RSTR.QSPIRST (7.4.10); 0 where
/// there is no block.
constexpr uint32_t quadspi_clock_mask() {
#if defined(RCC_AHB3ENR_QSPIEN)
    return RCC_AHB3ENR_QSPIEN;
#else
    return 0u;
#endif
}
constexpr uint32_t quadspi_reset_mask() {
#if defined(RCC_AHB3RSTR_QSPIRST)
    return RCC_AHB3RSTR_QSPIRST;
#else
    return 0u;
#endif
}

/// The block's one vector; NonMaskableInt_IRQn where there is no block,
/// which the driver refuses.
constexpr IRQn_Type quadspi_irq() {
#if defined(QSPI_R_BASE)
    return QUADSPI_IRQn;
#else
    return NonMaskableInt_IRQn;
#endif
}

/// Where the flash is seen in memory-mapped mode: QSPI_BASE, 0x9000 0000,
/// 256 Mbytes of it (20.3.7, and the memory map of 2.2.2).
struct QuadspiWindow {
    bool known = false;
    uint32_t base = 0;
    uint32_t bytes = 0;
};
constexpr QuadspiWindow quadspi_window() {
#if defined(QSPI_BASE)
    return {.known = true, .base = QSPI_BASE, .bytes = 256u * 1024u * 1024u};
#else
    return {};
#endif
}

} // namespace brio
