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

} // namespace brio
