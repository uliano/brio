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
 *    pinout was read are stated below, from DS14258's pinout figures (the
 *    STM32H562 and H563) and DS14540's (the STM32H523). A build that names
 *    no package (the compile fixtures over every header) is checked at the
 *    port level only.
 *  - WHAT ONLY A REFERENCE MANUAL GIVES: the frequency ladder against the
 *    regulator's voltage scales and the flash wait states. Known for the
 *    classes RM0481 covers (STM32H523/533, H543/553, H562, H563/573) and
 *    REFUSED BY NAME on the classes whose manual was not read: the H503
 *    (RM0492) and the H5E4/E5/F4/F5. A Clock above the reset rate on one
 *    of those does not compile (stm32h5/clock.hpp), rather than run on
 *    numbers borrowed from a manual that is not theirs.
 */
#pragma once

#include <stddef.h>
#include <stdint.h>

#include <span>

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

/// Whether the class's errata sheet was read for what it says of the Run
/// scales VOS1 and VOS2: ES0565 (the STM32H562, H563 and H573) and ES0621
/// (the STM32H523 and H533).
inline constexpr bool middle_scales_read = expected_dev_id == 0x484u || expected_dev_id == 0x478u;

/// Whether silicon revision `rev_id` (DBGMCU_IDCODE.REV_ID) may not run at
/// VOS1 or VOS2: ES0565 2.2.18, revisions A (0x1000) and Z (0x1001), where a
/// flash read at either scale may fail with an ECC double error and an NMI.
/// ES0621 has no such item.
constexpr bool middle_scales_barred(uint32_t rev_id) {
    return expected_dev_id == 0x484u && (rev_id == 0x1000u || rev_id == 0x1001u);
}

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

// ---- the package (DS14258 4.1, figures 5 and 8; DS14540 4.1, figure 5) -----------------

/// The packages this stratum knows by their pin counts, the way the
/// build names them (BRIO_STM32H5_PACKAGE_PINS). `lqfp48` is the 48-pin
/// package of the STM32H523, the LQFP48 or the UFQFPN48: the two bond the
/// same pads (DS14540 figures 5 and 6), and the part number's pin-count
/// letter, all the build reads, does not tell them apart.
enum class Package : uint8_t { unknown = 0, lqfp64, lqfp100, lqfp144, ufbga169, lqfp176, lqfp48 };

#if defined(BRIO_STM32H5_PACKAGE_PINS)
#if BRIO_STM32H5_PACKAGE_PINS == 48
inline constexpr Package package = Package::lqfp48;
#elif BRIO_STM32H5_PACKAGE_PINS == 64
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
#error "brio stm32h5: BRIO_STM32H5_PACKAGE_PINS names no package this stratum knows (48, 64, 100, 144, 169, 176)"
#endif
#else
inline constexpr Package package = Package::unknown;
#endif

/// Whether the build named a package at all.
inline constexpr bool package_known = package != Package::unknown;

/// The flash size the part number promises, in Kbytes, from its size letter
/// (BRIO_STM32H5_FLASH_KB, stm32h5/cmake/stm32h5-parts.cmake; DS14540
/// section 7, DS14258 section 8); 0 where the build named no part. The
/// size the silicon reports is flash_size_kbytes() (stm32h5/flash.hpp).
#if defined(BRIO_STM32H5_FLASH_KB)
inline constexpr uint32_t part_flash_kbytes = BRIO_STM32H5_FLASH_KB;
#else
inline constexpr uint32_t part_flash_kbytes = 0u;
#endif

/// The value the device signature's package data register (PKG[5:0] at
/// 0x08FFF80E, RM0481 67.3) reads for a package: what a suite compares
/// with the build's package. 0xFF where there is nothing to compare. The
/// 48-pin value is the LQFP48's, 0x05; a UFQFPN48 reads 0x10, and a suite
/// run on one reports the mismatch.
constexpr uint8_t package_code(Package p) {
    switch (p) {
        case Package::lqfp48: return 0x05u;
        case Package::lqfp64: return 0x00u;
        case Package::lqfp100: return 0x02u;
        case Package::lqfp144: return 0x04u;
        case Package::ufbga169: return 0x06u;
        case Package::lqfp176: return 0x07u;
        default: return 0xFFu;
    }
}

/// Which data sheet's pinout and alternate-function tables were read for
/// the part's class: DS14258 for the STM32H562 and H563, DS14540 for the
/// STM32H523. `none` for every other class, whose pads are then checked at
/// the port level only and whose AF numbers are the program's word. The
/// pad maps below (the ADC's, the SPI's, the I2C's) and the bonded pads
/// follow it.
enum class PinoutSheet : uint8_t { none, ds14258, ds14540 };

#if defined(STM32H562xx) || defined(STM32H563xx)
inline constexpr PinoutSheet pinout_sheet = PinoutSheet::ds14258;
#elif defined(STM32H523xx)
inline constexpr PinoutSheet pinout_sheet = PinoutSheet::ds14540;
#else
inline constexpr PinoutSheet pinout_sheet = PinoutSheet::none;
#endif

static_assert(!(pinout_sheet == PinoutSheet::ds14258 && package == Package::lqfp48),
              "brio stm32h5: the STM32H562 and H563 come in no 48-pin package (DS14258's package list) - "
              "BRIO_STM32H5_PACKAGE_PINS names another part's");

/// Whether this stratum has READ the bonded pads of the build's package:
/// the LQFP64 and the LQFP100 of DS14258 (the STM32H562 and H563 data
/// sheet), the LQFP48 of DS14540 (the STM32H523's) - each on its own class
/// only, since a package of another class has a pinout of its own.
inline constexpr bool package_pads_read =
    (pinout_sheet == PinoutSheet::ds14258 && (package == Package::lqfp64 || package == Package::lqfp100)) ||
    (pinout_sheet == PinoutSheet::ds14540 && package == Package::lqfp48);

/// The bonded pads of a port, one bit per pin, in the build's package:
///  - LQFP64 (DS14258 figure 5): PA0..PA15, PB0..PB15 but PB9 and PB11,
///    PC0..PC15, PD2 alone, PH0 and PH1 - 49 pads, the data sheet's own
///    count;
///  - LQFP100 (DS14258 figure 8): PA, PC, PD and PE whole but PE1, PB but
///    PB11, PH0 and PH1 - 80 pads;
///  - LQFP48 (DS14540 figure 5): PA0..PA15, PB0..PB15 but PB9 and PB11,
///    PC13..PC15, PH0 and PH1 - 35 pads, table 2's GPIO count for the
///    STM32H523Cx (PB11 is on no package of that class: table 14 has no
///    such row).
/// Where the package's pads were not read, every pin of a present port.
constexpr uint16_t package_port_pads(char letter) {
    if (!gpio_port_present(letter)) {
        return 0u;
    }
    if constexpr (!package_pads_read) {
        return 0xFFFFu;
    } else if constexpr (package == Package::lqfp48) {
        switch (letter) {
            case 'A': return 0xFFFFu;
            case 'B': return static_cast<uint16_t>(0xFFFFu & ~((1u << 9) | (1u << 11)));
            case 'C': return static_cast<uint16_t>((1u << 13) | (1u << 14) | (1u << 15));
            case 'H': return 0x0003u;
            default: return 0u;
        }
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

// ---- the UCPD's dead-battery pull-downs (RM0481 10.11.10; DS14258 table 14, DS14540 table 13) ---

/// PWR_UCPDR's UCPD_DBDIS: set, it removes the Type-C dead-battery
/// pull-down behaviour from UCPD1's CC1 and CC2 pads; cleared (its reset
/// value, put back by every reset) the behaviour is enabled again. 0 on a
/// header with no UCPD (the H503). ucpd_dead_battery_register is
/// PWR_UCPDR's address, 0 there too: the H503's PWR block has no such
/// register, so the address is a value the drivers can name on every
/// header.
#if defined(PWR_UCPDR_UCPD_DBDIS)
inline constexpr uint32_t ucpd_dead_battery_bit = PWR_UCPDR_UCPD_DBDIS;
inline constexpr uintptr_t ucpd_dead_battery_register = PWR_BASE + offsetof(PWR_TypeDef, UCPDR);
#else
inline constexpr uint32_t ucpd_dead_battery_bit = 0u;
inline constexpr uintptr_t ucpd_dead_battery_register = 0u;
#endif

/// The pads of port `letter` that carry the dead-battery pull-down, one
/// bit per pin: PB13 (UCPD1_CC1) and PB14 (UCPD1_CC2) on a part with the
/// bit, in the build's package; 0 on every other port and part.
/// stm32h5/pin.hpp releases the pull-down when it configures one of them.
constexpr uint16_t ucpd_dead_battery_pads(char letter) {
    if (ucpd_dead_battery_bit == 0u || letter != 'B') {
        return 0u;
    }
    return static_cast<uint16_t>(((1u << 13) | (1u << 14)) & package_port_pads(letter));
}

/// Whether pad P<letter><pin> carries the dead-battery pull-down on this
/// part and package.
constexpr bool ucpd_dead_battery_pad(char letter, uint8_t pin) {
    return pin < 16u && (ucpd_dead_battery_pads(letter) & (1u << pin)) != 0u;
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
    /// The top of each wait-state band (LATENCY 0..5) at each scale; a band
    /// that does not exist at that scale is 0.
    uint32_t vos3_band_hz[6] = {};
    uint32_t vos0_band_hz[6] = {};
    uint32_t vos2_band_hz[6] = {};
    uint32_t vos1_band_hz[6] = {};
};

/// Table 48 is one table for every class of RM0481, and the general
/// operating conditions of DS14258 (table 20, the STM32H562 and H563) and
/// of DS14540 (table 19, the STM32H523) give the same four ceilings (100,
/// 150, 200 and 250 MHz). The VOS1 and VOS2 columns serve a clock that
/// asks for the four scales (RunScales, stm32h5/clock.hpp).
constexpr SysclkLadder sysclk_ladder() {
    if constexpr (!rm0481_class) {
        return SysclkLadder{};
    } else {
        return SysclkLadder{
            true,
            100'000'000u, 150'000'000u, 200'000'000u, 250'000'000u,
            {20'000'000u, 40'000'000u, 60'000'000u, 80'000'000u, 100'000'000u, 0u},
            {42'000'000u, 84'000'000u, 126'000'000u, 168'000'000u, 210'000'000u, 250'000'000u},
            {30'000'000u, 60'000'000u, 90'000'000u, 120'000'000u, 150'000'000u, 0u},
            {34'000'000u, 68'000'000u, 102'000'000u, 136'000'000u, 170'000'000u, 200'000'000u},
        };
    }
}

// ---- the PLLs (RM0481 11.4.5; the device header) ----------------------------------------

/// Whether the part has PLL3: every class of RM0481 but the H543/H553
/// (11.4.5's note a), where RCC_PLL3CFGR is not declared either (11.8.9).
#if defined(RCC_CR_PLL3ON)
inline constexpr bool pll3_present = true;
/// PLL3's registers, bits and fields at PLL1's places plus the steps PLL2
/// takes, twice (11.8.1, 11.8.7, 11.8.9, 11.8.10, 11.8.14, 11.8.15): what
/// stm32h5/clock.hpp's numbered PLL verbs compute, held against the header.
inline constexpr bool pll3_layout_holds =
    offsetof(RCC_TypeDef, PLL3CFGR) - offsetof(RCC_TypeDef, PLL1CFGR) == 8u &&
    offsetof(RCC_TypeDef, PLL3DIVR) - offsetof(RCC_TypeDef, PLL1DIVR) == 16u &&
    offsetof(RCC_TypeDef, PLL3FRACR) - offsetof(RCC_TypeDef, PLL1FRACR) == 16u &&
    RCC_CR_PLL3ON == (RCC_CR_PLL1ON << 4) && RCC_CR_PLL3RDY == (RCC_CR_PLL1RDY << 4) &&
    RCC_PLL3CFGR_PLL3SRC_Msk == RCC_PLL1CFGR_PLL1SRC_Msk && RCC_PLL3CFGR_PLL3RGE_Msk == RCC_PLL1CFGR_PLL1RGE_Msk &&
    RCC_PLL3CFGR_PLL3VCOSEL == RCC_PLL1CFGR_PLL1VCOSEL && RCC_PLL3CFGR_PLL3M_Msk == RCC_PLL1CFGR_PLL1M_Msk &&
    RCC_PLL3CFGR_PLL3PEN == RCC_PLL1CFGR_PLL1PEN && RCC_PLL3CFGR_PLL3QEN == RCC_PLL1CFGR_PLL1QEN &&
    RCC_PLL3CFGR_PLL3REN == RCC_PLL1CFGR_PLL1REN && RCC_PLL3DIVR_PLL3N_Msk == RCC_PLL1DIVR_PLL1N_Msk &&
    RCC_PLL3DIVR_PLL3P_Msk == RCC_PLL1DIVR_PLL1P_Msk && RCC_PLL3DIVR_PLL3Q_Msk == RCC_PLL1DIVR_PLL1Q_Msk &&
    RCC_PLL3DIVR_PLL3R_Msk == RCC_PLL1DIVR_PLL1R_Msk;
#else
inline constexpr bool pll3_present = false;
inline constexpr bool pll3_layout_holds = true;   // nothing computes PLL3's addresses there
#endif

/// Where PLL3 is missing, the kernel-clock fields that name it elsewhere
/// name PLL2 at the same code: USBSEL's 10 is pll2_q_ck and I2C1SEL..I2C3SEL's
/// 01 pll2_r_ck on the H543/H553 (11.8.43). Every other field's PLL3 code is
/// reserved there. The drivers' two aliases exist under this constant alone
/// (i2c_pll2_r, usb_pll2_q), so on a part with a PLL3 they do not compile.
inline constexpr bool pll2_stands_for_pll3 = rm0481_class && !pll3_present;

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


// ---- EXTI (RM0481 ch. 18) ---------------------------------------------------------------
//
// WHAT DIFFERS ACROSS THE FAMILY is which lines exist above the sixteen
// GPIO lines, which of them are configurable, and whether the third
// register group exists - and the device header states all three, so
// nothing below is a copied table:
//  - EXTI_IMR1_IM_Msk, EXTI_IMR2_IM_Msk and (from the H543 class up)
//    EXTI_IMR3_IM_Msk are per-class masks, the authority on which lines
//    the part implements at all (table 157's footnotes, folded in by ST);
//  - a CONFIGURABLE line is one with a rising-trigger bit, so the RTSR
//    bit masks say which lines those are; a DIRECT line has no
//    RTSR/FTSR/SWIER/RPR/FPR bit and is enabled in its own peripheral;
//  - the third group (RTSR3..FPR3, IMR3, EMR3) is a STRUCT MEMBER
//    question - members on the H543/H553 and H5Ex/H5Fx headers only -
//    exported as pointers, null where the register does not exist.
// The GPIO half is uniform: EXTICR is four registers of four 8-bit
// fields on every part, so there are always sixteen GPIO lines, lines
// 0..15, and on this family each has a vector of its own.

/// Sixteen, read off the header's EXTICR array: four registers, four
/// port-selection fields each (18.7.22 .. 18.7.25).
constexpr uint8_t exti_gpio_lines =
    static_cast<uint8_t>(sizeof(EXTI_TypeDef::EXTICR) / sizeof(uint32_t) * 4u);

/// Which of lines 0..31, 32..63 and 64..95 the part implements (bit 0 of
/// the second and third masks is line 32 and 64).
constexpr uint32_t exti_implemented_mask1 = EXTI_IMR1_IM_Msk;
constexpr uint32_t exti_implemented_mask2 =
#if defined(EXTI_IMR2_IM_Msk)
    EXTI_IMR2_IM_Msk;
#else
    0u;
#endif
constexpr uint32_t exti_implemented_mask3 =
#if defined(EXTI_IMR3_IM_Msk)
    EXTI_IMR3_IM_Msk;
#else
    0u;
#endif

/// Which lines are CONFIGURABLE (they have a rising-trigger bit), per
/// group, bit 0 of the second and third masks being line 32 and 64.
constexpr uint32_t exti_configurable_mask1 = 0u
#if defined(EXTI_RTSR1_RT0_Msk)
    | EXTI_RTSR1_RT0_Msk
#endif
#if defined(EXTI_RTSR1_RT1_Msk)
    | EXTI_RTSR1_RT1_Msk
#endif
#if defined(EXTI_RTSR1_RT2_Msk)
    | EXTI_RTSR1_RT2_Msk
#endif
#if defined(EXTI_RTSR1_RT3_Msk)
    | EXTI_RTSR1_RT3_Msk
#endif
#if defined(EXTI_RTSR1_RT4_Msk)
    | EXTI_RTSR1_RT4_Msk
#endif
#if defined(EXTI_RTSR1_RT5_Msk)
    | EXTI_RTSR1_RT5_Msk
#endif
#if defined(EXTI_RTSR1_RT6_Msk)
    | EXTI_RTSR1_RT6_Msk
#endif
#if defined(EXTI_RTSR1_RT7_Msk)
    | EXTI_RTSR1_RT7_Msk
#endif
#if defined(EXTI_RTSR1_RT8_Msk)
    | EXTI_RTSR1_RT8_Msk
#endif
#if defined(EXTI_RTSR1_RT9_Msk)
    | EXTI_RTSR1_RT9_Msk
#endif
#if defined(EXTI_RTSR1_RT10_Msk)
    | EXTI_RTSR1_RT10_Msk
#endif
#if defined(EXTI_RTSR1_RT11_Msk)
    | EXTI_RTSR1_RT11_Msk
#endif
#if defined(EXTI_RTSR1_RT12_Msk)
    | EXTI_RTSR1_RT12_Msk
#endif
#if defined(EXTI_RTSR1_RT13_Msk)
    | EXTI_RTSR1_RT13_Msk
#endif
#if defined(EXTI_RTSR1_RT14_Msk)
    | EXTI_RTSR1_RT14_Msk
#endif
#if defined(EXTI_RTSR1_RT15_Msk)
    | EXTI_RTSR1_RT15_Msk
#endif
#if defined(EXTI_RTSR1_RT16_Msk)
    | EXTI_RTSR1_RT16_Msk
#endif
#if defined(EXTI_RTSR1_RT17_Msk)
    | EXTI_RTSR1_RT17_Msk
#endif
#if defined(EXTI_RTSR1_RT18_Msk)
    | EXTI_RTSR1_RT18_Msk
#endif
#if defined(EXTI_RTSR1_RT19_Msk)
    | EXTI_RTSR1_RT19_Msk
#endif
#if defined(EXTI_RTSR1_RT20_Msk)
    | EXTI_RTSR1_RT20_Msk
#endif
#if defined(EXTI_RTSR1_RT21_Msk)
    | EXTI_RTSR1_RT21_Msk
#endif
#if defined(EXTI_RTSR1_RT22_Msk)
    | EXTI_RTSR1_RT22_Msk
#endif
#if defined(EXTI_RTSR1_RT23_Msk)
    | EXTI_RTSR1_RT23_Msk
#endif
#if defined(EXTI_RTSR1_RT24_Msk)
    | EXTI_RTSR1_RT24_Msk
#endif
#if defined(EXTI_RTSR1_RT25_Msk)
    | EXTI_RTSR1_RT25_Msk
#endif
#if defined(EXTI_RTSR1_RT26_Msk)
    | EXTI_RTSR1_RT26_Msk
#endif
#if defined(EXTI_RTSR1_RT27_Msk)
    | EXTI_RTSR1_RT27_Msk
#endif
#if defined(EXTI_RTSR1_RT28_Msk)
    | EXTI_RTSR1_RT28_Msk
#endif
#if defined(EXTI_RTSR1_RT29_Msk)
    | EXTI_RTSR1_RT29_Msk
#endif
#if defined(EXTI_RTSR1_RT30_Msk)
    | EXTI_RTSR1_RT30_Msk
#endif
#if defined(EXTI_RTSR1_RT31_Msk)
    | EXTI_RTSR1_RT31_Msk
#endif
    ;
constexpr uint32_t exti_configurable_mask2 = 0u
#if defined(EXTI_RTSR2_RT32_Msk)
    | EXTI_RTSR2_RT32_Msk
#endif
#if defined(EXTI_RTSR2_RT33_Msk)
    | EXTI_RTSR2_RT33_Msk
#endif
#if defined(EXTI_RTSR2_RT34_Msk)
    | EXTI_RTSR2_RT34_Msk
#endif
#if defined(EXTI_RTSR2_RT35_Msk)
    | EXTI_RTSR2_RT35_Msk
#endif
#if defined(EXTI_RTSR2_RT36_Msk)
    | EXTI_RTSR2_RT36_Msk
#endif
#if defined(EXTI_RTSR2_RT37_Msk)
    | EXTI_RTSR2_RT37_Msk
#endif
#if defined(EXTI_RTSR2_RT38_Msk)
    | EXTI_RTSR2_RT38_Msk
#endif
#if defined(EXTI_RTSR2_RT39_Msk)
    | EXTI_RTSR2_RT39_Msk
#endif
#if defined(EXTI_RTSR2_RT40_Msk)
    | EXTI_RTSR2_RT40_Msk
#endif
#if defined(EXTI_RTSR2_RT41_Msk)
    | EXTI_RTSR2_RT41_Msk
#endif
#if defined(EXTI_RTSR2_RT42_Msk)
    | EXTI_RTSR2_RT42_Msk
#endif
#if defined(EXTI_RTSR2_RT43_Msk)
    | EXTI_RTSR2_RT43_Msk
#endif
#if defined(EXTI_RTSR2_RT44_Msk)
    | EXTI_RTSR2_RT44_Msk
#endif
#if defined(EXTI_RTSR2_RT45_Msk)
    | EXTI_RTSR2_RT45_Msk
#endif
#if defined(EXTI_RTSR2_RT46_Msk)
    | EXTI_RTSR2_RT46_Msk
#endif
#if defined(EXTI_RTSR2_RT47_Msk)
    | EXTI_RTSR2_RT47_Msk
#endif
#if defined(EXTI_RTSR2_RT48_Msk)
    | EXTI_RTSR2_RT48_Msk
#endif
#if defined(EXTI_RTSR2_RT49_Msk)
    | EXTI_RTSR2_RT49_Msk
#endif
#if defined(EXTI_RTSR2_RT50_Msk)
    | EXTI_RTSR2_RT50_Msk
#endif
#if defined(EXTI_RTSR2_RT51_Msk)
    | EXTI_RTSR2_RT51_Msk
#endif
#if defined(EXTI_RTSR2_RT52_Msk)
    | EXTI_RTSR2_RT52_Msk
#endif
#if defined(EXTI_RTSR2_RT53_Msk)
    | EXTI_RTSR2_RT53_Msk
#endif
#if defined(EXTI_RTSR2_RT54_Msk)
    | EXTI_RTSR2_RT54_Msk
#endif
#if defined(EXTI_RTSR2_RT55_Msk)
    | EXTI_RTSR2_RT55_Msk
#endif
#if defined(EXTI_RTSR2_RT56_Msk)
    | EXTI_RTSR2_RT56_Msk
#endif
#if defined(EXTI_RTSR2_RT57_Msk)
    | EXTI_RTSR2_RT57_Msk
#endif
#if defined(EXTI_RTSR2_RT58_Msk)
    | EXTI_RTSR2_RT58_Msk
#endif
#if defined(EXTI_RTSR2_RT59_Msk)
    | EXTI_RTSR2_RT59_Msk
#endif
#if defined(EXTI_RTSR2_RT60_Msk)
    | EXTI_RTSR2_RT60_Msk
#endif
#if defined(EXTI_RTSR2_RT61_Msk)
    | EXTI_RTSR2_RT61_Msk
#endif
#if defined(EXTI_RTSR2_RT62_Msk)
    | EXTI_RTSR2_RT62_Msk
#endif
#if defined(EXTI_RTSR2_RT63_Msk)
    | EXTI_RTSR2_RT63_Msk
#endif
    ;
constexpr uint32_t exti_configurable_mask3 = 0u
#if defined(EXTI_RTSR3_RT64_Msk)
    | EXTI_RTSR3_RT64_Msk
#endif
#if defined(EXTI_RTSR3_RT65_Msk)
    | EXTI_RTSR3_RT65_Msk
#endif
#if defined(EXTI_RTSR3_RT66_Msk)
    | EXTI_RTSR3_RT66_Msk
#endif
#if defined(EXTI_RTSR3_RT67_Msk)
    | EXTI_RTSR3_RT67_Msk
#endif
#if defined(EXTI_RTSR3_RT68_Msk)
    | EXTI_RTSR3_RT68_Msk
#endif
#if defined(EXTI_RTSR3_RT69_Msk)
    | EXTI_RTSR3_RT69_Msk
#endif
#if defined(EXTI_RTSR3_RT70_Msk)
    | EXTI_RTSR3_RT70_Msk
#endif
#if defined(EXTI_RTSR3_RT71_Msk)
    | EXTI_RTSR3_RT71_Msk
#endif
#if defined(EXTI_RTSR3_RT72_Msk)
    | EXTI_RTSR3_RT72_Msk
#endif
#if defined(EXTI_RTSR3_RT73_Msk)
    | EXTI_RTSR3_RT73_Msk
#endif
#if defined(EXTI_RTSR3_RT74_Msk)
    | EXTI_RTSR3_RT74_Msk
#endif
#if defined(EXTI_RTSR3_RT75_Msk)
    | EXTI_RTSR3_RT75_Msk
#endif
#if defined(EXTI_RTSR3_RT76_Msk)
    | EXTI_RTSR3_RT76_Msk
#endif
#if defined(EXTI_RTSR3_RT77_Msk)
    | EXTI_RTSR3_RT77_Msk
#endif
#if defined(EXTI_RTSR3_RT78_Msk)
    | EXTI_RTSR3_RT78_Msk
#endif
#if defined(EXTI_RTSR3_RT79_Msk)
    | EXTI_RTSR3_RT79_Msk
#endif
#if defined(EXTI_RTSR3_RT80_Msk)
    | EXTI_RTSR3_RT80_Msk
#endif
#if defined(EXTI_RTSR3_RT81_Msk)
    | EXTI_RTSR3_RT81_Msk
#endif
#if defined(EXTI_RTSR3_RT82_Msk)
    | EXTI_RTSR3_RT82_Msk
#endif
#if defined(EXTI_RTSR3_RT83_Msk)
    | EXTI_RTSR3_RT83_Msk
#endif
#if defined(EXTI_RTSR3_RT84_Msk)
    | EXTI_RTSR3_RT84_Msk
#endif
#if defined(EXTI_RTSR3_RT85_Msk)
    | EXTI_RTSR3_RT85_Msk
#endif
#if defined(EXTI_RTSR3_RT86_Msk)
    | EXTI_RTSR3_RT86_Msk
#endif
#if defined(EXTI_RTSR3_RT87_Msk)
    | EXTI_RTSR3_RT87_Msk
#endif
#if defined(EXTI_RTSR3_RT88_Msk)
    | EXTI_RTSR3_RT88_Msk
#endif
#if defined(EXTI_RTSR3_RT89_Msk)
    | EXTI_RTSR3_RT89_Msk
#endif
#if defined(EXTI_RTSR3_RT90_Msk)
    | EXTI_RTSR3_RT90_Msk
#endif
#if defined(EXTI_RTSR3_RT91_Msk)
    | EXTI_RTSR3_RT91_Msk
#endif
#if defined(EXTI_RTSR3_RT92_Msk)
    | EXTI_RTSR3_RT92_Msk
#endif
#if defined(EXTI_RTSR3_RT93_Msk)
    | EXTI_RTSR3_RT93_Msk
#endif
#if defined(EXTI_RTSR3_RT94_Msk)
    | EXTI_RTSR3_RT94_Msk
#endif
#if defined(EXTI_RTSR3_RT95_Msk)
    | EXTI_RTSR3_RT95_Msk
#endif
    ;

constexpr bool exti_line_implemented(uint8_t line) {
    if (line < 32u) {
        return (exti_implemented_mask1 & (1u << line)) != 0u;
    }
    if (line < 64u) {
        return (exti_implemented_mask2 & (1u << (line - 32u))) != 0u;
    }
    return line < 96u && (exti_implemented_mask3 & (1u << (line - 64u))) != 0u;
}

constexpr bool exti_line_configurable(uint8_t line) {
    if (line < 32u) {
        return (exti_configurable_mask1 & (1u << line)) != 0u;
    }
    if (line < 64u) {
        return (exti_configurable_mask2 & (1u << (line - 32u))) != 0u;
    }
    return line < 96u && (exti_configurable_mask3 & (1u << (line - 64u))) != 0u;
}

/// EXTICR's code for a GPIO port (18.7.22: 0x00 port A .. 0x08 port I),
/// 0xFF for a port the device header does not declare.
constexpr uint8_t exti_port_code(char letter) {
    return gpio_port_present(letter) ? static_cast<uint8_t>(letter - 'A') : uint8_t{0xFFu};
}

/// The vector of GPIO line `line`: one per line on every part of the
/// family, EXTI0_IRQn .. EXTI15_IRQn; NonMaskableInt_IRQn past 15.
constexpr IRQn_Type exti_gpio_irq(uint8_t line) {
    switch (line) {
        case 0: return EXTI0_IRQn;
        case 1: return EXTI1_IRQn;
        case 2: return EXTI2_IRQn;
        case 3: return EXTI3_IRQn;
        case 4: return EXTI4_IRQn;
        case 5: return EXTI5_IRQn;
        case 6: return EXTI6_IRQn;
        case 7: return EXTI7_IRQn;
        case 8: return EXTI8_IRQn;
        case 9: return EXTI9_IRQn;
        case 10: return EXTI10_IRQn;
        case 11: return EXTI11_IRQn;
        case 12: return EXTI12_IRQn;
        case 13: return EXTI13_IRQn;
        case 14: return EXTI14_IRQn;
        case 15: return EXTI15_IRQn;
        default: return NonMaskableInt_IRQn;
    }
}

/// The third register group, a struct-member question (above): null on
/// every class whose header has no IMR3.
inline volatile uint32_t* exti_group3(uint8_t offset_words) {
#if defined(EXTI_IMR3_IM_Msk)
    return reinterpret_cast<volatile uint32_t*>(EXTI_BASE) + offset_words;
#else
    (void)offset_words;
    return nullptr;
#endif
}

// ---- the timers (RM0481 ch. 43 .. 47) ----------------------------------------------------
//
// PRESENCE is the header's (TIMn_BASE); WHAT EACH INSTANCE IS - counter
// width, channels, complementary outputs, slave controller, master mode,
// break inputs, repetition counter, centre-aligned counting, encoder and
// index, ETR, DMA, the asymmetric dead time - is the reference manual's,
// one chapter per kind of timer, and the header's one TIM_TypeDef says
// none of it (`TIM13->SMCR` compiles and writes a hole). Those facts are
// RM0481's, known on the classes it covers and REFUSED BY NAME on the
// H503 (RM0492) and the H5Ex/H5Fx, whose manuals were not read: on those
// `tim_known` is false and stm32h5/tim.hpp does not compile a Tim<n>.

/// Whether this stratum has read the timer chapters of this part's
/// manual: the RM0481 classes only.
inline constexpr bool tim_known = rm0481_class;

/// Whether the device header declares TIMn.
constexpr bool tim_present(uint8_t n) {
    switch (n) {
#if defined(TIM1_BASE)
        case 1: return true;
#endif
#if defined(TIM2_BASE)
        case 2: return true;
#endif
#if defined(TIM3_BASE)
        case 3: return true;
#endif
#if defined(TIM4_BASE)
        case 4: return true;
#endif
#if defined(TIM5_BASE)
        case 5: return true;
#endif
#if defined(TIM6_BASE)
        case 6: return true;
#endif
#if defined(TIM7_BASE)
        case 7: return true;
#endif
#if defined(TIM8_BASE)
        case 8: return true;
#endif
#if defined(TIM12_BASE)
        case 12: return true;
#endif
#if defined(TIM13_BASE)
        case 13: return true;
#endif
#if defined(TIM14_BASE)
        case 14: return true;
#endif
#if defined(TIM15_BASE)
        case 15: return true;
#endif
#if defined(TIM16_BASE)
        case 16: return true;
#endif
#if defined(TIM17_BASE)
        case 17: return true;
#endif
        default: return false;
    }
}

constexpr uintptr_t tim_base(uint8_t n) {
    switch (n) {
#if defined(TIM1_BASE)
        case 1: return TIM1_BASE;
#endif
#if defined(TIM2_BASE)
        case 2: return TIM2_BASE;
#endif
#if defined(TIM3_BASE)
        case 3: return TIM3_BASE;
#endif
#if defined(TIM4_BASE)
        case 4: return TIM4_BASE;
#endif
#if defined(TIM5_BASE)
        case 5: return TIM5_BASE;
#endif
#if defined(TIM6_BASE)
        case 6: return TIM6_BASE;
#endif
#if defined(TIM7_BASE)
        case 7: return TIM7_BASE;
#endif
#if defined(TIM8_BASE)
        case 8: return TIM8_BASE;
#endif
#if defined(TIM12_BASE)
        case 12: return TIM12_BASE;
#endif
#if defined(TIM13_BASE)
        case 13: return TIM13_BASE;
#endif
#if defined(TIM14_BASE)
        case 14: return TIM14_BASE;
#endif
#if defined(TIM15_BASE)
        case 15: return TIM15_BASE;
#endif
#if defined(TIM16_BASE)
        case 16: return TIM16_BASE;
#endif
#if defined(TIM17_BASE)
        case 17: return TIM17_BASE;
#endif
        default: return 0u;
    }
}

/// The timer's bus gate and reset bit: TIM1, TIM8 and TIM15..17 on APB2,
/// the rest on APB1's low register (RM0481 11.8.29, 11.8.31).
struct TimBusClock {
    bool apb2 = false;
    uint32_t enable_mask = 0;
    uint32_t reset_mask = 0;
};

constexpr TimBusClock tim_bus_clock(uint8_t n) {
    switch (n) {
#if defined(TIM1_BASE)
        case 1: return {true, RCC_APB2ENR_TIM1EN, RCC_APB2RSTR_TIM1RST};
#endif
#if defined(TIM2_BASE)
        case 2: return {false, RCC_APB1LENR_TIM2EN, RCC_APB1LRSTR_TIM2RST};
#endif
#if defined(TIM3_BASE)
        case 3: return {false, RCC_APB1LENR_TIM3EN, RCC_APB1LRSTR_TIM3RST};
#endif
#if defined(TIM4_BASE)
        case 4: return {false, RCC_APB1LENR_TIM4EN, RCC_APB1LRSTR_TIM4RST};
#endif
#if defined(TIM5_BASE)
        case 5: return {false, RCC_APB1LENR_TIM5EN, RCC_APB1LRSTR_TIM5RST};
#endif
#if defined(TIM6_BASE)
        case 6: return {false, RCC_APB1LENR_TIM6EN, RCC_APB1LRSTR_TIM6RST};
#endif
#if defined(TIM7_BASE)
        case 7: return {false, RCC_APB1LENR_TIM7EN, RCC_APB1LRSTR_TIM7RST};
#endif
#if defined(TIM8_BASE)
        case 8: return {true, RCC_APB2ENR_TIM8EN, RCC_APB2RSTR_TIM8RST};
#endif
#if defined(TIM12_BASE)
        case 12: return {false, RCC_APB1LENR_TIM12EN, RCC_APB1LRSTR_TIM12RST};
#endif
#if defined(TIM13_BASE)
        case 13: return {false, RCC_APB1LENR_TIM13EN, RCC_APB1LRSTR_TIM13RST};
#endif
#if defined(TIM14_BASE)
        case 14: return {false, RCC_APB1LENR_TIM14EN, RCC_APB1LRSTR_TIM14RST};
#endif
#if defined(TIM15_BASE)
        case 15: return {true, RCC_APB2ENR_TIM15EN, RCC_APB2RSTR_TIM15RST};
#endif
#if defined(TIM16_BASE)
        case 16: return {true, RCC_APB2ENR_TIM16EN, RCC_APB2RSTR_TIM16RST};
#endif
#if defined(TIM17_BASE)
        case 17: return {true, RCC_APB2ENR_TIM17EN, RCC_APB2RSTR_TIM17RST};
#endif
        default: return {};
    }
}

/// The timer's vector: its global one, or the update vector of TIM1 and
/// TIM8, which have four (break, update, trigger and commutation,
/// capture/compare - table 154). NonMaskableInt_IRQn for an absent one.
constexpr IRQn_Type tim_irq(uint8_t n) {
    switch (n) {
#if defined(TIM1_BASE)
        case 1: return TIM1_UP_IRQn;
#endif
#if defined(TIM2_BASE)
        case 2: return TIM2_IRQn;
#endif
#if defined(TIM3_BASE)
        case 3: return TIM3_IRQn;
#endif
#if defined(TIM4_BASE)
        case 4: return TIM4_IRQn;
#endif
#if defined(TIM5_BASE)
        case 5: return TIM5_IRQn;
#endif
#if defined(TIM6_BASE)
        case 6: return TIM6_IRQn;
#endif
#if defined(TIM7_BASE)
        case 7: return TIM7_IRQn;
#endif
#if defined(TIM8_BASE)
        case 8: return TIM8_UP_IRQn;
#endif
#if defined(TIM12_BASE)
        case 12: return TIM12_IRQn;
#endif
#if defined(TIM13_BASE)
        case 13: return TIM13_IRQn;
#endif
#if defined(TIM14_BASE)
        case 14: return TIM14_IRQn;
#endif
#if defined(TIM15_BASE)
        case 15: return TIM15_IRQn;
#endif
#if defined(TIM16_BASE)
        case 16: return TIM16_IRQn;
#endif
#if defined(TIM17_BASE)
        case 17: return TIM17_IRQn;
#endif
        default: return NonMaskableInt_IRQn;
    }
}

/// The four vectors of TIM1 and TIM8; every other timer answers its one
/// vector for all four.
enum class TimVector : uint8_t { brk, up, trg_com, cc };

constexpr IRQn_Type tim_vector_irq(uint8_t n, TimVector v) {
#if defined(TIM1_BASE)
    if (n == 1u) {
        return v == TimVector::brk ? TIM1_BRK_IRQn : v == TimVector::up ? TIM1_UP_IRQn
             : v == TimVector::trg_com ? TIM1_TRG_COM_IRQn : TIM1_CC_IRQn;
    }
#endif
#if defined(TIM8_BASE)
    if (n == 8u) {
        return v == TimVector::brk ? TIM8_BRK_IRQn : v == TimVector::up ? TIM8_UP_IRQn
             : v == TimVector::trg_com ? TIM8_TRG_COM_IRQn : TIM8_CC_IRQn;
    }
#endif
    (void)v;
    return tim_irq(n);
}

/// The instance's kind, by chapter: 43 advanced (TIM1, TIM8), 44 general
/// four-channel (TIM2..TIM5), 45 basic (TIM6, TIM7), 46 general one- and
/// two-channel (TIM12, TIM13, TIM14), 47 general with a break unit
/// (TIM15, TIM16, TIM17).
constexpr bool tim_is_advanced(uint8_t n) { return n == 1u || n == 8u; }
constexpr bool tim_is_general4(uint8_t n) { return n >= 2u && n <= 5u; }

/// 44.3 table 473: TIM2 and TIM5 count 32 bits, every other timer 16.
constexpr uint8_t tim_counter_bits(uint8_t n) { return (n == 2u || n == 5u) ? 32u : 16u; }
constexpr uint32_t tim_max_period(uint8_t n) {
    return tim_counter_bits(n) == 32u ? 0xFFFFFFFFu : 0xFFFFu;
}

/// Compare channels (43.2, 44.2, 45.2, 46.2/46.3, 47.2/47.3): six on the
/// advanced timers - channels 5 and 6 internal and output only -, four on
/// TIM2..5, two on TIM12 and TIM15, one on TIM13/14/16/17, none on the
/// basic timers.
constexpr uint8_t tim_channels(uint8_t n) {
    if (tim_is_advanced(n)) return 6u;
    if (tim_is_general4(n)) return 4u;
    if (n == 12u || n == 15u) return 2u;
    if (n == 13u || n == 14u || n == 16u || n == 17u) return 1u;
    return 0u;
}
/// The channels that can capture: every channel but the advanced timers'
/// 5 and 6.
constexpr uint8_t tim_capture_channels(uint8_t n) {
    return tim_is_advanced(n) ? uint8_t{4u} : tim_channels(n);
}
/// Complementary outputs: CH1N..CH4N on the advanced timers (TIMx_CCER's
/// CC4NE, 43.6.11), CH1N on TIM15/16/17.
constexpr uint8_t tim_complementary_channels(uint8_t n) {
    if (tim_is_advanced(n)) return 4u;
    if (n == 15u || n == 16u || n == 17u) return 1u;
    return 0u;
}
/// The slave controller (SMCR): every timer but the basic ones and the
/// one-channel TIM13/14/16/17.
constexpr bool tim_has_slave_mode(uint8_t n) {
    return tim_is_advanced(n) || tim_is_general4(n) || n == 12u || n == 15u;
}
/// TRGO (CR2.MMS): the slave-capable timers and the basic ones; the
/// one-channel timers reach the others' ITR inputs with their OC1 alone.
constexpr bool tim_has_master_mode(uint8_t n) {
    return tim_has_slave_mode(n) || n == 6u || n == 7u;
}
/// TRGO2 (CR2.MMS2): the advanced timers.
constexpr bool tim_has_trgo2(uint8_t n) { return tim_is_advanced(n); }
/// The break and dead-time unit (BDTR): the advanced timers (two break
/// inputs) and TIM15/16/17 (one).
constexpr bool tim_has_break(uint8_t n) { return tim_complementary_channels(n) != 0u; }
constexpr bool tim_has_break2(uint8_t n) { return tim_is_advanced(n); }
/// The asymmetric dead time (TIMx_DTR2): every timer with a dead-time
/// generator (43.6.24, 47.7.17, 47.8.15).
constexpr bool tim_has_dtr2(uint8_t n) { return tim_has_break(n); }
/// RCR's width: 16 bits on the advanced timers (43.6.15), 8 on TIM15/16/17.
constexpr uint8_t tim_repetition_bits(uint8_t n) {
    return tim_is_advanced(n) ? uint8_t{16u} : tim_has_break(n) ? uint8_t{8u} : uint8_t{0u};
}
/// Up/down and centre-aligned counting: the advanced timers and TIM2..5.
constexpr bool tim_has_direction(uint8_t n) { return tim_is_advanced(n) || tim_is_general4(n); }
/// The encoder interface with its index (SMS 0001..0011 and 1010..1111,
/// TIMx_ECR) and the pulse-on-compare generator: the same timers.
constexpr bool tim_has_encoder(uint8_t n) { return tim_has_direction(n); }
/// The external trigger input (ETR, AF1.ETRSEL): the same timers.
constexpr bool tim_has_external_trigger(uint8_t n) { return tim_has_direction(n); }
/// TISEL: every timer with a channel.
constexpr bool tim_has_tisel(uint8_t n) { return tim_channels(n) != 0u; }
/// DMA requests: every timer but TIM12/13/14, whose chapter lists
/// interrupts only (46.2, 46.3); the burst engine (DCR/DMAR) on those and
/// not on the basic timers, whose register map has no DCR (45.4).
constexpr bool tim_has_dma(uint8_t n) { return !(n == 12u || n == 13u || n == 14u); }
constexpr bool tim_has_dma_burst(uint8_t n) { return tim_has_dma(n) && n != 6u && n != 7u; }

/// The timer behind ITRk of slave `n` (tables 456, 480, 502, 514): one
/// list for every slave-capable timer - TIM1, 2, 3, 4, 5, 8, 12, 13, 14,
/// 15, 16, 17 on ITR0..ITR11 - with the slave's own entry reserved, and
/// ITR12 the USB start of frame on TIM2 and TIM5 alone. 0 where there is
/// no link (or the source timer is absent on this part); 0xFE for the USB
/// SOF.
inline constexpr uint8_t tim_usb_sof_source = 0xFEu;
constexpr uint8_t tim_internal_trigger(uint8_t n, uint8_t itr) {
    constexpr uint8_t sources[12] = {1u, 2u, 3u, 4u, 5u, 8u, 12u, 13u, 14u, 15u, 16u, 17u};
    if (!tim_has_slave_mode(n)) {
        return 0u;
    }
    if (itr < 12u) {
        const uint8_t s = sources[itr];
        return (s == n || !tim_present(s)) ? uint8_t{0u} : s;
    }
    if (itr == 12u && (n == 2u || n == 5u)) {
#if defined(STM32H562xx) || defined(STM32H563xx) || defined(STM32H573xx)
        return tim_usb_sof_source;   // table 480's footnote: the H562/H563/H573 only
#endif
    }
    return 0u;
}

/// Whether a channel may listen to ocref_clr (CCMRx.OCyCE) in the combined
/// PWM mode 1 and the asymmetric PWM modes 1 and 2. ES0621 2.9.2, the
/// STM32H523's errata sheet: there "using ocref_clr can cause the
/// tim_ocxrefc output to be unexpectedly re-enabled or disabled", with no
/// workaround, so the combination is refused on that class. ES0565 (the
/// STM32H562 and H563) has no such item.
#if defined(STM32H523xx) || defined(STM32H533xx)
inline constexpr bool tim_ocref_clr_in_combined_modes = false;
#else
inline constexpr bool tim_ocref_clr_in_combined_modes = true;
#endif

/// The comparator and PLAY sources of the break inputs (tables 458, 459,
/// 515: tim_brk_cmp1..3, tim_brk2_cmp1..3): present on the H543/H553
/// only, so every AF1/AF2 comparator enable is refused elsewhere.
#if defined(STM32H543xx) || defined(STM32H553xx)
inline constexpr uint8_t tim_break_comparator_inputs = 3u;
#else
inline constexpr uint8_t tim_break_comparator_inputs = 0u;
#endif

// ---- LPTIM (RM0481 ch. 48) ----------------------------------------------------------------
//
// Presence is the header's (LPTIMn_BASE: LPTIM1 and LPTIM2 everywhere,
// LPTIM3..6 on the H56x/H57x and the H5Ex/H5Fx); what an instance is -
// table 527: LPTIM4 has no channel, no capture and no encoder - is the
// manual's, refused on the classes whose manual was not read as the
// timers are.

inline constexpr bool lptim_known = rm0481_class;

constexpr bool lptim_present(uint8_t n) {
    switch (n) {
#if defined(LPTIM1_BASE)
        case 1: return true;
#endif
#if defined(LPTIM2_BASE)
        case 2: return true;
#endif
#if defined(LPTIM3_BASE)
        case 3: return true;
#endif
#if defined(LPTIM4_BASE)
        case 4: return true;
#endif
#if defined(LPTIM5_BASE)
        case 5: return true;
#endif
#if defined(LPTIM6_BASE)
        case 6: return true;
#endif
        default: return false;
    }
}
constexpr uintptr_t lptim_base(uint8_t n) {
    switch (n) {
#if defined(LPTIM1_BASE)
        case 1: return LPTIM1_BASE;
#endif
#if defined(LPTIM2_BASE)
        case 2: return LPTIM2_BASE;
#endif
#if defined(LPTIM3_BASE)
        case 3: return LPTIM3_BASE;
#endif
#if defined(LPTIM4_BASE)
        case 4: return LPTIM4_BASE;
#endif
#if defined(LPTIM5_BASE)
        case 5: return LPTIM5_BASE;
#endif
#if defined(LPTIM6_BASE)
        case 6: return LPTIM6_BASE;
#endif
        default: return 0u;
    }
}
constexpr IRQn_Type lptim_irq(uint8_t n) {
    switch (n) {
#if defined(LPTIM1_BASE)
        case 1: return LPTIM1_IRQn;
#endif
#if defined(LPTIM2_BASE)
        case 2: return LPTIM2_IRQn;
#endif
#if defined(LPTIM3_BASE)
        case 3: return LPTIM3_IRQn;
#endif
#if defined(LPTIM4_BASE)
        case 4: return LPTIM4_IRQn;
#endif
#if defined(LPTIM5_BASE)
        case 5: return LPTIM5_IRQn;
#endif
#if defined(LPTIM6_BASE)
        case 6: return LPTIM6_IRQn;
#endif
        default: return NonMaskableInt_IRQn;
    }
}
/// LPTIM2 on APB1's high register, the others on APB3 (11.8.30, 11.8.32);
/// the reset bit is the enable bit's twin in the matching RSTR.
constexpr UsartBusClock lptim_bus_clock(uint8_t n) {
    switch (n) {
#if defined(LPTIM1_BASE)
        case 1: return {UsartBus::apb3, RCC_APB3ENR_LPTIM1EN};
#endif
#if defined(LPTIM2_BASE)
        case 2: return {UsartBus::apb1h, RCC_APB1HENR_LPTIM2EN};
#endif
#if defined(LPTIM3_BASE)
        case 3: return {UsartBus::apb3, RCC_APB3ENR_LPTIM3EN};
#endif
#if defined(LPTIM4_BASE)
        case 4: return {UsartBus::apb3, RCC_APB3ENR_LPTIM4EN};
#endif
#if defined(LPTIM5_BASE)
        case 5: return {UsartBus::apb3, RCC_APB3ENR_LPTIM5EN};
#endif
#if defined(LPTIM6_BASE)
        case 6: return {UsartBus::apb3, RCC_APB3ENR_LPTIM6EN};
#endif
        default: return {};
    }
}
/// LPTIMnSEL's position in RCC_CCIPR2 (11.8.41), three bits wide.
constexpr uint8_t lptim_clock_select_pos(uint8_t n) {
    switch (n) {
#if defined(LPTIM1_BASE)
        case 1: return RCC_CCIPR2_LPTIM1SEL_Pos;
#endif
#if defined(LPTIM2_BASE)
        case 2: return RCC_CCIPR2_LPTIM2SEL_Pos;
#endif
#if defined(LPTIM3_BASE)
        case 3: return RCC_CCIPR2_LPTIM3SEL_Pos;
#endif
#if defined(LPTIM4_BASE)
        case 4: return RCC_CCIPR2_LPTIM4SEL_Pos;
#endif
#if defined(LPTIM5_BASE)
        case 5: return RCC_CCIPR2_LPTIM5SEL_Pos;
#endif
#if defined(LPTIM6_BASE)
        case 6: return RCC_CCIPR2_LPTIM6SEL_Pos;
#endif
        default: return 0u;
    }
}
/// Table 527: two channels (capture and PWM) and the encoder on every
/// instance but LPTIM4, which has neither (one compare, one output).
constexpr uint8_t lptim_channels(uint8_t n) { return n == 4u ? uint8_t{0u} : uint8_t{2u}; }
constexpr bool lptim_has_encoder(uint8_t n) { return n != 4u; }
/// The EXTI line of each instance's wake (table 157: 38, 39, then 54..57
/// for LPTIM3..6), a direct line.
constexpr uint8_t lptim_exti_line(uint8_t n) {
    return n == 1u ? uint8_t{38u} : n == 2u ? uint8_t{39u}
         : (n >= 3u && n <= 6u) ? static_cast<uint8_t>(51u + n) : uint8_t{0xFFu};
}

// ---- CRC (RM0481 19) and RNG (RM0481 36, 37) ------------------------------------------

/// Whether the CRC's CR carries RTYPE_IN/RTYPE_OUT and a two-bit REV_OUT
/// (19.3: "only present for STM32H543/553xx devices"; the device header
/// says so by defining the bits - the H5Ex/H5Fx headers define them too).
#if defined(CRC_CR_RTYPE_IN)
inline constexpr bool crc_has_reverse_type = true;
#else
inline constexpr bool crc_has_reverse_type = false;
#endif

/// Which RNG chapter describes this part's generator: 36 for the
/// H523/533, H562/563 and H573 (36's own first line), 37 for the H543/553,
/// whose header carries 37's health-test status registers (RNG_HTSR0).
/// Zero where the manual was not read (the H503, the H5Ex/H5Fx): the RNG
/// is refused there (stm32h5/rng.hpp).
#if defined(RNG_HTSR0_RPERRX)
inline constexpr uint8_t rng_chapter = rm0481_class ? 37u : 0u;
#else
inline constexpr uint8_t rng_chapter = rm0481_class ? 36u : 0u;
#endif

/// The vendor's NIST configuration for this class as the device header
/// carries it (RNG_CR_NIST_VALUE, RNG_HTCR_NIST_VALUE and, where the class
/// has one, RNG_NSCR_NIST_VALUE; the noise-source register's reset value
/// 0x0003FFFF otherwise, 36.7.4) - the values RM0481 table 360 sends the
/// reader to AN4230 for.
#if defined(RNG_CR_NIST_VALUE)
inline constexpr uint32_t rng_nist_cr = RNG_CR_NIST_VALUE;
#else
inline constexpr uint32_t rng_nist_cr = 0u;
#endif
#if defined(RNG_HTCR_NIST_VALUE)
inline constexpr uint32_t rng_nist_htcr = RNG_HTCR_NIST_VALUE;
#else
inline constexpr uint32_t rng_nist_htcr = 0u;
#endif
#if defined(RNG_NSCR_NIST_VALUE)
inline constexpr uint32_t rng_nist_nscr = RNG_NSCR_NIST_VALUE;
#else
inline constexpr uint32_t rng_nist_nscr = 0x0003FFFFu;
#endif

// ---- RTC, TAMP and the backup SRAM (RM0481 51, 52, 6.3.1) -------------------------------

/// How many backup registers TAMP has: read off the header's own
/// TAMP_TypeDef, from BKP0R to the end of the struct (52.7.19: 32 on every
/// STM32H5 header).
constexpr uint8_t tamp_backup_registers() {
    return static_cast<uint8_t>((sizeof(TAMP_TypeDef) - __builtin_offsetof(TAMP_TypeDef, BKP0R)) /
                                sizeof(uint32_t));
}

/// The backup SRAM's size in bytes (BKPSRAM_SIZE: 4 Kbytes on the
/// H562/H563/H573 and H5Ex/H5Fx headers, 2 Kbytes on the H503, H523/H533 and
/// H543/H553 ones); zero where the header declares none.
#if defined(BKPSRAM_SIZE)
inline constexpr uint32_t bkpsram_bytes = BKPSRAM_SIZE;
#else
inline constexpr uint32_t bkpsram_bytes = 0u;
#endif

/// The internal tampers the header declares, as TAMP_CR1's ITAMPyE mask
/// (bit 15 + y): ITAMP1..9, 11, 12, 13 and 15 on every STM32H5 header
/// (52.7.1; table 569 names their sources).
constexpr uint32_t tamp_internal_tampers() {
    uint32_t m = 0u;
#if defined(TAMP_CR1_ITAMP1E)
    m |= TAMP_CR1_ITAMP1E;
#endif
#if defined(TAMP_CR1_ITAMP2E)
    m |= TAMP_CR1_ITAMP2E;
#endif
#if defined(TAMP_CR1_ITAMP3E)
    m |= TAMP_CR1_ITAMP3E;
#endif
#if defined(TAMP_CR1_ITAMP4E)
    m |= TAMP_CR1_ITAMP4E;
#endif
#if defined(TAMP_CR1_ITAMP5E)
    m |= TAMP_CR1_ITAMP5E;
#endif
#if defined(TAMP_CR1_ITAMP6E)
    m |= TAMP_CR1_ITAMP6E;
#endif
#if defined(TAMP_CR1_ITAMP7E)
    m |= TAMP_CR1_ITAMP7E;
#endif
#if defined(TAMP_CR1_ITAMP8E)
    m |= TAMP_CR1_ITAMP8E;
#endif
#if defined(TAMP_CR1_ITAMP9E)
    m |= TAMP_CR1_ITAMP9E;
#endif
#if defined(TAMP_CR1_ITAMP10E)
    m |= TAMP_CR1_ITAMP10E;
#endif
#if defined(TAMP_CR1_ITAMP11E)
    m |= TAMP_CR1_ITAMP11E;
#endif
#if defined(TAMP_CR1_ITAMP12E)
    m |= TAMP_CR1_ITAMP12E;
#endif
#if defined(TAMP_CR1_ITAMP13E)
    m |= TAMP_CR1_ITAMP13E;
#endif
#if defined(TAMP_CR1_ITAMP14E)
    m |= TAMP_CR1_ITAMP14E;
#endif
#if defined(TAMP_CR1_ITAMP15E)
    m |= TAMP_CR1_ITAMP15E;
#endif
#if defined(TAMP_CR1_ITAMP16E)
    m |= TAMP_CR1_ITAMP16E;
#endif
    return m;
}

/// Whether a calendar read through the shadow registers (BYPSHAD = 0) is
/// sound. ES0621 2.12.2 (the STM32H523/H533, revision A, no fix) and
/// ES0683 2.10.2 (the STM32H543/H553): with BYPSHAD clear, RTC_SSR, RTC_TR
/// and RTC_DR "may seldom produce incorrect values", one RTCCLK cycle long;
/// the workaround is BYPSHAD = 1 and the registers read twice and compared.
/// ES0565 has no such item. Where false, stm32h5/rtc.hpp sets BYPSHAD in
/// init() and refuses to clear it.
#if defined(STM32H523xx) || defined(STM32H533xx) || defined(STM32H543xx) || defined(STM32H553xx)
inline constexpr bool rtc_shadow_read_sound = false;
#else
inline constexpr bool rtc_shadow_read_sound = true;
#endif

/// RTC_OR.OUT2_RMP, the bit that puts RTC_OUT2 on PB2 rather than PI8
/// (51.6.24); zero where the header declares none (the H503's, whose RTC_OR
/// has no field).
#if defined(RTC_OR_OUT2_RMP)
inline constexpr uint32_t rtc_out2_remap_bit = RTC_OR_OUT2_RMP;
#else
inline constexpr uint32_t rtc_out2_remap_bit = 0u;
#endif

// ---- PWR: the low-power modes and the wake-up pins (RM0481 ch. 10) ----------------------

/// The wake-up pins the header declares: PWR_WUCR's WUPENx run to 8 on
/// every class but the H503's 5 (its header stops at WUPEN5).
#if defined(PWR_WUCR_WUPEN8)
inline constexpr uint8_t pwr_wakeup_pin_count = 8;
#elif defined(PWR_WUCR_WUPEN5)
inline constexpr uint8_t pwr_wakeup_pin_count = 5;
#else
inline constexpr uint8_t pwr_wakeup_pin_count = 0;
#endif

/// A wake-up pin's pad. `letter` 0 where the pad is not known: the mapping
/// of WKUPn to pads is a data sheet's, and two were read. DS14258's pinout
/// tables (the STM32H562 and H563) give WKUP1 PA0, WKUP2 PA2, WKUP3 PI8,
/// WKUP4 PC13, WKUP5 PB7, WKUP6 PC1, WKUP7 PD2, WKUP8 PD3, the eight pads
/// RM0481 table 108's footnote 7 names; DS14540's (the STM32H523) give the
/// same pads but WKUP3's, which it lists on no pad - PI8, on a port the
/// class has not got - so WKUP3 is never present there.
struct PwrWakeupPad {
    char letter = 0;
    uint8_t pin = 0;
};

constexpr PwrWakeupPad pwr_wakeup_pad(uint8_t n) {
#if defined(STM32H562xx) || defined(STM32H563xx) || defined(STM32H523xx)
    switch (n) {
        case 1: return {'A', 0};
        case 2: return {'A', 2};
        case 3: return {'I', 8};
        case 4: return {'C', 13};
        case 5: return {'B', 7};
        case 6: return {'C', 1};
        case 7: return {'D', 2};
        case 8: return {'D', 3};
        default: return {};
    }
#else
    (void)n;
    return {};
#endif
}

/// Whether wake-up pin n exists and, where its pad is known, is bonded in
/// the build's package (PI8, WKUP3, is on neither the LQFP64 nor the
/// LQFP100, and on no STM32H523; PD3, WKUP8, is not on the LQFP64; the
/// LQFP48 bonds WKUP1, 2, 4 and 5 alone, DS14540 table 2's four).
constexpr bool pwr_wakeup_pin_present(uint8_t n) {
    if (n < 1u || n > pwr_wakeup_pin_count) {
        return false;
    }
    const PwrWakeupPad p = pwr_wakeup_pad(n);
    if (p.letter == 0) {
        return true;
    }
    return gpio_port_present(p.letter) && pad_bonded(p.letter, p.pin);
}

/// PWR_PMCR's SRAM shut-off bits in Stop (10.11.1 to 10.11.3, table 110):
/// which blocks a class has is its header's, every bit 0 where the header
/// declares none. The ETHERNET SRAM's bit exists on the H562 too, which has
/// no Ethernet controller.
#if defined(PWR_PMCR_SRAM1SO)
inline constexpr uint32_t pwr_pmcr_sram1_off = PWR_PMCR_SRAM1SO;
#else
inline constexpr uint32_t pwr_pmcr_sram1_off = 0u;
#endif
/// The clock enables in Sleep of the SRAM blocks on AHB2 (RCC_AHB2LPENR,
/// RM0481 11.8.34), every block the device header declares.
constexpr uint32_t rcc_ahb2_sleep_sram_mask() {
    uint32_t m = RCC_AHB2LPENR_SRAM2LPEN;
#if defined(RCC_AHB2LPENR_SRAM3LPEN)
    m |= RCC_AHB2LPENR_SRAM3LPEN;
#endif
#if defined(RCC_AHB2LPENR_SRAM4LPEN)
    m |= RCC_AHB2LPENR_SRAM4LPEN;
#endif
#if defined(RCC_AHB2LPENR_SRAM5LPEN)
    m |= RCC_AHB2LPENR_SRAM5LPEN;
#endif
    return m;
}
inline constexpr uint32_t rcc_ahb2_sleep_sram = rcc_ahb2_sleep_sram_mask();
constexpr uint32_t pwr_pmcr_sram2_off_mask() {
    uint32_t m = 0u;
#if defined(PWR_PMCR_SRAM2SO)
    m |= PWR_PMCR_SRAM2SO;
#endif
#if defined(PWR_PMCR_SRAM2_48SO)
    m |= PWR_PMCR_SRAM2_48SO;
#endif
#if defined(PWR_PMCR_SRAM2_16SO)
    m |= PWR_PMCR_SRAM2_16SO;
#endif
#if defined(PWR_PMCR_SRAM2_16HSO)
    m |= PWR_PMCR_SRAM2_16HSO;
#endif
#if defined(PWR_PMCR_SRAM2_16LSO)
    m |= PWR_PMCR_SRAM2_16LSO;
#endif
#if defined(PWR_PMCR_SRAM2_48HSO)
    m |= PWR_PMCR_SRAM2_48HSO;
#endif
#if defined(PWR_PMCR_SRAM2_48LSO)
    m |= PWR_PMCR_SRAM2_48LSO;
#endif
    return m;
}
inline constexpr uint32_t pwr_pmcr_sram2_off = pwr_pmcr_sram2_off_mask();
#if defined(PWR_PMCR_SRAM3SO)
inline constexpr uint32_t pwr_pmcr_sram3_off = PWR_PMCR_SRAM3SO;
#else
inline constexpr uint32_t pwr_pmcr_sram3_off = 0u;
#endif
#if defined(PWR_PMCR_ETHERNETSO)
inline constexpr uint32_t pwr_pmcr_ethernet_off = PWR_PMCR_ETHERNETSO;
#else
inline constexpr uint32_t pwr_pmcr_ethernet_off = 0u;
#endif

/// The address window of SRAM2 and SRAM3 at the Non-secure alias the image
/// links at: what a shut-off is checked against (stm32h5/pwr.hpp). Size 0
/// where the header declares no such SRAM (the H503 has no SRAM3).
#if defined(SRAM2_BASE_NS) && defined(SRAM2_SIZE)
inline constexpr uint32_t sram2_base = SRAM2_BASE_NS;
inline constexpr uint32_t sram2_bytes = SRAM2_SIZE;
#else
inline constexpr uint32_t sram2_base = 0u;
inline constexpr uint32_t sram2_bytes = 0u;
#endif
#if defined(SRAM3_BASE_NS) && defined(SRAM3_SIZE)
inline constexpr uint32_t sram3_base = SRAM3_BASE_NS;
inline constexpr uint32_t sram3_bytes = SRAM3_SIZE;
#else
inline constexpr uint32_t sram3_base = 0u;
inline constexpr uint32_t sram3_bytes = 0u;
#endif

// ---- GPDMA (RM0481 ch. 16) --------------------------------------------------------------

/// Whether this stratum knows the part's GPDMA: its channel classes (table
/// 140) and its request map (table 142) are RM0481's, so every class that
/// manual covers. On the H503 (RM0492) and the H5Ex/H5Fx, whose manuals
/// were not read, the device header declares the same two controllers, but
/// which channel has which FIFO and which request has which number is not
/// read: stm32h5/dma.hpp refuses every channel there by name.
inline constexpr bool gpdma_known = rm0481_class;

/// Whether the header declares GPDMAn (1 or 2): every header of the twelve
/// declares both, eight channels each.
constexpr bool gpdma_present(uint8_t n) {
    switch (n) {
#if defined(GPDMA1_BASE)
        case 1: return true;
#endif
#if defined(GPDMA2_BASE)
        case 2: return true;
#endif
        default: return false;
    }
}

/// The controller's register block (GPDMA_SECCFGR .. GPDMA_SMISR) at the
/// alias the image links at; 0 for an absent controller.
constexpr uintptr_t gpdma_base(uint8_t n) {
    switch (n) {
#if defined(GPDMA1_BASE)
        case 1: return GPDMA1_BASE;
#endif
#if defined(GPDMA2_BASE)
        case 2: return GPDMA2_BASE;
#endif
        default: return 0u;
    }
}

/// Channel x's register block: 0x50 + 0x80 * x from its controller's base
/// (16.8.20), the offset the header's GPDMAn_Channelx_BASE spells.
constexpr uintptr_t gpdma_channel_base(uint8_t n, uint8_t ch) {
    return gpdma_base(n) == 0u || ch > 7u ? 0u : gpdma_base(n) + 0x50u + 0x80u * ch;
}

/// The controller's gate and reset bit in RCC_AHB1ENR / RCC_AHB1RSTR
/// (11.8.19, 11.8.26).
constexpr uint32_t gpdma_clock_mask(uint8_t n) {
    switch (n) {
#if defined(RCC_AHB1ENR_GPDMA1EN)
        case 1: return RCC_AHB1ENR_GPDMA1EN;
#endif
#if defined(RCC_AHB1ENR_GPDMA2EN)
        case 2: return RCC_AHB1ENR_GPDMA2EN;
#endif
        default: return 0u;
    }
}

/// Channel x's own vector: one line a channel, sixteen in all (16.7).
constexpr IRQn_Type gpdma_irq(uint8_t n, uint8_t ch) {
    constexpr IRQn_Type one[8] = {GPDMA1_Channel0_IRQn, GPDMA1_Channel1_IRQn, GPDMA1_Channel2_IRQn,
                                  GPDMA1_Channel3_IRQn, GPDMA1_Channel4_IRQn, GPDMA1_Channel5_IRQn,
                                  GPDMA1_Channel6_IRQn, GPDMA1_Channel7_IRQn};
    constexpr IRQn_Type two[8] = {GPDMA2_Channel0_IRQn, GPDMA2_Channel1_IRQn, GPDMA2_Channel2_IRQn,
                                  GPDMA2_Channel3_IRQn, GPDMA2_Channel4_IRQn, GPDMA2_Channel5_IRQn,
                                  GPDMA2_Channel6_IRQn, GPDMA2_Channel7_IRQn};
    return n == 1u ? one[ch & 7u] : two[ch & 7u];
}

/// Table 140: channel x's FIFO in bytes - 8 on channels 0 to 3, 32 on 4 to
/// 7, on both controllers (16.3.1: "the same channel-based
/// implementation"). A burst larger than half of it is cut by the
/// hardware into smaller ones (16.4.10).
constexpr uint8_t gpdma_fifo_bytes(uint8_t ch) { return ch < 4u ? 8u : 32u; }

/// Table 140: whether channel x has 2D addressing (CxTR3, CxBR2, the
/// repeated block): channels 6 and 7.
constexpr bool gpdma_two_d(uint8_t ch) { return ch >= 6u; }

/// Table 144: whether channel x takes the peripheral's early termination
/// (CxTR2.PFREQ): channels 0 and 7.
constexpr bool gpdma_early_termination(uint8_t ch) { return ch == 0u || ch == 7u; }

/// Table 142's serial rows, GPDMA_CxTR2.REQSEL: USART/UARTn's receive at
/// 19 + 2n and its transmit at 20 + 2n for n = 1..12 (21 and 22 for
/// USART1, 43 and 44 for UART12), LPUART1's at 45 and 46. 0xFF for an
/// instance the part has not got, or a part whose manual was not read.
constexpr uint8_t gpdma_usart_rx_request(uint8_t n) {
    return gpdma_known && usart_present(n) ? static_cast<uint8_t>(19u + 2u * n) : 0xFFu;
}
constexpr uint8_t gpdma_usart_tx_request(uint8_t n) {
    return gpdma_known && usart_present(n) ? static_cast<uint8_t>(20u + 2u * n) : 0xFFu;
}
constexpr uint8_t gpdma_lpuart_rx_request(uint8_t n) {
    return gpdma_known && lpuart_present(n) ? 45u : 0xFFu;
}
constexpr uint8_t gpdma_lpuart_tx_request(uint8_t n) {
    return gpdma_known && lpuart_present(n) ? 46u : 0xFFu;
}

// ---- the ADCs, the DAC and VREFBUF (RM0481 ch. 28, 30, 31) -------------------------------

/// Whether this stratum knows the part's analog chapters: RM0481's ADC
/// (table 279's implementation, table 282's interconnection), DAC and
/// VREFBUF, on every class that manual covers. The H503 (RM0492) and the
/// H5Ex/H5Fx declare an ADC1 and a DAC1 too, in a manual this stratum has
/// not read: stm32h5/adc.hpp and stm32h5/dac.hpp refuse them by name.
inline constexpr bool analog_known = rm0481_class;

/// Whether the header declares ADCn (1, 2 or 3): ADC1 and ADC2 on every
/// RM0481 class, ADC3 on the H543/553 alone (table 279).
constexpr bool adc_present(uint8_t n) {
    switch (n) {
#if defined(ADC1_BASE)
        case 1: return true;
#endif
#if defined(ADC2_BASE)
        case 2: return true;
#endif
#if defined(ADC3_BASE)
        case 3: return true;
#endif
        default: return false;
    }
}

/// ADCn's register block at the alias the image links at; 0 when absent.
constexpr uintptr_t adc_base(uint8_t n) {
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
        default: return 0u;
    }
}

/// The common block ADCn shares (28.7): ADC1 and ADC2 one, ADC3 its own
/// (table 279: ADC3 "is controlled independently").
constexpr uintptr_t adc_common_base(uint8_t n) {
    switch (n) {
#if defined(ADC12_COMMON_BASE)
        case 1:
        case 2: return ADC12_COMMON_BASE;
#endif
#if defined(ADC3_COMMON_BASE)
        case 3: return ADC3_COMMON_BASE;
#endif
        default: return 0u;
    }
}

/// ADCn's gate and reset bit in RCC_AHB2ENR / RCC_AHB2RSTR (11.8.20,
/// 11.8.27): ADCEN and ADCRST cover ADC1 and ADC2 together ("ADC1 and 2
/// peripherals clock enable"), ADC3EN and ADC3RST the H543/553's third.
constexpr uint32_t adc_clock_mask(uint8_t n) {
    switch (n) {
#if defined(RCC_AHB2ENR_ADCEN)
        case 1:
        case 2: return RCC_AHB2ENR_ADCEN;
#endif
#if defined(RCC_AHB2ENR_ADC3EN)
        case 3: return RCC_AHB2ENR_ADC3EN;
#endif
        default: return 0u;
    }
}
constexpr uint32_t adc_reset_mask(uint8_t n) {
    switch (n) {
#if defined(RCC_AHB2RSTR_ADCRST)
        case 1:
        case 2: return RCC_AHB2RSTR_ADCRST;
#endif
#if defined(RCC_AHB2RSTR_ADC3RST)
        case 3: return RCC_AHB2RSTR_ADC3RST;
#endif
        default: return 0u;
    }
}

/// ADCn's vector: one a converter (ADC1_IRQn, ADC2_IRQn, ADC3_IRQn).
constexpr IRQn_Type adc_irq(uint8_t n) {
    switch (n) {
#if defined(ADC2_BASE)
        case 2: return ADC2_IRQn;
#endif
#if defined(ADC3_BASE)
        case 3: return ADC3_IRQn;
#endif
        default: return ADC1_IRQn;
    }
}

/// Table 142: ADCn's request, GPDMA_CxTR2.REQSEL - adc1_dma 0, adc2_dma 1,
/// adc3_dma 142. 0xFF where the converter is absent or the manual unread.
constexpr uint8_t gpdma_adc_request(uint8_t n) {
    if (!gpdma_known || !adc_present(n)) {
        return 0xFFu;
    }
    return n == 1u ? 0u : (n == 2u ? 1u : 142u);
}

/// Whether ADCn may run in a dual mode with its partner: ADC1 (master)
/// and ADC2 (slave), never ADC3 (table 279).
constexpr bool adc_in_pair(uint8_t n) { return (n == 1u || n == 2u) && adc_present(2); }

/// Whether the triggers PLAY drives exist on this part: the regular
/// trigger 20 (play_out7) and the injected trigger 20 (play_out9) of the
/// ADC, and the DAC's 14 and 15 (play_out11, play_out12). Table 282's note
/// gives them to the STM32H543/553, table 306's note to the STM32H533/543;
/// the header declares PLAY1 on the H543/553 alone, and that declaration
/// decides.
#if defined(PLAY1_BASE)
inline constexpr bool play_triggers = true;
#else
inline constexpr bool play_triggers = false;
#endif

/// Whether this stratum has read the pad map of the converters' inputs:
/// the pinout table's "additional functions" column of DS14258 (the
/// STM32H562 and H563) or DS14540 (table 13, the STM32H523), which give
/// the same map. Elsewhere a program states the channel itself.
inline constexpr bool adc_pad_map_read = pinout_sheet != PinoutSheet::none;

/// One pad of DS14258's map: the channel its positive input is (INPx),
/// which converters reach it (bit 0 ADC1, bit 1 ADC2), and the channel
/// whose negative input it is (INNx), 0xFF for none.
struct AdcPad {
    char port;
    uint8_t pin;
    uint8_t channel;
    uint8_t converters;
    uint8_t negative_of;
};

/// DS14258's pinout, the pads with an ADC function - the same on the
/// LQFP64 and the LQFP100, a pad either bonded or not (pad_bonded()), and
/// DS14540 table 13's to the last cell (on the LQFP48, PA0..PA7, PB0 and
/// PB1: the ten channels of its table 2):
/// channels 0..5 are the fast ones (VIN[0:5], table 95), the rest slow;
/// channel 2 and 6 are on port F, a different pad for each converter, and
/// on neither of the two packages read. PA4 and PA5 are also DAC1_OUT1
/// and DAC1_OUT2.
inline constexpr AdcPad adc_pads[] = {
    {'A', 0, 0, 3, 1},   {'A', 1, 1, 3, 0xFF},  {'A', 2, 14, 3, 0xFF}, {'A', 3, 15, 3, 0xFF},
    {'A', 4, 18, 3, 0xFF}, {'A', 5, 19, 3, 18},  {'A', 6, 3, 3, 0xFF},  {'A', 7, 7, 3, 3},
    {'B', 0, 9, 3, 5},   {'B', 1, 5, 3, 0xFF},  {'C', 0, 10, 3, 0xFF}, {'C', 1, 11, 3, 10},
    {'C', 2, 12, 3, 11}, {'C', 3, 13, 3, 12},   {'C', 4, 4, 3, 0xFF},  {'C', 5, 8, 3, 4},
    {'F', 11, 2, 1, 0xFF}, {'F', 12, 6, 1, 2},  {'F', 13, 2, 2, 0xFF}, {'F', 14, 6, 2, 2},
};

/// The entry for pad P<port><pin> on converter n, or null: a pad with no
/// ADC function, a converter that does not reach it, or a part whose map
/// was not read.
constexpr const AdcPad* adc_pad(uint8_t n, char port, uint8_t pin) {
    if (!adc_pad_map_read || n < 1u || n > 2u) {
        return nullptr;
    }
    for (const AdcPad& p : adc_pads) {
        if (p.port == port && p.pin == pin && (p.converters & (1u << (n - 1u))) != 0u) {
            return &p;
        }
    }
    return nullptr;
}

/// The channel pad P<port><pin> is on converter n (its INPx), 0xFF for none.
constexpr uint8_t adc_pad_channel(uint8_t n, char port, uint8_t pin) {
    const AdcPad* p = adc_pad(n, port, pin);
    return p == nullptr ? 0xFFu : p->channel;
}

/// The channel whose NEGATIVE input pad P<port><pin> is on converter n (its
/// INNx), 0xFF for none. Its own channel (INPx) is then unusable while
/// that channel is differential (28.4.7's caution).
constexpr uint8_t adc_pad_negative_of(uint8_t n, char port, uint8_t pin) {
    const AdcPad* p = adc_pad(n, port, pin);
    return p == nullptr ? 0xFFu : p->negative_of;
}

/// The channels converter `seer` must not convert while converter
/// `owner`'s DIFSEL is `dif` (28.4.7's caution), one bit a channel: each
/// channel whose pad is the INNx of a channel `dif` names, where the map
/// lists both converters on that pad - PA5, INN18 and INP19 on both, so
/// ADC1's channel 18 differential takes channel 19 from ADC1 and ADC2
/// alike, while PF12, INN2 on ADC1 alone, takes nothing from ADC2. 0 where
/// the map was not read; the pad table is walked only when `dif` is not 0.
constexpr uint32_t adc_shadowed_channels(uint8_t owner, uint8_t seer, uint32_t dif) {
    if (!adc_pad_map_read || dif == 0u || owner < 1u || owner > 2u || seer < 1u || seer > 2u) {
        return 0u;
    }
    const uint8_t both = static_cast<uint8_t>((1u << (owner - 1u)) | (1u << (seer - 1u)));
    uint32_t m = 0;
    for (const AdcPad& p : adc_pads) {
        if (p.negative_of != 0xFFu && (dif & (1u << p.negative_of)) != 0u && (p.converters & both) == both) {
            m |= 1u << p.channel;
        }
    }
    return m;
}

/// Whether channel `ch` may be differential: DIFSEL bit 0 is read-only
/// (28.6.21), so channel 0 never is; the internal channels never are
/// (28.4.7); and a channel with no INNx has no negative input. On a part
/// whose map was not read every channel 1..15, 18 and 19 is allowed.
constexpr bool adc_channel_differential(uint8_t n, uint8_t ch) {
    if (ch == 0u || ch == 16u || ch == 17u || ch > 19u) {
        return false;
    }
    if (!adc_pad_map_read || n > 2u) {
        return true;
    }
    for (const AdcPad& p : adc_pads) {
        if (p.negative_of == ch && (p.converters & (1u << (n - 1u))) != 0u) {
            return true;
        }
    }
    return false;
}

/// The internal sources and the channel each is on converter n (table
/// 282), 0xFF where that converter does not see it: VSENSE and VREFINT on
/// ADC1's 16 and 17; VBAT/4 and VDDCORE on ADC2's 16 and 17; on ADC3
/// (the H543/553) VBAT/4 14, VDDCORE 15, VSENSE 16, VREFINT 17 and the
/// DAC's two outputs on 18 and 19.
enum class AdcInput : uint8_t { temperature, vrefint, vbat, vddcore, dac1_out1, dac1_out2 };

constexpr uint8_t adc_input_channel(uint8_t n, AdcInput s) {
    if (!adc_present(n)) {
        return 0xFFu;
    }
    switch (n) {
        case 1:
            return s == AdcInput::temperature ? 16u : (s == AdcInput::vrefint ? 17u : 0xFFu);
        case 2:
            return s == AdcInput::vbat ? 16u : (s == AdcInput::vddcore ? 17u : 0xFFu);
        case 3:
            switch (s) {
                case AdcInput::vbat: return 14u;
                case AdcInput::vddcore: return 15u;
                case AdcInput::temperature: return 16u;
                case AdcInput::vrefint: return 17u;
                case AdcInput::dac1_out1: return 18u;
                case AdcInput::dac1_out2: return 19u;
                default: return 0xFFu;
            }
        default: return 0xFFu;
    }
}

/// Whether the header declares DAC1 (every class) and VREFBUF (every class
/// but the H503).
constexpr bool dac_present() {
#if defined(DAC1_BASE)
    return true;
#else
    return false;
#endif
}
constexpr bool vrefbuf_present() {
#if defined(VREFBUF_BASE)
    return true;
#else
    return false;
#endif
}

/// DAC1's register block, 0 where the header declares none: what
/// stm32h5/adc.hpp reads to learn whether a DAC channel runs (ES0565
/// 2.2.31) without including the DAC's driver.
constexpr uintptr_t dac_base() {
#if defined(DAC1_BASE)
    return DAC1_BASE;
#else
    return 0u;
#endif
}

/// Table 142: DAC1's two requests, dac1_ch1_dma 2 and dac1_ch2_dma 3.
constexpr uint8_t gpdma_dac_request(uint8_t ch) {
    return gpdma_known && dac_present() && ch < 2u ? static_cast<uint8_t>(2u + ch) : 0xFFu;
}

/// Whether the build's package brings VREF+ out on a pad of its own. On the
/// LQFP64 it is "double-bonded with VDDA" (DS14258 figure 5's pin 13,
/// VDDA/VREF+), and then "the internal voltage reference buffer is not
/// available and must be kept disabled" (DS14258 3.10.1; 3.27 and the
/// pinout table's note 2 say the same); so on the STM32H523's LQFP48
/// (DS14540 figure 5's pin 9, VDDA/VREF+; 3.10.1, 3.25, table 13's note 1,
/// and table 2, which gives the Cx no voltage reference buffer). False
/// there; true for the LQFP100, whose VREF+ is a pad, and where the
/// package was not read (the board then answers).
inline constexpr bool vref_plus_pad =
    !(package_pads_read && (package == Package::lqfp64 || package == Package::lqfp48));

// ---- SPI (RM0481 ch. 58; table 645; table 142; DS14258 tables 15 and 16; DS14540 14, 15) ---
//
// Six instances in two classes (table 645): SPI1, SPI2 and SPI3 take frames
// and CRCs of 4..32 bits over FIFOs of sixteen bytes and carry the I2S;
// SPI4, SPI5 and SPI6 take 4..16 bits over FIFOs of eight bytes. The header
// says which a part has: SPI1..3 everywhere, SPI4 from the H523/H533 on,
// SPI5 and SPI6 on the H562/H563/H573 and the H5Ex/H5Fx. The chapter, the
// kernel clocks and the request numbers are RM0481's, so a SPI is refused
// by name where that manual was not read, as the clock ladder is.

/// Whether this stratum knows the SPI of the part: the classes RM0481
/// covers.
inline constexpr bool spi_known = rm0481_class;

constexpr bool spi_present(uint8_t n) {
    switch (n) {
#if defined(SPI1_BASE)
        case 1: return true;
#endif
#if defined(SPI2_BASE)
        case 2: return true;
#endif
#if defined(SPI3_BASE)
        case 3: return true;
#endif
#if defined(SPI4_BASE)
        case 4: return true;
#endif
#if defined(SPI5_BASE)
        case 5: return true;
#endif
#if defined(SPI6_BASE)
        case 6: return true;
#endif
        default: return false;
    }
}

constexpr uintptr_t spi_base(uint8_t n) {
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
#if defined(SPI5_BASE)
        case 5: return SPI5_BASE;
#endif
#if defined(SPI6_BASE)
        case 6: return SPI6_BASE;
#endif
        default: return 0u;
    }
}

/// The instance's NVIC line; NonMaskableInt_IRQn for an absent one, a
/// value no driver reaches: Spi<n> refuses an absent instance at compile
/// time.
constexpr IRQn_Type spi_irq(uint8_t n) {
    switch (n) {
#if defined(SPI1_BASE)
        case 1: return SPI1_IRQn;
#endif
#if defined(SPI2_BASE)
        case 2: return SPI2_IRQn;
#endif
#if defined(SPI3_BASE)
        case 3: return SPI3_IRQn;
#endif
#if defined(SPI4_BASE)
        case 4: return SPI4_IRQn;
#endif
#if defined(SPI5_BASE)
        case 5: return SPI5_IRQn;
#endif
#if defined(SPI6_BASE)
        case 6: return SPI6_IRQn;
#endif
        default: return NonMaskableInt_IRQn;
    }
}

/// The clock gate (11.8.29 .. 11.8.32): SPI1, SPI4 and SPI6 on APB2, SPI2
/// and SPI3 on APB1's low register, SPI5 on APB3.
constexpr UsartBusClock spi_bus_clock(uint8_t n) {
    switch (n) {
#if defined(RCC_APB2ENR_SPI1EN)
        case 1: return {UsartBus::apb2, RCC_APB2ENR_SPI1EN};
#endif
#if defined(RCC_APB1LENR_SPI2EN)
        case 2: return {UsartBus::apb1l, RCC_APB1LENR_SPI2EN};
#endif
#if defined(RCC_APB1LENR_SPI3EN)
        case 3: return {UsartBus::apb1l, RCC_APB1LENR_SPI3EN};
#endif
#if defined(RCC_APB2ENR_SPI4EN)
        case 4: return {UsartBus::apb2, RCC_APB2ENR_SPI4EN};
#endif
#if defined(RCC_APB3ENR_SPI5EN)
        case 5: return {UsartBus::apb3, RCC_APB3ENR_SPI5EN};
#endif
#if defined(RCC_APB2ENR_SPI6EN)
        case 6: return {UsartBus::apb2, RCC_APB2ENR_SPI6EN};
#endif
        default: return {};
    }
}

/// Table 645's two classes: the widest frame (and CRC) in bits and the
/// FIFO's depth in bytes, each way.
constexpr uint8_t spi_max_bits(uint8_t n) { return n <= 3u ? uint8_t{32} : uint8_t{16}; }
constexpr uint8_t spi_fifo_bytes(uint8_t n) { return n <= 3u ? uint8_t{16} : uint8_t{8}; }

/// The kernel-clock selector field (11.8.42, RCC_CCIPR3): three bits at
/// 3 x (n - 1), SPI6SEL straddling bits 17:15.
constexpr uint8_t spi_clock_select_pos(uint8_t n) { return static_cast<uint8_t>(3u * (n - 1u)); }

/// Table 142: spi1_rx_dma 6 and spi1_tx_dma 7 up to spi3's 10 and 11, then
/// spi4 47/48, spi5 49/50, spi6 51/52; 0xFF where the manual was not read
/// or the instance is absent.
constexpr uint8_t gpdma_spi_rx_request(uint8_t n) {
    if (!gpdma_known || !spi_present(n)) {
        return 0xFFu;
    }
    return n <= 3u ? static_cast<uint8_t>(4u + 2u * n) : static_cast<uint8_t>(39u + 2u * n);
}
constexpr uint8_t gpdma_spi_tx_request(uint8_t n) {
    const uint8_t rx = gpdma_spi_rx_request(n);
    return rx == 0xFFu ? uint8_t{0xFFu} : static_cast<uint8_t>(rx + 1u);
}

/// Whether the master's input sampling delay (SPI_CFG1.DRDS) exists: table
/// 645's note takes it from the H523/533 and the H562/563/573, and the
/// header of record declares the bit only where it is - on the H543 and the
/// H553 among the parts this stratum's SPI knows (and on the H5Ex/H5Fx,
/// whose SPI is refused by name).
#if defined(SPI_CFG1_DRDS)
inline constexpr bool spi_has_sampling_delay = true;
#else
inline constexpr bool spi_has_sampling_delay = false;
#endif

/// The five pads a SPI drives or reads (58.4.2).
enum class SpiSignal : uint8_t { sck, miso, mosi, nss, rdy };

/// Whether this stratum has read the SPI's pad map: the alternate-function
/// tables of DS14258 (15 and 16, the STM32H562 and H563) or DS14540 (14
/// and 15, the STM32H523). Elsewhere a pad is checked for its bonding
/// alone and its AF number is the program's word.
inline constexpr bool spi_pad_map_read = pinout_sheet != PinoutSheet::none;

/// One cell of an alternate-function table: instance, signal, pad and AF.
struct SpiPad {
    uint8_t spi;
    SpiSignal signal;
    char port;
    uint8_t pin;
    uint8_t af;
};

/// Every SPIn_SCK, _MISO, _MOSI, _NSS and _RDY cell of DS14258's two
/// tables (the I2S names on the same cells are the same pads). Ports F to
/// I are not bonded on the two packages read; pad_bonded() decides that
/// apart.
inline constexpr SpiPad spi_pads[] = {
    {1, SpiSignal::miso, 'A', 6, 5},  {1, SpiSignal::miso, 'B', 4, 5},  {1, SpiSignal::miso, 'G', 9, 5},
    {1, SpiSignal::mosi, 'A', 7, 5},  {1, SpiSignal::mosi, 'B', 5, 5},  {1, SpiSignal::mosi, 'D', 7, 5},
    {1, SpiSignal::nss, 'A', 4, 5},   {1, SpiSignal::nss, 'A', 15, 5},  {1, SpiSignal::nss, 'G', 10, 5},
    {1, SpiSignal::rdy, 'A', 8, 5},   {1, SpiSignal::rdy, 'B', 2, 4},   {1, SpiSignal::rdy, 'E', 11, 4},
    {1, SpiSignal::rdy, 'G', 6, 5},   {1, SpiSignal::sck, 'A', 5, 5},   {1, SpiSignal::sck, 'B', 3, 5},
    {1, SpiSignal::sck, 'G', 11, 5},
    {2, SpiSignal::miso, 'B', 14, 5}, {2, SpiSignal::miso, 'C', 2, 5},  {2, SpiSignal::miso, 'I', 2, 5},
    {2, SpiSignal::mosi, 'B', 15, 5}, {2, SpiSignal::mosi, 'C', 1, 5},  {2, SpiSignal::mosi, 'C', 3, 5},
    {2, SpiSignal::mosi, 'G', 1, 7},  {2, SpiSignal::mosi, 'I', 3, 5},  {2, SpiSignal::nss, 'A', 3, 5},
    {2, SpiSignal::nss, 'A', 11, 5},  {2, SpiSignal::nss, 'B', 4, 7},   {2, SpiSignal::nss, 'B', 9, 5},
    {2, SpiSignal::nss, 'B', 12, 5},  {2, SpiSignal::nss, 'I', 0, 5},   {2, SpiSignal::rdy, 'B', 11, 5},
    {2, SpiSignal::rdy, 'C', 0, 7},   {2, SpiSignal::rdy, 'D', 5, 5},   {2, SpiSignal::rdy, 'I', 4, 7},
    {2, SpiSignal::sck, 'A', 9, 5},   {2, SpiSignal::sck, 'A', 12, 5},  {2, SpiSignal::sck, 'B', 10, 5},
    {2, SpiSignal::sck, 'B', 13, 5},  {2, SpiSignal::sck, 'D', 3, 5},   {2, SpiSignal::sck, 'I', 1, 5},
    {3, SpiSignal::miso, 'B', 4, 6},  {3, SpiSignal::miso, 'C', 11, 6}, {3, SpiSignal::mosi, 'B', 2, 7},
    {3, SpiSignal::mosi, 'B', 5, 7},  {3, SpiSignal::mosi, 'C', 12, 6}, {3, SpiSignal::mosi, 'D', 6, 5},
    {3, SpiSignal::nss, 'A', 4, 6},   {3, SpiSignal::nss, 'A', 15, 6},  {3, SpiSignal::rdy, 'A', 0, 6},
    {3, SpiSignal::rdy, 'E', 0, 6},   {3, SpiSignal::sck, 'B', 3, 6},   {3, SpiSignal::sck, 'C', 10, 6},
    {4, SpiSignal::miso, 'E', 5, 5},  {4, SpiSignal::miso, 'E', 13, 5}, {4, SpiSignal::mosi, 'E', 6, 5},
    {4, SpiSignal::mosi, 'E', 14, 5}, {4, SpiSignal::nss, 'E', 4, 5},   {4, SpiSignal::nss, 'E', 11, 5},
    {4, SpiSignal::rdy, 'B', 8, 5},   {4, SpiSignal::rdy, 'B', 11, 6},  {4, SpiSignal::rdy, 'G', 15, 5},
    {4, SpiSignal::sck, 'E', 2, 5},   {4, SpiSignal::sck, 'E', 12, 5},
    {5, SpiSignal::miso, 'F', 8, 5},  {5, SpiSignal::miso, 'H', 7, 5},  {5, SpiSignal::mosi, 'F', 9, 5},
    {5, SpiSignal::mosi, 'F', 11, 5}, {5, SpiSignal::mosi, 'H', 8, 5},  {5, SpiSignal::nss, 'F', 6, 5},
    {5, SpiSignal::nss, 'H', 5, 5},   {5, SpiSignal::nss, 'H', 9, 5},   {5, SpiSignal::rdy, 'H', 4, 5},
    {5, SpiSignal::rdy, 'H', 10, 5},  {5, SpiSignal::sck, 'F', 7, 5},   {5, SpiSignal::sck, 'H', 6, 5},
    {6, SpiSignal::miso, 'A', 6, 8},  {6, SpiSignal::miso, 'B', 4, 8},  {6, SpiSignal::miso, 'G', 12, 5},
    {6, SpiSignal::mosi, 'A', 7, 8},  {6, SpiSignal::mosi, 'B', 5, 8},  {6, SpiSignal::mosi, 'G', 14, 5},
    {6, SpiSignal::nss, 'A', 0, 5},   {6, SpiSignal::nss, 'A', 4, 8},   {6, SpiSignal::nss, 'A', 15, 7},
    {6, SpiSignal::nss, 'G', 8, 5},   {6, SpiSignal::rdy, 'H', 4, 7},   {6, SpiSignal::rdy, 'H', 5, 7},
    {6, SpiSignal::sck, 'A', 5, 8},   {6, SpiSignal::sck, 'B', 3, 8},   {6, SpiSignal::sck, 'C', 12, 5},
    {6, SpiSignal::sck, 'G', 13, 5},
};

/// Every SPIn_SCK, _MISO, _MOSI, _NSS and _RDY cell of DS14540's tables 14
/// and 15, the STM32H523's: SPI1 to SPI4, on a map of its own - SPI4 on
/// ports A to C, and cells the STM32H562's tables have not (SPI1's MOSI on
/// PB15, SPI2's SCK on PB2, SPI3's MOSI on PA4 at AF4). Read on the rendered
/// pages, whose two-line cells the text extract misplaces. On the LQFP48
/// the bonded ones are those of ports A and B (pad_bonded()).
inline constexpr SpiPad spi_pads_ds14540[] = {
    {1, SpiSignal::sck, 'A', 5, 5},   {1, SpiSignal::sck, 'B', 3, 5},   {1, SpiSignal::sck, 'G', 11, 5},
    {1, SpiSignal::miso, 'A', 6, 5},  {1, SpiSignal::miso, 'B', 4, 5},  {1, SpiSignal::miso, 'G', 9, 5},
    {1, SpiSignal::mosi, 'A', 7, 5},  {1, SpiSignal::mosi, 'B', 5, 5},  {1, SpiSignal::mosi, 'B', 15, 6},
    {1, SpiSignal::mosi, 'D', 7, 5},  {1, SpiSignal::nss, 'A', 4, 5},   {1, SpiSignal::nss, 'A', 15, 5},
    {1, SpiSignal::nss, 'G', 10, 5},  {1, SpiSignal::rdy, 'A', 8, 5},   {1, SpiSignal::rdy, 'B', 2, 4},
    {1, SpiSignal::rdy, 'E', 11, 4},  {1, SpiSignal::rdy, 'G', 6, 5},
    {2, SpiSignal::sck, 'A', 9, 5},   {2, SpiSignal::sck, 'A', 12, 5},  {2, SpiSignal::sck, 'B', 2, 6},
    {2, SpiSignal::sck, 'B', 10, 5},  {2, SpiSignal::sck, 'B', 13, 5},  {2, SpiSignal::sck, 'D', 3, 5},
    {2, SpiSignal::miso, 'B', 14, 5}, {2, SpiSignal::miso, 'C', 2, 5},  {2, SpiSignal::mosi, 'B', 15, 5},
    {2, SpiSignal::mosi, 'C', 1, 5},  {2, SpiSignal::mosi, 'C', 3, 5},  {2, SpiSignal::mosi, 'G', 1, 7},
    {2, SpiSignal::nss, 'A', 3, 5},   {2, SpiSignal::nss, 'A', 11, 5},  {2, SpiSignal::nss, 'B', 1, 5},
    {2, SpiSignal::nss, 'B', 4, 7},   {2, SpiSignal::nss, 'B', 9, 5},   {2, SpiSignal::nss, 'B', 12, 5},
    {2, SpiSignal::rdy, 'C', 0, 7},   {2, SpiSignal::rdy, 'D', 5, 5},
    {3, SpiSignal::sck, 'B', 1, 4},   {3, SpiSignal::sck, 'B', 3, 6},   {3, SpiSignal::sck, 'B', 9, 6},
    {3, SpiSignal::sck, 'C', 10, 6},  {3, SpiSignal::miso, 'B', 0, 5},  {3, SpiSignal::miso, 'B', 4, 6},
    {3, SpiSignal::miso, 'C', 11, 6}, {3, SpiSignal::miso, 'D', 7, 6},  {3, SpiSignal::mosi, 'A', 3, 6},
    {3, SpiSignal::mosi, 'A', 4, 4},  {3, SpiSignal::mosi, 'B', 2, 7},  {3, SpiSignal::mosi, 'B', 5, 7},
    {3, SpiSignal::mosi, 'C', 12, 6}, {3, SpiSignal::mosi, 'D', 6, 5},  {3, SpiSignal::mosi, 'G', 8, 5},
    {3, SpiSignal::nss, 'A', 4, 6},   {3, SpiSignal::nss, 'A', 15, 6},  {3, SpiSignal::nss, 'B', 8, 6},
    {3, SpiSignal::rdy, 'A', 0, 6},   {3, SpiSignal::rdy, 'E', 0, 6},
    {4, SpiSignal::sck, 'A', 0, 5},   {4, SpiSignal::sck, 'C', 5, 6},   {4, SpiSignal::sck, 'E', 2, 5},
    {4, SpiSignal::sck, 'E', 12, 5},  {4, SpiSignal::miso, 'B', 7, 5},  {4, SpiSignal::miso, 'C', 0, 6},
    {4, SpiSignal::miso, 'E', 5, 5},  {4, SpiSignal::miso, 'E', 13, 5}, {4, SpiSignal::mosi, 'A', 8, 6},
    {4, SpiSignal::mosi, 'C', 1, 6},  {4, SpiSignal::mosi, 'E', 6, 5},  {4, SpiSignal::mosi, 'E', 14, 5},
    {4, SpiSignal::nss, 'E', 4, 5},   {4, SpiSignal::nss, 'E', 11, 5},  {4, SpiSignal::rdy, 'B', 8, 5},
    {4, SpiSignal::rdy, 'G', 15, 5},
};

/// The cells of the class's own sheet; empty where none was read.
constexpr std::span<const SpiPad> spi_pad_cells() {
    if constexpr (pinout_sheet == PinoutSheet::ds14540) {
        return spi_pads_ds14540;
    } else if constexpr (pinout_sheet == PinoutSheet::ds14258) {
        return spi_pads;
    } else {
        return {};
    }
}

/// The AF number signal `s` of SPIn has on pad P<port><pin>, 0xFF where the
/// tables give that pad no such function (or the map was not read).
constexpr uint8_t spi_pad_function(uint8_t n, SpiSignal s, char port, uint8_t pin) {
    if (!spi_pad_map_read) {
        return 0xFFu;
    }
    for (const SpiPad& p : spi_pad_cells()) {
        if (p.spi == n && p.signal == s && p.port == port && p.pin == pin) {
            return p.af;
        }
    }
    return 0xFFu;
}

/// Whether SPIn has a RDY pad the build's package bonds - false for SPI6 on
/// both packages DS14258 gives (its RDY is on PH4/PH5 alone) and for SPI2
/// on the STM32H523's LQFP48 (its RDY is on PC0 and PD5 alone), true where
/// the map was not read (the program's word then).
constexpr bool spi_has_bonded_rdy(uint8_t n) {
    if (!spi_pad_map_read) {
        return true;
    }
    for (const SpiPad& p : spi_pad_cells()) {
        if (p.spi == n && p.signal == SpiSignal::rdy && pad_bonded(p.port, p.pin)) {
            return true;
        }
    }
    return false;
}


// ---- I2C (RM0481 ch. 53; table 578; table 142; DS14258 tables 15 and 16; DS14540 14, 15) ---
//
// Four instances of one design (table 578: every feature in every column):
// I2C1 and I2C2 everywhere, I2C3 from the H523/H533 on, I2C4 on the
// H562/H563/H573 and the H5Ex/H5Fx (its note 2), each with an event line
// and an error line. The header says which a part has. The chapter, the
// kernel clocks and the request numbers are RM0481's, so an I2C is refused
// by name where that manual was not read, as the SPI is.

/// Whether this stratum knows the I2C of the part: the classes RM0481
/// covers.
inline constexpr bool i2c_known = rm0481_class;

constexpr bool i2c_present(uint8_t n) {
    switch (n) {
#if defined(I2C1_BASE)
        case 1: return true;
#endif
#if defined(I2C2_BASE)
        case 2: return true;
#endif
#if defined(I2C3_BASE)
        case 3: return true;
#endif
#if defined(I2C4_BASE)
        case 4: return true;
#endif
        default: return false;
    }
}

constexpr uintptr_t i2c_base(uint8_t n) {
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
        default: return 0u;
    }
}

/// The instance's event line (I2C_EV of table 593: RXNE, TXIS, STOPF, TC,
/// TCR, ADDR, NACKF); NonMaskableInt_IRQn for an absent one.
constexpr IRQn_Type i2c_event_irq(uint8_t n) {
    switch (n) {
#if defined(I2C1_BASE)
        case 1: return I2C1_EV_IRQn;
#endif
#if defined(I2C2_BASE)
        case 2: return I2C2_EV_IRQn;
#endif
#if defined(I2C3_BASE)
        case 3: return I2C3_EV_IRQn;
#endif
#if defined(I2C4_BASE)
        case 4: return I2C4_EV_IRQn;
#endif
        default: return NonMaskableInt_IRQn;
    }
}

/// The instance's error line (I2C_ERR of table 593: BERR, ARLO, OVR,
/// PECERR, TIMEOUT, ALERT, all behind ERRIE).
constexpr IRQn_Type i2c_error_irq(uint8_t n) {
    switch (n) {
#if defined(I2C1_BASE)
        case 1: return I2C1_ER_IRQn;
#endif
#if defined(I2C2_BASE)
        case 2: return I2C2_ER_IRQn;
#endif
#if defined(I2C3_BASE)
        case 3: return I2C3_ER_IRQn;
#endif
#if defined(I2C4_BASE)
        case 4: return I2C4_ER_IRQn;
#endif
        default: return NonMaskableInt_IRQn;
    }
}

/// The clock gate (11.8.29, 11.8.32): I2C1 and I2C2 on APB1's low
/// register, I2C3 and I2C4 on APB3.
constexpr UsartBusClock i2c_bus_clock(uint8_t n) {
    switch (n) {
#if defined(RCC_APB1LENR_I2C1EN)
        case 1: return {UsartBus::apb1l, RCC_APB1LENR_I2C1EN};
#endif
#if defined(RCC_APB1LENR_I2C2EN)
        case 2: return {UsartBus::apb1l, RCC_APB1LENR_I2C2EN};
#endif
#if defined(RCC_APB3ENR_I2C3EN)
        case 3: return {UsartBus::apb3, RCC_APB3ENR_I2C3EN};
#endif
#if defined(RCC_APB3ENR_I2C4EN)
        case 4: return {UsartBus::apb3, RCC_APB3ENR_I2C4EN};
#endif
        default: return {};
    }
}

/// The kernel-clock selector field (11.8.43, RCC_CCIPR4): two bits at
/// 16 + 2 x (n - 1), I2C1SEL at 17:16 up to I2C4SEL at 23:22.
constexpr uint8_t i2c_clock_select_pos(uint8_t n) { return static_cast<uint8_t>(16u + 2u * (n - 1u)); }

/// Table 142: i2c1_rx_dma 12 and i2c1_tx_dma 13, I2C2's 15/16, I2C3's
/// 18/19 (a reserved number after each pair), I2C4's 124/125; 0xFF where
/// the manual was not read or the instance is absent.
constexpr uint8_t gpdma_i2c_rx_request(uint8_t n) {
    if (!gpdma_known || !i2c_present(n)) {
        return 0xFFu;
    }
    return n <= 3u ? static_cast<uint8_t>(9u + 3u * n) : uint8_t{124};
}
constexpr uint8_t gpdma_i2c_tx_request(uint8_t n) {
    const uint8_t rx = gpdma_i2c_rx_request(n);
    return rx == 0xFFu ? uint8_t{0xFFu} : static_cast<uint8_t>(rx + 1u);
}

/// Table 157's direct EXTI line of each instance's wake-up from Stop
/// (18.4.2: the EXTI only wakes the system, the interrupt is the I2C's
/// own): I2C1 to I2C3 on 21 to 23, I2C4 on 52.
constexpr uint8_t i2c_exti_line(uint8_t n) { return n <= 3u ? static_cast<uint8_t>(20u + n) : uint8_t{52}; }

/// The three pads an I2C drives or reads (table 579).
enum class I2cSignal : uint8_t { scl, sda, smba };

/// Whether this stratum has read the I2C's pad map: the alternate-function
/// tables of DS14258 (15 and 16, the STM32H562 and H563) or DS14540 (14
/// and 15, the STM32H523). Elsewhere a pad is checked for its bonding
/// alone and its AF number is the program's word.
inline constexpr bool i2c_pad_map_read = pinout_sheet != PinoutSheet::none;

/// One cell of an alternate-function table: instance, signal, pad and AF.
struct I2cPad {
    uint8_t i2c;
    I2cSignal signal;
    char port;
    uint8_t pin;
    uint8_t af;
};

/// Every I2Cn_SCL, _SDA and _SMBA cell of DS14258's two tables, 38 cells. Every
/// SCL and SDA pad among them is an FT_f pad of the datasheet's pin table
/// (an "I/O, Fm+ capable" structure: FT_f, FT_fa, FT_fh or FT_fhs), so the
/// 20 mA drive the Fm+ rate needs (5.3.33) exists on every pad an I2C can
/// take; ports F to I are not bonded on the two packages read, and
/// pad_bonded() decides that apart.
inline constexpr I2cPad i2c_pads[] = {
    {1, I2cSignal::scl, 'B', 6, 4}, {1, I2cSignal::scl, 'B', 8, 4}, {1, I2cSignal::sda, 'B', 7, 4},
    {1, I2cSignal::sda, 'B', 9, 4}, {1, I2cSignal::smba, 'B', 5, 4}, {2, I2cSignal::scl, 'B', 10, 4},
    {2, I2cSignal::scl, 'F', 1, 4}, {2, I2cSignal::scl, 'H', 4, 4}, {2, I2cSignal::sda, 'B', 3, 4},
    {2, I2cSignal::sda, 'B', 11, 4}, {2, I2cSignal::sda, 'B', 12, 4}, {2, I2cSignal::sda, 'F', 0, 4},
    {2, I2cSignal::sda, 'H', 5, 4}, {2, I2cSignal::smba, 'B', 13, 4}, {2, I2cSignal::smba, 'F', 2, 4},
    {2, I2cSignal::smba, 'H', 6, 4}, {3, I2cSignal::scl, 'A', 8, 4}, {3, I2cSignal::scl, 'H', 7, 4},
    {3, I2cSignal::sda, 'C', 9, 4}, {3, I2cSignal::sda, 'H', 8, 4}, {3, I2cSignal::smba, 'A', 9, 4},
    {3, I2cSignal::smba, 'H', 9, 4}, {4, I2cSignal::scl, 'B', 6, 6}, {4, I2cSignal::scl, 'B', 8, 6},
    {4, I2cSignal::scl, 'D', 12, 4}, {4, I2cSignal::scl, 'F', 5, 4}, {4, I2cSignal::scl, 'G', 7, 4},
    {4, I2cSignal::scl, 'H', 11, 4}, {4, I2cSignal::sda, 'B', 7, 6}, {4, I2cSignal::sda, 'B', 9, 6},
    {4, I2cSignal::sda, 'D', 13, 4}, {4, I2cSignal::sda, 'F', 15, 4}, {4, I2cSignal::sda, 'G', 6, 4},
    {4, I2cSignal::sda, 'H', 12, 4}, {4, I2cSignal::smba, 'B', 5, 6}, {4, I2cSignal::smba, 'D', 11, 4},
    {4, I2cSignal::smba, 'F', 13, 4}, {4, I2cSignal::smba, 'H', 10, 4},
};

/// Every I2Cn_SCL, _SDA and _SMBA cell of DS14540's tables 14 and 15, the
/// STM32H523's, 18 cells: I2C1 to I2C3, AF4 on every cell but I2C3's SDA on
/// PB4 (AF9). Not every SCL and SDA pad among them is Fm+ capable here:
/// table 13 gives PB3, PB4 and PB12 the FT_h structure and PD6 and PD7
/// FT_sh, with no 20 mA drive (i2c_pad_fm_plus()). On the LQFP48 the
/// bonded ones are those of ports A and B (pad_bonded()): I2C1 on PB6/PB7
/// and PB8, I2C2 on PB10 with PB3 or PB12, I2C3 on PA8 with PB4.
inline constexpr I2cPad i2c_pads_ds14540[] = {
    {1, I2cSignal::scl, 'B', 6, 4},  {1, I2cSignal::scl, 'B', 8, 4},  {1, I2cSignal::sda, 'B', 7, 4},
    {1, I2cSignal::sda, 'B', 9, 4},  {1, I2cSignal::smba, 'B', 5, 4}, {2, I2cSignal::scl, 'B', 10, 4},
    {2, I2cSignal::scl, 'F', 1, 4},  {2, I2cSignal::sda, 'B', 3, 4},  {2, I2cSignal::sda, 'B', 12, 4},
    {2, I2cSignal::sda, 'F', 0, 4},  {2, I2cSignal::smba, 'B', 13, 4}, {2, I2cSignal::smba, 'F', 2, 4},
    {3, I2cSignal::scl, 'A', 8, 4},  {3, I2cSignal::scl, 'D', 6, 4},  {3, I2cSignal::sda, 'B', 4, 9},
    {3, I2cSignal::sda, 'C', 9, 4},  {3, I2cSignal::sda, 'D', 7, 4},  {3, I2cSignal::smba, 'A', 9, 4},
};

/// Whether an I2C pad has the Fm+ structure ("I/O, Fm+ capable": FT_f,
/// FT_fa, FT_fh, FT_fsh), the 20 mA drive I2C_CR1.FMP turns on. Every SCL
/// and SDA pad of DS14258's map has it; of DS14540's, all but PB3, PB4 and
/// PB12 (FT_h) and PD6 and PD7 (FT_sh), read on table 13's rendered rows.
/// True where no sheet was read: the program's word, as for the AF.
constexpr bool i2c_pad_fm_plus(char port, uint8_t pin) {
    if constexpr (pinout_sheet == PinoutSheet::ds14540) {
        return !((port == 'B' && (pin == 3u || pin == 4u || pin == 12u)) || (port == 'D' && (pin == 6u || pin == 7u)));
    } else {
        return true;
    }
}

/// The cells of the class's own sheet; empty where none was read.
constexpr std::span<const I2cPad> i2c_pad_cells() {
    if constexpr (pinout_sheet == PinoutSheet::ds14540) {
        return i2c_pads_ds14540;
    } else if constexpr (pinout_sheet == PinoutSheet::ds14258) {
        return i2c_pads;
    } else {
        return {};
    }
}

/// The AF number signal `s` of I2Cn has on pad P<port><pin>, 0xFF where the
/// tables give that pad no such function (or the map was not read).
constexpr uint8_t i2c_pad_function(uint8_t n, I2cSignal s, char port, uint8_t pin) {
    if (!i2c_pad_map_read) {
        return 0xFFu;
    }
    for (const I2cPad& p : i2c_pad_cells()) {
        if (p.i2c == n && p.signal == s && p.port == port && p.pin == pin) {
            return p.af;
        }
    }
    return 0xFFu;
}

// ---- USB (RM0481 61) and the CRS (RM0481 12) ------------------------------------------
//
// One USB full-speed host/device block (the DRD) on every class RM0481
// covers and on the H503; the H5Ex/H5Fx carry an OTG core instead and no
// such block (their headers declare no USB_DRD_FS). The chapter is
// RM0481's, so the USB is refused by name where that manual was not read
// (the H503's RM0492), as every other chapter of this stratum is. Its
// device driver (stm32h5/usb.hpp) cannot name the header's USB symbols in
// a template body that must also parse on an H5Ex, so the facts it needs
// from the header are the values below: zero where the part has not got
// the block.

#if defined(USB_DRD_BASE)
inline constexpr bool usb_present = true;
inline constexpr uintptr_t usb_base = USB_DRD_BASE;
inline constexpr uintptr_t usb_pma_base = USB_DRD_PMAADDR;
inline constexpr IRQn_Type usb_irq = USB_DRD_FS_IRQn;
inline constexpr uint32_t usb_enable_bit = RCC_APB2ENR_USBEN;    // 11.8.31, on APB2
inline constexpr uint32_t usb_reset_bit = RCC_APB2RSTR_USBRST;   // 11.8.24
inline constexpr uint32_t usb_select_pos = RCC_CCIPR4_USBSEL_Pos;   // 11.8.43, two bits
#else
inline constexpr bool usb_present = false;
inline constexpr uintptr_t usb_base = 0;
inline constexpr uintptr_t usb_pma_base = 0;
inline constexpr IRQn_Type usb_irq = static_cast<IRQn_Type>(0);
inline constexpr uint32_t usb_enable_bit = 0;
inline constexpr uint32_t usb_reset_bit = 0;
inline constexpr uint32_t usb_select_pos = 0;
#endif

/// Whether this stratum knows the USB of the part: present, and in a class
/// RM0481 covers.
inline constexpr bool usb_known = usb_present && rm0481_class;

/// PWR_USBSCR and PWR_VMSR.USB33RDY (RM0481 10.11.13, 10.11.14): the
/// VDDUSB monitor and the isolation the USB needs lifted. Zero where the
/// header has no such register (the H503, whose supply is RM0492's).
#if defined(PWR_USBSCR_USB33SV)
inline constexpr uintptr_t pwr_usbscr_address = PWR_BASE + offsetof(PWR_TypeDef, USBSCR);
inline constexpr uint32_t pwr_usb33sv_bit = PWR_USBSCR_USB33SV;
inline constexpr uint32_t pwr_usb33den_bit = PWR_USBSCR_USB33DEN;
inline constexpr uint32_t pwr_usb33rdy_bit = PWR_VMSR_USB33RDY;
#else
inline constexpr uintptr_t pwr_usbscr_address = 0;
inline constexpr uint32_t pwr_usb33sv_bit = 0;
inline constexpr uint32_t pwr_usb33den_bit = 0;
inline constexpr uint32_t pwr_usb33rdy_bit = 0;
#endif

/// The HSI48's user trimming step, in parts per million of 48 MHz, as the
/// part's data sheet gives it: typical 0.175 %, DS14258 table 44 for the
/// STM32H562 and H563 and DS14540 table 42 for the STM32H523 (the same
/// line). The CRS's tolerance limit is derived from it (RM0481 12.4.6).
/// Zero where the data sheet was not read - every other class - and the
/// CRS is refused there (stm32h5/crs.hpp). `_max` is the same line's
/// maximum, 0.250 %.
#if defined(STM32H562xx) || defined(STM32H563xx) || defined(STM32H523xx)
inline constexpr uint32_t hsi48_trim_step_ppm = 1750u;
inline constexpr uint32_t hsi48_trim_step_max_ppm = 2500u;
#else
inline constexpr uint32_t hsi48_trim_step_ppm = 0u;
inline constexpr uint32_t hsi48_trim_step_max_ppm = 0u;
#endif

/// Whether this stratum knows the CRS of the part: the chapter is
/// RM0481's and its tolerance limit the data sheet's.
inline constexpr bool crs_known = rm0481_class && hsi48_trim_step_ppm != 0u;

/// FLASH_OPTSR2_CUR's SRAM1_3_RST (RM0481 7.11.23, programmed through
/// 7.11.24; 6.3.1): a one when a system reset leaves SRAM1 and SRAM3 as they
/// were, a zero when it erases them. The bit's mask on the classes RM0481
/// covers, zero elsewhere - the H503's and the H5Ex/H5Fx's option bytes are
/// another manual's - so stm32h5/reset.hpp's reading of its .noinit mark
/// counts on SRAM1 surviving a reset only where the option was read.
#if defined(FLASH_OPTSR2_SRAM1_3_RST)
inline constexpr uint32_t sram1_kept_at_reset_bit = rm0481_class ? FLASH_OPTSR2_SRAM1_3_RST : 0u;
#else
inline constexpr uint32_t sram1_kept_at_reset_bit = 0u;
#endif

// ---- FDCAN (RM0481 ch. 60) ----------------------------------------------------
//
// One instance on the H562, two on the H523, H533, H543, H553, H563 and
// H573. The H503 and the H5Ex/H5Fx declare the block too, but their manuals
// were not read, so an FDCAN is refused there by name, as a SPI is.

/// Whether this stratum knows the FDCAN of the part.
inline constexpr bool fdcan_known = rm0481_class;

/// Register block base of FDCANn, 0 where the device has none.
constexpr uint32_t fdcan_base(uint8_t n) {
    switch (n) {
#if defined(FDCAN1_BASE)
        case 1: return FDCAN1_BASE;
#endif
#if defined(FDCAN2_BASE)
        case 2: return FDCAN2_BASE;
#endif
        default: return 0u;
    }
}
constexpr bool fdcan_present(uint8_t n) { return fdcan_known && fdcan_base(n) != 0u; }

/// Where FDCANn's message RAM starts: the instances' slices, 0x350 bytes
/// each, follow one another from SRAMCAN (60.3.6). 0 where there is none.
constexpr uint32_t fdcan_ram_base(uint8_t n) {
    return fdcan_present(n) ? SRAMCAN_BASE + (n - 1u) * 0x350u : 0u;
}

/// The one enable and the one reset of every instance (RCC_APB1HENR.FDCANEN,
/// 11.8.30; RCC_APB1HRSTR.FDCANRST, 11.8.23): one mask, the bits sit at the
/// same position.
inline constexpr uint32_t fdcan_gate_mask = RCC_APB1HENR_FDCANEN;
static_assert(RCC_APB1HENR_FDCANEN == RCC_APB1HRSTR_FDCANRST);

/// The kernel clock's two-bit field: RCC_CCIPR5.FDCANSEL (11.8.44).
inline constexpr uint8_t fdcan_clock_select_reg = 5;
inline constexpr uint8_t fdcan_clock_select_pos = RCC_CCIPR5_FDCANSEL_Pos;

/// The two interrupt lines of each instance (tables 152 to 154), `line` 0 or 1.
constexpr IRQn_Type fdcan_irq(uint8_t n, uint8_t line) {
    switch (n) {
#if defined(FDCAN1_BASE)
        case 1: return line == 0u ? FDCAN1_IT0_IRQn : FDCAN1_IT1_IRQn;
#endif
#if defined(FDCAN2_BASE)
        case 2: return line == 0u ? FDCAN2_IT0_IRQn : FDCAN2_IT1_IRQn;
#endif
        default: return NonMaskableInt_IRQn;
    }
}

} // namespace brio
