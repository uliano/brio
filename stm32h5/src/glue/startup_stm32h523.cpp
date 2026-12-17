// startup_stm32h523.cpp - vector table + reset path for the STM32H523,
// compiled into EVERY image of this project built for that part
// (stm32h5_add_app() lists it alongside the app's own source). No ST
// startup template, no SystemInit, no SystemCoreClock: this file and the
// part's ld/ script are the whole crt.
//
// The app-binds-the-vector rule, ARM edition: every handler below is a
// WEAK alias for Default_Handler (a spin), and an app binds a vector by
// defining the strong symbol itself -
//
//   extern "C" void SysTick_Handler() { brio::Ticker::tick(); }
//   extern "C" void USART1_IRQHandler() { (void)Serial::isr(); }
//
// THE TABLE IS THE DEVICE HEADER'S. stm32h523xx.h's IRQn list has 133
// positions, 0 (WWDG) to 132 (I3C2_ER), and each line it declares gets the
// name <enumerator without _IRQn>_IRQHandler - the spelling of ST's own
// startup file (cmsis-device-h5 Source/Templates/gcc/startup_stm32h523xx.s,
// cited for the NAMES only and deliberately not vendored). The positions
// the header leaves out are holes (nullptr): 36, 72, 73, 83, 84, 86 to 89,
// 98 to 102, 106, 107, 111, 112, 115, 116, 121, 122 and 125 to 130. Beside
// the STM32H562's table, the lines this class has not got are the holes
// of TIM16 and TIM17 (72, 73), SPI5 and SPI6 (83, 84), USART10 and USART11
// (86, 87), SAI1 and SAI2 (88, 89), UART7 to UART9 and UART12 (98 to 101),
// CORDIC and FMAC (111, 112), TIM13 and TIM14 (121, 122), I2C4 (125, 126)
// and LPTIM3 to LPTIM6 (127 to 130); its own are FDCAN2 (109, 110) and
// I3C2 (131, 132). The core exceptions are ARMv8-M
// Mainline's (PM0264 2.4.2), SecureFault at position 7 among them: with
// TrustZone disabled in the option bytes the core runs Non-secure and the
// entry is never taken, but it is the architecture's and ST's startup
// names it. A name this table does not reference compiles, links, and
// lands in Default_Handler's silent spin.
//
// Reset_Handler does the minimum an image needs - and one thing a core with
// an FPU adds: ENABLE THE COPROCESSOR FIRST. This project builds with the
// hard-float ABI, so the compiler may keep a float in an s register
// anywhere, including the initializers .init_array runs; with CPACR's
// CP10/CP11 fields at their reset value (no access) the first such
// instruction is a UsageFault. Full access is written, then DSB and ISB so
// the write is in force before the next instruction (PM0264 4.3.1, the
// coprocessor access control register). Lazy stacking (FPCCR.ASPEN/LSPEN) is left at its reset value, on.
// Then .data from flash (it carries .fast_text and .ram_text, the code that
// runs from SRAM), .bss zeroed, .init_array walked, main(). It does NOT
// touch the clock (SysClock::init() in main() owns the tree) and does NOT
// write VTOR: the core boots at the address the option bytes give
// (NSBOOTADD0, 0x0800_0000 on the bench chip, RM0481 table 25) and reads
// the table from there, and the reset value of VTOR_NS is that address.
// .noinit is neither loaded nor zeroed, so the PanicRecord breadcrumb
// survives a warm reset.
//
// HardFault gets its own weak spin rather than folding into
// Default_Handler: a BKPT with no debugger escalates here, and a distinct
// symbol makes the wreck legible in a backtrace. The configurable faults
// (MemManage, BusFault, UsageFault, SecureFault) are DISABLED at reset
// (SHCSR) and escalate to HardFault; they are weak aliases of
// Default_Handler.

#include <stdint.h>

extern "C" {

extern uint32_t __data_load_start;
extern uint32_t __data_start;
extern uint32_t __data_end;
extern uint32_t __bss_start;
extern uint32_t __bss_end;
extern void (*__preinit_array_start[])();
extern void (*__preinit_array_end[])();
extern void (*__init_array_start[])();
extern void (*__init_array_end[])();

// Declared as a FUNCTION so its address can sit in the Handler array
// with no reinterpret_cast (constexpr initialization would reject one).
// Entry 0 of the table is the initial stack pointer; nothing calls it.
void __stack_top();

}  // extern "C"

int main();

extern "C" {

void Default_Handler()
{
    for (;;) {}
}

// WEAK and a DEFINITION (not an alias): an app that binds HardFault_Handler
// must not hit a multiple-definition error.
__attribute__((weak)) void HardFault_Handler()
{
    for (;;) {}
}

[[noreturn]] void Reset_Handler()
{
    // CPACR at 0xE000ED88: CP10 (bits 21:20) and CP11 (bits 23:22) to
    // full access - the hard-float ABI's precondition, before any C++.
    *reinterpret_cast<volatile uint32_t*>(0xE000ED88u) |= (3u << 20) | (3u << 22);
    asm volatile("dsb\n\tisb" ::: "memory");

    const uint32_t* src = &__data_load_start;
    for (uint32_t* dst = &__data_start; dst != &__data_end; ) {
        *dst++ = *src++;
    }
    for (uint32_t* dst = &__bss_start; dst != &__bss_end; ) {
        *dst++ = 0u;
    }
    for (auto** p = __preinit_array_start; p != __preinit_array_end; ++p) {
        (*p)();
    }
    for (auto** p = __init_array_start; p != __init_array_end; ++p) {
        (*p)();
    }
    main();
    for (;;) {}
}

// Core exceptions (CMSIS-classic spelling, the ST startup's).
void NMI_Handler()         __attribute__((weak, alias("Default_Handler")));
void MemManage_Handler()   __attribute__((weak, alias("Default_Handler")));
void BusFault_Handler()    __attribute__((weak, alias("Default_Handler")));
void UsageFault_Handler()  __attribute__((weak, alias("Default_Handler")));
void SecureFault_Handler() __attribute__((weak, alias("Default_Handler")));
void SVC_Handler()         __attribute__((weak, alias("Default_Handler")));
void DebugMon_Handler()    __attribute__((weak, alias("Default_Handler")));
void PendSV_Handler()      __attribute__((weak, alias("Default_Handler")));
void SysTick_Handler()     __attribute__((weak, alias("Default_Handler")));

// Peripheral lines, in IRQn order (stm32h523xx.h).
void WWDG_IRQHandler()                    __attribute__((weak, alias("Default_Handler")));  // 0
void PVD_AVD_IRQHandler()                 __attribute__((weak, alias("Default_Handler")));  // 1
void RTC_IRQHandler()                     __attribute__((weak, alias("Default_Handler")));  // 2
void RTC_S_IRQHandler()                   __attribute__((weak, alias("Default_Handler")));  // 3
void TAMP_IRQHandler()                    __attribute__((weak, alias("Default_Handler")));  // 4
void RAMCFG_IRQHandler()                  __attribute__((weak, alias("Default_Handler")));  // 5
void FLASH_IRQHandler()                   __attribute__((weak, alias("Default_Handler")));  // 6
void FLASH_S_IRQHandler()                 __attribute__((weak, alias("Default_Handler")));  // 7
void GTZC_IRQHandler()                    __attribute__((weak, alias("Default_Handler")));  // 8
void RCC_IRQHandler()                     __attribute__((weak, alias("Default_Handler")));  // 9
void RCC_S_IRQHandler()                   __attribute__((weak, alias("Default_Handler")));  // 10
void EXTI0_IRQHandler()                   __attribute__((weak, alias("Default_Handler")));  // 11
void EXTI1_IRQHandler()                   __attribute__((weak, alias("Default_Handler")));  // 12
void EXTI2_IRQHandler()                   __attribute__((weak, alias("Default_Handler")));  // 13
void EXTI3_IRQHandler()                   __attribute__((weak, alias("Default_Handler")));  // 14
void EXTI4_IRQHandler()                   __attribute__((weak, alias("Default_Handler")));  // 15
void EXTI5_IRQHandler()                   __attribute__((weak, alias("Default_Handler")));  // 16
void EXTI6_IRQHandler()                   __attribute__((weak, alias("Default_Handler")));  // 17
void EXTI7_IRQHandler()                   __attribute__((weak, alias("Default_Handler")));  // 18
void EXTI8_IRQHandler()                   __attribute__((weak, alias("Default_Handler")));  // 19
void EXTI9_IRQHandler()                   __attribute__((weak, alias("Default_Handler")));  // 20
void EXTI10_IRQHandler()                  __attribute__((weak, alias("Default_Handler")));  // 21
void EXTI11_IRQHandler()                  __attribute__((weak, alias("Default_Handler")));  // 22
void EXTI12_IRQHandler()                  __attribute__((weak, alias("Default_Handler")));  // 23
void EXTI13_IRQHandler()                  __attribute__((weak, alias("Default_Handler")));  // 24
void EXTI14_IRQHandler()                  __attribute__((weak, alias("Default_Handler")));  // 25
void EXTI15_IRQHandler()                  __attribute__((weak, alias("Default_Handler")));  // 26
void GPDMA1_Channel0_IRQHandler()         __attribute__((weak, alias("Default_Handler")));  // 27
void GPDMA1_Channel1_IRQHandler()         __attribute__((weak, alias("Default_Handler")));  // 28
void GPDMA1_Channel2_IRQHandler()         __attribute__((weak, alias("Default_Handler")));  // 29
void GPDMA1_Channel3_IRQHandler()         __attribute__((weak, alias("Default_Handler")));  // 30
void GPDMA1_Channel4_IRQHandler()         __attribute__((weak, alias("Default_Handler")));  // 31
void GPDMA1_Channel5_IRQHandler()         __attribute__((weak, alias("Default_Handler")));  // 32
void GPDMA1_Channel6_IRQHandler()         __attribute__((weak, alias("Default_Handler")));  // 33
void GPDMA1_Channel7_IRQHandler()         __attribute__((weak, alias("Default_Handler")));  // 34
void IWDG_IRQHandler()                    __attribute__((weak, alias("Default_Handler")));  // 35
void ADC1_IRQHandler()                    __attribute__((weak, alias("Default_Handler")));  // 37
void DAC1_IRQHandler()                    __attribute__((weak, alias("Default_Handler")));  // 38
void FDCAN1_IT0_IRQHandler()              __attribute__((weak, alias("Default_Handler")));  // 39
void FDCAN1_IT1_IRQHandler()              __attribute__((weak, alias("Default_Handler")));  // 40
void TIM1_BRK_IRQHandler()                __attribute__((weak, alias("Default_Handler")));  // 41
void TIM1_UP_IRQHandler()                 __attribute__((weak, alias("Default_Handler")));  // 42
void TIM1_TRG_COM_IRQHandler()            __attribute__((weak, alias("Default_Handler")));  // 43
void TIM1_CC_IRQHandler()                 __attribute__((weak, alias("Default_Handler")));  // 44
void TIM2_IRQHandler()                    __attribute__((weak, alias("Default_Handler")));  // 45
void TIM3_IRQHandler()                    __attribute__((weak, alias("Default_Handler")));  // 46
void TIM4_IRQHandler()                    __attribute__((weak, alias("Default_Handler")));  // 47
void TIM5_IRQHandler()                    __attribute__((weak, alias("Default_Handler")));  // 48
void TIM6_IRQHandler()                    __attribute__((weak, alias("Default_Handler")));  // 49
void TIM7_IRQHandler()                    __attribute__((weak, alias("Default_Handler")));  // 50
void I2C1_EV_IRQHandler()                 __attribute__((weak, alias("Default_Handler")));  // 51
void I2C1_ER_IRQHandler()                 __attribute__((weak, alias("Default_Handler")));  // 52
void I2C2_EV_IRQHandler()                 __attribute__((weak, alias("Default_Handler")));  // 53
void I2C2_ER_IRQHandler()                 __attribute__((weak, alias("Default_Handler")));  // 54
void SPI1_IRQHandler()                    __attribute__((weak, alias("Default_Handler")));  // 55
void SPI2_IRQHandler()                    __attribute__((weak, alias("Default_Handler")));  // 56
void SPI3_IRQHandler()                    __attribute__((weak, alias("Default_Handler")));  // 57
void USART1_IRQHandler()                  __attribute__((weak, alias("Default_Handler")));  // 58
void USART2_IRQHandler()                  __attribute__((weak, alias("Default_Handler")));  // 59
void USART3_IRQHandler()                  __attribute__((weak, alias("Default_Handler")));  // 60
void UART4_IRQHandler()                   __attribute__((weak, alias("Default_Handler")));  // 61
void UART5_IRQHandler()                   __attribute__((weak, alias("Default_Handler")));  // 62
void LPUART1_IRQHandler()                 __attribute__((weak, alias("Default_Handler")));  // 63
void LPTIM1_IRQHandler()                  __attribute__((weak, alias("Default_Handler")));  // 64
void TIM8_BRK_IRQHandler()                __attribute__((weak, alias("Default_Handler")));  // 65
void TIM8_UP_IRQHandler()                 __attribute__((weak, alias("Default_Handler")));  // 66
void TIM8_TRG_COM_IRQHandler()            __attribute__((weak, alias("Default_Handler")));  // 67
void TIM8_CC_IRQHandler()                 __attribute__((weak, alias("Default_Handler")));  // 68
void ADC2_IRQHandler()                    __attribute__((weak, alias("Default_Handler")));  // 69
void LPTIM2_IRQHandler()                  __attribute__((weak, alias("Default_Handler")));  // 70
void TIM15_IRQHandler()                   __attribute__((weak, alias("Default_Handler")));  // 71
void USB_DRD_FS_IRQHandler()              __attribute__((weak, alias("Default_Handler")));  // 74
void CRS_IRQHandler()                     __attribute__((weak, alias("Default_Handler")));  // 75
void UCPD1_IRQHandler()                   __attribute__((weak, alias("Default_Handler")));  // 76
void FMC_IRQHandler()                     __attribute__((weak, alias("Default_Handler")));  // 77
void OCTOSPI1_IRQHandler()                __attribute__((weak, alias("Default_Handler")));  // 78
void SDMMC1_IRQHandler()                  __attribute__((weak, alias("Default_Handler")));  // 79
void I2C3_EV_IRQHandler()                 __attribute__((weak, alias("Default_Handler")));  // 80
void I2C3_ER_IRQHandler()                 __attribute__((weak, alias("Default_Handler")));  // 81
void SPI4_IRQHandler()                    __attribute__((weak, alias("Default_Handler")));  // 82
void USART6_IRQHandler()                  __attribute__((weak, alias("Default_Handler")));  // 85
void GPDMA2_Channel0_IRQHandler()         __attribute__((weak, alias("Default_Handler")));  // 90
void GPDMA2_Channel1_IRQHandler()         __attribute__((weak, alias("Default_Handler")));  // 91
void GPDMA2_Channel2_IRQHandler()         __attribute__((weak, alias("Default_Handler")));  // 92
void GPDMA2_Channel3_IRQHandler()         __attribute__((weak, alias("Default_Handler")));  // 93
void GPDMA2_Channel4_IRQHandler()         __attribute__((weak, alias("Default_Handler")));  // 94
void GPDMA2_Channel5_IRQHandler()         __attribute__((weak, alias("Default_Handler")));  // 95
void GPDMA2_Channel6_IRQHandler()         __attribute__((weak, alias("Default_Handler")));  // 96
void GPDMA2_Channel7_IRQHandler()         __attribute__((weak, alias("Default_Handler")));  // 97
void FPU_IRQHandler()                     __attribute__((weak, alias("Default_Handler")));  // 103
void ICACHE_IRQHandler()                  __attribute__((weak, alias("Default_Handler")));  // 104
void DCACHE1_IRQHandler()                 __attribute__((weak, alias("Default_Handler")));  // 105
void DCMI_PSSI_IRQHandler()               __attribute__((weak, alias("Default_Handler")));  // 108
void FDCAN2_IT0_IRQHandler()              __attribute__((weak, alias("Default_Handler")));  // 109
void FDCAN2_IT1_IRQHandler()              __attribute__((weak, alias("Default_Handler")));  // 110
void DTS_IRQHandler()                     __attribute__((weak, alias("Default_Handler")));  // 113
void RNG_IRQHandler()                     __attribute__((weak, alias("Default_Handler")));  // 114
void HASH_IRQHandler()                    __attribute__((weak, alias("Default_Handler")));  // 117
void PKA_IRQHandler()                     __attribute__((weak, alias("Default_Handler")));  // 118
void CEC_IRQHandler()                     __attribute__((weak, alias("Default_Handler")));  // 119
void TIM12_IRQHandler()                   __attribute__((weak, alias("Default_Handler")));  // 120
void I3C1_EV_IRQHandler()                 __attribute__((weak, alias("Default_Handler")));  // 123
void I3C1_ER_IRQHandler()                 __attribute__((weak, alias("Default_Handler")));  // 124
void I3C2_EV_IRQHandler()                 __attribute__((weak, alias("Default_Handler")));  // 131
void I3C2_ER_IRQHandler()                 __attribute__((weak, alias("Default_Handler")));  // 132

}  // extern "C"

using Handler = void (*)();

// The table: placed by the linker script at the start of flash.
__attribute__((section(".vectors"), used))
constexpr Handler vector_table[16 + 133] = {
    __stack_top,                               // 0: initial SP
    Reset_Handler,                             // 1: reset
    NMI_Handler,                               // 2
    HardFault_Handler,                         // 3
    MemManage_Handler,                         // 4
    BusFault_Handler,                          // 5
    UsageFault_Handler,                        // 6
    SecureFault_Handler,                       // 7
    nullptr, nullptr, nullptr,                 // 8..10 reserved
    SVC_Handler,                               // 11
    DebugMon_Handler,                          // 12
    nullptr,                                   // 13 reserved
    PendSV_Handler,                            // 14
    SysTick_Handler,                           // 15
    // Peripheral lines 0..132:
    WWDG_IRQHandler, PVD_AVD_IRQHandler, RTC_IRQHandler, RTC_S_IRQHandler,  // 0..3
    TAMP_IRQHandler, RAMCFG_IRQHandler, FLASH_IRQHandler, FLASH_S_IRQHandler,  // 4..7
    GTZC_IRQHandler, RCC_IRQHandler, RCC_S_IRQHandler, EXTI0_IRQHandler,  // 8..11
    EXTI1_IRQHandler, EXTI2_IRQHandler, EXTI3_IRQHandler, EXTI4_IRQHandler,  // 12..15
    EXTI5_IRQHandler, EXTI6_IRQHandler, EXTI7_IRQHandler, EXTI8_IRQHandler,  // 16..19
    EXTI9_IRQHandler, EXTI10_IRQHandler, EXTI11_IRQHandler, EXTI12_IRQHandler,  // 20..23
    EXTI13_IRQHandler, EXTI14_IRQHandler, EXTI15_IRQHandler, GPDMA1_Channel0_IRQHandler,  // 24..27
    GPDMA1_Channel1_IRQHandler, GPDMA1_Channel2_IRQHandler, GPDMA1_Channel3_IRQHandler, GPDMA1_Channel4_IRQHandler,  // 28..31
    GPDMA1_Channel5_IRQHandler, GPDMA1_Channel6_IRQHandler, GPDMA1_Channel7_IRQHandler, IWDG_IRQHandler,  // 32..35
    nullptr, ADC1_IRQHandler, DAC1_IRQHandler, FDCAN1_IT0_IRQHandler,  // 36..39
    FDCAN1_IT1_IRQHandler, TIM1_BRK_IRQHandler, TIM1_UP_IRQHandler, TIM1_TRG_COM_IRQHandler,  // 40..43
    TIM1_CC_IRQHandler, TIM2_IRQHandler, TIM3_IRQHandler, TIM4_IRQHandler,  // 44..47
    TIM5_IRQHandler, TIM6_IRQHandler, TIM7_IRQHandler, I2C1_EV_IRQHandler,  // 48..51
    I2C1_ER_IRQHandler, I2C2_EV_IRQHandler, I2C2_ER_IRQHandler, SPI1_IRQHandler,  // 52..55
    SPI2_IRQHandler, SPI3_IRQHandler, USART1_IRQHandler, USART2_IRQHandler,  // 56..59
    USART3_IRQHandler, UART4_IRQHandler, UART5_IRQHandler, LPUART1_IRQHandler,  // 60..63
    LPTIM1_IRQHandler, TIM8_BRK_IRQHandler, TIM8_UP_IRQHandler, TIM8_TRG_COM_IRQHandler,  // 64..67
    TIM8_CC_IRQHandler, ADC2_IRQHandler, LPTIM2_IRQHandler, TIM15_IRQHandler,  // 68..71
    nullptr, nullptr, USB_DRD_FS_IRQHandler, CRS_IRQHandler,  // 72..75
    UCPD1_IRQHandler, FMC_IRQHandler, OCTOSPI1_IRQHandler, SDMMC1_IRQHandler,  // 76..79
    I2C3_EV_IRQHandler, I2C3_ER_IRQHandler, SPI4_IRQHandler, nullptr,  // 80..83
    nullptr, USART6_IRQHandler, nullptr, nullptr,  // 84..87
    nullptr, nullptr, GPDMA2_Channel0_IRQHandler, GPDMA2_Channel1_IRQHandler,  // 88..91
    GPDMA2_Channel2_IRQHandler, GPDMA2_Channel3_IRQHandler, GPDMA2_Channel4_IRQHandler, GPDMA2_Channel5_IRQHandler,  // 92..95
    GPDMA2_Channel6_IRQHandler, GPDMA2_Channel7_IRQHandler, nullptr, nullptr,  // 96..99
    nullptr, nullptr, nullptr, FPU_IRQHandler,  // 100..103
    ICACHE_IRQHandler, DCACHE1_IRQHandler, nullptr, nullptr,  // 104..107
    DCMI_PSSI_IRQHandler, FDCAN2_IT0_IRQHandler, FDCAN2_IT1_IRQHandler, nullptr,  // 108..111
    nullptr, DTS_IRQHandler, RNG_IRQHandler, nullptr,  // 112..115
    nullptr, HASH_IRQHandler, PKA_IRQHandler, CEC_IRQHandler,  // 116..119
    TIM12_IRQHandler, nullptr, nullptr, I3C1_EV_IRQHandler,  // 120..123
    I3C1_ER_IRQHandler, nullptr, nullptr, nullptr,  // 124..127
    nullptr, nullptr, nullptr, I3C2_EV_IRQHandler,  // 128..131
    I3C2_ER_IRQHandler,  // 132
};
