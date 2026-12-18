// startup_stm32g474.cpp - vector table + reset path for the STM32G474,
// compiled into EVERY image of this project built for that part
// (stm32g4_add_app() lists it alongside the app's own source). No ST
// startup template, no SystemInit, no SystemCoreClock: this file and the
// part's ld/ script are the whole crt.
//
// The app-binds-the-vector rule, ARM edition: every handler below is a
// WEAK alias for Default_Handler (a spin), and an app binds a vector by
// defining the strong symbol itself -
//
//   extern "C" void SysTick_Handler() { brio::Ticker::tick(); }
//   extern "C" void USART2_IRQHandler() { (void)Serial::isr(); }
//
// THE TABLE IS THE DEVICE HEADER'S. stm32g474xx.h's IRQn list has 102
// positions, 0 (WWDG) to 101 (FMAC), and each line it declares gets the
// name <enumerator without _IRQn>_IRQHandler - the spelling of ST's own
// startup file (cmsis-device-g4 Source/Templates/gcc/startup_stm32g474xx.s,
// cited for the NAMES only and deliberately not vendored). The one
// position the header leaves out, 85, is a hole (nullptr). The core
// exceptions are ARMv7E-M's (PM0214 2.3.2). A name this table does not
// reference compiles, links, and lands in Default_Handler's silent spin.
//
// Reset_Handler does the minimum an image needs, and two things this chip
// adds:
//  - THE SRAM'S FIRST ACCESS (ES0430 2.2.6): a system reset at a critical
//    instant may leave an SRAM instance whose first access after the
//    reset, if it is a write, does not write. So before anything stores to
//    SRAM - before the first push of a stack frame - the reset path
//    touches every 32-Kbyte instance the image uses: SRAM1's second and
//    third (0x2000_8000, 0x2001_0000) and SRAM2 (0x2001_4000, where the
//    stack and the panic record live) with a read, the erratum's second
//    method; SRAM1's first (0x2000_0000) with two stores of zero, because
//    with the option bit SRAM_PE cleared a parity bit guards it (RM0440
//    2.4.1) and a read of a word never written since power-on is an NMI -
//    the erratum asks the first method there, an initialization, and the
//    second store writes whatever the first one did not; .data or .bss
//    overwrites the word next. The CCM SRAM is not touched: the image does
//    not use it (ld/stm32g474ce.ld). Reset_Handler is naked, so this runs
//    before the compiler can place a store of its own, and then calls
//    reset_body();
//  - ENABLE THE COPROCESSOR FIRST: this project builds with the hard-float
//    ABI, so the compiler may keep a float in an s register anywhere,
//    including the initializers .init_array runs; with CPACR's CP10/CP11
//    fields at their reset value (no access) the first such instruction is
//    a UsageFault. Full access is written, then DSB and ISB so the write is
//    in force before the next instruction (PM0214 4.6.1). Lazy stacking
//    (FPCCR.ASPEN/LSPEN) is left at its reset value, on.
// Then .data from flash, .bss zeroed, .init_array walked, main(). It does
// NOT touch the clock (SysClock::init() in main() owns the tree) and does
// NOT write VTOR: the core boots from the main flash aliased at 0
// (RM0440 2.6) and VTOR's reset value, 0, reads the table there. .noinit is
// neither loaded nor zeroed, so the PanicRecord breadcrumb survives a warm
// reset.
//
// HardFault gets its own weak spin rather than folding into
// Default_Handler: a BKPT with no debugger escalates here, and a distinct
// symbol makes the wreck legible in a backtrace. The configurable faults
// (MemManage, BusFault, UsageFault) are DISABLED at reset (SHCSR) and
// escalate to HardFault; they are weak aliases of Default_Handler.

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

[[noreturn, gnu::used]] void reset_body()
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

// Naked: no prologue, so no store reaches SRAM before the five accesses
// below (ES0430 2.2.6, the header above). r0 and r1 are scratch; nothing
// is live at reset.
[[noreturn, gnu::naked]] void Reset_Handler()
{
    asm volatile(
        "movs r1, #0\n\t"
        "ldr  r0, =0x20000000\n\t"
        "str  r1, [r0]\n\t"        // SRAM1, first 32 Kbyte: the parity-guarded instance, written
        "str  r1, [r0]\n\t"        // and written again: the first store may be the one that fails
        "ldr  r0, =0x20008000\n\t"
        "ldr  r1, [r0]\n\t"        // SRAM1, second 32 Kbyte: read
        "ldr  r0, =0x20010000\n\t"
        "ldr  r1, [r0]\n\t"        // SRAM1, last 16 Kbyte: read
        "ldr  r0, =0x20014000\n\t"
        "ldr  r1, [r0]\n\t"        // SRAM2: read
        "b    reset_body\n\t"
        ".ltorg");
}

// Core exceptions (CMSIS-classic spelling, the ST startup's).
void NMI_Handler()         __attribute__((weak, alias("Default_Handler")));
void MemManage_Handler()   __attribute__((weak, alias("Default_Handler")));
void BusFault_Handler()    __attribute__((weak, alias("Default_Handler")));
void UsageFault_Handler()  __attribute__((weak, alias("Default_Handler")));
void SVC_Handler()         __attribute__((weak, alias("Default_Handler")));
void DebugMon_Handler()    __attribute__((weak, alias("Default_Handler")));
void PendSV_Handler()      __attribute__((weak, alias("Default_Handler")));
void SysTick_Handler()     __attribute__((weak, alias("Default_Handler")));

// Peripheral lines, in IRQn order (stm32g474xx.h).
void WWDG_IRQHandler()                    __attribute__((weak, alias("Default_Handler")));  // 0
void PVD_PVM_IRQHandler()                 __attribute__((weak, alias("Default_Handler")));  // 1
void RTC_TAMP_LSECSS_IRQHandler()         __attribute__((weak, alias("Default_Handler")));  // 2
void RTC_WKUP_IRQHandler()                __attribute__((weak, alias("Default_Handler")));  // 3
void FLASH_IRQHandler()                   __attribute__((weak, alias("Default_Handler")));  // 4
void RCC_IRQHandler()                     __attribute__((weak, alias("Default_Handler")));  // 5
void EXTI0_IRQHandler()                   __attribute__((weak, alias("Default_Handler")));  // 6
void EXTI1_IRQHandler()                   __attribute__((weak, alias("Default_Handler")));  // 7
void EXTI2_IRQHandler()                   __attribute__((weak, alias("Default_Handler")));  // 8
void EXTI3_IRQHandler()                   __attribute__((weak, alias("Default_Handler")));  // 9
void EXTI4_IRQHandler()                   __attribute__((weak, alias("Default_Handler")));  // 10
void DMA1_Channel1_IRQHandler()           __attribute__((weak, alias("Default_Handler")));  // 11
void DMA1_Channel2_IRQHandler()           __attribute__((weak, alias("Default_Handler")));  // 12
void DMA1_Channel3_IRQHandler()           __attribute__((weak, alias("Default_Handler")));  // 13
void DMA1_Channel4_IRQHandler()           __attribute__((weak, alias("Default_Handler")));  // 14
void DMA1_Channel5_IRQHandler()           __attribute__((weak, alias("Default_Handler")));  // 15
void DMA1_Channel6_IRQHandler()           __attribute__((weak, alias("Default_Handler")));  // 16
void DMA1_Channel7_IRQHandler()           __attribute__((weak, alias("Default_Handler")));  // 17
void ADC1_2_IRQHandler()                  __attribute__((weak, alias("Default_Handler")));  // 18
void USB_HP_IRQHandler()                  __attribute__((weak, alias("Default_Handler")));  // 19
void USB_LP_IRQHandler()                  __attribute__((weak, alias("Default_Handler")));  // 20
void FDCAN1_IT0_IRQHandler()              __attribute__((weak, alias("Default_Handler")));  // 21
void FDCAN1_IT1_IRQHandler()              __attribute__((weak, alias("Default_Handler")));  // 22
void EXTI9_5_IRQHandler()                 __attribute__((weak, alias("Default_Handler")));  // 23
void TIM1_BRK_TIM15_IRQHandler()          __attribute__((weak, alias("Default_Handler")));  // 24
void TIM1_UP_TIM16_IRQHandler()           __attribute__((weak, alias("Default_Handler")));  // 25
void TIM1_TRG_COM_TIM17_IRQHandler()      __attribute__((weak, alias("Default_Handler")));  // 26
void TIM1_CC_IRQHandler()                 __attribute__((weak, alias("Default_Handler")));  // 27
void TIM2_IRQHandler()                    __attribute__((weak, alias("Default_Handler")));  // 28
void TIM3_IRQHandler()                    __attribute__((weak, alias("Default_Handler")));  // 29
void TIM4_IRQHandler()                    __attribute__((weak, alias("Default_Handler")));  // 30
void I2C1_EV_IRQHandler()                 __attribute__((weak, alias("Default_Handler")));  // 31
void I2C1_ER_IRQHandler()                 __attribute__((weak, alias("Default_Handler")));  // 32
void I2C2_EV_IRQHandler()                 __attribute__((weak, alias("Default_Handler")));  // 33
void I2C2_ER_IRQHandler()                 __attribute__((weak, alias("Default_Handler")));  // 34
void SPI1_IRQHandler()                    __attribute__((weak, alias("Default_Handler")));  // 35
void SPI2_IRQHandler()                    __attribute__((weak, alias("Default_Handler")));  // 36
void USART1_IRQHandler()                  __attribute__((weak, alias("Default_Handler")));  // 37
void USART2_IRQHandler()                  __attribute__((weak, alias("Default_Handler")));  // 38
void USART3_IRQHandler()                  __attribute__((weak, alias("Default_Handler")));  // 39
void EXTI15_10_IRQHandler()               __attribute__((weak, alias("Default_Handler")));  // 40
void RTC_Alarm_IRQHandler()               __attribute__((weak, alias("Default_Handler")));  // 41
void USBWakeUp_IRQHandler()               __attribute__((weak, alias("Default_Handler")));  // 42
void TIM8_BRK_IRQHandler()                __attribute__((weak, alias("Default_Handler")));  // 43
void TIM8_UP_IRQHandler()                 __attribute__((weak, alias("Default_Handler")));  // 44
void TIM8_TRG_COM_IRQHandler()            __attribute__((weak, alias("Default_Handler")));  // 45
void TIM8_CC_IRQHandler()                 __attribute__((weak, alias("Default_Handler")));  // 46
void ADC3_IRQHandler()                    __attribute__((weak, alias("Default_Handler")));  // 47
void FMC_IRQHandler()                     __attribute__((weak, alias("Default_Handler")));  // 48
void LPTIM1_IRQHandler()                  __attribute__((weak, alias("Default_Handler")));  // 49
void TIM5_IRQHandler()                    __attribute__((weak, alias("Default_Handler")));  // 50
void SPI3_IRQHandler()                    __attribute__((weak, alias("Default_Handler")));  // 51
void UART4_IRQHandler()                   __attribute__((weak, alias("Default_Handler")));  // 52
void UART5_IRQHandler()                   __attribute__((weak, alias("Default_Handler")));  // 53
void TIM6_DAC_IRQHandler()                __attribute__((weak, alias("Default_Handler")));  // 54
void TIM7_DAC_IRQHandler()                __attribute__((weak, alias("Default_Handler")));  // 55
void DMA2_Channel1_IRQHandler()           __attribute__((weak, alias("Default_Handler")));  // 56
void DMA2_Channel2_IRQHandler()           __attribute__((weak, alias("Default_Handler")));  // 57
void DMA2_Channel3_IRQHandler()           __attribute__((weak, alias("Default_Handler")));  // 58
void DMA2_Channel4_IRQHandler()           __attribute__((weak, alias("Default_Handler")));  // 59
void DMA2_Channel5_IRQHandler()           __attribute__((weak, alias("Default_Handler")));  // 60
void ADC4_IRQHandler()                    __attribute__((weak, alias("Default_Handler")));  // 61
void ADC5_IRQHandler()                    __attribute__((weak, alias("Default_Handler")));  // 62
void UCPD1_IRQHandler()                   __attribute__((weak, alias("Default_Handler")));  // 63
void COMP1_2_3_IRQHandler()               __attribute__((weak, alias("Default_Handler")));  // 64
void COMP4_5_6_IRQHandler()               __attribute__((weak, alias("Default_Handler")));  // 65
void COMP7_IRQHandler()                   __attribute__((weak, alias("Default_Handler")));  // 66
void HRTIM1_Master_IRQHandler()           __attribute__((weak, alias("Default_Handler")));  // 67
void HRTIM1_TIMA_IRQHandler()             __attribute__((weak, alias("Default_Handler")));  // 68
void HRTIM1_TIMB_IRQHandler()             __attribute__((weak, alias("Default_Handler")));  // 69
void HRTIM1_TIMC_IRQHandler()             __attribute__((weak, alias("Default_Handler")));  // 70
void HRTIM1_TIMD_IRQHandler()             __attribute__((weak, alias("Default_Handler")));  // 71
void HRTIM1_TIME_IRQHandler()             __attribute__((weak, alias("Default_Handler")));  // 72
void HRTIM1_FLT_IRQHandler()              __attribute__((weak, alias("Default_Handler")));  // 73
void HRTIM1_TIMF_IRQHandler()             __attribute__((weak, alias("Default_Handler")));  // 74
void CRS_IRQHandler()                     __attribute__((weak, alias("Default_Handler")));  // 75
void SAI1_IRQHandler()                    __attribute__((weak, alias("Default_Handler")));  // 76
void TIM20_BRK_IRQHandler()               __attribute__((weak, alias("Default_Handler")));  // 77
void TIM20_UP_IRQHandler()                __attribute__((weak, alias("Default_Handler")));  // 78
void TIM20_TRG_COM_IRQHandler()           __attribute__((weak, alias("Default_Handler")));  // 79
void TIM20_CC_IRQHandler()                __attribute__((weak, alias("Default_Handler")));  // 80
void FPU_IRQHandler()                     __attribute__((weak, alias("Default_Handler")));  // 81
void I2C4_EV_IRQHandler()                 __attribute__((weak, alias("Default_Handler")));  // 82
void I2C4_ER_IRQHandler()                 __attribute__((weak, alias("Default_Handler")));  // 83
void SPI4_IRQHandler()                    __attribute__((weak, alias("Default_Handler")));  // 84
void FDCAN2_IT0_IRQHandler()              __attribute__((weak, alias("Default_Handler")));  // 86
void FDCAN2_IT1_IRQHandler()              __attribute__((weak, alias("Default_Handler")));  // 87
void FDCAN3_IT0_IRQHandler()              __attribute__((weak, alias("Default_Handler")));  // 88
void FDCAN3_IT1_IRQHandler()              __attribute__((weak, alias("Default_Handler")));  // 89
void RNG_IRQHandler()                     __attribute__((weak, alias("Default_Handler")));  // 90
void LPUART1_IRQHandler()                 __attribute__((weak, alias("Default_Handler")));  // 91
void I2C3_EV_IRQHandler()                 __attribute__((weak, alias("Default_Handler")));  // 92
void I2C3_ER_IRQHandler()                 __attribute__((weak, alias("Default_Handler")));  // 93
void DMAMUX_OVR_IRQHandler()              __attribute__((weak, alias("Default_Handler")));  // 94
void QUADSPI_IRQHandler()                 __attribute__((weak, alias("Default_Handler")));  // 95
void DMA1_Channel8_IRQHandler()           __attribute__((weak, alias("Default_Handler")));  // 96
void DMA2_Channel6_IRQHandler()           __attribute__((weak, alias("Default_Handler")));  // 97
void DMA2_Channel7_IRQHandler()           __attribute__((weak, alias("Default_Handler")));  // 98
void DMA2_Channel8_IRQHandler()           __attribute__((weak, alias("Default_Handler")));  // 99
void CORDIC_IRQHandler()                  __attribute__((weak, alias("Default_Handler")));  // 100
void FMAC_IRQHandler()                    __attribute__((weak, alias("Default_Handler")));  // 101

}  // extern "C"

using Handler = void (*)();

// The table: placed by the linker script at the start of flash.
__attribute__((section(".vectors"), used))
constexpr Handler vector_table[16 + 102] = {
    __stack_top,                               // 0: initial SP
    Reset_Handler,                             // 1: reset
    NMI_Handler,                               // 2
    HardFault_Handler,                         // 3
    MemManage_Handler,                         // 4
    BusFault_Handler,                          // 5
    UsageFault_Handler,                        // 6
    nullptr, nullptr, nullptr, nullptr,        // 7..10 reserved
    SVC_Handler,                               // 11
    DebugMon_Handler,                          // 12
    nullptr,                                   // 13 reserved
    PendSV_Handler,                            // 14
    SysTick_Handler,                           // 15
    // Peripheral lines 0..101:
    WWDG_IRQHandler, PVD_PVM_IRQHandler, RTC_TAMP_LSECSS_IRQHandler, RTC_WKUP_IRQHandler,  // 0..3
    FLASH_IRQHandler, RCC_IRQHandler, EXTI0_IRQHandler, EXTI1_IRQHandler,  // 4..7
    EXTI2_IRQHandler, EXTI3_IRQHandler, EXTI4_IRQHandler, DMA1_Channel1_IRQHandler,  // 8..11
    DMA1_Channel2_IRQHandler, DMA1_Channel3_IRQHandler, DMA1_Channel4_IRQHandler, DMA1_Channel5_IRQHandler,  // 12..15
    DMA1_Channel6_IRQHandler, DMA1_Channel7_IRQHandler, ADC1_2_IRQHandler, USB_HP_IRQHandler,  // 16..19
    USB_LP_IRQHandler, FDCAN1_IT0_IRQHandler, FDCAN1_IT1_IRQHandler, EXTI9_5_IRQHandler,  // 20..23
    TIM1_BRK_TIM15_IRQHandler, TIM1_UP_TIM16_IRQHandler, TIM1_TRG_COM_TIM17_IRQHandler, TIM1_CC_IRQHandler,  // 24..27
    TIM2_IRQHandler, TIM3_IRQHandler, TIM4_IRQHandler, I2C1_EV_IRQHandler,  // 28..31
    I2C1_ER_IRQHandler, I2C2_EV_IRQHandler, I2C2_ER_IRQHandler, SPI1_IRQHandler,  // 32..35
    SPI2_IRQHandler, USART1_IRQHandler, USART2_IRQHandler, USART3_IRQHandler,  // 36..39
    EXTI15_10_IRQHandler, RTC_Alarm_IRQHandler, USBWakeUp_IRQHandler, TIM8_BRK_IRQHandler,  // 40..43
    TIM8_UP_IRQHandler, TIM8_TRG_COM_IRQHandler, TIM8_CC_IRQHandler, ADC3_IRQHandler,  // 44..47
    FMC_IRQHandler, LPTIM1_IRQHandler, TIM5_IRQHandler, SPI3_IRQHandler,  // 48..51
    UART4_IRQHandler, UART5_IRQHandler, TIM6_DAC_IRQHandler, TIM7_DAC_IRQHandler,  // 52..55
    DMA2_Channel1_IRQHandler, DMA2_Channel2_IRQHandler, DMA2_Channel3_IRQHandler, DMA2_Channel4_IRQHandler,  // 56..59
    DMA2_Channel5_IRQHandler, ADC4_IRQHandler, ADC5_IRQHandler, UCPD1_IRQHandler,  // 60..63
    COMP1_2_3_IRQHandler, COMP4_5_6_IRQHandler, COMP7_IRQHandler, HRTIM1_Master_IRQHandler,  // 64..67
    HRTIM1_TIMA_IRQHandler, HRTIM1_TIMB_IRQHandler, HRTIM1_TIMC_IRQHandler, HRTIM1_TIMD_IRQHandler,  // 68..71
    HRTIM1_TIME_IRQHandler, HRTIM1_FLT_IRQHandler, HRTIM1_TIMF_IRQHandler, CRS_IRQHandler,  // 72..75
    SAI1_IRQHandler, TIM20_BRK_IRQHandler, TIM20_UP_IRQHandler, TIM20_TRG_COM_IRQHandler,  // 76..79
    TIM20_CC_IRQHandler, FPU_IRQHandler, I2C4_EV_IRQHandler, I2C4_ER_IRQHandler,  // 80..83
    SPI4_IRQHandler, nullptr, FDCAN2_IT0_IRQHandler, FDCAN2_IT1_IRQHandler,  // 84..87
    FDCAN3_IT0_IRQHandler, FDCAN3_IT1_IRQHandler, RNG_IRQHandler, LPUART1_IRQHandler,  // 88..91
    I2C3_EV_IRQHandler, I2C3_ER_IRQHandler, DMAMUX_OVR_IRQHandler, QUADSPI_IRQHandler,  // 92..95
    DMA1_Channel8_IRQHandler, DMA2_Channel6_IRQHandler, DMA2_Channel7_IRQHandler, DMA2_Channel8_IRQHandler,  // 96..99
    CORDIC_IRQHandler, FMAC_IRQHandler,  // 100..101
};
