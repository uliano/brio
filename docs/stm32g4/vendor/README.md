# Vendor documents

The reference manual, data sheet, errata and core manuals the `stm32g4/`
stratum is written against. They are NOT in the repository
(`docs/*/vendor/*.pdf` is git-ignored): keep the files listed below
here (downloaded or symlinked), and cite them from code and docs by
document number and SECTION, never by page ("RM0440 7.4.4"): sections
survive revisions, pages do not.

Check the revision before trusting a local copy: ST republishes all of
them, and the errata sheet is PER PART CLASS - ES0430 covers the
STM32G471, G473, G474, G483 and G484 (category 3), while the other
categories have sheets of their own.

## STM32G4 (`brio/stm32g4/`)

One die on the bench: the STM32G474CEU6 (DBGMCU_IDCODE DEV_ID 0x469,
category 3, REV_ID 0x2003, revision X) in the UFQFPN48.

| Document | Number / revision of record | File name here | Notes |
|----------|-----------------------------|----------------|-------|
| STM32G4 series reference manual | **RM0440 Rev 9** | `rm0440.pdf` | one manual for categories 2, 3 and 4 (the G431/G441, the G471/G473/G474/G483/G484, the G491/G4A1); the G411, G414 and GBK1CB are not in it, and the stratum refuses every clock but the reset state on them. Chapters 40 and 41 the USART and the LPUART; chapter 42 the SPI and the I2S, with table 93 (13.3.2) their DMAMUX requests; chapters 37 and 38 the RTC and the TAMP, with tables 100 and 101 their vectors and EXTI lines. Chapter 3 is category 3's flash (3.3.3 table 9, the wait states; 3.3.4 the fetch aids); 6.1.5 the ranges; 7.2 and 7.4 the RCC; 47.6.1 DBGMCU_IDCODE; 48.1 to 48.3 the unique ID, the flash size and the package. 7.2.4's prose gives PLLM 1..8 where the register (7.4.4) gives 1..16: the register is followed |
| STM32G474xB/xC/xE data sheet | **DS12288 Rev 6** | `ds12288.pdf` | the STM32G474's alone: the other parts' data sheets were not read, and the stratum refuses an HSE root and the PLL on them; table 12 the pinout of every package, table 13 the alternate functions (the text extraction garbles the cells of PA4, PB7 and PB8: read those on the rendered page), tables 39 to 46 the oscillators and the PLL (table 43 and figure 23, the HSI16 at 30 degrees and its characterised envelope over temperature), table 56 the output speeds |
| STM32G471xx/473xx/474xx/483xx/484xx device errata | **ES0430 Rev 10** | `es0430.pdf` | REV_ID 0x2000 = B, 0x2001 = Z, 0x2002 = Y, 0x2003 = X; the core's items 2.1.1 to 2.1.3 and the system's 2.2.1 to 2.2.9 are inventoried in platform.md ("The errata"), the timers' 2.12.x in clock.md, 2.16.x and 2.17.1 (the USART and the LPUART) in usart.md |
| STM32 Cortex-M4 MCUs and MPUs programming manual | **PM0214 Rev 10** | `pm0214.pdf` | the core as ST integrates it: the NVIC, SysTick, SCR, the FPU |
| Arm Cortex-M4 Processor Technical Reference Manual, r0p1 (the core ES0430 names) | **Arm 100166_0001_00** | `arm_100166_cortex_m4_r0p1_trm.pdf` | 3.3.1 and table 3-1: the instruction timings (P a pipeline refill of 1 to 3, B a barrier's cycles, W a wait's) the suite's cost bounds are derived from (PM0214 gives none); 3.9.2 the exception entry's 12 cycles and return's 10 (27 with a floating-point frame) |
| NDK crystal units catalog, the NX3215SA page | **2003D_NX3215SA_e** | `ndk_crystal_units_catalog.pdf` | the board's LSE crystal (the schematic names the NX3215SA): +-20 ppm at 25 +- 3 degrees, turnover 25 +- 5 degrees, at most -0.04 ppm per degree squared, CL 6, 9 or 12.5 pF, C0 1.0 pF typical; no motional capacitance. The file is NDK's catalog as Digi-Key serves it |

Canonical URLs (redirect to the current revision):
`https://www.st.com/resource/en/reference_manual/rm0440-stm32g4-series-advanced-armbased-32bit-mcus-stmicroelectronics.pdf`,
`https://www.st.com/resource/en/datasheet/stm32g474ce.pdf`,
`https://www.st.com/resource/en/errata_sheet/es0430-stm32g471xx473xx474xx483xx484xx-device-errata-stmicroelectronics.pdf`,
`https://www.st.com/resource/en/programming_manual/pm0214-stm32-cortexm4-mcus-and-mpus-programming-manual-stmicroelectronics.pdf`.

The WeAct board's own documents (the schematic) are in WeAct's
repository WeActStudio.STM32G474CoreBoard on GitHub.

## Device headers + SVD: vendored in the repo

- `third_party/cmsis-device-g4/` - the `Include/` tree of
  STMicroelectronics' **cmsis-device-g4 v1.2.6** (every STM32G4 part:
  `stm32g4xx.h` is the umbrella that dispatches on `-DSTM32G474xx`,
  `stm32g474xx.h` the header of record for register names on the bench
  chip). When the reference manual and the header disagree on a name,
  the header wins in code and the manual's section is quoted in the
  comment; where they disagree on a VALUE (SYSCFG_EXTICR's field mask,
  EXTI_IMR2's), the manual wins - no code of the stratum reads either
  yet. ST's startup templates are NOT vendored; the crt cites them for
  the handler NAMES only (`stm32g4/src/glue/`).
- `third_party/cmsis-core/` - the CMSIS-Core headers the device header
  includes (ARM CMSIS_5 5.9.0), shared with the other Arm strata.
- `stm32g4/svd/STM32G474.svd` - ST's SVD (version 2.9) for the debug
  Peripheral Viewer, Apache-2.0, from the modm-io/cmsis-svd-stm32 mirror
  of ST's archive at commit e79021ac. ASCII as shipped, re-parsed as
  XML: 83 peripherals.
