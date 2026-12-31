# Vendor documents

The reference manual, datasheet, errata and core manuals the `stm32h5/`
stratum is written against. They are NOT in the repository
(`docs/*/vendor/*.pdf` is git-ignored): keep the files listed below
here (downloaded or symlinked), and cite them from code and docs by
document number and SECTION, never by page ("RM0481 7.3.2"): sections
survive revisions, pages do not.

Check the revision before trusting a local copy: ST republishes all of
them, and the errata sheet is PER PART CLASS - ES0565 covers the
STM32H562, H563 and H573, while the H523/H533 (ES0621) and the H503
have sheets of their own.

## STM32H5 (`brio/stm32h5/`)

Two die classes on the bench: the STM32H562 (DBGMCU_IDCODE DEV_ID
0x484, shared with the H563 and H573) in two packages, and the STM32H523
(DEV_ID 0x478, shared with the H533) in the LQFP48.

| Document | Number / revision of record | File name here | Notes |
|----------|-----------------------------|----------------|-------|
| STM32H523/533, H543/553, H562, H563/573 reference manual | **RM0481 Rev 6** | `rm0481.pdf` | one manual for every H5 class but the H503 (RM0492); 67.3 is the package data register (PKG[5:0]: 000000 LQFP64 and WLCSP63, 000010 LQFP100, 000101 LQFP48) |
| STM32H562xx/H563xx datasheet | **DS14258 Rev 6** | `ds14258.pdf` | one datasheet for the H562 and H563: pinout, alternate-function tables, electrical characteristics |
| STM32H523xx datasheet | **DS14540 Rev 3** | `ds14540.pdf` | the STM32H523 alone (the H533 has a data sheet of its own, not read): 4.1 the packages (the LQFP48 bonds 35 GPIO pads: port A whole, port B without PB9 and PB11, PC13..PC15, PH0, PH1), tables 14 and 15 the alternate functions, table 19 the regulator's scales, table 42 the HSI48's trimming step (the CRS's), tables 46 and 47 the PLL windows - the electrical tables brio reads are DS14258's figures, number for number |
| STM32H523xx/533xx device errata | **ES0621 Rev 3** | `es0621.pdf` | table 2: REV_ID 0x1000 = A, the one revision; most items are ES0565's under other numbers (the stratum's comments cite both), new here 2.9.2 (OCREF_CLR in the combined PWM modes, enforced by `tim.hpp`) and 2.12.2 (the RTC's shadow registers, [../rtc.md](../rtc.md)); no item limits VOS1 or VOS2 |
| STM32H543xx/553xx device errata | **ES0683 Rev 1** | `es0683.pdf` | read for the RTC and the TAMP, 2.10.1 to 2.10.4 ([../rtc.md](../rtc.md)), and for the FDCAN ([../fdcan.md](../fdcan.md)); no such part on the bench |
| STM32H562xx/563xx/573xx device errata | **ES0565 Rev 9** | `es0565.pdf` | table 2: REV_ID 0x1000 = A, 0x1001 = Z, 0x1007 = X, 0x100F = W and 4; 2.2.22 (1 MB parts configured as 2 MB before date code week 35/2023, told apart by the byte at 0x0BF9FAFE: 0xE4 affected, 0xE5 correct; what it means for an upload is [../README.md](../README.md)'s, "Upload") |
| STM32 Cortex-M33 MCUs and MPUs programming manual | **PM0264 Rev 8** | `pm0264.pdf` | the core as ST integrates it: the NVIC, SysTick, the MPU, the SAU, the FPU |
| Arm Cortex-M33 Processor Technical Reference Manual | Arm 100230, revision r1p0, issue 08 | `arm_cortex_m33_trm_100230_08_en.pdf` | the bench parts report r0p4 in CPUID (OpenOCD prints it at every attach, on both boards): a timing or feature statement taken from this r1p0 issue is checked against the r0p4 it runs on |
| ARM Cortex-M Programming Guide to Memory Barrier Instructions (application note 321) | ARM DAI 0321A | - | 3.3, 4.5 and 4.6: the DSB and ISB after an NVIC enable whose pended interrupt the next instructions rely on, and after a disable no interrupt may follow (`cortexm/nvic.hpp`, the USB block's `LineGuard`) |
| Getting started with STM32H5 MCU hardware development | **AN5711 Rev 5** | `an5711.pdf` | supplies, reset, clocks, boot configuration, debug connector |

Canonical URLs (redirect to the current revision):
`https://www.st.com/resource/en/reference_manual/rm0481-stm32h523533xx-stm32h543553xx-stm32h562xx-and-stm32h563573xx-armbased-32bit-mcus-stmicroelectronics.pdf`,
`https://www.st.com/resource/en/errata_sheet/es0565-stm32h562xx563xx573xx-device-errata-stmicroelectronics.pdf`,
`https://www.st.com/resource/en/datasheet/stm32h562rg.pdf`,
`https://www.st.com/resource/en/programming_manual/pm0264-stm32-cortexm33-mcus-and-mpus-programming-manual-stmicroelectronics.pdf`.

The WeAct boards' own documents (schematics, board outlines) are in
WeAct's repositories, WeActStudio.STM32H5_64Pin_CoreBoard and
WeActStudio.STM32H5_100Pin_CoreBoard on GitHub, and the 48-pin board's
WeAct STM32H5x3Cx core board V1.0 schematic; the probe's is
WeActStudio.MiniDebugger.

## Device headers + SVD: vendored in the repo

- `third_party/cmsis-device-h5/` - the `Include/` tree of
  STMicroelectronics' **cmsis-device-h5 v1.7.0** (every STM32H5 part:
  `stm32h5xx.h` is the umbrella that dispatches on `-DSTM32H562xx`,
  `stm32h562xx.h` the header of record for register names on the bench
  chips). When the reference manual and the header disagree on a name,
  the header wins in code and the manual's section is quoted in the
  comment.
- `third_party/cmsis-core/` - the CMSIS-Core headers the device header
  includes (ARM CMSIS_5 5.9.0), shared with the other Arm strata;
  `core_cm33.h` was already in the set.
- `stm32h5/svd/STM32H562.svd` - ST's SVD (version 1.8, ST's STM32H5
  archive v2.0) for the debug Peripheral Viewer, Apache-2.0, from the
  modm-io/cmsis-svd-stm32 mirror of ST's archive at commit c97f752f.
  ASCII as shipped, re-parsed as XML: 197 peripherals.
