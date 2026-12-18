# cmsis-device-g4 (vendored)

The `Include/` tree of STMicroelectronics' **cmsis-device-g4** at tag
**v1.2.6** (https://github.com/STMicroelectronics/cmsis-device-g4,
Apache-2.0 - see LICENSE.md): the CMSIS device headers for every
STM32G4 part (`stm32g4xx.h` is the umbrella that dispatches on the
`STM32G474xx`-style device define, `system_stm32g4xx.h` the small
declaration header the device headers include). Vendored so a fresh
clone builds, exactly like `third_party/cmsis-device-f4/`:
arm-none-eabi-gcc ships no device headers.

The whole family is here as shipped: the G431/G441, the G471/G473/G474
and G483/G484, the G491/G4A1, the G411xB/G411xC/G414 and the GBK1CB.
The device headers include `core_cm4.h`, which comes from
`third_party/cmsis-core/` (ARM CMSIS_5 5.9.0), shared with the other
Arm strata.

NOT vendored: `Source/Templates/` (ST's startup files and
`system_stm32g4xx.c`). brio writes its own crt and cites ST's startup
files for the handler names only.
