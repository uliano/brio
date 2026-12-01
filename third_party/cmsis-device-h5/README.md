# cmsis-device-h5 (vendored)

The `Include/` tree of STMicroelectronics' **cmsis-device-h5** at tag
**v1.7.0** (https://github.com/STMicroelectronics/cmsis-device-h5,
Apache-2.0 - see LICENSE.md): the CMSIS device headers for every
STM32H5 part (`stm32h5xx.h` is the umbrella that dispatches on the
`STM32H562xx`-style device define, `system_stm32h5xx.h` the small
declaration header the device headers include, `partition_*.h` and
`Templates/` the TrustZone partition templates). Vendored so a fresh
clone builds, exactly like `third_party/cmsis-device-f4/`:
arm-none-eabi-gcc ships no device headers.

The whole family is here, from the H503 to the H5F5, as shipped. The
device headers include `core_cm33.h`, which comes from
`third_party/cmsis-core/` (ARM CMSIS_5 5.9.0), shared with the other
Arm strata.

NOT vendored: `Source/Templates/` (ST's startup files and
`system_stm32h5xx.c`). brio writes its own crt and cites ST's startup
files for the handler names only.
