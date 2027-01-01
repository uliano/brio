# st-pin-data (a digest)

Which pad of an STM32 carries which signal under which alternate-function
number, and which DMA request is which peripheral's: a digest of data that
STMicroelectronics publishes, for the STM32F4, G0, G4 and H5. The test
`st_tables` (`test/st_tables/`) holds brio's own tables against it. Nothing
here is compiled into an image.

| what | from | at | licence |
|---|---|---|---|
| `pins/` | https://github.com/STMicroelectronics/STM32_open_pin_data, the data of STM32CubeMX 6.19.0 | commit `45c04599e2e0a788c5ed9b6218dc5a28a36041f7` | BSD-3-Clause, [LICENSE](LICENSE) |
| `requests/stm32g0.txt` | https://github.com/STMicroelectronics/stm32g0xx-hal-driver, `Inc/stm32g0xx_ll_dmamux.h` | tag v1.4.7 | BSD-3-Clause, [LICENSE-stm32g0xx-hal-driver.md](LICENSE-stm32g0xx-hal-driver.md) |
| `requests/stm32g4.txt` | https://github.com/STMicroelectronics/stm32g4xx-hal-driver, `Inc/stm32g4xx_hal_dma.h` and `stm32g4xx_hal_dma_ex.h` | tag v1.2.7 | BSD-3-Clause, [LICENSE-stm32g4xx-hal-driver.md](LICENSE-stm32g4xx-hal-driver.md) |
| `requests/stm32h5.txt` | https://github.com/STMicroelectronics/stm32h5xx-hal-driver, `Inc/stm32h5xx_hal_dma.h` | tag v1.7.0 | BSD-3-Clause, [LICENSE-stm32h5xx-hal-driver.md](LICENSE-stm32h5xx-hal-driver.md) |

The files are ST's facts in another shape, not ST's files. They are never
edited by hand: `digest.py` writes them, from checkouts of those repositories,
and its opening comment says how it is called. A new release of ST's data is a
new run, with the commit and the tags of the table above changed to match.

There is no `requests/stm32f4.txt`. On that family a request is a place - a
stream of a controller and one of its channels - and ST's header only numbers
the channels. The places are in the reference manuals alone, and
`test/st_tables/stm32f4_requests.txt` copies them from there.

## The format of pins/

One file for each GPIO version of ST's, which is one table of pads and
function numbers that several parts share.

    headers STM32G471xx STM32G473xx ...
    part STM32G474C(B-C-E)Tx STM32G474xx LQFP48 A=FFFF B=FFFF C=E000 F=0003 G=0400 VREF+
    PA0 1 TIM2_CH1
    PA0 + ADC1_IN1
    PE2 5 SPI4_SCK STM32G471xx STM32G473xx STM32G474xx

- `headers`: the device headers of the parts the file covers.
- `part`: a part's name in ST's data, its device header, its package, one mask
  for each port with a bit for each pad the package bonds, and the name of the
  pin that brings out the analog reference where there is one.
- A cell: the pad, the function's number, the signal. `+` stands for the number
  of an ADDITIONAL function, one the pad has in analog mode or by a bit of the
  peripheral's, with no number of its own. Headers after the signal say that
  the cell is theirs alone; without them it is every header's of the file.

What is not here: the capabilities every pad has (GPIO, and the ADC's and the
DAC's external trigger lines), and the cells that ST's file of a GPIO version
lists and no part's file does. Most of those are EVENTOUT; the others are
functions of a block no part of the version has.

## The format of requests/

`request <number> <name>` is a line of the DMAMUX or of the GPDMA, under the
name ST's driver gives it. `generator <number> <name>` is an input of the
DMAMUX's request generators (STM32G0 and G4). The header is one for the whole
family, so a line may belong to a peripheral some parts have not got.
