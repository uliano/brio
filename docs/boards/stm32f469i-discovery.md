# ST 32F469IDISCOVERY

ST's Discovery kit MB1189 with an STM32F469NIH6 (UFBGA216, 2 MB of
dual-bank flash, 320 KB of SRAM + 64 KB of CCM + 4 KB of backup SRAM),
the F469/F479 class's bench part of the `stm32f4/` stratum
([../stm32f4/README.md](../stm32f4/README.md)): the F42x/F43x's
superset, with the same FMC over a wider SDRAM, the LTDC feeding a DSI
host instead of an RGB panel, the QUADSPI, and ports up to K. The user
manual is UM1932; the display is a separate board, the MB1166, on
connector CN10. What the board offers a brio program is a DSI panel
with a touch controller, a 16 MB SDRAM and a Quad-SPI flash, each the
instrument of a chapter of the stratum, with the probe and the console
on one cable and the chip's own USB connector cabled to the host.

## The board

- **Clock**: the part boots on HSI at 16 MHz; the kernel apps run the
  8 MHz crystal X2 on HSE through the PLL to 180 MHz in over-drive,
  PCLK1 45 MHz, PCLK2 90 MHz (UM1932 4.3.1: the ST-LINK's MCO reaches
  HSE only with R35 fitted, R131 removed and SB19 closed, which is not
  the default). The 32.768 kHz crystal X3 is fitted on LSE. The USB apps
  run 168 MHz instead, the rate of this ladder whose VCO divides to the
  controller's 48 MHz (180 MHz leaves it 45).
- **Supply**: 3.3 V (the target rail reads 3.23 V through the probe).
- **LEDs** LD1 (green) on PG6, LD2 (orange) on PD4, LD3 (red) on PD5,
  LD4 (blue) on PK3, all lit when low (UM1932 4.15); **button** B2
  (blue) on PA0, reading 1 when pressed; B1 (black) is reset.
- **Console**: the on-board ST-LINK/V2-1's virtual COM port on USART3,
  PB10 (TX) / PB11 (RX) at AF7 (UM1932 4.11, the MB1189's STLK_RX and
  STLK_TX nets), at 115200 8N1; addressed by `/dev/serial/by-id`.
- **Probe**: the on-board ST-LINK/V2-1 (firmware V2J40M27), the same
  USB device as the console, on the mini-B connector CN1
  ([../probes/st-link.md](../probes/st-link.md)). The micro-AB connector
  CN13 is the F469's own USB OTG FS port (PA11/PA12, VBUS on PA9, ID on
  PA10, the STMPS2151 power switch driven by PB2 and its over-current
  flag on PB7), cabled to the host on the bench: the USB suite and the
  USB console enumerate through it.
- **Identity**: DBGMCU_IDCODE 0x10006434 (DEV_ID 0x434 = STM32F469/F479,
  REV_ID 0x1000 = silicon markings A and 1 in ES0321's table 2); the
  flash size register reads 2048 KB; the platform suite prints them at
  letter a.

## What else is on the board

Each a chapter's instrument:

- The ISSI IS42S32400F 128 Mbit SDRAM (4 M x 32 bits, 16 MB) on FMC
  SDRAM bank 1 (SDNE0/SDCKE0, 0xC0000000) over 54 pads at AF12 across
  ports C, D, E, F, G, H and I; [../stm32f4/fmc.md](../stm32f4/fmc.md)
  lists them, from the MB1189's MCU sheet.
- The 4" 800x480 DSI panel of the MB1166. Its controller is a Novatek
  NT35510, read over the link (RDID1..3 00h 80h 00h; the module's
  revision is not readable, the display board being captive over the
  main one), a command interface by its datasheet and by measurement
  (video-mode frames leave its memory untouched). The DSI suite drives
  it through the DSI host's adapted command mode at 496 Mbit/s on two
  lanes, a frame per refresh, the picture read back out of its memory.
  Its backlight is switched by the panel's own CABC output (UM1932 4.14:
  R117 fitted, the PA3 option R119 not), so WRCTRLD's BL bit is the
  switch.
- The panel's FocalTech capacitive touch controller (FOCALTECH_ID 0x11,
  the FT6x06 family, FIRMID 0x13) on I2C1 at 0x38 (PB8/PB9, the board's
  1.5 k pull-ups), its INT on PJ5 (EXTI line 5), the reset of both on
  PH7 and the tearing effect on PJ2 (AF13 to the DSI wrapper, EXTI line
  2 to the core): the I2C suite's peer. A finger's coordinates are read
  in the module's portrait frame, which sits on the display as x = ty
  and y = 479 - tx (solved from ten taps on squares shown at random
  places, 21..24 px rms).
- A 128 Mbit Micron Quad-SPI NOR flash on PF6..PF10 with PB6 as its
  select, the QUADSPI suite's instrument, found blank and carrying the
  suite's pattern in its last 4 KB since. UM1932 names the N25Q128A13;
  the JEDEC id 0x20BA18 it answers with is the MT25QL128's, its
  successor, and the MB1189's QSPI sheet names the MT25QL128ABA.
- Arduino Uno headers and the 16-pin extension connector CN12.

## Not driven yet

Each waits for a chapter the stratum has not got, and none of the three
is a suite's peer today:

- The CS43L22 audio DAC (UM1932 4.5), controlled over I2C2 (PH4/PH5,
  address 0x94, 100 kHz at most, its reset on PE2, PE3 enabling the
  headphone and loudspeaker outputs) and fed over SAI1 block A (PE4 FS,
  PE5 SCK, PE6 SD, MCLK on PG7, the MB1189's audio sheet): no SAI driver
  exists, and the codec's control port alone is the I2C document's open
  item for the third instance.
- The three MP34DT05 MEMS digital microphones (UM1932 4.6: U1, U2 and
  U6, U2 with U6 the stereo pair by default and U2 with U1 when SB17 is
  closed and SB18 opened) on one PDM line, the clock PD13 (TIM4_CH2),
  the data PD6 (I2S3_SD). The manual's DFSDM is another part's; this one
  has none, and no PDM receive path (I2S3 in its receive face plus a
  decimation filter) is written.
- The microSD socket CN9 on SDIO (UM1932 4.8: four data bits PC8..PC11,
  PC12 CLK, PD2 CMD) with its card detect on PG2, low with a card in: no
  SDIO driver exists.

## What a program meets on this board

Pads a suite uses that are the board's own: PD0 (the SDRAM's D2, high
impedance with the memory controller off) as CAN1_RX for the CAN
letters, PB5 (CN12 pin 9) as CAN2_RX; PA6, PA8, PB13, PD12 and PD13 for
the timer suite's channels; PA4 and PA5 for the analog suite. Neither
DAC pad carries a load here (PA4 goes to the Arduino header's A5, PA5 to
CN12 pin 7), which the suite says by name.

## Flashing

`brio flash <board> <app>` writes the board through OpenOCD and the
ST-LINK; the board type in the manifest is `f469ni`.

## Documents

RM0386, DS11189 and ES0321 by revision are in
[../stm32f4/vendor/README.md](../stm32f4/vendor/README.md); the target's
page is [../stm32f4/README.md](../stm32f4/README.md). The two memories'
own datasheets, kept beside the board's documents: ISSI's IS42S32400F
Rev. D1 (the -6 grade's AC table is where the FMC suite's timing comes
from) and Micron's MT25QL128ABA Rev. K; the two panel controllers'
datasheets, Novatek's NT35510 (the one this unit carries) and Orise's
OTM8009A (preliminary 0.92), kept for the display; and for its touch
controller FocalTech's FT6x06 datasheet v0.1 (pins, timings, the I2C
format), the FT6236/FT6336/FT6436 series datasheet v0.3 and the
"Application Note for FT6x06 CTPM" v1.0 bound into it (the register
map). The CS43L22 audio DAC's datasheet is kept too, for the day its bus
is measured.
