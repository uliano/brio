"""What compare.py is allowed to find, each with its reason.

An entry that matches nothing any more fails the comparison, like a difference
that no entry covers. `headers` is a shell pattern over the device headers'
names; `cell` and `signal` are regular expressions over the whole text.
"""

import collections

# A cell on which brio and ST's data differ and brio stays as it is. `side` is
# who has the cell: "brio" or "ST".
Different = collections.namedtuple("Different", "headers table cell side reason")
# A table brio says it has not read for a part: a program that asks it there is
# refused, or told nothing is known.
NotRead = collections.namedtuple("NotRead", "headers table reason")
# Signals of ST's that no table of brio's names.
NoTable = collections.namedtuple("NoTable", "families signal reason")
# A part sold with a second arrangement of the same package. `headers` is over
# ST's part names here.
OtherPinout = collections.namedtuple("OtherPinout", "headers table reason")

DIFFERENT = [
    Different("STM32F4[67]9xx", "RTC_AF1 pad", r"RTC_AF1 PI8", "ST",
              "ST's data has both functions on PI8. RM0386 figure 315, note 1, puts RTC_AF1 on PC13 and RTC_AF2 on PI8"),
    Different("STM32G0[56]1xx", "COMP pads", r"COMP1_IN[PM] PC[45]", "brio",
              "the selection codes are the family's (RM0444, the COMP1_CSR register), and no package of the STM32G051 "
              "and G061 bonds PC4 or PC5"),
    Different("STM32G411xB", "COMP pads", r"COMP4_.*", "ST",
              "ST's data gives COMP4 to the STM32G411xB and not to the STM32G411xC; neither device header declares it, "
              "and brio follows the header"),
    Different("STM32H523xx", "ADC pads", r"ADC2_INN3 PF15", "ST",
              "DS14540 table 13 gives PF15 no additional function, and INN3 of both converters to PA7"),
    Different("STM32G[4B]*", "DMAMUX inputs", r"LPTIM1_OUT 20", "ST",
              "a function brio does not use: no driver of the family's starts a DMA request from LPTIM1 (input 20 of RM0440 tables "
              "94 and 95)"),
]

NOT_READ = [
    NotRead("STM32GBK1CB", "ST's data", "ST's data has no part of this header: its pads are not judged, its requests are"),

    # STM32F4
    *(NotRead(headers, f"{table} requests", reason)
      for headers, tables, reason in (
          ("STM32F401x[CE]", "SPI I2C USART ADC", "the placements of RM0368 tables 28 and 29 are not in brio's table"),
          ("STM32F410?x", "SPI I2C FMPI2C USART ADC DAC", "RM0401 was not read"),
          ("STM32F412?x", "SPI I2C FMPI2C USART ADC", "RM0402 was not read"),
          ("STM32F412[RVZ]x", "QUADSPI", "RM0402 was not read"),
          ("STM32F4[12]3xx", "SPI I2C FMPI2C USART ADC DAC QUADSPI", "RM0430 was not read"))
      for table in tables.split()),
    *(NotRead(headers, table, reason)
      for headers, tables, reason in (
          ("STM32F401x[CE]", "RTC_AF2 pad", "the F401's second RTC pad is not in brio's table"),
          ("STM32F410?x", "DAC pads,WKUP2 pad,WKUP3 pad,RTC_AF2 pad", "RM0401 was not read"),
          ("STM32F412?x", "WKUP2 pad,WKUP3 pad,RTC_AF2 pad", "RM0402 was not read"),
          ("STM32F4[12]3xx", "DAC pads,WKUP2 pad,WKUP3 pad,RTC_AF2 pad", "RM0430 was not read"))
      for table in tables.split(",")),

    # STM32G4
    *(NotRead(headers, table, "the pinout table of that part's data sheet was not read; the STM32G474's alone was")
      for headers in ("STM32G411x[BC]", "STM32G414xx", "STM32G4[34]1xx", "STM32G47[13]xx", "STM32G48[34]xx",
                      "STM32G491xx", "STM32G4A1xx")
      for table in ("ADC pads", r"bonded \d+")),

    # STM32H5
    *(NotRead(headers, table, "that part's data sheet was not read for pads; those of the STM32H562, H563 and H523 were")
      for headers in ("STM32H503xx", "STM32H5[345]3xx", "STM32H573xx", "STM32H5[EF][45]xx")
      for table in ("SPI pads", "I2C pads", "ADC pads", "wake-up pads", r"bonded \d+")),
    *(NotRead(headers, f"{table} requests", reason)
      for headers, reason in (("STM32H503xx", "RM0492 was not read"),
                              ("STM32H5[EF][45]xx", "the STM32H5Ex and H5Fx's manual was not read"))
      for table in ("SPI", "I2C", "USART", "ADC", "DAC")),
    NotRead("STM32H523xx", "bonded (39|64|100|144)", "of the STM32H523's packages brio has the 48-pin one"),
    NotRead("STM32H56[23]xx", "bonded (68|80|144|169|176|225)",
            "of the STM32H562's and H563's packages brio has the 64-pin and the 100-pin one"),

    # STM32G0
    NotRead("STM32G030xx", r"bonded \d+", "the STM32G030's packages are not in brio's table"),
    NotRead("STM32G031xx", "bonded (8|18|20|28|48)", "of the STM32G031's packages brio has the 32-pin one"),
    NotRead("STM32G041xx", r"bonded \d+", "the STM32G041's packages are not in brio's table"),
    NotRead("STM32G0[56][01]xx", r"bonded \d+", "the STM32G050's, G051's and G061's packages are not in brio's table"),
    NotRead("STM32G070xx", r"bonded \d+", "the STM32G070's packages are not in brio's table"),
    NotRead("STM32G071xx", "bonded (25|28|32|48)", "of the STM32G071's packages brio has the 64-pin one"),
    NotRead("STM32G081xx", r"bonded \d+", "the STM32G081's packages are not in brio's table"),
    NotRead("STM32G0B0xx", r"bonded \d+", "the STM32G0B0's packages are not in brio's table"),
    NotRead("STM32G0B1xx", "bonded (32|52|80|100)", "of the STM32G0B1's packages brio has the 48-pin and the 64-pin one"),
    NotRead("STM32G0C1xx", r"bonded \d+", "the STM32G0C1's packages are not in brio's table"),
]

OTHER_PINOUT = [
    OtherPinout("STM32G0B1*N", "bonded",
                "the data sheet's 'N version' of the same package (the STM32G0B1's pinout figures 5, 6, 8 and 9) gives up "
                "two pads for a second supply; brio's 48-pin and 64-pin packages are the 'GP version'"),
    OtherPinout("STM32H563*Q", "bonded",
                "the parts with the step-down converter bond other pads; brio's packages are those without it"),
]

WORD = "the program names the pad and its function number, and brio's driver takes both as given"
UNUSED = "brio drives no such block on this family"
NO_PADS = "brio's driver leaves the block's pads to the program"

NO_PAD_TABLE = [
    NoTable("f4 g0 g4", r"SPI\d_(SCK|MISO|MOSI|NSS)", WORD),
    NoTable("f4 g0 g4", r"I2C\d_(SCL|SDA|SMBA)", WORD),
    NoTable("f4", r"FMPI2C1_(SCL|SDA|SMBA)", WORD),
    NoTable("f4 g0 g4 h5", r"(LPUART|USART)\d+_(TX|RX|CK|CTS|RTS|DE|NSS|CTS_NSS|RTS_DE)", WORD),
    NoTable("f4 g0 g4 h5", r"I2S(\d(_?ext)?)?_(CK|CKIN|MCK|SD|SDI|SDO|WS)", WORD),
    NoTable("f4 g0 g4 h5", r"TIM\d+_(CH\d+N?|ETR|BKIN\d?(_COMP\d)?|BK2?)", WORD),
    NoTable("f4 g0 g4 h5", r"LPTIM\d_(IN\d|ETR|OUT|CH\d)", WORD),
    NoTable("f4", r"CAN\d_[RT]X", WORD),
    NoTable("g0 g4 h5", r"FDCAN\d_[RT]X", WORD),
    NoTable("f4", r"QUADSPI_.*", WORD),
    NoTable("g4", r"QUADSPI1_.*", WORD),
    NoTable("f4", r"(FMC|FSMC)_.*", WORD),
    NoTable("f4", r"(LTDC|DSIHOST)_.*", WORD),
    NoTable("f4", r"USB_OTG_[FH]S_(?!D[MP]$).*", "the OTG driver configures DM and DP; the VBUS, ID, SOF and ULPI pads are the "
            "program's"),
    NoTable("g0 g4 h5", r"USB_(DM|DP|NOE|SOF)|CRS1?_SYNC", "the USB driver names PA11 and PA12 inside its functions, where no "
            "table can be read; the other signals are the program's"),
    NoTable("h5", r"USB_OTG_[FH]S_.*", "the OTG cores of the STM32H5Ex and H5Fx, which brio does not drive"),
    NoTable("g0", r"ADC1_IN\d+", "the program names the channel; brio has no table from a pad to it on this family"),
    NoTable("g4", r"WKUP\d", "brio's sleep does not use the wake-up pins of this family"),
    NoTable("f4 g0 g4 h5", r"(RTC|TAMP)_(?!AF\d$).*", NO_PADS),
    NoTable("g0 g4 h5", r"COMP\d_OUT", NO_PADS),
    NoTable("h5", r"COMP\d_IN[MP].*", UNUSED),
    NoTable("g4 h5", r"OPAMP\d_.*", UNUSED),
    NoTable("g0 g4 h5", r"UCPD\d_.*", UNUSED),
    NoTable("f4 g4 h5", r"SAI\d_.*", UNUSED),
    NoTable("g4", r"HRTIM1_.*", UNUSED),
    NoTable("f4 h5", r"(DCMI|ETH|SDIO|SDMMC\d|DFSDM\d|SPDIFRX|CEC|PSSI|I3C\d|OCTOSPI\d|OCTOSPIM|MDF\d|ADF\d|PLAY\d|GFXTIM|"
            r"DMA2D|AUDIOCLK)(_.*)?", UNUSED),
    NoTable("h5", r"(FMC|LTDC)_.*", UNUSED),
    NoTable("g4", r"FMC_.*", UNUSED),
    NoTable("g0", r"CEC.*", UNUSED),
    NoTable("g0 g4", r"IR_OUT", WORD),
    NoTable("f4 g0 g4 h5", r"(RCC|SYS|PWR|DEBUG)_.*", "the chip's own: clocks, debug port, supply monitor, events"),
]

NO_REQUEST_TABLE = [
    NoTable("g0 g4", r"MEM2MEM|GENERATOR\d", "no peripheral's: the channel's own number, in the DMAMUX driver"),
    NoTable("g0", r"TIM14_OC", "a function brio does not use: no driver starts a DMA request from TIM14's output (input 22 of RM0444 "
            "tables 56 and 57)"),
    NoTable("f4 h5", r"TIM\d+_(UP|CH\d|TRIG|COM)", "brio has no table of them: a program that lets a timer pace a DMA channel names the request"),
    NoTable("f4", r"I2S\d_EXT_[RT]X", "brio drives the full-duplex half of an I2S without DMA"),
    NoTable("g4", r"QUADSPI", "a function brio does not use: the QUADSPI driver of this family moves its bytes by software"),
    NoTable("h5", r"LPTIM\d_(IC\d|UE)", "brio's low-power timers ask for no DMA"),
    NoTable("g0 g4 h5", r"UCPD\d_[RT]X", UNUSED),
    NoTable("f4 g4 h5", r"SAI\d(_[AB])?", UNUSED),
    NoTable("g0 g4 h5", r"S?AES_(IN|OUT)", UNUSED),
    NoTable("g4 h5", r"(CORDIC|FMAC)_(READ|WRITE)", UNUSED),
    NoTable("g4", r"HRTIM1_[A-FM]", UNUSED),
    NoTable("f4 h5", r"(HASH|CRYP|DCMI|SDIO|DFSDM\d|SPDIFRX|I3C\d|JPEG|OCTOSPI\d|MDF\d|ADF\d)(_.*)?", UNUSED),
]
