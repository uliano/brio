version = Version(
    families=["stm32f4"],
    instances=r"SPI\d|I2S[23]ext",
    prefixes=["SPI"],
    structs=[("SPI_TypeDef", 0x00, 1, 0, 0)],
    names={
        "SR.TIFRFE": "FRE",        # 28.5.3
    },
    known=[
        Known("STM32F*.svd:*", "I2SPR", "", "reset",
              "0x0002: 28.5.9, which prints it in binary too, 0000 0010, the digits the files took", value=0x10),
        Known("stm32f4[1-7]*.h", "I2SCFGR", "ASTRTEN", "extra",
              "bit 12: RM0390 26.7.8, on the later parts alone; no driver here sets it (brio/st/regs/spi_v2.hpp)"),
    ],
)
