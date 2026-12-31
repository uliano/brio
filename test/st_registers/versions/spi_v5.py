version = Version(
    families=["stm32h5"],
    instances=r"SPI\d",
    prefixes=["SPI"],
    structs=[("SPI_TypeDef", 0x00, 1, 0, 0)],
    known=[
        Known("stm32h5[0-367]3xx.h", "CFG1", "DRDS", "absent", "bit 24: 58.11.3; 58.3, table 645 says which parts lack it"),
        Known("stm32h562xx.h", "CFG1", "DRDS", "absent", "bit 24: 58.11.3, the same"),
        Known("STM32H562.svd:*", "CFG1", "DRDS", "absent", "bit 24: 58.11.3, the same"),
        Known("STM32H562.svd:*", "RXDR", "RXDR", "access", "the way out of the FIFO, read at three widths: 58.11.9"),
    ],
)
