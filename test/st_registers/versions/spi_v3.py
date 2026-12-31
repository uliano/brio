version = Version(
    families=["stm32g0", "stm32g4"],
    instances=r"SPI\d",
    prefixes=["SPI"],
    structs=[("SPI_TypeDef", 0x00, 1, 0, 0)],
    names={
        "CR1.DFF": "CRCL",         # the older SPI's name for bit 11; 35.9.1 calls it CRCL
        "SR.TIFRFE": "FRE",        # 35.9.3
        "I2SCFGR.SE2": "I2SE",     # 35.9.8
    },
    known=[
        Known("STM32G474.svd:SPI[234]", "CR1", "", "reset", "0x0000: 42.9.1 (the file has CR1's and CR2's swapped)"),
        Known("STM32G474.svd:SPI[234]", "CR2", "", "reset", "0x0700: 42.9.2"),
        Known("STM32G0[37]1.svd:*", "CR2", "", "reset", "0x0700: 35.9.2"),
        Known("STM32G0[37]1.svd:*", "I2SPR", "", "reset", "0x0002: 35.9.9"),
        Known("STM32G474.svd:*", "SR", "UDR", "absent", "bit 3: 42.9.3"),
        Known("STM32G474.svd:*", "SR", "CHSIDE", "absent", "bit 2: 42.9.3"),
        Known("STM32G474.svd:*", "I2SCFGR", "ASTRTEN", "absent", "bit 12: 42.9.8"),
        Known("STM32G0[37]1.svd:*", "I2SCFGR", "ASTRTEN", "absent", "bit 12: 35.9.8"),
        Known("STM32G071.svd:*", "HWCFGR", "", "extra", "an identification register no manual documents"),
        Known("STM32G071.svd:*", "VERR", "", "extra", "the same"),
        Known("STM32G071.svd:*", "IPIDR", "", "extra", "the same"),
        Known("STM32G071.svd:*", "SIDR", "", "extra", "the same"),
    ],
)
