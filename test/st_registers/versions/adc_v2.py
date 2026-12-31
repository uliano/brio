version = Version(
    families=["stm32g0"],
    instances=r"ADC",
    prefixes=["ADC"],
    # 15.13: CCR is this block's, 0x308 above the converter.
    structs=[("ADC_TypeDef", 0x00, 1, 0, 0), ("ADC_Common_TypeDef", 0x308, 1, 0, 0)],
    names={
        "CFGR1.AWDCH1CH": "AWD1CH",       # 15.12.4
        "DR.regularDATA": "DATA",         # 15.12.12
    },
    known=[
        Known("stm32g0*.h", "CCR", "LFMEN", "extra", "bit 25 is reserved: 15.12.16"),
        Known("stm32g0*.h", "CHSELR", "SQ_ALL", "extra", "the eight fields at once: 15.12.10"),
        # Fields two of the SVD files give bit by bit, a bit a channel.
        Known("STM32G0[7B]1.svd:*", "SMPR", "SMPSEL", "absent", "bit by bit there: 15.12.6"),
        Known("STM32G0[7B]1.svd:*", "SMPR", "SMPSEL*", "extra", "15.12.6"),
        Known("STM32G0[7B]1.svd:*", "CHSELR", "CHSEL", "absent", "bit by bit there: 15.12.9"),
        Known("STM32G0[7B]1.svd:*", "CHSELR", "CHSEL*", "extra", "15.12.9"),
        Known("STM32G0[7B]1.svd:*", "AWD[23]CR", "AWD[23]CH", "absent", "bit by bit there: 15.12.13, 15.12.14"),
        Known("STM32G0[7B]1.svd:*", "AWD[23]CR", "AWD[23]CH*", "extra", "15.12.13, 15.12.14"),
    ],
)
