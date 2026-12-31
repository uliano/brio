version = Version(
    families=["stm32g4", "stm32h5"],
    instances=r"(SEC_)?ADC\d",
    prefixes=["ADC"],
    structs=[("ADC_TypeDef", 0x00, 1, 0, 0)],
    names={
        "CFGR.AWDCH1CH": "AWD1CH",     # 28.6.4
        **{f"OFR.OFFSET{k}{tail}": f"OFFSET{tail}" for k in range(1, 5) for tail in ("", "_CH", "_EN")},
        **{f"JDR.JDATA{k}": "JDATA" for k in range(1, 5)},
    },
    known=[
        # The union of the two families: what only one of them has.
        Known("stm32g4*.h", "SMPR2", "SMP19", "absent", "the STM32G4 has channels 0 to 18: RM0440 21.7.7"),
        Known("stm32gbk1cb.h", "SMPR2", "SMP19", "absent", "the same"),
        Known("STM32G474.svd:*", "SMPR2", "SMP19", "absent", "the same"),
        Known("stm32g*.h", "AWD?CR", "AWD?CH", "position", "19 channels: RM0440 21.7.19, 21.7.20"),
        Known("STM32G474.svd:*", "AWD?CR", "AWD?CH", "position", "the same"),
        Known("stm32g*.h", "DIFSEL", "DIFSEL", "position", "19 channels: RM0440 21.7.21"),
        Known("STM32G474.svd:*", "OR", "", "absent", "the STM32G4 has no option register: RM0440 21.7"),
        Known("stm32h5[45]3xx.h", "CFGR2", "GCOMP", "absent", "the STM32H5 has no gain compensation: 28.6.5"),
        Known("STM32H562.svd:*", "CFGR2", "GCOMP", "absent", "the same"),
        Known("STM32H562.svd:*", "GCOMP", "", "absent", "the same"),
        # The files against the manual.
        Known("STM32G474.svd:*", "DIFSEL", "DIFSEL", "absent", "one field, bit 0 read-only: RM0440 21.7.21"),
        Known("STM32G474.svd:*", "DIFSEL", "DIFSEL_*", "extra", "the file cuts it in two"),
        Known("STM32G474.svd:ADC[35]", "CR", "", "reset", "0x20000000: RM0440 21.7.3"),
        Known("stm32h5*.h", "SMPR2", "SMP19", "absent", "channel 19's, bits 27 to 29: 28.6.7, and the SVD file"),
        Known("stm32h5*.h", "CFGR2", "LFTRIG", "extra", "bit 29 is reserved: 28.6.5"),
        Known("stm32h5*.h", "OR", "OP1", "extra", "bit 1 is reserved: 28.6.23"),
        Known("stm32h5[ef][45]xx.h", "CFGR", "ADFCFG", "extra", "bit 2 is reserved: 28.6.4, of a manual that does not cover these parts"),
    ],
)
