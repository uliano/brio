version = Version(
    families=["stm32h5"],
    instances=r"GPDMA\d",
    prefixes=["DMA"],
    structs=[("DMA_TypeDef", 0x00, 1, 0, 0), ("DMA_Channel_TypeDef", 0x50, 8, 0x80, 0)],
    known=[
        # The headers have one struct and one set of masks for the eight
        # channels; the second dimension is channels 6 and 7 alone.
        Known("stm32h5*.h", "CTR3[0-5]", "", "extra", "channels 6 and 7 alone: 16.8.16 (x = 6 to 7)"),
        Known("stm32h5*.h", "CBR2[0-5]", "", "extra", "channels 6 and 7 alone: 16.8.17 (x = 6 to 7)"),
        Known("stm32h5*.h", "CBR1[0-5]", "BRC", "extra", "channels 6 and 7 alone: 16.8.12 against 16.8.13"),
        Known("stm32h5*.h", "CBR1[0-5]", "SDEC", "extra", "the same"),
        Known("stm32h5*.h", "CBR1[0-5]", "DDEC", "extra", "the same"),
        Known("stm32h5*.h", "CBR1[0-5]", "BRSDEC", "extra", "the same"),
        Known("stm32h5*.h", "CBR1[0-5]", "BRDDEC", "extra", "the same"),
        Known("stm32h5*.h", "CLLR[0-5]", "UT3", "extra", "channels 6 and 7 alone: 16.8.18 against 16.8.19"),
        Known("stm32h5*.h", "CLLR[0-5]", "UB2", "extra", "the same"),
        # The STM32H5Ex and H5Fx have controllers of more channels, which
        # RM0481 does not describe and no driver here binds.
        Known("stm32h5[ef][45]xx.h", "*", "SEC*", "extra", "channels 8 to 11 of another part's controller"),
        Known("stm32h5[ef][45]xx.h", "*", "PRIV*", "extra", "the same"),
        Known("stm32h5[ef][45]xx.h", "*", "LOCK*", "extra", "the same"),
        Known("stm32h5[ef][45]xx.h", "*", "MIS*", "extra", "the same"),
        Known("stm32h5[ef][45]xx.h", "CTR2*", "TRIGSEL", "position", "six bits: 16.8.11; a longer trigger list there"),
        # The STM32H503 has no TrustZone, and its manual is not RM0481.
        Known("stm32h503xx.h", "CTR1*", "SSEC", "absent", "bit 15: 16.8.10"),
        Known("stm32h503xx.h", "CTR1*", "DSEC", "absent", "bit 31: 16.8.10"),
    ],
)
