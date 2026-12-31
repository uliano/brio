version = Version(
    families=["stm32g0", "stm32g4"],
    instances=r"DMAMUX",
    prefixes=["DMAMUX"],
    structs=[
        ("DMAMUX_Channel_TypeDef", 0x000, 16, 0x04, 0),
        ("DMAMUX_ChannelStatus_TypeDef", 0x080, 1, 0, 0),
        ("DMAMUX_RequestGen_TypeDef", 0x100, 4, 0x04, 0),
        ("DMAMUX_RequestGenStatus_TypeDef", 0x140, 1, 0, 0),
    ],
    registers={"CCR": ["CxCR"], "RGCR": ["RGxCR"]},
    known=[
        Known("stm32g0[3-8]*.h", "CCR*", "DMAREQ_ID", "position", "7 bits: RM0444 11.6.1"),
        Known("STM32G0*.svd:*", "CCR*", "DMAREQ_ID", "position", "the same: 6 bits in one file, 8 in two"),
        # The channels a part has not (RM0444 table 54): the block is described with sixteen.
        Known("STM32G0*.svd:*", "CCR?", "", "absent", "seven channels at most on the G071 and the G031"),
        Known("STM32G0*.svd:*", "CCR1[0-5]", "", "absent", "twelve on the G0B1, of which its file has seven"),
        Known("STM32G031.svd:*", "C[SF]R", "", "absent", "11.6.2, 11.6.3"),
        Known("STM32G071.svd:*", "CSR", "SOF", "position", "a flag a channel: 11.6.2"),
        Known("STM32G071.svd:*", "CFR", "CSOF", "position", "the same: 11.6.3"),
        # The flags are one field here; these sources name each bit.
        Known("*", "CSR", "SOF*", "absent", "SOF15:0: 11.6.2"),
        Known("*", "CFR", "CSOF*", "absent", "CSOF15:0: 11.6.3"),
        Known("*", "RGSR", "OF*", "absent", "OF3:0: 11.6.5"),
        Known("*", "RGCFR", "COF*", "absent", "COF3:0: 11.6.6"),
        Known("STM32G0B1.svd:*", "CSR", "SOF?", "extra", "11.6.2"),
        Known("STM32G0B1.svd:*", "CFR", "CSOF?", "extra", "11.6.3"),
        Known("STM32G0B1.svd:*", "RGSR", "OF?", "extra", "11.6.5"),
        Known("STM32G0B1.svd:*", "RGCFR", "COF?", "extra", "11.6.6"),
        Known("STM32G071.svd:*", "DMAMUX_*", "", "extra", "identification registers no manual documents"),
    ],
)
