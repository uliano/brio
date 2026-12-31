version = Version(
    families=["stm32g4"],
    instances=r"DAC\d",
    prefixes=["DAC"],
    structs=[("DAC_TypeDef", 0x00, 1, 0, 0)],
    known=[
        Known("stm32g*.h", "CR", "HFSEL", "extra", "bit 15 reserved: 22.7.1 (the field is MCR's, 22.7.16)"),
        Known("STM32G474.svd:*", "SR", "DAC[12]RDY", "access", "read-only: 22.7.14"),
        Known("STM32G474.svd:*", "SR", "DORSTAT[12]", "access", "read-only: 22.7.14"),
    ],
)
