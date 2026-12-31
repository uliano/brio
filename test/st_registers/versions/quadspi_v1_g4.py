version = Version(
    families=["stm32g4"],
    instances=r"QUADSPI",
    prefixes=["QUADSPI"],
    structs=[("QUADSPI_TypeDef", 0x00, 1, 0, 0)],
    known=[
        Known("STM32G474.svd:*", "CR", "FTHRES", "position", "RM0440 20.5.1: bits 11:8, up to 16 bytes"),
        Known("STM32G474.svd:*", "CCR", "DHHC", "absent", "bit 30: RM0440 20.5.6"),
    ],
)
