version = Version(
    families=["stm32f4"],
    instances=r"QUADSPI",
    prefixes=["QUADSPI"],
    structs=[("QUADSPI_TypeDef", 0x00, 1, 0, 0)],
    known=[
        Known("STM32F4*.svd:*", "SR", "FLEVEL", "position", "RM0386 13.5.3, RM0390 12.5.3: bits 13:8, up to 32 bytes"),
    ],
)
