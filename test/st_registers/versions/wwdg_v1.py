version = Version(
    families=["stm32f4"],
    instances=r"(SEC_)?WWDG",
    prefixes=["WWDG"],
    structs=[("WWDG_TypeDef", 0x00, 1, 0, 0)],
    known=[
        Known("STM32F4*.svd:WWDG", "CFR", "WDGTB", "absent", "bits 8:7: 22.6.2 (the files name each bit)"),
        Known("STM32F4*.svd:WWDG", "CFR", "WDGTB[01]", "extra", "the same"),
    ],
)
