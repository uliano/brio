version = Version(
    families=["stm32h5"],
    instances=r"(SEC_)?IWDG",
    prefixes=["IWDG"],
    structs=[("IWDG_TypeDef", 0x00, 1, 0, 0)],
    known=[
        Known("STM32H562.svd:*", "SR", "ONF", "absent", "bit 8: 49.7.4"),
    ],
)
