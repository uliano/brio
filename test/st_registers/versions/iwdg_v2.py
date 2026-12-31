version = Version(
    families=["stm32g0", "stm32g4"],
    instances=r"(SEC_)?IWDG",
    prefixes=["IWDG"],
    structs=[("IWDG_TypeDef", 0x00, 1, 0, 0)],
    known=[
        Known("STM32G071.svd:*", "HWCFGR", "", "extra", "an identification register no manual documents"),
        Known("STM32G071.svd:*", "VERR", "", "extra", "the same"),
        Known("STM32G071.svd:*", "IPIDR", "", "extra", "the same"),
        Known("STM32G071.svd:*", "SIDR", "", "extra", "the same"),
    ],
)
