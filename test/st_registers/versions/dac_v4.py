version = Version(
    families=["stm32g0"],
    instances=r"DAC1?",
    prefixes=["DAC"],
    structs=[("DAC_TypeDef", 0x00, 1, 0, 0)],
    known=[
        Known("STM32G071.svd:DAC", "IP_HWCFGR0", "", "extra", "an identification register no manual documents"),
        Known("STM32G071.svd:DAC", "VERR", "", "extra", "the same"),
        Known("STM32G071.svd:DAC", "IPIDR", "", "extra", "the same"),
        Known("STM32G071.svd:DAC", "SIDR", "", "extra", "the same"),
    ],
)
