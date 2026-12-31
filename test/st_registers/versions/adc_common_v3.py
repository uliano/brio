version = Version(
    families=["stm32g4", "stm32h5"],
    instances=r"(SEC_)?ADC(C|\d+_Common)",
    prefixes=["ADC"],
    structs=[("ADC_Common_TypeDef", 0x00, 1, 0, 0)],
    names={
        "CCR.VSENSESEL": "TSEN",   # RM0440 21.8.2's names
        "CCR.VBATSEL": "VBATEN",
        "CSR.ADDRDY_MST": "ADRDY_MST",
    },
    known=[
        Known("STM32H562.svd:*", "ADC_HWCFGR0", "", "extra", "an identification register no manual documents"),
        Known("STM32H562.svd:*", "ADC_VERR", "", "extra", "the same"),
        Known("STM32H562.svd:*", "ADC_IPDR", "", "extra", "the same"),
        Known("STM32H562.svd:*", "ADC_SIDR", "", "extra", "the same"),
    ],
)
