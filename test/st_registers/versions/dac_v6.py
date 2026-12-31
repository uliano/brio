version = Version(
    families=["stm32h5"],
    instances=r"(SEC_)?DAC1?",
    prefixes=["DAC"],
    structs=[("DAC_TypeDef", 0x00, 1, 0, 0)],
    known=[
        Known("STM32H562.svd:*", "MCR", "HFSEL", "absent", "bits 15:14: 30.7.16 (the file names each bit)"),
        Known("STM32H562.svd:*", "MCR", "HFSEL[01]", "extra", "the same"),
        Known("stm32h5*.h", "SWTRIGR", "SWTRIGB[12]", "extra", "bits 31:2 reserved: 30.7.2"),
    ],
)
