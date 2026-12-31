version = Version(
    families=["stm32f4"],
    instances=r"C_ADC|ADC_Common",
    prefixes=["ADC"],
    structs=[("ADC_Common_TypeDef", 0x00, 1, 0, 0)],
    names={"CCR.MULT": "MULTI"},
    known=[
        # A chip with one converter: RM0383 11.12.15 and 11.12.16.
        Known("stm32f4[0-2][0-3]*.h", "CSR", "*[23]", "absent", "one converter"),
        Known("STM32F411.svd:*", "CDR", "", "absent", "one converter: no common data"),
        Known("STM32F411.svd:*", "CCR", "MULTI", "absent", "one converter: reserved in RM0383 11.12.15"),
    ],
)
