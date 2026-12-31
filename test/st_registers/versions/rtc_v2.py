version = Version(
    families=["stm32f4"],
    instances=r"RTC",
    prefixes=["RTC"],
    structs=[("RTC_TypeDef", 0x00, 1, 0, 0)],
    names={
        "CR.WCKSEL": "WUCKSEL",    # the SVD files' spelling; 17.6.3
    },
    known=[
        Known("STM32F4[246]*.svd:RTC", "CR", "BYPSHAD", "absent", "bit 5: RM0090 26.6.3"),
        Known("STM32F4[246]*.svd:RTC", "CR", "COSEL", "absent", "bit 19: RM0090 26.6.3"),
        Known("*.svd:RTC", "ISR", "SHPF", "access", "read only: writing to SHPF has no effect, 17.6.4"),
        Known("STM32F4[246]*.svd:RTC", "TSTR", "*", "absent", "RM0090 26.6.13 (the file has TAFCR's fields here)"),
        Known("STM32F4[246]*.svd:RTC", "TSTR", "*", "extra", "TAFCR's fields: RM0090 26.6.17"),
    ],
)
