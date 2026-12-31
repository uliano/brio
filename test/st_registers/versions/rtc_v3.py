version = Version(
    families=["stm32g0", "stm32g4"],
    instances=r"RTC",
    prefixes=["RTC"],
    structs=[("RTC_TypeDef", 0x00, 1, 0, 0)],
    names={
        "CR.WCKSEL": "WUCKSEL",    # the STM32G474's SVD; RM0440 37.6.7
    },
    known=[
        Known("*.svd:RTC", "ICSR", "SHPF", "access", "read only: writing to SHPF has no effect, 30.6.4"),
        Known("STM32G0B1.svd:RTC", "TR", "", "reset", "0x0: 30.6.1"),
        Known("stm32g0*xx.h", "OR", "", "extra", "at 0x60: no register there in 30.6, no field in the header"),
        Known("STM32G071.svd:RTC", "HWCFGR", "", "extra", "an identification register no manual documents"),
        Known("STM32G071.svd:RTC", "VERR", "", "extra", "the same"),
        Known("STM32G071.svd:RTC", "IPIDR", "", "extra", "the same"),
        Known("STM32G071.svd:RTC", "SIDR", "", "extra", "the same"),
    ],
)
