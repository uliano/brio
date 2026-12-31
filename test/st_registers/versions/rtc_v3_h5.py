version = Version(
    families=["stm32h5"],
    instances=r"RTC",
    prefixes=["RTC"],
    structs=[("RTC_TypeDef", 0x00, 1, 0, 0)],
    known=[
        Known("stm32h5*xx.h", "ICSR", "ALR[AB]WF", "extra", "bits 1:0 are reserved: 51.6.4"),
    ],
)
