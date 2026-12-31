version = Version(
    families=["stm32g0"],
    instances=r"LPTIM\d",
    prefixes=["LPTIM"],
    structs=[("LPTIM_TypeDef", 0x00, 1, 0, 0)],
    known=[
        Known("stm32g0*.h", "CFGR2", "IN1SEL", "position", "two bits: 26.7.9 (the headers give the field four)"),
        Known("stm32g0*.h", "CFGR2", "IN2SEL", "position", "two bits: 26.7.9"),
    ],
)
