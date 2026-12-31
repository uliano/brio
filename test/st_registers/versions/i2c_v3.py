version = Version(
    families=["stm32h5"],
    instances=r"I2C\d",
    prefixes=["I2C"],
    structs=[("I2C_TypeDef", 0x00, 1, 0, 0)],
    known=[
        Known("stm32h5*.h", "CR1", "SWRST", "extra", "bit 13 is reserved: 53.9.1"),
    ],
)
