version = Version(
    families=["stm32g0", "stm32g4", "stm32f4"],
    instances=r"I2C\d",
    prefixes=["I2C"],
    structs=[("I2C_TypeDef", 0x00, 1, 0, 0)],
    # The STM32F4 calls the block FMPI2C; its I2C1 to I2C3 are version 1.
    elsewhere={"stm32f4": {"instances": r"FMPI2C\d?", "prefixes": ["FMPI2C"],
                           "structs": [("FMPI2C_TypeDef", 0x00, 1, 0, 0)]}},
    names={
        "OAR1.OA1_0": "OA1",       # 32.9.3: one field of ten bits; two files cut it in three
    },
    known=[
        Known("stm32g*.h", "CR1", "SWRST", "extra", "bit 13 is reserved: 32.9.1, 39.9.1"),
        Known("stm32f4*.h", "CR1", "WUPEN", "absent", "bit 18, reserved on the FMPI2C alone: RM0390 23.7.1, 23.3"),
        Known("STM32G0[37]1.svd:*", "OAR1", "OA1", "position", "ten bits at 0: 32.9.3"),
        Known("STM32G0[37]1.svd:*", "OAR1", "OA1_7_1", "extra", "part of OA1: 32.9.3"),
        Known("STM32G0[37]1.svd:*", "OAR1", "OA1_8_9", "extra", "part of OA1: 32.9.3"),
    ],
)
