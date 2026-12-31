CUT = "27.6.3: the interface address, one field of ten bits; the files cut it"

version = Version(
    families=["stm32f4"],
    instances=r"I2C\d",
    prefixes=["I2C"],
    structs=[("I2C_TypeDef", 0x00, 1, 0, 0)],
    names={"CCR.F_S": "FS"},
    known=[
        Known("*", "OAR1", "BIT14", "absent", "27.6.3: bit 14, unnamed, should always be kept at 1 by software"),
        Known("*", "OAR1", "ADD", "absent", CUT),
        Known("*.svd:*", "OAR1", "ADD*", "extra", CUT),
        Known("STM32F411.svd:*", "FLTR", "", "absent", "RM0383 18.6.10"),
    ],
)
