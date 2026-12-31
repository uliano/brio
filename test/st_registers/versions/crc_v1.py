version = Version(
    families=["stm32f4"],
    instances=r"CRC",
    prefixes=["CRC"],
    structs=[("CRC_TypeDef", 0x00, 1, 0, 0)],
    # The SVD files name the one bit of CRC_CR as the register.
    names={"CR.CR": "RESET"},
    known=[],
)
