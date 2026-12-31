version = Version(
    families=["stm32g0", "stm32g4", "stm32h5"],
    instances=r"CRC",
    prefixes=["CRC"],
    structs=[("CRC_TypeDef", 0x00, 1, 0, 0)],
    names={
        "INIT.INIT": "CRC_INIT",   # RM0444 14.4.4 and RM0481 19.5.4 call it CRC_INIT
        "IDR.GPDR": "IDR",         # RM0481 19.5.2
    },
    # The byte and half-word swaps: RM0481 19.3 gives them to the STM32H543
    # and H553 alone, whose CR has RTYPE_OUT, RTYPE_IN and a second bit of
    # REV_OUT (19.5.3); in RM0444 14.4.3 and RM0440 16.4.3 bits 31:8 are
    # reserved. The description is the fullest one.
    known=[
        Known(source, "CR", field, what, "not on this part: RM0481 19.3")
        for source in ("stm32g*", "STM32*.svd:CRC", "stm32h5[0267]*", "stm32h533xx.h")
        for field, what in (("REV_OUT", "position"), ("RTYPE_IN", "absent"), ("RTYPE_OUT", "absent"))
    ],
)
