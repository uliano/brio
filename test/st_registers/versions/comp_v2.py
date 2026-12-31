version = Version(
    families=["stm32g4"],
    instances=r"COMP",
    prefixes=["COMP"],
    structs=[("COMP_TypeDef", 0x00, 1, 0, 0)],
    names={"CSR.BLANKING": "BLANKSEL", "CSR.POLARITY": "POL"},
    known=[
        Known("stm32g*.h", "CSR", "INMSEL", "position", "three bits, bit 7 reserved: 24.6.1"),
        Known("*.svd:COMP", "COMP_C[2-7]CSR", "", "extra", "the description is one comparator's: 24.6.1"),
    ],
)
