version = Version(
    families=["stm32g0"],
    instances=r"COMP",
    prefixes=["COMP"],
    structs=[("COMP_TypeDef", 0x00, 1, 0, 0)],
    names={"CSR.BLANKING": "BLANKSEL"},
    known=[
        Known("*.svd:COMP", "COMP[23]_CSR", "", "extra", "the description is one comparator's: 18.6.2, 18.6.3"),
        Known("STM32G071.svd:COMP", "CSR", "VALUE", "access", "read-only: 18.6.1"),
    ],
)
