version = Version(
    families=["stm32g0"],
    instances=r"VREFBUF",
    prefixes=["VREFBUF"],
    structs=[("VREFBUF_TypeDef", 0x00, 1, 0, 0)],
    known=[
        Known("STM32G031.svd:VREFBUF", "CSR", "VRS", "position",
              "bit 2 alone: RM0444 17.3.1, and the header of the same part"),
    ],
)
