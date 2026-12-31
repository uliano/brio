version = Version(
    families=["stm32f4"],
    instances=r"LTDC",
    prefixes=["LTDC"],
    structs=[("LTDC_TypeDef", 0x00, 1, 0, 0), ("LTDC_Layer_TypeDef", 0x84, 2, 0x80, 1)],
    names={
        "AWCR.AAV": "AAW",    # 16.7.3; its register map prints the same slip
    },
    known=[
        Known("*.svd:*", "SSCR", "HSW", "position", "12 bits in 16.7.1, 10 in its register map (table 92)"),
        Known("*.svd:*", "BPCR", "AHBP", "position", "12 bits in 16.7.2 and in table 92"),
        Known("*.svd:*", "AWCR", "AAW", "position", "12 bits in 16.7.3 and in table 92"),
        Known("*.svd:*", "TWCR", "TOTALW", "position", "12 bits in 16.7.4 and in table 92"),
        Known("*.svd:*", "BCCR", "*", "absent", "16.7.7 has a field for each colour; the SVD one for the three"),
        Known("*.svd:*", "BCCR", "BC", "extra", "the same"),
        Known("*.svd:*", "LxCKCR2", "CK*", "position", "8 bits each in 16.7.17, for either layer"),
        Known("*.svd:*", "LxCACR?", "", "reset", "0xFF in 16.7.19 and in table 92", value=0x0),
        Known("*.h", "LxWHPCR*", "WHSPPOS", "position", "12 bits in 16.7.15"),
        Known("*.h", "LxWVPCR*", "WVS*POS", "position", "11 bits in 16.7.16"),
    ],
)
