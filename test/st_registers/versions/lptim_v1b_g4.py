version = Version(
    families=["stm32g4"],
    instances=r"LPTIM\d",
    prefixes=["LPTIM"],
    structs=[("LPTIM_TypeDef", 0x00, 1, 0, 0)],
    names={
        "OR.IN1": "IN1_0",         # 33.7.9 writes the split fields IN1[0] and IN1[2:1]
        "OR.IN2": "IN2_0",
    },
    known=[
        Known("*", "CFGR", "TRIGSEL", "position", "TRIGSEL[2:0] at 13, TRIGSEL[3] at 29: 33.7.4 (one macro of two runs, one field of four)"),
        Known("*", "CFGR", "TRIGSEL_3", "absent", "bit 29: 33.7.4 (inside the macro's mask)"),
        Known("*.h", "OR", "IN1_0", "position", "IN1[0] at 0, IN1[2:1] at 2: 33.7.9 (one macro of two runs)"),
        Known("*.h", "OR", "IN1_2_1", "absent", "bits 3:2: 33.7.9 (inside the macro's mask)"),
        Known("*.h", "OR", "IN2_0", "position", "IN2[0] at 1, IN2[2:1] at 4: 33.7.9"),
        Known("*.h", "OR", "IN2_2_1", "absent", "bits 5:4: 33.7.9"),
    ],
)
