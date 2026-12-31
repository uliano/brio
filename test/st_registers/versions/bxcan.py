BY_BANK = "32.9.4: one bit a bank in this register, described as one field and named by the files one by one"
BY_BIT = "32.9.4: the register is one value or two, by the bank's scale; the files name its bits one by one"

version = Version(
    families=["stm32f4"],
    instances=r"CAN\d?",
    prefixes=["CAN"],
    structs=[("CAN_TypeDef", 0x000, 1, 0, 0), ("CAN_TxMailBox_TypeDef", 0x180, 3, 0x10, 0),
             ("CAN_FIFOMailBox_TypeDef", 0x1B0, 2, 0x10, 0), ("CAN_FilterRegister_TypeDef", 0x240, 28, 8, 0)],
    registers={"RFR": ["RF0R", "RF1R"],
               "TIR": ["TI0R", "TI1R", "TI2R"], "TDTR": ["TDT0R", "TDT1R", "TDT2R"],
               "TDLR": ["TDL0R", "TDL1R", "TDL2R"], "TDHR": ["TDH0R", "TDH1R", "TDH2R"],
               "RIR": ["RI0R", "RI1R"], "RDTR": ["RDT0R", "RDT1R"],
               "RDLR": ["RDL0R", "RDL1R"], "RDHR": ["RDH0R", "RDH1R"],
               "FR1": [f"F{i}R1" for i in range(28)], "FR2": [f"F{i}R2" for i in range(28)]},
    names={f"RFR.{f}{i}": f for f in ("FMP", "FULL", "FOVR", "RFOM") for i in (0, 1)},
    known=[
        Known("*.svd:CAN*", "BTR", "", "reset", "32.9.2: 0x0123 0000", 0x0),
        Known("stm32f4*.h", "TSR", "TME", "extra", "32.9.2: the three bits TME0 to TME2, which the headers name too"),
        Known("stm32f4*.h", "TSR", "LOW", "extra", "the same, of LOW0 to LOW2"),
        Known("*.svd:CAN*", "FM1R", "FBM*", "extra", BY_BANK),
        Known("*.svd:CAN*", "FM1R", "FBM", "absent", BY_BANK),
        Known("*.svd:CAN*", "FS1R", "FSC*", "extra", BY_BANK),
        Known("*.svd:CAN*", "FS1R", "FSC", "absent", BY_BANK),
        Known("*.svd:CAN*", "FFA1R", "FFA*", "extra", BY_BANK),
        Known("*.svd:CAN*", "FFA1R", "FFA", "absent", BY_BANK),
        Known("*.svd:CAN*", "FA1R", "FACT*", "extra", BY_BANK),
        Known("*.svd:CAN*", "FA1R", "FACT", "absent", BY_BANK),
        Known("*.svd:CAN*", "FR[12]*", "FB*", "extra", BY_BIT),
        Known("*.svd:CAN*", "FR[12]*", "FB", "absent", BY_BIT),
        Known("stm32f4*.h", "FR[12]*", "FB", "absent", BY_BIT),
    ],
)
