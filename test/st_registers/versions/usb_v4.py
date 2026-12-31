version = Version(
    families=["stm32g0", "stm32h5"],
    instances=r"(SEC_)?USB",
    prefixes=["USB"],
    structs=[("USB_DRD_TypeDef", 0x00, 1, 0, 0)],
    registers={"CHEPR": ["CHEP"]},
    names={
        "CHEPR.ADDR": "EA",            # 61.6.7 for the eight of them
        "CHEPR.TX_STTX": "STATTX",
        "CHEPR.KIND": "EPKIND",
        "CHEPR.RX_STRX": "STATRX",
        "CNTR.RESETM": "RST_DCONM",    # 61.6.1
        "ISTR.RESET": "RST_DCON",      # 61.6.2
        "ISTR.LS_DCONN": "LS_DCON",
        "CNTR.L2RESUME": "L2RES",
        "CNTR.L1RESUME": "L1RES",
        "LPMCSR.LMPEN": "LPMEN",       # 61.6.5
        "BCDR.DPPU": "DPPU_DPD",       # 61.6.6
    },
    known=[
        Known("stm32*", "CHEPR*", "THREE_ERR_[TR]X", "absent", "bits 27..28 and 29..30, host mode's: 61.6.7, 37.6.7"),
        Known("STM32G0B1.svd:*", "CHEPR*", "THREE_ERR_[TR]X", "absent", "the same"),
        Known("stm32g0*", "CNTR", "DDISCM", "absent", "bit 17 is the STM32H5's alone: 61.6.1; reserved in 37.6.1"),
        Known("STM32G0B1.svd:*", "CNTR", "DDISCM", "absent", "the same"),
        Known("stm32g0*", "ISTR", "DDISC", "absent", "bit 17 is the STM32H5's alone: 61.6.2; reserved in 37.6.2"),
        Known("STM32G0B1.svd:*", "ISTR", "DDISC", "absent", "the same"),
        Known("stm32*", "CNTR", "L1XACT", "extra", "bit 6 is reserved: 61.6.1, 37.6.1"),
    ],
)
