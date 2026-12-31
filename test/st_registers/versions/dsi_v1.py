STATUS = ["GPSR", "PSR", "VR", "LCCCR", "LPMCCR", "VMCCR", "VPCCR", "VCCCR", "VNPCCR", "VHSACCR", "VHBPCCR",
          "VLCCR", "VVSACCR", "VVBPCCR", "VVFPCCR", "VVACCR"]

version = Version(
    families=["stm32f4"],
    instances=r"DSI(HOST)?",
    prefixes=["DSI"],
    structs=[("DSI_TypeDef", 0x00, 1, 0, 0)],
    names={
        "WRPCR.PLL_NDIV": "NDIV",
        "WRPCR.PLL_IDF": "IDF",
        "WRPCR.PLL_ODF": "ODF",
        "VMCR.LPHFE": "LPHFPE",    # 18.15.11; the SVD takes VMCCR's spelling
        "VMCR.LVAE": "LPVAE",      # 18.15.11; its register map prints the same slip
        "VMCCR.LVAE": "LPVAE",
        "TCCR4.LSWR_TOCNT": "LPWR_TOCNT",
        "WPCR1.HSTXDLL": "HSTXDDL",
        "WPCR1.LPSRCL": "LPSRCCL",
        "WPCR1.LPSRDL": "LPSRCDL",
        "WPCR1.SDCC": "SDDC",
        "WPCR2.TCLKZEO": "TCLKZERO",
        "WPCR4.THSZERO": "TCLKPOST",
    },
    known=[Known("*.svd:*", r, "*", "access", "read only in the manual's bit map") for r in STATUS] + [
        Known("*.svd:*", "CCR", "", "reset", "0 in 18.15.3; the SVD repeats DSI_VR's", value=0x3133302A),
        Known("*.svd:*", "PCONFR", "", "reset", "1 in 18.15.37; the same", value=0x3133302A),
        Known("*.svd:*", "WPCR3", "", "reset", "0 in 18.16.9; the same", value=0x3133302A),
        Known("*.svd:*", "GPSR", "", "reset", "0x15 in 18.15.26: three FIFOs empty", value=0x0),
        Known("*.svd:*", "VPC*R", "VPSIZE", "position", "14 bits in 18.15.12 and 18.15.52"),
        Known("*.svd:*", "VCC*R", "NUMC", "position", "13 bits in 18.15.13 and 18.15.53"),
        Known("*.svd:*", "VNPC*R", "NPSIZE", "position", "13 bits in 18.15.14 and 18.15.54"),
        Known("*.svd:*", "VHSAC*R", "HSA", "position", "12 bits in 18.15.15 and 18.15.55"),
        Known("*.svd:*", "VHBPC*R", "HBP", "position", "12 bits in 18.15.16 and 18.15.56"),
        Known("*", "VMCCR", "*", "position", "bits 9:2 in 18.15.51 and in table 136; the others give VMCR's places, "
              "and no driver reads it"),
        Known("*.h", "LCOLCR", "COLC?", "extra", "COLC is bits 3:0 (18.15.5); the macros shift its bits twice"),
        Known("*.h", "TDC*R", "", "extra", "RM0386 has no 3D registers"),
        Known("*.h", "WPCR1", "LPRXVCDL*", "extra", "bits 15:13 reserved in 18.16.7"),
    ],
)
