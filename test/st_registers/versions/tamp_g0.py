# The STM32G0's smaller parts and the STM32G0 SVD files have no third tamper
# input: 31.6 describes it for every part, and a chip's table reads the count
# from the device header.
version = Version(
    families=["stm32g0", "stm32g4"],
    instances=r"TAMP",
    prefixes=["TAMP"],
    structs=[("TAMP_TypeDef", 0x00, 1, 0, 0)],
    names={
        "CR2.TAMP1NOERASE": "TAMP1NOER",    # the headers' spelling; 31.6.2
        "CR2.TAMP2NOERASE": "TAMP2NOER",
        "CR2.TAMP3NOERASE": "TAMP3NOER",
    },
    known=[
        Known("stm32g0*xx.h", "*", "*TAMP3*", "absent", "bits 2, 18 and 26: 31.6.1 to 31.6.7"),
        Known("STM32G0*.svd:TAMP", "*", "*TAMP3*", "absent", "bits 2, 18 and 26: 31.6.1 to 31.6.7"),
        Known("STM32G0*.svd:TAMP", "BKPR*", "", "absent", "5 backup registers on an STM32G0 (31.6.8), 32 on an STM32G4"),
        Known("STM32G0[37]1.svd:TAMP", "*", "*ITAMP[17]*", "extra", "no such internal tamper: Table 160"),
        Known("STM32G071.svd:TAMP", "HWCFGR[12]", "", "extra", "an identification register no manual documents"),
        Known("STM32G071.svd:TAMP", "VERR", "", "extra", "the same"),
        Known("STM32G071.svd:TAMP", "IPIDR", "", "extra", "the same"),
        Known("STM32G071.svd:TAMP", "SIDR", "", "extra", "the same"),
    ],
)
