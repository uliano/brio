# The STM32H503 is a smaller block in a manual of its own: two inputs, no
# active tamper beyond them. Its header is held against this description
# for what it has.
NAMES = {}
for n in range(1, 9):
    NAMES[f"CR2.TAMP{n}NOERASE"] = f"TAMP{n}POM"    # the potential mode by its older name; 52.7.2
    NAMES[f"CR2.TAMP{n}NOER"] = f"TAMP{n}POM"
for n in (1, 2, 3, 4, 5, 6, 7, 8, 9, 11, 12, 13, 15):
    NAMES[f"CR3.ITAMP{n}NOER"] = f"ITAMP{n}POM"     # 52.7.3
version = Version(
    families=["stm32h5"],
    instances=r"TAMP",
    prefixes=["TAMP"],
    structs=[("TAMP_TypeDef", 0x00, 1, 0, 0)],
    registers={"RPCFGR": ["ERCFGR"]},               # the headers' older name; 52.7.18
    names={**NAMES, "RPCFGR.ERCFG0": "RPCFG0"},
    known=[
        Known("stm32h503xx.h", "CR1", "TAMP[3-8]E", "absent", "two tamper inputs on this part; 52.7.1 describes eight"),
        Known("stm32h503xx.h", "CR2", "TAMP[3-8]*", "absent", "the same"),
        Known("stm32h503xx.h", "IER", "TAMP[3-8]IE", "absent", "the same"),
        Known("stm32h503xx.h", "SR", "TAMP[3-8]F", "absent", "the same"),
        Known("stm32h503xx.h", "*MISR", "TAMP[3-8]MF", "absent", "the same"),
        Known("stm32h503xx.h", "SCR", "CTAMP[3-8]F", "absent", "the same"),
        Known("stm32h503xx.h", "ATCR[12]", "TAMP[3-8]AM", "absent", "the same"),
        Known("stm32h503xx.h", "ATCR[12]", "ATOSEL[3-8]", "absent", "the same"),
        Known("stm32h503xx.h", "SECCFGR", "*", "absent", "no TrustZone on this part"),
        Known("stm32h5*xx.h", "OR", "OUT3_RMP", "position", "bits 2:1: 52.7.17"),
        Known("STM32H562.svd:TAMP", "ATCR1", "ATCKSEL", "position", "bits 19:16: 52.7.5"),
        Known("STM32H562.svd:TAMP", "SR", "ITAMP15F", "access", "read only: 52.7.12"),
        Known("STM32H562.svd:TAMP", "COUNT1R", "COUNT", "access", "a write adds one: 52.7.16"),
    ],
)
