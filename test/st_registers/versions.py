"""Where each version's registers are in ST's device headers and SVD files,
and where one of those files is known to be wrong or to use another name.

The manual decides. A record of a disagreement carries the section that
does, so that a reader can check it, and compare.py fails on a record that
no longer matches anything.
"""


class Known:
    """One disagreement: in which source (a header's name, or an SVD's name
    and its peripheral, `*` allowed), on which register and field (a field
    of "" is the register itself), of which kind - "absent" (described, not
    in the source), "extra" (in the source, not described), "position",
    "reset", "access" - and why the description is right."""

    def __init__(self, source, register, field, what, why):
        self.source, self.register, self.field, self.what, self.why = source, register, field, what, why


class Version:
    """families: the families that carry the version.
    instances: the SVD's peripherals, as a regular expression.
    prefixes: what the header's field macros start with.
    structs: the header's structs, each (name, offset in the block, copies,
    stride, number of the first copy).
    registers: a register the header's macros spell otherwise, as
    {ours: [theirs, ...]}.
    names: a field the headers or the SVD spell otherwise, as
    {"REGISTER.THEIRS": "OURS"}.
    known: the disagreements."""

    def __init__(self, families, instances, prefixes, structs, registers=None, names=None, known=()):
        self.families, self.instances, self.prefixes = families, instances, prefixes
        self.structs = structs
        self.registers, self.names, self.known = registers or {}, names or {}, list(known)


VERSIONS = {
    "spi_v3": Version(
        families=["stm32g0", "stm32g4"],
        instances=r"SPI\d",
        prefixes=["SPI"],
        structs=[("SPI_TypeDef", 0x00, 1, 0, 0)],
        names={
            "CR1.DFF": "CRCL",         # the older SPI's name for bit 11; 35.9.1 calls it CRCL
            "SR.TIFRFE": "FRE",        # 35.9.3
            "I2SCFGR.SE2": "I2SE",     # 35.9.8
        },
        known=[
            Known("STM32G474.svd:SPI[234]", "CR1", "", "reset", "0x0000: 42.9.1 (the file has CR1's and CR2's swapped)"),
            Known("STM32G474.svd:SPI[234]", "CR2", "", "reset", "0x0700: 42.9.2"),
            Known("STM32G0[37]1.svd:*", "CR2", "", "reset", "0x0700: 35.9.2"),
            Known("STM32G0[37]1.svd:*", "I2SPR", "", "reset", "0x0002: 35.9.9"),
            Known("STM32G474.svd:*", "SR", "UDR", "absent", "bit 3: 42.9.3"),
            Known("STM32G474.svd:*", "SR", "CHSIDE", "absent", "bit 2: 42.9.3"),
            Known("STM32G474.svd:*", "I2SCFGR", "ASTRTEN", "absent", "bit 12: 42.9.8"),
            Known("STM32G0[37]1.svd:*", "I2SCFGR", "ASTRTEN", "absent", "bit 12: 35.9.8"),
            Known("STM32G071.svd:*", "HWCFGR", "", "extra", "an identification register no manual documents"),
            Known("STM32G071.svd:*", "VERR", "", "extra", "the same"),
            Known("STM32G071.svd:*", "IPIDR", "", "extra", "the same"),
            Known("STM32G071.svd:*", "SIDR", "", "extra", "the same"),
        ],
    ),
}
