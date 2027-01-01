#!/usr/bin/env python3
"""Hold brio's register descriptions against WCH's device headers.

A description (brio/wch/regs/<version>.hpp, or brio/st/regs/<version>.hpp for a
block of ST's that a CH32 carries) is written from the reference manual. WCH's
device header describes the same registers, and is the only other source: WCH
ships no SVD file here.

    compare.py <the dump program> [version ...]

WCH's headers may be used with WCH's chips alone, so they are not in this
repository. They are read from the directory BRIO_WCH_HEADERS names, every *.h
under it; without it the comparison is skipped, with exit status 77. The dump
program is st_registers/dump.cpp over both directories of descriptions.

VERSIONS, below, says for each version where a header has its registers: a
function that answers, for one header, a Place for every register the header's
chip has. KNOWN says which disagreements are known, each with the manual's
section that settles it.

It fails on a disagreement KNOWN does not record, and on a record that a header
it applies to does not show any more. What it compares: a register's address
within its block, and its fields' names, positions and widths. A header states
no reset value and no access, so neither is compared, and a register a header
gives no field macros is compared by its address alone.
"""

import fnmatch
import glob
import os
import re
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(os.path.dirname(HERE), "st_registers"))

import compare as st  # noqa: E402  (the dump's reader, and its Reg and Field)

SKIPPED = 77


class Header:
    """One device header: its structs' members, and its macros' values."""

    def __init__(self, path):
        self.name = os.path.relpath(path, os.environ["BRIO_WCH_HEADERS"])
        text = open(path, encoding="utf-8", errors="replace").read()
        self.macros = dict(re.findall(r"^[ \t]*#define[ \t]+(\w+)(?:[ \t]+(\S[^\n]*?))?[ \t]*(?:/\*.*)?$", text, re.M))
        self.structs = {}
        # An anonymous union is its first member: the others are the same words under another name.
        text = re.sub(r"\bstruct\s*\{[^{}]*\}\s*;", "", text)
        text = re.sub(r"\bunion\s*\{([^{};]*;)[^{}]*\}\s*;", r"\1", text)
        for body, name in re.findall(r"typedef struct\s*\{([^{}]*)\}\s*(\w+)\s*;", text):
            at, members = 0, {}
            for width, member, dim in re.findall(r"uint(8|16|32)_t\s+(\w+)\s*(?:\[\s*(\w+)\s*\])?\s*;", body):
                size = int(width) // 8
                at = (at + size - 1) // size * size
                members[member] = at
                at += size * (int(dim, 0) if dim else 1)
            self.structs[name] = members

    def value(self, name):
        """A macro's number: a cast one, or the sum of a number and a macro."""
        if name not in self.macros:
            return None
        total = 0
        for term in re.sub(r"\(\s*\(?\s*uint\d+_t\s*\)?|[()]", " ", self.macros[name]).split("+"):
            term = term.strip()
            if re.fullmatch(r"0[xX][0-9A-Fa-f]+[uUlL]*|\d+[uUlL]*", term):
                total += int(term.rstrip("uUlL"), 0)
            else:
                part = self.value(term)
                if part is None:
                    return None
                total += part
        return total


class Place:
    """One described register in a header. `at` is its offset there, None when
    the header does not say it; `fields` its field macros, by the description's
    names for them, a value being a mask. `whole` is False for a register of
    which this chip has some fields only."""

    def __init__(self, register, at, fields, whole=True):
        self.register, self.at, self.fields, self.whole = register, at, fields, whole


def prefixed(h, *prefixes):
    """The masks behind the first of the prefixes a header uses: a field, not
    its single bits (PL_0) - those lie inside it."""
    for prefix in prefixes:
        found = {m[len(prefix):]: h.value(m) for m in h.macros if m.startswith(prefix)}
        if found:
            return {n: v for n, v in found.items() if not re.search(r"_\d+$", n)}
    return {}


CHANNEL = (("CCR", "CFGR", ("CFGR", "CFG")), ("CNDTR", "CNTR", ("CNTR",)), ("CPAR", "PADDR", ("PADDR",)),
           ("CMAR", "MADDR", ("MADDR",)))
FLAGS = (("ISR", "INTFR", ("GIF", "TCIF", "HTIF", "TEIF")), ("IFCR", "INTFCR", ("CGIF", "CTCIF", "CHTIF", "CTEIF")))


def dma(h, controller, channels, base, flags_at):
    """The places of some channels of a controller whose first described
    register is at `base`, their flags' struct at `flags_at`."""
    for ch in channels:
        at = h.value(f"DMA{controller}_Channel{ch}_BASE")
        for ours, member, spelled in CHANNEL:
            yield Place(f"{ours}{ch}", at + h.structs["DMA_Channel_TypeDef"][member] - base,
                        prefixed(h, *[f"DMA_{s}{ch}_" for s in spelled]))
    for ours, member, kinds in FLAGS:
        fields = {f"{k}{ch}": h.value(f"DMA_{k}{ch}") for k in kinds for ch in channels}
        yield Place(ours, flags_at + h.structs["DMA_TypeDef"][member] - base, fields, whole=False)


def dma_controllers(h):
    """{controller: its channels}, by the macros of their addresses."""
    out = {}
    for m in h.macros:
        found = re.fullmatch(r"DMA(\d)_Channel(\d+)_BASE", m)
        if found:
            out.setdefault(int(found[1]), []).append(int(found[2]))
    return {c: sorted(chs) for c, chs in out.items()}


def bdma_v1(h):
    """Every controller's channels but those of the block below."""
    for controller, channels in dma_controllers(h).items():
        base = h.value(f"DMA{controller}_BASE")
        apart = f"DMA{controller}_EXTEN_BASE" in h.macros
        yield from dma(h, controller, [c for c in channels if not (apart and c >= 8)], base, base)


def bdma_v1_extend(h):
    """The channels past the seventh of a controller that has them apart."""
    for controller, channels in dma_controllers(h).items():
        flags = h.value(f"DMA{controller}_EXTEN_BASE")
        if flags is not None:
            yield from dma(h, controller, [c for c in channels if c >= 8],
                           h.value(f"DMA{controller}_BASE") + 0x90, flags)


def block(h, struct, *registers, whole=True):
    """The places of a block that is one struct in a header, for a header that
    has it: (our register, its member, its fields' macros by our names)."""
    members = h.structs.get(struct)
    if members is not None:
        for ours, member, fields in registers:
            yield Place(ours, members[member], {name: h.value(macro) for name, macro in fields.items()}, whole)


def named(h, prefix):
    """The field macros of one register by their own names, bar the single bits
    of a field, which WCH names by a number after it (WWDG_CTLR_T0)."""
    return {m[len(prefix):]: m for m in h.macros if m.startswith(prefix) and not m[-1].isdigit()}


def iwdg_v1(h):
    return block(h, "IWDG_TypeDef", ("KR", "CTLR", {"KEY": "IWDG_KEY"}), ("PR", "PSCR", {"PR": "IWDG_PR"}),
                 ("RLR", "RLDR", {"RL": "IWDG_RL"}), ("SR", "STATR", {"PVU": "IWDG_PVU", "RVU": "IWDG_RVU"}))


def wwdg_v1(h):
    return block(h, "WWDG_TypeDef", ("CR", "CTLR", named(h, "WWDG_CTLR_")), ("CFR", "CFGR", named(h, "WWDG_CFGR_")),
                 ("SR", "STATR", named(h, "WWDG_STATR_")))


def crc_v1(h):
    return block(h, "CRC_TypeDef", ("DR", "DATAR", {"DR": "CRC_DATAR_DR"}), ("IDR", "IDATAR", {"IDR": "CRC_IDR_IDATAR"}),
                 ("CR", "CTLR", {"RESET": "CRC_CTLR_RESET"}))


def rng_v1(h):
    return block(h, "RNG_TypeDef", ("CR", "CR", named(h, "RNG_CR_")), ("SR", "SR", named(h, "RNG_SR_")),
                 ("DR", "DR", {}))


def i2c_v1(h):
    """The registers every chip has whole; those with fields of some parts
    alone, whole where the header has the SMBus; and RTR, where it has the
    member. WCH cuts the address in three and names DATAR's field its own way."""
    def like(registers):
        return [(r, r, named(h, f"I2C_{r}_")) for r in registers]
    smbus = "I2C_CTLR1_SMBUS" in h.macros
    yield from block(h, "I2C_TypeDef", *like(["CTLR2", "CKCFGR"]), ("DATAR", "DATAR", {"DR": "I2C_DR_DATAR"}),
                     ("OADDR2", "OADDR2", {"ENDUAL": "I2C_OADDR2_ENDUAL", "ADD2": "I2C_OADDR2_ADD2"}))
    yield from block(h, "I2C_TypeDef", *like(["CTLR1", "STAR2"]),
                     ("STAR1", "STAR1", named(h, "I2C_STAR1_") | {"ADD10": "I2C_STAR1_ADD10"}), whole=smbus)
    if "I2C_TypeDef" in h.structs:
        address = sum(h.value(f"I2C_OADDR1_{part}") for part in ("ADD0", "ADD1_7", "ADD8_9"))
        yield Place("OADDR1", h.structs["I2C_TypeDef"]["OADDR1"],
                    {"ADD": address, "ADDMODE": h.value("I2C_OADDR1_ADDMODE")})
    if "RTR" in h.structs.get("I2C_TypeDef", {}):
        yield from block(h, "I2C_TypeDef", *like(["RTR"]))


def spi_v1(h):
    """The registers every chip has whole; those with fields of some parts
    alone; and the I2S's, where the header has the members."""
    def like(registers):
        return [(r, r, named(h, f"SPI_{r}_")) for r in registers]
    yield from block(h, "SPI_TypeDef", *like(["CTLR1", "DATAR", "CRCR", "RCRCR", "TCRCR"]))
    yield from block(h, "SPI_TypeDef", *like(["CTLR2", "STATR", "HSCR"]), whole=False)
    if "I2SCFGR" in h.structs.get("SPI_TypeDef", {}):
        yield from block(h, "SPI_TypeDef", *like(["I2SCFGR", "I2SPR"]))
    if "SPI_HSCR_HSRXEN2" in h.macros:
        yield Place("HSCR", None, {"HSRXEN2": h.value("SPI_HSCR_HSRXEN2")}, whole=False)


TIMER = {
    "CR1": ("CTLR1", "CEN UDIS URS OPM DIR CMS ARPE CKD=CTLR1_CKD CMP_BK CAPOV CAPLVL"),
    "CR2": ("CTLR2", "CCPC CCUS CCDS MMS TI1S OIS1 OIS1N OIS2 OIS2N OIS3 OIS3N OIS4"),
    "SMCR": ("SMCFGR", "SMS TS MSM ETF ETPS ECE ETP"),
    "DIER": ("DMAINTENR", "UIE CC1IE CC2IE CC3IE CC4IE COMIE TIE BIE UDE CC1DE CC2DE CC3DE CC4DE COMDE TDE"),
    "SR": ("INTFR", "UIF CC1IF CC2IF CC3IF CC4IF COMIF TIF BIF CC1OF CC2OF CC3OF CC4OF"),
    "EGR": ("SWEVGR", "UG CC1G CC2G CC3G CC4G COMG TG BG"),
    "CCMR1": ("CHCTLR1", "CC1S OC1FE OC1PE OC1M OC1CE CC2S OC2FE OC2PE OC2M OC2CE IC1PSC IC1F IC2PSC IC2F"),
    "CCMR2": ("CHCTLR2", "CC3S OC3FE OC3PE OC3M OC3CE CC4S OC4FE OC4PE OC4M OC4CE IC3PSC IC3F IC4PSC IC4F"),
    "CCER": ("CCER", "CC1E CC1P CC1NE CC1NP CC2E CC2P CC2NE CC2NP CC3E CC3P CC3NE CC3NP CC4E CC4P CC4NP"),
    "CNT": ("CNT", "CNT"), "PSC": ("PSC", "PSC"), "ARR": ("ATRLR", "ARR"), "RCR": ("RPTCR", "REP"),
    "CCR1": ("CH1CVR", "CCR=CCR1 LEVEL=LEVEL1"), "CCR2": ("CH2CVR", "CCR=CCR2 LEVEL=LEVEL2"),
    "CCR3": ("CH3CVR", "CCR=CCR3 LEVEL=LEVEL3"), "CCR4": ("CH4CVR", "CCR=CCR4 LEVEL=LEVEL4"),
    "BDTR": ("BDTR", "DTG LOCK OSSI OSSR BKE BKP AOE MOE"), "DCR": ("DMACFGR", "DBA DBL"),
    "DMAR": ("DMAADR", "DMAB=DMAR_DMAB"),
    "AUX": ("AUX", "CAPCH2_ED=AUX_CAPCH2_ED CAPCH3_ED=AUX_CAPCH3_ED CAPCH4_ED=AUX_CAPCH4_ED"),
    "SPEC": ("SPEC", "PWM_OC1=SPEC_PWM_OC1 PWM_OC2=SPEC_PWM_OC2 PWM_OC3=SPEC_PWM_OC3 PWM_OC4=SPEC_PWM_OC4 "
                     "TOGGLE=SPEC_TOGGLE"),
    "DTCR": ("TIM2_DTCR", "OC1N_EN OC2N_EN DT1_P DT1N_P DT2_P DT2N_P DT1 DT2"),
}
WCH_OWN = ("AUX", "SPEC", "DTCR", "CMP_BK", "CAPOV", "CAPLVL", "LEVEL")


def timer_v1(h):
    """The timers' one struct. A field macro carries no register's name, so
    TIMER says which register has which; one it does not name is a register of
    no description, and fails. A register or a field that is WCH's alone
    (WCH_OWN) is asked for only of a header that has it."""
    members = h.structs.get("TIM_TypeDef")
    if members is None:
        return
    named_here = set()
    for ours, (member, spelled) in TIMER.items():
        pairs = [(f.partition("=")[0], "TIM_" + (f.partition("=")[2] or f)) for f in spelled.split()]
        named_here.update(m for _, m in pairs)
        fields = {f: h.value(m) for f, m in pairs if m in h.macros or not (ours in WCH_OWN or f in WCH_OWN)}
        if fields:
            at = next((members[m] for m in (member, f"{member}_R32", f"{member}__R32") if m in members), None)
            yield Place(ours, at, fields)
    for m in h.macros:
        # Not a field: a single bit of one (TIM_CKD_0) and an argument of WCH's library (TIM_OCMode_PWM1).
        if re.fullmatch(r"TIM_[A-Z0-9]+(_[A-Z0-9]+)*", m) and not re.search(r"_\d+$", m) and m not in named_here \
                and h.value(m) is not None:
            yield Place(m, None, {})


def usart_v1(h):
    """One struct in every header. M_EXT is spelled by its values, whose widest
    is the field's mask; CTLR4 is a member of one header's struct alone."""
    fields = {r: named(h, f"USART_{r}_") for r in ("STATR", "DATAR", "BRR", "CTLR1", "CTLR2", "CTLR3", "GPR", "CTLR4")}
    fields["CTLR1"] = {n: m for n, m in fields["CTLR1"].items() if not n.startswith("M_EXT")}
    if "USART_CTLR1_M_EXT5" in h.macros:
        fields["CTLR1"]["M_EXT"] = "USART_CTLR1_M_EXT5"
    if "USART_CTLR1_OVER8" in h.macros:     # `named` takes its number for a bit's
        fields["CTLR1"]["OVER8"] = "USART_CTLR1_OVER8"
    fields["CTLR4"] = {n: m for n, m in fields["CTLR4"].items() if not n.startswith("CHECK_") or n == "CHECK_SEL"}
    return block(h, "USART_TypeDef", *[(r, r, f) for r, f in fields.items() if r in h.structs["USART_TypeDef"]])


VERSIONS = {"bdma_v1": bdma_v1, "bdma_v1_extend": bdma_v1_extend, "iwdg_v1": iwdg_v1, "wwdg_v1": wwdg_v1,
            "crc_v1": crc_v1, "rng_v1": rng_v1, "i2c_v1": i2c_v1, "spi_v1": spi_v1,
            "timer_v1": timer_v1, "usart_v1": usart_v1}


MISSING = "described, and no macro in the header"


class Known:
    """A disagreement the manual settles: the version, a register, a field and
    what is said there (these three as fnmatch patterns), and a macro only the
    headers it applies to have."""

    def __init__(self, version, register, field, said, needs, why):
        self.version, self.register, self.field, self.said, self.needs, self.why = \
            version, register, field, said, needs, why


KNOWN = [
    Known("bdma_v1", "ISR", "*8", "the header's mask 0x[1248], *", "__CH32V20x_H",
          "the CH32V203's header: channel 8 at the place the CH32V303's DMA2 gives it in its second register. "
          "CH32FV2x_V3xRM 11.3.1 has it at bits 28 to 31"),
    Known("bdma_v1", "IFCR", "*8", MISSING, "__CH32V20x_H",
          "the same header names no clear bit of channel 8; 11.3.2 does"),
    Known("bdma_v1_extend", "IFCR", "*8", "the header's mask 0x?0000000, *", "DMA_CGIF8",
          "the CH32V303's header: channel 8's clear bits at the place an eighth channel would have in INTFCR. "
          "11.3.12 has them at bits 0 to 3 of the second register"),
    Known("bdma_v1_extend", "IFCR", "*1[01]", MISSING, "DMA_CGIF8",
          "the same header names no clear bit past channel 8's; 11.3.12 does"),
    Known("bdma_v1_extend", "IFCR", "*9", MISSING, "DMA_CGIF8", "the same"),
    Known("rng_v1", "CR", "CED", MISSING, "RNG_CR_RNGEN",
          "no bit to turn the clock check off: CH32FV2x_V3xRM 29.3.1 reserves bits 31 to 4"),
    *[Known("timer_v1", "CCER", "CC4NP", MISSING, header,
            "bits 14 and 15 are reserved: CH32V003RM 10.4.9, CH32V00XRM 11.4.9, CH32X035RM 12.4.9 and CH32FV2x_V3xRM "
            "14.4.9, against which the CH32V203's header names the bit")
      for header in ("__CH32V00x_H", "__CH32V00X_H", "__CH32X035_H", "__CH32V30x_H")],
    *[Known("timer_v1", register, "*", "the header's mask 0xffff, described at 0, 32 bits", "TIM_CEN",
            "the description has the width of ST's 32-bit timers; these count 16 bits, and the row of features says so")
      for register in ("CNT", "ARR", "CCR1", "CCR2", "CCR3", "CCR4", "DMAR")],
    Known("timer_v1", "CR1", "CAP*", "*not described", "TIM_CAPLVL",
          "capture extras of the CH32V00x and the CH32X035, bits 14 and 15 of CTLR1: ch32v00x/tim.hpp"),
    Known("timer_v1", "CCR?", "LEVEL", "*not described", "TIM_CAPLVL", "the captured level those extras put at bit 16"),
    Known("timer_v1", "CR1", "CMP_BK", "*not described", "TIM_CMP_BK",
          "the CH32X035's comparator as a break input, CH32X035RM 12.4.1: docs/ch32x035/tim.md, its gap list"),
    Known("timer_v1", "SPEC", "", "*", "TIM_SPEC_TOGGLE",
          "the CH32X035's alternate output, CH32X035RM 12.4.21, where ST's description has OR: the same gap list"),
    Known("timer_v1", "AUX", "", "*", "TIM_AUX_CAPCH2_ED",
          "the CH32V303's captures of both edges, CH32FV2x_V3xRM 14.4.21, at the same place: ch32vx03/tim.hpp"),
    Known("timer_v1", "DTCR", "", "*", "TIM_DT1",
          "the CH32V006's dead time on TIM2, CH32V00XRM 12.4.17, at the place of BDTR: ch32v00x/tim.hpp"),
    *[Known("usart_v1", register, field, MISSING, chip, why)
      for chip, why in (("__CH32V00x_H", "CH32V003RM 12.10.1 and 12.10.4 reserve the bits"),
                        ("__CH32V00X_H", "CH32V00XRM 14.8.1 and 14.8.4 reserve them"),
                        ("__CH32V20x_H", "CH32FV2x_V3xRM 18.10.1 and 18.10.4 give them to the CH32V30x's lots alone"),
                        ("__CH32X035_H", "CH32X035RM 14.10.1 and 14.10.4 reserve them"))
      for register, field in (("STATR", "RX_BUSY"), ("STATR", "MS_ERR"), ("CTLR1", "M_EXT"))],
    Known("usart_v1", "CTLR2", "LBCL", MISSING, "__CH32V00X_H", "no synchronous mode: CH32V00XRM 14.8.5 reserves it"),
    Known("usart_v1", "CTLR2", "C*", MISSING, "__CH32V00X_H", "CPHA, CPOL and CLKEN: the same"),
    Known("usart_v1", "CTLR3", "[NS]*", MISSING, "__CH32V00X_H", "no smartcard: 14.8.6 reserves NACK and SCEN"),
    Known("usart_v1", "GPR", "GT", MISSING, "__CH32V00X_H", "no guard time: 14.8.7"),
    Known("usart_v1", "CTLR3", "ONEBIT", "the header's mask 0x800, not described", "USART_CTLR3_ONEBIT",
          "CH32FV2x_V3xRM 18.10.6 reserves bits 31 to 11"),
    Known("usart_v1", "CTLR1", "OVER8", "the header's mask 0x8000, not described", "USART_CTLR1_OVER8",
          "the CH32V203's header: bit 15 is M_EXT's in 18.10.4, and of the CH32V30x alone"),
]


def span(mask):
    """A mask's position and width, None for one that is not a run of bits."""
    if not mask:
        return None
    pos = (mask & -mask).bit_length() - 1
    run = mask >> pos
    return (pos, run.bit_length()) if run & (run + 1) == 0 else None


def compare(regs, places):
    """What a header says otherwise: (register, field, text) for each."""
    described = {}
    for r in regs:          # a register described in two views (an output's, an input's) has the fields of both
        described.setdefault(r.name, []).append(r)
    for p in places:
        views = described.get(p.register)
        if views is None:
            yield p.register, "", "the header has it, the description has not"
            continue
        r = views[0]
        if p.at is not None and p.at != r.offset:
            yield r.name, "", f"at 0x{p.at:02x}, described at 0x{r.offset:02x}"
        ours = {f.name: (f.pos, f.width) for view in views for f in view.fields}
        for name, mask in p.fields.items():
            if mask is None:
                yield r.name, name, MISSING
            elif name not in ours:
                yield r.name, name, f"the header's mask 0x{mask:x}, not described"
            elif span(mask) != ours[name]:
                yield r.name, name, f"the header's mask 0x{mask:x}, described at {ours[name][0]}, {ours[name][1]} bits"
        if p.whole and p.fields:
            for name in ours:
                if name not in p.fields:
                    yield r.name, name, MISSING


def main():
    root = os.environ.get("BRIO_WCH_HEADERS")
    if not root:
        print("skipped: BRIO_WCH_HEADERS does not name the directory of WCH's device headers, "
              "which this repository may not carry")
        return SKIPPED
    headers = [Header(p) for p in sorted(glob.glob(f"{root}/**/*.h", recursive=True))]
    descriptions = st.described(sys.argv[1])
    failed = False
    for version in sorted({os.path.basename(p)[:-4] for p in glob.glob(f"{st.ROOT}/brio/wch/regs/*.hpp")} - set(VERSIONS)):
        print(f"{version}: no entry in VERSIONS")
        failed = True
    for version in sys.argv[2:] or sorted(VERSIONS):
        known = [k for k in KNOWN if k.version == version]
        seen, sources, unknown = set(), [], {}
        for h in headers:
            places = list(VERSIONS[version](h))
            if not places:
                continue
            sources.append(h)
            for register, field, said in dict.fromkeys(compare(descriptions[version], places)):
                hits = [k for k in known if fnmatch.fnmatchcase(register, k.register) and k.needs in h.macros
                        and fnmatch.fnmatchcase(field, k.field) and fnmatch.fnmatchcase(said, k.said)]
                seen.update((id(k), h.name) for k in hits)
                if not hits:
                    unknown.setdefault((register, field, said), []).append(h.name)
        print(f"{version}: {len(descriptions[version])} registers against {len(sources)} headers, "
              f"{len(known)} known disagreements")
        for (register, field, said), names in unknown.items():
            print(f"  {register}{'.' + field if field else ''}: {said}\n      in {', '.join(names)}")
            failed = True
        for k in known:
            for h in sources:
                if k.needs in h.macros and (id(k), h.name) not in seen:
                    print(f"  recorded but not found in {h.name}: {k.register}.{k.field} {k.said}")
                    failed = True
        if not sources:
            print("  no header has it")
            failed = True
    return 1 if failed else 0


if __name__ == "__main__":
    sys.exit(main())
