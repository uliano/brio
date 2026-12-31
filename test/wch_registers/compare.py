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


def block(h, struct, *registers):
    """The places of a block that is one struct in a header, for a header that
    has it: (our register, its member, its fields' macros by our names)."""
    members = h.structs.get(struct)
    if members is not None:
        for ours, member, fields in registers:
            yield Place(ours, members[member], {name: h.value(macro) for name, macro in fields.items()})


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


VERSIONS = {"bdma_v1": bdma_v1, "bdma_v1_extend": bdma_v1_extend, "iwdg_v1": iwdg_v1, "wwdg_v1": wwdg_v1,
            "crc_v1": crc_v1, "rng_v1": rng_v1}


MISSING = "described, and no macro in the header"


class Known:
    """A disagreement the manual settles: the version, a register, a field and
    what is said there (these two as fnmatch patterns), and a macro only the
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
    described = {r.name: r for r in regs}
    for p in places:
        r = described.get(p.register)
        if r is None:
            yield p.register, "", "the header has it, the description has not"
            continue
        if p.at is not None and p.at != r.offset:
            yield r.name, "", f"at 0x{p.at:02x}, described at 0x{r.offset:02x}"
        ours = {f.name: (f.pos, f.width) for f in r.fields}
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
                hits = [k for k in known if k.register == register and k.needs in h.macros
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
