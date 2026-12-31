#!/usr/bin/env python3
"""Hold brio's register descriptions against ST's own files.

A description (brio/st/regs/<version>.hpp) is written from the reference
manual. Two other sources describe the same registers, and neither is
right everywhere: the device headers (third_party/cmsis-device-*) and the
SVD files (stm32*/svd). This compares the three, field by field, over every
header and every SVD of the families that carry the version:

    compare.py <the dump program> [version ...]

The dump program (dump.cpp) prints the descriptions. versions/<version>.py
says where the version's registers are in the other two sources and which
disagreements are known, each with the manual's section that settles it.

It fails on a disagreement that file does not record, and on a record
that matches nothing any more. What it compares: a register's offset and
reset value (the SVD's; a header carries none), a field's name, position,
width and, against an SVD, whether software may write it. A field one side
has and the other has not is a disagreement too.
"""

import fnmatch
import functools
import glob
import os
import re
import subprocess
import sys
import xml.etree.ElementTree as ET

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.dirname(os.path.dirname(HERE))
sys.path.insert(0, HERE)

from versions import VERSIONS  # noqa: E402


class Field:
    def __init__(self, name, pos, width, access):
        self.name, self.pos, self.width, self.access = name, pos, width, access


class Reg:
    def __init__(self, name, offset, reset):
        self.name, self.offset, self.reset = name, offset, reset
        self.family = name      # the name a repeated register's macros use: CCR for CCR3
        self.view = None
        self.fields = []


def described(program):
    """The dump, as {version: [Reg]}, a repeated register once per copy."""
    out, regs = {}, None
    copies = []
    for line in subprocess.run([program], capture_output=True, text=True, check=True).stdout.splitlines():
        word = line.split()
        if word[0] == "block":
            regs = out.setdefault(word[1], [])
        elif word[0] == "reg":
            name, offset, reset, count, stride, first, view = word[1:]
            copies = []
            for i in range(int(count)):
                full = name if int(count) == 1 else f"{name}{int(first) + i}"
                r = Reg(full, int(offset, 0) + i * int(stride, 0), int(reset, 0))
                r.family, r.view = name, None if view == "-" else view
                copies.append(r)
            regs += copies
        else:
            for r in copies:
                r.fields.append(Field(word[1], int(word[2]), int(word[3]), word[4]))
    return out


@functools.lru_cache(maxsize=None)
def header(path):
    """A device header's register structs and field macros."""
    text = open(path, encoding="utf-8", errors="replace").read()
    structs, sizes = {}, {}
    for body, name in re.findall(r"typedef struct\s*\{(.*?)\}\s*(\w+TypeDef)\s*;", text, re.S):
        body = re.sub(r"/\*.*?\*/", "", body, flags=re.S)
        at, members = 0, {}
        for width, inner, member, dim in re.findall(
                r"(?:uint(8|16|32)_t|(\w+_TypeDef))\s+(\w+)\s*(?:\[\s*(\w+)\s*\])?\s*;", body):
            n = int(dim.rstrip("Uu"), 0) if dim else 1
            if inner:           # a struct of this header, words all through: its registers are compared as its own
                at = (at + 3) // 4 * 4 + n * sizes.get(inner, 0)
                continue
            size = int(width) // 8
            at = (at + size - 1) // size * size
            if not member.upper().startswith("RESERVED"):
                if dim:
                    for i in range(n):
                        members[f"{member}{i}"] = at + i * size
                else:
                    members[member] = at
            at += n * size
        structs[name], sizes[name] = members, at
    pos = {m: int(v, 0) for m, v in re.findall(r"#define\s+(\w+)_Pos\s+\(?(\d+)U?L?\)?", text)}
    fields = {}
    for m, value in re.findall(r"#define\s+(\w+)_Msk\s+\(?\s*(0x[0-9A-Fa-f]+|\d+)U?L?\s*<<\s*\w+_Pos\s*\)?", text):
        if m in pos:
            fields[m] = (pos[m], bin(int(value, 0)).count("1"))
    return structs, fields


def number(text):
    """An SVD's number. A few (the STM32F4's SPI_I2SPR reset value) are the
    manual's hexadecimal digits without their 0x: 00000010 is 0x10."""
    return int(text, 16) if re.fullmatch(r"0[0-9A-Fa-f]+", text) else int(text, 0)


@functools.lru_cache(maxsize=None)
def svd(path):
    """An SVD's peripherals, derived ones resolved: {peripheral: [Reg]}."""
    root = ET.parse(path).getroot()
    peripherals = {p.findtext("name"): p for p in root.iter("peripheral")}
    out = {}
    for name, p in peripherals.items():
        source = peripherals.get(p.get("derivedFrom"), p) if p.find("registers") is None else p
        regs = []
        for r in source.iter("register"):
            reset = r.findtext("resetValue") or source.findtext("resetValue")
            reg = Reg(r.findtext("name"), number(r.findtext("addressOffset")), number(reset) if reset else None)
            for x in r.iter("field"):
                span = x.findtext("bitRange")
                if span:
                    high, low = (int(v) for v in span.strip("[]").split(":"))
                elif x.findtext("lsb") is not None:
                    low, high = int(x.findtext("lsb"), 0), int(x.findtext("msb"), 0)
                else:
                    low = int(x.findtext("bitOffset"), 0)
                    high = low + int(x.findtext("bitWidth") or "1", 0) - 1
                reg.fields.append(Field(x.findtext("name"), low, high - low + 1,
                                        x.findtext("access") or r.findtext("access")))
            regs.append(reg)
        out[name] = regs
    return out


def plain(name):
    """A name as the three sources can agree on it."""
    return name.upper().replace("_", "")


WRITABLE = {"rw": True, "w": True, "rc_w0": True, "rc_w1": True, "rs": True, "t": True, "port": True, "r": False}


def against_header(version, where, regs, path, say):
    structs, macros = header(path)
    present = False
    for struct, base, copies, stride, first in where.structs:
        if struct not in structs:
            continue
        present = True
        members = {}
        for i in range(copies):
            for member, at in structs[struct].items():
                name = member if copies == 1 else f"{member}{first + i}"
                members[plain(name)] = base + i * stride + at
        for name, at in members.items():
            if not any(r.offset == at for r in regs):
                say(name, "", "extra", f"at 0x{at:02x}")
    if not present:
        return False
    for r in regs:
        names = {plain(n): v for n, v in where.registers.items()}
        spelled = names.get(plain(r.family), [r.family])
        theirs = {}
        for reg_name in [*spelled, r.name]:
            for prefix in where.prefixes:
                head = f"{prefix}_{reg_name}_"
                for m, span in macros.items():
                    if m.startswith(head):
                        theirs.setdefault(m[len(head):], span)
        compare_fields(version, r, {n: (p, w, None) for n, (p, w) in theirs.items()}, say, other_readings(regs, r),
                       header_view=True)
    return True


def window(regs, peripheral, at, size):
    """The part of a block an SVD gives as a peripheral of its own, `size`
    bytes from `at`: ours of that part, and theirs at the block's offsets."""
    moved = []
    for t in peripheral:
        r = Reg(t.name, t.offset + at, t.reset)
        r.fields = t.fields
        moved.append(r)
    return [r for r in regs if at <= r.offset < at + size], moved


def against_svd(version, regs, peripheral, say):
    theirs, resets = {}, {}
    for t in peripheral:    # an SVD gives a register of two readings twice, at one offset
        whole = theirs.setdefault(t.offset, Reg(t.name, t.offset, t.reset))
        whole.fields += t.fields
        resets.setdefault(t.offset, []).append(t.reset)
    for r in regs:
        if r.offset not in theirs:
            if r.view is None:
                say(r.name, "", "absent", f"no register at 0x{r.offset:02x}")
            continue
        t = theirs[r.offset]
        if r.view is None and t.reset is not None and r.reset not in resets[r.offset]:
            say(r.name, "", "reset", f"0x{t.reset:x}, described 0x{r.reset:x}")
        compare_fields(version, r, {f.name: (f.pos, f.width, f.access) for f in t.fields}, say, other_readings(regs, r))
    for offset, t in theirs.items():
        if not any(r.offset == offset for r in regs):
            say(t.name, "", "extra", f"at 0x{offset:02x}")


def other_readings(regs, r):
    """The fields of the other readings of r's offset (a timer's capture and
    compare modes share a register): not r's, and not extra."""
    return {plain(f.name) for q in regs if q is not r and q.offset == r.offset for f in q.fields}


def compare_fields(version, r, theirs, say, others, header_view=False):
    names = VERSIONS[version].names
    left = {}
    for name, span in theirs.items():
        ours = names.get(f"{r.family}.{name}", name)
        left[plain(ours)] = (name, *span)
    if not left:
        return
    for f in r.fields:
        found = left.pop(plain(f.name), None)
        if found is None:
            say(r.name, f.name, "absent", f"described at {f.pos}, {f.width} bits")
            continue
        _, pos, width, access = found
        if (pos, width) != (f.pos, f.width):
            say(r.name, f.name, "position", f"at {pos}, {width} bits; described at {f.pos}, {f.width} bits")
        if access is not None and (access != "read-only") != WRITABLE[f.access]:
            say(r.name, f.name, "access", f"{access}, described {f.access}")
    for ours, (name, pos, width, _) in left.items():
        if ours in others:
            continue
        inside = [f for f in r.fields if f.pos <= pos and pos + width <= f.pos + f.width]
        if header_view and inside:
            continue    # a header names one bit or one value of a field too (BR_0)
        say(r.name, name, "extra", f"at {pos}, {width} bits")


def main():
    descriptions = described(sys.argv[1])
    wanted = sys.argv[2:] or sorted(descriptions)
    failed = False
    for version in sorted(set(descriptions) ^ set(VERSIONS)):
        print(f"{version}: {'no description in brio/st/regs/' if version in VERSIONS else 'no file in versions/'}")
        failed = True
    for version in wanted:
        where, regs = VERSIONS[version], descriptions[version]
        used, unknown, sources = set(), {}, 0

        def sayer(source):
            def say(register, field, what, detail):
                for i, k in enumerate(where.known):
                    if (fnmatch.fnmatch(source, k.source) and fnmatch.fnmatch(register, k.register)
                            and fnmatch.fnmatch(field, k.field) and what == k.what
                            and (k.value is None or detail.startswith(f"0x{k.value:x},"))):
                        used.add(i)
                        return
                unknown.setdefault((register, field, what, detail), []).append(source)
            return say

        for family in where.families:
            there = where.within(family)
            for path in sorted(glob.glob(f"{ROOT}/third_party/cmsis-device-{family[5:]}/Include/stm32*.h")):
                name = os.path.basename(path)
                if name == f"{family}xx.h" or not re.fullmatch(there.files, name):
                    continue
                if against_header(version, there, regs, path, sayer(name)):
                    sources += 1
            for path in sorted(glob.glob(f"{ROOT}/{family}/svd/*.svd")):
                if not re.fullmatch(there.files, os.path.basename(path)):
                    continue
                for name, peripheral in svd(path).items():
                    if re.fullmatch(there.instances, name):
                        ours, theirs = regs, peripheral
                        for pattern, (at, size) in there.windows.items():
                            if re.fullmatch(pattern, name):
                                ours, theirs = window(regs, peripheral, at, size)
                        against_svd(version, ours, theirs, sayer(f"{os.path.basename(path)}:{name}"))
                        sources += 1
        fields = sum(len(r.fields) for r in regs)
        print(f"{version}: {len(regs)} registers, {fields} fields against {sources} sources, "
              f"{len(where.known)} known disagreements")
        for (register, field, what, detail), at in sorted(unknown.items()):
            print(f"  {register}{'.' + field if field else ''}: {what}, {detail}\n      in {', '.join(at)}")
            failed = True
        for i, k in enumerate(where.known):
            if i not in used:
                print(f"  recorded but not found: {k.source} {k.register}.{k.field} {k.what}")
                failed = True
        if sources == 0:
            print(f"  no source found: is versions/{version}.py right?")
            failed = True
    return 1 if failed else 0


if __name__ == "__main__":
    sys.exit(main())
