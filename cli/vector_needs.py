"""brio's vector needs guard - the vectors a linked image's drivers say the
program must bind, read off the image, each held against the startup code's
default handler.

Every driver that enables a line of the interrupt controller, where the use
of the line is fixed when the program is compiled, states it in the image
(brio/util/vector_need.hpp): it declares an unused constant of the
empty type `brio::NeedsVector<line>`, whose name - `NeedsVector<18>`, the
line's number inside - the compiler writes into the image's debug
information. A line enabled and left unbound sends its first interrupt into
the startup code's default handler, a spin that stops the program there,
and no time-out answers from inside it.

    python3 cli/vector_needs.py [--units] [--unjudged=NAME,...] [--quiet] IMAGE.elf...

The recipe of a family that carries the check runs it on every image right
after the link, with --units and the program's BRIO_UNJUDGED names, and the
image is refused there, before anyone can flash it; `brio check` runs it
again over every image of every stratum its link guard builds. For every
image given:

  - with --units, EVERY INPUT THE LINK MAP SHOWS LINKED (firmware-<name>.map
    beside the image: each object file and archive member, of any kind,
    that gave the image a section) is judged or named. Each is matched to
    ITS OWN compile unit by path - an object by the source path its name
    records (CMake's CMakeFiles/<target>.dir/<path>.obj) against the unit's
    DW_AT_name under its DW_AT_comp_dir, an archive member by its name -
    each unit vouching for one input only, the objects claiming theirs
    first. The unit's DW_AT_language decides: a C++ unit must record the
    recipe's level in its producer string (the compiler and the switches it
    was given), -g, -g2 or -g3 - at -g1 or -g0, or split off
    (-gsplit-dwarf), it would hold no record, and the image FAILS naming
    it; a C or an assembly unit passes, and so does an input with no unit
    whose name says it was assembled or compiled as C, because a record is
    a C++ template and cannot be in them. Any other input with no unit of
    its own - built by a rule of the program's own with no -g - FAILS,
    unless it is a member of the recipe's toolchain library (libgcc.a) or
    the program names it: --unjudged (the recipe's BRIO_UNJUDGED target
    property) holds file names, matched exactly against the input's own
    name or its archive's, and such an input is passed UNREAD and named in
    the output - the program's statement that it answers for its lines;
  - debug sections compressed by the linker or the assembler (-gz: the ELF
    compressed-section header, zlib) are read through zlib; zstd, or the
    old `.zdebug_*` form, FAILS by name;
  - the lines stated are every `NeedsVector` instance named in the debug
    strings (`.debug_str`, `.debug_line_str`, and `.debug_info` for a string
    held inline);
  - the image's vector table is found by its symbols, one of the startup
    codes in TABLES below - the table, where its first interrupt line's
    slot lies, the default handler - and an image that states a line and
    holds no known table FAILS;
  - each line stated must have its slot inside the table (by the table
    symbol's size) and holding anything but the default handler's address
    (the Thumb bit aside): a slot that holds the default FAILS, naming the
    image, the line, the slot's address and the default handler.

A driver's code that the linker threw away still leaves its debug
information, so a program that instantiates such a driver in a function it
never calls is held to the binding all the same: the guard errs towards the
binding, never away from it. Lines a program enables itself, through the
interrupt controller's own verbs, are the program's and state nothing.

The table of startup codes is the one place that knows a family: a family
whose drivers state needs adds its crt's entry here, and its recipe the
post-link run (rp2040/cmake/family.cmake shows one). Read with Python alone
- the ELF's section headers, symbol table and debug information, zlib for a
compressed section, the link map: no toolchain needed. Exit status 0 when
every image passes, 1 otherwise; a file that is no readable ELF fails,
never raises."""

import os
import re
import struct
import sys
import zlib

# The name of NeedsVector<line> as the debug information spells a class
# template's instance: the argument a decimal literal, with or without an
# unsigned suffix; a byte that cannot continue an identifier before it.
NEED = re.compile(rb"(?<![A-Za-z0-9_])NeedsVector<(\d+)[uUlL]*>")
DEBUG_STRINGS = (".debug_str", ".debug_line_str", ".debug_info")
SHF_ALLOC = 0x2
SHF_COMPRESSED = 0x800
SHT_SYMTAB = 2
SHT_NOBITS = 8
ELFCOMPRESS_ZLIB = 1

# The startup codes the guard can read: the symbol of the table, the slot
# of interrupt line 0 in it (in words), the default handler's symbol, and
# whether a slot holds a Thumb address (its bit 0 set, not compared).
TABLES = (
    # rp2040/src/glue/startup_rp2040.cpp, rp2350/src/glue/
    # startup_rp2350_arm.cpp, stm32f4/src/glue/startup_stm32f4*.cpp,
    # stm32g0/src/glue/startup_stm32g0*.cpp,
    # stm32g4/src/glue/startup_stm32g474.cpp and
    # stm32h5/src/glue/startup_stm32h5*.cpp: the Cortex-M table, sixteen
    # system words then the NVIC's lines, every unbound line a weak alias of
    # Default_Handler.
    {"table": ("_ZL12vector_table", "vector_table"), "first": 16, "default": "Default_Handler", "thumb": True},
    # rp2350/src/glue/startup_rp2350_riscv.S: the software table the trap
    # dispatch reads, one word a system line, every unbound one a weak label
    # at brio_rp2350_default_isr.
    {"table": ("brio_rp2350_irq_table",), "first": 0, "default": "brio_rp2350_default_isr", "thumb": False},
    # ch32v00x/src/glue/startup_ch32v00x.S, ch32vx03/src/glue/startup_ch32vx03.S
    # and ch32x035/src/glue/startup_ch32x035.S: the QingKe table at `_start`,
    # indexed by the interrupt number itself - its first word is an
    # instruction, the jump to the reset handler, and the core's own causes
    # (the STK at 12, the software interrupt at 14) are numbers of the same
    # table - every unbound entry a weak alias of default_handler.
    {"table": ("_start",), "first": 0, "default": "default_handler", "thumb": False},
)


class Unreadable(Exception):
    pass


class Elf:
    """The little a 32-bit little-endian ELF must say here: its sections,
    its symbols and the contents of a few of them."""

    def __init__(self, path):
        with open(path, "rb") as f:
            self.data = f.read()
        d = self.data
        if len(d) < 0x34 or d[:4] != b"\x7fELF" or d[4] != 1 or d[5] != 1:
            raise Unreadable("not a 32-bit little-endian ELF")
        try:
            shoff, = struct.unpack_from("<I", d, 0x20)
            shentsize, shnum, shstrndx = struct.unpack_from("<HHH", d, 0x2E)
            self.sections = []
            for i in range(shnum):
                name, typ, flags, addr, off, size, link, info, align, entsize = struct.unpack_from(
                    "<IIIIIIIIII", d, shoff + i * shentsize)
                if typ != SHT_NOBITS and off + size > len(d):
                    raise Unreadable("section %d runs past the end of the file (cut short?)" % i)
                self.sections.append({"name_off": name, "type": typ, "flags": flags, "addr": addr, "off": off,
                                      "size": size, "link": link})
            strtab = self.sections[shstrndx]
            for s in self.sections:
                s["name"] = self.cstr(strtab["off"] + s["name_off"])
            self.symbols = {}
            for s in self.sections:
                if s["type"] != SHT_SYMTAB:
                    continue
                names = self.sections[s["link"]]
                for k in range(s["size"] // 16):
                    st_name, value, size, info, other, shndx = struct.unpack_from("<IIIBBH", d, s["off"] + 16 * k)
                    if st_name:
                        self.symbols.setdefault(self.cstr(names["off"] + st_name), (value, size))
        except (struct.error, IndexError, ValueError) as e:
            raise Unreadable("its headers do not parse (%s)" % e)

    def cstr(self, at):
        end = self.data.index(b"\0", at)
        return self.data[at:end].decode("ascii", "replace")

    def contents(self, s):
        """A section's bytes, decompressed when the ELF says it is."""
        raw = self.data[s["off"]:s["off"] + s["size"]]
        if not (s["flags"] & SHF_COMPRESSED):
            return raw
        try:
            ch_type, ch_size, ch_align = struct.unpack_from("<III", raw, 0)
        except struct.error:
            raise Unreadable("%s is compressed and cut short" % s["name"])
        if ch_type != ELFCOMPRESS_ZLIB:
            raise Unreadable("%s is compressed with type %d, which this does not read (zlib only)"
                             % (s["name"], ch_type))
        try:
            return zlib.decompress(raw[12:])
        except zlib.error as e:
            raise Unreadable("%s does not decompress (%s)" % (s["name"], e))

    def word_at(self, addr):
        """The word the image holds at `addr`, from the allocated section
        with contents that covers it, or None."""
        for s in self.sections:
            if s["type"] == SHT_NOBITS or not (s["flags"] & SHF_ALLOC):
                continue
            if s["addr"] <= addr and addr + 4 <= s["addr"] + s["size"]:
                return struct.unpack_from("<I", self.data, s["off"] + addr - s["addr"])[0]
        return None


def debug_strings(elf):
    """The bytes of the debug sections that may hold a record's name."""
    old = [s["name"] for s in elf.sections if s["name"].startswith(".zdebug")]
    if old:
        raise Unreadable("its debug information is compressed the old way (%s), which this does not read"
                         % ", ".join(old))
    return b"".join(elf.contents(s) for s in elf.sections if s["name"] in DEBUG_STRINGS)


# ---- the units linked, and which of them the guard can vouch for -----------

# DWARF forms: the bytes each one takes in a unit's first entry, None for
# those sized by what they hold (read below).
DW_AT_NAME = 0x03
DW_AT_LANGUAGE = 0x13
DW_AT_COMP_DIR = 0x1B
DW_AT_PRODUCER = 0x25
# The DWARF language codes of C++ (DWARF 2 to 5), of C, and of assembly as
# the GNU assembler writes it.
DW_LANG_CXX = {0x04, 0x19, 0x1A, 0x21}
DW_LANG_C = {0x01, 0x02, 0x0C, 0x1D, 0x2C}
DW_LANG_ASM = {0x8001}
DW_TAG_COMPILE_UNIT = 0x11
DW_TAG_PARTIAL_UNIT = 0x3C
FIXED_FORMS = {0x05: 2, 0x06: 4, 0x07: 8, 0x0B: 1, 0x0C: 1, 0x11: 1, 0x12: 2, 0x13: 4, 0x14: 8, 0x17: 4,
               0x19: 0, 0x1C: 4, 0x1D: 4, 0x1E: 16, 0x20: 8, 0x21: 0, 0x24: 8, 0x25: 1, 0x26: 2, 0x27: 3,
               0x28: 4, 0x29: 1, 0x2A: 2, 0x2B: 3, 0x2C: 4}
ULEB_FORMS = {0x0F, 0x15, 0x1A, 0x1B, 0x22, 0x23}
# The recipe's toolchain library: its members hold no brio driver.
TOOLCHAIN_ARCHIVES = ("libgcc.a",)


def uleb(b, i):
    v = shift = 0
    while True:
        c = b[i]
        i += 1
        v |= (c & 0x7F) << shift
        shift += 7
        if not c & 0x80:
            return v, i


def sleb(b, i):
    v = shift = 0
    while True:
        c = b[i]
        i += 1
        v |= (c & 0x7F) << shift
        shift += 7
        if not c & 0x80:
            if c & 0x40:
                v -= 1 << shift
            return v, i


def compile_units(elf):
    """Every unit of the image's debug information, as a dict: `path` (its
    DW_AT_name joined to its DW_AT_comp_dir where the name is relative),
    `language` (DW_AT_language), `producer` (the compiler and the switches
    it was given) - `readable` False where the unit's first entry holds a
    form this does not read, or the unit is split off."""
    sec = {s["name"]: s for s in elf.sections}
    if ".debug_info" not in sec or ".debug_abbrev" not in sec:
        return []
    info = elf.contents(sec[".debug_info"])
    abbrev = elf.contents(sec[".debug_abbrev"])
    strs = elf.contents(sec[".debug_str"]) if ".debug_str" in sec else b""
    lstrs = elf.contents(sec[".debug_line_str"]) if ".debug_line_str" in sec else b""

    def string_at(table, off):
        end = table.index(b"\0", off)
        return table[off:end].decode("utf-8", "replace")

    units = []
    at = 0
    try:
        while at + 11 <= len(info):
            length, = struct.unpack_from("<I", info, at)
            if length >= 0xFFFFFFF0:
                raise Unreadable("a 64-bit DWARF unit, which this does not read")
            end = at + 4 + length
            version, = struct.unpack_from("<H", info, at + 4)
            i = at + 6
            if version >= 5:
                unit_type, addr_size, aoff = struct.unpack_from("<BBI", info, i)
                i += 6
                if unit_type in (4, 5):   # a skeleton or a split unit: -gsplit-dwarf
                    units.append({"path": "(a split unit)", "language": None, "producer": None,
                                  "readable": False})
                    at = end
                    continue
                if unit_type in (2, 6):   # a type unit: its signature and offset
                    i += 8 + 4
            else:
                aoff, addr_size = struct.unpack_from("<IB", info, i)
                i += 5
            code, i = uleb(info, i)
            # The abbreviation of the unit's first entry.
            j = aoff
            spec = None
            while True:
                c, j = uleb(abbrev, j)
                if c == 0:
                    break
                tag, j = uleb(abbrev, j)
                j += 1   # children
                attrs = []
                while True:
                    a, j = uleb(abbrev, j)
                    f, j = uleb(abbrev, j)
                    if f == 0x21:
                        _, j = sleb(abbrev, j)
                    if a == 0 and f == 0:
                        break
                    attrs.append((a, f))
                if c == code:
                    spec = (tag, attrs)
                    break
            name = producer = comp_dir = language = None
            readable = spec is not None and spec[0] in (DW_TAG_COMPILE_UNIT, DW_TAG_PARTIAL_UNIT)
            for a, f in (spec[1] if readable else []):
                value = None
                if f == 0x08:                     # string
                    e = info.index(b"\0", i)
                    value = info[i:e].decode("utf-8", "replace")
                    i = e + 1
                elif f == 0x0E:                   # strp
                    off, = struct.unpack_from("<I", info, i)
                    value = string_at(strs, off)
                    i += 4
                elif f == 0x1F:                   # line_strp
                    off, = struct.unpack_from("<I", info, i)
                    value = string_at(lstrs, off)
                    i += 4
                elif f == 0x01:                   # addr
                    i += addr_size
                elif f == 0x10:                   # ref_addr
                    i += 4 if version >= 3 else addr_size
                elif f in (0x0B, 0x05, 0x06):     # data1, data2, data4: a value read
                    n = {0x0B: 1, 0x05: 2, 0x06: 4}[f]
                    value = int.from_bytes(info[i:i + n], "little")
                    i += n
                elif f == 0x0F:                   # udata
                    value, i = uleb(info, i)
                elif f in FIXED_FORMS:
                    i += FIXED_FORMS[f]
                elif f in ULEB_FORMS:
                    _, i = uleb(info, i)
                elif f == 0x0D:                   # sdata
                    _, i = sleb(info, i)
                elif f in (0x09, 0x18):           # block, exprloc
                    n, i = uleb(info, i)
                    i += n
                elif f in (0x0A, 0x03, 0x04):     # block1, block2, block4
                    n = {0x0A: 1, 0x03: 2, 0x04: 4}[f]
                    size = int.from_bytes(info[i:i + n], "little")
                    i += n + size
                else:
                    readable = False
                    break
                if a == DW_AT_NAME:
                    name = value
                elif a == DW_AT_PRODUCER:
                    producer = value
                elif a == DW_AT_COMP_DIR:
                    comp_dir = value
                elif a == DW_AT_LANGUAGE:
                    language = value
            path = name or "(unnamed)"
            if name and comp_dir and not name.startswith("/"):
                path = comp_dir.rstrip("/") + "/" + name
            units.append({"path": os.path.normpath(path) if name else path, "language": language,
                          "producer": producer, "readable": readable})
            at = end
    except (struct.error, IndexError, ValueError) as e:
        raise Unreadable("its debug information does not parse (%s)" % e)
    return units


def debug_level(producer):
    """The debug level a unit's producer string records: 2 for the default
    `-g`, a number for -gN and -ggdbN, 0 for split DWARF; None where the
    string records no -g at all."""
    level = None
    for t in producer.split():
        m = re.fullmatch(r"-g(?:gdb)?(\d)?", t)
        if m:
            level = int(m.group(1)) if m.group(1) else 2
        elif t == "-gsplit-dwarf":
            return 0
    return level


def linked_inputs(mapfile):
    """The input files the link map shows contributing a section of a
    nonzero size to an allocated output section, whatever their kind:
    object files by their path, archive members as `archive(member)`. The
    linker's own stubs are no input of the program's and are left out."""
    with open(mapfile, encoding="utf-8", errors="replace") as f:
        text = f.read()
    start = text.find("Linker script and memory map")
    if start < 0:
        raise Unreadable("%s holds no memory map" % mapfile)
    inputs = set()
    output = None
    line_re = re.compile(r"^\s+(?:\S+\s+)?0x[0-9a-fA-F]+\s+0x([0-9a-fA-F]+)\s+(\S.*?)\s*$")
    for line in text[start:].splitlines():
        if line[:1] == ".":
            output = line.split()[0]
            continue
        m = line_re.match(line)
        if not m or output is None or int(m.group(1), 16) == 0:
            continue
        if output.startswith((".debug", ".comment", ".ARM.attributes", ".riscv.attributes", ".note", ".stab",
                              ".brio")):
            continue
        path = m.group(2)
        if path == "linker stubs" or path.startswith(("*", "0x")):
            continue
        inputs.add(path)
    return sorted(inputs)


def split_input(path):
    """(the archive's path or None, the object's own name or path)."""
    m = re.match(r"^(.*)\(([^()]*)\)$", path)
    return (m.group(1), m.group(2)) if m else (None, path)


def source_suffix(obj):
    """What an object's name says of its source's path: the build's suffix
    (.obj, .o) dropped and, for an object CMake made, the target's directory
    (CMakeFiles/<target>.dir/) and the `__` components it writes for `..`
    dropped - `src/apps/app.cpp` for CMakeFiles/x.dir/src/apps/app.cpp.obj.
    An archive member holds its own name, with the path a thin archive
    keeps."""
    name = obj
    for suffix in (".obj", ".o"):
        if name.endswith(suffix):
            name = name[:-len(suffix)]
            break
    name = re.sub(r"^(?:.*/)?CMakeFiles/[^/]+\.dir/", "", name)
    return [p for p in name.split("/") if p not in ("", ".", "__")]


def cmake_object_path(path):
    """A unit's path as CMake spells it in an object's name: a space or a
    colon written as `_` (cmLocalGenerator's object-name rule)."""
    return re.sub(r"[ :]", "_", path)


def assign_units(units, inputs, exempt=()):
    """{input: the index of its own unit} over every input the map lists.
    A unit belongs to the input whose source path it ends with over the most
    path components, compared as CMake writes object names; the pairs are
    taken longest first and, at the same length, the inputs in `exempt` (the
    toolchain library's members and the ones the program names) first, then
    objects, then archive members - so that a unit an exempt input owns, or
    the program's own object, vouches for no same-named input with no unit
    of its own. A unit taken by one input vouches for no other. An input
    whose name has no extension (an object not made by CMake) may match a
    unit by the stem of its path, after every exact match."""
    paths = [cmake_object_path(u["path"]).split("/") for u in units]
    pairs = []
    for i, path in enumerate(inputs):
        archive, obj = split_input(path)
        comps = source_suffix(obj)
        if not comps:
            continue
        stem_only = "." not in comps[-1]
        for k, up in enumerate(paths):
            rank = 0 if i in exempt else (2 if archive is not None else 1)
            if len(up) >= len(comps) and up[-len(comps):] == comps:
                pairs.append((0, -len(comps), rank, i, k))
            elif stem_only and len(up) >= len(comps) and up[-len(comps):-1] == comps[:-1] and \
                    up[-1].rsplit(".", 1)[0] == comps[-1]:
                pairs.append((1, -len(comps), rank, i, k))
    pairs.sort()
    taken, owner = set(), {}
    for _, _, _, i, k in pairs:
        if i in owner or k in taken:
            continue
        owner[i] = k
        taken.add(k)
    return owner


def judge_units(elf, mapfile, unjudged, units=None):
    """Every input the link map shows linked into the image is judged or
    named. Each input is matched to ITS OWN compile unit (assign_units()).
    The matched unit's language decides: a C++ unit must record the
    recipe's level of debug information (-g, -g2, -g3) in its producer, so
    that the records it would hold are there; a C or an assembly unit
    passes, no C++ template - which a record is - being in it, and so does
    an input with no unit whose name says it was assembled or compiled as C
    (an assembler given no -g writes no unit). Any other input with no unit
    of its own is refused, unless it is a member of the recipe's toolchain
    library or the program names it: `unjudged` holds file names, matched
    exactly against the input's own name or its archive's. (failures,
    notes)"""
    if units is None:
        units = compile_units(elf)
    inputs = linked_inputs(mapfile) if isinstance(mapfile, str) else list(mapfile)

    def exemption(path):
        archive, obj = split_input(path)
        archive_name = archive.rsplit("/", 1)[-1] if archive else None
        if archive_name in TOOLCHAIN_ARCHIVES:
            return "toolchain"
        return next((u for u in unjudged if u in (archive_name, obj.rsplit("/", 1)[-1])), None)

    exempt = {i for i, path in enumerate(inputs) if exemption(path)}
    owner = assign_units(units, inputs, exempt)
    failures, notes = [], []
    for i, path in enumerate(inputs):
        archive, obj = split_input(path)
        named = exemption(path)
        if named == "toolchain":
            continue
        if named:
            notes.append("%s linked unjudged, named by the program (%s)" % (path, named))
            continue
        k = owner.get(i)
        if k is None and re.search(r"\.(?:S|s|sx|asm|c)$", "/".join(source_suffix(obj))):
            continue
        if k is None:
            failures.append("unjudged: %s - no unit of the debug information is its own (compiled without "
                            "-g?), so a record it would hold could be missing; build it with the recipe's -g, or "
                            "name it as unjudged in the program's BRIO_UNJUDGED" % path)
            continue
        u = units[k]
        if not u["readable"]:
            failures.append("unjudged: %s - its unit's first entry does not read (split DWARF, or a form this "
                            "does not know)" % path)
            continue
        if u["language"] in DW_LANG_C or u["language"] in DW_LANG_ASM:
            continue
        level = debug_level(u["producer"] or "")
        if (level or 0) >= 2:
            continue
        failures.append("unjudged: %s - its unit records %s, so a record it would hold could be missing; build it "
                        "with the recipe's -g, or name it as unjudged in the program's BRIO_UNJUDGED"
                        % (path, "-g%d" % level if level is not None else "no -g level"))
    return failures, notes


def table_of(elf):
    for t in TABLES:
        sym = next((n for n in t["table"] if n in elf.symbols), None)
        if sym is not None and t["default"] in elf.symbols:
            return t, sym
    return None, None


def map_of(path):
    """The link map the family's recipe writes beside an image:
    firmware-<name>.map in the image's directory."""
    d, f = os.path.split(path)
    return os.path.join(d, "firmware-%s.map" % (f[:-4] if f.endswith(".elf") else f))


def check(path, units=False, unjudged=()):
    """(the image's failures, the lines it states, notes). With `units`,
    every input its link map shows linked is judged first (judge_units)."""
    notes = []
    try:
        elf = Elf(path)
        strings = debug_strings(elf)
        if units:
            failures, notes = judge_units(elf, map_of(path), unjudged)
            if failures:
                return failures, [], notes
    except (OSError, Unreadable) as e:
        return ["unreadable: %s" % e], [], notes
    t, sym = table_of(elf)
    lines = sorted({int(m.group(1)) for m in NEED.finditer(strings)})
    if not lines:
        return [], [], notes
    if t is None:
        return ["states lines %s, and no startup code's table the guard knows is in it" % lines], lines, notes
    base, size = elf.symbols[sym]
    default = elf.symbols[t["default"]][0]
    mask = ~1 if t["thumb"] else ~0
    failures = []
    for line in lines:
        slot = base + 4 * (t["first"] + line)
        if size == 0 or slot + 4 > base + size:
            failures.append("line %d: its slot lies outside %s (%d bytes by its symbol)" % (line, sym, size))
            continue
        word = elf.word_at(slot)
        if word is None:
            failures.append("line %d: no contents at its slot 0x%08x" % (line, slot))
        elif (word & mask) == (default & mask):
            failures.append("line %d needs a binding: its slot (0x%08x, in %s) holds the startup code's default "
                            "handler, %s" % (line, slot, sym, t["default"]))
    return failures, lines, notes


def run(paths, units=False, unjudged=(), quiet=False, summary=True):
    """Every image checked; 0 when all pass, 1 otherwise. Each failure is a
    line of its own; with `quiet`, nothing for an image that passes."""
    failed = 0
    stated = {}
    for p in paths:
        failures, lines, notes = check(p, units, unjudged)
        for n in notes:
            print("vector needs guard: %s: %s" % (p, n))
        for line in lines:
            stated[line] = stated.get(line, 0) + 1
        for f in failures:
            print("vector needs guard FAILED %s: %s" % (p, f))
        failed += 1 if failures else 0
        if not quiet and not failures:
            print("ok %s%s" % (p, " (lines %s bound)" % lines if lines else ""))
    if summary:
        print("brio check: vector needs guard - %d images, %d failed; lines stated: %s"
              % (len(paths), failed,
                 ", ".join("%d in %d" % (k, stated[k]) for k in sorted(stated)) if stated else "none"))
    return 1 if failed else 0


def main(argv):
    args = argv[1:]
    if "-h" in args or "--help" in args:
        print(__doc__)
        return 0
    units = "--units" in args
    quiet = "--quiet" in args
    unjudged = []
    paths = []
    for a in args:
        if a.startswith("--unjudged="):
            unjudged += [u for u in a[len("--unjudged="):].split(",") if u]
        elif a not in ("--units", "--quiet"):
            paths.append(a)
    if not paths:
        print(__doc__)
        return 2
    return run(paths, units=units, unjudged=unjudged, quiet=quiet, summary=not quiet)


if __name__ == "__main__":
    sys.exit(main(sys.argv))
