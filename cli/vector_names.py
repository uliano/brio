"""brio's vector names guard - a function that wears a vector's name on a
part that has no such vector.

A program binds an interrupt by defining a function under the name the
startup code's vector table references: the startup code's own definitions
are weak, and the program's takes their place. The name is all that joins
the two. On a part whose USART2 shares its line with the LPUART2 the table
references `USART2_LPUART2_IRQHandler`; a program that defines
`USART2_IRQHandler` there compiles and links, the linker throws the function
away as unused, and the interrupt enters the default handler.

    python3 cli/vector_names.py [--quiet] IMAGE.elf...

`brio check` runs it over every image its link guard builds, on every
stratum. For every image given:

  - the INPUTS are the object files the link map (firmware-<name>.map beside
    the image) says it loaded and the archive members it says it took, read
    themselves: the image's own symbol table no longer holds a function the
    linker threw away. An input that cannot be read FAILS the image, and so
    does a map that is not this image's: the image missing, its sections at
    other addresses or of other sizes than the map states, or an input
    written after it. Two members of one name in an archive are both judged,
    since the map does not say which the linker took;
  - the STARTUP OBJECT is the input that holds the section `.vectors`, and
    the names the part's table knows are the symbols that object's
    relocations reference - the table's slots, and on the RP2350's Hazard3
    the trap entries, which call a handler by its name;
  - the function of any other input whose name has the family's handler
    naming form (the *_FORM patterns below) must be one of those names. A
    name the table does not reference is REFUSED, with the part and the
    nearest name its table has; so is a name the table does reference on a
    function that does not answer to it, being static or defined in C++
    without `extern "C"`.

A SOURCE WRITTEN FOR SEVERAL PARTS of a family may define the handler of a
peripheral one of them does not have (TIM8's, on a CH32V203). Nothing can
raise that interrupt, so such a function is no finding: it passes, and the
summary line names it. It is told from a wrong name by two facts: another
part's startup code of the same family uses the name, and THIS part's table
names none of the peripherals it names. The names are read as peripherals for
that (units() below): USART3_4_LPUART1 is USART3, USART4 and LPUART1, and
DMA1_Ch4_7 is the DMA1's channels 4 to 7. So USART2_IRQHandler on a part whose
table has USART2_LPUART2_IRQHandler is a wrong name, and so is
DMA1_Ch4_7_DMAMUX1_OVR_IRQHandler where it has
DMA1_Ch4_5_DMAMUX1_OVR_IRQHandler: the part has the peripheral, and its
interrupt goes by another name.

A FUNCTION OF THE PROGRAM'S OWN may wear the form and be no vector's
(Error_Handler(), HAL_UART_IRQHandler() called from the real handler). One that
an input of the program refers to - a call, an address taken - passes, and so
does a static one, which the compiler keeps only for a reference inside its
file. The names the family's startup sources use are no program's own: under
one of those a function is judged whoever refers to it.

On the RP2040 and the RP2350 a peripheral's handler name is a macro of the
chip's `hardware/regs/intctrl.h` - isr_uart0 is isr_irq20 there - and the
table holds the name it expands to: a function under the macro's own name was
compiled where that header was not included, and is REFUSED saying so.

On the QingKe families the form is any lower-case name that ends in
`_handler`, and ordinary functions are named so too: there a function under
C++'s own linkage is the program's own as well, referred to or not.

On the AVR the compiler refuses a misspelt ISR() name before there is an
image (-Wmisspelled-isr, an error under the recipe's -Werror); what is left
for this guard is a vector's number past the part's table.

Read with Python alone: the link map, the objects' section headers, symbol
tables and relocations. Exit status 0 when every image passes, 1 otherwise."""

import difflib
import functools
import glob
import os
import re
import struct
import sys

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))

SHT_SYMTAB, SHT_RELA, SHT_REL = 2, 4, 9
SHF_ALLOC = 0x2
SHN_UNDEF, SHN_ABS, SHN_COMMON = 0, 0xFFF1, 0xFFF2
STT_NOTYPE, STT_FUNC = 0, 2
STB_LOCAL = 0

# The handler naming forms. CMSIS's, the vendors' on every family whose
# header comes from one, is judged everywhere: WCH's and Raspberry Pi's own
# examples write it too, and brio's startup code on those parts answers to
# other names. The others are judged where the table itself uses them.
CMSIS_FORM = r"[A-Z][A-Za-z0-9_]*_(?:IRQ)?Handler"
TABLE_FORMS = (
    r"isr_[a-z0-9_]+",          # rp2040, rp2350: the SDK's names
    r"[a-z0-9_]+_handler",      # ch32v00x, ch32vx03, ch32x035: brio's startup code's names
    r"__vector_[0-9]+",         # avrxt: avr-libc's names
)
LOOSE_FORM = TABLE_FORMS[1]     # the form ordinary functions wear too


class Unreadable(Exception):
    pass


def section_headers(d):
    if len(d) < 0x34 or d[:4] != b"\x7fELF" or d[4] != 1 or d[5] != 1:
        raise Unreadable("not a 32-bit little-endian ELF")
    shoff, = struct.unpack_from("<I", d, 0x20)
    size, num, strndx = struct.unpack_from("<HHH", d, 0x2E)
    rows = [struct.unpack_from("<IIIIIIIIII", d, shoff + i * size) for i in range(num)]
    names = rows[strndx][4]
    return [{"name": cstr(d, names + r[0]), "type": r[1], "flags": r[2], "addr": r[3], "off": r[4], "size": r[5],
             "link": r[6], "info": r[7]} for r in rows]


def cstr(d, at):
    return d[at:d.index(b"\0", at)].decode("ascii", "replace")


def read_object(d):
    """What one object says: {"table": it holds `.vectors`, "refs": the
    symbols its allocated sections' relocations reference, "defs":
    [(function's symbol, local)]}. Debug and unwind sections reference every
    function and are left out."""
    try:
        sections = section_headers(d)
        table = any(s["name"] == ".vectors" and s["size"] for s in sections)
        refs, defs = set(), []
        for s in sections:
            if s["type"] == SHT_SYMTAB:
                strings = sections[s["link"]]["off"]
                symbols = [struct.unpack_from("<IIIBBH", d, s["off"] + 16 * k) for k in range(s["size"] // 16)]
                names = [cstr(d, strings + y[0]) if y[0] else "" for y in symbols]
                for (_, _, _, info, _, shndx), name in zip(symbols, names):
                    if name and (info & 0xF) in (STT_NOTYPE, STT_FUNC) and \
                            shndx not in (SHN_UNDEF, SHN_ABS, SHN_COMMON):
                        defs.append((name, (info >> 4) == STB_LOCAL))
        for s in sections:
            if s["type"] not in (SHT_REL, SHT_RELA):
                continue
            target = sections[s["info"]]
            if not target["flags"] & SHF_ALLOC or target["name"].startswith((".ARM.ex", ".eh_frame")):
                continue
            step = 12 if s["type"] == SHT_RELA else 8
            for k in range(s["size"] // step):
                info, = struct.unpack_from("<I", d, s["off"] + step * k + 4)
                name = names[info >> 8]
                if name:
                    refs.add(name)
        return {"table": table, "refs": refs, "defs": defs}
    except (struct.error, IndexError, ValueError, UnboundLocalError) as e:
        raise Unreadable("does not parse (%s)" % e)


def archive_members(d, where):
    """[(member's name, its bytes)] of an ar archive, the GNU long names and
    the thin form (whose members are files of their own) included. A name may
    come twice: ar keeps files of one name from two directories side by
    side."""
    thin = d[:8] == b"!<thin>\n"
    if not thin and d[:8] != b"!<arch>\n":
        raise Unreadable("not an archive")
    members, long_names, at = [], b"", 8
    try:
        while at + 60 <= len(d):
            head = d[at:at + 60]
            name, size = head[:16].decode("ascii").rstrip(), int(head[48:58])
            at += 60
            if name in ("/", "/SYM64/"):
                at += size + (size & 1)
                continue
            if name == "//":
                long_names = d[at:at + size]
                at += size + (size & 1)
                continue
            if re.fullmatch(r"/\d+", name):
                off = int(name[1:])
                name = long_names[off:long_names.index(b"\n", off)].decode("ascii", "replace")
            name = name[:-1] if name.endswith("/") else name
            if thin:
                with open(os.path.join(where, name), "rb") as f:
                    members.append((name, f.read()))
            else:
                members.append((name, d[at:at + size]))
                at += size + (size & 1)
    except (ValueError, IndexError) as e:
        raise Unreadable("its archive does not parse (%s)" % e)
    return members


@functools.lru_cache(maxsize=None)
def read_file(path, mtime):
    """[read_object()] of a file, or {member: [read_object()]} of an archive,
    one entry per member of the name; kept, since the images of one build
    share their toolchain's."""
    with open(path, "rb") as f:
        d = f.read()
    if d[:4] == b"\x7fELF":
        return [read_object(d)]
    out = {}
    for name, member in archive_members(d, os.path.dirname(path)):
        if member[:4] == b"\x7fELF":
            out.setdefault(name, []).append(read_object(member))
    return out


def stale(text, d):
    """Why a link map is not the one of the image `d` (its bytes), or None.
    The map states every section of the image with its address and size."""
    stated = {(n, int(a, 16), int(z, 16))
              for n, a, z in re.findall(r"^([^\s*(][^\s(]*)\s+0x([0-9a-f]+)\s+0x([0-9a-f]+)", text, re.M)}
    for s in section_headers(d):
        if s["flags"] & SHF_ALLOC and s["size"] and (s["name"], s["addr"], s["size"]) not in stated:
            return "it does not state the image's section %s at 0x%x, %d bytes" % (s["name"], s["addr"], s["size"])
    return None


def map_inputs(text):
    """(the object files a link map loaded, the archive members it took as
    (archive, member)), as the map spells them."""
    files = [line[5:].strip() for line in text.splitlines() if line.startswith("LOAD ")]
    head = text[:text.find("Memory Configuration")]
    took = sorted(set(re.findall(r"^(\S.*?)\(([^()\n]+\.o(?:bj)?)\)(?=\s)", head, re.M)))
    archives = {a for a, _ in took}
    return [f for f in files if f != "linker stubs" and f not in archives and not f.endswith(".a")], took


def locate(path, base):
    """A path of the map as a file: absolute, or relative to the directory
    the link ran in - the image's own, or one above it."""
    if os.path.isabs(path):
        return path
    d = os.path.abspath(base)
    while True:
        if os.path.exists(os.path.join(d, path)):
            return os.path.join(d, path)
        if d == os.path.dirname(d):
            raise Unreadable("no such file under the link's directory")
        d = os.path.dirname(d)


def bare(symbol):
    """(the name the source wrote, whether C++ mangled it) of a function at
    namespace scope; any other C++ name - a member, a namespace's, an
    instance - is no handler's and comes back whole."""
    m = re.match(r"_ZL?(\d+)", symbol)
    if m:
        n = int(m.group(1))
        name = symbol[m.end():m.end() + n]
        if len(name) == n and re.fullmatch(r"v", symbol[m.end() + n:]):
            return name, True
    return symbol, False


def words(name):
    return set(name.split("_"))


# The words of a handler's name that say what a peripheral reports, not which
# peripheral it is. A word this list lacks counts as a peripheral's, which
# errs on the side of refusing.
FUNCTION_WORDS = re.compile(
    r"ISR|IRQHANDLER|HANDLER|BRK|UP|TRG|COM|CC|WKUP|WAKEUP|EV|ER|IN|OUT|LP|HP|SCE|OVR|GLOBAL|(?:RX|TX|IT|EP)\d*")
CHANNEL_WORD = re.compile(r"(?:CH|CHANNEL|STREAM)(\d+)")


def units(name):
    """The peripherals a handler's name names, as {(peripheral, channel)}, the
    channel None where the name gives none. A bare number carries on what
    stands before it: one more instance after an instance (USART3_4 is USART3
    and USART4), the far end of a range after a channel or an EXTI line
    (Ch4_7, EXTI9_5)."""
    out, owner, stem, last, ranged = set(), None, None, 0, False
    for w in re.sub(r"OTG_([FH]S)", r"OTG\1", name.upper()).split("_"):
        channel, instance = CHANNEL_WORD.fullmatch(w), re.fullmatch(r"(.*[A-Z])(\d+)", w)
        if not w or FUNCTION_WORDS.fullmatch(w):
            continue
        if w.isdigit() and stem is not None:
            lo, hi = sorted((last, int(w)))
            for k in range(lo, hi + 1) if ranged else (int(w),):
                out.add((owner, k) if stem == "" else (stem + str(k), None))
        elif channel and owner:
            stem, last, ranged = "", int(channel.group(1)), True
            out.discard((owner, None))
            out.add((owner, last))
        elif instance:
            owner, stem, last = w, instance.group(1), int(instance.group(2))
            ranged = stem == "EXTI"
            out.add((w, None))
        else:
            owner, stem = w, None
            out.add((w, None))
    return out


def served(name, names):
    """Whether one of `names` names a peripheral, or a channel of one, that
    `name` names too: a name that gives no channel stands for all of them."""
    return any(p == q and (c == k or c is None or k is None)
               for p, c in units(name) for n in names for q, k in units(n))


def glue_of(startup):
    """The directory of the startup source a startup object was compiled
    from; None for an object brio has no source of (the AVR's, avr-libc's
    own)."""
    source = re.sub(r"\.(?:obj|o)$", "", os.path.basename(startup))
    return next((os.path.dirname(p) for p in glob.glob(os.path.join(ROOT, "*", "src", "glue", source))), None)


@functools.lru_cache(maxsize=None)
def glue_names(glue):
    """Every word of the code, comments aside, of a project's startup
    sources: the names the family's parts use between them, one source per
    part or one source whose parts the preprocessor tells apart."""
    out = set()
    for p in glob.glob(os.path.join(glue, "startup_*")):
        with open(p, encoding="utf-8", errors="replace") as f:
            code = re.sub(r"//[^\n]*|/\*.*?\*/", "", f.read(), flags=re.S)
        out |= set(re.findall(r"[A-Za-z_][A-Za-z0-9_]*", code))
    return out


def family_names(startup):
    """glue_names() of the family a startup object belongs to."""
    glue = glue_of(startup)
    return glue_names(glue) if glue else set()


@functools.lru_cache(maxsize=None)
def macro_names(startup):
    """{a handler's name as the program writes it: the symbol it expands to}
    where the chip's header makes the names macros (the RP2040 and the
    RP2350, hardware/regs/intctrl.h)."""
    glue = glue_of(startup)
    chip = os.path.relpath(glue, ROOT).split(os.sep)[0] if glue else ""
    out = {}
    for p in glob.glob(os.path.join(ROOT, "third_party", "pico-sdk", "" if chip == "rp2040" else chip,
                                    "hardware", "regs", "intctrl.h")):
        with open(p, encoding="utf-8", errors="replace") as f:
            out.update(re.findall(r"^#define (isr_\w+) (isr_\w+)\s*$", f.read(), re.M))
    return out


def nearest(name, names):
    """The table's name closest to `name`: one that keeps every word of it
    (USART2 of USART2_IRQHandler, in USART2_LPUART2_IRQHandler) before the
    closest spelling."""
    w = words(name)
    return max(sorted(names), key=lambda n: (w <= words(n), words(n) <= w, len(w & words(n)),
                                             difflib.SequenceMatcher(None, name, n).ratio()), default=None)


def judge(table_names, objects, family=(), macros=None):
    """(the refusals over `objects`, [(input's name, read_object())], against
    the names the table references: [(symbol, the input, why, nearest)]; the
    names passed as another part's, `family` holding the names the family's
    startup sources use). `macros` holds the names that are macros of the
    chip's header, with what each expands to."""
    macros = macros or {}
    forms = [CMSIS_FORM] + [f for f in TABLE_FORMS if any(re.fullmatch(f, n) for n in table_names)]
    handler = re.compile("|".join("(?:%s)" % f for f in forms))
    loose = re.compile(LOOSE_FORM)
    known = {n for n in table_names if handler.fullmatch(n)}
    used = set().union(*[o["refs"] for _, o in objects]) if objects else set()
    out, absent = [], set()
    for where, o in objects:
        for symbol, local in o["defs"]:
            name, mangled = bare(symbol)
            if not handler.fullmatch(name):
                continue
            if name in known:
                if mangled:
                    out.append((name, where, "is defined in C++ without extern \"C\" (%s)" % symbol, name))
                elif local:
                    out.append((name, where, "is defined static", name))
                continue
            if macros.get(name) in known:
                out.append((name, where, "is a macro of hardware/regs/intctrl.h, not included where this function "
                            "was compiled", macros[name]))
                continue
            if name not in family and (local or symbol in used or (mangled and loose.fullmatch(name))):
                continue
            if name in family and not served(name, known):
                absent.add(name)
                continue
            out.append((name, where, "is referenced by no slot of the part's vector table", nearest(name, known | {m for m, s in macros.items() if s in known})))
    return out, absent


def part_of(path, startup):
    """The part an image was built for: the build's <FAMILY>_MCU (or the
    RP2350's package) from the CMake cache beside it or above, and the
    startup object's name, which keys the table."""
    d = os.path.dirname(os.path.abspath(path))
    part = None
    while part is None:
        cache = os.path.join(d, "CMakeCache.txt")
        if os.path.isfile(cache):
            with open(cache, encoding="utf-8", errors="replace") as f:
                text = f.read()
            m = re.search(r"^BRIO_MCU:\w+=(\S+)", text, re.M) or re.search(r"^\w+_MCU:\w+=(\S+)", text, re.M) or \
                re.search(r"^(RP2350)_PACKAGE:\w+=(\S+)", text, re.M)
            part = "".join(m.groups()).lower() if m else ""
        if d == os.path.dirname(d):
            break
        d = os.path.dirname(d)
    startup = re.sub(r"\.(?:obj|o)$", "", os.path.basename(startup))
    return "%s (%s)" % (part, startup) if part else startup


def check(path):
    """(the image's failures, how many functions of a handler's name it
    binds, the names it defines for a peripheral the part does not have)."""
    d, f = os.path.split(path)
    mapfile = os.path.join(d, "firmware-%s.map" % (f[:-4] if f.endswith(".elf") else f))
    try:
        with open(mapfile, encoding="utf-8", errors="replace") as m:
            text = m.read()
    except OSError as e:
        return ["its link map does not read: %s" % e], 0, set()
    try:
        with open(path, "rb") as image:
            why = stale(text, image.read())
        linked = os.path.getmtime(path)
    except (OSError, struct.error, IndexError, ValueError, Unreadable) as e:
        return ["the image does not read: %s" % e], 0, set()
    if why:
        return ["its link map is another link's: %s" % why], 0, set()
    files, members = map_inputs(text)
    objects, failures = [], []
    for name, member in [(n, None) for n in files] + members:
        try:
            at = locate(name, d)
            written = os.path.getmtime(at)
            if written > linked:
                raise Unreadable("written after the image was linked")
            read = read_file(at, written)
            if member is not None:
                read = read[member]
            elif isinstance(read, dict):
                raise Unreadable("an archive where an object was expected")
            objects += [(name if member is None else "%s(%s)" % (name, member), o) for o in read]
        except (OSError, KeyError, TypeError, Unreadable) as e:
            failures.append("unread: %s%s - %s, so a handler in it could not be judged"
                            % (name, "(%s)" % member if member else "", e))
    startup = [(n, o) for n, o in objects if o["table"]]
    if failures:
        return failures, 0, set()
    if not startup:
        return ["no input holds a vector table (a section .vectors)"], 0, set()
    table_names = set().union(*[o["refs"] for _, o in startup])
    others = [(n, o) for n, o in objects if not o["table"]]
    part = part_of(path, startup[0][0])
    refused, absent = judge(table_names, others, family_names(startup[0][0]), macro_names(startup[0][0]))
    for symbol, where, why, near in refused:
        failures.append("%s %s: the interrupt of that name enters the default handler; part %s, nearest name in "
                        "its table %s (defined in %s)" % (symbol, why, part, near, where))
    bound = {s for _, o in others for s, local in o["defs"] if s in table_names and not local}
    return failures, len(bound), absent


def run(paths, quiet=False):
    """Every image checked; 0 when all pass, 1 otherwise. Each refusal is a
    line of its own; with `quiet`, nothing for an image that passes."""
    failed = bound = 0
    absent = set()
    for p in paths:
        failures, n, others = check(p)
        bound += n
        absent |= others
        for f in failures:
            print("vector names guard FAILED %s: %s" % (p, f))
        failed += 1 if failures else 0
        if not quiet and not failures:
            print("ok %s (%d bound)" % (p, n))
    print("brio check: vector names guard - %d images, %d failed; %d handlers bound by name%s"
          % (len(paths), failed, bound,
             "; defined for another part's peripheral: %s" % ", ".join(sorted(absent)) if absent else ""))
    return 1 if failed else 0


def main(argv):
    args = argv[1:]
    paths = [a for a in args if a != "--quiet"]
    if not paths or "-h" in args or "--help" in args:
        print(__doc__)
        return 0 if paths else 2
    return run(paths, quiet="--quiet" in args)


if __name__ == "__main__":
    sys.exit(main(sys.argv))
