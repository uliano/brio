#!/usr/bin/env python3
"""Hold the chips' tables of brio/stm32*/ against ST's own data.

A family's tables say which pad carries which signal under which function
number, and which request a DMA channel is given for a peripheral. ST
publishes the same facts as data: third_party/st-pin-data is a digest of them,
and its README.md says where they come from. The STM32F4's requests are in no
file of ST's that a program can read, so stm32f4_requests.txt copies them from
the reference manuals.

    compare.py [-v] [header pattern ...]        e.g. compare.py 'STM32G0*'

brio's side is the compiler's answer, never a reading of the source: a file of
chips/ is compiled for every device header of its family, and a second one for
every package, into rows (rows.hpp) that are taken out of the object file.
Nothing is run. Without the ARM compiler the comparison is skipped, with exit
status 77. BRIO_ARM_GCC names the compiler if it is not where brio's toolchain
file expects it; BRIO_JOBS limits the compilations at a time.

It works both ways: a cell brio has and ST has not is a difference, and so is
one ST has and brio leaves out. known.py lists the differences allowed, each
with its reason, the signals of ST's that no table of brio's names, and the
tables brio says it has not read. It fails on a difference that file does not
list, on a signal nobody claims, and on an entry that matches nothing any more.
"""

import collections
import concurrent.futures
import fnmatch
import glob
import os
import re
import shutil
import struct
import subprocess
import sys
import tempfile

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.dirname(os.path.dirname(HERE))
DATA = os.path.join(ROOT, "third_party", "st-pin-data")
sys.path.insert(0, HERE)

import known  # noqa: E402

SKIPPED = 77
ROW = struct.Struct("<16s20scB3H")      # rows.hpp's Row
ADDITIONAL = 0xFFFF                     # a pad's additional function has no number

CORE = {"f4": ["-mcpu=cortex-m4", "-mfpu=fpv4-sp-d16", "-mfloat-abi=hard"],
        "g0": ["-mcpu=cortex-m0plus"],
        "g4": ["-mcpu=cortex-m4", "-mfpu=fpv4-sp-d16", "-mfloat-abi=hard"],
        "h5": ["-mcpu=cortex-m33"]}

# ST's signals each table of brio's answers for. The names are ST's after
# `plain`, below; a table a family has not got is simply not in its rows.
PADS = {
    "SPI pads": ("h5", r"SPI\d_(SCK|MISO|MOSI|NSS|RDY)"),
    "I2C pads": ("h5", r"I2C\d_(SCL|SDA|SMBA)"),
    "USB pads": ("f4", r"USB_OTG_[FH]S_D[MP]"),
    "ADC pads": ("f4 g4 h5", r"ADC\d_IN[PN]?\d+"),
    "COMP pads": ("g0 g4", r"COMP\d_IN[PM]"),
    "DAC pads": ("f4 g0 g4 h5", r"DAC\d?_OUT\d"),
    "WKUP1 pad": ("f4", r"WKUP1"),
    "WKUP2 pad": ("f4", r"WKUP2"),
    "WKUP3 pad": ("f4", r"WKUP3"),
    "wake-up pads": ("h5", r"WKUP\d"),
    "wake-up pins": ("g0", r"WKUP\d"),
    "RTC_AF1 pad": ("f4", r"RTC_AF1"),
    "RTC_AF2 pad": ("f4", r"RTC_AF2"),
    "dead battery": ("g0 g4 h5", r"UCPD_CC"),
}
REQUESTS = {
    "SPI requests": ("f4 g0 g4 h5", r"SPI\d_[RT]X"),
    "I2C requests": ("f4 g0 g4 h5", r"I2C\d_[RT]X"),
    "FMPI2C requests": ("f4", r"FMPI2C1_[RT]X"),
    "USART requests": ("f4 g0 g4 h5", r"(LPUART|USART)\d+_[RT]X"),
    "ADC requests": ("f4 g0 g4 h5", r"ADC\d"),
    "DAC requests": ("f4 g0 g4 h5", r"DAC\d(_CH\d)?"),
    "QUADSPI requests": ("f4", r"QUADSPI"),
    "TIM requests": ("g0 g4", r"TIM\d+_(UP|CH\d|TRIG|COM)"),
    "DMAMUX inputs": ("g0 g4", r"EXTI\d+|CH\d|LPTIM\d_OUT"),
}


def plain(family, header, signal):
    """ST's name for a signal, in the one spelling the rows use."""
    signal = re.sub(r"^UART", "USART", signal)
    signal = signal.replace("CHANNEL", "CH")
    signal = re.sub(r"^UCPD\d_CC\d$", "UCPD_CC", signal)
    signal = re.sub(r"^(PWR|SYS)_WKUP", "WKUP", signal)
    if signal == "WKUP":
        signal = "WKUP1"
    elif header == "STM32F446xx" and re.match(r"WKUP\d", signal):
        signal = f"WKUP{int(signal[4:]) + 1}"    # ST's data counts from 0 here, the manual from 1
    signal = re.sub(r"^EXTI_LINE", "EXTI", signal)
    signal = re.sub(r"^DMAMUX1?_CH(\d)(_EVT)?$", r"CH\1", signal)
    if family == "g0":
        signal = re.sub(r"_(TRIG_)?COM$", "_TRIG", signal)
    return signal


class Part:
    """One part file of ST's: its package, the pads it bonds."""

    def __init__(self, words):
        self.name, self.header, self.package = words[:3]
        self.pins = int(re.search(r"\d+", self.package)[0])
        self.ports = {w[0]: int(w[2:], 16) for w in words[3:] if re.fullmatch(r"[A-K]=[0-9A-F]{4}", w)}
        self.vref = "VREF+" in words or "VREF_+" in words


class Chip:
    """What ST's data says of the parts one device header covers."""

    def __init__(self, family, header):
        self.family, self.header = family, header
        self.parts, self.cells, self.version = [], set(), set()
        self.requests = collections.defaultdict(set)     # "requests" and "inputs"

    def bonds(self, port, pin):
        return any((p.ports.get(port, 0) >> pin) & 1 for p in self.parts)


def read_digest(chips):
    for path in sorted(glob.glob(os.path.join(DATA, "pins", "*.txt"))):
        mine, parts, cells = [], [], []
        for line in open(path, encoding="ascii"):
            word = line.split()
            if word[0] == "headers":
                mine = [chips[h] for h in word[1:] if h in chips]
                if not mine:
                    break
            elif word[0] == "part":
                parts.append(Part(word[1:]))
            elif word[0] != "#":
                number = ADDITIONAL if word[1] == "+" else int(word[1])
                cells.append((word[0][1], int(word[0][2:]), number, word[2], [w.strip("[],") for w in word[3:]]))
        for chip in mine:
            chip.parts += [p for p in parts if p.header == chip.header]
            for port, pin, number, name, only in cells:
                cell = (plain(chip.family, chip.header, name), port, pin, number)
                chip.version.add(cell)
                if not only or chip.header in only:
                    chip.cells.add(cell)


def instance_of(signal):
    return re.match(r"(?:DAC(?=\d$)|[A-Z0-9]*?[A-Z]\d*(?=_|$)|.*)", signal)[0]


def read_requests(chips):
    """The DMAMUX's and the GPDMA's numbers, and the STM32F4's places. A request
    of a peripheral the device header does not declare is not the part's."""
    def declared(chip, text, signal):
        name = instance_of(signal)
        names = {name, name.replace("USART", "UART"), name + "ext"}        # I2S2_EXT_RX is of I2S2ext
        return any(re.search(rf"^#define\s+{n}(_BASE)?\s", text, re.M) for n in names)

    for chip in chips.values():
        text = open(header_path(chip), encoding="utf-8", errors="replace").read()
        rows = []
        if chip.family == "f4":
            on = False
            for line in open(os.path.join(HERE, "stm32f4_requests.txt"), encoding="ascii"):
                word = line.split()
                if not word or word[0] == "#":
                    continue
                if word[0] == "table":
                    controller, on = int(word[1]), chip.header in word[2:]
                elif on:
                    for stream, names in enumerate(word[1:]):
                        rows += [("request", n, (controller, stream, int(word[0]))) for n in names.split("/") if n != "-"]
        else:
            for line in open(os.path.join(DATA, "requests", f"stm32{chip.family}.txt"), encoding="ascii"):
                word = line.split()
                if word[0] != "#":
                    rows.append((word[0], word[2], (int(word[1]), 0, 0)))
        for kind, name, place in rows:
            signal = plain(chip.family, chip.header, name)
            always = re.fullmatch(r"MEM2MEM|GENERATOR\d|EXTI\d+|CH\d", signal)
            if always or declared(chip, text, signal):
                chip.requests["inputs" if kind == "generator" else "requests"].add((signal, *place))


def header_path(chip):
    return os.path.join(ROOT, "third_party", f"cmsis-device-{chip.family}", "Include", chip.header.lower() + ".h")


def compiler():
    return os.environ.get("BRIO_ARM_GCC") or shutil.which("arm-none-eabi-g++", path="/sw/arm-none-eabi/bin") \
        or shutil.which("arm-none-eabi-g++")


def rows_of(gcc, where, family, header, package=()):
    """The rows chips/ has for one header, or for one package of it. Where brio
    refuses the package, the sentence it does that with."""
    source = f"packages_stm32{family}.cpp" if package else f"stm32{family}.cpp"
    stem = os.path.join(where, "_".join([header, *package]).replace("=", "_"))
    command = [gcc, "-mthumb", *CORE[family], "-std=gnu++23", "-Os", "-fno-exceptions", "-fno-rtti", "-c",
               "-I", os.path.join(ROOT, "brio"), "-I", os.path.join(ROOT, "third_party", "cmsis-core"),
               "-I", os.path.join(ROOT, "third_party", f"cmsis-device-{family}", "Include"),
               f"-D{header}", *(f"-DBRIO_STM32{family.upper()}_PACKAGE_{d}" for d in package),
               os.path.join(HERE, "chips", source), "-o", stem + ".o"]
    done = subprocess.run(command, capture_output=True, text=True)
    if done.returncode:
        refusal = re.search(r"error: (?:static assertion failed: |#error )(.*)", done.stderr)
        if package and refusal:
            return refusal[1]
        sys.exit(f"{header} {' '.join(package)}: chips/{source} does not compile\n{done.stderr[:4000]}")
    objcopy = re.sub(r"g\+\+$", "objcopy", gcc)
    subprocess.run([objcopy, "-O", "binary", "--only-section=.st_tables", stem + ".o", stem + ".bin"], check=True)
    blob = open(stem + ".bin", "rb").read()
    out = []
    for at in range(0, len(blob) - ROW.size + 1, ROW.size):
        table, signal, port, pin, a, b, c = ROW.unpack_from(blob, at)
        if table[0] == 0:
            break
        out.append((table.rstrip(b"\0").decode(), signal.rstrip(b"\0").decode(), port.decode().strip("\0"), pin, a, b, c))
    return out


class Report:
    def __init__(self):
        self.problems = collections.defaultdict(list)    # what is wrong -> where
        self.used = set()
        self.judged = collections.defaultdict(lambda: [0, set()])    # (family, table) -> cells, distinct cells
        self.allowed = collections.Counter()
        self.unread = collections.defaultdict(list)

    def known(self, entries, header, table, cell=None, side=None):
        """The entry of known.py that covers this, if any."""
        for e in entries:
            if fnmatch.fnmatchcase(header, e.headers) and (e.table == table or re.fullmatch(e.table, table)) \
                    and (side is None or (e.side == side and re.fullmatch(e.cell, cell))):
                self.used.add(e)
                return e
        return None

    def differ(self, chip, table, cell, side, where=""):
        if self.known(known.DIFFERENT, chip.header, table, cell, side):
            self.allowed[chip.family, table] += 1
            return
        says = "brio has it, ST's data has not" if side == "brio" else "ST's data has it, brio has not"
        self.problems[f"{table}: {cell}: {says}"].append(chip.header + where)

    def count(self, chip, table, cells):
        entry = self.judged[chip.family, table]
        entry[0] += len(cells)
        entry[1] |= set(cells)


def pad_text(cell):
    signal, port, pin, number = cell
    return f"{signal} P{port}{pin}" + ("" if number == ADDITIONAL else f" AF{number}")


def request_text(cell):
    signal, a, b, c = cell
    return f"{signal} {a}" + (f"/{b}/{c}" if b or c else "")


def compare_chip(chip, rows, report):
    read = {r[0]: r[4] for r in rows if r[1] == "read"}
    have = collections.defaultdict(set)
    for table, signal, port, pin, a, b, c in rows:
        if signal != "read":
            have[table].add((signal, port, pin, a) if table in PADS else (signal, a, b, c))
    for table in have:
        if table not in PADS and table not in REQUESTS:
            report.problems[f"{table}: compare.py does not know this table"].append(chip.header)
    # An F4 part's wake-up and RTC pads have a function number 0 in one of ST's files.
    numberless = {"WKUP1 pad", "WKUP2 pad", "WKUP3 pad", "RTC_AF1 pad", "RTC_AF2 pad"}

    for table, (families, pattern) in {**PADS, **REQUESTS}.items():
        if chip.family not in families.split():
            continue
        pads = table in PADS
        if pads and not chip.parts:
            continue
        if pads:
            source, version = chip.cells, chip.version
        else:
            source = version = chip.requests["inputs" if table == "DMAMUX inputs" else "requests"]
        theirs = {c for c in source if re.fullmatch(pattern, c[0])}
        whole = {c for c in version if re.fullmatch(pattern, c[0])}
        if table in numberless:
            theirs, whole = ({(*c[:3], ADDITIONAL) for c in s} for s in (theirs, whole))
        mine = have[table]
        if table == "wake-up pins":             # brio says which there are, not where
            mine = {(c[0], "", 0, 1) for c in mine}
            theirs = whole = {(c[0], "", 0, 1) for c in theirs}
        if not read.get(table, 0):
            if mine:
                report.problems[f"{table}: rows of a table said to be unread"].append(chip.header)
            if theirs or table in read:
                if report.known(known.NOT_READ, chip.header, table):
                    report.unread[chip.family, table].append(chip.header)
                else:
                    report.problems[f"{table}: brio has not read it, and known.py does not say so"].append(chip.header)
            continue
        text = (lambda c: c[0]) if table == "wake-up pins" else pad_text if pads else request_text
        for cell in sorted(mine - theirs):
            # A pad no package of this header bonds is judged by the version's other parts.
            if pads and cell[1] and not chip.bonds(cell[1], cell[2]) and cell in whole:
                continue
            report.differ(chip, table, text(cell), "brio")
        for cell in sorted(theirs - mine):
            report.differ(chip, table, text(cell), "ST")
        report.count(chip, table, mine | theirs)

    claimed = [p for f, p in PADS.values() if chip.family in f.split()]
    unclaimed(chip, "pads", {c[0] for c in chip.cells}, claimed, known.NO_PAD_TABLE, report)
    claimed = [p for f, p in REQUESTS.values() if chip.family in f.split()]
    unclaimed(chip, "requests", {c[0] for s in chip.requests.values() for c in s}, claimed, known.NO_REQUEST_TABLE, report)


def unclaimed(chip, what, signals, claimed, entries, report):
    for signal in sorted(signals):
        hits = [e for e in entries if chip.family in e.families.split() and re.fullmatch(e.signal, signal)]
        if any(re.fullmatch(p, signal) for p in claimed):
            if hits:
                report.problems[f"{signal}: known.py says no table names it, and one does"].append(chip.header)
        elif hits:
            report.used.add((chip.family, hits[0]))
        else:
            report.problems[f"{signal}: no table of brio's names this signal, and known.py does not say why"].append(chip.header)


def compare_package(chip, build, rows, report):
    """One package: the bonded pads and the reference pad."""
    name = " ".join(build)
    pins = int(re.search(r"\d+", build[0])[0])
    parts = [p for p in chip.parts if p.pins == pins]
    if len(build) > 1:
        parts = [p for p in parts if p.package.startswith("UFQFPN") == build[1].endswith("=1")]
    if isinstance(rows, str) or not next(r[4] for r in rows if r[:2] == ("bonded", "read")):
        if report.known(known.NOT_READ, chip.header, f"bonded {pins}"):
            report.unread[chip.family, "bonded"].append(f"{chip.header}/{pins}")
        else:
            report.problems[f"bonded, {name}: brio has not read it, and known.py does not say so"].append(chip.header)
        return
    mine = {(r[2], pin) for r in rows if r[0] == "bonded" and r[2] for pin in range(16) if (r[4] >> pin) & 1}
    vref = [r[4] for r in rows if r[:2] == ("VREF+", "pad")]
    for part in parts:
        where = f" {part.name} ({part.package})"
        if report.known(known.OTHER_PINOUT, part.name, "bonded"):
            continue
        theirs = {(port, pin) for port, mask in part.ports.items() for pin in range(16) if (mask >> pin) & 1}
        for port, pin in sorted(mine ^ theirs):
            report.differ(chip, "bonded", f"{pins}: P{port}{pin}", "brio" if (port, pin) in mine else "ST", where)
        report.count(chip, "bonded", {(pins, *c) for c in mine | theirs})
        if vref:
            if bool(vref[0]) != part.vref:
                report.differ(chip, "VREF+", f"{pins}: VREF+", "brio" if vref[0] else "ST", where)
            report.count(chip, "VREF+", {(pins, part.package)})


def main():
    arguments = sys.argv[1:]
    verbose = "-v" in arguments
    patterns = [a for a in arguments if a != "-v"]
    gcc = compiler()
    if not gcc:
        print("SKIPPED: brio's tables are read out of the ARM compiler's objects, and there is no arm-none-eabi-g++ "
              "in /sw/arm-none-eabi/bin or on the PATH (BRIO_ARM_GCC names one elsewhere)")
        return SKIPPED

    chips = {}
    for family in CORE:
        for path in sorted(glob.glob(os.path.join(ROOT, "third_party", f"cmsis-device-{family}", "Include", "stm32*.h"))):
            stem = os.path.basename(path)[:-2]
            if stem != f"stm32{family}xx":
                header = "STM32" + stem[5:7].upper() + stem[7:9] + ("xx" if stem.endswith("xx") else stem[9:])
                header = next((h for h in re.findall(r"defined\s*\((\w+)\)", open(os.path.join(os.path.dirname(path),
                               f"stm32{family}xx.h"), errors="replace").read()) if h.lower() == stem), header)
                if not patterns or any(fnmatch.fnmatchcase(header, p) for p in patterns):
                    chips[header] = Chip(family, header)
    read_digest(chips)
    read_requests(chips)

    report = Report()
    with tempfile.TemporaryDirectory() as where, \
            concurrent.futures.ThreadPoolExecutor(int(os.environ.get("BRIO_JOBS") or os.cpu_count() or 1)) as pool:
        wanted = []
        for chip in chips.values():
            if not chip.parts:
                if report.known(known.NOT_READ, chip.header, "ST's data"):
                    report.unread[chip.family, "ST's data"].append(chip.header)
                else:
                    report.problems["ST's data has no part of this header"].append(chip.header)
            wanted.append((chip, ()))
            if chip.family == "f4":
                continue                        # no table of the F4's depends on the package
            for pins in sorted({p.pins for p in chip.parts}):
                count = f"PINS={pins}"
                if chip.family == "g4" and pins == 48:
                    wanted += [(chip, (count, "UFQFPN=0")), (chip, (count, "UFQFPN=1"))]
                else:
                    wanted.append((chip, (count,)))
        made = pool.map(lambda w: rows_of(gcc, where, w[0].family, w[0].header, w[1]), wanted)
        for (chip, build), rows in zip(wanted, made):
            if build:
                compare_package(chip, build, rows, report)
            else:
                compare_chip(chip, rows, report)

    if not patterns:
        for name in ("DIFFERENT", "NOT_READ", "OTHER_PINOUT"):
            for e in getattr(known, name):
                if e not in report.used:
                    report.problems["known.py: nothing matches this any more"].append(f"{name}: {tuple(e)}")
        for name in ("NO_PAD_TABLE", "NO_REQUEST_TABLE"):
            for e in getattr(known, name):
                for f in e.families.split():
                    if (f, e) not in report.used:
                        report.problems["known.py: nothing matches this any more"].append(f"{name}: stm32{f}: {e.signal}")
    total = distinct = 0
    for (family, table), (cells, different) in sorted(report.judged.items()):
        total, distinct = total + cells, distinct + len(different)
        print(f"stm32{family}  {table:17} {cells:5} cells, {len(different):4} distinct, "
              f"{report.allowed[family, table]:3} differences listed")
    for (family, table), headers in sorted(report.unread.items()):
        print(f"stm32{family}  {table:17} not judged: {' '.join(headers) if verbose else str(len(headers)) + ' of them'}")
    for problem, places in report.problems.items():
        print(f"{problem}\n    " + "\n    ".join(places))
    print(f"{len(chips)} device headers, {len(wanted)} compilations, {total} cells judged, {distinct} distinct, "
          f"{len(report.problems)} problems")
    return 1 if report.problems else 0


if __name__ == "__main__":
    sys.exit(main())
