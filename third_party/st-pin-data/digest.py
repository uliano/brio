#!/usr/bin/env python3
"""Make the digest of this directory from ST's own published files.

    python3 -I digest.py <STM32_open_pin_data> <HAL directory>

The first argument is a checkout of
https://github.com/STMicroelectronics/STM32_open_pin_data, of which the files
mcu/STM32{F4,G0,G4,H5}*.xml and mcu/IP/GPIO-STM32{F4,G0,G4,H5}*.xml are read.
The second holds one directory per family (stm32g0xx, stm32g4xx, stm32h5xx)
with three headers of ST's HAL drivers: stm32g0xx_ll_dmamux.h,
stm32g4xx_hal_dma.h with stm32g4xx_hal_dma_ex.h, and stm32h5xx_hal_dma.h.

It writes pins/<version>.txt and requests/<family>.txt beside itself, in the
format README.md states. It reads the files as data and stops at the first
thing it does not understand: a pad with two numbers for one signal, a part
with no GPIO version, a request whose value is not a number.
"""

import collections
import glob
import os
import re
import sys
import xml.etree.ElementTree as tree

HERE = os.path.dirname(os.path.abspath(__file__))

# A pad's own capabilities, on every pad, that no table of a chip names.
EVERYWHERE = re.compile(r"GPIO|(ADC|DAC)\d*_EXTI\d+")


def stop(text):
    sys.exit("digest.py: " + text)


def children(node, tag):
    return [c for c in node if c.tag.rsplit("}")[-1] == tag]


def pad_of(name):
    """"PC14-OSC32_IN (PC14)" is PC14; a supply pin is None."""
    m = re.match(r"P([A-K])(\d+)(?!\d)", name)
    return (m[1], int(m[2])) if m else None


def header_of(part):
    """The device header that serves a part: STM32G474C(B-C-E)Tx is STM32G474xx."""
    line, rest = part[:9], part[9:]
    flash = re.match(r"[A-Z]\(?([0-9A-Z])", rest)[1]
    if line == "STM32F401":
        return line + ("xC" if flash in "BC" else "xE")
    if line == "STM32F411":
        return line + "xE"
    if line in ("STM32F410", "STM32F412"):
        return line + rest[0] + "x"
    if line == "STM32G411":
        return line + ("xC" if flash == "C" else "xB")
    return line + "xx"


def functions(path):
    """{pad: {signal: function number}} of one GPIO version."""
    out = {}
    for pin in children(tree.parse(path).getroot(), "GPIO_Pin"):
        pad = pad_of(pin.get("Name"))
        if pad is None:
            continue
        for signal in children(pin, "PinSignal"):
            numbers = [v.text for p in children(signal, "SpecificParameter") if p.get("Name") == "GPIO_AF"
                       for v in children(p, "PossibleValue")]
            if len(numbers) != 1 or not re.match(r"GPIO_AF\d+_", numbers[0]):
                stop(f"{path}: {pin.get('Name')} {signal.get('Name')}: {numbers}")
            number = int(re.match(r"GPIO_AF(\d+)_", numbers[0])[1])
            if out.setdefault(pad, {}).setdefault(signal.get("Name"), number) != number:
                stop(f"{path}: {pin.get('Name')} {signal.get('Name')} has two numbers")
    return out


def pins(source):
    versions = collections.defaultdict(list)
    for path in sorted(glob.glob(os.path.join(source, "mcu", "STM32*.xml"))):
        root = tree.parse(path).getroot()
        if root.get("Family") not in ("STM32F4", "STM32G0", "STM32G4", "STM32H5"):
            continue
        version = [ip.get("Version") for ip in children(root, "IP") if ip.get("Name") == "GPIO"]
        if len(version) != 1:
            stop(f"{path}: GPIO versions {version}")
        versions[version[0]].append(root)
    for version, roots in sorted(versions.items()):
        number = functions(os.path.join(source, "mcu", "IP", f"GPIO-{version}_Modes.xml"))
        cells = collections.defaultdict(set)   # (pad, number or -1, signal) -> the headers it is on
        parts, headers = [], set()
        for root in roots:
            name = root.get("RefName")
            header = header_of(name)
            headers.add(header)
            bonded, supplies = collections.Counter(), []
            for pin in children(root, "Pin"):
                pad = pad_of(pin.get("Name"))
                if pad is None:
                    if "VREF" in pin.get("Name") and "+" in pin.get("Name"):
                        supplies.append(pin.get("Name"))
                    continue
                bonded[pad[0]] |= 1 << pad[1]
                for signal in children(pin, "Signal"):
                    signal = signal.get("Name")
                    if not EVERYWHERE.fullmatch(signal):
                        cells[pad, number.get(pad, {}).get(signal, -1), signal].add(header)
            ports = " ".join(f"{port}={mask:04X}" for port, mask in sorted(bonded.items()))
            parts.append(" ".join(["part", name, header, root.get("Package"), ports] + sorted(set(supplies))))
        # A signal of the version that no part's file lists is a peripheral none of them has.
        short = re.sub(r"_gpio.*", "", version)
        file = re.sub(r"[()]", "", short) + ".txt"
        with open(os.path.join(HERE, "pins", file), "w", encoding="ascii") as out:
            out.write(f"# GPIO-{version}_Modes.xml and the {len(roots)} parts that name it. README.md states the format.\n")
            out.write(f"headers {' '.join(sorted(headers))}\n")
            out.write("\n".join(sorted(parts)) + "\n")
            for (pad, af, signal), on in sorted(cells.items()):
                where = "" if on == headers else " " + " ".join(sorted(on))
                out.write(f"P{pad[0]}{pad[1]} {af if af >= 0 else '+'} {signal}{where}\n")


def defines(path):
    return re.findall(r"^#define[ \t]+(\w+)[ \t]+(\(.*?\)|\w+)[ \t]*(?:/\*.*)?$",
                      open(path, encoding="utf-8").read(), re.M)


def number_of(text, name):
    """A plain number, or ST's sum of the bits of a field (DMAMUX_RGxCR_SIG_ID_4 is bit 4)."""
    total = 0
    for term in text.strip("()").split("|"):
        term = term.strip()
        if re.fullmatch(r"(0x[0-9A-Fa-f]+|\d+)U?", term):
            total |= int(term.rstrip("U"), 0)
        elif re.fullmatch(r"DMAMUX_(RGxCR_SIG|CxCR_SYNC)_ID_\d", term):
            total |= 1 << int(term[-1])
        else:
            stop(f"{name} is {text}")
    return total


def requests(source):
    def write(family, origin, rows):
        with open(os.path.join(HERE, "requests", family + ".txt"), "w", encoding="ascii") as out:
            out.write(f"# {origin}. README.md states the format.\n")
            for kind, number, name in rows:
                out.write(f"{kind} {number} {name}\n")

    def rows(path, kind, prefix, skip=r"$^"):
        found = [(kind, number_of(value, name), name[len(prefix):]) for name, value in defines(path)
                 if name.startswith(prefix) and not re.match(skip, name[len(prefix):])]
        if not found:
            stop(f"{path}: no {prefix}")
        return sorted(set(found), key=lambda r: (r[1], r[2]))

    path = os.path.join(source, "stm32g0xx", "stm32g0xx_ll_dmamux.h")
    write("stm32g0", "stm32g0xx_ll_dmamux.h",
          rows(path, "request", "LL_DMAMUX_REQ_", r"GEN_") +
          rows(path, "generator", "LL_DMAMUX_REQ_GEN_", r"\d$|NO_EVENT|POL_"))
    folder = os.path.join(source, "stm32g4xx")
    write("stm32g4", "stm32g4xx_hal_dma.h and stm32g4xx_hal_dma_ex.h",
          rows(os.path.join(folder, "stm32g4xx_hal_dma.h"), "request", "DMA_REQUEST_") +
          rows(os.path.join(folder, "stm32g4xx_hal_dma_ex.h"), "generator", "HAL_DMAMUX1_REQ_GEN_", r"NO_EVENT|(RISING|FALLING)"))
    path = os.path.join(source, "stm32h5xx", "stm32h5xx_hal_dma.h")
    one = rows(path, "request", "GPDMA1_REQUEST_")
    if [r for r in rows(path, "request", "GPDMA2_REQUEST_") if r not in one]:
        stop("the two GPDMA of the STM32H5 number their requests differently")
    write("stm32h5", "stm32h5xx_hal_dma.h, GPDMA1 and GPDMA2 alike", one)


if __name__ == "__main__":
    if len(sys.argv) != 3:
        sys.exit(__doc__)
    pins(sys.argv[1])
    requests(sys.argv[2])
