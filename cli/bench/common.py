"""What every verb needs: the manifest, the board types, the app rosters,
the console paths, the small helpers. Nothing here drives hardware."""

import argparse
import json
import os
import re
import subprocess
import sys
import time

ROOT = os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__))))

from cli.bench.manifest import load as _load_manifest, path as manifest_path   # noqa: E402
manifest = _load_manifest()

try:
    import serial                        # pyserial
except ImportError:
    sys.exit("bench: pyserial is missing - run this with a Python 3 that has "
             "it installed (pip install --user pyserial)")

# BOARD TYPE -> everything that follows from it. A board type names a chip
# package, and the chip package is what decides which of the sibling CMake
# projects builds for it, which release preset that project uses, which
# app roster to read, and how firmware gets in. Mirrors avrxt/cmake/
# avr-mcus.cmake and samc21/CMakePresets.json by hand - keep them in sync.
#
# "project" is also why the rosters are per project: app names COLLIDE
# across the source trees (console exists in both avrxt/ and samc21/), so
# an app name alone never identifies an app.
BOARD_TYPES = {
    "db28": {"project": "avrxt", "preset": "avr128db28-release",
             "mcu": "avr128db28", "flash": "avrdude"},
    "db32": {"project": "avrxt", "preset": "avr128db32-release",
             "mcu": "avr128db32", "flash": "avrdude"},
    "db48": {"project": "avrxt", "preset": "avr128db48-release",
             "mcu": "avr128db48", "flash": "avrdude"},
    # The 64-pin PCB fitted with an AVR128DB64 (docs/boards/avr128db64.md).
    "db64": {"project": "avrxt", "preset": "avr128db64-release",
             "mcu": "avr128db64", "flash": "avrdude"},
    "da48": {"project": "avrxt", "preset": "avr128da48-release",
             "mcu": "avr128da48", "flash": "avrdude"},
    # The REV 1.2 PCB fitted with an AVR64EA48 (docs/boards/avr64ea48.md):
    # the same project, its own preset and the same avrdude over UPDI - an
    # Atmel-ICE at firmware 1.46 or later, which knows the EA's NVM.
    "ea48": {"project": "avrxt", "preset": "avr64ea48-release",
             "mcu": "avr64ea48", "flash": "avrdude"},
    "c21j": {"project": "samc21", "preset": "samc21j-release",
             "mcu": "samc21j18a", "flash": "openocd",
             "target_cfg": "target/at91samdXX.cfg"},
    # The Nucleo-G0B1RE: STM32G0B1RE behind its on-board ST-LINK/V2.1 -
    # OpenOCD again, but the ST-LINK interface and the stm32g0x target
    # script (the stm32l4x flash driver underneath, which serves the G0).
    "g0b1re": {"project": "stm32g0", "preset": "stm32g0b1re-release",
               "mcu": "stm32g0b1re", "flash": "openocd",
               "target_cfg": "target/stm32g0x.cfg"},
    # The other two G0 boards: the Nucleo-G071RB (a Nucleo-64 like the
    # G0B1RE's, around a single-bank 128 K part) and the Nucleo-G031K8
    # (a Nucleo-32). Same probe, same target script, their own presets,
    # linker scripts and startup files.
    "g071rb": {"project": "stm32g0", "preset": "stm32g071rb-release",
               "mcu": "stm32g071rb", "flash": "openocd",
               "target_cfg": "target/stm32g0x.cfg"},
    "g031k8": {"project": "stm32g0", "preset": "stm32g031k8-release",
               "mcu": "stm32g031k8", "flash": "openocd",
               "target_cfg": "target/stm32g0x.cfg"},
    # WeAct's STM32G0B1CBT6 core board: the LQFP48 G0B1 of 128 KB, no
    # probe of its own - a standalone ST-LINK on its SWD header, the same
    # target script.
    "g0b1cb": {"project": "stm32g0", "preset": "stm32g0b1cb-release",
               "mcu": "stm32g0b1cb", "flash": "openocd",
               "target_cfg": "target/stm32g0x.cfg"},
    # The STM32F4 boards, each a part of its own behind an ST-LINK:
    # the STM32F429I-DISC1 (F429ZI, the ST-LINK/V2-B on board), the
    # Nucleo-F446RE (F446RE, the V2-1 on board) and a WeAct black pill
    # (F411CE, a standalone STLINK-V3 on its SWD header). OpenOCD's
    # stm32f4x target script (the stm32f2x flash driver underneath); the
    # probe named by serial as on the G0 Nucleos.
    "f429zi": {"project": "stm32f4", "preset": "stm32f429zi-release",
               "mcu": "stm32f429zi", "flash": "openocd",
               "target_cfg": "target/stm32f4x.cfg"},
    "f446re": {"project": "stm32f4", "preset": "stm32f446re-release",
               "mcu": "stm32f446re", "flash": "openocd",
               "target_cfg": "target/stm32f4x.cfg"},
    "f411ce": {"project": "stm32f4", "preset": "stm32f411ce-release",
               "mcu": "stm32f411ce", "flash": "openocd",
               "target_cfg": "target/stm32f4x.cfg"},
    "f469ni": {"project": "stm32f4", "preset": "stm32f469ni-release",
               "mcu": "stm32f469ni", "flash": "openocd",
               "target_cfg": "target/stm32f4x.cfg"},
    # The STM32H5 boards: WeAct's 64-pin and 100-pin core boards, an
    # STM32H562 each, behind a CMSIS-DAP probe (a WeAct MiniDebug). ST's
    # target/st/stm32h5x.cfg, which only the H5 build of OpenOCD knows
    # (the manifest entry names that binary); flash.py connects under
    # reset and takes the debug-in-low-power bits back down after.
    "h562rg": {"project": "stm32h5", "preset": "stm32h562rg-release",
               "mcu": "stm32h562rg", "flash": "openocd",
               "target_cfg": "target/st/stm32h5x.cfg"},
    "h562vg": {"project": "stm32h5", "preset": "stm32h562vg-release",
               "mcu": "stm32h562vg", "flash": "openocd",
               "target_cfg": "target/st/stm32h5x.cfg"},
    # WeAct's 48-pin STM32H523 core board (an STM32H523CET6): the same
    # project, its own preset, the same target script and OpenOCD build;
    # on the desk behind an ST-LINK (the manifest entry's programmer
    # names the probe and that binary).
    "h523ce": {"project": "stm32h5", "preset": "stm32h523ce-release",
               "mcu": "stm32h523ce", "flash": "openocd",
               "target_cfg": "target/st/stm32h5x.cfg"},
    # WeAct's 48-pin STM32G474 core board (an STM32G474CEU6, UFQFPN48)
    # behind a CMSIS-DAP probe (a WeAct MiniDebug): OpenOCD's own
    # target/stm32g4x.cfg; flash.py connects under reset and takes the
    # debug-in-low-power bits back down after.
    "g474ce": {"project": "stm32g4", "preset": "stm32g474ce-release",
               "mcu": "stm32g474ce", "flash": "openocd",
               "target_cfg": "target/stm32g4x.cfg"},
    # The CH32V006K8 (QingKe V2C, RV32EC): the RISC-V target, written by
    # WCH's OpenOCD fork through a WCH-Link - a different program from
    # the SWD paths' OpenOCD, hence its own mechanism (flash.py's
    # wch_openocd_args) and its own path in the manifest (WCH_OPENOCD).
    "v006k8": {"project": "ch32v00x", "preset": "ch32v006k8-release",
               "mcu": "ch32v006k8", "flash": "wch_openocd"},
    "v006f8": {"project": "ch32v00x", "preset": "ch32v006f8-release",
               "mcu": "ch32v006f8", "flash": "wch_openocd"},
    "v003f4": {"project": "ch32v00x", "preset": "ch32v003f4-release",
               "mcu": "ch32v003f4", "flash": "wch_openocd"},
    # The CH32V203, the second WCH family and a bigger core (QingKe V4B,
    # RV32IMAC): its own project and preset, the same WCH-Link and the
    # same OpenOCD fork - but the two-wire debug port of this family,
    # not the CH32V00x's single wire.
    "v203c8": {"project": "ch32vx03", "preset": "ch32v203c8-release",
               "mcu": "ch32v203c8", "flash": "wch_openocd"},
    # The CH32V303, the third device class of the same reference manual
    # and a core with a floating-point unit (QingKe V4F, RV32IMAFC): built
    # in the ch32vx03 project from its own preset and written the same
    # way - the same OpenOCD fork, the same two-wire port, through a
    # WCH-Link of either kind.
    "v303vc": {"project": "ch32vx03", "preset": "ch32v303vc-release",
               "mcu": "ch32v303vc", "flash": "wch_openocd"},
    # The CH32V303CB on WeAct's core board, the CH32V203C8 board's PCB
    # around the 128 KB CH32V303: the same class, preset of its own,
    # written the same way.
    "v303cb": {"project": "ch32vx03", "preset": "ch32v303cb-release",
               "mcu": "ch32v303cb", "flash": "wch_openocd"},
    # The CH32X035F8U6 on WCH's evaluation board (the QFN20 edition): the
    # QingKe V4C (RV32IMAC) of the CH32X035 series, its own project and
    # preset, the same OpenOCD fork through a WCH-LinkE, over the two-wire
    # debug port this series has on PC18/PC19.
    "x035f8": {"project": "ch32x035", "preset": "ch32x035f8-release",
               "mcu": "ch32x035f8", "flash": "wch_openocd"},
    # The RP2040 boards: one chip, one preset per FLASH GEOMETRY (the
    # rp2040 project's own rule), so a Raspberry Pi Pico / Pico H and a
    # 2 MB WeAct board share rp2040-release and differ only as board
    # types - what an app's "// build: boards" line names and what a
    # docs/boards page describes. Written by OpenOCD over multidrop SWD
    # through a CMSIS-DAP probe (the Raspberry Pi Debug Probe, USB bulk
    # backend) and target/rp2040.cfg; the flash driver identifies the
    # QSPI chip itself, and a chip the 0.12.0 release does not know (a
    # WeAct board's Zetta ZD25Q16) needs the programmer entry's own
    # "openocd" (flash.py).
    "pico": {"project": "rp2040", "preset": "rp2040-release",
             "mcu": "rp2040", "flash": "openocd",
             "target_cfg": "target/rp2040.cfg"},
    "weact2040": {"project": "rp2040", "preset": "rp2040-release",
                  "mcu": "rp2040", "flash": "openocd",
                  "target_cfg": "target/rp2040.cfg"},
    # A Pico W: the same chip and flash as a Pico, but GP23/24/25/29 are
    # the radio's and the LED is on the radio chip - a board type of its
    # own so that an app which drives those pins can leave it out.
    "picow": {"project": "rp2040", "preset": "rp2040-release",
              "mcu": "rp2040", "flash": "openocd",
              "target_cfg": "target/rp2040.cfg"},
    # THE RP2350 BOARDS: ONE PHYSICAL BOARD UNDER TWO TYPES, because on
    # this chip the ARCHITECTURE is a build axis - the same silicon runs
    # a Cortex-M33 pair or a Hazard3 RISC-V pair, and which one is
    # decided by the IMAGE_DEF in the image that is flashed (rp2350/
    # cmake/family.cmake). So a board type here names a board AND an
    # architecture: weact2350b is the WeAct RP2350B core board built for
    # Arm, weact2350b-rv the same board built for RISC-V - in the
    # manifest one board with an "rv" view (board_entry below). Both are
    # written by the SAME verb: a rescue through the debug port alone,
    # then programming as core 0 of the Arm pair, then a reset - which
    # works whatever the image already in the flash was doing (flash.py's
    # rp2350_openocd_argvs), through Raspberry Pi's OpenOCD fork, the
    # only build that examines this chip's four cores.
    "weact2350b": {"project": "rp2350", "preset": "rp2350-arm-release",
                   "mcu": "rp2350", "flash": "rp2350_openocd",
                   "target_cfg": "target/rp2350.cfg"},
    "weact2350b-rv": {"project": "rp2350", "preset": "rp2350-riscv-release",
                      "mcu": "rp2350", "flash": "rp2350_openocd",
                      "target_cfg": "target/rp2350.cfg"},
    # The WeAct RP2350A core board (the QFN-60, 30 GPIO, a 16 MB flash, a
    # Pico 2's pinout), the same two architectures and the same verb.
    "weact2350a": {"project": "rp2350", "preset": "rp2350a-arm-release",
                   "mcu": "rp2350", "flash": "rp2350_openocd",
                   "target_cfg": "target/rp2350.cfg"},
    "weact2350a-rv": {"project": "rp2350", "preset": "rp2350a-riscv-release",
                      "mcu": "rp2350", "flash": "rp2350_openocd",
                      "target_cfg": "target/rp2350.cfg"},
}


def board_type(btype):
    spec = BOARD_TYPES.get(btype)
    if spec is None:
        die("unknown board type '%s' (known: %s) - a new type needs an entry "
            "in cli/bench/common.py's BOARD_TYPES" % (btype, ", ".join(sorted(BOARD_TYPES))))
    return spec

PROMPT = "> "
# The line a capture stops on: the prompt alone at the start of a line -
# once, or repeated where a console answered an empty line with another -
# so that a line ending in "> " mid-text (a tally's "  -> " cut by a read
# boundary) never stops it.
PROMPT_LINE_RE = re.compile(r"\r?(?:> )+")
DEFAULT_TIMEOUT = 60.0
SUMMARY_RE = re.compile(r"(\d+)\s+pass,\s*(\d+)\s+fail")
# The optional field a tally carries when the suite prints through a
# LineWriter that lost lines (util/testbench.hpp), and the mark the writer
# itself puts on the wire where lines are missing (util/line_writer.hpp).
LOSS_RE = re.compile(r"(\d+)\s+pass,\s*(\d+)\s+fail,\s*(\d+)\s+lost")
LOST_MARK_RE = re.compile(r"lost\s+(\d+)")
# The field a tally carries last when its letter or run skipped checks
# (TestBench::skip(), util/testbench.hpp), after the lost count if any.
SKIP_RE = re.compile(r"(\d+)\s+pass,\s*(\d+)\s+fail(?:,\s*\d+\s+lost)?,\s*(\d+)\s+skipped")
# A line a suite marks for the judge to read whole: "#<T ... :T>#", the
# same tag at both ends; "#count N" says how many the run printed.
MARKED_RE = re.compile(r"#<(\w+)\b.*:\1>#")
MARK_COUNT_RE = re.compile(r"#count\s+(\d+)")
# A stream line (util/test_round.hpp's stream_line()): its number and its
# pattern, read by cli/bench/console.py's marked_lines().
STREAM_RE = re.compile(r"#<S (\d{3}) ([A-Z]{40}) :S>#")
# A typed verdict (TestBench::within, at_least, at_most, equals;
# util/testbench.hpp, "Typed verdicts"): the name up to its last " = ",
# the value, the unit (no comma), then the bound - [lo, hi] or one of
# >=, <=, == and a number. test/test_bench_instruments mirrors it.
TYPED_RE = re.compile(r"^\s+(PASS|FAIL)\s+(.*) = (-?\d+)(?: ([^,]+))?, bound "
                      r"(?:\[(-?\d+), (-?\d+)\]|(>=|<=|==) (-?\d+))\s*$")
# A letter's first line, which the typed verdicts after it belong to: its
# key in brackets after "-- ", then its title (TestBench's banner,
# util/testbench.hpp). Only this form opens a letter; a suite's own "-- "
# heading (a benchmark's "-- 100 kHz: ...") is text, and `brio check`
# refuses the form in any source but the bench's header.
LETTER_RE = re.compile(r"^-- \[(\S)\] (.*?)\s*$")
# The banner an image built before the key entered it printed for each
# letter: "-- <title>", no bracketed key. A run of this tree's TestBench
# opens with the keyed banner before any heading of its own, so this form
# with no keyed banner in the run marks an older image.
UNKEYED_BANNER_RE = re.compile(r"^-- (?!\[)\S")
# The record a letter that never ended left for the next boot
# (util/testbench.hpp, "The breadcrumb").
HANG_RE = re.compile(r"^!! HUNG\s+letter (\S) after (\d+) verdicts")
# A letter that ends the boot on purpose says so first: for good
# (TestBench::deliberate_end(), its tally never comes), or a leg whose
# next boot resumes the letter (deliberate_leg(), ", resumed at the next
# boot", its tally after the boot).
DELIBERATE_RE = re.compile(r"^!! DELIBERATE\s+letter (\S)(, resumed at the next boot)?: (.*)$")
# A letter's tally, which closes it (TestBench::end_letter()).
TALLY_RE = re.compile(r"^\s+-> \d+ pass, \d+ fail")
# A FAIL line of any verdict, plain or typed.
FAIL_LINE_RE = re.compile(r"^\s+FAIL\s")
# A letter's tally that counts nothing: no pass, no fail and no skip (the
# skip field absent; a writer's lost field may stand).
EMPTY_TALLY_RE = re.compile(r"^\s+-> 0 pass, 0 fail(?:, \d+ lost)?\s*$")
# The line of a letter that prints figures and judges nothing, and says so
# (TestBench::figures_only()): the one thing that excuses an empty tally.
FIGURES_RE = re.compile(r"^\s+FIGURES\s")
# The suites of the AVR stratum that print their letters in a grammar of
# their own and keep no TestBench (util/testbench.hpp names them): no
# banner opens their letters, so the judge reads their tallies alone. Any
# other suite, or one the verb cannot name, prints a banner for every
# letter it runs.
NO_TESTBENCH_SUITES = ("test_avr_platform", "test_avr_nvm", "test_avr_nvheap", "test_avr_tcd",
                       "test_avr_rtc", "test_avr_clock", "test_avr_pin")
# An all-key whose set holds no letter in this image says so before its
# ALL: line (util/testbench.hpp, "The keys an image answers").
EMPTY_SET_RE = re.compile(r"^!! EMPTY\s+key (\S) runs no letter in this image")
# A suite's answer to a key its image does not hold: TestBench::handle()
# prints it, and `brio check` refuses a TestBench suite that prints it or
# another answer of its own; the seven suites without a TestBench print it
# themselves. The image's menu, `?`, lists the keys it holds.
UNKNOWN_KEY_RE = re.compile(r"^unknown letter \(\? for the menu\)\s*$")
# The menu's all-key line, which a suite prints at its boot
# (TestBench::menu()): a sign the board booted.
MENU_ALL_RE = re.compile(r"^\s+\S\s+every letter above\s*$")


def die(msg):
    sys.exit("bench: " + msg)


# ---------------------------------------------------------------------------
#  Manifest / env resolution
# ---------------------------------------------------------------------------

# A board's NAME is <family><board>[.<n>]: a family letter (a AVR, s SAM,
# g STM32G0, f STM32F4, h STM32H5, w WCH QingKe, r Raspberry Pi), the chip's short
# mark (db for the AVR DB series, c21, 446, 203, 2350...), and a number
# after a dot only when the desk holds more than one identical board
# (adb.1, adb.2). A VIEW of a board follows after a further dot: the same
# hardware reached another way - a console over the board's own USB (u),
# the image built for the chip's other architecture (rv), a second core's
# console (c1) - declared in the board's "views" as the fields it
# overrides, so the probe's serial is written once per board.
BOARD_NAME_RE = re.compile(r"^[a-z][a-z0-9]*(\.[0-9]+)?$")
VIEW_NAME_RE = re.compile(r"^[a-z][a-z0-9]*(\.[a-z][a-z0-9]*)*$")


def _check_names():
    for name, entry in manifest.BOARDS.items():
        if not BOARD_NAME_RE.match(name):
            die("manifest board name '%s' is not <family><board>[.<n>] "
                "(lower case, the number only for identical boards)" % name)
        for view in entry.get("views") or {}:
            if not VIEW_NAME_RE.match(view):
                die("manifest board '%s': view name '%s' is not lower-case "
                    "letters and digits, dot-separated, starting with a letter"
                    % (name, view))


def _with_view(entry, view):
    merged = {k: v for k, v in entry.items() if k != "views"}
    if view is not None:
        merged.update(entry["views"][view])
    return merged


def board_names():
    """Every name the manifest resolves, each board followed by its views,
    as (name, resolved entry) pairs."""
    _check_names()
    out = []
    for name in sorted(manifest.BOARDS):
        entry = manifest.BOARDS[name]
        out.append((name, _with_view(entry, None)))
        for view in sorted(entry.get("views") or {}):
            out.append(("%s.%s" % (name, view), _with_view(entry, view)))
    return out


def board_entry(name):
    """The manifest entry a name resolves to: a board, or a board's view
    with the view's fields laid over the board's."""
    _check_names()
    boards = manifest.BOARDS
    if name in boards:
        return _with_view(boards[name], None)
    parts = name.split(".")
    for i in range(len(parts) - 1, 0, -1):
        base, view = ".".join(parts[:i]), ".".join(parts[i:])
        if base in boards:
            views = boards[base].get("views") or {}
            if view not in views:
                die("board '%s' has no view '%s' (its views: %s)"
                    % (base, view, ", ".join(sorted(views)) or "none"))
            return _with_view(boards[base], view)
    twins = sorted(n for n in boards
                   if n.startswith(name + ".") and n[len(name) + 1:].isdigit())
    if twins:
        die("'%s' names %d identical boards - say which: %s"
            % (name, len(twins), ", ".join(twins)))
    die("no board '%s' in the manifest (have: %s) - edit the manifest"
        % (name, ", ".join(n for n, _ in board_names()) or "none"))


def apps_roster(project):
    """One project's app roster as CMake discovered it at its last configure -
    written fresh by any one `cmake --preset ...` of THAT project, regardless
    of which chip variant it targets (the scan is of source comments, not of
    what that configure happens to build). {"split_boards": [...] (the
    board types on which a suite with groups builds as one image per
    group - absent on a project with none), "apps": {app: {"boards": [...],
    "groups": [...]|None (the plain groups line, the split boards'),
    "board_groups": {board type: [...]} (a "groups.<board type>" line's,
    which splits the app on that board type alone), "monitor_speed":
    int|None}}}."""
    path = os.path.join(ROOT, "build-cmake", "apps_%s.json" % project)
    if not os.path.isfile(path):
        die("build-cmake/apps_%s.json not found - configure the %s/ project "
            "first (cd %s && cmake --preset <a release preset>)"
            % (project, project, project))
    with open(path, encoding="ascii") as f:
        return json.load(f)


def apps_manifest(project):
    """The roster's apps alone: {app: {"boards": [...], "groups": [...]|None,
    "board_groups": {...}, "monitor_speed": int|None}}."""
    return apps_roster(project)["apps"]


def image_groups(info, btype, split):
    """The groups an app builds as on a board type - its own
    "groups.<board type>" line, else the plain line on a board type of
    the split tier - or [] when it is one image there."""
    own = (info.get("board_groups") or {}).get(btype)
    if own:
        return own
    if btype in split:
        return info.get("groups") or []
    return []


def resolve_app(name, app):
    """(app info, board type) for an app on a physical board; a clear error
    if the app was never built for that board type (no
    '// build: boards' line naming it). On a board type the roster lists
    under "split_boards", a suite with groups is not one image but
    "<app>-1", "<app>-2", ... (one per group of letters), and so is a suite
    with a groups line of that board type's own on any board type: those
    names resolve to the app, and the bare name is refused with the
    list."""
    entry = board_entry(name)
    btype = entry["board"]
    spec = board_type(btype)
    roster = apps_roster(spec["project"])
    apps = roster["apps"]
    split = roster.get("split_boards", [])
    base, group = app, None
    m = re.match(r"^(.+)-([0-9]+)$", app)
    if app not in apps and m and m.group(1) in apps:
        base, group = m.group(1), int(m.group(2))
    if base not in apps:
        die("no app '%s' under %s/src/apps/ (known to the last cmake configure "
            "of that project)" % (app, spec["project"]))
    info = apps[base]
    groups = image_groups(info, btype, split)
    if groups:
        if group is None:
            die("app '%s' is not one image on board '%s' (type %s) but %d, one "
                "per group of letters: %s"
                % (base, name, btype, len(groups),
                   ", ".join("%s-%d (%s)" % (base, i + 1, g)
                             for i, g in enumerate(groups))))
        if not 1 <= group <= len(groups):
            die("app '%s' has %d group images on board '%s' (type %s): %s"
                % (base, len(groups), name, btype,
                   ", ".join("%s-%d" % (base, i + 1) for i in range(len(groups)))))
    elif group is not None:
        die("app '%s' is one image on board '%s' (type %s): flash '%s'"
            % (base, name, btype, base))
    if btype not in info["boards"]:
        default = {"avrxt": "db48", "rp2040": "pico"}.get(spec["project"], "c21j")
        hint = ("" if btype == default else
                " - add a '// build: boards = %s' line to %s/src/apps/%s.cpp "
                "and reconfigure" % (btype, spec["project"], app))
        die("app '%s' is not built for board '%s' (type %s)%s"
            % (app, name, btype, hint))
    return info, btype


def env_speed(info):
    return int(info.get("monitor_speed") or manifest.DEFAULT_MONITOR_SPEED)


# Which app was last flashed onto which board: written by `flash`, read by the
# console commands so they open the port at that app's monitor_speed without
# being told again. It is a convenience cache, not identity - --app overrides
# it, and a board never flashed by this tool falls back to the manifest's
# DEFAULT_MONITOR_SPEED.
STATE = os.path.join(ROOT, "build-cmake", "bench_last.json")


def state_read():
    try:
        with open(STATE, encoding="ascii") as f:
            return json.load(f)
    except (OSError, ValueError):
        return {}


def state_write(name, app):
    data = state_read()
    data[name] = app
    try:
        os.makedirs(os.path.dirname(STATE), exist_ok=True)
        with open(STATE, "w", encoding="ascii") as f:
            json.dump(data, f, indent=2, sort_keys=True)
    except OSError:
        pass


def speed_for(name, app):
    """The console speed of a board: the named app's, else the last flashed
    app's, else the manifest default."""
    app = app or state_read().get(name)
    if not app:
        return manifest.DEFAULT_MONITOR_SPEED
    info, _ = resolve_app(name, app)
    return env_speed(info)


def console_of(entry):
    """A board's console on THIS host, or None. The manifest's "console" is
    a path, or a dict of paths keyed by host system ("linux", "darwin"):
    the same board is one device node on Linux (/dev/serial/by-path or
    by-id) and another on macOS (a CH340 is /dev/cu.usbserial-<location>,
    named after the USB location it is plugged into, like by-path)."""
    path = entry.get("console")
    if isinstance(path, dict):
        path = path.get("darwin" if sys.platform == "darwin" else "linux")
    return path or None


def console_path(name):
    entry = board_entry(name)
    path = console_of(entry)
    if not path:
        die("board '%s' has no console in the manifest" % name)
    if not os.path.exists(path):
        die("console %s of board '%s' does not exist - is the board plugged "
            "into the socket the manifest names? (brio list)" % (path, name))
    return path


# ---------------------------------------------------------------------------
#  list
# ---------------------------------------------------------------------------

USB_PROGRAMMERS = {
    "03eb": "Atmel",
    "04d8": "Microchip",
    "0483": "STMicro",     # the Nucleo boards' on-board ST-LINK
    "1a86": "WCH",         # a WCH-Link in RISC-V mode (8010); the same
                           # vendor id is every CH340 console's, but a
                           # CH340 is a tty, not a probe (see below)
    "2e8a": "Raspberry Pi",   # the Debug Probe (000c) or a Pico running
                              # the debugprobe firmware (0004); the same
                              # vendor id is an RP2040 in BOOTSEL (0003),
                              # a drive and not a probe (see below)
}


def _usb_devices_darwin():
    """The USB devices macOS sees, as dicts of sysfs-like attribute names,
    read from the IOUSB plane of the I/O Registry (no root needed)."""
    out = subprocess.run(["ioreg", "-p", "IOUSB", "-l", "-w0"],
                         capture_output=True, text=True).stdout
    devices, cur = [], None
    for line in out.splitlines():
        if "+-o " in line:
            cur = {}
            devices.append(cur)
            continue
        m = re.search(r'"(idVendor|idProduct|USB Product Name|USB Serial Number)" = (.*)$', line)
        if m and cur is not None:
            key, val = m.group(1), m.group(2).strip().strip('"')
            if key in ("idVendor", "idProduct"):
                val = "%04x" % int(val)
            cur[{"idVendor": "idVendor", "idProduct": "idProduct",
                 "USB Product Name": "product",
                 "USB Serial Number": "serial"}[key]] = val
    return devices


def usb_programmers():
    """Attached EDBG-class probes, read from sysfs on Linux and from the I/O
    Registry on macOS (no root needed either way): the USB serial number is
    what avrdude's -P usb:<serial> selects."""
    found = []
    if sys.platform == "darwin":
        entries = _usb_devices_darwin()
    else:
        base = "/sys/bus/usb/devices"
        entries = []
        for dev in sorted(os.listdir(base)):
            e = {}
            for what in ("idVendor", "idProduct", "product", "serial"):
                try:
                    # UTF-8, not ASCII: a probe in its vendor's own mode
                    # names itself with marks (an MPLAB PICkit 4 reports
                    # "MPLAB(R) PICkit 4" with the registered sign).
                    with open(os.path.join(base, dev, what), encoding="utf-8",
                              errors="replace") as f:
                        e[what] = f.read().strip()
                except OSError:
                    pass
            entries.append(e)
    for dev in entries:
        def attr(what):
            return dev.get(what, "")
        vid = attr("idVendor").lower()
        if vid not in USB_PROGRAMMERS:
            continue
        if vid == "1a86" and attr("idProduct").lower() not in ("8010", "8012"):
            continue   # a CH340 serial bridge, not a WCH-Link
        if vid == "2e8a" and attr("idProduct").lower() not in ("000c", "0004"):
            continue   # an RP2040 in its bootloader, not a probe
        found.append((vid, attr("idProduct"), attr("product") or "?",
                      attr("serial") or "(no serial)"))
    return found

