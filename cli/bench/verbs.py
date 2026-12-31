# ============================================================================
#  cli/bench/verbs.py - the bench verbs of brio: build, flash, drive.
#  The command is bin/brio; this module is their argparse front.
#
#  Run with any Python 3 that has pyserial installed (pip install --user
#  pyserial):
#
#      brio list
#      brio flash adb.1 test_avr_pin
#      brio run adb.1 a
#      brio console adb.1
#      brio duo adb.1:a adb.2:scripts/peer.txt
#      brio partner "supply" "record after=nss-" --record frame.vcd
#      brio fuses adb.1
#      brio fuses adb.1 bootsize=128 codesize=0
#      brio fuses sc21.1
#      brio fuses sc21.1 bodvdd_hysteresis=1
#
#  Three concerns, kept apart on purpose:
#    1. BUILD   - one CMake target per app x board TYPE, auto-discovered from
#                 each app's own "// build: boards = ..." header comment
#                 (each project's CMakeLists.txt); a configure also (re)writes
#                 that project's build-cmake/apps_<project>.json, which this
#                 file reads. Never a target per physical board.
#    2. IDENTITY- the bench manifest (cli/bench/manifest.py says where it is
#                 loaded from): which board sits where, on which console,
#                 behind which programmer.
#    3. THIS    - resolves 1 against 2 and drives the hardware.
#
#  TWO ARCHITECTURES SHARE THIS TOOL. The board's TYPE decides everything
#  that differs (BOARD_TYPES below): db*, da48 and ea48 are AVRs built by avrxt/ and
#  written by avrdude over UPDI, c21j is a SAM C21 built by samc21/ and written
#  by OpenOCD over SWD. Everything above that line - the console protocol,
#  the "ALL: N pass, M fail" verdict grammar, the campaign shape - is one
#  story on both, which is the point.
#
#  A board NAME ("adb.1", "w203.u") is a board of the manifest or one of
#  its views (cli/bench/common.py, BOARD_NAME_RE, says the grammar). The consoles
#  are OBSERVABILITY ONLY: firmware never goes in through them, they only
#  carry the suite's verdicts back.
#
#  The two-board shape: one board = the DUT running a test suite, the other = a
#  scriptable instrument peer (clock stretching, NACK injection, arbitration).
#  `duo` is that shape; with one board on the desk it cannot yet be exercised.
import argparse
import glob
import json
import os
import re
import subprocess
import sys
import time

from cli.bench.common import *            # noqa: F401,F403
from cli.bench.flash import cmd_flash     # noqa: E402
from cli.bench.fuses import cmd_fuses     # noqa: E402
from cli.bench.console import cmd_run, cmd_console, cmd_duo   # noqa: E402
from cli.bench import partner             # noqa: E402


def cmd_list(args):
    if sys.platform == "darwin":
        # macOS has no /dev/serial tree: a USB serial bridge is a /dev/cu.*
        # node named after its USB location (usbserial-*) or its serial
        # (usbmodem*).
        ports = sorted(glob.glob("/dev/cu.usb*") + glob.glob("/dev/cu.wchusbserial*"))
        print("/dev/cu.* (USB):")
        for p in ports or ["(none)"]:
            print("  %s" % p)
        print("")
    for kind in () if sys.platform == "darwin" else ("by-path", "by-id"):
        d = "/dev/serial/" + kind
        print("/dev/serial/%s:" % kind)
        if not os.path.isdir(d):
            print("  (none)")
            continue
        entries = sorted(os.listdir(d))
        if not entries:
            print("  (none)")
        for e in entries:
            print("  %-52s -> %s"
                  % (e, os.path.basename(os.path.realpath(os.path.join(d, e)))))
        print("")

    print("USB programmers:")
    progs = usb_programmers()
    if not progs:
        print("  (none)")
    for vid, pid, product, serial_no in progs:
        print("  %s:%s  %-24s %-14s serial %s"
              % (vid, pid, USB_PROGRAMMERS[vid], product, serial_no))
    print("")

    print("Manifest (%s):" % os.path.relpath(manifest_path(), ROOT))
    if not manifest.BOARDS:
        print("  (empty)")
    for name, entry in board_names():
        console = console_of(entry) or "(none)"
        mark = "ok     " if console_of(entry) and os.path.exists(console) \
               else "MISSING"
        prog = entry["programmer"]
        if prog["type"] == "serialupdi":
            how = "serialupdi %s @ %s" % (prog.get("port"), prog.get("baud"))
        elif prog["type"] == "bmp":
            how = "bmp %s" % prog.get("port")
        elif prog["type"] == "stlink_msd":
            how = "stlink_msd usb:%s drive %s (the probe's own flasher; no SWD)" \
                  % (prog.get("serial"), prog.get("label"))
        else:
            how = prog["type"] + (" usb:%s" % prog["serial"]
                                  if prog.get("serial") else " (only one attached)")
        spec = BOARD_TYPES.get(entry["board"])
        origin = "%s/ via %s" % (spec["project"], spec["flash"]) if spec \
                 else "UNKNOWN TYPE"
        print("  %-12s type %-13s id %-8s %s  console %s"
              % (name, entry["board"], entry.get("id") or "-", mark, console))
        print("  %-12s %-36s programmer %s" % ("", origin, how))
    return 0


# ---------------------------------------------------------------------------
#  flash
# ---------------------------------------------------------------------------

# ---------------------------------------------------------------------------

def main():
    ap = argparse.ArgumentParser(
        prog="brio",
        description="Multi-board bench orchestrator (the manifest: cli/bench/manifest.py)")
    sub = ap.add_subparsers(dest="cmd", required=True)

    p = sub.add_parser("list", help="serial devices, USB programmers, manifest")
    p.set_defaults(func=cmd_list)

    p = sub.add_parser("flash", help="build an app for a board and flash it, by the "
                                     "board type's mechanism; or flash an ELF as it is")
    p.add_argument("name", help="board name from the manifest")
    p.add_argument("app", nargs="?",
                   help="app name (src/apps/<app>.cpp); left out with --elf")
    p.add_argument("--elf", metavar="PATH",
                   help="program this ELF as it is, no build (an image kept outside "
                        "the tree: a reference build, a bisect step), through the "
                        "board's programmer with the same resets a built app gets; "
                        "OpenOCD boards only - avrdude wants a .hex and the ST-LINK's "
                        "drive a .bin, so those boards take an app")
    p.add_argument("--erase", action="store_true",
                   help="real chip erase first, EEPROM included - the only "
                        "way to wipe a flash heap (the default erases just "
                        "the pages of the image: 1k-cycle flash)")
    p.set_defaults(func=cmd_flash)

    p = sub.add_parser("run", help="send a console command and judge the summary")
    p.add_argument("name")
    p.add_argument("command", help="the console command (usually one char)")
    p.add_argument("--app", help="app whose monitor_speed to use "
                                 "(default: the manifest's DEFAULT_MONITOR_SPEED)")
    p.add_argument("--expect", default="ALL:", help="marker line ending the capture")
    p.add_argument("--timeout", type=float, default=DEFAULT_TIMEOUT)
    p.add_argument("--strict", action="store_true",
                   help="a line the suite's writer lost fails the run")
    p.add_argument("--json", metavar="PATH",
                   help="write the run's result there: the verb's verdict (its exit "
                        "status, its last words, every failure it counted), the "
                        "summary, the typed verdicts with their values and bounds, "
                        "the hang reports")
    p.set_defaults(func=cmd_run)

    p = sub.add_parser("fuses",
                       help="read (and optionally write) a board's fuses - "
                            "AVR-Dx FUSE bytes over UPDI, SAM C21 NVM User "
                            "Row over SWD, by board type")
    p.add_argument("name", help="board name from the manifest")
    p.add_argument("assignment", nargs="*", metavar="name=value",
                   help="fields to write first, e.g. bootsize=128 codesize=0 "
                        "on AVR-Dx, bodvdd_hysteresis=1 on SAM C21")
    p.add_argument("--i-know-what-this-does", action="store_true",
                   help="SAM only: allow the guarded fields (bootprot, lock, "
                        "and setting wdt_always_on) - each can leave a board "
                        "that no longer takes firmware the ordinary way")
    p.add_argument("--rewrite", action="store_true",
                   help="SAM only: erase and write the user row back even "
                        "when no field changes - the end-to-end proof of the "
                        "EAR/WAP path at zero risk")
    p.set_defaults(func=cmd_fuses)

    p = sub.add_parser("console", help="print the console device path and speed")
    p.add_argument("name")
    p.add_argument("--app", help="app whose monitor_speed to report")
    p.set_defaults(func=cmd_console)

    p = sub.add_parser("duo", help="script an instrument peer, then run the DUT")
    p.add_argument("dut", help="<board>:<command>")
    p.add_argument("instrument", help="<board>:<script-file>")
    p.add_argument("--app", help="DUT app whose monitor_speed to use")
    p.add_argument("--instrument-app", help="instrument app whose monitor_speed to use")
    p.add_argument("--expect", default="ALL:")
    p.add_argument("--timeout", type=float, default=DEFAULT_TIMEOUT)
    p.add_argument("--strict", action="store_true",
                   help="a line the suite's writer lost fails the run")
    p.add_argument("--json", metavar="PATH",
                   help="write the DUT run's result there (as brio run --json)")
    p.set_defaults(func=cmd_duo)

    partner.add_parser(sub)

    args = ap.parse_args()
    return args.func(args)


if __name__ == "__main__":
    sys.exit(main())

