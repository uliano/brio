"""brio flash: build an app for a board and put it in, by the board type -
avrdude over UPDI, OpenOCD over SWD or an ST-LINK, the ST-LINK's own
mass-storage flasher, or gdb through a Black Magic Probe - with the
flash-heap preflight on the AVR. Or, with
--elf, put in an ELF kept outside the tree as it is (a reference image, a
bisect step), through the same programmer path and with the same resets
a built app gets - the probe's reset above all: a WCH-Link left unreset
after a programming garbles the console from then on (docs/probes/
wch-link.md), which is what a hand-written OpenOCD line forgets."""

import argparse
import fcntl
import glob
import json
import os
import re
import subprocess
import sys
import time

from cli.bench.common import *   # noqa: F401,F403
import struct


# ---------------------------------------------------------------------------
#  A flash ends every leg
#
#  A bench letter that resets the board on purpose marks the letter record
#  in RAM deliberate, and the next boot resumes the letter's leg on that
#  mark (util/testbench.hpp, "The breadcrumb"). The RAM survives a flash
#  (docs/probes/README.md, "What survives a flash"), so every OpenOCD
#  session below ends a declared leg after `program` and before the reset
#  that starts the image - cmake/end_legs.tcl's brio_end_legs, which
#  clears a deliberate record and keeps a running one (a hang, to be
#  reported) - and the gdb session of a Black Magic Probe does the same in
#  one expression. The same step reads every panic record the new image
#  keeps, says a pending one, and clears its magic, at the addresses the
#  image gives them: what the RAM holds there is an earlier image's, which
#  the record's magic cannot tell from the new image's own
#  (cmake/end_legs.tcl). avrdude reads
#  nothing before the session's closing reset, and the ST-LINK's drive
#  reads nothing at all: those two paths leave both records as they were,
#  a declared gap (docs/probes/README.md).
# ---------------------------------------------------------------------------

LETTER_CRUMB_SYMBOL = "_ZN4brio12letter_crumbE"
# The end of the mangled name of every platform type's panic record, the
# static member `panic_record_` (brio/kernel/panic.hpp says where it lives).
PANIC_RECORD_SUFFIX = b"13panic_record_E"
# The crt's spin loop, where the core is parked before the reset that
# starts the image (cmake/end_legs.tcl, brio_park_core).
PARK_SYMBOL = "Default_Handler"
END_LEGS_TCL = os.path.join(ROOT, "cmake", "end_legs.tcl")
# After `program`, the core halted, before the reset that starts the image.
END_LEGS = ["-c", "brio_end_legs"]


def elf_symbol(path, name):
    """The value of the symbol `name` in the ELF file at `path` (32 or 64
    bits, either byte order), or None when the file has no such symbol."""
    want = name.encode("ascii")
    found = elf_symbols(path, lambda n: n == want)
    return found[0][1] if found else None


def elf_symbols(path, match):
    """Every (name, value) of the symbol table of the ELF file at `path`
    (32 or 64 bits, either byte order) whose name, as bytes, `match`
    accepts, in the table's order."""
    with open(path, "rb") as f:
        data = f.read()
    if data[:4] != b"\x7fELF":
        die("%s is not an ELF file" % path)
    wide = data[4] == 2
    end = "<" if data[5] == 1 else ">"
    if wide:
        shoff, = struct.unpack_from(end + "Q", data, 0x28)
        shentsize, shnum = struct.unpack_from(end + "HH", data, 0x3A)
    else:
        shoff, = struct.unpack_from(end + "I", data, 0x20)
        shentsize, shnum = struct.unpack_from(end + "HH", data, 0x2E)

    def section(i):
        at = shoff + i * shentsize
        if wide:
            _, kind, _, _, off, size, link, _, _, entsize = struct.unpack_from(
                end + "IIQQQQIIQQ", data, at)
        else:
            _, kind, _, _, off, size, link, _, _, entsize = struct.unpack_from(
                end + "IIIIIIIIII", data, at)
        return kind, off, size, link, entsize

    found = []
    for i in range(shnum):
        kind, off, size, link, entsize = section(i)
        if kind != 2 or not entsize:      # SHT_SYMTAB
            continue
        _, stroff, _, _, _ = section(link)
        for at in range(off, off + size, entsize):
            if wide:
                st_name, _, _, _, value, _ = struct.unpack_from(end + "IBBHQQ", data, at)
            else:
                st_name, value, _, _, _, _ = struct.unpack_from(end + "IIIBBH", data, at)
            start = stroff + st_name
            name = data[start:data.index(b"\0", start)]
            if match(name):
                found.append((name.decode("ascii", "replace"), value))
    return found


def panic_records(path):
    """The addresses of the image's panic records (cmake/end_legs.tcl):
    every symbol whose mangled name ends in PANIC_RECORD_SUFFIX - the
    static member each platform type keeps its record in - sorted, each
    once."""
    return sorted({v for _, v in elf_symbols(path, lambda n: n.endswith(PANIC_RECORD_SUFFIX))})


def end_legs_setup(elffile):
    """The arguments that give an OpenOCD session brio_end_legs, the
    letter record's address in `elffile` (nothing for an image that keeps
    no record) and its panic records' addresses (none for an image that
    keeps none): placed before `program`, with END_LEGS after it."""
    path = os.path.join(ROOT, elffile)
    address = elf_symbol(path, LETTER_CRUMB_SYMBOL)
    value = "" if address is None else "0x%x" % address
    records = " ".join("0x%x" % a for a in panic_records(path))
    # Where brio_park_core leaves the core before the reset
    # (cmake/end_legs.tcl says why): the crt's spin loop, the Thumb bit
    # of the symbol's value cleared - it is the address of an instruction.
    park = elf_symbol(path, PARK_SYMBOL)
    park = "" if park is None else "0x%x" % (park & ~1)
    return ["-c", "set BRIO_LETTER_CRUMB \"%s\"" % value,
            "-c", "set BRIO_PANIC_RECORDS \"%s\"" % records,
            "-c", "set BRIO_PARK \"%s\"" % park, "-f", END_LEGS_TCL]


def avrdude_args(prog, mcu, hexfile, chip_erase=False):
    # THREE ERASE REGIMES, and only two of them are reachable from here.
    # MEASURED on this bench (AVR128DB48 over UPDI, avrdude 8.1), because the
    # option names invite exactly the wrong assumption:
    #
    #   default (what this tool does)  avrdude PAGE-ERASES each page it is
    #       about to write and leaves every other page of the part exactly as
    #       it was. A 12 KB app therefore costs ~24 page cycles out of the
    #       1000 the flash has (DS40002247B table 39-7, lowered from 10k
    #       "based on validation data") instead of the 256 a chip erase would
    #       spend, and anything living outside the image - an NvHeap's blocks
    #       and its map pages under FLASHEND (docs/design/nv-heap.md) -
    #       SURVIVES the reflash. The EEPROM is untouched regardless of
    #       EESAVE.
    #   -D  disables that erase ENTIRELY: the image is programmed into pages
    #       that were never erased, and programming can only clear bits. It is
    #       safe ONLY when the bytes already in the chip are the ones being
    #       written (reflashing an unchanged image); anything else silently
    #       ANDs the two images together and avrdude reports a verification
    #       mismatch. Not used here.
    #   -e  the real chip erase: every page, the EEPROM too (EESAVE clear on
    #       this bench). That is what --erase asks for and what it now passes;
    #       nothing else wipes an NvHeap.
    if prog["type"] == "serialupdi" and not os.path.exists(prog.get("port") or ""):
        die("serialupdi port %s does not exist (brio list)" % prog.get("port"))
    erase = ["-e"] if chip_erase else []
    return avrdude_base(prog, mcu) + erase + ["-U", "flash:w:%s:i" % hexfile]


def openocd_args(prog, elffile, target_cfg):
    """OpenOCD over SWD: the probe KIND is the manifest's ("openocd_cmsisdap"
    = an Atmel-ICE or a Raspberry Pi Debug Probe, "openocd_stlink" = a
    Nucleo's on-board ST-LINK, "openocd_jlink" = a SEGGER J-Link;
    openocd_interface), the target script the board TYPE's
    (BOARD_TYPES). Otherwise the same invocation
    samc21/cmake/family.cmake's <app>-upload target uses - except that the probe
    is named by THE MANIFEST, not by the CMake cache. Identity is the
    manifest's concern (a second SAM board means a second probe), and this
    mirrors the AVR path, which calls avrdude itself rather than leaning on
    the project's upload target.

    `program ... verify` writes and reads back; the reset then leaves the
    chip RUNNING - the AVR path's end state too, so `run` right after
    `flash` means the same thing on both architectures. The at91samd
    flash driver probes the geometry from the DSU DID, so nothing here
    names a part.

    AND THEN DEBUG IS TURNED OFF AGAIN, which is not cosmetic. Attaching
    a probe sets DHCSR.C_DEBUGEN, and a core with halting debug enabled
    HALTS on a BKPT instead of faulting on it - so `break_here()`, which
    every panic() ends in, stops the board dead with no output instead of
    escalating to HardFault_Handler. Worse, it is sticky: table 18-1 of
    DS60001479M lists the debug logic as reset by a power-on or an
    external reset and NOT by a watchdog reset or a system reset request,
    so once a flash has enabled it every later software reset inherits
    it. Measured the hard way - a suite that reached a panic simply went
    quiet, and the halted core was found parked on the BKPT.

    The write below is DHCSR with its 0xA05F key and every control bit
    zero, which is what a board with no probe attached looks like.

    THE HID BACKEND IS NOT COSMETIC EITHER (every OpenOCD invocation in
    this file carries it). Behind the desk's USB hub (2026-09-02) the
    Atmel-ICE's default usb_bulk transport desynchronizes by one packet
    under sustained traffic - every command then receives the PREVIOUS
    command's response ("CMSIS-DAP command mismatch ... received 0x12"),
    programming dies mid-flash, and the state survives soft recovery
    attempts; the HID transport ran the same flashes clean on the first
    try. A wedged probe is recovered by two USBDEVFS_RESET ioctls five
    seconds apart (or a replug)."""
    # THE BINARY IS THE PROGRAMMER'S TO CHOOSE: the manifest's OPENOCD
    # unless the entry names its own "openocd" - a board whose flash the
    # release build does not know (an RP2040 behind a Zetta ZD25Q16:
    # "Unknown flash device (ID 0x001560ba)" from 0.12.0, identified by
    # a build from git) is written by the build that knows it, and
    # nothing else on the desk moves.
    argv = [prog.get("openocd") or manifest.OPENOCD] + openocd_interface(prog)
    if "rp2040" in target_cfg:
        # CORE 0 ALONE. The target script's default makes BOTH cores
        # OpenOCD's (an SMP pair): programming halts both, the reset
        # runs both, and core 1 is left with C_DEBUGEN set - so a BKPT on
        # core 1 (a panic there) HALTS it instead of faulting, and a
        # halted core pauses the chip's system timer (TIMER.DBGPAUSE at
        # its reset value): the running core's clock stops with it.
        # Measured: a program that launched core 1 at boot found it back
        # in the bootrom a moment later (OpenOCD's second reset), and a
        # panic on core 1 froze core 0's time. With USE_CORE 0 OpenOCD
        # never touches core 1, and nothing enables its debug.
        argv += ["-c", "set USE_CORE 0"]
    argv += ["-f", target_cfg]
    # THE TARGET'S RAM IS KEPT. `program` runs its loader and its verify
    # checksum in the target script's work area, and the scripts of the
    # SAM C21, the STM32G0, the STM32F4 and the STM32H5 place it at the
    # bottom of SRAM (0x20000000; 2, 4, 32 and 32 KB) with no backup, over
    # the .noinit those images keep there - the panic record, the bench's
    # letter record, a suite's banked tally. With the backup OpenOCD reads
    # the area before the loader runs and writes it back after, so a
    # reflash leaves the RAM as the last boot left it; the cost is one read
    # and one write of the area over the probe. The RP2040's script keeps
    # its area already. docs/probes/README.md, "What survives a flash".
    argv += ["-c", "[target current] configure -work-area-backup 1"]
    if "rp2040" in target_cfg:
        # Multidrop SWD at a rate the Debug Probe sustains; the 0.12.0
        # target script sets none.
        argv += ["-c", "adapter speed 5000"]
    if "stm32g0" in target_cfg or "stm32h5" in target_cfg:
        # CONNECT UNDER RESET. This verb leaves a G0 as a power-on would
        # (DBGMCU_CR clear, below), so a program that then enters a Stop
        # or a Standby is a board the probe cannot attach to any more:
        # "init mode failed (unable to connect to the target)" at the
        # next flash, measured with a suite whose last letter sleeps in
        # Stop 1. The Nucleo's ST-LINK drives NRST, so the port is
        # opened with the core held in reset and no program running -
        # the same connection whatever state the last image left.
        argv += ["-c", "reset_config srst_only srst_nogate connect_assert_srst"]
    argv += end_legs_setup(elffile)
    argv += ["-c", "program %s verify" % elffile] + END_LEGS
    if "stm32g0" in target_cfg:
        # AND THE DEBUG-IN-STOP BITS ARE TAKEN BACK DOWN, AFTER THE LAST
        # RESET. OpenOCD's own target/stm32g0x.cfg sets DBGMCU_CR.DBG_STOP
        # | DBG_STANDBY in its examine-end hook ("enable debug during low
        # power modes"), and the target is re-examined after every reset
        # OpenOCD issues - so the bits come back on the `reset` that
        # `program` ends with, whatever was cleared before it (measured:
        # cleared to 0 while halted, read 6 again right after `reset
        # run`). With them set HCLK, SysTick and the whole VCORE domain
        # keep running inside a Stop, and DBGMCU_CR survives every reset
        # but a power-on. Measured 2026-09-03: with the bit set a Stop
        # entered with the kernel tick armed lasts 1 ms, with it clear
        # the same Stop lasts its full 250 - and the difference had been
        # recorded as a silicon fact by a whole campaign. So the board is
        # reset and HALTED at its reset vector (no firmware has run, every
        # RCC gate is at its reset value), the DBGMCU's gate is opened,
        # DBGMCU_CR cleared, the gate put back, and only then does the
        # core run: it leaves the bench exactly as a probe-less power-on
        # would leave it.
        argv += ["-c", "reset halt",
                 "-c", "mmw 0x4002103C 0x08000000 0",
                 "-c", "mww 0x40015804 0x00000000",
                 "-c", "mmw 0x4002103C 0 0x08000000",
                 "-c", "resume"]
    elif "stm32h5" in target_cfg:
        # THE STM32H5 THE SAME WAY, FROM ITS OWN FACTS. ST's
        # target/st/stm32h5x.cfg sets, in its examine-end hook,
        # DBGMCU_CR.DBG_STOP | DBG_STANDBY and the IWDG/WWDG freeze bits of
        # DBGMCU_APB1LFZR, through the access port it calls ap0 at
        # 0xE0044004 and 0xE0044008 - registers reset only by a power-on
        # (RM0481 66.12.4) - and the target is re-examined after every
        # reset OpenOCD issues. So, as on the G0, the core is reset and
        # HALTED at its reset vector, both registers are cleared through
        # ap0 (the DBGMCU needs no clock gate on this chip: read back 0
        # after the write, measured on both bench boards), and only then
        # does the core run. NRST is wired on both WeAct boards, hence
        # the connection under reset above.
        argv += ["-c", "reset halt",
                 "-c", "stm32h5x.ap0 mww 0xE0044004 0",
                 "-c", "stm32h5x.ap0 mww 0xE0044008 0",
                 "-c", "resume"]
    elif "stm32f4" in target_cfg:
        # THE STM32F4: STOP AND STANDBY DOWN, SLEEP KEPT. OpenOCD's
        # target/stm32f4x.cfg sets DBGMCU_CR's DBG_SLEEP | DBG_STOP |
        # DBG_STANDBY in its examine-end hook (RM0390 33.16.1, RM0383
        # 23.16.1: reset by a power-on alone), and a program's own clear of
        # them at boot does not reliably stand behind this session: measured
        # on the STM32F446RE, test_stm32f4_power's main() cleared them and its
        # letters c and d still read DBG_STOP set, a Stop that kept HCLK
        # (every regulator variant waking in the same 4545 us, UDRDY never
        # set). So the core is reset and HALTED at its reset vector and
        # DBG_STOP and DBG_STANDBY are cleared before it runs. DBG_SLEEP is
        # left SET: with it clear HCLK stops in Sleep (33.16.1), the idle WFI
        # of every image, and the next session's examination fails against
        # an idling core - measured on the black pill, whose probe has no
        # NRST to connect under reset with: every flash after one that
        # cleared all three answered "examination failed". With it set a
        # Sleep keeps HCLK running beside FCLK and the probe reaches the
        # core; a program that measures a Sleep without it clears it
        # itself.
        # The register sits on the private peripheral bus and needs no
        # clock gate.
        argv += ["-c", "reset halt",
                 "-c", "mww 0xE0042004 0x00000001",
                 "-c", "resume"]
    else:
        argv += ["-c", "reset run"]
    argv += ["-c", "mww 0xE000EDF0 0xA05F0000",
             "-c", "exit"]
    return argv


def rp2040_rescue_args(prog, target_cfg):
    """THE RESCUE BEFORE AN RP2040 IS PROGRAMMED: the whole chip reset, as a
    power-on would leave it. The resets OpenOCD issues are core 0's
    SYSRESETREQ, and "the NVIC only resets the Cortex-M0+ processor core"
    (RP2040 datasheet 2.4.2.9) - its own, touching neither core 1 nor any
    peripheral. So core 1 went on running the PREVIOUS image out of the
    flash being rewritten, where the new image expects it in the
    bootrom's wait loop (measured: test_rp2040_sleep failed two runs of
    two right after test_rp2040_multicore), and a block the previous image
    had brought up stayed up under the new one (measured: UART1 enabled
    under a console image, still driving the pair's wire, since a
    uart_peer flashed hours before). The rescue debug port instead
    restarts the power-on state machine (2.13, the target script's
    `RESCUE` path), every domain with it; the bootrom then halts on the
    rescue flag, and the programming session that follows starts from a
    chip in its power-on state - core 1 waiting in the bootrom, every
    block in reset. One extra OpenOCD session of about a second.
    Measured on the WeAct RP2040 after it: test_rp2040_sleep right after
    test_rp2040_multicore three runs of three, and UART1 in reset with
    GP4 under no function after a console flashed over a uart_peer."""
    return ([prog.get("openocd") or manifest.OPENOCD] + openocd_interface(prog)
            + ["-c", "adapter speed 1000", "-c", "set RESCUE 1", "-f", target_cfg])


def wch_openocd_args(prog, elffile):
    """WCH's OpenOCD fork over a WCH-Link (programmer type "wch_link"):
    the only OpenOCD that speaks the probe's SDI transport, a separate
    binary from the SWD paths' 0.12.0 release, named by the manifest's
    WCH_OPENOCD. Its target script is the vendor's own wch-riscv.cfg,
    which lives beside the binary and not in a scripts tree. The same
    invocation ch32v00x/cmake/family.cmake's <app>-upload target uses.

    `program ... verify` then `reset halt` AND `resume` leaves the chip
    running, the end state of every other path. Not `reset run`: in this
    fork that verb leaves the hart sitting at the reset vector with the
    peripherals at their reset values - measured on a CH32V203, the
    program counter still zero and the clock tree untouched four hundred
    milliseconds later - so the image would be in the chip and not
    running, and the board would look dead. No debug-enable is taken back down
    afterwards: `break_here()` on this core is an ebreak, which with no
    debugger attached escalates to the fault vector rather than halting
    the core, so a probe-less power-on and a just-flashed board behave
    the same way. The probe is named by its USB serial when the manifest
    gives one (`adapter serial`, before the target script - the fork
    honours it, and with two WCH-Links attached each answers its own
    chip)."""
    if prog["type"] != "wch_link":
        die("programmer type '%s' is not a WCH-Link" % prog["type"])
    openocd = getattr(manifest, "WCH_OPENOCD", "/sw/wch-openocd/bin/openocd")
    cfg = os.path.join(os.path.dirname(openocd), "wch-riscv.cfg")
    argv = [openocd]
    if prog.get("serial"):
        argv += ["-c", "adapter serial %s" % prog["serial"]]
    return argv + NO_SERVER_PORTS + ["-f", cfg] + end_legs_setup(elffile) + [
                   "-c", "program %s verify" % elffile] + END_LEGS + [
                   "-c", "reset halt",
                   "-c", "resume",
                   "-c", "exit"]


def rp2350_openocd_argvs(prog, elffile, arm):
    """THE STATE-INDEPENDENT FLASH VERB of the RP2350, as two OpenOCD
    invocations run in order. It is state-independent in two senses: it
    does not care what the image already in the flash was doing (a sleep
    with no wake source, a wedged clock tree, a program that stopped the
    oscillator), and it does not care which ARCHITECTURE that image ran.

    (1) THE RESCUE, over the debug port and nothing else. The chip's
        rescue reset (datasheet 3.5.8) lives in the RP-AP's control
        register and works "even when system clocks are stopped and the
        switched core power domain is powered down"; it leaves the chip
        halted in the bootrom, in the Arm architecture, with the clock
        tree at its reset state. The configuration built here has a DAP
        and NO TARGET behind it on purpose: the target script's own
        rescue path examines a core first, and a core that cannot be
        examined is exactly the case a rescue is for. Measured: from a
        chip made dormant with no wake source, `set RESCUE 1` with the
        target script fails and this succeeds.

    (2) THE PROGRAMMING, as core 0 of the Arm pair - which after the
        rescue is what is running, whatever the new image names - then
        `reset run`, which hands the chip back to the bootrom and so to
        the architecture the new image's IMAGE_DEF asks for.

    On an Arm image the session ends by taking halting debug back down
    (DHCSR with its key and every control bit clear), the samc21 lesson:
    a core with C_DEBUGEN set HALTS on a breakpoint instead of faulting,
    and break_here() is where every panic ends. There is no such write
    after a RISC-V image: that register belongs to a core which is not
    the one running.

    The binary is Raspberry Pi's OpenOCD fork (the manifest's
    RPI_OPENOCD, or the programmer entry's own "openocd"): the release
    0.12.0 does not know this chip at all, and the git build of it
    cannot debug Hazard3."""
    openocd = prog.get("openocd") or getattr(
        manifest, "RPI_OPENOCD", "/sw/openocd-rpi-acff23f/bin/openocd")
    head = [openocd] + openocd_interface(prog)
    rescue = head + [
        "-c", "adapter speed 1000",
        "-c", "transport select swd",
        "-c", "swd newdap rp2350 cpu -expected-id 0x00040927",
        "-c", "dap create rp2350.dap -adiv6 -chain-position rp2350.cpu",
        "-c", "init",
        "-c", "rp2350.dap apreg 0x80000 0 0x80000000",
        "-c", "rp2350.dap apreg 0x80000 0 0",
        "-c", "shutdown",
    ]
    program = head + [
        "-c", "set USE_CORE cm0",
        "-c", "adapter speed 5000",
        "-f", "target/rp2350.cfg",
    ] + end_legs_setup(elffile) + [
        "-c", "program %s verify" % elffile,
    ] + END_LEGS + [
        "-c", "reset run",
    ]
    if arm:
        program += ["-c", "mww 0xE000EDF0 0xA05F0000"]
    program += ["-c", "exit"]
    return [rescue, program]


def wch_probe_reset(prog, console):
    """USBDEVFS_RESET on the WCH-Link once the programming session has
    closed - the hands-free replug (docs/probes/wch-link.md). Two probe
    kinds want it: the CH549 kind's serial bridge keeps the tail of a
    burst sent into a CLOSED port - the banner an image prints the moment
    `resume` starts it, before anyone opens the console - and then serves
    every later burst that many bytes late, so a suite's `ALL:` line
    would sit behind a banner nobody read; and a LinkE's bulk transport
    wedges after a suite that slept the core. The reset re-enumerates the
    probe, which takes about a second, so the console's by-id node is
    waited for before returning and `brio run` right after finds it. A
    probe with no serial in the manifest is left alone."""
    serial = prog.get("serial")
    if not serial:
        return
    node = None
    for d in glob.glob("/sys/bus/usb/devices/*"):
        try:
            with open(os.path.join(d, "serial")) as f:
                if f.read().strip() != serial:
                    continue
            with open(os.path.join(d, "busnum")) as f:
                bus = int(f.read())
            with open(os.path.join(d, "devnum")) as f:
                dev = int(f.read())
            node = "/dev/bus/usb/%03d/%03d" % (bus, dev)
        except OSError:
            continue
    if node is None:
        print("bench: WCH-Link %s not found on the bus, no reset" % serial)
        return
    fd = os.open(node, os.O_WRONLY)
    try:
        fcntl.ioctl(fd, 0x5514)   # USBDEVFS_RESET
    finally:
        os.close(fd)
    deadline = time.time() + 6.0
    while console and time.time() < deadline:
        if os.path.exists(console):
            return
        time.sleep(0.1)
    if console and not os.path.exists(console):
        print("bench: %s did not come back after the probe's reset" % console)

# NO SERVER PORTS. A flash session needs no gdb, telnet or tcl server,
# and OpenOCD opens all three at fixed ports (3333, 4444, 6666) unless
# told otherwise - so two sessions on two probes at once, each board's
# own, collide on the bind: measured, one RP2040 flash failed on port
# 3333 held by a WCH session started a moment before. Every invocation
# in this file disables them, before the target script opens them.
NO_SERVER_PORTS = ["-c", "gdb_port disabled",
                   "-c", "telnet_port disabled",
                   "-c", "tcl_port disabled"]


def openocd_interface(prog):
    """The `-f interface/... -c adapter serial ...` half of an OpenOCD
    command line, from the manifest's programmer entry, with the server
    ports disabled. Three kinds: "openocd_cmsisdap" (the HID backend is
    the Atmel-ICE's, see openocd_args), "openocd_stlink" (one transport,
    addressed by its real USB serial) and "openocd_jlink" (a SEGGER
    J-Link, which speaks JTAG too and so is told SWD). Each is addressed
    by the entry's "serial" when it gives one."""
    kind = prog["type"]
    if kind == "openocd_cmsisdap":
        # The backend is the probe's: "hid" (the default, the Atmel-ICE's
        # - see openocd_args) or "usb_bulk" (a CMSIS-DAP v2 probe such as
        # the Raspberry Pi Debug Probe, which has no HID interface at all).
        argv = ["-f", "interface/cmsis-dap.cfg",
                "-c", "cmsis_dap_backend %s" % prog.get("backend", "hid")]
    elif kind == "openocd_stlink":
        argv = ["-f", "interface/stlink.cfg"]
    elif kind == "openocd_jlink":
        argv = ["-f", "interface/jlink.cfg", "-c", "transport select swd"]
    else:
        die("programmer type '%s' is not an OpenOCD probe" % kind)
    if prog.get("serial"):
        argv += ["-c", "adapter serial %s" % prog["serial"]]
    return argv + NO_SERVER_PORTS


# A flash ends every leg, through gdb: the letter record's magic cleared
# when it is the deliberate one (0xB7DE) and written back as it was
# otherwise, in one expression over the symbol (cmake/end_legs.tcl says
# why; cmake/probe.cmake's brio_probe_bmp carries the same line). An image
# with no record has no such symbol: gdb reports it and goes on.
BMP_END_LEGS = ("set var *(unsigned short *) &'brio::letter_crumb' = "
                "*(unsigned short *) &'brio::letter_crumb' == 0xb7de ? 0 : "
                "*(unsigned short *) &'brio::letter_crumb'")


def bmp_args(prog, elffile):
    """A Black Magic Probe (programmer type "bmp"): the probe runs a gdb
    server of its own on its first serial port, so no OpenOCD takes part
    and the command is the toolchain's gdb (the manifest's ARM_GDB) on
    the entry's "port" - the same command cmake/probe.cmake's
    brio_probe_bmp() gives an <app>-upload target. gdb connects, scans
    the SWD port, attaches to the target the scan finds, loads the image,
    compares every loaded section with the target's memory, ends a
    declared leg (BMP_END_LEGS), prints the four bytes of each panic record
    the image keeps and clears its magic, by its address (cmake/end_legs.tcl
    says why), and ends the session with `kill`. This is
    the sequence the probe's own
    documentation gives for a scripted load. gdb's exit status tells the
    last command only, so what it prints - compare-sections' "matched" or
    "MIS-MATCHED" for each section - is the verdict, which bmp_flash()
    reads. No target script, no reset sequence and no DHCSR write of the
    OpenOCD path runs here."""
    port = prog.get("port")
    if not port:
        die("bmp programmer without a 'port' in the manifest")
    if not os.path.exists(port):
        die("bmp port %s does not exist (brio list)" % port)
    gdb = getattr(manifest, "ARM_GDB", "/sw/arm-none-eabi/bin/arm-none-eabi-gdb")
    records = []
    for address in panic_records(os.path.join(ROOT, elffile)):
        # The four bytes printed first: a pending record's code and
        # context reach the console before the magic goes (end_legs.tcl).
        records += ["-ex", "x/4xb 0x%x" % address,
                    "-ex", "set var *(unsigned short *) 0x%x = 0" % address]
    return [gdb, "-nx", "--batch",
            "-ex", "target extended-remote %s" % port,
            "-ex", "monitor swd_scan",
            "-ex", "attach 1",
            "-ex", "load",
            "-ex", "compare-sections",
            "-ex", BMP_END_LEGS] + records + [
            "-ex", "kill",
            elffile]


def bmp_flash(prog, elffile):
    """Run bmp_args()'s command and judge it: 0 only when gdb exits 0,
    compare-sections printed at least one section as matched and none as
    MIS-MATCHED. gdb's own status is not enough (measured, gdb 17.2, with
    no probe: in batch mode it is the last command's alone): it is not 0
    when `kill` finds nothing attached - no probe on the port, no target,
    a refused attach - and it is 0 after a section that did not match,
    which compare-sections reports as a warning. The lines it prints are
    "Section <name>, range <from> -- <to>: matched." and the same ending
    in "MIS-MATCHED!"; gdb's output goes to the terminal as it comes."""
    argv = bmp_args(prog, elffile)
    print("bench: " + " ".join(argv))
    gdb = subprocess.Popen(argv, cwd=ROOT, stdout=subprocess.PIPE, stderr=subprocess.STDOUT,
                           text=True, errors="replace")
    matched = mismatched = 0
    for line in gdb.stdout:
        sys.stdout.write(line)
        sys.stdout.flush()
        if line.startswith("Section "):
            if "MIS-MATCHED" in line:
                mismatched += 1
            elif line.rstrip().endswith(": matched."):
                matched += 1
    rc = gdb.wait()
    if rc != 0:
        return rc
    if mismatched or not matched:
        print("bench: gdb compared %d section(s) as matched and %d as MIS-MATCHED: "
              "the image is not in the chip as the file has it" % (matched, mismatched))
        return 1
    return 0


def msd_flash(prog, binfile, app):
    """THE ST-LINK'S OWN FLASHER. A Nucleo's ST-LINK/V2.1 also enumerates as
    a small mass-storage drive (NODE_<part>), and a .bin dropped on it is
    programmed at 0x08000000 by the probe's firmware - connect under reset,
    program, verify, reset - after which the drive re-enumerates and a
    FAIL.TXT is left on it when anything went wrong (measured on position
    G: a garbage file draws "The application file format is unknown", a
    good image leaves no FAIL.TXT and removes a stale one). The proof an
    image is running is its banner on the console, which is what `run`
    reads anyway.

    This kind exists because a Nucleo-32's debug port can go silent until
    the board is replugged (the manifest carries the record): the
    MSD is then the one way in,
    and it is also why nothing here halts the core, clears DBGMCU_CR or
    reads anything back over SWD - the debug-in-Stop bits that openocd_args
    takes down are set only by an OpenOCD examine, which never happens on
    this path. The drive is mounted through udisks, no root needed."""
    label = prog.get("label")
    if not label:
        die("programmer type stlink_msd needs a \"label\" (the drive's volume "
            "label, e.g. NODE_G031K8)")
    dev = os.path.realpath(os.path.join("/dev/disk/by-label", label))
    if not os.path.exists(dev):
        die("no drive labelled %s - is the board plugged in? (brio list)"
            % label)
    block = os.path.basename(dev)

    def mounted_at():
        out = subprocess.run(["udisksctl", "mount", "-b", dev],
                             capture_output=True, text=True)
        text = (out.stdout + out.stderr).strip()
        m = re.search(r" at (\S+)", text)
        if m:
            return m.group(1).rstrip(".")
        out = subprocess.run(["findmnt", "-n", "-o", "TARGET", dev],
                             capture_output=True, text=True)
        if out.stdout.strip():
            return out.stdout.strip()
        die("cannot mount %s (%s): %s" % (label, dev, text))

    def unmount():
        subprocess.run(["udisksctl", "unmount", "-b", dev],
                       capture_output=True, text=True)

    def drive_size():
        try:
            with open("/sys/class/block/%s/size" % block, encoding="ascii") as f:
                return int(f.read().strip() or "0")
        except OSError:
            return 0

    mnt = mounted_at()
    target = os.path.join(mnt, app + ".bin")
    size = os.path.getsize(binfile)
    with open(binfile, "rb") as src, open(target, "wb") as dst:
        dst.write(src.read())
        dst.flush()
        os.fsync(dst.fileno())
    os.sync()
    unmount()
    print("bench: %s -> %s (%d bytes) via the ST-LINK's mass-storage flasher"
          % (os.path.basename(binfile), label, size))
    # The probe programs, resets the target and re-enumerates the drive
    # (its size reads 0 for a moment): wait for that cycle, bounded.
    t0 = time.time()
    seen_zero = False
    while time.time() - t0 < 20.0:
        if drive_size() == 0:
            seen_zero = True
        elif seen_zero:
            break
        time.sleep(0.2)
    if not seen_zero:
        print("bench: MSD flash FAILED - the drive never re-enumerated, so the "
              "probe did not process %s.bin (measured: a processed file, good "
              "or bad, cycles the drive within a few seconds)" % app)
        return 1
    time.sleep(1.0)
    for attempt in range(5):
        try:
            mnt = mounted_at()
            break
        except SystemExit:
            if attempt == 4:
                raise
            time.sleep(2.0)
    fail = os.path.join(mnt, "FAIL.TXT")
    reason = None
    if os.path.isfile(fail):
        with open(fail, encoding="ascii", errors="replace") as f:
            reason = f.read().strip()
    unmount()
    if reason is not None:
        print("bench: MSD flash FAILED - the probe says: %s" % reason)
        return 1
    print("bench: MSD flash done, no FAIL.TXT - the target was reset by the "
          "probe and is running %s (NB no SWD on this position: DBGMCU_CR is "
          "not touched and nothing is read back)" % app)
    return 0


def elf_image(args, spec):
    """--elf: the image is the file given, no build. Refused where the
    board's mechanism wants another format (avrdude a .hex, the ST-LINK's
    drive a .bin), and with an app name beside it. Returns the path."""
    if args.app:
        die("--elf programs the file given: leave the app name out")
    if spec["flash"] in ("avrdude", "stlink_msd"):
        die("--elf is for the OpenOCD boards: this board's %s wants a %s, so it "
            "takes an app name and builds it"
            % ("avrdude" if spec["flash"] == "avrdude" else "ST-LINK drive",
               ".hex" if spec["flash"] == "avrdude" else ".bin"))
    path = os.path.abspath(args.elf)
    if not os.path.isfile(path):
        die("no such file: %s" % path)
    return path


def elf_app_name(args, spec, btype):
    """What `brio run` should take the console speed from after an --elf:
    the file's stem when it names an app of the board's project built for
    this board type (a reference build of a suite), else nothing - the
    last flashed app's speed stays, and `brio run --app` overrides it."""
    stem = os.path.basename(args.elf)
    stem = stem[:-4] if stem.endswith(".elf") else stem
    base = re.sub(r"-[0-9]+$", "", stem)
    info = apps_roster(spec["project"])["apps"].get(base)
    if info and btype in info["boards"]:
        return stem
    print("bench: %s is not an app of %s/ built for this board type: the console "
          "speed stays the last flashed app's (brio run --app overrides it)"
          % (stem, spec["project"]))
    return None


def cmd_flash(args):
    btype = board_entry(args.name)["board"]
    spec = board_type(btype)
    project, preset = spec["project"], spec["preset"]
    # Refuse an impossible request BEFORE spending a build on it.
    if args.erase and spec["flash"] != "avrdude":
        die("--erase is an avrdude option: on an OpenOCD target, `program "
            "... verify` erases exactly the sectors it writes, and there is "
            "no NvHeap on the SAM or the STM32 yet to protect from a chip "
            "erase")
    if board_entry(args.name)["programmer"]["type"] == "bmp" and spec["flash"] != "openocd":
        # The Black Magic Probe loads through gdb over SWD: an avrdude or a
        # WCH board has no SWD port, and the RP2350's verb is a rescue over
        # its debug port that only OpenOCD performs (rp2350_openocd_argvs).
        die("a bmp programmer drives the SWD board types written by OpenOCD "
            "(\"openocd\" in BOARD_TYPES); board type %s is written by %s"
            % (btype, spec["flash"]))
    if args.elf:
        elffile = elf_image(args, spec)
        app = elf_app_name(args, spec, btype)
        print("bench: board %s -> %s as it is, no build" % (args.name, elffile))
    else:
        if not args.app:
            die("brio flash <board> <app>, or brio flash <board> --elf PATH")
        app = args.app
        print("bench: board %s -> %s/ preset %s, target %s"
              % (args.name, project, preset, app))
        # Cheap (a fresh roster too, in case an app's "// build:" lines or
        # the app list itself changed since the last configure). Presets
        # resolve against their own CMakePresets.json, so cmake runs from
        # the owning project's directory - the repo root is not a CMake
        # project.
        projdir = os.path.join(ROOT, project)
        rc = subprocess.call(["cmake", "--preset", preset], cwd=projdir)
        if rc != 0:
            return rc
        # The roster is fresh now: an app whose "// build:" lines changed
        # since the last configure resolves as it is today.
        info, btype = resolve_app(args.name, app)
        rc = subprocess.call(["cmake", "--build", "--preset", preset,
                              "--target", app], cwd=projdir)
        if rc != 0:
            return rc
        elffile = os.path.join("build-cmake", preset, app + ".elf")
        if spec["flash"] in ("openocd", "wch_openocd", "rp2350_openocd") \
                and not os.path.isfile(os.path.join(ROOT, elffile)):
            die("no %s after the build" % elffile)

    prog = board_entry(args.name)["programmer"]
    if prog["type"] == "stlink_msd":
        binfile = os.path.join(ROOT, "build-cmake", preset, app + ".bin")
        if not os.path.isfile(binfile):
            die("no %s after the build" % binfile)
        rc = msd_flash(prog, binfile, app)
        if rc == 0:
            state_write(args.name, app)
        return rc
    if spec["flash"] == "rp2350_openocd":
        rc = 0
        for step in rp2350_openocd_argvs(prog, elffile, arm=btype == "weact2350b"):
            print("bench: " + " ".join(step))
            rc = subprocess.call(step, cwd=ROOT)
            if rc != 0:
                return rc
        if app:
            state_write(args.name, app)
        return rc
    if spec["flash"] == "openocd" and prog["type"] == "bmp":
        # gdb's load through the probe, judged by what gdb prints; the
        # RP2040's rescue below is an OpenOCD session and is not run.
        rc = bmp_flash(prog, elffile)
        if rc == 0 and app:
            state_write(args.name, app)
        return rc
    if spec["flash"] == "openocd":
        if "rp2040" in spec["target_cfg"]:
            rescue = rp2040_rescue_args(prog, spec["target_cfg"])
            print("bench: " + " ".join(rescue))
            rc = subprocess.call(rescue, cwd=ROOT)
            if rc != 0:
                return rc
        argv = openocd_args(prog, elffile, spec["target_cfg"])
    elif spec["flash"] == "wch_openocd":
        argv = wch_openocd_args(prog, elffile)
    else:
        hexfile = os.path.join("build-cmake", preset, app + ".hex")
        if not os.path.isfile(os.path.join(ROOT, hexfile)):
            die("no %s after the build" % hexfile)
        nvheap_preflight(prog, spec["mcu"], hexfile, chip_erase=args.erase)
        argv = avrdude_args(prog, spec["mcu"], hexfile, chip_erase=args.erase)

    print("bench: " + " ".join(argv))
    rc = subprocess.call(argv, cwd=ROOT)
    if rc == 0 and app:
        state_write(args.name, app)
    if spec["flash"] == "wch_openocd":
        # The image is already running and may have printed into a port
        # nobody holds open: clear the probe's bridge before anyone does.
        wch_probe_reset(prog, console_of(board_entry(args.name)))
    return rc


# ---------------------------------------------------------------------------
#  NvHeap preflight: what is about to be overwritten
#
#  A flash NvHeap (util/nv_heap.hpp, docs/design/nv-heap.md) keeps its map in
#  the last erase units of the part and its blocks in the free flash between
#  and above the image's sections. Nothing in the toolchain knows that: the
#  linker places code and read-only data wherever they fit, and the first sign
#  that a grown image has landed on a stored block is the loss report at the
#  next mount.
#
#  So before writing, read the chip, find the current map version if there is
#  one, and say plainly which stored blocks the new image would take down.
#  This WARNS AND NEVER BLOCKS - it is information, not a policy, and the
#  application is the one that decides whether losing a table matters. When
#  the chip holds no valid map (the usual case) it says nothing at all.
#
#  The map layout below mirrors util/nv_heap.hpp and must move with it. Two of
#  the heap's template parameters are not recorded in the map, so both are
#  searched rather than assumed: the rotation is looked for in the last few
#  pages, and the entry-table width is whatever makes the checksum come out.
# ---------------------------------------------------------------------------

NVHEAP_MAGIC = 0x5048564E          # "NVHP", little-endian
NVHEAP_FORMAT = 1
NVHEAP_HEADER = 16
NVHEAP_ENTRY = 14
NVHEAP_PAGE = 512                  # the erase unit of every AVR128DA/DB
NVHEAP_SEARCH_PAGES = 8            # map_pages is a template parameter: look
NVHEAP_MAX_BLOCKS = 35             # ... and so is max_blocks (35 fills a page)


def crc16_ccitt(data):
    crc = 0xFFFF
    for byte in data:
        crc ^= byte << 8
        for _ in range(8):
            crc = ((crc << 1) ^ 0x1021) & 0xFFFF if crc & 0x8000 \
                else (crc << 1) & 0xFFFF
    return crc


def nvheap_version(page):
    """The map version in this page, or None. Returns (seq, entries) with
    entries as (record_id, first_page, size_pages, payload_len)."""
    if len(page) < NVHEAP_HEADER + NVHEAP_ENTRY + 2:
        return None
    magic, fmt, count = (int.from_bytes(page[0:4], "little"), page[4], page[5])
    if magic != NVHEAP_MAGIC or fmt != NVHEAP_FORMAT:
        return None
    for blocks in range(1, NVHEAP_MAX_BLOCKS + 1):
        size = NVHEAP_HEADER + NVHEAP_ENTRY * blocks + 2
        if size > len(page):
            break
        if count > blocks:
            continue          # this table is too narrow to hold that count
        if crc16_ccitt(page[:size - 2]) != int.from_bytes(page[size - 2:size],
                                                          "little"):
            continue
        entries = []
        for i in range(count):
            at = NVHEAP_HEADER + i * NVHEAP_ENTRY
            entries.append((int.from_bytes(page[at:at + 2], "little"),
                            int.from_bytes(page[at + 2:at + 4], "little"),
                            int.from_bytes(page[at + 4:at + 6], "little"),
                            int.from_bytes(page[at + 6:at + 10], "little")))
        return int.from_bytes(page[8:12], "little"), entries
    return None


def nvheap_current(flash):
    """The live blocks of the newest map version in the chip, or None."""
    best = None
    for i in range(1, NVHEAP_SEARCH_PAGES + 1):
        base = len(flash) - i * NVHEAP_PAGE
        if base < 0:
            break
        found = nvheap_version(flash[base:base + NVHEAP_PAGE])
        if found and (best is None or found[0] > best[0]):
            best = found
    return best


def hex_pages(path):
    """The flash PAGES an Intel HEX file writes - which is exactly what
    avrdude erases. Handles both extended-address record types; an AVR image
    is two chunks with a hole between them, so the page set matters and the
    span from zero would be a lie."""
    pages = set()
    base = 0
    with open(path, encoding="ascii") as f:
        for line in f:
            line = line.strip()
            if not line.startswith(":"):
                continue
            raw = bytes.fromhex(line[1:])
            count, offset, kind = raw[0], (raw[1] << 8) | raw[2], raw[3]
            if kind == 0:
                start = base + offset
                for page in range(start // NVHEAP_PAGE,
                                  (start + count - 1) // NVHEAP_PAGE + 1):
                    pages.add(page)
            elif kind == 2:
                base = ((raw[4] << 8) | raw[5]) << 4
            elif kind == 4:
                base = ((raw[4] << 8) | raw[5]) << 16
    return pages


def read_flash(prog, mcu):
    """The whole flash of the chip, or None if it cannot be read."""
    out = os.path.join(ROOT, "build-cmake", "bench_flash.bin")
    try:
        os.makedirs(os.path.dirname(out), exist_ok=True)
        argv = avrdude_base(prog, mcu) + ["-q", "-q",
                                          "-U", "flash:r:%s:r" % out]
        if subprocess.call(argv, cwd=ROOT) != 0:
            return None
        with open(out, "rb") as f:
            return f.read()
    except OSError:
        return None


def nvheap_preflight(prog, mcu, hexfile, chip_erase=False):
    """Warn about stored blocks this flash would destroy. Never blocks."""
    flash = read_flash(prog, mcu)
    if flash is None:
        return
    # avrdude trims trailing erased bytes off a raw read.
    size = NVHEAP_PAGE * ((len(flash) + NVHEAP_PAGE - 1) // NVHEAP_PAGE)
    flash = flash.ljust(size, b"\xff")
    current = nvheap_current(flash)
    if current is None:
        return                       # no heap in this chip: nothing to say
    seq, entries = current
    if not entries:
        return
    if chip_erase:
        print("bench: WARNING - the chip holds an NvHeap map (seq %d) with %d "
              "live block(s): %s" %
              (seq, len(entries), ", ".join("id 0x%04X" % e[0] for e in entries)))
        print("bench:           --erase wipes the whole flash: ALL of them go, "
              "map included.")
        return
    pages = hex_pages(os.path.join(ROOT, hexfile))
    hit = [e for e in entries
           if any(p in pages for p in range(e[1], e[1] + e[2]))]
    if hit:
        print("bench: WARNING - this image lands on %d stored block(s) of the "
              "NvHeap map (seq %d):" % (len(hit), seq))
        for rid, first, span, length in hit:
            print("bench:           id 0x%04X at 0x%05X, %d page(s), %d bytes"
                  % (rid, first * NVHEAP_PAGE, span, length))
        print("bench:           they will fail their checksum at the next "
              "mount and be reported lost.")
    else:
        print("bench: preflight - %d live NvHeap block(s) (map seq %d), none "
              "in this image's pages." % (len(entries), seq))


# The UPDI clock of an EDBG-class probe. Without -B avrdude leaves the
# probe's own default: 500 kHz on the Atmel-ICE (firmware 1.46), 100 kHz
# on the PICkit 4 (firmware 1.14) - measured, 32 KB written in 11.9 s and
# verified in 5.9 s there, 4.4 s and 2.5 s at 500 kHz. Above 225 kHz the
# probe moves the target's UPDI off its 4 MHz reset clock (DS40002247B
# 37.3.1.1, Table 37-1), which the data sheet recommends only with the
# BOD at its highest level; every image this tool writes is verified.
# 900 kHz gains another second, 1800 kHz nothing more. A SerialUPDI
# adapter takes its rate from "baud" instead.
UPDI_CLOCK = "500kHz"


def avrdude_base(prog, mcu):
    argv = [manifest.AVRDUDE, "-p", mcu, "-c", prog["type"]]
    if prog["type"] == "serialupdi":
        port = prog.get("port")
        if not port:
            die("serialupdi programmer without a 'port' in the manifest")
        argv += ["-P", port, "-b", str(prog.get("baud", 230400))]
    else:
        argv += ["-B", UPDI_CLOCK]
        if prog.get("serial"):
            argv += ["-P", "usb:" + prog["serial"]]
    return argv


