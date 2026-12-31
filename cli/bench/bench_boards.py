#!/usr/bin/env python3
# ============================================================================
#  bench_boards.py - THE BENCH MANIFEST: which physical board is which.
#
#  This is the EXAMPLE manifest, one entry per board type the build knows.
#  Copy it to private/bench_boards.py, keep the entries for the boards on
#  your desk, and fill in their consoles and probes: bin/brio loads
#  private/bench_boards.py when it exists and this file otherwise, and
#  nothing imports either by name (cli/bench/manifest.py).
#
#  Three separate concerns, and this file is the middle one:
#    1. BUILD         - a CMake target per app x board TYPE, auto-discovered
#                       from each app's own "// build: boards = ..." header
#                       comment. Never a target per physical board.
#    2. IDENTITY      - this file: the boards actually on the desk, each with
#                       its board type, its console and its programmer.
#    3. ORCHESTRATION - bin/brio, which reads this manifest, resolves a
#                       target, flashes and drives the consoles.
#
#  A board's NAME here is what brio commands take (`brio flash adb console`):
#  <family><board>[.<n>], all lower case. The family is one letter - a
#  AVR, s SAM, g STM32G0, f STM32F4, h STM32H5, w WCH QingKe, r Raspberry
#  Pi - and the board the chip's short mark: the series for an AVR (adb,
#  ada, aea, am0 for the megaAVR 0-series), the number elsewhere (sc21,
#  gb1, f446, h562r, w203, r2350). A number after a dot tells IDENTICAL boards apart
#  (adb.1, adb.2) and appears only when the desk holds more than one;
#  the bare name of such a board is refused with the list. The name
#  follows the board: moving it to another USB socket means editing its
#  entry here - nothing else.
#
#  VIEWS. The same hardware reached another way is a VIEW of its board,
#  named after a further dot and declared in the board's "views" as the
#  fields it overrides: "u" a console over the board's own USB, "rv" the
#  image built for the chip's other architecture, "c1" a second core's
#  console - `brio run r2350.rv.u a`. A view is never an entry of its
#  own, so a probe's serial is written once per board.
#
#  BOARD TYPES (the keys of cli/bench/common.py's BOARD_TYPES) decide which
#  project builds for a board and how firmware gets in:
#      db28 db32 db48   AVR DA/DB, written by avrdude over UPDI
#      c21j             SAM C21, written by OpenOCD over SWD (CMSIS-DAP)
#      g0b1re g071rb g031k8   STM32G0 Nucleos, written by OpenOCD over SWD
#                       through the board's own ST-LINK
#      g0b1cb           STM32G0B1CB core board (WeAct, 48 pins), written by
#                       OpenOCD over SWD through a standalone ST-LINK
#      v006k8 v003f4    CH32V006K8 / CH32V003F4, written by WCH's OpenOCD
#                       fork through a WCH-Link (SDI, WCH's own debug transport)
#      pico picow weact2040   RP2040 boards (a Raspberry Pi Pico / Pico H, a
#                       Pico W, a WeAct board), written by OpenOCD over
#                       multidrop SWD through a CMSIS-DAP probe - the
#                       Raspberry Pi Debug Probe
#      f429zi f446re f411ce   STM32F4 boards, written by OpenOCD over SWD
#                       through an ST-LINK (a board's own, or a standalone V3)
#      h562rg h562vg    STM32H562 core boards (WeAct, 64 and 100 pins),
#                       written by the OpenOCD build that knows the STM32H5
#                       (the entry's "openocd") over SWD through a CMSIS-DAP
#                       probe
#      h523ce           STM32H523 core board (WeAct, 48 pins), written by
#                       the same OpenOCD build over SWD through an ST-LINK
#      g474ce           STM32G474 core board (WeAct "Long", 48 pins), written
#                       by the release OpenOCD over SWD through a CMSIS-DAP
#                       v2 probe (a WeAct MiniDebug), connected under reset
#      v203c8 v303cb v303vc   CH32V203C8 / CH32V303CB / CH32V303VC,
#                       written by WCH's OpenOCD fork through a WCH-Link
#                       over this family's two-wire debug port
#      x035f8           CH32X035F8U6 on WCH's evaluation board, written by
#                       the same OpenOCD fork through a WCH-LinkE over the
#                       series' two-wire debug port (PC18/PC19)
#      weact2350b weact2350b-rv   ONE RP2350 board under TWO TYPES, because
#                       on this chip the ARCHITECTURE is a build axis: the
#                       same silicon runs a Cortex-M33 pair or a Hazard3
#                       RISC-V pair and the image in the flash decides which,
#                       so the type carries the preset and therefore the
#                       architecture. Written by RPI_OPENOCD below (the only
#                       build that reaches this chip) through the same
#                       Raspberry Pi Debug Probe, by a verb that is
#                       STATE-INDEPENDENT: a rescue over the debug port
#                       alone, then the programming as core 0 of the Arm
#                       pair, then a reset (flash.py)
#
#  CONSOLES. A board with a serial-less USB bridge (a CH340 has no unique
#  serial: two of them collide in /dev/serial/by-id) is addressed by
#  /dev/serial/by-path, i.e. by the USB SOCKET it is plugged into; a
#  board whose bridge carries a real serial (a Nucleo's ST-LINK) by
#  /dev/serial/by-id, stable across sockets. Consoles are observability
#  only: firmware never goes in through them.
#  A board used from more than one host system gives "console" as a dict
#  keyed by system, {"linux": ..., "darwin": ...}. macOS has no
#  /dev/serial tree: a CH340 is /dev/cu.usbserial-<location>, named after
#  the USB location it is plugged into (the by-path of macOS).
#
#  PROGRAMMERS, by "type":
#    atmelice_updi / pickit4_updi / pickit5_updi   a probe over UPDI
#                       (avrdude, which takes the type as its -c); "serial"
#                       only when two probes of the kind are attached
#    serialupdi         {"type": "serialupdi", "port": ..., "baud": ...}
#    openocd_cmsisdap   OpenOCD driving an Atmel-ICE (or any CMSIS-DAP probe)
#                       over SWD; "serial" = the probe's USB serial; "backend"
#                       = "hid" (the default, the ICE) or "usb_bulk" (a
#                       CMSIS-DAP v2 probe, the Raspberry Pi Debug Probe);
#                       "openocd" = this probe's own OpenOCD binary when the
#                       shared OPENOCD below will not do (an RP2040 board
#                       whose flash chip the 0.12.0 release does not know)
#    openocd_stlink     OpenOCD driving an ST-LINK; "serial" = its USB serial
#                       (the same device carries the Nucleo's console)
#    openocd_jlink      OpenOCD driving a SEGGER J-Link over SWD; "serial" =
#                       its USB serial
#    bmp                a Black Magic Probe, its own gdb server driven by
#                       ARM_GDB below: {"type": "bmp", "port": ...}, the
#                       probe's first serial port (its gdb server), by-id
#    stlink_msd         the ST-LINK's mass-storage flasher, the fallback when
#                       its debug port does not answer: {"type": "stlink_msd",
#                       "label": "NODE_G031K8"} (the drive's volume label)
#    wch_link           a WCH-Link (RISC-V mode) driven by WCH's OpenOCD fork
#                       (WCH_OPENOCD below); the same device carries a serial
#                       port, which is the CH32 board's console when its
#                       USART is wired to the probe's TX/RX pins
#
#  THE HARNESS'S PARTNER. A board that sits on the harness
#  (docs/boards/harness.md) names the RP2350B that plays the far end of its
#  wires: "partner": "r2350.u", that board's name here, whose console is
#  its own USB. `brio run` then passes on the lines a suite has for it, and
#  `brio partner` speaks to it. No board of this example has one.
#
#  IDENTITY IN THE CHIP. An "id" is the label an AVR board carries in its
#  USERROW (avrxt/userrow.hpp: written once over UPDI, printed by every
#  suite's banner); a SAM board is told by its factory die serial and an
#  STM32 by its 96-bit unique device ID, both read over SWD - recorded
#  here so a suite can compare the chip in hand against the manifest.
# ============================================================================

BOARDS = {
    "adb": {
        # An AVR128DB48 board (the only one of its kind on this desk, so no
        # number): console on a CH340 (by-path), an Atmel-ICE
        # over UPDI. "serial" is needed only with two such probes attached.
        "board": "db48",
        "id": "brio-a",
        "console": "/dev/serial/by-path/pci-0000:00:14.0-usb-0:1.1:1.0-port0",
        "programmer": {"type": "atmelice_updi", "serial": None},
    },
    "sc21": {
        # An ATSAMC21J18A board: console on a CH340, an Atmel-ICE as a
        # CMSIS-DAP probe over SWD.
        "board": "c21j",
        "id": None,
        "die_serial": None,
        "console": "/dev/serial/by-path/pci-0000:00:14.0-usb-0:1.2:1.0-port0",
        "programmer": {"type": "openocd_cmsisdap", "serial": "J000000000000"},
    },
    "gb1": {
        # A Nucleo-G0B1RE: the on-board ST-LINK is both the probe and the
        # console, one USB serial for both.
        "board": "g0b1re",
        "id": None,
        "device_uid": None,
        "console": "/dev/serial/by-id/usb-STMicroelectronics_STM32_STLink_000000000000000000000000-if02",
        "programmer": {"type": "openocd_stlink", "serial": "000000000000000000000000"},
    },
    "g71": {
        "board": "g071rb",
        "id": None,
        "device_uid": None,
        "console": "/dev/serial/by-id/usb-STMicroelectronics_STM32_STLink_111111111111111111111111-if02",
        "programmer": {"type": "openocd_stlink", "serial": "111111111111111111111111"},
    },
    "g31": {
        # A Nucleo-32; the same ST-LINK arrangement, and the mass-storage
        # flasher as the fallback: {"type": "stlink_msd", "label": "NODE_G031K8"}.
        "board": "g031k8",
        "id": None,
        "device_uid": None,
        "console": "/dev/serial/by-id/usb-STMicroelectronics_STM32_STLink_222222222222222222222222-if02",
        "programmer": {"type": "openocd_stlink", "serial": "222222222222222222222222"},
    },
    "gb1c": {
        # WeAct's STM32G0B1 core board (an STM32G0B1CBT6) on a standalone
        # ST-LINK/V2-1: SWD to the board's four-pin header, the probe's
        # NRST wired to the board's NRST pin; the console the probe's
        # virtual COM port wired to the board's USART2 (PA2/PA3).
        "board": "g0b1cb",
        "id": None,
        "console": "/dev/serial/by-id/usb-STMicroelectronics_STM32_STLink_555555555555555555555555-if01",
        "programmer": {"type": "openocd_stlink", "serial": "555555555555555555555555"},
    },
    "r2040": {
        # A WeAct RP2040 board on a Raspberry Pi Debug Probe: port D on
        # the board's SWD header, port U crossed onto GP0/GP1 (UART0),
        # so the probe's own CDC port (interface -if01, a real USB
        # serial) is the console. CMSIS-DAP v2 = the usb_bulk backend.
        "board": "weact2040",
        "id": None,
        "console": "/dev/serial/by-id/usb-Raspberry_Pi_Debug_Probe__CMSIS-DAP__E666666666666666-if01",
        "programmer": {"type": "openocd_cmsisdap", "serial": "E666666666666666",
                       "backend": "usb_bulk"},
    },
    "r2350": {
        # A WeAct RP2350B core board on a second Raspberry Pi Debug Probe,
        # wired exactly as the RP2040 one above, built for the Arm pair.
        # Its "rv" view is THE SAME PIECE OF HARDWARE built for the RISC-V
        # pair: the board TYPE carries the preset and the preset carries
        # the architecture, so the view overrides "board" and nothing
        # else - same console, same probe.
        "board": "weact2350b",
        "id": None,
        "console": "/dev/serial/by-id/usb-Raspberry_Pi_Debug_Probe__CMSIS-DAP__E777777777777777-if01",
        "programmer": {"type": "openocd_cmsisdap", "serial": "E777777777777777",
                       "backend": "usb_bulk"},
        "views": {
            "rv": {"board": "weact2350b-rv"},
        },
    },
    "h562r": {
        # WeAct's STM32H5 64-pin core board (an STM32H562RGT6) on a WeAct
        # MiniDebug: a DAPLink CMSIS-DAP v2 probe, so the usb_bulk backend,
        # whose own CDC port is wired to the board's USART1 (PA9/PA10) and
        # is the console (at the speed the app's "// build: monitor_speed"
        # line names, 115200 on this family). The STM32H5's flash is known
        # only to the H5 build of OpenOCD, which the entry names.
        "board": "h562rg",
        "id": None,
        "console": "/dev/serial/by-id/usb-Arm_DAPLink_CMSIS-DAP_000000000000000000000000000000000000000000000000-if00",
        "programmer": {"type": "openocd_cmsisdap", "backend": "usb_bulk",
                       "serial": "000000000000000000000000000000000000000000000000",
                       "openocd": "/sw/openocd-h5-0967bbd-nocache/bin/openocd"},
    },
    "h523": {
        # WeAct's STM32H5 48-pin core board (an STM32H523CET6) on a
        # standalone ST-LINK V3: SWD through the H5 build of OpenOCD, which
        # the entry names; the console the V3's virtual COM port wired to
        # the board's USART1 (PA9/PA10).
        "board": "h523ce",
        "id": None,
        "console": "/dev/serial/by-id/usb-STMicroelectronics_STLINK-V3_444444444444444444444444-if02",
        "programmer": {"type": "openocd_stlink", "serial": "444444444444444444444444",
                       "openocd": "/sw/openocd-h5-0967bbd-nocache/bin/openocd"},
    },
    "g474": {
        # WeAct's STM32G4xx core board, Long (an STM32G474CEU6) on a WeAct
        # MiniDebug, a CMSIS-DAP v2 probe: SWD through the release OpenOCD;
        # the console the probe's virtual COM port wired to the board's
        # USART2 (PA2/PA3). The probe carries a real USB serial, so its CDC
        # port is addressed by-id.
        "board": "g474ce",
        "id": None,
        "console": "/dev/serial/by-id/usb-Arm_DAPLink_CMSIS-DAP_888888888888888888888888-if00",
        "programmer": {"type": "openocd_cmsisdap", "backend": "usb_bulk",
                       "serial": "888888888888888888888888"},
    },
    "w006": {
        # A CH32V006K8 board on a WCH-Link: the probe's serial pins wired
        # to the board's USART1 (PD5/PD6), so one USB cable carries the
        # debug transport and the console. The WCH-Link carries a real
        # USB serial, so its CDC port (interface -if01) is addressed
        # by-id, stable across sockets.
        "board": "v006k8",
        "id": None,
        "device_uid": None,
        "console": "/dev/serial/by-id/usb-wch.cn_WCH-Link_333333333333-if01",
        "programmer": {"type": "wch_link", "serial": "333333333333"},
    },
    "wx35": {
        # WCH's CH32X035 evaluation board, QFN20 edition (a CH32X035F8U6),
        # on a WCH-LinkE: PC18 = SWDIO and PC19 = SWCLK, the probe's
        # serial pins wired to the board's "Serial port 2" (USART2, PA2 TX
        # and PA3 RX), so one cable carries the debug port and the console.
        "board": "x035f8",
        "id": None,
        "device_uid": None,
        "console": "/dev/serial/by-id/usb-wch.cn_WCH-Link_444444444444-if01",
        "programmer": {"type": "wch_link", "serial": "444444444444"},
    },
}

# The console speed a suite is driven at when its app declares none
# ("// build: monitor_speed = ..." in the app's header).
DEFAULT_MONITOR_SPEED = 460800

# The tools, by absolute path: the self-built ones under /sw
# (docs/avrxt/README.md, docs/samc21/README.md), never a distribution's.
AVRDUDE = "/sw/avr/bin/avrdude"
OPENOCD = "/sw/openocd/bin/openocd"
# The toolchain's gdb, which loads an image through a Black Magic Probe.
ARM_GDB = "/sw/arm-none-eabi/bin/arm-none-eabi-gdb"
# WCH's OpenOCD fork for the WCH-Link (docs/ch32v00x/README.md): a
# different program from the one above, kept apart under /sw.
WCH_OPENOCD = "/sw/wch-openocd/bin/openocd"
# Raspberry Pi's OpenOCD fork (docs/rp2350/README.md): the only one that
# examines an RP2350's four cores - two Cortex-M33 and two Hazard3 - and
# flashes from either architecture, so it is the RP2350 boards' and
# nobody else's.
RPI_OPENOCD = "/sw/openocd-rpi-acff23f/bin/openocd"
