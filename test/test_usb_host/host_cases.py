#!/usr/bin/env python3
"""Host cases of test/st/usb_host.py, the computer's half of the USB suites, with no board and no USB: a pseudo-terminal stands for the console and a class
for libusb. What it cannot show is libusb's own behaviour with a real device.
"""

import contextlib
import ctypes
import importlib.util
import io
import os
import pathlib
import pty
import sys
import tempfile
import threading
import tty
import types

HERE = pathlib.Path(__file__).resolve().parent
SCRIPT = HERE.parent / "st" / "usb_host.py"
sys.dont_write_bytecode = True
spec = importlib.util.spec_from_file_location("usb_host", SCRIPT)
h = importlib.util.module_from_spec(spec)
spec.loader.exec_module(h)

failures = 0


def check(what, got, want):
    global failures
    if got != want:
        failures += 1
        print(f"FAIL  {what}: {got!r}, not {want!r}")


class FakeUsb:
    """A device that keeps what it is sent and gives back what it is told."""

    def __init__(self):
        self.slow = h.SUITES[b"usb_v4 suite"]
        self.log = []
        self.give = {}
        self.stalls = set()
        self.absent = 0
        self.fifo = bytearray()
        self.more = threading.Condition()

    def close(self):
        self.log.append(("close",))

    def try_open(self):
        self.absent -= 1
        return h.Libusb.NO_DEVICE if self.absent >= 0 else 0

    def place(self):
        return 9, 9

    def out(self, endpoint, data, interrupt=False):
        if endpoint in self.stalls:
            raise h.UsbError(h.Libusb.PIPE, "out")
        self.log.append(("out", endpoint, bytes(data), interrupt))
        with self.more:
            self.fifo += data
            self.more.notify()
        return len(data)

    def read(self, endpoint, length, interrupt=False):
        if endpoint in self.give:
            return self.give[endpoint][:length]
        with self.more:
            self.more.wait_for(lambda: len(self.fifo) >= length, 5)
            got = bytes(self.fifo[:length])
            del self.fifo[:length]
        return got

    def control(self, request_type, request, value, index, data):
        self.log.append(("control", request_type, request, value, index, data))
        if request == 99:
            raise h.UsbError(h.Libusb.PIPE, "control")
        return h.pattern(value, min(value, data)) if request_type & 0x80 else len(data)

    def clear(self, endpoint):
        self.log.append(("clear", endpoint))

    def configure(self, value):
        self.log.append(("configure", value))

    def reset(self):
        raise h.UsbError(h.Libusb.NOT_SUPPORTED, "reset")


# ---- the two sides name the same things --------------------------------------------

header = (HERE.parent / "st" / "usb_host.hpp").read_text(encoding="ascii")
names = header.split("usb_order_names{", 1)[1].split("}", 1)[0]
check("the orders' names", tuple(n.strip().strip('"') for n in names.split(",")), h.ORDERS)
for name in h.ORDERS:
    check(f"an order {name}", hasattr(h.Host, "do_" + name), True)
status = header.split("enum class Status : uint8_t {", 1)[1].split("}", 1)[0]
listed = [line.split(",")[0].strip() for line in status.splitlines() if line.strip()]
check("the statuses", [listed.index(n) for n in ("ok", "stalled", "failed", "wrong", "cannot")],
      [h.OK, h.STALLED, h.FAILED, h.WRONG, h.CANNOT])
# The bytes: main.cpp of test_st_usb_v4 holds UsbPattern to the same figures.
check("the pattern", h.pattern(17, 9).hex(), "e0fec229738d560bfe")
check("the pattern, from the middle of a word", h.pattern(4095, 5, 1022).hex(), "9465745253")
check("the pattern in parts", h.pattern(3, 5) + h.pattern(3, 95, 5), h.pattern(3, 100))

for product, slow in h.SUITES.items():
    version = product.decode().split()[0]
    suite = (HERE.parent / "st" / f"{version}_suite.hpp").read_text(encoding="ascii")
    check(f"the product string of {version}", f'product = usb_string_descriptor("{product.decode()}")' in suite, True)
    check(f"the interrupt endpoints of {version}", f"UsbFar<Usb, P, {slow[0]}, {slow[1]}>" in suite, True)
    for reason in h.DOCUMENTED:
        check(f"the words of {version}: {reason}", f'skip("{reason}")' in suite, True)

# ---- the device found among others ----------------------------------------------------


class Bus:
    """libusb with devices made of tuples: vendor, product, what opening one
    answers, and its product string, None for a device no longer there."""

    def __init__(self, *devices):
        self.devices = devices
        self.open = []
        self.freed = 0
        self.taken = []
        quiet = {name: (lambda *a: 0) for name in (
            "libusb_init", "libusb_get_device", "libusb_get_bus_number", "libusb_get_device_address",
            "libusb_set_configuration", "libusb_release_interface", "libusb_clear_halt", "libusb_reset_device",
            "libusb_control_transfer", "libusb_bulk_transfer", "libusb_interrupt_transfer")}

        def get_list(_, out):
            self.array = (ctypes.c_void_p * (len(devices) + 1))(*range(1, len(devices) + 1))
            out._obj.contents = ctypes.c_void_p.from_buffer(self.array)
            return len(devices)

        def free_list(_, unref):
            self.freed += unref

        def describe(device, out):
            out._obj.idVendor, out._obj.idProduct, out._obj.iProduct = *devices[device - 1][:2], 2
            return 0

        def open_one(device, out):
            code = devices[device - 1][2]
            if code == 0:
                out._obj.value = 100 + device
                self.open.append(100 + device)
            return code

        def text(handle, index, buffer, room):
            words = devices[handle - 101][3]
            if words is None or index != 2:
                return h.Libusb.NO_DEVICE
            ctypes.memmove(buffer, words, len(words))
            return len(words)

        def configuration(handle, out):
            out._obj.value = 1   # from memory, even of a device that is gone
            return 0

        def claim(handle, _):
            self.taken.append(handle)
            return 0

        self.lib = types.SimpleNamespace(
            **quiet, libusb_get_device_list=get_list, libusb_free_device_list=free_list,
            libusb_get_device_descriptor=describe, libusb_open=open_one, libusb_close=lambda handle: self.open.remove(handle),
            libusb_get_string_descriptor_ascii=text, libusb_get_configuration=configuration,
            libusb_claim_interface=claim)


def look(*devices):
    """(what try_open() answers, the handles it claimed, those it left open, and
    the interrupt endpoints it took them to have)"""
    bus = Bus(*devices)
    real, h.Libusb._load = h.Libusb._load, staticmethod(lambda: bus.lib)
    try:
        usb = h.Libusb()
        answer = usb.try_open()
    except h.UsbError as e:
        answer = str(e)
    finally:
        h.Libusb._load = real
    check("the list given back", bus.freed, 1)
    return answer, bus.taken, bus.open, usb.slow


OURS = (0x1209, 1, 0, b"usb_v4 suite")
OTG = (0x1209, 1, 0, b"otg_v1 suite")
GONE = (0x1209, 1, 0, None)
OTHER = (0x1209, 1, 0, b"brio console")
MOUSE = (0x046D, 0xC077, 0, b"a mouse")
check("nothing plugged in", look(), (h.Libusb.NO_DEVICE, [], [], (0, 0)))
check("the suite's device, last of four", look(MOUSE, OTHER, GONE, OURS), (0, [104], [104], (4, 5)))
check("the other suite's", look(MOUSE, OTG), (0, [102], [102], (1, 2)))
check("the one of the letter before, still listed", look(GONE), (h.Libusb.NO_DEVICE, [], [], (0, 0)))
check("another board with the same numbers", look(OTHER), (h.Libusb.NO_DEVICE, [], [], (0, 0)))
check("one that may not be opened", look((0x1209, 1, h.Libusb.ACCESS, OURS[3])), (h.Libusb.ACCESS, [], [], (0, 0)))
answer, taken, left, _ = look(OURS, MOUSE, OTG)
check("two suites: neither is taken, and it says so", ("leave one: found: 2" in answer, taken, left), (True, [], []))

# ---- a transfer and a configuration, as libusb is asked for them ---------------------

bus = Bus(OURS)
asked = []


def fill(handle, endpoint, buffer, length, done, timeout):
    ctypes.memmove(buffer, b"late", 4)   # the bytes come with the call, not before it
    done._obj.value = 4
    return 0


bus.lib.libusb_bulk_transfer = bus.lib.libusb_interrupt_transfer = fill
bus.lib.libusb_set_configuration = lambda handle, value: asked.append(value) or 0
real, h.Libusb._load = h.Libusb._load, staticmethod(lambda: bus.lib)
libusb = h.Libusb()
h.Libusb._load = real
libusb.try_open()
check("a read gives the bytes that came, and no more", libusb.read(2, 16), b"late")
check("the same on an interrupt endpoint", libusb.read(4, 16, True), b"late")
platform = sys.platform
for name, want in (("linux", [1]), ("darwin", [-1, 1])):
    asked.clear()
    sys.platform = name
    libusb.configure(1)
    check(f"a configuration set again on {name}", asked, want)
sys.platform = platform

# ---- the orders ---------------------------------------------------------------------

said = []
usb = FakeUsb()
host = h.Host(usb, said.append)
check("hello", host.order("hello", 0, 0, 0, 0), (h.OK, 0))
usb.absent = 3
check("open, the device late", host.order("open", 0, 0, 0, 0), (h.OK, 0))
late = usb.try_open


def two():
    usb.looks += 1
    raise h.UsbError(2, "leave one: found")


usb.looks, usb.try_open = 0, two
check("open, with two suites", (host.order("open", 0, 0, 0, 0), usb.looks), ((h.FAILED, 0), 1))
usb.try_open = late
check("out", host.order("out", 1, 130, 5, 1), (h.OK, 130))
check("out: the bytes, and the empty packet that closes", usb.log[-2:],
      [("out", 1, h.pattern(5, 130), False), ("out", 1, b"", False)])
host.order("out", 5, 3, 5, 0)
check("endpoint 5 is an interrupt one", usb.log[-1][3], True)
usb.slow = h.SUITES[b"otg_v1 suite"]
host.order("out", 5, 3, 5, 0)
check("and in the other suite it is not", usb.log[-1][3], False)
host.order("out", 2, 3, 5, 0)
check("but endpoint 2 is", usb.log[-1][3], True)
usb.slow = h.SUITES[b"usb_v4 suite"]
usb.give[2] = h.pattern(6, 100)
check("in", host.order("in", 2, 100, 6, 28), (h.OK, 100))
check("in, fewer bytes than wanted", host.order("in", 2, 120, 6, 0), (h.WRONG, 100))
usb.give[2] = h.pattern(6, 50) + b"\0" + h.pattern(6, 49, 51)
check("in, a byte wrong", host.order("in", 2, 100, 6, 0), (h.WRONG, 50))
usb.stalls.add(3)
check("out, stalled", host.order("out", 3, 64, 1, 0), (h.STALLED, 0))
usb.stalls.clear()
usb.fifo.clear()
check("echo", host.order("echo", 0x33, 1000, 9, 61), (h.OK, 1000))
check("read", host.order("read", 255, 64, 64, 0), (h.OK, 64))
check("write", host.order("write", 7, 0, 47, 0), (h.OK, 7))
check("write: what went", usb.log[-1], ("control", 0x41, 2, 47, 0, h.pattern(47, 7)))
check("refuse", host.order("refuse", 0, 0, 0, 0), (h.STALLED, 0))
host.order("halt", 0x82, 0, 0, 0)
check("halt", usb.log[-1], ("control", 0x02, 3, 0, 0x82, b""))
host.order("clear", 0x82, 0, 0, 0)
check("clear", usb.log[-1], ("clear", 0x82))
check("reset, where there is none", host.order("reset", 0, 0, 0, 0), (h.CANNOT, 0))
if not sys.platform.startswith("linux"):
    check("suspend, where there is none", host.order("suspend", 40, 0, 0, 0), (h.CANNOT, 0))

# ---- a suspend, by files that stand for the kernel's ---------------------------------

with tempfile.TemporaryDirectory() as root:
    power = pathlib.Path(root, "1-2", "power")
    power.mkdir(parents=True)
    pathlib.Path(root, "1-2", "busnum").write_text("9\n", encoding="ascii")
    pathlib.Path(root, "1-2", "devnum").write_text("9\n", encoding="ascii")
    pathlib.Path(root, "usb1").mkdir()
    (power / "control").write_text("on", encoding="ascii")
    check("another device has no files", h.LinuxPower(9, 8, root).able(), False)
    Real = h.LinuxPower
    h.LinuxPower = lambda bus, address: Real(bus, address, root)
    check("suspend", host.order("suspend", 200, 0, 0, 0), (h.OK, 0))
    check("the kernel lets it sleep", (power / "control").read_text(encoding="ascii"), "auto")
    usb.absent = 1
    check("the next order takes the device again", host.order("out", 1, 8, 1, 0), (h.OK, 8))
    check("and it was kept awake first", (power / "control").read_text(encoding="ascii"), "on")
    h.LinuxPower = Real

# ---- a letter over the console ---------------------------------------------------------

board, line = pty.openpty()
tty.setraw(line)
console = h.Console(os.ttyname(line))
shown = []
answers = []


def far_end():
    """The board: a key, two orders, a tally cut in pieces."""
    key = os.read(board, 1)
    os.write(board, b"> " + key + b"\r\n-- [k] bulk OUT\r\nhost> hello 0 0 0 0\r\n")
    answers.append(os.read(board, 64))
    os.write(board, b"  PASS  one\r\nhost> out 1 64 2 0\r\n")
    answers.append(os.read(board, 64))
    os.write(board, b"  -> 2 pa")
    os.write(board, b"ss, 1 fail, 3 skipped\r\n\r\n> ")


end = threading.Thread(target=far_end, daemon=True)
end.start()
run = h.Run(console, host, shown.append, silence=2)
check("a letter's score", run.letter("k"), h.Score(2, 1, 3))
end.join(2)
check("the answers on the line", answers, [b"= 0 0\n", b"= 0 64\n"])
check("the verdicts shown, the orders not", [s for s in shown if "PASS" in s or "host>" in s], ["  PASS  one"])
run.silence = 0.1
check("a board that says nothing", run.letter("a"), None)

# ---- the exit status ---------------------------------------------------------------------


class Pipe:
    """The console of a board that answers each key with its text."""

    def __init__(self, said):
        self.said, self.waiting = said, b""

    def write(self, data):
        self.waiting += self.said.get(data.decode(), "").encode()

    def read(self, _):
        got, self.waiting = self.waiting[:7], self.waiting[7:]
        return got


def status(letters, **said):
    """main()'s, over a board that says that."""
    keep = h.Libusb, h.Console, sys.argv
    h.Libusb, h.Console, sys.argv = FakeUsb, lambda _: Pipe(said), ["usb_host", "a port", letters]
    try:
        with contextlib.redirect_stdout(io.StringIO()):
            return h.main()
    finally:
        h.Libusb, h.Console, sys.argv = keep


NO_HOST = "  SKIP  no host answers: run test/st/usb_host.py on the computer the USB goes to\r\n"
NO_SUSPEND = "  SKIP  this host does not suspend the bus when told to\r\n"
NO_RESET = "  SKIP  this host does not reset the bus\r\n"
SOUND = "  -> 3 pass, 0 fail\r\n"
SKIPS = "  -> 0 pass, 0 fail, 1 skipped\r\n"
check("every letter passed", status("ab", a=SOUND, b=SOUND), 0)
check("a verdict failed", status("ab", a=SOUND, b="  -> 3 pass, 1 fail\r\n"), 1)
check("letter r alone, documented", status("r", r=NO_SUSPEND + SKIPS), 0)
check("letter r beside others", status("ar", a=SOUND, r=NO_SUSPEND + SKIPS), 0)
check("a letter no host answered", status("ai", a=SOUND, i=NO_HOST + SKIPS), 1)
check("the same with r", status("ri", r=NO_SUSPEND + SKIPS, i=NO_HOST + SKIPS), 1)
check("a skip nobody documents", status("q", q=NO_RESET + "  -> 1 pass, 0 fail, 1 skipped\r\n"), 1)
check("lines lost", status("a", a="  -> 3 pass, 0 fail, 3 lost\r\n"), 1)
check("nothing judged", status("a", a="  -> 0 pass, 0 fail\r\n"), 1)
check("no letter asked for", status(""), 1)
check("a board that falls silent", status("ab", a=SOUND), 1)
check("all of them, r skipped", status("z", z=SOUND + NO_SUSPEND + SKIPS + "ALL: 40 pass, 0 fail, 1 skipped\r\n"), 0)
check("all of them, one unanswered",
      status("z", z=SOUND + NO_SUSPEND + SKIPS + NO_HOST + SKIPS + "ALL: 40 pass, 0 fail, 2 skipped\r\n"), 1)

print("ok" if failures == 0 else f"{failures} failures")
sys.exit(1 if failures else 0)
