#!/usr/bin/env python3
"""The computer's half of the suites of ST's USB device blocks
(test/st/usb_v4_suite.hpp, test/st/otg_v1_suite.hpp).

A board running test_st_usb_v4 or test_st_otg_v1 has two cables to this
computer: its console and its USB connector. This program holds both. It types the letters asked
for on the console, prints what comes back, and carries out the orders the
suite gives there ("host> out 1 4096 17 0") on the USB, answering each with a
status and a number ("= 0 4096"); test/st/usb_host.hpp has the two forms.

    python3 test/st/usb_host.py /dev/cu.usbmodem1234        every letter
    python3 test/st/usb_host.py /dev/cu.usbmodem1234 abk    three of them

It needs Python 3 and the libusb-1.0 library, nothing else: no pyserial, no
pyusb. On macOS libusb is `brew install libusb`, and no driver stands in the
way: the device has a vendor's class. On Linux libusb is there, and the user
must be allowed to write the device's node (a udev rule for 1209:0001, or
root). What the computer cannot do is answered "cannot", and the suite skips
that check and says so:

    suspend    macOS gives a program no way to suspend a device's bus. On
               Linux it is the kernel's autosuspend, which takes the right to
               write the device's power/ files under /sys.

The device is known by the product string it answers with, so another board
with the same numbers may stay plugged in; of two boards that run a suite
none is chosen, and the letters fail.

The exit status is 0 when every letter passed. It is 1 when a verdict failed,
when the board fell silent, when its console lost lines, when a letter was
skipped for another reason than the two of DOCUMENTED below - "no host
answers" among them, since the host is this program - and when nothing at all
was judged, unless each letter asked for skipped for one of those two. It is 2
when something this program needs is missing.
"""

import argparse
import ctypes
import ctypes.util
import os
import re
import select
import sys
import termios
import threading
import time
import typing

VENDOR, PRODUCT = 0x1209, 0x0001
# The suites by the product string their device answers with, and the numbers of
# their two interrupt endpoints, IN and OUT (UsbFar's slow_in and slow_out).
SUITES = {b"usb_v4 suite": (4, 5), b"otg_v1 suite": (1, 2)}

# The suite's words for what this computer, or the board, has no way to do.
DOCUMENTED = ("this host does not suspend the bus when told to", "this desk has no load")

# UsbOrder's names and UsbAnswer::Status, usb_host.hpp's.
ORDERS = ("hello", "open", "out", "in", "echo", "read", "write", "refuse", "halt", "clear", "configure", "reset",
          "suspend")
OK, STALLED, FAILED, WRONG, CANNOT = range(5)


def pattern(seed, count, start=0):
    """UsbPattern::byte(seed, i) for `count` bytes from `start`."""
    out = bytearray()
    for i in range(start >> 2, (start + count + 3) >> 2):
        x = ((seed << 20) + i + 1) * 0x9E3779B9 & 0xFFFFFFFF
        x ^= x >> 15
        x = x * 0x85EBCA6B & 0xFFFFFFFF
        x ^= x >> 13
        out += x.to_bytes(4, "little")
    skip = start & 3
    return bytes(out[skip:skip + count])


def judge(got, want):
    """The answer to an order that expected `want`."""
    if got == want:
        return OK, len(want)
    for i, (a, b) in enumerate(zip(got, want)):
        if a != b:
            return WRONG, i
    return WRONG, min(len(got), len(want))


# ---- the USB, through libusb -----------------------------------------------------


class UsbError(Exception):
    def __init__(self, code, what):
        super().__init__(f"{what}: {code}")
        self.code = code


class Missing(Exception):
    """Something this program cannot do without."""


class DeviceDescriptor(ctypes.Structure):
    """struct libusb_device_descriptor, USB 2.0's own (9.6.1)."""

    _fields_ = [("bLength", ctypes.c_uint8), ("bDescriptorType", ctypes.c_uint8), ("bcdUSB", ctypes.c_uint16),
                ("bDeviceClass", ctypes.c_uint8), ("bDeviceSubClass", ctypes.c_uint8),
                ("bDeviceProtocol", ctypes.c_uint8), ("bMaxPacketSize0", ctypes.c_uint8),
                ("idVendor", ctypes.c_uint16), ("idProduct", ctypes.c_uint16), ("bcdDevice", ctypes.c_uint16),
                ("iManufacturer", ctypes.c_uint8), ("iProduct", ctypes.c_uint8), ("iSerialNumber", ctypes.c_uint8),
                ("bNumConfigurations", ctypes.c_uint8)]


class Libusb:
    """The few calls of libusb-1.0 the orders take."""

    IO, ACCESS, NO_DEVICE, NOT_FOUND, BUSY, TIMEOUT, PIPE, NOT_SUPPORTED = -1, -3, -4, -5, -6, -7, -9, -12
    TIMEOUT_MS = 4000

    def __init__(self):
        self.lib = self._load()
        lib = self.lib
        void, integer, byte, word = ctypes.c_void_p, ctypes.c_int, ctypes.c_uint8, ctypes.c_uint16
        for name, result, arguments in (
                ("libusb_init", integer, [void]),
                ("libusb_get_device_list", ctypes.c_ssize_t, [void, ctypes.POINTER(ctypes.POINTER(void))]),
                ("libusb_free_device_list", None, [ctypes.POINTER(void), integer]),
                ("libusb_get_device_descriptor", integer, [void, ctypes.POINTER(DeviceDescriptor)]),
                ("libusb_open", integer, [void, ctypes.POINTER(void)]),
                ("libusb_get_string_descriptor_ascii", integer, [void, byte, void, integer]),
                ("libusb_close", None, [void]),
                ("libusb_get_device", void, [void]),
                ("libusb_get_bus_number", byte, [void]),
                ("libusb_get_device_address", byte, [void]),
                ("libusb_get_configuration", integer, [void, ctypes.POINTER(integer)]),
                ("libusb_set_configuration", integer, [void, integer]),
                ("libusb_claim_interface", integer, [void, integer]),
                ("libusb_release_interface", integer, [void, integer]),
                ("libusb_clear_halt", integer, [void, byte]),
                ("libusb_reset_device", integer, [void]),
                ("libusb_control_transfer", integer, [void, byte, byte, word, word, void, word, ctypes.c_uint]),
                ("libusb_bulk_transfer", integer, [void, byte, void, integer, ctypes.POINTER(integer), ctypes.c_uint]),
                ("libusb_interrupt_transfer", integer,
                 [void, byte, void, integer, ctypes.POINTER(integer), ctypes.c_uint])):
            call = getattr(lib, name)
            call.restype, call.argtypes = result, arguments
        code = lib.libusb_init(None)
        if code != 0:
            raise Missing(f"libusb does not start: error {code}")
        self.handle = None
        self.slow = (0, 0)

    @staticmethod
    def _load():
        found = ctypes.util.find_library("usb-1.0")
        for path in ([found] if found else []) + ["/opt/homebrew/lib/libusb-1.0.dylib", "/usr/local/lib/libusb-1.0.dylib",
                                                 "libusb-1.0.so.0"]:
            try:
                return ctypes.CDLL(path)
            except OSError:
                pass
        raise Missing("the libusb-1.0 library is not here (macOS: brew install libusb; Linux: the package libusb-1.0-0)")

    def close(self):
        if self.handle:
            self.lib.libusb_release_interface(self.handle, 0)
            self.lib.libusb_close(self.handle)
        self.handle = None

    def try_open(self):
        """One look at the bus: a suite's device open, configured and ours,
        or an error's code. Two of them are an error no second look mends."""
        self.close()
        devices = ctypes.POINTER(ctypes.c_void_p)()
        count = self.lib.libusb_get_device_list(None, ctypes.byref(devices))
        if count < 0:
            return count
        suites, code = [], self.NO_DEVICE
        try:
            for i in range(count):
                handle, about = self._suite(devices[i])
                if handle:
                    suites.append(handle)
                    slow = about
                elif about:
                    code = about
        finally:
            self.lib.libusb_free_device_list(devices, 1)
        if len(suites) == 1:
            code = self._take(suites[0])
            if code == 0:
                self.handle, self.slow = suites[0], slow
                return 0
        for handle in suites:
            self.lib.libusb_close(handle)
        if len(suites) > 1:
            raise UsbError(len(suites), "boards running the suite are plugged in, leave one: found")
        return code

    def _suite(self, device):
        """The device opened when it is a suite's, with its interrupt endpoints,
        else no handle and the error that kept this program from knowing. The product string is
        asked OF THE DEVICE: the numbers are other boards' too, and a
        computer may still list a device that is gone, whose descriptor
        and configuration it answers from memory."""
        about = DeviceDescriptor()
        if self.lib.libusb_get_device_descriptor(device, ctypes.byref(about)) != 0 or \
                (about.idVendor, about.idProduct) != (VENDOR, PRODUCT):
            return None, 0
        handle = ctypes.c_void_p()
        code = self.lib.libusb_open(device, ctypes.byref(handle))
        if code != 0:
            return None, code
        text = ctypes.create_string_buffer(64)
        length = self.lib.libusb_get_string_descriptor_ascii(handle.value, about.iProduct, text, len(text))
        if length >= 0 and text.raw[:length] in SUITES:
            return handle.value, SUITES[text.raw[:length]]
        self.lib.libusb_close(handle.value)
        return None, 0

    def _take(self, handle):
        now = ctypes.c_int(0)
        code = self.lib.libusb_get_configuration(handle, ctypes.byref(now))
        if code == 0 and now.value == 0:
            code = self.lib.libusb_set_configuration(handle, 1)
        if code == 0:
            code = self.lib.libusb_claim_interface(handle, 0)
        return code

    def place(self):
        """The device's bus and address."""
        device = self.lib.libusb_get_device(self.handle)
        return self.lib.libusb_get_bus_number(device), self.lib.libusb_get_device_address(device)

    def _check(self, code, what):
        if code < 0:
            raise UsbError(code, what)
        return code

    def control(self, request_type, request, value, index, data_or_length):
        reads = bool(request_type & 0x80)
        data = ctypes.create_string_buffer(data_or_length if reads else bytes(data_or_length),
                                           max(1, data_or_length if reads else len(data_or_length)))
        length = data_or_length if reads else len(data_or_length)
        n = self._check(self.lib.libusb_control_transfer(self.handle, request_type, request, value, index, data, length,
                                                         self.TIMEOUT_MS), "control")
        return data.raw[:n] if reads else n

    def _run(self, endpoint, data, length, interrupt):
        done = ctypes.c_int(0)
        call = self.lib.libusb_interrupt_transfer if interrupt else self.lib.libusb_bulk_transfer
        code = call(self.handle, endpoint, data, length, ctypes.byref(done), self.TIMEOUT_MS)
        self._check(code, f"endpoint {endpoint:#04x}")
        return done.value

    def out(self, endpoint, data, interrupt=False):
        buffer = ctypes.create_string_buffer(bytes(data), max(1, len(data)))
        return self._run(endpoint, buffer, len(data), interrupt)

    def read(self, endpoint, length, interrupt=False):
        buffer = ctypes.create_string_buffer(max(1, length))
        got = self._run(endpoint | 0x80, buffer, length, interrupt)   # first: .raw is a copy of the bytes as they are
        return buffer.raw[:got]

    def clear(self, endpoint):
        self._check(self.lib.libusb_clear_halt(self.handle, endpoint), "clear_halt")

    def configure(self, value):
        self.lib.libusb_release_interface(self.handle, 0)
        if sys.platform == "darwin":
            # macOS answers for a configuration already set without a word to
            # the device; by way of none (-1, the request with 0) both are sent.
            self._check(self.lib.libusb_set_configuration(self.handle, -1), "set_configuration")
        self._check(self.lib.libusb_set_configuration(self.handle, value), "set_configuration")
        deadline = time.monotonic() + 2
        while (code := self.lib.libusb_claim_interface(self.handle, 0)) != 0:
            if time.monotonic() > deadline:
                raise UsbError(code, "claim_interface")
            time.sleep(0.02)

    def reset(self):
        code = self.lib.libusb_reset_device(self.handle)
        if code not in (0, self.NOT_FOUND, self.NO_DEVICE):   # these two: the device was enumerated anew
            raise UsbError(code, "reset_device")


class LinuxPower:
    """A device's suspend and resume, by the kernel's autosuspend."""

    def __init__(self, bus, address, root="/sys/bus/usb/devices"):
        self.power = None
        try:
            names = os.listdir(root)
        except OSError:
            return
        for name in names:
            here = os.path.join(root, name)
            try:
                if (self._read(here, "busnum"), self._read(here, "devnum")) == (str(bus), str(address)):
                    self.power = os.path.join(here, "power")
                    return
            except OSError:
                pass

    @staticmethod
    def _read(*path):
        with open(os.path.join(*path), encoding="ascii") as f:
            return f.read().strip()

    def _write(self, name, text):
        with open(os.path.join(self.power, name), "w", encoding="ascii") as f:
            f.write(text)

    def able(self):
        return self.power is not None and os.access(os.path.join(self.power, "control"), os.W_OK)

    def suspend(self):
        try:
            self._write("wakeup", "enabled")
        except OSError:
            pass   # a hub in the way may refuse it; the device's signalling is heard all the same
        self._write("autosuspend_delay_ms", "0")
        self._write("control", "auto")

    def resume(self):
        self._write("control", "on")


# ---- the orders ------------------------------------------------------------------


class Host:
    """The suite's orders carried out: each answers a status and a number."""

    OPEN_S = 18

    def __init__(self, usb, say=print):
        self.usb = usb
        self.say = say
        self.timer = None

    def order(self, name, a, b, c, d):
        try:
            self._awake(name)
            return getattr(self, "do_" + name)(a, b, c, d)
        except UsbError as e:
            if e.code == Libusb.PIPE:
                return STALLED, 0
            self.say(f"[host] {name} {a} {b} {c} {d}: {e}")
            return (CANNOT if e.code == Libusb.NOT_SUPPORTED else FAILED), 0

    def _awake(self, name):
        """After a suspend the device was let go: taken again first."""
        if self.timer is None or name in ("hello", "open"):
            return
        self.timer.join()
        self.timer = None
        self._open()

    def _open(self):
        deadline = time.monotonic() + self.OPEN_S
        while (code := self.usb.try_open()) != 0:
            if time.monotonic() > deadline:
                raise UsbError(code, "the device does not appear" if code == Libusb.NO_DEVICE else "it cannot be opened")
            time.sleep(0.05)

    def do_hello(self, a, b, c, d):
        return OK, 0

    def do_open(self, a, b, c, d):
        self.timer = None
        self._open()
        return OK, 0

    def do_out(self, a, b, c, d):
        slow = a == self.usb.slow[1]
        sent = self.usb.out(a, pattern(c, b), slow)
        if d:
            self.usb.out(a, b"", slow)
        return OK, sent

    def do_in(self, a, b, c, d):
        return judge(self.usb.read(a, b + d, a == self.usb.slow[0]), pattern(c, b))

    def do_echo(self, a, b, c, d):
        sizes = [min(d, b - at) for at in range(0, b, d)]
        whole = pattern(c, b)
        trouble = []

        def send():
            at = 0
            try:
                for size in sizes:
                    self.usb.out(a & 15, whole[at:at + size])
                    at += size
            except UsbError as e:
                trouble.append(e)

        sender = threading.Thread(target=send, daemon=True)
        sender.start()
        back = bytearray()
        started = time.monotonic()
        try:
            for size in sizes:
                back += self.usb.read(a >> 4, size)
        finally:
            sender.join()
        if trouble:
            raise trouble[0]
        spent = time.monotonic() - started
        self.say(f"[host] {b} bytes there and back in {spent * 1000:.0f} ms, {b / spent / 1000:.0f} kB/s each way")
        return judge(bytes(back), whole)

    def do_read(self, a, b, c, d):
        return judge(self.usb.control(0xC1, 1, c, 0, a), pattern(c, b))

    def do_write(self, a, b, c, d):
        return OK, self.usb.control(0x41, 2, c, 0, pattern(c, a))

    def do_refuse(self, a, b, c, d):
        self.usb.control(0xC1, 99, 0, 0, 8)
        return OK, 0

    def do_halt(self, a, b, c, d):
        self.usb.control(0x02, 3, 0, a, b"")
        return OK, 0

    def do_clear(self, a, b, c, d):
        self.usb.clear(a)
        return OK, 0

    def do_configure(self, a, b, c, d):
        self.usb.configure(a)
        return OK, 0

    def do_reset(self, a, b, c, d):
        self.usb.reset()
        self._open()
        return OK, 0

    def do_suspend(self, a, b, c, d):
        power = LinuxPower(*self.usb.place())
        if not power.able():
            return CANNOT, 0
        self.usb.close()   # an open device is kept awake
        power.suspend()

        def wake():
            # The device's own signalling comes within a second; with `a` the
            # host resumes it after that many milliseconds.
            time.sleep(a / 1000 if a else 1.0)
            power.resume()

        self.timer = threading.Thread(target=wake, daemon=True)
        self.timer.start()
        return OK, 0


# ---- the console -----------------------------------------------------------------


class Console:
    """The board's serial port, raw, 115200 baud."""

    def __init__(self, path):
        try:
            self.fd = os.open(path, os.O_RDWR | os.O_NOCTTY | os.O_NONBLOCK)
        except OSError as e:
            raise Missing(f"the console {path} does not open: {e.strerror}") from e
        attributes = termios.tcgetattr(self.fd)
        attributes[0] = attributes[1] = attributes[3] = 0
        attributes[2] = termios.CS8 | termios.CREAD | termios.CLOCAL
        attributes[4] = attributes[5] = termios.B115200
        attributes[6][termios.VMIN] = attributes[6][termios.VTIME] = 0
        termios.tcsetattr(self.fd, termios.TCSANOW, attributes)
        termios.tcflush(self.fd, termios.TCIOFLUSH)

    def read(self, seconds):
        if not select.select([self.fd], [], [], seconds)[0]:
            return b""
        try:
            return os.read(self.fd, 4096)
        except BlockingIOError:
            return b""

    def write(self, data):
        while data:
            select.select([], [self.fd], [])
            data = data[os.write(self.fd, data):]


ORDER = re.compile(r"^host> (\w+) (\d+) (\d+) (\d+) (\d+)$")
TALLY = re.compile(r"(\d+) pass, (\d+) fail(?:, (\d+) lost)?(?:, (\d+) skipped)?")


class Score(typing.NamedTuple):
    """A letter's tally; `documented` of the skipped are for a reason of
    DOCUMENTED."""

    passed: int
    failed: int
    skipped: int = 0
    lost: int = 0
    documented: int = 0


def troubles(scores, ended=True):
    """What keeps a run from being sound, in words; nothing when it is."""
    found = []
    if failed := sum(s.failed for s in scores):
        found.append(f"{failed} verdicts failed")
    if skipped := sum(s.skipped - s.documented for s in scores):
        found.append(f"{skipped} skipped that should have run")
    if lost := sum(s.lost for s in scores):
        found.append(f"{lost} lines of the console lost")
    if not ended:
        found.append("a letter did not end")
    elif not any(s.passed + s.failed for s in scores) and not (scores and all(s.documented for s in scores)):
        found.append("nothing was judged")
    return found


class Run:
    """A letter typed, its lines printed, its orders served, its tally read."""

    def __init__(self, console, host, show=print, silence=30):
        self.console, self.host, self.show, self.silence = console, host, show, silence
        self.rest = b""

    def lines(self):
        """The console's whole lines; None when it stayed silent."""
        while b"\n" not in self.rest:
            got = self.console.read(self.silence)
            if not got:
                return None
            self.rest += got
        line, self.rest = self.rest.split(b"\n", 1)
        return line.decode("ascii", "replace").rstrip("\r")

    def letter(self, key):
        """Its Score, or None when it did not end."""
        documented = 0
        self.console.write(key.encode("ascii"))
        end = "ALL:" if key == "z" else "->"
        while (line := self.lines()) is not None:
            order = ORDER.match(line.lstrip("> ") if line.startswith("> ") else line)
            if order and order[1] in ORDERS:
                status, value = self.host.order(order[1], *(int(n) for n in order.groups()[1:]))
                self.console.write(f"= {status} {value}\n".encode("ascii"))
                continue
            self.show(line)
            if "unknown letter" in line:
                return None
            if line.strip().startswith("SKIP") and line.strip().endswith(DOCUMENTED):
                documented += 1
            tally = TALLY.search(line)
            if tally and line.strip().startswith(end):
                return Score(int(tally[1]), int(tally[2]), int(tally[4] or 0), int(tally[3] or 0), documented)
        self.show(f"[host] the board has said nothing for {self.silence} s")
        return None


def main():
    parser = argparse.ArgumentParser(description="The computer's half of test_st_usb_v4 and test_st_otg_v1.")
    parser.add_argument("console", help="the board's serial port: /dev/cu.usbmodem..., /dev/ttyACM...")
    parser.add_argument("letters", nargs="?", default="z", help="the letters to run; z, the default, is all of them")
    options = parser.parse_args()
    try:
        usb = Libusb()
        console = Console(options.console)
    except Missing as e:
        print(f"usb_host: {e}", file=sys.stderr)
        return 2
    if not sys.platform.startswith("linux"):
        print("[host] this computer cannot suspend a device's bus: letter r will skip")
    run = Run(console, Host(usb))
    scores = []
    ended = True
    try:
        for key in options.letters:
            score = run.letter(key)
            if score is None:
                ended = False
                break
            scores.append(score)
    finally:
        usb.close()
    print(f"[host] {sum(s.passed for s in scores)} pass, {sum(s.failed for s in scores)} fail, "
          f"{sum(s.skipped for s in scores)} skipped")
    found = troubles(scores, ended)
    if found:
        print("[host] NOT SOUND: " + "; ".join(found))
    return 1 if found else 0


if __name__ == "__main__":
    sys.exit(main())
