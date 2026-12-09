#!/usr/bin/env python3
"""brio stress - the host end of test_samc_uart and of the STM32G0 serial suites.

The suite's own console is the wire under test, so every streaming letter
needs a peer that can pump a known pattern, verify what comes back, and
change baud rate and frame format on demand. That peer is this script; the
board asks for it one line at a time.

THE PROTOCOL, printed by the board and parsed here:

    HOST <op> <mode> <baud> <format> <window_ms> <count> [<gap_us>]

      op       echo | sink | source | burst | poke | sink_bursts
      mode     0 irqTX+irqRX, 1 dmaTX+irqRX, 3 dmaTX+dmaRX - the board's
               transport shape, carried into the leg's result and not acted
               on (test_samc_uart announces 0 and 1, test_stm32_serial 0,
               test_stm32_dma 3)
      baud     the rate the board is about to switch to
      format   e.g. 8N1, 8E1, 7O2 - bits, parity, stop bits
      window   how long the board's window lasts, in milliseconds
      count    bytes the board will emit (source); bytes a burst
               (sink_bursts)
      gap_us   the idle between two bursts in microseconds (sink_bursts
               only; a millisecond when absent)

On seeing that line this script waits out the board's own settle, moves
its port to the announced rate and frame, runs the op for LESS than the
window - the wire must be quiet before the board speaks again, or its
report is read as payload - then goes back to 115200 8N1 and keeps reading
the console.

`sink_bursts` is the shape of the DMA study's lost message
(test_stm32_serial's letter x): the same stream as `sink`, cut into
bursts of `count` bytes with `gap_us` of idle between them - each burst
scheduled at its own instant (its wire time at the announced frame plus
the gap, from the pump's start), so a late write does not stretch every
later one. The board verifies the stream run on across bursts, a lost
burst a jump.

`poke` is the STM32G0 suite's addition and the one op whose TIMING is the
point: the script waits out HALF the window, sends `count` bytes at the
announced rate, and then waits out the rest. It is what a board that is
ASLEEP needs - the bytes have to arrive while it is in Stop, not before
it gets there and not after it has given up.

THE LEGS STOP AT THE BRIDGE'S CEILING. A USB-serial bridge carries only
what it carries: a Nucleo's ST-LINK virtual COM port is byte-exact
to 921600 in both directions, corrupt at 2 Mbaud, and at 3 Mbaud seven
bytes of twelve thousand arrive. Pumping AT such a rate costs more than
the wasted bytes - the operating system goes on delivering the queue
after the board has gone home to 115200, where the console's ring reads
it as MENU LETTERS and the letter's closing tally is lost with it. So a
HOST line announcing a rate above VCP_CEILING is run PASSIVELY by
default (the port follows the announced rate and drains, but nothing is
pumped) and is run in full only with --beyond-vcp. The firmware's own
default ladders stop there too; test_stm32_dma keeps the rungs above it
in a separate letter, `w`, outside `z`.

THE PATTERN is a 32-bit xorshift, low byte per step, seeded 0x12345678:
the same three shifts the firmware runs, so either end can verify the
other without a return path. A narrow frame (5, 6 or 7 bits) carries only
the low bits, and the comparison masks accordingly.

WHAT A HOST CANNOT MEASURE. A USB-serial bridge on a general-purpose
operating system is not a real-time instrument: the CH340 buffers, the
kernel schedules, and neither this script's timing nor its throughput
figures mean anything about the board. What it IS good for is CONTENT -
which byte, in which order, with which frame - and every number it prints
is a count of bytes, never a rate.

WHAT IS JUDGED WHERE. A letter fails when its tally is missing or counts a
fail, or when a leg the host judges fails, or when the board reports a
source leg the host never ran (its HOST line lost or unreadable). The
board judges what it received: the sink, sink_bursts, echo, burst and
poke legs' bytes are counted and compared on the board, and its tally
says so. The host judges what only it receives:

  - a SOURCE leg's stream: every byte against the board's xorshift; the
    count against what the board says it sent (its report line after the
    leg - "source at <baud>: N bytes", "<baud> baud to the host: N of M
    bytes sent", "sent=N"); and what was sent against what the leg was
    MEANT to send - the announced count when its wire time fits the
    window, the window's worth less 1 per cent when it does not - so a
    transmitter that stops early and says so fails;
  - an ECHO or BURST leg at 115200 and below, where the letters claim the
    echo exact: every byte back against the byte sent, in order, and an
    echo that brings nothing back. Its count is not judged (the host's
    window may cut the tail).

A source leg above --judge-to (921600 by default, the rung the suites'
default ladders hold as the bridges' ceiling; above it the Debug Probe's
bridge has lost bytes at 2 and 3 Mbaud), an echo above 115200 (above the
transport's lossless rate a letter asks the board to count its losses,
not to have none) and a leg declined above the bridge's ceiling are
printed and not judged. The host reads the port from the moment it moves
it to the leg's rate, through the board's settle, so the instrument never
leaves the board's stream queued unread.

USE

    brio flash sc21.1 test_samc_uart
    brio stress --board <board> --letters efhijklmnp

    brio stress --board <board> --letters h --repeat 5
    brio stress --port /dev/ttyUSB0 --letters k

ON THE STM32G0 (test_stm32_serial), whose console is the
ST-LINK's own virtual COM port and is therefore addressed by-id:

    brio flash <board> test_stm32_serial
    brio stress --letters ywv --board <board>
    brio stress --letters x --board <board>     # ten minutes: back to back, then bursts

and test_stm32_dma's letter u, whose ladder stops at that bridge's own
ceiling - with letter w, and only with --beyond-vcp, for the rungs above:

    brio flash <board> test_stm32_dma
    brio stress --letters u --port <the Nucleo's console>
    brio stress --letters w --beyond-vcp --port <the same>
"""
import argparse
import re
import sys
import time

try:
    import serial
except ImportError:
    sys.exit("brio stress: pyserial is missing (pip install pyserial)")

CONSOLE_BAUD = 115200
LFSR_SEED = 0x12345678
# The highest rate any bridge on this desk is MEASURED to carry byte-exact
# (the ST-LINK VCP; the CH340s reach 3 Mbaud and say so with
# --beyond-vcp). Above it a leg is passive unless asked for.
VCP_CEILING = 921600
# The highest rate at which a source leg's stream is JUDGED by default: the
# rung the suites' default ladders hold as the bridges' ceiling
# (test_stm32_dma's letter u, the RP serial suites' sink verdicts); above
# it the Debug Probe's bridge has lost bytes at 2 and 3 Mbaud, so a leg
# there measures the bridge and is printed, not judged. --judge-to moves it.
JUDGE_CEILING = 921600
# A source leg's tail: the host reads past the window while the board's
# stream still arrives, until SOURCE_QUIET_S of silence, never more than
# SOURCE_TAIL_S past the window. Every suite announcing source legs is
# silent at least 150 ms after its last byte before it speaks at the
# console's rate (the SAM's back_to_console(); the others wait half a
# second or more), so the quiet ends the read first.
SOURCE_QUIET_S = 0.08
# The highest rate at which an echo or burst leg's bytes back are judged:
# the letters claim an exact echo at 115200 and below (test_samc_uart's e,
# f, l and p; docs/samc21/sercom.md excuses the host's view only above
# 115200, where the bridge, not the board, decides what comes back).
EXACT_ECHO_BAUD = 115200
SOURCE_TAIL_S = 0.5
# The board's own count of a source leg, on its report line after the leg:
# test_stm32_dma and bench_ch32 ("source at B: N bytes" / "N sent"), the
# RP serial suites ("B baud to the host: N of M bytes sent"),
# test_samc_uart ("source ...: received=R sent=N").
BOARD_SENT_RES = (re.compile(r"source at \d+: (\d+) (?:bytes|sent)"),
                  re.compile(r"\d+ baud to the host: (\d+) of \d+ bytes sent"),
                  re.compile(r"source .*\bsent=(\d+)"))

BITS = {"5": serial.FIVEBITS, "6": serial.SIXBITS,
        "7": serial.SEVENBITS, "8": serial.EIGHTBITS,
        "9": serial.EIGHTBITS}          # pyserial has no 9-bit frame
PARITY = {"N": serial.PARITY_NONE, "E": serial.PARITY_EVEN,
          "O": serial.PARITY_ODD}
STOP = {"1": serial.STOPBITS_ONE, "2": serial.STOPBITS_TWO}
MASK = {"5": 0x1F, "6": 0x3F, "7": 0x7F, "8": 0xFF, "9": 0xFF}


def lfsr_stream(n, mask=0xFF, seed=LFSR_SEED):
    """The firmware's own xorshift, n bytes of it."""
    out = bytearray(n)
    s = seed
    for i in range(n):
        s ^= (s << 13) & 0xFFFFFFFF
        s ^= s >> 17
        s ^= (s << 5) & 0xFFFFFFFF
        out[i] = (s & 0xFF) & mask
    return bytes(out)


def default_ceiling(port):
    """The rate this BRIDGE is measured to carry byte-exact, or None.

    It is a property of the wire and not of the board, so it is decided
    by which port was opened: a Nucleo's console is the ST-LINK's own
    virtual COM port, measured corrupt above 921600 (docs/stm32g0/
    dma.md), while the CH340s on the AVR and SAM boards carry 3 Mbaud
    (docs/samc21/sercom.md) and get no ceiling at all. `--ceiling` and
    `--beyond-vcp` override this either way.
    """
    return VCP_CEILING if "stlink" in port.lower() else None


class Board:
    def __init__(self, port, verbose=True, ceiling=None):
        self.ser = serial.Serial(port, CONSOLE_BAUD, timeout=0.05)
        self.verbose = verbose
        # None = pump at whatever the board announces; a number = run any
        # leg above it PASSIVELY (follow the rate, drain, pump nothing).
        self.ceiling = ceiling
        self.buf = b""
        self.legs = []
        self.last_window_s = 0.0

    # ---- console ----------------------------------------------------------
    def read_line(self, timeout=6.0):
        end = time.time() + timeout
        while time.time() < end:
            if b"\n" in self.buf:
                line, self.buf = self.buf.split(b"\n", 1)
                text = line.decode("ascii", "replace").rstrip("\r")
                if self.verbose:
                    print("  |", text)
                return text
            n = self.ser.in_waiting
            self.buf += self.ser.read(n if n else 1)
        return None

    def send(self, text):
        self.ser.write(text.encode())
        self.ser.flush()

    def reconfigure(self, baud, fmt="8N1"):
        self.ser.flush()
        self.ser.baudrate = baud
        self.ser.bytesize = BITS[fmt[0]]
        self.ser.parity = PARITY[fmt[1]]
        self.ser.stopbits = STOP[fmt[2]]

    # ---- the ops ----------------------------------------------------------
    def run_op(self, op, mode, baud, fmt, window_ms, count, t_host=None, gap_us=1000):
        self.buf = b""
        self.ser.reset_input_buffer()
        self.reconfigure(baud, fmt)
        # THE BOARD'S OWN SETTLE IS READ THROUGH, NEVER SLEPT: a source leg
        # starts on the board about 100 ms after its HOST line
        # (test_stm32_dma: the drain, 50 ms, the rate moved, 50 ms), and a
        # host that sleeps 140 ms unread leaves 40 ms of the stream queued
        # in the bridge and the driver - 3.7 KB at 921600 - before its
        # first read. What arrives here is the leg's own first bytes.
        got = bytearray()
        settle_end = time.time() + 0.14
        while time.time() < settle_end:
            n = self.ser.in_waiting
            if n:
                got += self.ser.read(n)
            else:
                time.sleep(0.002)
        mask = MASK[fmt[0]]
        # Leave half a second of the window unused, so the wire is silent
        # before the board prints its report.
        pump_s = max(0.15, window_ms / 1000.0 - 0.5)

        # THE WINDOW IS A DEADLINE AND NOT A SUGGESTION. Everything below
        # runs at the leg's own baud rate and frame; the moment the
        # board's window ends it goes back to 115200 8N1 and starts
        # printing, and a host still reading at 3 Mbaud 7E1 turns that
        # report into payload - the tally with it. The board's own
        # window started when it printed the HOST line, so that is what
        # this clock is set by, and every phase below stops at it.
        #
        # (test_stm32_serial repairs this from the FIRMWARE side, by
        # waiting out the window plus nine hundred milliseconds before it
        # speaks. test_stm32_dma does not, and its letter u lost its
        # closing tally to exactly this. Fixing it here fixes it for both
        # and for anything written next.)
        if t_host is None:
            t_host = time.time()
        deadline = t_host + window_ms / 1000.0

        sent = 0
        payload = b""
        # ABOVE THE BRIDGE'S CEILING, PUMP NOTHING. Feeding a wire that
        # cannot take the bytes does not just waste them: the operating
        # system delivers the queue AFTER the board is home at 115200,
        # where the console's ring reads it as menu letters and the
        # letter's closing tally goes with it. The port still follows the
        # announced rate and still drains, so a leg the BOARD sources is
        # observed; only the host's own pump is withheld.
        declined = self.ceiling is not None and baud > self.ceiling
        if declined:
            if self.verbose:
                print("  ! %d baud is above this bridge's measured ceiling "
                      "(%d): pumping nothing (--beyond-vcp to force)"
                      % (baud, self.ceiling))
            while time.time() < deadline:
                n = self.ser.in_waiting
                if n:
                    got += self.ser.read(n)
                else:
                    time.sleep(0.005)
        elif op == "poke":
            # THE TIMING IS THE OP: the board is asleep in the middle of
            # its own window, so the bytes go out at half of it and the
            # rest of the window is spent waiting, quietly.
            time.sleep(min(pump_s / 2.0, max(0.0, deadline - time.time())))
            payload = lfsr_stream(max(count, 1), mask)
            self.ser.write(payload)
            self.ser.flush()
            sent = len(payload)
            t0 = time.time()
            while time.time() - t0 < pump_s / 2.0 and time.time() < deadline:
                n = self.ser.in_waiting
                if n:
                    got += self.ser.read(n)
                else:
                    time.sleep(0.005)
        elif op == "sink_bursts":
            # A burst every period: its wire time at this frame plus the
            # gap, each one due at its own instant from the pump's start.
            payload = lfsr_stream(int(baud / 10 * pump_s * 1.1) + 256, mask)
            burst = max(1, count)
            frame_bits = 1 + int(fmt[0]) + (0 if fmt[1] == "N" else 1) + int(fmt[2])
            period = burst * frame_bits / float(baud) + gap_us / 1e6
            t0 = time.time()
            k = 0
            while (time.time() - t0 < pump_s and sent + burst <= len(payload)
                   and time.time() < deadline):
                due = t0 + k * period
                now = time.time()
                if now < due:
                    time.sleep(due - now)
                self.ser.write(payload[sent:sent + burst])
                sent += burst
                k += 1
                n = self.ser.in_waiting
                if n:
                    got += self.ser.read(n)
            self.ser.flush()
        elif op in ("echo", "sink", "burst"):
            payload = lfsr_stream(int(baud / 10 * pump_s * 1.1) + 256, mask)
            chunk = max(64, baud // 2000)
            t0 = time.time()
            while (time.time() - t0 < pump_s and sent < len(payload)
                   and time.time() < deadline):
                self.ser.write(payload[sent:sent + chunk])
                sent += chunk
                n = self.ser.in_waiting
                if n:
                    got += self.ser.read(n)
        # AND STOP FEEDING A BRIDGE THAT CANNOT KEEP UP. At a rate the
        # VCP cannot carry, the pump above queues far more than the wire
        # will take inside the window, and the operating system goes on
        # delivering it AFTER the board has gone back to 115200 - where
        # it lands in the console's receive ring and the menu loop reads
        # it as LETTERS. Whatever has not left yet is dropped here,
        # which is the host's half of that; the board's half is to drain
        # its own ring before it looks for the next command.
        try:
            self.ser.reset_output_buffer()
        except Exception:
            pass
        # Collect whatever is still coming, then wait for silence - but
        # NEVER past the window. A leg that ends early gets its 300 ms of
        # quiet; one that runs to the edge gets whatever is left, and the
        # port is back at the console's own rate before the board speaks.
        #
        # A SOURCE LEG IS READ WHOLE: the board's stream starts after its
        # own settle and may run to the end of ITS window, which starts
        # after the HOST line this clock started at - so the host waits for
        # the first byte until the window's end and reads on past it while
        # bytes still come, until SOURCE_QUIET_S of silence (at most
        # SOURCE_TAIL_S past the window). A stream cut at the host's
        # deadline would read as short.
        if op == "source" and not declined:
            quiet = deadline
            hard = deadline + SOURCE_TAIL_S
            gap = SOURCE_QUIET_S
        else:
            quiet = time.time() + 0.3
            hard = min(deadline, time.time() + max(0.6, pump_s + 0.6))
            gap = 0.08
        while time.time() < quiet and time.time() < hard:
            n = self.ser.in_waiting
            if n:
                got += self.ser.read(n)
                quiet = time.time() + gap
            else:
                time.sleep(0.005)
        self.reconfigure(CONSOLE_BAUD)
        self.last_window_s = window_ms / 1000.0

        result = {"op": op, "mode": mode, "baud": baud, "format": fmt,
                  "host_sent": sent, "host_got": len(got), "first_bad": None,
                  "declined": declined, "count": count, "window_ms": window_ms}
        if op == "sink_bursts":
            result["bursts"] = sent // max(1, count)
        if declined:
            pass
        elif op == "poke":
            result["host_got"] = len(got)
        elif op == "source":
            expect = lfsr_stream(max(count, len(got)), mask)
            result["host_got"] = len(got)
            for i in range(min(len(got), len(expect))):
                if got[i] != expect[i]:
                    result["first_bad"] = i
                    break
        elif op in ("echo", "burst"):
            expect = payload[:sent]
            for i in range(min(len(got), len(expect))):
                if got[i] != expect[i]:
                    result["first_bad"] = i
                    break
        else:  # sink and sink_bursts: the board verifies, the host only pumps
            result["host_got"] = None
        return result

    # ---- letters ----------------------------------------------------------
    def run_letter(self, key, timeout=120.0):
        """Drive one suite letter.

        THE DEADLINE GROWS WITH THE WORK. `timeout` bounds how long the
        script waits for the board to say ANYTHING, not how long a letter
        may take: a letter of ten legs whose windows are 600 ms each is
        not a hung board, and test_stm32_dma's letter u used to be
        declared one at the flat two-minute mark - the legs all ran and
        the tally was never waited for. Every announced window is added
        back, so the budget is spent on silence and never on work.
        """
        self.send(key)
        self.legs = []
        self.orphans = []
        end = time.time() + timeout
        while time.time() < end:
            line = self.read_line(timeout=min(8.0, max(0.2, end - time.time())))
            if line is None:
                continue
            text = line.strip()
            # The board's own count of the source leg just run, on its
            # report line: what the host's stream is judged against.
            # A report with no source leg awaiting it is a leg the host never
            # ran: its HOST line was lost or garbled.
            last = self.legs[-1] if self.legs else None
            for pattern in BOARD_SENT_RES:
                m = pattern.search(text)
                if not m:
                    continue
                if last is not None and last["op"] == "source" and "board_sent" not in last:
                    last["board_sent"] = int(m.group(1))
                else:
                    self.orphans.append("the board reported a source leg the host never ran "
                                        "(its HOST line lost): %r" % text[m.start():][:80])
                break
            if text.startswith("HOST "):
                parts = text.split()
                if len(parts) < 7:
                    self.orphans.append("a HOST line the host could not read: %r" % text[:80])
                if len(parts) >= 7:
                    t_host = time.time()
                    window_ms = int(parts[5])
                    gap_us = int(parts[7]) if len(parts) >= 8 else 1000
                    self.legs.append(self.run_op(parts[1], int(parts[2]),
                                                 int(parts[3]), parts[4],
                                                 window_ms, int(parts[6]),
                                                 t_host, gap_us))
                    end += window_ms / 1000.0 + 2.0
                continue
            if text.startswith("-> ") and "pass" in text:
                return self.legs, text
            if text.startswith("ALL:"):
                return self.legs, text
        return self.legs, None


def frame_bits(fmt):
    """The bits one character of `fmt` ("8N1", "7E2") takes on the wire."""
    return 1 + int(fmt[0]) + (0 if fmt[1] == "N" else 1) + int(fmt[2])


def source_required(leg):
    """What a source leg was meant to send: the announced count when its
    wire time fits the window (the RP serial suites' ladder, a quarter
    second of line in 1.5 s; test_samc_uart's letter j, 12000 bytes at
    115200 in 1.4 s; bench_ch32, a quarter second in 1.5 s - each letter's
    contract is the whole stream), else the window's worth, less 1 per cent
    for a divisor that runs slow (test_stm32_dma's letter u at 115200,
    whose own verdict asks for a full window of 600 ms)."""
    carry = int(leg["baud"] / frame_bits(leg["format"]) * leg.get("window_ms", 0) / 1000.0 * 0.99)
    if leg["count"] * frame_bits(leg["format"]) <= leg["baud"] * leg.get("window_ms", 0) / 1000.0:
        return leg["count"]
    return min(leg["count"], carry)


def judge_leg(leg, judge_to):
    """What failed in a leg the host judges, an empty list for a pass, None
    for a leg it does not judge:

    - a SOURCE leg at or below `judge_to`, not declined: a wrong byte; a
      count other than the board's own report of what it sent (else the
      announced count); and a stream shorter than the leg was meant to
      send (source_required()), so a transmitter that stopped early and
      said so fails where the letter's contract is the whole stream;
    - an ECHO or BURST leg at or below EXACT_ECHO_BAUD: a byte back that is
      not the byte sent, in order; and, for an echo, nothing back at all.
      Its count is not judged: the host's window may cut the echo's tail."""
    if leg["declined"]:
        return None
    failures = []
    if leg["op"] in ("echo", "burst"):
        if leg["baud"] > EXACT_ECHO_BAUD:
            return None
        if leg["first_bad"] is not None:
            failures.append("%s at %d %s: the first wrong byte back at %d"
                            % (leg["op"], leg["baud"], leg["format"], leg["first_bad"]))
        if leg["op"] == "echo" and leg["host_sent"] and not leg["host_got"]:
            failures.append("echo at %d %s: nothing came back" % (leg["baud"], leg["format"]))
        return failures
    if leg["op"] != "source" or leg["baud"] > judge_to:
        return None
    if leg["first_bad"] is not None:
        failures.append("source at %d: the first wrong byte at %d" % (leg["baud"], leg["first_bad"]))
    required = source_required(leg)
    if "board_sent" in leg:
        if leg["host_got"] < leg["board_sent"]:
            failures.append("source at %d: short, %d of the %d bytes the board sent"
                            % (leg["baud"], leg["host_got"], leg["board_sent"]))
        elif leg["host_got"] > leg["board_sent"]:
            failures.append("source at %d: %d bytes, more than the %d the board sent"
                            % (leg["baud"], leg["host_got"], leg["board_sent"]))
        if leg["board_sent"] < required:
            failures.append("source at %d: the board sent %d bytes, the leg was to send %d"
                            % (leg["baud"], leg["board_sent"], required))
    elif leg["host_got"] < required:
        failures.append("source at %d: short, %d of the %d bytes the leg was to send"
                        % (leg["baud"], leg["host_got"], required))
    elif leg["host_got"] > leg["count"]:
        failures.append("source at %d: %d bytes, more than the %d announced"
                        % (leg["baud"], leg["host_got"], leg["count"]))
    return failures


def main():
    ap = argparse.ArgumentParser(
        description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--board", default=None,
                    help="the manifest position whose console to drive "
                         "(the console path and the by-id/by-path question "
                         "are the manifest's)")
    ap.add_argument("--port", default=None,
                    help="the console device, when it is not a manifest board's")
    ap.add_argument("--letters", default="efhijklmnp",
                    help="which suite letters to drive, in order (the "
                         "default is the SAM's test_samc_uart; the STM32G0's "
                         "test_stm32_serial wants 'ywv', test_stm32_dma "
                         "wants 'u' - or 'w' with --beyond-vcp)")
    ap.add_argument("--repeat", type=int, default=1)
    ap.add_argument("--ceiling", type=int, default=None,
                    help="the highest rate this bridge is trusted to carry "
                         "byte-exact; a leg announced above it is run "
                         "PASSIVELY (the port follows the rate and drains, "
                         "but nothing is pumped). The default is 921600 for "
                         "the ST-LINK virtual COM port, measured, and "
                         "none for any other port - the CH340s carry 3 Mbaud")
    ap.add_argument("--beyond-vcp", action="store_true",
                    help="lift that ceiling and pump at whatever the board "
                         "announces (test_stm32_dma's letter w wants this; "
                         "what comes back above the ceiling is the bridge's "
                         "noise, and the letter judges nothing)")
    ap.add_argument("--judge-to", type=int, default=JUDGE_CEILING, metavar="BAUD",
                    help="the highest rate at which a source leg's stream is "
                         "judged here (default %d); a leg above it is printed "
                         "and not judged" % JUDGE_CEILING)
    ap.add_argument("-q", "--quiet", action="store_true",
                    help="do not echo the board's console")
    args = ap.parse_args()

    if args.port is None:
        if not args.board:
            sys.exit("brio stress: say which console - --board <manifest position> "
                     "or --port <device>")
        from cli.bench import common
        args.port = common.console_path(args.board)
    if args.beyond_vcp:
        ceiling = None
    elif args.ceiling is not None:
        ceiling = args.ceiling if args.ceiling > 0 else None
    else:
        ceiling = default_ceiling(args.port)
    if ceiling is not None:
        print("bridge ceiling: %d baud (--beyond-vcp lifts it)" % ceiling)

    b = Board(args.port, verbose=not args.quiet, ceiling=ceiling)
    time.sleep(0.3)
    b.ser.reset_input_buffer()

    failures = 0
    for _ in range(args.repeat):
        for key in args.letters:
            print("=" * 64)
            print("letter", key)
            legs, tally = b.run_letter(key)
            host_failures = list(b.orphans)
            judged = 0
            for leg in legs:
                print("  host:", leg)
                found = judge_leg(leg, args.judge_to)
                if found is not None:
                    judged += 1
                    host_failures += found
            print("  tally:", tally)
            if host_failures:
                print("  host verdict: FAIL (%s)" % "; ".join(host_failures))
            else:
                print("  host verdict: PASS (%d leg(s) judged here)" % judged)
            if tally is None or " 0 fail" not in tally or host_failures:
                failures += 1
    print("=" * 64)
    print("letters with failures or no tally:", failures)
    return 1 if failures else 0


if __name__ == "__main__":
    sys.exit(main())
