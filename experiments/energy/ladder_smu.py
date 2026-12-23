#!/usr/bin/env python3
"""ladder_smu - the host's half of the clock ladder where a source-measure
unit feeds the whole board: an Aim-TTi SMU4201 (or SMU4001). Sends the program
(stm32h5/clock_ladder.cpp, ch32vx03/clock_ladder.cpp) one command a point, and
reads the supply current while the state is held.

    ladder_smu.py --chip h562 on | off | state     the supply alone
    ladder_smu.py --chip h562 check                one point read three ways
    ladder_smu.py --chip h562 steady               the steady states
    ladder_smu.py --chip h562 duty                 the same work every 125 ms
    ladder_smu.py --chip h562 mixed                seven light periods and a heavy one
    ladder_smu.py --chip h562 say "RUN 100 12"     one command, measured

THE READING. The meter integrates over 50 power-line cycles, one second:
eight whole periods of the program's 125 ms, so a pulsed load is averaged
over complete periods. The first second and a half of a hold is thrown away
(the command's last byte, the first reading straddling it) and so is the
end. The current range is FIXED at 200 mA for every point: an autoranging
meter changes its shunt under a load that jumps from 0.5 to 32 mA, and the
range's offset is the same in every point, so it leaves the differences.

THE SUPPLY. The board hangs some 16 uF on the 3.3 V rail, past the 0.2 uF
the source is stable with unless "high reactance" is on, and the instrument's
default slew overshoots into its own over-voltage protection: the output is
switched on at 0 V and ramped slowly. A pulsed load needs some 100 uF more
beside the board (CHIPS, below).

Every run appends to logs/ladder_<chip>_<kind>_<time>.jsonl, one object a point with
every reading in it; nothing is averaged away.
"""

import argparse
import glob
import json
import os
import re
import socket
import statistics
import sys
import time

import serial

HERE = os.path.dirname(os.path.abspath(__file__))
OVP = 3.6            # every chip's VDD ceiling in operation is 3.6 V
LIMIT = 0.1          # ample for the hungriest (32 mA), little for a short
RANGE = "200MA"
SLEW = 210           # V/s, the SMU4201's least: at the default the switch-on overshoots
REACTANCE = 1        # the source stable into the board's capacitors
PERIOD_S = 0.125
SPAN = 6             # seconds a point: three integrals clear of the meter's memory
LOADS = (0, 2, 10, 35, 70)   # per cent of a period at the full rate

# strategies: the rate that works, the rate it rests at in Sleep (0: a Stop).
# mixed: the light periods' rate, the heavy one's, the rest's, by the heavy
# one's work in per cent of a period. gates: whether duty and mixed are taken
# with the clocks gated in Sleep too.
CH32 = {
    # Not 3.3 V: there, with the 100 uF, the source rings for a whole period
    # after each pulse, and where its current swings through zero it reads up to
    # 0.3 mA less than the load takes. At 3.0 the charge balances.
    "volts": 3.0, "probe": "*WCH-Link*", "stops": (1, 0), "gates": (0,),
    "rates": (144, 112, 72, 56, 24, 20, 8),
    "strategies": ((144, 0), (112, 0), (72, 0), (24, 0), (8, 0),
                   (144, 144), (112, 112), (72, 72), (56, 56), (24, 24), (20, 20), (8, 8),
                   (144, 8), (72, 8), (24, 8), (20, 8)),
    "mixed": {70: ((144, 144, 0), (112, 112, 0), (72, 144, 0), (8, 144, 0),
                   (144, 144, 144), (112, 112, 112),
                   (144, 144, 8), (112, 112, 8), (72, 112, 8), (8, 144, 8)),
              90: ((144, 144, 0), (72, 144, 0), (8, 144, 0),
                   (144, 144, 144), (144, 144, 8), (72, 144, 8), (8, 144, 8))},
}
CHIPS = {
    "h562": {
        # A load step moves the rail before the source answers it. Into 116 uF,
        # for the 33 mA between a Stop and 250 MHz: an SMU4201 0.17 V either
        # way, an SMU4001 0.6 V down and 0.85 V up - run that one from 2.65 V,
        # where the whole swing stays inside the chip's 1.71..3.6 V.
        "volts": 3.0, "probe": "*CMSIS-DAP*", "stops": (5, 3), "gates": (0, 1),
        "sleep_gates": (1, 2, 3),   # everything, the flash alone, the flash and the SRAMs
        "rates": (250, 202, 200, 152, 150, 102, 100, 60, 32, 25, 8, 4),
        "strategies": ((250, 0), (200, 0), (150, 0), (100, 0), (32, 0),   # a fixed clock and a Stop
                       (250, 250), (200, 200), (150, 150),          # a fixed clock and Sleep
                       (100, 100), (32, 32), (8, 8),
                       (250, 32), (250, 4), (100, 32), (100, 4)),   # the variable clock and Sleep
        "mixed": {70: ((250, 250, 0), (250, 250, 250),              # a fixed clock
                       (200, 200, 0), (200, 200, 200),
                       (100, 200, 0), (32, 200, 0), (100, 200, 4),  # the variable clock, its peak at 200
                       (100, 250, 0), (32, 250, 0),                 # the variable clock
                       (250, 250, 32), (100, 250, 100), (100, 250, 32), (100, 250, 4))},
    },
    "v203": CH32,
    "v303": CH32,
}


class Smu:
    """The few SCPI verbs the ladder needs, over the instrument's socket."""

    def __init__(self, host, level):
        self.s = socket.create_connection((host, 5025), timeout=5)
        self.s.settimeout(5)
        self.level = level

    def ask(self, q):
        self.s.sendall(q.encode() + b"\n")
        got = b""
        while not got.endswith(b"\n"):
            part = self.s.recv(65536)
            if not part:
                raise ConnectionError("the SMU closed the socket")
            got += part
        return got.decode(errors="replace").strip()

    def set(self, command):
        self.s.sendall(command.encode() + b"\n")
        error = self.ask("SYSTem:ERRor?")
        # 208: a source value moved within the range just chosen, expected.
        # 209: the result buffer is full (100000 readings); the output stays on.
        if not error.startswith(("0,", "208,", "209,")):
            raise RuntimeError(f"{command}: {error}")

    def volts(self):
        return float(self.ask("MEASure:PRIMary:LIVEdata?").split(",")[0])

    def amps(self):
        return float(self.ask("MEASure:SECondary:LIVEdata?").split(",")[0])

    def is_on(self):
        return self.ask("OUTPut:STATe?") == "1"

    def aperture(self, plc):
        self.set(f"SOURce:VOLTage:FIXed:APERture:NPLCycles {plc}")

    def on(self):
        if self.is_on():
            return
        # Read, never written: the instrument refuses a mode or a shape it is
        # already in, and any other one is somebody's set-up to leave alone.
        for q, want in (("SYSTem:FUNCtion:MODE?", "SOURCEVOLT"), ("SOURce:VOLTage:SHAPe?", "FIX"),
                        ("SOURce:VOLTage:MEASure:PRIMary?", "VOLT"),
                        ("SOURce:VOLTage:MEASure:SECondary?", "CURR")):
            got = self.ask(q)
            if got != want:
                raise RuntimeError(f"{q} is {got}, not {want}: set it on the instrument")
        for c in ("SYSTem:PROTection:VOLTage:CLEAr", f"SOURce:VOLTage:LOAD:REACtance:HIGH {REACTANCE}",
                  "SOURce:VOLTage:RANGe:VOLTage:AUTO 0", "SOURce:VOLTage:RANGe:VOLTage 20V",
                  "SOURce:VOLTage:RANGe:CURRent:AUTO 0", f"SOURce:VOLTage:RANGe:CURRent {RANGE}",
                  f"SOURce:VOLTage:CURRent:LIMit {LIMIT}", f"SOURce:VOLTage:PROTection:VOLTage {OVP}",
                  "SOURce:VOLTage:PROTection:VOLTage:STATe 1", f"SOURce:VOLTage:SLEW {SLEW}",
                  "SOURce:VOLTage:FIXed:LEVel 0",
                  # A finite count switches the output off after its last reading.
                  "SOURce:VOLTage:MEASure:COUNt:INFinite 1"):
            self.set(c)
        self.aperture(1)
        self.set("OUTPut:STATe 1")
        self.until(self.is_on, "the output on")
        self.until(lambda: self.volts() < 0.1, "0 V")   # a live reading, not the last session's
        self.set(f"SOURce:VOLTage:FIXed:LEVel {self.level}")
        self.until(lambda: abs(self.volts() - self.level) < 0.01 and self.is_on(), f"{self.level} V")

    def off(self):
        self.set("OUTPut:STATe 0")
        self.until(lambda: not self.is_on(), "the output off")

    def until(self, ready, what, limit=3.0):
        end = time.monotonic() + limit
        while not ready():
            if time.monotonic() > end:
                raise TimeoutError(f"no {what}: {self.ask('SYSTem:ERRor?')}")


class Board:
    def __init__(self, port):
        self.s = serial.Serial(port, 115200, timeout=0.05)
        self.text = ""

    def wait(self, pattern, limit):
        """The console's text up to the first match, or None in `limit` s."""
        end = time.monotonic() + limit
        while time.monotonic() < end:
            self.text += self.s.read(4096).decode("ascii", errors="replace")
            m = re.search(pattern, self.text)
            if m:
                before, self.text = self.text[:m.end()], self.text[m.end():]
                return before, m
        return None

    def send(self, line):
        self.s.reset_input_buffer()
        self.text = ""
        self.s.write(line.encode() + b"\n")


def console_port(given, probe):
    if given:
        return given
    found = glob.glob(f"/dev/serial/by-id/{probe}")
    if len(found) != 1:
        sys.exit(f"name the console with --port: {len(found)} probes found")
    return found[0]


class Bench:
    def __init__(self, args):
        self.chip = CHIPS[args.chip]
        self.full = self.chip["rates"][0]
        self.smu = Smu(args.smu, self.chip["volts"])
        self.board = Board(console_port(args.port, self.chip["probe"]))
        os.makedirs(os.path.join(HERE, "logs"), exist_ok=True)
        name = f"ladder_{args.chip}_{args.verb}_{time.strftime('%Y%m%d_%H%M%S')}.jsonl"
        self.log = open(os.path.join(HERE, "logs", name), "a", encoding="ascii")
        print("log", self.log.name)
        if not self.smu.is_on():
            self.board.send("")
            self.smu.on()
            if self.board.wait(r"clock_ladder on[^\n]*\n", 4) is None:
                raise RuntimeError("the board did not boot")
        self.smu.aperture(50)

    def hold(self, command, seconds, settle=1.5, **tags):
        """One command, its current while it is held, the program's answer."""
        standby = command.startswith("STANDBY")
        self.board.send(f"{command} {seconds}")
        ack = self.board.wait(r"(holding|refused)[^\n]*\n", 2)
        if ack is None or ack[1].group(1) == "refused":
            raise RuntimeError(f"{command}: {ack[0].strip() if ack else 'no answer'}")
        t0 = time.monotonic()
        amps, volts, last = [], [], None
        while time.monotonic() - t0 < seconds - 0.3:
            a = self.smu.amps()
            if a != last and time.monotonic() - t0 > settle:
                amps.append(a)
                volts.append(self.smu.volts())
            last = a
        done = self.board.wait(r"clock_ladder on[^\n]*\n" if standby else r"done:[^\n]*\n", 6)
        point = {"command": command, "seconds": seconds, "amps": amps, "volts": volts,
                 "answer": done[1].group(0).strip() if done else None, **tags}   # as answered, unfiltered below
        point.update({k: int(v) for k, v in re.findall(r"(\w+)=(\d+)", point["answer"] or "")})
        self.log.write(json.dumps(point) + "\n")
        self.log.flush()
        # At 50 line cycles the meter answers the mean of its new integral and
        # its last answer: 2y - y' is the integral itself. The median, because
        # a large step empties that memory and leaves one wrong difference.
        if tags.get("plc", 50) == 50 and len(amps) > 2:
            amps = [2 * new - old for old, new in zip(amps, amps[1:])]
        mean = statistics.median(amps) if tags.get("plc", 50) == 50 else statistics.fmean(amps)
        rest = amps[len(amps) // 2:]
        spread = (max(rest) - min(rest)) / 2
        print(f"{command:34s} {1e3 * mean:8.4f} mA +-{1e3 * spread:7.4f} ({len(amps)})  {point['answer']}",
              flush=True)
        if done is None or "FAILED" in (point["answer"] or ""):
            raise RuntimeError(f"{command}: the program did not finish it")
        return point

    def gate(self, on):
        """What stops in Sleep beside the core: 0 nothing, 1 the flash, bus
        and peripheral clocks; the program's header has any other number."""
        self.board.send(f"GATE {on}")
        got = self.board.wait(r"gate=(\d)", 2)
        if got is None or int(got[1].group(1)) != on:
            raise RuntimeError("GATE: no answer")

    def round_cycles(self):
        self.board.send("ROUND")
        got = self.board.wait(r"round=(\d+) cycles", 4)
        if got is None:
            raise RuntimeError("ROUND: no answer")
        return int(got[1].group(1))

    def rounds(self, percent):
        """The rounds that fill `percent` of a period at the full rate."""
        return round(percent / 100 * PERIOD_S * self.full * 1e6 / self.round_cycles())


def steady(b):
    b.hold("STANDBY", 8)
    for n in b.chip["stops"]:
        b.hold(f"STOP {n}", SPAN)
    for mhz in b.chip["rates"]:
        b.gate(0)
        b.hold(f"RUN {mhz}", SPAN, mhz=mhz)
        b.hold(f"SLEEP {mhz}", SPAN, mhz=mhz, gate=0)
        for g in b.chip.get("sleep_gates", (1,)):
            b.gate(g)
            b.hold(f"SLEEP {mhz}", SPAN, mhz=mhz, gate=g)
    b.hold("STANDBY", 8)   # the board's own share again: the drift over the run


def duty(b):
    for load in LOADS:
        n = b.rounds(load)
        for gate in b.chip["gates"]:
            b.gate(gate)
            for work, rest in b.chip["strategies"]:
                if load * b.full / work > 95 or (gate and rest == 0):
                    continue   # cannot finish in time; no Sleep to gate
                b.hold(f"DUTY {work} {work} {rest} {n} 0 0", SPAN, load=load, work=work, rest=rest, gate=gate)


def mixed(b):
    for peak, strategies in b.chip["mixed"].items():
        heavy = b.rounds(peak)
        for load in LOADS[:-1]:
            light = b.rounds(load)
            for gate in b.chip["gates"]:
                b.gate(gate)
                for lo, hi, rest in strategies:
                    if load * b.full / lo > 95 or (gate and rest == 0):
                        continue
                    b.hold(f"DUTY {lo} {hi} {rest} {light} {heavy} 8", SPAN, load=load, peak=peak, light=lo,
                           heavy=hi, rest=rest, gate=gate)


def check(b):
    """One pulsed point with the meter at 1, 5 and 50 line cycles a reading:
    the mean must not depend on the window."""
    n = b.rounds(10)
    for plc in (50, 5, 1):
        b.smu.aperture(plc)
        b.hold(f"DUTY {b.full} {b.full} 0 {n} 0 0", 12, plc=plc)
    b.smu.aperture(50)


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--chip", required=True, choices=sorted(CHIPS))
    ap.add_argument("--smu", default="192.168.1.7")
    ap.add_argument("--port", help="the console (default: the one probe of the chip's kind attached)")
    ap.add_argument("verb", choices=("on", "off", "state", "check", "steady", "duty", "mixed", "say"))
    ap.add_argument("command", nargs="?")
    args = ap.parse_args()
    if args.verb in ("on", "off", "state"):
        smu = Smu(args.smu, CHIPS[args.chip]["volts"])
        if args.verb != "state":
            getattr(smu, args.verb)()
        print("on" if smu.is_on() else "off", smu.volts(), "V", 1e3 * smu.amps(), "mA")
        return
    bench = Bench(args)
    if args.verb == "say":
        command, seconds = args.command.rsplit(" ", 1)
        bench.hold(command, int(seconds))
    else:
        {"check": check, "steady": steady, "duty": duty, "mixed": mixed}[args.verb](bench)


if __name__ == "__main__":
    main()
