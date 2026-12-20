#!/usr/bin/env python3
"""ladder_meter - the host's half of the clock ladder where an ammeter stands
in the microcontroller's own supply: a Siglent SDM3065X in the place of a
Nucleo board's IDD jumper. Sends <chip>/clock_ladder.cpp one command a point
and reads the current while the state is held.

    ladder_meter.py --chip g0b1 steady   the steady states
    ladder_meter.py --chip g0b1 duty     the same work every 125 ms
    ladder_meter.py --chip g0b1 mixed    seven light periods and a heavy one
    ladder_meter.py --chip g0b1 say "RUN 16 6"     one command, measured

THE READING. One power-line cycle a reading, the zero taken once and not
between readings, so that they follow each other without a gap; a point is a
mean over whole cycles of the load. The range is FIXED at 20 or 200 mA, whose
shunt is 1 ohm: a lower range has 100 ohm and would brown the chip out at the
first wake. A state that does not pulse is read with the zero
taken at every reading ("pulsed" false in the log), which the few
microamperes of a Stop need.

TWO THINGS THE METER DOES. With the zero taken at every reading the first 18
to 20 readings after a change climb towards the new current: 25 are dropped.
With the zero taken once each reading is the mean of about 50 ms: it keeps
the mean of a load that repeats, if taken over whole cycles (see `cycles`).

Every run appends to logs/ladder_<chip>_<kind>_<time>.jsonl, one object a
point with every reading in it.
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

from ladder_smu import HERE, PERIOD_S, Board

SPAN = 6          # seconds a point

# work, rest: the rate that works and the one it sleeps at (0: a Stop).
# mixed: the light periods' rate, the peak's, the rest's, by the peak's work
# in per cent of a period at the full rate.
CHIPS = {
    "g0b1": {
        "rates": (64, 48, 32, 24, 16, 8, 4, 2), "stops": (1, 0), "range": 0.02,
        "strategies": ((64, 0), (48, 0), (32, 0), (24, 0), (16, 0), (8, 0),
                       (64, 64), (48, 48), (32, 32), (24, 24), (16, 16), (8, 8), (4, 4), (2, 2),
                       (64, 16), (64, 2), (16, 2)),
        "mixed": {70: ((64, 64, 0), (64, 64, 64), (48, 48, 0), (48, 48, 48),
                       (32, 64, 0), (16, 64, 0), (64, 64, 2), (16, 64, 16), (16, 64, 2))},
    },
    "g474": {
        "rates": (170, 150, 128, 64, 26, 16), "stops": (1, 0), "range": 0.2,
        "strategies": ((170, 0), (128, 0), (64, 0), (26, 0), (16, 0),
                       (170, 170), (128, 128), (64, 64), (26, 26), (16, 16),
                       (170, 16), (128, 16), (64, 16), (26, 16)),
        "mixed": {70: ((170, 170, 0), (170, 170, 170), (128, 128, 0), (128, 128, 128),
                       (64, 128, 0), (26, 128, 0), (26, 170, 0),
                       (128, 128, 16), (64, 128, 16), (26, 128, 16)),
                  90: ((170, 170, 0), (170, 170, 170), (64, 170, 0), (26, 170, 0),
                       (170, 170, 16), (64, 170, 16), (26, 170, 16))},
    },
    "f446": {
        "rates": (180, 168, 144, 120, 72, 24, 16, 8), "stops": (1, 0), "range": 0.2,
        "strategies": ((180, 0), (168, 0), (144, 0), (120, 0), (72, 0), (24, 0), (16, 0),
                       (180, 180), (168, 168), (144, 144), (120, 120), (72, 72), (24, 24), (16, 16), (8, 8),
                       (180, 8), (168, 8), (144, 8), (120, 8), (72, 8), (24, 8), (16, 8)),
        "mixed": {70: ((144, 144, 0), (144, 144, 144), (120, 144, 0), (72, 144, 0), (24, 144, 0),
                       (144, 144, 8), (120, 144, 8), (72, 144, 8), (24, 144, 8)),
                  90: ((180, 180, 0), (180, 180, 180), (168, 168, 0), (168, 168, 168),
                       (120, 168, 0), (120, 168, 8), (120, 180, 0), (72, 180, 0), (24, 180, 0),
                       (180, 180, 8), (120, 180, 8), (72, 180, 8), (24, 180, 8))},
    },
}
LOADS = (0, 2, 10, 35, 70)   # per cent of a period at the full rate
RAMP = 25         # readings dropped from a steady point
SECOND = 50       # readings a second, within 1.5 %: the period is an RC's


def cycles(amps):
    """The mean of a load that repeats every second, or eight times in one,
    when neither end of the span falls on a cycle's edge: three seconds
    averaged, then that average slid over one more. What a second off by
    1.5 % leaves of the ripple is the square of that, 0.02 %."""
    span = 3 * SECOND
    return statistics.fmean(statistics.fmean(amps[i:i + span]) for i in range(SECOND))


class Meter:
    def __init__(self, host, amps):
        self.s = socket.create_connection((host, 5025), timeout=20)
        self.amps = amps
        self.zero = None

    def write(self, c):
        self.s.sendall(c.encode() + b"\n")

    def ask(self, c):
        self.write(c)
        got = b""
        while not got.endswith(b"\n"):
            part = self.s.recv(65536)
            if not part:
                raise ConnectionError("the meter closed the socket")
            got += part
        return got.decode(errors="replace").strip()

    def arm(self, every):
        """The range, one line cycle, the zero at every reading or once."""
        if self.zero != every:
            self.write(f"CONF:CURR:DC {self.amps}")
            self.write("SENS:CURR:DC:NPLC 1")
            self.write("TRIG:SOUR IMM")
            self.write("TRIG:DEL 0")
            self.write(f"SENS:CURR:DC:AZ:STAT {'ON' if every else 'OFF'}")
            self.zero = every
            error = self.ask("SYST:ERR?")
            if not error.startswith("0"):
                raise RuntimeError(f"the meter: {error}")

    def read(self, n):
        self.write(f"SAMP:COUN {n}")
        return [float(x) for x in self.ask("READ?").split(",")]


class Bench:
    def __init__(self, args):
        self.chip = CHIPS[args.chip]
        self.full = self.chip["rates"][0]
        self.meter = Meter(args.meter, self.chip["range"])
        found = [args.port] if args.port else glob.glob("/dev/serial/by-id/*STL[Ii][Nn][Kk]*")
        if len(found) != 1:
            sys.exit(f"name the console with --port: {len(found)} ST-LINKs found")
        self.board = Board(found[0])
        os.makedirs(os.path.join(HERE, "logs"), exist_ok=True)
        name = f"ladder_{args.chip}_{args.verb}_{time.strftime('%Y%m%d_%H%M%S')}.jsonl"
        self.log = open(os.path.join(HERE, "logs", name), "a", encoding="ascii")
        print("log", self.log.name)

    def hold(self, command, seconds=SPAN, pulsed=True, settle=0.4, **tags):
        self.meter.arm(not pulsed)
        standby = command.startswith("STANDBY")
        self.board.send(f"{command} {seconds}")
        ack = self.board.wait(r"(holding|refused)[^\n]*\n", 2)
        if ack is None or ack[1].group(1) == "refused":
            raise RuntimeError(f"{command}: {ack[0].strip() if ack else 'no answer'}")
        time.sleep(settle)   # the line's last byte, the state entered
        free = seconds - settle - 0.7
        amps = self.meter.read(int(free * 48) // 25 * 25 if pulsed else int(free * 13))
        done = self.board.wait(r"clock_ladder on[^\n]*\n" if standby else r"done:[^\n]*\n", 8)
        point = {"command": command, "seconds": seconds, "pulsed": pulsed, "amps": amps,
                 "answer": done[1].group(0).strip() if done else None, **tags}
        point.update({k: int(v) for k, v in re.findall(r"(\w+)=(\d+)", point["answer"] or "")})
        point["mean"] = cycles(amps) if pulsed and len(amps) >= 4 * SECOND else statistics.fmean(amps[0 if pulsed else RAMP:])
        self.log.write(json.dumps(point) + "\n")
        self.log.flush()
        print(f"{command:30s} {1e3 * point['mean']:9.5f} mA  ({len(amps)})  {point['answer']}", flush=True)
        if done is None or "FAILED" in (point["answer"] or ""):
            raise RuntimeError(f"{command}: the program did not finish it")
        return point

    def gate(self, on):
        self.board.send(f"GATE {on}")
        got = self.board.wait(r"gate=(\d)", 2)
        if got is None or int(got[1].group(1)) != on:
            raise RuntimeError("GATE: no answer")

    def rounds(self, percent):
        if not hasattr(self, "cycles"):
            self.board.send("ROUND")
            got = self.board.wait(r"round=(\d+) cycles", 4)
            if got is None:
                raise RuntimeError("ROUND: no answer")
            self.cycles = int(got[1].group(1))
            print("round", self.cycles, "cycles")
        return round(percent / 100 * PERIOD_S * self.full * 1e6 / self.cycles)


def steady(b):
    b.hold("STANDBY", 8, pulsed=False)
    b.hold("STANDBY", 8, pulsed=True)       # the same with one zero: the other mode's offset
    for n in b.chip["stops"]:
        b.hold(f"STOP {n}", 8, pulsed=False)
    for mhz in b.chip["rates"]:
        b.gate(0)
        b.hold(f"RUN {mhz}", pulsed=False, mhz=mhz)
        b.hold(f"SLEEP {mhz}", pulsed=False, mhz=mhz, gate=0)
        b.gate(1)
        b.hold(f"SLEEP {mhz}", pulsed=False, mhz=mhz, gate=1)
    b.hold("STANDBY", 8, pulsed=False)
    b.hold("STANDBY", 8, pulsed=True)


def duty(b):
    for load in LOADS:
        n = b.rounds(load)
        for gate in (0, 1):
            b.gate(gate)
            for work, rest in b.chip["strategies"]:
                if load * b.full / work > 95 or (gate and rest == 0):
                    continue   # cannot finish in time; no Sleep to gate
                b.hold(f"DUTY {work} {work} {rest} {n} 0 0", load=load, work=work, rest=rest, gate=gate)


def mixed(b):
    for peak, strategies in b.chip["mixed"].items():
        heavy = b.rounds(peak)
        for load in (0, 2, 10, 35):
            light = b.rounds(load)
            for gate in (0, 1):
                b.gate(gate)
                for lo, hi, rest in strategies:
                    if load * b.full / lo > 95 or (gate and rest == 0):
                        continue
                    b.hold(f"DUTY {lo} {hi} {rest} {light} {heavy} 8", load=load, peak=peak, light=lo,
                           heavy=hi, rest=rest, gate=gate)


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--chip", required=True, choices=sorted(CHIPS))
    ap.add_argument("--meter", default="192.168.1.9")
    ap.add_argument("--port", help="the console (default: the one ST-LINK attached)")
    ap.add_argument("verb", choices=("steady", "duty", "mixed", "say"))
    ap.add_argument("command", nargs="?")
    args = ap.parse_args()
    bench = Bench(args)
    if args.verb == "say":
        command, seconds = args.command.rsplit(" ", 1)
        bench.hold(command, int(seconds), pulsed=command.startswith("DUTY"))
    else:
        {"steady": steady, "duty": duty, "mixed": mixed}[args.verb](bench)


if __name__ == "__main__":
    main()
