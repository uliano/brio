"""The harness's partner from the PC (docs/boards/harness.md): an RP2350B
fixed to the harness, which plays the far end of the wires of the board
under test and takes its orders as lines of text that begin with '@'
(test/partner/command.hpp states the grammar).

A board of the manifest that sits on the harness names it, by the name the
partner itself has there:

    "h562": {"board": "h562rg", ..., "partner": "r2350.u"},

Two ways in. `brio run` on such a board reads the board's console through
Relay: a line the board prints with '@' in its first column goes to the
partner, whose answer is written back to the board. `brio partner` sends
lines by hand and prints the answers, and with --record writes the
recorder's samples to a file.

THE PARTNER LETS GO WHEN THIS PROGRAM ENDS. It watches the port's DTR, which
goes down with the port: what a line armed lasts as long as the `brio` that
sent it, and no longer than the line's own `for`."""

import sys
import time

from cli.bench.common import *   # noqa: F401,F403

# How long the partner may take for an answer. The board's own wait for it
# (test/st/partner_link.hpp) is a second: the difference is for the two
# wires, so that a board is answered, by the partner or by this program in
# its place, before it stops listening.
ANSWER_S = 0.4
# The longest line, its '@' among the characters.
LINE_MOST = 240
# A recording's text has no pauses: this much silence ends it.
VCD_QUIET_S = 2.0
# What a board may not ask for: a recording's text is for a file, and the
# partner's own road to the board is the PC's to open.
PC_ONLY = ("vcd", "console")


class Failed(Exception):
    """The partner did not do its part; the text says what."""


class Partner:
    """The partner behind an open port."""

    def __init__(self, port):
        self.port = port
        self.held = b""            # bytes read past the last line

    def line(self, limit):
        """The next line without its end, or None after `limit` seconds of
        waiting for it."""
        until = time.time() + limit
        while True:
            self.held = self.held.lstrip(b"\r\n")
            cut = min((i for i in (self.held.find(b"\n"), self.held.find(b"\r")) if i >= 0), default=-1)
            if cut >= 0:
                text, self.held = self.held[:cut], self.held[cut + 1:]
                return text.decode("ascii", "replace")
            if time.time() >= until:
                return None
            self.held += self.port.read(self.port.in_waiting or 1)

    def ask(self, line, limit=ANSWER_S):
        """The answer to one line, "@ok ..." or "@no ...". An answer that
        came late to an earlier line is thrown away first."""
        self.port.reset_input_buffer()
        self.held = b""
        self.port.write(line.encode("ascii") + b"\n")
        self.port.flush()
        until = time.time() + limit
        while True:
            text = self.line(max(0.0, until - time.time()))
            if text is None:
                raise Failed("the partner does not answer")
            if text.split(" ")[0] in ("@ok", "@no"):
                return text

    def recording(self):
        """The recorder's samples as the lines of a VCD file. The partner
        says at the end how many it sent, and that is held against the
        lines that came."""
        said = self.ask("@vcd")
        if not said.startswith("@ok"):
            raise Failed(said[4:])
        lines = []
        while True:
            text = self.line(VCD_QUIET_S)
            if text is None:
                raise Failed("the recording stopped after %d line(s)" % len(lines))
            if not text.startswith("@"):
                lines.append(text)
                continue
            fields = dict(f.split("=", 1) for f in text.split()[1:] if "=" in f)
            if not text.startswith("@end") or "cut" in fields:
                raise Failed("the recording was cut short: %s" % text)
            if fields.get("lines") != str(len(lines)):
                raise Failed("%d line(s) of the recording came, %s were sent"
                             % (len(lines), fields.get("lines")))
            return lines


def sound(line):
    """Why a line cannot be sent at all, or None."""
    if len(line) > LINE_MOST:
        return "the line is longer than %d characters" % LINE_MOST
    if any(c < " " or c > "~" for c in line):
        return "a character that no line has"
    return None


class Relay:
    """A board's console with the partner beside it. It reads and writes as
    the port it stands for; a whole line the board printed with '@' in its
    first column is also sent on, and the answer written to the board. What
    read() returns is what the board said, all of it. `find` opens the
    partner's port at the first such line: a run whose letters ask for
    nothing does not touch the partner."""

    def __init__(self, port, find):
        self.port = port
        self.find = find
        self.partner = None
        self.tail = ""             # the line the board is in the middle of

    def __getattr__(self, name):
        return getattr(self.port, name)

    @property
    def in_waiting(self):
        return self.port.in_waiting

    def __enter__(self):
        self.port.__enter__()
        return self

    def __exit__(self, *what):
        try:
            if self.partner is not None:
                self.partner.port.close()
        finally:
            self.port.__exit__(*what)

    def read(self, n=1):
        chunk = self.port.read(n)
        *whole, self.tail = (self.tail + chunk.decode("ascii", "replace").replace("\r", "\n")).split("\n")
        for line in whole:
            if line.startswith("@"):
                self.port.write(self.answer(line).encode("ascii") + b"\n")
                self.port.flush()
        return chunk

    def answer(self, line):
        """The partner's answer, or an `@no` in its place: the board waits
        for one, and its console takes a late one for keys."""
        why = sound(line)
        if why:
            return "@no " + why
        if line[1:].split(" ")[0] in PC_ONLY:
            return "@no only the PC asks for this"
        try:
            if self.partner is None:
                self.partner = Partner(self.find())
            return self.partner.ask(line)
        except Failed as e:
            return "@no %s" % e
        except (OSError, SystemExit) as e:
            self.partner = None
            print("bench: the partner's port: %s" % e, file=sys.stderr)
            return "@no the partner's port does not open"


def open_partner(name):
    # The rate is a number a port over USB carries and nothing obeys.
    return serial.Serial(console_path(name), manifest.DEFAULT_MONITOR_SPEED, timeout=0.05)   # noqa: F405


def beside(ser, name):
    """The board's port, with the partner beside it when the manifest names
    one for this board; else the port itself."""
    partner = board_entry(name).get("partner")   # noqa: F405
    return ser if partner is None else Relay(ser, lambda: open_partner(partner))


def named_partner(name):
    """The partner `brio partner` speaks to: the one asked for, else the
    only one the manifest's boards name."""
    if name:
        return name
    names = sorted({e["partner"] for _, e in board_names() if e.get("partner")})   # noqa: F405
    if len(names) != 1:
        die("%s in the manifest - say which board it is with --board"   # noqa: F405
            % ("no board names a partner" if not names else "several partners (%s)" % ", ".join(names)))
    return names[0]


def recorded(partner, wait):
    """Wait for the recorder to be full, `wait` seconds at most."""
    until = time.time() + wait
    while True:
        said = partner.ask("@report role=record")
        if not said.startswith("@ok"):
            raise Failed(said[4:])
        fields = dict(f.split("=", 1) for f in said.split()[1:])
        if fields.get("armed") == "0" or fields.get("done") == "1":
            return
        if time.time() >= until:
            # What there is so far is a recording too.
            partner.ask("@release role=record")
            return


def converse(partner, lines, out):
    """Each line sent and its answer printed; how many were refused."""
    refused = 0
    for line in lines:
        line = line.strip()
        if not line:
            continue
        line = line if line.startswith("@") else "@" + line
        why = sound(line)
        said = "@no " + why if why else partner.ask(line)
        print(said, file=out, flush=True)
        refused += 0 if said.startswith("@ok") else 1
    return refused


def cmd_partner(args):
    name = named_partner(args.board)
    try:
        with open_partner(name) as port:
            partner = Partner(port)
            by_hand = not args.line and not args.record
            refused = converse(partner, sys.stdin if by_hand else args.line, sys.stdout)
            if args.record and not refused:
                recorded(partner, args.wait)
                lines = partner.recording()
                with open(args.record, "w", encoding="ascii") as f:
                    f.write("\n".join(lines) + "\n")
                print("bench: %s: %d line(s)" % (args.record, len(lines)))
            if args.hold and not refused:
                time.sleep(args.hold)
    except Failed as e:
        die(str(e))   # noqa: F405
    return 1 if refused else 0


def add_parser(sub):
    p = sub.add_parser("partner", help="ask the harness's partner by hand: a line, or several, and its answers",
                       description="Lines for the harness's partner (docs/boards/harness.md), the '@' "
                                   "optional. With no line it reads them from its standard input. What a "
                                   "line armed is let go of when this command ends.")
    p.add_argument("line", nargs="*", help='one command each, in quotes: "wave net=sck hz=1000000 pulses=0"')
    p.add_argument("--board", metavar="NAME", help="the partner's name in the manifest (default: the only "
                                                   "one its boards name)")
    p.add_argument("--record", metavar="FILE",
                   help="after the lines, wait for the recorder and write its samples there as a VCD file")
    p.add_argument("--wait", type=float, default=5.0, metavar="S",
                   help="how long --record waits for a full recorder before it takes what there is")
    p.add_argument("--hold", type=float, default=0.0, metavar="S",
                   help="stay this long after the last answer, the roles armed (each no longer than its `for`)")
    p.set_defaults(func=cmd_partner)
