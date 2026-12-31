"""Host cases for the PC's side of the harness's partner
(cli/bench/partner.py): a board's '@' lines passed on and answered on its
console, nothing passed on for a board whose manifest entry names no partner,
an answer in the partner's place when it is silent or absent, a recording
brought over whole or refused, and the lines sent by hand. The partner is a
stand-in with the two verbs' text and none of its instruments. Registered with
ctest by test/CMakeLists.txt; run alone with:
python3 -I test/test_bench_partner/partner_cases.py. Without pyserial the
bench's modules do not import and the cases FAIL (exit 1): a host that cannot
run them must not read as one where they passed."""

import contextlib
import io
import os
import sys
import tempfile
import time
import types
import unittest

ROOT = os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
sys.path.insert(0, ROOT)

try:
    from cli.bench import common  # noqa: E402
    from cli.bench import console  # noqa: E402
    from cli.bench import partner  # noqa: E402
    from cli.bench import verbs  # noqa: E402
except SystemExit as missing:      # the bench's modules need pyserial
    print("partner_cases: FAILED, no case run on this host: %s" % missing.code)
    sys.exit(1)

L = "\r\n"


class Port:
    """A serial port whose far end is a function from a line to chunks. What
    was read back is what it answered; time passes in read() as in a port with
    a time-out."""

    def __init__(self, far=lambda line: [], first=()):
        self.far = far
        self.chunks = [c.encode("latin-1") for c in first]
        self.written = b""
        self.lines = []
        self.closed = False
        self.held = b""

    @property
    def in_waiting(self):
        return len(self.chunks[0]) if self.chunks else 0

    def read(self, n=1):
        if not self.chunks:
            time.sleep(0.002)
            return b""
        chunk = self.chunks.pop(0)
        if len(chunk) > n:
            self.chunks.insert(0, chunk[n:])
            chunk = chunk[:n]
        return chunk

    def write(self, data):
        self.written += data
        self.held += data
        while b"\n" in self.held:
            line, self.held = self.held.split(b"\n", 1)
            self.lines.append(line.decode("ascii"))
            self.chunks += [c.encode("latin-1") for c in self.far(self.lines[-1])]

    def flush(self):
        pass

    def reset_input_buffer(self):
        self.chunks = []

    def close(self):
        self.closed = True

    def __enter__(self):
        return self

    def __exit__(self, *what):
        self.close()


def answers(line):
    return ["@ok to=" + line.split(" ")[0][1:] + L]


@contextlib.contextmanager
def desk(boards, ports):
    """A manifest and the ports its consoles open."""
    was = (common.manifest.BOARDS, console.open_console_at, partner.open_partner, console.speed_for,
           console.console_path, console.suite_has_banner)
    common.manifest.BOARDS = boards
    console.open_console_at = lambda name, speed: ports[name]
    partner.open_partner = lambda name: ports[name]
    console.speed_for = lambda name, app: 115200
    console.console_path = lambda name: "port-of-" + name
    console.suite_has_banner = lambda name, app: True
    try:
        yield
    finally:
        (common.manifest.BOARDS, console.open_console_at, partner.open_partner, console.speed_for,
         console.console_path, console.suite_has_banner) = was


def board_that_asks(asked, answered):
    """A suite of one letter, 's', that prints `asked` and ends when its
    console brought it a line that begins with '@'."""
    def far(line):
        if line == "":
            return ["> "]
        if line.startswith("@"):
            answered.append(line)
            return ["  PASS  answered" + L + "  -> 1 pass, 0 fail" + L + "ALL: 1 pass, 0 fail" + L + "> "]
        return []
    port = Port(far)
    write = port.write

    def keys(data):
        if data == b"s":
            port.chunks += [c.encode() for c in ["s" + L, L + "-- [s] a letter" + L] + asked]
            return
        write(data)
    port.write = keys
    return port


def run(name, **more):
    args = types.SimpleNamespace(name=name, command="s", expect="ALL:", app=None, timeout=1.0, strict=False, json=None)
    for k, v in more.items():
        setattr(args, k, v)
    out = io.StringIO()
    with contextlib.redirect_stdout(out):
        try:
            code = console.cmd_run(args)
        except SystemExit as e:
            code = e.code
    return code, out.getvalue()


class RunBesideAPartner(unittest.TestCase):
    def test_a_line_is_passed_on_and_its_answer_comes_back(self):
        answered = []
        # Cut anywhere, as a port delivers it.
        board = board_that_asks([L + "@pi", "ng x=", "1" + L], answered)
        far = Port(answers)
        with desk({"h562": {"partner": "r2350"}, "r2350": {}}, {"h562": board, "r2350": far}):
            code, out = run("h562")
        self.assertEqual(code, 0, out)
        self.assertEqual(far.lines, ["@ping x=1"])
        self.assertEqual(answered, ["@ok to=ping"])
        self.assertIn("@ping x=1", out)
        self.assertTrue(far.closed)
        self.assertTrue(board.closed)

    def test_no_partner_in_the_manifest_changes_nothing(self):
        answered = []
        board = board_that_asks([L + "@ping" + L, "  SKIP  no partner" + L +
                                 "  -> 0 pass, 0 fail, 1 skipped" + L + "ALL: 0 pass, 0 fail, 1 skipped" + L + "> "],
                                answered)
        with desk({"h562": {}}, {"h562": board}):
            self.assertIs(partner.beside(board, "h562"), board)
            code, out = run("h562")
        self.assertEqual(answered, [])
        self.assertEqual(board.written, b"\n")            # wake()'s, and nothing after the key
        self.assertIn("1 skipped", out)

    def test_a_run_that_asks_nothing_does_not_open_the_partner(self):
        board = board_that_asks(["  PASS  x @ping" + L + "  -> 1 pass, 0 fail" + L + "ALL: 1 pass, 0 fail" + L + "> "], [])
        with desk({"h562": {"partner": "r2350"}}, {"h562": board}):   # opening it would be a KeyError
            code, out = run("h562")
        self.assertEqual(code, 0, out)

    def test_an_absent_or_silent_partner_is_answered_for(self):
        def absent():
            raise OSError("no such port")
        relay = partner.Relay(Port(), absent)
        with contextlib.redirect_stderr(io.StringIO()) as err:
            self.assertEqual(relay.answer("@ping"), "@no the partner's port does not open")
        self.assertIn("no such port", err.getvalue())
        relay = partner.Relay(Port(), Port)
        begun = time.time()
        self.assertEqual(relay.answer("@ping"), "@no the partner does not answer")
        self.assertLess(time.time() - begun, 0.9)          # before the board's own second is over

    def test_what_a_board_may_not_ask(self):
        far = Port(answers)
        relay = partner.Relay(Port(), lambda: far)
        for line in ("@vcd", "@console on=1"):
            self.assertEqual(relay.answer(line), "@no only the PC asks for this")
        self.assertTrue(relay.answer("@" + "x" * 240).startswith("@no the line is longer"))
        self.assertTrue(relay.answer("@a\ufffd").startswith("@no a character"))
        self.assertEqual(far.lines, [])
        self.assertEqual(relay.answer("@" + "x" * 239), "@ok to=" + "x" * 239)

    def test_only_the_first_column_and_whole_lines(self):
        far = Port(answers)
        board = Port(first=["x @a" + L, " @b" + L, "@c", L + "@d\r", "\n\n@e"])
        relay = partner.Relay(board, lambda: far)
        said = b""
        while board.chunks:
            said += relay.read(64)
        self.assertEqual(far.lines, ["@c", "@d"])
        self.assertTrue(said.startswith(b"x @a\r\n @b\r\n@c\r\n@d\r"))


class ThePartnersPort(unittest.TestCase):
    def test_a_late_answer_and_other_lines_are_passed_over(self):
        port = Port(lambda line: ["noise" + L, "@en", "d x" + L, "@ok a=1" + L], first=["@ok late=1" + L])
        self.assertEqual(partner.Partner(port).ask("@ping"), "@ok a=1")

    def test_a_recording_whole(self):
        body = ["$timescale 1ps $end", "#0", "0a", "#6667", "1a"]
        port = Port(lambda line: ["@ok samples=3" + L + body[0] + L, L.join(body[1:]) + L + "@end li", "nes=5" + L])
        self.assertEqual(partner.Partner(port).recording(), body)

    def test_a_recording_that_is_not_whole(self):
        for tail, why in (("@end lines=3" + L, "2 line.s. of the recording came, 3 were sent"),
                          ("@end lines=2 cut=1" + L, "cut short"),
                          ("@ok" + L, "cut short"),
                          ("", "stopped after 2")):
            port = Port(lambda line, t=tail: ["@ok samples=3" + L + "#0" + L + "0a" + L + t])
            quiet, partner.VCD_QUIET_S = partner.VCD_QUIET_S, 0.05
            try:
                with self.assertRaisesRegex(partner.Failed, why):
                    partner.Partner(port).recording()
            finally:
                partner.VCD_QUIET_S = quiet
        with self.assertRaisesRegex(partner.Failed, "nothing is recorded"):
            partner.Partner(Port(lambda line: ["@no nothing is recorded" + L])).recording()


class ByHand(unittest.TestCase):
    def hand(self, far, argv, boards=None):
        port = Port(far)
        out = io.StringIO()
        was = sys.argv
        sys.argv = ["brio", "partner"] + argv
        try:
            with desk(boards or {"h562": {"partner": "r2350"}, "r2350": {}}, {"r2350": port}), \
                    contextlib.redirect_stdout(out):
                try:
                    code = verbs.main()
                except SystemExit as e:
                    code = e.code
        finally:
            sys.argv = was
        return code, out.getvalue(), port

    def test_lines_and_their_answers(self):
        code, out, port = self.hand(answers, ["ping", "@supply x=1"])
        self.assertEqual((code, port.lines, port.closed), (0, ["@ping", "@supply x=1"], True))
        self.assertEqual(out, "@ok to=ping\n@ok to=supply\n")

    def test_a_refusal_is_the_exit_status(self):
        code, out, _ = self.hand(lambda line: ["@no such thing" + L], ["ping"])
        self.assertEqual((code, out), (1, "@no such thing\n"))

    def test_a_silent_partner(self):
        code, _, _ = self.hand(lambda line: [], ["ping"])
        self.assertIn("does not answer", str(code))

    def test_which_partner(self):
        code, _, _ = self.hand(answers, ["ping"], {"h562": {}})
        self.assertIn("no board names a partner", str(code))
        two = {"a": {"partner": "r2350"}, "b": {"partner": "r2040"}, "r2350": {}, "r2040": {}}
        code, _, _ = self.hand(answers, ["ping"], two)
        self.assertIn("several partners (r2040, r2350)", str(code))
        code, out, _ = self.hand(answers, ["ping", "--board", "r2350"], two)
        self.assertEqual((code, out), (0, "@ok to=ping\n"))

    def test_a_recording_waited_for_and_written(self):
        reports = ["@ok role=record armed=1 done=0", "@ok role=record armed=1 done=0", "@ok role=record armed=1 done=1"]

        def far(line):
            if line.startswith("@report"):
                return [reports.pop(0) + L]
            if line == "@vcd":
                return ["@ok samples=3" + L + "#0" + L + "0a" + L + "@end lines=2" + L]
            return answers(line)
        with tempfile.TemporaryDirectory() as d:
            path = os.path.join(d, "x.vcd")
            code, out, port = self.hand(far, ["record n=3", "--record", path])
            self.assertEqual(code, 0, out)
            with open(path, encoding="ascii") as f:
                self.assertEqual(f.read(), "#0\n0a\n")
            self.assertEqual(reports, [])
            self.assertEqual(port.lines[0], "@record n=3")
            # A refused line writes nothing.
            os.remove(path)
            code, _, _ = self.hand(lambda line: ["@no such thing" + L], ["record", "--record", path])
            self.assertEqual(code, 1)
            self.assertFalse(os.path.exists(path))

    def test_a_recorder_that_never_fills_gives_what_it_has(self):
        def far(line):
            if line.startswith("@report"):
                return ["@ok role=record armed=1 done=0" + L]
            if line == "@vcd":
                return ["@ok samples=3" + L + "#0" + L + "@end lines=1" + L]
            return answers(line)
        with tempfile.TemporaryDirectory() as d:
            path = os.path.join(d, "x.vcd")
            code, out, port = self.hand(far, ["--record", path, "--wait", "0.05"])
            self.assertEqual(code, 0, out)
            self.assertEqual(port.lines[-2:], ["@release role=record", "@vcd"])


if __name__ == "__main__":
    unittest.main()
