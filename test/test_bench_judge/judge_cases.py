"""Host cases for the bench's judge (cli/bench/console.py), for the host
end of the serial suites (cli/bench/stress.py) and for the flash's end of
a declared leg (cli/bench/flash.py, cmake/end_legs.tcl): a stale tail
never judged, a line console's echo opening its command's run, a run that never opened reported as no run seen, a letter
that judges nothing failed unless it says so, a FAIL printed after a
deliberate end read and counted, the result file carrying the verb's
verdict, a source leg's stream judged on the host, the board made idle
before the send, and a declared leg ended by the flash while a hang's
record is kept. Registered with ctest by test/CMakeLists.txt; run alone
with: python3 -I test/test_bench_judge/judge_cases.py. Without pyserial
the bench's modules do not import and the cases FAIL (exit 1): a host
that cannot run them must not read as one where they passed."""

import contextlib
import io
import json
import os
import shutil
import struct
import subprocess
import sys
import tempfile
import time
import unittest

ROOT = os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
sys.path.insert(0, ROOT)

try:
    from cli.bench import console  # noqa: E402
    from cli.bench import flash  # noqa: E402
    from cli.bench import stress  # noqa: E402
except SystemExit as missing:      # the bench's modules need pyserial
    print("judge_cases: FAILED, no case run on this host: %s" % missing.code)
    sys.exit(1)

L = "\r\n"


class FakeSerial:
    """A console that answers with the chunks it was given, one per read,
    then silence."""

    def __init__(self, chunks):
        self.chunks = [c.encode("ascii") for c in chunks]
        self.written = b""

    @property
    def in_waiting(self):
        return len(self.chunks[0]) if self.chunks else 0

    def read(self, n):
        if not self.chunks:
            return b""
        return self.chunks.pop(0)

    def write(self, data):
        self.written += data

    def flush(self):
        pass

    def reset_input_buffer(self):
        pass


def judged(text, marker="ALL:", command="z", banners=True):
    """('ok' or the verb's last words, what it printed)."""
    out = io.StringIO()
    status = "ok"
    with contextlib.redirect_stdout(out):
        try:
            console.judge(text, marker, False, "B", command, banners)
        except SystemExit as e:
            status = str(e.code)
    return status, out.getvalue()


STALE_TAIL = ("  PASS  the last check of the earlier run" + L + "  -> 6 pass, 0 fail" + L + L +
              "ALL: 31 pass, 0 fail" + L + "> ")
NEW_RUN = ("z" + L + "-- [a] the first letter" + L + "  PASS  one" + L +
           "  FAIL  two" + L + "  -> 1 pass, 1 fail" + L + L + "ALL: 1 pass, 1 fail" + L + "> ")


class StaleTail(unittest.TestCase):
    def test_the_capture_does_not_stop_at_an_earlier_runs_prompt(self):
        ser = FakeSerial([STALE_TAIL, NEW_RUN])
        text, complete = console.capture(ser, "ALL:", 0.5, echo=False, command="z")
        self.assertTrue(complete)
        self.assertTrue(text.endswith(NEW_RUN))

    def test_the_earlier_tally_is_never_judged(self):
        status, said = judged(STALE_TAIL + NEW_RUN)
        self.assertIn("reported 1 failure", status)
        self.assertIn("earlier run's tail, not judged", said)
        self.assertNotIn("31 pass", said)

    def test_a_deliberate_end_completes_the_capture(self):
        # A letter that stops the board for good prints no prompt after it.
        run = ("x" + L + "-- [x] a Stop with no wake source" + L +
               "!! DELIBERATE  letter x: the board stays here until brio flash" + L)
        text, complete = console.capture(FakeSerial([run]), "fail", 0.5, echo=False, command="x")
        self.assertTrue(complete)
        status, said = judged(text, marker="fail", command="x")
        self.assertEqual(status, "ok")
        self.assertIn("a deliberate end", said)

    def test_the_capture_reads_past_a_deliberate_end(self):
        # A board that came back from the halt it declared prints a FAIL,
        # its tally and the prompt: they are read, and they fail the run.
        end = ("x" + L + "-- [x] break_here (by name)" + L +
               "!! DELIBERATE  letter x: break_here(): a halt under a probe, a fault without one" + L)
        back = ("  ... and it came back, which means neither happened" + L +
                "  FAIL  break_here() returned instead of halting or faulting" + L +
                "  -> 0 pass, 1 fail" + L + L + "> ")
        text, complete = console.capture(FakeSerial([end, back]), "fail", 2.0, echo=False, command="x")
        self.assertTrue(complete)
        self.assertTrue(text.endswith(back))
        status, said = judged(text, marker="fail", command="x")
        self.assertIn("reported 1 failure", status)

    def test_a_fail_after_a_deliberate_end_with_no_prompt_fails(self):
        run = ("x" + L + "-- [x] break_here (by name)" + L +
               "!! DELIBERATE  letter x: break_here(): a halt under a probe" + L +
               "  FAIL  break_here() returned instead of halting or faulting" + L)
        saved = console.DELIBERATE_QUIET_S
        console.DELIBERATE_QUIET_S = 0.1
        try:
            text, complete = console.capture(FakeSerial([run]), "fail", 2.0, echo=False, command="x")
        finally:
            console.DELIBERATE_QUIET_S = saved
        self.assertTrue(complete)
        status, said = judged(text, marker="fail", command="x")
        self.assertIn("failure(s) in letters that did not end", status)
        self.assertIn("printed 1 FAIL line(s)", said)

    def test_a_leg_does_not_complete_the_capture(self):
        run = ("i" + L + "-- [i] a real reset" + L +
               "!! DELIBERATE  letter i, resumed at the next boot: the leg's reset" + L)
        text, complete = console.capture(FakeSerial([run]), "fail", 0.3, echo=False, command="i")
        self.assertFalse(complete)

    def test_a_stale_tail_alone_is_no_run_seen(self):
        ser = FakeSerial([STALE_TAIL])
        text, complete = console.capture(ser, "ALL:", 0.3, echo=False, command="z")
        self.assertFalse(complete)
        out = io.StringIO()
        with contextlib.redirect_stdout(out), self.assertRaises(SystemExit) as e:
            console.timed_out(text, "B", "z", "ALL:", 0.3)
        self.assertIn("no run seen", out.getvalue())
        self.assertIn("timed out", str(e.exception.code))

    def test_the_echo_after_an_idle_prompt_opens_the_run(self):
        self.assertEqual(console.run_opening("z" + L + "-- [a] x", "z"), 3)
        self.assertEqual(console.run_opening("> > z" + L + "-- [a] x", "z"), 7)
        self.assertIsNone(console.run_opening("  -> 8 pass, 0z" + L, "z"))

    def test_a_line_consoles_echo_opens_the_run_of_its_command(self):
        # The command goes with its LF, the console echoes the line with CR LF.
        answer = L + "> UPTIME" + L + "uptime: 0:00:12.345" + L + "> "
        text, complete = console.capture(FakeSerial([answer]), "uptime:", 0.3, echo=False,
                                         command="UPTIME\n")
        self.assertTrue(complete)
        self.assertEqual(console.run_opening(text, "UPTIME\n"), text.index("uptime:"))
        self.assertEqual(judged(text, marker="uptime:", command="UPTIME\n", banners=False)[0],
                         "ok")


class NoRunSeen(unittest.TestCase):
    def test_no_echo_is_no_run_seen(self):
        status, _ = judged("ALL: 31 pass, 0 fail" + L + "> ")
        self.assertIn("no run seen", status)

    def test_a_testbench_suite_with_no_banner_after_the_echo_is_no_run_seen(self):
        status, _ = judged("z" + L + "  -> 3 pass, 0 fail" + L + L + "ALL: 3 pass, 0 fail" + L + "> ")
        self.assertIn("no run seen", status)
        self.assertIn("banner", status)

    def test_a_suite_without_testbench_is_judged_by_its_tallies(self):
        text = "z" + L + "a delay" + L + "  PASS  x" + L + "  -> 1 pass, 0 fail" + L + L + \
               "ALL: 1 pass, 0 fail" + L + "> "
        self.assertEqual(judged(text, banners=False)[0], "ok")

    def test_the_suites_without_a_banner_are_named(self):
        self.assertFalse(console.suite_has_banner("B", "test_avr_nvm-2"))
        self.assertTrue(console.suite_has_banner("B", "test_avr_spi"))
        self.assertTrue(console.suite_has_banner("B", "bench_stm32"))
        self.assertFalse(console.suite_has_banner("B", "twi_peer"))   # an instrument's console

    def test_an_older_image_is_named_and_owed_a_reflash(self):
        text = ("z" + L + "-- the first letter" + L + "  PASS  one" + L + "  -> 1 pass, 0 fail" +
                L + L + "ALL: 1 pass, 0 fail" + L + "> ")
        status, _ = judged(text)
        self.assertEqual(status, "bench: board B: the image predates this tree's banner and "
                                 "must be reflashed (its letters open with \"-- <title>\", no key)")
        self.assertNotIn("without TestBench", status)
        self.assertIn("predates this tree's banner",
                      judged(text.replace("z" + L, "a" + L, 1), command="a")[0])

    def test_a_benchmarks_own_heading_inside_a_keyed_letter_is_text(self):
        text = ("z" + L + "-- [a] rates" + L + "-- 100 kHz: 12 us" + L + "  PASS  one" + L +
                "  -> 1 pass, 0 fail" + L + L + "ALL: 1 pass, 0 fail" + L + "> ")
        self.assertEqual(judged(text)[0], "ok")

    def test_the_help_key_is_answered_by_the_menu(self):
        menu = "?" + L + "  a  the first" + L + "  z  every letter above" + L + "> "
        self.assertEqual(judged(menu, marker="", command="?")[0], "ok")
        self.assertIn("no menu", judged("?" + L + "> ", marker="", command="?")[0])


class HelpKey(unittest.TestCase):
    """'?' is answered by TestBench's menu on every suite: one rule."""

    def test_testbenchs_menu_with_letters_outside_z_answers(self):
        menu = ("?" + L + L + "test_stm32_dma - DMA + DMAMUX (RM0444 ch. 10, 11)" + L +
                "  a  the block: geometry, vectors, the boot state, refusals" + L +
                "  w  the two rungs ABOVE the ceiling, judged by nothing   (by name only, not "
                "in z)" + L + "  z  every letter above" + L + "> ")
        self.assertEqual(judged(menu, marker="", command="?")[0], "ok")

    def test_a_hand_written_menu_is_no_menu(self):
        menu = ("?" + L + "  a  the block" + L + "  w  the two rungs above that ceiling - "
                "OUTSIDE z" + L + "  z  every letter but p, q, u and w" + L + "> ")
        self.assertIn("no menu", judged(menu, marker="", command="?")[0])

    def test_brio_check_refuses_a_testbench_that_never_prints_its_menu(self):
        from cli import check
        with tempfile.TemporaryDirectory() as d:
            apps = os.path.join(d, "stm32g0", "src", "apps")
            os.makedirs(apps)
            with open(os.path.join(apps, "test_x.cpp"), "w") as f:
                f.write("TestBench<Serial, 21> bench;\nvoid banner() { print(serial, \"  z  "
                        "every letter but w\"); }\n")
            with open(os.path.join(apps, "test_y.cpp"), "w") as f:
                f.write("TestBench<Serial> bench;\nint main() { bench.menu(); }\n")
            with open(os.path.join(apps, "test_v.cpp"), "w") as f:
                f.write('void m() { print(serial, "  z  every letter above"); }\n')
            saved = check.ROOT
            check.ROOT = d
            out = io.StringIO()
            try:
                with contextlib.redirect_stdout(out):
                    status = check.banner_guard()
            finally:
                check.ROOT = saved
        said = out.getvalue()
        self.assertEqual(status, 1)
        self.assertIn("test_x.cpp holds a TestBench and never calls its menu()", said)
        self.assertNotIn("test_y.cpp", said)
        self.assertIn("test_v.cpp:1 prints \"every letter above\"", said)


class JudgesNothing(unittest.TestCase):
    def run_of(self, body):
        return ("a" + L + "-- [a] figures" + L + body + "  -> 0 pass, 0 fail" + L + L + "> ")

    def test_an_empty_tally_fails(self):
        status, said = judged(self.run_of("  a figure: 12 us" + L), marker="fail", command="a")
        self.assertIn("judged nothing", status)
        self.assertIn("[a] 'figures'", said)

    def test_a_letter_that_says_it_judges_nothing_passes(self):
        body = "  FIGURES  for a person to read" + L + "  a figure: 12 us" + L
        self.assertEqual(judged(self.run_of(body), marker="fail", command="a")[0], "ok")

    def test_a_skip_is_not_nothing(self):
        text = ("a" + L + "-- [a] x" + L + "  SKIP  no peer" + L + "  -> 0 pass, 0 fail, 1 skipped" +
                L + L + "> ")
        self.assertEqual(judged(text, marker="fail", command="a")[0], "ok")

    def test_a_suite_without_testbench_is_held_to_it_too(self):
        text = "z" + L + "a x" + L + "  -> 0 pass, 0 fail" + L + L + "ALL: 0 pass, 0 fail" + L + "> "
        self.assertIn("judged nothing", judged(text, banners=False)[0])


class ImageKeys(unittest.TestCase):
    """The keys an image answers (util/testbench.hpp): an unknown key is
    reported at once, an all-key with no letter in this image in words."""

    UNKNOWN = "y" + L + "unknown letter (? for the menu)" + L + "> "
    EMPTY = ("z" + L + "!! EMPTY  key z runs no letter in this image" + L + "ALL: 0 pass, 0 fail" + L + L +
             "> ")

    def test_an_unknown_key_ends_the_capture_at_once(self):
        start = time.time()
        text, complete = console.capture(FakeSerial([self.UNKNOWN]), "ALL:", 5.0, echo=False, command="y")
        self.assertTrue(complete)
        self.assertLess(time.time() - start, 2.0)

    def test_an_unknown_key_is_reported_in_words(self):
        status, _ = judged(self.UNKNOWN, command="y")
        self.assertIn("holds no key 'y'", status)
        self.assertIn("brio run B ?", status)

    def test_an_empty_all_key_is_neither_green_nor_no_run_seen(self):
        status, _ = judged(self.EMPTY)
        self.assertIn("key 'z' runs no letter in this image", status)
        self.assertNotIn("no run seen", status)

    def test_the_unknown_line_inside_a_letter_is_text(self):
        run = ("z" + L + "-- [a] a" + L + "unknown letter (? for the menu)" + L + "  PASS  one" + L +
               "  -> 1 pass, 0 fail" + L + L + "ALL: 1 pass, 0 fail" + L + "> ")
        status, _ = judged(run)
        self.assertEqual(status, "ok")


class ImageKeysMore(unittest.TestCase):
    MENU = ("?" + L + "  a  the first letter" + L + "  j  peer j   (in y, not in z)" + L +
            "  z  every letter above" + L + "  y  every letter marked in y" + L + "> ")

    def test_the_help_key_completes_under_the_default_marker(self):
        text, complete = console.capture(FakeSerial([self.MENU]), "ALL:", 5.0, echo=False, command="?")
        self.assertTrue(complete)
        status, _ = judged(text, command="?")
        self.assertEqual(status, "ok")

    def test_a_suite_answering_other_words_is_held_to_the_time_out_and_refused_by_brio_check(self):
        # Other words are not the answer: the capture waits, and the banner
        # guard of `brio check` refuses a TestBench suite that prints them.
        other = "y" + L + "? for help" + L + "> "
        text, complete = console.capture(FakeSerial([other]), "ALL:", 0.3, echo=False, command="y")
        self.assertFalse(complete)
        sys.path.insert(0, ROOT)
        from cli import check
        self.assertIn("? for help", check.UNKNOWN_ANSWERS)
        self.assertIn("unknown letter", check.UNKNOWN_ANSWERS)

    def test_json_says_why_a_key_ran_nothing(self):
        for run, command, why in ((ImageKeys.UNKNOWN, "y", "unknown key"), (ImageKeys.EMPTY, "z", "empty set"),
                                  (self.MENU, "?", "menu"), (NEW_RUN, "z", None)):
            with tempfile.TemporaryDirectory() as d:
                path = os.path.join(d, "r.json")
                with contextlib.redirect_stdout(io.StringIO()):
                    console.write_result(path, "B", command, run, True)
                with open(path) as f:
                    self.assertEqual(json.load(f)["ran_nothing"], why)


class ResultCarriesTheVerdict(unittest.TestCase):
    """--json writes the verb's verdict: its exit status, its last words and
    every failure the judge counted, not the summary's count alone."""

    class Args:
        timeout = 1.0
        strict = False

        def __init__(self, path):
            self.json = path

    def result_of(self, run, command="z", marker="ALL:"):
        with tempfile.TemporaryDirectory() as d:
            path = os.path.join(d, "r.json")
            with contextlib.redirect_stdout(io.StringIO()):
                try:
                    code = console.judged_run(self.Args(path), "B", command, marker, run, True, True)
                except SystemExit as e:
                    code = e.code
            with open(path) as f:
                return code, json.load(f)

    def test_a_pass_writes_exit_zero(self):
        run = ("z" + L + "-- [a] one" + L + "  PASS  one" + L + "  -> 1 pass, 0 fail" + L + L +
               "ALL: 1 pass, 0 fail" + L + "> ")
        code, r = self.result_of(run)
        self.assertEqual(code, 0)
        self.assertEqual((r["exit"], r["verdict"], r["fail"]), (0, "pass", 0))

    def test_a_run_the_judge_refuses_before_counting_still_counts_a_failure(self):
        code, r = self.result_of("> ")   # no echo of the command: no run seen
        self.assertNotEqual(r["exit"], 0)
        self.assertIn("no run seen", r["verdict"])
        self.assertGreaterEqual(r["fail"], 1)

    def test_an_open_letter_is_a_failure_in_the_file(self):
        # The summary counts no fail; the letter the board never closed does.
        run = ("z" + L + "-- [a] one" + L + "  PASS  one" + L + "-- [b] two" + L + "  FAIL  two" + L +
               "  -> 0 pass, 0 fail" + L + L + "ALL: 1 pass, 0 fail" + L + "> ")
        code, r = self.result_of(run)
        self.assertNotEqual(code, 0)
        self.assertNotEqual(r["exit"], 0)
        self.assertIn("did not end", r["verdict"])
        self.assertEqual(r["suite_fail"], 0)
        self.assertGreaterEqual(r["fail"], 1)


class SourceLegs(unittest.TestCase):
    """brio stress judges a source leg's stream on the host: a wrong byte or
    a count other than the board's own fails the letter."""

    def leg(self, **kw):
        leg = {"op": "source", "mode": 3, "baud": 921600, "format": "8N1", "host_sent": 0,
               "host_got": 12000, "first_bad": None, "declined": False, "count": 12000,
               "window_ms": 600}
        leg.update(kw)
        return leg

    def test_a_whole_exact_stream_passes(self):
        self.assertEqual(stress.judge_leg(self.leg(), 921600), [])

    def test_a_short_or_wrong_stream_fails(self):
        self.assertTrue(stress.judge_leg(self.leg(host_got=11572, first_bad=5121), 921600))
        self.assertTrue(stress.judge_leg(self.leg(host_got=11572), 921600))

    def test_the_count_is_the_boards_own_when_it_says_it(self):
        # A rung whose window cannot carry the count: the board sent what fit.
        self.assertEqual(stress.judge_leg(self.leg(baud=115200, host_got=6976, board_sent=6976), 921600), [])
        self.assertTrue(stress.judge_leg(self.leg(baud=115200, host_got=5743, board_sent=6976), 921600))

    def test_a_transmitter_that_stops_and_says_so_fails(self):
        # The RP ladder's rung: a quarter second of line in a 1.5 s window,
        # the whole stream the letter's contract; the board says 2000 of 2880.
        leg = self.leg(baud=115200, count=2880, window_ms=1500, host_got=2000, board_sent=2000)
        self.assertTrue(stress.judge_leg(leg, 921600))
        self.assertEqual(stress.judge_leg(dict(leg, host_got=2880, board_sent=2880), 921600), [])

    def test_with_no_report_the_meant_count_is_judged(self):
        self.assertTrue(stress.judge_leg(self.leg(baud=115200, host_got=5000), 921600))
        self.assertEqual(stress.judge_leg(self.leg(baud=115200, host_got=6976), 921600), [])

    def test_an_echo_is_judged_where_the_letters_claim_it_exact(self):
        echo = self.leg(op="echo", baud=115200, host_sent=8000, host_got=8000)
        self.assertEqual(stress.judge_leg(echo, 921600), [])
        self.assertTrue(stress.judge_leg(dict(echo, first_bad=1287), 921600))
        self.assertTrue(stress.judge_leg(dict(echo, host_got=0), 921600))
        self.assertTrue(stress.judge_leg(dict(echo, op="burst", first_bad=5), 921600))
        # A burst the board only receives brings nothing back: no failure.
        self.assertEqual(stress.judge_leg(dict(echo, op="burst", host_got=0), 921600), [])

    def test_above_the_judged_rate_and_declined_legs_are_not_judged(self):
        self.assertIsNone(stress.judge_leg(self.leg(baud=2000000, host_got=5), 921600))
        self.assertIsNone(stress.judge_leg(self.leg(declined=True, host_got=0), 921600))
        self.assertIsNone(stress.judge_leg(self.leg(op="echo", baud=1000000, first_bad=3), 921600))
        self.assertIsNone(stress.judge_leg(self.leg(op="sink"), 921600))

    def test_the_boards_count_is_read_from_its_report_line(self):
        for line, n in (("  source at 115200: 6976 bytes in 606090 us", 6976),
                        ("  921600 baud to the host: 23040 of 23040 bytes sent (the host's tally judges them)", 23040),
                        ("  source txdma 115200 8N1: received=0 sent=12000 echoed=0 dropped=0 first_bad=0", 12000),
                        ("  source at 460800: 11520 sent", 11520)):
            found = [int(m.group(1)) for m in (r.search(line) for r in stress.BOARD_SENT_RES) if m]
            self.assertEqual(found[:1], [n], line)


class PeerProof(unittest.TestCase):
    """The proof's answer is a line no tally counts: a two-board letter whose
    body judges nothing is still caught, and a silent peer is a failure."""

    def test_a_proved_letter_that_judges_nothing_fails(self):
        run = ("y" + L + "-- [j] j" + L + "  the peer answered on the wire" + L + "  -> 0 pass, 0 fail" + L + L +
               "ALL: 0 pass, 0 fail" + L + "> ")
        status, _ = judged(run, command="y")
        self.assertIn("judged nothing", status)

    def test_a_silent_peer_fails(self):
        run = ("y" + L + "-- [j] j" + L + "  FAIL  no peer answered on the wire" + L + "  -> 0 pass, 1 fail" +
               L + L + "-- [k] k" + L + "  FAIL  no peer answered on the wire (silent earlier in this run)" + L +
               "  -> 0 pass, 1 fail" + L + L + "ALL: 0 pass, 2 fail" + L + "> ")
        status, _ = judged(run, command="y")
        self.assertIn("reported 2 failure", status)


class Idle(unittest.TestCase):
    def test_a_board_at_its_prompt_is_idle(self):
        ser = FakeSerial(["...the menu" + L + "> "])
        self.assertTrue(console.wake(ser, 1.0, settle=0.05).endswith("> "))

    def test_a_silent_board_is_idle(self):
        self.assertEqual(console.wake(FakeSerial([]), 1.0, settle=0.05), "")

    def test_a_boot_cut_by_the_bridge_is_idle(self):
        # A probe's bridge kept the first part of the boot's menu and lost
        # the prompt: the board is silent, and silence is idle.
        ser = FakeSerial(["boot: clk=PLL1" + L + "  a  the boot story" + L + "  t  the run"])
        self.assertTrue(console.wake(ser, 1.0, settle=0.05).endswith("the run"))

    def test_a_board_that_never_stops_talking_is_refused(self):
        class Chatty(FakeSerial):
            def read(self, n):
                time.sleep(0.01)
                return ("  PASS  a check of an earlier run" + L).encode("ascii")
        with self.assertRaises(SystemExit) as e:
            console.wake(Chatty([]), 0.2, settle=0.05)
        self.assertIn("not idle", str(e.exception.code))


def tiny_elf(symbols):
    """A 32-bit little-endian ELF holding a symbol table and nothing else."""
    strtab = b"\0"
    syms = struct.pack("<IIIBBH", 0, 0, 0, 0, 0, 0)
    for name, value in symbols:
        syms += struct.pack("<IIIBBH", len(strtab), value, 4, 0x21, 0, 1)
        strtab += name.encode("ascii") + b"\0"
    shstr = b"\0.symtab\0.strtab\0"
    data = syms + strtab + shstr
    shoff = 52 + len(data)
    header = (b"\x7fELF\x01\x01\x01" + bytes(9) +
              struct.pack("<HHIIIIIHHHHHH", 2, 40, 1, 0, 0, shoff, 0, 52, 0, 0, 40, 4, 3))
    sec = struct.pack("<IIIIIIIIII", *[0] * 10)
    sec += struct.pack("<IIIIIIIIII", 1, 2, 0, 0, 52, len(syms), 2, 1, 4, 16)
    sec += struct.pack("<IIIIIIIIII", 9, 3, 0, 0, 52 + len(syms), len(strtab), 0, 0, 1, 0)
    sec += struct.pack("<IIIIIIIIII", 17, 3, 0, 0, 52 + len(syms) + len(strtab), len(shstr), 0, 0,
                       1, 0)
    return header + data + sec


class StreamLines(unittest.TestCase):
    """A clock letter's numbered stream (util/test_round.hpp), judged by
    content: whole, in order, every byte the number decides."""

    def lines(self, n):
        return ["#<S %03d %s :S>#" % (i, console.stream_pattern(i)) for i in range(n)]

    def test_a_whole_stream_in_order_passes(self):
        problems, whole = console.marked_lines(L.join(["#count 3"] + self.lines(3)))
        self.assertEqual(problems, [])
        self.assertEqual(whole, 3)

    def test_a_garbled_byte_fails(self):
        lines = self.lines(3)
        lines[1] = lines[1][:12] + ("B" if lines[1][12] != "B" else "C") + lines[1][13:]
        problems, _ = console.marked_lines(L.join(["#count 3"] + lines))
        self.assertTrue(any("garbled" in p for p in problems), problems)

    def test_a_lost_line_fails(self):
        lines = self.lines(3)
        del lines[1]
        problems, _ = console.marked_lines(L.join(["#count 3"] + lines))
        self.assertTrue(any("was due" in p for p in problems), problems)
        self.assertTrue(any("announced" in p for p in problems), problems)

    def test_a_stream_with_no_count_announce_fails(self):
        # The announce lost whole (a write that dropped what the ring had
        # no room for): every stream line whole, and still a problem.
        problems, whole = console.marked_lines(L.join(self.lines(3)))
        self.assertEqual(whole, 3)
        self.assertTrue(any("no #count announce" in p for p in problems), problems)

    def test_a_count_announce_with_no_marked_line_fails(self):
        for n in (0, 3):
            problems, whole = console.marked_lines(L.join(["#count %d" % n, "  PASS  x"]))
            self.assertEqual(whole, 0)
            self.assertTrue(any("no marked line" in p for p in problems), (n, problems))

    def test_an_announce_cut_to_its_first_byte_fails(self):
        # The CH32V203's 64-byte ring after the letter's header took the
        # announce's '#' alone: the first stream line arrives doubled.
        lines = self.lines(3)
        lines[0] = "#" + lines[0]
        problems, _ = console.marked_lines(L.join(lines))
        self.assertTrue(any("not whole" in p for p in problems), problems)
        self.assertTrue(any("no #count announce" in p for p in problems), problems)


class FlashEndsLegs(unittest.TestCase):
    def test_the_record_is_found_in_the_image(self):
        with tempfile.TemporaryDirectory() as d:
            with_record = os.path.join(d, "suite.elf")
            with open(with_record, "wb") as f:
                f.write(tiny_elf([("main", 0x8000101), (flash.LETTER_CRUMB_SYMBOL, 0x20000544)]))
            without = os.path.join(d, "blink.elf")
            with open(without, "wb") as f:
                f.write(tiny_elf([("main", 0x8000101)]))
            self.assertEqual(flash.elf_symbol(with_record, flash.LETTER_CRUMB_SYMBOL), 0x20000544)
            self.assertIsNone(flash.elf_symbol(without, flash.LETTER_CRUMB_SYMBOL))
            setup = flash.end_legs_setup(with_record)
            self.assertIn('set BRIO_LETTER_CRUMB "0x20000544"', setup)
            self.assertIn('set BRIO_LETTER_CRUMB ""', flash.end_legs_setup(without))

    def test_the_panic_records_are_found_in_the_image(self):
        # One record per platform type: two on a part with a kernel per
        # core, none in an image that never names the record.
        core0 = "_ZN4brio14Rp2040PlatformILh0ENS_11BasicTickerILt1000ENS_7CoreTagILh0EEEEEE13panic_record_E"
        core1 = "_ZN4brio14Rp2040PlatformILh1ENS_11BasicTickerILt1000ENS_7CoreTagILh1EEEEEE13panic_record_E"
        with tempfile.TemporaryDirectory() as d:
            two = os.path.join(d, "multicore.elf")
            with open(two, "wb") as f:
                f.write(tiny_elf([("main", 0x10000101), (core0, 0x20002d3c), (core1, 0x20002d38),
                                  ("_ZN4brio9not_panic_record_Ex", 0x20000000)]))
            none = os.path.join(d, "blink.elf")
            with open(none, "wb") as f:
                f.write(tiny_elf([("main", 0x8000101)]))
            self.assertEqual(flash.panic_records(two), [0x20002d38, 0x20002d3c])
            self.assertEqual(flash.panic_records(none), [])
            self.assertIn('set BRIO_PANIC_RECORDS "0x20002d38 0x20002d3c"', flash.end_legs_setup(two))
            self.assertIn('set BRIO_PANIC_RECORDS ""', flash.end_legs_setup(none))

    def openocd(self):
        for path in (getattr(flash.manifest, "OPENOCD", None), shutil.which("openocd")):
            if path and os.path.isfile(path):
                return path
        return None

    READ = "proc read_memory {a w n} {return {%s}}"
    WRITE = 'proc write_memory {a w d} {echo "WRITE $a $w $d"}'
    FAILS = 'proc %s {args} {error "Failed to read memory\nat 0x20000544"}'

    def end_legs_run(self, read, write, records=""):
        """OpenOCD's exit status and what it printed, running brio_end_legs
        with its memory commands played by the procedures `read` and
        `write` and the panic records at `records`, then a command
        standing for the flash's starting reset."""
        argv = [self.openocd(), "-c", read, "-c", write,
                "-c", "set BRIO_LETTER_CRUMB 0x20000544",
                "-c", "set BRIO_PANIC_RECORDS {%s}" % records, "-f", flash.END_LEGS_TCL,
                "-c", "brio_end_legs", "-c", "echo {THE STARTING RESET}", "-c", "shutdown"]
        out = subprocess.run(argv, capture_output=True, text=True, timeout=20)
        return out.returncode, out.stdout + out.stderr

    def end_legs(self, magic_bytes):
        """What brio_end_legs writes over a record holding `magic_bytes`."""
        return self.end_legs_run(self.READ % magic_bytes, self.WRITE)[1]

    def test_a_declared_leg_is_ended_and_a_hang_is_kept(self):
        if self.openocd() is None:
            print("judge_cases: no OpenOCD on this host, the Tcl case is not run")
            return
        self.assertIn("WRITE 0x20000544 8 0 0", self.end_legs("0xde 0xb7"))
        self.assertNotIn("WRITE", self.end_legs("0xc1 0xb7"))
        self.assertNotIn("WRITE", self.end_legs("0x00 0x00"))

    def test_a_failing_read_is_reported_and_the_flash_goes_on(self):
        if self.openocd() is None:
            print("judge_cases: no OpenOCD on this host, the Tcl case is not run")
            return
        status, said = self.end_legs_run(self.FAILS % "read_memory", self.WRITE)
        self.assertEqual(status, 0, said)
        self.assertIn("brio: the letter record at 0x20000544 could not be read (Failed to read "
                      "memory at 0x20000544): a leg it declared, if any, is not ended by this "
                      "flash\n", said)
        self.assertNotIn("WRITE", said)
        self.assertIn("THE STARTING RESET", said)

    def test_every_panic_record_is_cleared(self):
        if self.openocd() is None:
            print("judge_cases: no OpenOCD on this host, the Tcl case is not run")
            return
        said = self.end_legs_run(self.READ % "0x00 0x00", self.WRITE, "0x20002d38 0x20002d3c")[1]
        self.assertIn("WRITE 0x20002d38 8 0 0", said)
        self.assertIn("WRITE 0x20002d3c 8 0 0", said)
        self.assertNotIn("WRITE 0x20000544", said)
        said = self.end_legs_run(self.READ % "0x00 0x00", self.WRITE)[1]
        self.assertNotIn("WRITE", said)

    def test_a_pending_record_is_said_before_it_is_cleared(self):
        if self.openocd() is None:
            print("judge_cases: no OpenOCD on this host, the Tcl case is not run")
            return
        said = self.end_legs_run(self.READ % "0x10 0xb2 0x02 0x5a", self.WRITE, "0x20000370")[1]
        self.assertIn("brio: a panic record was pending at 0x20000370 (code 0x02, context 0x5a): "
                      "cleared by the flash", said)
        self.assertIn("WRITE 0x20000370 8 0 0", said)
        self.assertLess(said.index("was pending"), said.index("WRITE 0x20000370"))
        said = self.end_legs_run(self.READ % "0x10 0x00 0x02 0x5a", self.WRITE, "0x20000370")[1]
        self.assertNotIn("was pending", said)
        self.assertIn("WRITE 0x20000370 8 0 0", said)
        said = self.end_legs_run(self.FAILS % "read_memory", self.WRITE, "0x20000370")[1]
        self.assertNotIn("was pending", said)
        self.assertIn("WRITE 0x20000370 8 0 0", said)

    def test_a_record_that_cannot_be_cleared_is_reported_and_the_flash_goes_on(self):
        if self.openocd() is None:
            print("judge_cases: no OpenOCD on this host, the Tcl case is not run")
            return
        status, said = self.end_legs_run(self.READ % "0x00 0x00", self.FAILS % "write_memory",
                                         "0x20000370")
        self.assertEqual(status, 0, said)
        self.assertIn("brio: the panic record at 0x20000370 could not be cleared (Failed to read "
                      "memory at 0x20000544): the new image may report a record an earlier image "
                      "left\n", said)
        self.assertIn("THE STARTING RESET", said)

    def test_a_failing_write_is_reported_and_the_flash_goes_on(self):
        if self.openocd() is None:
            print("judge_cases: no OpenOCD on this host, the Tcl case is not run")
            return
        status, said = self.end_legs_run(self.READ % "0xde 0xb7", self.FAILS % "write_memory")
        self.assertEqual(status, 0, said)
        self.assertIn("brio: the letter record at 0x20000544 held a declared leg and could not "
                      "be cleared (Failed to read memory at 0x20000544): the new image may "
                      "resume that leg\n", said)
        self.assertNotIn("ended by the flash", said)
        self.assertIn("THE STARTING RESET", said)


if __name__ == "__main__":
    unittest.main(verbosity=1)
