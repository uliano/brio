"""The console protocol of the bench suites (single-char commands, the
"> " prompt, a letter's banner "-- [<key>] <title>" and its tally
"  -> N pass, M fail", the "ALL: N pass, M fail" summary, with ", L lost" when the
suite prints through a LineWriter that lost lines and ", K skipped" when
checks were skipped, the lines a suite marks "#<T ... :T>#" for the judge
to read whole (tag S a numbered stream line, read by content as well),
the typed verdicts' "<name> = <value> <unit>, bound ...",
the "!! HUNG" line a board prints after a letter that never ended and
the "!! DELIBERATE" line of a letter that ends the boot on purpose;
the "  FIGURES  " line of a letter that judges nothing and says so;
util/testbench.hpp states the grammar), the echo of the command that
opens a run, and the verbs over it: brio run, brio console, brio duo."""

import argparse
import json
import os
import re
import subprocess
import sys
import time

from cli.bench.common import *   # noqa: F401,F403
from cli.bench.partner import beside

# ---------------------------------------------------------------------------
#  console protocol (the bench suites: single-char commands, "> " prompt)
# ---------------------------------------------------------------------------

def open_console_at(name, speed):
    return serial.Serial(console_path(name), speed, timeout=0.05)


def wake(ser, limit, settle=0.4):
    """Make sure the board has stopped talking before the run is sent: a
    newline, then every byte the board says is read and thrown away, until
    it says nothing for `settle` seconds. What it said is never judged,
    and whether it ended on the prompt is not asked: a probe's serial
    bridge may hold the first part of what a board printed while no host
    had the port open and drop the rest - the STM32H5 boards' DAPLink kept
    the first 512 bytes of a boot's menu and lost the prompt after them -
    so a board idle at its prompt can look cut off mid-line. The run's
    opening (run_opening()) is what keeps an earlier run out of the
    verdict: a board still inside a run that is quiet for longer than
    `settle` answers the key only after that run's tail and its prompt,
    and only what follows the echo is read. Bounded by `limit` seconds: a
    board that never stops talking is not sent the run. Returns what was
    heard."""
    ser.reset_input_buffer()
    ser.write(b"\n")
    ser.flush()
    heard = ""
    start = time.time()
    quiet_from = start
    while True:
        chunk = ser.read(256)
        now = time.time()
        if chunk:
            heard += chunk.decode("ascii", "replace")
            quiet_from = now
        elif now - quiet_from >= settle:
            return heard
        if now - start >= limit:
            die("the board was still printing after %.0f s, never silent for %.1f s: not "
                "idle, so the command was not sent (%d byte(s) heard)"
                % (limit, settle, len(heard)))


def at_prompt(text):
    """Whether the text ends on the prompt standing alone on its line - the
    suite's "> " after a tally or a menu - and not on a "> " that ends
    other text: a single letter's "  -> " cut by a read boundary before
    its numbers is the case this refuses."""
    if not text.endswith(PROMPT):
        return False
    return PROMPT_LINE_RE.fullmatch(text[text.rfind("\n") + 1:]) is not None


def opening_re(command):
    """The line that opens a run of `command`: every suite's main loop
    echoes the key it read on a line of its own, right after the prompt it
    was waiting at - so the line is the prompt, zero or more times, then
    the command's first character (or the whole command), then the line's
    end. A line console's command is sent with the line end that makes it
    a line (`$'UPTIME\\n'`), and the console echoes the line without it,
    then its own CR LF: the whole command is matched without its trailing
    CR and LF."""
    first = re.escape(command[:1])
    whole = re.escape(command.rstrip("\r\n") or command)
    return re.compile(r"(?m)^\r?(?:> )*(?:%s|%s)\r?\n" % (whole, first))


def run_opening(text, command):
    """Where the run of `command` starts in a capture: the offset just past
    its opening line (opening_re), or None when the capture holds none.
    Whatever comes before it is an earlier run's tail, never this run's.
    An empty command opens at the capture's first byte."""
    if not command:
        return 0
    m = opening_re(command).search(text)
    return None if m is None else m.end()


def ended_on_purpose(run):
    """Whether the run holds a letter's deliberate end
    (TestBench::deliberate_end()) on a whole line: the letter ended the
    boot for good - a stop the desk resets, a halt for a probe - and the
    board says nothing more in it, so no prompt is coming. A leg's
    declaration (", resumed at the next boot") is not one: the next boot
    goes on."""
    for line in run.split("\n")[:-1]:
        m = DELIBERATE_RE.match(line.strip())
        if m and m.group(2) is None:
            return True
    return False


# How long a run that declared a deliberate end must stay silent before
# the capture ends without a prompt: a second, the "!! DELIBERATE" line's
# drain plus what a board that came back from the halt or the stop prints
# (a FAIL, a tally, the prompt) arriving well inside it.
DELIBERATE_QUIET_S = 1.0


def capture(ser, marker, timeout, echo=True, command=""):
    """Read until the run of `command` has opened (run_opening()), the
    marker has been seen after that opening, AND the prompt is back alone
    on its line (at_prompt), or the time-out. A letter of the run that
    declared a deliberate end (ended_on_purpose()) promised that the board
    prints no prompt in this boot, so after that line the capture ends at
    the prompt all the same, or after DELIBERATE_QUIET_S of silence, or at
    the time-out, and counts as complete: it READS PAST THE END, so a
    board that came back from the halt or the stop it declared and printed
    a FAIL, a tally or the prompt has them judged. An earlier run's tail
    before the opening - its tally, its ALL: line, its prompt - neither
    shows the marker nor stops the capture. Any marker is safe, "->"
    included: a tally line is read to its end, "-> N pass, M fail", before
    the capture can stop, since the prompt only ever follows a line's
    end."""
    text = ""
    opened = run_opening(text, command)
    seen = marker == ""
    ended = False
    last_byte = time.time()
    deadline = last_byte + timeout
    while time.time() < deadline:
        chunk = ser.read(ser.in_waiting or 1)
        if not chunk:
            if ended and time.time() - last_byte >= DELIBERATE_QUIET_S:
                return text, True
            continue
        last_byte = time.time()
        piece = chunk.decode("ascii", "replace")
        text += piece
        if echo:
            sys.stdout.write(piece)
            sys.stdout.flush()
        if opened is None:
            opened = run_opening(text, command)
            if opened is None:
                continue
        if marker and marker in text[opened:]:
            seen = True
        if command == "?" and any(MENU_ALL_RE.match(ln.rstrip("\r")) for ln in text[opened:].split("\n")):
            # The help key lists the image's keys and runs nothing: the
            # menu's all-key line is its end, whatever the marker.
            seen = True
        if (seen or ended) and at_prompt(text):
            return text, True
        if unknown_key(text[opened:]) and at_prompt(text):
            # The image does not hold the key: its answer is in, and no
            # marker is coming (judge() reports it).
            return text, True
        if not ended:
            ended = ended_on_purpose(text[opened:])
    return text, ended


def unknown_key(run):
    """Whether the run's first lines answer that the image holds no such
    key: the suite's "unknown letter" line, ahead of any letter's banner."""
    for line in run.split("\n"):
        line = line.strip("\r")
        if LETTER_RE.match(line):
            return False
        if UNKNOWN_KEY_RE.match(line.lstrip("> ")):
            return True
    return False


def empty_set(run):
    """The key of an all-key the run says holds no letter in this image
    (TestBench's "!! EMPTY" line), or None."""
    for line in run.splitlines():
        m = EMPTY_SET_RE.match(line.strip())
        if m:
            return m.group(1)
    return None


def wait_prompt(ser, timeout):
    return capture(ser, "", timeout, echo=False)[1]


def send(ser, command):
    ser.write(command.encode("ascii"))
    ser.flush()


def verdict(text, marker):
    """(failures, summary line). The 'ALL:' line wins; without one, the per-test
    '-> N pass, M fail' lines are summed."""
    summary = None
    for line in text.splitlines():
        if marker and marker in line and SUMMARY_RE.search(line):
            summary = line.strip()
    if summary:
        m = SUMMARY_RE.search(summary)
        return int(m.group(2)), summary
    total_p = total_f = 0
    for m in SUMMARY_RE.finditer(text):
        total_p += int(m.group(1))
        total_f += int(m.group(2))
    if total_p or total_f:
        return total_f, "%d pass, %d fail" % (total_p, total_f)
    return 0, None


def skips(text, marker):
    """The checks the run skipped (TestBench::skip()): the summary line's
    optional last field, or the letters' tallies summed; 0 when no tally
    carries one. A skip fails nothing; the judge reports the count."""
    for line in text.splitlines():
        if marker and marker in line and SUMMARY_RE.search(line):
            m = SKIP_RE.search(line)
            return int(m.group(3)) if m else 0
    return sum(int(m.group(3)) for m in SKIP_RE.finditer(text))


def losses(text, marker):
    """The lines the run's writer lost: the summary line's optional field,
    or the letters' tallies summed - and, when no tally carries one, the
    "lost N" marks the writer wrote on the wire, summed; 0 when there is
    none (a suite printing to a transport, or a writer that lost nothing)."""
    for line in text.splitlines():
        if marker and marker in line:
            m = LOSS_RE.search(line)
            if m:
                return int(m.group(3))
    lost = sum(int(m.group(3)) for m in LOSS_RE.finditer(text))
    if lost:
        return lost
    for line in text.splitlines():
        m = LOST_MARK_RE.fullmatch(line.strip())
        if m:
            lost += int(m.group(1))
    return lost


def stream_pattern(seq):
    """The 40 letters a stream line "#<S nnn ... :S>#" carries for its
    number (util/test_round.hpp's stream_line()): 'A' + (seq * 7 + i) % 26."""
    return "".join(chr(ord("A") + (seq * 7 + i) % 26) for i in range(40))


def marked_lines(text):
    """The judge's read of the lines a suite marked "#<T ...:T>#": the
    problems found, each a string - a marked line not whole (its two tags
    unmatched, or another line's text inside it), or a count other than
    the one "#count N" announced - and the announce is owed both ways:
    marked lines with no "#count" fail (a count lost with its line would
    otherwise leave the rest unjudged), and so does a "#count" no marked
    line follows or precedes. A line of tag S is a stream line, read
    by content too: its number, three digits, and the pattern that number
    decides (stream_pattern()), the numbers 0, 1, 2... in order - so a
    byte garbled, a line lost, repeated or out of order is a problem."""
    problems = []
    whole = 0
    seen = 0
    expected = None
    next_seq = 0
    for line in text.splitlines():
        stripped = line.strip()
        m = MARK_COUNT_RE.fullmatch(stripped)
        if m:
            expected = (expected or 0) + int(m.group(1))
            continue
        if "#<" not in line and ">#" not in line:
            continue
        seen += 1
        if MARKED_RE.fullmatch(stripped) and stripped.count("#<") == 1 and stripped.count(">#") == 1:
            whole += 1
            if stripped.startswith("#<S "):
                s = STREAM_RE.fullmatch(stripped)
                if s is None or s.group(2) != stream_pattern(int(s.group(1))):
                    problems.append("stream line garbled: %r" % stripped)
                elif int(s.group(1)) != next_seq:
                    problems.append("stream line %s where %03d was due" % (s.group(1), next_seq))
                    next_seq = int(s.group(1)) + 1
                else:
                    next_seq += 1
        else:
            problems.append("marked line not whole: %r" % stripped)
    if expected is None and seen:
        problems.append("%d marked line(s) and no #count announce" % seen)
    elif expected is not None and not seen:
        problems.append("#count %d announced and no marked line" % expected)
    elif expected is not None and whole != expected:
        problems.append("%d whole marked lines, %d announced" % (whole, expected))
    return problems, whole


def typed_verdicts(text):
    """The typed verdicts of a run (TestBench::within, at_least, at_most,
    equals; and the owed-verdicts line, which has their shape), each a
    dict: the letter's title it ran under, PASS or FAIL, the name, the
    value, the unit, the bound's operator ("in", ">=", "<=", "==") with
    lo and hi (one of them None for a one-sided bound), and the margin -
    the value's distance to the bound it must not cross, negative on the
    wrong side; None for "==" ."""
    rows = []
    letter = None
    for raw in text.splitlines():
        line = raw.rstrip("\r")
        m = LETTER_RE.match(line)
        if m:
            letter = "[%s] %s" % (m.group(1), m.group(2))
            continue
        m = TYPED_RE.match(line)
        if not m:
            continue
        value = int(m.group(3))
        if m.group(5) is not None:
            op, lo, hi = "in", int(m.group(5)), int(m.group(6))
            margin = min(value - lo, hi - value)
        else:
            op, bound = m.group(7), int(m.group(8))
            lo = bound if op in (">=", "==") else None
            hi = bound if op in ("<=", "==") else None
            margin = value - bound if op == ">=" else bound - value if op == "<=" else None
        rows.append({"letter": letter, "verdict": m.group(1), "name": m.group(2),
                     "value": value, "unit": m.group(4) or "", "op": op, "lo": lo, "hi": hi,
                     "margin": margin})
    return rows


def hangs(text):
    """The "!! HUNG" lines of a run: each a dict with the letter's key and
    the verdicts it had given when the board stopped, in the boot before
    the one that printed it."""
    found = []
    for raw in text.splitlines():
        m = HANG_RE.match(raw.strip())
        if m:
            found.append({"letter": m.group(1), "verdicts": int(m.group(2))})
    return found


def open_letters(text):
    """The letters a run opened and did not close with a tally before the
    next letter or the capture's end, each a dict: the key and the title,
    the deliberate end it declared ("!! DELIBERATE ..." inside it, its
    text, or None) and whether that was a leg the next boot was to resume
    (deliberate_leg()), whether the board booted inside it (a hang report or
    the menu's all-key line after its title), whether it is the last
    letter, the capture ending inside it, and the FAIL lines it printed,
    which no tally counts. Only TestBench's banner opens a letter
    ("-- [<key>] <title>", LETTER_RE): a suite's own "-- " heading inside a
    letter is text. A letter whose resume closes it after the boot is
    closed: its tally comes after the boot, in the same capture."""
    found = []
    cur = None
    for raw in text.splitlines():
        line = raw.rstrip("\r")
        m = LETTER_RE.match(line)
        if m:
            if cur is not None:
                found.append(cur)
            cur = {"key": m.group(1), "title": m.group(2), "deliberate": None,
                   "leg": False, "booted": False, "last": False, "fails": 0}
            continue
        if cur is None:
            continue
        if TALLY_RE.match(line):
            cur = None
            continue
        m = DELIBERATE_RE.match(line.strip())
        if m:
            cur["deliberate"] = m.group(3)
            cur["leg"] = m.group(2) is not None
        elif HANG_RE.match(line.strip()) or MENU_ALL_RE.match(line):
            cur["booted"] = True
        elif FAIL_LINE_RE.match(line):
            cur["fails"] += 1
    if cur is not None:
        cur["last"] = True
        found.append(cur)
    return found


def report_open(text, name, complete=True):
    """Say what became of each letter left open, and return the failures:
    the open letters no deliberate end excuses, plus the FAIL lines every
    open letter printed, which no tally will count in this run.

    - A deliberate end (deliberate_end()) is reported and fails nothing
      of its own.
    - A deliberate leg (deliberate_leg()) promised that the next boot
      resumes the letter; in a capture that reached its prompt, a letter
      still open after one is a leg the boot did not resume (its token
      refused, or a reset that came by another way), and fails.
    - The letter a capture that timed out (`complete` False) ends inside
      is reported as the time-out it is - with no boot after its title,
      or after a deliberate leg whose resumed half had not closed it: the
      board was still inside it, or stopped there, when the verb gave up,
      not a reset.
    - Any other letter with no tally: the board booted inside it (a hang
      report or the menu after its title), or went on to another letter or
      back to the prompt without its tally - it reset, stopped or hung
      there."""
    failures = 0
    for o in open_letters(text):
        letter = "[%s] '%s'" % (o["key"], o["title"])
        if o["deliberate"] is not None and not o["leg"]:
            where = "booted inside" if o["booted"] else "has no tally for"
            print("bench: board %s %s letter %s, a deliberate end: %s"
                  % (name, where, letter, o["deliberate"]))
        elif o["leg"] and o["last"] and not complete:
            print("bench: board %s: the capture timed out inside letter %s, after a "
                  "deliberate leg (%s) and before its tally" % (name, letter, o["deliberate"]))
            failures += 1
        elif o["leg"]:
            print("bench: board %s: letter %s declared a leg the next boot resumes (%s), "
                  "and no resumed half closed it" % (name, letter, o["deliberate"]))
            failures += 1
        elif o["last"] and not complete and not o["booted"]:
            print("bench: board %s: the capture timed out inside letter %s, before "
                  "its tally" % (name, letter))
            failures += 1
        elif o["booted"]:
            print("bench: board %s booted inside letter %s: it reset there" % (name, letter))
            failures += 1
        else:
            print("bench: board %s has no tally for letter %s: it reset, stopped or "
                  "hung there" % (name, letter))
            failures += 1
        if o["fails"]:
            print("bench: letter %s printed %d FAIL line(s) before it ended"
                  % (letter, o["fails"]))
            failures += o["fails"]
    return failures


def bound_text(row):
    if row["op"] == "in":
        return "[%d, %d]" % (row["lo"], row["hi"])
    return "%s %d" % (row["op"], row["lo"] if row["op"] in (">=", "==") else row["hi"])


def print_typed(rows):
    """The typed verdicts as a table: verdict, value and unit, bound,
    margin, name, grouped under their letter."""
    if not rows:
        return
    print("bench: %d typed verdict(s), %d failed"
          % (len(rows), sum(1 for r in rows if r["verdict"] == "FAIL")))
    letter = object()
    for r in rows:
        if r["letter"] != letter:
            letter = r["letter"]
            print("  -- %s" % (letter or "(before any letter)"))
        value = "%d%s" % (r["value"], " " + r["unit"] if r["unit"] else "")
        margin = "" if r["margin"] is None else "margin %d" % r["margin"]
        print("    %s  %-18s %-26s %-14s %s" % (r["verdict"], value, bound_text(r), margin, r["name"]))


def write_result(path, name, command, text, complete, exit_code=0, said="pass", counts=None):
    """The run's result as JSON at `path`: the board, the command, whether
    the capture ended on its marker and prompt, why the key ran no letter
    when it ran none ("ran_nothing"), the summary's counts, the
    typed verdicts and the hang reports, all read from the run of the
    command alone (run_opening(); "opened" false when the capture holds no
    echo of it, and then nothing was read) - and THE VERB'S VERDICT: "exit",
    the verb's exit status (0 only for a run it passed), "verdict", its last
    words ("pass" for a pass), and "fail", every failure the judge counted
    (`counts`, filled by judge() or timed_out(): the suite's own, the FAIL
    lines and letters no tally closed, the letters that judged nothing, the
    marked-line problems, the lines lost under --strict) - the summary's
    own count when the judge stopped before counting (no run seen, an
    unknown key, a board that never fell silent), and never 0 beside a
    non-zero "exit": a run the verb failed counts one failure at least.
    "suite_fail" carries the summary's own count in every case."""
    at = run_opening(text, command)
    opened = at is not None
    text = text[at:] if opened else ""
    fails, summary = verdict(text, "ALL:")
    nothing = None
    if opened and unknown_key(text):
        nothing = "unknown key"
    elif opened and empty_set(text) is not None:
        nothing = "empty set"
    elif opened and command == "?":
        nothing = "menu"
    result = {
        "board": name, "command": command, "complete": complete, "opened": opened,
        "summary": summary,
        # Why the key ran no letter, when it ran none: "unknown key" (the
        # image does not hold it), "empty set" (its all-key holds no letter
        # in this image) or "menu" ('?' lists the keys); null otherwise.
        "ran_nothing": nothing,
        "exit": exit_code, "verdict": said,
        "fail": max(sum(counts.values()) if counts else fails, 1 if exit_code else 0),
        "suite_fail": fails,
        "skipped": skips(text, "ALL:"), "lost": losses(text, "ALL:"),
        "typed": typed_verdicts(text), "hangs": hangs(text),
        "open_letters": open_letters(text), "empty_letters": empty_letters(text),
    }
    with open(path, "w", encoding="ascii") as f:
        json.dump(result, f, indent=1)
        f.write("\n")
    print("bench: result written to %s" % path)


def report_hangs(text, name):
    for h in hangs(text):
        print("bench: board %s booted after a hang: letter %s stopped after %d verdict(s)"
              % (name, h["letter"], h["verdicts"]))


def empty_letters(text):
    """The letters a run closed with a tally that counts nothing - no pass,
    no fail, no skip - and that never said they judge nothing
    (TestBench::figures_only(), its "  FIGURES  " line): each as "[<key>]
    '<title>'", or None for a letter no banner opened (a suite without
    TestBench, whose letters the tallies alone delimit). A letter runs from
    its banner, or from the tally before it, to its own tally."""
    found = []
    title = None
    figures = False
    for raw in text.splitlines():
        line = raw.rstrip("\r")
        m = LETTER_RE.match(line)
        if m:
            title = "[%s] '%s'" % (m.group(1), m.group(2))
            figures = False
            continue
        if FIGURES_RE.match(line):
            figures = True
            continue
        if TALLY_RE.match(line):
            if EMPTY_TALLY_RE.match(line) and not figures:
                found.append(title)
            title = None
            figures = False
    return found


def report_empty(text, name):
    """Say which letters judged nothing (empty_letters()) and return how
    many: each is a failure, since a letter that prints where its verdict
    belongs passes whatever the board did."""
    found = empty_letters(text)
    for title in found:
        print("bench: board %s: letter %s closed with no verdict and no skip, and did not "
              "declare that it judges nothing (figures_only())"
              % (name, title or "(no banner)"))
    return len(found)


def suite_has_banner(name, app):
    """Whether the app on the board opens every letter it runs with
    TestBench's banner: every test suite and bench (test_*, bench_*) but
    the seven of NO_TESTBENCH_SUITES; an instrument's console (a peer, a
    console app) runs no letters. The app is the one --app names, else the
    one `brio flash` last wrote to the board; a board whose app the verb
    cannot name is held to the banner."""
    app = app or state_read().get(name)
    if not app:
        return True
    base = re.sub(r"-[0-9]+$", "", app)
    return re.match(r"(test|bench)_", base) is not None and base not in NO_TESTBENCH_SUITES


def run_part(text, command, name):
    """The part of a capture that is the run of `command`: what follows its
    opening (run_opening()), or None when the capture holds no opening.
    What comes before the opening, past the prompt, is an earlier run's
    tail: reported, never judged."""
    at = run_opening(text, command)
    if at is None:
        return None
    before = [ln for ln in text[:at].splitlines()[:-1] if ln.strip("\r> \t")]
    if before:
        print("bench: board %s: %d line(s) before the command's echo, an earlier run's "
              "tail, not judged" % (name, len(before)))
    return text[at:]


def no_run(name, why):
    return "board %s: no run seen: %s" % (name, why)


def judge(text, marker, strict, name, command="", banners=True, counts=None):
    """The run's verdict, over the run of `command` alone (run_part()): the
    suite's own failures, the marked lines read whole, and - under
    --strict - the lines a writer lost. Dies on any.

    No run seen: a capture with no echo of the command, or - from a suite
    that opens its letters with TestBench's banner (`banners`) - with no
    banner after it, is "no run seen" in those words, never a pass; one
    whose letters open with the unkeyed banner of an image built before
    the key entered it is red too, the image named as predating this
    tree's banner and owed a reflash. The help key '?' runs no letter,
    and its answer is the menu: the menu's all-key line stands for the
    banner there. A key the image does not hold - the suite's "unknown
    letter" answer ahead of any banner - is reported as that, at once, the
    menu named as where the image's keys are read; an all-key whose set
    holds no letter in this image (TestBench's "!! EMPTY" line) is
    reported in those words, neither green nor no run seen.

    The checks the suite skipped are reported and fail nothing; so are a
    hang the board reports from its previous boot (that run already
    failed) and the typed verdicts, printed as a table. A letter the run
    opened and never closed with a tally fails it - the board booted,
    stopped or hung inside it, or a leg it declared was not resumed -
    unless the letter declared a deliberate end, which is reported; the
    FAIL lines of an open letter count either way, since no tally of this
    run counts them. A letter closed with no verdict and no skip fails it
    too, unless it declared that it judges nothing (report_empty()).
    Called on a capture that ended on its marker and the prompt; a capture
    that timed out is reported by cmd_run, in those words. A suite with no
    TestBench (seven of the AVR stratum's, util/testbench.hpp names them)
    prints no banner, so no letter of it is ever open here: it is judged
    by its tallies alone, a declared gap.

    `counts`, a dict when given, receives every failure counted, by kind,
    before the verb dies on any (write_result() reports their sum)."""
    run = run_part(text, command, name)
    if run is None:
        die(no_run(name, "the board never echoed the command '%s' on a line of its own"
                   % command))
    lines = [ln.rstrip("\r") for ln in run.splitlines()]
    if unknown_key(run):
        die("board %s: the image holds no key '%s' (its keys: `brio run %s ?`, the menu)"
            % (name, command, name))
    key = empty_set(run)
    if key is not None:
        die("board %s: key '%s' runs no letter in this image - its letters run by name or "
            "under the other key (`brio run %s ?`, the menu)" % (name, key, name))
    if banners and command == "?":
        # The help key runs no letter: what answers it is the menu, whose
        # all-key line every TestBench prints.
        if not any(MENU_ALL_RE.match(ln) for ln in lines):
            die(no_run(name, "no menu after the echo of '?'"))
    elif banners and not any(LETTER_RE.match(ln) for ln in lines):
        if any(UNKEYED_BANNER_RE.match(ln) for ln in lines):
            die("board %s: the image predates this tree's banner and must be reflashed "
                "(its letters open with \"-- <title>\", no key)" % name)
        die(no_run(name, "no letter's banner after the command's echo (a suite without "
                         "TestBench is named with --app)"))
    text = run
    report_hangs(text, name)
    print_typed(typed_verdicts(text))
    unclosed = report_open(text, name)
    empty = report_empty(text, name)
    fails, summary = verdict(text, marker)
    if summary:
        print("bench: %s" % summary)
    skipped = skips(text, marker)
    if skipped:
        print("bench: %d check(s) skipped" % skipped)
    problems, whole = marked_lines(text)
    if whole or problems:
        print("bench: %d marked line(s) read whole" % whole)
    for p in problems:
        print("bench: %s" % p)
    lost = losses(text, marker)
    if lost:
        print("bench: the writer lost %d line(s)" % lost)
    if counts is not None:
        counts.update({"suite": fails, "unclosed": unclosed, "empty": empty,
                       "marked": len(problems), "lost": lost if strict else 0})
    if fails:
        die("board %s reported %d failure(s)" % (name, fails))
    if unclosed:
        die("board %s: %d failure(s) in letters that did not end" % (name, unclosed))
    if empty:
        die("board %s: %d letter(s) judged nothing" % (name, empty))
    if problems:
        die("board %s: %d marked-line problem(s)" % (name, len(problems)))
    if strict and lost:
        die("board %s: lines lost under --strict" % name)


def timed_out(text, name, command, marker, timeout, counts=None):
    """A capture that did not end on its marker and the prompt: what the
    run printed is reported - or, with no echo of the command, that no run
    was seen - and the verb dies on the time-out, in those words. `counts`,
    as judge()'s, receives the suite's failures and the open letters'."""
    run = run_part(text, command, name)
    if run is None:
        print("bench: " + no_run(name, "the board never echoed the command '%s' on a line "
                                       "of its own" % command))
    else:
        report_hangs(run, name)
        print_typed(typed_verdicts(run))
        unclosed = report_open(run, name, complete=False)
        if counts is not None:
            counts.update({"suite": verdict(run, marker)[0], "unclosed": unclosed})
    die("timed out after %.0f s waiting for '%s' + prompt on board %s" % (timeout, marker, name))


def discard_result(args):
    """Remove the --json path's file before the verb does anything: a verb
    that dies before it writes (an unknown board, a port that will not
    open) must not leave an earlier run's result to be read as this one."""
    if args.json and os.path.exists(args.json):
        os.remove(args.json)


def cmd_run(args):
    name, command, marker = args.name, args.command, args.expect
    discard_result(args)
    speed = speed_for(name, args.app)
    print("bench: board %s console %s @ %d, command '%s'"
          % (name, console_path(name), speed, command))
    with beside(open_console_at(name, speed), name) as ser:
        woken(args, ser, name, command)
        send(ser, command)
        text, complete = capture(ser, marker, args.timeout, command=command)
    print("")
    return judged_run(args, name, command, marker, text, complete, suite_has_banner(name, args.app))


def woken(args, ser, name, command):
    """wake() for a verb that may write --json: a board that never falls
    silent ends the verb before any run, and the result file then says so
    (no run, the verb's exit and last words) rather than keeping whatever
    an earlier run left at the path."""
    try:
        wake(ser, args.timeout)
    except SystemExit as e:
        if args.json:
            write_result(args.json, name, command, "", False,
                         e.code if isinstance(e.code, int) else 1, str(e.code), {})
        raise


def judged_run(args, name, command, marker, text, complete, banners):
    """The verdict of a captured run - timed_out() for a capture that did
    not complete, judge() for one that did - and, under --json, the result
    written with that verdict once it is known: the verb's exit status, its
    last words and the failures counted. Dies as they die; 0 for a pass."""
    counts = {}
    try:
        if not complete:
            timed_out(text, name, command, marker, args.timeout, counts)
        judge(text, marker, args.strict, name, command, banners, counts)
    except SystemExit as e:
        if args.json:
            code = e.code if isinstance(e.code, int) else 1
            write_result(args.json, name, command, text, complete, code, str(e.code), counts)
        raise
    if args.json:
        write_result(args.json, name, command, text, complete, 0, "pass", counts)
    return 0


# ---------------------------------------------------------------------------
#  console / duo
# ---------------------------------------------------------------------------

def cmd_console(args):
    print("%s %d" % (console_path(args.name), speed_for(args.name, args.app)))
    return 0


def cmd_duo(args):
    """The campaign shape: an instrument peer set up by a script, then the DUT
    driven and judged.

    UNTESTED, PENDING HARDWARE: with a single board on the desk (2026-08-20)
    this path has never run. It is written to the same console protocol as
    `run`, which is exercised daily.
    """
    discard_result(args)
    dut_name, dut_cmd = split_pair(args.dut, "dut")
    ins_name, script = split_pair(args.instrument, "instrument")
    if not os.path.isfile(script):
        die("instrument script %s not found" % script)
    with open(script, encoding="ascii") as f:
        steps = [ln.strip() for ln in f
                 if ln.strip() and not ln.strip().startswith("#")]

    ins_speed = speed_for(ins_name, args.instrument_app)
    dut_speed = speed_for(dut_name, args.app)

    with open_console_at(ins_name, ins_speed) as ins:
        print("bench: instrument %s <- %s (%d step(s))" % (ins_name, script, len(steps)))
        wake(ins, args.timeout)
        for step in steps:
            send(ins, step)
            if not wait_prompt(ins, args.timeout):
                die("instrument %s did not answer step '%s'" % (ins_name, step))
        with open_console_at(dut_name, dut_speed) as dut:
            print("bench: dut %s <- '%s'" % (dut_name, dut_cmd))
            woken(args, dut, dut_name, dut_cmd)
            send(dut, dut_cmd)
            text, complete = capture(dut, args.expect, args.timeout, command=dut_cmd)
    print("")
    return judged_run(args, dut_name, dut_cmd, args.expect, text, complete,
                      suite_has_banner(dut_name, args.app))


def split_pair(text, what):
    if ":" not in text:
        die("%s argument must be <board>:<value>, got '%s'" % (what, text))
    name, value = text.split(":", 1)
    if not name or not value:
        die("%s argument must be <board>:<value>, got '%s'" % (what, text))
    return name, value


