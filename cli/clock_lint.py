"""The clock lint of `brio check`: a REPORT over a stratum's headers, not
a failure. It asks one question of every function template that takes a
clock (docs/design/clock.md, "One solver, three callers"): a driver that
reads the rate of the clock it is given must either refuse a dynamic
clock at compile time or be one of that clock's users, or it keeps the
rate it read in silence once the clock moves. One line is printed per
function that reads the rate and does neither.

WHAT IS JUDGED. A function template whose template parameters name a
clock type - a type parameter called C, Clk, Clock or ending in Clock
(SysClock) - and that takes a VALUE of that type among its parameters,
named or not, by value or by reference. Templates that take no such value (a constant computed
from the type alone) and class templates are not judged.

WHAT IS A READ OF THE RATE, keyed on the clock VALUE and the type's rate
names, never on a list of reader functions: the value passed to any
call as an argument (`i2c_bus_hz(clock)`, whatever the callee is
named), the value's own members (`clock.hz()`), or a member of the type
whose name holds `hz` (`Clock::hz`, `C::pclk1_hz()`, `C::usb_hz`). Not a
read: `(void)clock`, and a FORWARD - the value handed on as the first
argument of init, power_on, regulator_on, start, delay_us, setup or
reconfigure. A forward is stripped without looking at the callee, which
is sound only because every clock-taking template is judged by itself:
the callee is a template that takes the clock too, and its own line
says whether it guards. Nothing here resolves a call to its definition.

WHAT IS A GUARD, anywhere in the body or the declaration: an assertion
of `clock_follows<` (the driver is a user the clock must list);
`static_assert(X::is_static` or a `requires X::is_static` clause (a
dynamic clock refused, with the message the assertion carries; the
negated `requires (!X::is_static)` is the opposite and no guard); a call
of a family's static-only rate helper, `tim_clock_hz(` or
`clock_hz_of(`, which refuses for it. `is_static` read inside an
`if constexpr` is NO guard: the dynamic branch is compiled and runs.
A function that refuses a dynamic clock only by spelling (`C::hz` used
where only a static type has a constant) is printed: its cure is a
static_assert with a message, not a waiver.

WAIVERS, read from the comments, each printed with its reason:
  // clock-lint: <reason>
on the line just above a template's `template <` line, or on that line,
waives that function (a reason may go on over the plain `//` lines right
below its marker, the last of them just above `template <`);
  // clock-lint-begin: <reason>
  ...
  // clock-lint-end
waives every function whose `template <` line lies between, for a group
(verbs that read the rate at each use and keep nothing). A waiver that
covers no printed function is printed as unused, and a begin with no end
as an error that waives nothing (still never fatal). The reason is for a
reader to check against the code: a waiver is a claim, not a proof.

The lint reads text and compiles nothing: a line it prints is a function
to read, and a function it does not print is not thereby proven to
follow its clock. A stratum whose clock.hpp defines no DynamicClock gets
its lines under a heading that says so. Run alone from the repository's
root with `python3 -m cli.clock_lint <stratum>...`; `brio check` runs it
after its fixtures, over the stratum and the core and IP strata it
includes, and an error of the lint's own is printed and fails nothing."""

import os
import re
import sys

from cli.census import blank, match_close

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
BRIO = os.path.join(ROOT, "brio")

TEMPLATE = re.compile(r"\btemplate\s*<")
CLOCK_PARAM = re.compile(r"\b(?:typename|class)\s+(C|Clk|Clock|\w*Clock)\b")
FORWARDS = ("init", "power_on", "regulator_on", "start", "delay_us", "setup", "reconfigure")
WAIVE_ONE = re.compile(r"//\s*clock-lint:\s*(.*\S)")
WAIVE_BEGIN = re.compile(r"//\s*clock-lint-begin:\s*(.*\S)")
WAIVE_END = re.compile(r"//\s*clock-lint-end\b")


def template_params(code, at):
    """(the parameter list's text, the offset just past its `>`) of the
    template whose `template` keyword is at `at`."""
    lt = code.index("<", at)
    depth = 0
    for i in range(lt, len(code)):
        if code[i] == "<":
            depth += 1
        elif code[i] == ">":
            depth -= 1
            if depth == 0:
                return code[lt + 1:i], i + 1
    return code[lt + 1:], len(code)


def declaration_end(code, start):
    """The offset of the `{` or `;` that ends the declaration beginning at
    `start`, at parenthesis depth zero."""
    depth = 0
    for j in range(start, len(code)):
        ch = code[j]
        if ch == "(":
            depth += 1
        elif ch == ")":
            depth -= 1
        elif ch in "{;" and depth == 0:
            return j
    return len(code)


def judge(head, body, tname):
    """(reads, guarded) of one function: `head` its declaration up to the
    body, `body` the body with its braces, `tname` the clock's type
    parameter."""
    guard = re.compile(r"clock_follows\s*<|static_assert\s*\(\s*%s\s*::\s*is_static\b|"
                       r"\brequires\b[^{;]*?(?<!!)(?<!!\s)\b%s\s*::\s*is_static\b|"
                       r"\btim_clock_hz\s*\(|\bclock_hz_of\s*\(" % (re.escape(tname), re.escape(tname)))
    guarded = bool(guard.search(body) or guard.search(head))
    pm = re.search(r"\b%s\s*(?:&&|&|\s)\s*(\w+)\s*(?:=[^,)]*)?[,)]" % re.escape(tname), head)
    pname = pm.group(1) if pm else None
    code = body
    if pname:
        fwd = re.compile(r"\b(?:%s)\s*(?:<[^;(){}]*>)?\s*\(\s*%s\b" % ("|".join(FORWARDS), re.escape(pname)))
        code = fwd.sub(" ", code)
        code = re.sub(r"\(\s*void\s*\)\s*%s\b" % re.escape(pname), " ", code)
    reads = bool(re.search(r"\b%s\s*::\s*\w*hz\w*\b" % re.escape(tname), code))
    if pname:
        reads = reads or bool(re.search(r"[(,]\s*%s\s*[,)]" % re.escape(pname), code))
        reads = reads or bool(re.search(r"\b%s\s*\.\s*\w" % re.escape(pname), code))
    return reads, guarded


def waivers(text):
    """(single, groups, errors): single maps a line number to its reason -
    the LAST line of the waiver's comment, which a reason may continue over
    the plain `//` comment lines right below its marker; groups lists
    (first line, last line, reason); errors lists (line, text) of a group
    left unterminated, which waives nothing."""
    single = {}
    groups = []
    begin = None
    lines = text.split("\n")
    n = 0
    while n < len(lines):
        line = lines[n]
        m_begin = WAIVE_BEGIN.search(line)
        m_one = None if m_begin else WAIVE_ONE.search(line)
        if WAIVE_END.search(line):
            if begin is not None:
                groups.append((begin[0], n + 1, begin[1]))
            begin = None
            n += 1
            continue
        if not (m_begin or m_one):
            n += 1
            continue
        reason = (m_begin or m_one).group(1)
        last = n
        while last + 1 < len(lines):
            cont = re.match(r"\s*//(?!/)\s*(.*\S)\s*$", lines[last + 1])
            if not cont or "clock-lint" in lines[last + 1]:
                break
            reason += " " + cont.group(1)
            last += 1
        if m_begin:
            begin = (n + 1, reason)
        else:
            single[last + 1] = reason
        n = last + 1
    errors = []
    if begin is not None:
        errors.append((begin[0], "a clock-lint-begin with no clock-lint-end: it waives nothing"))
    return single, groups, errors


def lint_source(text):
    """The verdicts on one header's text: (printed, waived, unused,
    errors), where printed is a list of (line, function), waived a list of
    (line, function, reason, group) - group the (first, last) lines of a
    group waiver or None -, unused a list of (line, reason) of the waivers
    that cover no printed function, and errors a list of (line, text) of
    the waivers the lint could not read (an unterminated group)."""
    code = blank(text)
    single, groups, errors = waivers(text)
    used_single = set()
    used_groups = set()
    printed = []
    waived = []
    for m in TEMPLATE.finditer(code):
        params, past = template_params(code, m.start())
        cm = CLOCK_PARAM.search(params)
        if not cm:
            continue
        tname = cm.group(1)
        end = declaration_end(code, past)
        if end >= len(code) or code[end] == ";":
            continue
        head = code[past:end]
        if re.match(r"\s*(?:struct|class|union|concept|using)\b", head):
            continue
        if not re.search(r"[(,]\s*(?:const\s+)?%s\b(?!\s*::)" % re.escape(tname), head):
            continue   # no value of the clock type among the parameters
        body = code[end:match_close(code, end, "{", "}")]
        names = [n for n in re.findall(r"(~?\w+)\s*\(", head)
                 if n not in ("requires", "decltype", "noexcept", "alignas", "sizeof")]
        name = names[0] if names else "?"
        reads, guarded = judge(head, body, tname)
        if not reads or guarded:
            continue
        line = code.count("\n", 0, m.start()) + 1
        reason = None
        group = None
        for wl in (line - 1, line):
            if wl in single:
                reason = single[wl]
                used_single.add(wl)
                break
        if reason is None:
            for k, (first, last, why) in enumerate(groups):
                if first < line < last:
                    reason, group = why, (first, last)
                    used_groups.add(k)
                    break
        if reason is None:
            printed.append((line, name))
        else:
            waived.append((line, name, reason, group))
    unused = [(wl, why) for wl, why in single.items() if wl not in used_single]
    unused += [(first, why) for k, (first, _, why) in enumerate(groups) if k not in used_groups]
    return printed, waived, sorted(unused), errors


def has_dynamic_clock(stratum):
    """Whether a target stratum - one with a build project of its name at
    the root - defines a DynamicClock type (its clock.hpp declares one), or
    None for any other stratum (a core, IP or service stratum, judged with
    the families that include it)."""
    path = os.path.join(BRIO, stratum, "clock.hpp")
    if not os.path.isfile(os.path.join(ROOT, stratum, "CMakeLists.txt")) or not os.path.isfile(path):
        return None
    with open(path, encoding="utf-8", errors="replace") as f:
        return re.search(r"\b(?:struct|class)\s+DynamicClock\b", blank(f.read())) is not None


def lint(strata, quiet=False):
    """Print the report of each stratum directory; return {stratum:
    (printed, waived)} counts. A stratum whose clock.hpp defines no
    DynamicClock prints its lines under a heading that says so: none of
    them can meet a round yet."""
    counts = {}
    for stratum in strata:
        d = os.path.join(BRIO, stratum)
        lines = []
        n_printed = n_waived = n_errors = 0
        for root, _, files in os.walk(d):
            for fn in sorted(files):
                if not fn.endswith(".hpp"):
                    continue
                path = os.path.join(root, fn)
                with open(path, encoding="utf-8", errors="replace") as f:
                    text = f.read()
                printed, waived, unused, errors = lint_source(text)
                rel = os.path.relpath(path, ROOT)
                for line, name in printed:
                    lines.append("  %s:%d  %s()  reads the clock's rate; asserts no clock_follows and refuses "
                                 "no dynamic clock" % (rel, line, name))
                seen_groups = set()
                for line, name, reason, group in waived:
                    if group is None:
                        lines.append("  %s:%d  %s()  waived: %s" % (rel, line, name, reason))
                    elif group not in seen_groups:
                        seen_groups.add(group)
                        names = [w[1] for w in waived if w[3] == group]
                        lines.append("  %s:%d-%d  %d function(s) waived as a group (%s): %s"
                                     % (rel, group[0], group[1], len(names),
                                        ", ".join(sorted(set(names))), reason))
                for line, reason in unused:
                    lines.append("  %s:%d  unused waiver (it covers no function the lint prints): %s"
                                 % (rel, line, reason))
                for line, what in errors:
                    lines.append("  %s:%d  ERROR in a waiver: %s" % (rel, line, what))
                n_printed += len(printed)
                n_waived += len(waived)
                n_errors += len(errors)
        counts[stratum] = (n_printed, n_waived)
        dynamic = has_dynamic_clock(stratum)
        if dynamic is False and n_printed:
            print("  %s defines no DynamicClock type: the lines below are users-to-be, none of which can "
                  "meet a round yet" % stratum)
        if not quiet:
            for ln in lines:
                print(ln)
        print("brio check: clock lint (a report) %s - %d function template(s) that read the rate of the "
              "clock they take with no clock_follows and no refusal of a dynamic clock%s; %d waived%s"
              % (stratum, n_printed, " (no dynamic clock in this stratum)" if dynamic is False else "",
                 n_waived, "; %d waiver error(s)" % n_errors if n_errors else ""))
    return counts


def main(argv):
    rest = argv[1:]
    if not rest or rest[0] in ("-h", "--help"):
        print(__doc__)
        return 0
    quiet = "--counts" in rest
    lint([r for r in rest if r != "--counts"], quiet)
    return 0


if __name__ == "__main__":
    sys.exit(main(sys.argv))
