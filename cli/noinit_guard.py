"""The noinit guard of `brio check`: every object placed in reset-surviving
storage is declared volatile, and a declaration that is not fails the
check.

WHY. An object in a `.noinit` section - the panic record, a boot-cause
mark, a suite's token - is read by the NEXT boot, a reader the compiler
does not see. A store to a plain object whose only reader is that boot is
dead to the compiler: on a path that never returns (a [[noreturn]]
function, a loop only a reset ends, a reset verb) or overwritten before
this boot reads it, gcc may delete it (it did, in two suites), and the
next boot reads what an earlier run left. A volatile object makes every
store happen, in program order (docs/design/kernel.md, section 10;
kernel/platform.hpp, panic_record()). This guard is the build-time half
of that rule: a declaration it can read, not a store it can follow.

WHAT IS READ, in the C++ sources of the paths given (`brio check` gives
kernel/ and util/ and the other shared strata, the stratum and the core
and IP strata it includes, its project's src/, boards/, experiments/ and
its compile fixtures), comments and string literals blanked first:

  - A DECLARATION whose attribute names a section that is `.noinit` or
    begins `.noinit.`, spelled `section` or `__section__`, in
    `[[gnu::...]]` or `__attribute__((...))`. The statement is read whole,
    from the end of the one before it to its own `;`, the attribute
    allowed before or after the declarator; brace-enclosed bodies and
    initializers and the attributes themselves are left out of the
    reading. It passes when `volatile` qualifies the object: the last
    `volatile` of the statement stands after its last `*` or `&` (so
    `volatile Token* p` - a plain pointer to a volatile token - does not
    pass), or the object's type is an alias this file declares with
    `using X = volatile ...;` or `typedef volatile ... X;`.
  - REFUSED OUTRIGHT, each with its reason: the `noinit` attribute in
    either spelling (WCH's gcc ignores it and the object lands in .sbss,
    which the startup code zeroes - docs/design/kernel.md, section 10);
    a `#define` whose replacement names a .noinit section (its uses are
    not visible to a reading of the text); a .noinit section named through
    anything but one string literal (a constant, two literals).
  - A WAIVER, printed with its reason and counted apart: a comment
    `// noinit-guard: <reason>` on the attribute's line, or on the line
    above the statement when that line is a comment alone (a waiver
    trailing one declaration never covers the next) - for an object
    placed in .noinit only to skip the startup's zero-fill and never read
    across a reset (a frame buffer, a ring's storage), which volatile
    would cost on a hot path for nothing.
    The reason is a claim for a reader to check: the object must hold
    nothing a later boot reads.

WHAT IT CANNOT SEE. An object reached through a pointer the linker
script places (a symbol of the script's own, declared extern), an access
through a cast that drops the qualifier, a section named in assembly, and
a store to reset-surviving storage that is not RAM: those are the code's
and a reviewer's. The robust form, not built: after the link, every
object the map places in the .noinit output section checked against the
declarations this guard passed. Run alone from the repository's root with
`python3 -m cli.noinit_guard [path...]`."""

import os
import re
import sys

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))

PROJECTS = ("avrxt", "samc21", "stm32g0", "stm32f4", "stm32h5", "stm32g4", "ch32v00x",
            "ch32vx03", "ch32x035", "rp2040", "rp2350")
TREES = ("brio", "boards", "host", "test", "experiments") + tuple(os.path.join(p, "src") for p in PROJECTS)
SUFFIXES = (".hpp", ".cpp", ".h", ".c")

SECTION = re.compile(r'\b(?:__)?section(?:__)?\s*\(\s*"(\.noinit(?:\.[^"]*)?)"\s*\)')
# Every section attribute: one the reading above did not judge is refused
# unless its argument starts with a string literal naming another section
# (a literal pasted to a macro's stringified name included).
SECTION_OTHER = re.compile(r'\b(?:__)?section(?:__)?\s*\(')
NOINIT_ATTR = re.compile(r'\bgnu::(?:__)?noinit(?:__)?\b|\b__attribute__\s*\(\((?:[^;]*?)\b(?:__)?noinit(?:__)?\b')
WAIVER = re.compile(r'//\s*noinit-guard:\s*(\S.*)$')


def digit_separator(text, i):
    """Whether the quote at `i` separates the digits of a number
    (0xB007'5EED): the word it stands in starts with a digit."""
    k = i
    while k > 0 and (text[k - 1].isalnum() or text[k - 1] in "_'"):
        k -= 1
    return k < i and text[k].isdigit()


def blank(text):
    """The text with comments blanked to spaces (newlines kept) and string
    and character literals' contents blanked, their quotes kept: offsets
    and line numbers match the original, so a match in the original text
    is code exactly when the blanked text still holds it."""
    out = []
    i = 0
    n = len(text)
    while i < n:
        c = text[i]
        if text.startswith("//", i):
            j = text.find("\n", i)
            j = n if j < 0 else j
            out.append(" " * (j - i))
            i = j
        elif text.startswith("/*", i):
            j = text.find("*/", i + 2)
            j = n if j < 0 else j + 2
            out.append(re.sub(r"[^\n]", " ", text[i:j]))
            i = j
        elif c == "'" and digit_separator(text, i):
            out.append(c)
            i += 1
        elif c == '"' or c == "'":
            j = i + 1
            while j < n and text[j] != c:
                j += 2 if text[j] == "\\" else 1
            j = min(j + 1, n)
            out.append(c + re.sub(r"[^\n]", " ", text[i + 1:j - 1]) + (c if j - 1 > i else ""))
            i = j
        else:
            out.append(c)
            i += 1
    return "".join(out)


def blank_preprocessor(code):
    """The blanked code with every preprocessor directive (and its
    continuation lines) blanked too; and the list of (start, end) offsets
    of those directives."""
    out = list(code)
    spans = []
    i = 0
    n = len(code)
    while i < n:
        j = code.find("\n", i)
        j = n if j < 0 else j
        if code[i:j].lstrip().startswith("#"):
            start = i
            while j < n and code[i:j].rstrip().endswith("\\"):
                i = j + 1
                j = code.find("\n", i)
                j = n if j < 0 else j
            spans.append((start, j))
            for k in range(start, j):
                if out[k] != "\n":
                    out[k] = " "
        i = j + 1
    return "".join(out), spans


def strip_groups(text):
    """The text with every brace-enclosed group, every `[[...]]` and every
    `__attribute__((...))` removed, and everything from an `=` at depth 0
    on: what is left names the object's type and declarator."""
    text = re.sub(r"\[\[.*?\]\]", " ", text, flags=re.S)
    while True:
        m = re.search(r"__attribute__\s*\(\(", text)
        if not m:
            break
        depth = 0
        k = m.end() - 2
        while k < len(text):
            if text[k] == "(":
                depth += 1
            elif text[k] == ")":
                depth -= 1
                if depth == 0:
                    break
            k += 1
        text = text[:m.start()] + " " + text[k + 1:]
    out = []
    depth = 0
    for c in text:
        if c == "{":
            depth += 1
        elif c == "}":
            depth -= 1
        elif depth == 0:
            out.append(c)
    text = "".join(out)
    eq = re.search(r"(?<![=!<>])=(?!=)", text)
    return text[:eq.start()] if eq else text


def volatile_aliases(code):
    """The type aliases a file declares whose type is volatile (and not a
    pointer or a reference to one)."""
    names = set()
    for m in re.finditer(r"\busing\s+(\w+)\s*=\s*([^;]*);", code):
        if is_volatile(m.group(2)):
            names.add(m.group(1))
    for m in re.finditer(r"\btypedef\b([^;]*?)\b(\w+)\s*;", code):
        if is_volatile(m.group(1)):
            names.add(m.group(2))
    return names


def is_volatile(head, aliases=()):
    """Whether a declaration's head (strip_groups()) declares a volatile
    object: its last `volatile` after its last `*` or `&`, or its type an
    alias in `aliases` with no `*` or `&` after it."""
    last_ptr = max(head.rfind("*"), head.rfind("&"))
    for m in re.finditer(r"\bvolatile\b", head):
        if m.start() > last_ptr:
            return True
    for m in re.finditer(r"\b\w+\b", head):
        if m.group(0) in aliases and m.start() > last_ptr:
            return True
    return False


def statement(code, at):
    """The (start, end) of the statement holding offset `at`: from just
    after the `;`, `{` or `}` before it to the `;` that ends it at brace
    depth 0."""
    start = max(code.rfind(";", 0, at), code.rfind("{", 0, at), code.rfind("}", 0, at)) + 1
    depth = 0
    k = at
    while k < len(code):
        c = code[k]
        if c == "{":
            depth += 1
        elif c == "}":
            depth -= 1
        elif c == ";" and depth <= 0:
            break
        k += 1
    return start, k


def in_attribute(code, at):
    """Whether offset `at` lies inside an attribute: an unclosed `[[` or
    an `__attribute__((` whose parentheses are still open."""
    if code.rfind("[[", 0, at) > code.rfind("]]", 0, at):
        return True
    c = code.rfind("__attribute__", 0, at)
    if c < 0:
        return False
    seg = code[c:at]
    return seg.count("(") > seg.count(")")


def waiver(text, lines):
    """The reason of a `// noinit-guard:` comment on any of `lines` (1-based)
    of the original text, or None."""
    all_lines = text.split("\n")
    for ln in lines:
        if 1 <= ln <= len(all_lines):
            m = WAIVER.search(all_lines[ln - 1])
            if m:
                return m.group(1).strip()
    return None


def lint_source(text):
    """The verdicts on one file's text: a list of (line, what, verdict,
    detail), verdict one of "volatile", "waived" (detail: the reason) and
    "refused" (detail: why)."""
    code = blank(text)
    code_lines = code.split("\n")
    nopp, directives = blank_preprocessor(code)
    aliases = volatile_aliases(nopp)
    found = []

    def line_of(at):
        return text.count("\n", 0, at) + 1

    def in_directive(at):
        return any(a <= at < b for a, b in directives)

    for m in NOINIT_ATTR.finditer(code):
        found.append((line_of(m.start()), "noinit attribute", "refused",
                      "the noinit attribute: WCH's gcc ignores it and the object lands in .sbss, which "
                      "the startup code zeroes - place it with section(\".noinit\") and declare it volatile"))
    judged = set()
    for m in SECTION.finditer(text):
        # A match inside a comment or a string is blanked in `code`.
        if not code[m.start():m.end()].lstrip("_").startswith("section") or not in_attribute(code, m.start()):
            continue
        judged.add(m.start())
        line = line_of(m.start())
        if in_directive(m.start()):
            found.append((line, m.group(1), "refused",
                          "a macro carrying the attribute: its uses cannot be read - write the attribute "
                          "at each declaration"))
            continue
        start, end = statement(nopp, m.start())
        head = strip_groups(nopp[start:end])
        first = line_of(start + len(nopp[start:end]) - len(nopp[start:end].lstrip()))
        # The line above counts only when it holds no code - a comment
        # alone: a waiver trailing the declaration above is that one's.
        above = [first - 1] if first >= 2 and not code_lines[first - 2].strip() else []
        reason = waiver(text, sorted({line, *above}))
        if is_volatile(head, aliases):
            found.append((line, m.group(1), "volatile", " ".join(head.split())))
        elif reason is not None:
            found.append((line, m.group(1), "waived", reason))
        else:
            found.append((line, m.group(1), "refused", "not volatile: " + " ".join(head.split())))
    for m in SECTION_OTHER.finditer(code):
        if m.start() in judged or not in_attribute(code, m.start()):
            continue
        # The argument, up to its closing parenthesis, in the original text.
        depth = 0
        k = m.end() - 1
        while k < len(code):
            if code[k] == "(":
                depth += 1
            elif code[k] == ")":
                depth -= 1
                if depth == 0:
                    break
            k += 1
        arg = text[m.end():k].strip()
        first = re.match(r'"([^"]*)"', arg)
        if first is None or first.group(1) == ".noinit" or first.group(1).startswith(".noinit."):
            found.append((line_of(m.start()), "section", "refused",
                          "a section named through something other than one string literal: the guard "
                          "cannot tell whether it is .noinit - spell it as one literal"))
    found.sort()
    return found


def files(paths):
    for p in paths:
        if os.path.isfile(p):
            yield p
            continue
        for root, dirs, names in os.walk(p):
            dirs[:] = sorted(d for d in dirs if d not in ("build-cmake", "__pycache__"))
            for fn in sorted(names):
                if fn.endswith(SUFFIXES):
                    yield os.path.join(root, fn)


def guard(paths=None):
    """Judge every file under `paths` (the tree's sources when None);
    print one line per refused declaration and per waiver, and a summary
    line; return 0 when nothing is refused, 1 otherwise."""
    if paths is None:
        paths = [os.path.join(ROOT, t) for t in TREES]
    total = 0
    refused = []
    waived = []
    for path in files(paths):
        with open(path, encoding="utf-8", errors="replace") as f:
            text = f.read()
        for line, what, verdict, detail in lint_source(text):
            total += 1
            where = "%s:%d: %s" % (os.path.relpath(path, ROOT), line, what)
            if verdict == "refused":
                refused.append("%s - %s" % (where, detail))
            elif verdict == "waived":
                waived.append("%s - %s" % (where, detail))
    for w in waived:
        print("NOINIT guard: waived - " + w)
    for r in refused:
        print("NOINIT guard: REFUSED - " + r)
    if refused:
        print("NOINIT guard: FAILED, %d of %d declarations in reset-surviving storage refused "
              "(cli/noinit_guard.py says why each must be volatile)" % (len(refused), total))
        return 1
    print("NOINIT guard: %d declarations in reset-surviving storage, every one volatile%s"
          % (total, "" if not waived else " or waived (%d)" % len(waived)))
    return 0


def main(argv):
    rest = argv[1:]
    if rest and rest[0] in ("-h", "--help"):
        print(__doc__)
        return 0
    return guard(rest or None)


if __name__ == "__main__":
    sys.exit(main(sys.argv))
