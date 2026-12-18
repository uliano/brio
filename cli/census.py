"""brio census verdicts [stratum|all] [--counts] - the verdict census:
read the bench suites of a stratum (every .cpp under the stratum's
project, <project>/src/apps/, with every header it includes by a quoted
path that names a file - a bare name or a relative path into another
project's src/apps/ - to any depth; and each .hpp of the stratum's own
src/apps/ that no suite of the stratum includes, read as a suite of its
own) and print, per suite and per letter, the verdicts and waits the test-letter rule of CLAUDE.md
("Definition of done for a test letter") asks about. It reads; it
changes nothing, and it compiles nothing: what it finds is a list to
read, not a verdict on the suite.

Three classes, each found by a stated heuristic:

  A  a bound with no arithmetic beside it. A verdict - verdict(), or
     a bench's within(), at_least(), at_most() - whose condition compares
     (<, <=, >, >=, or a band helper such as a suite's own within() or
     near()) against a number, or whose bounds are numbers: a decimal
     literal other than 0 and 1 (hex literals are taken for register
     values and left out), or a name defined in the suite as a constexpr
     number. An equality - ==, or a bench's equals() - states its own
     figure and is not counted. The condition is read with, one level back, the last
     assignment in the same function of each plain name it uses (`ok`,
     `in_band`), since a verdict often judges a flag computed above it.
     "Beside it" is: the comment lines on the verdict's own lines, the
     comment block right above it (up to twelve lines), the same around
     each assignment read, around a named bound's definition, and the
     definition's initializer itself. Arithmetic there is a number, an
     operator (* / + -, or "+-"; x and - with a space on each side) and
     another number, or "= <number>": a written figure, not a word like
     "about". A hex literal (a register value) is no number for this, nor
     is a number that follows a document's own reference - table,
     section, figure, chapter, note, erratum, step, revision, or a
     document number such as RM0444 or DS12992 - so "table 15-1" or
     "0x40" alone is no arithmetic.
  T  a verdict that cannot fail: a condition that is the constant true
     (`true`, `1`, `!false`, `|| true`), a name compared with itself, or
     an unsigned value compared ">= 0" (u-suffixed, or a size, count or
     elapsed reading) - the last a candidate, since the census does not
     know the type. A typed verdict is read as the comparison it makes:
     at_least(n, lo) as "n >= lo", at_most(n, hi) as "n <= hi", within()
     as both, equals(n, e) as "n == e" - so at_least(n, 0u) is one.
  W  a wait written by hand instead of through util/test_wait.hpp: a
     while loop with an empty body (a spin; "with a ruler" when its
     condition reads a clock, "with no budget" when it does not; not a
     drain, whose condition consumes - a read, a pop, a step - and which
     ends when nothing is left), a loop that counts its own turns (`--n`,
     `n--`, `n++ < N`, `turns < N` in its condition), a for loop over a
     counter to 1000 or more whose body breaks out, and a delay loop over
     a volatile counter.

A verdict or wait in a function a letter reaches through calls (by name,
in the suite's own files) belongs to that letter; one in a shared header
is printed once, with every suite and letter that reaches it; one in a
function no letter reaches by name (a table, a pointer) is read too and
printed under the letter "?". What the census cannot see, and a reader
must: a bound computed in another function or another file, a condition
the board does not control (class B of the verdict reviews), and whether
written arithmetic is right."""

import os
import re
import sys

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
STRATA = ("avrxt", "samc21", "stm32g0", "stm32f4", "stm32h5", "stm32g4", "ch32v00x", "ch32vx03",
          "ch32x035", "rp2040", "rp2350")

VERDICT_CALL = re.compile(r"(?:\b\w+\s*(?:\.|->)\s*)\b(within|at_least|at_most|equals)\s*\(|\b(verdict)\s*\(")
LETTER_CALL = re.compile(r"\b(?:second_)?letter\s*\(\s*'(.)'\s*,")
NUMBER = re.compile(r"(?<![\w.])(\d[\d']*(?:\.\d+)?)(?:[uUlLfF]*)(?![\w.'])")
ARITH = re.compile(r"\d[\d.,']*\s*(?:[*/+]|\+-|\+/-)\s*\(?\s*\d|\d[\d.,']*\s+(?:x|-)\s+\(?\s*\d|"
                   r"=\s*\d|\d\s*(?:us|ms|ns|%|ppm)?\s*/\s*\d")
# What is no number for ARITH: a hex literal, and the number a document's
# own reference carries (a table, a section, a document number).
NOT_A_NUMBER = re.compile(r"\b0[xX][0-9a-fA-F']+\b|"
                          r"(?i:\b(?:tables?|sections?|figures?|fig\.|chapters?|notes?|errat(?:um|a)|"
                          r"steps?|rev(?:ision)?\.?|items?|clause))\s*[\d][\w.\-]*|"
                          r"\b[A-Z]{2,}\d{3,}[A-Z]?\b(?:\s+[\d][\w.\-]*)?")


def has_arith(text):
    """Whether text carries written arithmetic (the help's class A), its
    register values and document references taken out first."""
    return ARITH.search(NOT_A_NUMBER.sub(" ", text)) is not None
CLOCK_WORDS = re.compile(r"now\s*\(|cycles\s*\(|ticks\s*\(|time_us|counter\s*\(|\bdeadline|\bbudget|elapsed|count\s*\(")
DRAIN_WORDS = re.compile(r"\b(?:read\w*|pop\w*|step|drain\w*|take\w*|poll\w*)\s*\(")
KEYWORDS = {"if", "while", "for", "switch", "return", "sizeof", "static_cast", "reinterpret_cast",
            "const_cast", "decltype", "alignof", "catch", "case", "do", "else"}


def project_dir(stratum):
    return os.path.join(ROOT, stratum, "src", "apps")


def blank(text):
    """The text with comments and the contents of string and character
    literals replaced by spaces, newlines kept: offsets and line numbers
    stay those of the source."""
    out = list(text)
    i, n = 0, len(text)
    while i < n:
        c = text[i]
        if text.startswith("//", i):
            j = text.find("\n", i)
            j = n if j < 0 else j
            for k in range(i, j):
                out[k] = " "
            i = j
        elif text.startswith("/*", i):
            j = text.find("*/", i + 2)
            j = n if j < 0 else j + 2
            for k in range(i, j):
                if out[k] != "\n":
                    out[k] = " "
            i = j
        elif c == '"' or (c == "'" and not (i > 0 and (text[i - 1].isalnum()))):
            # a raw string R"(...)" is left to the plain rule: the suites hold none
            j = i + 1
            while j < n and text[j] != c:
                j += 2 if text[j] == "\\" else 1
            for k in range(i + 1, min(j, n)):
                if out[k] != "\n":
                    out[k] = " "
            i = j + 1
        else:
            i += 1
    return "".join(out)


def match_close(code, start, open_ch, close_ch):
    """The offset just past the bracket that closes the one at `start`."""
    depth = 0
    for i in range(start, len(code)):
        if code[i] == open_ch:
            depth += 1
        elif code[i] == close_ch:
            depth -= 1
            if depth == 0:
                return i + 1
    return len(code)


def split_args(code, start, end):
    """The top-level comma-separated arguments of code[start:end] as
    (begin, end) offsets."""
    args, depth, begin = [], 0, start
    for i in range(start, end):
        ch = code[i]
        if ch in "([{":
            depth += 1
        elif ch in ")]}":
            depth -= 1
        elif ch == "<" and depth >= 0:
            pass
        elif ch == "," and depth == 0:
            args.append((begin, i))
            begin = i + 1
    args.append((begin, end))
    return args


class Source:
    def __init__(self, path):
        self.path = path
        rel = os.path.relpath(path, ROOT)
        self.name = rel
        with open(path, encoding="utf-8", errors="replace") as f:
            self.text = f.read()
        self.code = blank(self.text)
        self.lines = self.text.split("\n")
        self.starts = [0]
        for ln in self.lines:
            self.starts.append(self.starts[-1] + len(ln) + 1)
        self.functions = {}       # name -> list of (begin, end) of the body
        for name, body_open in function_bodies(self.code):
            body_end = match_close(self.code, body_open, "{", "}")
            self.functions.setdefault(name, []).append((body_open, body_end))
        self.constants = {}       # name -> line index of a constexpr number
        for m in re.finditer(r"\bconstexpr\s+[\w:<>]+\s+(\w+)\s*(?:=|\{)\s*([^;]*);", self.code):
            if NUMBER.search(m.group(2)):
                self.constants[m.group(1)] = (self.line_of(m.start(1)), m.group(2))
        here = os.path.dirname(path)
        self.includes = []
        for inc in re.findall(r'#include\s+"([^"]+\.hpp)"', self.text):
            target = os.path.normpath(os.path.join(here, inc))
            if os.path.isfile(target) and os.sep + os.path.join("src", "apps") + os.sep in target:
                self.includes.append(target)

    def line_of(self, offset):
        lo, hi = 0, len(self.starts) - 1
        while lo < hi:
            mid = (lo + hi + 1) // 2
            if self.starts[mid] <= offset:
                lo = mid
            else:
                hi = mid - 1
        return lo

    def comment_beside(self, first, last):
        """The comments on lines first..last and in the block right above
        first (up to twelve lines), as one string."""
        parts = []
        for i in range(first, last + 1):
            ln = self.lines[i]
            k = ln.find("//")
            if k >= 0:
                parts.append(ln[k:])
        i = first - 1
        while i >= 0 and first - i <= 12:
            s = self.lines[i].strip()
            if s.startswith("//") or s.startswith("*") or s.startswith("/*") or s.endswith("*/"):
                parts.append(s)
                i -= 1
            else:
                break
        return "\n".join(parts)

    def enclosing(self, offset):
        """The (name, begin, end) of the innermost function body around
        offset, or None."""
        best = None
        for name, bodies in self.functions.items():
            for b, e in bodies:
                if b <= offset < e and (best is None or b > best[1]):
                    best = (name, b, e)
        return best


def trailers_only(text):
    """Whether the text between a parameter list and a brace holds only
    the trailers a function may carry: const, noexcept, override, final,
    mutable, and a return type after "->"."""
    words = text.split()
    while words and words[0] in ("const", "noexcept", "override", "final", "mutable"):
        words.pop(0)
    if not words:
        return True
    rest = " ".join(words)
    return rest.startswith("->") and re.fullmatch(r"->[\w:<>,\s\*&]*", rest) is not None


def function_bodies(code):
    """(name, offset of the opening brace) of every function body and
    every lambda bound by name: a `{` whose text before it ends with a
    parenthesised list (and the trailers const, noexcept, override, a
    return type), the name the identifier before that list. A control
    statement's block (if, while, for, switch, catch) is no function."""
    found = []
    for i, ch in enumerate(code):
        if ch != "{":
            continue
        j = i - 1
        while j >= 0 and code[j] in " \t\n":
            j -= 1
        if j < 0:
            continue
        if code[j] != ")":
            # a trailer between the list and the brace
            k = code.rfind(")", max(0, i - 200), i)
            if k < 0 or not trailers_only(code[k + 1:i]):
                continue
            j = k
        depth, k = 0, j
        while k >= 0:
            if code[k] == ")":
                depth += 1
            elif code[k] == "(":
                depth -= 1
                if depth == 0:
                    break
            elif code[k] in ";{}" and depth <= 1 and code[k] != "}":
                pass
            k -= 1
        if k < 0:
            continue
        n = k - 1
        while n >= 0 and code[n] in " \t\n":
            n -= 1
        end = n + 1
        while n >= 0 and (code[n].isalnum() or code[n] == "_"):
            n -= 1
        name = code[n + 1:end]
        if not name or name in KEYWORDS or name[0].isdigit():
            continue
        found.append((name, i))
    return found


TEMPLATE_ID = re.compile(r"\b(\w+)\s*<[\w:\s,\*&']*>")
RELATIONAL = re.compile(r"<=|>=|(?<![<>\-])<(?![<=])|(?<![<>\-])>(?![>=])")
BAND_CALL = re.compile(r"\b(?:within|near|between|close\w*|in_band|approx\w*|band\w*|tolerance\w*)\s*\(")


def compared(expr):
    """The parts of an expression that a bound lives in: both operands of
    every relational comparison (<, <=, >, >=; an equality states its
    figure and is left out), each read up to the &&, ||, ?, :, comma or
    unmatched bracket that ends it, and the arguments of a band helper
    (within(), near(), between() and their kin). Template arguments are
    removed first, so static_cast<uint16_t> is no comparison."""
    e = expr
    while True:
        e2 = TEMPLATE_ID.sub(lambda m: m.group(1), e)
        if e2 == e:
            break
        e = e2
    parts = []
    for m in RELATIONAL.finditer(e):
        # the right operand
        depth, i = 0, m.end()
        while i < len(e):
            ch = e[i]
            if ch in "([":
                depth += 1
            elif ch in ")]":
                if depth == 0:
                    break
                depth -= 1
            elif depth == 0 and (e.startswith("&&", i) or e.startswith("||", i) or ch in "?:,"):
                break
            i += 1
        parts.append(e[m.end():i])
        # the left operand
        depth, j = 0, m.start() - 1
        while j >= 0:
            ch = e[j]
            if ch in ")]":
                depth += 1
            elif ch in "([":
                if depth == 0:
                    break
                depth -= 1
            elif depth == 0 and (e[max(0, j - 1):j + 1] in ("&&", "||") or ch in "?:,"):
                break
            j -= 1
        parts.append(e[j + 1:m.start()])
    for m in BAND_CALL.finditer(e):
        close = match_close(e, m.end() - 1, "(", ")")
        parts.append(e[m.end():close - 1])
    return " ; ".join(parts)


def literal_bounds(expr):
    """The decimal literals of an expression that read as bounds: not 0
    or 1, not hex, not a shift count."""
    found = []
    for m in NUMBER.finditer(expr):
        before = expr[:m.start()].rstrip()
        if before.endswith("<<") or before.endswith(">>") or before.endswith("["):
            continue
        if expr[m.start():m.start() + 2].lower() == "0x":
            continue
        value = m.group(1).replace("'", "")
        try:
            v = float(value)
        except ValueError:
            continue
        if v in (0.0, 1.0):
            continue
        found.append(m.group(1))
    return found


def cannot_fail(cond):
    c = re.sub(r"\s+", " ", cond).strip()
    while c.startswith("(") and match_close(c, 0, "(", ")") == len(c):
        c = c[1:-1].strip()
    if c in ("true", "1", "!false", "! false", "1u", "true == true"):
        return "the condition is the constant true"
    if re.search(r"\|\|\s*true\b", c) or re.search(r"\btrue\s*\|\|", c):
        return "the condition is ORed with true"
    m = re.fullmatch(r"([\w.:\[\]>-]+)\s*(==|<=|>=)\s*([\w.:\[\]>-]+)", c)
    if m and m.group(1) == m.group(3):
        return "a name compared with itself"
    if re.search(r">=\s*0[uU]+\b", c) or re.search(r"\b\w*(size|count|elapsed|bytes|took|span)\w*\s*>=\s*0\b", c):
        return "an unsigned value compared >= 0 (a candidate: the type is not checked)"
    return None


def load(path, headers):
    """The Source of a header, read once (headers caches by path)."""
    if path not in headers:
        headers[path] = Source(path)
    return headers[path]


def included(src, headers):
    """Every header src includes, to any depth, by path: those whose
    quoted path names a file under a project's src/apps/."""
    order, stack = [], list(src.includes)
    while stack:
        p = stack.pop(0)
        if p in order or p == src.path:
            continue
        order.append(p)
        stack.extend(load(p, headers).includes)
    return order


def cannot_fail_typed(kind, operands):
    """A typed verdict read as the comparison it makes (the help's T)."""
    if len(operands) < 2:
        return None
    v = operands[0]
    if kind == "at_least":
        return cannot_fail("%s >= %s" % (v, operands[1]))
    if kind == "at_most":
        return cannot_fail("%s <= %s" % (v, operands[1]))
    if kind == "equals":
        return cannot_fail("%s == %s" % (v, operands[1]))
    if kind == "within":
        low = cannot_fail("%s >= %s" % (v, operands[1]))
        high = cannot_fail("%s <= %s" % (v, operands[2])) if len(operands) > 2 else None
        if low and high:
            return low
        if low or high:
            return None   # one side cannot fail, the other can: the verdict can fail
    return None


def scan_suite(src, headers):
    """Every finding of one suite: (source, line, cls, text, letters)."""
    files = [src] + [headers[h] for h in included(src, headers)]
    letters = {}   # (source name, function name) or ('lambda', source, offset) -> list of keys
    roots = []
    for m in LETTER_CALL.finditer(src.code):
        key = src.text[m.start(1)]
        open_paren = src.code.find("(", m.start())
        close = match_close(src.code, open_paren, "(", ")")
        args = split_args(src.code, open_paren + 1, close - 1)
        if len(args) < 3:
            continue
        fa = src.code[args[2][0]:args[2][1]].strip()
        if fa.startswith("["):
            b = src.code.find("{", args[2][0])
            roots.append((key, [(src, b, match_close(src.code, b, "{", "}"))]))
        else:
            fname = re.sub(r"^&|^\w+::", "", fa).strip()
            bodies = [(f, b, e) for f in files for (b, e) in f.functions.get(fname, [])]
            roots.append((key, bodies))
    # every body a letter reaches, by name, through the suite's own files
    reach = {}     # (source name, begin) -> (source, begin, end, set of keys)
    for key, bodies in roots:
        stack = list(bodies)
        seen = set()
        while stack:
            f, b, e = stack.pop()
            if (f.name, b) in seen:
                continue
            seen.add((f.name, b))
            entry = reach.setdefault((f.name, b), (f, b, e, set()))
            entry[3].add(key)
            for cm in re.finditer(r"\b(\w+)\s*(?:<[^<>;(){}]*>)?\s*\(", f.code[b:e]):
                name = cm.group(1)
                if name in KEYWORDS:
                    continue
                for g in files:
                    for (b2, e2) in g.functions.get(name, []):
                        if not (g is f and b2 <= b < e2):
                            stack.append((g, b2, e2))
    # a body no letter reaches by name (a letter through a table, a
    # function pointer, a macro) is still read, its letter "?"; a body
    # inside one already read is not read twice
    covered = [(f, b, e) for f, b, e, _ in reach.values()]
    for f in files:
        for name, bodies in f.functions.items():
            for b, e in bodies:
                if any(g is f and gb <= b and e <= ge for g, gb, ge in covered):
                    continue
                if VERDICT_CALL.search(f.code[b:e]) or re.search(r"\bwhile\s*\(|\bfor\s*\(", f.code[b:e]):
                    if any(g is f and b <= gb and ge <= e for g, gb, ge in covered):
                        continue
                    reach[(f.name, b)] = (f, b, e, {"?"})
                    covered.append((f, b, e))
    findings = []
    for f, b, e, keys in reach.values():
        body = f.code[b:e]
        for vm in VERDICT_CALL.finditer(body):
            at = b + vm.start()
            open_paren = b + vm.end() - 1
            close = match_close(f.code, open_paren, "(", ")")
            # a definition, not a call
            after = f.code[close:close + 40].lstrip()
            if after.startswith("{") or after.startswith("const {"):
                continue
            args = split_args(f.code, open_paren + 1, close - 1)
            kind = vm.group(1) or vm.group(2)
            first, last = f.line_of(at), f.line_of(close)
            if kind == "verdict":
                if len(args) < 2:
                    continue
                cond = f.code[args[-1][0]:args[-1][1]]
            else:
                if len(args) < 3:
                    continue
                cond = " , ".join(f.code[a:z] for a, z in args[2:4 if kind == "within" else 3])
            text = re.sub(r"\s+", " ", f.text[at:close]).strip()
            if len(text) > 110:
                text = text[:107] + "..."
            if kind == "verdict":
                why = cannot_fail(cond)
            else:
                why = cannot_fail_typed(kind, [f.code[a:z].strip() for a, z in args[1:4]])
            if why:
                findings.append((f, first + 1, "T", "%s: %s" % (why, text), keys))
                continue
            if kind == "equals":
                continue   # an equality states its own figure (the help's A)
            # the bound: literals and named constants in the condition and,
            # one level back, in the last assignment of each plain name
            exprs = [(cond, first, last)]
            enclosing = f.enclosing(at)
            if enclosing:
                _, fb, _ = enclosing
                for name in set(re.findall(r"\b([A-Za-z_]\w*)\b", cond)):
                    if name in KEYWORDS or name in ("true", "false"):
                        continue
                    hits = list(re.finditer(r"\b%s\s*=(?!=)([^;]*);" % re.escape(name), f.code[fb:at]))
                    if hits:
                        h = hits[-1]
                        ab = fb + h.start()
                        exprs.append((h.group(1), f.line_of(ab), f.line_of(fb + h.end())))
            literals, named, beside = [], [], []
            for n, (expr, l0, l1) in enumerate(exprs):
                operands = expr if kind != "verdict" and n == 0 else compared(expr)
                literals += literal_bounds(operands)
                beside.append(f.comment_beside(l0, l1))
                for name in set(re.findall(r"\b([A-Za-z_]\w*)\b", operands)):
                    for g in files:
                        if name in g.constants:
                            line, init = g.constants[name]
                            named.append(name)
                            beside.append(g.comment_beside(line, line))
                            beside.append(init)
            if not literals and not named:
                continue
            if any(has_arith(s) for s in beside):
                continue
            what = ", ".join(sorted(set(literals)) + sorted(set(named)))
            findings.append((f, first + 1, "A", "bound %s, no arithmetic beside it: %s" % (what, text), keys))
        findings += hand_waits(f, b, e, keys)
    return findings


def is_do_tail(code, at):
    """Whether the `while` at `at` closes a do ... while loop: the text
    before it ends with a block that `do` opens."""
    j = at - 1
    while j >= 0 and code[j] in " \t\n":
        j -= 1
    if j < 0 or code[j] != "}":
        return False
    depth = 0
    while j >= 0:
        if code[j] == "}":
            depth += 1
        elif code[j] == "{":
            depth -= 1
            if depth == 0:
                break
        j -= 1
    return code[max(0, j - 10):j].rstrip().endswith("do")


def hand_waits(f, b, e, keys):
    found = []
    body = f.code[b:e]
    for m in re.finditer(r"\bwhile\s*\(", body):
        open_paren = b + m.end() - 1
        close = match_close(f.code, open_paren, "(", ")")
        cond = f.code[open_paren + 1:close - 1]
        rest = f.code[close:close + 20].lstrip()
        line = f.line_of(b + m.start()) + 1
        shown = re.sub(r"\s+", " ", f.text[b + m.start():close]).strip()[:100]
        if is_do_tail(f.code, b + m.start()):
            continue   # the tail of a do ... while: a loop with a body
        if rest.startswith(";") or re.match(r"\{\s*\}", rest):
            if DRAIN_WORDS.search(cond) and not CLOCK_WORDS.search(cond):
                continue   # a drain: the condition consumes, and the loop ends when nothing is left
            how = "with a ruler" if CLOCK_WORDS.search(cond) else "with no budget"
            found.append((f, line, "W", "a spin %s: %s" % (how, shown), keys))
        elif re.search(r"--\s*\w+|\w+\s*--|\w+\s*\+\+\s*<|\bturns?\s*<|\btries\s*<|\bspins?\s*<|\bloops?\s*<", cond):
            found.append((f, line, "W", "a loop counting its turns: %s" % shown, keys))
    for m in re.finditer(r"\bfor\s*\(", body):
        open_paren = b + m.end() - 1
        close = match_close(f.code, open_paren, "(", ")")
        head = f.code[open_paren + 1:close - 1]
        line = f.line_of(b + m.start()) + 1
        shown = re.sub(r"\s+", " ", f.text[b + m.start():close]).strip()[:100]
        if re.match(r"\s*volatile\b", head):
            found.append((f, line, "W", "a delay loop over a volatile counter: %s" % shown, keys))
            continue
        parts = head.split(";")
        if len(parts) != 3:
            continue
        nm = re.search(r"<=?\s*(\d[\d']*)", parts[1])
        if not nm or int(nm.group(1).replace("'", "")) < 1000:
            continue
        rest = f.code[close:].lstrip()
        if rest.startswith("{"):
            body_end = match_close(f.code, close + (len(f.code[close:]) - len(rest)), "{", "}")
            loop_body = f.code[close:body_end]
        else:
            loop_body = rest[:rest.find(";") + 1]
        if re.search(r"\bbreak\b|\breturn\b", loop_body) or CLOCK_WORDS.search(parts[1]) is None and "&&" in parts[1]:
            found.append((f, line, "W", "a loop of %s turns standing for a time: %s" % (nm.group(1), shown), keys))
    return found


def census(stratum, counts_only=False):
    apps = project_dir(stratum)
    if not os.path.isdir(apps):
        print("brio census: no apps directory %s" % apps)
        return 2
    names = sorted(os.listdir(apps))
    headers = {}
    suites = [Source(os.path.join(apps, n)) for n in names if n.endswith(".cpp")]
    reached = set()
    for s in suites:
        reached.update(included(s, headers))
    # a header of the stratum's own directory no suite here includes is
    # read as a suite of its own
    for n in names:
        p = os.path.join(apps, n)
        if n.endswith(".hpp") and p not in reached:
            suites.append(load(p, headers))
    merged = {}    # (file, line, cls, text) -> list of "suite:key"
    for s in suites:
        for f, line, cls, text, keys in scan_suite(s, headers):
            tag = "".join(sorted(keys)) if f is s else "%s:%s" % (s.name, "".join(sorted(keys)))
            merged.setdefault((f.name, line, cls, text), []).append(tag)
    totals = {"A": 0, "T": 0, "W": 0}
    by_file = {}
    for (fname, line, cls, text), tags in merged.items():
        totals[cls] += 1
        by_file.setdefault(fname, []).append((line, cls, text, tags))
    if not counts_only:
        for fname in sorted(by_file):
            print(fname)
            for line, cls, text, tags in sorted(by_file[fname]):
                print("  %5d  %s  [%s]  %s" % (line, cls, " ".join(tags), text))
    print("brio census verdicts %s: %d suite file(s), A %d (bound with no arithmetic beside it), "
          "T %d (cannot fail), W %d (wait written by hand)"
          % (stratum, len(suites), totals["A"], totals["T"], totals["W"]))
    return 0


def main(argv):
    rest = argv[1:]
    if not rest or rest[0] in ("-h", "--help"):
        print(__doc__)
        return 0
    if rest[0] != "verdicts":
        print("brio census: the one census is 'verdicts' (brio census --help)")
        return 2
    rest = rest[1:]
    counts = "--counts" in rest
    rest = [r for r in rest if r != "--counts"]
    which = rest[0] if rest else "all"
    names = STRATA if which == "all" else [which]
    status = 0
    for n in names:
        if n not in STRATA:
            print("brio census: unknown stratum %r (one of %s, all)" % (n, ", ".join(STRATA)))
            return 2
        status |= census(n, counts)
    return status


if __name__ == "__main__":
    sys.exit(main(sys.argv))
