"""The shared-word lint of `brio check`: a REPORT over a stratum's
headers, not a failure. It prints three kinds of line, the three the rule
"One writer for every shared word" asks about (docs/design/kernel.md,
section 1, and the header brio/kernel/shared.hpp):

  word  a static member, namespace variable or function-local static
        that a vector body reaches and whose declaration is none of: a
        SharedWord (Shared, SharedOf, SharedWord), an InFlight or a
        CrossCore; a ring (Ring, SkipRing, GapRing, HardwareRing) or an
        event queue (EventQueue, a member named queue); a constant
        (constexpr, or const that is not a pointer to const). A
        `volatile` word is printed too, marked so: volatile orders the
        accesses but does not name the writer.
  rmw   a read-modify-write, inside a vector body, of a register in a
        block the vector's driver does not own: a store through |=, &=
        or ^=, or "X->R = ... X->R ...", whose block is a shared one - a
        clock gate, a pad or port, power, the interrupt or system
        control - by name: RCC, PWR, EXTI, AFIO, SYSCFG, DBGMCU, FLASH,
        NVMCTRL, ICACHE, SCB, NVIC, PFIC, GPIOx, PORTx, VPORTx, PORTMUX,
        CLKCTRL, SLPCTRL, RSTCTRL, CPUINT, EVSYS, PM, MCLK, GCLK, OSCCTRL,
        OSC32KCTRL, SUPC, PAC, RESETS, PADS, IO_BANK, CLOCKS, POWMAN, SIO,
        each also with the SAM headers' _REGS suffix (MCLK_REGS, PORT_REGS)
        (an accessor of that name, rcc() or resets_hw, counts the same).
  isr-store  a store to a By::isr word (a SharedWord whose writer is the
        handler) in a function no vector body reaches: the program side
        writing a word only the handler may write.

A VECTOR BODY is a function, not constexpr, whose name either says it
is one, the drivers' naming - isr, <something>_isr, isr_body,
<something>_isr_body, tick and service - or is one an application's
vector binding calls: every name X::name() called inside an AVR ISR(...)
block, an extern "C" ..._Handler or ..._IRQHandler, a function the
interrupt attribute marks, or an RP isr_... function, in any project's
src/apps/ (the AVR's rxc, dre, pit, and the rest) - the second kind only
where the driver declares it always inlined, the drivers' mark of a
vector body; with every function of the same file it calls by name, to
any depth. A name is resolved in the body's own file only:
a word or a register reached through another file's function is not
seen, and two functions of one name in one file are both read. The
lint reads text; it compiles nothing, so a word it prints is a line to
read, and a word it does not print is not thereby proven shared
correctly."""

import os
import re
import sys

from cli.census import blank, function_bodies, match_close

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
BRIO = os.path.join(ROOT, "brio")

VECTOR_NAME = re.compile(r"^(?:isr|\w+_isr|isr_body|\w+_isr_body|tick|service)$")
# The applications' vector bindings, whose bodies call the drivers'
# vector bodies by name (an AVR ISR(), an Arm or RP handler, a function
# with the interrupt attribute).
BINDING = re.compile(r"\bISR\s*\([^)]*\)[^{;]*\{|extern\s+\"C\"[^;{]*?\b(?:\w+_(?:IRQ)?Handler|isr_\w+)\s*\([^)]*\)[^{;]*\{|"
                     r"gnu::interrupt[^;{]*?\)\s*[^;{]*\{")
APPS_GLOB = ("avrxt", "samc21", "stm32g0", "stm32f4", "stm32h5", "stm32g4", "ch32v00x", "ch32vx03", "ch32x035",
             "rp2040", "rp2350")
SAFE_TYPE = re.compile(r"\b(?:Shared|SharedOf|SharedWord|InFlight|CrossCore|Ring|SkipRing|GapRing|"
                       r"HardwareRing|EventQueue)\b")
SHARED_BLOCK = re.compile(
    r"^(?:rcc|pwr|exti|afio|syscfg|dbgmcu|flash|nvmctrl|icache|scb|nvic|pfic|gpio\w*|port[a-z]?|"
    r"vport\w*|portmux|clkctrl|slpctrl|rstctrl|cpuint|evsys|pm|mclk|gclk\w*|oscctrl|osc32kctrl|"
    r"supc|pac|resets\w*|pads\w*|io_bank\w*|iobank\w*|clocks\w*|powman\w*|sio\w*)(?:_regs)?$", re.I)
DECL = re.compile(
    r"(?m)^[ \t]*((?:\[\[[^\]]*\]\][ \t]*)*(?:static|inline)\b[^;(){}=]*?)\b([A-Za-z_]\w*)[ \t]*"
    r"(?:\[[^\]]*\][ \t]*)*(?:=[^;]*|\{[^;{}]*\})?;")
RMW_OP = re.compile(r"([A-Za-z_][\w:]*(?:\(\))?)\s*(?:->|\.)\s*([A-Za-z_][\w\.\[\]]*)\s*(\|=|&=|\^=)")
RMW_ASSIGN = re.compile(r"([A-Za-z_][\w:]*(?:\(\))?)\s*(?:->|\.)\s*([A-Za-z_][\w\.\[\]]*)\s*=(?!=)([^;]*);")


_bound_names = None


def bound_names():
    """The names the applications' vector bindings call (X::name()), read
    once from every project's src/apps/."""
    global _bound_names
    if _bound_names is None:
        found = set()
        for proj in APPS_GLOB:
            d = os.path.join(ROOT, proj, "src", "apps")
            if not os.path.isdir(d):
                continue
            for fn in os.listdir(d):
                if not fn.endswith((".cpp", ".hpp")):
                    continue
                with open(os.path.join(d, fn), encoding="utf-8", errors="replace") as f:
                    code = blank(f.read())
                for m in BINDING.finditer(code):
                    ob = m.end() - 1
                    body = code[ob:match_close(code, ob, "{", "}")]
                    found.update(re.findall(r"\b\w+\s*::\s*(\w+)\s*(?:<[^<>;(){}]*>)?\s*\(", body))
        _bound_names = found
    return _bound_names


def is_vector_name(name):
    return VECTOR_NAME.match(name) is not None or name in bound_names()


def declarations(code):
    """name -> (declaration text, offset) of every static or inline
    variable the file declares (not a function: no parenthesis)."""
    found = {}
    for m in DECL.finditer(code):
        head = m.group(1)
        if "using" in head or "typedef" in head or "friend" in head or "operator" in head:
            continue
        found.setdefault(m.group(2), (m.group(0).strip(), m.start()))
    return found


def classify(decl):
    """None when the declaration is of a kind the rule accepts, else what
    the lint calls it."""
    head = decl.split("=")[0]
    if SAFE_TYPE.search(head) or re.search(r"\bqueue\s*[;={\[]", decl):
        return None
    if re.search(r"\bconstexpr\b", head):
        return None
    if re.search(r"\bconst\b", head) and not re.search(r"\bconst\s+\w[\w:<>]*\s*\*(?!\s*const)", head):
        return None
    return "volatile" if re.search(r"\bvolatile\b", head) else "plain"


def base_name(base):
    return base.split("::")[-1].replace("()", "")


def lint_file(path):
    """(words, rmws, stores) of one header: each a list of (line, text)."""
    with open(path, encoding="utf-8", errors="replace") as f:
        text = f.read()
    code = blank(text)
    starts = [0]
    for ln in text.split("\n"):
        starts.append(starts[-1] + len(ln) + 1)

    def line_of(off):
        lo, hi = 0, len(starts) - 1
        while lo < hi:
            mid = (lo + hi + 1) // 2
            if starts[mid] <= off:
                lo = mid
            else:
                hi = mid - 1
        return lo + 1

    bodies = {}
    for name, b in function_bodies(code):
        bodies.setdefault(name, []).append((b, match_close(code, b, "{", "}")))
    classes = []   # (name, begin, end) of every class or struct body
    for m in re.finditer(r"\b(?:class|struct)\s+(?:\[\[[^\]]*\]\]\s*)?(\w+)[^;{()]*\{", code):
        ob = m.end() - 1
        classes.append((m.group(1), ob, match_close(code, ob, "{", "}")))

    def owner(off):
        """The innermost class body around an offset, or None."""
        best = None
        for c in classes:
            if c[1] < off < c[2] and (best is None or c[1] > best[1]):
                best = c
        return best

    def resolve(spans, off, qualifier):
        """The spans of `spans` a call or a name at `off` means: in the
        class the qualifier names, else in the caller's own class, else
        outside every class."""
        if qualifier:
            named = [c for c in classes if c[0] == qualifier]
            return [sp for sp in spans if any(c[1] < sp[0] < c[2] for c in named)]
        mine = owner(off)
        if mine:
            inside = [sp for sp in spans if mine[1] < sp[0] < mine[2]]
            if inside:
                return inside
        return [sp for sp in spans if owner(sp[0]) is None or (mine and owner(sp[0]) == mine)]
    roots = []
    for name, spans in bodies.items():
        if not is_vector_name(name):
            continue
        for b, e in spans:
            before = code[max(0, b - 300):b]
            if re.search(r"\bconstexpr\b[^;{}]*$", before):
                continue
            # a name an application's binding calls is a vector body only
            # where the driver exposes it as one: always inlined
            if not VECTOR_NAME.match(name) and not re.search(r"always_inline[^;{}]*$", before):
                continue
            roots.append((name, b, e))
    if not roots and "By::isr" not in code:
        return [], [], []
    decls = {}
    for name, (text_, off) in declarations(code).items():
        pass
    all_decls = {}
    for m in DECL.finditer(code):
        head = m.group(1)
        if "using" in head or "typedef" in head or "friend" in head or "operator" in head:
            continue
        all_decls.setdefault(m.group(2), []).append((m.group(0).strip(), m.start()))
    words, rmws, seen_words, seen_rmw = [], [], set(), set()
    reached = set()
    for vname, b0, e0 in roots:
        stack, done = [(b0, e0)], set()
        while stack:
            b, e = stack.pop()
            if b in done:
                continue
            done.add(b)
            body = code[b:e]
            for cm in re.finditer(r"(?:\b(\w+)\s*::\s*)?\b(\w+)\s*(?:<[^<>;(){}]*>)?\s*\(", body):
                for (b2, e2) in resolve(bodies.get(cm.group(2), []), b, cm.group(1)):
                    if not (b2 <= b < e2):
                        stack.append((b2, e2))
            # function-local statics count as words too
            local = declarations(body)
            for name in set(re.findall(r"\b([A-Za-z_]\w*)\b", body)):
                decl = local.get(name)
                where = None
                if decl and decl[0].lstrip().startswith(("static", "[[")):
                    where = b + decl[1]
                elif name in all_decls:
                    spans = [(off, off) for _, off in all_decls[name]]
                    chosen = resolve(spans, b, None)
                    if not chosen:
                        continue
                    decl = next(d for d in all_decls[name] if d[1] == chosen[0][0])
                    where = decl[1]
                if decl is None or where is None:
                    continue
                kind = classify(decl[0])
                if kind is None or (name, where) in seen_words:
                    continue
                seen_words.add((name, where))
                shown = re.sub(r"\s+", " ", decl[0])[:90]
                words.append((line_of(where), "%s word reached from %s(): %s" % (kind, vname, shown)))
            for m in RMW_OP.finditer(body):
                if SHARED_BLOCK.match(base_name(m.group(1))):
                    at = b + m.start()
                    if at not in seen_rmw:
                        seen_rmw.add(at)
                        rmws.append((line_of(at), "%s->%s %s in %s()" % (m.group(1), m.group(2), m.group(3), vname)))
            for m in RMW_ASSIGN.finditer(body):
                base, field, rhs = m.group(1), m.group(2), m.group(3)
                if not SHARED_BLOCK.match(base_name(base)):
                    continue
                if re.search(r"%s\s*(?:->|\.)\s*%s\b" % (re.escape(base), re.escape(field)), rhs):
                    at = b + m.start()
                    if at not in seen_rmw:
                        seen_rmw.add(at)
                        rmws.append((line_of(at), "%s->%s read and written in %s()" % (base, field, vname)))
        reached |= done
    # a By::isr word stored by a function no vector body reaches
    stores = []
    isr_words = {name for name, ds in all_decls.items() if any("By::isr" in d[0] for d in ds)}
    for name in sorted(isr_words):
        for m in re.finditer(r"\b%s\s*\.\s*store\s*\(" % re.escape(name), code):
            at = m.start()
            inner = None
            for fname, spans in bodies.items():
                for b, e in spans:
                    if b <= at < e and (inner is None or b > inner[1]):
                        inner = (fname, b, e)
            if inner is None or inner[1] in reached:
                continue
            if any(b <= inner[1] and inner[2] <= e for b in reached for e in [match_close(code, b, "{", "}")]):
                continue   # a lambda inside a vector body
            stores.append((line_of(at), "%s.store() in %s(), which no vector body reaches"
                           % (name, inner[0])))
    return sorted(words), sorted(rmws), sorted(stores)


def lint(strata, quiet=False):
    """Print the report of each stratum directory; return the counts."""
    counts = {}
    for stratum in strata:
        d = os.path.join(BRIO, stratum)
        nw = nr = ns = 0
        lines = []
        for root, _, files in os.walk(d):
            for fn in sorted(files):
                if not fn.endswith(".hpp"):
                    continue
                path = os.path.join(root, fn)
                words, rmws, stores = lint_file(path)
                rel = os.path.relpath(path, ROOT)
                for line, what in words:
                    lines.append("  %s:%d  word  %s" % (rel, line, what))
                for line, what in rmws:
                    lines.append("  %s:%d  rmw   %s" % (rel, line, what))
                for line, what in stores:
                    lines.append("  %s:%d  isr-store  %s" % (rel, line, what))
                nw += len(words)
                nr += len(rmws)
                ns += len(stores)
        counts[stratum] = (nw, nr, ns)
        if not quiet:
            for ln in lines:
                print(ln)
        print("brio check: shared-word lint (a report) %s - %d word(s) a vector body reaches that are "
              "not a SharedWord, ring, event queue or constant; %d read-modify-write(s) of a shared "
              "block's register in a vector body; %d store(s) of a By::isr word outside every "
              "vector body" % (stratum, nw, nr, ns))
    return counts


def strata_of(family):
    """The family's directory and the core and IP strata its headers
    include."""
    found = [family]
    d = os.path.join(BRIO, family)
    for root, _, files in os.walk(d):
        for fn in files:
            if fn.endswith(".hpp"):
                with open(os.path.join(root, fn), encoding="utf-8", errors="replace") as f:
                    for m in re.finditer(r'#include\s+"(\w+)/', f.read()):
                        s = m.group(1)
                        if s not in found and s not in ("kernel", "util", "gfx", "devices", "rt", family) \
                                and os.path.isdir(os.path.join(BRIO, s)):
                            found.append(s)
    return found


def main(argv):
    rest = argv[1:]
    if not rest or rest[0] in ("-h", "--help"):
        print(__doc__)
        return 0
    quiet = "--counts" in rest
    rest = [r for r in rest if r != "--counts"]
    lint(rest, quiet)
    return 0


if __name__ == "__main__":
    sys.exit(main(sys.argv))
