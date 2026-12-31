"""brio check [avrxt|samc21|stm32g0|ch32v00x|ch32vx03|ch32x035|rp2040|rp2350|stm32f4|stm32h5|stm32g4|all]
[filter] - the family compile fixtures: every smoke TU under
test/family*/ compiles for every package or variant of the stratum, and
every negative TU is REFUSED. The fixtures are the shell scripts under
cli/checks/, one per stratum (they call the cross compiler directly,
with no CMake in between - and the rp2350 one calls TWO of them, the
chip having two processor architectures); this module picks and runs
them.

EVERYTHING RUNS WITHIN ONE JOB LIMIT ($BRIO_JOBS, else the core count;
cli/jobs.py): the scripts compile several fixtures at once and print them
in the order of a serial run (cli/checks/par.sh), the link guard builds
every preset at once, the external guard and the fixtures of the vector
needs and the vector names guards every one of theirs, and `brio check
all` runs the eleven strata side by side as eleven `brio check
<stratum>`, each one's output held whole and printed in the order the
strata are listed, the first one's as it comes - all of it sharing the
same job pool, so no more than the limit compile at once. A stratum's
check that dies by a signal fails the run at once and the others are
stopped; after Ctrl-C or TERM no queued build starts.

ONE RUN PER CLONE: the link guard and the guards after it build under
the clone's build-cmake/fit/ (or $BRIO_FIT_INTO), so two checks of one
clone at once would share those directories and clear each other's
configure caches; two clones check at once without meeting.

A FILTER THAT MATCHES NOTHING FAILS: with a filter, the scripts must
print at least one fixture's line (POS, NEG, RT, RAM, LINK, GUARD) over
the strata checked, or the check fails saying the filter matched no
fixture - a misspelt filter never reads as a clean check.

THEN THE NOINIT GUARD, when no filter is given (cli/noinit_guard.py,
whose help states what it reads and what it cannot see): every
declaration whose attribute places it in a .noinit section, in kernel/,
util/, the stratum and the strata it includes, its project's sources,
the board files, the experiments and its compile fixtures, must be
volatile or carry a waiver with its reason - the object's reader is the
next boot, which the compiler does not see (docs/design/kernel.md,
section 10) - and the noinit attribute, a macro carrying the section and
a section named through anything but one literal are refused outright;
a refusal fails the check naming the declaration.

THEN THE LINK GUARD, when no filter is given: every app of the
stratum's build project built on every release preset - the family's
smallest part among them - by `brio fit` (cli/fit.py), so an app that
claims a board type its image does not compile or fit on fails the
check by name, and an image with under 5 per cent of its flash or RAM
left is named. The fixtures prove the strata's headers on every part;
only a link proves an app's image on its part. The presets build under
build-cmake/fit/ (or $BRIO_FIT_INTO), apart from the directories
`brio flash` builds in.

AND ON THE ch32vx03 STRATUM, THE VECTOR GUARD over those images
(cli/vector_guard.py): on the CH32V303's images a vector is a naked
trampoline whose body must reach no floating-point instruction, and the
guard walks every such body's call graph in the linked image and fails
the check on one; a vector bound leaf must be one, a float trampoline
must save the twenty and fcsr, any other binding but the crt's default
handler fails, and a trampoline whose body is a leaf is reported as a
candidate for the leaf form.

AND ON EVERY STRATUM, THE VECTOR NEEDS GUARD over those images
(cli/vector_needs.py): every driver that enables a line of the interrupt
controller states the line in the image (util/vector_need.hpp: a name in
the image's debug information), and the guard fails the check on an image
that left such a line at the startup code's default handler, or that
states one and holds no table the guard knows. On the strata whose
recipes run the same guard after every link and whose fixture runs
(rp2040, rp2350, ch32v00x, ch32vx03, ch32x035, stm32f4 and stm32g0,
NEEDS_GUARDED; the stm32g4's recipe runs it too, its fixture waiting for
a driver that states a line) every input its link map shows linked must be a unit the
guard can read at the recipe's -g, or one the program names as unjudged,
or it fails; and the guard's fixture,
test/vector_needs/, is built for every release preset, form by form: the
image that leaves the line unbound, the one at -g1, the one whose
driver sits in an unnamed library of the program's own built without -g,
the one whose library member carries the name of another unit of the
image, and the one that arms one more DMA engine through its plainest call
with its line unbound (not on the STM32F4 and the STM32G0, whose DMA engines
state nothing yet, NEEDS_SPI_ONLY) must each be refused by their own build,
leaving no .bin, and the bound
image and the named library's must build, or the check fails - the
guard's negative cases.

AND ON EVERY STRATUM, THE VECTOR NAMES GUARD over those images
(cli/vector_names.py, whose help states its rules): a function that wears a
handler's name of the family's form which the part's vector table does not
reference compiles, links and is thrown away, its interrupt entering the
startup code's default handler; the guard reads every object the link map
names and fails the check on one, naming the symbol, the part and the
nearest name its table has, and on one under a right name that C++ mangled
or that is static. The guard's negative cases are the fixture
test/vector_names/, built for every release preset: its two forms build,
and the guard must refuse both images, or the check fails.

THEN THE SHARED-WORD LINT, when no filter is given (cli/shared_lint.py,
whose help states its heuristics): over the stratum's headers and the
core and IP strata they include, each printed once per check, the
static words a vector body reaches that are neither a SharedWord, a
ring, an event queue nor a constant, the vector bodies'
read-modify-writes of a shared block's register (a clock gate, a pad,
power, the interrupt or system control), and the stores of a By::isr
word in a function no vector body reaches. A REPORT: its lines and
counts fail nothing. `brio check all` ends with the same report over
kernel/, util/ and devices/.

AND THE CLOCK LINT beside it, over the same strata (cli/clock_lint.py,
whose help states its heuristics and its waivers): every function
template that takes a clock, reads its rate and neither asserts
clock_follows nor refuses a dynamic clock, and every waiver it honoured
with its reason (docs/design/clock.md, "The clock lint"). A REPORT too,
fatal nowhere; `brio check all` ends with it over util/ and devices/.

AND THE BANNER GUARD, once per run whatever the filter: the bench's
judge (cli/bench/console.py) opens a letter on TestBench's banner alone,
"-- [<key>] <title>", and excuses a letter's empty tally on TestBench's
"  FIGURES  <what>" line alone, takes the menu's all-key line
("  z  every letter above") as the answer to '?' and TestBench::handle()'s
"unknown letter (? for the menu)" as the answer to a key the image does
not hold, so no source may print the first three forms of its own, nor
a source that declares a TestBench the fourth or the old answer "? for
help": a string literal holding one of them in any C or C++ source of
brio/, of
a build project's src/, of experiments/ or of host/ - every one but
brio/util/testbench.hpp, which prints them - fails the check by file and
line; and a source among them that declares a TestBench and never calls
its menu() fails it by file.

LAST, THE EXTERNAL GUARD, when no filter is given: the fixture
test/external_app/ - a project written as an application kept outside
brio's tree, built through cmake/brio.cmake - builds one app of the
family from its in-tree source (blink where the family has one, else
console) for the part of every release preset on which the link guard
built that app, under <fit dir>/external-<preset>, and its image must be
byte-identical to the in-tree image of the same app on the same preset,
or the check fails naming the preset. The part and the family's further
variables are the preset's own cacheVariables (CMakePresets.json); the
board type, when the in-tree build put a board file on the app's include
path, is read off that build's compile_commands.json."""

import json
import os
import queue
import re
import shutil
import signal
import subprocess
import sys
import threading

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
SCRIPTS = {
    "avrxt": "check_avrxt.sh",
    "samc21": "check_samc21.sh",
    "stm32g0": "check_stm32g0.sh",
    "ch32v00x": "check_ch32v00x.sh",
    "ch32vx03": "check_ch32vx03.sh",
    "ch32x035": "check_ch32x035.sh",
    "rp2040": "check_rp2040.sh",
    "rp2350": "check_rp2350.sh",
    "stm32f4": "check_stm32f4.sh",
    "stm32h5": "check_stm32h5.sh",
    "stm32g4": "check_stm32g4.sh",
}


# The strata whose linked images the vector guard reads.
GUARDED = ("ch32vx03",)
# The strata whose recipes run the vector needs guard after every link
# (util/vector_need.hpp; cli/vector_needs.py has the startup codes it reads):
# every input of their images' link maps is judged, and the fixture
# test/vector_needs/ runs on them. On the first five every driver states, in
# the image, the lines it enables; on the STM32F4 and the STM32G0 the SPI host
# with engines alone does today (NEEDS_SPI_ONLY). Every other stratum's images
# are read too, for a need stated. The STM32G4 is out though its recipe runs
# the guard with --units after every link: the fixture's forms are an SPI
# host with DMA engines leaving a stated line unbound, and the STM32G4 has
# no DMA driver: its SPI host has no engines and states no line, so no form
# has anything to be refused for; it joins with its first DMA engine.
NEEDS_GUARDED = ("rp2040", "rp2350", "ch32v00x", "ch32vx03", "ch32x035", "stm32f4", "stm32g0")
# The guarded strata whose DMA engines state nothing yet: the fixture's
# engine_default form - an engine armed through its plainest call, its line
# unbound - has no statement to be refused for there, and is not built.
NEEDS_SPI_ONLY = ("stm32f4", "stm32g0")


def vector_guard(project):
    """cli/vector_guard.py over every image the link guard built for the
    project (the guard itself passes over an image without F)."""
    import glob
    from cli import fit, vector_guard as vg
    into = fit_dir()
    elfs = sorted(e for preset in fit.presets(project) for e in glob.glob(os.path.join(into, preset, "*.elf")))
    return vg.run(elfs, quiet=True)


# The fixture's forms (test/vector_needs/CMakeLists.txt): those that must
# build and those the recipe's post-link guard must refuse.
NEEDS_FORMS_PASS = ("bound", "library_named")
NEEDS_FORMS_REFUSED = ("unbound", "unbound_g1", "engine_default", "library", "library_renamed")


def built_images(project):
    """Every image the link guard built for the project: the images its
    builds declare, never a glob that would read one left from an older
    roster."""
    from cli import fit
    into = fit_dir()
    return [os.path.join(into, preset, t + ".elf") for preset in fit.presets(project)
            for t in fit.elf_targets(os.path.join(into, preset))]


def preset_caches(project):
    """{preset: its cacheVariables} of the project's configure presets."""
    with open(os.path.join(ROOT, project, "CMakePresets.json"), encoding="ascii") as f:
        return {c["name"]: c.get("cacheVariables", {}) for c in json.load(f)["configurePresets"]}


def configure_fixture(project, cache, fixture, odir, pool):
    """The fixture test/<fixture>/ configured afresh in `odir` for one
    preset; None, or the reason it does not configure."""
    os.makedirs(odir, exist_ok=True)
    for stale in ("CMakeCache.txt", "CMakeFiles"):
        path = os.path.join(odir, stale)
        if os.path.isdir(path):
            shutil.rmtree(path)
        elif os.path.exists(path):
            os.remove(path)
    cfg = pool.run(["cmake", "-S", os.path.join(ROOT, "test", fixture), "-B", odir, "-G", "Ninja"]
                   + external_definitions(project, cache))
    return None if cfg.returncode == 0 else "the fixture does not configure: " + cfg.stderr.strip()[-300:]


# The vector names fixture's forms (test/vector_names/CMakeLists.txt), each
# with the words its refusal must hold.
NAMES_FORMS = (("misnamed", "is referenced by no slot of the part's vector table"),
               ("mangled", "is defined in C++ without extern"))


def vector_names_guard(project):
    """cli/vector_names.py over every image the link guard built for the
    project, which must all pass, and then over the fixture
    test/vector_names/ built for every release preset, each of whose forms it
    must refuse for its own reason. 0 when all of it holds."""
    from cli import fit, jobs, vector_names as names
    into = fit_dir()
    status = names.run(built_images(project), quiet=True)
    caches = preset_caches(project)

    def one(preset, pool):
        """None when both forms are refused as due, else the reason."""
        odir = os.path.join(into, "vector-names-" + preset)
        with pool.slot():
            why = configure_fixture(project, caches[preset], "vector_names", odir, pool)
            if why:
                return why
            wrong = []
            for form, words in NAMES_FORMS:
                elf = os.path.join(odir, form + ".elf")
                if os.path.exists(elf):
                    os.remove(elf)
                res = pool.run(["cmake", "--build", odir, "--target", form, "--"] + jobs.build_args())
                if res.returncode != 0 or not os.path.exists(elf):
                    wrong.append("%s did not build: %s" % (form, (res.stdout + res.stderr).strip()[-200:]))
                    continue
                failures = names.check(elf)[0]
                if len(failures) != 1 or words not in failures[0]:
                    wrong.append("%s was not refused for its reason: %s" % (form, failures or "it passed"))
        return "; ".join(wrong) if wrong else None

    presets = fit.presets(project)
    with jobs.pool() as pool:
        whys = jobs.run_each(pool, presets, lambda p: one(p, pool))
    failed = [(p, w) for p, w in zip(presets, whys) if w]
    for preset, why in failed:
        print("brio check: vector names fixture FAILED %s: %s" % (preset, why))
    print("brio check: vector names fixture (test/vector_names) - %s refused on %d of %d presets"
          % ("/".join(f for f, _ in NAMES_FORMS), len(presets) - len(failed), len(presets)))
    return status | (1 if failed or not presets else 0)


def vector_needs_guard(project):
    """cli/vector_needs.py over every image the link guard built for the
    project - the images its build declares, never a glob that would read an
    image left from an older roster - which must all pass; on a stratum of
    NEEDS_GUARDED with every input of the link map judged (--units), and then
    the fixture test/vector_needs/ built for every release preset, each form
    alone: the forms of NEEDS_FORMS_PASS must build, those of
    NEEDS_FORMS_REFUSED must be refused by their own build. 0 when all of it
    holds."""
    from cli import fit, jobs, vector_needs as vn
    into = fit_dir()
    guarded = project in NEEDS_GUARDED
    status = vn.run(built_images(project), units=guarded, quiet=True)
    if not guarded:
        return status
    caches = preset_caches(project)

    def one(preset, pool):
        """None when the preset's forms all do as due, else the reason."""
        odir = os.path.join(into, "vector-needs-" + preset)
        with pool.slot():
            why = configure_fixture(project, caches[preset], "vector_needs", odir, pool)
            if why:
                return why
            wrong = []
            refused_forms = tuple(f for f in NEEDS_FORMS_REFUSED
                                  if not (project in NEEDS_SPI_ONLY and f == "engine_default"))
            for form in NEEDS_FORMS_PASS + refused_forms:
                res = pool.run(["cmake", "--build", odir, "--target", form, "--"] + jobs.build_args())
                refused = res.returncode != 0 and "vector needs guard FAILED" in res.stdout + res.stderr
                stale = os.path.exists(os.path.join(odir, form + ".bin"))
                if form in NEEDS_FORMS_PASS and res.returncode != 0:
                    wrong.append("%s did not build: %s" % (form, (res.stdout + res.stderr).strip()[-200:]))
                elif form in refused_forms and not refused:
                    wrong.append("%s was not refused by the post-link guard" % form)
                elif form in refused_forms and stale:
                    wrong.append("%s was refused and left a .bin beside it" % form)
        return "; ".join(wrong) if wrong else None

    told, failed = [], []
    names = fit.presets(project)
    with jobs.pool() as pool:
        whys = jobs.run_each(pool, names, lambda p: one(p, pool))
    for preset, why in zip(names, whys):
        if why:
            failed.append((preset, why))
        else:
            told.append(preset)
    for preset, why in failed:
        print("brio check: vector needs fixture FAILED %s: %s" % (preset, why))
    refused_named = tuple(f for f in NEEDS_FORMS_REFUSED if not (project in NEEDS_SPI_ONLY and f == "engine_default"))
    print("brio check: vector needs fixture (test/vector_needs) - %s built, %s refused at their link, on %d "
          "preset%s%s, %d failed"
          % ("/".join(NEEDS_FORMS_PASS), "/".join(refused_named), len(told), "" if len(told) == 1 else "s",
             " (%s)" % ", ".join(told) if told else "", len(failed)))
    return status | (1 if failed or not told else 0)


def fit_dir():
    """Where the link guard builds (cli/fit.py): $BRIO_FIT_INTO, else
    build-cmake/fit/."""
    return os.environ.get("BRIO_FIT_INTO") or os.path.join(ROOT, "build-cmake", "fit")


def external_definitions(project, cache):
    """The fixture's -D arguments for one preset, from the preset's own
    cacheVariables. The part variable (<FAMILY>_MCU) becomes BRIO_MCU; a
    family whose part is the package of its one chip (the RP2350) names
    the part as the project plus the package letter (<FAMILY>_PACKAGE); a
    family of one chip and one package (the RP2040) names it as the
    project. Every other variable - the build type, the RP2350's
    architecture, the RP2040's flash size and boot stage - passes through
    as it is."""
    mcu = next((k for k in cache if k.endswith("_MCU")), None)
    package = next((k for k in cache if k.endswith("_PACKAGE")), None)
    if mcu:
        part, used = cache[mcu], {mcu}
    elif package:
        part, used = project + cache[package], {package}
    else:
        part, used = project, set()
    return ["-DBRIO_MCU=" + part] + ["-D%s=%s" % (k, v) for k, v in cache.items() if k not in used]


def board_of(bdir, source):
    """The board type whose board file the in-tree build in `bdir` put on
    the include path of `source`, or None."""
    try:
        with open(os.path.join(bdir, "compile_commands.json"), encoding="utf-8") as f:
            entries = json.load(f)
    except (OSError, ValueError):
        return None
    for e in entries:
        if os.path.realpath(e["file"]) == os.path.realpath(source):
            command = e.get("command") or " ".join(e.get("arguments", []))
            m = re.search(r"-I\S*/boards/([^/\s]+)(\s|$)", command)
            return m.group(1) if m else None
    return None


def external_guard(project):
    """The fixture test/external_app/ built for every release preset on
    which the link guard built its app, each image compared byte for byte
    with the in-tree one; 0 when every one is identical. The presets build
    at once, each holding one slot of the job pool (cli/jobs.py) as
    cli/fit.py's do; the verdicts print in the presets' order."""
    from cli import fit, jobs
    into = fit_dir()
    apps = os.path.join(ROOT, project, "src", "apps")
    app = "blink" if os.path.isfile(os.path.join(apps, "blink.cpp")) else "console"   # the fixture's own choice
    source = os.path.join(apps, app + ".cpp")
    ext = ".hex" if project == "avrxt" else ".bin"
    with open(os.path.join(ROOT, project, "CMakePresets.json"), encoding="ascii") as f:
        caches = {c["name"]: c.get("cacheVariables", {}) for c in json.load(f)["configurePresets"]}

    def one(preset, pool):
        """(verdict, reason) of one preset: "same", "skipped" or "failed"."""
        bdir = os.path.join(into, preset)
        if app not in fit.elf_targets(bdir):
            return "skipped", None
        inside = os.path.join(bdir, app + ext)
        if not os.path.isfile(inside):
            return "failed", "no in-tree image to compare (the link guard did not build it)"
        # Every configure from the preset's variables alone: no cache kept.
        odir = os.path.join(into, "external-" + preset)
        os.makedirs(odir, exist_ok=True)
        for stale in ("CMakeCache.txt", "CMakeFiles"):
            path = os.path.join(odir, stale)
            if os.path.isdir(path):
                shutil.rmtree(path)
            elif os.path.exists(path):
                os.remove(path)
        defs = external_definitions(project, caches[preset])
        board = board_of(bdir, source)
        if board:
            defs.append("-DBRIO_BOARD=" + board)
        with pool.slot():
            cfg = pool.run(["cmake", "-S", os.path.join(ROOT, "test", "external_app"), "-B", odir,
                            "-G", "Ninja"] + defs)
            if cfg.returncode != 0:
                return "failed", "the fixture does not configure: " + cfg.stderr.strip()[-300:]
            res = pool.run(["cmake", "--build", odir, "--"] + jobs.build_args())
        outside = os.path.join(odir, app + ext)
        if res.returncode != 0 or not os.path.isfile(outside):
            return "failed", "the fixture does not build: " + (res.stdout + res.stderr).strip()[-300:]
        with open(inside, "rb") as a, open(outside, "rb") as b:
            if a.read() == b.read():
                return "same", None
        return "failed", "%s%s built outside the tree differs from the in-tree image" % (app, ext)

    same, failed, skipped = [], [], []
    names = fit.presets(project)
    with jobs.pool() as pool:
        verdicts = jobs.run_each(pool, names, lambda p: one(p, pool))
    for preset, (verdict, why) in zip(names, verdicts):
        if verdict == "same":
            same.append(preset)
        elif verdict == "skipped":
            skipped.append(preset)
        else:
            failed.append((preset, why))
    for preset, why in failed:
        print("brio check: external guard FAILED %s: %s" % (preset, why))
    print("brio check: external guard (test/external_app, %s) - %d byte-identical to the in-tree image%s, "
          "%d failed%s"
          % (app, len(same), " (%s)" % ", ".join(same) if same else "", len(failed),
             "; %s not built on %s" % (app, ", ".join(skipped)) if skipped else ""))
    return 1 if failed or not same else 0


# The forms only TestBench prints (util/testbench.hpp): the banner, the
# line of a letter that judges nothing, and the menu's all-key line.
BANNER = "-- ["
BANNER_FORMS = (BANNER, "FIGURES  ", "every letter above")
# The answer to a key the image does not hold is TestBench::handle()'s in a
# suite holding a TestBench (the judge reads it): such a suite prints no
# answer of its own, neither that line nor the old "? for help". The seven
# suites without a TestBench print the line themselves.
UNKNOWN_ANSWERS = ("unknown letter", "? for help")
# A suite holding a TestBench prints TestBench's menu (TestBench::menu()):
# the judge reads its all-key line as the answer to '?'.
TESTBENCH_DECL = "TestBench<"
MENU_CALL = ".menu()"
BANNER_OWNER = os.path.join("brio", "util", "testbench.hpp")
BANNER_ROOTS = ["brio", "experiments", "host"] + sorted(SCRIPTS)


def in_string(line, at):
    """Whether column `at` of a C++ source line lies inside a double-quoted
    string literal: an odd count of unescaped quotes before it, outside a
    // comment and a character literal's quote."""
    quotes = 0
    i = 0
    while i < at:
        c = line[i]
        if c == "\\":
            i += 2
            continue
        if c == "'" and quotes % 2 == 0:
            close = line.find("'", i + 1 + (line[i + 1:i + 2] == "\\"))
            i = close + 1 if close > 0 else i + 1
            continue
        if c == "/" and line[i + 1:i + 2] == "/" and quotes % 2 == 0:
            return False
        if c == '"':
            quotes += 1
        i += 1
    return quotes % 2 == 1


def banner_guard():
    """Every string literal holding one of TestBench's forms outside the
    bench's header, by file and line, and every source holding a
    TestBench that never prints its menu: 1 when there is one, else 0."""
    found = []
    for root in BANNER_ROOTS:
        top = os.path.join(ROOT, root)
        if root in SCRIPTS:
            top = os.path.join(top, "src")
        for dirpath, dirnames, filenames in os.walk(top):
            dirnames[:] = [d for d in dirnames if not d.startswith("build")]
            for fn in sorted(filenames):
                if not fn.endswith((".cpp", ".hpp", ".h", ".c", ".cc")):
                    continue
                path = os.path.join(dirpath, fn)
                rel = os.path.relpath(path, ROOT)
                if rel == BANNER_OWNER:
                    continue
                with open(path, encoding="ascii", errors="replace") as f:
                    source = f.read()
                if TESTBENCH_DECL in source and MENU_CALL not in source:
                    found.append(("%s" % rel, MENU_CALL))
                forms = BANNER_FORMS + (UNKNOWN_ANSWERS if TESTBENCH_DECL in source else ())
                for no, line in enumerate(source.splitlines(), 1):
                    for form in forms:
                        at = line.find(form)
                        while at >= 0:
                            if in_string(line, at):
                                found.append(("%s:%d" % (rel, no), form))
                                break
                            at = line.find(form, at + 1)
    for where, form in found:
        if form == MENU_CALL:
            print("brio check: banner guard: %s holds a TestBench and never calls its menu(): "
                  "cli/bench/console.py answers '?' by TestBench's all-key line alone" % where)
        else:
            print("brio check: banner guard: %s prints \"%s\", a form only TestBench may print "
                  "(cli/bench/console.py reads it as TestBench's)" % (where, form))
    print("brio check: banner guard: %s" % ("%d source line(s) refused" % len(found) if found
                                            else "OK, no source prints the banner's, the figures "
                                                 "line's, the menu's all-key form or the unknown "
                                                 "key's answer, and every TestBench prints its menu"))
    return 1 if found else 0


# The lines a family script prints for each fixture it checked: a filter
# under which none is printed matched nothing.
FIXTURE_LINE = re.compile(r"^(POS|NEG|RT|RAM|LINK|GUARD) ")


def run_script(name, rest):
    """One family script, its output passed through as it comes; (its exit
    status, the number of fixture lines it printed). A script that died by
    a signal is a failure said by name; when this process is left by an
    exception (Ctrl-C, TERM) the script it started is stopped with TERM."""
    proc = subprocess.Popen([os.path.join(ROOT, "cli", "checks", SCRIPTS[name])] + rest,
                            stdout=subprocess.PIPE, text=True, errors="replace")
    fixtures = 0
    try:
        for line in proc.stdout:
            sys.stdout.write(line)
            sys.stdout.flush()
            if FIXTURE_LINE.match(line):
                fixtures += 1
        code = proc.wait()
    finally:
        if proc.poll() is None:
            proc.terminate()
    if code < 0:
        print("brio check: %s died by signal %d - its verdicts are unknown" % (SCRIPTS[name], -code))
        code = 1
    return code, fixtures


def noinit_paths(n):
    """What the noinit guard reads for stratum `n` (cli/noinit_guard.py):
    the strata its images compile - kernel/, util/, the stratum and the
    core and IP strata it includes -, its project's sources, the board
    files, every experiment (its halves and the headers they share) and
    its compile fixtures."""
    from cli import shared_lint
    paths = [os.path.join(ROOT, "brio", s) for s in ("kernel", "util", "gfx", "devices", "rt")]
    paths += [os.path.join(ROOT, "brio", s) for s in shared_lint.strata_of(n)]
    paths += [os.path.join(ROOT, n, "src"), os.path.join(ROOT, "test", "family_" + n),
              os.path.join(ROOT, "boards"), os.path.join(ROOT, "experiments")]
    return [p for p in paths if os.path.exists(p)]


def check_stratum(n, filt, lint_strata):
    """One stratum's check: its family script, then (unfiltered) the link
    guard, the vector guard where it applies, the vector needs guard, the
    vector names guard, the shared-word lint and the clock lint over `lint_strata` and the
    external guard; (status, fixture lines)."""
    status, fixtures = run_script(n, filt)
    if not filt:
        from cli import clock_lint, fit, noinit_guard, shared_lint
        status |= noinit_guard.guard(noinit_paths(n))
        status |= fit.run([n], quiet=True)
        if n in GUARDED:
            status |= vector_guard(n)
        status |= vector_needs_guard(n)
        status |= vector_names_guard(n)
        shared_lint.lint(lint_strata)   # a report: its counts fail nothing
        try:
            clock_lint.lint(lint_strata)    # a report too: even its own error fails nothing
        except Exception as e:  # noqa: BLE001 - a report never fails the check
            print("brio check: clock lint could not run (%s: %s) - nothing judged" % (type(e).__name__, e))
        status |= external_guard(n)
    sys.stdout.flush()
    return status, fixtures


# A `brio check` started by `brio check all` for one stratum: the shared-word
# lint's strata it prints (comma-separated, possibly none) in PART_LINT;
# the banner guard and the filter's verdict are the outer check's.
PART = "BRIO_CHECK_PART"
PART_LINT = "BRIO_CHECK_PART_LINT"


def check_all(names, filt):
    """Every stratum's check at once, each a `brio check <stratum>` of its
    own sharing the job pool; each one's output kept whole and printed in
    the strata's order, the first one's as it comes; (status, fixture
    lines). A check that dies by a signal fails the run at once: its death
    is said, the other checks this process started are stopped with TERM
    (their recorded processes, no other) and what they printed so far is
    printed, since the bytes a dead check held are lost to the others. The
    same stop when this process is interrupted."""
    from cli import shared_lint
    linted = set()
    procs = []

    def pump(stream, q):
        """Every line of one check's output into its queue, then None."""
        for line in stream:
            q.put(line)
        q.put(None)

    def stop_all():
        for p in procs:
            if p.poll() is None:
                p.terminate()

    queues = []
    status = fixtures = 0
    try:
        for n in names:
            strata = [s for s in shared_lint.strata_of(n) if s not in linted]
            linted.update(strata)
            env = dict(os.environ, PYTHONUNBUFFERED="1", **{PART: "1", PART_LINT: ",".join(strata)})
            procs.append(subprocess.Popen([sys.executable, os.path.join(ROOT, "bin", "brio"), "check", n] + filt,
                                          stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True,
                                          errors="replace", env=env))
            q = queue.Queue()
            threading.Thread(target=pump, args=(procs[-1].stdout, q), daemon=True).start()
            queues.append(q)
        dead = None
        for k, (proc, q) in enumerate(zip(procs, queues)):
            while dead is None:
                try:
                    line = q.get(timeout=0.2)
                except queue.Empty:
                    dead = next((i for i, p in enumerate(procs) if (p.poll() or 0) < 0), None)
                    continue
                if line is None:
                    break
                sys.stdout.write(line)
                sys.stdout.flush()
                if FIXTURE_LINE.match(line):
                    fixtures += 1
            if dead is None and proc.wait() < 0:
                dead = k
            if dead is not None:
                break
            status |= proc.wait()
        if dead is not None:
            stop_all()
            for name, q in list(zip(names, queues))[k:]:
                while True:
                    try:
                        line = q.get_nowait()
                    except queue.Empty:
                        break
                    if line is not None:
                        sys.stdout.write(line)
            print("brio check: the check of %s died by signal %d - the run FAILED, the other checks were "
                  "stopped" % (names[dead], -procs[dead].returncode))
            sys.stdout.flush()
            status |= 1
    except BaseException:
        stop_all()
        raise
    return status, fixtures


def main(argv):
    rest = argv[1:]
    if rest and rest[0] in ("-h", "--help"):
        print(__doc__)
        return 0
    which = rest[0] if rest else "all"
    names = list(SCRIPTS) if which == "all" else [which]
    for n in names:
        if n not in SCRIPTS:
            print("brio check: unknown stratum %r (one of %s, all)" % (n, ", ".join(SCRIPTS)))
            return 2
    filt = rest[1:]
    from cli import jobs
    if os.environ.get(PART):
        # Stopped by the outer check with TERM: unwind, so the script this
        # check started is stopped too and no queued build starts.
        signal.signal(signal.SIGTERM, jobs.raise_terminated)
        lint_strata = [s for s in os.environ.get(PART_LINT, "").split(",") if s]
        with jobs.pool():
            return check_stratum(names[0], filt, lint_strata)[0]
    status = banner_guard()
    sys.stdout.flush()
    with jobs.pool():
        if len(names) > 1:
            code, fixtures = check_all(names, filt)
        else:
            from cli import shared_lint
            code, fixtures = check_stratum(names[0], filt, shared_lint.strata_of(names[0]))
    status |= code
    if which == "all" and not filt:
        from cli import clock_lint, shared_lint
        shared_lint.lint(["kernel", "util", "devices"])
        try:
            clock_lint.lint(["util", "devices"])
        except Exception as e:  # noqa: BLE001 - a report never fails the check
            print("brio check: clock lint could not run (%s: %s) - nothing judged" % (type(e).__name__, e))
    if filt and fixtures == 0:
        print("brio check: the filter %r matched no fixture of %s - nothing was checked"
              % (" ".join(filt), ", ".join(names)))
        status |= 1
    return status


if __name__ == "__main__":
    sys.exit(main(sys.argv))
