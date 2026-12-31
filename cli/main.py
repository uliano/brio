"""brio - the one command of the bench and of the repository.

    brio list                      serial devices, USB probes, the manifest
    brio apps [project] [filter]   the roster of the apps, from their own headers
    brio flash <board> <app>       build the app for the board and flash it
    brio run <board> <letter>      drive a suite's console, judge "ALL: N pass, M fail"
    brio console <board>           the console device path and speed
    brio duo <dut>:<cmd> <peer>:<script>
    brio partner [line ...]        ask the harness's partner, and --record its samples
    brio fuses <board> [name=value ...]
    brio stress ...                the host end of the UART suites
    brio check [stratum|all] [filter]   the family compile fixtures, then the link guard
    brio fit [stratum|all]         every app built on every preset: its flash and RAM margins
    brio prose [paths...]          the prose net (comments and documents)
    brio census verdicts [stratum|all]   the suites' bounds without arithmetic, verdicts
                                   that cannot fail, waits written by hand
    brio view <name>               watch a framebuffer a host program publishes
    brio gate [--against REF] [--preset P]...   images byte-identical to REF? (movers named)
    brio gate --tokens [--strings] FILE...      sources token-identical to REF?

The first seven need a board on the desk and live in cli/bench/; the
others need none. Put bin/ on the PATH, or call bin/brio from
anywhere in the tree."""

import sys

BENCH_VERBS = ("list", "flash", "run", "console", "duo", "partner", "fuses")


def main(argv):
    if len(argv) < 2 or argv[1] in ("-h", "--help"):
        print(__doc__)
        return 0
    verb, rest = argv[1], argv[2:]
    prog = argv[0] + " " + verb
    if verb == "apps":
        from cli import apps
        return apps.main([prog] + rest)
    if verb == "prose":
        from cli import prose
        return prose.main([prog] + rest)
    if verb == "census":
        from cli import census
        return census.main([prog] + rest)
    if verb == "gate":
        from cli import gate
        return gate.main([prog] + rest)
    if verb == "view":
        from cli import gfxview
        return gfxview.main([prog] + rest)
    if verb == "fit":
        from cli import fit
        return fit.main([prog] + rest)
    if verb == "check":
        from cli import check
        return check.main([prog] + rest)
    if verb == "stress":
        from cli.bench import stress
        sys.argv = [prog] + rest
        return stress.main()
    if verb in BENCH_VERBS:
        from cli.bench import verbs
        sys.argv = [argv[0]] + argv[1:]
        return verbs.main()
    print("brio: unknown verb %r (brio --help lists them)" % verb)
    return 2
