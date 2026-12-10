# The family scripts' temporary files and their parallel compiles, sourced
# by each cli/checks/check_<stratum>.sh before anything else.
#
# TEMPORARY FILES. PAR_DIR is a directory made for this run (mktemp -d under
# $TMPDIR, else /tmp) and removed when the script exits, so two runs - of
# one stratum in two clones, or of two strata at once - never share a file.
# Every file a script writes lives in it.
#
# PARALLEL COMPILES. A script writes each sweep (its smoke TUs over every
# package, its negatives, its runtime and link checks) ONCE, as a function
# whose compiles go through par_run, and hands it to par_sweep, which calls
# it twice:
#   - the LAUNCH pass, in a background subshell (the launcher) with its
#     output discarded: each par_run starts its command as a job, its output
#     into PAR_DIR/<n>.out, its exit status into PAR_DIR/<n>.rc and the
#     command line into PAR_DIR/<n>.label, <n> counting the calls in the
#     order the function makes them; the pass ends when every job has;
#   - the REPORT pass, in the script's own shell: each par_run starts
#     nothing and returns the status its job left, PAR_OUT naming the job's
#     output, so the function prints its lines in the order the serial loop
#     printed them and sets the script's verdict from them.
# The two passes must make the same calls in the same order: a sweep's
# loops decide what to compile from the TUs, the parts and the filter
# alone, never from a compile's result. The report pass checks it: a call
# whose command line is not the label its job left (a fixture, a `// mcu:`
# line or the checkout changed during the run) fails the script, and so
# does a job that left no exit status (killed, or PAR_DIR gone) - neither
# ever reads as a verdict.
#
# A NEGATIVE goes through par_neg, which counts as a refusal only the
# compiler's own: exit status 1 and an error diagnostic with a source
# location, holding every text the negative's `// expect:` lines name. A compile that died by a signal, hit an internal compiler
# error or could not start answers "did not compile cleanly", which fails
# the script with the exit status and the first lines of the output.
#
# THE JOB LIMIT. With BRIO_JOBSERVER naming a FIFO (brio check sets it, the
# pool cli/jobs.py describes), each job takes one byte from the FIFO before
# it starts and gives it back when it ends, so every script and every build
# of one `brio check` share the same number of cores. Without it, at most
# BRIO_JOBS jobs (1 to 1024, default the core count) run at once.
#
# A BYTE IS NEVER LOST TO A DEAD JOB. A job gives its byte back on every
# exit it lives to make (whatever the compiler's status, and on TERM or
# HUP), then marks PAR_DIR/<n>.back. A job killed outright (SIGKILL) makes
# no such exit, so the launcher, while it waits for a byte (a read with a
# one-second time-out, in a loop) and once more when its jobs have all
# ended, looks at the jobs it started: one that ended with no mark lost its
# byte, and the launcher writes one back. Its missing exit status fails the
# script as above. A job killed between giving its byte back and marking
# it gets a second one written: the pool runs one byte over until the run
# ends, never one short.
#
# STOPPING. TERM, HUP or INT on the script stops the launcher, which sends
# TERM to the jobs it started and still running (the pids it recorded, no
# other); each job gives its byte back when its compiler returns.

PAR_JOBS="${BRIO_JOBS:-$(nproc 2>/dev/null || echo 4)}"
case "$PAR_JOBS" in
    ''|*[!0-9]*) PAR_JOBS=0 ;;
esac
if [ "${#PAR_JOBS}" -gt 4 ] || [ "$PAR_JOBS" -lt 1 ] || [ "$PAR_JOBS" -gt 1024 ]; then
    echo "$(basename "$0"): BRIO_JOBS=${BRIO_JOBS:-} is not a count from 1 to 1024 - nothing checked" >&2
    exit 2
fi
PAR_DIR="$(mktemp -d "${TMPDIR:-/tmp}/brio-check.XXXXXX")" \
    || { echo "$(basename "$0"): cannot make a temporary directory - nothing checked" >&2; exit 2; }
PAR_LAUNCHER=""
trap 'rm -rf "${PAR_DIR:?}"' EXIT
trap 'par_stop_launcher; exit 130' INT
trap 'par_stop_launcher; exit 143' TERM
trap 'par_stop_launcher; exit 129' HUP

PAR_FD=""
if [ -n "${BRIO_JOBSERVER:-}" ] && [ -p "$BRIO_JOBSERVER" ]; then
    exec {PAR_FD}<>"$BRIO_JOBSERVER"
fi
PAR_MODE=report
PAR_N=0
PAR_RUNNING=0
PAR_OUT=""
PAR_LOST=0
declare -A PAR_LIVE=()   # the launcher's jobs: pid -> job number
declare -A PAR_TOK=()    # pid -> the byte that job holds

par_stop_launcher() {
    [ -z "$PAR_LAUNCHER" ] || kill -TERM "$PAR_LAUNCHER" 2>/dev/null
}

# The launcher's jobs still running: TERM to each (recorded pids only).
par_stop_jobs() {
    local pid running
    running=" $(jobs -rp | tr '\n' ' ') "
    for pid in "${!PAR_LIVE[@]}"; do
        case "$running" in *" $pid "*) kill -TERM "$pid" 2>/dev/null ;; esac
    done
}

# Every job of the launcher's that has ended: a byte written back for one
# that ended without giving its own, and the job forgotten.
par_reclaim() {
    local pid n running
    running=" $(jobs -rp | tr '\n' ' ') "
    for pid in "${!PAR_LIVE[@]}"; do
        case "$running" in *" $pid "*) continue ;; esac
        n="${PAR_LIVE[$pid]}"
        if [ -n "${PAR_TOK[$pid]:-}" ] && [ ! -e "$PAR_DIR/$n.back" ]; then
            printf '%s' "${PAR_TOK[$pid]}" >&"$PAR_FD"
        fi
        unset "PAR_LIVE[$pid]" "PAR_TOK[$pid]"
    done
}

# par_run <command...>: see the opening comment. The command may be a
# shell function; its stdout and stderr both go to PAR_OUT. In the report
# pass PAR_LOST is 1 when the job's verdict is unknown (already reported).
par_run() {
    PAR_N=$((PAR_N + 1))
    PAR_OUT="$PAR_DIR/$PAR_N.out"
    PAR_LOST=0
    local rc label tok=""
    if [ "$PAR_MODE" = report ]; then
        label="$(cat "$PAR_DIR/$PAR_N.label" 2>/dev/null)"
        if [ "$label" != "$*" ]; then
            echo "par: job $PAR_N was started as ($label) and is reported as ($*) - the sweep changed during the run"
            fail=1; PAR_LOST=1
            return 125
        fi
        rc="$(cat "$PAR_DIR/$PAR_N.rc" 2>/dev/null)"
        case "$rc" in
            ''|*[!0-9]*)
                echo "par: job $PAR_N ($*) left no exit status - its verdict is unknown"
                fail=1; PAR_LOST=1
                return 125 ;;
        esac
        return "$rc"
    fi
    printf '%s\n' "$*" >"$PAR_DIR/$PAR_N.label"
    if [ -n "$PAR_FD" ]; then
        until IFS= read -r -N1 -t 1 -u "$PAR_FD" tok; do
            tok=""
            par_reclaim
        done
    elif [ "$PAR_RUNNING" -ge "$PAR_JOBS" ]; then
        wait -n
        PAR_RUNNING=$((PAR_RUNNING - 1))
    fi
    {
        trap '[ -z "$tok" ] || printf "%s" "$tok" >&"$PAR_FD"; : >"$PAR_DIR/$PAR_N.back"' EXIT
        trap 'exit 143' TERM
        trap 'exit 129' HUP
        "$@" >"$PAR_OUT" 2>&1
        echo "$?" >"$PAR_DIR/$PAR_N.rc"
    } &
    PAR_LIVE[$!]=$PAR_N
    [ -z "$tok" ] || PAR_TOK[$!]="$tok"
    PAR_RUNNING=$((PAR_RUNNING + 1))
    return 0
}

# par_neg <command...>: a negative's compile through par_run. Returns 0
# when it compiled, 1 when the compiler refused it (exit status 1 and an
# error with a source location, no internal error, no signal), 2 when it
# did not compile cleanly - after printing the exit status and the first
# lines of the output - 3 when par_run already reported the job, and 4
# when it was refused without a message the negative expects: a
# `// expect: <text>` line in the negative's source (an argument of the
# command that is a .cpp file under a neg/ directory) names a text the
# compiler's output must hold, word for word, and a negative may carry
# several; the refusal without one is printed with the text it lacked.
par_neg() {
    local rc
    par_run "$@"; rc=$?
    [ "$PAR_MODE" = launch ] && return 0
    [ "$PAR_LOST" = 0 ] || return 3
    [ "$rc" -eq 0 ] && return 0
    if [ "$rc" -eq 1 ] && grep -Eq ':[0-9]+(:[0-9]+)?: error: ' "$PAR_OUT" \
            && ! grep -Eq 'internal compiler error|signal terminated program|Killed signal' "$PAR_OUT"; then
        local arg want
        for arg in "$@"; do
            case "$arg" in */neg/*.cpp) ;; *) continue ;; esac
            [ -f "$arg" ] || continue
            while IFS= read -r want; do
                [ -n "$want" ] || continue
                if ! grep -Fq -- "$want" "$PAR_OUT"; then
                    echo "    refused, but without the expected message: $want"
                    sed "s/^/    /" "$PAR_OUT" | grep -F 'error: ' | head -5
                    return 4
                fi
            done < <(sed -n 's|^// expect: ||p' "$arg")
        done
        return 1
    fi
    echo "    did not compile cleanly: exit status $rc, without the compiler's own refusal"
    sed "s/^/    /" "$PAR_OUT" | head -15
    return 2
}

# par_show <command...>: par_run, then (in the report pass) the job's
# output printed as it is; the job's status.
par_show() {
    local rc
    par_run "$@"; rc=$?
    [ "$PAR_MODE" = launch ] || cat "$PAR_OUT" 2>/dev/null
    return "$rc"
}

# The launch pass's body: the sweep, then the wait for every job, then the
# bytes of the jobs that died without giving theirs.
par_launch() {
    PAR_MODE=launch; PAR_N=0; PAR_RUNNING=0
    trap - EXIT
    trap 'par_stop_jobs; exit 143' TERM
    trap 'par_stop_jobs; exit 129' HUP
    trap 'par_stop_jobs; exit 130' INT
    "$@"
    wait
    [ -z "$PAR_FD" ] || par_reclaim
}

# par_sweep <function>: the launch pass, then the report pass.
par_sweep() {
    par_launch "$@" >/dev/null 2>&1 &
    PAR_LAUNCHER=$!
    wait "$PAR_LAUNCHER"
    PAR_LAUNCHER=""
    PAR_MODE=report
    PAR_N=0
    "$@"
}
