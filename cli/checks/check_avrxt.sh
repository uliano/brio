#!/usr/bin/env bash
# Family compile check (part of every driver's definition of done).
#
# Positive: every test/family_avrxt/*.cpp must COMPILE for every package of
# the AVR DA, DB and EA families (the bench chip alone masks half the family:
# missing ports, instances, registers, enum values).
# Negative: every test/family_avrxt/neg/*.cpp must FAIL to compile for each
# MCU named on its "// mcu: <list>" line (what must be refused must be
# refused at compile time).
# Link: a program calling every name avrxt/cmake/avr-refused-libc.rsp
# refuses must FAIL to link, each name refused, for every MCU.
#
# Usage: brio check avrxt            all TUs, all MCUs
#        brio check avrxt tcb        only TUs/negatives matching "tcb"
#
# The compiles run several at once, within the job limit, and the lines
# print in the order of a serial run, TU by TU (cli/checks/par.sh, which
# also holds the run's temporary files).
set -u
cd "$(dirname "$0")/../.."

CXX=/sw/avr/bin/avr-g++
# A compiler that is not installed must not pass for a refusal: a
# command that cannot start fails like a TU that failed to compile, so
# every negative would read "refused" and every positive would fail
# for a reason that is not the code's. Say so and stop.
[ -x "$CXX" ] || { echo "$(basename "$0"): the compiler $CXX is not installed - nothing checked" >&2; exit 2; }
FLAGS="-std=gnu++23 -Os -Wall -Wextra -Werror -c -Ibrio"
MCUS="avr128db28 avr128db32 avr128db48 avr128db64 \
      avr128da28 avr128da32 avr128da48 avr128da64 \
      avr64ea28 avr64ea32 avr64ea48"
FILTER="${1:-}"
fail=0
. cli/checks/par.sh
RSP=avrxt/cmake/avr-refused-libc.rsp

# One MCU's link of the refused-libc program ($PAR_DIR/libc.cpp): prints its
# verdict word, non-zero when the link was not refused as due.
libc_link() {
    local mcu="$1" elf="$PAR_DIR/libc.$1.elf" err="$PAR_DIR/libc.$1.err" n missing=""
    if $CXX -mmcu="$mcu" -std=gnu++23 -Os -fno-builtin -w "$PAR_DIR/libc.cpp" -o "$elf" \
            -Wl,@"$RSP" 2>"$err"; then
        printf '%s' "$mcu:LINKED(BAD)"; return 1
    fi
    for n in $LIBC_NAMES; do
        grep -q "undefined reference to \`__wrap_$n'" "$err" || missing="$missing $n"
    done
    grep -q "undefined reference to \`operator new" "$err" || missing="$missing new"
    if [ -n "$missing" ]; then
        printf '%s' "$mcu:NOT-REFUSED($missing )"; return 1
    fi
    printf '%s' "$mcu:refused"
}

sweep() {
for tu in test/family_avrxt/*.cpp; do
    [ -e "$tu" ] || continue
    case "$tu" in *"$FILTER"*) ;; *) continue ;; esac
    line="$(basename "$tu" .cpp):"
    for mcu in $MCUS; do
        if par_run $CXX -mmcu="$mcu" $FLAGS "$tu" -o /dev/null; then
            line="$line $mcu"
        else
            line="$line $mcu:FAIL"
            fail=1
            sed "s/^/    /" "$PAR_OUT" | head -15
        fi
    done
    echo "POS $line"
done

for tu in test/family_avrxt/neg/*.cpp; do
    [ -e "$tu" ] || continue
    case "$tu" in *"$FILTER"*) ;; *) continue ;; esac
    mcus="$(sed -n 's|^// mcu:||p' "$tu")"
    if [ -z "$mcus" ]; then
        echo "NEG $(basename "$tu"): missing '// mcu:' line"; fail=1; continue
    fi
    line="$(basename "$tu" .cpp):"
    for mcu in $mcus; do
        par_neg $CXX -mmcu="$mcu" $FLAGS "$tu" -o /dev/null
        case $? in
            0) line="$line $mcu:COMPILED(BAD)"; fail=1 ;;
            1) line="$line $mcu:refused" ;;
            2) line="$line $mcu:DID-NOT-COMPILE-CLEANLY"; fail=1 ;;
            4) line="$line $mcu:REFUSED-WITHOUT-ITS-MESSAGE"; fail=1 ;;
            *) line="$line $mcu:UNKNOWN"; fail=1 ;;
        esac
    done
    echo "NEG $line"
done

# The refused C library (design/runtime.md): a program that references
# every name avrxt/cmake/avr-refused-libc.rsp wraps, and allocates with
# new, must FAIL to link with the same response file - each wrapped name
# reported as an undefined __wrap_<name>, and operator new undefined
# because this toolchain's link gives it no definition.
case "libc" in *"$FILTER"*)
    LIBC_NAMES="$(sed -n 's/^--wrap=//p' "$RSP" 2>/dev/null)"
    # An empty list would refuse nothing and every link below would still
    # fail on operator new: say so instead of passing.
    if [ -z "$LIBC_NAMES" ]; then
        echo "LINK refused-libc: $RSP names nothing - nothing checked"; fail=1
    fi
    {
        for n in $LIBC_NAMES; do echo "extern \"C\" void $n();"; done
        echo "char* volatile brio_kept;"
        echo "int main() {"
        for n in $LIBC_NAMES; do echo "    $n();"; done
        echo "    brio_kept = new char;"
        echo "    return 0;"
        echo "}"
    } > "$PAR_DIR/libc.cpp"
    line="refused-libc ($(echo $LIBC_NAMES | wc -w | tr -d ' ') names + operator new):"
    for mcu in $MCUS; do
        par_run libc_link "$mcu" || fail=1
        line="$line $(cat "$PAR_OUT" 2>/dev/null)"
    done
    echo "LINK $line"
;; esac
}
par_sweep sweep

[ "$fail" -eq 0 ] && echo "check_avrxt: OK" || echo "check_avrxt: FAILURES"
exit "$fail"
