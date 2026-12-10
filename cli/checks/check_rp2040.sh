#!/usr/bin/env bash
# Family compile check for the RP2040 stratum (part of every driver's
# definition of done, the rp2040 twin of cli/checks/check_stm32g0.sh).
#
# Positive: every test/family_rp2040/*.cpp must COMPILE with the
# project's own flags against the one device header this family has -
# the RP2040 is one chip in one package, so "the family" is the chip
# and the sweep proves what a bench image cannot: that every header of
# the stratum instantiates every verb it offers, including the ones no
# app has called yet.
# Negative: every test/family_rp2040/neg/*.cpp must FAIL to compile
# (what must be refused must be refused at compile time).
#
# No CMake coupling on purpose (same as the other scripts): the compiler
# is called directly and the sweep needs no hardware.
#
# Usage: brio check rp2040            all TUs
#        brio check rp2040 uart       only TUs/negatives matching "uart"
#
# The compiles run several at once, within the job limit, and the lines
# print in the order of a serial run, TU by TU (cli/checks/par.sh, which
# also holds the run's temporary files).
set -u
cd "$(dirname "$0")/../.."

CXX=/sw/arm-none-eabi/bin/arm-none-eabi-g++
# A compiler that is not installed must not pass for a refusal: a
# command that cannot start fails like a TU that failed to compile, so
# every negative would read "refused" and every positive would fail
# for a reason that is not the code's. Say so and stop.
[ -x "$CXX" ] || { echo "$(basename "$0"): the compiler $CXX is not installed - nothing checked" >&2; exit 2; }
FLAGS="-mcpu=cortex-m0plus -mthumb -mfloat-abi=soft -std=gnu++23 -Os \
       -Wall -Wextra -Werror -fno-exceptions -fno-rtti -c \
       -DBRIO_RP2040_FLASH_KB=2048 \
       -Ibrio -Ithird_party/pico-sdk/CMSIS -Ithird_party/pico-sdk -Ithird_party/cmsis-core"
FILTER="${1:-}"
fail=0
. cli/checks/par.sh
. cli/checks/rt_check.sh

sweep() {
for tu in test/family_rp2040/*.cpp; do
    [ -e "$tu" ] || continue
    case "$tu" in *"$FILTER"*) ;; *) continue ;; esac
    line="$(basename "$tu" .cpp):"
    if par_run $CXX $FLAGS "$tu" -o /dev/null; then
        line="$line rp2040"
    else
        line="$line rp2040:FAIL"
        fail=1
        sed "s/^/    /" "$PAR_OUT" | head -15
    fi
    echo "POS $line"
done

for tu in test/family_rp2040/neg/*.cpp; do
    [ -e "$tu" ] || continue
    case "$tu" in *"$FILTER"*) ;; *) continue ;; esac
    line="$(basename "$tu" .cpp):"
    par_neg $CXX $FLAGS "$tu" -o /dev/null
    case $? in
        0) line="$line rp2040:COMPILED(BAD)"; fail=1 ;;
        1) line="$line rp2040:refused" ;;
        2) line="$line rp2040:DID-NOT-COMPILE-CLEANLY"; fail=1 ;;
        4) line="$line rp2040:REFUSED-WITHOUT-ITS-MESSAGE"; fail=1 ;;
        *) line="$line rp2040:UNKNOWN"; fail=1 ;;
    esac
    echo "NEG $line"
done

# The runtime (design/runtime.md), over this family's own compiler and
# flags: cli/checks/rt_check.sh. Runs unfiltered or as `brio check rp2040 rt`.
case "rt" in *"$FILTER"*)
    par_show rt_check m0plus "$CXX" $FLAGS || fail=1
    par_show ram_text_check rp2040 "$CXX" test/family_rp2040/flash.cpp $FLAGS || fail=1
    ;;
esac
}
par_sweep sweep

[ "$fail" -eq 0 ] && echo "check_rp2040: OK" || echo "check_rp2040: FAILURES"
exit "$fail"
