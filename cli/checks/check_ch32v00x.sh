#!/usr/bin/env bash
# Family compile check for the CH32V00x stratum (part of every driver's
# definition of done, the RISC-V twin of cli/checks/check_stm32g0.sh).
#
# Positive: every test/family_ch32v00x/*.cpp must COMPILE for every part
# in PARTS - each package of the two chips the datasheets list - with the
# project's own flags: the chip's definition (CH32V006 / CH32V003, what
# device.hpp asks for its table), the package's (the part number
# upper-cased, what the chip's table asks for the pads it bonds) and the
# chip's ISA (the CH32V003's core has no multiplier) - or, when the TU
# carries a "// mcu: <list>" line, for those parts alone: a fixture that
# names the bench packages' pads lists the packages that bond them
# (test/family_ch32v00x/README.md). What the sweep also proves
# is that WCH's gcc 15.2 accepts every construct brio is written with
# (util_all.cpp).
# Every positive is compiled BOTH WAYS the project can build an image:
# with the core's hardware prologue/epilogue (-DBRIO_CH32_HPE=1, the
# CH32V00X_HPE option, WCH's interrupt attribute) and without it (gcc's
# own prologue), since pfic.hpp's BRIO_CH32_VECTOR is one spelling
# with two expansions and a fixture that binds a vector proves both.
# Negative: every test/family_ch32v00x/neg/*.cpp must FAIL to compile
# for each part named on its "// mcu: <list>" line.
#
# No CMake coupling on purpose (same as the other three scripts): the
# compiler is called directly and the sweep needs no hardware.
#
# Usage: brio check ch32v00x            all TUs, all parts
#        brio check ch32v00x pin        only TUs/negatives matching "pin"
#
# The compiles run several at once, within the job limit, and the lines
# print in the order of a serial run, TU by TU (cli/checks/par.sh, which
# also holds the run's temporary files).
set -u
cd "$(dirname "$0")/../.."

CXX=/sw/wch-riscv/bin/riscv32-wch-elf-g++
# A compiler that is not installed must not pass for a refusal: a
# command that cannot start fails like a TU that failed to compile, so
# every negative would read "refused" and every positive would fail
# for a reason that is not the code's. Say so and stop.
[ -x "$CXX" ] || { echo "$(basename "$0"): the compiler $CXX is not installed - nothing checked" >&2; exit 2; }
COMMON="-mabi=ilp32e -std=gnu++23 -Os -Wall -Wextra -Werror -fno-exceptions -fno-rtti -c -Ibrio"
PARTS="ch32v006k8 ch32v006e8 ch32v006f8 ch32v006d8 ch32v003f4 ch32v003a4 ch32v003j4"
FILTER="${1:-}"
fail=0
. cli/checks/par.sh
. cli/checks/rt_check.sh

# The part's own flags: the same three facts ch32v00x/cmake/family.cmake
# derives from CH32V00X_MCU - the chip's definition, the package's (the
# part number upper-cased) and the chip's ISA.
part_flags() {
    local pkg
    pkg="$(echo "$1" | tr a-z A-Z)"
    case "$1" in
        ch32v006k8|ch32v006e8|ch32v006f8|ch32v006d8) echo "-march=rv32ec_zmmul_xw -DCH32V006 -D$pkg $COMMON" ;;
        ch32v003f4|ch32v003a4|ch32v003j4) echo "-march=rv32ec_xw -DCH32V003 -D$pkg $COMMON" ;;
        *) echo "unknown part $1" >&2; exit 2 ;;
    esac
}

sweep() {
for tu in test/family_ch32v00x/*.cpp; do
    [ -e "$tu" ] || continue
    case "$tu" in *"$FILTER"*) ;; *) continue ;; esac
    line="$(basename "$tu" .cpp):"
    parts="$(sed -n 's|^// mcu:||p' "$tu")"
    [ -n "$parts" ] || parts="$PARTS"
    for part in $parts; do
        for hpe in 0 1; do
            if par_run $CXX $(part_flags "$part") -DBRIO_CH32_HPE=$hpe "$tu" -o /dev/null; then
                line="$line $part/hpe$hpe"
            else
                line="$line $part/hpe$hpe:FAIL"
                fail=1
                sed "s/^/    /" "$PAR_OUT" | head -15
            fi
        done
    done
    echo "POS $line"
done

for tu in test/family_ch32v00x/neg/*.cpp; do
    [ -e "$tu" ] || continue
    case "$tu" in *"$FILTER"*) ;; *) continue ;; esac
    parts="$(sed -n 's|^// mcu:||p' "$tu")"
    if [ -z "$parts" ]; then
        echo "NEG $(basename "$tu"): missing '// mcu:' line"; fail=1; continue
    fi
    line="$(basename "$tu" .cpp):"
    for part in $parts; do
        par_neg $CXX $(part_flags "$part") "$tu" -o /dev/null
        case $? in
            0) line="$line $part:COMPILED(BAD)"; fail=1 ;;
            1) line="$line $part:refused" ;;
            2) line="$line $part:DID-NOT-COMPILE-CLEANLY"; fail=1 ;;
            4) line="$line $part:REFUSED-WITHOUT-ITS-MESSAGE"; fail=1 ;;
            *) line="$line $part:UNKNOWN"; fail=1 ;;
        esac
    done
    echo "NEG $line"
done

# The runtime (design/runtime.md), over this family's own compiler and
# flags: cli/checks/rt_check.sh. Runs unfiltered or as `brio check ch32v00x rt`.
case "rt" in *"$FILTER"*)
    par_show rt_check ch32v006k8 "$CXX" $(part_flags ch32v006k8) || fail=1
    par_show rt_check ch32v003f4 "$CXX" $(part_flags ch32v003f4) || fail=1
    ;;
esac
}
par_sweep sweep

[ "$fail" -eq 0 ] && echo "check_ch32v00x: OK" || echo "check_ch32v00x: FAILURES"
exit "$fail"
