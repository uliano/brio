#!/usr/bin/env bash
# Family compile check for the STM32G0 stratum (part of every driver's
# definition of done, the stm32g0 twin of cli/checks/check_samc21.sh).
#
# Positive: every test/family_stm32g0/*.cpp must COMPILE for every device
# header the CMSIS pack ships - ALL TWELVE: the x1 line (G031/G041,
# G051/G061, G071/G081, G0B1/G0C1) and the x0 value line (G030, G050,
# G070, G0B0), each x0 header a strict subset of its x1 twin. The G0B1 is
# the bench chip and the family's superset, the G071 and G031 are the
# desk's other two Nucleos; for the nine headers no board here carries
# this sweep is the only check there is, and it is what makes the
# reserve's presence-keyed vector derivation a proven claim rather than
# a plausible one. Each header is compiled once with no package named (the
# port-level check every header gets) and the G0B1's, the G071's and the
# G031's once more for each package whose pads the reserve has read: the
# G0B1's LQFP48 and LQFP64, the G071's LQFP64, the G031's LQFP32
# (stm32g0/device_tables.hpp).
# Negative: every test/family_stm32g0/neg/*.cpp must FAIL to compile for
# each variant named on its "// mcu: <list>" line (what must be refused
# must be refused at compile time). A variant is a header stem with an
# optional package and flash size: "stm32g0b1xx@48" names the 48-pin
# package, "stm32g0b1xx@48/128" the 48-pin package of the 128 KB part -
# what the build derives from the part number (stm32g0/cmake/
# stm32g0-parts.cmake).
#
# No CMake coupling on purpose (same as check_avrxt.sh): the compiler is
# called directly and the sweep needs no hardware.
#
# Usage: brio check stm32g0            all TUs, all variants
#        brio check stm32g0 pin        only TUs/negatives matching "pin"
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
       -Ibrio -Ithird_party/cmsis-device-g0/Include -Ithird_party/cmsis-core"
MCUS="stm32g030xx stm32g031xx stm32g041xx stm32g050xx stm32g051xx stm32g061xx \
      stm32g070xx stm32g071xx stm32g081xx stm32g0b0xx stm32g0b1xx stm32g0c1xx"
# The headers whose packages' pads were read, each with those packages.
PACKAGED="stm32g0b1xx@48 stm32g0b1xx@64 stm32g071xx@64 stm32g031xx@32"
FILTER="${1:-}"
fail=0
. cli/checks/par.sh
. cli/checks/rt_check.sh

# The device is selected by ST's own define (stm32g0b1xx ->
# STM32G0B1xx), which stm32g0xx.h dispatches on - no device-specs machinery
# and no -mmcu equivalent on this toolchain. A variant
# "stm32g0b1xx@48/128" -> that define, then the package the build names
# after the @ and the flash size after the /.
variant_args() {
    local stem="${1%%@*}"
    stem="${stem%%/*}"
    printf -- '-D%sxx' "$(echo "${stem%xx}" | tr '[:lower:]' '[:upper:]')"
    case "$1" in *@*)
        local pins="${1#*@}"
        printf -- ' -DBRIO_STM32G0_PACKAGE_PINS=%s' "${pins%%/*}" ;;
    esac
    case "$1" in */*) printf -- ' -DBRIO_STM32G0_FLASH_KB=%s' "${1##*/}" ;; esac
}

VARIANTS="$MCUS $PACKAGED"

sweep() {
for tu in test/family_stm32g0/*.cpp; do
    [ -e "$tu" ] || continue
    case "$tu" in *"$FILTER"*) ;; *) continue ;; esac
    line="$(basename "$tu" .cpp):"
    for mcu in $VARIANTS; do
        # shellcheck disable=SC2046
        if par_run $CXX $(variant_args "$mcu") $FLAGS "$tu" -o /dev/null; then
            line="$line $mcu"
        else
            line="$line $mcu:FAIL"
            fail=1
            sed "s/^/    /" "$PAR_OUT" | head -15
        fi
    done
    echo "POS $line"
done

for tu in test/family_stm32g0/neg/*.cpp; do
    [ -e "$tu" ] || continue
    case "$tu" in *"$FILTER"*) ;; *) continue ;; esac
    mcus="$(sed -n 's|^// mcu:||p' "$tu")"
    if [ -z "$mcus" ]; then
        echo "NEG $(basename "$tu"): missing '// mcu:' line"; fail=1; continue
    fi
    line="$(basename "$tu" .cpp):"
    for mcu in $mcus; do
        # shellcheck disable=SC2046
        par_neg $CXX $(variant_args "$mcu") $FLAGS "$tu" -o /dev/null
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

# The runtime (design/runtime.md), over this family's own compiler and
# flags: cli/checks/rt_check.sh. Runs unfiltered or as `brio check stm32g0 rt`.
case "rt" in *"$FILTER"*)
    par_show rt_check m0plus "$CXX" $FLAGS || fail=1
    ;;
esac
}
par_sweep sweep

[ "$fail" -eq 0 ] && echo "check_stm32g0: OK" || echo "check_stm32g0: FAILURES"
exit "$fail"
