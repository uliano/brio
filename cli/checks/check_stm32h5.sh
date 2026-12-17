#!/usr/bin/env bash
# Family compile check for the STM32H5 stratum (part of every driver's
# definition of done).
#
# Positive: every test/family_stm32h5/*.cpp must COMPILE for every device
# header the CMSIS pack ships - ALL TWELVE, from the H503 to the H5F5. The
# STM32H562 is the bench part, in two packages; for every other header
# this sweep is the only check there is, and it is what makes the
# reserve's presence-keyed derivations a proven claim rather than a
# plausible one - and what proves that a part whose reference manual was
# not read (the H503, the H5Ex/H5Fx) is REFUSED above the reset state
# rather than run on a guess. Each header is compiled once with no package
# named (the port-level check every header gets) and once more for each
# package whose pads the reserve has read for its class: the STM32H562's
# and H563's LQFP64 and LQFP100, the STM32H523's LQFP48
# (stm32h5/device_tables.hpp).
# Negative: every test/family_stm32h5/neg/*.cpp must FAIL to compile for
# each variant named on its "// mcu: <list>" line, a variant being a
# header stem with an optional package, "stm32h562xx@64" (what must be
# refused must be refused at compile time).
#
# No CMake coupling on purpose (same as the other families' checks): the
# compiler is called directly and the sweep needs no
# hardware.
#
# Usage: brio check stm32h5            all TUs, all variants
#        brio check stm32h5 pin        only TUs/negatives matching "pin"
#
# The compiles run several at once, within the job limit, and the lines
# print in the order of a serial run, TU by TU (cli/checks/par.sh, which
# also holds the run's temporary files).
set -u
cd "$(dirname "$0")/../.."

CXX=/sw/arm-none-eabi/bin/arm-none-eabi-g++
# A compiler that is not installed must not pass for a refusal: a
# command that cannot start fails like a TU that failed to compile, so
# every negative would read "refused" and every positive would fail for a
# reason that is not the code's. Say so and stop.
[ -x "$CXX" ] || { echo "$(basename "$0"): the compiler $CXX is not installed - nothing checked" >&2; exit 2; }
FLAGS="-mcpu=cortex-m33 -mthumb -mfpu=fpv5-sp-d16 -mfloat-abi=hard -std=gnu++23 -Os \
       -Wall -Wextra -Werror -fno-exceptions -fno-rtti -c \
       -Ibrio -Ithird_party/cmsis-device-h5/Include -Ithird_party/cmsis-core"
MCUS="stm32h503xx stm32h523xx stm32h533xx stm32h543xx stm32h553xx stm32h562xx stm32h563xx \
      stm32h573xx stm32h5e4xx stm32h5e5xx stm32h5f4xx stm32h5f5xx"
# The headers whose packages' pads were read, each with those packages.
PACKAGED="stm32h562xx:64,100 stm32h563xx:64,100 stm32h523xx:48"
FILTER="${1:-}"
fail=0
. cli/checks/par.sh
. cli/checks/rt_check.sh

# A variant "stm32h562xx@64" -> its compiler arguments: ST's device define
# (STM32H562xx) and, after the @, the package the build names.
variant_args() {
    local stem="${1%@*}"
    local body="${stem#stm32}"
    body="${body%xx}"
    printf -- '-DSTM32%sxx' "$(echo "$body" | tr '[:lower:]' '[:upper:]')"
    case "$1" in *@*) printf -- ' -DBRIO_STM32H5_PACKAGE_PINS=%s' "${1#*@}" ;; esac
}

VARIANTS=""
for mcu in $MCUS; do
    VARIANTS="$VARIANTS $mcu"
    for entry in $PACKAGED; do
        [ "${entry%%:*}" = "$mcu" ] || continue
        for p in $(echo "${entry#*:}" | tr ',' ' '); do VARIANTS="$VARIANTS $mcu@$p"; done
    done
done

sweep() {
for tu in test/family_stm32h5/*.cpp; do
    [ -e "$tu" ] || continue
    case "$tu" in *"$FILTER"*) ;; *) continue ;; esac
    line="$(basename "$tu" .cpp):"
    for v in $VARIANTS; do
        # shellcheck disable=SC2046
        if par_run $CXX $(variant_args "$v") $FLAGS "$tu" -o /dev/null; then
            line="$line $v"
        else
            line="$line $v:FAIL"
            fail=1
            sed "s/^/    /" "$PAR_OUT" | head -15
        fi
    done
    echo "POS $line"
done

for tu in test/family_stm32h5/neg/*.cpp; do
    [ -e "$tu" ] || continue
    case "$tu" in *"$FILTER"*) ;; *) continue ;; esac
    mcus="$(sed -n 's|^// mcu:||p' "$tu")"
    if [ -z "$mcus" ]; then
        echo "NEG $(basename "$tu"): missing '// mcu:' line"; fail=1; continue
    fi
    line="$(basename "$tu" .cpp):"
    for v in $mcus; do
        # shellcheck disable=SC2046
        par_neg $CXX $(variant_args "$v") $FLAGS "$tu" -o /dev/null
        case $? in
            0) line="$line $v:COMPILED(BAD)"; fail=1 ;;
            1) line="$line $v:refused" ;;
            2) line="$line $v:DID-NOT-COMPILE-CLEANLY"; fail=1 ;;
            4) line="$line $v:REFUSED-WITHOUT-ITS-MESSAGE"; fail=1 ;;
            *) line="$line $v:UNKNOWN"; fail=1 ;;
        esac
    done
    echo "NEG $line"
done

# The runtime (design/runtime.md), over this family's own compiler and
# flags: cli/checks/rt_check.sh - and the voltage-scale switch, which runs
# from SRAM (.ram_text) and must call none of the runtime's functions in
# flash. Runs unfiltered or as `brio check stm32h5 rt`.
case "rt" in *"$FILTER"*)
    par_show rt_check m33f "$CXX" $FLAGS || fail=1
    par_show ram_text_check m33f "$CXX" test/family_stm32h5/clock.cpp $FLAGS -DSTM32H562xx -DBRIO_STM32H5_PACKAGE_PINS=64 || fail=1
    ;;
esac
}
par_sweep sweep

[ "$fail" -eq 0 ] && echo "check_stm32h5: OK" || echo "check_stm32h5: FAILURES"
exit "$fail"
