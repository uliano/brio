#!/usr/bin/env bash
# Family compile check for the STM32G4 stratum (part of every driver's
# definition of done).
#
# Positive: every test/family_stm32g4/*.cpp must COMPILE for every device
# header the CMSIS pack ships - ALL THIRTEEN, from the G411 to the GBK1CB.
# The STM32G474 is the bench part; for every other header this sweep is
# the only check there is, and it is what makes the reserve's
# presence-keyed derivations a proven claim rather than a plausible one -
# and what proves that a part whose ladder was not read (the G411, G414,
# GBK1CB) is REFUSED above the reset state rather than run on a guess.
# Each header is compiled once with no package named (the port-level check
# every header gets) and once more for each package whose pads the reserve
# has read: the STM32G474's eight (stm32g4/device_tables.hpp, from DS12288
# table 12).
# Negative: every test/family_stm32g4/neg/*.cpp must FAIL to compile for
# each variant named on its "// mcu: <list>" line, a variant being a
# header stem with an optional package, "stm32g474xx@ufqfpn48" (what must
# be refused must be refused at compile time), with the text of each of
# its "// expect:" lines in the compiler's output.
#
# No CMake coupling on purpose (same as the other families' checks): the
# compiler is called directly and the sweep needs no hardware.
#
# Usage: brio check stm32g4            all TUs, all variants
#        brio check stm32g4 pin        only TUs/negatives matching "pin"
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
FLAGS="-mcpu=cortex-m4 -mthumb -mfpu=fpv4-sp-d16 -mfloat-abi=hard -std=gnu++23 -Os \
       -Wall -Wextra -Werror -fno-exceptions -fno-rtti -c \
       -Ibrio -Ithird_party/cmsis-device-g4/Include -Ithird_party/cmsis-core"
MCUS="stm32g411xb stm32g411xc stm32g414xx stm32g431xx stm32g441xx stm32g471xx stm32g473xx \
      stm32g474xx stm32g483xx stm32g484xx stm32g491xx stm32g4a1xx stm32gbk1cb"
# The headers whose packages' pads were read, each with those packages.
PACKAGED="stm32g474xx:ufqfpn48,lqfp48,lqfp64,lqfp80,wlcsp81,lqfp100,ufbga121,lqfp128"
FILTER="${1:-}"
fail=0
. cli/checks/par.sh
. cli/checks/rt_check.sh

# A variant "stm32g474xx@ufqfpn48" -> its compiler arguments: ST's device
# define (STM32G474xx; the G411's two flash sizes and the GBK1CB keep their
# own spelling) and, after the @, the package the build names - its pin
# count, and for the 48 pins which of the two pinouts. A package spelled
# as a bare number is passed as the pin count alone (the negatives' way
# of naming a count no package has).
variant_args() {
    local stem="${1%@*}"
    case "$stem" in
        stm32g411xb) printf -- '-DSTM32G411xB' ;;
        stm32g411xc) printf -- '-DSTM32G411xC' ;;
        stm32gbk1cb) printf -- '-DSTM32GBK1CB' ;;
        *) local body="${stem#stm32}"; body="${body%xx}"
           printf -- '-DSTM32%sxx' "$(echo "$body" | tr '[:lower:]' '[:upper:]')" ;;
    esac
    case "$1" in *@*)
        local pkg="${1#*@}"
        case "$pkg" in
            ufqfpn48) printf -- ' -DBRIO_STM32G4_PACKAGE_PINS=48 -DBRIO_STM32G4_PACKAGE_UFQFPN=1' ;;
            lqfp48)   printf -- ' -DBRIO_STM32G4_PACKAGE_PINS=48 -DBRIO_STM32G4_PACKAGE_UFQFPN=0' ;;
            lqfp64)   printf -- ' -DBRIO_STM32G4_PACKAGE_PINS=64' ;;
            lqfp80)   printf -- ' -DBRIO_STM32G4_PACKAGE_PINS=80' ;;
            wlcsp81)  printf -- ' -DBRIO_STM32G4_PACKAGE_PINS=81' ;;
            lqfp100)  printf -- ' -DBRIO_STM32G4_PACKAGE_PINS=100' ;;
            ufbga121) printf -- ' -DBRIO_STM32G4_PACKAGE_PINS=121' ;;
            lqfp128)  printf -- ' -DBRIO_STM32G4_PACKAGE_PINS=128' ;;
            *)        printf -- ' -DBRIO_STM32G4_PACKAGE_PINS=%s' "$pkg" ;;
        esac ;;
    esac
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
for tu in test/family_stm32g4/*.cpp; do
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

for tu in test/family_stm32g4/neg/*.cpp; do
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
# flags: cli/checks/rt_check.sh. Runs unfiltered or as
# `brio check stm32g4 rt`.
case "rt" in *"$FILTER"*)
    par_show rt_check m4f "$CXX" $FLAGS || fail=1
    ;;
esac
}
par_sweep sweep

[ "$fail" -eq 0 ] && echo "check_stm32g4: OK" || echo "check_stm32g4: FAILURES"
exit "$fail"
