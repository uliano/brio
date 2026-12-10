#!/usr/bin/env bash
# Family compile check for the RP2350 stratum - and the first fixture of
# this project that crosses TWO COMPILERS, because this chip has two
# processor architectures over one set of peripherals and every header of
# the stratum must compile for both (this stratum's rule: one source, two
# ISAs, and a suite is green when it is green on both).
#
# THE SWEEP is therefore four builds of every TU: the Cortex-M33 and the
# Hazard3 compilers, each for both packages - the QFN-80 with 48 GPIO and
# eight ADC inputs, the QFN-60 with 30 and four (the package is a -D, and
# what it decides is stated once in brio/rp2350/device.hpp). The RISC-V
# half puts third_party/pico-sdk/rp2350/no_core FIRST on the include
# path, where the device header's unconditional include of core_cm33.h
# resolves to a stub; no other build ever sees that directory.
#
# Positive: every test/family_rp2350/*.cpp must COMPILE in all four.
# Negative: every test/family_rp2350/neg/*.cpp must FAIL to compile -
# in the ARM and the RISC-V build of the package the refusal is about.
# A negative whose name begins with `qfn60_` is a refusal the SMALLER
# package makes (a pad the QFN-60 has not got, which the QFN-80 brings
# out perfectly well), so it is built for that package; every other
# negative is built for the QFN-80.
#
# No CMake coupling on purpose (same as the other scripts): the compilers
# are called directly and the sweep needs no hardware.
#
# Usage: brio check rp2350            all TUs
#        brio check rp2350 pin        only TUs/negatives matching "pin"
#
# The compiles run several at once, within the job limit, and the lines
# print in the order of a serial run, TU by TU (cli/checks/par.sh, which
# also holds the run's temporary files).
set -u
cd "$(dirname "$0")/../.."

ARM_CXX=/sw/arm-none-eabi/bin/arm-none-eabi-g++
RV_CXX=/sw/riscv32-unknown-elf/bin/riscv32-unknown-elf-g++
# A compiler that is not installed must not pass for a refusal (a
# command that cannot start fails like a TU that did not compile). The
# Arm half stands on its own toolchain, so a missing RISC-V one is
# reported, counted as a failure, and its half left unchecked.
[ -x "$ARM_CXX" ] || { echo "$(basename "$0"): the compiler $ARM_CXX is not installed - nothing checked" >&2; exit 2; }
RV_MISSING=0
[ -x "$RV_CXX" ] || { echo "$(basename "$0"): the compiler $RV_CXX is not installed - the RISC-V half is NOT checked" >&2; RV_MISSING=1; }

COMMON="-std=gnu++23 -Os -Wall -Wextra -Werror -fno-exceptions -fno-rtti -c \
        -DBRIO_RP2350_FLASH_KB=16384 \
        -Ibrio -Ithird_party/pico-sdk/rp2350/CMSIS -Ithird_party/pico-sdk/rp2350"
ARM_FLAGS="-mcpu=cortex-m33 -mthumb -mfloat-abi=hard -mfpu=fpv5-sp-d16 $COMMON \
           -Ithird_party/cmsis-core"
RV_FLAGS="-march=rv32ima_zicsr_zifencei_zba_zbb_zbs_zbkb_zca_zcb_zcmp -mabi=ilp32 $COMMON \
          -Ithird_party/pico-sdk/rp2350/no_core"

FILTER="${1:-}"
fail=$RV_MISSING
. cli/checks/par.sh
. cli/checks/rt_check.sh

# compile <tu> <arch> <pins> -> 0 when it compiled (run through par_run)
compile() {
    case "$2" in
        arm) $ARM_CXX $ARM_FLAGS -DBRIO_RP2350_PACKAGE_PINS="$3" "$1" -o /dev/null ;;
        *)   $RV_CXX  $RV_FLAGS  -DBRIO_RP2350_PACKAGE_PINS="$3" "$1" -o /dev/null ;;
    esac
}

sweep() {
for tu in test/family_rp2350/*.cpp; do
    [ -e "$tu" ] || continue
    case "$tu" in *"$FILTER"*) ;; *) continue ;; esac
    line="$(basename "$tu" .cpp):"
    for arch in arm riscv; do
        [ "$arch" = riscv ] && [ "$RV_MISSING" = 1 ] && continue
        for pins in 80 60; do
            if par_run compile "$tu" "$arch" "$pins"; then
                line="$line $arch/$pins"
            else
                line="$line $arch/$pins:FAIL"
                fail=1
                sed "s/^/    /" "$PAR_OUT" | head -15
            fi
        done
    done
    echo "POS $line"
done

for tu in test/family_rp2350/neg/*.cpp; do
    [ -e "$tu" ] || continue
    case "$tu" in *"$FILTER"*) ;; *) continue ;; esac
    base="$(basename "$tu" .cpp)"
    case "$base" in qfn60_*) pins=60 ;; *) pins=80 ;; esac
    line="$base:"
    for arch in arm riscv; do
        [ "$arch" = riscv ] && [ "$RV_MISSING" = 1 ] && continue
        par_neg compile "$tu" "$arch" "$pins"
        case $? in
            0) line="$line $arch/$pins:COMPILED(BAD)"; fail=1 ;;
            1) line="$line $arch/$pins:refused" ;;
            2) line="$line $arch/$pins:DID-NOT-COMPILE-CLEANLY"; fail=1 ;;
            4) line="$line $arch/$pins:REFUSED-WITHOUT-ITS-MESSAGE"; fail=1 ;;
            *) line="$line $arch/$pins:UNKNOWN"; fail=1 ;;
        esac
    done
    echo "NEG $line"
done

# The runtime (design/runtime.md), over this family's own compiler and
# flags: cli/checks/rt_check.sh. Runs unfiltered or as `brio check rp2350 rt`.
case "rt" in *"$FILTER"*)
    par_show rt_check m33 "$ARM_CXX" $ARM_FLAGS || fail=1
    par_show ram_text_check m33 "$ARM_CXX" test/family_rp2350/flash.cpp $ARM_FLAGS -DBRIO_RP2350_PACKAGE_PINS=80 || fail=1
    if [ "$RV_MISSING" = 0 ]; then
        par_show rt_check hazard3 "$RV_CXX" $RV_FLAGS || fail=1
        par_show ram_text_check hazard3 "$RV_CXX" test/family_rp2350/flash.cpp $RV_FLAGS -DBRIO_RP2350_PACKAGE_PINS=80 || fail=1
    fi
    ;;
esac
}
par_sweep sweep

[ "$fail" -eq 0 ] && echo "check_rp2350: OK" || echo "check_rp2350: FAILURES"
exit "$fail"
