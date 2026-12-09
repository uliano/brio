# The runtime's part of the family checks (design/runtime.md), the same for
# every 32-bit family and sourced by each family's script, which passes its
# own compiler and flags - so the runtime is checked by every compiler that
# builds it, for every ISA and ABI a family builds for. Not a check of its
# own: `brio check <stratum>` runs it, or `brio check <stratum> rt` alone.
#
# rt_check <label> <cxx> <flags...>
#   brio/rt/rt.cpp must compile warning-free with the family's flags, at the
#   -Os the images use AND at -O3, where GCC's loop recognition turns the
#   file's copy and fill loops into calls to memcpy and memset when the
#   file's guard is missing (measured) - and in both objects no function
#   may call one of the seven functions the file defines, itself or
#   another. The calls are read in the disassembly with its relocations,
#   so a failure names the caller.
#
# ram_text_check <label> <cxx> <tu> <flags...>
#   A family whose flash driver runs code from RAM while the flash is
#   disconnected (the section .ram_text) compiles that driver's fixture and
#   no relocation of .ram_text may name one of the seven: they live in
#   flash, and a call to one from there would fault.
#
# Both print one line and return non-zero on a failure, and write their
# objects under PAR_DIR (cli/checks/par.sh), the run's own directory, named
# by the label and the shell's own process so two jobs never share one. A
# missing objdump or readelf beside the compiler, or one that fails on the
# object, is a failure: an empty disassembly would read as "no call".

RT_SEVEN='memcpy|memmove|memset|memcmp|strlen|memchr|abort'

# The readelf and the objdump beside a compiler: <prefix>-g++ -> <prefix>-readelf.
rt_readelf() { printf '%s\n' "${1%g++}readelf"; }
rt_objdump() { printf '%s\n' "${1%g++}objdump"; }

# The calls any function of the object makes to one of the seven, as
# "caller->callee", read from the disassembly with its relocations: a line
# "<name>:" opens a function, a call relocation inside it names its target.
# Returns non-zero, printing nothing, when the disassembly cannot be read.
rt_calls_among_seven() {
    local dis
    dis="$("$1" -dr "$2" 2>/dev/null)" || return 1
    printf '%s\n' "$dis" \
        | awk -v seven="$RT_SEVEN" '
            /^[0-9a-f]+ <[^>]+>:$/ {
                match($0, /<[^>]+>/); name = substr($0, RSTART + 1, RLENGTH - 2)
                if (name !~ /^\.L/) cur = name   # a local label inside a function is not a new one
                next
            }
            /R_(ARM_THM_CALL|ARM_THM_JUMP24|ARM_CALL|ARM_JUMP24|RISCV_CALL|RISCV_CALL_PLT|RISCV_JAL)/ {
                sym = $NF; sub(/[+-].*/, "", sym)
                if (sym ~ ("^(" seven ")$")) print cur "->" sym
            }' \
        | sort -u | tr '\n' ' '
}

rt_check() {
    local label="$1" cxx="$2"; shift 2
    local od; od="$(rt_objdump "$cxx")"
    local obj="${PAR_DIR:?}/rt.$label.$BASHPID.o" err="${PAR_DIR:?}/rt.$label.$BASHPID.err" line="RT $label:" ok=0 opt calls
    if [ ! -x "$od" ]; then
        echo "RT $label: NO-OBJDUMP ($od is not installed - the calls cannot be read)"
        return 1
    fi
    for opt in -Os -O3; do
        if ! "$cxx" "$@" "$opt" -c brio/rt/rt.cpp -o "$obj" 2>"$err"; then
            line="$line $opt:COMPILE-FAIL"; ok=1
            sed "s/^/    /" "$err" | head -15
            continue
        fi
        if ! calls="$(rt_calls_among_seven "$od" "$obj")"; then
            line="$line $opt:OBJDUMP-FAILED"; ok=1
        elif [ -n "$calls" ]; then
            line="$line $opt:CALLS-ONE-OF-THE-SEVEN($calls)"; ok=1
        else
            line="$line $opt"
        fi
    done
    rm -f "$obj"
    echo "$line"
    return "$ok"
}

ram_text_check() {
    local label="$1" cxx="$2" tu="$3"; shift 3
    local re; re="$(rt_readelf "$cxx")"
    local obj="${PAR_DIR:?}/ram_text.$label.$BASHPID.o" err="${PAR_DIR:?}/ram_text.$label.$BASHPID.err" calls
    if [ ! -x "$re" ]; then
        echo "RAM $label: NO-READELF ($re is not installed - the relocations cannot be read)"
        return 1
    fi
    if ! "$cxx" "$@" -c "$tu" -o "$obj" 2>"$err"; then
        echo "RAM $label: $(basename "$tu"):COMPILE-FAIL"
        sed "s/^/    /" "$err" | head -15
        return 1
    fi
    if ! "$re" -SW "$obj" | grep -q '\.ram_text'; then
        echo "RAM $label: $(basename "$tu"):NO-.ram_text (the fixture no longer instantiates the RAM code)"
        rm -f "$obj"; return 1
    fi
    # Only the relocation sections that belong to .ram_text: readelf prints
    # a header per section, so keep the lines between such a header and the
    # next one.
    calls="$("$re" -rW "$obj" \
        | awk "/^Relocation section '\\.rela?\\.ram_text/ {on = 1; next} /^Relocation section/ {on = 0} on" \
        | grep -o -w -E "$RT_SEVEN" | sort -u | tr '\n' ' ')"
    rm -f "$obj"
    if [ -n "$calls" ]; then
        echo "RAM $label: .ram_text CALLS $calls- code that runs with the flash disconnected"
        return 1
    fi
    echo "RAM $label: .ram_text calls none of the seven"
}
