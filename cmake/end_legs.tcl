# ============================================================================
#  end_legs.tcl - a flash ends every leg of a bench letter.
#
#  A bench letter that resets the board on purpose declares it first, and
#  the declaration marks the letter record in RAM deliberate
#  (brio/util/testbench.hpp, "The breadcrumb"); the boot after the reset
#  resumes the letter's next leg only when it finds that mark. The record
#  lives in RAM the startup code never zeroes, and a flash keeps that RAM
#  (docs/probes/README.md, "What survives a flash"), so a board reflashed
#  between a leg's declaration and its reset would find the mark and
#  resume a leg nobody asked for. Every OpenOCD session that programs a
#  brio image - `brio flash` (cli/bench/flash.py) and each family's
#  <app>-upload target - sources this file, sets BRIO_LETTER_CRUMB to the
#  record's address and calls brio_end_legs after `program` and before
#  the reset that starts the new image, with the core halted.
#
#  brio_end_legs reads the record's magic, two bytes, and when they are
#  the deliberate magic (0xB7DE, little-endian: 0xDE then 0xB7) it writes
#  zero over them: no record, and no leg resumes. A running record - a
#  letter that hung, 0xB7C1 - is left as it is, so the first letter the
#  new image runs reports the hang, which is what the record is for. The
#  accesses are bytes, which every memory access port and debug module
#  brio programs through performs. BRIO_LETTER_CRUMB empty or unset: the
#  image keeps no record (no bench suite), and nothing is read.
#
#  A read or a write that fails never fails the flash: the image is
#  programmed and verified by then, and an error out of this procedure
#  would end the OpenOCD session before the reset that starts it, leaving
#  the board halted. Each failure is caught and reported on one line,
#
#      brio: the letter record at <address> could not be read (<error>):
#      a leg it declared, if any, is not ended by this flash
#
#      brio: the letter record at <address> held a declared leg and could
#      not be cleared (<error>): the new image may resume that leg
#
#  (each one line on the console), and the session goes on to its
#  starting reset. A leg left in place resumes at the new image's first
#  boot, and the judge reads that boot's letters as it reads any other.
# ============================================================================

proc brio_end_legs {} {
    global BRIO_LETTER_CRUMB
    if {![info exists BRIO_LETTER_CRUMB] || $BRIO_LETTER_CRUMB eq ""} {
        return
    }
    if {[catch {read_memory $BRIO_LETTER_CRUMB 8 2} magic]} {
        echo "brio: the letter record at $BRIO_LETTER_CRUMB could not be read\
              ([brio_one_line $magic]): a leg it declared, if any, is not ended by this flash"
        return
    }
    if {[lindex $magic 0] == 0xde && [lindex $magic 1] == 0xb7} {
        if {[catch {write_memory $BRIO_LETTER_CRUMB 8 {0 0}} error]} {
            echo "brio: the letter record at $BRIO_LETTER_CRUMB held a declared leg and\
                  could not be cleared ([brio_one_line $error]): the new image may resume\
                  that leg"
            return
        }
        echo "brio: the letter record held a declared leg: ended by the flash"
    }
}

# An error's text on one line: OpenOCD's messages may span several.
proc brio_one_line {text} {
    return [string trim [regsub -all {\s+} $text " "]]
}
