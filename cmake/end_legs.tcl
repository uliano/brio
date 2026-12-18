# ============================================================================
#  end_legs.tcl - a flash ends every leg of a bench letter, and every
#  pending panic record, and parks the core before its reset
#  (brio_park_core, below).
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
#
#  A flash ends every pending panic record too. The kernel's record
#  (brio/kernel/panic.hpp) lives in the same RAM, at the address the NEW
#  image gives it, and what the RAM holds there is whatever an earlier
#  image left: its own record never taken, a word of its .bss or of its
#  stack. A record's sixteen-bit magic cannot tell the image that wrote
#  it, so a new image would report another program's panic, or a word that
#  only looks like one, as its own. BRIO_PANIC_RECORDS lists the addresses
#  of the new image's records (one per platform type: one, or one per core
#  on the RP2040 and the RP2350), empty or unset for an image that keeps
#  none, and brio_end_legs reads each one's four bytes, then writes zero
#  over its magic, two bytes. A record the read finds valid (the magic
#  0xB210, little-endian: 0x10 then 0xb2) is said before it goes - the
#  panic of the image the board ran last, when the flash rewrites the same
#  image over a board a panic stopped -
#
#      brio: a panic record was pending at <address> (code <c>, context
#      <x>): cleared by the flash
#
#  so that its code and context reach the flash's console instead of
#  vanishing. A read that fails says nothing and the write follows; a
#  write that fails is reported on one line,
#
#      brio: the panic record at <address> could not be cleared (<error>):
#      the new image may report a record an earlier image left
#
#  and the session goes on, as for the letter record.
# ============================================================================

proc brio_end_legs {} {
    brio_end_letter
    brio_end_panic_records
    brio_park_core
}

# The core parked on the new image's spin loop before the reset that
# starts it. `program` leaves the core halted where OpenOCD's last loader
# stopped - the verify checksum's BKPT, inside the work area - and the
# work-area backup then writes back over that loader what the RAM held
# before: data the previous program left there. The ST-LINK's reset
# (OpenOCD's hla target, hl_assert_reset()) writes DHCSR = DBGKEY |
# C_DEBUGEN before it requests the reset, and that write clears C_HALT:
# the halted core runs from the loader's PC, over that data, until the
# reset request lands a USB transaction later. Executed data faults, and
# the new image's fault vector - already in flash - writes a panic record
# the first boot reports. BRIO_PARK is the address of the image's
# Default_Handler (`b .` in a release build), set by whoever sources
# this file, empty or unset for none; one `step` there writes the PC and
# leaves the core halted on an instruction that only branches to itself.
# Only the hla target: the cortex_m target's reset never clears C_HALT on
# a core whose C_DEBUGEN is set, and no other core brio programs has
# this sequence. A failure never fails the flash: reported on one line,
#
#     brio: the core could not be parked at <address> (<error>): the
#     reset may run what the RAM holds
#
# and the session goes on to its reset.
proc brio_park_core {} {
    global BRIO_PARK
    if {![info exists BRIO_PARK] || $BRIO_PARK eq ""} {
        return
    }
    if {[catch {[target current] cget -type} type] || $type ne "hla_target"} {
        return
    }
    if {[catch {step $BRIO_PARK} error]} {
        echo "brio: the core could not be parked at $BRIO_PARK\
              ([brio_one_line $error]): the reset may run what the RAM holds"
    }
}

# The letter record: a declared leg ended, a hang kept.
proc brio_end_letter {} {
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

# Every panic record of the new image: its magic cleared.
proc brio_end_panic_records {} {
    global BRIO_PANIC_RECORDS
    if {![info exists BRIO_PANIC_RECORDS]} {
        return
    }
    foreach address $BRIO_PANIC_RECORDS {
        if {![catch {read_memory $address 8 4} was] &&
            [lindex $was 0] == 0x10 && [lindex $was 1] == 0xb2} {
            echo "brio: a panic record was pending at $address (code\
                  [lindex $was 2], context [lindex $was 3]): cleared by the flash"
        }
        if {[catch {write_memory $address 8 {0 0}} error]} {
            echo "brio: the panic record at $address could not be cleared\
                  ([brio_one_line $error]): the new image may report a record an\
                  earlier image left"
        }
    }
}

# An error's text on one line: OpenOCD's messages may span several.
proc brio_one_line {text} {
    return [string trim [regsub -all {\s+} $text " "]]
}

# ----------------------------------------------------------------------------
#  brio_start_image <family> - the last reset of a session that programmed
#  an STM32F4, STM32G0, STM32G4 or STM32H5, and the debug-in-low-power
#  bits taken down before the image runs. `brio flash` (cli/bench/flash.py) and each
#  of those families' <app>-upload targets call it after brio_end_legs, in
#  place of `reset run`, so the two paths leave a board alike.
#
#  The four target scripts set the DBGMCU's debug-in-low-power bits in
#  their examine-end hooks ("enable debug during low power modes"), the
#  target is re-examined at every reset OpenOCD issues, and the register
#  is reset by a power-on alone. With DBG_STOP set HCLK, SysTick and the
#  core domain keep running inside a Stop: measured on the STM32G0B1RE, a
#  Stop with the kernel tick armed lasted 1 ms instead of its 250; on the
#  STM32F446RE every regulator variant woke in the same 4545 us and
#  PWR_CSR.UDRDY never rose. A program's own clear at boot did not stand
#  behind the session on the F446. So the core is reset and HALTED at its
#  reset vector (no firmware has run, every RCC gate at its reset value),
#  the bits are cleared, and only then does it run.
#
#    stm32g0  DBGMCU_CR (0x40015804) cleared, its RCC gate (APBENR1 bit 27)
#             opened for the write and closed again. With every bit down
#             an image in Stop or Standby cannot be examined: the session
#             connects under reset (the Nucleo's ST-LINK drives NRST).
#    stm32h5  DBGMCU_CR (0xE0044004) and DBGMCU_APB1LFZR (0xE0044008)
#             cleared through the access port the target script calls ap0
#             (RM0481 66.12.4; no clock gate, read back 0 on both bench
#             boards); the session connects under reset too.
#    stm32g4  DBGMCU_CR (0xE0042004) to DBG_SLEEP alone and DBGMCU_APB1FZR1
#             (0xE0042008) cleared (RM0440 47.16: reset by a power-on alone;
#             no clock gate). DBG_SLEEP is kept so that HCLK runs in Sleep
#             (47.16.3) and a later session can halt the idle WFI of every
#             image; ES0430 2.2.7's wrong fetch after a WFI with it set is
#             cured in the image (stm32g4/platform.hpp's idle()). Even so a
#             read over the system bus while the image sleeps came back
#             wrong on the bench (flash, GPIO and RCC alike; the private
#             peripheral bus read right): docs/stm32g4/README.md, "Debug".
#             The session connects under reset.
#    stm32f4  DBG_STOP and DBG_STANDBY cleared, DBG_SLEEP left SET
#             (0xE0042004 = 1): with it clear HCLK stops in Sleep (RM0390
#             33.16.1, RM0383 23.16.1), the idle WFI of every image, and a
#             probe with no NRST to connect under reset - the black pill's
#             - answered "examination failed" at every later session.
# ----------------------------------------------------------------------------
proc brio_start_image {family} {
    reset halt
    switch -- $family {
        stm32g0 {
            mmw 0x4002103C 0x08000000 0
            mww 0x40015804 0x00000000
            mmw 0x4002103C 0 0x08000000
        }
        stm32h5 {
            stm32h5x.ap0 mww 0xE0044004 0
            stm32h5x.ap0 mww 0xE0044008 0
        }
        stm32f4 {
            mww 0xE0042004 0x00000001
        }
        stm32g4 {
            mww 0xE0042004 0x00000001
            mww 0xE0042008 0x00000000
        }
        default {
            error "brio_start_image: no ending for family '$family'"
        }
    }
    resume
}
