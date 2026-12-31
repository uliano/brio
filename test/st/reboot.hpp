/*
 * reboot.hpp (test/st)
 *
 * A letter that resets the board on purpose, and goes on after it. A suite
 * of a watchdog needs one: the thing it judges ends the program that judges
 * it. Such a letter is a row of LEGS. A leg arranges its reset, says so,
 * and keeps writing how long it has been waiting into memory the reset
 * leaves alone; the next boot reads that record, judges the leg, and starts
 * the next one or closes the letter.
 *
 *     // in the letter:            Reboot::begin('t', 1);
 *     //                           Wdg::force_reset();
 *     //                           Reboot::wait_for_reset(us(500));
 *     // in the suite's resume():  if (Reboot::resumed('t')) { judge; next leg or Reboot::end(); }
 *
 * The program calls the suite's resume() once at boot, after letters() and
 * before it serves the console. These letters are registered by name alone:
 * a watchdog once started is stopped by nothing but a reset, so they have
 * no place in the run of all letters.
 *
 * It asks of the desk, beside what SuiteTools does (test/st/suite_tools.hpp):
 *
 *   token()      a RebootToken in memory that a reset keeps and the start-up
 *                code does not touch (.noinit);
 *   ended_by()   which watchdog ended the run before this one, as the chip's
 *                reset flags tell it: `StReset::other` for neither, for both
 *                and for one of them beside another source. The desk reads
 *                the flags once at boot and clears them, so each leg sees
 *                its own reset alone;
 *   drain()      waits until the console's last byte has left;
 *   bench        with TestBench's verbs for a letter that spans a boot
 *                (brio/util/testbench.hpp).
 */

#pragma once

#include <stdint.h>

#include "suite_tools.hpp"

namespace brio {

enum class StReset : uint8_t { other, independent, window };

/// What a leg leaves for the boot after it.
struct RebootToken {
    uint32_t magic;
    uint8_t key;
    uint8_t leg;
    uint16_t pass;
    uint16_t fail;
    uint16_t stage;        ///< how far the leg got, in its own count
    uint32_t elapsed;      ///< cycles from the mark to the last look before the reset
    uint32_t note[6];      ///< figures of the letter's own
    uint32_t canary;
};

template <typename Desk>
struct Reboot : private SuiteTools<Desk> {
    using Tools = SuiteTools<Desk>;

    static constexpr uint32_t magic = 0x5AFE'B007;
    static constexpr uint32_t canary = 0xC3A5'5A3C;

    static volatile RebootToken& token() { return Desk::token(); }
    static uint32_t note(uint8_t i) { return token().note[i]; }
    static void note(uint8_t i, uint32_t value) { token().note[i] = value; }
    static uint16_t stage() { return token().stage; }
    static void stage(uint16_t n) { token().stage = n; }
    static uint32_t elapsed() { return token().elapsed; }

    /// Open a leg: the tally banked, the reset declared and the line that
    /// says so sent. The notes stay from the leg before, so a letter carries
    /// a figure along.
    static void begin(char key, uint8_t leg, const char* how) {
        volatile RebootToken& t = token();
        t.key = static_cast<uint8_t>(key);
        t.leg = leg;
        t.stage = 0;
        t.elapsed = 0;
        t.pass = Desk::bench.passed();
        t.fail = Desk::bench.failed();
        t.canary = canary;
        t.magic = magic;
        Desk::bench.deliberate_leg(how);
        Desk::drain();
    }

    /// Write the time since `mark` into the token until the reset comes, for
    /// `most` cycles. It returns only when the reset did not come, and the
    /// letter has failed: the token is dropped, so no later boot resumes it.
    static void wait_for_reset(uint32_t mark, uint32_t most) {
        for (;;) {
            const uint32_t spent = Desk::cycles() - mark;
            token().elapsed = spent;
            if (spent > most) {
                break;
            }
            Desk::idle();
        }
        token().magic = 0;
        Desk::bench.verdict("the reset came", false);
    }

    /// Whether this boot goes on with letter `key`: the leg it declared is on
    /// record and the bench's own record agrees. The letter's tally is
    /// restored, and leg() is the one to judge.
    static bool resumed(char key) {
        volatile RebootToken& t = token();
        if (t.magic != magic || t.canary != canary || t.key != static_cast<uint8_t>(key) || !Desk::bench.resumes(key)) {
            return false;
        }
        t.magic = 0;
        Desk::bench.resume_letter(key, t.pass, t.fail);
        return true;
    }
    static uint8_t leg() { return token().leg; }

    /// Close the letter at its last boot.
    static void end() { Desk::bench.end_letter(); }
};

} // namespace brio
