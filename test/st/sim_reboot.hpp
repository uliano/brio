/*
 * sim_reboot.hpp (test/st)
 *
 * The bench of a suite whose letters reset the machine (test/st/reboot.hpp),
 * on a PC: SimBench with the verbs TestBench has for a letter that spans a
 * boot, and the reset itself. A model's reset calls bite(), which throws, so
 * the program under it is gone at that instant wherever it was; run_letter()
 * catches it, puts the core back as a reset does, and calls the suite's
 * resume() as a board's main() would, until the letter ends.
 *
 *     Table::reset(pace, watchdog);
 *     Table::block.on_reset = [](const auto&) { brio::SimReboot::bite(brio::StReset::independent); };
 *     const brio::SimScore s = brio::SimReboot::run_letter(bench, letter, &Suite::resume);
 */

#pragma once

#include <stdint.h>

#include "host/platform.hpp"
#include "host/sim_bus.hpp"
#include "reboot.hpp"
#include "sim_bench.hpp"

namespace brio {

class SimRebootBench : public SimBench {
public:
    void verdict(const char* name, bool ok) { SimBench::verdict(name, tally(ok)); }
    template <typename V, typename L, typename U>
    bool within(const char* name, V value, L lo, U hi, const char* unit = "") {
        return tally(SimBench::within(name, value, lo, hi, unit));
    }
    template <typename V, typename U>
    bool at_most(const char* name, V value, U hi, const char* unit = "") {
        return tally(SimBench::at_most(name, value, hi, unit));
    }
    template <typename V, typename E>
    bool equals(const char* name, V value, E expected, const char* unit = "") {
        return tally(SimBench::equals(name, value, expected, unit));
    }

    uint16_t passed() const { return passed_; }
    uint16_t failed() const { return failed_; }
    void deliberate_leg(const char* how) {
        declared_ = running_;
        print(SimConsole{}, "  (", how, ")", crlf);
    }
    bool resumes(char key) const { return declared_ == key; }
    void resume_letter(char key, uint16_t pass, uint16_t fail) {
        running_ = key;
        declared_ = '\0';
        passed_ = pass;
        failed_ = fail;
    }
    void end_letter() { declared_ = '\0'; }

    /// The letter's start: nothing carried over.
    void open(char key) {
        running_ = key;
        declared_ = '\0';
        passed_ = failed_ = 0;
    }
    /// Whether a leg is declared and no boot has taken it up.
    bool waiting() const { return declared_ != '\0'; }

private:
    bool tally(bool ok) {
        ++(ok ? passed_ : failed_);
        return ok;
    }
    char running_ = '\0';
    char declared_ = '\0';
    uint16_t passed_ = 0;
    uint16_t failed_ = 0;
};

/// What a letter's key finds: a machine that has just booted, or one that
/// has run other letters since and does not boot for this one.
enum class SimBoot : uint8_t { fresh, running };

struct SimReboot {
    SimReboot() = delete;

    static inline RebootToken token{};
    static inline uint32_t resets = 0;

    [[noreturn]] static void bite(StReset by) {
        ended_by_ = by;
        ++resets;
        throw Bite{};
    }
    static StReset ended_by() { return ended_by_; }

    /// One letter from its key to its end, over as many boots as it takes.
    /// The score is the one its last boot carries: what the token brought
    /// across the resets, and not what the bench could have kept beside it.
    static SimScore run_letter(SimRebootBench& bench, const SimLetter& l, void (*resume)(), SimBoot found = SimBoot::fresh) {
        booted_ = found == SimBoot::fresh;
        bench_ = &bench;
        fn_ = l.fn;
        resume_ = resume;
        token = {};
        ended_by_ = StReset::other;
        resets = 0;
        bench.open(l.key);
        SimScore s = bench.run({l.key, l.title, &body});
        s.pass = bench.passed();
        s.fail = bench.failed();
        if (bench.waiting()) {
            ++s.fail;
            s.text += "  FAIL  a leg no boot resumed\n";
        }
        return s;
    }

private:
    struct Bite {};

    static void body() {
        bool first = true;
        for (uint32_t boot = 0; boot < 20u; ++boot) {
            try {
                if (booted_) {
                    resume_();
                }
                booted_ = true;
                if (first) {
                    fn_();
                }
                return;
            } catch (const Bite&) {
                first = false;
                HostPlatform::in_isr = false;
                HostPlatform::CriticalSection::depth = 0;
                for (uint8_t line = 0; line < SimBus::lines; ++line) {
                    SimBus::disable(line);
                    SimBus::clear_pending(line);
                }
            }
        }
        bench_->verdict("the letter ends within twenty boots", false);
    }

    static inline SimRebootBench* bench_ = nullptr;
    static inline void (*fn_)() = nullptr;
    static inline void (*resume_)() = nullptr;
    static inline bool booted_ = true;
    static inline StReset ended_by_ = StReset::other;
};

} // namespace brio
