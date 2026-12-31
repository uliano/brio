/*
 * sim_rng_v1.hpp
 *
 * ST's random number generator, version 1, made of RAM: the peripheral that
 * brio/st/rng_v1.hpp drives, in the two designs that stand behind its
 * registers. Beside it SimRng, the chip's table that puts the driver on it.
 *
 *     using Table = brio::SimRng<true>;                 // with the conditioning stage
 *     using Rng = brio::RngV1<Table>;
 *     Table::power({.access = 2});                      // the machine at time zero
 *     Rng::init(brio::SimClock<64'000'000>{});          // the driver, unchanged
 *
 * The model is written from the manuals: RM0090 chapter 24 for the older
 * design (a word at a time, forty RNG clocks after the last was read) and
 * RM0440 chapter 26 for the later (sets of four words, one in the output
 * buffer and one behind it). Its unit of time is HCLK, and `hclk_per_rng` is
 * how many of them an RNG clock lasts.
 *
 * WHAT A TEST CAN BREAK. rng_clock(n) slows the RNG clock, 0 stopping it;
 * bad_noise(on) makes the noise source fail its test for as long as it
 * stands; repeat_next() makes the next word equal to the last one;
 * fail_between() stages a seed error between a status read and the data read
 * after it, whose word is then zero (26.7.3, RM0386 19.3.5);
 * raw_bits_left(on) leaves the later design enough raw bits at the stop for
 * one more set, made once there is room for it, RNGEN clear or not, which the
 * manual allows and does not promise (26.3.3, 26.3.8). The words made of the
 * bad noise are remembered: tainted(w) says whether a program was given one.
 *
 * Its words come from a fixed sequence, never zero and never twice in a row.
 *
 * WCH'S BUILD of the older design (SimRngWch) differs as was measured on a
 * CH32V303VCT6 (docs/ch32vx03/rng.md), each fact at its worst: no reset line; a
 * word standing at a disable stands on through the next enable; the first
 * word after an enable is zero, and so is the second, which was seen once in
 * thousands; DRDY rises over an unchanged word, one in `repeats_every`; SEIS
 * stands at power-up.
 *
 * WHAT IT REPORTS as a breach, beside what the registers' description
 * forbids: any access with the clock gate closed; in the older design RNG_DR
 * read when DRDY says there is no word (24.4.3), or while a seed error
 * stands or is latched (24.3.2). The later design answers zero to the first,
 * and its recovery reads the register through both.
 */

#pragma once

#include <stdint.h>

#include <algorithm>
#include <string>
#include <utility>
#include <vector>

#include "host/sim_bus.hpp"
#include "host/sim_chip.hpp"
#include "host/sim_registers.hpp"
#include "st/regs/rng_v1.hpp"
#include "st/rng_v1.hpp"

namespace brio {

class SimRngV1 {
public:
    using Regs = RngV1Regs;
    using Cr = Regs::Cr;
    using Sr = Regs::Sr;

    SimRngV1(const char* name, bool conditions, bool wch = false)
        : conditions_(conditions), wch_(wch), regs_(Regs::block, name) {
        power_on();
    }
    SimRngV1(const SimRngV1&) = delete;
    SimRngV1& operator=(const SimRngV1&) = delete;

    /// The registers as the driver sees them.
    Regs::Block<SimWord> block{};

    // ---- the RCC's side --------------------------------------------------------

    void bus_clock(bool on) { gate_ = on; }
    bool bus_clock() const { return gate_; }
    void reset() {
        regs_.reset();
        standing_ = 0;
        behind_ = false;
        raw_ = false;
        taint_ = 0;
        due_ = SimBus::never;
    }
    void power_on() {
        gate_ = false;
        hclk_per_rng_ = 4;
        noise_ok_ = true;
        repeat_ = between_ = raw_left_ = false;
        tainted_.clear();
        words_ = 0;
        then_ = nullptr;
        zeros_ = 0;
        reset();
        if (wch_) {
            regs_.set(Sr::reg, Sr::seis, 1);
        }
    }

    // ---- what a test breaks ------------------------------------------------------

    void rng_clock(uint32_t hclk_per_rng) {
        hclk_per_rng_ = hclk_per_rng;
        monitor();
    }
    void bad_noise(bool on) {
        noise_ok_ = !on;
        if (on && enabled()) {
            seed_error();
        } else if (!on && conditions_) {
            round();   // SECS falls with the next good sequence
        }
    }
    void repeat_next() { repeat_ = true; }
    void fail_between() { between_ = true; }
    void raw_bits_left(bool on) { raw_left_ = on; }
    /// Do this to the generator when `words` more words have been taken: a
    /// fault in the middle of a verb that waits.
    void after(uint32_t words, void (*what)(SimRngV1&)) {
        then_at_ = words_ + words;
        then_ = what;
    }
    /// Words handed out since the power came on.
    uint32_t words() const { return words_; }
    bool tainted(uint32_t w) const { return std::find(tainted_.begin(), tainted_.end(), w) != tainted_.end(); }

    /// The interrupt line's level.
    bool raised() const {
        const uint32_t sources = regs_.get(Sr::reg) & (Sr::drdy | Sr::seis | Sr::ceis);
        return regs_.has(Cr::reg, Cr::ie) && sources != 0u && (!conditions_ || enabled());   // 26.4's note
    }

    // ---- the bus's side ----------------------------------------------------------

    uint32_t read(uint32_t offset, uint8_t) {
        if (!open("read")) {
            return 0;
        }
        return offset == Regs::Dr::reg.offset ? take() : regs_.software_read(offset);
    }

    void write(uint32_t offset, uint32_t value, uint8_t bytes) {
        if (!open("written")) {
            return;
        }
        const bool was = enabled();
        regs_.software_write(offset, value, bytes);
        if (enabled() && !was) {
            start();
        } else if (!enabled() && was) {
            stop();
        }
        monitor();
    }

    uint64_t next() const { return due_; }
    void run() {
        due_ = SimBus::never;
        if (!noise_ok_) {
            seed_error();
            round();   // the test runs again on the next bits
            return;
        }
        if (conditions_) {
            regs_.set(Sr::reg, Sr::secs, 0);
        }
        if (standing_ == 0u) {
            standing_ = set();
        } else {
            behind_ = true;
        }
        regs_.set(Sr::reg, Sr::drdy, 1);
        round();
    }

private:
    bool enabled() const { return regs_.has(Cr::reg, Cr::rngen); }
    uint8_t set() const { return conditions_ ? 4 : 1; }
    uint32_t divisor() const { return conditions_ ? 32 : 16; }
    bool clock_ok() const {
        return hclk_per_rng_ != 0u && (regs_.has(Cr::reg, Cr::ced) || hclk_per_rng_ <= divisor());
    }
    /// 24.2, or 26.5 with its floor of 213 AHB cycles.
    uint64_t period() const {
        return conditions_ ? std::max<uint64_t>(16u * hclk_per_rng_, 213u) : 40u * uint64_t{hclk_per_rng_};
    }

    void start() {
        if (!conditions_) {   // "reinitialize and restart" (24.3.2)
            regs_.set(Sr::reg, Sr::secs, 0);
            if (wch_) {
                taint_ = taint_ != 0u && standing_ != 0u ? 1 : 0;
                old_ = standing_ != 0u;
                zeros_ = 2;
            } else {
                regs_.set(Sr::reg, Sr::drdy, 0);
                standing_ = 0;
                taint_ = 0;
            }
        }
        if (clock_ok() && (conditions_ || standing_ == 0u)) {
            due_ = SimBus::now() + (conditions_ ? 192u * uint64_t{hclk_per_rng_} + 213u : period());
        }
    }
    void stop() {
        due_ = SimBus::never;
        raw_ = conditions_ && raw_left_;
        round();
    }

    /// The next word or set, if there is room and nothing is wrong.
    void round() {
        const bool room = conditions_ ? !behind_ : standing_ == 0u;
        const bool held = !conditions_ && regs_.has(Sr::reg, Sr::secs);
        if (raw_ && !enabled() && room && due_ == SimBus::never) {
            raw_ = false;
            due_ = SimBus::now() + 213u;   // a conditioning round alone (26.3.3)
        }
        if (due_ == SimBus::never && enabled() && clock_ok() && room && !held) {
            due_ = SimBus::now() + period();
        }
    }

    void monitor() {
        const bool slow = enabled() && !clock_ok();
        const bool was = regs_.has(Sr::reg, Sr::cecs);
        regs_.set(Sr::reg, Sr::cecs, slow ? 1 : 0);
        if (slow && !was) {
            regs_.set(Sr::reg, Sr::ceis, 1);
            due_ = SimBus::never;
        } else if (!slow && was) {
            round();
        }
    }

    void seed_error() {
        regs_.set(Sr::reg, Sr::secs, 1);
        regs_.set(Sr::reg, Sr::seis, 1);
        due_ = SimBus::never;
        taint_ = 12;   // what the pipeline may hold (26.3.7)
    }

    uint32_t take() {
        if (!conditions_ && (regs_.get(Sr::reg) & (Sr::secs | Sr::seis)) != 0u && !(wch_ && !enabled())) {
            regs_.breach("DR read under a seed error (24.3.2)");
        }
        if (standing_ == 0u) {
            if (!conditions_) {
                regs_.breach("DR read with DRDY clear (24.4.3)");
            }
            return 0;
        }
        const bool bad = taint_ != 0u;
        if ((conditions_ || wch_) && bad) {
            --taint_;   // a word gone; a read that found none took nothing
        }
        ++words_;
        const bool zero = zeros_ != 0u && !old_;
        old_ = false;
        if (--standing_ == 0u) {
            standing_ = behind_ ? set() : 0;
            behind_ = false;
            regs_.set(Sr::reg, Sr::drdy, standing_ != 0u ? 1 : 0);
            round();
        }
        if (between_) {
            between_ = false;
            seed_error();
            regs_.set(Sr::reg, Sr::secs, 0);   // one faulty sequence, and the noise is good again
            round();
            return 0;
        }
        if (zero) {
            --zeros_;
            return 0;
        }
        if (!repeat_ && !(wch_ && words_ % repeats_every == 0u)) {
            do {
                draw_ ^= draw_ << 13;   // Marsaglia's xorshift: every value but zero, once a turn
                draw_ ^= draw_ >> 17;
                draw_ ^= draw_ << 5;
            } while (draw_ == 0u);
        }
        repeat_ = false;
        if (then_ != nullptr && words_ == then_at_) {
            std::exchange(then_, nullptr)(*this);
        }
        if (bad) {
            tainted_.push_back(draw_);
        }
        return draw_;
    }

    bool open(const char* how) {
        if (!gate_) {
            regs_.breach(std::string(how) + " with the bus clock closed");
        }
        return gate_;
    }

    static constexpr uint32_t repeats_every = 7;   // 6 to 15 in a hundred, measured

    const bool conditions_;
    const bool wch_;
    SimRegisters regs_;
    bool gate_ = false;
    uint32_t hclk_per_rng_ = 4;
    bool noise_ok_ = true;
    bool repeat_ = false;
    bool between_ = false;
    bool raw_left_ = false;
    bool raw_ = false;        // the raw bits of one more set, the generator stopped
    uint8_t standing_ = 0;    // words left in the output buffer
    bool behind_ = false;     // a set made and waiting behind them
    uint8_t zeros_ = 0;       // zero words still to come after the enable
    bool old_ = false;        // the word standing is of before the enable
    uint8_t taint_ = 0;       // words still to come that may be of the bad noise
    uint64_t due_ = SimBus::never;
    uint32_t words_ = 0;
    uint32_t then_at_ = 0;
    void (*then_)(SimRngV1&) = nullptr;
    uint32_t draw_ = 0x2545'F491u;
    std::vector<uint32_t> tainted_;
};

/// A chip with one such generator (RngV1Chip), of the later design or of the
/// older one, or of the older one as WCH builds it.
template <bool with_conditioning, bool wch = false>
struct SimRng : SimChip {
    static constexpr bool conditions = with_conditioning;
    static constexpr uint8_t first_words = wch ? 2 : 1;
    static constexpr bool random_words = !wch;
    static constexpr uint8_t line = 31;

    static SimRngV1& model() { return model_; }

    static RngV1Regs::Block<SimWord>& regs() { return model_.block; }
    static void bus_clock(bool on) {
        SimBus::idle();
        model_.bus_clock(on);
    }
    static bool bus_clock() {
        SimBus::idle();
        return model_.bus_clock();
    }
    static void reset()
        requires(!wch)
    {
        SimBus::idle();
        model_.reset();
    }
    /// Whether the RNG clock's source starts: a test's to clear.
    static inline bool source_starts = true;
    template <typename Clock>
    static bool start_clock() {
        return source_starts;
    }

    /// The machine at time zero, the generator on its bus and its line.
    static void power(const SimPace& pace = {}) {
        SimChip::reset(pace);
        model_.power_on();
        source_starts = true;
        SimBus::attach(model_, &model_.block, sizeof model_.block);
        SimBus::wire(line, [](const void* m) { return static_cast<const SimRngV1*>(m)->raised(); }, &model_);
    }

private:
    static inline SimRngV1 model_{"RNG", with_conditioning, wch};
};

using SimRngWch = SimRng<false, true>;
static_assert(RngV1Chip<SimRng<true>> && RngV1Chip<SimRng<false>> && RngV1Chip<SimRngWch>);

} // namespace brio
