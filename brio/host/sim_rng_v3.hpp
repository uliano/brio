/*
 * sim_rng_v3.hpp
 *
 * ST's random number generator, version 3, made of RAM: the peripheral that
 * brio/st/rng_v3.hpp drives. Beside it SimRng, the chip's table that puts the
 * driver on it.
 *
 *     using Rng = brio::RngV3<brio::SimRng>;
 *     brio::SimRng::power({.access = 2});               // the machine at time zero
 *     Rng::init(brio::SimClock<64'000'000>{});          // the driver, unchanged
 *
 * The model is written from RM0481 chapter 36: the initialization of table
 * 359, the period of 36.5, sets of four words, one in the output buffer and
 * one behind it (36.3.3), the reset of the conditioning by CONDRST and its
 * fall 2 AHB and 2 RNG clocks after (36.7.1). Its unit of time is HCLK, and an
 * RNG clock lasts `hclk_per_rng` of them. At power on that clock does not run,
 * and while it does not CONDRST does not fall, as was measured on the
 * STM32H562RG (docs/st/rng_v3.md).
 *
 * WHAT A TEST CAN BREAK. rng_clock(n) slows the RNG clock, 0 stopping it;
 * bad_noise(on) makes the noise source fail its test for as long as it
 * stands, which RNG_NSCR = 0 does as well, no oscillator being on;
 * fail_between() stages a seed error between a status read and the data read
 * after it, whose word is then zero (36.7.3); condrst_sticks(on) keeps
 * CONDRST from falling. Two switches take the other side where the manual
 * leaves it open: raw_bits_left(on) leaves enough raw bits at the stop for one
 * more set, made once there is room for it, RNGEN clear or not (36.3.3,
 * 36.3.8); secs_falls_with_seis(on) makes SECS fall when SEIS is cleared, ARDIS
 * being clear (36.7.1). clock_error_again(on) has CEIS rise once more, CECS
 * staying down, as the first word is read after a clock error that is over and
 * cleared: the STM32H562RG does so at some times and not at others. CONDRST
 * ends it. tainted(w) says whether a word came from a buffer that
 * a seed error had condemned.
 *
 * Its words come from a fixed sequence, never zero and never twice in a row.
 *
 * WHAT IT REPORTS as a breach, beside what the registers' description
 * forbids: any access with the clock gate closed; a configuration bit, RNG_NSCR
 * or RNG_HTCR written when the write is ignored, without CONDRST or under
 * CONFIGLOCK (36.7.1, 36.7.4, 36.7.5); CLKDIV or CED changed with RNGEN set; a
 * health-test word that is none of the recommended (36.7.5); RNG_DR read more
 * than four times after a status read that showed DRDY and no error, which is
 * the procedure of 36.3.5.
 */

#pragma once

#include <stdint.h>

#include <algorithm>
#include <string>
#include <vector>

#include "host/sim_bus.hpp"
#include "host/sim_chip.hpp"
#include "host/sim_registers.hpp"
#include "st/regs/rng_v3.hpp"
#include "st/rng_v3.hpp"

namespace brio {

class SimRngV3 {
public:
    using Regs = RngV3Regs;
    using Cr = Regs::Cr;
    using Sr = Regs::Sr;

    /// `nist_htcr` is the health-test word of the chip's certified
    /// configuration, one of the recommended.
    SimRngV3(const char* name, uint32_t nist_htcr) : nist_htcr_(nist_htcr), regs_(Regs::block, name) { power_on(); }
    SimRngV3(const SimRngV3&) = delete;
    SimRngV3& operator=(const SimRngV3&) = delete;

    /// The registers as the driver sees them.
    Regs::Block<SimWord> block{};

    // ---- the RCC's side --------------------------------------------------------

    void bus_clock(bool on) { gate_ = on; }
    bool bus_clock() const { return gate_; }
    void reset() {
        regs_.reset();
        fall_ = SimBus::never;
        released_ = false;
        restart();
    }
    void power_on() {
        gate_ = false;
        hclk_per_rng_ = 0;
        noise_ok_ = true;
        between_ = sticks_ = raw_left_ = secs_falls_ = again_ = false;
        tainted_.clear();
        reset();
    }

    // ---- what a test breaks ------------------------------------------------------

    void rng_clock(uint32_t hclk_per_rng) {
        hclk_per_rng_ = hclk_per_rng;
        fall_ = hclk_per_rng == 0u ? SimBus::never : fall_;
        let_fall();
        monitor();
    }
    void bad_noise(bool on) { noise_ok_ = !on; }
    void fail_between() { between_ = true; }
    void condrst_sticks(bool on) { sticks_ = on; }
    void raw_bits_left(bool on) { raw_left_ = on; }
    void secs_falls_with_seis(bool on) { secs_falls_ = on; }
    void clock_error_again(bool on) { again_ = on; }
    bool tainted(uint32_t w) const { return std::find(tainted_.begin(), tainted_.end(), w) != tainted_.end(); }

    /// The interrupt line's level (36.4: only while enabled).
    bool raised() const {
        return regs_.has(Cr::reg, Cr::ie) && enabled() && (regs_.get(Sr::reg) & (Sr::drdy | Sr::seis | Sr::ceis)) != 0u;
    }

    // ---- the bus's side ----------------------------------------------------------

    uint32_t read(uint32_t offset, uint8_t) {
        if (!open("read")) {
            return 0;
        }
        if (offset == Regs::Dr::reg.offset) {
            return take();
        }
        const uint32_t v = regs_.software_read(offset);
        if (offset == Sr::reg.offset && (v & (Sr::drdy | Sr::seis | Sr::ceis)) == Sr::drdy) {
            allowance_ = 4;
        }
        return v;
    }

    void write(uint32_t offset, uint32_t value, uint8_t bytes) {
        if (!open("written")) {
            return;
        }
        if (offset == Cr::reg.offset) {
            control(value, bytes);
        } else if (offset == Regs::Nscr::reg.offset || offset == Regs::Htcr::reg.offset) {
            const bool noise = offset == Regs::Nscr::reg.offset;
            if (locked() || !regs_.has(Cr::reg, Cr::condrst) || released_) {
                regs_.breach(std::string(noise ? "NSCR" : "HTCR") + " written where the write is ignored");
                return;
            }
            if (!noise && value != 0xAAC7u && value != Regs::Htcr::reg.reset && value != nist_htcr_) {
                regs_.breach("HTCR written with a value the manual does not recommend (36.7.5)");
            }
            regs_.software_write(offset, value, bytes);
        } else {
            regs_.software_write(offset, value, bytes);
            if (secs_falls_ && !regs_.has(Cr::reg, Cr::ardis) && !regs_.has(Sr::reg, Sr::seis)) {
                regs_.set(Sr::reg, Sr::secs, 0);
            }
        }
    }

    uint64_t next() const { return std::min(due_, fall_); }
    void run() {
        const uint64_t now = SimBus::now();
        if (fall_ <= now) {
            fall_ = SimBus::never;
            released_ = false;
            regs_.set(Cr::reg, Cr::condrst, 0);
            restart();
            go();
        }
        if (due_ <= now) {
            due_ = SimBus::never;
            work();
        }
    }

private:
    static constexpr uint32_t ahb = 203;   // a conditioning round (36.5)

    bool enabled() const { return regs_.has(Cr::reg, Cr::rngen); }
    bool locked() const { return regs_.has(Cr::reg, Cr::configlock); }
    bool condrst() const { return regs_.has(Cr::reg, Cr::condrst); }
    bool noise() const { return noise_ok_ && regs_.get(Regs::Nscr::reg) != 0u; }
    uint32_t cr() const { return regs_.get(Cr::reg); }
    bool clock_ok() const { return hclk_per_rng_ != 0u && (regs_.has(Cr::reg, Cr::ced) || hclk_per_rng_ < 32u); }

    // Table 359 and 36.5, in HCLK. `s` is a cycle of the noise's sampling.
    uint64_t s() const { return uint64_t{hclk_per_rng_} << Cr::clkdiv.in(cr()); }
    bool fast() const { return regs_.has(Cr::reg, Cr::nistc) && Cr::config1.in(cr()) == 0x18u; }
    uint32_t loops() const { return regs_.has(Cr::reg, Cr::nistc) ? 1u + (Cr::config3.in(cr()) & 3u) : 2u; }
    uint64_t startup() const {
        const uint32_t wait = Cr::config1.in(cr()) == 0x0Fu ? 192 : 16;
        const uint64_t samples = fast() ? 16u + 1035u * s() / hclk_per_rng_ : wait + 11u + 1024u * s() / hclk_per_rng_;
        return std::max<uint64_t>(samples * hclk_per_rng_, 13u * ahb);
    }
    uint64_t keys() const {
        return fast() ? std::max<uint64_t>(3u * 32u * s() + ahb, 32u * s() + 4u * ahb)
                      : std::max<uint64_t>((1u + 2u * loops()) * 128u * s() + ahb, 128u * s() + (2u * loops() + 2u) * ahb);
    }
    uint64_t period() const {
        return fast() ? std::max<uint64_t>(ahb, 32u * s()) : std::max<uint64_t>(ahb * loops(), 128u * loops() * s());
    }

    enum class Stage : uint8_t { startup, keys, running };

    /// The conditioning at its beginning, the buffers empty, the status clear.
    void restart() {
        stage_ = Stage::startup;
        standing_ = 0;
        behind_ = condemned_ = raw_ = echo_ = false;
        allowance_ = 0;
        due_ = SimBus::never;
        regs_.put(Sr::reg, 0);
    }

    /// Go on with the stage, if the generator is on and there is room.
    void go() {
        monitor();
        if (raw_ && !enabled() && due_ == SimBus::never && !behind_) {
            raw_ = false;
            due_ = SimBus::now() + ahb;   // a conditioning round alone
            return;
        }
        if (due_ != SimBus::never || !wants() || !clock_ok()) {
            return;
        }
        due_ = SimBus::now() +
               (stage_ == Stage::startup ? startup() : stage_ == Stage::keys ? keys() : period());
    }
    /// Whether the noise is sampled at all, which is when the clock is looked
    /// at: a generator whose two buffers are full does nothing.
    bool wants() const {
        const bool held = regs_.has(Cr::reg, Cr::ardis) && regs_.has(Sr::reg, Sr::secs);
        return enabled() && !condrst() && !held && !(standing_ != 0u && behind_);
    }

    void work() {
        if (!noise()) {
            regs_.set(Sr::reg, Sr::secs, 1);
            regs_.set(Sr::reg, Sr::seis, 1);
            condemned_ = standing_ != 0u;
            stage_ = Stage::startup;   // the startup tests, over and over with ARDIS clear
            go();
            return;
        }
        regs_.set(Sr::reg, Sr::secs, 0);
        if (stage_ == Stage::startup) {
            stage_ = Stage::keys;
        } else {
            stage_ = Stage::running;
            if (standing_ == 0u) {
                standing_ = 4;
            } else {
                behind_ = true;
            }
            regs_.set(Sr::reg, Sr::drdy, 1);
        }
        go();
    }

    void monitor() {
        const bool slow = wants() && !clock_ok();
        const bool was = regs_.has(Sr::reg, Sr::cecs);
        if (slow && !was) {
            regs_.set(Sr::reg, Sr::cecs, 1);
            regs_.set(Sr::reg, Sr::ceis, 1);
            due_ = SimBus::never;
        } else if (was && clock_ok()) {
            regs_.set(Sr::reg, Sr::cecs, 0);
            echo_ = again_;
            go();
        }
    }

    /// CONDRST written back to 0 falls by the RNG clock, and so not without it.
    void let_fall() {
        if (released_ && fall_ == SimBus::never && !sticks_ && hclk_per_rng_ != 0u) {
            fall_ = SimBus::now() + 2u + 2u * uint64_t{hclk_per_rng_};
        }
    }

    void control(uint32_t value, uint8_t bytes) {
        const uint32_t held = cr();
        if (((value ^ held) & Cr::configuration) != 0u) {
            const bool on = (held & Cr::rngen) != 0u;   // a store that clears RNGEN finds it set
            if (locked()) {
                regs_.breach("the configuration written under CONFIGLOCK, which ignores it");
                value = (value & ~Cr::configuration) | (held & Cr::configuration);
            } else if ((value & Cr::condrst) == 0u) {
                regs_.breach("the configuration written without CONDRST, which ignores it");
                value = (value & ~Cr::configuration) | (held & Cr::configuration);
            } else if (on && ((value ^ held) & (Cr::clkdiv | Cr::ced)) != 0u) {
                regs_.breach("CLKDIV or CED changed with RNGEN set");
            }
        }
        regs_.software_write(Cr::reg.offset, value, bytes);
        if ((value & Cr::condrst) != 0u) {
            released_ = false;
            fall_ = SimBus::never;
            due_ = SimBus::never;
        } else if ((held & Cr::condrst) != 0u) {
            regs_.set(Cr::reg, Cr::condrst, 1);   // until the reset is done
            released_ = true;
            let_fall();
        }
        if (!enabled()) {
            due_ = SimBus::never;   // the noise source off; what is buffered stays (36.3.8)
            raw_ = raw_left_ && (held & Cr::rngen) != 0u;
        }
        go();
    }

    uint32_t take() {
        if (allowance_ == 0u) {
            regs_.breach("DR read without a status read that allows it (36.3.5)");
        } else {
            --allowance_;
        }
        if (standing_ == 0u) {
            return 0;
        }
        if (echo_ && !regs_.has(Sr::reg, Sr::ceis)) {
            echo_ = false;
            regs_.set(Sr::reg, Sr::ceis, 1);
        }
        const bool bad = condemned_;
        if (--standing_ == 0u) {
            condemned_ = false;
            standing_ = behind_ ? 4 : 0;
            behind_ = false;
            regs_.set(Sr::reg, Sr::drdy, standing_ != 0u ? 1 : 0);
            go();
        }
        if (between_) {
            between_ = false;
            regs_.set(Sr::reg, Sr::seis, 1);   // one faulty sequence, and the auto-reset has answered it
            return 0;
        }
        do {
            draw_ ^= draw_ << 13;   // Marsaglia's xorshift: every value but zero, once a turn
            draw_ ^= draw_ >> 17;
            draw_ ^= draw_ << 5;
        } while (draw_ == 0u);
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

    const uint32_t nist_htcr_;
    SimRegisters regs_;
    bool gate_ = false;
    uint32_t hclk_per_rng_ = 0;
    bool noise_ok_ = true;
    bool between_ = false;
    bool raw_left_ = false;
    bool secs_falls_ = false;
    bool raw_ = false;   // the raw bits of one more set, the generator stopped
    bool sticks_ = false;
    bool released_ = false;  // CONDRST written back to 0, and not yet fallen
    bool again_ = false;
    bool echo_ = false;      // CECS has fallen, and CEIS is to rise once more
    Stage stage_ = Stage::startup;
    uint8_t standing_ = 0;      // words left in the output buffer
    bool behind_ = false;       // a set made and waiting behind them
    bool condemned_ = false;    // the words standing when a seed error came
    uint8_t allowance_ = 0;     // data reads the last good status read allows
    uint64_t due_ = SimBus::never;
    uint64_t fall_ = SimBus::never;   // CONDRST's
    uint32_t draw_ = 0x2545'F491u;
    std::vector<uint32_t> tainted_;
};

/// A chip with one such generator (RngV3Chip) and three clocks to sample on,
/// of 5, 4 and 40 cycles of HCLK: the last trips the clock check. The usual one,
/// selected out of a reset, is off until start_source() starts it; the others
/// run for something else.
struct SimRng : SimChip {
    enum class Source : uint8_t { usual, other, slow };

    static constexpr uint8_t line = 31;
    static constexpr Source default_source = Source::usual;

    static SimRngV3& model() { return model_; }

    static RngV3Regs::Block<SimWord>& regs() { return model_.block; }
    static void bus_clock(bool on) {
        SimBus::idle();
        model_.bus_clock(on);
    }
    static bool bus_clock() {
        SimBus::idle();
        return model_.bus_clock();
    }
    static void reset() {
        SimBus::idle();
        model_.reset();
    }
    static bool kernel_clock(Source s) {
        SimBus::idle();
        source_ = s;
        model_.rng_clock(s == Source::usual ? (usual_runs_ ? 5 : 0) : s == Source::other ? 4 : 40);
        return true;
    }
    static Source kernel_clock() { return source_; }

    /// Another CONFIG3 and another HTCR than any other configuration.
    static constexpr RngRegisters nist() { return {0x00F0'0E00u, 0x0003'AF66u, 0x0000'6A91u}; }

    /// Whether the sampling clock's source starts: a test's to clear.
    static inline bool source_starts = true;
    template <Source source, typename Clock>
    static bool start_source() {
        usual_runs_ = usual_runs_ || (source_starts && source == Source::usual);
        return source_starts && kernel_clock(source);
    }

    /// The machine at time zero, the generator on its bus and its line.
    static void power(const SimPace& pace = {}) {
        SimChip::reset(pace);
        model_.power_on();
        source_ = Source::usual;
        source_starts = true;
        usual_runs_ = false;
        SimBus::attach(model_, &model_.block, sizeof model_.block);
        SimBus::wire(line, [](const void* m) { return static_cast<const SimRngV3*>(m)->raised(); }, &model_);
    }

private:
    static inline Source source_ = Source::usual;
    static inline bool usual_runs_ = false;
    static inline SimRngV3 model_{"RNG", nist().htcr};
};

static_assert(RngV3Chip<SimRng>);

} // namespace brio
