// The three I2C roles: an ear that writes down what the two wires did, a
// target that answers a controller, and a controller that makes any
// waveform the two wires can carry, right or wrong.
//
//     Ear::arm();
//     Target::arm({.address = 0x42, .take = 3}, answers);        // the fourth data byte is refused
//     ...                                                        // the board's controller talks
//     Ear::each([](const partner::I2cEvent& e) { ... });         // START, 84+, 01+, ..., STOP, in order
//
//     Host::arm({.hz = 400'000, .address = 0x42, .read = 2}, bytes);
//     while (!Host::done()) {}
//     const partner::I2cOutcome o = Host::outcome();
//
// Every output here is open drain: a net is pulled low or let go of, and the
// harness's pull-ups raise it.
//
// WHAT THEY TAKE. The ear four instructions, one machine, one DMA channel and
// no net. The target a whole block, its 32 instructions and four machines, two
// DMA channels, and sda: it never drives scl. The controller thirteen
// instructions, one machine, two DMA channels, scl and sda. So the ear lives
// beside either, and the target and the controller, which would be two drivers
// of sda, never live together.
//
// WHO HOLDS SCL. A stretched clock, or a line held down for a time, is the
// FAULT's (partner/fault.hpp): the target leaves scl to it. The falling edge
// of scl to count to is i2c_fall(frame, bit) below.
//
// THE TARGET'S CYCLES. SDA moves `hold` + 4 to `hold` + 6 cycles after scl is
// seen to fall at the pad: two of the synchronizer, the WAIT, and one to three
// instructions. With the default of 15, 130 to 140 ns at 150 MHz: past the
// falling edge of a slow scl, and well inside the 500 ns of its low half at
// 1 MHz. It never stretches: what it has to say is ready before the edge.
//
// THE CONTROLLER'S CYCLES. A clock is three steps with scl low (sda still the
// old bit, then the new one twice) and with scl let go two steps above 100 kHz,
// so 60 % low as the fast modes want it, and three at 100 kHz and under, where
// the high half has to be long as well. A step is 13 to 69 cycles of the
// machine. The high half goes on only when scl is seen high, so a stretched
// clock is honoured however long, and a slow rise too; after either it is
// shorter by the first part of a step, less than half of it. So the time with
// scl seen high, before its fall or before a STOP's rise of sda, is at least
// 2.5 steps at 100 kHz and 1.5 at the fast rates: 4.2 us, 0.75 us and 0.3 us at
// 100 kHz, 400 kHz and 1 MHz, for the 4.0, 0.6 and 0.26 us the standard asks
// (RM0481 53.4.9, its table of the SMBus and I2C timings). sda is looked at
// right after scl is seen high.
//
// NO SPIKE FILTER. The standard asks the fast modes to suppress spikes shorter
// than 50 ns, and ST's block does it with its analog filter (RM0481 53.4.5).
// These three read a wire through the pad's Schmitt trigger, 0.2 V of
// hysteresis (RP2350 datasheet 14.9.4), and two flip-flops (11.5.6.3), and
// nothing more: a spike that one tick of clk_sys samples, 6.67 ns at 150 MHz,
// is an edge to them. On scl it is a clock more, which the ear and the target
// count and the board's own block does not see; on sda while scl is high, a
// START or a STOP. A slow rise that carries noise through the threshold does the
// same. The recorder at full speed shows such a spike.
//
// THEIR RATES. The target and the ear follow a low and a high half of 20
// cycles plus `hold`, past 3 MHz at 150 MHz; the controller makes 2.2 MHz at
// most. The three speeds of ST's block (100 kHz, 400 kHz, 1 MHz) are the ones
// judged on the model against it, on wires that rise as slowly as
// each speed allows.

#pragma once

#include <stdint.h>

#include <array>
#include <optional>
#include <span>

#include "nets.hpp"

namespace partner {

/// Which falling edge of scl, counted from an idle bus with 1 the START's
/// own, begins the low half before bit `bit` of frame `frame`. Frame 0 is the
/// address; bits go 0 to 7 as they are sent, and 8 is the acknowledge. It is
/// the FAULT's `count` for a clock stretched there:
///
///     F::arm({.watch = {Net::scl, false}, .count = i2c_fall(1, 8), .hold = Net::scl, .length = 1500});
///
/// A repeated START is a falling edge more.
constexpr uint32_t i2c_fall(uint32_t frame, uint8_t bit) { return 1u + 9u * frame + bit; }

// ---- the ear ------------------------------------------------------------------

/// One thing that happened on the bus.
struct I2cEvent {
    enum class Kind : uint8_t { start, stop, byte };
    Kind kind = Kind::start;
    uint8_t value = 0;             ///< a byte's
    bool acked = false;            ///< its ninth bit low
    /// Of a START or a STOP: the bits of a byte it cut short, 0 when it came
    /// between two bytes.
    uint8_t cut = 0;
    constexpr bool operator==(const I2cEvent&) const = default;
};

/// The two wires' levels one after the other, as events.
struct I2cDecoder {
    /// The next levels, scl in bit 0 and sda in bit 1. Two that moved between
    /// one look and the next are taken the way the bus allows: scl's fall
    /// first, sda's change before scl's rise.
    constexpr std::optional<I2cEvent> next(uint8_t levels) {
        const bool scl = (levels & 1u) != 0u;
        const bool sda = (levels & 2u) != 0u;
        const bool was_high = scl_;
        const bool was_sda = sda_;
        scl_ = scl;
        sda_ = sda;
        if (first_) {
            first_ = false;
            return {};
        }
        if (was_high && scl && sda != was_sda) {
            // The clock that carries a START or a STOP is no bit of a byte.
            const uint8_t cut = bits_ > 1u ? static_cast<uint8_t>(bits_ - 1u) : uint8_t{0};
            bits_ = 0;
            open_ = !sda;
            return I2cEvent{.kind = sda ? I2cEvent::Kind::stop : I2cEvent::Kind::start, .cut = cut};
        }
        if (!was_high && scl && open_) {
            if (bits_ < 8u) {
                value_ = static_cast<uint8_t>((value_ << 1) | (sda ? 1u : 0u));
            } else {
                acked_ = !sda;
            }
            ++bits_;
        }
        if (was_high && !scl && bits_ == 9u) {
            // Only its end says that the ninth clock was an acknowledge.
            bits_ = 0;
            return I2cEvent{.kind = I2cEvent::Kind::byte, .value = value_, .acked = acked_};
        }
        return {};
    }

private:
    bool first_ = true;
    bool scl_ = true;
    bool sda_ = true;
    bool open_ = false;            ///< between a START and a STOP
    bool acked_ = false;
    uint8_t bits_ = 0;             ///< clocks since the last byte or condition
    uint8_t value_ = 0;
};

/// The loop at 2 looks at the two pins every other cycle and leaves it when
/// they moved; then two instructions keep the new levels.
constexpr brio::PioProgram<4> i2c_ear_program() {
    using namespace brio;
    PioProgram<4> p{.code = {
                        pio_mov(PioMovTo::y, PioMovFrom::x),
                        pio_in(PioIn::y, 2),
                        pio_mov(PioMovTo::x, PioMovFrom::pins),
                        pio_jmp(PioJmp::x_ne_y, 0),
                    }};
    p.wrap_bottom = 2;
    return p;
}

/// Every change of scl and sda, in order and without its time: a change that
/// lasts four cycles (27 ns) is never missed, a shorter one may be. Sixteen
/// changes to a word of memory, so a byte on the bus is about two words and
/// the 1024 of the default hold 450 bytes.
template <Chip C, uint8_t block, uint8_t sm, uint8_t dma, uint16_t words = 1024>
struct I2cEar {
    I2cEar() = delete;
    using Place = Seat<C, block, sm>;
    using Sm = typename Place::Sm;
    using Dma = typename C::template Dma<dma>;

    /// Listening at once. Refused only when the block has no room.
    static bool arm() {
        release();
        kept_ = 0;
        brio::PioSmConfig c{};
        c.in_base = pad_of(Net::scl);
        c.in_count = 2;
        c.autopush = true;
        c.fifo_join = brio::PioFifoJoin::rx;
        if (!Place::take(i2c_ear_program(), c)) {
            return false;
        }
        // No level of two pins: the first look is always kept.
        (void)Sm::exec_wait(brio::pio_set(brio::PioSetTo::y, 4));
        Place::jump(2);
        Dma::template collect<Sm>(memory_.data(), words);
        Place::start();
        return true;
    }
    /// The memory is full: what came later is not in it.
    static bool full() { return kept() == words; }
    /// Every event so far, the first first. The ear goes on listening.
    template <typename F>
    static void each(F f) {
        flush();
        I2cDecoder d{};
        const uint32_t n = kept();
        for (uint32_t i = 0; i < n; ++i) {
            for (uint8_t k = 0; k < 32u; k = static_cast<uint8_t>(k + 2u)) {
                if (const auto e = d.next(static_cast<uint8_t>((memory_[i] >> k) & 3u))) {
                    f(*e);
                }
            }
        }
    }
    /// Stopped; what it heard stays readable until the next arm().
    static void release() {
        if (Place::taken()) {
            flush();
            kept_ = kept();
            Dma::stop();
            Place::release();
        }
    }

private:
    static uint32_t kept() { return Place::taken() ? words - Dma::left() : kept_; }
    /// The changes still in the shift register sent on, by filling its word up
    /// with the levels that stand: a repetition, which the decoder skips. It
    /// takes the machine one cycle each and disturbs nothing.
    static void flush() {
        if (!Place::taken() || Dma::left() == 0u) {
            return;
        }
        for (uint8_t i = 0; i < 15u; ++i) {
            (void)Sm::exec_wait(brio::pio_in(brio::PioIn::y, 2));
        }
        for (uint8_t i = 0; i < 16u; ++i) {
            (void)Sm::address();               // time for the channel to move the word
        }
    }

    static inline std::array<uint32_t, words> memory_{};
    static inline uint32_t kept_ = 0;
};

// ---- the target -----------------------------------------------------------------

struct I2cTargetSettings {
    uint16_t address = 0x42;       ///< 7 bits, or 10 with `ten`
    bool ten = false;
    std::optional<uint8_t> second{};    ///< a 7-bit address more; 0 is the general call
    /// Data bytes acknowledged, the ones after refused. A START that follows
    /// a write takes one of them away, because the next byte's acknowledge was
    /// made ready when the last one ended.
    uint32_t take = 1u << 27;
    uint8_t hold = 15;             ///< cycles added between scl's fall and sda's move, 0..31
};

/// A ten-bit address's first byte, without the direction.
constexpr uint8_t i2c_header(uint16_t ten) { return static_cast<uint8_t>(0xF0u | ((ten >> 7) & 6u)); }

/// The target's program, shared by its four machines.
///
/// EARS, machines 0 and 1, one per address (entry 28). They wait for sda to
/// fall while scl is high, a START, at any time: in the middle of a byte too.
/// Then flag 4 goes up, seven bits are taken and compared with Y, flag 4 goes
/// down, and on a match flags 6 and 7 are raised in the high half of the
/// eighth clock, while the direction stands on sda.
///
/// MOUTHS, machines 2 and 3 (entry 0), 2 for what the controller writes and 3
/// for what it reads. Each wakes on its flag, looks at sda, and goes back to
/// sleep when the direction is not its own (Y). Else it acknowledges, and
/// then one word of its FIFO is one byte: nine directions for sda, 1 to pull
/// it low. The writes' mouth is fed "eight times let go, then pull", the
/// reads' "the byte turned over, then let go". A ninth bit seen high, whoever
/// refused, sends it to sleep; so does flag 4, looked at after each clock.
///
/// MOV PC, ~STATUS is that look: STATUS is all ones while flag 4 is up, so the
/// next instruction is number 0, and all zeroes otherwise, so it is number 31.
/// It is why the program is 32 instructions and stands at 0.
inline constexpr uint8_t i2c_start_flag = 4;
inline constexpr uint8_t i2c_write_flag = 6;
inline constexpr uint8_t i2c_read_flag = 7;

constexpr brio::PioProgram<32> i2c_target_program(uint8_t hold) {
    using namespace brio;
    const PioInstr up = wait_for(Net::scl, true);
    const PioInstr down = wait_for(Net::scl, false);
    const PioInstr down_held = pio_delay(down, hold);
    return {.code = {
                pio_wait_irq(true, i2c_start_flag, PioIrqScope::relative),   // 0: 4 + 2 or 4 + 3
                pio_mov(PioMovTo::x, PioMovFrom::pins),
                pio_jmp(PioJmp::x_ne_y, 0),
                down_held,
                pio_mov(PioMovTo::osr, PioMovFrom::null, PioMovOp::invert),   // the address acknowledged
                pio_out(PioOut::pindirs, 1),                                 // 5: the ninth bit
                up,
                pio_jmp(PioJmp::pin, 0),
                down_held,
                pio_pull(false, false),                                      // empty: X, a refusal or 0xFF
                pio_out(PioOut::pindirs, 1),                                 // 10: a bit
                up,
                down_held,
                pio_mov(PioMovTo::pc, PioMovFrom::status, PioMovOp::invert),
                pio_irq(i2c_start_flag),                                     // 14: a START
                pio_set(PioSetTo::x, 6),
                pio_mov(PioMovTo::isr, PioMovFrom::null),
                down,
                up,                                                          // 18
                pio_in(PioIn::pins, 1),
                down,
                pio_jmp(PioJmp::x_dec, 18),
                pio_mov(PioMovTo::x, PioMovFrom::isr),
                pio_irq(i2c_start_flag, true),
                pio_jmp(PioJmp::x_ne_y, 28),
                up,
                pio_irq(i2c_write_flag),
                pio_irq(i2c_read_flag),
                wait_for(Net::sda, true),                                    // 28
                wait_for(Net::sda, false),
                pio_jmp(PioJmp::pin, 14),
                pio_jmp(PioJmp::osr_not_empty, 10),                          // 31
            }};
}

/// A target at one or two addresses. With `ten`, the first byte's two bits
/// are compared and the second byte is acknowledged whatever it says: what it
/// said is the ear's to tell. It answers the read half of a ten-bit transfer
/// at the repeated START's first byte alone, as the standard has it, but does
/// not ask that the write half came before.
template <Chip C, uint8_t block, uint8_t dma_take, uint8_t dma_give, uint16_t bytes = 256>
struct I2cTarget {
    I2cTarget() = delete;
    using Pio = typename C::template Block<block>;
    template <uint8_t n>
    using Place = Seat<C, block, n>;
    using Writes = typename C::template Sm<block, 2>;
    using Reads = typename C::template Sm<block, 3>;
    using DmaTake = typename C::template Dma<dma_take>;
    using DmaGive = typename C::template Dma<dma_give>;
    static constexpr uint8_t who = Place<0>::who;

    /// Waiting for a START. `answers` are the bytes a controller reads, in the
    /// order of reading over all its transfers, 0xFF after the last of them.
    /// Refused for an address no bus has, more answers than `bytes`, a `hold`
    /// past 31, sda driven by another role, and a block that is not empty.
    static bool arm(const I2cTargetSettings& s, std::span<const uint8_t> answers) {
        release();
        if (s.address > (s.ten ? 0x3FFu : 0x7Fu) || (s.second && *s.second > 0x7Fu) || s.hold > 31u ||
            answers.size() > bytes || s.take >= (1u << 28) - 1u) {
            return false;
        }
        if (!Nets<C>::claim(bit_of(Net::sda), who)) {
            return false;
        }
        const brio::PioProgram<32> program = i2c_target_program(s.hold);
        if (!Pio::add(program)) {
            Nets<C>::give_back(who);
            return false;
        }
        armed_ = true;
        const uint8_t first = s.ten ? static_cast<uint8_t>(i2c_header(s.address) >> 1) : static_cast<uint8_t>(s.address);
        listen<0>(program, first);
        if (s.second) {
            listen<1>(program, *s.second);
        }
        answer<2>(program, false);
        answer<3>(program, true);
        for (const uint8_t flag : {i2c_start_flag, i2c_write_flag, i2c_read_flag}) {
            (void)Writes::exec_wait(brio::pio_irq(flag, true));
        }
        for (size_t i = 0; i < answers.size(); ++i) {
            give_[i] = static_cast<uint32_t>(static_cast<uint8_t>(~answers[i])) << 24;
        }
        // A ten-bit address's second byte is acknowledged as a data byte is.
        const uint32_t take = s.take + (s.ten ? 1u : 0u);
        if (take != 0u) {
            DmaTake::template repeat<Writes>(&acknowledge, take);
        }
        if (!answers.empty()) {
            DmaGive::template feed<Reads>(give_.data(), static_cast<uint32_t>(answers.size()));
        }
        if ((take != 0u && !Place<2>::primed()) || (!answers.empty() && !Place<3>::primed())) {
            release();
            return false;
        }
        const uint8_t pad = pad_of(Net::sda);
        Writes::pin_levels(pad, 1, false);
        Writes::pin_directions(pad, 1, false);
        C::hand(pad, block);
        Writes::enable(true);
        Reads::enable(true);
        C::template Sm<block, 0>::enable(true);
        C::template Sm<block, 1>::enable(s.second.has_value());
        return true;
    }
    static bool armed() { return armed_; }
    /// The four machines stopped, sda let go of, the block empty.
    static void release() {
        if (!armed_) {
            return;
        }
        C::template Sm<block, 0>::enable(false);
        C::template Sm<block, 1>::enable(false);
        Writes::enable(false);
        Reads::enable(false);
        Nets<C>::give_back(who);
        DmaTake::stop();
        DmaGive::stop();
        Pio::unload(0, 32);
        armed_ = false;
    }

private:
    /// Eight bits let go of and the ninth pulled, the first in bit 31.
    static constexpr uint32_t acknowledge = 1u << 23;

    static void stand(brio::PioProgram<32>& program, uint8_t bottom, uint8_t top) {
        program.wrap_bottom = bottom;
        program.wrap_top = top;
    }
    template <uint8_t n>
    static void listen(brio::PioProgram<32> program, uint8_t seven) {
        using Sm = typename C::template Sm<block, n>;
        brio::PioSmConfig c{};
        c.in_base = pad_of(Net::sda);
        c.in_count = 1;
        c.in_shift_right = false;
        c.jmp_pin = pad_of(Net::scl);
        stand(program, 28, 30);
        (void)Sm::init(program, 0, c);
        Sm::restart();
        Place<n>::load(brio::PioOut::y, seven);
        (void)Sm::exec_wait(brio::pio_jmp(brio::PioJmp::always, 28));
    }
    template <uint8_t n>
    static void answer(brio::PioProgram<32> program, bool reads) {
        using Sm = typename C::template Sm<block, n>;
        brio::PioSmConfig c{};
        c.in_base = pad_of(Net::sda);
        c.in_count = 1;
        c.jmp_pin = pad_of(Net::sda);
        c.out_base = pad_of(Net::sda);
        c.out_count = 1;
        c.out_shift_right = false;
        c.pull_threshold = 8;
        c.status_select = brio::PioStatus::irq_flag;
        c.status_n = brio::pio_status_irq(i2c_start_flag);
        c.fifo_join = brio::PioFifoJoin::tx;
        stand(program, 5, 31);
        (void)Sm::init(program, 0, c);
        Sm::restart();
        Place<n>::load(brio::PioOut::y, reads ? 1u : 0u);
    }

    static inline std::array<uint32_t, bytes> give_{};
    static inline bool armed_ = false;
};

// ---- the controller ---------------------------------------------------------------

struct I2cHostSettings {
    uint32_t hz = 100'000;         ///< the clock is at or under it: hz()
    uint16_t address = 0x42;       ///< 7 bits, or 10 with `ten`
    bool ten = false;
    uint16_t read = 0;             ///< bytes to read, after a repeated START when there are bytes to write
    /// Clocks from the START after which a STOP is made, wherever in a byte
    /// that is; none: at the end of the transfer. Where the board holds sda
    /// low on the next clock, an acknowledge or a 0 it is sending, there is no
    /// STOP: the wire stays low until somebody clocks it on.
    std::optional<uint16_t> cut{};
    /// A START and nothing behind it: sda low this many cycles, then let go.
    uint32_t alone = 0;
    std::optional<Edge> after{};   ///< the edge that starts it; none: at arm()
};

/// A step of the controller's machine: 5 + 2 cycles of instructions, and
/// `before` and `after` of delay round the look at the lines.
struct I2cPace {
    uint16_t divider = 1;
    uint8_t before = 2;
    uint8_t after = 2;
    uint8_t high = 2;              ///< steps with scl let go
    /// A bit on a line that rises at once: three steps low and `high`, and the
    /// WAIT that only the fourth has. A 1 sent takes one cycle more, its look
    /// at sda.
    constexpr uint32_t clock() const {
        return static_cast<uint32_t>(divider) * ((3u + high) * (7u + before + after) + 1u);
    }
    constexpr uint32_t step() const { return static_cast<uint32_t>(divider) * (7u + before + after); }
};
constexpr std::optional<I2cPace> i2c_pace(uint32_t sys_hz, uint32_t hz) {
    if (hz == 0u) {
        return {};
    }
    const uint8_t high = hz <= 100'000u ? 3u : 2u;                    // the standard mode's long high half
    const uint32_t steps = 3u + high;
    const uint32_t clock = (sys_hz + hz - 1u) / hz;                   // rounded up: never faster than asked
    const uint32_t longest = steps * (7u + 62u) + 1u;
    const uint32_t divider = (clock + longest - 1u) / longest;
    const uint32_t cycles = (clock + divider - 1u) / divider;
    if (cycles < steps * 13u + 1u || divider > 65535u) {
        return {};
    }
    const uint32_t delay = (cycles - 1u + steps - 1u) / steps - 7u;
    return I2cPace{static_cast<uint16_t>(divider), static_cast<uint8_t>(delay / 2u),
                   static_cast<uint8_t>(delay - delay / 2u), high};
}

/// The two wires as steps, four bits each, eight to a word.
template <uint16_t words>
struct I2cScript {
    static constexpr uint32_t most = 8u * words;
    static constexpr uint8_t scl_low = 1;
    static constexpr uint8_t sda_low = 2;
    static constexpr uint8_t clocked = 4;      ///< scl is waited for before the look
    static constexpr uint8_t mine = 8;         ///< sda is let go of to say 1: found low, the bus is another's

    std::array<uint32_t, words> code{};
    uint32_t steps = 0;                        ///< past `most` when it did not fit
    uint16_t clocks = 0;                       ///< bits of the transfer so far

    /// Empty, for a clock with `high` steps of scl let go; the START's hold and
    /// the two set-up times before a condition last as long.
    constexpr void clear(uint8_t high) {
        steps = 0;
        clocks = 0;
        sda_ = 0;
        high_ = high;
    }
    constexpr bool fits() const { return steps <= most; }
    constexpr uint8_t at(uint32_t i) const { return static_cast<uint8_t>((code[i / 8u] >> (4u * (i % 8u))) & 15u); }

    constexpr void step(uint8_t s) {
        if (steps < most) {
            uint32_t& w = code[steps / 8u];
            const uint8_t shift = static_cast<uint8_t>(4u * (steps % 8u));
            w = (steps % 8u == 0u ? 0u : w) | (static_cast<uint32_t>(s) << shift);
        }
        ++steps;
        sda_ = s & sda_low;
    }
    constexpr void idle(uint32_t n) {
        while (n-- != 0u && fits()) {
            step(0);
        }
    }
    constexpr void start() { stay(sda_low, high_); }
    constexpr void restart() {
        turn(0);
        step(clocked);
        stay(0, high_);
        start();
    }
    constexpr void stop() {
        turn(sda_low);
        step(sda_low | clocked);
        stay(sda_low, static_cast<uint8_t>(high_ - 1u));
        idle(3);
    }
    /// One bit sent, or with `own` false a slot in which sda is only read.
    constexpr void bit(bool high, bool own) {
        const uint8_t sda = high ? uint8_t{0} : sda_low;
        turn(sda);
        step(static_cast<uint8_t>(sda | clocked | (high && own ? mine : 0u)));
        stay(sda, static_cast<uint8_t>(high_ - 1u));
        ++clocks;
    }

private:
    constexpr void stay(uint8_t s, uint8_t n) {
        while (n-- != 0u) {
            step(s);
        }
    }
    /// scl low, sda the old bit for one step and the new one for two.
    constexpr void turn(uint8_t sda) {
        step(static_cast<uint8_t>(scl_low | sda_));
        step(static_cast<uint8_t>(scl_low | sda));
        step(static_cast<uint8_t>(scl_low | sda));
    }
    uint8_t sda_ = 0;
    uint8_t high_ = 0;             ///< clear()'s; zero, for a script that is static costs the flash nothing
};

constexpr brio::PioProgram<13> i2c_host_program(const std::optional<Edge>& after, const I2cPace& pace) {
    using namespace brio;
    Listing<13> l{};
    const Edge e = after.value_or(Edge{});
    l.add(wait_for(e.net, !e.rising));
    l.add(wait_for(e.net, e.rising));
    const uint8_t step = l.add(pio_delay(pio_out(PioOut::pindirs, 2), pace.before));
    l.add(pio_out(PioOut::x, 1));
    l.add(pio_jmp(PioJmp::x_zero, 6));
    l.add(wait_for(Net::scl, true));
    l.add(pio_in(PioIn::pins, 2));                                    // 6
    l.add(pio_out(PioOut::x, 1));
    l.add(pio_jmp(PioJmp::x_zero, 12));
    l.add(pio_jmp(PioJmp::pin, 12));
    l.add(pio_set(PioSetTo::pindirs, 0));                             // 10: lost, both lines let go of
    l.add(pio_jmp(PioJmp::always, 11));
    l.add(pio_delay(pio_nop(), pace.after));                          // 12
    l.wrap_to(step);
    return l.program;
}

/// What a controller's transfer came to.
struct I2cOutcome {
    static constexpr uint16_t none = 0xFFFF;
    uint16_t clocks = 0;           ///< bits put through, the START's and the STOP's not counted
    uint16_t refused = none;       ///< the first frame sent that nobody acknowledged, 0 the first after the START
    bool lost = false;             ///< the arbitration, on bit `clocks` - 1
    uint16_t read = 0;             ///< bytes read whole
};

/// A controller that plays a script. It does not decide: a refused byte does
/// not make it stop, and outcome() says which one was refused. It does lose an
/// arbitration as the standard has it: on the first bit it says 1 and reads
/// 0, both lines are let go of within four cycles and the script is over.
///
/// A SECOND CONTROLLER on the board's bus is this one armed `after` sda's
/// fall: it pulls sda 3 to 4 cycles of its machine after the board's START.
/// Give it the board's own address and bytes up to the bit that is to
/// decide: there a 0 against the board's 1 wins, a 1 against its 0 loses.
/// The two rates must be alike, each high half shorter than the other's
/// whole clock.
///
/// Past the script the lines stay let go of.
template <Chip C, uint8_t block, uint8_t sm, uint8_t dma_out, uint8_t dma_in, uint16_t bytes = 256>
struct I2cHost {
    I2cHost() = delete;
    using Place = Seat<C, block, sm>;
    using Sm = typename Place::Sm;
    using DmaOut = typename C::template Dma<dma_out>;
    using DmaIn = typename C::template Dma<dma_in>;
    /// Nine clocks a byte of six steps at most, for the address frames and the
    /// conditions too.
    static constexpr uint16_t words = static_cast<uint16_t>(((bytes + 4u) * 54u + 32u) / 16u * 2u);
    using Script = I2cScript<words>;

    /// Refused for a rate the pace cannot make, an address no bus has, more
    /// than `bytes` in both directions together, a `cut` past the transfer's
    /// end, a time alone longer than the script, and for scl or sda driven by
    /// another role.
    static bool arm(const I2cHostSettings& s, std::span<const uint8_t> writes) {
        release();
        const auto pace = i2c_pace(C::sys_hz, s.hz);
        if (!pace || s.address > (s.ten ? 0x3FFu : 0x7Fu) || writes.size() + s.read > bytes) {
            return false;
        }
        pace_ = *pace;
        settings_ = s;
        lost_ = flushed_ = false;
        written_ = static_cast<uint16_t>(writes.size());
        write_script(s, writes);
        if (!script_.fits()) {
            return false;
        }
        // Whole words of what is seen, sixteen steps each.
        while (script_.steps % 16u != 0u) {
            script_.idle(1);
        }
        const uint32_t out = script_.steps / 8u;
        seen_words_ = script_.steps / 16u;
        seen_.fill(0);
        brio::PioSmConfig c{};
        c.clock = {pace->divider, 0};
        c.out_base = c.set_base = c.in_base = pad_of(Net::scl);
        c.out_count = c.set_count = c.in_count = 2;
        c.jmp_pin = pad_of(Net::sda);
        c.autopull = c.autopush = true;
        const uint16_t both = static_cast<uint16_t>(bit_of(Net::scl) | bit_of(Net::sda));
        if (!Place::take(i2c_host_program(s.after, *pace), c, both)) {
            return false;
        }
        if (!s.after) {
            Place::jump(2);
        }
        Place::hold(0, 0);
        DmaIn::template collect<Sm>(seen_.data(), seen_words_);
        DmaOut::template feed<Sm>(script_.code.data(), out);
        if (!Place::primed()) {
            release();
            return false;
        }
        Place::start();
        return true;
    }
    /// The script played to its end, or the bus lost.
    static bool done() { return Place::taken() && ((DmaIn::left() == 0u && Sm::tx_stalled()) || lost()); }
    /// The clock it makes on lines that rise at once, in hertz: a 0's, a 1
    /// taking one cycle of its machine more.
    static uint32_t hz() { return C::sys_hz / pace_.clock(); }
    /// How long, in cycles, a level of `after`'s net must stand to be seen;
    /// nothing for a rate arm() refuses.
    static constexpr std::optional<uint32_t> stays(const I2cHostSettings& s) {
        const auto pace = i2c_pace(C::sys_hz, s.hz);
        return pace ? std::optional<uint32_t>{pace->divider} : std::nullopt;
    }

    static void release() {
        if (Place::taken()) {
            lost_ = lost();
            if (lost_) {
                flush();
            }
            seen_kept_ = seen_words_ - DmaIn::left();
            DmaOut::stop();
            DmaIn::stop();
            Place::release();
        }
    }
    /// What happened, after done(); it stays readable until the next arm().
    static I2cOutcome outcome() {
        I2cOutcome o{};
        read_out(o, [](uint16_t, uint8_t) {});
        return o;
    }
    /// The bytes read, each with its place.
    template <typename F>
    static void each_read(F f) {
        I2cOutcome o{};
        read_out(o, f);
    }

private:
    static bool lost() { return Place::taken() ? Place::at() == 10u || Place::at() == 11u : lost_; }
    /// The looks still in the shift register sent on, by filling its word with
    /// "both low", which no look at a clock's high half is. Once in a
    /// transfer: a second word would have nobody to take it.
    static void flush() {
        if (flushed_) {
            return;
        }
        flushed_ = true;
        for (uint8_t i = 0; i < 15u; ++i) {
            (void)Sm::exec_wait(brio::pio_in(brio::PioIn::null, 2));
        }
        for (uint8_t i = 0; i < 16u; ++i) {
            (void)Sm::address();
        }
    }

    // The transfer as frames of nine bits: the write half (its address, a
    // ten-bit one's second byte, the bytes), then the read half after a
    // repeated START. A ten-bit read has a write half always.
    static uint16_t write_frames() {
        const bool alone = settings_.read != 0u && written_ == 0u && !settings_.ten;
        return alone ? uint16_t{0} : static_cast<uint16_t>(1u + (settings_.ten ? 1u : 0u) + written_);
    }

    static void write_script(const I2cHostSettings& s, std::span<const uint8_t> writes) {
        script_.clear(pace_.high);
        script_.start();
        if (s.alone != 0u) {
            for (uint32_t t = pace_.high * pace_.step(); t < s.alone && script_.fits(); t += pace_.step()) {
                script_.step(Script::sda_low);
            }
            script_.idle(3);
            return;
        }
        const uint16_t frames = write_frames();
        const uint8_t seven = static_cast<uint8_t>(s.address << 1);
        const uint8_t first = s.ten ? i2c_header(s.address) : seven;
        for (uint16_t f = 0; f < frames && !over(); ++f) {
            const uint8_t v = f == 0u                ? first
                              : s.ten && f == 1u     ? static_cast<uint8_t>(s.address)
                                                     : writes[f - (s.ten ? 2u : 1u)];
            send(v);
        }
        if (s.read != 0u && !over()) {
            if (frames != 0u) {
                script_.restart();
            }
            send(static_cast<uint8_t>(first | 1u));
            for (uint16_t i = 0; i < s.read && !over(); ++i) {
                for (uint8_t b = 0; b < 8u; ++b) {
                    put(true, false);
                }
                const bool last = i + 1u == s.read;
                put(last, last);
            }
        }
        if (s.cut && script_.clocks < *s.cut) {
            script_.steps = Script::most + 1u;             // refused: it is past the end
            return;
        }
        script_.stop();
    }
    static bool over() { return settings_.cut && script_.clocks >= *settings_.cut; }
    static void put(bool high, bool own) {
        if (!over()) {
            script_.bit(high, own);
        }
    }
    static void send(uint8_t v) {
        for (uint8_t b = 0; b < 8u; ++b) {
            put((v & (0x80u >> b)) != 0u, true);
        }
        put(true, false);
    }

    /// Script and looks side by side: each step that waited for scl is a
    /// clock, but for the repeated START's and the STOP's.
    template <typename F>
    static void read_out(I2cOutcome& o, F f) {
        o.lost = lost();
        const bool taken = Place::taken();
        if (taken && o.lost) {
            flush();
        }
        const uint32_t kept = 16u * (taken ? seen_words_ - DmaIn::left() : seen_kept_);
        const uint16_t frames = write_frames();
        const uint16_t half = static_cast<uint16_t>(9u * frames);
        uint8_t value = 0;
        bool turned = frames == 0u;
        for (uint32_t i = 0; i < kept && i < script_.steps && settings_.alone == 0u; ++i) {
            const uint8_t s = script_.at(i);
            if ((s & Script::clocked) == 0u) {
                continue;
            }
            const uint8_t look = static_cast<uint8_t>((seen_[i / 16u] >> (2u * (i % 16u))) & 3u);
            if ((look & 1u) == 0u || o.clocks == script_.clocks) {
                break;                                     // the filling, or the STOP's clock
            }
            if (!turned && o.clocks == half) {
                turned = true;                             // the repeated START's clock
                continue;
            }
            const bool high = (look & 2u) != 0u;
            const uint16_t frame = static_cast<uint16_t>(o.clocks / 9u);
            const uint8_t bit = static_cast<uint8_t>(o.clocks % 9u);
            const bool given = settings_.read != 0u && frame > frames;
            ++o.clocks;
            if (bit < 8u) {
                value = static_cast<uint8_t>((value << 1) | (high ? 1u : 0u));
            } else if (given) {
                f(o.read, value);
                ++o.read;
            } else if (high && o.refused == I2cOutcome::none) {
                o.refused = frame;
            }
        }
    }

    static inline Script script_{};
    static inline std::array<uint32_t, words / 2u> seen_{};
    static inline I2cHostSettings settings_{};
    static inline I2cPace pace_{};
    static inline uint32_t seen_words_ = 0;
    static inline uint32_t seen_kept_ = 0;
    static inline uint16_t written_ = 0;
    static inline bool lost_ = false;
    static inline bool flushed_ = false;
};

} // namespace partner
