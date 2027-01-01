/*
 * sim_dac_v2.hpp
 *
 * ST's digital-to-analog converter, versions 2, 4, 6 and 7, made of RAM:
 * the block that brio/st/dac_v2.hpp drives, with the voltage it puts on a
 * pad. Beside it SimDac, the chip's table that puts the driver on it, and
 * SimDacTrigger, the names of its trigger inputs.
 *
 *     using Table = brio::SimDac<brio::DacV6Regs>;
 *     using Dac = brio::DacV2<Table>;
 *     Table::reset({.access = 8});                    // the machine at time zero
 *     Dac::init(brio::SimClock<64'000'000>{});
 *     ...
 *     Table::block.pulse(5);                          // a rising edge on trigger input 5
 *     Table::block.pad(0, 3300);                      // channel 0's pad, in millivolts
 *
 * The model is written from the manuals over the register description the
 * driver uses (RM0090 Rev 22 chapter 14 for version 2, RM0444 Rev 6 chapter
 * 16 for 4, RM0481 Rev 5 chapter 30 for 6, RM0440 Rev 9 chapter 22 for 7),
 * and from what was measured on silicon where they are silent
 * (docs/st/dac_v2.md). Beside each rule in the code stands the manual's
 * sentence; the section numbers are RM0440's, the chapter that has them
 * all.
 *
 * THE OUTPUT is VREF+ x DOR / 4096 at the pad or inside, by the channel's
 * mode. With the buffer on it stops 200 mV short of each rail (the data
 * sheets' output swing) and carries an offset of one millivolt for each
 * step of the trim away from the chip's own best, so a trimming shows.
 *
 * WHAT IT REPORTS as a breach, beside what the registers' description
 * forbids (brio/host/sim_registers.hpp): an access with the clock gate
 * closed, which reads 0 and writes nothing; a write or a trigger to an
 * enabled channel before its ready flag; an output register changed again
 * inside the time the interface needs; a channel turned on with the
 * interface set for a slower bus; a pad driven that is not in analog mode;
 * a wave asked for without a trigger.
 *
 * WHAT IT DOES NOT DO: the phases of sample-and-hold (the times are kept
 * and cross to the slow clock, the voltage is the plain one); settling and
 * noise; a wave together with paired samples, which the manuals do not
 * describe.
 */

#pragma once

#include <stddef.h>
#include <stdint.h>

#include <algorithm>
#include <array>
#include <string>
#include <type_traits>
#include <vector>

#include "host/sim_bus.hpp"
#include "host/sim_chip.hpp"
#include "host/sim_registers.hpp"
#include "st/dac_v2.hpp"

namespace brio {

/// What a test may set of the block's surroundings.
struct SimDacPace {
    uint32_t bus_divider = 1;                 ///< core cycles to a bus cycle
    uint32_t bus_hz = 64'000'000;             ///< the bus's rate, for the interface's code
    uint32_t wakeup = 300;                    ///< core cycles from EN to a usable output
    uint32_t slow = 2000;                     ///< core cycles to a period of the slow clock; 0: stopped
    uint32_t trim_settle = 3000;              ///< core cycles from a trim to a comparison that stands
    std::array<uint8_t, 2> factory{16, 16};   ///< the trim a reset loads
    std::array<uint8_t, 2> best{11, 20};      ///< the least trim that turns the comparison; 32: none does
    // What the manuals leave open, a switch each: a driver and a suite are
    // right only when they are right both ways.
    bool request_stands = false;              ///< version 4 on: a request raised outlives DMAEN
    bool busy_at_mode = false;                ///< BWST rises at the write of a sample-and-hold MODE too
    uint32_t ready_fall = 0;                  ///< core cycles DACxRDY stays up after EN is cleared
    bool pair_waits = false;                  ///< a trigger that underruns leaves the pair's selector alone
};

template <typename Regs>
class SimDacV2 {
    using Cr = typename Regs::Cr;
    using Sr = typename Regs::Sr;
    static constexpr bool has_modes = detail::DacHasModes<Regs>;
    static constexpr bool has_rate = detail::DacHasRate<Regs>;
    static constexpr bool has_sawtooth = detail::DacHasSawtooth<Regs>;
    /// The trigger code that is the software's: 7 on version 2 (14.5.1 of
    /// RM0090, "111: Software trigger"), 0 from version 4 on.
    static constexpr uint32_t software = has_modes ? 0u : 7u;

public:
    typename Regs::template Block<SimWord> block{};

    /// The pads the two channels reach and the instance's channels, set once
    /// by the table.
    std::array<SimPadName, 2> pads{};
    uint8_t channels = 2;

    void power(const SimDacPace& pace) {
        pace_ = pace;
        open_ = false;
        gate_closed_ = true;
        system_reset();
    }
    /// The RCC's reset of the block. On version 2 a request already raised
    /// falls only with a reset that follows the gate closed: ES0206 2.6.1,
    /// "the request remains pending while the DAC is reinitialized", and its
    /// way out, "Disable the DAC clock. Reconfigure the DAC".
    void system_reset() {
        regs_.reset();
        const std::array<bool, 2> standing{channel_[0].asking, channel_[1].asking};
        channel_ = {};
        if (!has_modes && !gate_closed_) {
            channel_[0].asking = standing[0];
            channel_[1].asking = standing[1];
        }
        gate_closed_ = false;
        channel_awake_ = {};
        due_.clear();
        if constexpr (has_modes) {
            // 22.4.13: "The default value of OTRIMx[4:0] bits in DAC_CCR
            // register is the factory trimming value and it is loaded once
            // DAC digital interface is reset."
            regs_.set(Regs::Ccr::reg, Regs::Ccr::otrim1, pace_.factory[0]);
            regs_.set(Regs::Ccr::reg, Regs::Ccr::otrim2, pace_.factory[1]);
        }
    }

    void gate(bool open) {
        open_ = open;
        gate_closed_ = gate_closed_ || !open;
    }
    bool gate() const { return open_; }

    /// A rising edge on trigger input `code` of both channels, as a timer
    /// gives it.
    void pulse(uint8_t code) {
        for (uint8_t ch = 0; ch < channels; ++ch) {
            const uint32_t cr = half(Cr::reg, ch);
            if (!open_ || (cr & Cr::ten1) == 0u) {
                continue;
            }
            if (sawtooth(cr)) {
                if constexpr (has_sawtooth) {
                    if (code != software && Regs::Stmodr::strsttrigsel1.in(half(Regs::Stmodr::reg, ch)) == code) {
                        triggered(ch, Kind::restart, 3);
                    }
                }
            } else if (code != software && Cr::tsel1.in(cr) == code) {
                // 22.4.7: "Each time a DAC interface detects a rising edge on
                // the selected trigger source ... The DAC_DORx register is
                // updated three dac_hclk cycles after the trigger occurs."
                triggered(ch, Kind::hardware, 3);
            }
        }
    }
    /// The same on the ramp's list of step inputs.
    void step_pulse(uint8_t code) {
        if constexpr (has_sawtooth) {
            for (uint8_t ch = 0; ch < channels; ++ch) {
                const uint32_t cr = half(Cr::reg, ch);
                if (open_ && (cr & Cr::ten1) != 0u && sawtooth(cr) && code != 0u &&
                    Regs::Stmodr::stinctrigsel1.in(half(Regs::Stmodr::reg, ch)) == code) {
                    triggered(ch, Kind::step, 3);
                }
            }
        }
    }

    /// The level of a channel's DMA request.
    bool request(uint8_t ch) const { return channel_[ch].asking; }
    /// The interrupt output. 22.4.8: "For each DAC channelx, an interrupt is
    /// also generated if its corresponding DMAUDRIEx bit in the DAC_CR
    /// register is enabled."
    bool raised() const {
        return (regs_.has(Sr::reg, Sr::dmaudr1) && regs_.has(Cr::reg, Cr::dmaudrie1)) ||
               (regs_.has(Sr::reg, Sr::dmaudr2) && regs_.has(Cr::reg, Cr::dmaudrie2));
    }

    /// What the channel puts on its pad, in millivolts, or -1 when it does
    /// not drive it or the pad is not analog.
    int32_t pad(uint8_t ch, uint32_t vref_mv) const {
        if (!on(ch) || !reaches_pad(ch) || SimPads::mode(pads[ch]) != SimPadMode::analog) {
            return -1;
        }
        return volts(ch, vref_mv);
    }
    /// What the blocks inside the chip see of it: the same, or -1.
    int32_t inside(uint8_t ch, uint32_t vref_mv) const {
        if (!on(ch) || !reaches_inside(ch)) {
            return -1;
        }
        return volts(ch, vref_mv);
    }

    // ---- SimDevice ------------------------------------------------------------

    uint32_t read(uint32_t offset, uint8_t) { return closed("read") ? 0u : regs_.software_read(offset); }

    void write(uint32_t offset, uint32_t value, uint8_t bytes) {
        if (closed("written")) {
            return;
        }
        const uint32_t before = regs_.get(Cr::reg);
        regs_.software_write(offset, value, bytes);
        const uint8_t served = SimDma::serving();
        for (uint8_t ch = 0; ch < 2u; ++ch) {
            if (served != SimDma::nobody && served == dma_id[ch]) {
                channel_[ch].asking = false;   // the controller's acknowledge comes with its beat
            }
        }
        if (offset == Cr::reg.offset) {
            control(before);
        } else if (offset == Regs::Swtrigr::reg.offset) {
            software_trigger(value);
        } else if (offset >= Regs::Dhr12r1::reg.offset && offset <= Regs::Dhr8rd::reg.offset) {
            hold(offset, value);
        }
        if constexpr (has_modes) {
            if (offset == Regs::Ccr::reg.offset) {
                channel_[0].trimmed_at = channel_[1].trimmed_at = SimBus::now();
                later(pace_.trim_settle, 0, Kind::comparison);
                later(pace_.trim_settle, 1, Kind::comparison);
            } else if (offset == Regs::Shsr1::reg.offset || offset == Regs::Shsr2::reg.offset) {
                crossing(offset == Regs::Shsr1::reg.offset ? 0u : 1u);
            } else if (offset == Regs::Mcr::reg.offset && pace_.busy_at_mode) {
                // 22.7.14, BWST: "systematically set just after sample and
                // hold mode enable", read as the write of MODE.
                for (uint8_t ch = 0; ch < channels; ++ch) {
                    const bool now = (mode(ch) & 4u) != 0u;
                    if (now && !channel_[ch].holding) {
                        crossing(ch);
                    }
                    channel_[ch].holding = now;
                }
            }
        }
    }

    uint64_t next() const {
        uint64_t at = SimBus::never;
        for (const Due& d : due_) {
            at = std::min(at, d.at);
        }
        return at;
    }
    void run() {
        const auto first = std::min_element(due_.begin(), due_.end(),
                                            [](const Due& a, const Due& b) { return a.at < b.at; });
        const Due d = *first;
        due_.erase(first);
        happen(d);
    }

    /// The request numbers of the two channels at the DMA, set by the table.
    std::array<uint8_t, 2> dma_id{0xFE, 0xFE};

private:
    enum class Kind : uint8_t {
        follow,       ///< a write with no trigger reaches the output
        software,     ///< a software trigger does
        hardware,     ///< an edge does
        restart,      ///< the ramp back to its start
        step,         ///< the ramp one step on
        ask,          ///< the DMA request goes up
        ready,        ///< the output has woken up
        asleep,       ///< the ready flag of a channel turned off falls
        comparison,   ///< the trimming's comparator has settled
        crossed,      ///< a sample time has reached the slow clock
    };
    struct Due {
        uint64_t at;
        uint8_t ch;
        Kind kind;
    };
    struct Channel {
        uint32_t held = 0, held_b = 0;       // DHR, DHRB
        uint32_t lfsr = 0xAAA;               // 22.4.9: "The preloaded value in LFSR is 0xAAA"
        uint32_t counter = 0;                // the triangle's
        bool falling = false;
        uint32_t ramp = 0;                   // the sawtooth's, 16 bits
        bool second = false;                 // a pair's second sample is next
        bool asking = false;                 // the DMA request
        bool holding = false;                // its mode is a sample-and-hold one
        uint64_t loaded_at = 0;              // the last change of DOR
        bool loaded = false;
        uint64_t trimmed_at = 0;
    };

    // ---- the registers by channel: channel 2's half is sixteen bits up ---------

    uint32_t half(const Register& r, uint8_t ch) const { return regs_.get(r) >> (ch == 0u ? 0u : 16u); }
    void put(const Register& r, const Field& f, uint8_t ch, uint32_t value) {
        const uint32_t sh = ch == 0u ? 0u : 16u;
        regs_.put(r, (regs_.get(r) & ~(f.mask << sh)) | (f.of(value) << sh));
    }
    static bool sawtooth(uint32_t cr) { return has_sawtooth && Cr::wave1.in(cr) == 3u; }
    bool enabled(uint8_t ch) const { return (half(Cr::reg, ch) & Cr::en1) != 0u; }
    bool on(uint8_t ch) const { return open_ && enabled(ch) && channel_awake_[ch]; }

    uint32_t mode(uint8_t ch) const {
        if constexpr (has_modes) {
            return Regs::Mcr::mode1.in(half(Regs::Mcr::reg, ch));
        } else {
            return (half(Cr::reg, ch) & Cr::boff1) != 0u ? 2u : 0u;
        }
    }
    bool buffered(uint8_t ch) const { return (mode(ch) & 2u) == 0u; }
    /// Table 193, "Channel output modes summary": codes 3 and 7 are the
    /// inside alone; 1, 3, 5, 6 and 7 reach it.
    bool reaches_pad(uint8_t ch) const { return ch < channels && pads[ch].valid() && (mode(ch) & 3u) != 3u; }
    bool reaches_inside(uint8_t ch) const {
        const uint32_t m = mode(ch);
        return ch < channels && has_modes && ((m & 1u) != 0u || m == 6u);
    }

    int32_t volts(uint8_t ch, uint32_t vref_mv) const {
        const auto& dor = ch == 0u ? Regs::Dor1::reg : Regs::Dor2::reg;
        uint32_t code = regs_.get(dor) & 0xFFFu;
        if constexpr (has_rate) {
            if ((half(Sr::reg, ch) & Sr::dorstat1) != 0u) {
                code = Regs::Dor1::second.in(regs_.get(dor));
            }
        }
        // 22.4.6: "DAC output = VREF x DOR / 4096".
        int32_t mv = static_cast<int32_t>((static_cast<uint64_t>(vref_mv) * code + 2048u) / 4096u);
        if (buffered(ch)) {
            if constexpr (has_modes) {
                mv += static_cast<int32_t>(Regs::Ccr::otrim1.in(half(Regs::Ccr::reg, ch))) -
                      static_cast<int32_t>(pace_.best[ch]);
            }
            mv = std::clamp(mv, int32_t{200}, static_cast<int32_t>(vref_mv) - 200);
        }
        return mv;
    }

    // ---- what a write does -------------------------------------------------------

    void control(uint32_t before) {
        const uint32_t cr = regs_.get(Cr::reg);
        for (uint8_t ch = 0; ch < 2u; ++ch) {
            const uint32_t was = before >> (16u * ch), is = cr >> (16u * ch);
            Channel& c = channel_[ch];
            if ((is & ~was & Cr::en1) != 0u) {
                turn_on(ch);
            } else if ((was & ~is & Cr::en1) != 0u) {
                channel_awake_[ch] = false;
                if constexpr (has_rate) {
                    // "This bit is set and cleared by hardware" (22.7.14),
                    // and no manual says how long after EN.
                    if (pace_.ready_fall == 0u) {
                        put(Sr::reg, Sr::dac1rdy, ch, 0);
                    } else {
                        later(pace_.ready_fall, ch, Kind::asleep);
                    }
                }
            }
            if ((is & Cr::wave1) != 0u && (is & Cr::ten1) == 0u) {
                // 22.7.1, WAVE: "Only used if bit TEN1 = 1".
                regs_.breach("a wave with no trigger");
            }
            if ((is & Cr::wave1) == 0u) {
                // 22.4.9: "It is possible to reset LFSR wave generation by
                // resetting the WAVEx[1:0] bits"; 22.4.10 the same of the
                // triangle.
                c.lfsr = 0xAAA;
                c.counter = 0;
                c.falling = false;
            }
            if ((is & Cr::ten1) == 0u && (was & Cr::ten1) != 0u) {
                later(bus(1), ch, Kind::follow);   // 22.7.1, TEN clear: DHR goes to DOR
            }
            if (has_modes && !pace_.request_stands && (is & Cr::dmaen1) == 0u) {
                // Version 2 keeps the request standing: ES0206 2.6.1, "DMA
                // request not automatically cleared by clearing DMAEN". The
                // manuals of the later ones do not say.
                c.asking = false;
                drop(ch, Kind::ask);
            }
            if constexpr (has_modes) {
                if ((is & ~was & Cr::cen1) != 0u) {
                    c.trimmed_at = SimBus::now();
                    later(pace_.trim_settle, ch, Kind::comparison);
                } else if ((is & Cr::cen1) == 0u) {
                    put(Sr::reg, Sr::cal_flag1, ch, 0);
                }
            }
        }
    }

    void turn_on(uint8_t ch) {
        if (reaches_pad(ch) && SimPads::mode(pads[ch]) != SimPadMode::analog) {
            regs_.breach("channel " + std::to_string(ch + 1) + " enabled onto a pad that is not analog");
        }
        if constexpr (has_rate) {
            // Table 191, "HFSEL description".
            if (Regs::Mcr::hfsel.in(regs_.get(Regs::Mcr::reg)) < dac_least_hfsel()) {
                regs_.breach("a channel enabled with HFSEL set for a slower bus");
            }
        }
        drop(ch, Kind::ready);
        later(pace_.wakeup, ch, Kind::ready);
        if (has_modes && (mode(ch) & 4u) != 0u) {
            crossing(ch);   // 22.7.14: "systematically set just after sample and hold mode enable"
        }
    }
    /// 22.7.14, BWST: "set each time the software writes the register
    /// DAC_SHSR1 ... It takes about 3 LSI/LSE periods of synchronization".
    /// With that clock stopped it stands.
    void crossing(uint8_t ch) {
        if constexpr (has_modes) {
            put(Sr::reg, Sr::bwst1, ch, 1);
            drop(ch, Kind::crossed);
            if (pace_.slow != 0u) {
                later(3u * pace_.slow, ch, Kind::crossed);
            }
        }
    }
    uint32_t dac_least_hfsel() const {
        return pace_.bus_hz > 160'000'000u ? 2u : pace_.bus_hz > 80'000'000u ? 1u : 0u;
    }

    /// 22.4.4: "writing new data or asserting the trigger is not allowed when
    /// ENx bit is set while DACxRDY signal is reset".
    void not_ready(uint8_t ch, const char* what) {
        if (has_rate && enabled(ch) && !channel_awake_[ch]) {
            regs_.breach(std::string(what) + " before channel " + std::to_string(ch + 1) + " is ready");
        }
    }

    void software_trigger(uint32_t value) {
        for (uint8_t ch = 0; ch < channels; ++ch) {
            const uint32_t cr = half(Cr::reg, ch);
            const bool armed = (cr & Cr::ten1) != 0u;
            if ((value & (Regs::Swtrigr::swtrig1 << ch)) != 0u && armed) {
                // 22.4.7: "When software trigger is selected, the transfer
                // from the DAC_DHRx register to the DAC_DORx register takes
                // only one dac_hclk clock cycle."
                if (!sawtooth(cr) && Cr::tsel1.in(cr) == software) {
                    triggered(ch, Kind::software, 1);
                }
                if constexpr (has_sawtooth) {
                    if (sawtooth(cr) && Regs::Stmodr::strsttrigsel1.in(half(Regs::Stmodr::reg, ch)) == 0u) {
                        triggered(ch, Kind::restart, 1);
                    }
                }
            }
            if constexpr (has_sawtooth) {
                if ((value & (Regs::Swtrigr::swtrigb1 << ch)) != 0u && armed && sawtooth(cr) &&
                    Regs::Stmodr::stinctrigsel1.in(half(Regs::Stmodr::reg, ch)) == 0u) {
                    triggered(ch, Kind::step, 1);
                }
            }
        }
    }

    void triggered(uint8_t ch, Kind kind, uint32_t cycles) {
        not_ready(ch, "a trigger");
        later(bus(cycles), ch, kind);
    }

    /// The six holding registers are one a channel: 22.4.5, the data "is
    /// loaded into" DHRx whichever register was written.
    void hold(uint32_t offset, uint32_t value) {
        const auto one = [&](uint8_t ch, uint32_t data, uint32_t second) {
            if (ch >= channels) {
                return;
            }
            not_ready(ch, "data");
            Channel& c = channel_[ch];
            c.held = data;
            c.held_b = second;
            mirror(ch);
            if ((half(Cr::reg, ch) & Cr::ten1) == 0u) {
                // 22.4.5: with no trigger "data stored in the DAC_DHRx
                // register are automatically transferred to the DAC_DORx
                // register after one dac_hclk clock cycle".
                later(bus(1), ch, Kind::follow);
            }
        };
        const uint32_t low = value & 0xFFFFu, high = value >> 16;
        switch (offset) {
            case Regs::Dhr12r1::reg.offset: one(0, low & 0xFFFu, high & 0xFFFu); break;
            case Regs::Dhr12r2::reg.offset: one(1, low & 0xFFFu, high & 0xFFFu); break;
            case Regs::Dhr12l1::reg.offset: one(0, low >> 4, high >> 4); break;
            case Regs::Dhr12l2::reg.offset: one(1, low >> 4, high >> 4); break;
            // "8-bit right alignment: the software has to load data into the
            // DAC_DHR8Rx [7:0] bits (stored into the DHRx[11:4] bits)".
            case Regs::Dhr8r1::reg.offset: one(0, (value & 0xFFu) << 4, (value >> 8 & 0xFFu) << 4); break;
            case Regs::Dhr8r2::reg.offset: one(1, (value & 0xFFu) << 4, (value >> 8 & 0xFFu) << 4); break;
            case Regs::Dhr12rd::reg.offset: one(0, low & 0xFFFu, 0); one(1, high & 0xFFFu, 0); break;
            case Regs::Dhr12ld::reg.offset: one(0, low >> 4, 0); one(1, high >> 4, 0); break;
            case Regs::Dhr8rd::reg.offset: one(0, (value & 0xFFu) << 4, 0); one(1, (value >> 8 & 0xFFu) << 4, 0); break;
            default: break;
        }
    }
    /// The holding register read back through its right-aligned address,
    /// whichever wrote it: seen on an STM32F429, and in no manual.
    void mirror(uint8_t ch) {
        const Channel& c = channel_[ch];
        const uint32_t pair = c.held | (has_rate ? c.held_b << 16 : 0u);
        regs_.put(ch == 0u ? Regs::Dhr12r1::reg : Regs::Dhr12r2::reg, pair);
    }

    // ---- what falls due ------------------------------------------------------------

    void happen(const Due& d) {
        Channel& c = channel_[d.ch];
        const uint32_t cr = half(Cr::reg, d.ch);
        switch (d.kind) {
            case Kind::follow:
                if ((cr & Cr::ten1) == 0u) {
                    load(d.ch, formatted(d.ch, c.held), formatted(d.ch, c.held_b));
                }
                break;
            case Kind::software:
            case Kind::hardware:
                if (d.kind == Kind::software) {
                    put_trigger(d.ch);
                }
                convert(d.ch, d.kind == Kind::hardware);
                break;
            case Kind::restart:
                if constexpr (has_sawtooth) {
                    c.ramp = Regs::Str1::strstdata.in(str(d.ch)) << 4;
                    load(d.ch, c.ramp >> 4, 0);
                }
                break;
            case Kind::step:
                if constexpr (has_sawtooth) {
                    // "The STRSTTRIG signal has higher priority than STINCTRIG."
                    if (waiting(d.ch, Kind::restart, d.at)) {
                        break;
                    }
                    const uint32_t s = str(d.ch), by = Regs::Str1::stincdata.in(s);
                    // "When the counter reaches 0x0000 or 0xFFFF, the value is
                    // saturated."
                    c.ramp = (s & Regs::Str1::stdir) != 0u ? std::min(c.ramp + by, uint32_t{0xFFFF})
                                                           : c.ramp - std::min(c.ramp, by);
                    // "The DAC output is used from 12 MSBs of those counter
                    // value."
                    load(d.ch, c.ramp >> 4, 0);
                }
                break;
            case Kind::ask:
                c.asking = true;
                break;
            case Kind::ready:
                if (enabled(d.ch)) {
                    channel_awake_[d.ch] = true;
                    if constexpr (has_rate) {
                        put(Sr::reg, Sr::dac1rdy, d.ch, 1);
                    }
                }
                break;
            case Kind::asleep:
                if constexpr (has_rate) {
                    if (!channel_awake_[d.ch]) {
                        put(Sr::reg, Sr::dac1rdy, d.ch, 0);
                    }
                }
                break;
            case Kind::comparison:
                if constexpr (has_modes) {
                    // 22.4.13: "if applied in other modes when the buffer is
                    // off, it has no effect"; the flag stands for the trim
                    // written tTRIM ago, and for no later one.
                    if (SimBus::now() - c.trimmed_at >= pace_.trim_settle && (cr & Cr::cen1) != 0u &&
                        buffered(d.ch)) {
                        put(Sr::reg, Sr::cal_flag1, d.ch,
                            Regs::Ccr::otrim1.in(half(Regs::Ccr::reg, d.ch)) >= pace_.best[d.ch] ? 1u : 0u);
                    }
                }
                break;
            case Kind::crossed:
                if constexpr (has_modes) {
                    put(Sr::reg, Sr::bwst1, d.ch, 0);
                }
                break;
        }
    }

    uint32_t str(uint8_t ch) const {
        if constexpr (has_sawtooth) {
            return regs_.get(ch == 0u ? Regs::Str1::reg : Regs::Str2::reg);
        } else {
            return 0;
        }
    }
    /// 22.7.2: the bit "is cleared by hardware ... once the DAC_DHR1 register
    /// value has been loaded into the DAC_DOR1 register".
    void put_trigger(uint8_t ch) {
        regs_.put(Regs::Swtrigr::reg, regs_.get(Regs::Swtrigr::reg) & ~(Regs::Swtrigr::swtrig1 << ch));
    }

    /// Signed samples: 22.7.16, "Input data is in signed format (2's
    /// complement). The MSB bit represents the sign." On an STM32H562 the
    /// output register then holds the code with that bit turned over.
    uint32_t formatted(uint8_t ch, uint32_t code) const {
        if constexpr (has_rate) {
            if ((half(Regs::Mcr::reg, ch) & Regs::Mcr::sinformat1) != 0u) {
                return code ^ 0x800u;
            }
        }
        return code;
    }

    /// A trigger's work: the output register, then the request.
    void convert(uint8_t ch, bool hardware) {
        Channel& c = channel_[ch];
        const uint32_t cr = half(Cr::reg, ch);
        const uint32_t held = formatted(ch, c.held);
        const uint32_t mask = dac_wave_amplitude(static_cast<uint8_t>(Cr::mamp1.in(cr)));
        bool pair = false;
        if constexpr (has_rate) {
            pair = (half(Regs::Mcr::reg, ch) & Regs::Mcr::dmadouble1) != 0u;
        }
        if (pair && !c.second && pace_.pair_waits && hardware && (cr & Cr::dmaen1) != 0u && c.asking) {
            put(Sr::reg, Sr::dmaudr1, ch, 1);
            return;
        }
        if (pair && c.second) {
            // 22.4.8: "When the next trigger is detected, the actual DAC data
            // is loaded into the DAC_DHRBx register. This second trigger does
            // not generate any DMA request."
            c.second = false;
            if constexpr (has_rate) {
                put(Sr::reg, Sr::dorstat1, ch, 1);
            }
            moved(ch);
            return;
        }
        uint32_t code = held;
        switch (Cr::wave1.in(cr)) {
            case 0: break;
            case 1: {
                // 22.4.9: the register's value, masked, "is added up to the
                // DAC_DHRx contents without overflow"; figure 161 shows the
                // preloaded value at the first trigger and 0xD55 at the
                // second, so the register steps after it is used. Figure 160
                // is the feedback: bits 0, 1, 4 and 6, and "if LFSR is 0x0000,
                // a 1 is injected into it". "Without overflow" is not what an
                // STM32H562RG does: its sum keeps twelve bits and wraps, 4000
                // plus 0xAAA being 2634.
                code = (held + (c.lfsr & mask)) & 0xFFFu;
                const uint32_t in = ((c.lfsr ^ c.lfsr >> 1 ^ c.lfsr >> 4 ^ c.lfsr >> 6) & 1u) ^
                                    (c.lfsr == 0u ? 1u : 0u);
                c.lfsr = c.lfsr >> 1 | in << 11;
                break;
            }
            default:
                // 22.4.10: "The triangle counter is incremented as long as it
                // is less than the maximum amplitude ... Once the configured
                // amplitude is reached, the counter is decremented down to 0,
                // then incremented again and so on." Its sum is "without
                // overflow" too: held at the top below, which no chip has
                // been asked.
                code = held + c.counter;
                if (c.counter >= mask) {
                    c.falling = true;
                } else if (c.counter == 0u) {
                    c.falling = false;
                }
                c.falling ? --c.counter : ++c.counter;
                break;
        }
        if constexpr (has_rate) {
            put(Sr::reg, Sr::dorstat1, ch, 0);
        }
        c.second = pair;
        load(ch, std::min(code, uint32_t{0xFFF}), pair ? formatted(ch, c.held_b) : 0u);

        // 22.4.8: "When an external trigger (but not a software trigger)
        // occurs while the DMAENx bit is set, the value of the DAC_DHRx
        // register is transferred into the DAC_DORx register when the
        // transfer is complete, and a DMA request is generated." One bus
        // cycle is between the two here.
        if (!hardware || (cr & Cr::dmaen1) == 0u) {
            return;
        }
        // "if a second external trigger arrives before the acknowledgment for
        // the first external trigger is received (first request), then no new
        // request is issued and the DMA channelx underrun flag DMAUDRx in the
        // DAC_SR register is set".
        if (c.asking || waiting(ch, Kind::ask, SimBus::never)) {
            put(Sr::reg, Sr::dmaudr1, ch, 1);
        } else if ((half(Sr::reg, ch) & Sr::dmaudr1) == 0u) {
            later(bus(1), ch, Kind::ask);
        }
    }

    void load(uint8_t ch, uint32_t code, uint32_t second) {
        const uint32_t pair = code | (has_rate ? second << 16 : 0u);
        regs_.put(ch == 0u ? Regs::Dor1::reg : Regs::Dor2::reg, pair);
        moved(ch);
    }
    /// Table 191: the output register's update rate, "up to 1 value every"
    /// 3, 5 or 7 bus cycles.
    void moved(uint8_t ch) {
        Channel& c = channel_[ch];
        if constexpr (has_rate) {
            const uint32_t least = 3u + 2u * Regs::Mcr::hfsel.in(regs_.get(Regs::Mcr::reg));
            if (c.loaded && SimBus::now() - c.loaded_at < bus(least)) {
                regs_.breach("channel " + std::to_string(ch + 1) + " converted again inside its update time");
            }
        }
        c.loaded = true;
        c.loaded_at = SimBus::now();
    }

    // ---- time ------------------------------------------------------------------------

    uint64_t bus(uint32_t cycles) const { return static_cast<uint64_t>(cycles) * pace_.bus_divider; }
    void later(uint64_t cycles, uint8_t ch, Kind kind) { due_.push_back({SimBus::now() + cycles, ch, kind}); }
    void drop(uint8_t ch, Kind kind) {
        std::erase_if(due_, [&](const Due& d) { return d.ch == ch && d.kind == kind; });
    }
    bool waiting(uint8_t ch, Kind kind, uint64_t by) const {
        return std::any_of(due_.begin(), due_.end(),
                           [&](const Due& d) { return d.ch == ch && d.kind == kind && d.at <= by; });
    }

    bool closed(const char* what) const {
        if (!open_) {
            regs_.breach(std::string(what) + " with its clock gate closed");
        }
        return !open_;
    }

    SimRegisters regs_{Regs::block, "DAC"};
    SimDacPace pace_{};
    std::array<Channel, 2> channel_{};
    std::array<bool, 2> channel_awake_{};
    std::vector<Due> due_{};
    bool open_ = false;
    bool gate_closed_ = true;   ///< since the last reset
};

/// The model's trigger inputs, by meaning: the driver's software, two edges a
/// timer of the test makes, and one the part has not.
enum class SimDacTrigger : uint8_t { software, edge, other_edge, absent };
/// Version 7's step inputs, a list of its own.
enum class SimDacStep : uint8_t { software, edge, absent };

/// The table: one converter of the version `R` on the simulated chip.
/// `channel_count` and `pad_count` are the instance's; one with no pad has
/// no buffer either, which is how the STM32G4's fast converters are.
template <typename R, uint8_t channel_count = 2, uint8_t pad_count = channel_count>
struct SimDac : SimChip {
    using Regs = R;
    using Trigger = SimDacTrigger;
    using StepTrigger = SimDacStep;
    using Out1 = std::conditional_t<(pad_count > 0u), SimPin<SimPinSel{'A', 4}>, DacChannelHasNoPad>;
    using Out2 = std::conditional_t<(pad_count > 1u), SimPin<SimPinSel{'A', 5}>, DacChannelHasNoPad>;

    static constexpr uint8_t instance = 1;
    static constexpr uint8_t channels = channel_count;
    static constexpr uint8_t pads = pad_count;
    static constexpr bool buffer = pad_count > 0u;
    static constexpr bool present() { return true; }
    static constexpr bool known() { return true; }

    static inline SimDacV2<R> block{};

    static auto& regs() { return block.block; }
    static constexpr uint8_t irq() { return 0; }
    static void bus_clock(bool on) {
        SimBus::idle();
        block.gate(on);
    }
    static bool bus_clock() {
        SimBus::idle();
        return block.gate();
    }
    static void reset() {
        SimBus::idle();
        block.system_reset();
    }

    static constexpr uint8_t edge_code = 5;
    static constexpr uint8_t other_code = 2;
    static constexpr uint8_t step_code = 6;
    static constexpr bool trigger_valid(Trigger t) { return t <= Trigger::other_edge; }
    static constexpr uint32_t trigger_code(Trigger t) {
        return t == Trigger::edge ? edge_code : t == Trigger::other_edge ? other_code : software_code;
    }
    static constexpr Trigger trigger_from(uint32_t code) {
        return code == edge_code       ? Trigger::edge
               : code == other_code    ? Trigger::other_edge
               : code == software_code ? Trigger::software
                                       : Trigger::absent;
    }
    static constexpr bool step_trigger_valid(StepTrigger s) { return s <= StepTrigger::edge; }
    static constexpr uint32_t step_trigger_code(StepTrigger s) { return s == StepTrigger::edge ? step_code : 0u; }
    static constexpr StepTrigger step_trigger_from(uint32_t code) {
        return code == step_code ? StepTrigger::edge : code == 0u ? StepTrigger::software : StepTrigger::absent;
    }

    /// Whether the RCC feeds it a clock it may run on, for a test to change.
    static inline bool clock_fits = true;
    static bool kernel_clock_ok() { return clock_fits; }
    static constexpr uint32_t trim_settle_us = 50;

    /// The DMA's requests of the two channels.
    static constexpr uint8_t dma_request(uint8_t ch) { return static_cast<uint8_t>(30u + ch); }
    template <typename Engine>
    static void arm_stream(volatile void* data, uint8_t request, DmaPriority level) {
        Engine::arm(data, request, level);
    }

    static void reset(const SimPace& pace, const SimDacPace& dac = {}, const SimDmaPace& dma = {}) {
        SimChip::reset(pace, dma);
        clock_fits = true;
        block.channels = channel_count;
        block.pads = {};
        if constexpr (pad_count > 0u) {
            block.pads[0] = Out1::name;
        }
        if constexpr (pad_count > 1u) {
            block.pads[1] = Out2::name;
        }
        block.dma_id = {dma_request(0), dma_request(1)};
        block.power(dac);
        SimBus::attach(block, &block.block, sizeof block.block);
        SimBus::wire(irq(), [](const void* m) { return static_cast<const SimDacV2<R>*>(m)->raised(); }, &block);
        SimDma::request(dma_request(0), [](const void* m) { return static_cast<const SimDacV2<R>*>(m)->request(0); },
                        &block);
        SimDma::request(dma_request(1), [](const void* m) { return static_cast<const SimDacV2<R>*>(m)->request(1); },
                        &block);
    }

private:
    static constexpr uint32_t software_code = detail::DacHasModes<R> ? 0u : 7u;
};

/// The same with the level a stream's engine is armed at, so with
/// claim_stream().
template <typename R, uint8_t channel_count = 2, uint8_t pad_count = channel_count>
struct SimDacStreams : SimDac<R, channel_count, pad_count> {
    static constexpr SimDmaPriority stream_level = SimDmaPriority::high;
};

static_assert(SimDevice<SimDacV2<DacV2Regs>> && SimDevice<SimDacV2<DacV7Regs>>);
static_assert(DacV2Chip<SimDac<DacV2Regs>> && DacV2Chip<SimDac<DacV4Regs>> && DacV2Chip<SimDac<DacV6Regs>> &&
              DacV2Chip<SimDacStreams<DacV7Regs, 2, 0>>);

} // namespace brio
