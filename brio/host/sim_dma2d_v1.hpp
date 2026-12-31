/*
 * sim_dma2d_v1.hpp
 *
 * ST's Chrom-Art accelerator (DMA2D), version 1, made of RAM: the engine
 * that brio/st/dma2d_v1.hpp drives, reading and writing the buffers of
 * brio/host/sim_memory.hpp beside the simulated core. Beside it SimDma2d,
 * the chip's table that puts the driver on it.
 *
 *     using Dma2d = brio::Dma2dV1<brio::SimDma2d>;
 *     brio::SimDma2d::power({.access = 8}, {.latency = 6});   // the machine at time zero
 *     const uint32_t at = brio::SimMemory::place(frame, sizeof frame);
 *     Dma2d::init();
 *     Dma2d::fill({.address = at}, 0xFF00'FF00u, {.pixels = 16, .lines = 8});
 *
 * The model is written from the manual, RM0090 Rev 22 chapter 11, over the
 * register description the driver uses. It computes every pixel from the
 * tables of 11.3.4 and 11.3.8 and the equation of 11.3.6, one at a time.
 *
 * TIME is the AHB clock's, which is the simulated core's. The engine works
 * a burst at a time, SimDma2dPace::burst pixels at most and never across a
 * line's end: a fetch from each source its mode reads, then the write, each
 * an access of `latency` cycles and one more for each word, after the dead
 * time where that is on. The pixels of a burst are in memory when its write
 * is over.
 *
 * WHERE THE MANUAL GIVES NO ORDER, the model puts a distance: START falls
 * and the flag of the end rises `apart` cycles from each other, the flag
 * first or last as `flag_first` says; the pixels are in memory before
 * either. Where it gives no answer the model takes the choice of the test:
 * whether the first line is the watermark's line 0 or its line 1
 * (`first_line`).
 *
 * SUSP and ABORT are taken at the end of the burst under way. An engine that
 * is not running holds ABORT at 0 and keeps SUSP as written.
 *
 * WHAT IT REPORTS as a breach, beside what the registers' description
 * forbids (brio/host/sim_registers.hpp): an access through the closed clock
 * gate; a configuration register changed under a table's load, or a table's
 * under a transfer; AM's meaningless code; and, in memory-to-memory mode, a
 * destination not aligned to the pixel, which the block does not check
 * (11.3.11 lists what it does).
 *
 * NO BREACH, because the manual gives the block an answer to it: a wrong
 * configuration, which raises CEIF and transfers nothing; an address no
 * memory answers, which raises TEIF; the CPU in a colour table that the
 * engine is using, which raises CAEIF, reads zero here and writes nothing;
 * a START beside another operation, which is dropped with no flag (11.5.1,
 * 11.5.8) and counted in dropped().
 */

#pragma once

#include <stddef.h>
#include <stdint.h>

#include <algorithm>
#include <array>
#include <optional>
#include <string>

#include "host/sim_bus.hpp"
#include "host/sim_chip.hpp"
#include "host/sim_memory.hpp"
#include "host/sim_registers.hpp"
#include "st/dma2d_v1.hpp"

namespace brio {

/// How the engine's bus behaves, and what the manual leaves open.
struct SimDma2dPace {
    uint32_t latency = 4;       ///< cycles of an access before its first word
    uint32_t jitter = 0;        ///< up to this many more, drawn at each burst
    uint32_t burst = 16;        ///< pixels, or a table's entries, in one access
    uint32_t apart = 12;        ///< cycles between START's fall and the end's flag
    bool flag_first = false;
    uint32_t first_line = 1;    ///< the number LWR gives to the first line
    bool abort_waits = false;   ///< ABORT set on an engine at rest stays, and ends the next operation
};

class SimDma2dV1 {
    using Regs = Dma2dV1Regs;
    using Cr = Regs::Cr;
    using Isr = Regs::Isr;
    using Pfccr = Regs::Pfccr;

public:
    Regs::Block<SimWord> block{};

    void power(const SimDma2dPace& pace) {
        pace_ = pace;
        open_ = false;
        transfers_ = dropped_ = 0;
        clut_ = {};
        reset();
    }
    /// The block's reset line. The tables are memory and keep their words.
    void reset() {
        regs_.reset();
        job_ = Job::none;
        ending_ = false;
        step_at_ = start_at_ = flag_at_ = SimBus::never;
    }
    void gate(bool on) { open_ = on; }
    bool gate() const { return open_; }

    /// The interrupt output.
    bool raised() const {
        return (regs_.get(Isr::reg) & (regs_.get(Cr::reg) >> Cr::enables_pos) & Isr::all) != 0u;
    }

    // ---- the model's inside, for a test ---------------------------------------

    /// Data transfers that ran, whatever their end.
    uint32_t transfers() const { return transfers_; }
    /// START bits written beside another operation.
    uint32_t dropped() const { return dropped_; }
    bool running() const { return job_ != Job::none; }

    // ---- SimDevice ------------------------------------------------------------

    uint32_t read(uint32_t offset, uint8_t bytes) {
        if (closed()) {
            return 0;
        }
        if (offset >= Regs::Clut::foreground.offset) {
            return in_table(offset, bytes) ? table(offset) : 0u;
        }
        return regs_.software_read(offset);
    }

    void write(uint32_t offset, uint32_t value, uint8_t bytes) {
        if (closed()) {
            return;
        }
        if (offset >= Regs::Clut::foreground.offset) {
            if (in_table(offset, bytes)) {
                table(offset) = value;
            }
            return;
        }
        if (offset == Cr::reg.offset) {
            control(value, bytes);
        } else if (offset == Regs::Ifcr::reg.offset) {
            regs_.software_write(offset, value, bytes);
            regs_.put(Isr::reg, regs_.get(Isr::reg) & ~value);
        } else if (offset == Pfccr::foreground.offset || offset == Pfccr::background.offset) {
            converter(offset == Pfccr::foreground.offset, value, bytes);
        } else {
            configuration(offset, value);
            regs_.software_write(offset, value, bytes);
        }
    }

    uint64_t next() const { return std::min({step_at_, start_at_, flag_at_}); }

    void run() {
        const uint64_t now = SimBus::now();
        if (flag_at_ <= now) {
            flag_at_ = SimBus::never;
            regs_.put(Isr::reg, regs_.get(Isr::reg) | flag_);
            return;
        }
        if (start_at_ <= now) {
            start_at_ = SimBus::never;
            idle();
            return;
        }
        step_at_ = SimBus::never;
        if (regs_.has(Cr::reg, Cr::abort)) {
            idle();
        } else if (wrong_) {
            end(Isr::ceif);
        } else if (job_ == Job::data) {
            burst();
        } else {
            load();
        }
        plan();
    }

private:
    enum class Job : uint8_t { none, data, foreground_table, background_table };

    struct Pixel {
        uint32_t a, r, g, b;
    };
    /// One image as its registers give it.
    struct Image {
        uint32_t at;        ///< the byte the line begins in
        uint32_t bits;      ///< of a pixel
        uint32_t offset;    ///< pixels to skip at a line's end
        uint32_t format;
        uint32_t alpha_mode;
        uint32_t alpha;
        uint32_t colour;
        uint8_t clut;
    };

    // ---- the registers' rules --------------------------------------------------

    bool closed() const {
        if (!open_) {
            regs_.breach("a register reached with the clock gate closed");
        }
        return !open_;
    }

    /// 11.3.14, 11.5.2: the CPU in a table while the engine is at work.
    bool in_table(uint32_t offset, uint8_t bytes) {
        if (bytes != 4u) {
            regs_.breach("a colour table reached " + std::to_string(bytes) + " bytes wide");
        }
        if (offset >= Regs::block.size) {
            return false;
        }
        if (job_ != Job::none) {
            regs_.set(Isr::reg, Isr::caeif, 1);
            return false;
        }
        return true;
    }
    uint32_t& table(uint32_t offset) {
        const uint32_t word = (offset - Regs::Clut::foreground.offset) / 4u;
        return clut_[word / Regs::Clut::words][word % Regs::Clut::words];
    }

    /// A register the operation under way reads, changed under it. The locks
    /// of the description name each field's own; this is the other one.
    void configuration(uint32_t offset, uint32_t value) const {
        if (job_ == Job::none || offset == Regs::Amtcr::reg.offset || value == regs_.software_read(offset)) {
            return;
        }
        const bool of_a_table = offset == Regs::Cmar::foreground.offset || offset == Regs::Cmar::background.offset;
        if (of_a_table == (job_ == Job::data)) {
            regs_.breach("offset " + std::to_string(offset) + " changed beside another operation");
        }
    }

    void control(uint32_t value, uint8_t bytes) {
        const bool started = regs_.has(Cr::reg, Cr::start);
        const bool suspended = regs_.has(Cr::reg, Cr::susp);
        if (job_ != Job::none && job_ != Job::data && Cr::mode.in(value) != regs_.get(Cr::reg, Cr::mode)) {
            regs_.breach("CR.MODE changed beside a table's load");
        }
        regs_.software_write(Cr::reg.offset, value, bytes);
        if (!started && regs_.has(Cr::reg, Cr::start)) {
            if (job_ != Job::none) {
                ++dropped_;
                regs_.set(Cr::reg, Cr::start, 0);
            } else {
                begin();
            }
        }
        if (job_ == Job::none) {
            if (!pace_.abort_waits) {
                regs_.set(Cr::reg, Cr::abort, 0);
            }
            return;
        }
        // A burst under way ends as it would have; a suspended engine takes
        // the abort, or goes on to its next burst.
        if (step_at_ == SimBus::never && !ending_ &&
            (regs_.has(Cr::reg, Cr::abort) || (suspended && !regs_.has(Cr::reg, Cr::susp)))) {
            plan();
        }
    }

    void converter(bool foreground, uint32_t value, uint8_t bytes) {
        const Register& r = foreground ? Pfccr::foreground : Pfccr::background;
        const uint32_t held = regs_.get(r);
        const uint32_t of_a_table = Pfccr::cs | Pfccr::ccm;
        if (job_ == Job::data && ((value ^ held) & of_a_table) != 0u) {
            regs_.breach(std::string(r.name) + "'s table fields changed under a transfer");
        }
        if (job_ != Job::none && job_ != Job::data && ((value ^ held) & r.defined() & ~of_a_table & ~Pfccr::start) != 0u) {
            regs_.breach(std::string(r.name) + "'s image fields changed under a table's load");
        }
        if (Pfccr::am.in(value) == 3u) {
            regs_.breach(std::string(r.name) + ".AM given its meaningless code");
        }
        regs_.software_write(r.offset, value, bytes);
        if (((value & ~held) & Pfccr::start) == 0u) {
            return;
        }
        if (job_ != Job::none) {
            ++dropped_;
            regs_.set(r, Pfccr::start, 0);
            return;
        }
        job_ = foreground ? Job::foreground_table : Job::background_table;
        wrong_ = false;
        entry_ = 0;
        const Register& from = foreground ? Regs::Cmar::foreground : Regs::Cmar::background;
        if (!regs_.has(r, Pfccr::ccm) && regs_.get(from) % 4u != 0u) {
            wrong_ = true;
        }
        plan();
    }

    // ---- the engine ------------------------------------------------------------

    uint32_t mode() const { return regs_.get(Cr::reg, Cr::mode); }
    bool fetches() const { return mode() != 3u; }
    bool blends() const { return mode() == 2u; }
    bool converts() const { return mode() != 0u; }

    static uint32_t bits_of_input(uint32_t cm) {
        static constexpr uint32_t bits[]{32, 24, 16, 16, 16, 8, 8, 16, 4, 8, 4};   // table 53, table 54
        return cm < 11u ? bits[cm] : 0u;
    }
    static uint32_t bits_of_output(uint32_t cm) {
        static constexpr uint32_t bits[]{32, 24, 16, 16, 16};   // table 58
        return cm < 5u ? bits[cm] : 0u;
    }
    /// 11.5.4: 32-bit pixels on 32 bits, 16-bit ones on 16; the others lie
    /// on any byte.
    static bool aligned(uint32_t at, uint32_t bits) { return (bits != 32u && bits != 16u) || at % (bits / 8u) == 0u; }

    /// 11.3.11, "Configuration error detection", line by line.
    bool configured() const {
        const uint32_t pixels = regs_.get(Regs::Nlr::reg, Regs::Nlr::pl);
        const auto input = [&](const Register& pfccr, const Register& mar, const Register& lor) {
            const uint32_t bits = bits_of_input(regs_.get(pfccr, Pfccr::cm));
            return bits != 0u && aligned(regs_.get(mar), bits) &&
                   (bits != 4u || (pixels % 2u == 0u && regs_.get(lor) % 2u == 0u));
        };
        if (pixels == 0u || regs_.get(Regs::Nlr::reg, Regs::Nlr::nl) == 0u) {
            return false;
        }
        if (fetches() && !input(Pfccr::foreground, Regs::Mar::foreground, Regs::Or::foreground)) {
            return false;
        }
        if (blends() && !input(Pfccr::background, Regs::Mar::background, Regs::Or::background)) {
            return false;
        }
        if (converts()) {
            const uint32_t bits = bits_of_output(regs_.get(Regs::Opfccr::reg));
            return bits != 0u && aligned(regs_.get(Regs::Mar::output), bits);
        }
        return true;
    }

    Image image(const Register& pfccr, const Register& mar, const Register& lor, const Register& colr,
                uint8_t clut) const {
        const uint32_t cm = regs_.get(pfccr, Pfccr::cm);
        return {regs_.get(mar), bits_of_input(cm), regs_.get(lor), cm, regs_.get(pfccr, Pfccr::am),
                regs_.get(pfccr, Pfccr::alpha), regs_.get(colr), clut};
    }

    void begin() {
        job_ = Job::data;
        ++transfers_;
        wrong_ = false;
        pixel_ = line_ = 0;
        if (!configured()) {
            wrong_ = true;
        } else {
            fg_ = image(Pfccr::foreground, Regs::Mar::foreground, Regs::Or::foreground, Regs::Colr::foreground, 0);
            bg_ = image(Pfccr::background, Regs::Mar::background, Regs::Or::background, Regs::Colr::background, 1);
            out_ = Image{};
            out_.at = regs_.get(Regs::Mar::output);
            out_.offset = regs_.get(Regs::Or::output);
            out_.format = regs_.get(Regs::Opfccr::reg);
            // "CM[3:0] bits of the DMA2D_FGPFCCR register defines the number
            // of bits per pixel for both input and output" (11.3.11).
            out_.bits = converts() ? bits_of_output(out_.format) : fg_.bits;
            if (!converts() && !aligned(out_.at, out_.bits)) {
                regs_.breach("a copy to an address its pixels are not aligned to");
            }
        }
        plan();
    }

    /// The next burst's end, unless the engine is held.
    void plan() {
        if (job_ == Job::none || ending_) {
            return;
        }
        if (regs_.has(Cr::reg, Cr::susp) && !wrong_ && !regs_.has(Cr::reg, Cr::abort)) {
            step_at_ = SimBus::never;
            return;
        }
        uint32_t cycles = pace_.latency;
        if (!wrong_) {
            const uint32_t dead =
                regs_.has(Regs::Amtcr::reg, Regs::Amtcr::en) ? regs_.get(Regs::Amtcr::reg, Regs::Amtcr::dt) : 0u;
            const auto access = [&](uint32_t bits) { return dead + pace_.latency + (count() * bits + 31u) / 32u; };
            if (job_ == Job::data) {
                cycles = access(out_.bits) + (fetches() ? access(fg_.bits) : 0u) + (blends() ? access(bg_.bits) : 0u);
            } else {
                cycles = access(entry_bytes() * 8u);
            }
            cycles += SimBus::draw(pace_.jitter);
        }
        step_at_ = SimBus::now() + cycles;
    }
    uint32_t count() const {
        const uint32_t left = job_ == Job::data ? regs_.get(Regs::Nlr::reg, Regs::Nlr::pl) - pixel_ : entries() - entry_;
        return std::min(left, pace_.burst);
    }

    void burst() {
        const uint32_t many = count();
        for (uint32_t i = 0; i < many; ++i) {
            if (!one(pixel_ + i)) {
                end(Isr::teif);
                return;
            }
        }
        pixel_ += many;
        if (pixel_ < regs_.get(Regs::Nlr::reg, Regs::Nlr::pl)) {
            return;
        }
        // The line is done: 11.3.13, then each image's next one.
        if (line_ + pace_.first_line == regs_.get(Regs::Lwr::reg)) {
            regs_.set(Isr::reg, Isr::twif, 1);
        }
        for (Image* m : {&fg_, &bg_, &out_}) {
            m->at += (pixel_ + m->offset) * m->bits / 8u;
        }
        pixel_ = 0;
        if (++line_ == regs_.get(Regs::Nlr::reg, Regs::Nlr::nl)) {
            end(Isr::tcif);
        }
    }

    /// Pixel `i` of the line; false when no memory answers.
    bool one(uint32_t i) {
        if (!fetches()) {
            return store(i, regs_.get(Regs::Ocolr::reg));
        }
        const std::optional<uint32_t> fg = fetch(fg_, i);
        if (!fg) {
            return false;
        }
        if (!converts()) {
            return store(i, *fg);
        }
        Pixel p = expand(fg_, *fg);
        if (blends()) {
            const std::optional<uint32_t> bg = fetch(bg_, i);
            if (!bg) {
                return false;
            }
            p = mix(p, expand(bg_, *bg));
        }
        return store(i, pack(p));
    }

    static std::optional<uint32_t> fetch(const Image& m, uint32_t i) {
        const uint32_t bit = i * m.bits;
        const uint8_t* p = SimMemory::reach(m.at + bit / 8u, (m.bits + 7u) / 8u);
        if (p == nullptr) {
            return std::nullopt;
        }
        if (m.bits == 4u) {
            return (static_cast<uint32_t>(*p) >> (bit % 8u)) & 0xFu;   // table 54: pixel 0 in the low half
        }
        uint32_t v = 0;
        for (uint32_t b = 0; b < m.bits / 8u; ++b) {
            v |= static_cast<uint32_t>(p[b]) << (8u * b);
        }
        return v;
    }
    bool store(uint32_t i, uint32_t v) const {
        const uint32_t bit = i * out_.bits;
        uint8_t* p = SimMemory::reach(out_.at + bit / 8u, (out_.bits + 7u) / 8u);
        if (p == nullptr) {
            return false;
        }
        if (out_.bits == 4u) {
            const uint32_t shift = bit % 8u;
            *p = static_cast<uint8_t>((*p & ~(0xFu << shift)) | ((v & 0xFu) << shift));
        }
        for (uint32_t b = 0; b < out_.bits / 8u; ++b) {
            p[b] = static_cast<uint8_t>(v >> (8u * b));
        }
        return true;
    }

    /// "The extension to 8-bit per channel is performed by copying the MSBs
    /// into the LSBs" (11.3.4).
    static uint32_t wide(uint32_t v, uint32_t bits) {
        uint32_t out = v << (8u - bits);
        for (uint32_t have = bits; have < 8u; have *= 2u) {
            out |= out >> have;
        }
        return out & 0xFFu;
    }

    Pixel expand(const Image& m, uint32_t v) const {
        const auto direct = [](uint32_t rgb, uint32_t a) {
            return Pixel{a, (rgb >> 16) & 0xFFu, (rgb >> 8) & 0xFFu, rgb & 0xFFu};
        };
        const auto indexed = [&](uint32_t index) { return clut_[m.clut][index]; };
        Pixel p{};
        switch (m.format) {
            case 0: p = direct(v, v >> 24); break;
            case 1: p = direct(v, 0xFF); break;
            case 2: p = {0xFF, wide(v >> 11, 5), wide((v >> 5) & 0x3Fu, 6), wide(v & 0x1Fu, 5)}; break;
            case 3:
                p = {(v >> 15) != 0u ? 0xFFu : 0u, wide((v >> 10) & 0x1Fu, 5), wide((v >> 5) & 0x1Fu, 5),
                     wide(v & 0x1Fu, 5)};
                break;
            case 4:
                p = {wide(v >> 12, 4), wide((v >> 8) & 0xFu, 4), wide((v >> 4) & 0xFu, 4), wide(v & 0xFu, 4)};
                break;
            case 5: p = direct(indexed(v), indexed(v) >> 24); break;
            case 6: p = direct(indexed(v & 0xFu), wide(v >> 4, 4)); break;
            case 7: p = direct(indexed(v & 0xFFu), v >> 8); break;
            case 8: p = direct(indexed(v), indexed(v) >> 24); break;
            case 9: p = direct(m.colour, v); break;
            default: p = direct(m.colour, wide(v, 4)); break;
        }
        if (m.alpha_mode == 1u) {
            p.a = m.alpha;                      // table 55
        } else if (m.alpha_mode == 2u) {
            p.a = p.a * m.alpha / 255u;
        }
        return p;
    }

    /// 11.3.6. Two transparent pixels divide by zero in the equation: the
    /// colour is then nobody's, and black here.
    static Pixel mix(const Pixel& f, const Pixel& b) {
        const uint32_t both = f.a * b.a / 255u;
        const uint32_t a = f.a + b.a - both;
        const auto channel = [&](uint32_t cf, uint32_t cb) {
            return a == 0u ? 0u : (cf * f.a + cb * b.a - cb * both) / a;
        };
        return {a, channel(f.r, b.r), channel(f.g, b.g), channel(f.b, b.b)};
    }

    /// Table 59, the high bits of each channel kept.
    uint32_t pack(const Pixel& p) const {
        switch (out_.format) {
            case 0: return (p.a << 24) | (p.r << 16) | (p.g << 8) | p.b;
            case 1: return (p.r << 16) | (p.g << 8) | p.b;
            case 2: return ((p.r >> 3) << 11) | ((p.g >> 2) << 5) | (p.b >> 3);
            case 3: return ((p.a >> 7) << 15) | ((p.r >> 3) << 10) | ((p.g >> 3) << 5) | (p.b >> 3);
            default: return ((p.a >> 4) << 12) | ((p.r >> 4) << 8) | ((p.g >> 4) << 4) | (p.b >> 4);
        }
    }

    // ---- a table's load ----------------------------------------------------------

    bool of_foreground() const { return job_ == Job::foreground_table; }
    const Register& converter() const { return of_foreground() ? Pfccr::foreground : Pfccr::background; }
    uint32_t entries() const { return regs_.get(converter(), Pfccr::cs) + 1u; }
    uint32_t entry_bytes() const { return regs_.has(converter(), Pfccr::ccm) ? 3u : 4u; }

    void load() {
        const uint32_t from = regs_.get(of_foreground() ? Regs::Cmar::foreground : Regs::Cmar::background);
        const uint32_t wide_as = entry_bytes();
        const uint32_t many = count();
        for (uint32_t i = 0; i < many; ++i, ++entry_) {
            const uint8_t* p = SimMemory::reach(from + entry_ * wide_as, wide_as);
            if (p == nullptr) {
                end(Isr::teif);
                return;
            }
            uint32_t v = wide_as == 3u ? 0xFF00'0000u : static_cast<uint32_t>(p[3]) << 24;
            v |= (static_cast<uint32_t>(p[2]) << 16) | (static_cast<uint32_t>(p[1]) << 8) | p[0];
            clut_[of_foreground() ? 0 : 1][entry_] = v;
        }
        if (entry_ == entries()) {
            end(Isr::ctcif);
        }
    }

    // ---- the end -----------------------------------------------------------------

    void end(uint32_t flag) {
        const uint64_t now = SimBus::now();
        ending_ = true;
        flag_ = flag;
        start_at_ = now + 1u + (pace_.flag_first ? pace_.apart : 0u);
        flag_at_ = now + 1u + (pace_.flag_first ? 0u : pace_.apart);
    }
    /// START reset, and with it SUSP and ABORT (11.5.1).
    void idle() {
        if (job_ == Job::data) {
            regs_.set(Cr::reg, Cr::start, 0);
        } else if (job_ != Job::none) {
            regs_.set(converter(), Pfccr::start, 0);
        }
        regs_.set(Cr::reg, Cr::susp, 0);
        regs_.set(Cr::reg, Cr::abort, 0);
        job_ = Job::none;
        ending_ = false;
    }

    SimRegisters regs_{Regs::block, "DMA2D"};
    SimDma2dPace pace_{};
    std::array<std::array<uint32_t, Regs::Clut::words>, 2> clut_{};
    bool open_ = false;
    Job job_ = Job::none;
    bool ending_ = false;                 // the work done, START or the flag to come
    bool wrong_ = false;                  // a wrong configuration, its flag to come
    uint32_t flag_ = 0;
    uint64_t step_at_ = SimBus::never;
    uint64_t start_at_ = SimBus::never;
    uint64_t flag_at_ = SimBus::never;
    Image fg_{}, bg_{}, out_{};
    uint32_t pixel_ = 0, line_ = 0, entry_ = 0;
    uint32_t transfers_ = 0, dropped_ = 0;
};

/// The table: the simulated chip's one accelerator, on line 4.
struct SimDma2d : SimChip {
    static constexpr bool present = true;
    static inline SimDma2dV1 block{};

    static auto& regs() { return block.block; }
    static constexpr uint8_t irq() { return 4; }

    static void clock(bool on) {
        SimBus::idle();
        block.gate(on);
    }
    static bool clock() {
        SimBus::idle();
        return block.gate();
    }
    static void reset() {
        clock(true);
        SimBus::idle();
        block.reset();
    }

    /// The machine at time zero, its memory empty.
    static void power(const SimPace& pace = {}, const SimDma2dPace& engine = {}) {
        SimChip::reset(pace);
        SimMemory::reset();
        block.power(engine);
        SimBus::attach(block, &block.block, sizeof block.block);
        SimBus::wire(irq(), [](const void* m) { return static_cast<const SimDma2dV1*>(m)->raised(); }, &block);
    }
};

static_assert(SimDevice<SimDma2dV1>);
static_assert(Dma2dV1Chip<SimDma2d>);

} // namespace brio
