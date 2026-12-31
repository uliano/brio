/*
 * sim_ltdc_v1.hpp
 *
 * ST's LCD-TFT display controller (LTDC), version 1, made of RAM: the block
 * that brio/st/ltdc_v1.hpp drives, scanning its frames beside the simulated
 * core and reading its layers out of the buffers of
 * brio/host/sim_memory.hpp. Beside it SimLtdc, the chip's table that puts
 * the driver on it.
 *
 *     using Ltdc = brio::LtdcV1<brio::SimLtdc>;
 *     brio::SimLtdc::power({.access = 8}, {.pixel = 10});   // the machine at time zero
 *     brio::SimLtdc::pixel_clock(true);
 *     Ltdc::timing(panel);
 *     ...                                                   // a layer, a reload, the enable
 *     brio::SimBus::advance(two_frames);
 *     CHECK(brio::SimLtdc::block.shown(3, 5) == 0xFF'00'00);   // what a panel would show there
 *
 * The model is written from the manual, RM0090 Rev 22 chapter 16, over the
 * register description the driver uses: the generator of 16.4.1, the shadow
 * registers and their two reloads, the four events, and every pixel of the
 * active area taken through 16.4.2 - the window, the format, the colour
 * table, the key, the two blendings - into a frame a test reads.
 *
 * TIME. One pixel takes SimLtdcPace::pixel cycles of the core. The generator
 * starts at 0/0 when LTDCEN rises, and is held at the last pixel of the
 * frame with it clear (16.4.1). A line of the picture is fetched and
 * coloured at the line's start.
 *
 * AN IMMEDIATE RELOAD CROSSES into the pixel clock's domain: the active
 * registers change `crossing` cycles after the store, or behind the next
 * access of a register of that domain, which holds the bus longer than the
 * crossing takes (16.3.2). IMR falls with it, or at once: the manual says
 * the first ("cleared only by hardware after reload"), an STM32F429 was
 * measured to do the second, and `imr_first` chooses.
 *
 * WHETHER A FLAG RISES WITH ITS ENABLE CLEAR the manual does not say;
 * `flag_needs_enable` chooses. Dithering changes nothing here: its sequence
 * is not in the manual.
 *
 * WHAT IT REPORTS as a breach, beside what the registers' description
 * forbids (brio/host/sim_registers.hpp): an access through the closed clock
 * gate; a register of the pixel clock's domain reached with that clock off;
 * a shadow register other than LxCR written again before its reload so that
 * what waited in it is lost (16.6's note); a blending factor of a reserved
 * code; an enabled layer whose window leaves the active area, at the reload
 * that brings it; an active area above 1024 x 768; and an entry of a colour
 * table written while its layer is shown (16.7.25).
 */

#pragma once

#include <stddef.h>
#include <stdint.h>

#include <algorithm>
#include <array>
#include <string>
#include <vector>

#include "host/sim_bus.hpp"
#include "host/sim_chip.hpp"
#include "host/sim_memory.hpp"
#include "host/sim_registers.hpp"
#include "st/ltdc_v1.hpp"

namespace brio {

/// How fast the pixels go, and what the manual leaves open.
struct SimLtdcPace {
    uint32_t pixel = 10;            ///< the core's cycles in a pixel clock
    uint32_t crossing = 40;         ///< cycles from an immediate reload to the active registers
    bool imr_first = false;         ///< IMR falls at the store, not at the change
    bool flag_needs_enable = true;  ///< an event with its enable clear leaves no flag
};

class SimLtdcV1 {
    using Regs = LtdcV1Regs;
    using Isr = Regs::Isr;
    using Gcr = Regs::Gcr;

public:
    Regs::Block<SimWord> block{};

    void power(const SimLtdcPace& pace) {
        pace_ = pace;
        gate_ = clocked_ = false;
        clut_ = {};
        frames_ = 0;
        shown_.clear();
        reset();
    }
    void reset() {
        active_.reset();
        waiting_.reset();
        written_.fill(false);
        frame_.clear();
        line_at_ = land_at_ = starve_at_ = SimBus::never;
    }
    void gate(bool on) { gate_ = on; }
    bool gate() const { return gate_; }
    void clocked(bool on) { clocked_ = on; }

    /// The two interrupt outputs (figure 85).
    bool raised() const { return standing(Isr::lif | Isr::rrif); }
    bool error_raised() const { return standing(Isr::fuif | Isr::terrif); }

    // ---- what a panel would show -------------------------------------------------

    /// Frames shown whole since the power came.
    uint32_t frames() const { return frames_; }
    /// The last whole frame's pixel, 0xRRGGBB, the active area's corner at
    /// 0/0.
    uint32_t shown(uint32_t x, uint32_t y) const {
        const size_t i = y * static_cast<size_t>(shown_width_) + x;
        return x < shown_width_ && i < shown_.size() ? shown_[i] : ~0u;
    }

    // ---- SimDevice ------------------------------------------------------------------

    uint32_t read(uint32_t offset, uint8_t) {
        if (closed(offset)) {
            return 0;
        }
        uint32_t value = 0;
        if (offset == Regs::Cpsr::reg.offset) {
            value = Regs::Cpsr::cxpos.of(x()) | Regs::Cpsr::cypos.of(y());
        } else if (offset == Regs::Cdsr::reg.offset) {
            value = phase();
        } else {
            value = active_.software_read(offset);
        }
        crossed(offset);
        return value;
    }

    void write(uint32_t offset, uint32_t value, uint8_t bytes) {
        if (closed(offset)) {
            return;
        }
        if (Regs::shadowed(offset)) {
            shadow(offset, value, bytes);
        } else if (offset >= Regs::LxCr::reg.offset) {
            entry(offset, value, bytes);
        } else if (offset == Regs::Icr::reg.offset) {
            active_.software_write(offset, value, bytes);
            active_.put(Regs::Icr::reg, 0);
            active_.put(Isr::reg, active_.get(Isr::reg) & ~value);
        } else if (offset == Regs::Srcr::reg.offset) {
            active_.software_write(offset, value, bytes);
            if ((value & Regs::Srcr::imr) != 0u) {
                land_at_ = SimBus::now() + pace_.crossing;
                if (pace_.imr_first) {
                    active_.set(Regs::Srcr::reg, Regs::Srcr::imr, 0);
                }
            }
        } else {
            const bool ran = running();
            active_.software_write(offset, value, bytes);
            if (running() != ran) {
                start(running());
            }
        }
        crossed(offset);
    }

    uint64_t next() const { return std::min({line_at_, land_at_, starve_at_}); }

    void run() {
        const uint64_t now = SimBus::now();
        if (land_at_ <= now) {
            land();
        } else if (line_at_ <= now) {
            line();
        } else if (starve_at_ <= now) {
            raise(Isr::fuif, Regs::Ier::fuie);
            starve_at_ = now + pace_.pixel < starve_to_ ? now + pace_.pixel : SimBus::never;
        }
    }

private:
    // ---- the registers ----------------------------------------------------------------

    /// Table 88: the registers no other clock than the pixel's keeps.
    static bool of_pixel_clock(uint32_t offset) {
        if (offset < Regs::LxCr::reg.offset) {
            return offset < Regs::Srcr::reg.offset || offset == Regs::Bccr::reg.offset ||
                   offset >= Regs::Lipcr::reg.offset;
        }
        const uint32_t at = in_layer(offset);
        return at != Regs::LxCr::reg.offset && at != Regs::LxCfbar::reg.offset && at != Regs::LxCfblr::reg.offset &&
               at != Regs::LxCfblnr::reg.offset;
    }
    /// A layer register's offset in the first layer, and its layer.
    static uint32_t in_layer(uint32_t offset) {
        return Regs::LxCr::reg.offset + (offset - Regs::LxCr::reg.offset) % Regs::layer_stride;
    }
    static uint8_t layer_of(uint32_t offset) {
        return static_cast<uint8_t>((offset - Regs::LxCr::reg.offset) / Regs::layer_stride);
    }

    bool closed(uint32_t offset) const {
        if (!gate_) {
            active_.breach("a register reached with the clock gate closed");
        } else if (of_pixel_clock(offset) && !clocked_) {
            active_.breach("offset " + std::to_string(offset) + " reached with the pixel clock off");
        }
        return !gate_ || (of_pixel_clock(offset) && !clocked_);
    }
    /// The bus was held for five pixel clocks: a reload on its way is over.
    void crossed(uint32_t offset) {
        if (of_pixel_clock(offset) && land_at_ != SimBus::never) {
            land();
        }
    }

    void shadow(uint32_t offset, uint32_t value, uint8_t bytes) {
        const uint32_t at = in_layer(offset);
        const uint32_t held = waiting_.software_read(offset);
        if (written_[offset / 4u]) {
            // LxCR's three bits have a verb each, and a second write of it
            // stands in the place of the first (16.6's note).
            if (at != Regs::LxCr::reg.offset && held != value) {
                waiting_.breach("offset " + std::to_string(offset) + " written again before its reload: " +
                                std::to_string(held) + " lost");
            }
        }
        if (at == Regs::LxBfcr::reg.offset) {
            const uint32_t f1 = Regs::LxBfcr::bf1.in(value);
            const uint32_t f2 = Regs::LxBfcr::bf2.in(value);
            if ((f1 != 4u && f1 != 6u) || (f2 != 5u && f2 != 7u)) {
                waiting_.breach("LxBFCR given a reserved factor");
            }
        }
        waiting_.software_write(offset, value, bytes);
        written_[offset / 4u] = true;
    }

    void entry(uint32_t offset, uint32_t value, uint8_t bytes) {
        const uint8_t l = layer_of(offset);
        if (running() && in_active(y()) && active_.has(Regs::LxCr::reg, Regs::LxCr::len, l)) {
            active_.breach("LxCLUTWR written while the layer is shown");
        }
        active_.software_write(offset, value, bytes);
        clut_[l][Regs::LxClutwr::clutadd.in(value)] = value & 0x00FF'FFFFu;
    }

    /// The shadow registers taken.
    void land() {
        land_at_ = SimBus::never;
        active_.set(Regs::Srcr::reg, Regs::Srcr::imr, 0);
        take();
    }
    void take() {
        for (const Register& r : Regs::registers) {
            if (!Regs::shadowed(r.offset)) {
                continue;
            }
            for (uint8_t l = 0; l < Regs::layers; ++l) {
                active_.put(r, waiting_.get(r, l), l);
            }
        }
        written_.fill(false);
        for (uint8_t l = 0; l < Regs::layers; ++l) {
            if (active_.has(Regs::LxCr::reg, Regs::LxCr::len, l) && !inside(l)) {
                active_.breach("layer " + std::to_string(l + 1) + "'s window leaves the active area");
            }
        }
    }
    bool inside(uint8_t l) const {
        const uint32_t h = active_.get(Regs::LxWhpcr::reg, l);
        const uint32_t v = active_.get(Regs::LxWvpcr::reg, l);
        return Regs::LxWhpcr::start.in(h) > ahbp() && Regs::LxWhpcr::stop.in(h) <= aaw() &&
               Regs::LxWvpcr::start.in(v) > avbp() && Regs::LxWvpcr::stop.in(v) <= aah();
    }

    // ---- the generator (16.4.1) ---------------------------------------------------------

    bool running() const { return active_.has(Gcr::reg, Gcr::ltdcen); }
    uint32_t ahbp() const { return active_.get(Regs::Bpcr::reg, Regs::Bpcr::ahbp); }
    uint32_t avbp() const { return active_.get(Regs::Bpcr::reg, Regs::Bpcr::avbp); }
    uint32_t aaw() const { return active_.get(Regs::Awcr::reg, Regs::Awcr::aaw); }
    uint32_t aah() const { return active_.get(Regs::Awcr::reg, Regs::Awcr::aah); }
    uint32_t last_x() const { return active_.get(Regs::Twcr::reg, Regs::Twcr::totalw); }
    uint32_t last_y() const { return active_.get(Regs::Twcr::reg, Regs::Twcr::totalh); }
    bool in_active(uint32_t y) const { return y > avbp() && y <= aah(); }

    /// The line the last line() began, and the pixels since.
    uint32_t y() const { return running() ? y_ : last_y(); }
    uint32_t x() const {
        return running() ? static_cast<uint32_t>(std::min<uint64_t>((SimBus::now() - line_from_) / pace_.pixel, last_x()))
                         : last_x();
    }
    uint32_t phase() const {
        if (!running()) {
            return Regs::Cdsr::reg.reset;
        }
        const uint32_t sync = active_.get(Regs::Sscr::reg);
        return Regs::Cdsr::hsyncs.of(x() <= Regs::Sscr::hsw.in(sync)) | Regs::Cdsr::vsyncs.of(y() <= Regs::Sscr::vsh.in(sync)) |
               Regs::Cdsr::hdes.of(x() > ahbp() && x() <= aaw()) | Regs::Cdsr::vdes.of(in_active(y()));
    }

    void start(bool on) {
        starve_at_ = SimBus::never;
        if (!on) {
            line_at_ = SimBus::never;
            return;
        }
        if (aaw() - ahbp() > 1024u || aah() - avbp() > 768u) {
            active_.breach("an active area above 1024 x 768");
        }
        y_ = last_y();   // the line before the first
        line_at_ = SimBus::now();
        line();
    }

    /// The start of a line.
    void line() {
        line_from_ = line_at_;
        line_at_ += static_cast<uint64_t>(last_x() + 1u) * pace_.pixel;
        y_ = y_ >= last_y() ? 0u : y_ + 1u;
        if (y_ == active_.get(Regs::Lipcr::reg)) {
            raise(Isr::lif, Regs::Ier::lie);
        }
        if (y_ == (aah() >= last_y() ? 0u : aah() + 1u)) {
            blanking();
        }
        if (in_active(y_)) {
            picture();
        }
    }
    /// "At the beginning of the first line after the Active Display Area"
    /// (16.7.6).
    void blanking() {
        const uint32_t width = aaw() - ahbp();
        if (frame_.size() == static_cast<size_t>(width) * (aah() - avbp())) {
            shown_.swap(frame_);
            shown_width_ = width;
            ++frames_;
        }
        frame_.clear();
        if (active_.has(Regs::Srcr::reg, Regs::Srcr::vbr)) {
            active_.set(Regs::Srcr::reg, Regs::Srcr::vbr, 0);
            take();
            raise(Isr::rrif, Regs::Ier::rrie);
        }
    }

    // ---- the picture (16.4.2) ------------------------------------------------------------

    struct Pixel {
        uint32_t a, r, g, b;
    };
    static Pixel split(uint32_t argb) {
        return {argb >> 24, (argb >> 16) & 0xFFu, (argb >> 8) & 0xFFu, argb & 0xFFu};
    }

    void picture() {
        for (uint32_t x = ahbp() + 1u; x <= aaw(); ++x) {
            Pixel under = split(active_.get(Regs::Bccr::reg));
            for (uint8_t l = 0; l < Regs::layers; ++l) {
                under = blend(l, pixel(l, x), under);
            }
            frame_.push_back((under.r << 16) | (under.g << 8) | under.b);
        }
    }

    Pixel pixel(uint8_t l, uint32_t x) {
        const uint32_t cr = active_.get(Regs::LxCr::reg, l);
        const uint32_t h = active_.get(Regs::LxWhpcr::reg, l);
        const uint32_t v = active_.get(Regs::LxWvpcr::reg, l);
        if ((cr & Regs::LxCr::len) == 0u || x < Regs::LxWhpcr::start.in(h) || x > Regs::LxWhpcr::stop.in(h) ||
            y_ < Regs::LxWvpcr::start.in(v) || y_ > Regs::LxWvpcr::stop.in(v)) {
            return split(active_.get(Regs::LxDccr::reg, l));
        }
        const uint32_t format = active_.get(Regs::LxPfcr::reg, l);
        const uint32_t bytes = bytes_of(format);
        const uint32_t row = y_ - Regs::LxWvpcr::start.in(v);
        const uint32_t from = (x - Regs::LxWhpcr::start.in(h)) * bytes;
        const uint32_t length = active_.get(Regs::LxCfblr::reg, l);
        // CFBLL holds the line's bytes and three more (16.7.23).
        if (row >= active_.get(Regs::LxCfblnr::reg, l) || from + bytes + 3u > Regs::LxCfblr::cfbll.in(length)) {
            starve(x, Regs::LxWhpcr::stop.in(h));
            return {0, 0, 0, 0};
        }
        const uint8_t* p = SimMemory::reach(active_.get(Regs::LxCfbar::reg, l) + row * Regs::LxCfblr::cfbp.in(length) + from, bytes);
        if (p == nullptr) {
            raise(Isr::terrif, Regs::Ier::terrie);
            return {0, 0, 0, 0};
        }
        uint32_t raw = 0;
        for (uint32_t i = 0; i < bytes; ++i) {
            raw |= static_cast<uint32_t>(p[i]) << (8u * i);
        }
        const Pixel out = expand(l, format, raw, (cr & Regs::LxCr::cluten) != 0u);
        const uint32_t key = active_.get(Regs::LxCkcr::reg, l);
        if ((cr & Regs::LxCr::colken) != 0u && ((out.r << 16) | (out.g << 8) | out.b) == key) {
            return {0, 0, 0, 0};
        }
        return out;
    }

    static uint32_t bytes_of(uint32_t format) {
        static constexpr uint8_t bytes[]{4, 3, 2, 2, 2, 1, 1, 2};   // table 90
        return bytes[format];
    }
    /// "The selected bit range is concatenated multiple times until it is
    /// longer than 8 bits. Of the resulting vector, the 8 MSB bits are
    /// chosen."
    static uint32_t repeat(uint32_t v, uint32_t bits) {
        uint32_t vector = 0;
        uint32_t have = 0;
        while (have < 8u) {
            vector = (vector << bits) | v;
            have += bits;
        }
        return vector >> (have - 8u);
    }
    Pixel expand(uint8_t l, uint32_t format, uint32_t raw, bool table) const {
        const auto colour = [&](uint32_t alpha, uint32_t level) {
            Pixel p = table ? split(clut_[l][level]) : Pixel{0, level, level, level};
            p.a = alpha;
            return p;
        };
        switch (format) {
            case 0: return split(raw);
            case 1: return split(0xFF00'0000u | raw);
            case 2: return {0xFF, repeat(raw >> 11, 5), repeat((raw >> 5) & 0x3Fu, 6), repeat(raw & 0x1Fu, 5)};
            case 3:
                return {(raw >> 15) * 0xFFu, repeat((raw >> 10) & 0x1Fu, 5), repeat((raw >> 5) & 0x1Fu, 5),
                        repeat(raw & 0x1Fu, 5)};
            case 4:
                return {repeat(raw >> 12, 4), repeat((raw >> 8) & 0xFu, 4), repeat((raw >> 4) & 0xFu, 4),
                        repeat(raw & 0xFu, 4)};
            case 5: return colour(0xFF, raw);
            case 6: return colour(repeat(raw >> 4, 4), repeat(raw & 0xFu, 4));   // L1 at address 0x11
            default: return colour(raw >> 8, raw & 0xFFu);
        }
    }

    /// 16.7.21: BC = BF1 x C + BF2 x Cs.
    Pixel blend(uint8_t l, const Pixel& c, const Pixel& cs) const {
        const uint32_t factors = active_.get(Regs::LxBfcr::reg, l);
        const uint32_t constant = active_.get(Regs::LxCacr::reg, l);
        const uint32_t both = c.a * constant / 255u;
        const uint32_t f1 = Regs::LxBfcr::bf1.in(factors) == 4u ? constant : both;
        const uint32_t f2 = 255u - (Regs::LxBfcr::bf2.in(factors) == 5u ? constant : both);
        const auto channel = [&](uint32_t over, uint32_t under) { return (f1 * over + f2 * under) / 255u; };
        return {255, channel(c.r, cs.r), channel(c.g, cs.g), channel(c.b, cs.b)};
    }

    // ---- the events (16.5) ------------------------------------------------------------------

    bool standing(uint32_t which) const {
        return (active_.get(Isr::reg) & active_.get(Regs::Ier::reg) & which) != 0u;
    }
    void raise(const Field& flag, const Field& enable) {
        if (!pace_.flag_needs_enable || active_.has(Regs::Ier::reg, enable)) {
            active_.set(Isr::reg, flag, 1);
        }
    }
    /// A pixel asked of an empty FIFO, and each one after it to the window's
    /// end.
    void starve(uint32_t x, uint32_t last) {
        const uint64_t at = line_from_ + static_cast<uint64_t>(x) * pace_.pixel;
        if (starve_at_ == SimBus::never) {
            starve_at_ = at;
        }
        starve_to_ = line_from_ + static_cast<uint64_t>(last + 1u) * pace_.pixel;
    }

    SimRegisters active_{Regs::block, "LTDC"};
    SimRegisters waiting_{Regs::block, "LTDC"};            // the layers' shadow registers
    std::array<bool, Regs::block.size / 4u> written_{};    // since the last reload
    std::array<std::array<uint32_t, 256>, Regs::layers> clut_{};
    SimLtdcPace pace_{};
    bool gate_ = false;
    bool clocked_ = false;
    uint32_t y_ = 0;
    uint64_t line_from_ = 0;
    uint64_t line_at_ = SimBus::never;
    uint64_t land_at_ = SimBus::never;
    uint64_t starve_at_ = SimBus::never;
    uint64_t starve_to_ = 0;
    std::vector<uint32_t> frame_{};    // the frame being scanned
    std::vector<uint32_t> shown_{};    // the last whole one
    uint32_t shown_width_ = 0;
    uint32_t frames_ = 0;
};

/// The table: the simulated chip's one controller, on lines 5 and 6.
struct SimLtdc : SimChip {
    static constexpr bool present = true;
    static inline SimLtdcV1 block{};

    static auto& regs() { return block.block; }
    static constexpr uint8_t irq() { return 5; }
    static constexpr uint8_t error_irq() { return 6; }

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
    /// The pixel clock, a chip's own affair.
    static void pixel_clock(bool on) {
        SimBus::idle();
        block.clocked(on);
    }

    /// The machine at time zero, its memory empty and the pixel clock off.
    static void power(const SimPace& pace = {}, const SimLtdcPace& panel = {}) {
        SimChip::reset(pace);
        SimMemory::reset();
        block.power(panel);
        SimBus::attach(block, &block.block, sizeof block.block);
        SimBus::wire(irq(), [](const void* m) { return static_cast<const SimLtdcV1*>(m)->raised(); }, &block);
        SimBus::wire(error_irq(), [](const void* m) { return static_cast<const SimLtdcV1*>(m)->error_raised(); }, &block);
    }
};

static_assert(SimDevice<SimLtdcV1>);
static_assert(LtdcV1Chip<SimLtdc>);

} // namespace brio
