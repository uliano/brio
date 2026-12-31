/*
 * ltdc_v1_suite.hpp
 *
 * The suite of ST's LCD-TFT display controller (LTDC), version 1: the
 * letters that judge brio/st/ltdc_v1.hpp against the manual's description
 * of the block, RM0090 Rev 22 chapter 16. One suite, run on the host against
 * the model (test/test_st_ltdc_v1) and on a board.
 *
 * WHAT IS JUDGED is what the block tells about itself: its registers, its
 * flags, the position of its timing generator, and the length of a frame
 * counted in the pixel clock's periods. The picture leaves on pads and no
 * register shows it: the letter that judges pixels runs where the desk sees
 * them, which is the model. What a verb costs the core is printed and judges
 * nothing.
 *
 * NO PANEL AND NO WIRE. The generator scans a panel of 64 x 48 that is not
 * there, 100 x 64 pixel clocks with its porches, and the layers are fetched
 * from static buffers, 24 KB. No pad is touched.
 *
 * THE DESK (a type, everything static) states:
 *
 *   Chip           the table; LtdcV1<Chip> is the driver under test
 *   Clock          with `hz`, the rate of cycles()
 *   cycles()       a free counter, 32 bits
 *   idle()         one turn of a wait with no register in it: nothing on a
 *                  board, time on the model
 *   pixel_hz       the pixel clock's rate, from the same oscillator as
 *                  Clock's
 *   pixel_clock()  brings it up: whether it runs. Called often
 *   address(p)     the bus address of a byte of the suite's buffers
 *   unreachable    an address the controller's master port has no memory at,
 *                  or 0: a part of a letter skips itself
 *   sees           whether shown(x, y) gives the panel's pixel, 0xRRGGBB
 *   loads          whether load() keeps another master busy on the memory
 *                  the layers are in; it is called in a loop
 *   memory_read()  on a PC alone: the time the core takes to read a word
 *   Console, bench what a TestBench is (util/testbench.hpp)
 *
 * and the program binds Suite::isr() and Suite::error_isr() to the block's
 * two vectors.
 *
 * Every letter starts from the block's own reset line and leaves it there.
 */

#pragma once

#include <stdint.h>

#include "st/ltdc_v1.hpp"
#include "suite_tools.hpp"

namespace brio {

template <typename Desk>
class LtdcV1Suite : SuiteTools<Desk> {
    using Tools = SuiteTools<Desk>;
    using Tools::say, Tools::us, Tools::wait, Tools::pause, Tools::settle, Tools::word, Tools::peek;

    using D = LtdcV1<typename Desk::Chip>;
    template <uint8_t n>
    using Layer = LtdcV1Layer<typename Desk::Chip, n>;
    using Regs = LtdcV1Regs;
    using Event = LtdcEvent;
    using Format = LtdcPixelFormat;

public:
    /// The global vector's body: the line event and the reload.
    static void isr() {
        const uint32_t seen = D::isr(ltdc_global_events);
        if (seen == 0u) {
            return;
        }
        when_ = Desk::cycles();
        line_ = D::position().y;
        seen_ = seen_ | seen;
        entries_ = entries_ + 1u;
    }
    /// The error vector's. An underrun may come back at the next pixel, so
    /// the event that brought it here is disarmed.
    static void error_isr() {
        const uint32_t seen = D::isr(ltdc_error_events);
        if (seen == 0u) {
            return;
        }
        for (const Event e : {Event::fifo_underrun, Event::transfer_error}) {
            if ((seen & ltdc_event_mask(e)) != 0u) {
                D::interrupt(e, false);
            }
        }
        error_seen_ = error_seen_ | seen;
        error_entries_ = error_entries_ + 1u;
    }

    /// The buffers, for a desk that has to give each a place.
    template <typename F>
    static void each_buffer(F give) {
        give(a_, sizeof a_);
        give(b_, sizeof b_);
    }

    static void letters() {
        auto& b = Desk::bench;
        b.letter('a', "the clock gate, the reset line, every reset value", &reset_values);
        b.letter('b', "what is refused before a register is written", &refusals);
        b.letter('c', "a panel's numbers in the timing registers, and back", &timings);
        b.letter('d', "the frame's length, and the generator's walk through it", &frame);
        b.letter('e', "the line event", &line_event);
        b.letter('f', "the shadow registers and the two reloads", &shadows);
        b.letter('g', "a layer's registers", &layer_registers);
        b.letter('h', "a layer fetched whole, and one that asks for too little", &fetches);
        b.letter('i', "four events, two vectors", &vectors);
        b.letter('j', "the background, the dithering, the enable", &global);
        if constexpr (Desk::sees) {
            b.letter('k', "the picture: windows, formats, tables, keys, blending", &picture);
        }
        if constexpr (Desk::loads) {
            b.letter('l', "two layers fetched beside another master", &under_load);
        }
        b.letter('m', "what a verb costs (printed)", &costs);
    }

private:
    static constexpr uint16_t width = 64;
    static constexpr uint16_t height = 48;
    static constexpr LtdcTiming panel{.hsync = 8, .hbp = 12, .width = width, .hfp = 16,
                                      .vsync = 2, .vbp = 4, .height = height, .vfp = 10};
    static constexpr uint32_t frame_pixels = 100u * 64u;
    static constexpr uint16_t blanking_line = 2 + 4 + height;   // the first after the active area

    static constexpr uint32_t cycles_of(uint32_t pixels) {
        return static_cast<uint32_t>(static_cast<uint64_t>(pixels) * Desk::Clock::hz / Desk::pixel_hz);
    }

    // ---- helpers ---------------------------------------------------------------------

    static void forget() {
        seen_ = 0;
        entries_ = 0;
        error_seen_ = 0;
        error_entries_ = 0;
    }
    static void fresh() {
        D::disable_interrupt();
        D::disable_error_interrupt();
        const bool clocked = Desk::pixel_clock();
        D::reset();
        // An interrupt the core latched while its vector was closed is taken
        // here, where the block has no flag, and not in the letter.
        D::enable_interrupt();
        D::enable_error_interrupt();
        settle();
        D::disable_interrupt();
        D::disable_error_interrupt();
        forget();
        if (!clocked) {
            say("the pixel clock does not run");
        }
    }
    static uint32_t held(const Register& r, uint8_t layer = 0) {
        // The map's own words, by offset.
        typename D::Word* first = &D::regs().reserved0[0];
        return first[(r.offset + layer * r.repeat.stride) / 4u];
    }
    static bool all_at_reset() {
        bool ok = true;
        for (const Register& r : Regs::registers) {
            if (r.bits(Access::w) != 0u) {
                continue;   // ICR and LxCLUTWR read nothing
            }
            for (uint8_t l = 0; l < r.repeat.count; ++l) {
                const uint32_t found = held(r, l) & r.defined();
                if (found != r.reset) {
                    say(r.name, " (", l + 1, ") holds ", hex(found));
                    ok = false;
                }
            }
        }
        return ok;
    }

    static LtdcLayerConfig layer_of(const volatile uint32_t* pixels, Format format = Format::argb8888) {
        LtdcLayerConfig c{};
        c.window = {0, 0, width, height};
        c.format = format;
        c.framebuffer = Desk::address(pixels);
        return c;
    }
    /// The panel's timings, the layers given, and the generator started.
    static bool show(const LtdcLayerConfig* one, const LtdcLayerConfig* two = nullptr) {
        const bool ok = D::timing(panel) && (one == nullptr || Layer<1>::configure(*one, panel)) &&
                        (two == nullptr || Layer<2>::configure(*two, panel));
        if (one != nullptr) {
            Layer<1>::enable();
        }
        if (two != nullptr) {
            Layer<2>::enable();
        }
        D::reload(LtdcReload::immediate);
        D::enable();
        return ok;
    }
    /// The start of the next vertical blanking, `n` times.
    static bool frames(uint32_t n) {
        (void)D::line_interrupt(blanking_line);
        D::interrupt(Event::line, true);
        for (uint32_t i = 0; i < n; ++i) {
            D::clear(Event::line);
            if (!wait([] { return D::flag(Event::line); }, cycles_of(2u * frame_pixels))) {
                return false;
            }
        }
        return true;
    }
    static bool stands(Event e) { return (D::flags() & ltdc_event_mask(e)) != 0u; }
    static void paint(volatile uint32_t* m, uint32_t salt) {
        for (uint32_t i = 0; i < words; ++i) {
            m[i] = word(i + salt);
        }
    }

    // =============================================================================
    // a, b, c: registers
    // =============================================================================

    static void reset_values() {
        auto& b = Desk::bench;
        D::disable_interrupt();
        D::disable_error_interrupt();
        D::clock(false);
        b.verdict("the gate closed reads closed", !D::clock());
        D::clock(true);
        b.verdict("the gate open reads open", D::clock());
        b.verdict("the pixel clock runs", Desk::pixel_clock());
        D::reset();
        b.verdict("after the reset line every register holds its reset value", all_at_reset());

        const LtdcLayerConfig c = layer_of(a_);
        const bool ran = show(&c, &c);
        D::background(1, 2, 3);
        D::interrupt(Event::transfer_error, true);
        b.verdict("two layers over a running generator", ran && D::enabled() && Layer<1>::enabled() && Layer<2>::enabled());
        D::clock(false);
        D::reset();
        b.verdict("the reset line leaves the gate open", D::clock());
        b.verdict("and every register at its reset value once more", all_at_reset());
        Layer<1>::colour_keying(true);
        Layer<2>::clut(true);
        D::reload(LtdcReload::immediate);
        b.verdict("a layer's switch then starts from the reset value too",
                  held(Regs::LxCr::reg, 0) == Regs::LxCr::colken.mask && held(Regs::LxCr::reg, 1) == Regs::LxCr::cluten.mask);

        const auto opens = [](auto verb) {
            D::clock(false);
            verb();
            return D::clock();
        };
        b.verdict("a verb that configures opens the gate itself",
                  opens([] { (void)D::timing(panel); }) && opens([] { D::enable(); }) && opens([] { D::disable(); }) &&
                      opens([] { D::background(1, 2, 3); }) && opens([] { D::dither(true); }) &&
                      opens([] { D::interrupt(Event::line, false); }) && opens([] { (void)D::line_interrupt(1); }) &&
                      opens([] { D::reload(LtdcReload::immediate); }));
        b.verdict("a layer's four switches too",
                  opens([] { Layer<1>::enable(); }) && opens([] { Layer<1>::disable(); }) &&
                      opens([] { Layer<2>::clut(false); }) && opens([] { Layer<2>::colour_keying(false); }));
        D::reset();
    }

    static void refusals() {
        auto& b = Desk::bench;
        fresh();
        const auto refused = [](auto change) {
            LtdcTiming t = panel;
            change(t);
            return !D::timing(t);
        };
        b.verdict("a timing with no synchronization, no width, no height",
                  refused([](LtdcTiming& t) { t.hsync = 0; }) && refused([](LtdcTiming& t) { t.vsync = 0; }) &&
                      refused([](LtdcTiming& t) { t.width = 0; }) && refused([](LtdcTiming& t) { t.height = 0; }));
        b.verdict("an active area of 1025 pixels, of 769 lines",
                  refused([](LtdcTiming& t) { t.width = 1025; }) && refused([](LtdcTiming& t) { t.height = 769; }));
        b.verdict("a line of 4097 pixel clocks, a frame of 2049 lines",
                  refused([](LtdcTiming& t) { t.hfp = 4097 - 8 - 12 - width; }) &&
                      refused([](LtdcTiming& t) { t.vfp = 2049 - 2 - 4 - height; }));

        const auto unfit = [](auto change) {
            LtdcLayerConfig c = layer_of(a_);
            change(c);
            return !Layer<1>::configure(c, panel) && !Layer<2>::configure(c, panel);
        };
        b.verdict("a window a pixel or a line outside the active area, or empty",
                  unfit([](LtdcLayerConfig& c) { c.window.x = 1; }) && unfit([](LtdcLayerConfig& c) { c.window.y = 1; }) &&
                      unfit([](LtdcLayerConfig& c) { c.window.width = 0; }) &&
                      unfit([](LtdcLayerConfig& c) { c.window.height = 0; }));
        b.verdict("a pitch shorter than the line, or of 14 bits",
                  unfit([](LtdcLayerConfig& c) { c.pitch = width * 4u - 1u; }) &&
                      unfit([](LtdcLayerConfig& c) { c.pitch = 0x2000; }));
        b.verdict("a colour table for a format with no index", unfit([](LtdcLayerConfig& c) { c.clut = true; }));
        b.verdict("a line of 13 bits less two bytes, a pitch of 14, a buffer of 2048 lines",
                  !Layer<1>::buffer_line(0x1FFD, 0x1FFD) && !Layer<1>::buffer_line(16, 0x2000) &&
                      !Layer<1>::buffer_line(16, 15) && !Layer<1>::buffer_lines(0x800));
        b.verdict("an event on line 2048", !D::line_interrupt(0x800));
        D::reload(LtdcReload::immediate);   // what a shadow register might have kept
        b.verdict("none of them wrote a register", all_at_reset());
    }

    static bool same(const LtdcTiming& a, const LtdcTiming& b) {
        return a.hsync == b.hsync && a.hbp == b.hbp && a.width == b.width && a.hfp == b.hfp && a.vsync == b.vsync &&
               a.vbp == b.vbp && a.height == b.height && a.vfp == b.vfp && a.hsync_polarity == b.hsync_polarity &&
               a.vsync_polarity == b.vsync_polarity && a.de_polarity == b.de_polarity && a.clock_edge == b.clock_edge;
    }

    static void timings() {
        auto& b = Desk::bench;
        fresh();
        // The example of 16.4.1, whose words the manual prints.
        const LtdcTiming vga{.hsync = 8, .hbp = 7, .width = 640, .hfp = 6, .vsync = 4, .vbp = 2, .height = 480, .vfp = 2};
        b.verdict("the manual's 640 x 480 is taken", D::timing(vga));
        b.equals("SSCR", held(Regs::Sscr::reg), 0x0007'0003u);
        b.equals("BPCR", held(Regs::Bpcr::reg), 0x000E'0005u);
        b.equals("AWCR", held(Regs::Awcr::reg), 0x028E'01E5u);
        b.equals("TWCR", held(Regs::Twcr::reg), 0x0294'01E7u);
        b.verdict("the back porches a layer is counted from",
                  D::horizontal_back_porch() == 0x0Eu && D::vertical_back_porch() == 0x05u);
        b.verdict("and the panel's own numbers come back", same(D::timing(), vga));

        const LtdcTiming widest{.hsync = 1024, .hbp = 1023, .width = 1024, .hfp = 1025,
                                .vsync = 512, .vbp = 767, .height = 768, .vfp = 1};
        b.verdict("a line of 4096 and a frame of 2048 fill the fields",
                  D::timing(widest) && held(Regs::Twcr::reg) == 0x0FFF'07FFu && same(D::timing(), widest));

        D::dither(true);
        const auto alone = [](auto set) {
            LtdcTiming t = panel;
            set(t);
            const bool ok = D::timing(t) && same(D::timing(), t);
            return ok ? held(Regs::Gcr::reg) : 0u;
        };
        constexpr uint32_t rest = 0x0001'2220;   // the dithering just set, and the three widths
        b.verdict("each polarity is its own bit of GCR, and the rest of it stays",
                  alone([](LtdcTiming& t) { t.hsync_polarity = LtdcPolarity::active_high; }) == (rest | 1UL << 31) &&
                      alone([](LtdcTiming& t) { t.vsync_polarity = LtdcPolarity::active_high; }) == (rest | 1UL << 30) &&
                      alone([](LtdcTiming& t) { t.de_polarity = LtdcPolarity::active_high; }) == (rest | 1UL << 29) &&
                      alone([](LtdcTiming& t) { t.clock_edge = LtdcClockEdge::inverted; }) == (rest | 1UL << 28) &&
                      alone([](LtdcTiming&) {}) == rest);
    }

    // =============================================================================
    // d, e: the generator
    // =============================================================================

    /// An event's handler may find another at work, or its entry held by a
    /// register access of the pixel clock's domain, five of its periods long
    /// (16.3.2): 20 us is above both.
    static constexpr uint32_t late = us(20);

    /// `n` periods of the event armed, by the handler's own clock: 0 if one
    /// did not come.
    static uint32_t periods(uint32_t n) {
        uint32_t first = 0;
        // What an earlier line left standing is not a period's end.
        D::clear(Event::line);
        for (uint32_t i = 0; i <= n; ++i) {
            entries_ = 0;
            if (!wait([] { return entries_ != 0u; }, cycles_of(2u * frame_pixels))) {
                return 0;
            }
            if (i == 0u) {
                first = when_;
            }
        }
        return when_ - first;
    }

    static void frame() {
        auto& b = Desk::bench;
        fresh();
        b.verdict("held: the last pixel of the frame, every signal active",
                  D::timing(panel) && D::position().x == 99u && D::position().y == 63u && held(Regs::Cdsr::reg) == 0x0Fu);
        D::enable();
        b.equals("the line the generator starts on", D::position().y, 0);
        (void)D::line_interrupt(blanking_line);
        D::interrupt(Event::line, true);
        D::enable_interrupt();
        const uint32_t measured = periods(16);
        const uint32_t due = cycles_of(16u * frame_pixels);
        b.within("16 frames of 100 x 64 pixel clocks", measured, due - late, due + late, "cycles");
        D::disable_interrupt();

        uint64_t lines = 0;
        bool inside = true;
        bool left = false;
        bool right = false;
        const uint32_t t0 = Desk::cycles();
        while (Desk::cycles() - t0 < cycles_of(5u * frame_pixels / 2u)) {
            const LtdcPosition p = D::position();
            inside = inside && p.x < 100u && p.y < 64u;
            lines |= uint64_t{1} << (p.y % 64u);
            left = left || p.x < 25u;
            right = right || p.x >= 75u;
        }
        b.verdict("the position walks every line and both ends of them, and never leaves the frame",
                  inside && left && right && lines == ~uint64_t{0});

        // The phases, on a slower scan: a hundred pixels each. A look at the
        // four signals counts when the position before it and the one after
        // are in one phase of one line.
        D::disable();
        const LtdcTiming slow{.hsync = 100, .hbp = 100, .width = 100, .hfp = 100, .vsync = 3, .vbp = 3, .height = 6, .vfp = 4};
        (void)D::timing(slow);
        D::enable();
        uint32_t judged = 0;
        uint32_t wrong = 0;
        uint32_t phases = 0;
        const uint32_t t1 = Desk::cycles();
        while (Desk::cycles() - t1 < cycles_of(3u * 400u * 16u)) {
            const LtdcPosition before = D::position();
            const LtdcDisplayStatus s = D::display_status();
            const LtdcPosition after = D::position();
            const uint32_t phase = before.x / 100u;
            if (before.y != after.y || after.x < before.x || after.x / 100u != phase) {
                continue;
            }
            const bool active_line = before.y >= 6u && before.y < 12u;
            // In a line of the blanking the manual leaves the horizontal
            // data enable open.
            const bool ok = s.hsync == (phase == 0u) && s.vsync == (before.y < 3u) && s.vertical_data_enable == active_line &&
                            (!active_line || s.horizontal_data_enable == (phase == 2u));
            ++judged;
            wrong += ok ? 0u : 1u;
            phases |= 1UL << (phase + (active_line ? 4u : before.y < 3u ? 8u : 0u));
        }
        b.verdict("the four signals say the phase the position is in", judged != 0u && wrong == 0u);
        b.equals("twelve kinds of phase met", phases, 0x0FFFu);
        D::disable();
        settle();
        b.verdict("disabled: held at the last pixel again",
                  !D::enabled() && D::position().x == 399u && D::position().y == 15u);
        D::reset();
    }

    static void line_event() {
        auto& b = Desk::bench;
        for (const uint16_t line : {uint16_t{0}, uint16_t{5}, uint16_t{63}}) {
            fresh();
            (void)D::timing(panel);
            b.verdict("a line is taken and read back", D::line_interrupt(line) && D::line_interrupt() == line);
            D::interrupt(Event::line, true);
            D::enable_interrupt();
            D::enable();
            const uint32_t three = periods(3);
            b.equals("the line the handler finds the generator on", line_, line);
            b.within("three events, a frame apart", three, cycles_of(3u * frame_pixels) - late,
                     cycles_of(3u * frame_pixels) + late, "cycles");
        }
        (void)D::line_interrupt(64);
        entries_ = 0;
        pause(cycles_of(3u * frame_pixels));
        // One event of line 63 may have been on its way.
        b.at_most("events of a line past the last, in three frames", entries_, 1);
        D::disable_interrupt();
        D::reset();
    }

    // =============================================================================
    // f, g: the layers' registers
    // =============================================================================

    struct Shadowed {
        const Register* reg;
        uint32_t value;
    };
    /// A legal value for each, none of them the reset's; LEN stays clear.
    static constexpr Shadowed shadowed[]{
        {&Regs::LxCr::reg, 0x12},          {&Regs::LxWhpcr::reg, 0x0032'0021}, {&Regs::LxWvpcr::reg, 0x0012'000B},
        {&Regs::LxCkcr::reg, 0x0012'3456}, {&Regs::LxPfcr::reg, 5},            {&Regs::LxCacr::reg, 0x5A},
        {&Regs::LxDccr::reg, 0x89AB'CDEF}, {&Regs::LxBfcr::reg, 0x0405},       {&Regs::LxCfbar::reg, 0x2000'1230},
        {&Regs::LxCfblr::reg, 0x0123'0043}, {&Regs::LxCfblnr::reg, 0x0321}};

    static void write_shadows(uint8_t layer) {
        typename D::Word* first = &D::regs().reserved0[0];
        for (const Shadowed& s : shadowed) {
            first[(s.reg->offset + layer * Regs::layer_stride) / 4u] = s.value;
        }
    }
    static bool in_force(uint8_t layer, bool written) {
        bool ok = true;
        for (const Shadowed& s : shadowed) {
            const uint32_t found = held(*s.reg, layer);
            if (found != (written ? s.value : s.reg->reset)) {
                say(s.reg->name, " (", layer + 1, ") reads ", hex(found));
                ok = false;
            }
        }
        return ok;
    }

    static void shadows() {
        auto& b = Desk::bench;
        for (const uint8_t layer : {uint8_t{0}, uint8_t{1}}) {
            fresh();
            const uint8_t other = 1u - layer;
            write_shadows(layer);
            b.verdict("eleven registers written read as they were", in_force(layer, false));
            D::reload(LtdcReload::immediate);
            b.verdict("after an immediate reload, as written, and the other layer as it was",
                      in_force(layer, true) && in_force(other, false));
            b.verdict("no reload is pending", !D::reload_pending() && D::wait_reload());
        }

        // The reload of the vertical blanking, asked for as a frame begins.
        fresh();
        (void)D::timing(panel);
        D::interrupt(Event::register_reload, true);
        D::enable();
        write_shadows(0);
        write_shadows(1);
        D::reload(LtdcReload::vertical_blanking);
        const bool early = D::position().y < 6u + height;
        const bool pending = D::reload_pending();
        const bool old = held(Regs::LxCacr::reg, 0) == 0xFFu;
        const bool quiet = !stands(Event::register_reload);
        b.verdict("asked for before the blanking: pending, nothing taken, no event", early && pending && old && quiet);
        const bool done = D::wait_reload();
        const uint16_t line = D::position().y;
        b.verdict("the wait ends, both layers in force", done && in_force(0, true) && in_force(1, true));
        b.within("the line it ends on", line, blanking_line, 63);
        b.verdict("with the reload's event", wait([] { return stands(Event::register_reload); }, us(10)));
        D::clear(Event::register_reload);

        // By interrupt, to see the line it is taken on.
        D::enable_interrupt();
        entries_ = 0;
        D::reload(LtdcReload::vertical_blanking);
        const bool came = wait([] { return entries_ != 0u; }, cycles_of(2u * frame_pixels));
        b.verdict("a reload with nothing written tells its event too", came && (seen_ & ltdc_event_mask(Event::register_reload)) != 0u);
        b.equals("on the first line after the active area", line_, blanking_line);
        entries_ = 0;
        D::reload(LtdcReload::immediate);
        pause(cycles_of(2u * frame_pixels));
        b.equals("events of an immediate reload", entries_, 0);
        D::disable_interrupt();

        // With the generator stopped there is no blanking to wait for.
        D::disable();
        D::reload(LtdcReload::vertical_blanking);
        b.verdict("no generator: a wait gives up, the reload pending", !D::wait_reload(200) && D::reload_pending());
        D::reset();
    }

    static void layer_registers() {
        fresh();
        one_layer<1>();
        one_layer<2>();
        D::reset();
    }
    template <uint8_t n>
    static void one_layer() {
        auto& b = Desk::bench;
        using L = Layer<n>;
        const char* which = n == 1u ? "layer 1" : "layer 2";
        const auto reads = [](const Register& r, uint32_t value) {
            const uint32_t found = held(r, n - 1u);
            if (found != value) {
                say(r.name, " is ", hex(found), ", not ", hex(value));
            }
            return found == value;
        };
        const auto same_window = [](const LtdcWindow& x, const LtdcWindow& y) {
            return x.x == y.x && x.y == y.y && x.width == y.width && x.height == y.height;
        };
        // The active area of 16.4.1's example: the first visible pixel is
        // AHBP + 1 = 0xF and the last AAW = 0x28E, the lines 6 and 0x1E5
        // (16.7.15, 16.7.16).
        const LtdcTiming vga{.hsync = 8, .hbp = 7, .width = 640, .hfp = 6, .vsync = 4, .vbp = 2, .height = 480, .vfp = 2};
        (void)D::timing(vga);
        L::window({0, 0, 640, 480});
        D::reload(LtdcReload::immediate);
        b.verdict("a window of the whole active area, ", which,
                  reads(Regs::LxWhpcr::reg, 0x028E'000F) && reads(Regs::LxWvpcr::reg, 0x01E5'0006) &&
                      same_window(L::window(), {0, 0, 640, 480}));
        L::window({5, 8, 1, 2});
        D::reload(LtdcReload::immediate);
        b.verdict("one of a pixel by two lines at 5, 8, ", which,
                  reads(Regs::LxWhpcr::reg, 0x0014'0014) && reads(Regs::LxWvpcr::reg, 0x000F'000E) &&
                      same_window(L::window(), {5, 8, 1, 2}));

        // The two examples of 16.7.23, by configure().
        LtdcLayerConfig c{};
        c.window = {0, 0, 256, 100};
        c.format = Format::rgb565;
        c.framebuffer = 0x2000'1000;
        b.verdict("RGB565, 256 pixels a line, ", which,
                  L::configure(c, vga) && (D::reload(LtdcReload::immediate), reads(Regs::LxCfblr::reg, 0x0200'0203)) &&
                      reads(Regs::LxCfblnr::reg, 100) && L::buffer_lines() == 100u && L::pixel_format() == Format::rgb565 &&
                      reads(Regs::LxPfcr::reg, 2));
        c.window = {10, 20, 320, 101};
        c.format = Format::rgb888;
        b.verdict("RGB888, 320 pixels a line, ", which,
                  L::configure(c, vga) && (D::reload(LtdcReload::immediate), reads(Regs::LxCfblr::reg, 0x03C0'03C3)) &&
                      reads(Regs::LxCfbar::reg, 0x2000'1000) && L::framebuffer() == 0x2000'1000u);

        c.window = {1, 2, 30, 40};
        c.format = Format::al88;
        c.framebuffer = 0x2000'2468;
        c.pitch = 100;
        c.constant_alpha = 0x3C;
        c.blend_source = LtdcBlend1::constant_alpha;
        c.blend_below = LtdcBlend2::one_minus_constant_alpha;
        c.default_colour = 0x1122'3344;
        c.colour_key = true;
        c.colour_key_rgb = 0xFFAA'BBCC;
        c.clut = true;
        b.verdict("every field of a configuration at once, ", which,
                  L::configure(c, vga) &&
                      (D::reload(LtdcReload::immediate), reads(Regs::LxCr::reg, 0x12)) && reads(Regs::LxCfblr::reg, 0x0064'003F) &&
                      reads(Regs::LxCfblnr::reg, 40) && reads(Regs::LxPfcr::reg, 7) && reads(Regs::LxCfbar::reg, 0x2000'2468) &&
                      reads(Regs::LxCacr::reg, 0x3C) && reads(Regs::LxBfcr::reg, 0x0405) &&
                      reads(Regs::LxDccr::reg, 0x1122'3344) && reads(Regs::LxCkcr::reg, 0x00AA'BBCC) &&
                      reads(Regs::LxWhpcr::reg, 0x002D'0010) && reads(Regs::LxWvpcr::reg, 0x002F'0008));
        b.verdict("and each verb reads its own, ", which,
                  L::constant_alpha() == 0x3Cu && L::default_colour() == 0x1122'3344u && L::colour_key() == 0xAA'BBCCu &&
                      L::clut() && !L::enabled());

        // LxCR bit by bit, a reload after each.
        const auto after = [&](auto change, uint32_t want) {
            change();
            D::reload(LtdcReload::immediate);
            return reads(Regs::LxCr::reg, want);
        };
        b.verdict("LxCR: each verb moves its own bit, ", which,
                  after([] { L::enable(); }, 0x13) && L::enabled() && after([] { L::clut(false); }, 0x03) && !L::clut() &&
                      after([] { L::colour_keying(false); }, 0x01) && after([] { L::clut(true); }, 0x11) &&
                      after([] { L::colour_keying(true); }, 0x13) && after([] { L::disable(); }, 0x12) && !L::enabled());

        // The layer in force with its table and its key; then two
        // descriptions, one reload for each with its enable.
        (void)after([] { L::enable(); }, 0x13);
        LtdcLayerConfig plain = c;
        plain.clut = false;
        plain.colour_key = false;
        b.verdict("a table and a key taken away by one configuration, one enable, one reload, ", which,
                  after([&] { (void)L::configure(plain, vga); L::enable(); }, 0x01));
        b.verdict("both given in the same way, ", which, after([&] { (void)L::configure(c, vga); L::enable(); }, 0x13));
        b.verdict("four switches in every order between two reloads, ", which, every_order<n>());

        L::blending(LtdcBlend1::pixel_alpha_x_constant, LtdcBlend2::one_minus_constant_alpha);
        L::constant_alpha(0xA5);
        L::default_colour(0x8877'6655);
        L::colour_key(0xFF01'0203);
        D::reload(LtdcReload::immediate);
        b.verdict("the blending, the alpha and the two colours alone, ", which,
                  reads(Regs::LxBfcr::reg, 0x0605) && reads(Regs::LxCacr::reg, 0xA5) &&
                      reads(Regs::LxDccr::reg, 0x8877'6655) && reads(Regs::LxCkcr::reg, 0x0001'0203));
    }

    /// enable(), disable(), clut() and colour_keying(), each once, in the 24
    /// orders, from each of LxCR's eight values: one reload, and the
    /// register holds what the last call on each bit asked for.
    template <uint8_t n>
    static bool every_order() {
        using L = Layer<n>;
        const auto call = [](uint32_t verb, bool table, bool key) {
            switch (verb) {
                case 0: L::enable(); break;
                case 1: L::disable(); break;
                case 2: L::clut(table); break;
                default: L::colour_keying(key); break;
            }
        };
        bool ok = true;
        for (uint32_t code = 0; code < 256u; ++code) {   // four verbs' places, two bits each
            const uint32_t order[4]{code & 3u, (code >> 2) & 3u, (code >> 4) & 3u, code >> 6};
            uint32_t met = 0;
            for (const uint32_t verb : order) {
                met |= 1UL << verb;
            }
            if (met != 0xFu) {
                continue;
            }
            for (uint32_t from = 0; from < 8u; ++from) {
                (from & 1u) != 0u ? L::enable() : L::disable();
                L::colour_keying((from & 2u) != 0u);
                L::clut((from & 4u) != 0u);
                D::reload(LtdcReload::immediate);
                const bool key = (from & 2u) == 0u;     // each switch thrown over
                const bool table = (from & 4u) == 0u;
                bool on = false;
                for (const uint32_t verb : order) {
                    call(verb, table, key);
                    on = verb == 0u ? true : verb == 1u ? false : on;
                }
                D::reload(LtdcReload::immediate);
                const uint32_t want = (on ? 0x01u : 0u) | (key ? 0x02u : 0u) | (table ? 0x10u : 0u);
                ok = ok && held(Regs::LxCr::reg, n - 1u) == want;
            }
        }
        return ok;
    }

    // =============================================================================
    // h, i: the fetch and the events
    // =============================================================================

    static void watch_errors() {
        D::interrupt(Event::fifo_underrun, true);
        D::interrupt(Event::transfer_error, true);
        D::clear(ltdc_error_events);
    }

    static void fetches() {
        auto& b = Desk::bench;
        const LtdcLayerConfig one = layer_of(a_);
        const LtdcLayerConfig two = layer_of(b_);
        fresh();
        const bool shown = show(&one, &two);
        const bool ran = frames(1);
        watch_errors();
        b.verdict("two layers of 32 bits a pixel, four frames: no underrun, no error",
                  shown && ran && frames(4) && (D::flags() & ltdc_error_events) == 0u);

        (void)Layer<1>::buffer_line(width * 4u + 64u, width * 4u + 64u);
        (void)Layer<1>::buffer_lines(height + 2u);
        D::reload(LtdcReload::immediate);
        (void)frames(1);
        D::clear(ltdc_error_events);
        b.verdict("more bytes and more lines than the window asks: discarded", frames(2) && !stands(Event::fifo_underrun));

        // Each format fetched whole, and with half its lines, which shows that
        // the fetch the first verdict judges is there.
        const auto fetched = [&](const LtdcLayerConfig& c) {
            const bool up = show(&c) && frames(1);
            watch_errors();
            const bool served = frames(2) && (D::flags() & ltdc_error_events) == 0u;
            (void)Layer<1>::buffer_lines(height / 2u);
            D::reload(LtdcReload::immediate);
            return up && served && frames(2) && stands(Event::fifo_underrun) && !stands(Event::transfer_error);
        };
        for (const Input& in : inputs) {
            fresh();
            LtdcLayerConfig c = layer_of(a_, in.format);
            c.clut = ltdc_format_indexed(in.format);
            if (c.clut) {
                table_of<1>(0);
            }
            b.verdict(in.name, ", two frames served, and starved with half the lines", fetched(c));
        }
        fresh();
        LtdcLayerConfig wide = layer_of(a_, Format::rgb565);
        wide.pitch = width * 4u;
        b.verdict("the same with lines twice as far apart as they are long", fetched(wide));

        const auto starved = [&](uint16_t bytes, uint16_t lines) {
            fresh();
            (void)show(&one);
            (void)Layer<1>::buffer_line(bytes, width * 4u);
            (void)Layer<1>::buffer_lines(lines);
            D::reload(LtdcReload::immediate);
            watch_errors();
            return frames(2) && stands(Event::fifo_underrun);
        };
        b.verdict("half the lines: an underrun", starved(width * 4u, height / 2u));
        b.verdict("half the bytes of a line: an underrun", starved(width * 2u, height));
        D::interrupt(Event::fifo_underrun, false);
        D::clear(ltdc_error_events);
        (void)frames(2);
        say("the same with FUIE clear: FUIF ", stands(Event::fifo_underrun) ? "rises" : "stays low");

        if constexpr (Desk::unreachable == 0u) {
            b.skip("a transfer error: this desk knows no address that nothing answers");
        } else {
            fresh();
            LtdcLayerConfig lost = one;
            lost.framebuffer = Desk::unreachable;
            (void)show(&lost);
            watch_errors();
            b.verdict("pixels where no memory is: a transfer error", frames(2) && stands(Event::transfer_error));
        }
        D::reset();
    }

    static void vectors() {
        auto& b = Desk::bench;
        const LtdcLayerConfig one = layer_of(a_);
        // A generator running, layer 1 with half its lines: the line event
        // and the underrun both come every frame.
        const auto start = [&] {
            fresh();
            (void)show(&one);
            (void)Layer<1>::buffer_lines(height / 2u);
            D::reload(LtdcReload::immediate);
            (void)D::line_interrupt(3);
            forget();
        };
        const auto two_frames = [] { pause(cycles_of(2u * frame_pixels)); };

        start();
        D::enable_interrupt();
        D::enable_error_interrupt();
        two_frames();
        b.verdict("no enable, no interrupt", entries_ == 0u && error_entries_ == 0u);
        D::interrupt(Event::line, true);
        two_frames();
        b.verdict("the line event: the global vector alone",
                  D::interrupt(Event::line) && !D::interrupt(Event::fifo_underrun) && entries_ != 0u && error_entries_ == 0u &&
                      seen_ == ltdc_event_mask(Event::line));
        D::interrupt(Event::line, false);
        settle();
        entries_ = 0;
        two_frames();
        b.verdict("its enable cleared, no more", !D::interrupt(Event::line) && entries_ == 0u);
        D::interrupt(Event::fifo_underrun, true);
        two_frames();
        b.verdict("the underrun: the error vector alone",
                  error_entries_ != 0u && entries_ == 0u && error_seen_ == ltdc_event_mask(Event::fifo_underrun));

        // Both flags up, no vector taken: a body takes its own pair.
        start();
        D::interrupt(Event::line, true);
        D::interrupt(Event::fifo_underrun, true);
        two_frames();
        D::interrupt(Event::register_reload, true);
        (void)D::line_interrupt(70);    // no line event from here on
        settle();
        const bool both = stands(Event::line) && stands(Event::fifo_underrun);
        const uint32_t taken = D::isr(ltdc_global_events);
        b.verdict("the global body takes the line event and leaves the underrun",
                  both && taken == ltdc_event_mask(Event::line) && !stands(Event::line) && stands(Event::fifo_underrun));
        b.verdict("asked again it finds nothing", D::isr(ltdc_global_events) == 0u);
        D::interrupt(Event::line, false);
        b.verdict("one enable cleared leaves the others", !D::interrupt(Event::line) && D::interrupt(Event::fifo_underrun) &&
                                                              D::interrupt(Event::register_reload));
        D::interrupt(Event::line, true);
        Layer<1>::disable();
        D::reload(LtdcReload::vertical_blanking);
        const bool reloaded = wait([] { return stands(Event::register_reload); }, cycles_of(2u * frame_pixels));
        (void)D::line_interrupt(3);
        const bool lined = wait([] { return stands(Event::line); }, cycles_of(2u * frame_pixels));
        (void)D::line_interrupt(70);
        const uint32_t reload = ltdc_event_mask(Event::register_reload);
        const uint32_t underrun = ltdc_event_mask(Event::fifo_underrun);
        D::clear(ltdc_event_mask(Event::line));
        const bool two_left = D::flags() == (reload | underrun);
        D::clear(Event::fifo_underrun);
        const bool one_left = D::flags() == reload;
        D::clear(reload);
        b.verdict("a clear takes the flag it names, by its name and by its mask",
                  reloaded && lined && two_left && one_left && D::flags() == 0u);
        D::reset();
    }

    static void global() {
        auto& b = Desk::bench;
        fresh();
        b.verdict("two bits of dithering a channel", D::dither_red_width() == 2u && D::dither_green_width() == 2u &&
                                                         D::dither_blue_width() == 2u && !D::dither());
        D::background(0x12, 0x34, 0x56);
        b.verdict("the background", held(Regs::Bccr::reg) == 0x0012'3456u && D::background() == 0x0012'3456u);
        (void)D::timing(panel);
        D::enable();
        const bool on = D::enabled() && held(Regs::Gcr::reg) == 0x2221u;
        D::dither(true);
        const bool dithered = D::dither() && D::enabled() && held(Regs::Gcr::reg) == 0x0001'2221u;
        D::disable();
        const bool off = !D::enabled() && D::dither();
        D::enable();
        const bool again = held(Regs::Gcr::reg) == 0x0001'2221u;
        D::disable();
        D::dither(false);
        b.verdict("the enable and the dithering are two bits of one register",
                  on && dithered && off && again && held(Regs::Gcr::reg) == 0x2220u);
        D::reset();
    }

    // =============================================================================
    // k: the picture
    // =============================================================================

    static constexpr uint32_t under = 0x0030'6090;   // the background of every scene
    static uint32_t rgb(uint32_t argb) { return argb & 0x00FF'FFFFu; }

    /// Two whole frames, then every pixel against `want(x, y)`.
    template <typename Want>
    static bool panel_shows(Want want) {
        if constexpr (Desk::sees) {
            if (!frames(3)) {
                return false;
            }
            for (uint32_t y = 0; y < height; ++y) {
                for (uint32_t x = 0; x < width; ++x) {
                    const uint32_t found = Desk::shown(x, y);
                    if (found != want(x, y)) {
                        say("pixel ", x, ", ", y, " shows ", hex(found), ", not ", hex(want(x, y)));
                        return false;
                    }
                }
            }
        }
        return true;
    }
    /// 16.7.21's formula, `f1` and `f2` in 255ths.
    static uint32_t mixed(uint32_t f1, uint32_t c, uint32_t f2, uint32_t cs) {
        uint32_t out = 0;
        for (uint32_t shift = 0; shift < 24; shift += 8) {
            out |= ((f1 * ((c >> shift) & 0xFFu) + f2 * ((cs >> shift) & 0xFFu)) / 255u) << shift;
        }
        return out;
    }
    static bool scene(const LtdcLayerConfig* one, const LtdcLayerConfig* two = nullptr) {
        D::disable();
        D::background(static_cast<uint8_t>(under >> 16), static_cast<uint8_t>(under >> 8), static_cast<uint8_t>(under));
        return show(one, two);
    }

    static uint32_t entry(uint32_t i, uint32_t salt) { return rgb(word(i + salt)); }
    template <uint8_t n>
    static void table_of(uint32_t salt) {
        for (uint32_t i = 0; i < 256; ++i) {
            const uint32_t c = entry(i, salt);
            Layer<n>::clut_entry(static_cast<uint8_t>(i), static_cast<uint8_t>(c >> 16), static_cast<uint8_t>(c >> 8),
                                 static_cast<uint8_t>(c));
        }
    }

    struct Input {
        Format format;
        uint32_t raw[4];
        uint32_t want[4];   ///< ARGB8888; of an index, 0xAA0000II
        const char* name;
    };
    /// Table 90, and 16.4.2's expansion: 5 bits abcde become abcdeabc, 6
    /// become abcdefab, 4 become the digit twice.
    static constexpr Input inputs[]{
        {Format::argb8888, {0xFF12'3456, 0x00AB'CDEF, 0x8012'3456, 0xFFFF'FFFF},
         {0xFF12'3456, 0x00AB'CDEF, 0x8012'3456, 0xFFFF'FFFF}, "ARGB8888"},
        {Format::rgb888, {0x12'3456, 0xFF'0000, 0x00'FF00, 0x00'00FF},
         {0xFF12'3456, 0xFFFF'0000, 0xFF00'FF00, 0xFF00'00FF}, "RGB888"},
        {Format::rgb565, {0x1234, 0x8410, 0xF81F, 0x07E0}, {0xFF10'45A5, 0xFF84'8284, 0xFFFF'00FF, 0xFF00'FF00}, "RGB565"},
        {Format::argb1555, {0x1234, 0x9234, 0x7C00, 0x83E0}, {0x0021'8CA5, 0xFF21'8CA5, 0x00FF'0000, 0xFF00'FF00},
         "ARGB1555"},
        {Format::argb4444, {0x1234, 0xFA05, 0x0F0F, 0x8000}, {0x1122'3344, 0xFFAA'0055, 0x00FF'00FF, 0x8800'0000},
         "ARGB4444"},
        {Format::l8, {0x00, 0x7F, 0xFF, 0x12}, {0xFF00'0000, 0xFF00'007F, 0xFF00'00FF, 0xFF00'0012}, "L8"},
        {Format::al44, {0x5C, 0xF0, 0x0F, 0x81}, {0x5500'00CC, 0xFF00'0000, 0x0000'00FF, 0x8800'0011}, "AL44"},
        {Format::al88, {0x3412, 0x00FF, 0xFF00, 0x8181}, {0x3400'0012, 0x0000'00FF, 0xFF00'0000, 0x8100'0081}, "AL88"},
    };

    template <uint8_t n>
    static void formats() {
        auto& b = Desk::bench;
        constexpr uint32_t salt = 700u * n;
        table_of<n>(salt);
        volatile uint32_t* m = n == 1u ? a_ : b_;
        for (const Input& in : inputs) {
            const uint32_t bytes = ltdc_bytes_per_pixel(in.format);
            volatile uint8_t* p = reinterpret_cast<volatile uint8_t*>(m);
            for (uint32_t i = 0; i < static_cast<uint32_t>(width) * height; ++i) {
                for (uint32_t k = 0; k < bytes; ++k) {
                    p[i * bytes + k] = static_cast<uint8_t>(in.raw[(i + i / width) % 4u] >> (8u * k));
                }
            }
            const bool indexed = ltdc_format_indexed(in.format);
            for (const bool table : {false, true}) {
                if (table && !indexed) {
                    continue;
                }
                LtdcLayerConfig c = layer_of(m, in.format);
                c.clut = table;
                const bool ok = (n == 1u ? scene(&c) : scene(nullptr, &c)) && panel_shows([&](uint32_t x, uint32_t y) {
                    const uint32_t w = in.want[(x + y) % 4u];
                    const uint32_t level = w & 0xFFu;
                    const uint32_t colour = !indexed ? rgb(w) : table ? entry(level, salt) : level * 0x01'0101u;
                    return mixed(w >> 24, colour, 255u - (w >> 24), under);
                });
                b.verdict(table ? "through its table, " : "over the background, ", in.name, ok);
            }
        }
        // The other layer is not of the next scene.
        D::disable();
        Layer<n>::disable();
        D::reload(LtdcReload::immediate);
    }

    static void picture() {
        auto& b = Desk::bench;
        fresh();
        paint(a_, 0);
        paint(b_, 5000);
        b.verdict("no layer: the background", scene(nullptr) && panel_shows([](uint32_t, uint32_t) { return under; }));

        // A window on a wider image, its first pixel inside it.
        LtdcLayerConfig one = layer_of(a_ + 70, Format::rgb888);
        one.window = {5, 3, 20, 10};
        one.pitch = 100;
        const auto pixel = [](const volatile uint32_t* m, uint32_t byte) {
            const volatile uint8_t* p = reinterpret_cast<const volatile uint8_t*>(m) + byte;
            return static_cast<uint32_t>(peek(p[0])) | (static_cast<uint32_t>(peek(p[1])) << 8) |
                   (static_cast<uint32_t>(peek(p[2])) << 16);
        };
        const auto within = [](const LtdcWindow& w, uint32_t x, uint32_t y) {
            return x >= w.x && y >= w.y && x < static_cast<uint32_t>(w.x) + w.width && y < static_cast<uint32_t>(w.y) + w.height;
        };
        const auto first = [&](uint32_t x, uint32_t y) {
            return within(one.window, x, y) ? pixel(a_ + 70, (y - 3u) * 100u + (x - 5u) * 3u) : under;
        };
        b.verdict("a window of 20 x 10 at 5, 3 of an image 100 bytes wide", scene(&one) && panel_shows(first));

        // The second layer on top, half transparent: 128 of 255.
        LtdcLayerConfig two = layer_of(b_, Format::argb8888);
        two.window = {15, 8, 49, 40};
        two.constant_alpha = 128;
        two.blend_source = LtdcBlend1::constant_alpha;
        two.blend_below = LtdcBlend2::one_minus_constant_alpha;
        two.default_colour = 0xFF20'4060;
        const auto second = [&](uint32_t x, uint32_t y) {
            const uint32_t c = within(two.window, x, y) ? rgb(peek(b_[(y - 8u) * 49u + (x - 15u)])) : 0x20'4060u;
            return mixed(128, c, 127, first(x, y));
        };
        b.verdict("layer 2 over layer 1 by its constant alpha, its default colour outside",
                  scene(&one, &two) && panel_shows(second));
        Layer<2>::disable();
        D::reload(LtdcReload::vertical_blanking);
        b.verdict("layer 2 disabled: its default colour all over, still blended",
                  D::wait_reload() && panel_shows([&](uint32_t x, uint32_t y) { return mixed(128, 0x20'4060u, 127, first(x, y)); }));
        Layer<2>::blending(LtdcBlend1::pixel_alpha_x_constant, LtdcBlend2::one_minus_pixel_alpha_x_constant);
        Layer<2>::default_colour(0);
        D::reload(LtdcReload::vertical_blanking);
        b.verdict("with the reset's factors and default colour it is not there", D::wait_reload() && panel_shows(first));

        // The manual's figures (16.7.21): 128 over 48 by 240 is 123.
        paint(a_, 0);
        a_[0] = 0xFF80'8080;
        one = layer_of(a_);
        one.window = {0, 0, 1, 1};
        one.constant_alpha = 240;
        one.blend_source = LtdcBlend1::constant_alpha;
        one.blend_below = LtdcBlend2::one_minus_constant_alpha;
        D::disable();
        const bool manual = show(&one);
        D::background(48, 48, 48);
        const bool scanned = frames(3);
        if constexpr (Desk::sees) {
            b.equals("the manual's own blend", Desk::shown(0, 0), 0x7B'7B7Bu);
        }
        b.verdict("it was shown", manual && scanned);

        // Both alphas: the pixel's times the constant's.
        a_[0] = 0x80FF'FFFF;
        one.constant_alpha = 128;
        one.blend_source = LtdcBlend1::pixel_alpha_x_constant;
        one.blend_below = LtdcBlend2::one_minus_pixel_alpha_x_constant;
        b.verdict("a pixel's alpha of 128 times a constant one of 128 is 64",
                  scene(&one) && panel_shows([](uint32_t x, uint32_t y) { return x + y == 0u ? mixed(64, 0xFF'FFFF, 191, under) : under; }));

        // The key, compared after the conversion: 0x1234 is 0x1045A5.
        volatile uint16_t* half = reinterpret_cast<volatile uint16_t*>(a_);
        for (uint32_t i = 0; i < static_cast<uint32_t>(width) * height; ++i) {
            half[i] = i % 3u == 0u ? 0x1234 : 0xF81F;
        }
        one = layer_of(a_, Format::rgb565);
        one.colour_key = true;
        one.colour_key_rgb = 0x10'45A5;
        b.verdict("a pixel of the key's colour is transparent, its neighbour not",
                  scene(&one) && panel_shows([](uint32_t x, uint32_t y) { return (y * width + x) % 3u == 0u ? under : 0xFF'00FFu; }));

        fresh();
        (void)D::timing(panel);
        formats<1>();
        formats<2>();

        // A new picture on a frame's boundary: no frame shows some of each.
        fresh();
        paint(a_, 0);
        paint(b_, 5000);
        one = layer_of(a_, Format::rgb888);
        (void)scene(&one);
        (void)frames(2);
        // In the middle of a frame.
        (void)D::line_interrupt(30);
        D::clear(Event::line);
        (void)wait([] { return D::flag(Event::line); }, cycles_of(2u * frame_pixels));
        Layer<1>::framebuffer(Desk::address(b_));
        D::reload(LtdcReload::vertical_blanking);
        const auto image = [&](const volatile uint32_t* m) {
            return [&pixel, m](uint32_t x, uint32_t y) { return pixel(m, (y * width + x) * 3u); };
        };
        bool whole = false;
        if constexpr (Desk::sees) {
            (void)frames(1);   // the frame in which it was asked for
            whole = Desk::shown(0, 0) == image(a_)(0, 0) && Desk::shown(width - 1u, height - 1u) == image(a_)(width - 1u, height - 1u);
        }
        b.verdict("the buffer changed at the blanking: the frame before it is the old one, whole", whole);
        b.verdict("and the next the new", panel_shows(image(b_)));
        D::reset();
    }

    // =============================================================================
    // l, m
    // =============================================================================

    static void under_load() {
        auto& b = Desk::bench;
        const LtdcLayerConfig one = layer_of(a_);
        const LtdcLayerConfig two = layer_of(b_);
        fresh();
        const bool shown = show(&one, &two) && frames(1);
        watch_errors();
        const uint32_t t0 = Desk::cycles();
        uint32_t rounds = 0;
        if constexpr (Desk::loads) {
            while (Desk::cycles() - t0 < cycles_of(50u * frame_pixels)) {
                rounds += Desk::load() ? 1u : 0u;
            }
        }
        say(rounds, " rounds of the other master in fifty frames");
        const bool scans = frames(1) && Layer<1>::enabled() && Layer<2>::enabled();
        b.verdict("no underrun and no error in fifty frames",
                  shown && scans && rounds != 0u && (D::flags() & ltdc_error_events) == 0u);
        D::reset();
    }

    static void costs() {
        auto& b = Desk::bench;
        fresh();
        const LtdcLayerConfig c = layer_of(a_);
        (void)show(&c);
        const auto time = [](const char* name, auto verb) {
            const uint32_t t0 = Desk::cycles();
            verb();
            say(name, ": ", Desk::cycles() - t0, " cycles");
        };
        time("a position", [] { (void)D::position(); });
        time("the flags", [] { (void)D::flags(); });
        time("a layer's configuration", [&] { (void)Layer<2>::configure(c, panel); });
        time("an immediate reload", [] { D::reload(LtdcReload::immediate); });
        b.verdict("they ran", D::enabled());
        D::reset();
    }

    static constexpr uint32_t words = static_cast<uint32_t>(width) * height;
    alignas(16) static inline volatile uint32_t a_[words]{};
    alignas(16) static inline volatile uint32_t b_[words]{};

    static inline volatile uint32_t seen_ = 0;
    static inline volatile uint32_t entries_ = 0;
    static inline volatile uint32_t when_ = 0;
    static inline volatile uint32_t line_ = 0;
    static inline volatile uint32_t error_seen_ = 0;
    static inline volatile uint32_t error_entries_ = 0;
};

} // namespace brio
