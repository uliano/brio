/*
 * dma2d_v1_suite.hpp
 *
 * The suite of ST's Chrom-Art accelerator (DMA2D), version 1: the letters
 * that judge brio/st/dma2d_v1.hpp against the manual's description of the
 * block, RM0090 Rev 22 chapter 11. One suite, run on the host against the
 * model (test/test_st_dma2d_v1) and on a board.
 *
 * WHAT IS JUDGED is the memory the engine wrote, byte by byte, the bytes
 * round the rectangle included; its flags and the order they come in; and
 * where time enters, the bus clock's cycles, which are the core's here. What
 * a verb costs the core is printed and judges nothing.
 *
 * WHERE THE EXPECTED PIXELS COME FROM. A converted one is written out below
 * by hand from tables 53 to 55 and the rule of 11.3.4, "the MSBs copied into
 * the LSBs"; a blended one is computed by the equation of 11.3.6. The manual
 * does not say how a channel loses its low bits on the way to a narrower
 * format, nor how table 55's product is divided: only values that every
 * rounding takes to the same place are judged there, and the others printed.
 *
 * THE DESK (a type, everything static) states:
 *
 *   Chip         the table; Dma2dV1<Chip> is the driver under test
 *   Clock        with `hz`, the rate of the AHB clock
 *   cycles()     a free counter at that rate, 32 bits
 *   idle()       one turn of a wait with no register in it: nothing on a
 *                board, time on the model
 *   address(p)   the bus address of a byte of the suite's buffers
 *   unreachable  an address the engine's master port has no memory at, a
 *                multiple of four, or 0: a letter's part skips itself
 *   memory_read()  on a PC alone: the time the core takes to read a word
 *   Console, bench    what a TestBench is (util/testbench.hpp)
 *
 * and the program binds Suite::isr() to the block's vector. No wire, no
 * display and no external memory: the buffers are static, 12 KB.
 *
 * Every letter starts from the block's own reset line.
 */

#pragma once

#include <stdint.h>

#include "st/dma2d_v1.hpp"
#include "suite_tools.hpp"

namespace brio {

template <typename Desk>
class Dma2dV1Suite : SuiteTools<Desk> {
    using Tools = SuiteTools<Desk>;
    using Tools::say, Tools::us, Tools::wait, Tools::pause, Tools::settle, Tools::word, Tools::peek;

    using D = Dma2dV1<typename Desk::Chip>;
    using Regs = Dma2dV1Regs;
    using Color = Dma2dColor;
    using Out = Dma2dOutputColor;
    using Event = Dma2dEvent;

public:
    /// The vector's body.
    static void isr() {
        const uint32_t standing = D::isr();
        if (standing != 0u) {
            seen_ = seen_ | standing;
            entries_ = entries_ + 1u;
        }
    }

    /// The buffers, for a desk that has to give each a place.
    template <typename F>
    static void each_buffer(F give) {
        give(a_, sizeof a_);
        give(b_, sizeof b_);
        give(out_, sizeof out_);
    }

    static void letters() {
        auto& b = Desk::bench;
        b.letter('a', "the clock gate, the reset line, every reset value", &reset_values);
        b.letter('b', "what is refused before a register is written", &refusals);
        b.letter('c', "fill: five formats, inside a wider image", &fills);
        b.letter('d', "copy: three widths, two images of different widths", &copies);
        b.letter('e', "convert: eleven formats in", &formats_in);
        b.letter('f', "convert: five formats out", &formats_out);
        b.letter('g', "a source's alpha: kept, replaced, multiplied", &alphas);
        b.letter('h', "blend: the equation, and three images of their own widths", &blends);
        b.letter('i', "the colour tables, written by the CPU and by the engine", &tables);
        b.letter('j', "a wrong configuration: a flag, and nothing written", &configuration_errors);
        b.letter('k', "each event's flag, enable and clear", &events);
        b.letter('l', "the watermark, in the middle of a transfer", &watermark);
        b.letter('m', "suspend, resume, abort", &suspend_and_abort);
        b.letter('n', "the dead time between two accesses", &dead_time);
        b.letter('o', "an address no memory answers", &bus_error);
        b.letter('p', "what a verb and a pixel cost (printed)", &costs);
    }

private:
    static constexpr uint32_t words = 1024;
    static constexpr uint32_t ground = 0xA5A5'A5A5;   // what a buffer holds before a letter's transfer
    static constexpr uint32_t errors = dma2d_event_mask(Event::transfer_error) |
                                       dma2d_event_mask(Event::clut_access_error) |
                                       dma2d_event_mask(Event::configuration_error);

    // ---- memory ------------------------------------------------------------------

    using Buffer = volatile uint32_t[words];

    static void paint(Buffer& m, uint32_t with = ground) {
        for (volatile uint32_t& w : m) {
            w = with;
        }
    }
    static uint32_t at(const volatile uint32_t* m) { return Desk::address(m); }

    static constexpr uint32_t low(uint32_t v, uint32_t bits) { return bits == 32u ? v : v & ((1UL << bits) - 1u); }

    static void put(Buffer& m, uint32_t pixel, uint32_t bits, uint32_t v) {
        volatile uint8_t* p = reinterpret_cast<volatile uint8_t*>(m) + pixel * bits / 8u;
        if (bits == 4u) {
            const uint32_t shift = (pixel % 2u) * 4u;   // table 54: the first pixel in the low half
            *p = static_cast<uint8_t>((peek(*p) & ~(0xFu << shift)) | (low(v, 4) << shift));
            return;
        }
        for (uint32_t b = 0; b < bits / 8u; ++b) {
            p[b] = static_cast<uint8_t>(v >> (8u * b));
        }
    }
    static uint32_t get(const Buffer& m, uint32_t pixel, uint32_t bits) {
        const volatile uint8_t* p = reinterpret_cast<const volatile uint8_t*>(m) + pixel * bits / 8u;
        uint32_t v = 0;
        for (uint32_t b = 0; b < bits / 8u; ++b) {
            v |= static_cast<uint32_t>(peek(p[b])) << (8u * b);
        }
        return v;
    }

    /// A rectangle inside a wider image.
    struct Place {
        uint32_t first;    ///< the pixel its corner is
        uint32_t stride;   ///< pixels from a line to the next
        uint32_t bits;
    };
    static uint32_t address(const Buffer& m, const Place& p) { return at(m) + p.first * p.bits / 8u; }

    /// Whether out_ holds `want(x, y)` in the rectangle and the ground
    /// everywhere else.
    template <typename Want>
    static bool landed(const Place& p, const Dma2dArea& area, Want want) {
        const uint32_t pixels = words * 32u / p.bits;
        for (uint32_t i = 0; i < pixels; ++i) {
            const uint32_t from = i - p.first;   // wraps before the corner, and is then past the last line
            const uint32_t x = from % p.stride;
            const uint32_t y = from / p.stride;
            const bool inside = i >= p.first && x < area.pixels && y < area.lines;
            const uint32_t expected = inside ? want(x, y) : low(ground, p.bits);
            const uint32_t found = get(out_, i, p.bits);
            if (found != expected) {
                say("pixel ", i, inside ? " of the rectangle" : " outside", " is ", hex(found), ", not ", hex(expected));
                return false;
            }
        }
        return true;
    }
    static bool untouched() {
        for (const volatile uint32_t& w : out_) {
            if (peek(w) != ground) {
                return false;
            }
        }
        return true;
    }
    /// How many words from the start of out_ hold `v`: a fill's progress.
    static uint32_t painted(uint32_t v) {
        uint32_t n = 0;
        while (n < words && peek(out_[n]) == v) {
            ++n;
        }
        return n;
    }

    // ---- the engine --------------------------------------------------------------

    static void fresh() {
        D::disable_interrupt();
        D::reset();
        D::init();
        seen_ = 0;
        entries_ = 0;
    }

    /// START low, then `e`'s flag: the manual orders neither, so the flag is
    /// given ten microseconds more, thousands of times the bus clock's
    /// period. The flags are cleared after the look.
    static bool ended_with(Event e) {
        const bool idle = wait([] { return !D::busy() && !D::clut_busy(true) && !D::clut_busy(false); }, us(5000));
        const bool flag = wait([e] { return D::flag(e); }, us(10));
        const uint32_t standing = D::flags();
        const uint32_t bad = standing & errors & ~dma2d_event_mask(e);
        if (!idle || !flag || bad != 0u) {
            say("START ", idle ? "low" : "still high", ", ISR ", hex(standing));
        }
        D::clear(Regs::Isr::all);
        return idle && flag && bad == 0u;
    }
    static bool completed() { return ended_with(Event::transfer_complete); }
    /// No end told, good or bad. The watermark's flag is left out: whether
    /// LWR's reset value, 0, names a line the manual does not say.
    static bool silent() { return (D::flags() & ~dma2d_event_mask(Event::watermark)) == 0u; }
    static bool stands(Event e) { return (D::flags() & dma2d_event_mask(e)) != 0u; }

    // =============================================================================
    // a, b
    // =============================================================================

    static uint32_t held(const Register& r) {
        const volatile typename D::Word* w = &D::regs().CR;
        return const_cast<typename D::Word*>(w)[r.offset / 4u];
    }
    /// Every register but the two tables, which are memory and have no reset
    /// value (11.3.5).
    static bool all_at_reset() {
        bool ok = true;
        for (const Register& r : Regs::registers) {
            if (r.offset < Regs::Clut::foreground.offset && (held(r) & r.defined()) != r.reset) {
                say(r.name, " holds ", hex(held(r)));
                ok = false;
            }
        }
        return ok;
    }

    static void reset_values() {
        auto& b = Desk::bench;
        D::disable_interrupt();
        D::clock(false);
        b.verdict("the gate closed reads closed", !D::clock());
        D::clock(true);
        b.verdict("the gate open reads open", D::clock());
        D::reset();
        b.verdict("after the reset line every register holds its reset value", all_at_reset());

        // Something in most of them, then the line again.
        D::watermark(0x1234);
        D::dead_time(0x5A, true);
        D::interrupt(Event::configuration_error, true);
        b.verdict("LWR, AMTCR and an enable read back as written",
                  D::watermark() == 0x1234u && D::dead_time() == 0x5Au && D::dead_time_enabled() &&
                      D::interrupt(Event::configuration_error));
        b.verdict("a fill runs", D::fill({.address = at(out_), .line_offset = 3}, 0x1234'5678u, {4, 4}) && completed());
        D::clock(false);
        D::reset();
        b.verdict("the reset line leaves the gate open", D::clock());
        b.verdict("and every register at its reset value once more", all_at_reset());
    }

    static void refusals() {
        auto& b = Desk::bench;
        fresh();
        paint(out_);
        constexpr Dma2dArea area{4, 4};
        const uint32_t to = at(out_);
        const uint32_t from = at(a_);
        const Dma2dOutput good{.address = to};
        const Dma2dSource source{.address = from};

        b.verdict("no pixels, no lines, 16384 pixels a line",
                  !D::fill(good, 0, {0, 4}) && !D::fill(good, 0, {4, 0}) && !D::fill(good, 0, {0x4000, 1}) &&
                      !D::copy(source, good, {0, 4}) && !D::convert(source, good, {4, 0}) &&
                      !D::blend(source, source, good, {0, 1}) && !D::start(Dma2dMode::register_to_memory, {0, 1}));
        b.verdict("an output off its pixels' alignment",
                  !D::fill({.address = to + 2u}, 0, area) &&
                      !D::fill({.address = to + 1u, .format = Out::rgb565}, 0, area) &&
                      !D::fill({.address = to + 1u, .format = Out::argb1555}, 0, area) &&
                      !D::fill({.address = to + 1u, .format = Out::argb4444}, 0, area));
        b.verdict("an output offset of 15 bits", !D::fill({.address = to, .line_offset = 0x4000}, 0, area));
        b.verdict("a sixth output format", !D::fill({.address = to, .format = static_cast<Out>(5)}, 0, area));
        b.verdict("a source off its alignment, a 15-bit offset, a twelfth format, AM's fourth code",
                  !D::convert({.address = from + 2u}, good, area) &&
                      !D::convert({.address = from + 1u, .format = Color::al88}, good, area) &&
                      !D::convert({.address = from, .line_offset = 0x4000}, good, area) &&
                      !D::convert({.address = from, .format = static_cast<Color>(11)}, good, area) &&
                      !D::convert({.address = from, .alpha_mode = static_cast<Dma2dAlpha>(3)}, good, area));
        b.verdict("four bits a pixel: an odd line, an odd offset",
                  !D::convert({.address = from, .format = Color::l4}, good, {3, 4}) &&
                      !D::convert({.address = from, .line_offset = 1, .format = Color::a4}, good, area));
        b.verdict("a table of 257 entries, a table of words off a word",
                  !D::convert({.address = from, .clut_entries = 257}, good, area) &&
                      !D::convert({.address = from, .clut_address = from + 2u, .clut_entries = 1}, good, area));
        b.verdict("the same in a blend's background, and in its output",
                  !D::blend(source, {.address = from + 2u}, good, area) &&
                      !D::blend(source, source, {.address = to + 2u}, area) &&
                      !D::blend({.address = from + 2u}, source, good, area));
        b.verdict("a copy between two widths",
                  !D::copy(source, {.address = to, .format = Out::rgb565}, area) &&
                      !D::copy({.address = from, .format = Color::l8}, good, area));
        b.verdict("a table's load of no entry, of 257",
                  !D::load_clut({.clut_address = from}) &&
                      !D::load_clut({.clut_address = from, .clut_entries = 257}));
        pause(us(20));
        b.verdict("none of them wrote a register, raised a flag or moved a byte",
                  all_at_reset() && D::flags() == 0u && untouched());

        D::dead_time(255, true);
        b.verdict("a fill is accepted", D::fill(good, 0x0102'0304u, {32, 32}));
        const bool refused = !D::fill(good, 0, area) && !D::copy(source, good, area) && !D::convert(source, good, area) &&
                             !D::blend(source, source, good, area) && !D::start(Dma2dMode::register_to_memory, area) &&
                             !D::load_clut({.clut_address = from, .clut_entries = 4});
        const bool still = D::busy();
        b.verdict("while it runs every other start is refused", refused && still);
        b.verdict("and the fill ends whole", completed() && painted(0x0102'0304u) == words);
    }

    // =============================================================================
    // c, d: no converter
    // =============================================================================

    static void fills() {
        auto& b = Desk::bench;
        // One colour, in the five layouts of table 59. The 16-bit ones hold
        // the high bits of each channel: 0x84 is 10000 and 1000, 0x42 is
        // 010000, 01000 and 0100, 0x21 is 00100 and 0010.
        struct Fill {
            Out format;
            uint32_t bits;
            uint32_t want;
            const char* name;
        };
        static constexpr Fill all[]{{Out::argb8888, 32, 0xC684'4221, "ARGB8888"},
                                    {Out::rgb888, 24, 0x84'4221, "RGB888"},
                                    {Out::rgb565, 16, (16u << 11) | (16u << 5) | 4u, "RGB565"},
                                    {Out::argb1555, 16, 0x8000u | (16u << 10) | (8u << 5) | 4u, "ARGB1555"},
                                    {Out::argb4444, 16, 0xC842, "ARGB4444"}};
        for (const Fill& f : all) {
            fresh();
            paint(out_);
            constexpr Dma2dArea area{5, 4};
            const Place to{.first = 10, .stride = 9, .bits = f.bits};
            const bool ok = D::fill({.address = address(out_, to), .line_offset = 4, .format = f.format}, 0xC684'4221u, area) &&
                            completed() && landed(to, area, [&](uint32_t, uint32_t) { return f.want; });
            b.verdict("20 pixels painted and none beside them, ", f.name, ok);
        }
        fresh();
        paint(out_);
        b.verdict("ARGB1555 of an alpha below a half: the bit is 0",
                  D::fill({.address = at(out_), .format = Out::argb1555}, 0x7FFF'FFFFu, {2, 1}) && completed() &&
                      landed({0, 2, 16}, {2, 1}, [](uint32_t, uint32_t) { return 0x7FFFu; }));
        fresh();
        paint(out_);
        b.verdict("one pixel", D::fill({.address = at(out_) + 4u}, 0xFEDC'BA98u, {1, 1}) && completed() &&
                                   landed({1, 1, 32}, {1, 1}, [](uint32_t, uint32_t) { return 0xFEDC'BA98u; }));
        fresh();
        paint(out_);
        b.verdict("one line of 1024, and a wait that ends with it",
                  D::fill({.address = at(out_)}, 0x5555'0001u, {1024, 1}) && D::wait() && painted(0x5555'0001u) == words);
    }

    static void copies() {
        auto& b = Desk::bench;
        struct Copy {
            Color from;
            Out to;
            uint32_t bits;
            const char* name;
        };
        // AL88 beside the 16-bit formats: a copy moves the width alone.
        static constexpr Copy all[]{{Color::argb8888, Out::argb8888, 32, "32 bits"},
                                    {Color::rgb888, Out::rgb888, 24, "24 bits"},
                                    {Color::rgb565, Out::rgb565, 16, "16 bits"},
                                    {Color::al88, Out::argb4444, 16, "16 bits, two names for them"}};
        for (uint32_t i = 0; i < words; ++i) {
            a_[i] = word(i);
        }
        for (const Copy& c : all) {
            fresh();
            paint(out_);
            constexpr Dma2dArea area{7, 5};
            const Place from{.first = 3, .stride = 12, .bits = c.bits};
            const Place to{.first = 6, .stride = 9, .bits = c.bits};
            const bool ok = D::copy({.address = address(a_, from), .line_offset = 5, .format = c.from},
                                    {.address = address(out_, to), .line_offset = 2, .format = c.to}, area) &&
                            completed() && landed(to, area, [&](uint32_t x, uint32_t y) {
                                return get(a_, from.first + y * from.stride + x, c.bits);
                            });
            b.verdict("35 pixels moved as they are, ", c.name, ok);
        }
    }

    // =============================================================================
    // e, f, g: the converters
    // =============================================================================

    /// The colour table of the letters: entry `i`, alpha and all.
    static uint32_t entry(uint32_t i) { return word(i + 500u); }
    static uint32_t colour_of(uint32_t i) { return entry(i) & 0x00FF'FFFFu; }
    static void write_table(bool foreground) {
        for (uint32_t i = 0; i < Regs::Clut::words; ++i) {
            D::clut_entry(static_cast<uint8_t>(i), entry(i), foreground);
        }
    }

    static constexpr uint32_t mask_colour = 0x0024'68ACu;   // FGCOLR of an A8 or A4 image

    /// What `want` is: the pixel; the table's entry the pixel is; or 0xAAII,
    /// an alpha and the entry its colour comes from.
    enum class Kind : uint8_t { pixel, entry, alpha_and_entry };
    struct Input {
        Color format;
        uint32_t raw[4];
        uint32_t want[4];
        Kind kind;
        const char* name;
    };
    /// Tables 53 and 54, four pixels a format. 5 bits abcde become abcdeabc,
    /// 6 bits abcdef become abcdefab, 4 bits become the digit twice.
    static constexpr Input inputs[]{
        {Color::argb8888, {0x1234'5678, 0xFFFF'FFFF, 0x0000'0000, 0x80C0'4020},
         {0x1234'5678, 0xFFFF'FFFF, 0x0000'0000, 0x80C0'4020}, Kind::pixel, "ARGB8888"},
        {Color::rgb888, {0x34'5678, 0xFF'FFFF, 0, 0xC0'4020},
         {0xFF34'5678, 0xFFFF'FFFF, 0xFF00'0000, 0xFFC0'4020}, Kind::pixel, "RGB888"},
        // 00010 010001 10100; 10000 100000 10000; 11111 000000 11111
        {Color::rgb565, {0x1234, 0x8410, 0xF81F, 0x07E0}, {0xFF10'45A5, 0xFF84'8284, 0xFFFF'00FF, 0xFF00'FF00},
         Kind::pixel, "RGB565"},
        // 0 00100 10001 10100; the same with the alpha bit; 0 11111 0 0; 1 0 11111 0
        {Color::argb1555, {0x1234, 0x9234, 0x7C00, 0x83E0}, {0x0021'8CA5, 0xFF21'8CA5, 0x00FF'0000, 0xFF00'FF00},
         Kind::pixel, "ARGB1555"},
        {Color::argb4444, {0x1234, 0xFA05, 0x0F0F, 0x8000}, {0x1122'3344, 0xFFAA'0055, 0x00FF'00FF, 0x8800'0000},
         Kind::pixel, "ARGB4444"},
        {Color::l8, {0x00, 0x7F, 0xFF, 0x12}, {0x00, 0x7F, 0xFF, 0x12}, Kind::entry, "L8"},
        {Color::al44, {0x5C, 0xF0, 0x0F, 0x81}, {0x550C, 0xFF00, 0x000F, 0x8801}, Kind::alpha_and_entry, "AL44"},
        {Color::al88, {0x3412, 0x00FF, 0xFF00, 0x8181}, {0x3412, 0x00FF, 0xFF00, 0x8181}, Kind::alpha_and_entry, "AL88"},
        {Color::l4, {0x1, 0xE, 0x7, 0x8}, {0x1, 0xE, 0x7, 0x8}, Kind::entry, "L4"},
        {Color::a8, {0x5A, 0x00, 0xFF, 0x81},
         {0x5A24'68AC, 0x0024'68AC, 0xFF24'68AC, 0x8124'68AC}, Kind::pixel, "A8"},
        {Color::a4, {0xA, 0x5, 0x0, 0xF},
         {0xAA24'68AC, 0x5524'68AC, 0x0024'68AC, 0xFF24'68AC}, Kind::pixel, "A4"},
    };
    static uint32_t wanted(const Input& in, uint32_t i) {
        const uint32_t w = in.want[i];
        switch (in.kind) {
            case Kind::pixel: return w;
            case Kind::entry: return entry(w);
            default: return ((w >> 8) << 24) | colour_of(w & 0xFFu);
        }
    }

    static void formats_in() {
        auto& b = Desk::bench;
        fresh();
        write_table(true);
        for (const Input& in : inputs) {
            paint(a_);
            paint(out_);
            constexpr Dma2dArea area{4, 4};
            const uint32_t bits = dma2d_bits_per_pixel(in.format);
            const Place from{.first = 2, .stride = 10, .bits = bits};
            const Place to{.first = 5, .stride = 7, .bits = 32};
            for (uint32_t y = 0; y < 4; ++y) {
                for (uint32_t x = 0; x < 4; ++x) {
                    put(a_, from.first + y * from.stride + x, bits, in.raw[(x + y) % 4u]);
                }
            }
            const bool ok =
                D::convert({.address = address(a_, from), .line_offset = 6, .format = in.format, .colour = 0xFF00'0000u | mask_colour},
                           {.address = address(out_, to), .line_offset = 3}, area) &&
                completed() && landed(to, area, [&](uint32_t x, uint32_t y) { return wanted(in, (x + y) % 4u); });
            b.verdict("to ARGB8888 from ", in.name, ok);
        }
    }

    static void formats_out() {
        auto& b = Desk::bench;
        struct Output {
            Out format;
            uint32_t bits;
            uint32_t in[4];
            uint32_t want[4];
            const char* name;
        };
        // Channels whose dropped bits repeat the kept ones, as an expansion
        // makes them: every way to shorten them gives the same code.
        static constexpr Output all[]{
            {Out::argb8888, 32, {0x1234'5678, 0x00FF'00FF, 0xFFFF'FFFF, 0}, {0x1234'5678, 0x00FF'00FF, 0xFFFF'FFFF, 0},
             "ARGB8888"},
            {Out::rgb888, 24, {0x1234'5678, 0x00FF'00FF, 0xFFFF'FFFF, 0}, {0x34'5678, 0xFF'00FF, 0xFF'FFFF, 0}, "RGB888"},
            {Out::rgb565, 16, {0xFF10'45A5, 0x0084'8284, 0xFFFF'00FF, 0xFF00'FF00}, {0x1234, 0x8410, 0xF81F, 0x07E0},
             "RGB565"},
            {Out::argb1555, 16, {0x0021'8CA5, 0xFF21'8CA5, 0x00FF'0000, 0xFF00'FF00}, {0x1234, 0x9234, 0x7C00, 0x83E0},
             "ARGB1555"},
            {Out::argb4444, 16, {0x1122'3344, 0xFFAA'0055, 0x00FF'00FF, 0x8800'0000}, {0x1234, 0xFA05, 0x0F0F, 0x8000},
             "ARGB4444"},
        };
        fresh();
        for (const Output& o : all) {
            paint(out_);
            constexpr Dma2dArea area{4, 4};
            const Place to{.first = 8, .stride = 5, .bits = o.bits};
            for (uint32_t i = 0; i < 16; ++i) {
                a_[i] = o.in[(i % 4u + i / 4u) % 4u];
            }
            const bool ok = D::convert({.address = at(a_)},
                                       {.address = address(out_, to), .line_offset = 1, .format = o.format}, area) &&
                            completed() && landed(to, area, [&](uint32_t x, uint32_t y) { return o.want[(x + y) % 4u]; });
            b.verdict("from ARGB8888 to ", o.name, ok);
        }
        a_[0] = 0xFF07'0307u;
        a_[1] = 0xFFF8'FCF8u;
        const bool ran = D::convert({.address = at(a_)}, {.address = at(out_), .format = Out::rgb565}, {2, 1}) && completed();
        say("0x070307 and 0xF8FCF8 to RGB565: ", ran ? "" : "(did not end) ", hex(get(out_, 0, 16)), " ", hex(get(out_, 1, 16)),
            "; the high bits kept give 0 and 0xffff");
    }

    static void alphas() {
        auto& b = Desk::bench;
        fresh();
        write_table(true);
        const auto one = [&](const Dma2dSource& s, uint32_t raw) {
            put(a_, 0, dma2d_bits_per_pixel(s.format), raw);
            put(a_, 1, dma2d_bits_per_pixel(s.format), raw);
            Dma2dSource placed = s;
            placed.address = at(a_);
            const bool ran = D::convert(placed, {.address = at(out_)}, {2, 1}) && completed();
            return ran && peek(out_[0]) == peek(out_[1]) ? peek(out_[0]) : ~uint32_t{0};
        };
        b.equals("kept", one({.alpha = 0x11}, 0x8012'3456u) >> 24, 0x80u);
        b.equals("replaced", one({.alpha_mode = Dma2dAlpha::replace, .alpha = 0x40}, 0x8012'3456u), 0x4012'3456u);
        b.equals("replaced, in a format with none", one({.format = Color::rgb888, .alpha_mode = Dma2dAlpha::replace, .alpha = 0x40},
                                                         0x12'3456u), 0x4012'3456u);
        // 128 x 128 / 255 is 64.3, 128 x 64 / 255 is 32.1, 255 x n / 255 is n:
        // no rounding moves them.
        b.equals("0x80 multiplied by 0x80", one({.alpha_mode = Dma2dAlpha::multiply, .alpha = 0x80}, 0x8012'3456u), 0x4012'3456u);
        b.equals("0x40 multiplied by 0x80", one({.alpha_mode = Dma2dAlpha::multiply, .alpha = 0x80}, 0x4012'3456u), 0x2012'3456u);
        b.equals("an opaque format's 0xFF multiplied by 0x37",
                 one({.format = Color::rgb888, .alpha_mode = Dma2dAlpha::multiply, .alpha = 0x37}, 0x12'3456u), 0x3712'3456u);
        b.equals("an A8 image's 0x80 multiplied by 0x80",
                 one({.format = Color::a8, .alpha_mode = Dma2dAlpha::multiply, .alpha = 0x80, .colour = mask_colour}, 0x80u),
                 0x4000'0000u | mask_colour);
        b.equals("a table's entry with its alpha replaced",
                 one({.format = Color::l8, .alpha_mode = Dma2dAlpha::replace, .alpha = 0x9A}, 0x33u),
                 0x9A00'0000u | colour_of(0x33));
        // 254 x 3 / 255 is 2.99.
        say("0xfe multiplied by 3: ", one({.alpha_mode = Dma2dAlpha::multiply, .alpha = 3}, 0xFE00'0000u) >> 24,
            "; rounded down it is 2, to the nearest 3");
    }

    // =============================================================================
    // h: the blender
    // =============================================================================

    /// The equation of 11.3.6, every division "rounded to the nearest lower
    /// integer".
    static uint32_t over(uint32_t f, uint32_t b) {
        const uint32_t fa = f >> 24;
        const uint32_t ba = b >> 24;
        const uint32_t both = fa * ba / 255u;
        const uint32_t oa = fa + ba - both;
        uint32_t out = oa << 24;
        for (uint32_t shift = 0; shift < 24; shift += 8) {
            const uint32_t fc = (f >> shift) & 0xFFu;
            const uint32_t bc = (b >> shift) & 0xFFu;
            out |= ((fc * fa + bc * ba - bc * both) / oa) << shift;
        }
        return out;
    }

    static void blends() {
        auto& b = Desk::bench;
        fresh();
        paint(out_);
        a_[0] = 0x80C0'4020u;
        b_[0] = 0xFF10'80F0u;
        // Red: (192 x 128 + 16 x 255 - 16 x 128) / 255 = 104.3, 0x68.
        b.verdict("0x80C04020 over 0xFF1080F0 runs",
                  D::blend({.address = at(a_)}, {.address = at(b_)}, {.address = at(out_)}, {1, 1}) && completed());
        b.equals("and is", peek(out_[0]), 0xFF68'5F87u);

        // Seven alphas over seven; two transparent pixels divide by zero in
        // the equation, and that one is not judged.
        static constexpr uint8_t levels[]{0x00, 0x01, 0x40, 0x80, 0xC0, 0xFE, 0xFF};
        constexpr Dma2dArea area{7, 7};
        const Place f{.first = 1, .stride = 8, .bits = 32};
        const Place g{.first = 4, .stride = 9, .bits = 32};
        const Place to{.first = 2, .stride = 11, .bits = 32};
        for (uint32_t i = 0; i < words; ++i) {
            a_[i] = word(i);
            b_[i] = word(i + 300u);
        }
        const auto fore = [&](uint32_t x, uint32_t y) { return f.first + y * f.stride + x; };
        const auto back = [&](uint32_t x, uint32_t y) { return g.first + y * g.stride + x; };
        for (uint32_t y = 0; y < 7; ++y) {
            for (uint32_t x = 0; x < 7; ++x) {
                a_[fore(x, y)] = (a_[fore(x, y)] & 0x00FF'FFFFu) | (static_cast<uint32_t>(levels[x]) << 24);
                b_[back(x, y)] = (b_[back(x, y)] & 0x00FF'FFFFu) | (static_cast<uint32_t>(levels[y]) << 24);
            }
        }
        paint(out_);
        const bool ran = D::blend({.address = address(a_, f), .line_offset = 1}, {.address = address(b_, g), .line_offset = 2},
                                  {.address = address(out_, to), .line_offset = 4}, area) &&
                         completed();
        const uint32_t nobody = peek(out_[to.first]);
        say("two transparent pixels blend to ", hex(nobody));
        b.verdict("48 pairs of alphas by the equation, in a wider image",
                  ran && landed(to, area, [&](uint32_t x, uint32_t y) {
                      return x + y == 0u ? nobody : over(a_[fore(x, y)], b_[back(x, y)]);
                  }));

        // Two converters of two formats, each with its own colour and alpha:
        // an opaque or a transparent pixel on top leaves one of the two whole.
        paint(out_);
        put(a_, 0, 8, 0xFF);
        put(a_, 1, 8, 0x00);
        put(b_, 0, 16, 0x1234);
        put(b_, 1, 16, 0x1234);
        b.verdict("an A8 mask over RGB565, into RGB565",
                  D::blend({.address = at(a_), .format = Color::a8, .colour = 0x84'8284},
                           {.address = at(b_), .format = Color::rgb565, .colour = 0x00'FF00}, {.address = at(out_), .format = Out::rgb565},
                           {2, 1}) &&
                      completed() && landed({0, 2, 16}, {2, 1}, [](uint32_t x, uint32_t) { return x == 0u ? 0x8410u : 0x1234u; }));
        paint(out_);
        put(b_, 0, 4, 0xF);
        put(b_, 1, 4, 0x5);
        b.verdict("the background's own colour, replaced alpha and four bits a pixel",
                  D::blend({.address = at(a_), .alpha_mode = Dma2dAlpha::replace, .alpha = 0},
                           {.address = at(b_), .format = Color::a4, .alpha_mode = Dma2dAlpha::replace, .alpha = 0x66, .colour = 0x13'5790},
                           {.address = at(out_)}, {2, 1}) &&
                      completed() && landed({0, 2, 32}, {2, 1}, [](uint32_t, uint32_t) { return 0x6613'5790u; }));
    }

    // =============================================================================
    // i: the tables
    // =============================================================================

    /// Entries `from` to 255 of a table hold `want(i)`.
    template <typename Want>
    static bool table_holds(bool foreground, uint32_t from, uint32_t to, Want want) {
        for (uint32_t i = from; i < to; ++i) {
            const uint32_t found = D::clut_word(static_cast<uint8_t>(i), foreground);
            if (found != want(i)) {
                say("entry ", i, " is ", hex(found), ", not ", hex(want(i)));
                return false;
            }
        }
        return true;
    }

    static void tables() {
        auto& b = Desk::bench;
        fresh();
        for (uint32_t i = 0; i < 256; ++i) {
            D::clut_entry(static_cast<uint8_t>(i), word(i), true);
            D::clut_entry(static_cast<uint8_t>(i), word(i + 256u), false);
        }
        b.verdict("256 words written by the CPU read back, the foreground's",
                  table_holds(true, 0, 256, [](uint32_t i) { return word(i); }));
        b.verdict("and the background's", table_holds(false, 0, 256, [](uint32_t i) { return word(i + 256u); }));

        for (uint32_t i = 0; i < 256; ++i) {
            a_[i] = word(i + 1000u);
        }
        for (const bool foreground : {true, false}) {
            const char* which = foreground ? "the foreground's" : "the background's";
            const Dma2dSource whole{.clut_address = at(a_), .clut_entries = 256};
            D::dead_time(255, true);
            const bool started = D::load_clut(whole, foreground);
            const bool running = !D::wait_clut(foreground, 1) && !D::clut_busy(!foreground) && !D::busy();
            b.verdict("a load of 256 words runs, ", which, started && running);
            const bool ended = D::wait_clut(foreground);
            const bool told = ended_with(Event::clut_transfer_complete);
            D::dead_time(0, false);
            b.verdict("it ends with CTCIF, every entry in, ", which,
                      ended && told && table_holds(foreground, 0, 256, [](uint32_t i) { return word(i + 1000u); }));

            // Five entries of three bytes, from an odd address: the alpha
            // the block gives them is not in the manual, and is printed.
            for (uint32_t i = 0; i < 5; ++i) {
                put(b_, i, 24, word(i + 40u));
            }
            volatile uint8_t* bytes = reinterpret_cast<volatile uint8_t*>(b_);
            for (uint32_t i = 15; i > 0; --i) {
                bytes[i] = bytes[i - 1u];
            }
            const Dma2dSource five{.clut_address = at(b_) + 1u, .clut_entries = 5, .clut_format = Dma2dClutColor::rgb888};
            const bool short_one = D::load_clut(five, foreground) && ended_with(Event::clut_transfer_complete);
            bool colours = true;
            for (uint32_t i = 0; i < 5; ++i) {
                colours = colours && ((D::clut_word(static_cast<uint8_t>(i), foreground) ^ word(i + 40u)) & 0x00FF'FFFFu) == 0u;
            }
            say("an entry loaded from RGB888 has alpha ", D::clut_word(0, foreground) >> 24);
            b.verdict("five RGB888 entries, and the sixth on left alone, ", which,
                      short_one && colours && table_holds(foreground, 5, 256, [](uint32_t i) { return word(i + 1000u); }));
        }

        // Each converter through its own table: they differ at every index.
        for (uint32_t i = 0; i < 16; ++i) {
            D::clut_entry(static_cast<uint8_t>(i), 0xFF00'0000u | word(i), true);
            D::clut_entry(static_cast<uint8_t>(i), 0xFF00'0000u | word(i + 256u), false);
        }
        paint(out_);
        put(a_, 0, 8, 0x05);
        put(a_, 1, 8, 0x0B);
        const Dma2dSource indices{.address = at(a_), .format = Color::l8};
        Dma2dSource clear = indices;
        clear.alpha_mode = Dma2dAlpha::replace;
        clear.alpha = 0;
        const bool top = D::blend(indices, indices, {.address = at(out_)}, {2, 1}) && completed() &&
                         landed({0, 2, 32}, {2, 1}, [](uint32_t x, uint32_t) { return 0xFF00'0000u | word(x == 0u ? 5u : 11u); });
        paint(out_);
        const bool under = D::blend(clear, indices, {.address = at(out_)}, {2, 1}) && completed() &&
                           landed({0, 2, 32}, {2, 1}, [](uint32_t x, uint32_t) { return 0xFF00'0000u | word(x == 0u ? 261u : 267u); });
        b.verdict("an opaque pixel shows the foreground's table, a transparent one the background's", top && under);

        // A source that names its table: loaded, then used by the transfer
        // whose registers name it too.
        Dma2dSource named{.address = at(a_), .format = Color::l8, .clut_address = at(a_) + 64u, .clut_entries = 16};
        for (uint32_t i = 0; i < 16; ++i) {
            a_[16u + i] = word(i + 70u);
        }
        paint(out_);
        b.verdict("a source with its table loaded from memory",
                  D::load_clut(named) && D::wait_clut() && ended_with(Event::clut_transfer_complete) &&
                      D::convert(named, {.address = at(out_)}, {2, 1}) && completed() &&
                      landed({0, 2, 32}, {2, 1}, [](uint32_t x, uint32_t) { return word(x == 0u ? 75u : 81u); }));
        b.verdict("and its registers hold where, how many and in what",
                  held(Regs::Cmar::foreground) == named.clut_address &&
                      Regs::Pfccr::cs.in(held(Regs::Pfccr::foreground)) == 15u &&
                      (held(Regs::Pfccr::foreground) & Regs::Pfccr::ccm) == 0u);

        // The verbs write what a source says of its table, each into its own
        // converter, and a load keeps what a transfer has set beside it.
        const Dma2dSource above{.address = at(a_), .format = Color::l4, .alpha_mode = Dma2dAlpha::multiply, .alpha = 0x5A,
                                .clut_address = at(b_) + 4u, .clut_entries = 3};
        const Dma2dSource below{.address = at(a_), .format = Color::l8, .clut_address = at(b_) + 8u, .clut_entries = 7};
        const bool blended = D::blend(above, below, {.address = at(out_)}, {2, 1}) && completed();
        b.verdict("two sources naming a table each: two addresses, two sizes",
                  blended && held(Regs::Cmar::foreground) == at(b_) + 4u && held(Regs::Cmar::background) == at(b_) + 8u &&
                      Regs::Pfccr::cs.in(held(Regs::Pfccr::foreground)) == 2u &&
                      Regs::Pfccr::cs.in(held(Regs::Pfccr::background)) == 6u);
        const uint32_t before = held(Regs::Pfccr::foreground);
        const bool loaded = D::load_clut(named) && D::wait_clut() && ended_with(Event::clut_transfer_complete);
        b.verdict("a load leaves the format and the alpha of the converter's image",
                  loaded && ((before ^ held(Regs::Pfccr::foreground)) & ~(Regs::Pfccr::cs | Regs::Pfccr::ccm)) == 0u);
    }

    // =============================================================================
    // j, o: the errors
    // =============================================================================

    /// The registers of a transfer that would run, then one of them spoilt by
    /// `spoil`, then START: the driver refuses these, so it is done by hand.
    template <typename Spoil>
    static bool spoilt(Dma2dMode mode, Color format, Spoil spoil) {
        fresh();
        paint(out_);
        auto& r = D::regs();
        r.FGMAR = at(a_);
        r.BGMAR = at(b_);
        r.FGPFCCR = static_cast<uint32_t>(format);
        r.OMAR = at(out_);
        r.NLR = Regs::Nlr::pl.of(4) | Regs::Nlr::nl.of(2);
        spoil(r);
        r.CR = Regs::Cr::mode.of(static_cast<uint32_t>(mode)) | Regs::Cr::start;
        const bool idle = D::wait();
        const bool told = wait([] { return D::flag(Event::configuration_error); }, us(10));
        pause(us(10));
        const uint32_t standing = D::flags();
        if (standing != dma2d_event_mask(Event::configuration_error)) {
            say("ISR ", hex(standing));
        }
        return idle && told && standing == dma2d_event_mask(Event::configuration_error) && untouched();
    }

    static void configuration_errors() {
        auto& b = Desk::bench;
        using Mode = Dma2dMode;
        using R = Regs::Block<typename D::Word>;
        b.verdict("no lines", spoilt(Mode::register_to_memory, Color::argb8888, [](R& r) { r.NLR = Regs::Nlr::pl.of(4); }));
        b.verdict("no pixels", spoilt(Mode::register_to_memory, Color::argb8888, [](R& r) { r.NLR = Regs::Nlr::nl.of(2); }));
        b.verdict("an output address of ARGB8888 off a word",
                  spoilt(Mode::register_to_memory, Color::argb8888, [](R& r) { r.OMAR = at(out_) + 2u; }));
        b.verdict("one of RGB565 off a half word", spoilt(Mode::register_to_memory, Color::argb8888, [](R& r) {
                      r.OPFCCR = 2;
                      r.OMAR = at(out_) + 1u;
                  }));
        b.verdict("a foreground address off its pixel, in a copy",
                  spoilt(Mode::memory_to_memory, Color::argb8888, [](R& r) { r.FGMAR = at(a_) + 2u; }));
        b.verdict("a background's, in a blend",
                  spoilt(Mode::memory_to_memory_blend, Color::argb8888, [](R& r) { r.BGMAR = at(b_) + 1u; }));
        b.verdict("an odd line of L4", spoilt(Mode::memory_to_memory_pfc, Color::l4, [](R& r) {
                      r.NLR = Regs::Nlr::pl.of(3) | Regs::Nlr::nl.of(2);
                  }));
        b.verdict("an odd offset of A4",
                  spoilt(Mode::memory_to_memory_pfc, Color::a4, [](R& r) { r.FGOR = 1; }));

        paint(out_);
        b.verdict("a fill after them runs", D::fill({.address = at(out_)}, 0x1111'2222u, {4, 4}) &&
                                                ended_whole() && painted(0x1111'2222u) == 16u);

        // A table's: its address is held to its entries' width too.
        fresh();
        D::clut_entry(0, 0x7777'7777u);
        const bool started = D::load_clut({.clut_address = at(a_) + 2u, .clut_entries = 4});
        b.verdict("a table of words off a word: CEIF, and the table as it was",
                  started && ended_with(Event::configuration_error) && D::clut_word(0) == 0x7777'7777u);
    }
    /// completed(), where the flag of an error before it may stand.
    static bool ended_whole() {
        const bool idle = D::wait();
        const bool flag = wait([] { return D::flag(Event::transfer_complete); }, us(10));
        D::clear(Regs::Isr::all);
        return idle && flag;
    }

    static void bus_error() {
        auto& b = Desk::bench;
        if constexpr (Desk::unreachable == 0u) {
            b.skip("this desk knows no address that nothing answers");
        } else {
            fresh();
            paint(out_);
            b.verdict("a copy from there: TEIF, START low",
                      D::copy({.address = Desk::unreachable}, {.address = at(out_)}, {4, 4}) &&
                          ended_with(Event::transfer_error));
            pause(us(10));
            b.verdict("and no TCIF", !stands(Event::transfer_complete));
            b.verdict("a fill of there: TEIF, START low",
                      D::fill({.address = Desk::unreachable}, 0, {4, 4}) && ended_with(Event::transfer_error));
            b.verdict("a table from there: TEIF, no CTCIF",
                      D::load_clut({.clut_address = Desk::unreachable, .clut_entries = 4}) &&
                          ended_with(Event::transfer_error) && !stands(Event::clut_transfer_complete));
            paint(out_);
            b.verdict("a fill of memory after them runs",
                      D::fill({.address = at(out_)}, 0x3333'4444u, {4, 4}) && completed() && painted(0x3333'4444u) == 16u);
        }
    }

    // =============================================================================
    // k, l: the events
    // =============================================================================

    static void slow_fill() {
        D::dead_time(255, true);
        (void)D::fill({.address = at(out_)}, slow_colour, {16, 64});
    }
    static constexpr uint32_t slow_colour = 0x0BAD'CAFEu;

    /// One event, brought about twice by `cause`.
    static void event(Event e, const char* name, void (*cause)()) {
        auto& b = Desk::bench;
        const uint32_t mask = dma2d_event_mask(e);
        fresh();
        paint(out_);
        D::enable_interrupt();
        cause();
        const bool flag = wait([e] { return D::flag(e); }, us(5000));
        (void)D::wait();
        pause(us(10));
        const bool quiet = entries_ == 0u && D::flag(e) && !D::interrupt(e);

        // The flag already up, its enable alone brings the handler. Every
        // other flag that stands goes with it, and no other enable moves.
        D::interrupt(e, true);
        const bool entered = wait([] { return entries_ != 0u; }, us(10));
        const bool alone = (held(Regs::Cr::reg) >> Regs::Cr::enables_pos & Regs::Isr::all) == mask;
        const bool cleared = D::flags() == 0u;
        const bool first = entries_ == 1u && (seen_ & mask) != 0u;

        seen_ = 0;
        entries_ = 0;
        paint(out_);
        cause();
        const bool again = wait([mask] { return (seen_ & mask) != 0u; }, us(5000));
        (void)D::wait();
        pause(us(10));
        const bool once = entries_ == 1u;

        // Every enable set, then this one taken away.
        for (uint8_t i = 0; i < 6u; ++i) {
            D::interrupt(static_cast<Event>(i), true);
        }
        D::interrupt(e, false);
        const bool off = !D::interrupt(e) && (held(Regs::Cr::reg) >> Regs::Cr::enables_pos & Regs::Isr::all) == (Regs::Isr::all & ~mask);
        D::disable_interrupt();
        if (!(flag && quiet && entered && alone && cleared && first && again && once && off)) {
            say("flag ", flag, ", quiet without its enable ", quiet, ", entered ", entered, ", its enable alone ", alone,
                ", cleared ", cleared, ", first ", first, ", again ", again, ", once ", once, ", off ", off);
        }
        b.verdict("no interrupt without its enable, one with it, the flag cleared: ", name,
                  flag && quiet && entered && alone && cleared && first && again && once && off);
    }

    static void events() {
        auto& b = Desk::bench;
        event(Event::transfer_complete, "TCIF", [] { (void)D::fill({.address = at(out_)}, 1, {4, 4}); });
        event(Event::watermark, "TWIF", [] {
            D::watermark(4);
            (void)D::fill({.address = at(out_)}, 1, {4, 8});
        });
        event(Event::clut_transfer_complete, "CTCIF",
              [] { (void)D::load_clut({.clut_address = at(a_), .clut_entries = 8}); });
        event(Event::configuration_error, "CEIF",
              [] { (void)D::load_clut({.clut_address = at(a_) + 2u, .clut_entries = 8}); });
        event(Event::clut_access_error, "CAEIF", [] {
            D::dead_time(255, true);
            (void)D::load_clut({.clut_address = at(a_), .clut_entries = 256});
            (void)D::clut_word(0);
            (void)D::wait_clut();
        });
        if constexpr (Desk::unreachable != 0u) {
            event(Event::transfer_error, "TEIF",
                  [] { (void)D::copy({.address = Desk::unreachable}, {.address = at(out_)}, {4, 4}); });
        } else {
            b.skip("TEIF: this desk knows no address that nothing answers");
        }

        // Two flags up: a clear takes its own.
        fresh();
        (void)D::load_clut({.clut_address = at(a_), .clut_entries = 4});
        (void)D::wait_clut();
        (void)D::fill({.address = at(out_)}, 1, {4, 4});
        const bool both = wait([] { return stands(Event::transfer_complete) && stands(Event::clut_transfer_complete); }, us(5000));
        D::clear(Event::clut_transfer_complete);
        const bool one = stands(Event::transfer_complete) && !stands(Event::clut_transfer_complete);
        D::clear(dma2d_event_mask(Event::transfer_complete));
        b.verdict("a clear takes the flag it names and no other", both && one && !stands(Event::transfer_complete));
        fresh();
        (void)D::load_clut({.clut_address = at(a_), .clut_entries = 4});
        (void)D::wait_clut();
        (void)D::fill({.address = at(out_)}, 1, {4, 4});
        const bool again = wait([] { return stands(Event::transfer_complete) && stands(Event::clut_transfer_complete); }, us(5000));
        D::clear(~dma2d_event_mask(Event::clut_transfer_complete));
        b.verdict("a clear by a mask leaves the flag out of it", again && D::flags() == dma2d_event_mask(Event::clut_transfer_complete));
        fresh();
        (void)D::fill({.address = at(out_)}, 1, {4, 4});
        (void)wait([] { return D::flag(Event::transfer_complete); }, us(5000));
        D::init();
        b.verdict("init clears what stands", D::flags() == 0u);
    }

    /// 11.3.13: TWIF rises "when the last pixel of the watermark line has
    /// been transferred". Sixteen words a line, 64 lines, and with the dead
    /// time at 255 at least that many cycles from an access to the next.
    static void watermark() {
        auto& b = Desk::bench;
        fresh();
        paint(out_);
        D::watermark(32);
        slow_fill();
        const bool rose = wait([] { return D::flag(Event::watermark); }, us(5000));
        // The state first and two words after it: a count of the lines would
        // race the engine over those that are left. Of these the transfer has
        // 31 to go at the least, an access and its 255 dead cycles each.
        const bool before = D::busy() && !stands(Event::transfer_complete);
        const bool last_of_line = peek(out_[32u * 16u - 1u]) == slow_colour;
        const bool last_of_all = peek(out_[words - 1u]) == slow_colour;
        b.verdict("LW = 32 of 64 lines: TWIF before the end", rose && before);
        // Whether the first line is the watermark's 0 or its 1 the manual
        // does not say: 33 lines are in memory, or 32.
        b.verdict("the 32nd line whole in memory, the buffer not", last_of_line && !last_of_all);
        b.verdict("the transfer ends as any other", completed() && painted(slow_colour) == words);

        fresh();
        D::watermark(200);
        slow_fill();
        (void)D::wait();
        const bool ended = wait([] { return stands(Event::transfer_complete); }, us(10));
        pause(us(10));
        b.verdict("a watermark past the last line never rises", ended && !stands(Event::watermark));
    }

    // =============================================================================
    // m, n: the engine held
    // =============================================================================

    static bool under_way() {
        return wait([] { return peek(out_[0]) == slow_colour; }, us(5000)) && D::busy();
    }

    static void suspend_and_abort() {
        auto& b = Desk::bench;
        fresh();
        paint(out_);
        slow_fill();
        const bool moving = under_way();
        const bool impatient = !D::wait(1);
        D::suspend(true);
        settle();
        const uint32_t there = painted(slow_colour);
        settle();
        const uint32_t still = painted(slow_colour);
        b.verdict("a wait of one look at a running engine says so", impatient);
        b.verdict("suspended in the middle: the memory stands still", moving && there == still && still != 0u && still < words);
        say(still, " words of ", words, " written");
        b.verdict("it reads suspended and busy, with no TCIF",
                  D::suspended() && D::busy() && !stands(Event::transfer_complete));
        D::suspend(false);
        b.verdict("resumed, it ends whole", !D::suspended() && completed() && painted(slow_colour) == words);

        paint(out_);
        slow_fill();
        const bool second = under_way();
        D::suspend(true);
        settle();
        D::abort();
        const bool stopped = D::wait();
        settle();
        const uint32_t left = painted(slow_colour);
        b.verdict("aborted while suspended: START and SUSP low, no flag, the rest of the memory as it was",
                  second && stopped && !D::suspended() && silent() && left != 0u && left < words);

        paint(out_);
        slow_fill();
        const bool third = under_way();
        D::abort();
        const bool gone = D::wait();
        const uint32_t reached = painted(slow_colour);
        settle();
        b.verdict("aborted while it runs: START low, no flag, no pixel after",
                  third && gone && silent() && reached < words && painted(slow_colour) == reached);

        fresh();
        for (uint32_t i = 0; i < 256; ++i) {
            D::clut_entry(static_cast<uint8_t>(i), 0);
            a_[i] = word(i) | 1u;
        }
        D::dead_time(255, true);
        const bool loading = D::load_clut({.clut_address = at(a_), .clut_entries = 256}) && D::clut_busy();
        D::abort();
        const bool ended = D::wait_clut();
        settle();
        b.verdict("a table's load aborted: no flag, the last entry not in",
                  loading && ended && silent() && D::clut_word(255) == 0u);

        // 11.3.12: the same bits hold and end a table's load.
        fresh();
        D::dead_time(255, true);
        const bool again = D::load_clut({.clut_address = at(a_), .clut_entries = 256});
        D::suspend(true);
        settle();
        const bool waiting = D::clut_busy() && D::suspended() && silent();
        pause(us(500));
        const bool stands_still = D::clut_busy() && silent();
        D::suspend(false);
        b.verdict("a table's load suspended stands still, and resumed ends whole",
                  again && waiting && stands_still && D::wait_clut() && ended_with(Event::clut_transfer_complete) &&
                      table_holds(true, 0, 256, [](uint32_t i) { return word(i) | 1u; }));

        // Set on an engine at rest: the manual says when the two bits fall
        // after START has stood (11.5.1), and nothing of this.
        const auto after_rest = [](const char* what) {
            const bool set = (held(Regs::Cr::reg) & (Regs::Cr::abort | Regs::Cr::susp)) != 0u;
            paint(out_);
            const bool ran = D::fill({.address = at(out_)}, slow_colour, {16, 64}) && completed();
            say(what, " set on an engine at rest ", set ? "stays" : "does not stay", "; the next fill ",
                ran && painted(slow_colour) == words ? "is whole" : "does not end whole");
        };
        fresh();
        D::abort();
        after_rest("ABORT");
        fresh();
        D::suspend(true);
        after_rest("SUSP");
        fresh();
        D::suspend(true);
        const bool put = D::load_clut({.clut_address = at(a_), .clut_entries = 4});
        const bool held_back = put && !wait([] { return !D::clut_busy(); }, us(100));
        say("and a table's load after SUSP ", held_back ? "waits for it to be cleared" : "runs");
        D::reset();
    }

    static uint32_t timed_fill(uint8_t dead, bool on) {
        D::dead_time(dead, on);
        (void)D::fill({.address = at(out_)}, slow_colour, {16, 64});
        const uint32_t t0 = Desk::cycles();
        (void)D::wait();
        return Desk::cycles() - t0;
    }
    static void dead_time() {
        auto& b = Desk::bench;
        fresh();
        const uint32_t off = timed_fill(255, false);
        const uint32_t some = timed_fill(32, true);
        const uint32_t most = timed_fill(255, true);
        say("1024 words filled in ", off, " cycles, ", some, " with a dead time of 32, ", most, " with 255");
        // The lines are written one after the other, and 64 of them with
        // nothing between are 1024 words in a row: an AHB burst does not
        // cross a 1 KB boundary (RM0090 10.3.11), so the 4 KB take four accesses at
        // the least, three gaps between them, and a cycle a word.
        b.at_least("with a dead time of 255", most, 1024u + 3u * 255u, "cycles");
        b.verdict("longer than with 32, and that than with the bit off", most > some && some > off);
        // Changed under way: 11.3.15 has it taken at once.
        D::dead_time(255, true);
        (void)D::fill({.address = at(out_)}, slow_colour, {16, 64});
        const uint32_t t0 = Desk::cycles();
        D::dead_time(0, false);
        (void)D::wait();
        b.verdict("switched off under a transfer: the rest goes at full speed", Desk::cycles() - t0 < most);
    }

    // =============================================================================
    // p: the costs
    // =============================================================================

    static void costs() {
        auto& b = Desk::bench;
        fresh();
        constexpr Dma2dArea area{32, 32};
        const Dma2dSource s{.address = at(a_)};
        const Dma2dOutput o{.address = at(out_)};
        const auto time = [&](const char* name, auto start) {
            const uint32_t t0 = Desk::cycles();
            const bool ok = start();
            const uint32_t t1 = Desk::cycles();
            (void)D::wait();
            const uint32_t t2 = Desk::cycles();
            D::clear(Regs::Isr::all);
            say(name, ": started in ", t1 - t0, " cycles, 1024 pixels in ", t2 - t1);
            return ok;
        };
        bool ok = time("fill, ARGB8888", [&] { return D::fill(o, 1, area); });
        ok = time("copy, ARGB8888", [&] { return D::copy(s, o, area); }) && ok;
        ok = time("convert, ARGB8888 to RGB565",
                  [&] { return D::convert(s, {.address = at(out_), .format = Out::rgb565}, area); }) && ok;
        ok = time("blend, ARGB8888", [&] { return D::blend(s, s, o, area); }) && ok;
        b.verdict("the four ran", ok);
    }

    alignas(16) static inline Buffer a_{};
    alignas(16) static inline Buffer b_{};
    alignas(16) static inline Buffer out_{};
    static inline volatile uint32_t seen_ = 0;
    static inline volatile uint32_t entries_ = 0;
};

} // namespace brio
