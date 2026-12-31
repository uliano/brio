/*
 * ltdc_v1.hpp
 *
 * ST's LCD-TFT display controller (LTDC), version 1 - the peripheral that
 * turns a rectangle of memory into a parallel RGB panel signal. A program
 * brings it up once (the pixel clock, the panel's timings, a layer over a
 * frame buffer, a reload, the enable) and from then on draws by writing
 * the frame buffer; the controller fetches it every frame with no CPU
 * work.
 *
 *  LtdcTiming        a panel's synchronous timings in the panel's own
 *                    words (four horizontal numbers, four vertical,
 *                    four polarities), and the accumulated arithmetic
 *                    16.4.1 asks for;
 *  LtdcV1<Chip>      the block: the bus gate and the reset that puts
 *                    all three clock domains back, the timing
 *                    registers, the background colour, the dithering,
 *                    the shadow-reload discipline, the four events over
 *                    two vectors, and the position counter that is the
 *                    only thing a program can watch a frame with;
 *  LtdcV1Layer<Chip, 1|2>
 *                    one layer: the window inside the active area, the
 *                    pixel format, the framebuffer address, length and
 *                    pitch, the constant alpha and the two blending
 *                    factors, the colour key, the default colour and
 *                    the CLUT;
 *  LtdcFramebuffer<Pixel>
 *                    a rectangle of memory as a typed surface - the
 *                    pixel type is the beat, and the CPU writes it and
 *                    does not read it.
 *
 * A program never writes the two class names. It includes its family's
 * ltdc.hpp, which binds them to the chip's table as `Ltdc` and
 * `LtdcLayer<1|2>` and adds the one verb that is the chip's, the pixel
 * clock's (docs/st/ltdc_v1.md has a panel line by line):
 *
 *   using Panel = brio::Ltdc;
 *   Panel::pixel_clock(pll);                   // the family's: a PLL solved at compile time
 *   Panel::timing(qvga);                       // SSCR/BPCR/AWCR/TWCR
 *   brio::LtdcLayer<1>::configure(layer, qvga);   // window, format, buffer
 *   brio::LtdcLayer<1>::enable();
 *   Panel::reload(brio::LtdcReload::immediate);
 *   Panel::enable();
 *
 * with the pads handed over and the frame buffer's memory up before it.
 *
 * Section numbers are RM0090 Rev 22's, whose chapter 16 is the block. What
 * was measured is in docs/st/ltdc_v1.md, with the chip it was measured on.
 *
 * Who calls what, and from where. The configuring verbs - timing(),
 * background(), dither(), the layer's configure() and its field verbs -
 * are setup verbs, main() or an active object's handler, one context at a
 * time: each is a read-modify-write of a register with no set/clear twin,
 * or a few whole writes. wait_reload() spins, bounded, for a pending
 * reload. Nothing here masks interrupts. isr() is the body of the
 * program's handler for each of the two vectors, given the mask of the
 * events that vector serves; flags(), clear() and isr() are single
 * accesses and legal from a handler. A layer's frame buffer belongs to the
 * controller for as long as the layer is enabled: it is fetched every
 * frame, so the memory must stay valid and in place until the layer is
 * disabled and a reload has taken that. LtdcFramebuffer's writes are plain
 * stores into it, safe from any context.
 *
 * Three clock domains, and the bus stalls. 16.3.2: the layer's control,
 * address and length registers are on HCLK, the interrupt and reload
 * registers on the bus clock, and everything else on the pixel clock - and
 * an access to a register of the pixel clock's domain stalls the bus for
 * six or seven bus clocks plus five pixel clocks. At a 6 MHz pixel clock
 * that is most of a microsecond, which is why nothing here polls a register
 * of that domain in a loop without saying so. With no pixel clock running
 * those registers hold nothing: bring it up first.
 *
 * The shadow registers are the model. Every layer register but the CLUT
 * is shadowed (16.4.1): a write goes into a shadow that the active
 * register takes either at once (SRCR.IMR) or at the next vertical
 * blanking (SRCR.VBR), and until then a read returns the active value
 * and not what was written. So a layer register is never read to be
 * changed: every verb writes its register whole, and LxCR, whose enable,
 * colour table and colour key have verbs of their own, is composed in a
 * word of RAM a layer. Both reload bits are set by
 * software and cleared by hardware, which is what `reload_pending()`
 * watches - and a read issued straight after the reload store races the
 * reload across the clock domains, which is why `reload()` spends one
 * access of the pixel-clock domain on its caller's behalf.
 *
 * What the pads are is not in this file. Twenty-eight signals at most -
 * eight bits per channel plus HSYNC, VSYNC, DE and CLK - and which pad
 * carries which, and how many bits of each channel a board really wires,
 * is a data sheet's table and a schematic. A panel narrower than 24 bits
 * takes the most significant bits of each channel (16.3.3), so an 18-bit
 * panel is wired to R[7:2], G[7:2] and B[7:2] and the controller is still
 * programmed in 24 bits: the layer's pixel format says what is in memory,
 * never what is on the wire.
 *
 * What this file does not do is drive a panel's own controller. A TFT
 * module usually has a controller of its own that must be told to take
 * an RGB interface at all, and that conversation happens over some
 * other bus - SPI or I2C - before a single pixel is fetched. That is
 * the board's business and the application's, not this driver's.
 */

#pragma once

#include <stdint.h>

#include <concepts>

#include "st/regs/ltdc_v1.hpp"
#include "util/register.hpp"

namespace brio {

// =============================================================================
// Pixels
// =============================================================================
//
// The packers for the frame buffer's formats, as plain arithmetic with no
// register in sight: a pixel is a number, and which number it is depends
// only on the format. They compile for a chip with no controller too.

/// 0xAARRGGBB, the internal format everything in the tier converts to.
constexpr uint32_t argb8888(uint8_t a, uint8_t r, uint8_t g, uint8_t b) {
    return (static_cast<uint32_t>(a) << 24) | (static_cast<uint32_t>(r) << 16) |
           (static_cast<uint32_t>(g) << 8) | b;
}

/// 0xRRGGBB in the low three bytes: the 24-bit format, which occupies
/// THREE bytes in memory and not four (16.4.2, table 90).
constexpr uint32_t rgb888(uint8_t r, uint8_t g, uint8_t b) {
    return (static_cast<uint32_t>(r) << 16) | (static_cast<uint32_t>(g) << 8) | b;
}

/// 5-6-5 in sixteen bits, the top bits of each channel kept.
constexpr uint16_t rgb565(uint8_t r, uint8_t g, uint8_t b) {
    return static_cast<uint16_t>(((static_cast<uint16_t>(r) & 0xF8u) << 8) |
                                 ((static_cast<uint16_t>(g) & 0xFCu) << 3) | (b >> 3));
}

/// 1-5-5-5: one bit of alpha, five of each channel.
constexpr uint16_t argb1555(bool opaque, uint8_t r, uint8_t g, uint8_t b) {
    return static_cast<uint16_t>((opaque ? 0x8000u : 0u) |
                                 ((static_cast<uint16_t>(r) & 0xF8u) << 7) |
                                 ((static_cast<uint16_t>(g) & 0xF8u) << 2) | (b >> 3));
}

/// 4-4-4-4: the top nibble of each of the four channels.
constexpr uint16_t argb4444(uint8_t a, uint8_t r, uint8_t g, uint8_t b) {
    return static_cast<uint16_t>(((static_cast<uint16_t>(a) & 0xF0u) << 8) |
                                 ((static_cast<uint16_t>(r) & 0xF0u) << 4) |
                                 (static_cast<uint16_t>(g) & 0xF0u) | (b >> 4));
}

// =============================================================================
// The layer's vocabulary (16.4.2, 16.7.18)
// =============================================================================

/// LTDC_LxPFCR.PF - what is in the FRAME BUFFER. The controller expands
/// every one of them to its internal ARGB8888 by replicating the most
/// significant bits into the least (16.4.2), so a 5-bit channel of
/// 0b11111 really is full scale and not 248/255.
enum class LtdcPixelFormat : uint8_t {
    argb8888 = 0,
    rgb888 = 1,
    rgb565 = 2,
    argb1555 = 3,
    argb4444 = 4,
    l8 = 5,    ///< an index into the layer's CLUT
    al44 = 6,  ///< 4 bits of alpha, 4 of index
    al88 = 7,  ///< 8 bits of alpha, 8 of index
};

/// How many bytes one pixel of a format occupies in memory (table 90).
/// RGB888 is the awkward one: three bytes, so a line of it is not
/// word-aligned unless the width is a multiple of four.
constexpr uint8_t ltdc_bytes_per_pixel(LtdcPixelFormat f) {
    switch (f) {
        case LtdcPixelFormat::argb8888: return 4;
        case LtdcPixelFormat::rgb888: return 3;
        case LtdcPixelFormat::l8:
        case LtdcPixelFormat::al44: return 1;
        default: return 2;
    }
}

/// Whether a format is an INDEX and therefore wants a CLUT loaded
/// (16.4.2). AL44's sixteen entries sit at the replicated addresses
/// `ltdc_al44_clut_address()` gives.
constexpr bool ltdc_format_indexed(LtdcPixelFormat f) {
    return f == LtdcPixelFormat::l8 || f == LtdcPixelFormat::al44 ||
           f == LtdcPixelFormat::al88;
}

/// Where entry `index` of an AL44 layer's CLUT must be written: the
/// 4-bit luminance replicated to eight bits, so entry 1 is at 0x11 and
/// entry 15 at 0xFF (16.4.2). L8 and AL88 use the index itself.
constexpr uint8_t ltdc_al44_clut_address(uint8_t index) {
    return static_cast<uint8_t>((index & 0x0Fu) * 0x11u);
}

/// LTDC_LxBFCR.BF1 - what the CURRENT layer's colour is multiplied by.
/// Only two of the eight codes are legal (16.7.21).
enum class LtdcBlend1 : uint8_t {
    constant_alpha = 4,
    pixel_alpha_x_constant = 6,
};

/// LTDC_LxBFCR.BF2 - what the layers UNDER it are multiplied by. The
/// two codes are the complements of BF1's two, and the reset value is
/// the second (0x0607: BF1 = 6, BF2 = 7).
enum class LtdcBlend2 : uint8_t {
    one_minus_constant_alpha = 5,
    one_minus_pixel_alpha_x_constant = 7,
};

/// The blending 16.7.21 performs, in the units the registers hold:
/// BC = BF1 x C + BF2 x Cs, with the constant alpha divided by 255 by
/// the hardware and the division rounded DOWN. This is the model a test
/// judges the silicon against, and the arithmetic an application does
/// when it wants to know what a colour will look like.
constexpr uint8_t ltdc_blend_channel(LtdcBlend1 bf1, LtdcBlend2 bf2, uint8_t constant_alpha,
                                     uint8_t pixel_alpha, uint8_t layer, uint8_t below) {
    const uint32_t f1 = (bf1 == LtdcBlend1::constant_alpha)
                            ? constant_alpha
                            : (static_cast<uint32_t>(pixel_alpha) * constant_alpha) / 255u;
    const uint32_t f2 = (bf2 == LtdcBlend2::one_minus_constant_alpha)
                            ? (255u - constant_alpha)
                            : (255u - (static_cast<uint32_t>(pixel_alpha) * constant_alpha) / 255u);
    return static_cast<uint8_t>((f1 * layer + f2 * below) / 255u);
}

/// A rectangle inside the ACTIVE display area, in pixels from its top
/// left corner. The back porches the register wants added are the
/// block's own and this struct does not carry them.
struct LtdcWindow {
    uint16_t x = 0;
    uint16_t y = 0;
    uint16_t width = 0;
    uint16_t height = 0;
};

/// Everything one layer needs to show a rectangle of memory.
struct LtdcLayerConfig {
    LtdcWindow window{};
    LtdcPixelFormat format = LtdcPixelFormat::rgb565;
    /// The address of the pixel at the window's top left corner.
    uint32_t framebuffer = 0;
    /// The distance in BYTES from the start of one line of the frame
    /// buffer to the start of the next. Zero means "the window's own
    /// width", which is the usual case; a layer that shows part of a
    /// wider image states the wider pitch.
    uint16_t pitch = 0;
    /// LxCACR, divided by 255 by the hardware. 255 is opaque.
    uint8_t constant_alpha = 255;
    LtdcBlend1 blend_source = LtdcBlend1::pixel_alpha_x_constant;
    LtdcBlend2 blend_below = LtdcBlend2::one_minus_pixel_alpha_x_constant;
    /// LxDCCR, shown outside the window and while the layer is disabled.
    /// Transparent black by default, which is what keeps a disabled
    /// layer invisible (16.4.2).
    uint32_t default_colour = 0;
    /// LxCKCR + LxCR.COLKEN: a pixel matching this RGB after the format
    /// conversion becomes fully transparent.
    bool colour_key = false;
    uint32_t colour_key_rgb = 0;
    /// LxCR.CLUTEN, meaningful for the three indexed formats alone.
    bool clut = false;
};

// =============================================================================
// The panel's timings (16.4.1)
// =============================================================================

/// LTDC_GCR's four polarity bits. The reset value of all four is
/// "active low" for the three synchronisation signals and "not
/// inverted" for the clock.
enum class LtdcPolarity : uint8_t { active_low = 0, active_high = 1 };

/// PCPOL: whether the panel latches on the pixel clock as the
/// controller makes it, or on its inverse.
enum class LtdcClockEdge : uint8_t { direct = 0, inverted = 1 };

/// A panel's timings AS THE PANEL'S DATA SHEET STATES THEM - four
/// horizontal numbers and four vertical ones, each a count of pixels or
/// of lines, none of them accumulated and none of them off by one. The
/// accumulation and the minus ones that SSCR, BPCR, AWCR and TWCR want
/// are this file's arithmetic and not the caller's.
struct LtdcTiming {
    uint16_t hsync = 0;          ///< the synchronisation pulse, in pixel clocks
    uint16_t hbp = 0;            ///< the back porch after it
    uint16_t width = 0;          ///< the active area
    uint16_t hfp = 0;            ///< the front porch before the next pulse
    uint16_t vsync = 0;          ///< the same four, in lines
    uint16_t vbp = 0;
    uint16_t height = 0;
    uint16_t vfp = 0;
    LtdcPolarity hsync_polarity = LtdcPolarity::active_low;
    LtdcPolarity vsync_polarity = LtdcPolarity::active_low;
    LtdcPolarity de_polarity = LtdcPolarity::active_low;
    LtdcClockEdge clock_edge = LtdcClockEdge::direct;
};

/// The four accumulated numbers the registers really hold, before the
/// minus one each field carries.
constexpr uint16_t ltdc_total_width(const LtdcTiming& t) {
    return static_cast<uint16_t>(t.hsync + t.hbp + t.width + t.hfp);
}
constexpr uint16_t ltdc_total_height(const LtdcTiming& t) {
    return static_cast<uint16_t>(t.vsync + t.vbp + t.height + t.vfp);
}

/// How many pixel clocks one whole frame costs - the active area plus
/// every porch and both synchronisation pulses. This, and not the
/// visible size, is what divides the pixel clock into a frame rate.
constexpr uint32_t ltdc_frame_pixels(const LtdcTiming& t) {
    return static_cast<uint32_t>(ltdc_total_width(t)) * ltdc_total_height(t);
}

/// The frame rate in MILLIHERTZ, so that 65.331 Hz is an integer and
/// not a float this framework does not use. Zero when the timing is
/// empty.
constexpr uint32_t ltdc_frame_rate_mhz(uint32_t pixel_hz, const LtdcTiming& t) {
    const uint32_t pixels = ltdc_frame_pixels(t);
    if (pixels == 0u) {
        return 0u;
    }
    return static_cast<uint32_t>((static_cast<uint64_t>(pixel_hz) * 1000u) / pixels);
}

/// How many bytes a second one layer of `format` at this timing FETCHES
/// out of whatever memory holds it - the number that decides whether a
/// framebuffer can live where it is put. The active area alone is
/// fetched; the porches cost the panel time and the memory nothing.
constexpr uint32_t ltdc_fetch_bytes_per_second(uint32_t pixel_hz, const LtdcTiming& t,
                                               LtdcPixelFormat format) {
    const uint32_t per_frame =
        static_cast<uint32_t>(t.width) * t.height * ltdc_bytes_per_pixel(format);
    return static_cast<uint32_t>(
        (static_cast<uint64_t>(per_frame) * ltdc_frame_rate_mhz(pixel_hz, t)) / 1000u);
}

/// Every field of the four timing registers has a width and every one
/// of them holds one less than the count, so a zero is not a legal
/// count anywhere: SSCR, BPCR, AWCR and TWCR are 12 bits horizontal and
/// 11 bits vertical, and 16.4.1 caps the active area at 1024x768.
constexpr bool ltdc_timing_valid(const LtdcTiming& t) {
    if (t.hsync == 0u || t.vsync == 0u || t.width == 0u || t.height == 0u) {
        return false;
    }
    if (t.width > 1024u || t.height > 768u) {
        return false;   // 16.4.1: "only up to 1024x768 is supported"
    }
    if (ltdc_total_width(t) > 4096u || ltdc_total_height(t) > 2048u) {
        return false;   // the accumulated fields are 12 and 11 bits
    }
    return true;
}

/// Whether a window fits the active area a timing describes. The
/// registers take an accumulated position and would happily hold one
/// past the last visible pixel, where nothing is displayed and the
/// FIFO is fetched all the same.
constexpr bool ltdc_window_valid(const LtdcWindow& w, const LtdcTiming& t) {
    if (w.width == 0u || w.height == 0u) {
        return false;
    }
    return (static_cast<uint32_t>(w.x) + w.width <= t.width) &&
           (static_cast<uint32_t>(w.y) + w.height <= t.height);
}

/// LTDC_LxCFBLR.CFBLL: the line length in bytes PLUS THREE (16.7.23),
/// which is the chapter's own formula and not a rounding of ours.
constexpr uint16_t ltdc_line_length(uint16_t pixels, LtdcPixelFormat format) {
    return static_cast<uint16_t>(pixels * ltdc_bytes_per_pixel(format) + 3u);
}

/// What a layer configuration must satisfy before it reaches a
/// register: a window inside the active area, a pitch at least as wide
/// as the window, both length fields inside their 13 bits, the line
/// count inside its 11, and a CLUT asked for only where the format is
/// an index.
constexpr bool ltdc_layer_config_valid(const LtdcLayerConfig& c, const LtdcTiming& t) {
    if (!ltdc_window_valid(c.window, t)) {
        return false;
    }
    const uint8_t bpp = ltdc_bytes_per_pixel(c.format);
    const uint32_t line = static_cast<uint32_t>(c.window.width) * bpp;
    const uint32_t pitch = (c.pitch != 0u) ? c.pitch : line;
    if (pitch < line || pitch > 0x1FFFu || line + 3u > 0x1FFFu) {
        return false;
    }
    if (c.window.height > 0x7FFu) {
        return false;
    }
    if (c.clut && !ltdc_format_indexed(c.format)) {
        return false;
    }
    return true;
}

// =============================================================================
// A framebuffer as a type
// =============================================================================

/// A rectangle of memory seen as pixels of one type: the base address,
/// the width and the height, and the pitch when the surface is a window
/// on something wider. `Pixel` is the ELEMENT the memory holds -
/// uint16_t for the 16-bit formats, uint32_t for ARGB8888, uint8_t for
/// the indexed ones - and it is the beat every access is made in, which
/// on an external memory is the difference between a fast surface and a
/// slow one.
///
/// EVERY ACCESS HERE IS A WRITE. A frame buffer usually lives in an
/// external memory, which a CPU may be slow or, by a chip's errata,
/// unsafe to read back from (the family's page says); the readers of a
/// frame buffer are the display controller and the accelerator, masters
/// of their own. `line()` hands out a pointer for the caller who knows
/// what it is doing; nothing here reads a pixel back.
template <typename Pixel>
struct LtdcFramebuffer {
    volatile Pixel* base = nullptr;
    uint16_t width = 0;
    uint16_t height = 0;
    /// Pixels from the start of one line to the start of the next; zero
    /// means the surface is exactly `width` wide.
    uint16_t pitch = 0;

    constexpr uint16_t stride() const { return pitch != 0u ? pitch : width; }
    constexpr uint32_t pitch_bytes() const {
        return static_cast<uint32_t>(stride()) * sizeof(Pixel);
    }
    constexpr uint32_t line_bytes() const {
        return static_cast<uint32_t>(width) * sizeof(Pixel);
    }
    constexpr uint32_t bytes() const { return pitch_bytes() * height; }
    /// Where the surface starts, as the number a layer's LxCFBAR takes.
    uint32_t address() const { return static_cast<uint32_t>(reinterpret_cast<uintptr_t>(base)); }

    volatile Pixel* line(uint16_t y) const { return base + static_cast<uint32_t>(y) * stride(); }

    /// One pixel, silently dropped when it falls outside the surface -
    /// a drawing routine clips at the edges rather than scribbling into
    /// the next line, which on a shared memory is somebody else's data.
    void write(uint16_t x, uint16_t y, Pixel value) const {
        if (x >= width || y >= height) {
            return;
        }
        line(y)[x] = value;
    }

    void fill(Pixel value) const {
        for (uint16_t y = 0; y < height; ++y) {
            volatile Pixel* row = line(y);
            for (uint16_t x = 0; x < width; ++x) {
                row[x] = value;
            }
        }
    }

    /// A rectangle, clipped to the surface.
    void fill_rect(uint16_t x, uint16_t y, uint16_t w, uint16_t h, Pixel value) const {
        if (x >= width || y >= height) {
            return;
        }
        const uint16_t x_end = (static_cast<uint32_t>(x) + w > width) ? width
                                                                     : static_cast<uint16_t>(x + w);
        const uint16_t y_end = (static_cast<uint32_t>(y) + h > height)
                                   ? height
                                   : static_cast<uint16_t>(y + h);
        for (uint16_t row_y = y; row_y < y_end; ++row_y) {
            volatile Pixel* row = line(row_y);
            for (uint16_t col = x; col < x_end; ++col) {
                row[col] = value;
            }
        }
    }
};

// =============================================================================
// The block
// =============================================================================

/// The four events of 16.5, as the BIT NUMBER they share in all three
/// of LTDC_IER, LTDC_ISR and LTDC_ICR - the enable, the flag and the
/// write-one clear of one event sit at the same position in the three
/// registers, which is why one enumeration serves all of them.
enum class LtdcEvent : uint8_t {
    line = 0,              ///< the programmed line was reached
    /// A pixel was asked of an empty layer FIFO - PER PIXEL, not per
    /// line and not per frame (measured: 33194 interrupts in three
    /// frames over a starved layer; docs/st/ltdc_v1.md). Arm its
    /// interrupt over a picture that is known good; watch its FLAG over
    /// one that is not.
    fifo_underrun = 1,
    transfer_error = 2,    ///< an AHB error while fetching
    register_reload = 3,   ///< the shadow registers were taken
};

constexpr uint32_t ltdc_event_mask(LtdcEvent e) { return 1UL << static_cast<uint8_t>(e); }

/// WHICH OF THE FOUR EACH VECTOR CARRIES (figure 85). The four flags
/// live in ONE register, so a handler that cleared everything standing
/// would clear the other vector's event too - and the other vector may
/// not even be enabled, in which case the flag is what a program reads
/// instead of taking. These two masks are what a handler passes to
/// `Ltdc::isr()` so that it takes its own pair and leaves the rest.
inline constexpr uint32_t ltdc_global_events =
    ltdc_event_mask(LtdcEvent::line) | ltdc_event_mask(LtdcEvent::register_reload);
inline constexpr uint32_t ltdc_error_events =
    ltdc_event_mask(LtdcEvent::fifo_underrun) | ltdc_event_mask(LtdcEvent::transfer_error);

/// SRCR's two bits (16.7.6). Both are set by software and cleared by
/// HARDWARE when the reload happens, and there is no way to withdraw
/// one.
enum class LtdcReload : uint8_t {
    immediate = 0,          ///< SRCR.IMR
    vertical_blanking = 1,  ///< SRCR.VBR, at the first line after the active area
};

/// Where the timing generator is now, out of LTDC_CPSR. The counters
/// span the WHOLE frame, porches included, so x runs to the total width
/// and y to the total height - not to the visible size.
struct LtdcPosition {
    uint16_t x = 0;
    uint16_t y = 0;
};

/// LTDC_CDSR, the four signals as the controller is driving them THIS
/// instant. Each bit reads 1 when its signal is in its ACTIVE state,
/// whatever polarity GCR gives it, which is why the reset value is
/// 0x0F with nothing enabled.
struct LtdcDisplayStatus {
    bool hsync = false;
    bool vsync = false;
    bool horizontal_data_enable = false;
    bool vertical_data_enable = false;
};

// =============================================================================
// What a chip owes
// =============================================================================

/**
 * The chip's table for this block (brio/st/chip.hpp says what a table is):
 * one controller, or none on a part that has no display interface. How the
 * pixel clock is made is the chip's own and not here: its header adds the
 * verb to the names a program uses.
 */
template <typename C>
concept LtdcV1Chip = requires(bool on) {
    /// Whether the part carries the block; false refuses every use of the
    /// driver when it is compiled.
    { C::present } -> std::convertible_to<bool>;
    /// The registers under the chip's word.
    typename C::Word;
    { C::regs() } -> std::same_as<LtdcV1Regs::Block<typename C::Word>&>;
    /// The two interrupt lines (16.5) - the line event's and the reload's,
    /// the underrun's and the transfer error's - and the interrupt
    /// controller's verbs.
    typename C::Irq;
    { C::irq() } -> std::same_as<typename C::Irq>;
    { C::error_irq() } -> std::same_as<typename C::Irq>;
    C::Interrupts::enable(C::irq());
    C::Interrupts::disable(C::irq());
    /// The bus clock's gate, and the block's reset line pulsed with the gate
    /// open.
    C::clock(on);
    { C::clock() } -> std::same_as<bool>;
    C::reset();
};

template <LtdcV1Chip C>
class LtdcV1 {
    static_assert(C::present,
                  "brio Ltdc: this device has no LCD-TFT controller (it is on the parts with a "
                  "display interface alone; ltdc_present() is what a program asks)");

public:
    using Regs = LtdcV1Regs;
    using Word = typename C::Word;

    LtdcV1() = delete;

    /// TWO vectors (16.5, figure 85): the line and the register reload
    /// come out of the global one, the FIFO underrun and the transfer
    /// error out of the error one. A program that wants all four binds
    /// both and calls the same ISR body from each.
    static constexpr typename C::Irq irq_line = C::irq();
    static constexpr typename C::Irq error_irq_line = C::error_irq();

    static constexpr uint8_t layers = Regs::layers;

    static Regs::Block<Word>& regs() { return C::regs(); }

    // ---- the gate and the reset (16.3.2) --------------------------------------------

    /// The bus clock's gate, closed at reset. Every configuring verb here
    /// opens it first.
    static void clock(bool on) { C::clock(on); }
    static bool clock() { return C::clock(); }

    /// Every register back to its reset value, the gate left open: the one
    /// reset line takes all three clock domains (16.3.2).
    static void reset() {
        C::reset();
        for (uint32_t& word : control_) {
            word = 0u;
        }
    }

    static void enable_interrupt() { C::Interrupts::enable(irq_line); }
    static void disable_interrupt() { C::Interrupts::disable(irq_line); }
    static void enable_error_interrupt() { C::Interrupts::enable(error_irq_line); }
    static void disable_error_interrupt() { C::Interrupts::disable(error_irq_line); }

    // ---- the timings (16.4.1, 16.7.1 .. 16.7.5) ------------------------------------

    /// SSCR, BPCR, AWCR and TWCR from a panel's own numbers, plus GCR's
    /// four polarity bits. The accumulation and the minus one each
    /// field carries are done here; the caller states the panel's data
    /// sheet. Refuses an illegal timing and writes nothing when it
    /// does.
    ///
    /// 16.4.1: with the controller disabled the generator is held at
    /// the last pixel before the vertical synchronisation and the FIFOs
    /// are flushed, so a timing changed with LTDCEN clear costs no
    /// half-drawn frame.
    static bool timing(const LtdcTiming& t) {
        if (!ltdc_timing_valid(t)) {
            return false;
        }
        clock(true);
        auto& r = regs();
        r.SSCR = Regs::Sscr::hsw.of(t.hsync - 1u) |
                 Regs::Sscr::vsh.of(t.vsync - 1u);
        r.BPCR = Regs::Bpcr::ahbp.of(t.hsync + t.hbp - 1u) |
                 Regs::Bpcr::avbp.of(t.vsync + t.vbp - 1u);
        r.AWCR = Regs::Awcr::aaw.of(t.hsync + t.hbp + t.width - 1u) |
                 Regs::Awcr::aah.of(t.vsync + t.vbp + t.height - 1u);
        r.TWCR = Regs::Twcr::totalw.of(ltdc_total_width(t) - 1u) |
                 Regs::Twcr::totalh.of(ltdc_total_height(t) - 1u);
        const uint32_t polarity =
            ((t.hsync_polarity == LtdcPolarity::active_high) ? Regs::Gcr::hspol : 0u) |
            ((t.vsync_polarity == LtdcPolarity::active_high) ? Regs::Gcr::vspol : 0u) |
            ((t.de_polarity == LtdcPolarity::active_high) ? Regs::Gcr::depol : 0u) |
            ((t.clock_edge == LtdcClockEdge::inverted) ? Regs::Gcr::pcpol : 0u);
        r.GCR = (r.GCR & ~(Regs::Gcr::hspol | Regs::Gcr::vspol | Regs::Gcr::depol | Regs::Gcr::pcpol)) |
                polarity;
        return true;
    }

    /// The four registers back as the panel's own numbers - the
    /// accumulation undone, so what comes out is what went in.
    static LtdcTiming timing() {
        clock(true);
        auto& r = regs();
        const uint16_t hsync = static_cast<uint16_t>(Regs::Sscr::hsw.in(r.SSCR) + 1u);
        const uint16_t vsync = static_cast<uint16_t>(Regs::Sscr::vsh.in(r.SSCR) + 1u);
        const uint16_t ahbp = static_cast<uint16_t>(Regs::Bpcr::ahbp.in(r.BPCR) + 1u);
        const uint16_t avbp = static_cast<uint16_t>(Regs::Bpcr::avbp.in(r.BPCR) + 1u);
        const uint16_t aaw = static_cast<uint16_t>(Regs::Awcr::aaw.in(r.AWCR) + 1u);
        const uint16_t aah = static_cast<uint16_t>(Regs::Awcr::aah.in(r.AWCR) + 1u);
        const uint16_t total_w = static_cast<uint16_t>(Regs::Twcr::totalw.in(r.TWCR) + 1u);
        const uint16_t total_h = static_cast<uint16_t>(Regs::Twcr::totalh.in(r.TWCR) + 1u);
        const uint32_t g = r.GCR;
        return LtdcTiming{
            hsync,
            static_cast<uint16_t>(ahbp - hsync),
            static_cast<uint16_t>(aaw - ahbp),
            static_cast<uint16_t>(total_w - aaw),
            vsync,
            static_cast<uint16_t>(avbp - vsync),
            static_cast<uint16_t>(aah - avbp),
            static_cast<uint16_t>(total_h - aah),
            (g & Regs::Gcr::hspol) != 0u ? LtdcPolarity::active_high : LtdcPolarity::active_low,
            (g & Regs::Gcr::vspol) != 0u ? LtdcPolarity::active_high : LtdcPolarity::active_low,
            (g & Regs::Gcr::depol) != 0u ? LtdcPolarity::active_high : LtdcPolarity::active_low,
            (g & Regs::Gcr::pcpol) != 0u ? LtdcClockEdge::inverted : LtdcClockEdge::direct};
    }

    /// The accumulated back porches the LAYER registers are counted
    /// from (16.7.15, 16.7.16): the first visible pixel of a line is
    /// AHBP + 1 and the first visible line is AVBP + 1.
    static uint16_t horizontal_back_porch() {
        clock(true);
        return static_cast<uint16_t>(Regs::Bpcr::ahbp.in(regs().BPCR));
    }
    static uint16_t vertical_back_porch() {
        clock(true);
        return static_cast<uint16_t>(Regs::Bpcr::avbp.in(regs().BPCR));
    }

    // ---- the global control register (16.7.5) --------------------------------------

    /// GCR.LTDCEN. Everything else is configured first - the pixel
    /// clock, the timings, the layers and their reload; this is what
    /// starts the timing generator. A setup verb; it does not wait.
    static void enable() {
        clock(true);
        regs().GCR |= Regs::Gcr::ltdcen;
    }
    static void disable() {
        clock(true);
        regs().GCR &= ~Regs::Gcr::ltdcen;
    }
    static bool enabled() {
        clock(true);
        return (regs().GCR & Regs::Gcr::ltdcen) != 0u;
    }

    /// BCCR's colour, shown where no layer covers the active area.
    static void background(uint8_t r, uint8_t g, uint8_t b) {
        clock(true);
        regs().BCCR = Regs::Bccr::red.of(r) |
                      Regs::Bccr::green.of(g) |
                      Regs::Bccr::blue.of(b);
    }
    static uint32_t background() {
        clock(true);
        return regs().BCCR & 0x00FF'FFFFu;
    }

    /// GCR.DEN: the pseudo-random dithering of 16.4.1, which rounds a
    /// 24-bit colour onto a narrower panel with a different error every
    /// frame. It may be switched on and off while the controller runs.
    static void dither(bool on) {
        clock(true);
        if (on) {
            regs().GCR |= Regs::Gcr::den;
        } else {
            regs().GCR &= ~Regs::Gcr::den;
        }
    }
    static bool dither() {
        clock(true);
        return (regs().GCR & Regs::Gcr::den) != 0u;
    }

    /// GCR's DRW/DGW/DBW - how many bits of pseudo-random value the
    /// silicon adds per channel. THEY ARE READ-ONLY (16.7.5: "these
    /// bits return the dither red bits"), so there is no setter: the
    /// width is a property of the block and the chapter's two bits per
    /// channel is what it returns.
    static uint8_t dither_red_width() {
        clock(true);
        return static_cast<uint8_t>(Regs::Gcr::drw.in(regs().GCR));
    }
    static uint8_t dither_green_width() {
        clock(true);
        return static_cast<uint8_t>(Regs::Gcr::dgw.in(regs().GCR));
    }
    static uint8_t dither_blue_width() {
        clock(true);
        return static_cast<uint8_t>(Regs::Gcr::dbw.in(regs().GCR));
    }

    // ---- the shadow registers (16.4.1, 16.7.6) -------------------------------------

    /// Ask for the layer registers written since the last reload to be
    /// taken - at once, or at the beginning of the first line after the
    /// active display area. The bit is cleared by hardware when the
    /// reload happens and CANNOT be withdrawn, so a program that asks
    /// for a vertical-blanking reload has committed to it.
    ///
    /// A READ ISSUED STRAIGHT AFTER THIS STORE RACES THE RELOAD, so
    /// this verb spends one access of the pixel-clock domain to cover
    /// it. The reload crosses into that domain and a read already on
    /// its way there answers the PRE-RELOAD value (measured, eight
    /// times out of eight; docs/st/ltdc_v1.md), while one access of
    /// any register of it - five LCD_CLK periods of stall by 16.3.2 -
    /// is longer than the crossing. So the read of GCR below is what
    /// makes a caller's own read back the reloaded value; it costs
    /// that stall, once per picture change.
    static void reload(LtdcReload when) {
        clock(true);
        regs().SRCR = (when == LtdcReload::immediate) ? Regs::Srcr::imr.mask : Regs::Srcr::vbr.mask;
        touch(regs().GCR);
    }

    /// Whether a reload asked for has not happened yet.
    static bool reload_pending() {
        clock(true);
        return (regs().SRCR & (Regs::Srcr::imr | Regs::Srcr::vbr)) != 0u;
    }

    /// Spin until no reload is pending. False on a time-out, which with
    /// a vertical-blanking reload means the controller is not running -
    /// a disabled controller never reaches a vertical blanking and the
    /// bit would stand forever.
    static bool wait_reload(uint32_t spins = 2'000'000u) {
        clock(true);
        for (uint32_t i = 0; i < spins; ++i) {
            if (!reload_pending()) {
                touch(regs().GCR);   // the late slot, as reload() spends it
                return true;
            }
        }
        return false;
    }

    // ---- the events (16.5, 16.7.8 .. 16.7.11) --------------------------------------

    /// LTDC_LIPCR: the line whose start raises the line event, counted
    /// in the TOTAL frame and not in the active area - so a program
    /// that wants the event at the end of the visible area programs
    /// AVBP + height, and one that wants it at the start of a frame
    /// programs 0.
    static bool line_interrupt(uint16_t line) {
        if (line > 0x7FFu) {
            return false;
        }
        clock(true);
        regs().LIPCR = Regs::Lipcr::lipos.of(line);
        return true;
    }
    static uint16_t line_interrupt() {
        clock(true);
        return static_cast<uint16_t>(Regs::Lipcr::lipos.in(regs().LIPCR));
    }

    static void interrupt(LtdcEvent e, bool on) {
        clock(true);
        if (on) {
            regs().IER |= ltdc_event_mask(e);
        } else {
            regs().IER &= ~ltdc_event_mask(e);
        }
    }
    static bool interrupt(LtdcEvent e) {
        clock(true);
        return (regs().IER & ltdc_event_mask(e)) != 0u;
    }

    /// ARM AN EVENT TO SEE ITS FLAG. 16.7.9 describes ISR as four status
    /// bits and does not name IER, but a FIFO underrun that really
    /// happened was measured to leave ISR clear with FUIE clear
    /// (docs/st/ltdc_v1.md). So a program that WATCHES a status instead of
    /// taking an interrupt still sets the enable; only the vector is
    /// optional.
    static bool flag(LtdcEvent e) {
        clock(true);
        return (regs().ISR & ltdc_event_mask(e)) != 0u;
    }

    /// Every flag at once, as a mask of `ltdc_event_mask()` bits - one
    /// read of a register of the bus clock's domain instead of four. The same rule
    /// as `flag()`: only an armed event has one.
    static uint32_t flags() {
        clock(true);
        return regs().ISR & 0x0Fu;
    }

    static void clear(LtdcEvent e) {
        clock(true);
        regs().ICR = ltdc_event_mask(e);
    }
    static void clear(uint32_t mask) {
        clock(true);
        regs().ICR = mask & 0x0Fu;
    }

    /// The ISR body for either vector: of the flags standing, the ones
    /// in `handled` are cleared and handed back. `handled` is what makes
    /// one body serve both vectors - `ltdc_global_events` on one,
    /// `ltdc_error_events` on the other - and it matters because THE
    /// FOUR FLAGS SHARE ONE REGISTER: a body that took all four would
    /// clear the other vector's event, and would clear a FIFO underrun
    /// out from under a program that watches the flag instead of arming
    /// its interrupt.
    [[gnu::always_inline]] static uint32_t isr(uint32_t handled = 0x0Fu) {
        const uint32_t standing = regs().ISR & handled & 0x0Fu;
        if (standing != 0u) {
            regs().ICR = standing;
        }
        return standing;
    }

    // ---- what the generator is doing (16.7.12, 16.7.13) ----------------------------

    /// LTDC_CPSR, the pixel and line the generator is on. It is a
    /// register of the PIXEL CLOCK domain, so a read of it stalls the
    /// bus for the seven bus clocks plus five pixel clocks of 16.3.2 -
    /// which at a slow pixel clock is most of the cost of a polling
    /// loop.
    static LtdcPosition position() {
        clock(true);
        const uint32_t v = regs().CPSR;
        return LtdcPosition{static_cast<uint16_t>(Regs::Cpsr::cxpos.in(v)),
                            static_cast<uint16_t>(Regs::Cpsr::cypos.in(v))};
    }

    /// LTDC_CDSR: each of the four signals as it stands NOW, 1 meaning
    /// active whatever polarity GCR gives it.
    static LtdcDisplayStatus display_status() {
        clock(true);
        const uint32_t v = regs().CDSR;
        return LtdcDisplayStatus{(v & Regs::Cdsr::hsyncs) != 0u, (v & Regs::Cdsr::vsyncs) != 0u,
                                 (v & Regs::Cdsr::hdes) != 0u, (v & Regs::Cdsr::vdes) != 0u};
    }

private:
    template <LtdcV1Chip Chip, uint8_t n>
    friend class LtdcV1Layer;

    /// The last word written into each layer's LxCR, in force or waiting
    /// for a reload: LtdcV1Layer changes it here and writes it whole.
    static inline uint32_t control_[layers] = {};
};

// =============================================================================
// One layer (16.4.2, 16.7.14 .. 16.7.25)
// =============================================================================

/// Layer 1 is the bottom one and layer 2 the top: the order is fixed by
/// the silicon and blending always happens, even for a layer that is
/// disabled - which is why a disabled layer's blending factors are left
/// at their reset value and its default colour at transparent black
/// (16.4.2).
template <LtdcV1Chip C, uint8_t layer>
class LtdcV1Layer {
    static_assert(layer == 1u || layer == 2u,
                  "brio LtdcLayer: this controller has two layers, 1 (the bottom) and 2 (the top)");
    static_assert(C::present, "brio LtdcLayer: this device has no LCD-TFT controller");

    using Ltdc = LtdcV1<C>;

public:
    using Regs = LtdcV1Regs;
    using Word = typename C::Word;

    LtdcV1Layer() = delete;

    static Regs::Layer<Word>& regs() { return C::regs().layer[layer - 1u]; }

    // ---- the window (16.7.15, 16.7.16) ---------------------------------------------

    /// The layer's rectangle inside the active area. The registers hold
    /// ACCUMULATED positions - the first visible pixel of a line is
    /// AHBP + 1 - and this reads the block's own back porches to do
    /// that arithmetic, so a window is stated in the picture's
    /// coordinates and never in the timing generator's.
    static void window(const LtdcWindow& w) {
        Ltdc::clock(true);
        const uint16_t h0 = static_cast<uint16_t>(Ltdc::horizontal_back_porch() + 1u + w.x);
        const uint16_t v0 = static_cast<uint16_t>(Ltdc::vertical_back_porch() + 1u + w.y);
        regs().WHPCR = Regs::LxWhpcr::stop.of(h0 + w.width - 1u) |
                       Regs::LxWhpcr::start.of(h0);
        regs().WVPCR = Regs::LxWvpcr::stop.of(v0 + w.height - 1u) |
                       Regs::LxWvpcr::start.of(v0);
    }

    /// The window back in the picture's coordinates, the back porches
    /// subtracted again.
    static LtdcWindow window() {
        Ltdc::clock(true);
        const uint16_t hbp = static_cast<uint16_t>(Ltdc::horizontal_back_porch() + 1u);
        const uint16_t vbp = static_cast<uint16_t>(Ltdc::vertical_back_porch() + 1u);
        const uint32_t h = regs().WHPCR;
        const uint32_t v = regs().WVPCR;
        const uint16_t h0 = static_cast<uint16_t>(Regs::LxWhpcr::start.in(h));
        const uint16_t h1 = static_cast<uint16_t>(Regs::LxWhpcr::stop.in(h));
        const uint16_t v0 = static_cast<uint16_t>(Regs::LxWvpcr::start.in(v));
        const uint16_t v1 = static_cast<uint16_t>(Regs::LxWvpcr::stop.in(v));
        return LtdcWindow{static_cast<uint16_t>(h0 - hbp), static_cast<uint16_t>(v0 - vbp),
                          static_cast<uint16_t>(h1 + 1u - h0),
                          static_cast<uint16_t>(v1 + 1u - v0)};
    }

    // ---- the frame buffer (16.7.18, 16.7.22 .. 16.7.24) ----------------------------

    static void pixel_format(LtdcPixelFormat f) {
        Ltdc::clock(true);
        regs().PFCR = static_cast<uint32_t>(f);
    }
    static LtdcPixelFormat pixel_format() {
        Ltdc::clock(true);
        return static_cast<LtdcPixelFormat>(regs().PFCR & Regs::LxPfcr::pf);
    }

    /// LxCFBAR: the address of the pixel at the window's top left.
    static void framebuffer(uint32_t address) {
        Ltdc::clock(true);
        regs().CFBAR = address;
    }
    static uint32_t framebuffer() {
        Ltdc::clock(true);
        return regs().CFBAR;
    }

    /// LxCFBLR's two fields: how many bytes of each line are fetched
    /// (the chapter's own "+ 3") and how many bytes it is from the
    /// start of one line to the start of the next. Both are 13 bits and
    /// a value past that is refused.
    static bool buffer_line(uint16_t line_bytes, uint16_t pitch_bytes) {
        if (line_bytes + 3u > 0x1FFFu || pitch_bytes > 0x1FFFu || pitch_bytes < line_bytes) {
            return false;
        }
        Ltdc::clock(true);
        regs().CFBLR = Regs::LxCfblr::cfbp.of(pitch_bytes) |
                       Regs::LxCfblr::cfbll.of(line_bytes + 3u);
        return true;
    }

    /// LxCFBLNR: how many lines are fetched. Fewer than the window's
    /// height raises the FIFO underrun; more is fetched and discarded
    /// (16.4.2).
    static bool buffer_lines(uint16_t lines) {
        if (lines > 0x7FFu) {
            return false;
        }
        Ltdc::clock(true);
        regs().CFBLNR = Regs::LxCfblnr::cfblnbr.of(lines);
        return true;
    }
    static uint16_t buffer_lines() {
        Ltdc::clock(true);
        return static_cast<uint16_t>(Regs::LxCfblnr::cfblnbr.in(regs().CFBLNR));
    }

    // ---- blending, keying, the default colour (16.7.17, 16.7.19 .. 16.7.21) --------

    /// LxCACR, divided by 255 by the hardware.
    static void constant_alpha(uint8_t alpha) {
        Ltdc::clock(true);
        regs().CACR = alpha;
    }
    static uint8_t constant_alpha() {
        Ltdc::clock(true);
        return static_cast<uint8_t>(regs().CACR & Regs::LxCacr::consta);
    }

    /// LxBFCR's two factors. Only two codes of eight are legal in each
    /// field and the enumerations spell exactly those, so there is
    /// nothing here to refuse.
    static void blending(LtdcBlend1 source, LtdcBlend2 below) {
        Ltdc::clock(true);
        regs().BFCR = Regs::LxBfcr::bf1.of(static_cast<uint32_t>(source)) |
                      Regs::LxBfcr::bf2.of(static_cast<uint32_t>(below));
    }

    /// LxDCCR, an ARGB8888 word: what is shown outside the window and
    /// while the layer is disabled.
    static void default_colour(uint32_t argb) {
        Ltdc::clock(true);
        regs().DCCR = argb;
    }
    static uint32_t default_colour() {
        Ltdc::clock(true);
        return regs().DCCR;
    }

    /// LxCKCR + LxCR.COLKEN: a pixel whose RGB matches becomes fully
    /// transparent, alpha included, after the format conversion and
    /// before the blending.
    static void colour_key(uint32_t rgb) {
        Ltdc::clock(true);
        regs().CKCR = rgb & 0x00FF'FFFFu;
    }
    static uint32_t colour_key() {
        Ltdc::clock(true);
        return regs().CKCR & 0x00FF'FFFFu;
    }
    static void colour_keying(bool on) { control(Regs::LxCr::colken, on); }

    // ---- the CLUT (16.4.2, 16.7.25) ------------------------------------------------

    /// One entry of the layer's colour table. LxCLUTWR is WRITE-ONLY
    /// and it is the ONE layer register that is not shadowed (16.4.1),
    /// so an entry takes effect the moment it is written and no reload
    /// carries it - which is why 16.6 says the CLUT is the one thing
    /// that may not be changed on the fly, and why a program loads it
    /// before it enables the layer.
    ///
    /// For an AL44 layer the address is the 4-bit index replicated to
    /// eight bits: `ltdc_al44_clut_address()`.
    static void clut_entry(uint8_t address, uint8_t r, uint8_t g, uint8_t b) {
        Ltdc::clock(true);
        regs().CLUTWR = Regs::LxClutwr::clutadd.of(address) |
                        Regs::LxClutwr::red.of(r) |
                        Regs::LxClutwr::green.of(g) |
                        Regs::LxClutwr::blue.of(b);
    }

    /// LxCR.CLUTEN; the reading verb answers the value in force.
    static void clut(bool on) { control(Regs::LxCr::cluten, on); }
    static bool clut() {
        Ltdc::clock(true);
        return (regs().CR & Regs::LxCr::cluten) != 0u;
    }

    // ---- the enable (16.7.14) ------------------------------------------------------

    /// LxCR.LEN, in force at the next reload. enable(), disable(), clut()
    /// and colour_keying() each move one bit of what configure() or the
    /// verb before it left, whether a reload came in between or not;
    /// enabled() answers the value in force.
    static void enable() { control(Regs::LxCr::len, true); }
    static void disable() { control(Regs::LxCr::len, false); }
    static bool enabled() {
        Ltdc::clock(true);
        return (regs().CR & Regs::LxCr::len) != 0u;
    }

    // ---- the whole layer at once ---------------------------------------------------

    /// Every register of the layer from one description, in 16.6's
    /// order, with the layer left disabled and no reload asked for: the
    /// caller enables it and reloads when the whole picture is ready,
    /// which is what makes a two-layer change atomic.
    ///
    /// The timing is taken as an argument because the window's legality
    /// is a question about the ACTIVE AREA, and reading it back out of
    /// the registers would make a refusal depend on what a previous
    /// stage left there. Refuses and writes nothing.
    static bool configure(const LtdcLayerConfig& c, const LtdcTiming& t) {
        if (!ltdc_layer_config_valid(c, t)) {
            return false;
        }
        Ltdc::clock(true);
        const uint8_t bpp = ltdc_bytes_per_pixel(c.format);
        const uint16_t line = static_cast<uint16_t>(c.window.width * bpp);
        const uint16_t pitch = (c.pitch != 0u) ? c.pitch : line;
        window(c.window);
        pixel_format(c.format);
        framebuffer(c.framebuffer);
        if (!buffer_line(line, pitch) || !buffer_lines(c.window.height)) {
            return false;
        }
        constant_alpha(c.constant_alpha);
        blending(c.blend_source, c.blend_below);
        default_colour(c.default_colour);
        colour_key(c.colour_key_rgb);
        uint32_t& word = Ltdc::control_[layer - 1u];
        word = (c.colour_key ? Regs::LxCr::colken : 0u) | (c.clut ? Regs::LxCr::cluten : 0u);
        regs().CR = word;
        return true;
    }

private:
    /// One bit of LxCR, in the word of RAM and from there whole into the
    /// register: a read of LxCR would give the value in force and lose what
    /// waits for its reload (16.4.1).
    static void control(uint32_t bit, bool on) {
        Ltdc::clock(true);
        uint32_t& word = Ltdc::control_[layer - 1u];
        word = on ? (word | bit) : (word & ~bit);
        regs().CR = word;
    }
};

} // namespace brio
