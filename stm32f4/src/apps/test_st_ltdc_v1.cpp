// test_st_ltdc_v1 (stm32f4) - the suite of ST's LCD-TFT display controller
// (LTDC), version 1, on an STM32F4 that carries it.
//
// The letters, what each judges and why no verdict depends on this chip are
// test/st/ltdc_v1_suite.hpp; the driver under test is brio/st/ltdc_v1.hpp
// through this family's table (brio/stm32f4/ltdc.hpp). This file states the
// pixel clock, the second master that loads the memory (the DMA2D filling the
// same SRAM), the address nothing answers and the vectors; the clock, the
// counter and the console are the family's desk (test/st/desk_stm32f4.hpp).
//
// The suite's letters want no wire and no glass: the generator scans a panel
// that is not there, out of the chip's own SRAM. PLLSAI gives a pixel clock
// of 6 MHz from the crystal the core runs from.
//
// ON THE 32F429IDISCOVERY TWO LETTERS MORE, for what only a whole display
// shows: the pads, the panel and the external memory. The panel is a
// 240 x 320 TFT behind an ILI9341, whose own registers are reached over SPI5
// with no way back; it answers with one signal, its tearing-effect output on
// PD11.
//   x  the panel in its RGB mode follows the controller's frames; the frame
//      buffers in the external SDRAM, one layer and two, with the DMA2D
//      filling the same memory: no underrun
//   y  eight colour bars and a moving block, for a person to look at
//
// The address nothing answers is the core-coupled memory's, which the bus
// matrix does not reach (RM0090 2.1, RM0386 2.1).
//
// build: boards = f429zi,f469ni
// build: monitor_speed = 115200

#include <stdint.h>

#include "../../../test/st/desk_stm32f4.hpp"
#include "stm32f4/dma2d.hpp"
#include "stm32f4/ltdc.hpp"
#include "../../../test/st/ltdc_v1_suite.hpp"
#if defined(STM32F429xx)
#include "stm32f4/fmc.hpp"
#include "stm32f4/spi.hpp"
#include "util/test_wait.hpp"
#endif

namespace {

using namespace brio;

struct Desk : Stm32f4Desk {
    using Chip = Stm32f4Ltdc;

    static constexpr uint32_t pixel_hz = 6'000'000;
    static constexpr LcdClockConfig pixel_pll = lcd_clock_config_for(8'000'000u, pixel_hz, 4);
    static_assert(pixel_pll.pll.n != 0u);
    static bool pixel_clock() {
        // Once: the PLL is stopped to be set again.
        static const bool up = Ltdc::pixel_clock(pixel_pll);
        return up && Ltdc::pixel_clock(8'000'000u) == pixel_hz;
    }

    static uint32_t address(const volatile void* at) {
        return static_cast<uint32_t>(reinterpret_cast<uintptr_t>(at));
    }
    static constexpr uint32_t unreachable = 0x1000'0000;
    static constexpr bool sees = false;

    static constexpr bool loads = true;
    static bool load() {
        static uint32_t scratch[2048];
        return Dma2d::fill({.address = address(scratch), .line_offset = 0, .format = Dma2dOutputColor::argb8888}, 0,
                           {.pixels = 64, .lines = 32}) &&
               Dma2d::wait();
    }
};

using Suite = LtdcV1Suite<Desk>;

#if defined(STM32F429xx)

// =============================================================================
// The 32F429IDISCOVERY's display
// =============================================================================

struct Ruler {
    static uint32_t now() { return Desk::cycles(); }
    static constexpr uint32_t hz() { return Desk::Clock::hz; }
};

template <typename... Args>
void say(Args... args) {
    print(Desk::Console{}, "  ", args..., crlf);
}

// ---- the external memory: 8 MB of SDRAM on FMC bank 2 ----------------------------

using Sdram = FmcSdram<2>;

/// The board's memory: 4096
/// rows x 256 columns x 4 internal banks x 16 bits.
constexpr SdramConfig sdram_geometry{.columns = SdramColumns::eight,
                                     .rows = SdramRows::twelve,
                                     .width = SdramWidth::bits16,
                                     .internal_banks = SdramInternalBanks::four,
                                     .cas = SdramCas::three,
                                     .write_protect = false,
                                     .clock = SdramClock::hclk_div2,
                                     .read_burst = true,
                                     .read_pipe = SdramPipe::none};

constexpr SdramTiming sdram_timing{.load_mode_to_active = 2,
                                   .exit_self_refresh = 7,
                                   .self_refresh = 4,
                                   .row_cycle = 6,
                                   .write_recovery = 2,
                                   .row_precharge = 2,
                                   .row_to_column = 2};

constexpr uint32_t sdram_hz = sdram_clock_hz(Desk::Clock::hz, sdram_geometry.clock);
constexpr uint32_t sdram_refresh =
    sdram_refresh_count(sdram_hz, 64'000u, 4096u);

constexpr SdramInit sdram_boot{.power_up_us = 100,
                               .refresh_cycles = 8,
                               .mode_register = sdram_mode_register(SdramCas::three),
                               .refresh_count = static_cast<uint16_t>(sdram_refresh),
                               .both_banks = false};

/// The memory's pads, per port, exactly as the schematic wires them.
void claim_sdram_pads() {
    constexpr PinConfig cfg{
        .pull = PinPull::up, .open_drain = false, .speed = PinSpeed::very_high};
    Port<'B'>::configure_mask((1u << 5) | (1u << 6), PinMode::alternate, cfg, PinFunction::af12);
    Port<'C'>::configure_mask(1u << 0, PinMode::alternate, cfg, PinFunction::af12);
    Port<'D'>::configure_mask((1u << 0) | (1u << 1) | (1u << 8) | (1u << 9) | (1u << 10) |
                                  (1u << 14) | (1u << 15),
                              PinMode::alternate, cfg, PinFunction::af12);
    Port<'E'>::configure_mask((1u << 0) | (1u << 1) | 0xFF80u, PinMode::alternate, cfg,
                              PinFunction::af12);
    Port<'F'>::configure_mask(0x003Fu | (1u << 11) | 0xF000u, PinMode::alternate, cfg,
                              PinFunction::af12);
    Port<'G'>::configure_mask((1u << 0) | (1u << 1) | (1u << 4) | (1u << 5) | (1u << 8) |
                                  (1u << 15),
                              PinMode::alternate, cfg, PinFunction::af12);
}

// ---- the panel ------------------------------------------------------------------------

constexpr uint16_t panel_width = 240;
constexpr uint16_t panel_height = 320;

/// The timings ST's board support states for this panel.
constexpr LtdcTiming panel_timing{.hsync = 10, .hbp = 20, .width = panel_width, .hfp = 10,
                                  .vsync = 2, .vbp = 2, .height = panel_height, .vfp = 4};
constexpr uint32_t frame_period_us =
    static_cast<uint32_t>(static_cast<uint64_t>(ltdc_frame_pixels(panel_timing)) * 1'000'000u / Desk::pixel_hz);
constexpr uint16_t blanking_line = 2 + 2 + panel_height;

using PanelBus = Spi<5>;
using LcdCs = Pin<'C', 2>;
using LcdDcx = Pin<'D', 13>;
using LcdTe = Pin<'D', 11>;
using GyroCs = Pin<'C', 1>;   // the other device on SPI5, left alone

/// The display's pads, split by alternate function: four of the
/// twenty-two carry their LTDC signal on AF9 and the rest on AF14
/// (DS10693 table 12).
void claim_panel_pads() {
    constexpr PinConfig cfg{.pull = PinPull::none, .open_drain = false, .speed = PinSpeed::high};
    Port<'A'>::configure_mask((1u << 3) | (1u << 4) | (1u << 6) | (1u << 11) | (1u << 12),
                              PinMode::alternate, cfg, PinFunction::af14);
    Port<'B'>::configure_mask((1u << 8) | (1u << 9) | (1u << 10) | (1u << 11), PinMode::alternate,
                              cfg, PinFunction::af14);
    Port<'C'>::configure_mask((1u << 6) | (1u << 7) | (1u << 10), PinMode::alternate, cfg,
                              PinFunction::af14);
    Port<'D'>::configure_mask((1u << 3) | (1u << 6), PinMode::alternate, cfg, PinFunction::af14);
    Port<'F'>::configure_mask(1u << 10, PinMode::alternate, cfg, PinFunction::af14);
    Port<'G'>::configure_mask((1u << 6) | (1u << 7) | (1u << 11), PinMode::alternate, cfg,
                              PinFunction::af14);
    Port<'B'>::configure_mask((1u << 0) | (1u << 1), PinMode::alternate, cfg, PinFunction::af9);
    Port<'G'>::configure_mask((1u << 10) | (1u << 12), PinMode::alternate, cfg, PinFunction::af9);
}

/// ST's initialization sequence for this panel, as its board support writes
/// it: a command, how many parameters, the parameters. 0xB0 and 0xF6 are the
/// two that make it take its pixels from the parallel bus.
constexpr uint8_t panel_setup[] = {
    0xCA, 3, 0xC3, 0x08, 0x50,
    0xCF, 3, 0x00, 0xC1, 0x30,
    0xED, 4, 0x64, 0x03, 0x12, 0x81,
    0xE8, 3, 0x85, 0x00, 0x78,
    0xCB, 5, 0x39, 0x2C, 0x00, 0x34, 0x02,
    0xF7, 1, 0x20,
    0xEA, 2, 0x00, 0x00,
    0xB1, 2, 0x00, 0x1B,
    0xB6, 2, 0x0A, 0xA2,
    0xC0, 1, 0x10,
    0xC1, 1, 0x10,
    0xC5, 2, 0x45, 0x15,
    0xC7, 1, 0x90,
    0x36, 1, 0xC8,
    0xF2, 1, 0x00,
    0xB0, 1, 0xC2,
    0xB6, 4, 0x0A, 0xA7, 0x27, 0x04,
    0x2A, 4, 0x00, 0x00, 0x00, 0xEF,
    0x2B, 4, 0x00, 0x00, 0x01, 0x3F,
    0xF6, 3, 0x01, 0x00, 0x06,
    0x2C, 0,
};

constexpr uint8_t panel_gamma[] = {
    0x26, 1, 0x01,
    0xE0, 15, 0x0F, 0x29, 0x24, 0x0C, 0x0E, 0x09, 0x4E, 0x78, 0x3C, 0x09, 0x13, 0x05, 0x17,
    0x11, 0x00,
    0xE1, 15, 0x00, 0x16, 0x1B, 0x04, 0x11, 0x07, 0x31, 0x33, 0x42, 0x05, 0x0C, 0x0A, 0x28,
    0x2F, 0x0F,
};

/// One byte out on the single line, waited to its last edge: 2.8 us at
/// 90 MHz / 32. The panel cannot answer, so a time-out has nobody to tell;
/// its tearing-effect output is the judge.
void panel_byte(uint8_t v) {
    PanelBus::data(v);
    (void)wait_until<Ruler>([] { return PanelBus::tx_empty(); }, 100);
    (void)wait_until<Ruler>([] { return !PanelBus::busy(); }, 100);
}
/// The command with the command/data pad low, its parameters with it high.
void panel_write(uint8_t command, const uint8_t* params = nullptr, uint8_t count = 0) {
    LcdDcx::clear();
    LcdCs::clear();
    panel_byte(command);
    LcdDcx::set();
    for (uint8_t i = 0; i < count; ++i) {
        panel_byte(params[i]);
    }
    LcdCs::set();
}
void panel_table(const uint8_t* table, uint32_t length) {
    for (uint32_t i = 0; i < length; i += 2u + table[i + 1u]) {
        panel_write(table[i], &table[i + 2u], table[i + 1u]);
    }
}

// ---- the picture ----------------------------------------------------------------------

constexpr uint32_t one_at = Sdram::base;
constexpr uint32_t two_at = Sdram::base + 0x0010'0000u;
constexpr uint32_t scratch_at = Sdram::base + 0x0040'0000u;

bool paint(uint32_t at, uint32_t argb, uint16_t w, uint16_t h, uint16_t offset, Dma2dOutputColor format) {
    return Dma2d::fill({.address = at, .line_offset = offset, .format = format}, argb, {.pixels = w, .lines = h}) &&
           Dma2d::wait();
}

LtdcLayerConfig whole(uint32_t at, LtdcPixelFormat format) {
    LtdcLayerConfig c{};
    c.window = {0, 0, panel_width, panel_height};
    c.format = format;
    c.framebuffer = at;
    return c;
}

/// The memory, the pads, the panel and one 16-bit layer over the whole
/// glass. No layer is enabled over a memory that did not come up: a read of
/// it never ends (ES0206 2.3.3).
bool display() {
    static bool up = false;
    if (!up) {
        claim_sdram_pads();
        up = Sdram::initialize(Desk::clock, sdram_geometry, sdram_timing, sdram_boot);
    }
    if (!up || !Desk::pixel_clock()) {
        return false;
    }
    Ltdc::reset();
    Dma2d::init();
    claim_panel_pads();
    if (!paint(one_at, 0, panel_width, panel_height, 0, Dma2dOutputColor::rgb565) || !Ltdc::timing(panel_timing) ||
        !LtdcLayer<1>::configure(whole(one_at, LtdcPixelFormat::rgb565), panel_timing)) {
        return false;
    }
    LtdcLayer<1>::enable();
    Ltdc::reload(LtdcReload::immediate);
    (void)Ltdc::line_interrupt(blanking_line);
    for (const LtdcEvent e : {LtdcEvent::line, LtdcEvent::fifo_underrun, LtdcEvent::transfer_error}) {
        Ltdc::interrupt(e, true);   // the flags; no vector is open
    }
    Ltdc::enable();

    GyroCs::output(true);
    LcdCs::output(true);
    LcdDcx::output(true);
    LcdTe::input(PinPull::down);
    Pin<'F', 7>::function(PinFunction::af5, {.speed = PinSpeed::high});
    Pin<'F', 9>::function(PinFunction::af5, {.speed = PinSpeed::high});
    PanelBus::bus_clock(true);
    if (!PanelBus::configure(SpiConfig{.role = SpiRole::host,
                                       .mode = SpiMode::mode0,
                                       .clock = SpiClock::div32,
                                       .nss = SpiNss::software,
                                       .direction = SpiDirection::half_duplex_out})) {
        return false;
    }
    PanelBus::enable();
    panel_table(panel_setup, sizeof panel_setup);
    spin_us<Ruler>(200'000);
    panel_table(panel_gamma, sizeof panel_gamma);
    panel_write(0x11);   // sleep out
    spin_us<Ruler>(200'000);
    panel_write(0x29);   // display on
    panel_write(0x2C);   // memory write, where the sequence ends
    return true;
}

bool next_frame() {
    Ltdc::clear(LtdcEvent::line);
    return wait_until<Ruler>([] { return Ltdc::flag(LtdcEvent::line); }, 3u * frame_period_us);
}

/// Sixty frames, alone or with the DMA2D filling the same memory; whether
/// the controller was served throughout.
bool served(bool loaded) {
    (void)next_frame();
    (void)next_frame();   // the reload's own frame is half of each picture
    Ltdc::clear(ltdc_error_events);
    const uint32_t t0 = Desk::cycles();
    uint32_t frames = 0;
    uint32_t fills = 0;
    Ltdc::clear(LtdcEvent::line);
    while (frames < 60u && Desk::cycles() - t0 < us_cycles<Ruler>(90u * frame_period_us)) {
        if (loaded) {
            fills += paint(scratch_at, 0xFF20'4060u, 256, 32, 0, Dma2dOutputColor::argb8888) ? 1u : 0u;
        }
        if (Ltdc::flag(LtdcEvent::line)) {
            Ltdc::clear(LtdcEvent::line);
            ++frames;
        }
    }
    if (loaded) {
        const uint32_t micros = (Desk::cycles() - t0) / (Desk::Clock::hz / 1'000'000u);
        say("the DMA2D wrote ", static_cast<uint32_t>(static_cast<uint64_t>(fills) * 256u * 32u * 4u / micros),
            " MB/s beside the picture");
    }
    return frames == 60u && (!loaded || fills != 0u) && (Ltdc::flags() & ltdc_error_events) == 0u;
}

void whole_display() {
    auto& b = Desk::bench;
    if (!display()) {
        b.verdict("the memory, the pixel clock and the panel's bus come up", false);
        return;
    }
    const uint8_t blanking_only = 0;
    panel_write(0x35, &blanking_only, 1);   // tearing effect on
    spin_us<Ruler>(50'000);
    uint32_t rises = 0;
    bool high = LcdTe::read();
    const uint32_t t0 = Desk::cycles();
    while (Desk::cycles() - t0 < us_cycles<Ruler>(30u * frame_period_us)) {
        const bool now = LcdTe::read();
        rises += now && !high ? 1u : 0u;
        high = now;
    }
    panel_write(0x34);
    // Thirty periods of the panel's frame hold thirty edges, one less or one
    // more by where the count begins and ends.
    b.within("tearing-effect pulses of the panel in thirty of the controller's frames", rises, 29, 31);

    b.verdict("one layer of 16 bits a pixel out of the SDRAM: served", served(false) && served(true));
    const bool painted = paint(one_at, 0xFF20'2060u, panel_width, panel_height, 0, Dma2dOutputColor::argb8888) &&
                         paint(two_at, 0x80C8'2828u, panel_width, panel_height, 0, Dma2dOutputColor::argb8888);
    (void)LtdcLayer<1>::configure(whole(one_at, LtdcPixelFormat::argb8888), panel_timing);
    LtdcLayer<1>::enable();
    Ltdc::reload(LtdcReload::immediate);
    b.verdict("one of 32", painted && served(false) && served(true));
    (void)LtdcLayer<2>::configure(whole(two_at, LtdcPixelFormat::argb8888), panel_timing);
    LtdcLayer<2>::enable();
    Ltdc::reload(LtdcReload::immediate);
    b.verdict("two of 32, blended", served(false) && served(true));
    Ltdc::reset();
}

void for_the_eye() {
    auto& b = Desk::bench;
    if (!display()) {
        b.verdict("the memory, the pixel clock and the panel's bus come up", false);
        return;
    }
    constexpr uint16_t bar = panel_width / 8u;
    constexpr uint16_t strip = panel_height - 40u;
    bool ok = true;
    for (uint32_t i = 0; i < 8u; ++i) {
        const uint32_t colour = argb8888(255, (i & 4u) != 0u ? 255 : 0, (i & 2u) != 0u ? 255 : 0, (i & 1u) != 0u ? 255 : 0);
        ok = ok && paint(one_at + 2u * i * bar, colour, bar, strip, panel_width - bar, Dma2dOutputColor::rgb565);
    }
    (void)next_frame();
    Ltdc::clear(ltdc_error_events);
    for (uint32_t step = 0; ok && step < 200u; ++step) {
        const uint32_t x = step % (panel_width - 32u);
        ok = next_frame() && paint(one_at + 2u * strip * panel_width, 0, panel_width, 40, 0, Dma2dOutputColor::rgb565) &&
             paint(one_at + 2u * (strip * panel_width + x), argb8888(255, 255, 200, 0), 32, 32, panel_width - 32u,
                   Dma2dOutputColor::rgb565);
    }
    b.verdict("a block repainted in each of 200 frames, no underrun", ok && (Ltdc::flags() & ltdc_error_events) == 0u);
    say("TO LOOK AT, judged by nobody here: black, blue, green, cyan, red, magenta, yellow");
    say("and white bars from the left, and under them a yellow block that went right");
}

#endif

} // namespace

#if defined(STM32F469xx)
extern "C" void USART3_IRQHandler() { (void)Desk::Console::isr(); }
#else
extern "C" void USART1_IRQHandler() { (void)Desk::Console::isr(); }
#endif
extern "C" void SysTick_Handler() { brio::Ticker::tick(); }
extern "C" void LTDC_IRQHandler() { Suite::isr(); }
extern "C" void LTDC_ER_IRQHandler() { Suite::error_isr(); }

int main() {
    Desk::begin("test_st_ltdc_v1 - ST's LTDC, version 1, on an STM32F4");
    brio::Dma2d::init();
    Suite::letters();
#if defined(STM32F429xx)
    Desk::bench.letter('x', "the panel, and frame buffers in the SDRAM", &whole_display);
    Desk::bench.letter('y', "colour bars, for a person to look at", &for_the_eye);
#endif
    Desk::serve();
}
