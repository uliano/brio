// test_st_dsi_v1 (stm32f4) - the suite of ST's DSI Host, version 1, on the
// STM32F4 that carries it.
//
// The letters, what each judges and why no verdict depends on this chip are
// test/st/dsi_v1_suite.hpp; the driver under test is brio/st/dsi_v1.hpp
// through this family's table (brio/stm32f4/dsi.hpp). This file states the
// link, the LTDC that feeds it out of the external memory, the panel's own
// waits, its tearing effect pin and the vectors; the clock, the counter and
// the console are the family's desk (test/st/desk_stm32f4.hpp).
//
// No wire is needed: THE PANEL IS THE BOARD'S, the 800 x 480 module of the
// 32F469IDISCOVERY on the host's two lanes, whose controller can be read
// over the link it is written through. Its reset is PH7; its tearing effect
// comes in on PJ2, to the wrapper (AF13) and to EXTI line 2, which counts
// the same pulses beside it. The link runs at 496 Mbit/s a lane from the
// 8 MHz crystal, commands in low power and the memory writes in high speed.
// The frame is eight colour bars the DMA2D paints in the SDRAM, scanned at
// 26.4 MHz.
//
//   y  the bars and a moving block, for a person to look at
//
// build: boards = f469ni
// build: monitor_speed = 115200

#include <stdint.h>

#include "../../../test/st/desk_stm32f4.hpp"
#include "stm32f4/dma2d.hpp"
#include "stm32f4/dsi.hpp"
#include "stm32f4/exti.hpp"
#include "stm32f4/fmc.hpp"
#include "stm32f4/ltdc.hpp"
#include "util/test_wait.hpp"
#include "../../../test/st/dsi_v1_suite.hpp"

namespace {

using namespace brio;

using SysClock = Stm32f4Desk::Clock;

struct Ruler {
    static uint32_t now() { return Stm32f4Desk::cycles(); }
    static constexpr uint32_t hz() { return SysClock::hz; }
};

// ---- the external memory: 16 MB of SDRAM on FMC bank 1 ----------------------------

using Sdram = FmcSdram<1>;

/// The board's memory: 4096 rows x 256 columns x 4 internal banks x 32 bits.
constexpr SdramConfig sdram_geometry{.columns = SdramColumns::eight,
                                     .rows = SdramRows::twelve,
                                     .width = SdramWidth::bits32,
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
constexpr uint32_t sdram_hz = sdram_clock_hz(SysClock::hz, sdram_geometry.clock);
constexpr SdramInit sdram_boot{.power_up_us = 100,
                               .refresh_cycles = 8,
                               .mode_register = sdram_mode_register(SdramCas::three),
                               .refresh_count = static_cast<uint16_t>(sdram_refresh_count(sdram_hz, 64'000u, 4096u)),
                               .both_banks = false};

/// The memory's 54 pads, per port, as the schematic wires them.
void claim_sdram_pads() {
    constexpr PinConfig cfg{.pull = PinPull::up, .open_drain = false, .speed = PinSpeed::very_high};
    Port<'C'>::configure_mask(1u << 0, PinMode::alternate, cfg, PinFunction::af12);
    Port<'D'>::configure_mask((1u << 0) | (1u << 1) | (1u << 8) | (1u << 9) | (1u << 10) | (1u << 14) | (1u << 15),
                              PinMode::alternate, cfg, PinFunction::af12);
    Port<'E'>::configure_mask((1u << 0) | (1u << 1) | 0xFF80u, PinMode::alternate, cfg, PinFunction::af12);
    Port<'F'>::configure_mask(0x003Fu | (1u << 11) | 0xF000u, PinMode::alternate, cfg, PinFunction::af12);
    Port<'G'>::configure_mask((1u << 0) | (1u << 1) | (1u << 4) | (1u << 5) | (1u << 8) | (1u << 15),
                              PinMode::alternate, cfg, PinFunction::af12);
    Port<'H'>::configure_mask((1u << 2) | (1u << 3) | 0xFF00u, PinMode::alternate, cfg, PinFunction::af12);
    Port<'I'>::configure_mask(0x00FFu | (1u << 9) | (1u << 10), PinMode::alternate, cfg, PinFunction::af12);
}

// ---- the frame ------------------------------------------------------------------------

/// The panel controller's typical porches. The polarities reach no pad here:
/// the wrapper is told the same ones.
constexpr LtdcTiming panel_timing{.hsync = 2, .hbp = 20, .width = 800, .hfp = 20,
                                  .vsync = 10, .vbp = 15, .height = 480, .vfp = 16};
constexpr uint32_t pixel_rate = 26'400'000;
constexpr LcdClockConfig pixel_pll = lcd_clock_config_for(SysClock::root_hz, pixel_rate, SysClock::pll.m);
static_assert(pixel_pll.pll.n != 0u);
constexpr uint32_t frame_period_us =
    static_cast<uint32_t>(static_cast<uint64_t>(ltdc_frame_pixels(panel_timing)) * 1'000'000u / pixel_rate);
constexpr uint32_t frame_at = Sdram::base;

/// White, yellow, cyan, green, magenta, red, blue, black.
constexpr uint32_t bars[8] = {0xFF'FFFF, 0xFF'FF00, 0x00'FFFF, 0x00'FF00, 0xFF'00FF, 0xFF'0000, 0x00'00FF, 0};
constexpr uint16_t bar_width = panel_timing.width / 8u;

bool paint(uint32_t x, uint32_t y, uint16_t w, uint16_t h, uint32_t colour) {
    return Dma2d::fill({.address = frame_at + 4u * (y * panel_timing.width + x),
                        .line_offset = static_cast<uint16_t>(panel_timing.width - w),
                        .format = Dma2dOutputColor::argb8888},
                       0xFF00'0000u | colour, {.pixels = w, .lines = h}) &&
           Dma2d::wait();
}
bool paint_bars() {
    bool ok = true;
    for (uint32_t i = 0; i < 8u; ++i) {
        ok = paint(i * bar_width, 0, bar_width, panel_timing.height, bars[i]) && ok;
    }
    return ok;
}

// ---- the panel's own pins --------------------------------------------------------------

using PanelReset = Pin<'H', 7>;
using PanelTe = Pin<'J', 2>;
using TeInt = ExtInt<PanelTe>;
volatile uint32_t te_edges = 0;

struct Desk : Stm32f4Desk {
    using Chip = Stm32f4Dsi;

    static constexpr uint32_t clkin_hz = SysClock::root_hz;
    static constexpr DsiConfig link = [] {
        DsiConfig c = dsi_config_for(clkin_hz, 496'000'000u);
        c.host.long_writes_low_power = false;
        c.phy.clock_lane_hs = false;
        return c;
    }();
    static_assert(link.pll.ndiv != 0u);
    static constexpr DsiPllConfig other{.ndiv = 40, .idf = 1, .odf = 4};   // 80 Mbit/s
    static constexpr LtdcTiming panel = panel_timing;
    static constexpr uint32_t pixel_hz = pixel_rate;
    static constexpr uint8_t address_mode = 0x60;   // rows and columns exchanged: landscape
    static constexpr uint32_t wake_us = 120'000;
    static constexpr uint32_t settle_us = 20'000;
    static constexpr bool reads_memory = true;

    static uint32_t shown(uint16_t x, uint16_t) { return bars[x / bar_width]; }
    static uint32_t tearing_edges() { return te_edges; }
    static constexpr uint32_t tearing_us = 250'000;   // some 60 frames a second

    /// No layer is enabled over a memory that did not come up: a read of it
    /// never ends. In video mode the controller stops in a blanking, so that
    /// no packet is cut short.
    static inline bool memory_up = false;
    static void feed(bool on) {
        if (!on) {
            if (Ltdc::enabled() && Dsi::enabled() && !Dsi::in_command_mode()) {
                Ltdc::clear(LtdcEvent::line);
                (void)wait_until<Ruler>([] { return Ltdc::flag(LtdcEvent::line); }, 3u * frame_period_us);
            }
            Ltdc::disable();
            return;
        }
        if (memory_up) {
            Ltdc::enable();
        }
    }
    static bool starved() {
        const bool seen = Ltdc::flag(LtdcEvent::fifo_underrun);
        Ltdc::clear(LtdcEvent::fifo_underrun);
        return seen;
    }
    static void begin_display() {
        claim_sdram_pads();
        memory_up = Sdram::initialize(clock, sdram_geometry, sdram_timing, sdram_boot);
        Dma2d::init();
        Ltdc::reset();
        const bool pixels = Ltdc::pixel_clock(pixel_pll);
        LtdcLayerConfig whole{};
        whole.window = {0, 0, panel.width, panel.height};
        whole.format = LtdcPixelFormat::argb8888;
        whole.framebuffer = frame_at;
        const bool set = memory_up && paint_bars() && Ltdc::timing(panel) && LtdcLayer<1>::configure(whole, panel);
        if (memory_up) {
            LtdcLayer<1>::enable();
        }
        Ltdc::reload(LtdcReload::immediate);
        (void)Ltdc::line_interrupt(static_cast<uint16_t>(panel.vsync + panel.vbp + panel.height));
        // The flags alone, which stand only under their enables: both vectors
        // stay closed.
        Ltdc::interrupt(LtdcEvent::line, true);
        Ltdc::interrupt(LtdcEvent::fifo_underrun, true);
        print(Console{}, pixels && set ? "the SDRAM, the pixel clock and the LTDC are up"
                                       : "THE SDRAM, THE PIXEL CLOCK OR THE LTDC DID NOT COME UP", crlf);

        PanelTe::function(PinFunction::af13);
        (void)TeInt::select();
        (void)TeInt::configure(ExtiSense::rising);
        (void)TeInt::clear();
        (void)TeInt::arm(true);
        Nvic::enable(TeInt::irq());

        // 120 ms from the reset's end to the first command, with room.
        PanelReset::output();
        PanelReset::clear();
        spin_us<Ruler>(20'000);
        PanelReset::set();
        spin_us<Ruler>(150'000);
    }
};

using Suite = DsiV1Suite<Desk>;

/// A frame sent, to its flag.
bool send() {
    Dsi::clear_wrapper_flags(DsiV1Regs::Wisr::erif);
    Dsi::ltdc_flow(true);
    return wait_until<Ruler>([] { return (Dsi::wrapper_flags() & DsiV1Regs::Wisr::erif) != 0u && !Dsi::ltdc_flow(); },
                             4u * frame_period_us);
}

void for_the_eye() {
    auto& b = Desk::bench;
    const bool up = Dsi::init(Desk::clkin_hz, Desk::link) && Dsi::colour(DsiColor::rgb888, panel_timing) &&
                    Dsi::command_mode(panel_timing.width) && Dsi::te_source(true) && Dsi::adapted_refresh(false, false);
    Dsi::enable();
    uint8_t id = 0;
    bool ok = up && Dsi::dcs_read(0xDA, &id, 1) == DsiStatus::ok && Dsi::dcs_write(0x11) == DsiStatus::ok;
    spin_us<Ruler>(Desk::wake_us);
    static constexpr uint8_t columns[4] = {0, 0, (panel_timing.width - 1u) >> 8, (panel_timing.width - 1u) & 0xFFu};
    static constexpr uint8_t rows[4] = {0, 0, (panel_timing.height - 1u) >> 8, (panel_timing.height - 1u) & 0xFFu};
    ok = ok && Dsi::dcs_write(0x3A, 0x77) == DsiStatus::ok && Dsi::dcs_write(0x36, Desk::address_mode) == DsiStatus::ok;
    Dsi::clock_lane(true);
    ok = ok && Dsi::dcs_write(0x2A, columns, 4) == DsiStatus::ok && Dsi::dcs_write(0x2B, rows, 4) == DsiStatus::ok &&
         Dsi::dcs_write(0x29) == DsiStatus::ok &&
         Dsi::dcs_write(0x53, 0x24) == DsiStatus::ok &&   // the brightness block and the backlight
         Dsi::dcs_write(0x51, 0xFF) == DsiStatus::ok;
    Desk::feed(true);
    ok = ok && send();
    spin_us<Ruler>(2'000'000);
    constexpr uint16_t strip = panel_timing.height - 40u;
    for (uint32_t step = 0; ok && step < 190u; ++step) {
        ok = paint(0, strip, panel_timing.width, 40, 0) && paint(step * 4u, strip, 40, 40, 0xFF'C800) && send();
    }
    b.verdict("a block moved in each of 190 refreshes, every one ended, no payload lost",
              ok && (Dsi::errors1() & DsiV1Regs::Isr1::lpwre) == 0u);
    print(Desk::Console{}, "  TO LOOK AT, judged by nobody here: white, yellow, cyan, green, magenta, red,", crlf,
          "  blue and black bars from the left, and under them a yellow block that went right", crlf);
    // Dark, and the picture whole for the letters that read it back.
    spin_us<Ruler>(1'000'000);
    (void)Dsi::dcs_write(0x53, 0x00);
    spin_us<Ruler>(1'000);
    Desk::feed(false);
    Dsi::release();
    (void)paint_bars();
}

} // namespace

extern "C" void USART3_IRQHandler() { (void)Desk::Console::isr(); }
extern "C" void SysTick_Handler() { brio::Ticker::tick(); }
extern "C" void DSI_IRQHandler() { Suite::isr(); }
extern "C" void EXTI2_IRQHandler() {
    if (TeInt::served(brio::Exti::isr(TeInt::mask))) {
        te_edges = te_edges + 1u;
    }
}

int main() {
    Desk::begin("test_st_dsi_v1 - ST's DSI Host, version 1, on an STM32F469");
    Desk::begin_display();
    Suite::letters();
    Desk::bench.letter('y', "the panel's picture, for a person to look at", &for_the_eye);
    Desk::serve();
}
