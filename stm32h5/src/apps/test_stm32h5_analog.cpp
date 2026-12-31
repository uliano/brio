// test_stm32h5_analog - the bench suite for what the STM32H5's DAC
// (stm32h5/dac.hpp, RM0481 ch. 30) and its converters (stm32h5/adc.hpp,
// ch. 28) share: the kernel clock, and a stream that leaves by one and comes
// back by the other through the GPDMA (stm32h5/dma.hpp), alone and beside
// fourteen copy engines. Each block has a suite of its own, test_st_dac_v2 and
// test_st_adc_v3.
//
// A test_<target>_<subject> suite is a menu of single-letter tests over
// the console, judged by brio's "ALL: N pass, M fail" grammar
// (util/testbench.hpp owns that grammar). It is a REFERENCE test: it is
// meant to keep passing through every later restructuring of the code
// under it.
//
// NOTHING TO WIRE. The loop is inside one board: DAC1_OUT1 and DAC1_OUT2
// share PA4 and PA5 with ADC1/ADC2's channels 18 and 19 (DS14258's map),
// so the DAC drives the pad and the ADC reads it back. Both pads are
// unconnected on both boards. When the two boards are wired pad to pad
// (PA4..PA7 straight across), the OTHER board must hold PA4 and PA5 in
// analog mode - the console image leaves them at reset, analog - or it
// loads the loop.
//
// VREF+ is VDDA on both boards (the LQFP64 bonds them, the 100-pin board
// feeds VREF+ from VDDA through 47 Ohm): VREFBUF is never enabled here,
// and what is safe of it is test_st_vrefbuf_v1's.
//
// What is exercised, letter by letter:
//   a  the kernel clock the converters and the DAC share: the HSI refused to
//      the converters while a DAC channel runs (ES0565 2.2.31), taken after
//   i  the stream: TIM2 paces the DAC (a ramp played for ever by the loop
//      engine) and the ADC (its OC2 falling edge), the ADC's data in a
//      GPDMA ring; every sample in order, the interrupts a lap, the cycles,
//      the instruction cache's hit and miss monitors over the window
//      (printed); then the DAC in double-data mode, two samples a request
//   j  letter i under fourteen copy engines on every other channel of both
//      controllers; then the ring and the player ranked below them
//      (printed), and the stream alone after it
//
// build: boards = h562rg,h562vg,h523ce
// build: monitor_speed = 115200

#include <stdint.h>

#include <span>

#include "board.hpp"
#include "stm32h5/adc.hpp"
#include "stm32h5/clock.hpp"
#include "stm32h5/dac.hpp"
#include "stm32h5/dma.hpp"
#include "stm32h5/dwt.hpp"
#include "stm32h5/icache.hpp"
#include "stm32h5/nvic.hpp"
#include "stm32h5/platform.hpp"
#include "stm32h5/ticker.hpp"
#include "stm32h5/tim.hpp"
#include "stm32h5/usart.hpp"
#include "util/print.hpp"
#include "util/ring.hpp"
#include "util/test_wait.hpp"
#include "util/testbench.hpp"

#include "copy_load_h5.hpp"

using SysClock = board::Clock;
constexpr SysClock clock;

namespace {

using namespace brio;

struct Ruler {
    static uint32_t now() { return CycleCounter::now(); }
    static constexpr uint32_t hz() { return SysClock::hz; }
};
static_assert(CycleRuler<Ruler>);

constexpr UartPins console_pins{.tx = board::console_tx, .rx = board::console_rx};
using Serial = Uart<board::console_usart, console_pins>;
constexpr Serial serial;
TestBench<Serial> bench;

bool drain_console() { return console_drain<Ruler, Serial>(); }

using A1 = Adc<1>;
using A2 = Adc<2>;
using C12 = AdcCommon<1>;

// The DAC's pads are channel 18 (PA4) and 19 (PA5) on both converters.
using Out1 = AnalogIn<Pin<'A', 4>>;
using Out2 = AnalogIn<Pin<'A', 5>>;
static_assert(Out1::channel == 18u && Out2::channel == 19u);
constexpr uint8_t ch_out1 = Out1::channel;
constexpr uint8_t ch_out2 = Out2::channel;

uint32_t iabs(int32_t v) { return static_cast<uint32_t>(v < 0 ? -v : v); }

// ---- the bounds, derived ------------------------------------------------------------------
// The ADC's noise: ENOB 10.8 bits single-ended (DS14258 table 97, typical)
// is 2^(12 - ENOB) times the ideal quantization noise q / sqrt(12) = 0.29
// LSB: 0.66 LSB rms; five sigma, 3.3 LSB. Table 97's figures are
// characterized on BGA packages ("the values for LQFP package can differ",
// its note 1): both bench chips are LQFP, so every bound below borrows them.
//
// A DAC code read back by the ADC through the pad, both against the same
// VREF+: the DAC's total unadjusted error, buffered, +-30 LSB at most
// (table 99's TUE), the ADC's +-12 single-ended (table 97's ET), the noise's
// 3.3: 45.3, so 46.
constexpr uint32_t loop_bound = 46;
// =============================================================================
// a - the kernel clock the converters and the DAC share
// =============================================================================
void ta_shared_clock() {
    // ES0565 2.2.31 from the ADC's side: with a DAC channel enabled the HSI
    // kernel road is refused and ADCDACSEL stays on HCLK; with the DAC
    // released the same road is taken.
    constexpr AdcClockConfig on_hsi{
        .mode = AdcClockMode::kernel, .source = AdcKernelClock::hsi, .prescaler = AdcPresc::div1};
    A1::release();
    A2::release();
    Dac::release();
    const bool dac_on = Dac::init(clock) && Dac::configure(0, {}) && Dac::enable(0, true);
    const bool refused = !C12::clock(clock, on_hsi);
    const uint32_t kept = Rcc::kernel_clock(5, RCC_CCIPR5_ADCDACSEL_Pos, 3);
    Dac::release();
    const bool taken = C12::clock(clock, on_hsi);
    const uint32_t selected = Rcc::kernel_clock(5, RCC_CCIPR5_ADCDACSEL_Pos, 3);
    // Back to HCLK for the DAC, whose kernel clock is HCLK or SYSCLK.
    const bool back = C12::clock(clock, {.mode = AdcClockMode::kernel, .source = AdcKernelClock::hclk}) &&
                      C12::clock(clock, {});
    print(serial, "  ADCDACSEL ", kept, " with a DAC channel enabled, ", selected, " after its release", crlf);
    bench.verdict("with a DAC channel enabled the HSI kernel road is refused, ADCDACSEL kept on HCLK (2.2.31)",
                  dac_on && refused && kept == 0u);
    bench.verdict("with the DAC released it is taken, and the selector given back", taken && selected == 4u && back &&
                      Rcc::kernel_clock(5, RCC_CCIPR5_ADCDACSEL_Pos, 3) == 0u);
}

// =============================================================================
// i, j - the stream
// =============================================================================
// The ramp the DAC plays: 26 levels 128 codes apart, inside the buffered
// output's 0.2 V .. VDDA - 0.2 V (248..3848 codes at 3.3 V). 128 is more
// than twice the loop's bound, so a sample within 46 of one level cannot be
// within 46 of its neighbour: a gap or a repeat cannot pass for the next.
constexpr uint32_t ramp_len = 26;
constexpr uint32_t ramp_step = 128;
constexpr uint32_t ramp_base = 400;
alignas(4) uint32_t ramp[ramp_len];   // filled in main(): ramp_base + ramp_step x k
/// The same ramp packed two samples a word for the double-data mode
/// (30.4.9): DHR low, DHRB high.
alignas(4) uint32_t ramp_pairs[ramp_len / 2u];

// TIM2 at 250 MHz, 500 counts a period: 500 ksps. Its update (TRGO) moves
// the DAC to the next level; its OC2REF falls at count 375, 1.5 us after,
// and that edge starts a conversion (24.5 + 12.5 ADC cycles, 592 ns).
constexpr uint32_t tim_period = 500;
constexpr uint32_t tim_adc_at = 375;

using Player = DmaLoopEngine<1, 0, uint32_t>;
using AdcRing = DmaRxEngine<1, 1, uint16_t>;
constexpr uint32_t ring_len = 512;
alignas(4) uint16_t adc_ring[ring_len];
using AdcView = HardwareRing<adc_ring, AdcRing>;

struct IsrTally {
    volatile uint32_t entries;
    volatile uint32_t cycles;
    void reset() {
        entries = 0;
        cycles = 0;
    }
};
IsrTally ring_tally{};
IsrTally player_tally{};
volatile bool streaming = false;

// ---- the copy load: fourteen copy engines --------------------------------------------------

/// The copy load (copy_load_h5.hpp): its settle bounded once for every suite.
template <uint8_t n, uint8_t ch>
using Load = h5load::Load<Ruler, n, ch>;
using h5load::LoadSet;

using Copies = LoadSet<Load<1, 2>, Load<1, 3>, Load<1, 4>, Load<1, 5>, Load<1, 6>, Load<1, 7>, Load<2, 0>, Load<2, 1>,
                       Load<2, 2>, Load<2, 3>, Load<2, 4>, Load<2, 5>, Load<2, 6>, Load<2, 7>>;
static_assert(Copies::count == 14u);

struct StreamResult {
    uint32_t samples;
    uint32_t bad;          ///< samples off every level by more than the bound
    uint32_t breaks;       ///< samples not the level after the previous one
    uint32_t first_break;  ///< the index of the first break, or 0xFFFFFFFF
    uint32_t laps;
    uint32_t player_laps;
    uint32_t overruns;     ///< the consumer's view: laps it did not keep up with
    uint32_t span;         ///< core cycles from the first trigger to the last sample
    bool adc_overrun;
    bool dac_underrun;
    uint32_t ring_faults;
    uint32_t player_faults;
    uint32_t copies;
    bool copies_ok;
    uint32_t head[6];
    uint16_t icache_misses;   ///< the instruction cache's miss monitor over the window (saturates at 65535)
    uint32_t icache_hits;
};

/// The level a sample is nearest, and how far from it.
uint32_t level_of(uint16_t s, uint32_t& off) {
    const int32_t k = (static_cast<int32_t>(s) - static_cast<int32_t>(ramp_base) + static_cast<int32_t>(ramp_step / 2u)) /
                      static_cast<int32_t>(ramp_step);
    const uint32_t lk = k < 0 ? 0u : (k >= static_cast<int32_t>(ramp_len) ? ramp_len - 1u : static_cast<uint32_t>(k));
    off = iabs(static_cast<int32_t>(s) - static_cast<int32_t>(ramp[lk]));
    return lk;
}

/// How a stream run is set up: the double-data mode, and the levels of
/// the ring, the player and the copies.
struct StreamSetup {
    bool doubled = false;
    DmaPriority ring = DmaPriority::high;
    DmaPriority player = DmaPriority::low_weight_high;
    DmaPriority copies = DmaPriority::low_weight_low;
};

using T2 = Tim<2>;

/// The stream's parts as letter i runs them, nothing started: TIM2 pacing
/// the DAC and the ADC, the DAC's player bound over the ramp, ADC1 on PA4
/// bound to its ring, the flags cleared. False when a part refused.
bool stream_parts(const StreamSetup& setup) {
    T2::init();
    (void)T2::configure({.prescaler = 0, .period = tim_period - 1u});
    (void)T2::output_channel(1, {.mode = TimOutputMode::pwm1, .compare = tim_adc_at, .preload = true});
    (void)T2::master(TimMasterMode::update);

    Dac::release();
    (void)Dac::init(clock);
    Dac::claim_pad(0);
    const bool dc = Dac::configure(
        0, {.trigger_enable = true, .trigger = DacTrigger::tim2_trgo, .dma = true, .dma_double = setup.doubled});
    const bool ds = setup.doubled ? Dac::claim_stream<0, Player>(ramp_pairs, setup.player)
                                  : Dac::claim_stream<0, Player>(ramp, setup.player);
    const bool de = Dac::enable(0, true);
    Dac::clear_underrun(0);

    (void)A1::disable();
    const bool ai = A1::init(clock, AdcConfig{.trigger = AdcTrigger::tim2_oc2, .edge = AdcEdge::falling,
                                              .sample = AdcSampleTime::c24_5});
    Out1::claim();
    (void)A1::select_channel(ch_out1);
    const bool as = A1::claim_stream<AdcRing>(adc_ring, setup.ring);
    A1::clear_flags(AdcFlag::all);
    return dc && ds && de && ai && as;
}

template <bool load>
StreamResult run_stream(uint32_t n, const StreamSetup& setup = {}) {
    StreamResult r{};
    r.first_break = 0xFFFFFFFFu;
    if (!stream_parts(setup)) {
        return r;
    }
    if constexpr (load) {
        Copies::prime();
        Copies::arm(setup.copies);
    }
    ring_tally.reset();
    player_tally.reset();
    const uint32_t ring_faults0 = AdcRing::faults();
    const uint32_t player_faults0 = Player::faults();
    AdcView::clear();
    AdcView::clear_overruns();
    streaming = true;
    Icache::monitors_start();
    const bool ps = setup.doubled ? Player::start(ramp_pairs) : Player::start(ramp);
    const bool rs = AdcRing::start();
    A1::start();
    const uint32_t t0 = CycleCounter::now();
    T2::enable(true);

    uint32_t expect = 0xFFFFFFFFu;
    // Room for every sample at the pace, twice over, before giving up.
    const uint32_t budget = 2u * n * tim_period + SysClock::hz / 100u;
    while (r.samples < n && CycleCounter::now() - t0 < budget) {
        const std::span<const uint16_t> run = AdcView::read_span();
        for (const uint16_t s : run) {
            if (r.samples < 6u) {
                r.head[r.samples] = s;
            }
            uint32_t off = 0;
            const uint32_t lk = level_of(s, off);
            if (off > loop_bound) {
                r.bad = r.bad + 1u;
            }
            // The first three samples are the start's: the first conversion
            // may come before the first update reached the DAC (OC2 falls in
            // the first period, TRGO ends it), then the level preloaded.
            if (r.samples >= 3u && expect != 0xFFFFFFFFu && lk != expect) {
                r.breaks = r.breaks + 1u;
                if (r.first_break == 0xFFFFFFFFu) {
                    r.first_break = r.samples;
                }
            }
            expect = (lk + 1u) % ramp_len;
            r.samples = r.samples + 1u;
        }
        if (!run.empty() && !AdcView::consume(static_cast<uint32_t>(run.size()))) {
            r.overruns = r.overruns + 1u;
        }
        if constexpr (load) {
            Copies::pump();
        }
    }
    r.span = CycleCounter::now() - t0;
    Icache::monitors_stop();
    r.icache_misses = Icache::misses();
    r.icache_hits = Icache::hits();
    T2::enable(false);
    (void)A1::stop();
    r.adc_overrun = A1::overrun();
    r.dac_underrun = Dac::underrun(0);
    AdcRing::stop();
    Dac::release();   // DMAEN cleared before the channel stops
    Player::stop();
    streaming = false;
    r.laps = AdcRing::laps();
    r.player_laps = Player::laps();
    r.overruns = r.overruns + AdcView::overruns();
    r.ring_faults = AdcRing::faults() - ring_faults0;
    r.player_faults = Player::faults() - player_faults0;
    if constexpr (load) {
        r.copies = Copies::blocks();
        r.copies_ok = Copies::settle_and_check();
    }
    T2::release();
    (void)A1::disable();
    (void)ps;
    (void)rs;
    return r;
}

void print_stream(const StreamResult& r) {
    print(serial, "  samples ", r.samples, " (head ", r.head[0], " ", r.head[1], " ", r.head[2], " ", r.head[3], " ",
          r.head[4], " ", r.head[5], "), off the levels ", r.bad, ", out of order ", r.breaks);
    if (r.first_break != 0xFFFFFFFFu) {
        print(serial, " (first at ", r.first_break, ")");
    }
    print(serial, crlf);
    print(serial, "  ring laps ", r.laps, ", its vector ", ring_tally.entries, " entries, ", ring_tally.cycles,
          " cycles (", ring_tally.entries != 0u ? ring_tally.cycles / ring_tally.entries : 0u, " an entry); player laps ",
          r.player_laps, ", its vector ", player_tally.entries, " entries, ", player_tally.cycles, " cycles", crlf);
    print(serial, "  span ", r.span, " cycles (", r.samples != 0u ? r.span / r.samples : 0u,
          " a sample); view overruns ", r.overruns, ", OVR ", r.adc_overrun ? 1 : 0, ", DMAUDR1 ",
          r.dac_underrun ? 1 : 0, ", faults ", r.ring_faults, "/", r.player_faults, crlf);
    // The instruction cache's monitors across the window (8.4.12), printed
    // to be compared image against image: whether the vectors' lines are
    // evicted between laps (adc.md and dac.md, the cost that moves with
    // the layout).
    print(serial, "  instruction cache over the window: ", r.icache_misses, " misses, ", r.icache_hits, " hits",
          crlf);
}

bool stream_whole(const StreamResult& r, uint32_t n) {
    return r.samples == n && r.bad == 0u && r.breaks == 0u && r.overruns == 0u && !r.adc_overrun && !r.dac_underrun &&
           r.ring_faults == 0u && r.player_faults == 0u;
}

void ti_stream() {
    constexpr uint32_t n = 16384;
    if (!drain_console()) {
        bench.verdict("the console drained before the window", false);
        return;
    }
    const StreamResult r = run_stream<false>(n);
    print_stream(r);
    bench.verdict("every sample of 16384 is the ramp's next level, none off a level, no overrun or underrun",
                  stream_whole(r, n));
    // The ring interrupts at its half and at its end, the player at each
    // lap: 16384 samples are 32 laps of 512 (the ring was read at the last
    // sample, the conversions stopped there: 32 laps, the last perhaps not
    // yet counted, +1 for a lap begun), and n + 3 triggers over 26 levels.
    bench.verdict("two ring interrupts a lap, laps = samples / 512 (+1 begun)",
                  (r.laps == n / ring_len || r.laps == n / ring_len + 1u) &&
                      (ring_tally.entries == 2u * r.laps || ring_tally.entries == 2u * r.laps + 1u));
    bench.verdict("one player interrupt a lap, laps = triggers / 26",
                  player_tally.entries == r.player_laps && r.player_laps >= n / ramp_len - 1u &&
                      r.player_laps <= n / ramp_len + 2u);
    // The double-data mode: the same ramp, two samples a word, one DMA
    // request every second trigger (30.4.9) - the player's laps are still
    // a lap of the ramp, thirteen words.
    if (!drain_console()) {
        return;
    }
    const StreamResult d = run_stream<false>(n, {.doubled = true});
    print(serial, "  double-data mode:", crlf);
    print_stream(d);
    bench.verdict("double-data mode: every sample of 16384 is the ramp's next level, half the requests",
                  stream_whole(d, n) && player_tally.entries == d.player_laps &&
                      d.player_laps >= n / ramp_len - 1u && d.player_laps <= n / ramp_len + 2u);
}

void tj_contention() {
    constexpr uint32_t n = 16384;
    if (!drain_console()) {
        bench.verdict("the console drained before the window", false);
        return;
    }
    const StreamResult r = run_stream<true>(n);
    print_stream(r);
    print(serial, "  copies: ", r.copies, " blocks of 2 Kbytes while the stream ran", crlf);
    bench.verdict("under fourteen copies every sample of 16384 is the ramp's next level, no overrun or underrun",
                  stream_whole(r, n));
    bench.verdict("two ring interrupts a lap and one player interrupt a lap, under the load",
                  (ring_tally.entries == 2u * r.laps || ring_tally.entries == 2u * r.laps + 1u) &&
                      player_tally.entries == r.player_laps);
    // The load is real. The floor is what the copies move during the
    // stream (16384 samples at 500 ksps: 32.8 ms, 8.19 M cycles) at the
    // slowest word-beat rate docs/st/gpdma_v1.md gives for one
    // copy engine - 1.33 bytes a cycle, a channel with an 8-byte FIFO, as
    // six of the fourteen are (channels 0..3 of each controller, RM0481
    // table 140) - times 0.87, the share a copy kept
    // when the core's polling loop took turns with it at the bus matrix
    // (2.41 against 2.76 bytes a cycle, measured on the STM32H562): 8.19 M x 1.33 x
    // 0.87 / 2048 = 4630 blocks, so 4600. Fourteen engines keep the bus at
    // least as busy as one, so the floor holds while they run throughout,
    // and fails for a load that stopped before about three fifths of the
    // window at the 1.85 bytes a cycle the copies reach here. Each engine
    // copies one source over one destination again and again: its last
    // block is checked, with no transfer error counted.
    bench.verdict("the copies ran throughout (more than 4600 blocks), each engine's last block exact, no fault",
                  r.copies > 4600u && r.copies_ok);
    // The knob turned down: the ring and the player at low_weight_low, the
    // copies at high (printed, not judged), then the stream alone again.
    if (!drain_console()) {
        return;
    }
    const StreamResult lo = run_stream<true>(4096u, {.ring = DmaPriority::low_weight_low,
                                                     .player = DmaPriority::low_weight_low,
                                                     .copies = DmaPriority::high});
    print(serial, "  ring and player at low_weight_low, copies at high (the knob turned down; printed, not judged):",
          crlf);
    print_stream(lo);
    const StreamResult after = run_stream<false>(4096u);
    print(serial, "  the stream alone after it:", crlf);
    print_stream(after);
    bench.verdict("after it the stream, set up again, is whole", stream_whole(after, 4096u) && lo.copies_ok);
}

void banner() {
    print(serial, crlf,
          "test_stm32h5_analog - the DAC and the converters: the clock they share, the stream under contention",
          crlf);
    bench.menu();
}

} // namespace

template <typename Fn>
[[gnu::always_inline]] inline void tallied(IsrTally& t, Fn&& fn) {
    const uint32_t t0 = brio::CycleCounter::now();
    fn();
    t.cycles = t.cycles + (brio::CycleCounter::now() - t0);
    t.entries = t.entries + 1u;
}
extern "C" void GPDMA1_Channel0_IRQHandler() {
    tallied(player_tally, [] {
        const uint8_t f = Player::service();
        if ((f & Player::flag_error) != 0u) {
            (void)Player::abandon();
        } else if ((f & Player::flag_complete) != 0u) {
            (void)Player::complete();
        }
    });
}
extern "C" void GPDMA1_Channel1_IRQHandler() {
    tallied(ring_tally, [] {
        const uint8_t f = AdcRing::service();
        if ((f & AdcRing::flag_error) != 0u) {
            (void)AdcRing::abandon();
        } else {
            AdcRing::count_marks(f);
        }
    });
}
extern "C" void USART1_IRQHandler() { (void)Serial::isr(); }
extern "C" void SysTick_Handler() { brio::Ticker::tick(); }

int main() {
    const bool clock_ok = SysClock::init();
    (void)brio::CycleCounter::init();
    const bool serial_ok = Serial::init(clock, 115200);
    (void)brio::Ticker::init(clock);
    brio::enable_interrupts();
    for (uint32_t k = 0; k < ramp_len; ++k) {
        ramp[k] = ramp_base + ramp_step * k;
    }
    for (uint32_t k = 0; k < ramp_len / 2u; ++k) {
        ramp_pairs[k] = ramp[2u * k] | (ramp[2u * k + 1u] << 16);
    }

    bench.letter('a', "the kernel clock the converters and the DAC share", ta_shared_clock);
    bench.letter('i', "the stream: DAC ramp to ADC ring", ti_stream);
    bench.letter('j', "the stream under fourteen copies (7b)", tj_contention);

    if (serial_ok) {
        brio::print(serial, brio::crlf, "boot: clk=", clock_ok ? "PLL1" : "FAILED", brio::crlf);
        banner();
        bench.prompt();
    }
    for (;;) {
        uint8_t c = 0;
        if (!Serial::read_byte(c) || c == '\r' || c == '\n') {
            continue;
        }
        brio::print(serial, static_cast<char>(c), brio::crlf);
        if (c == '?') {
            banner();
        } else {
            bench.handle(static_cast<char>(c));   // a key it does not hold answered by the bench
        }
        bench.prompt();
    }
}
