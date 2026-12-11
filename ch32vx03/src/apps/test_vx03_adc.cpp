// test_vx03_adc - the reference bench suite for the two analog-to-digital
// converters of the CH32V203 and the CH32V303: ch32vx03/adc.hpp over RM
// ch. 12, and the two block engines ch32vx03/dma.hpp grew for the stream
// this chapter is the first user of. Letters k..n are the CH32V303's: what
// its device class adds to the chapter, and the DAC it has as a source -
// each registered on its own fact, so the CH32V303CB, which has no TIM8,
// leaves letter m out; letter o is both series', its second bit the
// CH32V303's.
//
// A test_<target>_<subject> suite is a menu of single-letter tests over
// the console, judged by brio's "ALL: N pass, M fail" grammar
// (util/testbench.hpp owns that grammar). It is a REFERENCE test: it is
// meant to keep passing through every later restructuring of the code
// under it.
//
// THE CLOCK IS PART OF THE MEASUREMENT. ADCCLK is PCLK2 divided by 2,
// 4, 6 or 8 and PCLK2 is HCLK undivided on this family, so the 144 MHz
// the rest of this target's suites run at would leave the converter at
// 18 MHz against a 14 MHz rating - and the driver refuses it at compile
// time. This suite runs the PLL on the HSI at 96 MHz, where ADCCLK is
// 12 MHz: in specification, no crystal needed, and the same tree on
// every board of the family.
//
// WHAT IT MEASURES WITH, WITH NOTHING OUTSIDE THE CHIP. Four analog
// sources and no wire:
//   - a pad DRIVEN by its own port: a push-pull output at 3.3 V or at
//     ground is a hard source of a few tens of ohms, which every
//     sampling time reads true;
//   - a pad PULLED by its own port: the weak pull is 30 to 50 kOhm
//     (datasheet table 4-19), which is a source the converter can only
//     settle with a long sampling time - datasheet table 4-28 says
//     which, and letter c is that table measured;
//   - VREFINT, 1.2 V nominal on channel 17;
//   - the temperature sensor, 1.40 V at 25 degrees on channel 16.
// A pad in ANALOG mode has no pull at all (RM 10.2.7: the mode is the
// input driver off, and the pull goes with it), so the pulled source is
// a pad left a PULLED INPUT and converted through it. Whether that
// works is itself a measurement, and letter c reports it. And on the
// CH32V303 a fifth source: its own DAC, whose first output PA4 is also
// the converter's input 4 - a known code behind a low impedance, which
// is what makes a linearity measurable with no wire.
//
// THE PADS. PA1 and PA2 (channels 1 and 2) are the two levels; PB11 is the
// EXTI pad of letters g, m and q, toggled by the CPU; on the CH32V303 PA4
// is DAC1's output in letter l and PA5 DAC2's in letter s. NEVER TOUCHED: PA9/PA10 (the console),
// PA13/PA14 (the debug port), PA11/PA12 (the USB pads), PC14/PC15 and
// PD0/PD1 (the crystals), PA0 (the CH32V203 board's KEY) - and PB2, the
// CH32V203 board's LED, left undriven, as in every suite of this target.
//
// What is exercised, letter by letter:
//   a  THE POWER-UP AND THE CALIBRATION: the word the calibration
//      leaves behind, what it costs in microseconds, and a first
//      conversion of VREFINT with the supply derived from it
//   b  THE TEMPERATURE SENSOR: channel 16 at the sampling time 12.2.6
//      asks for, in millivolts and in degrees by the datasheet's slope
//   c  TWO KNOWN LEVELS AND THE SAMPLING LADDER: a driven pad at both
//      rails, then the same pad held by its own 40 kOhm pull read at
//      all eight sampling times, against table 4-28's prediction
//   d  THE STREAM: a scanned sequence of four channels served by the
//      DMA into the ping-pong engine, the blocks lent through a
//      BlockRelay in a real kernel, the values checked against the
//      levels, a block the subscriber holds too long told to it as
//      BlockTorn through the relay - then a consumer holding both blocks, each written under
//      it reported torn at its release, and the measurement that says why
//      a circular source can only count that tear
//   e  THE INJECTED GROUP preempting a continuous regular conversion,
//      its signed result and the offset subtracted from it
//   f  THE ANALOG WATCHDOG: thresholds around a driven pad, the flag on
//      each crossing, the single-channel select, and the interrupt
//   g  THE TRIGGERS: a timer's TRGO pacing conversions counted against
//      the tick, and an EXTI line raised by a pad of our own
//   h  THE DUAL MODE: ADC1 and ADC2 converting two pads at once, the
//      master's register carrying both halves
//   i  DISCONTINUOUS MODE: a sequence of six stepped two at a time
//   j  THE SAMPLER: util/analog_sampler.hpp walking three inputs at a
//      software pace in a kernel, one AnalogSample published per input
//   p  THE TAIL: the conversion's length beyond its sampling time at the
//      four long codes, timed over 64 conversions landed by the DMA
//   q  (two converters) ADC2 ALONE: letters e, f and g on the second
//      converter's own registers - its injected group, its analog
//      watchdog, its timer and EXTI triggers - the shared vector serving
//      its flags
//   r  JAUTO: one start converting a regular sequence of sixteen landed
//      by the DMA, then the injected group of four with no start of its
//      own, timed between the two ends
//   s  (two converters) THE OTHER DUAL MODES: fast and slow interleaved
//      on one input (the DAC's second channel at mid-scale on the
//      CH32V303, the rail elsewhere) with both ends stamped, injected
//      simultaneous, alternate trigger - and the alternation's turn that
//      outlives the mode
//   t  THE STREAM'S ALIGNMENT: the rail and ground three times as the
//      sequence, so every block's content says where its lap began - every
//      good block judged across eight holds of both blocks by the
//      consumer, the blocks written under it reported torn at their
//      release, then across 1024 blocks at the shortest sampling time,
//      a stream after that stream with no init() between, two reads first,
//      one started while a sequence of sixteen at the longest sampling
//      time still runs (start_stream()'s wait, staged), a timer-triggered
//      stream started twice, and the refusals: an injected group on a
//      hardware trigger, discontinuous mode
//   x  WHAT PUTS A CONVERSION IN FRONT OF A STREAM: a store of CTLR2 that
//      changes nothing with ADON set (raw, then through the driver's verbs,
//      then a stream started right behind it, rotated, and start_stream()
//      behind it, in step),
//      the requests reads leave standing, a sequence still running from a
//      stream before - each staged and read on the flags or the channel;
//      and a converter released with its request raised and its data
//      unread, initialized again, its next stream in step
// and on the CH32V303 alone (m on the CH32V303RC and VC, which have TIM8):
//   k  THE SHORT SAMPLING TIMES: ADC_SMP_SEL asked of the die - the
//      register is some lots' only, and a die without it keeps nothing
//      written there - and the four short times where the die has them
//   l  THE DAC AS THE SOURCE: util/analog_sampler.hpp walking PA4 while
//      DAC1 steps through thirty-one codes - monotonic, gain, offset and
//      the residual against tables 4-43 and 4-45 - then the PGA's three
//      gains on the same pad
//   m  CODE 110 HANDED TO TIM8: the AFIO field written with the trigger
//      and read back, EXTI line 11 starting nothing while it is set,
//      TIM8's TRGO pacing the group wherever this build drives TIM8, and
//      the injected group's and ADC2's fields
//   n  ADC2'S OWN REQUEST: asked of the die first - the row table 11-3's
//      note gives to some lots only - then eight conversions landed by
//      DMA2's channel 5 where it is there, and none reaching it where not
// and on both series again:
//   o  THE ADC CLOCK'S TWO DUTY BITS: ADC_DUTY_SEL (asked of the die, a
//      lot's too, the CH32V303's alone) and ADCDUTY (both series') each set
//      in turn, the readings and the conversion time against the 50 %
//      clock's
//
// build: boards = v203c6,v203c8,v303cb,v303vc
// build: groups = abcefg,dt,hij,pqrs,ox
// build: monitor_speed = 115200

#include <stdint.h>

#include "ch32vx03/adc.hpp"
#include "ch32vx03/clock.hpp"
#include "ch32vx03/dac.hpp"
#include "ch32vx03/dma.hpp"
#include "ch32vx03/exti.hpp"
#include "ch32vx03/pfic.hpp"
#include "ch32vx03/pin.hpp"
#include "ch32vx03/platform.hpp"
#include "ch32vx03/ticker.hpp"
#include "ch32vx03/tim.hpp"
#include "ch32vx03/usart.hpp"
#include "kernel/tenuto.hpp"
#include "util/analog_sampler.hpp"
#include "util/block_stream.hpp"
#include "util/print.hpp"
#include "util/test_wait.hpp"
#include "util/testbench.hpp"

namespace {

using namespace brio;

using P = Ch32vx03Platform<>;
using Serial = Uart<1, P>;
constexpr Serial serial;

/// The one tree of this suite: the PLL on the HSI, ADCCLK 12 MHz.
using SysClock = Clock<ClockSource::pll, 96'000'000>;
constexpr SysClock clock;
static_assert(SysClock::adc_in_spec);
static_assert(SysClock::adc_hz == 12'000'000UL);

TestBench<Serial> bench;

// ---------------------------------------------------------------------------
// The sources, and the pads they live on
// ---------------------------------------------------------------------------

using HighPin = Pin<'A', 1>;             ///< channel 1, the pad driven high
using LowPin = Pin<'A', 2>;              ///< channel 2, the pad driven low
using ExtiPin = Pin<'B', 11>;            ///< the pad that raises EXTI line 11
using HighIn = AnalogIn<HighPin>;
using LowIn = AnalogIn<LowPin>;

constexpr uint8_t ch_high = HighIn::channel;
constexpr uint8_t ch_low = LowIn::channel;
constexpr uint8_t ch_vref = adc_vrefint_channel;
constexpr uint8_t ch_temp = adc_temperature_channel;

/// The board's nominal supply. Letter a measures it against VREFINT and
/// every millivolt figure after that uses what it found.
constexpr uint16_t nominal_vdda_mv = 3300;
uint16_t measured_vdda_mv = nominal_vdda_mv;

using Pacer = Tim<3>;   ///< its TRGO paces the regular group in letter g
constexpr uint32_t tim_hz = Pacer::clock_hz(clock);
constexpr uint32_t ticks_per_us = SysClock::hz / 1'000'000u;

/// The suite's ruler: the ticker's cycle count, the kernel tick and STK's
/// position composed (util/test_wait.hpp). Right while the tick handler
/// runs at least once a period: no span below is measured with interrupts
/// masked for longer than a tick, or with the tick paused.
struct Ruler {
    static uint32_t now() { return Ticker::cycles(); }
    static constexpr uint32_t hz() { return SysClock::hz; }
};

/// Microseconds on a stopwatch over the ruler.
uint32_t elapsed_us(const Stopwatch<Ruler>& w) { return w.elapsed() / ticks_per_us; }

// ---------------------------------------------------------------------------
// The block stream, the sampler, and the kernel letters d and j share
// ---------------------------------------------------------------------------

/// The engine on the channel the ADC's request is wired to - named
/// through the request and not by its number (RM table 11-5, and 11-2 on
/// the CH32V303).
using Source = DmaPingPongEngine<DmaRequestOf<DmaRequest::adc1>::controller,
                                 DmaRequestOf<DmaRequest::adc1>::channel, uint16_t>;

constexpr uint16_t block_elements = 8;   ///< two laps of a four-channel sequence
/// The engine's two blocks, one run its circular channel walks.
volatile uint16_t blocks[2u * block_elements];

/// Letter d's last measurement runs a block at the CONTROLLER's own
/// speed rather than the converter's, which wants more items than a
/// sample block holds. The source is in the image (11.1 lists flash
/// among the memories a channel may read), so only the landing ground
/// costs RAM.
constexpr uint16_t tear_items = 64;
constexpr uint16_t tear_source[tear_items] = {};
volatile uint16_t tear_dest[tear_items];

/// THE IMAGE'S DMA SLOTS, one owner each for the whole image
/// (docs/design/dma.md, "The ownership rule"): ADC1's request on its own
/// channel - the block stream and the channel programmed by hand alike,
/// Adc::claim_stream() making the same claim - and letter d's tear
/// window, a block memory to memory, on channel 2 under that channel's
/// copy tag. ADC2's request is claimed where letter n names it.
static_assert(dma_claim<DmaSlotId<DmaRequestOf<DmaRequest::adc1>::controller,
                                  DmaRequestOf<DmaRequest::adc1>::channel>,
                        DmaOwner<DmaPeriph::adc, 1, DmaSignal::rx>>);
static_assert(dma_claim<DmaSlotId<1, 2>, DmaCopyOwner<1, 2>>);

/// The stream vector's way for letters d (its held pair) and t: the block
/// handed over by the engine, nothing posted to the relay - the consumer is
/// the letter itself, polling ready().
volatile bool stream_direct = false;

/// What the consumer keeps of every block and every sample it is lent.
volatile uint16_t blocks_seen = 0;
volatile uint16_t block_first[block_elements];
volatile uint16_t samples_seen = 0;
volatile uint16_t sample_value[4];
volatile uint8_t sample_index[4];
volatile uint8_t sample_slots = 0;

/// Blocks the relay said were written under the consumer (BlockTorn): the
/// CH32 source can tear a block held past one block's time.
volatile uint16_t blocks_torn = 0;
/// Letter d's dawdle: the consumer holds the next block it is lent this
/// long (microseconds) inside its dispatch, once.
volatile uint32_t consumer_dawdle_us = 0;
/// Letter d's restart from inside a subscriber's dispatch: the consumer
/// starts the stream again in its next BlockReady, the answer kept (0xFF:
/// not yet).
volatile bool restart_in_dispatch = false;
volatile uint8_t restart_result = 0xFF;
/// The source's laps when the first block after a restart was read: 1
/// when that block is the new stream's first, nothing of it popped unread.
volatile uint32_t laps_at_first_after_restart = 0;
volatile bool count_first_after_restart = false;
/// Letter d's restart on a TEAR, from the BlockTorn handler: once, and
/// never on a void.
volatile bool restart_on_tear = false;
volatile uint8_t tear_restarts = 0;
volatile uint8_t tear_restart_result = 0xFF;
volatile uint16_t blocks_voided = 0;
/// Loans read as null: lent by a stream restarted since.
volatile uint16_t stale_loans = 0;

struct Consumer : Fsm<Consumer, BlockReady<uint16_t>, BlockTorn, AnalogSample> {
    static inline EventQueue<Event, 8, P> queue;

    static void init() { start(&only); }
    static void dispatch(const Event& e) { Fsm::dispatch(e); }

    static Status only(const Event& e) {
        return match(e,
            [](Entry) { return handled(); },
            [](Exit) { return handled(); },
            [](BlockReady<uint16_t> b) {
                const volatile uint16_t* p = b.read();
                if (p == nullptr) {
                    stale_loans = static_cast<uint16_t>(stale_loans + 1u);   // a stream restarted since
                    return handled();
                }
                if (consumer_dawdle_us != 0u) {
                    const uint32_t us = consumer_dawdle_us;
                    consumer_dawdle_us = 0;
                    spin_us<Ruler>(us);   // the block held past its source's one block's time
                }
                if (blocks_seen == 0u) {
                    for (uint16_t i = 0; i < b.length && i < block_elements; ++i) {
                        block_first[i] = p[i];
                    }
                    if (count_first_after_restart) {
                        count_first_after_restart = false;
                        laps_at_first_after_restart = Source::laps();
                    }
                }
                blocks_seen = static_cast<uint16_t>(blocks_seen + 1u);
                if (restart_in_dispatch) {
                    // A new stream started under the loan this dispatch
                    // holds: it must start (no waiting on the relay, which
                    // runs only after this dispatch), and the block counting
                    // starts again for the new stream's first block.
                    restart_in_dispatch = false;
                    restart_result = static_cast<uint8_t>(Adc<1>::start_stream<Source>(blocks));
                    // Held one block's time more (168 us at the longest
                    // sampling time, 200 waited), so the new stream has
                    // handed its first block over before the relay returns
                    // the old loan: a release into the new stream there
                    // would pop that block unread.
                    spin_us<Ruler>(200);
                    blocks_seen = 0;
                    count_first_after_restart = true;
                    for (uint16_t i = 0; i < block_elements; ++i) {
                        block_first[i] = 0;
                    }
                }
                return handled();
            },
            [](BlockTorn t) {
                blocks_torn = static_cast<uint16_t>(blocks_torn + 1u);
                if (t.voided) {
                    blocks_voided = static_cast<uint16_t>(blocks_voided + 1u);
                } else if (restart_on_tear) {
                    // A restart-on-tear policy: once, on a tear, never on the
                    // void a restart itself causes.
                    restart_on_tear = false;
                    tear_restarts = static_cast<uint8_t>(tear_restarts + 1u);
                    tear_restart_result = static_cast<uint8_t>(Adc<1>::start_stream<Source>(blocks));
                    blocks_seen = 0;
                    for (uint16_t i = 0; i < block_elements; ++i) {
                        block_first[i] = 0;
                    }
                }
                return handled();
            },
            [](AnalogSample s) {
                if (sample_slots < 4u) {
                    sample_index[sample_slots] = s.index;
                    sample_value[sample_slots] = s.value;
                    sample_slots = static_cast<uint8_t>(sample_slots + 1u);
                }
                samples_seen = static_cast<uint16_t>(samples_seen + 1u);
                return handled();
            });
    }
};

using Relay = BlockRelay<P, Subscribers<Consumer>, Source>;
using Sampler =
    AnalogSampler<Adc<1>, P, Subscribers<Consumer>, HighIn{}, AdcInput::vrefint, LowIn{}>;
/// Borrowers before lenders: the kernel refuses any other order.
using System = Tenuto<P, Consumer, Relay, Sampler>;

// ---------------------------------------------------------------------------
// Letter l's loop: the DAC on PA4 and a sampler of its own (the CH32V303's)
// ---------------------------------------------------------------------------

/// What the DAC loop's consumer keeps: the samples since the last reset.
struct DacConsumer : Fsm<DacConsumer, AnalogSample> {
    static inline EventQueue<Event, 8, P> queue;
    static inline volatile uint32_t sum = 0;
    static inline volatile uint16_t count = 0;

    static void init() { start(&only); }
    static void dispatch(const Event& e) { Fsm::dispatch(e); }
    static void reset() {
        sum = 0;
        count = 0;
    }

    static Status only(const Event& e) {
        return match(e,
            [](Entry) { return handled(); },
            [](Exit) { return handled(); },
            [](AnalogSample s) {
                sum = sum + s.value;
                count = static_cast<uint16_t>(count + 1u);
                return handled();
            });
    }
};

using DacPad = AnalogIn<Pin<'A', 4>>;
using DacSampler = AnalogSampler<Adc<1>, P, Subscribers<DacConsumer>, DacPad{}>;
/// A kernel of its own, so the pack every other letter runs is the one it
/// always was.
using DacKernel = Tenuto<P, DacConsumer, DacSampler>;

// ---------------------------------------------------------------------------
// The handlers' state
// ---------------------------------------------------------------------------

enum class AdcMode : uint8_t { counting, sampling, dac_sampling };
volatile AdcMode adc_mode = AdcMode::counting;

/// Whether the vector serves ADC2 as well: set by the letters that run
/// it as a lone instrument, so a converter whose gate is shut is never
/// asked for flags.
volatile bool adc2_live = false;
volatile uint16_t eoc_calls = 0;
volatile uint16_t jeoc_calls = 0;
volatile uint16_t awd_calls = 0;
volatile uint16_t exti_calls = 0;
volatile uint16_t captured[8];
volatile uint8_t captured_count = 0;
/// What letter d's own handler reads out of a channel it stops at the
/// half flag: how far the controller had already run past the edge.
volatile uint16_t tear_left = 0;
volatile bool tear_seen = false;

void reset_counters() {
    blocks_torn = 0;
    eoc_calls = 0;
    jeoc_calls = 0;
    awd_calls = 0;
    exti_calls = 0;
    captured_count = 0;
    blocks_seen = 0;
    samples_seen = 0;
    sample_slots = 0;
}

/// Everything this suite can have running, back to a known state.
void all_off() {
    Pfic::disable(Adc<1>::irq());
    Pfic::clear_pending(Adc<1>::irq());
    Pfic::disable(dma_channel_irq(Source::controller, Source::channel));
    Pfic::disable(Irq::exti15_10);
    Pfic::clear_pending(Irq::exti15_10);
    Source::stop();
    Dma<1>::open();
    Dma<1>::stop_all();
    Adc<1>::release();
    if constexpr (device::adc_count >= 2u) {
        Adc<2>::release();
    }
    Pacer::release();
    (void)Exti::interrupt(adc_regular_exti_line, false);
    (void)Exti::event(adc_regular_exti_line, false);
    (void)Exti::sense(adc_regular_exti_line, ExtiSense::none);
    (void)Exti::clear(adc_regular_exti_line);
    ExtiPin::release();
    HighPin::release();
    LowPin::release();
    adc_mode = AdcMode::counting;
    adc2_live = false;
    reset_counters();
}

/// The two levels the suite converts: a push-pull output at each rail.
void drive_levels() {
    HighPin::output(true);
    LowPin::output(false);
}

/// One conversion of `ch` after a conversion of the pad at ground, with
/// the two SELECTED SEPARATELY - so the multiplexer has been sitting on
/// `ch` for the microseconds a read costs before the conversion starts.
uint16_t primed_read(uint8_t ch) {
    Adc<1>::select_channel(ch_low);
    (void)Adc<1>::read();
    Adc<1>::select_channel(ch);
    return Adc<1>::read();
}

/// Which of `refs` a reading is nearest to - the index, the lower one on
/// a tie. How letters d and j tell which source a sample came from: each
/// source read alone is its reference, and a sample is attributed to the
/// nearest, a CLASSIFICATION whose bound is half the gap between two
/// neighbouring references, where a fixed window round each nominal level
/// would need the converter's total error and the board's supply, which
/// no figure written here gives.
template <uint8_t N>
uint8_t nearest(uint16_t v, const uint16_t (&refs)[N]) {
    uint8_t best = 0;
    for (uint8_t i = 1; i < N; ++i) {
        const uint16_t d = v > refs[i] ? static_cast<uint16_t>(v - refs[i])
                                       : static_cast<uint16_t>(refs[i] - v);
        const uint16_t b = v > refs[best] ? static_cast<uint16_t>(v - refs[best])
                                          : static_cast<uint16_t>(refs[best] - v);
        if (d < b) {
            best = i;
        }
    }
    return best;
}

/// Where a pair of half-words lands when the DMA serves a scan. VOLATILE
/// because the controller writes it and the compiler cannot see that:
/// without the word a reader gets the zero the code last stored.
alignas(4) volatile uint16_t pair[2];

/**
 * Two channels converted as ONE SCANNED SEQUENCE, served by the DMA,
 * and the second one's datum handed back. This is the only honest way
 * to measure a sampling time: the multiplexer moves to the second
 * channel and the sample-and-hold starts charging THEN, with only the
 * SMP cycles to settle - where two separate reads leave the mux parked
 * on the channel for as long as the code between them takes.
 */
uint16_t scan_pair(uint8_t first, uint8_t second, AdcSampleTime t) {
    using Ch = DmaChannel<DmaRequestOf<DmaRequest::adc1>::controller, DmaRequestOf<DmaRequest::adc1>::channel>;
    (void)Adc<1>::sample_time(first, t);
    (void)Adc<1>::sample_time(second, t);
    const uint8_t order[2] = {first, second};
    (void)Adc<1>::sequence(order, 2);
    pair[0] = 0;
    pair[1] = 0;
    Ch::stop();
    (void)Ch::load(DmaTransfer{
        .peripheral = Adc<1>::data_address(),
        .memory = const_cast<uint16_t*>(pair),
        .count = 2,
        .config = {.direction = DmaDirection::peripheral_to_memory,
                   .circular = false,
                   .memory_to_memory = false,
                   .peripheral_increment = false,
                   .memory_increment = true,
                   .peripheral_width = DmaWidth::half,
                   .memory_width = DmaWidth::half,
                   .priority = DmaPriority::high},
    });
    (void)Adc<1>::dma(true);
    Adc<1>::clear_flags(AdcFlag::all);
    Adc<1>::start();
    // Two conversions, 42 us at the longest sampling time. A time-out
    // returns what the second slot holds, which the letters judge.
    (void)wait_until<Ruler>([] { return Ch::flag(DmaFlag::complete); }, 10'000u);
    Ch::stop();
    (void)Adc<1>::dma(false);
    return pair[1];
}

/// The converter up on this suite's tree, with everything off but what
/// the caller asks for.
bool bring_up(const AdcConfig& cfg = AdcConfig{.internal_sources = true}) {
    return Adc<1>::init(clock, cfg);
}

/// The same for either converter: ADC2 has no internal sources (TSVREFE
/// is ADC1's, 12.3.3), so its configuration drops them.
template <uint8_t n>
bool bring_up_n(AdcConfig cfg = AdcConfig{.internal_sources = true}) {
    if constexpr (n == 2u) {
        cfg.internal_sources = false;
    }
    return Adc<n>::init(clock, cfg);
}

// ===========================================================================
// a - the power-up, the calibration, and the first conversion
// ===========================================================================
void ta_calibration() {
    all_off();
    Adc<1>::bus_clock(true);
    Adc<1>::reset();

    // The calibration by hand, so its two halves and their cost are
    // visible: RSTCAL first, then CAL, each cleared by the hardware.
    AdcRegs& r = Adc<1>::regs();
    r.CTLR2 = adc_exttrig | adc_extsel_mask;
    // Each step bounded at 1 ms: ADON reads back at once, and the
    // calibration's two halves take microseconds (tCAL, 8 us at most).
    Stopwatch<Ruler> power;
    power.start();
    r.CTLR2 = r.CTLR2 | adc_adon;
    const bool powered = wait_until<Ruler>([&r] { return (r.CTLR2 & adc_adon) != 0u; }, 1000u);
    const uint32_t power_us = elapsed_us(power);
    spin_us<Ruler>(10);
    const uint16_t before = static_cast<uint16_t>(r.RDATAR & 0xFFFFu);

    Stopwatch<Ruler> cal;
    cal.start();
    r.CTLR2 = r.CTLR2 | adc_rstcal;
    const bool rstcal_done =
        wait_until<Ruler>([&r] { return (r.CTLR2 & adc_rstcal) == 0u; }, 1000u);
    const uint32_t rstcal_us = elapsed_us(cal);

    cal.start();
    r.CTLR2 = r.CTLR2 | adc_cal;
    const bool cal_done = wait_until<Ruler>([&r] { return (r.CTLR2 & adc_cal) == 0u; }, 1000u);
    const uint32_t cal_us = elapsed_us(cal);
    const uint16_t code = static_cast<uint16_t>(r.RDATAR & 0xFFFFu);

    print(serial, "  ADON ", powered ? "acknowledged" : "NEVER ACKNOWLEDGED", " in ", power_us,
          " us; RSTCAL ", rstcal_us, " us, CAL ", cal_us,
          device::device_class == DeviceClass::v30x_d8
              ? " us (the datasheet's tCAL is 40 ADCCLK = 3.3 us at 12 MHz)"
              : " us (the datasheet's tCAL is 100 ADCCLK = 8 us at 12 MHz)",
          crlf);
    print(serial, "  the data register: ", before, " before the calibration, ", code, " after",
          crlf);
    bench.verdict("ADON reads back set, and RSTCAL is cleared by the hardware when the "
                  "calibration register is initialized",
                  powered && rstcal_done);
    bench.verdict("CAL is cleared by the hardware when the calibration itself is done",
                  cal_done);
    bench.verdict("and it leaves its code in the regular data register (12.2.2), which is "
                  "not what the register held before", code != before);

    // Now the driver's own init, which runs that order with the buffer
    // off and wakes the internal sources afterwards.
    const bool up = bring_up();
    bench.verdict("the driver's init brings the converter up on a clock it is in "
                  "specification on and runs the calibration itself",
                  up);
    print(serial, "  ADCCLK ", SysClock::adc_hz / 1000u, " kHz from PCLK2 ",
          SysClock::pclk2_hz / 1'000'000u, " MHz; the calibration code now ",
          Adc<1>::calibration_code(), crlf);

    Adc<1>::sample_time_all(adc_sample_longest);
    Adc<1>::select(AdcInput::vrefint);
    const uint16_t vref_counts = Adc<1>::read_settled(4);
    measured_vdda_mv = Adc<1>::vdda_mv(vref_counts);
    print(serial, "  VREFINT reads ", vref_counts, " counts, which puts VDDA at ",
          measured_vdda_mv, " mV (the reference is 1.17..1.23 V, nominal 1.200)", crlf);
    // No tolerance is written for the board's 3.3 V regulator, so the
    // supply VREFINT implies is printed, not bounded; the reading is judged
    // by what it is nearest: 1.2 V of a 3.3 V supply, or either rail.
    constexpr uint16_t vref_or_rail[3] = {
        0, static_cast<uint16_t>(1200UL * 4095UL / nominal_vdda_mv), 4095};
    bench.verdict("VREFINT converts on channel 17 with the internal sources woken - its "
                  "reading nearer 1.2 V of the board's 3.3 V than either rail",
                  nearest(vref_counts, vref_or_rail) == 1u);

    all_off();
}

// ===========================================================================
// b - the temperature sensor
// ===========================================================================
void tb_temperature() {
    all_off();
    const bool up = bring_up();
    Adc<1>::sample_time_all(adc_sample_longest);
    const uint32_t sample_ns = adc_conversion_ns(adc_sample_longest, SysClock::adc_hz);

    Adc<1>::select(AdcInput::vrefint);
    const uint16_t vref_counts = Adc<1>::read_settled(4);
    Adc<1>::select(AdcInput::temperature);
    const uint16_t counts = Adc<1>::read_settled(4);
    const uint16_t mv = Adc<1>::millivolts(counts, measured_vdda_mv);
    const int32_t centi = Adc<1>::temperature_centi_c(counts, measured_vdda_mv);

    print(serial, "  channel 16 reads ", counts, " counts = ", mv, " mV at a conversion of ",
          sample_ns / 1000u, ".", (sample_ns % 1000u) / 100u,
          " us (12.2.6 asks for 17.1 us of sampling); VREFINT, just before, ", vref_counts,
          " counts", crlf);
    print(serial, "  which the datasheet's typical slope makes ", centi / 100, ".",
          (centi < 0 ? -centi : centi) % 100, " degrees Celsius", crlf);
    print(serial, "  V25 is 1.34..1.46 V and the slope 3.8..4.7 mV/C, so an ABSOLUTE "
                  "temperature from an uncharacterized part is worth about twelve degrees",
          crlf);
    bench.verdict("the converter is up and the sensor's channel answers", up);
    bench.verdict("the temperature the datasheet's typical numbers give is inside the part's "
                  "own operating range of -40 to 85 degrees",
                  centi > -4000 && centi < 8500);
    bench.verdict("and the sensor reads ABOVE the reference, as the datasheet has it: 1.40 V "
                  "nominal against VREFINT's 1.20, which is how a reader tells the two "
                  "internal channels apart with no wire",
                  counts > vref_counts);

    all_off();
}

// ===========================================================================
// c - two known levels, and the sampling ladder against table 4-28
// ===========================================================================
void tc_levels() {
    all_off();
    (void)bring_up(AdcConfig{.scan = true, .internal_sources = true});
    Adc<1>::sample_time_all(adc_sample_longest);
    drive_levels();

    const uint16_t high = primed_read(ch_high);
    Adc<1>::select_channel(ch_high);
    (void)Adc<1>::read();
    const uint16_t low = Adc<1>::read_settled(2, 0x100000UL);
    // The pad at ground, read after the pad at the rail, so neither
    // figure is the capacitor's memory of the other.
    Adc<1>::select_channel(ch_low);
    const uint16_t ground = Adc<1>::read_settled(2);
    (void)low;

    print(serial, "  a push-pull output HIGH reads ", high, " counts = ",
          Adc<1>::millivolts(high, measured_vdda_mv), " mV; the same pad LOW reads ", ground,
          " counts", crlf);
    // THE LEVELS ARE CLASSIFIED (nearest()): how close to 4095 and to 0 a
    // hard source reads is the converter's gain and offset error, for
    // which no figure is written here on the CH32V203 and only the offset
    // (4 LSB, table 4-43) on the CH32V303 - so each reading is judged by
    // which end of the scale it is nearer, and printed.
    constexpr uint16_t ends[2] = {0, 4095};
    bench.verdict("a pad driven by its own port at the rail reads the full-scale end (a few "
                  "tens of ohms is a source every sampling time settles)",
                  nearest(high, ends) == 1u);
    bench.verdict("and at ground it reads the zero end", nearest(ground, ends) == 0u);

    // The weak pull as a source. THE PAD STAYS A PULLED INPUT: analog
    // mode would take the pull away with the input driver (10.2.7).
    HighPin::input(PinPull::up);
    spin_us<Ruler>(1000);
    uint16_t ladder[8] = {};
    uint16_t parked[8] = {};
    for (uint8_t code = 0; code < 8u; ++code) {
        const AdcSampleTime t = static_cast<AdcSampleTime>(code);
        ladder[code] = scan_pair(ch_low, ch_high, t);
        (void)Adc<1>::sample_time(ch_high, t);
        parked[code] = primed_read(ch_high);
    }
    print(serial, "  the same pad held by its own pull-up (30..50 kOhm), converted RIGHT "
                  "AFTER the grounded pad in one scanned sequence:", crlf);
    print(serial, "    1.5c ", ladder[0], "  7.5c ", ladder[1], "  13.5c ", ladder[2],
          "  28.5c ", ladder[3], crlf);
    print(serial, "    41.5c ", ladder[4], "  55.5c ", ladder[5], "  71.5c ", ladder[6],
          "  239.5c ", ladder[7], crlf);
    print(serial, "  and the same thing with the two channels SELECTED SEPARATELY, so the "
                  "multiplexer sat on the pad for the microseconds a polled read costs:",
          crlf);
    print(serial, "    1.5c ", parked[0], "  7.5c ", parked[1], "  13.5c ", parked[2],
          "  28.5c ", parked[3], crlf);
    print(serial, "    41.5c ", parked[4], "  55.5c ", parked[5], "  71.5c ", parked[6],
          "  239.5c ", parked[7], crlf);
    print(serial, "  table 4-28 settles 0.4k at 1.5 cycles and 50k at 55.5, and calls the two "
                  "longest times invalid because the source they would settle is beyond the "
                  "50 kOhm the converter is rated for at all",
          crlf);

    // Whether the ladder ever steps down is PRINTED, not judged: each rung
    // is one conversion, and near the rail two rungs differ by the
    // converter's noise, for which no figure is written here (tables 4-28
    // and 4-43 give the settling and the static errors, not a reading's
    // spread) - so no allowance for it can be derived.
    uint16_t worst_descent = 0;
    for (uint8_t i = 1; i < 8u; ++i) {
        if (ladder[i] < ladder[i - 1] &&
            static_cast<uint16_t>(ladder[i - 1] - ladder[i]) > worst_descent) {
            worst_descent = static_cast<uint16_t>(ladder[i - 1] - ladder[i]);
        }
    }
    print(serial, "  the largest step DOWN the scanned ladder: ", worst_descent, " counts",
          crlf);
    // The pulled pad at the longest time is judged by which of the two
    // driven levels just read it is nearer (nearest()): how far short of
    // the driven rail a 30 to 50 kOhm pull leaves it is the pad's leakage,
    // which no figure written here gives. The shortest time is printed,
    // not judged: a 40 kOhm source into the sample-and-hold for 125 ns
    // would by its RC reach under half the scale, and the three dies read
    // a quarter, three quarters and nothing of it - a finding.
    const uint16_t driven[2] = {ground, high};
    print(serial, "  the longest time reads ", ladder[7], " against the driven rail's ", high,
          "; FINDING: the shortest reads ", ladder[0], crlf);
    bench.verdict("a pad in PULLED INPUT mode is an analog source: the converter reads it "
                  "through the pad whatever the digital mode says - at the longest sampling "
                  "time nearer the driven rail than ground",
                  nearest(ladder[7], driven) == 1u);
    // WHAT A PARKED MULTIPLEXER BUYS A 1.5-CYCLE READ, on every part: the
    // same polled read with the time the multiplexer sits on the pad
    // before the start printed beside it - 0, 2, 20 and 200 us of it,
    // after the grounded channel. The dies measured differ (near full
    // scale on the CH32V203C8T6, from three quarters to a few per cent
    // short of the rail on the CH32V303CBT6, a quarter however long the
    // park on the CH32V303VCT6), what the sample-and-hold
    // does between conversions is stated in no chapter, and nothing in
    // brio depends on it: a FINDING printed, not a verdict.
    constexpr uint32_t dwell_us[4] = {0, 2, 20, 200};
    uint16_t dwelt[4] = {};
    (void)Adc<1>::sample_time(ch_high, AdcSampleTime::cycles1_5);
    for (uint8_t i = 0; i < 4u; ++i) {
        Adc<1>::select_channel(ch_low);
        (void)Adc<1>::read();
        Adc<1>::select_channel(ch_high);
        spin_us<Ruler>(dwell_us[i]);
        dwelt[i] = Adc<1>::read();
    }
    print(serial, "  at 1.5 cycles with the multiplexer parked on the pad 0, 2, 20 and 200 us "
                  "before the start: ",
          dwelt[0], " ", dwelt[1], " ", dwelt[2], " ", dwelt[3], crlf);
    print(serial, "  FINDING: at 1.5 cycles the parked read is ", parked[0], " against ",
          ladder[0], " scanned and the rail's ", parked[7],
          " (what the sample-and-hold does between conversions: a finding, not a verdict)",
          crlf);

    HighPin::input(PinPull::down);
    spin_us<Ruler>(1000);
    (void)Adc<1>::sample_time(ch_high, adc_sample_longest);
    Adc<1>::select_channel(ch_high);
    (void)Adc<1>::read();
    const uint16_t pulled_down = Adc<1>::read_settled(2);
    print(serial, "  pulled DOWN, at the longest sampling time: ", pulled_down, " counts",
          crlf);
    bench.verdict("the same pad pulled down reads ground - nearer it than the driven rail",
                  nearest(pulled_down, driven) == 0u);

    all_off();
}

// ===========================================================================
// d - the stream: scan + DMA + the ping-pong engine behind a relay
// ===========================================================================
/// Every event still queued for the kernel's active objects, served: what
/// the relay lent comes back to the source (its release at the dispatch
/// after the subscriber's), and nothing of this run is left in a queue for
/// the next one. Bounded: each turn serves one event, and a stopped source
/// gives the relay at most its two blocks to lend.
void drain_kernel() {
    for (uint16_t turns = 0; turns < 64u && System::step(); ++turns) {
    }
}

void td_stream() {
    // THE STATE A RUN BEFORE MAY HAVE LEFT, printed: events still queued for
    // the consumer or the relay (a BlockReady lent from the last stream and
    // never served points into the buffers the new stream will write), and
    // blocks of the last stream still handed over.
    const bool consumer_clean = Consumer::queue.empty();
    const bool relay_clean = Relay::queue.empty();
    const uint8_t held_before = Source::pending();
    print(serial, "  before the run: the consumer's queue ", consumer_clean ? "empty" : "HOLDING EVENTS",
          ", the relay's ", relay_clean ? "empty" : "HOLDING EVENTS", ", blocks still handed over ",
          held_before, crlf);
    all_off();
    drive_levels();
    (void)bring_up(AdcConfig{.scan = true, .dma = true, .internal_sources = true});
    Adc<1>::sample_time_all(adc_sample_longest);

    // The kernel FIRST: the sampler in the pack selects its own first
    // input when it initializes, and a sequence written before that
    // would be the one this letter never sees again.
    System::init_all();

    // Four channels with four known levels: the rail, ground, the
    // reference and the sensor.
    const uint8_t order[4] = {ch_high, ch_low, ch_vref, ch_temp};
    const bool seq = Adc<1>::sequence(order, 4);

    reset_counters();
    // The stream started whole: the converter quiet, the engine live, then
    // the converter (Adc::start_stream()).
    const bool started = Adc<1>::start_stream<Source>(blocks) == AdcStreamStart::started;

    Stopwatch<Ruler> run;

    run.start();
    while (blocks_seen < 4u && run.elapsed() < us_cycles<Ruler>(200'000UL)) {
        System::step();
    }
    const uint32_t took_us = elapsed_us(run);
    const uint32_t overruns_kept = Source::overruns();
    const uint16_t torn_kept = blocks_torn;
    // A BLOCK TORN BY THE REAL ENGINE, told through the relay: the consumer
    // holds one block 400 us inside its dispatch, past the source's one
    // block's time after the next began (8 x 21 us = 168 us), so the circular
    // channel comes round to it while it is held; the relay's release at its
    // next dispatch finds it torn and publishes BlockTorn. 50 ms allowed.
    consumer_dawdle_us = 400;
    const bool told_torn = wait_until<Ruler>([] {
        System::step();
        return blocks_torn != 0u;
    }, 50'000u);
    // The stream stopped, then every event still queued served, so the loans
    // come back to the source: the relay that told BlockTorn lent the next
    // block in the same dispatch, and that loan would otherwise wait in the
    // consumer's queue for the next stream - and be read there over that
    // stream's buffers (measured: a second run of this letter in one boot
    // took a stale loan for its first block).
    // The source's count read here, before the second stream's start
    // begins a new count; the tears the drain delivers counted after it.
    const uint32_t overruns_told = Source::overruns();
    const uint16_t torn_told = blocks_torn;
    Adc<1>::continuous(false);
    Source::stop();
    drain_kernel();
    const uint16_t torn_drained = blocks_torn;
    const uint32_t overruns_drained = Source::overruns();
    const uint8_t held_after_drain = Source::pending();
    const uint16_t seen_first_run = blocks_seen;
    uint16_t first_run[block_elements] = {};
    for (uint8_t i = 0; i < block_elements; ++i) {
        first_run[i] = block_first[i];
    }

    // THE SAME STREAM AGAIN, in the same kernel: start_stream() over the
    // first stream's buffers, and its first block judged by the consumer as
    // the first one was - which a loan left from the first stream would have
    // taken the place of. Two blocks in 50 ms.
    blocks_seen = 0;
    for (uint8_t i = 0; i < block_elements; ++i) {
        block_first[i] = 0;
    }
    const bool again = Adc<1>::start_stream<Source>(blocks) == AdcStreamStart::started;
    const bool again_ran = wait_until<Ruler>([] {
        System::step();
        return blocks_seen >= 2u;
    }, 50'000u);
    uint16_t second_first[block_elements] = {};
    for (uint8_t i = 0; i < block_elements; ++i) {
        second_first[i] = block_first[i];
    }

    // A RESTART FROM INSIDE A SUBSCRIBER'S DISPATCH, a loan out: the consumer
    // starts the stream again while it holds the block it was just lent. The
    // start must not wait on the relay - which cannot run before this
    // dispatch ends - so it starts, voiding the old stream's loans; the
    // relay, finding its loan of the older stream at its next dispatch,
    // releases nothing into the new one and tells the consumer that block is
    // suspect (BlockTorn); and the new stream's first block comes in step.
    // 50 ms allowed.
    const uint16_t voided_before_restart = blocks_voided;
    restart_result = 0xFF;
    restart_in_dispatch = true;
    const bool restarted_ran = wait_until<Ruler>([] {
        System::step();
        return restart_result != 0xFFu && blocks_seen >= 2u;
    }, 50'000u);
    uint16_t third_first[block_elements] = {};
    for (uint8_t i = 0; i < block_elements; ++i) {
        third_first[i] = block_first[i];
    }
    const bool told_voided = blocks_voided > voided_before_restart;
    const uint32_t laps_first_new = laps_at_first_after_restart;

    // A RESTART ON A TEAR, from the BlockTorn handler (the reviewer's case):
    // the consumer holds one block 400 us, the relay tells the tear, and the
    // consumer's restart-on-tear policy starts the stream again inside that
    // BlockTorn. The relay lends nothing in a dispatch that tells, so no
    // BlockReady of the old stream can be queued behind it; the policy
    // restarts once - a void would not trigger it - and the new stream's
    // first block reads in step, no loan read as null. 50 ms allowed.
    const uint16_t stale_before = stale_loans;
    tear_restarts = 0;
    tear_restart_result = 0xFF;
    restart_on_tear = true;
    consumer_dawdle_us = 400;
    const bool tear_restarted = wait_until<Ruler>([] {
        System::step();
        return tear_restarts != 0u && blocks_seen >= 2u;
    }, 50'000u);
    uint16_t fourth_first[block_elements] = {};
    for (uint8_t i = 0; i < block_elements; ++i) {
        fourth_first[i] = block_first[i];
    }
    // Two blocks more with nothing held: the policy must not run again.
    (void)wait_until<Ruler>([] {
        System::step();
        return blocks_seen >= 4u;
    }, 10'000u);
    const uint8_t tear_restarts_seen = tear_restarts;
    const uint16_t stale_in_tear = static_cast<uint16_t>(stale_loans - stale_before);
    restart_on_tear = false;
    Adc<1>::continuous(false);
    Source::stop();
    drain_kernel();
    (void)Adc<1>::dma(false);
    // Each source of the sequence read ALONE, after the grounded pad as the
    // sequence takes it: the references the block's samples are attributed
    // to (nearest()).
    uint16_t refs[4] = {};
    for (uint8_t i = 0; i < 4u; ++i) {
        refs[i] = primed_read(order[i]);
    }

    print(serial, "  ", seen_first_run, " blocks of ", block_elements, " samples lent in ",
          took_us, " us; the engine counted ", Source::laps(), " laps and ",
          Source::overruns(), " overruns", crlf);
    print(serial, "  the first block: ", first_run[0], " ", first_run[1], " ",
          first_run[2], " ", first_run[3], " ", first_run[4], " ", first_run[5], " ",
          first_run[6], " ", first_run[7], crlf);
    print(serial, "  the sequence was the rail, ground, VREFINT, the sensor - twice; each read "
                  "alone: ", refs[0], " ", refs[1], " ", refs[2], " ", refs[3], crlf);

    bench.verdict("the regular sequence takes four channels", seq);
    bench.verdict("the ping-pong engine starts on the channel the ADC's request is wired to",
                  started);
    bench.verdict("and four blocks reach a subscriber as loans through the relay, in a real "
                  "kernel",
                  seen_first_run >= 4u);
    bool pattern = true;
    for (uint8_t i = 0; i < 8u; ++i) {
        pattern = pattern && nearest(first_run[i], refs) == i % 4u;
    }
    bench.verdict("the samples inside a block are the sequence's own channels in order: each "
                  "nearest the level its own source reads alone",
                  pattern);
    bool pattern_again = true;
    for (uint8_t i = 0; i < 8u; ++i) {
        pattern_again = pattern_again && nearest(second_first[i], refs) == i % 4u;
    }
    print(serial, "  the same stream again in the same kernel (", held_after_drain,
          " blocks still handed over after the drain): its first block ", second_first[0], " ",
          second_first[1], " ", second_first[2], " ", second_first[3], " ", second_first[4], " ",
          second_first[5], " ", second_first[6], " ", second_first[7], crlf);
    bench.verdict("A SECOND STREAM IN THE SAME KERNEL starts on its own first conversion: every loan of the "
                  "first came back before it (the queues served, nothing handed over), and its first block "
                  "is the sequence's channels in order",
                  held_after_drain == 0u && again && again_ran && pattern_again);
    bool pattern_third = true;
    for (uint8_t i = 0; i < 8u; ++i) {
        pattern_third = pattern_third && nearest(third_first[i], refs) == i % 4u;
    }
    print(serial, "  restarted from inside the consumer's dispatch, a loan out: start_stream() answered ",
          restart_result, " (0: started), the voided loan ", told_voided ? "told as BlockTorn" : "NOT TOLD",
          ", the new stream's first block ", third_first[0], " ", third_first[1], " ", third_first[2], " ",
          third_first[3], " ...", crlf);
    // NOTHING RELEASED INTO THE NEW STREAM, judged on the chip: the consumer
    // held its dispatch one block's time after the restart, so the new
    // stream's first block was handed over before the relay returned the old
    // loan; had that return released into the new stream, the first block
    // the consumer read would be the second (laps 2 or more), the first
    // popped unread. Laps 1 at the first read: nothing popped.
    bench.verdict("A RESTART FROM INSIDE A SUBSCRIBER'S DISPATCH, A LOAN OUT, starts at once - nothing waits "
                  "on the relay - the voided loan told to the subscriber as a void, nothing released into "
                  "the new stream (its first block the one first read), which is the sequence's channels "
                  "in order",
                  restarted_ran && restart_result == static_cast<uint8_t>(AdcStreamStart::started) &&
                      told_voided && laps_first_new == 1u && pattern_third);
    bool pattern_fourth = true;
    for (uint8_t i = 0; i < 8u; ++i) {
        pattern_fourth = pattern_fourth && nearest(fourth_first[i], refs) == i % 4u;
    }
    print(serial, "  restarted on a tear inside the BlockTorn handler: start_stream() answered ",
          tear_restart_result, ", restarts ", tear_restarts_seen, ", loans read as null ", stale_in_tear,
          ", the new stream's first block ", fourth_first[0], " ", fourth_first[1], " ", fourth_first[2], " ",
          fourth_first[3], " ...", crlf);
    bench.verdict("A RESTART ON A TEAR, FROM THE BlockTorn HANDLER, reads no stale block: the relay lent "
                  "nothing behind the tear it told, no loan read as null, the policy restarted once - no "
                  "void taken for a tear - and the new stream's first block is the sequence in order",
                  tear_restarted && tear_restart_result == static_cast<uint8_t>(AdcStreamStart::started) &&
                      tear_restarts_seen == 1u && stale_in_tear == 0u && pattern_fourth);
    bench.verdict("no lap was skipped and no block torn while the kernel kept up - the relay told the "
                  "subscriber of no torn block",
                  overruns_kept == 0u && torn_kept == 0u);
    print(serial, "  a block held 400 us inside the consumer's dispatch: ", told_torn ? "told torn" : "NOT TOLD",
          " (BlockTorn x", torn_told, " then x", torn_drained, " once the queues were served), the source's "
          "overruns ", overruns_kept, " -> ", overruns_told, " -> ", overruns_drained, crlf);
    // EVERY TOLD TEAR IS ONE THE SOURCE COUNTED: a release answers false only
    // for a block the channel wrote under its holder, counted then as an
    // overrun - so the BlockTorns, the first one and those the drain served,
    // are no more than the overruns counted since the stream began.
    bench.verdict("A BLOCK THE ENGINE WROTE UNDER ITS HOLDER reaches the subscriber as BlockTorn through the "
                  "relay, the source counting it - no BlockTorn the source did not count",
                  told_torn && overruns_told > overruns_kept &&
                      static_cast<uint32_t>(torn_drained) <= overruns_drained - overruns_kept);

    // THE OVERRUN THE CONTRACT PROMISES: with nobody releasing, both blocks
    // are handed over and held; the next mark sends the circular channel
    // into a held block, written under its holder, and the engine counts it
    // and has its release() answer false - never a torn block passed off as
    // good. No relay here: the letter is the consumer.
    Source::stop();
    reset_counters();
    stream_direct = true;
    (void)Adc<1>::sequence(order, 4);   // the reads alone above left one channel selected
    (void)Adc<1>::start_stream<Source>(blocks);
    const bool stalled = wait_until<Ruler>([] { return Source::stalled(); }, 100'000u);
    // Two blocks more - 2 x 8 conversions of 21 us, 336 us - and the channel
    // has been through both held blocks: 2 ms.
    spin_us<Ruler>(2'000);
    const uint32_t overruns = Source::overruns();
    const uint8_t pending = Source::pending();
    // Each block taken (ready()) before it is released: release() pops only
    // a block taken in this stream.
    (void)Source::ready();
    const bool first_good = Source::release();
    (void)Source::ready();
    const bool second_good = Source::release();
    // The stream runs on: a fresh block handed over within two blocks'
    // time, 336 us; 1 ms allowed.
    const bool handed_again = wait_until<Ruler>([] { return Source::ready() != nullptr; }, 1'000u);
    const bool fresh_good = Source::release();
    const uint32_t laps_after = Source::laps();
    Adc<1>::continuous(false);
    stream_direct = false;

    print(serial, "  with nobody releasing: ", overruns, " overrun(s), ", pending,
          " blocks held, stalled=", stalled ? 1 : 0, "; their releases ", first_good ? "good" : "TORN",
          " and ", second_good ? "good" : "TORN", ", the next block ", handed_again ? "handed over, " : "NOT HANDED, ",
          fresh_good ? "good" : "TORN", ", ", laps_after, " laps", crlf);
    bench.verdict("A CONSUMER THAT HOLDS BOTH BLOCKS PAST A BLOCK'S TIME has them written under it by the "
                  "circular channel - counted as overruns, each release() answering false - and never "
                  "a torn block reported good",
                  stalled && overruns >= 2u && pending == 2u && !first_good && !second_good);
    bench.verdict("and the stream runs on: the next block is handed over and released good",
                  handed_again && fresh_good && laps_after > 4u);

    // WHAT A CIRCULAR SOURCE CANNOT DO, measured on this silicon - and why
    // this one counts a tear instead of preventing it. The question is not about the ADC's pace: it is how far
    // THE CONTROLLER runs past the half-transfer edge before the
    // fastest possible reader - its own handler - can stop it. So the
    // measurement is a block at the controller's own speed, memory to
    // memory, with the half interrupt armed and a handler whose whole
    // body is read-and-disable.
    Source::stop();
    Pfic::disable(dma_channel_irq(Source::controller, Source::channel));
    tear_left = 0;
    tear_seen = false;
    using Tear = DmaChannel<1, 2>;
    Tear::stop();
    Tear::arm(DmaFlag::half, true);
    Pfic::enable(Tear::irq());
    const bool loaded = Tear::load(DmaTransfer{
        .peripheral = const_cast<uint16_t*>(tear_source),
        .memory = const_cast<uint16_t*>(tear_dest),
        .count = tear_items,
        .config = {.direction = DmaDirection::peripheral_to_memory,
                   .circular = false,
                   .memory_to_memory = true,
                   .peripheral_increment = true,
                   .memory_increment = true,
                   .peripheral_width = DmaWidth::half,
                   .memory_width = DmaWidth::half,
                   .priority = DmaPriority::very_high},
    });
    // tear_seen, judged below, is the answer.
    (void)wait_until<Ruler>([] { return tear_seen; }, 10'000u);
    Pfic::disable(Tear::irq());
    const uint16_t half_items = tear_items / 2u;
    const uint16_t past =
        tear_left < half_items ? static_cast<uint16_t>(half_items - tear_left) : uint16_t{0};

    print(serial, "  a block at the CONTROLLER's own speed, stopped by the handler of its own "
                  "half flag: ",
          past, " of the next ", half_items, " items had already landed", crlf);
    bench.verdict("the half flag reaches a handler", loaded && tear_seen);
    bench.verdict("and by the time that handler - the fastest reader there is - has the "
                  "channel disabled, the controller has already written into the half beyond "
                  "the edge: which is why a circular block source cannot promise a held "
                  "block untouched, and counts the tear instead",
                  past > 0u);

    Tear::stop();
    all_off();
}

// ===========================================================================
// e - the injected group
// ===========================================================================
template <uint8_t n = 1>
void te_injected() {
    using A = Adc<n>;
    all_off();
    adc2_live = n == 2u;
    drive_levels();
    (void)bring_up_n<n>(AdcConfig{.scan = true, .internal_sources = true});
    A::sample_time_all(adc_sample_longest);

    // The regular group converts the rail, continuously.
    A::select_channel(ch_high);
    A::continuous(true);
    A::clear_flags(AdcFlag::all);
    A::start();
    spin_us<Ruler>(500);
    // STRT is sticky - set at the start, cleared by software alone - so it
    // says the group started once, not that it runs: a conversion that
    // ends after EOC was cleared does (one takes 21 us here).
    A::clear_flags(AdcFlag::converted);
    const bool regular_running =
        wait_until<Ruler>([] { return A::flag(AdcFlag::converted); }, 500u);

    // The injected group: two channels, one of them offset.
    const uint8_t injected[2] = {ch_high, ch_low};
    const bool jseq = A::injected_sequence(injected, 2);
    constexpr uint16_t offset = 2000;
    const bool joff = A::injected_offset(0, offset);
    (void)A::injected_offset(1, 0);

    A::clear_flags(AdcFlag::injected);
    Pfic::enable(A::irq());
    A::interrupts(A::injected_interrupt, true);
    reset_counters();
    A::injected_start();
    // The first JEOC; then the group's time again before the count and
    // the results are read, so that a JEOC per conversion would have
    // entered the handler twice by then (two conversions: 42 us).
    const bool jeoc_came = wait_until<Ruler>([] { return jeoc_calls != 0u; }, 10'000u);
    spin_us<Ruler>(200);
    const uint16_t jeoc_seen = jeoc_calls;
    const int16_t first = A::injected_result(0);
    const int16_t second = A::injected_result(1);
    const bool jstrt = A::flag(AdcFlag::injected_started);
    spin_us<Ruler>(500);
    // Running again after the group: a regular conversion ends after EOC
    // is cleared, the group long over (EOC may also mark the injected
    // group's end).
    A::clear_flags(AdcFlag::converted);
    const bool regular_still =
        wait_until<Ruler>([] { return A::flag(AdcFlag::converted); }, 500u);

    A::continuous(false);
    A::interrupts(A::injected_interrupt, false);

    print(serial, "  the injected group: the rail less an offset of ", offset, " reads ", first,
          ", ground with no offset reads ", second, crlf);
    print(serial, "  JEOC reached its handler ", jeoc_seen,
          " time(s) for the two-conversion group", crlf);
    bench.verdict("the injected sequence takes two channels and an offset", jseq && joff);
    bench.verdict("a regular conversion was running when the injected group was started",
                  regular_running);
    bench.verdict("JSTRT says the injected group started", jstrt);
    bench.verdict("JEOC reaches its handler ONCE for the whole group, not once per "
                  "conversion (12.3.1: the flag is the group's)",
                  jeoc_came && jeoc_seen == 1u);
    bench.verdict("the first conversion's result is the raw datum LESS the offset, and the "
                  "register carries the sign",
                  first > 1900 && first < 2200);
    bench.verdict("the second, with no offset, is ground", second >= -20 && second <= 40);
    bench.verdict("and the regular conversion is still running afterwards: the injected "
                  "group preempted it and gave it back",
                  regular_still);

    all_off();
}

// ===========================================================================
// f - the analog watchdog
// ===========================================================================
template <uint8_t n = 1>
void tf_watchdog() {
    using A = Adc<n>;
    all_off();
    adc2_live = n == 2u;
    drive_levels();
    (void)bring_up_n<n>();
    A::sample_time_all(adc_sample_longest);
    Pfic::enable(A::irq());
    reset_counters();

    // A window below the rail: the driven pad is outside it.
    (void)A::watchdog(AdcWatchdogConfig{
        .low = 0, .high = 2000, .channel = ch_high, .interrupt = true});
    A::clear_flags(AdcFlag::watchdog);
    A::select_channel(ch_high);
    (void)A::read();
    const uint16_t above = awd_calls;
    const bool flag_above = awd_calls != 0u;

    // The same window around it: inside, so nothing fires.
    A::clear_flags(AdcFlag::watchdog);
    reset_counters();
    A::watchdog_thresholds(2000, adc_max_count);
    (void)A::read();
    (void)A::read();
    const bool quiet_inside = awd_calls == 0u;

    // The pad taken to ground by the port: now it is below the window.
    reset_counters();
    HighPin::output(false);
    spin_us<Ruler>(1000);
    (void)A::read();
    const bool flag_below = awd_calls != 0u;
    const uint16_t low_reading = A::result_counts();

    // The channel select: guard channel 1 alone and convert channel 2,
    // which is outside the window and must raise nothing.
    reset_counters();
    A::clear_flags(AdcFlag::watchdog);
    A::select_channel(ch_low);
    (void)A::read();
    (void)A::read();
    const bool other_channel_quiet = awd_calls == 0u;
    const uint8_t guarded = A::watchdog_channel();

    // The same channel with the watchdog widened to every channel.
    reset_counters();
    A::watchdog_off();
    (void)A::watchdog(
        AdcWatchdogConfig{.low = 2000, .high = adc_max_count, .interrupt = true});
    A::clear_flags(AdcFlag::watchdog);
    (void)A::read();
    const bool all_channels = awd_calls != 0u;

    print(serial, "  thresholds 0..2000 over the rail: the flag reached its handler ", above,
          " time(s); the pad then taken to ground read ", low_reading,
          " under a 2000..4095 window", crlf);
    print(serial, "  the guarded channel reads back as ", guarded, crlf);
    bench.verdict("a conversion ABOVE the high threshold raises the watchdog and its "
                  "interrupt",
                  flag_above);
    bench.verdict("a conversion inside the window raises nothing", quiet_inside);
    bench.verdict("a conversion BELOW the low threshold raises it too - the window is a "
                  "band, not a ceiling",
                  flag_below);
    bench.verdict("with AWDSGL and a channel number, a conversion of ANOTHER channel outside "
                  "the window raises nothing",
                  other_channel_quiet && guarded == ch_high);
    bench.verdict("and with the single-channel bit dropped, every regular channel is guarded",
                  all_channels);

    A::watchdog_off();
    all_off();
}

// ===========================================================================
// g - the triggers
// ===========================================================================
template <uint8_t n = 1>
void tg_triggers() {
    using A = Adc<n>;
    all_off();
    adc2_live = n == 2u;
    drive_levels();
    (void)bring_up_n<n>();
    A::sample_time(ch_high, AdcSampleTime::cycles28_5);
    A::select_channel(ch_high);
    Pfic::enable(A::irq());
    A::interrupts(A::converted_interrupt, true);

    // A timer's TRGO at a known rate. TIM3 counts TIMxCLK, which this
    // tree makes 96 MHz (PB1 is divided, so its timers are doubled).
    constexpr uint32_t trigger_hz = 2000;
    constexpr uint16_t psc = static_cast<uint16_t>(tim_hz / 1'000'000u - 1u);   // 1 MHz
    constexpr uint32_t arr = 1'000'000UL / trigger_hz;
    Pacer::init();
    (void)Pacer::configure(TimConfig{.prescaler = psc, .period = arr - 1u});
    const bool master = Pacer::master(TimMasterMode::update);
    A::trigger(AdcTrigger::tim3_trgo);

    reset_counters();
    A::clear_flags(AdcFlag::all);
    Pacer::enable(true);
    Stopwatch<Ruler> span;
    span.start();
    while (span.elapsed() < us_cycles<Ruler>(200'000UL)) {
    }
    const uint32_t window_us = elapsed_us(span);
    Pacer::enable(false);
    const uint16_t timed = eoc_calls;
    const uint32_t expected = (trigger_hz * window_us) / 1'000'000UL;

    print(serial, "  TIM3's update at ", trigger_hz, " Hz paced ", timed, " conversions in ",
          window_us, " us (", expected, " expected); the timer counts ", tim_hz / 1'000'000u,
          " MHz", crlf);
    bench.verdict("the timer's TRGO is a trigger source of the regular group", master);
    // THE COUNT. Timer, converter and ruler run from one HSI-derived tree,
    // so no clock tolerance enters. An update every 500 us from CEN
    // (configure()'s UG went out before the trigger was selected), the
    // window at least 200000 us and a spin's lateness - a few microseconds
    // - more: `expected` triggers, the last one within microseconds of the
    // stop, its conversion (28.5 + 12.5 ADCCLK, 3.4 us) and its handler
    // done before the count is read or not. So `expected` or one fewer.
    bench.verdict("and it paces the converter at its own rate: one conversion a trigger in "
                  "the window, the last one's ending before or after the stop",
                  timed + 1u >= expected && timed <= expected);

    // The EXTI line. Code 110 is EXTI line 11 unless AFIO hands it to
    // TIM8's TRGO, which the CH32V303RC and VC can and letter m
    // measures; `exti11` is the spelling that clears that field. The pad
    // raising it is one of our own, toggled by the CPU.
    A::trigger(AdcTrigger::exti11);
    ExtiPin::output(false);
    const bool selected = Exti::select(adc_regular_exti_line, 'B');
    (void)Exti::sense(adc_regular_exti_line, ExtiSense::rising);

    constexpr uint16_t edges = 20;
    uint16_t with_nothing = 0;
    uint16_t with_event = 0;
    uint16_t with_interrupt = 0;

    reset_counters();
    for (uint16_t i = 0; i < edges; ++i) {
        ExtiPin::set();
        spin_us<Ruler>(200);
        ExtiPin::clear();
        spin_us<Ruler>(200);
    }
    with_nothing = eoc_calls;

    (void)Exti::event(adc_regular_exti_line, true);
    reset_counters();
    for (uint16_t i = 0; i < edges; ++i) {
        ExtiPin::set();
        spin_us<Ruler>(200);
        ExtiPin::clear();
        spin_us<Ruler>(200);
    }
    with_event = eoc_calls;
    (void)Exti::event(adc_regular_exti_line, false);

    Pfic::enable(Irq::exti15_10);
    (void)Exti::interrupt(adc_regular_exti_line, true);
    reset_counters();
    for (uint16_t i = 0; i < edges; ++i) {
        ExtiPin::set();
        spin_us<Ruler>(200);
        ExtiPin::clear();
        spin_us<Ruler>(200);
    }
    with_interrupt = eoc_calls;
    (void)Exti::interrupt(adc_regular_exti_line, false);

    print(serial, "  ", edges, " rising edges on the pad of EXTI line 11 started ",
          with_nothing, " conversions with the line only sensed, ", with_event,
          " with its EVENT enabled and ", with_interrupt, " with its INTERRUPT enabled (",
          exti_calls, " line interrupts taken)", crlf);
    bench.verdict("the line is selected onto this pad's port", selected);
    bench.verdict("an edge on a line that is only SENSED starts nothing: a flag nobody "
                  "unmasked reaches no peripheral either",
                  with_nothing == 0u);
    bench.verdict("the EXTI line reaches the converter through its EVENT enable, and one "
                  "edge is one conversion",
                  with_event == edges);
    // Whether the line's INTERRUPT enable also reaches the converter is
    // stated in neither chapter 9 nor 12 and the dies measured answer
    // differently (not one conversion on the CH32V203C8T6 and the
    // CH32V303VCT6, one per edge on the CH32V303CBT6, where the pending
    // flag's rising is the trigger). Nothing in brio depends on it: the
    // driver selects the trigger and the program arms the line's EVENT.
    // Printed, not judged.
    print(serial, "  FINDING: the line's INTERRUPT enable ", with_interrupt == 0u ? "does NOT feed" :
                  with_interrupt == edges ? "FEEDS" : "feeds, for some edges,", " the converter", crlf);
    bench.verdict("its INTERRUPT enable runs the line's handler for every edge; whether it also "
                  "feeds the converter is the finding above, not a verdict: the dies measured differ",
                  exti_calls == edges);

    A::interrupts(A::converted_interrupt, false);
    all_off();
}

// ===========================================================================
// h - the dual mode
// ===========================================================================
void th_dual() {
    all_off();
    if constexpr (device::adc_count < 2u) {
        bench.skip("this part has one converter, so there is no dual mode to measure "
                   "(datasheet table 2-1)");
        return;
    } else {
        drive_levels();
        const bool up1 = bring_up(AdcConfig{.dma = true, .internal_sources = true});
        const bool up2 = Adc<2>::init(clock);
        Adc<1>::sample_time_all(adc_sample_longest);
        Adc<2>::sample_time_all(adc_sample_longest);

        // Two DIFFERENT pads, which is what 12.2.7's note asks for: the
        // master takes ground, the follower the rail - the follower's half
        // reads zero out of reset, so only a level it cannot hold by
        // default proves its datum arrived. One conversion: 21 us.
        Adc<1>::select_channel(ch_low);
        Adc<2>::select_channel(ch_high);
        const bool mode = Adc<1>::dual(AdcDualMode::regular_simultaneous);
        const AdcDualMode read_back = Adc<1>::dual();

        Adc<1>::clear_flags(AdcFlag::all);
        Adc<1>::start();
        const bool converted = wait_until<Ruler>([] { return Adc<1>::ready(); }, 10'000u);
        const uint32_t both = Adc<1>::data();
        const uint16_t master = static_cast<uint16_t>(both & adc_max_count);
        const uint16_t follower = static_cast<uint16_t>((both >> 16) & adc_max_count);

        // The same again with the DMA bit dropped: 12.2.7's note 1 says
        // it must be enabled to read the slave's datum on the master's
        // register, and this is what the silicon does about that. The
        // pads swapped, so the follower's half must CHANGE - from the
        // rail to ground - to say a new datum landed.
        (void)Adc<1>::dma(false);
        Adc<1>::select_channel(ch_high);
        Adc<2>::select_channel(ch_low);
        Adc<1>::clear_flags(AdcFlag::all);
        Adc<1>::start();
        const bool converted_again =
            wait_until<Ruler>([] { return Adc<1>::ready(); }, 10'000u);
        const uint32_t without_dma = Adc<1>::data();
        const uint16_t follower_without = static_cast<uint16_t>((without_dma >> 16) & adc_max_count);

        // Every other mode written and read back.
        bool all_modes = true;
        for (uint8_t code = 0; code <= 9u; ++code) {
            (void)Adc<1>::dual(AdcDualMode::independent);
            const AdcDualMode m = static_cast<AdcDualMode>(code);
            if (!Adc<1>::dual(m) || Adc<1>::dual() != m) {
                all_modes = false;
            }
        }
        const bool tenth_refused = !Adc<1>::dual(static_cast<AdcDualMode>(10));
        (void)Adc<1>::dual(AdcDualMode::independent);

        print(serial, "  regular simultaneous: the master's register reads ", hex(both),
              " - ground ", master, " in its low half, the rail ", follower, " in its high one",
              crlf);
        print(serial, "  with the DMA bit dropped and the pads swapped the high half reads ",
              follower_without, " (ground), where 12.2.7's note 1 says the bit is what "
              "publishes the follower's datum",
              crlf);
        bench.verdict("both converters come up on one clock", up1 && up2);
        bench.verdict("the dual-mode field takes the regular simultaneous code and reads it "
                      "back",
                      mode && read_back == AdcDualMode::regular_simultaneous);
        bench.verdict("one start converts BOTH: the master's own channel is ground",
                      converted && master <= 40u);
        bench.verdict("and the follower's channel, the rail, arrives in the upper half of the "
                      "master's data register",
                      converted && follower >= 4000u);
        bench.verdict("it arrives there with the DMA bit DROPPED too - the high half moves "
                      "from the rail to ground: 12.2.7's note about enabling the DMA is about "
                      "getting the pair into memory, not about the register carrying both "
                      "halves",
                      converted_again && follower_without <= 40u);
        bench.verdict("every one of the ten modes is written and read back, and an eleventh "
                      "code is refused",
                      all_modes && tenth_refused);

        all_off();
    }
}

// ===========================================================================
// i - discontinuous mode
// ===========================================================================
void ti_discontinuous() {
    all_off();
    drive_levels();
    (void)bring_up(AdcConfig{.scan = true, .dma = true, .discontinuous = 2});
    Adc<1>::sample_time_all(AdcSampleTime::cycles28_5);

    // Six conversions in pairs, stepped two at a time. The pairs are
    // rail-then-ground so that every subgroup carries both levels and a
    // block that stopped early cannot look like a block that did not.
    const uint8_t order[6] = {ch_high, ch_low, ch_high, ch_low, ch_high, ch_low};
    const bool seq = Adc<1>::sequence(order, 6);
    const uint8_t length = Adc<1>::sequence_length();

    // The DMA is the instrument: one request per CONVERSION, so what
    // lands after each trigger says how far the sequence walked.
    using Ch = DmaChannel<DmaRequestOf<DmaRequest::adc1>::controller, DmaRequestOf<DmaRequest::adc1>::channel>;
    for (uint8_t i = 0; i < 6u; ++i) {
        captured[i] = 0xFFFFu;
    }
    Ch::stop();
    (void)Ch::load(DmaTransfer{
        .peripheral = Adc<1>::data_address(),
        .memory = const_cast<uint16_t*>(captured),
        .count = 6,
        .config = {.direction = DmaDirection::peripheral_to_memory,
                   .circular = false,
                   .memory_to_memory = false,
                   .peripheral_increment = false,
                   .memory_increment = true,
                   .peripheral_width = DmaWidth::half,
                   .memory_width = DmaWidth::half,
                   .priority = DmaPriority::high},
    });

    uint8_t landed[3] = {};
    for (uint8_t t = 0; t < 3u; ++t) {
        Adc<1>::start();
        spin_us<Ruler>(2000);
        landed[t] = static_cast<uint8_t>(6u - Ch::remaining());
    }
    Ch::stop();
    (void)Adc<1>::dma(false);

    print(serial, "  a sequence of ", length, " stepped by DISCNUM = 2, counted by the DMA: ",
          landed[0], " then ", landed[1], " then ", landed[2],
          " conversions after the first, second and third trigger", crlf);
    print(serial, "  the data as it came: ", captured[0], " ", captured[1], " ", captured[2],
          " ", captured[3], " ", captured[4], " ", captured[5], crlf);
    bench.verdict("the regular sequence takes six channels", seq && length == 6u);
    bench.verdict("each trigger converts the short sequence DISCNUM names and then stops",
                  landed[0] == 2u && landed[1] == 4u && landed[2] == 6u);
    const bool alternating = captured[0] >= 4000u && captured[1] <= 40u &&
                             captured[2] >= 4000u && captured[3] <= 40u &&
                             captured[4] >= 4000u && captured[5] <= 40u;
    bench.verdict("and the data is the sequence's own channels in order, subgroup after "
                  "subgroup",
                  alternating);

    // WHEN THE FLAG COMES, with the DMA out of the way. 12.2.4's own
    // example puts the EOC event at the end of the LAST subgroup and
    // this is that sentence measured.
    (void)bring_up(AdcConfig{.scan = true, .discontinuous = 2});
    Adc<1>::sample_time_all(AdcSampleTime::cycles28_5);
    (void)Adc<1>::sequence(order, 6);
    Pfic::enable(Adc<1>::irq());
    Adc<1>::interrupts(Adc<1>::converted_interrupt, true);
    reset_counters();
    uint8_t flags_per_trigger[3] = {};
    for (uint8_t t = 0; t < 3u; ++t) {
        const uint16_t before = eoc_calls;
        Adc<1>::start();
        spin_us<Ruler>(2000);
        flags_per_trigger[t] = static_cast<uint8_t>(eoc_calls - before);
    }
    Adc<1>::interrupts(Adc<1>::converted_interrupt, false);

    print(serial, "  the same three triggers with the DMA off raised EOC ",
          flags_per_trigger[0], ", ", flags_per_trigger[1], " and ", flags_per_trigger[2],
          " time(s)", crlf);
    bench.verdict("in discontinuous mode the EOC flag belongs to the WHOLE sequence and not "
                  "to a conversion or a subgroup: it is raised once, when the last subgroup "
                  "ends - which is why a discontinuous group wants the DMA, whose request is "
                  "per conversion",
                  flags_per_trigger[0] == 0u && flags_per_trigger[1] == 0u &&
                      flags_per_trigger[2] == 1u);

    all_off();
}

// ===========================================================================
// j - the sampler over this converter
// ===========================================================================
void tj_sampler() {
    all_off();
    drive_levels();
    (void)bring_up();
    Adc<1>::sample_time_all(adc_sample_longest);
    Pfic::enable(Adc<1>::irq());
    Adc<1>::interrupts(Adc<1>::converted_interrupt, true);
    reset_counters();
    adc_mode = AdcMode::sampling;

    System::init_all();
    Sampler::start_every(2);
    Stopwatch<Ruler> run;
    run.start();
    while (sample_slots < 3u && run.elapsed() < us_cycles<Ruler>(200'000UL)) {
        // The kernel's own loop, minus the idle: the sampler's pace is a
        // TimeEvent, and a step() alone would never mature it.
        TimeEvents<P>::process();
        System::step();
    }
    const uint32_t elapsed = elapsed_us(run);
    Sampler::stop();
    adc_mode = AdcMode::counting;
    Adc<1>::interrupts(Adc<1>::converted_interrupt, false);
    // The three inputs read ALONE: the references the samples are
    // attributed to (nearest()).
    const uint16_t refs[3] = {primed_read(ch_high), primed_read(ch_vref), primed_read(ch_low)};

    print(serial, "  three inputs walked at a software pace in ", elapsed, " us: index ",
          sample_index[0], " = ", sample_value[0], ", index ", sample_index[1], " = ",
          sample_value[1], ", index ", sample_index[2], " = ", sample_value[2], crlf);
    print(serial, "  the list is the rail, VREFINT, ground (read alone: ", refs[0], " ", refs[1],
          " ", refs[2], ") - and the INDEX is the position in it, attributed from the code the "
          "ISR read beside the value",
          crlf);
    bench.verdict("the sampler publishes one AnalogSample per conversion", sample_slots >= 3u);
    bench.verdict("it walks the list in order", sample_index[0] == 0u && sample_index[1] == 1u &&
                                                    sample_index[2] == 2u);
    bench.verdict("and each sample is the level its own input carries: the rail, the "
                  "reference, ground - each nearest the level that input reads alone",
                  nearest(sample_value[0], refs) == 0u && nearest(sample_value[1], refs) == 1u &&
                      nearest(sample_value[2], refs) == 2u);
    bench.verdict("no result arrived with a code the list does not hold",
                  Sampler::unknown_inputs() == 0u);

    all_off();
}

// ===========================================================================
// The CH32V303's letters (k..o)
// ===========================================================================
//
// Every letter below is a template whose last parameter is the fact that
// makes it meaningful, and does its work inside `if constexpr` on it: on a
// CH32V203 the body is a discarded branch the compiler never instantiates,
// and every class it names hangs on a template parameter for that reason.

/// Letters k and o's instrument: `count` conversions of `ch` in continuous
/// mode, landed by the DMA in `tear_dest`, timed from the start to the
/// block's completion - in core cycles.
template <uint8_t n = 1>
uint32_t time_conversions(uint8_t ch, uint16_t count) {
    using A = Adc<n>;
    using Ch = DmaChannel<A::dma_slot.controller, A::dma_slot.channel>;
    static_assert(dma_claim<DmaSlotId<A::dma_slot.controller, A::dma_slot.channel>,
                            DmaOwner<DmaPeriph::adc, n, DmaSignal::rx>>);
    Ch::stop();
    (void)Ch::load(DmaTransfer{
        .peripheral = A::data_address(),
        .memory = const_cast<uint16_t*>(tear_dest),
        .count = count,
        .config = {.direction = DmaDirection::peripheral_to_memory,
                   .circular = false,
                   .memory_to_memory = false,
                   .peripheral_increment = false,
                   .memory_increment = true,
                   .peripheral_width = DmaWidth::half,
                   .memory_width = DmaWidth::half,
                   .priority = DmaPriority::very_high},
    });
    (void)A::dma(true);
    A::select_channel(ch);
    A::continuous(true);
    A::clear_flags(AdcFlag::all);
    Stopwatch<Ruler> w;
    w.start();
    A::start();
    // 64 conversions at the longest time take 1.4 ms; a time-out returns
    // the budget's 50 ms as the span, which the letters' bounds refuse.
    (void)wait_until<Ruler>([] { return Ch::flag(DmaFlag::complete); }, 50'000u);
    const uint32_t cycles = w.elapsed();
    A::continuous(false);
    Ch::stop();
    (void)A::dma(false);
    return cycles;
}

constexpr uint16_t distance16(uint16_t a, uint16_t b) {
    return a > b ? static_cast<uint16_t>(a - b) : static_cast<uint16_t>(b - a);
}

/// A conversion's length in tenths of a HALF ADCCLK cycle, from a count of
/// core cycles over `count` conversions.
constexpr uint32_t conversion_half_x10(uint32_t core_cycles, uint16_t count) {
    constexpr uint32_t core_per_adc = SysClock::hz / SysClock::adc_hz;
    return (core_cycles * 20u) / (core_per_adc * count);
}

/// THE SPAN'S LATE END, the bound of every conversion time measured
/// through time_conversions() (letters k, o and p): its stopwatch opens
/// before the start and closes on the turn its poll sees the DMA's
/// completion, so the span is late by the start's synchronization to
/// ADCCLK (one ADCCLK, 8 core cycles), one turn of the poll (the flag read
/// and Ticker::cycles(), under 100 cycles) and the handlers that can land
/// at the end, each served once - the tick and the console's transmit,
/// each under 200 cycles (a tick's entry some 200, docs/ch32vx03/i2c.md;
/// a console byte about 150, usart.md). 508 core cycles spread over 64
/// conversions of 8 core cycles an ADCCLK: 20 tenths of a half cycle, one
/// ADCCLK cycle a conversion, rounded up.
constexpr uint32_t span_late_x10 =
    ((8u + 100u + 2u * 200u) * 20u + (SysClock::hz / SysClock::adc_hz) * tear_items - 1u) /
    ((SysClock::hz / SysClock::adc_hz) * tear_items);

/// A conversion's tail - its length beyond the sampling time, in tenths of
/// a half ADCCLK cycle - judged: at least 11.75 cycles, halfway between
/// 12.2.2's 11 and the datasheets' 12.5, the two stories the figure tells
/// apart (a span can also read a little short, the first conversion
/// started a few cycles before the stopwatch), and at most 12.5 plus the
/// span's late end.
constexpr bool tail_right(uint32_t tail_x10) {
    return tail_x10 >= 235u && tail_x10 <= 250u + span_late_x10;
}

// ===========================================================================
// t - the stream's alignment: every block judged by its content
// ===========================================================================
//
// Letter d judges the first block of a stream; this letter judges EVERY
// block, across the places a block's first sample could part from the
// sequence's first channel: the stream's start (a request standing from
// before), a consumer holding both blocks and the releases that end it,
// and the pace of the shortest sampling time, a block every 9.3 us. The
// converter runs CONTINUOUSLY - it has no overrun flag - so a conversion the
// channel did not take would move every later block's first sample to
// another channel of the sequence; a block the channel wrote under the
// consumer is the one loss the engine may have, and it reports it.
//
// THE SEQUENCE TELLS ITS OWN POSITION: the rail, then ground three times
// (two driven pads, a few tens of ohms each - every sampling time reads
// them true, ch32vx03/adc.hpp's adc_max_source_ohms). A block of eight is
// two laps of it, and its ONE reading of the rail in each lap says where
// the lap began: a block whose rail sits at index k is rotated by k, and a
// block with the rail anywhere but at indices 0 and 4 is out of step. Each
// sample is attributed to the nearer of the two pads read alone
// (nearest()), whose gap is the whole scale.


constexpr uint8_t align_lap = 4;

/// The rotation of a block of `block_elements`: k when every sample is the
/// sequence's (k + i) mod 4 - the rail at i = 4 - k and 8 - k only - or
/// 0xFF when the block is no rotation of two whole laps at all.
uint8_t block_rotation(volatile const uint16_t* b, const uint16_t (&refs)[2]) {
    for (uint8_t k = 0; k < align_lap; ++k) {
        bool fits = true;
        for (uint8_t i = 0; fits && i < block_elements; ++i) {
            const bool rail = ((i + k) % align_lap) == 0u;
            fits = (nearest(b[i], refs) == 0u) == rail;
        }
        if (fits) {
            return k;
        }
    }
    return 0xFF;
}

/// What the consumer found over the blocks it was handed. A block whose
/// release() answered false was written under the consumer (counted as an
/// overrun by the engine) and is set aside, its content no verdict's; every
/// other block is judged.
struct AlignTally {
    uint32_t blocks = 0;        ///< handed over
    uint32_t torn = 0;          ///< released false: written under the consumer
    uint32_t rotated = 0;       ///< good blocks whose first sample was not the rail's
    uint32_t unreadable = 0;    ///< good blocks that were no rotation at all
    uint8_t seen = 0;           ///< bit k: rotation k seen in a good block
};

/// Judge the ready block, then hand it back: one consumer step. False when
/// nothing was ready.
bool judge_ready(AlignTally& t, const uint16_t (&refs)[2]) {
    volatile uint16_t* b = Source::ready();
    if (b == nullptr) {
        return false;
    }
    // Judged first, then released: a release answering false says the
    // channel came round to the block while it was being read.
    const uint8_t k = block_rotation(b, refs);
    ++t.blocks;
    if (!Source::release()) {
        ++t.torn;
        return true;
    }
    if (k == 0xFFu) {
        ++t.unreadable;
    } else {
        t.seen = static_cast<uint8_t>(t.seen | (1u << k));
        if (k != 0u) {
            ++t.rotated;
        }
    }
    return true;
}

/// Judge `n` blocks as they come, releasing each at once; false when the
/// stream fell silent first. A block every 8 conversions - 168 us at the
/// longest sampling time, 9.3 us at the shortest - so 100 ms is many times
/// the longest wait asked.
bool judge_blocks(AlignTally& t, uint32_t n, const uint16_t (&refs)[2]) {
    const uint32_t goal = t.blocks + n;
    return wait_until<Ruler>([&t, goal, &refs] {
        (void)judge_ready(t, refs);
        return t.blocks >= goal;
    }, 100'000u);
}

void print_tally(const char* what, const AlignTally& t) {
    print(serial, "  ", what, ": ", t.blocks, " blocks handed over, ", t.torn,
          " released torn; of the good ones ", t.rotated, " rotated, ", t.unreadable,
          " out of step inside, rotations seen ", hex(t.seen), "; the engine's laps ",
          Source::laps(), ", overruns ", Source::overruns(), crlf);
}

/// The stream on the alignment sequence at sampling time `smp`, started from
/// the converter's reset and a stopped engine, so the block engine's first
/// block takes the converter's first conversion: a request the converter
/// raised for a stream before this one and no channel took would otherwise
/// meet the new block's enable with a stale sample. The two pads driven
/// again, `refs` read alone on the fresh converter.
bool align_stream_start(AdcSampleTime smp, uint16_t (&refs)[2]) {
    all_off();
    drive_levels();
    const bool up = bring_up(AdcConfig{.scan = true, .dma = true});
    Adc<1>::sample_time_all(adc_sample_longest);
    refs[0] = primed_read(ch_high);
    refs[1] = primed_read(ch_low);
    Adc<1>::sample_time_all(smp);
    const uint8_t order[align_lap] = {ch_high, ch_low, ch_low, ch_low};
    const bool seq = Adc<1>::sequence(order, align_lap);
    const bool started = Adc<1>::start_stream<Source>(blocks) == AdcStreamStart::started;
    return up && seq && started;
}

void tt_alignment() {
    stream_direct = true;
    uint16_t refs[2] = {};

    // THE HOLD, staged eight times: the consumer holds both blocks until
    // the engine has handed both over, then a further 21 us x s more (s =
    // 0..7: one conversion at the longest sampling time per step) and on
    // the odd steps two blocks' time more (400 us against 2 x 168), so that
    // the circular channel comes round to a held block and writes it under
    // the consumer; then hands both back. Sixteen blocks judged before the
    // first hold and after each. A plain-transfer engine that stopped its
    // channel for a hold came back on another channel of the sequence after
    // it; a circular one never parts from the converter.
    const bool started = align_stream_start(adc_sample_longest, refs);
    print(serial, "  the rail read alone ", refs[0], ", ground ", refs[1], crlf);
    AlignTally hold{};
    bool flowing = judge_blocks(hold, 16, refs);
    uint8_t holds = 0;
    for (uint8_t s = 0; s < 8u && flowing; ++s) {
        if (!wait_until<Ruler>([] { return Source::stalled(); }, 10'000u)) {
            flowing = false;
            break;
        }
        ++holds;
        spin_us<Ruler>(21u * s + ((s & 1u) != 0u ? 400u : 0u));
        (void)judge_ready(hold, refs);   // the block handed over first
        (void)judge_ready(hold, refs);   // the second
        flowing = judge_blocks(hold, 16, refs);
    }
    // The stream stopped where the judging ended, so the counts printed are
    // the ones the judging saw.
    Adc<1>::continuous(false);
    Source::stop();
    print_tally("eight holds at the longest sampling time", hold);
    // THE TEARS, derived: on each odd step the consumer holds both blocks
    // past the next two marks, so the channel goes through at least one of
    // them - four steps, at least four blocks released torn.
    bench.verdict("the stream runs through eight holds of both blocks, and every block the "
                  "channel wrote under its holder is reported torn at its release",
                  started && flowing && holds == 8u && hold.torn >= 4u &&
                      Source::overruns() >= hold.torn);
    bench.verdict("EVERY GOOD BLOCK BEGINS ON THE SEQUENCE'S FIRST CHANNEL across the holds - the "
                  "rail at indices 0 and 4 of all of them: the channel never parted from the "
                  "converter, a tear is counted and never a sequence shifted",
                  hold.blocks >= 16u * 9u && hold.rotated == 0u && hold.unreadable == 0u);

    // THE PACE, at the shortest sampling time: a conversion every 14 ADCCLK
    // cycles, 1.17 us - a block of eight every 9.3 us - and nothing held:
    // 1024 blocks, every one judged, each released as soon as it is seen.
    // With nothing to re-arm between two blocks nothing can be lost there.
    const bool restarted = align_stream_start(adc_sample_shortest, refs);
    AlignTally pace{};
    const bool kept = judge_blocks(pace, 1024, refs);
    Adc<1>::continuous(false);
    Source::stop();
    print_tally("1024 blocks at the shortest sampling time", pace);
    bench.verdict("the stream runs at the shortest sampling time: 1024 blocks handed over",
                  restarted && kept);
    bench.verdict("AND EVERY GOOD BLOCK THERE IS IN STEP too - the first block included, which a "
                  "conversion started before the stream would have shifted - every one two whole "
                  "laps",
                  pace.rotated == 0u && pace.unreadable == 0u && pace.blocks > pace.torn);

    // A HANDLER HELD ACROSS TWO MARKS WHILE A BLOCK IS LENT, at the shortest
    // sampling time: a block is 8 x 14 ADCCLK = 896 core cycles at 96 MHz.
    // Each trial gives back what is pending, takes a FRESH block, masks every
    // interrupt for a span swept from 1.25 to 2.80 blocks (32 trials, 0.05 of
    // a block a step, timed on the STK's own counter, which runs under the
    // mask), and releases the block AT ONCE - the handler entered at the
    // unmask, nothing more elapsing. WHICH SIDE, derived: the block is taken
    // just after its own mark, the channel then filling the other buffer; a
    // mask under two blocks lets the channel enter the held buffer (one mark
    // pending, the held buffer the one being written), a mask past two lets
    // it fill the held buffer whole and leave it (both marks pending at one
    // entry, the held buffer the `done` side). Read on the channel's count
    // right after the unmask. The held block was written under the consumer
    // in every trial, so every release() must answer false - and on the
    // `done` side only the two-mark rule says so. About sixteen trials fall
    // there; eight at least are required for the verdict to have judged it.
    constexpr uint32_t block_cycles = 8u * 14u * (SysClock::hz / SysClock::adc_hz);
    const bool held_started = Adc<1>::start_stream<Source>(blocks) == AdcStreamStart::started;
    uint8_t held_trials = 0;
    uint8_t held_good = 0;
    uint8_t done_side = 0;
    uint8_t done_side_good = 0;
    for (uint8_t trial = 0; trial < 32u && held_started; ++trial) {
        while (Source::ready() != nullptr) {
            (void)Source::release();
        }
        volatile uint16_t* held = nullptr;
        if (!wait_until<Ruler>([&held] {
                held = Source::ready();
                return held != nullptr;
            }, 1'000u)) {
            break;
        }
        const uint8_t held_index = held == &blocks[0] ? uint8_t{0} : uint8_t{1};
        const uint32_t mask_cycles = block_cycles * (125u + 5u * trial) / 100u;
        {
            P::CriticalSection cs;
            const uint32_t period = stk()->CMPLR + 1u;
            uint32_t last = stk()->CNTL;
            uint32_t span = 0;
            while (span < mask_cycles) {
                const uint32_t now = stk()->CNTL;
                span += now >= last ? now - last : now + period - last;
                last = now;
            }
        }
        const uint8_t writing =
            DmaChannel<Source::controller, Source::channel>::remaining() > block_elements ? uint8_t{0} : uint8_t{1};
        const bool good = Source::release();
        ++held_trials;
        if (good) {
            ++held_good;
        }
        if (held_index != writing) {
            ++done_side;
            if (good) {
                ++done_side_good;
            }
        }
    }
    Adc<1>::continuous(false);
    Source::stop();
    print(serial, "  a fresh block held across one or two marks, every interrupt masked 1.25 to 2.80 blocks: ",
          held_trials, " trials, ", held_good, " released as good; ", done_side,
          " with the held block on the side the channel had left (", done_side_good, " good)", crlf);
    bench.verdict("A BLOCK REWRITTEN WHILE ITS HANDLER WAS HELD IS NEVER RELEASED AS GOOD, across one mark and "
                  "across two at one entry: 32 trials, every release() false, eight or more with the held "
                  "block on the side the channel had left",
                  held_started && held_trials == 32u && held_good == 0u && done_side >= 8u);

    // A STREAM AFTER A STREAM, no init() between: the stream above stopped
    // as it was (CONT down a moment ago, the engine stopped), two reads with
    // the request on and no channel, the sequence written again, and the
    // stream started the documented way - claim_stream(), the engine's
    // start(), CONT, the start. 256 blocks judged, the first among them.
    (void)primed_read(ch_high);
    (void)primed_read(ch_low);
    {
        const uint8_t order[align_lap] = {ch_high, ch_low, ch_low, ch_low};
        (void)Adc<1>::sequence(order, align_lap);
    }
    const bool again = Adc<1>::start_stream<Source>(blocks) == AdcStreamStart::started;
    AlignTally after{};
    const bool kept_again = judge_blocks(after, 256, refs);
    Adc<1>::continuous(false);
    Source::stop();
    print_tally("256 blocks of a stream after a stream, two reads between", after);
    bench.verdict("A STREAM AFTER A STREAM AND TWO READS, with no init() between, starts in step: every "
                  "good block of 256, the first included, begins on the sequence's first channel",
                  again && kept_again && after.rotated == 0u && after.unreadable == 0u &&
                      after.blocks > after.torn);

    // THE QUIET'S WAIT, staged: a stream on a sequence of sixteen ground
    // readings at the longest sampling time - a sequence of 16 x 21 us, 336
    // us - run 700 us and stopped by CONT alone with its engine, and at
    // once, the sequence still running, the alignment sequence written and
    // start_stream() called. WHERE CONT FALLS, derived: 700 / 21 = 33.3
    // conversions after the start, the 2nd of the third sequence, so 14.7
    // conversions of it are still to run when CONT drops - 308 us. The
    // quiet must wait those out: without the wait, the rest of the old
    // sequence lands in front of the new stream's first block (a run of
    // 1000 us would leave 0.4 of a conversion, which a wait of one
    // conversion would pass).
    Adc<1>::sample_time_all(adc_sample_longest);
    {
        uint8_t sixteen[16];
        for (uint8_t i = 0; i < 16u; ++i) {
            sixteen[i] = ch_low;
        }
        (void)Adc<1>::sequence(sixteen, 16);
    }
    (void)Adc<1>::start_stream<Source>(blocks);
    spin_us<Ruler>(700);
    Adc<1>::continuous(false);
    Source::stop();
    {
        const uint8_t order[align_lap] = {ch_high, ch_low, ch_low, ch_low};
        (void)Adc<1>::sequence(order, align_lap);
    }
    const bool waited = Adc<1>::start_stream<Source>(blocks) == AdcStreamStart::started;
    AlignTally behind{};
    const bool kept_behind = judge_blocks(behind, 64, refs);
    Adc<1>::continuous(false);
    Source::stop();
    print_tally("64 blocks started while a sequence of sixteen still ran", behind);
    bench.verdict("A STREAM STARTED WHILE A LONG SEQUENCE STILL RUNS starts in step: start_stream()'s quiet "
                  "waits the running sequence out, and every good block of 64, the first included, begins "
                  "on the new sequence's first channel",
                  waited && kept_behind && behind.rotated == 0u && behind.unreadable == 0u &&
                      behind.blocks > behind.torn);

    // A TIMER-TRIGGERED STREAM, started twice: TIM3's TRGO at 4 kHz starting
    // one sequence of four a trigger (CONT down), 84 us of conversions in a
    // 250 us period; start_stream() holds the trigger off for its quiet and
    // arms it again after the engine, and a second start_stream() after the
    // first stream is stopped must find the trigger standing again. Eight
    // blocks each - two triggers a block, 4 ms - in 50 ms.
    constexpr uint32_t trig_hz = 4000;
    constexpr uint16_t trig_psc = static_cast<uint16_t>(tim_hz / 1'000'000u - 1u);   // 1 MHz
    Pacer::init();
    (void)Pacer::configure(TimConfig{.prescaler = trig_psc, .period = 1'000'000UL / trig_hz - 1u});
    (void)Pacer::master(TimMasterMode::update);
    (void)Adc<1>::trigger(AdcTrigger::tim3_trgo);
    Pacer::enable(true);
    bool trig_ok = true;
    AlignTally trig{};
    for (uint8_t round = 0; round < 2u; ++round) {
        const bool began = Adc<1>::start_stream<Source>(blocks, false) == AdcStreamStart::started;
        const uint32_t before = trig.blocks;
        trig_ok = trig_ok && began && wait_until<Ruler>([&trig, &refs, before] {
            (void)judge_ready(trig, refs);
            return trig.blocks >= before + 8u;
        }, 50'000u);
        Source::stop();
    }
    Pacer::enable(false);
    // THE INJECTED REFUSAL: an injected group a timer can fire into the
    // sequence without bound makes start_stream() refuse, nothing started.
    (void)Adc<1>::injected_trigger(AdcInjectedTrigger::tim1_trgo);
    const bool refused_injected = Adc<1>::start_stream<Source>(blocks) == AdcStreamStart::injected_trigger && !Source::running();
    (void)Adc<1>::injected_trigger(AdcInjectedTrigger::software);
    (void)Adc<1>::trigger(AdcTrigger::software);
    Pacer::release();
    print_tally("two timer-triggered streams of eight blocks", trig);
    print(serial, "  an injected group on TIM1's TRGO: start_stream() ",
          refused_injected ? "refused, nothing started" : "STARTED", crlf);
    bench.verdict("A TIMER-TRIGGERED STREAM STARTS, TWICE: the trigger held off for the quiet and armed again "
                  "after the engine - the second start finding it standing - every good block in step",
                  trig_ok && trig.rotated == 0u && trig.unreadable == 0u && trig.blocks >= 16u);
    bench.verdict("and an injected group a hardware trigger could fire into the sequence makes start_stream() "
                  "refuse, nothing started",
                  refused_injected);

    // DISCONTINUOUS MODE, refused: its subgroup counter keeps its place in
    // the sequence between triggers, which no quiet moves (letter i's
    // finding), so a stream after a partial sequence would begin
    // mid-sequence - start_stream() refuses it, nothing started.
    (void)bring_up(AdcConfig{.scan = true, .dma = true, .discontinuous = 2});
    const bool refused_disc = Adc<1>::start_stream<Source>(blocks) == AdcStreamStart::discontinuous && !Source::running();
    print(serial, "  discontinuous mode: start_stream() ", refused_disc ? "refused, nothing started" : "STARTED",
          crlf);
    bench.verdict("and so does discontinuous mode, whose place in the sequence no quiet resets", refused_disc);


    stream_direct = false;
    all_off();
}

// ===========================================================================
// x - what puts a conversion in front of a stream, staged
// ===========================================================================
//
// The candidates for an extra first element, each staged on a converter
// fresh from init() with its DMA request enabled (the stream's
// configuration), each read on the converter's own flags or on the stream's
// channel, so that one run tells which ones exist:
//  - a store of CTLR2 that changes nothing, ADON set: ADON written again,
//    which the F1 lineage's rule makes a START (12.3.3) - written raw here,
//    past the driver; STRT and EOC read after a conversion's time;
//  - the same through the driver's verbs - dma(true) over the bit init() set,
//    continuous(false) on a single converter - which must start nothing;
//  - the requests a conversion made with the request enabled and no channel
//    leaves standing: the channel enabled for sixteen items with the
//    converter idle, the items it takes counted;
//  - a sequence still running from a stream before: the stream's CONT taken
//    down and its channel stopped, then the channel enabled for sixteen
//    items with nothing started, the items that land counted.

/// The stream's channel by hand (ADC1's request's own slot, under the claim
/// this image makes for it), sixteen items into `probe`: how many it took
/// in `wait_us` with the converter left alone.
alignas(4) volatile uint16_t probe[16];

uint16_t probe_standing(uint32_t wait_us) {
    using Ch = DmaChannel<DmaRequestOf<DmaRequest::adc1>::controller, DmaRequestOf<DmaRequest::adc1>::channel>;
    Ch::stop();
    for (uint8_t i = 0; i < 16u; ++i) {
        probe[i] = 0xFFFF;
    }
    (void)Ch::load(DmaTransfer{
        .peripheral = Adc<1>::data_address(),
        .memory = const_cast<uint16_t*>(probe),
        .count = 16,
        .config = {.direction = DmaDirection::peripheral_to_memory,
                   .circular = false,
                   .memory_to_memory = false,
                   .peripheral_increment = false,
                   .memory_increment = true,
                   .peripheral_width = DmaWidth::half,
                   .memory_width = DmaWidth::half,
                   .priority = DmaPriority::very_high},
    });
    spin_us<Ruler>(wait_us);
    const uint16_t took = static_cast<uint16_t>(16u - Ch::remaining());
    Ch::stop();
    return took;
}

/// A converter as letter t starts its streams: the pads driven, init() with
/// the scan and the request on, the four-slot sequence of the rail and
/// ground three times, the sampling time `smp`; nothing converted.
void fresh_stream_converter(AdcSampleTime smp) {
    all_off();
    drive_levels();
    (void)bring_up(AdcConfig{.scan = true, .dma = true});
    Adc<1>::sample_time_all(smp);
    const uint8_t order[align_lap] = {ch_high, ch_low, ch_low, ch_low};
    (void)Adc<1>::sequence(order, align_lap);
    Adc<1>::clear_flags(AdcFlag::all);
}

/// The first block of the stream running now, its rotation (0xFF: none came
/// in 10 ms, or no rotation of the sequence at all), the block released.
uint8_t first_block_rotation(const uint16_t (&refs)[2]) {
    uint8_t k = 0xFF;
    if (wait_until<Ruler>([] { return Source::ready() != nullptr; }, 10'000u)) {
        k = block_rotation(Source::ready(), refs);
        (void)Source::release();
    }
    Adc<1>::continuous(false);
    Source::stop();
    return k;
}

/// A fresh converter as fresh_stream_converter() makes it, its two pads read
/// alone into `refs` at the longest time first, then `smp` and the sequence
/// written again.
void fresh_with_refs(AdcSampleTime smp, uint16_t (&refs)[2]) {
    fresh_stream_converter(adc_sample_longest);
    refs[0] = primed_read(ch_high);
    refs[1] = primed_read(ch_low);
    Adc<1>::sample_time_all(smp);
    const uint8_t order[align_lap] = {ch_high, ch_low, ch_low, ch_low};
    (void)Adc<1>::sequence(order, align_lap);
    Adc<1>::clear_flags(AdcFlag::all);
}

void tx_first_element() {
    // A conversion of the sequence, 4 x 252 ADCCLK at the longest time, is
    // 84 us at 12 MHz: 200 us is past it, the flags read after.
    constexpr uint32_t sequence_us = 200;

    // THE RAW STORE: CTLR2 written with its own value, ADON set.
    fresh_stream_converter(adc_sample_shortest);
    Adc<1>::regs().CTLR2 = Adc<1>::regs().CTLR2;
    spin_us<Ruler>(sequence_us);
    const bool raw_started = Adc<1>::flag(AdcFlag::started);
    const bool raw_converted = Adc<1>::flag(AdcFlag::converted);

    // THE DRIVER'S VERBS asked for what stands.
    fresh_stream_converter(adc_sample_shortest);
    (void)Adc<1>::dma(true);
    Adc<1>::continuous(false);
    spin_us<Ruler>(sequence_us);
    const bool verbs_started = Adc<1>::flag(AdcFlag::started);

    // THE STANDING REQUESTS a converted read leaves: two reads with the
    // request on and no channel, then the channel enabled with nothing
    // started.
    fresh_stream_converter(adc_sample_shortest);
    (void)primed_read(ch_high);
    (void)primed_read(ch_low);
    const uint8_t order[align_lap] = {ch_high, ch_low, ch_low, ch_low};
    (void)Adc<1>::sequence(order, align_lap);
    const uint16_t standing = probe_standing(sequence_us);

    // A SEQUENCE STILL RUNNING from a stream before, at the longest time: a
    // stream started and run a millisecond, CONT down and the engine
    // stopped as letter t does, then the channel enabled with nothing
    // started.
    fresh_stream_converter(adc_sample_longest);
    (void)Adc<1>::start_stream<Source>(blocks);
    spin_us<Ruler>(1'000);
    Adc<1>::continuous(false);
    Source::stop();
    const uint16_t trailing = probe_standing(sequence_us);

    // CAUSE TO EFFECT, at the shortest sampling time: the raw store, then a
    // stream started right behind it past the converter's quiet - the engine
    // armed and started by hand over the DMA bit init() set, CONT and SWSTART
    // - its first block's rotation read; then the same raw store followed by
    // start_stream(), whose quiet waits the stray sequence out.
    stream_direct = true;
    uint16_t refs[2] = {};
    fresh_with_refs(adc_sample_shortest, refs);
    Adc<1>::regs().CTLR2 = Adc<1>::regs().CTLR2;
    (void)Source::arm(Adc<1>::data_address(), DmaPriority::very_high);
    (void)Source::start(blocks);
    Adc<1>::continuous(true);
    Adc<1>::start();
    const uint8_t behind_raw = first_block_rotation(refs);
    fresh_with_refs(adc_sample_shortest, refs);
    Adc<1>::regs().CTLR2 = Adc<1>::regs().CTLR2;
    const bool quiet_started = Adc<1>::start_stream<Source>(blocks) == AdcStreamStart::started;
    const uint8_t behind_quiet = first_block_rotation(refs);
    stream_direct = false;

    print(serial, "  CTLR2 stored with its own value, ADON set: STRT ", raw_started ? "UP" : "down", ", EOC ",
          raw_converted ? "UP" : "down", crlf, "  dma(true) over the set bit and continuous(false) on a single "
          "converter: STRT ", verbs_started ? "UP" : "down", crlf,
          "  two reads with the request on and no channel, then a channel with nothing started: ", standing,
          " item(s) taken", crlf, "  a stream's CONT down and its channel stopped, then a channel with nothing "
          "started: ", trailing, " item(s) landed", crlf,
          "  a stream started right behind the raw store: its first block rotated by ", behind_raw,
          "; started with start_stream() behind it: ", behind_quiet, " (255: no block, or none in step)", crlf);
    bench.verdict("THE SILICON STARTS A CONVERSION ON A STORE OF CTLR2 THAT CHANGES NOTHING, ADON set - "
                  "the conversion a stream would find in front of its first block (printed with the others: "
                  "this verdict says whether the candidate is the mechanism)",
                  raw_started);
    bench.verdict("and no verb of the driver asked for what already stands starts one: CTLR2 is stored only "
                  "when its word changes",
                  !verbs_started);
    bench.verdict("CAUSE TO EFFECT: a stream started right behind that store, past the converter's quiet, finds "
                  "the stray conversion in front of its first block - the block rotated - and start_stream() "
                  "behind the same store starts in step",
                  behind_raw != 0u && behind_raw != 0xFFu && quiet_started && behind_quiet == 0u);

    // THE SAME OWNER OVER ITS OWN HELD REQUEST (docs/design/dma.md's release
    // contract): the sequence converted with the DMA bit set and no channel - the
    // first conversion's request raised and nothing taking it, the data register
    // unread - then release(), which pulses no reset and closes the gate over the
    // request; then the converter brought up again, init() pulsing the reset
    // first, and a stream started: its first block in step. A request that
    // outlived the release would land the stale item first, the block rotated.
    fresh_with_refs(adc_sample_shortest, refs);
    Adc<1>::start();
    spin_us<Ruler>(sequence_us);
    const bool held_raised = Adc<1>::flag(AdcFlag::converted) && Adc<1>::dma();
    Adc<1>::release();
    fresh_stream_converter(adc_sample_shortest);
    stream_direct = true;
    const bool again_started = Adc<1>::start_stream<Source>(blocks) == AdcStreamStart::started;
    const uint8_t behind_held = first_block_rotation(refs);
    stream_direct = false;
    print(serial, "  a conversion left under the DMA bit with no channel (", held_raised ? "raised" : "NOT RAISED",
          "), released, brought up again and streamed: the first block rotated by ", behind_held, crlf);
    bench.verdict("THE SAME OWNER OVER ITS OWN HELD REQUEST: a converter released with its request raised and its "
                  "data unread, initialized again - its reset first - starts its next stream in step",
                  held_raised && again_started && behind_held == 0u);
    all_off();
}

// ===========================================================================
// p - the conversion's tail, on every part
// ===========================================================================
/// THE TAIL - what a conversion takes beyond its sampling time - at the
/// four long codes, whatever the die: 64 back-to-back conversions landed
/// by the DMA, timed by the core's counter. ADC1's, the converter with a
/// request on every part.
void tp_tail() {
    using A = Adc<1>;
    constexpr uint8_t n = 1;
    all_off();
    drive_levels();
    (void)A::init(clock, AdcConfig{});
    constexpr uint16_t count = tear_items;
    // THE TAIL - what a conversion takes beyond its sampling time - at
    // the four long codes, whatever the die: 64 back-to-back
    // conversions landed by the DMA, timed by the core's counter.
    constexpr AdcSampleTime longs[4] = {AdcSampleTime::cycles41_5, AdcSampleTime::cycles55_5,
                                        AdcSampleTime::cycles71_5, AdcSampleTime::cycles239_5};
    uint8_t long_right = 0;
    uint8_t predicted = 0;
    for (uint8_t i = 0; i < 4u; ++i) {
        (void)A::sample_time(ch_high, longs[i]);
        const uint32_t l = conversion_half_x10(time_conversions<n>(ch_high, count), count);
        const uint32_t l_tail = l - adc_sample_half_cycles(longs[i]) * 10u;
        print(serial, "  SMP code ", static_cast<uint8_t>(longs[i]), ": ", l / 20u, ".",
              (l / 2u) % 10u, " cycles a conversion, a tail of ", l_tail / 20u, ".",
              (l_tail / 2u) % 10u, " beyond the sampling time", crlf);
        if (l > adc_sample_half_cycles(longs[i]) * 10u && tail_right(l_tail)) {
            ++long_right;
        }
        // The model is the sampling time plus 12.5: the same window round it.
        const uint32_t model = A::conversion_half_cycles(ch_high) * 10u;
        if (l + 15u >= model && l <= model + span_late_x10) {
            ++predicted;
        }
    }
    bench.verdict("a conversion is its sampling time plus 12.5 cycles at every long code - "
                  "the datasheets' 14..252 cycles and not 12.2.2's 11 - to within the span's "
                  "late end",
                  long_right == 4u);
    bench.verdict("and the driver's conversion_half_cycles() predicts each of them, to within "
                  "the same window",
                  predicted == 4u);

    A::sample_time_all(adc_sample_longest);
    all_off();
}

// ===========================================================================
// q - ADC2 as a lone instrument
// ===========================================================================
/// The second converter alone, independent of the first: its own injected
/// group, its own analog watchdog and its own triggers - letters e, f and
/// g run on ADC2's registers, the shared vector serving its flags.
template <bool on = device::adc_count >= 2u>
void tq_adc2_alone() {
    if constexpr (on) {
        print(serial, "  ADC2 ALONE: the injected group", crlf);
        te_injected<2>();
        print(serial, "  ADC2 ALONE: the analog watchdog", crlf);
        tf_watchdog<2>();
        print(serial, "  ADC2 ALONE: the triggers", crlf);
        tg_triggers<2>();
    }
}

// ===========================================================================
// The poll both of the next letters stamp flags with
// ===========================================================================
/// Up to four rises of each of two flags after a start, stamped in core
/// cycles from the start - each stamp late by at most one turn of the
/// poll, which `turn` reports (the window's cycles over its turns). A
/// flag seen is cleared by `take` so its next rise is a new event.
struct Stamps {
    uint32_t a[4];
    uint32_t b[4];
    uint8_t na;
    uint8_t nb;
    uint32_t turn;
};

template <typename Start, typename SeenA, typename SeenB, typename TakeA, typename TakeB>
Stamps stamp_two(Start start, SeenA seen_a, SeenB seen_b, TakeA take_a, TakeB take_b,
                 uint32_t window_cycles) {
    Stamps r{};
    P::CriticalSection cs;   // microseconds: no tick may stretch a turn
    // The counter's period read once: the turn is the resolution, so the
    // loop carries no load it can hoist.
    const uint32_t period = stk()->CMPLR + 1u;
    const uint32_t t0 = stk()->CNTL;
    start();
    uint32_t turns = 0;
    uint32_t span = 0;
    while (span < window_cycles) {
        const uint32_t now = stk()->CNTL;
        span = now >= t0 ? now - t0 : now + period - t0;
        if (seen_a()) {
            if (r.na < 4u) {
                r.a[r.na] = span;
                r.na = static_cast<uint8_t>(r.na + 1u);
            }
            take_a();
        }
        if (seen_b()) {
            if (r.nb < 4u) {
                r.b[r.nb] = span;
                r.nb = static_cast<uint8_t>(r.nb + 1u);
            }
            take_b();
        }
        ++turns;
    }
    r.turn = turns == 0u ? 0u : (span + turns - 1u) / turns;
    return r;
}

/// Core cycles an ADCCLK lasts on this suite's tree.
constexpr uint32_t core_per_adcclk = SysClock::hz / SysClock::adc_hz;
static_assert(core_per_adcclk == 8u);

uint32_t gap(uint32_t a, uint32_t b) { return a > b ? a - b : b - a; }

// ===========================================================================
// r - JAUTO: the injected group after the regular one, from one start
// ===========================================================================
constexpr uint8_t jauto_regular = 16;
constexpr uint8_t jauto_injected = 4;

void tr_jauto() {
    using A = Adc<1>;
    using Ch = DmaChannel<A::dma_slot.controller, A::dma_slot.channel>;
    all_off();
    drive_levels();
    const bool up = A::init(clock, AdcConfig{.scan = true, .auto_injected = true, .dma = true});
    // 12.2.4: with JAUTO the injected group's external trigger must be
    // off - the regular group's end is what starts it.
    A::injected_trigger_enable(false);
    constexpr AdcSampleTime t = AdcSampleTime::cycles28_5;
    A::sample_time_all(t);
    uint8_t order[jauto_regular];
    for (uint8_t i = 0; i < jauto_regular; ++i) {
        order[i] = (i % 2u) == 0u ? ch_high : ch_low;
    }
    const bool seq = A::sequence(order, jauto_regular);
    const uint8_t jorder[jauto_injected] = {ch_low, ch_high, ch_low, ch_high};
    const bool jseq = A::injected_sequence(jorder, jauto_injected);
    for (uint8_t i = 0; i < jauto_injected; ++i) {
        (void)A::injected_offset(i, 0);
    }
    for (uint8_t i = 0; i < jauto_regular; ++i) {
        tear_dest[i] = 0xEEEEu;
    }
    Ch::stop();
    (void)Ch::load(DmaTransfer{
        .peripheral = A::data_address(),
        .memory = const_cast<uint16_t*>(tear_dest),
        .count = jauto_regular,
        .config = {.direction = DmaDirection::peripheral_to_memory,
                   .circular = false,
                   .memory_to_memory = false,
                   .peripheral_increment = false,
                   .memory_increment = true,
                   .peripheral_width = DmaWidth::half,
                   .memory_width = DmaWidth::half,
                   .priority = DmaPriority::very_high},
    });
    A::clear_flags(AdcFlag::all);
    // ONE start, and the poll stamping EOC (the regular group's end) and
    // JEOC (the injected group's) - 20 conversions of 28.5 + 12.5 cycles
    // are 820 ADCCLK, 6560 core cycles; the window is half again.
    const Stamps st = stamp_two([] { A::start(); }, [] { return Ch::flag(DmaFlag::complete); },
                                [] { return A::flag(AdcFlag::injected); },
                                [] { Ch::clear(DmaFlag::complete); },
                                [] { A::clear_flags(AdcFlag::injected); }, 10'000u);
    const bool eoc_standing = A::flag(AdcFlag::converted);
    const bool dma_done = st.na == 1u;
    Ch::stop();
    uint8_t regular_right = 0;
    for (uint8_t i = 0; i < jauto_regular; ++i) {
        const uint16_t v = tear_dest[i];
        // Each result classified by the end of the scale it is nearer
        // (letter c's reason: no written gain or offset error to bound it).
        const bool ok = (i % 2u) == 0u ? v > 2047u : v < 2048u;
        regular_right = static_cast<uint8_t>(regular_right + (ok ? 1u : 0u));
    }
    uint8_t injected_right = 0;
    for (uint8_t i = 0; i < jauto_injected; ++i) {
        const int16_t v = A::injected_result(i);
        const bool ok = (i % 2u) == 0u ? v < 2048 : v > 2047;
        injected_right = static_cast<uint8_t>(injected_right + (ok ? 1u : 0u));
    }
    constexpr uint32_t conv = adc_conversion_half_cycles(t) * core_per_adcclk / 2u;   // 328
    const uint32_t want_regular = jauto_regular * conv;
    const uint32_t want_injected = jauto_injected * conv;
    const uint32_t eoc = st.na != 0u ? st.a[0] : 0u;
    const uint32_t jeoc = st.nb != 0u ? st.b[0] : 0u;
    print(serial, "  one SWSTART: the DMA's last regular result ", eoc,
          " core cycles after it, JEOC ", st.nb, "x, first ", jeoc, " (", jauto_regular, " + ",
          jauto_injected, " conversions of ", conv, " core cycles: ", want_regular, " and ",
          want_regular + want_injected, "); the poll's turn ", st.turn,
          " cycles; EOC standing at the end: ", eoc_standing ? "yes" : "no", crlf);
    print(serial, "  the DMA ", dma_done ? "took" : "did NOT take", " the ", jauto_regular,
          " regular results, ", regular_right, " of them the level of their slot; ",
          injected_right, " of ", jauto_injected, " injected results right", crlf);
    bench.verdict("JAUTO configured: the regular sequence of sixteen and the injected one of "
                  "four taken, the injected external trigger off",
                  up && seq && jseq);
    bench.verdict("ONE start converts all twenty: the sixteen regular results land by the DMA "
                  "slot by slot, then the injected group's four - with no start of its own",
                  dma_done && regular_right == jauto_regular &&
                      injected_right == jauto_injected && st.na == 1u && st.nb == 1u);
    // THE BOUND. Every conversion is (Ts + 12.5) ADCCLK of one clock, so
    // the injected group ends four conversions after the regular one. The
    // first stamp is not EOC but the DMA's completion: the last regular
    // result taken a service after that conversion ended (the data
    // register read, the memory write and the flag - bus cycles, for which
    // no figure is written here; the desk reads the gap some 15 cycles
    // short), and each stamp is late by up to one turn of the poll. So the
    // gap is judged as the nearest whole number of conversions: four, not
    // three or five - within half a conversion, 164 core cycles.
    bench.verdict("and the injected group follows the regular one at once: JEOC four "
                  "conversions after the DMA took the last regular result, the nearest whole "
                  "number of conversions",
                  jeoc > eoc && gap(jeoc - eoc, want_injected) < conv / 2u);
    A::injected_trigger_enable(true);
    all_off();
}

// ===========================================================================
// s - the interleaved, alternate-trigger and injected simultaneous modes
// ===========================================================================
/// The source both converters sample in the interleaved modes: on a part
/// with a DAC its second channel at mid-scale on PA5 (input 5) - a known
/// code behind a low impedance -, elsewhere the pad driven to the rail.
template <bool has = device::has_dac, uint8_t ch = 2>
uint8_t interleave_source_up() {
    if constexpr (has) {
        using D = DacUnit<has>;
        D::init();
        DacOut<ch>::claim();
        (void)D::configure(ch, DacChannelConfig{});
        (void)D::enable(ch, true);
        (void)D::write(ch, 2048);
        spin_us<Ruler>(20);
        return DacOut<ch>::adc_channel;
    } else {
        return ch_high;
    }
}
template <bool has = device::has_dac>
void interleave_source_down() {
    if constexpr (has) {
        DacUnit<has>::release();
    }
}
/// Whether a count is the source's: mid-scale within the DAC's and the
/// converter's own errors on the part with a DAC (dac.md measured 13
/// counts at mid-scale; 48 is that and the converter's table 4-29
/// offset and gain), the rail elsewhere.
template <bool has = device::has_dac>
bool is_source(uint16_t v) {
    if constexpr (has) {
        return v + 48u >= 2048u && v <= 2048u + 48u;
    } else {
        return v >= 4000u;
    }
}

template <bool on = device::adc_count >= 2u>
void ts_dual_modes() {
    if constexpr (on) {
        using A1 = Adc<1>;
        using A2 = Adc<2>;
        all_off();
        drive_levels();
        const uint8_t src = interleave_source_up();
        const bool up = A1::init(clock, AdcConfig{}) && A2::init(clock, AdcConfig{});
        // Under 7 ADCCLK of sampling, the note under figure 12-8: the two
        // converters' sampling of one channel must not overlap.
        (void)A1::sample_time(src, AdcSampleTime::cycles1_5);
        (void)A2::sample_time(src, AdcSampleTime::cycles1_5);
        A1::select_channel(src);
        A2::select_channel(src);
        constexpr uint32_t conv = adc_conversion_half_cycles(AdcSampleTime::cycles1_5) *
                                  core_per_adcclk / 2u;   // 14 ADCCLK, 112 core cycles

        // THE MODE ENTERED, AND SEEN QUIET, BEFORE THE TRIGGER. Measured on
        // the CH32V303CBT6: with both converters on, the write of an
        // interleaved mode starts the pair BY ITSELF now and then (from one
        // write in eight to one in several hundred, varying from boot to
        // boot) - with the trigger written at once after
        // it, both converters then end together at the first poll; with a
        // wait between, ADC2's sequence is already running when the
        // trigger comes. The chapter says nothing of it (12.2.7) and brio
        // depends on neither answer, so it is a finding, printed: the
        // letter enters the mode, waits, and takes the trigger only after
        // a wait in which neither converter ended - writing independent
        // and the mode again when one did. THE WAIT, 4 us, is 48 ADCCLK: a
        // whole 28-ADCCLK period of the slow sequence and a 14-ADCCLK
        // conversion of it, with six to spare for the write's crossing
        // into ADCCLK - so a sequence the write started has ended a
        // conversion inside it. The same wait after the independent write
        // lets a conversion in flight end before the flags are cleared.
        constexpr uint32_t settle_us = 4;
        constexpr uint8_t entries = 8;
        uint16_t unbidden = 0;
        const auto run = [&](AdcDualMode m, bool& clean) -> Stamps {
            clean = false;
            for (uint8_t k = 0; k < entries && !clean; ++k) {
                (void)A1::dual(AdcDualMode::independent);
                spin_us<Ruler>(settle_us);
                A1::clear_flags(AdcFlag::all);
                A2::clear_flags(AdcFlag::all);
                (void)A1::dual(m);
                spin_us<Ruler>(settle_us);
                clean = !A1::ready() && !A2::ready();
                unbidden = static_cast<uint16_t>(unbidden + (clean ? 0u : 1u));
            }
            A1::clear_flags(AdcFlag::all);
            A2::clear_flags(AdcFlag::all);
            return stamp_two([] { A1::start(); }, [] { return A2::ready(); },
                             [] { return A1::ready(); },
                             [] { (void)A2::result(); }, [] { (void)A1::result(); },
                             8u * conv);
        };

        // FAST INTERLEAVED (7): one trigger, ADC2 at once and ADC1 seven
        // ADCCLK behind it.
        bool fast_clean = false;
        const Stamps fast = run(AdcDualMode::fast_interleaved, fast_clean);
        const uint32_t pair_fast = A1::data();
        // SLOW INTERLEAVED (8): fourteen behind, and ADC2 again after 28.
        bool slow_clean = false;
        const Stamps slow = run(AdcDualMode::slow_interleaved, slow_clean);
        (void)A1::dual(AdcDualMode::independent);

        const auto show = [](const char* name, const Stamps& st) {
            print(serial, "  ", name, ": ADC2's EOC at");
            for (uint8_t i = 0; i < st.na; ++i) {
                print(serial, " ", st.a[i]);
            }
            print(serial, ", ADC1's at");
            for (uint8_t i = 0; i < st.nb; ++i) {
                print(serial, " ", st.b[i]);
            }
            print(serial, " core cycles after the start (turn ", st.turn, ")", crlf);
        };
        show("fast interleaved", fast);
        show("slow interleaved", slow);
        const uint16_t fast1 = static_cast<uint16_t>(pair_fast & adc_max_count);
        const uint16_t fast2 = static_cast<uint16_t>((pair_fast >> 16) & adc_max_count);
        print(serial, "  the source on input ", src, ": the fast pair read ", fast1, " (ADC1) and ",
              fast2, " (ADC2)", crlf);
        print(serial, "  FINDING: the mode write started the pair by itself ", unbidden,
              " time(s) before an entry that stood quiet for ", settle_us, " us", crlf);
        bench.verdict("both converters up and sampling one input under 7 ADCCLK", up);
        bench.verdict("each interleaved mode entered and seen quiet before its trigger, within "
                      "the letter's eight entries",
                      fast_clean && slow_clean);
        // THE BOUND: both converters run on one ADCCLK, so the spacing of
        // their ends is a whole number of its cycles; each stamp is late
        // by up to one turn of the poll - so the measured spacing is the
        // chapter's to within a turn. That turn (some 35 core cycles) is
        // more than half the 56 that separate seven ADCCLK from fourteen,
        // so one pair's spacing cannot tell the two modes apart; what
        // does is what follows the pair: the fast mode converts one pair
        // per trigger with CONT clear, the slow one keeps converting
        // (note 2 under figure 12-9, judged below).
        bench.verdict("FAST INTERLEAVED: one trigger converts ADC2 first and ADC1 SEVEN ADCCLK "
                      "after it (figure 12-8), to within one turn of the poll - and ONE pair, "
                      "CONT being clear",
                      fast.na == 1u && fast.nb == 1u && fast.b[0] > fast.a[0] &&
                          gap(fast.b[0] - fast.a[0], 7u * core_per_adcclk) <= fast.turn);
        bench.verdict("and both converted the one input - the source's level in each half of "
                      "the master's register",
                      is_source(fast1) && is_source(fast2));
        bench.verdict("SLOW INTERLEAVED: ADC1 FOURTEEN ADCCLK after ADC2 (figure 12-9), to "
                      "within one turn",
                      slow.na >= 1u && slow.nb >= 1u && slow.b[0] > slow.a[0] &&
                          gap(slow.b[0] - slow.a[0], 14u * core_per_adcclk) <= slow.turn);
        // Note 2 under figure 12-9: a new ADC2 start every 28 ADCCLK, with
        // no CONT - so one trigger keeps the pair converting.
        bench.verdict("and ONE trigger keeps it going: ADC2's next conversions 28 ADCCLK apart "
                      "(note 2 under figure 12-9), to within one turn, with CONT clear",
                      slow.na >= 3u &&
                          gap(slow.a[1] - slow.a[0], 28u * core_per_adcclk) <= slow.turn &&
                          gap(slow.a[2] - slow.a[1], 28u * core_per_adcclk) <= slow.turn);

        // INJECTED SIMULTANEOUS (5) and ALTERNATE TRIGGER (9), on the
        // injected groups: ADC1's the rail, ADC2's ground.
        const uint8_t j1[1] = {ch_high};
        const uint8_t j2[1] = {ch_low};
        const auto groups_up = [&](bool one, bool two) {
            if (one) {
                (void)A1::init(clock, AdcConfig{});
                (void)A1::injected_sequence(j1, 1);
                (void)A1::injected_offset(0, 0);
                (void)A1::sample_time(ch_high, AdcSampleTime::cycles28_5);
            }
            if (two) {
                (void)A2::init(clock, AdcConfig{});
                (void)A2::injected_sequence(j2, 1);
                (void)A2::injected_offset(0, 0);
                (void)A2::sample_time(ch_low, AdcSampleTime::cycles28_5);
            }
        };
        /// One JSWSTART on the master, a wait four conversions long, and
        /// which converter's JEOC rose: '1', '2', 'B' both, '-' neither.
        const auto trigger = [](int16_t& r1, int16_t& r2) -> char {
            A1::clear_flags(AdcFlag::all);
            A2::clear_flags(AdcFlag::all);
            A1::injected_start();
            spin_us<Ruler>(20);
            const bool f1 = A1::flag(AdcFlag::injected);
            const bool f2 = A2::flag(AdcFlag::injected);
            if (f1) {
                r1 = A1::injected_result(0);
            }
            if (f2) {
                r2 = A2::injected_result(0);
            }
            return f1 && f2 ? 'B' : f1 ? '1' : f2 ? '2' : '-';
        };
        const auto in_mode = [](AdcDualMode m) {
            (void)A1::dual(AdcDualMode::independent);
            (void)A1::dual(m);
        };
        groups_up(true, true);
        int16_t s1 = 0;
        int16_t s2 = 0;
        in_mode(AdcDualMode::injected_simultaneous);
        const char sim = trigger(s1, s2);
        in_mode(AdcDualMode::alternate_trigger);
        char who[4] = {'-', '-', '-', '-'};
        int16_t v1 = 0;
        int16_t v2 = 0;
        for (uint8_t i = 0; i < 3u; ++i) {
            who[i] = trigger(v1, v2);
        }
        // THE TURN OUTLIVES THE MODE. After an odd number of alternate
        // triggers the next is ADC2's, and it stays so through DUALMOD =
        // independent and into another dual mode: the master's JSWSTART
        // then converts ADC2's group alone and stands, set, in ADC1's
        // CTLR2 - measured; ADC1's own init() is what clears it (ADC2's
        // is not), and an even count of alternate triggers leaves nothing.
        in_mode(AdcDualMode::injected_simultaneous);
        int16_t w1 = 0;
        int16_t w2 = 0;
        const char after = trigger(w1, w2);
        const bool stuck = (A1::regs().CTLR2 & adc_jswstart) != 0u;
        groups_up(false, true);
        in_mode(AdcDualMode::injected_simultaneous);
        const char after_adc2_init = trigger(w1, w2);
        groups_up(true, false);
        in_mode(AdcDualMode::injected_simultaneous);
        const char after_adc1_init = trigger(w1, w2);
        in_mode(AdcDualMode::alternate_trigger);
        for (uint8_t i = 0; i < 2u; ++i) {
            who[3] = trigger(w1, w2);
        }
        in_mode(AdcDualMode::injected_simultaneous);
        const char after_even = trigger(w1, w2);
        (void)A1::dual(AdcDualMode::independent);
        print(serial, "  injected simultaneous: one JSWSTART ended in ", sim, " (the converter "
                      "whose JEOC rose; B both), reading ", s1, " and ", s2, crlf);
        print(serial, "  alternate trigger: three JSWSTARTs ended in ", who[0], ", ", who[1], ", ",
              who[2], " - ADC1's group read ", v1, ", ADC2's ", v2, crlf);
        print(serial, "  then injected simultaneous again: ", after, " with ADC1's JSWSTART ",
              stuck ? "STANDING" : "clear", "; after ADC2's init() ", after_adc2_init,
              ", after ADC1's ", after_adc1_init, "; after an EVEN count of alternate triggers ",
              after_even, crlf);
        bench.verdict("INJECTED SIMULTANEOUS: one trigger converts both injected groups",
                      sim == 'B' && s1 >= 4000 && s2 >= -20 && s2 <= 40);
        bench.verdict("ALTERNATE TRIGGER: the triggers go to ADC1's injected group, then ADC2's, "
                      "then ADC1's again (figure 12-10), each group its own channel",
                      who[0] == '1' && who[1] == '2' && who[2] == '1' && v1 >= 4000 &&
                          v2 >= -20 && v2 <= 40);
        bench.verdict("THE TURN OUTLIVES THE MODE: after an odd count of alternate triggers the "
                      "next trigger in another mode converts ADC2 alone and ADC1's JSWSTART "
                      "stands; ADC2's init() leaves it so, ADC1's clears it, and an even count "
                      "leaves nothing",
                      after == '2' && stuck && after_adc2_init == '-' && after_adc1_init == 'B' &&
                          after_even == 'B');
        interleave_source_down();
        all_off();
    }
}

// ===========================================================================
// k - ADC_SMP_SEL: the four short sampling times
// ===========================================================================
template <uint8_t n = 1, bool on = adc_has_short_sampling>
void tk_short_sampling() {
    if constexpr (on) {
        using A = Adc<n>;
        all_off();
        drive_levels();
        (void)A::init(clock, AdcConfig{});
        constexpr uint16_t count = tear_items;

        // The register: ADC_SMP_SEL of the rail's channel, ASKED OF THE DIE.
        // ADCx_AUX is the lot's (12.3.15's note), and the verb sets the bit
        // and reads it back before it touches SMPx - so a die without the
        // register answers false and the channel keeps the time it had.
        (void)A::sample_time(ch_high, AdcSampleTime::cycles41_5);
        const bool took = A::sample_time(ch_high, AdcShortSampleTime::cycles2_5);
        const uint32_t aux = A::aux();
        const std::optional<AdcShortSampleTime> back = A::short_sample_time(ch_high);
        const bool kept = A::sample_time(ch_high) == AdcSampleTime::cycles41_5;
        // Every channel at once, from a known long time: code 101 is 3.5
        // cycles with the bit and 55.5 without, so a refusal that wrote SMPx
        // anyway would show.
        A::sample_time_all(AdcSampleTime::cycles41_5);
        const bool all_took = A::sample_time_all(AdcShortSampleTime::cycles3_5);
        const bool all_kept = A::sample_time(ch_low) == AdcSampleTime::cycles41_5;
        A::sample_time_all(AdcSampleTime::cycles41_5);
        print(serial, "  ADC1_AUX with ADC_SMP_SEL", ch_high, " written: ", hex(aux), " - ",
              took ? "this die has the register" : "this die's lot has NOT got the register",
              crlf);
        if (took) {
            bench.verdict("ADCx_AUX takes ADC_SMP_SELx and reads it back - the register 12.3.15's "
                          "note gives to some lots of this class only",
                          (aux & (1UL << ch_high)) != 0u && back.has_value() &&
                              *back == AdcShortSampleTime::cycles2_5 && all_took);
        } else {
            bench.verdict("a die whose lot has no ADCx_AUX keeps nothing written there, and the "
                          "short-time verbs answer false having written nothing else: the "
                          "channel keeps the long time it had instead of a code that would mean "
                          "41.5..239.5 cycles in silence",
                          aux == 0u && !back.has_value() && kept && !all_took && all_kept);
        }

        if (took) {
            // The four short times, where the die has them.
            constexpr AdcShortSampleTime shorts[4] = {
                AdcShortSampleTime::cycles2_5, AdcShortSampleTime::cycles3_5,
                AdcShortSampleTime::cycles4_5, AdcShortSampleTime::cycles5_5};
            uint8_t short_right = 0;
            for (uint8_t i = 0; i < 4u; ++i) {
                (void)A::sample_time(ch_high, shorts[i]);
                const uint32_t s = conversion_half_x10(time_conversions<n>(ch_high, count), count);
                const uint32_t s_tail = s - adc_sample_half_cycles(shorts[i]) * 10u;
                print(serial, "  short code ", static_cast<uint8_t>(shorts[i]), ": ", s / 20u, ".",
                      (s / 2u) % 10u, " cycles a conversion, a tail of ", s_tail / 20u, ".",
                      (s_tail / 2u) % 10u, crlf);
                if (s > adc_sample_half_cycles(shorts[i]) * 10u && tail_right(s_tail)) {
                    ++short_right;
                }
            }
            bench.verdict("with ADC_SMP_SELx set, SMP codes 100..111 sample for 2.5, 3.5, 4.5 "
                          "and 5.5 cycles, the same 12.5-cycle tail behind them",
                          short_right == 4u);

            // A hard source at the shortest of them.
            (void)A::sample_time(ch_high, AdcShortSampleTime::cycles2_5);
            (void)A::sample_time(ch_low, AdcShortSampleTime::cycles2_5);
            A::select_channel(ch_low);
            (void)A::read();
            A::select_channel(ch_high);
            const uint16_t high = A::read_settled(2);
            A::select_channel(ch_low);
            const uint16_t low = A::read_settled(2);
            print(serial, "  at 2.5 cycles the rail reads ", high, " counts and ground ", low,
                  crlf);
            // Classified by the end of the scale each is nearer, letter c's
            // reason (the levels printed above).
            bench.verdict("a pad driven by its own port reads true at 2.5 cycles: the full-scale "
                          "end at the rail, the zero end at ground",
                          high > 2047u && low < 2048u);
        }
        A::sample_time_all(adc_sample_longest);
        all_off();
    }
}

/// A value in hundredths, printed with both its decimals.
inline void print_hundredths(int32_t v) {
    if (v < 0) {
        print(serial, "-");
        v = -v;
    }
    print(serial, v / 100, ".", (v % 100) / 10, v % 10);
}

// ===========================================================================
// l - the DAC as the source: linearity through the sampler, and the PGA
// ===========================================================================
template <typename Kernel = DacKernel, typename Sampler = DacSampler,
          typename Consumer = DacConsumer, uint8_t n = 1, uint8_t ch = 1,
          bool on = device::has_dac>
void tl_dac_source() {
    if constexpr (on) {
        using D = DacUnit<on>;
        using Out = DacOut<ch>;
        using A = Adc<n>;
        all_off();
        // No internal sources: TSVREFE would force the input buffer on for
        // good, and the PGA half of this letter wants it the program's.
        (void)A::init(clock, AdcConfig{});
        A::sample_time_all(adc_sample_longest);
        D::init();
        Out::claim();
        (void)D::configure(ch, DacChannelConfig{});
        (void)D::enable(ch, true);
        spin_us<Ruler>(20);

        Pfic::enable(A::irq());
        A::interrupts(A::converted_interrupt, true);
        adc_mode = AdcMode::dac_sampling;
        Kernel::init_all();
        Sampler::start_every(1);
        const auto serve_until = [](uint16_t samples) {
            Stopwatch<Ruler> w;
            w.start();
            while (Consumer::count < samples && w.elapsed() < us_cycles<Ruler>(50'000UL)) {
                TimeEvents<P>::process();
                (void)Kernel::step();
            }
        };

        // Thirty-one codes 128 apart, four samples of each - the first
        // one after a step thrown away, since its conversion may have
        // started before it.
        constexpr uint8_t steps = 31;
        uint16_t reading[steps] = {};
        for (uint8_t i = 0; i < steps; ++i) {
            const uint16_t code = static_cast<uint16_t>(128u + 128u * i);
            (void)D::write(ch, code);
            spin_us<Ruler>(50);
            Consumer::reset();
            serve_until(1);
            Consumer::reset();
            serve_until(4);
            reading[i] = Consumer::count != 0u
                             ? static_cast<uint16_t>(Consumer::sum / Consumer::count)
                             : uint16_t{0};
        }
        Sampler::stop();
        adc_mode = AdcMode::counting;
        A::interrupts(A::converted_interrupt, false);

        // The line through them: gain in parts per million, offset in
        // hundredths of a count, and the largest distance from it.
        bool monotonic = true;
        int64_t sx = 0;
        int64_t sy = 0;
        int64_t sxx = 0;
        int64_t sxy = 0;
        for (uint8_t i = 0; i < steps; ++i) {
            const int64_t x = 128 + 128 * static_cast<int64_t>(i);
            const int64_t y = reading[i];
            sx += x;
            sy += y;
            sxx += x * x;
            sxy += x * y;
            if (i != 0u && reading[i] <= reading[i - 1u]) {
                monotonic = false;
            }
        }
        const int64_t k = steps;
        const int64_t den = k * sxx - sx * sx;
        const int64_t gain_ppm = ((k * sxy - sx * sy) * 1'000'000) / den;
        const int64_t offset_x100 = ((sy * sxx - sx * sxy) * 100) / den;
        int64_t worst_x100 = 0;
        for (uint8_t i = 0; i < steps; ++i) {
            const int64_t x = 128 + 128 * static_cast<int64_t>(i);
            const int64_t fit_x100 = offset_x100 + (gain_ppm * x) / 10'000;
            const int64_t r = static_cast<int64_t>(reading[i]) * 100 - fit_x100;
            const int64_t a = r < 0 ? -r : r;
            if (a > worst_x100) {
                worst_x100 = a;
            }
        }
        const int32_t gain = static_cast<int32_t>(gain_ppm);
        const int32_t offset = static_cast<int32_t>(offset_x100);
        const int32_t worst = static_cast<int32_t>(worst_x100);
        print(serial, "  31 codes of DAC1 read on PA4 through the sampler: ", reading[0], " ",
              reading[1], " ", reading[2], " ... ", reading[15], " ... ", reading[steps - 1u],
              crlf);
        print(serial, "  the line through them: gain ", gain, " ppm of one count a code, offset ");
        print_hundredths(offset);
        print(serial, " counts; the largest residual ");
        print_hundredths(worst);
        print(serial, " counts (the two integral nonlinearities: 8 counts)", crlf);
        bench.verdict("the sampler walks a pad the DAC drives, and every step of 128 codes reads "
                      "higher than the last",
                      monotonic && reading[0] != 0u);
        // THE OFFSET: the converter's 4 LSB (table 4-43) and the DAC's 12 mV
        // (table 4-45), both referred to the one VDDA - 12 mV is 15 counts
        // of the board's 3.3 V (14.9, rounded up), 16 of the measured supply
        // where it is lower; held to the measured one, in hundredths.
        const int32_t dac_offset_counts =
            static_cast<int32_t>((12UL * 4095UL + measured_vdda_mv - 1u) / measured_vdda_mv);
        const int32_t offset_bound = (4 + dac_offset_counts) * 100;
        // THE GAIN AND THE RESIDUAL are printed above, not judged: the
        // converter's gain error has no figure written here (only the
        // DAC's 0.4 %), and a residual is both integral nonlinearities (4
        // LSB each, tables 4-43 and 4-45: 8 counts) plus the four-sample
        // average's noise, which has none either.
        bench.verdict("the two converters agree in offset to within the converter's 4 LSB and "
                      "the DAC's 12 mV (tables 4-43 and 4-45)",
                      offset >= -offset_bound && offset <= offset_bound);

        // THE PGA: the input buffer on, and each gain against the same
        // input read at x1 through the buffer.
        // A ratio is judged by WHICH GAIN it is: nearer this step's factor
        // than the factor a quarter or four times it (1, 4, 16, 64), on a
        // ratio scale - between half and twice the factor. A window round
        // the factor itself would need the amplifier's gain error, which no
        // figure written here gives (the reading at x1 also carries the
        // converter's offset, 4 LSB in table 4-43, which is 9 % of the x64
        // step's 45 counts); the ratios are printed.
        struct GainStep {
            AdcGain gain;
            uint16_t code;
        };
        constexpr GainStep gains[3] = {{AdcGain::x4, 720}, {AdcGain::x16, 180}, {AdcGain::x64, 45}};
        uint8_t gains_right = 0;
        A::select_channel(Out::adc_channel);
        for (const GainStep& g : gains) {
            (void)D::write(ch, g.code);
            (void)A::gain(AdcGain::x1, true);
            spin_us<Ruler>(100);
            (void)A::read();
            const uint16_t unity = A::read_settled(8);
            (void)A::gain(g.gain, true);
            spin_us<Ruler>(100);
            (void)A::read();
            const uint16_t amplified = A::read_settled(8);
            const uint32_t ratio_x100 =
                unity != 0u ? (static_cast<uint32_t>(amplified) * 100u) / unity : 0u;
            const uint32_t nominal_x100 = static_cast<uint32_t>(adc_gain_factor(g.gain)) * 100u;
            if (2u * ratio_x100 > nominal_x100 && ratio_x100 < 2u * nominal_x100) {
                ++gains_right;
            }
            print(serial, "  PGA x", adc_gain_factor(g.gain), ": code ", g.code, " reads ", unity,
                  " at x1 and ", amplified, " amplified, a ratio of ");
            print_hundredths(static_cast<int32_t>(ratio_x100));
            print(serial, crlf);
        }
        (void)A::gain(AdcGain::x1, false);
        bench.verdict("the PGA multiplies the same input by 4, 16 and 64 - each ratio nearer "
                      "its own factor than the factor below or above it",
                      gains_right == 3u);
        D::release();
        all_off();
    }
}

// ===========================================================================
// m - code 110 handed to TIM8
// ===========================================================================
/// TIM8's TRGO pacing the regular group, where this build's timer driver
/// reaches TIM8: how many conversions 100 ms of it started.
template <uint8_t t = 8>
bool tim8_paced(uint16_t& conversions) {
    if constexpr (tim_present(t)) {
        using T = Tim<t>;
        T::init();
        (void)T::configure(TimConfig{
            .prescaler = static_cast<uint16_t>(T::clock_hz(clock) / 1'000'000u - 1u),
            .period = 499});   // 2 kHz
        (void)T::master(TimMasterMode::update);
        reset_counters();
        T::enable(true);
        spin_us<Ruler>(100'000);
        T::enable(false);
        conversions = eoc_calls;
        T::release();
        return true;
    } else {
        conversions = 0;
        return false;
    }
}

/// Twenty rising edges on EXTI line 11's pad: how many conversions they
/// started.
inline uint16_t exti11_edges() {
    // Whatever the previous source started has ended before the count
    // begins: a conversion is a few microseconds at this clock.
    spin_us<Ruler>(50);
    reset_counters();
    for (uint8_t i = 0; i < 20u; ++i) {
        ExtiPin::set();
        spin_us<Ruler>(200);
        ExtiPin::clear();
        spin_us<Ruler>(200);
    }
    return eoc_calls;
}

template <uint8_t n = 1, uint8_t follower = 2, bool on = adc_has_tim8_triggers>
void tm_tim8_remap() {
    if constexpr (on) {
        using A = Adc<n>;
        using B = Adc<follower>;
        all_off();
        drive_levels();
        (void)bring_up();
        (void)A::sample_time(ch_high, AdcSampleTime::cycles28_5);
        A::select_channel(ch_high);
        Pfic::enable(A::irq());
        A::interrupts(A::converted_interrupt, true);

        // The line, sensed with its EVENT enable - letter g's path.
        ExtiPin::output(false);
        (void)Exti::select(adc_regular_exti_line, 'B');
        (void)Exti::sense(adc_regular_exti_line, ExtiSense::rising);
        (void)Exti::event(adc_regular_exti_line, true);

        // Code 110 handed to TIM8: the AFIO field set with the trigger.
        const bool took = A::trigger(AdcTrigger::tim8_trgo);
        const bool reads_tim8 = A::trigger() == AdcTrigger::tim8_trgo;
        const bool field_set = Afio::remap_code(A::regular_trigger_remap) == 1u;
        const uint16_t with_remap = exti11_edges();
        uint16_t paced = 0;
        const bool driven = tim8_paced(paced);

        // And back: `exti11` clears the field and the line starts it again.
        (void)A::trigger(AdcTrigger::exti11);
        const bool field_clear = Afio::remap_code(A::regular_trigger_remap) == 0u;
        const uint16_t without_remap = exti11_edges();
        (void)Exti::event(adc_regular_exti_line, false);

        print(serial, "  code 110 with ADC1_ETRGREG_RM set: ", with_remap,
              " conversions from 20 edges of EXTI line 11; with it clear: ", without_remap,
              crlf);
        bench.verdict("tim8_trgo writes code 110 with AFIO's ADC1_ETRGREG_RM and reads back as "
                      "itself, and exti11 clears the field again",
                      took && reads_tim8 && field_set && field_clear);
        bench.verdict("while the field is set EXTI line 11 starts nothing; cleared, every edge "
                      "is a conversion again (10.2.11.8's remap, measured without TIM8)",
                      with_remap == 0u && without_remap == 20u);
        if (driven) {
            print(serial, "  TIM8's TRGO at 2 kHz started ", paced, " conversions in 100 ms", crlf);
            // THE COUNT, as letter g's: an update every 500 us from CEN, 200
            // in the 100 ms spin, the last within microseconds of the stop
            // and its conversion counted or not; and configure()'s UG, which
            // MMS at reset publishes on TRGO (RM 14.4.2) with the code
            // already selected, can end its conversion after the counters
            // are cleared. 199 to 201.
            bench.verdict("and TIM8's TRGO paces the group through the handed-over code: one "
                          "conversion a trigger",
                          paced >= 199u && paced <= 201u);
        } else {
            print(serial, "  TIM8: this build's timer driver does not reach it, so its TRGO is "
                          "not driven here",
                  crlf);
        }

        // The injected group's field, and the follower's two.
        const bool j_took = A::injected_trigger(AdcInjectedTrigger::tim8_cc4);
        const bool j_back = A::injected_trigger() == AdcInjectedTrigger::tim8_cc4 &&
                            Afio::remap_code(A::injected_trigger_remap) == 1u;
        (void)A::injected_trigger(AdcInjectedTrigger::exti15);
        const bool j_clear = Afio::remap_code(A::injected_trigger_remap) == 0u;
        (void)B::init(clock);
        const bool b_took = B::trigger(AdcTrigger::tim8_trgo) &&
                            B::injected_trigger(AdcInjectedTrigger::tim8_cc4);
        const bool b_back = Afio::remap_code(B::regular_trigger_remap) == 1u &&
                            Afio::remap_code(B::injected_trigger_remap) == 1u &&
                            Afio::remap_code(A::regular_trigger_remap) == 0u;
        (void)B::trigger(AdcTrigger::exti11);
        (void)B::injected_trigger(AdcInjectedTrigger::exti15);
        bench.verdict("the injected group's TIM8_CC4 and ADC2's two fields are four separate bits "
                      "of AFIO_PCFR1, each written and read back without touching the others",
                      j_took && j_back && j_clear && b_took && b_back);
        A::interrupts(A::converted_interrupt, false);
        all_off();
    }
}

// ===========================================================================
// n - ADC2's own request, on DMA2's channel 5
// ===========================================================================
template <uint8_t n = 2, bool on = dma_request_channel(DmaRequest::adc2).present()>
void tn_adc2_dma() {
    if constexpr (on) {
        using A = Adc<n>;
        using Ch = DmaChannel<A::dma_slot.controller, A::dma_slot.channel>;
        static_assert(dma_claim<DmaSlotId<A::dma_slot.controller, A::dma_slot.channel>,
                                DmaOwner<DmaPeriph::adc, n, DmaSignal::rx>>);
        all_off();
        drive_levels();
        // THE DIE IS ASKED FIRST. The request is a lot's (table 11-3's
        // note), and a die without it keeps no DMA bit in ADC2's CTLR2 - so
        // init() refuses a configuration that asks for one there.
        const bool up = A::init(clock, AdcConfig{.dma = true});
        if (!up) {
            const bool plain = A::init(clock, AdcConfig{});
            const bool bit = A::dma(true);
            const bool reads = A::dma();
            A::sample_time_all(AdcSampleTime::cycles28_5);
            A::select_channel(ch_high);
            // And nothing reaches the channel either: the bit dma() wrote
            // and the die dropped, the channel loaded, continuous
            // conversions for 2 ms.
            Ch::stop();
            const bool loaded = Ch::load(DmaTransfer{
                .peripheral = A::data_address(),
                .memory = const_cast<uint16_t*>(captured),
                .count = 8,
                .config = {.peripheral_width = DmaWidth::half,
                           .memory_width = DmaWidth::half,
                           .priority = DmaPriority::high},
            });
            A::continuous(true);
            A::start();
            spin_us<Ruler>(2000);
            const uint16_t left = Ch::remaining();
            const bool converting = A::result_counts() >= 4000u;
            A::continuous(false);
            Ch::stop();
            print(serial, "  ADC2's DMA bit read back ", reads ? "SET" : "clear",
                  "; with it written anyway, DMA2 channel ", Ch::number, " still holds ", left,
                  " of 8 after 2 ms of continuous conversions of the rail", crlf);
            bench.verdict("on this die's lot ADC2 has no request: CTLR2.DMA keeps no bit written "
                          "into it, init() refuses a configuration that asks for one and dma() "
                          "answers false",
                          plain && !bit && !reads);
            bench.verdict("and no request reaches DMA2's channel 5 while the converter runs",
                          loaded && converting && left == 8u);
            all_off();
            return;
        }
        A::sample_time_all(AdcSampleTime::cycles28_5);
        A::select_channel(ch_high);
        for (uint8_t i = 0; i < 8u; ++i) {
            captured[i] = 0xFFFFu;
        }
        Ch::stop();
        const bool loaded = Ch::load(DmaTransfer{
            .peripheral = A::data_address(),
            .memory = const_cast<uint16_t*>(captured),
            .count = 8,
            .config = {.direction = DmaDirection::peripheral_to_memory,
                       .circular = false,
                       .memory_to_memory = false,
                       .peripheral_increment = false,
                       .memory_increment = true,
                       .peripheral_width = DmaWidth::half,
                       .memory_width = DmaWidth::half,
                       .priority = DmaPriority::high},
        });
        A::continuous(true);
        A::clear_flags(AdcFlag::all);
        A::start();
        const bool done = wait_until<Ruler>([] { return Ch::flag(DmaFlag::complete); }, 20'000u);
        const uint16_t left = Ch::remaining();
        A::continuous(false);
        Ch::stop();
        (void)A::dma(false);
        bool all_rail = done;
        for (uint8_t i = 0; i < 8u && all_rail; ++i) {
            all_rail = captured[i] >= 4000u;
        }
        print(serial, "  ADC2 on DMA", Ch::controller, " channel ", Ch::number, ": ",
              done ? "the block completed" : "NO completion", ", ", left, " left; ",
              captured[0], " ", captured[1], " ... ", captured[7], crlf);
        bench.verdict("ADC2 comes up with its DMA bit, which only this class's table gives it",
                      up && loaded);
        bench.verdict("and its request reaches DMA2's channel 5: eight conversions of the rail "
                      "land in memory (table 11-3's ADC2 row, which its note gives to some lots "
                      "only)",
                      all_rail);
        all_off();
    }
}

// ===========================================================================
// o - the ADC clock's two duty bits
// ===========================================================================
template <uint8_t n = 1>
void to_duty() {
    // ADCDUTY is every class's bit (3.4.2); ADC_DUTY_SEL the CH32V30x_D8's, whose
    // verb writes nothing and answers false on the CH32V203's classes, so there
    // its row is the 50 % clock again and its lines say so.
    constexpr bool d8 = device::device_class == DeviceClass::v30x_d8;
    {
        using A = Adc<n>;
        all_off();
        drive_levels();
        (void)bring_up();
        A::sample_time_all(AdcSampleTime::cycles28_5);
        struct Setting {
            bool sel;
            bool ext;
            const char* name;
        };
        constexpr Setting settings[3] = {{false, false, "50 %"},
                                         {true, false, "ADC_DUTY_SEL"},
                                         {false, true, "ADCDUTY"}};
        uint16_t high[3] = {};
        uint16_t low[3] = {};
        uint16_t vref[3] = {};
        uint32_t length[3] = {};
        bool sel_read_back = false;
        bool sel_answer = false;
        for (uint8_t i = 0; i < 3u; ++i) {
            const bool answer = Rcc::adc_duty_75(settings[i].sel);
            Rcc::adc_duty_extended(settings[i].ext);
            if (settings[i].sel) {
                sel_read_back = Rcc::adc_duty_75();
                sel_answer = answer;
            }
            spin_us<Ruler>(100);
            A::select_channel(ch_high);
            (void)A::read();
            high[i] = A::read_settled(4);
            A::select_channel(ch_low);
            (void)A::read();
            low[i] = A::read_settled(4);
            A::select(AdcInput::vrefint);
            (void)A::read();
            vref[i] = A::read_settled(4);
            length[i] = conversion_half_x10(time_conversions<n>(ch_high, tear_items), tear_items);
            print(serial, "  ", settings[i].name, ": the rail ", high[i], ", ground ", low[i],
                  ", VREFINT ", vref[i], ", a conversion ", length[i] / 20u, ".",
                  (length[i] / 2u) % 10u, " cycles", crlf);
        }
        (void)Rcc::adc_duty_75(false);
        Rcc::adc_duty_extended(false);
        if constexpr (d8) {
            print(serial, "  ADC_DUTY_SEL ", sel_read_back ? "read back as set" : "read back CLEAR",
                  " - the bit 3.4.2's note gives to some lots of this class only", crlf);
            // The verb's answer IS a read-back of the same bit (clock.hpp), so
            // comparing the two would judge nothing: both printed.
            print(serial, "  adc_duty_75(true) answered ", sel_answer ? "true" : "false",
                  crlf);
        } else {
            print(serial, "  ADC_DUTY_SEL is not this class's (3.4.2): adc_duty_75(true) answered ",
                  sel_answer ? "true" : "false", " and wrote nothing, its row the 50 % clock again", crlf);
        }
        // The readings under either duty bit are judged by which of the
        // 50 % clock's three they are nearest (nearest()): the converter's
        // noise between two readings has no figure written here, so how far
        // they moved is printed, not bounded.
        const uint16_t refs[3] = {high[0], low[0], vref[0]};
        bool same_readings = true;
        bool same_length = true;
        uint16_t moved = 0;
        for (uint8_t i = 1; i < 3u; ++i) {
            if (nearest(high[i], refs) != 0u || nearest(low[i], refs) != 1u ||
                nearest(vref[i], refs) != 2u) {
                same_readings = false;
            }
            for (const uint16_t d : {distance16(high[i], high[0]), distance16(low[i], low[0]),
                                     distance16(vref[i], vref[0])}) {
                moved = d > moved ? d : moved;
            }
            // Two spans of the same 64 conversions differ by their late
            // ends alone, each 0 to span_late_x10.
            const uint32_t d = length[i] > length[0] ? length[i] - length[0] : length[0] - length[i];
            if (d > span_late_x10) {
                same_length = false;
            }
        }
        print(serial, "  the largest move of a reading under a duty bit: ", moved, " counts",
              crlf);
        bench.verdict("under either duty bit the converter still reads the rail, ground and "
                      "VREFINT - each reading nearest the 50 % clock's of the same source",
                      same_readings);
        bench.verdict("and neither moves the conversion time: a duty cycle is not a period (the "
                      "lengths within the span's late end of each other)",
                      same_length);
        all_off();
    }
}

/// The CH32V303's five letters, registered where the part is one: a
/// template, so the other series carries neither their code nor their
/// prose.
/// The letters that need ADC2: every part of the stratum has it but the
/// CH32V203RB, whose one converter leaves them out of the menu.
template <bool on = device::adc_count >= 2u>
void register_two_converter_letters() {
    if constexpr (on) {
        bench.letter('q', "ADC2 alone: its injected group, its watchdog, its triggers",
                     tq_adc2_alone<>);
        bench.letter('s', "the interleaved, alternate-trigger and injected simultaneous modes",
                     ts_dual_modes<>);
    }
}

/// The CH32V303's letters, each registered on the fact its body is gated
/// by: the class's short sampling, the DAC, TIM8's trigger column (the
/// CH32V303RC's and VC's alone), ADC2's request on DMA2. Letter o, the duty
/// bits, is both series' and registered with the common letters.
template <bool on = device::device_class == DeviceClass::v30x_d8>
void register_v303_letters() {
    if constexpr (!on) {
        return;
    }
    if constexpr (adc_has_short_sampling) {
        bench.letter('k', "ADC_SMP_SEL: the four short sampling times", tk_short_sampling<>);
    }
    if constexpr (device::has_dac) {
        bench.letter('l', "the DAC on PA4 through the sampler: linearity, and the PGA",
                     tl_dac_source<>);
    }
    if constexpr (adc_has_tim8_triggers) {
        bench.letter('m', "code 110 handed to TIM8 through AFIO", tm_tim8_remap<>);
    }
    if constexpr (dma_request_channel(DmaRequest::adc2).present()) {
        bench.letter('n', "ADC2's own request on DMA2's channel 5", tn_adc2_dma<>);
    }
}

/// Letter l's ISR glue: the result handed to the DAC loop's sampler.
/// False, and nothing, on a part without the DAC.
template <typename Sampler = DacSampler, bool has = device::has_dac>
bool dac_sample_isr() {
    if constexpr (has) {
        if (adc_mode == AdcMode::dac_sampling) {
            const uint8_t in = Adc<1>::selected();
            const uint16_t v = Adc<1>::result_counts();
            (void)Adc<1>::isr();
            post<Sampler>(Sampled{v, in});
            return true;
        }
    }
    return false;
}

// ===========================================================================
// The menu
// ===========================================================================
void banner() {
    print(serial, crlf, "test_vx03_adc - the converters of RM ch. 12, at ",
          SysClock::hz / 1'000'000u, " MHz with ADCCLK ", SysClock::adc_hz / 1'000'000u,
          " MHz", crlf,
          "  no wires: the levels are a pad driven or pulled by its own port, VREFINT "
          "and the temperature sensor",
          crlf);
    bench.menu();
}

}  // namespace

/// What the vector counts of one converter's flags.
template <uint8_t n>
[[gnu::always_inline]] inline void count_hits() {
    const uint32_t hit = brio::Adc<n>::isr();
    if ((hit & brio::AdcFlag::converted) != 0u) {
        eoc_calls = static_cast<uint16_t>(eoc_calls + 1u);
        if (captured_count < 8u) {
            captured[captured_count] = brio::Adc<n>::result_counts();
            captured_count = static_cast<uint8_t>(captured_count + 1u);
        }
    }
    if ((hit & brio::AdcFlag::injected) != 0u) {
        jeoc_calls = static_cast<uint16_t>(jeoc_calls + 1u);
    }
    if ((hit & brio::AdcFlag::watchdog) != 0u) {
        awd_calls = static_cast<uint16_t>(awd_calls + 1u);
    }
}

// The one vector both converters report on. In the samplers' letters it
// carries the result into a kernel; everywhere else it counts.
BRIO_CH32_VECTOR(adc1_2_handler) {
    if (adc_mode == AdcMode::sampling) {
        const uint8_t in = brio::Adc<1>::selected();
        const uint16_t v = brio::Adc<1>::result_counts();
        (void)brio::Adc<1>::isr();
        brio::post<Sampler>(brio::Sampled{v, in});
        return;
    }
    if (dac_sample_isr()) {
        return;
    }
    count_hits<1>();
    if constexpr (brio::device::adc_count >= 2u) {
        if (adc2_live) {
            count_hits<2>();
        }
    }
}

BRIO_CH32_VECTOR(dma1_channel1_handler) {
    const uint8_t f = Source::service();
    if ((f & Source::flag_marks) != 0u) {
        (void)Source::complete(f);
        if (!stream_direct) {
            brio::post<Relay>(brio::BlockDone{});
        }
    }
    if ((f & Source::flag_error) != 0u) {
        Source::fail();
    }
}

/// Letter d's tear window: read CNTR and stop the channel, nothing else.
BRIO_CH32_VECTOR(dma1_channel2_handler) {
    using Tear = brio::DmaChannel<1, 2>;
    const uint16_t left = Tear::remaining();
    Tear::enable(false);
    (void)Tear::isr();
    if (!tear_seen) {
        tear_left = left;
        tear_seen = true;
    }
}

BRIO_CH32_LEAF_VECTOR(exti15_10_handler) {
    const uint32_t up = brio::Exti::isr(brio::Exti::vector_lines(brio::Irq::exti15_10));
    if (up != 0u) {
        exti_calls = static_cast<uint16_t>(exti_calls + 1u);
    }
}

BRIO_CH32_LEAF_VECTOR(systick_handler) { brio::Ticker::tick(); }
BRIO_CH32_LEAF_VECTOR(usart1_handler) { (void)Serial::isr(); }

int main() {
    const bool clock_ok = SysClock::init();
    const bool serial_ok = Serial::init(clock, 115200);
    const bool tick_ok = brio::Ticker::init(clock);
    brio::enable_interrupts();

    bench.letter('a', "the power-up, the calibration, and VREFINT", ta_calibration);
    bench.letter('b', "the temperature sensor on channel 16", tb_temperature);
    bench.letter('c', "two known levels, and the sampling ladder on a 40 kOhm source",
                 tc_levels);
    bench.letter('d', "the stream: scan, DMA, the ping-pong engine behind a relay", td_stream);
    bench.letter('e', "the injected group preempting a continuous conversion", te_injected);
    bench.letter('f', "the analog watchdog and its interrupt", tf_watchdog);
    bench.letter('g', "the triggers: a timer's TRGO and an EXTI line", tg_triggers);
    bench.letter('h', "the dual mode: two converters, one register", th_dual);
    bench.letter('i', "discontinuous mode: a sequence stepped by twos", ti_discontinuous);
    bench.letter('j', "the sampler walking three inputs in a kernel", tj_sampler);
    bench.letter('p', "the conversion's tail at the four long sampling times", tp_tail);
    bench.letter('o', "the ADC clock's two duty bits", to_duty<>);
    bench.letter('t', "the stream's alignment: every block judged, across stalls and re-arms",
                 tt_alignment);
    bench.letter('x', "what puts a conversion in front of a stream: the candidates staged",
                 tx_first_element);
    register_two_converter_letters();
    bench.letter('r', "JAUTO: twenty conversions from one start", tr_jauto);
    register_v303_letters();

    if (serial_ok) {
        print(serial, crlf, "boot: clk=", clock_ok ? "PLL96" : "FAILED",
              " tick=", tick_ok ? "STK" : "FAILED", crlf);
        banner();
        bench.prompt();
    }

    for (;;) {
        uint8_t c = 0;
        if (!Serial::read_byte(c)) {
            continue;
        }
        if (c == '\r' || c == '\n') {
            continue;
        }
        print(serial, static_cast<char>(c), crlf);
        if (c == '?') {
            banner();
        } else {
            bench.handle(static_cast<char>(c));   // a key it does not hold answered by the bench
        }
        print(serial, "  stack: ", brio::stack_untouched(), " B never touched", crlf);
        bench.prompt();
    }
}
