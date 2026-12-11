// test_samc_adc - the reference bench suite for samc21/adc.hpp.
//
// A test_<target>_<subject> suite is a menu of single-letter tests over
// the console, judged by brio's "ALL: N pass, M fail" grammar
// (util/testbench.hpp owns that grammar). It is a REFERENCE test: it is
// meant to keep passing through every later restructuring of the driver
// under it.
//
// NOTHING TO WIRE. An ADC input is a DIRECT connection to the pad, so a
// pad left under PORT and driven as an ordinary output is a rail the
// converter measures. The other voltages in the room are all internal:
// the SUPC bandgap through MUXPOS INTREF, the quarter-scaled analog
// supply, the quarter-scaled core supply, and the three reference
// divisions of VDDANA.
//
// WHAT THIS SUITE DOES NOT DO, said once: it uses NO SWEPT SOURCE.
// Every measurement here is a rail, an internal divider or a bandgap,
// so a transfer curve and anything else needing an arbitrary mid-rail
// voltage is outside it - that is test_samc_analog's half of the
// chapter, where the DAC drives the shared pad.
//
// THE PADS, and why these: PA08 and PA09 are the only two pads on this
// package that reach BOTH converters (PA08 = ADC0/AIN8 and ADC1/AIN10),
// which is what makes letter d - one input, two converters - possible at
// all. PA04 and PA05 are ADC0/AIN4 and AIN5 and both are free here.
//
// What is exercised, letter by letter:
//   a  the block: geometry, the vocabularies it publishes, the FACTORY
//      CALIBRATION copied out of the NVM row, and every refusal
//   b  the rails, and the internal supply channels against them
//   c  INTREF, VREFOE and where VDD really is - from the ADC's side
//   d  ONE PAD, TWO CONVERTERS: how far apart ADC0 and ADC1 read
//   e  averaging and oversampling: the noise they buy, measured
//   f  conversion time against 45-22's formula, on the crystal
//   g  the window monitor, and MODE4's documented ambiguity settled
//   h  THE EVENT CHAIN: a timer event starts each conversion, the
//      converter's own interrupt takes the result, and a second timer
//      counts the result-ready events
//   i  util/analog_sampler.hpp INSIDE A REAL KERNEL, walking a list of
//      inputs on this converter
//   j  LEFTADJ and GAINCORR measured, the WINMON and OVERRUN interrupts
//      each armed alone, and three wakes from STANDBY against
//      bench_sleep.hpp's backstop: RESRDY (RUNSTDBY set, and clear as the
//      control), then WINMON and OVERRUN each armed alone
//   k  FLUSH timed on a slow result: from software into a conversion in
//      flight and onto an idle converter, and from an event both ways
//
// build: boards = c21j
// build: monitor_speed = 115200

#include <stdint.h>
#include <variant>

#include "kernel/tenuto.hpp"
#include "kernel/post.hpp"
#include "kernel/time_event.hpp"
#include "samc21/adc.hpp"
#include "samc21/clock.hpp"
#include "samc21/evsys.hpp"
#include "samc21/nvic.hpp"
#include "samc21/nvm.hpp"
#include "samc21/pin.hpp"
#include "samc21/platform.hpp"
#include "samc21/sercom.hpp"
#include "samc21/supc.hpp"
#include "samc21/tc.hpp"
#include "samc21/ticker.hpp"
#include "util/analog.hpp"
#include "util/analog_sampler.hpp"
#include "util/print.hpp"
#include "util/test_wait.hpp"
#include "util/testbench.hpp"

#include "bench_sleep.hpp"

using SysClock = brio::Clock<brio::ClockSource::internal, 48'000'000>;
constexpr SysClock clock;

namespace {

using namespace brio;

constexpr UartPads console_pads{
    .tx = SercomPad::pad0,
    .rx = SercomPad::pad1,
    .tx_pin = {'B', 30, PinFunction::d},
    .rx_pin = {'B', 31, PinFunction::d},
};
using Serial = Uart<5, console_pads>;
constexpr Serial serial;

TestBench<Serial> bench;

/// The SysTick ticker read as CPU cycles: the ruler of this suite's
/// waits (util/test_wait.hpp).
struct Ruler {
    static uint32_t now() { return Ticker::cycles(); }
    static constexpr uint32_t hz() { return SysClock::hz; }
};

/// Every queued console byte off the wire, bounded (util/test_wait.hpp):
/// false on a wedged console.
bool console_drain() { return brio::console_drain<Ruler, Serial>(); }

using brio::crlf;
using brio::print;

// ---------------------------------------------------------------------------
// The pads and the converters
// ---------------------------------------------------------------------------
using PadShared = Pin<'A', 8>;    // ADC0/AIN8 and ADC1/AIN10
using PadShared2 = Pin<'A', 9>;   // ADC0/AIN9 and ADC1/AIN11
using PadA4 = Pin<'A', 4>;        // ADC0/AIN4
using PadA5 = Pin<'A', 5>;        // ADC0/AIN5

using Adc0 = Adc<0>;
using Adc1 = Adc<1>;

/// GCLK generator 0 is the 48 MHz main clock; at DIV32 that is a
/// nominal 1.5 MHz CLK_ADC, comfortably inside table 45-22's
/// 160 kHz .. 16 MHz. Letter f swaps in the crystal, where TIME is the
/// measurand and OSC48M's 5100 ppm error would be the reported number's.
constexpr uint8_t adc_gen = 0;
constexpr uint32_t adc_gen_hz = SysClock::hz;

/// Where this board's supply sits, in millivolts: 0 until locate_vdd()
/// has read it (once a boot, before the first verdict that rests on it),
/// refined by letter c. The board takes 3.3 V or 5 V on a jumper
/// (docs/boards/samc21j.md), so no figure is assumed.
uint16_t vdd_mv = 0;

/// How far the located supply can sit from the true one, per mille. The
/// supply is a bandgap level read by ADC0 against VDDANA, so the true
/// supply is vdd_mv x (the level + ADC0's error) / the nominal; worst at
/// the 1.024 V level: 1003..1045 mV (table 45-36, at 5.0 V) moved by the
/// levels' supply coefficient over 2.7..5.5 V (-0.2..+0.3 %/V, the
/// table's typical, the only figure it gives): 996..1050 mV, and ADC0's
/// error reading it (table 45-24's maxima: offset 80 mV, gain 42 mV x
/// 0.39 - the level's fraction of a 2.7 V supply - and INL 4 counts, 5.4
/// mV at 5.5 V: 102 mV) - a factor of 894/1024 .. 1152/1024.
constexpr uint32_t supply_lo_permille = 873;

/// The most counts of 4096 a voltage of `mv` (up to 1000) can be against
/// the true supply, given the located one (rounded up); full scale when
/// no supply has been located (nothing judged tight).
uint32_t located_counts(uint32_t mv) {
    if (vdd_mv == 0u) return 4096u;
    return (mv * 4096u * 1000u + vdd_mv * supply_lo_permille - 1u) /
           (vdd_mv * supply_lo_permille);
}

/// A reading of a pad at the upper rail, ADC0 against VDDANA: full scale
/// less the tabled offset and gain (table 45-24: 80 + 42 mV, the larger
/// of its 3.0 V and 5.0 V rows), 4 counts of INL and one of
/// quantization. Anything when the supply has not been located.
bool at_upper_rail(uint32_t counts) {
    if (vdd_mv == 0u) return true;
    return counts + located_counts(122u) + 5u >= 4096u;
}

// ---------------------------------------------------------------------------
// The stopwatch, for letter f only: TC0 + TC1 as one 32-bit counter, and
// THE RULER IS THE BOARD'S CRYSTAL. A conversion time reported against
// OSC48M would carry that oscillator's 5100 ppm and its wander into a
// verdict about the ADC.
// ---------------------------------------------------------------------------
using Stopwatch = Tc<0>;
constexpr uint32_t crystal_hz = 24'000'000UL;
constexpr uint8_t gen_crystal = 2;
constexpr uint32_t stopwatch_hz = crystal_hz / 8u;
bool on_crystal = false;

bool stopwatch_start() {
    on_crystal = Xosc::init(XoscConfig{.hz = crystal_hz, .startup = 4}) &&
                 Gclk<gen_crystal>::configure(GclkConfig{.source = GclkSource::xosc});
    if (!on_crystal) {
        return false;
    }
    return Stopwatch::init(gen_crystal) &&
           Stopwatch::configure(TcConfig{.mode = TcMode::count32,
                                         .prescaler = TcPrescaler::div8}) &&
           Stopwatch::enable(true);
}

uint32_t ticks_now() { return Stopwatch::count32(); }

// ---------------------------------------------------------------------------
// The event fabric: the event channels take their clock from generator 6.
// ---------------------------------------------------------------------------
constexpr uint8_t ev_start_channel = 0;    // TC2 overflow -> ADC0 START
constexpr uint8_t ev_result_channel = 1;   // ADC0 RESRDY  -> TC3 counts
constexpr uint8_t ev_gen = 6;
using EvGen = Gclk<ev_gen>;
using Pacer = Tc<2>;      // the trigger source
using Counter = Tc<3>;    // counts result-ready events

/// Letter h's capture: while `chain_capture` is set, ADC0_Handler stores
/// the first `chain_results` results here instead of posting them to the
/// sampler. VOLATILE because the handler writes what the letter reads.
constexpr uint16_t chain_results = 16;
volatile uint16_t results[chain_results];
volatile bool chain_capture = false;
volatile uint16_t chain_taken = 0;   ///< results stored
volatile uint16_t chain_seen = 0;    ///< RESRDY interrupts taken

// ---------------------------------------------------------------------------
// Helpers
// ---------------------------------------------------------------------------

/// The pause after a pad, a channel or a reference changes: 4 ms, over
/// three hundred conversions at 1.5 MHz (12 us each) and long enough for
/// the bandgap's output to settle behind a VREF change.
void settle() { brio::spin_us<Ruler>(4'000); }

bool near(uint32_t a, uint32_t b, uint32_t tol) {
    return (a > b ? a - b : b - a) <= tol;
}

/// Drive a pad from PORT. The pad stays under PORT - no PMUX - because
/// the analog input reaches it directly and the mux would take the
/// output driver away.
template <class P>
void drive(bool high) {
    P::output();
    if (high) {
        P::set();
    } else {
        P::clear();
    }
}

/// The precondition every measurement here rests on: does this pad go
/// where PORT drives it? Read back through PORT.IN before any converter
/// looks at it.
template <class P>
bool pad_follows_port() {
    P::output();
    P::set();
    settle();
    const bool high = P::read();
    P::clear();
    settle();
    const bool low = P::read();
    return high && !low;
}

/// Hand a pad back as reset leaves it: an input, its buffer off, no pull
/// (configure({}) alone would leave the output driver on).
template <class P>
void hand_back() {
    P::input();
    P::configure({});
}

/**
 * One converter up with a given configuration, on the main clock or the
 * crystal. ADC0 through ERRATUM 1.4.10'S RECOVERY when it is needed:
 * once ADC1 has been enabled with ADC0 down, ADC0.SYNCBUSY.ENABLE may
 * stand and Adc<0>::init() answer false (samc21/adc.hpp); bringing ADC1
 * up first and ADC0 second is the way out docs/samc21/adc.md records.
 * It says so when it acts, so no letter depends on what letter d (the
 * erratum's own trigger) left behind.
 */
template <class A>
bool adc_up(const AdcConfig& cfg, uint8_t generator = adc_gen) {
    const uint32_t hz = generator == adc_gen ? adc_gen_hz : crystal_hz;
    if (A::init(generator, cfg, hz)) {
        return true;
    }
    if constexpr (A::is_host) {
        if ((A::sync_busy() & ADC_SYNCBUSY_ENABLE_Msk) == 0u) {
            return false;
        }
        print(serial, "  [erratum 1.4.10: ADC0.SYNCBUSY.ENABLE stands - bringing "
              "ADC1 up first]", crlf);
        A::release();
        Adc1::release();
        if (!Adc1::init(generator, AdcConfig{.prescaler = cfg.prescaler}, hz)) {
            return false;
        }
        const bool ok = A::init(generator, cfg, hz);
        Adc1::release();
        return ok;
    }
    return false;
}

/// The mean of `count` readings, in counts. The converter must be
/// configured and the input selected.
template <class A>
uint32_t mean_of(uint16_t count) {
    A::discard(2);   // the mux change and the first conversion after it
    uint32_t sum = 0;
    for (uint16_t i = 0; i < count; ++i) {
        sum += A::read();
    }
    return count == 0u ? 0u : (sum + count / 2u) / count;
}

struct Spread {
    uint16_t low;
    uint16_t high;
    uint32_t mean;
    uint16_t span() const { return static_cast<uint16_t>(high - low); }
};

template <class A>
Spread spread_of(uint16_t count) {
    A::discard(2);
    uint16_t lo = 0xFFFFu;
    uint16_t hi = 0;
    uint32_t sum = 0;
    for (uint16_t i = 0; i < count; ++i) {
        const uint16_t v = A::read();
        if (v < lo) {
            lo = v;
        }
        if (v > hi) {
            hi = v;
        }
        sum += v;
    }
    return Spread{lo, hi, count == 0u ? 0u : (sum + count / 2u) / count};
}

/// counts -> millivolts, against the configured reference.
template <class A>
uint16_t counts_mv(uint32_t counts, uint16_t known_mv,
                   VrefLevel level = VrefLevel::v1_024) {
    return adc_mv(counts, A::result_steps(), ref_mv(A::reference(), known_mv, level));
}

const char* yes_no(bool v) { return v ? "yes" : "no"; }

/**
 * VDDANA located, once a boot: the 1.024 V bandgap level (MUXPOS INTREF,
 * VREFOE set - letter c shows the channel dead without it) against VDDANA
 * as the reference, at SAMPLEN 14 (the 10 us table 45-22 asks of the
 * channel). The level sits under every supply the device runs on
 * (2.7..5.5 V, DS60001479M table 45-2), so the reading never saturates;
 * its accuracy is the level's and ADC0's, as supply_lo_permille spells
 * out. Leaves ADC0 released and SUPC.VREF at reset; false when the
 * converter does not come up or the channel reads no level.
 */
bool locate_vdd() {
    if (vdd_mv != 0u) {
        return true;
    }
    if (!adc_up<Adc0>(AdcConfig{.reference = Ref::vddana,
                                .prescaler = AdcPresc::div32,
                                .sample_length = 14})) {
        return false;
    }
    (void)Vref::configure(VrefConfig{.level = VrefLevel::v1_024, .output_enable = true});
    Adc0::select(AdcInput::intref);
    settle();
    const uint32_t counts = mean_of<Adc0>(32);
    (void)Vref::configure(VrefConfig{});
    Adc0::release();
    // What the level can read under any supply the device runs on, with
    // ADC0's tabled errors (letter c's arithmetic): outside 676..1737 no
    // level was read, and a smaller count would overflow the millivolts.
    if (counts < 676u || counts > 1737u) {
        return false;
    }
    vdd_mv = static_cast<uint16_t>((1024UL * 4096UL + counts / 2u) / counts);
    return true;
}

/// locate_vdd() for a letter whose verdicts rest on the supply: a failure
/// is the letter's verdict.
bool need_vdd() {
    const bool ok = locate_vdd();
    if (!ok) {
        bench.verdict("VDDANA located through the 1.024 V bandgap level", false);
    }
    return ok;
}

/// Whether a bandgap level of `level_mv` can be read against a supply
/// located at `supply_mv` without saturating: the level at its top
/// (+2.05 %, table 45-36, and 0.69 % of typical supply coefficient: x
/// 1.028) with ADC0's offset and gain at full scale over it (122 mV,
/// table 45-24), under the least the true supply can be
/// (supply_lo_permille).
constexpr bool level_below_supply(uint32_t level_mv, uint32_t supply_mv) {
    return level_mv * 1028u + 122'000u < supply_mv * supply_lo_permille;
}

// =============================================================================
// a - the block, the vocabularies it publishes, the calibration, the refusals
// =============================================================================
void ta_block() {
    bench.verdict("two converters, twelve external channels each, and the pair "
                  "is not symmetric",
                  adc_count() == 2u && Adc0::external_channels == 12u &&
                      Adc1::external_channels == 12u && Adc0::is_host &&
                      Adc1::is_client);

    print(serial, "  EVSYS: ADC0 RESRDY gen ", Adc0::resrdy_generator,
          ", WINMON gen ", Adc0::winmon_generator, ", START user ",
          Adc0::start_event_user, ", FLUSH user ", Adc0::flush_event_user,
          " (asynchronous path only)", crlf);
    print(serial, "  GCLK ids ", Adc0::gclk_id,
          " and ", Adc1::gclk_id, crlf);
    bench.verdict("the generator and user codes are table 29-3's own",
                  Adc0::resrdy_generator == 0x43u && Adc0::winmon_generator == 0x44u &&
                      Adc1::resrdy_generator == 0x45u &&
                      Adc0::start_event_user == 28u && Adc1::start_event_user == 30u);

    // THE PAD MAP IS PER INSTANCE, which is why the reserve's ADC entry
    // carries two maps rather than one.
    bench.verdict("ONE PAD, TWO NUMBERS: PA08 is ADC0/AIN8 and ADC1/AIN10",
                  Adc0::ain_of('A', 8) == 8 && Adc1::ain_of('A', 8) == 10);
    bench.verdict("and PA04 belongs to ADC0 alone",
                  Adc0::ain_of('A', 4) == 4 && Adc1::ain_of('A', 4) < 0);
    bench.verdict("this package (the J) bonds every AIN of both converters",
                  Adc0::ain_exists(2) && Adc1::ain_exists(0) && Adc1::ain_exists(6));

    // The refusals that are the chapter's rules.
    bench.verdict("accumulating more than one sample at 12-bit resolution is "
                  "REFUSED - 38.6.2.9's Note is the driver's rule",
                  !Adc0::config_valid(AdcConfig{.average = AdcAverage::samples16,
                                                .adjust = 4}) &&
                      Adc0::config_valid(AdcConfig{.resolution = AdcRes::bits16,
                                                   .average = AdcAverage::samples16,
                                                   .adjust = 4}));
    bench.verdict("offset compensation beside a non-zero SAMPLEN is refused "
                  "(38.8.12)",
                  !Adc0::config_valid(AdcConfig{.sample_length = 3,
                                                .offset_compensation = true}));
    bench.verdict("rail-to-rail without it is refused (38.6.3.2)",
                  !Adc0::config_valid(AdcConfig{.rail_to_rail = true}) &&
                      Adc0::config_valid(AdcConfig{.rail_to_rail = true,
                                                   .offset_compensation = true}));
    bench.verdict("a Reserved reference code is refused",
                  !Adc0::config_valid(AdcConfig{.reference = static_cast<Ref>(6)}));
    bench.verdict("SLAVEEN on the host and DUALSEL on the client are refused",
                  !Adc0::config_valid(AdcConfig{.client_enable = true}) &&
                      !Adc1::config_valid(AdcConfig{.dual = AdcDual::interleave}));
    bench.verdict("the negative multiplexer is SIX pads wide, not twelve",
                  adc_negative_valid(AdcNegative::ain5) &&
                      !adc_negative_valid(static_cast<AdcNegative>(6)));
    bench.verdict("at a 48 MHz generator DIV2 leaves the 16 MHz ceiling and "
                  "init() refuses it, while DIV4 is accepted",
                  !adc_clock_in_range(adc_gen_hz, AdcPresc::div2) &&
                      !Adc0::init(adc_gen, AdcConfig{.prescaler = AdcPresc::div2},
                                  adc_gen_hz) &&
                      adc_clock_in_range(adc_gen_hz, AdcPresc::div4));

    // THE PROMISE samc21/nvm.hpp's comment makes: the factory
    // calibration is there to be copied into the converter.
    const NvmCalibration cal = NvmCalibration::read();
    bench.verdict("ADC0 comes up", adc_up<Adc0>(AdcConfig{}));
    bench.verdict("ADC1 comes up", adc_up<Adc1>(AdcConfig{}));
    print(serial, "  NVM software calibration row: ADC0 biasrefbuf ",
          cal.adc0_biasrefbuf(), " biascomp ", cal.adc0_biascomp(),
          ", ADC1 biasrefbuf ", cal.adc1_biasrefbuf(), " biascomp ",
          cal.adc1_biascomp(), crlf);
    print(serial, "  CALIB after init: ADC0 ", Hex{Adc0::calibration()},
          ", ADC1 ", Hex{Adc1::calibration()}, crlf);
    bench.verdict("INIT COPIED THE FACTORY CALIBRATION INTO ADC0.CALIB - "
                  "38.5.10 calls it mandatory and samc21/nvm.hpp typed the "
                  "fields for exactly this",
                  Adc0::bias_reference_buffer() == cal.adc0_biasrefbuf() &&
                      Adc0::bias_comparator() == cal.adc0_biascomp());
    bench.verdict("and ADC1's, from ITS OWN pair of fields",
                  Adc1::bias_reference_buffer() == cal.adc1_biasrefbuf() &&
                      Adc1::bias_comparator() == cal.adc1_biascomp());
    bench.verdict("CALIB is enable-protected, so a reload under a running "
                  "converter is refused",
                  Adc0::enabled() && !Adc0::load_calibration());

    // EVCTRL is enable-protected too, and ERRATUM 1.4.4 IS CODE.
    bench.verdict("the event control is refused while the converter runs",
                  !Adc0::event_config(AdcEventControl{.result_out = true}));
    bench.verdict("and accepted with it disabled",
                  Adc0::enable(false) &&
                      Adc0::event_config(AdcEventControl{.start_in = true,
                                                         .result_out = true}));
    const AdcEventControl back = Adc0::event_config();
    bench.verdict("reading back field for field", back.start_in && back.result_out &&
                                                      !back.flush_in);
    bench.verdict("ERRATUM 1.4.4 AS CODE: start_on() refuses a SYNCHRONOUS "
                  "channel - a synchronized event during a conversion is never "
                  "acknowledged and stalls the whole channel",
                  !Adc0::start_on(ev_start_channel,
                                  EventChannelConfig{.generator = 1,
                                                     .path = EventPath::synchronous,
                                                     .edge = EventEdge::rising}) &&
                      !Adc0::start_on(ev_start_channel,
                                      EventChannelConfig{
                                          .generator = 1,
                                          .path = EventPath::resynchronized,
                                          .edge = EventEdge::rising}));
    bench.verdict("inverting an event input nobody listens to is refused",
                  !Adc0::event_config(AdcEventControl{.invert_flush = true}));
    bench.verdict("stop_events() clears both users and both enables",
                  Adc0::stop_events() && !Adc0::event_config().start_in);

    Adc0::release();
    Adc1::release();
}

// =============================================================================
// b - the rails, and the internal supply channels against them
// =============================================================================
void tb_rails() {
    if (!need_vdd()) {
        return;
    }
    print(serial, "  VDDANA located at ", vdd_mv, " mV", crlf);
    bench.verdict("PA08 reaches both rails under PORT - the precondition every\n"
                  "                analog measurement in this suite rests on",
                  pad_follows_port<PadShared>());
    bench.verdict("so do PA09, PA04 and PA05",
                  pad_follows_port<PadShared2>() && pad_follows_port<PadA4>() &&
                      pad_follows_port<PadA5>());

    constexpr AdcConfig cfg{
        .reference = Ref::vddana,
        .prescaler = AdcPresc::div32,
        .sample_length = 5,
    };
    bench.verdict("ADC0 comes up on VDDANA at 1.5 MHz", adc_up<Adc0>(cfg));
    print(serial, "  CLK_ADC = ", adc_clock_hz(adc_gen_hz, cfg.prescaler),
          " Hz nominal, one result every ", adc_conversion_cycles(cfg),
          " CLK_ADC cycles, full scale ", Adc0::result_steps(), crlf);

    Adc0::select(AnalogIn<PadShared>{});
    drive<PadShared>(true);
    settle();
    const uint32_t high = mean_of<Adc0>(32);
    drive<PadShared>(false);
    settle();
    const uint32_t low = mean_of<Adc0>(32);
    print(serial, "  PA08 driven: high ", high, " counts (", counts_mv<Adc0>(high, vdd_mv),
          " mV), low ", low, " counts (", counts_mv<Adc0>(low, vdd_mv), " mV)", crlf);
    // The rails within ADC0's tabled errors (table 45-24, VDDANA reference,
    // the larger of the 3.0 V and 5.0 V rows): offset 80 mV and gain
    // 42 mV at full scale, 4 counts of INL and one of quantization.
    const uint32_t full_err = located_counts(122u) + 5u;
    const uint32_t zero_err = located_counts(80u) + 5u;
    bench.verdict("a pad driven HIGH reads full scale (within the tabled offset and gain)",
                  high + full_err >= 4096u);
    bench.verdict("and driven LOW reads zero (within the tabled offset)",
                  low <= zero_err);

    // THE CHEAPEST SELF-CHECK THE CONVERTER HAS: the scaled analog
    // supply against the analog supply itself is a quarter, by
    // construction, with no external voltage involved at all.
    Adc0::select(AdcInput::scaled_supply);
    settle();
    const uint32_t quarter = mean_of<Adc0>(64);
    print(serial, "  SCALEDVDDANA against VDDANA: ", quarter,
          " counts of ", Adc0::result_steps(), " (a quarter would be 1024)", crlf);
    // ADC0's own error at a quarter of full scale, 80 + 10.5 mV (some 75
    // counts at 5 V), and the divider's, which no table gives: +-10 %,
    // where an INTREF taken for VDDANA would read 27 % high or saturate.
    bench.verdict("1/4 VDDANA against VDDANA is a quarter of full scale, "
                  "within 10 % - a ratio with no external voltage in it",
                  near(quarter, 1024u, 102u));

    Adc0::select(AdcInput::scaled_core);
    settle();
    const uint32_t core = mean_of<Adc0>(64);
    const uint16_t core_mv = static_cast<uint16_t>(4u * counts_mv<Adc0>(core, vdd_mv));
    print(serial, "  SCALEDVDDCORE: ", core, " counts -> VDDCORE about ", core_mv,
          " mV (at VDD ", vdd_mv, " mV)", crlf);
    // Printed above, not judged: table 45-20 gives VDDCORE a typical
    // 1.23 V only.

    // The three reference divisions, seen from the other side: with the
    // input HELD AT THE RAIL, a smaller reference saturates.
    Adc0::select(AnalogIn<PadShared>{});
    drive<PadShared>(true);
    bench.verdict("re-initialized on 1/2 VDDANA",
                  Adc0::enable(false) &&
                      adc_up<Adc0>(AdcConfig{.reference = Ref::vddana_div2,
                                             .prescaler = AdcPresc::div32,
                                             .sample_length = 5}));
    Adc0::select(AnalogIn<PadShared>{});
    settle();
    const uint32_t half_ref = mean_of<Adc0>(16);
    bench.verdict("re-initialized on 1/1.6 VDDANA",
                  Adc0::enable(false) &&
                      adc_up<Adc0>(AdcConfig{.reference = Ref::vddana_div1p6,
                                             .prescaler = AdcPresc::div32,
                                             .sample_length = 5}));
    Adc0::select(AnalogIn<PadShared>{});
    settle();
    const uint32_t small_ref = mean_of<Adc0>(16);
    print(serial, "  PA08 high against 1/2 VDDANA: ", half_ref,
          " counts; against 1/1.6 VDDANA: ", small_ref, crlf);
    // Twice and 1.6 times the reference sit far past the converter's
    // offset and gain errors: every conversion reads 4095, and the mean of
    // sixteen truncates to it (4090 leaves a few counts for a conversion
    // caught at the reference's edge on a supply transient).
    bench.verdict("a rail against a reference BELOW it saturates at full "
                  "scale, both divisions",
                  half_ref >= 4090u && small_ref >= 4090u);

    hand_back<PadShared>();
    hand_back<PadShared2>();
    hand_back<PadA4>();
    hand_back<PadA5>();
    Adc0::release();
}

// =============================================================================
// c - INTREF, VREFOE, and where VDD really is
// =============================================================================
//
// The bandgap read against the supply is a RATIO whose numerator is
// known: 1.024, 2.048 or 4.096 V. So VDD = level * full_scale / counts,
// and this is the same supply the COMPARATOR locates from its own side
// through its VDD scaler (docs/samc21/supc.md) with no mechanism in
// common - the AC compares, this one converts. A level is read only
// where the supply holds it (level_below_supply()): at 3.3 V the 4.096 V
// level would saturate the converter, and that leg is skipped.
void tc_bandgap() {
    constexpr AdcConfig cfg{
        .reference = Ref::vddana,
        .prescaler = AdcPresc::div32,
        // 38.8.9 asks for a "corresponding value" on the INTREF channel
        // and table 45-22 puts it at 10 us; at 1.5 MHz that is SAMPLEN 14.
        .sample_length = 14,
    };
    bench.verdict("SAMPLEN for 10 us at 1.5 MHz is 14 (38.8.12's own formula)",
                  adc_samplen_for_ns(1'500'000, adc_intref_sampling_ns) == 14u);
    bench.verdict("ADC0 comes up with the long sample", adc_up<Adc0>(cfg));

    // FIRST THE QUESTION supc.hpp's own comment raises: 22.8.7 words
    // VREFOE as routing the bandgap "to an ADC input channel", which
    // would make this channel a floating promise without it.
    bench.verdict("the bandgap is configured at 1.024 V with VREFOE OFF",
                  Vref::configure(VrefConfig{.level = VrefLevel::v1_024,
                                             .output_enable = false}));
    Adc0::select(AdcInput::intref);
    settle();
    const uint32_t without_oe = mean_of<Adc0>(32);
    bench.verdict("and then with VREFOE ON",
                  Vref::configure(VrefConfig{.level = VrefLevel::v1_024,
                                             .output_enable = true}));
    settle();
    const uint32_t with_oe = mean_of<Adc0>(32);
    print(serial, "  MUXPOS INTREF at 1.024 V: VREFOE off ", without_oe,
          " counts, on ", with_oe, " counts", crlf);
    // Printed, not judged: 22.8.7 words VREFOE as routing the reference
    // "to an ADC input channel" and chapter 38 never mentions it, so what
    // the channel reads without it is this die's; the driver sets the bit
    // whenever it reads the channel, right either way.
    print(serial, "  without VREFOE the bandgap channel ",
          without_oe == 0u ? "reads a flat zero" : "reads a voltage", crlf);
    // The level's 1.003..1.045 V (table 45-36) against any VDDANA in
    // 2.7..5.5 V (table 45-2), with ADC0's offset and gain (80 mV and 42
    // mV x the fraction, table 45-24), 4 counts of INL and one of
    // quantization, reads 676..1737 counts of 4096.
    bench.verdict("and a real voltage once it is",
                  with_oe >= 676u && with_oe <= 1737u);

    // Now the supply, from every bandgap level it holds. The 1.024 V
    // level comes first and is always read: it sits under every supply
    // the device runs on, so it locates the supply the higher levels are
    // weighed against.
    struct Level {
        VrefLevel level;
        uint16_t nominal;
        const char* name;
    };
    const Level levels[] = {
        {VrefLevel::v1_024, 1024, "1.024"},
        {VrefLevel::v2_048, 2048, "2.048"},
        {VrefLevel::v4_096, 4096, "4.096"},
    };
    uint32_t sum_mv = 0;
    uint32_t lo_mv = UINT32_MAX;
    uint32_t hi_mv = 0;
    uint32_t located = 0;
    uint32_t located_counts_1v = 0;   // the 1.024 V level's reading, for the last verdict
    uint16_t top_level = 0;           // the highest level counted
    uint8_t asked = 0;
    uint8_t counted = 0;
    for (const Level& l : levels) {
        if (located != 0u && !level_below_supply(l.nominal, located)) {
            print(serial, "  INTREF ", l.name, " V not read: the supply, at ",
                  located, " mV, does not hold it", crlf);
            bench.skip("a bandgap level the supply does not hold");
            continue;
        }
        ++asked;
        (void)Vref::configure(VrefConfig{.level = l.level, .output_enable = true});
        settle();
        Adc0::select(AdcInput::intref);
        const uint32_t counts = mean_of<Adc0>(64);
        const uint32_t supply =
            counts == 0u ? 0u
                         : (static_cast<uint32_t>(l.nominal) * Adc0::result_steps() +
                            counts / 2u) / counts;
        print(serial, "  INTREF ", l.name, " V reads ", counts,
              " counts -> VDDANA ", supply, " mV", crlf);
        if (located == 0u) {
            located = supply;
            located_counts_1v = counts;
        }
        // 2.7..5.5 V (table 45-2), widened by what a level's reading can
        // put the supply off by, worst at the 1.024 V level: a factor of
        // 1024/1152 .. 1024/894 (supply_lo_permille's arithmetic).
        if (supply >= 2700u * 1024u / 1152u && supply <= 5500u * 1024u / 894u) {
            sum_mv += supply;
            ++counted;
            lo_mv = supply < lo_mv ? supply : lo_mv;
            hi_mv = supply > hi_mv ? supply : hi_mv;
            top_level = l.nominal;
        }
    }
    bench.verdict("EVERY BANDGAP LEVEL THE SUPPLY HOLDS PUTS VDDANA INSIDE THE "
                  "DEVICE'S 2.7..5.5 V (table 45-2, widened by what a level's "
                  "reading can be off by)",
                  counted >= 2u && counted == asked);
    const uint32_t mean_vdd = counted == 0u ? 0u : (sum_mv + counted / 2u) / counted;
    print(serial, "  ADC-side mean VDDANA: ", mean_vdd, " mV over ", counted,
          " levels, ", lo_mv == UINT32_MAX ? 0u : lo_mv, "..", hi_mv, crlf);
    // Two levels put the supply apart by their own +-2.05 % each (table
    // 45-36) and their typical supply coefficient away from 5.0 V (0.69 %
    // each): 55 per mille; by ADC0's offset, which weighs 1/1024 of the
    // lowest level and 1/L of the highest (80 mV, table 45-24: 39 per
    // mille with 2.048 V on top, 59 with 4.096 V; the gain cancels, since
    // each level's reading carries it in proportion); and by 4 counts of
    // INL on each reading (676 counts at least: 9 per mille).
    const uint32_t spread_permille =
        top_level == 0u ? 0u
                        : 55u + 9u +
                              (80UL * 1000UL * (top_level - 1024u) +
                               1024UL * top_level - 1u) / (1024UL * top_level);
    print(serial, "  the levels' tables allow ", spread_permille,
          " per mille between them", crlf);
    bench.verdict("and they put it in the same place: within the levels' and "
                  "the converter's tabled errors of each other",
                  counted >= 2u && (hi_mv - lo_mv) * 1000u <= mean_vdd * spread_permille);
    if (mean_vdd != 0u) {
        vdd_mv = static_cast<uint16_t>(mean_vdd);
    }

    // THE SAMPLING RULE, measured rather than trusted: the same channel
    // with the sampling time the table forbids.
    (void)Vref::configure(VrefConfig{.level = VrefLevel::v1_024,
                                     .output_enable = true});
    settle();
    Adc0::select(AdcInput::intref);
    const uint32_t long_sample = mean_of<Adc0>(64);
    bench.verdict("re-initialized with SAMPLEN 0 - below the 10 us table 45-22 "
                  "demands for this channel",
                  Adc0::enable(false) &&
                      adc_up<Adc0>(AdcConfig{.reference = Ref::vddana,
                                             .prescaler = AdcPresc::div32,
                                             .sample_length = 0}));
    Adc0::select(AdcInput::intref);
    settle();
    const uint32_t short_sample = mean_of<Adc0>(64);
    const uint32_t err = long_sample > short_sample ? long_sample - short_sample
                                                    : short_sample - long_sample;
    print(serial, "  INTREF at SAMPLEN 14 (10.0 us): ", long_sample,
          " counts; at SAMPLEN 0 (0.67 us): ", short_sample, " counts, ",
          (err * 1000u) / (long_sample == 0u ? 1u : long_sample),
          " per mille apart", crlf);
    // NO VERDICT ON THE SIGN OR THE SIZE of that difference: the rule is
    // the datasheet's and what a too-short sample costs is a silicon
    // measurement, printed and carried into docs/samc21/adc.md. What IS
    // asserted is that the long sample is the one that lands where the
    // other two mechanisms say the bandgap is.
    // The 1.024 V level was read above through this same channel, level
    // and sample length, and every level was weighed with that reading:
    // the two 64-reading means differ by their noise (table 45-24's 2 mV
    // rms, 0.35 mV rms on the difference, 1.4 mV at four sigma) and a
    // count of rounding each. (The levels agreeing with each other is
    // the verdict above; the short sample's departure is printed.)
    bench.verdict("the 10 us sample reproduces the 1.024 V reading every level "
                  "was weighed with",
                  located_counts_1v != 0u &&
                      near(long_sample, located_counts_1v, located_counts(2u) + 2u));

    (void)Vref::configure(VrefConfig{});
    Adc0::release();
}

// =============================================================================
// d - one pad, two converters
// =============================================================================
void td_two_converters() {
    constexpr AdcConfig cfg{
        .reference = Ref::vddana,
        .prescaler = AdcPresc::div32,
        .sample_length = 5,
    };
    (void)locate_vdd();   // the millivolts below are printed, never judged
    bench.verdict("both converters come up on the same configuration",
                  adc_up<Adc0>(cfg) && adc_up<Adc1>(cfg));
    bench.verdict("and both report the same full scale",
                  Adc0::result_steps() == Adc1::result_steps());

    struct Pair {
        const char* name;
        uint32_t a0;
        uint32_t a1;
    };
    Pair pairs[3]{};
    uint8_t np = 0;
    uint32_t worst = 0;

    drive<PadShared>(true);
    settle();
    Adc0::select(AnalogIn<PadShared>{});
    Adc1::select(AnalogIn<PadShared>{});
    pairs[np++] = Pair{"PA08 high", mean_of<Adc0>(64), mean_of<Adc1>(64)};

    drive<PadShared>(false);
    settle();
    pairs[np++] = Pair{"PA08 low ", mean_of<Adc0>(64), mean_of<Adc1>(64)};

    Adc0::select(AdcInput::scaled_supply);
    Adc1::select(AdcInput::scaled_supply);
    settle();
    pairs[np++] = Pair{"1/4 VDDANA", mean_of<Adc0>(64), mean_of<Adc1>(64)};

    for (uint8_t i = 0; i < np; ++i) {
        const uint32_t d =
            pairs[i].a0 > pairs[i].a1 ? pairs[i].a0 - pairs[i].a1 : pairs[i].a1 - pairs[i].a0;
        if (d > worst) {
            worst = d;
        }
        print(serial, "  ", pairs[i].name, ": ADC0 ", pairs[i].a0, ", ADC1 ",
              pairs[i].a1, ", apart ", d, " counts (",
              counts_mv<Adc0>(d, vdd_mv), " mV)", crlf);
    }
    // Each converter within its own tabled offset and gain (table 45-24:
    // 80 + 42 mV at full scale), so the two within twice that, and their
    // INLs and quantization (10 counts).
    const uint32_t pair_band = located_counts(244u) + 10u;
    bench.verdict("TWO CONVERTERS, ONE TRUTH: the worst disagreement over a\n"
                  "                rail, a ground and an internal divider is "
                  "inside the two converters' tabled errors",
                  worst <= pair_band);
    print(serial, "  worst disagreement ", worst, " counts of 4096 = ",
          (worst * 1000u) / 4096u, " per mille of full scale", crlf);

    // ERRATUM 1.4.10, measured and printed: enabling ADC1 while ADC0 is
    // disabled may leave ADC0.SYNCBUSY.ENABLE stuck at one. Whether it
    // does on a die is a fact about that die (the errata's matrix says
    // "may"), so nothing here is a verdict on it. ADC0's release() turned
    // its bus clock off, and a register behind a stopped bus clock reads
    // zero, so the probe turns the clock on for the read alone. Then
    // Adc<0>::init() is asked straight, with no recovery - what
    // samc21/adc.hpp says it answers once the bit stands.
    Adc0::release();
    Adc1::release();
    bench.verdict("ADC1 alone comes up with ADC0 down", adc_up<Adc1>(cfg));
    Adc0::bus_clock(true);
    const uint16_t adc0_sync = Adc0::sync_busy();
    Adc0::bus_clock(false);
    const bool direct = Adc0::init(adc_gen, cfg, adc_gen_hz);
    const uint16_t after_init = Adc0::sync_busy();
    print(serial, "  erratum 1.4.10: with ADC1 enabled and ADC0 not, "
          "ADC0.SYNCBUSY reads ", Hex{adc0_sync}, " (the item's ENABLE bit ",
          yes_no((adc0_sync & ADC_SYNCBUSY_ENABLE_Msk) != 0u),
          "); Adc<0>::init() then answers ", yes_no(direct),
          ", SYNCBUSY ", Hex{after_init}, crlf);

    Adc0::release();
    Adc1::release();
    hand_back<PadShared>();
}

// =============================================================================
// e - averaging and oversampling, and what they buy
// =============================================================================
//
// THE NOISE IS MEASURED BEFORE ANY CLAIM ABOUT IT IS MADE. Averaging can
// only be shown to reduce a spread that exists, so this letter first
// surveys what the three sources it can reach actually wander by, picks
// the noisiest as its measurand, and DECLINES the reduction verdict in
// print if even that one is quieter than the resolution of the question.
void te_averaging() {
    constexpr AdcConfig single{
        .reference = Ref::vddana,
        .prescaler = AdcPresc::div32,
        .sample_length = 5,
    };
    if (!need_vdd()) {
        return;
    }
    bench.verdict("ADC0 up, single 12-bit samples", adc_up<Adc0>(single));
    (void)Vref::configure(VrefConfig{.level = VrefLevel::v1_024,
                                     .output_enable = true});
    settle();

    struct Source {
        const char* name;
        AdcInput input;
    };
    const Source sources[] = {
        {"1/4 VDDANA ", AdcInput::scaled_supply},
        {"1/4 VDDCORE", AdcInput::scaled_core},
        {"INTREF     ", AdcInput::intref},
    };
    Spread survey[3]{};
    uint8_t noisiest = 0;
    for (uint8_t i = 0; i < 3u; ++i) {
        Adc0::select(sources[i].input);
        settle();
        survey[i] = spread_of<Adc0>(64);
        print(serial, "  ", sources[i].name, ": 64 single readings, mean ",
              survey[i].mean, ", ", survey[i].low, "..", survey[i].high,
              ", span ", survey[i].span(), " counts", crlf);
        if (survey[i].span() > survey[noisiest].span()) {
            noisiest = i;
        }
    }
    const Spread raw = survey[noisiest];
    print(serial, "  the noisiest of the three is ", sources[noisiest].name,
          " at ", raw.span(), " counts of 4096 - that is the measurand", crlf);
    // Against VDDANA anywhere in 2.7..5.5 V (table 45-2): a quarter of
    // the supply is a quarter of full scale wherever it sits, within the
    // +-10 % of letter b; the core has a typical figure only (table 45-20),
    // so it is held to "not stuck" - off both rails; the 1.024 V level's
    // 1.003..1.045 V (table 45-36) reads 747..1585.
    bench.verdict("every internal source reads somewhere sane and none of them "
                  "is stuck",
                  near(survey[0].mean, 1024u, 102u) &&
                      survey[1].mean > 0u && survey[1].mean < 4095u &&
                      survey[2].mean >= 747u && survey[2].mean <= 1585u);

    // A TRUE AVERAGE: 64 samples, ADJRES from table 38-2, and the result
    // comes back at 12-bit precision so the two numbers are comparable
    // without any scaling at all.
    constexpr AdcAverage n = AdcAverage::samples64;
    constexpr AdcConfig averaged{
        .reference = Ref::vddana,
        .prescaler = AdcPresc::div32,
        .resolution = AdcRes::bits16,
        .average = n,
        .adjust = adc_adjres_for_average(n),
        .sample_length = 5,
    };
    static_assert(adc_result_steps(averaged) == 4096,
                  "table 38-2: a true average comes back at 12 bits");
    bench.verdict("re-initialized to average 64 samples per result",
                  Adc0::enable(false) && adc_up<Adc0>(averaged));
    bench.verdict("and the driver's own arithmetic says the full scale is "
                  "unchanged at 4096 - which is what makes the two spreads "
                  "comparable",
                  Adc0::result_steps() == 4096u);
    Adc0::select(sources[noisiest].input);
    settle();
    const Spread avg = spread_of<Adc0>(16);
    print(serial, "  the same source, 16 averaged (64x) readings: mean ",
          avg.mean, ", ", avg.low, "..", avg.high, ", span ", avg.span(),
          " counts", crlf);
    // The same source, converter and reference: the means differ by the
    // single readings' own scatter at most (their span) and a count.
    bench.verdict("the averaged readings sit on the SAME value as the single "
                  "ones (within the singles' spread)",
                  near(avg.mean, raw.mean, raw.span() + 1u));
    if (raw.span() >= 4u) {
        bench.verdict("AVERAGING BOUGHT WHAT IT PROMISES: the spread of 64x "
                      "averaged readings is smaller than that of single ones",
                      avg.span() < raw.span());
        print(serial, "  spread ", raw.span(), " -> ", avg.span(), " counts",
              crlf);
    } else {
        // THE HONEST OUTCOME on a board this quiet, and a verdict is
        // deliberately NOT taken: with a single-sample spread of one or
        // two counts, "the average is tighter" is a coin toss dressed as
        // a measurement. What CAN be asserted is that averaging did not
        // move the value, which the verdict above already says. A source
        // that actually wanders needs a DAC or a wire, and this suite uses
        // neither.
        print(serial, "  the noisiest source spans only ", raw.span(),
              " counts of 4096 unaveraged (the averaged run spans ",
              avg.span(), ")", crlf);
        bench.skip("the noise reduction: the spread is at the quantization");
    }

    // OVERSAMPLING AND DECIMATION is the OTHER column of the chapter: the
    // same 256 samples, but ADJRES chosen so the result KEEPS the extra
    // bits instead of dividing them away.
    constexpr AdcConfig oversampled{
        .reference = Ref::vddana,
        .prescaler = AdcPresc::div32,
        .resolution = AdcRes::bits16,
        .average = adc_oversampling_average(4),
        .adjust = adc_adjres_for_oversampling(4),
        .sample_length = 5,
    };
    static_assert(adc_result_steps(oversampled) == 65536,
                  "table 38-3: 256 samples with ADJRES 0 is a 16-bit result");
    bench.verdict("re-initialized to oversample to 16 bits (256 samples, "
                  "ADJRES 0 - table 38-3's own row)",
                  Adc0::enable(false) && adc_up<Adc0>(oversampled));
    bench.verdict("the full scale is now 65536, and the driver says so before "
                  "any reading is taken",
                  Adc0::result_steps() == 65536u);
    Adc0::select(sources[noisiest].input);
    settle();
    const Spread over = spread_of<Adc0>(8);
    print(serial, "  8 oversampled (16-bit) readings: mean ", over.mean, ", ",
          over.low, "..", over.high, "; /16 = ", over.mean / 16u, crlf);
    // The same bound as the average's: the singles' spread and a count.
    bench.verdict("THE TWO SCALES AGREE: a 16-bit oversampled reading divided "
                  "by 16 lands on the 12-bit one (within the singles' spread)",
                  near(over.mean / 16u, raw.mean, raw.span() + 1u));
    bench.verdict("and both come out as the same VOLTAGE through "
                  "util/analog.hpp, which is the whole point of result_steps()",
                  near(adc_mv(over.mean, 65536u, vdd_mv),
                       adc_mv(raw.mean, 4096u, vdd_mv),
                       ((raw.span() + 2u) * vdd_mv + 4095u) / 4096u));

    Adc0::release();
}

// =============================================================================
// f - conversion time against the formula, on the crystal
// =============================================================================

/// Letter f's bound on one conversion: 10 ms, over ten times its slowest
/// case (sixteen accumulated at 375 kHz, about 0.6 ms).
constexpr uint32_t f_conversion_budget_us = 10'000;

/// RESRDY within letter f's bound.
bool conversion_landed() {
    return brio::wait_until<Ruler>([] { return Adc0::ready(); }, f_conversion_budget_us);
}

/// Before a timed window: the console drained, or a failed verdict and
/// false - a line still going out puts its interrupt inside the window.
bool window_ready() {
    const bool drained = console_drain();
    if (!drained) {
        bench.verdict("the console drained before the timed window", false);
    }
    return drained;
}

void tf_timing() {
    bench.verdict("the 24 MHz crystal starts and generator 2 carries it",
                  stopwatch_start());
    if (!on_crystal) {
        print(serial, "  no crystal: the rest of this letter would report OSC48M's "
              "own 5100 ppm error as the ADC's", crlf);
        Stopwatch::release();
        return;
    }
    print(serial, "  ruler: TC0+TC1 at ", stopwatch_hz,
          " Hz off the crystal; GCLK_ADC0 from the same crystal at ", crystal_hz,
          " Hz", crlf);

    // DIV64 puts CLK_ADC at 375 kHz, so one conversion is tens of
    // microseconds and the polling loop's own cost is under a per cent
    // of it. One CLK_ADC cycle is exactly eight stopwatch ticks.
    constexpr AdcPresc presc = AdcPresc::div64;
    constexpr uint32_t clk_adc = crystal_hz / 64u;               // 375 kHz
    constexpr uint32_t ticks_per_adc_cycle = stopwatch_hz / clk_adc;   // 8
    static_assert(ticks_per_adc_cycle * clk_adc == stopwatch_hz,
                  "the two rulers must divide exactly or the prediction is not "
                  "a prediction");

    struct Case {
        const char* name;
        AdcConfig cfg;
        uint16_t rounds;
    };
    // EVERY CASE IS FREE-RUNNING, which is what makes the window measure
    // the CONVERSION and not the software that asks for one - and it is
    // also the mode in which 38.6.2.14 charges the digital correction
    // only ONCE, so the config carries the flag and the prediction knows.
    const Case cases[] = {
        {"12-bit, SAMPLEN 0 ",
         AdcConfig{.reference = Ref::vddana, .prescaler = presc,
                   .free_running = true}, 200},
        {"12-bit, SAMPLEN 20",
         AdcConfig{.reference = Ref::vddana, .prescaler = presc,
                   .free_running = true, .sample_length = 20}, 200},
        {"8-bit,  SAMPLEN 0 ",
         AdcConfig{.reference = Ref::vddana, .prescaler = presc,
                   .resolution = AdcRes::bits8, .free_running = true}, 200},
        {"12-bit, OFFCOMP   ",
         AdcConfig{.reference = Ref::vddana, .prescaler = presc,
                   .free_running = true, .offset_compensation = true}, 200},
        {"12-bit, CORREN    ",
         AdcConfig{.reference = Ref::vddana, .prescaler = presc,
                   .free_running = true, .correction = true}, 200},
        {"16x average       ",
         AdcConfig{.reference = Ref::vddana, .prescaler = presc,
                   .resolution = AdcRes::bits16, .free_running = true,
                   .average = AdcAverage::samples16,
                   .adjust = adc_adjres_for_average(AdcAverage::samples16)}, 32},
    };

    bool all_ok = true;
    uint32_t worst_ppm = 0;
    for (const Case& c : cases) {
        if (!adc_up<Adc0>(c.cfg, gen_crystal)) {
            bench.verdict("a timing configuration failed to come up", false);
            all_ok = false;
            continue;
        }
        Adc0::select(AdcInput::scaled_supply);
        Adc0::start();
        Adc0::discard(4);
        Adc0::clear_flags(Adc0::flag_resrdy | Adc0::flag_overrun);
        // Each wait opens with one ruler read, a microsecond and a half, in
        // a free-running stream whose results are 27 us and more apart:
        // the stream does not wait for the poll, so the per-result figure
        // is the converter's.
        bool landed = conversion_landed();
        (void)Adc0::result();
        const uint32_t t0 = ticks_now();
        for (uint16_t i = 0; landed && i < c.rounds; ++i) {
            landed = conversion_landed();
            (void)Adc0::result();
        }
        const uint32_t elapsed = ticks_now() - t0;
        if (!landed) {
            print(serial, "  ", c.name, ": a conversion did not land within ",
                  f_conversion_budget_us, " us", crlf);
            all_ok = false;
            Adc0::release();
            continue;
        }
        const uint32_t measured = (elapsed + c.rounds / 2u) / c.rounds;
        const uint32_t predicted = adc_conversion_cycles(c.cfg) * ticks_per_adc_cycle;
        const uint32_t err = measured > predicted ? measured - predicted
                                                  : predicted - measured;
        const uint32_t ppm_off = predicted == 0u ? 0u : (err * 1000u) / predicted;
        if (ppm_off > worst_ppm) {
            worst_ppm = ppm_off;
        }
        print(serial, "  ", c.name, ": ", adc_conversion_cycles(c.cfg),
              " CLK_ADC cycles predicted -> ", predicted, " ticks, measured ",
              measured, " (", ppm_off, " per mille off, ",
              (measured * 1000u) / (stopwatch_hz / 1'000'000u), " ns)", crlf);
        if (err > predicted / 20u + 2u) {
            all_ok = false;
        }
        Adc0::release();
    }
    bench.verdict("EVERY FREE-RUNNING CONFIGURATION LANDS WITHIN 5 % OF TABLE "
                  "45-22'S OWN CYCLE COUNTS - the sampling length, the "
                  "resolution, the offset compensation's fixed four cycles and "
                  "the accumulation's multiplication, all of them",
                  all_ok);
    print(serial, "  worst departure ", worst_ppm, " per mille", crlf);

    // THE DIGITAL CORRECTION, both what it DOES and what it COSTS.
    //
    // 38.6.2.14 charges its 13 cycles ONCE in free-running mode - which
    // the table above has just confirmed, a corrected stream running at
    // the uncorrected 13 cycles - and PER CONVERSION in single mode. The
    // same sentence then qualifies that in a way nothing else in the
    // chapter explains: "Conversion time will be increased by 13 cycles
    // ACCORDING TO THE VALUE in the Offset Correction Value bit group",
    // which reads as if a zero offset might cost nothing. So the
    // measurement is made three ways, and the correction is first proved
    // to be DOING something before its cost is discussed at all.
    struct Corrected {
        uint32_t ticks;
        uint32_t counts;
    };
    auto single_shot = [](bool corrected, int16_t offset) -> Corrected {
        const AdcConfig cfg{.reference = Ref::vddana, .prescaler = presc,
                            .correction = corrected,
                            .offset_correction = offset};
        if (!adc_up<Adc0>(cfg, gen_crystal)) {
            return Corrected{0, 0};
        }
        Adc0::select(AdcInput::scaled_supply);
        Adc0::discard(4);
        const uint16_t rounds = 200;
        uint32_t sum = 0;
        // The same poll in every run, so its cost cancels in the
        // differences below, which are all this letter reads.
        const uint32_t t0 = ticks_now();
        for (uint16_t i = 0; i < rounds; ++i) {
            Adc0::clear_flags(Adc0::flag_resrdy);
            Adc0::start();
            if (!conversion_landed()) {
                Adc0::release();
                return Corrected{0, 0};
            }
            sum += Adc0::result();
        }
        const uint32_t elapsed = ticks_now() - t0;
        Adc0::release();
        return Corrected{(elapsed + rounds / 2u) / rounds,
                         (sum + rounds / 2u) / rounds};
    };
    // The three runs are compared by their differences, so they run
    // back to back on a quiet console, and print after.
    if (!window_ready()) {
        Stopwatch::release();
        return;
    }
    const Corrected plain = single_shot(false, 0);
    const Corrected zero_offset = single_shot(true, 0);
    const Corrected with_offset = single_shot(true, 100);
    print(serial, "  single conversions, CORREN off:            ", plain.ticks,
          " ticks, ", plain.counts, " counts", crlf);
    print(serial, "  single conversions, CORREN + OFFSETCORR 0: ",
          zero_offset.ticks, " ticks, ", zero_offset.counts, " counts", crlf);
    print(serial, "  single conversions, CORREN + OFFSETCORR 100: ",
          with_offset.ticks, " ticks, ", with_offset.counts, " counts", crlf);

    // First: is the correction actually in the path? OFFSETCORR is
    // SUBTRACTED from the conversion before RESULT (38.6.2.14's own
    // formula), so a hundred counts of offset must cost a hundred counts
    // of reading. That verdict is what makes the timing one meaningful.
    const uint32_t dropped = zero_offset.counts > with_offset.counts
                                 ? zero_offset.counts - with_offset.counts
                                 : 0u;
    // The subtraction is exact; each figure is a mean of the same input's
    // conversions, a fraction of a count of noise apart (table 45-24's
    // 2 mV rms): +-4 counts covers both means and their truncation.
    bench.verdict("THE CORRECTION IS REALLY IN THE PATH: OFFSETCORR 100 takes "
                  "a hundred counts off the reading, which is 38.6.2.14's own "
                  "subtraction",
                  near(dropped, 100u, 4u));
    bench.verdict("and a zero offset with CORREN on changes nothing",
                  near(zero_offset.counts, plain.counts, 4u));

    // Now the cost. The single-shot numbers carry the polling loop's own
    // overhead, so only the DIFFERENCES between them mean anything.
    const uint32_t cost_zero = zero_offset.ticks > plain.ticks
                                   ? zero_offset.ticks - plain.ticks : 0u;
    const uint32_t cost_offset = with_offset.ticks > plain.ticks
                                     ? with_offset.ticks - plain.ticks : 0u;
    print(serial, "  the correction's cost in single mode: ", cost_zero,
          " ticks at OFFSETCORR 0 and ", cost_offset,
          " at OFFSETCORR 100, where 38.6.2.14's 13 CLK_ADC cycles would be ",
          13u * ticks_per_adc_cycle, " ticks", crlf);
    // Printed above, not judged: what the correction costs a single
    // conversion here contradicts 38.6.2.14's thirteen cycles on one die,
    // which is no contract either way.
    // NO VERDICT on which reading of that sentence is right: the chapter
    // says free-running pays once (confirmed) and single mode pays every
    // time (not seen at either offset), and there is nothing further this
    // board can ask. adc_conversion_cycles() keeps charging the 13 in
    // single mode, because a pacing prediction that is too GENEROUS is
    // safe and one that is too tight is not - docs/samc21/adc.md says so.

    Stopwatch::release();
    GclkChannel::disconnect(Evsys::gclk_id(0));
}

// =============================================================================
// g - the window monitor, and MODE4's documented ambiguity
// =============================================================================
void tg_window() {
    constexpr AdcConfig cfg{
        .reference = Ref::vddana,
        .prescaler = AdcPresc::div32,
        .sample_length = 5,
    };
    bench.verdict("ADC0 up with the window disabled", adc_up<Adc0>(cfg));
    Adc0::select(AnalogIn<PadShared>{});

    // Reading RESULT clears WINMON as well as RESRDY (38.8.7), so
    // window_hit() reports the verdict for the value just read.
    auto hit_at = [](bool high) {
        drive<PadShared>(high);
        settle();
        Adc0::discard(2);
        (void)Adc0::read();
        return Adc0::window_hit();
    };

    bench.verdict("MODE1 (RESULT > WINLT) with the threshold at mid-scale",
                  Adc0::window(AdcWindow::above_lower, 2048, 4095));
    const bool m1_high = hit_at(true);
    const bool m1_low = hit_at(false);
    bench.verdict("fires on the high rail and stays silent on the low one",
                  m1_high && !m1_low);

    bench.verdict("MODE2 (RESULT < WINUT), same threshold",
                  Adc0::window(AdcWindow::below_upper, 0, 2048));
    const bool m2_high = hit_at(true);
    const bool m2_low = hit_at(false);
    bench.verdict("fires on the low rail and stays silent on the high one",
                  !m2_high && m2_low);

    bench.verdict("MODE3 (WINLT < RESULT < WINUT), a band this board cannot "
                  "reach with a pad",
                  Adc0::window(AdcWindow::inside, 1000, 3000));
    const bool m3_high = hit_at(true);
    const bool m3_low = hit_at(false);
    bench.verdict("stays silent at BOTH rails - the band is empty of them",
                  !m3_high && !m3_low);

    // THE DISAGREEMENT. 38.8.10 prints MODE4 as "WINUT < RESULT < WINLT",
    // which with WINLT = 1000 < WINUT = 3000 is an EMPTY band and can
    // never fire. The device header's own comment on the same value
    // reads "!(WINLT < RESULT < WINUT)", which is the complement of
    // MODE3 and must fire at BOTH rails. One reading, one experiment.
    bench.verdict("MODE4 with the SAME thresholds MODE3 just used",
                  Adc0::window(AdcWindow::outside, 1000, 3000));
    const bool m4_high = hit_at(true);
    const bool m4_low = hit_at(false);
    print(serial, "  MODE4 with WINLT 1000 < WINUT 3000: high rail ",
          yes_no(m4_high), ", low rail ", yes_no(m4_low),
          " -- the datasheet's 'WINUT < RESULT < WINLT' predicts no/no, the "
          "device header's '!(WINLT < RESULT < WINUT)' predicts yes/yes", crlf);
    bench.verdict("and the silicon answers unambiguously (both rails alike, "
                  "which is what makes this a decidable question)",
                  m4_high == m4_low);
    bench.verdict("MODE4 IS THE COMPLEMENT OF MODE3, as the device header says "
                  "and 38.8.10's table does not",
                  m4_high && m4_low);

    bench.verdict("the window turns off and the flag stops following",
                  Adc0::window_off() && Adc0::window_mode() == AdcWindow::none);
    (void)hit_at(true);
    bench.verdict("no hit with the monitor disabled", !Adc0::window_hit());

    // 38.6.2.13's other clause: only the bits the resolution carries are
    // significant, so the same thresholds mean different things at 8 bits.
    bench.verdict("re-initialized at 8-bit resolution with MODE1 at 128",
                  Adc0::enable(false) &&
                      adc_up<Adc0>(AdcConfig{.reference = Ref::vddana,
                                             .prescaler = AdcPresc::div32,
                                             .resolution = AdcRes::bits8,
                                             .window = AdcWindow::above_lower,
                                             .sample_length = 5,
                                             .window_low = 128,
                                             .window_high = 255}));
    Adc0::select(AnalogIn<PadShared>{});
    const bool b8_high = hit_at(true);
    const bool b8_low = hit_at(false);
    bench.verdict("the thresholds follow the resolution: full scale is 256 "
                  "here and the mid-point is 128",
                  Adc0::result_steps() == 256u && b8_high && !b8_low);

    hand_back<PadShared>();
    Adc0::release();
}

// =============================================================================
// h - the event chain
// =============================================================================
//
// The event system in both directions at once: a TC overflow crosses an
// ASYNCHRONOUS event channel into the ADC's START user, the conversion's
// RESRDY raises the converter's own interrupt, whose handler reads
// RESULT into a buffer, and the SAME RESRDY crosses a second channel
// into a second timer that counts them. The START and the count are the
// event system's alone; THE CPU IS IN THE SAMPLE PATH, one handler entry
// a result, and the letter judges that it took every one.
void th_event_chain() {
    Evsys::bus_clock(true);
    Evsys::reset();
    bench.verdict("the event channels' clock is routed",
                  EvGen::configure(GclkConfig{.source = GclkSource::osculp32k}) &&
                      GclkChannel::connect(Evsys::gclk_id(ev_start_channel), ev_gen) &&
                      GclkChannel::connect(Evsys::gclk_id(ev_result_channel), ev_gen));

    // The pacer: TC2 overflowing at about 1 kHz, its overflow an event.
    // OSC48M / 1024 / 46 is close enough - the rate is not the measurand.
    bench.verdict("TC2 paces, and its overflow becomes an event",
                  Pacer::init(adc_gen) &&
                      Pacer::configure(TcConfig{.mode = TcMode::count8,
                                                .prescaler = TcPrescaler::div1024,
                                                .waveform = TcWaveform::normal_pwm}) &&
                      Pacer::set_period8(46) &&
                      Pacer::event_config(TcConfig{.mode = TcMode::count8,
                                                   .prescaler = TcPrescaler::div1024,
                                                   .waveform = TcWaveform::normal_pwm},
                                          TcEventConfig{.overflow_out = true}));

    // The counter: TC3 counting whatever arrives on its event input.
    bench.verdict("TC3 is set up to COUNT events rather than clock ticks",
                  Counter::init(adc_gen) &&
                      Counter::configure(TcConfig{.mode = TcMode::count16}) &&
                      Counter::event_config(TcConfig{.mode = TcMode::count16},
                                            TcEventConfig{
                                                .action = TcEventAction::count,
                                                .input_enable = true}));

    constexpr AdcConfig cfg{
        .reference = Ref::vddana,
        .prescaler = AdcPresc::div32,
        .sample_length = 5,
        .events = {.result_out = true},
    };
    bench.verdict("ADC0 comes up with its RESULT-READY event enabled",
                  adc_up<Adc0>(cfg));
    Adc0::select(AnalogIn<PadShared>{});

    // start_on() needs the converter disabled - EVCTRL is
    // enable-protected - and refuses anything but the asynchronous path.
    bench.verdict("the pacer's overflow reaches the ADC's START user, on the "
                  "ASYNCHRONOUS path erratum 1.4.4 and table 29-3 both demand",
                  Adc0::enable(false) &&
                      Adc0::start_on(ev_start_channel,
                                     EventChannelConfig{
                                         .generator = Pacer::overflow_generator,
                                         .path = EventPath::asynchronous}));
    bench.verdict("and the ADC's own RESRDY reaches TC3's event input",
                  Evsys::connect(Counter::event_user, ev_result_channel,
                                 EventChannelConfig{
                                     .generator = Adc0::resrdy_generator,
                                     .path = EventPath::asynchronous}));

    /// Arm the capture: the buffer marked unwritten, the counters at
    /// zero, RESRDY armed into the NVIC.
    auto capture_on = [] {
        for (uint16_t i = 0; i < chain_results; ++i) {
            results[i] = 0xFFFFu;
        }
        // RESRDY is "cleared when the RESULT register is read" (38.8.7),
        // so a result left standing from the previous run would enter
        // the handler the moment the flag is armed, carrying the old
        // pad. Read it away first; clearing the flag alone is not the
        // same thing.
        (void)Adc0::result();
        Adc0::clear_flags(Adc0::flag_resrdy | Adc0::flag_overrun);
        chain_taken = 0;
        chain_seen = 0;
        chain_capture = true;
        Adc0::arm(Adc0::flag_resrdy);
        Nvic::enable(Adc0::irq());
    };
    auto capture_off = [] {
        Nvic::disable(Adc0::irq());
        Adc0::disarm(Adc0::flag_resrdy);
        chain_capture = false;
    };

    auto run = [&](bool high) -> uint32_t {
        drive<PadShared>(high);
        settle();
        capture_on();
        (void)Counter::enable(true);
        (void)Counter::set_count16(0);
        (void)Adc0::enable(true);
        (void)Pacer::enable(true);
        brio::spin_us<Ruler>(60'000);
        (void)Pacer::enable(false);
        (void)Adc0::enable(false);
        // COUNT IS READ WHILE THE TIMER STILL RUNS: the read needs a
        // READSYNC command, and a command written to a stopped counter
        // has no clock domain to cross into.
        const uint32_t counted = Counter::count16();
        (void)Counter::enable(false);
        capture_off();
        return counted;
    };

    const uint32_t counted_high = run(true);
    const uint16_t seen_high = chain_seen;
    uint16_t filled_high = 0;
    uint16_t high_ok = 0;
    for (uint16_t i = 0; i < chain_results; ++i) {
        const uint16_t v = results[i];
        if (v != 0xFFFFu) {
            ++filled_high;
            if (at_upper_rail(v)) {
                ++high_ok;
            }
        }
    }
    print(serial, "  pad high: ", filled_high, " of ", chain_results,
          " results taken by the RESRDY interrupt, ", high_ok,
          " of them at full scale; the handler ran ", seen_high,
          " times and TC3 counted ", counted_high, " result-ready events",
          crlf);
    bench.verdict("THE CONVERTER'S OWN INTERRUPT FILLED THE BUFFER FROM "
                  "RESULT, one entry per conversion the event started, with "
                  "the letter in a wait loop",
                  filled_high == chain_results);
    bench.verdict("and every one of them is the rail the pad was holding",
                  high_ok == chain_results);
    bench.verdict("THE ADC IS A GENERATOR TOO: TC3 counted at least the "
                  "conversions the handler took",
                  counted_high >= chain_results);
    bench.verdict("...and the handler kept up with the event: one RESRDY "
                  "interrupt for every result-ready event TC3 counted",
                  near(seen_high, counted_high, 1u));

    const uint32_t counted_low = run(false);
    uint16_t filled_low = 0;
    uint16_t low_ok = 0;
    for (uint16_t i = 0; i < chain_results; ++i) {
        const uint16_t v = results[i];
        if (v != 0xFFFFu) {
            ++filled_low;
            if (v <= 41u) {
                ++low_ok;
            }
        }
    }
    print(serial, "  pad low:  ", filled_low, " of ", chain_results,
          " taken, ", low_ok, " of them at zero; TC3 counted ", counted_low,
          crlf);
    bench.verdict("the same chain follows the pad to the other rail",
                  filled_low == chain_results && low_ok == chain_results);

    // A control: with the pacer stopped, nothing moves at all.
    capture_on();
    (void)Adc0::enable(true);
    brio::spin_us<Ruler>(30'000);
    (void)Adc0::enable(false);
    capture_off();
    bool untouched = chain_seen == 0u;
    for (uint16_t i = 0; i < chain_results; ++i) {
        if (results[i] != 0xFFFFu) {
            untouched = false;
        }
    }
    bench.verdict("with the pacer stopped NOTHING moves - the event really is "
                  "the only thing starting a conversion",
                  untouched);

    Evsys::disconnect(Counter::event_user);
    (void)Adc0::stop_events();
    Adc0::release();
    Pacer::release();
    Counter::release();
    GclkChannel::disconnect(Evsys::gclk_id(ev_start_channel));
    GclkChannel::disconnect(Evsys::gclk_id(ev_result_channel));
    hand_back<PadShared>();
}

// =============================================================================
// i - util/analog_sampler.hpp inside a real kernel
// =============================================================================
//
// THE POINT OF THE SUITE, not a bonus letter. util/analog_sampler.hpp
// asks a converter for ONE result per interrupt and reads back which
// input it was taken on - a shape that owes nothing to this chapter's
// hardware sequencer or its event system. Adc<0> satisfies the concept
// as written, and the walk works.

struct Collector;
using Subs = Subscribers<Collector>;
using Sampler = AnalogSampler<Adc0, SamPlatform, Subs, AdcInput::scaled_supply,
                              AnalogIn<PadShared>{}>;

struct Collector {
    using Event = std::variant<AnalogSample>;
    static inline EventQueue<Event, 8, SamPlatform> queue;

    static inline uint16_t samples = 0;
    static inline uint16_t per_index[2] = {0, 0};
    static inline uint16_t last[2] = {0, 0};

    static void init() {
        samples = 0;
        per_index[0] = 0;
        per_index[1] = 0;
        last[0] = 0;
        last[1] = 0;
    }
    static void dispatch(const Event& e) {
        match(e, [](AnalogSample s) {
            if (s.index < 2u) {
                ++per_index[s.index];
                last[s.index] = s.value;
            }
            if (samples != UINT16_MAX) {
                ++samples;
            }
        });
    }
};

using SamplerKernel = Tenuto<SamPlatform, Collector, Sampler>;

volatile uint16_t adc_interrupts = 0;

// Letter j: while `j_mode` is set the vector only counts what it was
// called for, reading RESULT (which clears RESRDY and WINMON) when either
// is pending.
volatile bool j_mode = false;
volatile uint16_t j_resrdy = 0;
volatile uint16_t j_winmon = 0;
volatile uint16_t j_overrun = 0;

void ti_sampler_ao() {
    constexpr AdcConfig cfg{
        .reference = Ref::vddana,
        .prescaler = AdcPresc::div32,
        .sample_length = 5,
    };
    (void)locate_vdd();   // the millivolts below are printed, never judged
    bench.verdict("the converter is configured by the OWNER, before the "
                  "sampler starts - the sampler never reconfigures",
                  adc_up<Adc0>(cfg));
    bench.verdict("Adc<0> satisfies util/analog_sampler.hpp's converter "
                  "concept as written, and both inputs satisfy the input one",
                  AnalogConverter<Adc0> && SamplerInput<Adc0, AdcInput::scaled_supply> &&
                      SamplerInput<Adc0, AnalogIn<PadShared>{}>);

    drive<PadShared>(true);
    settle();
    adc_interrupts = 0;
    Adc0::clear_flags(Adc0::flag_resrdy | Adc0::flag_overrun);
    Adc0::arm(Adc0::flag_resrdy);
    Nvic::enable(Adc0::irq());

    SamplerKernel::init_all();
    Sampler::start_every(Ticker::ticks_per_second / 50u);   // 20 ms

    const uint32_t started = Ticker::millis();
    while (Ticker::millis() - started < 1000UL) {
        TimeEvents<SamPlatform>::process();
        while (SamplerKernel::step()) {
        }
    }
    Sampler::stop();
    Nvic::disable(Adc0::irq());
    Adc0::disarm(Adc0::flag_resrdy);

    print(serial, "  one second at 50 Hz: ", adc_interrupts,
          " conversion interrupts, ", Collector::samples,
          " AnalogSample events received (", Collector::per_index[0],
          " on the scaled supply, ", Collector::per_index[1], " on PA08); "
          "unknown inputs ", Sampler::unknown_inputs(), crlf);
    print(serial, "  last values: scaled supply ", Collector::last[0],
          " counts (", counts_mv<Adc0>(Collector::last[0], vdd_mv),
          " mV), PA08 ", Collector::last[1], " counts (",
          counts_mv<Adc0>(Collector::last[1], vdd_mv), " mV)", crlf);

    // The pace and the second it is counted over are both SysTick's: 50
    // events, one more or less at the window's two ends.
    bench.verdict("the conversion interrupt ran at the sampler's pace",
                  adc_interrupts >= 49u && adc_interrupts <= 51u);
    bench.verdict("EVERY RESULT REACHED THE SUBSCRIBER THROUGH THE KERNEL",
                  Collector::samples == adc_interrupts);
    bench.verdict("the sampler WALKED its list - both inputs, alternating",
                  Collector::per_index[0] >= 24u && Collector::per_index[1] >= 24u &&
                      near(Collector::per_index[0], Collector::per_index[1], 1u));
    bench.verdict("and never mislabelled one: no result arrived with an input "
                  "code outside the list",
                  Sampler::unknown_inputs() == 0u);
    bench.verdict("the values are attributed to the right inputs - the pad at "
                  "its rail, the scaled supply at a quarter",
                  at_upper_rail(Collector::last[1]) && near(Collector::last[0], 1024u, 102u));

    hand_back<PadShared>();
    Adc0::release();
}

// =============================================================================
// j - LEFTADJ, GAINCORR, the WINMON and OVERRUN interrupts, and RESRDY as
//     a wake from STANDBY
// =============================================================================
//
// One input throughout: the quarter-scaled analog supply against VDDANA,
// about 1024 counts. LEFTADJ is judged reading by reading (the low
// nibble empty, the value the right-adjusted one shifted by four);
// GAINCORR against the uncorrected mean (0.5 and 1.5 within the
// converter's few counts of noise plus the multiply's rounding: 4); the
// two interrupts the suite never armed are each armed ALONE; and the
// RESRDY wake out of STANDBY uses the samc21 suites' backstop and sleep
// (bench_sleep.hpp), with RUNSTDBY clear as the control.
void tj_more() {
    constexpr AdcConfig base{.prescaler = AdcPresc::div32, .sample_length = 15};
    bench.verdict("ADC0 up on the main clock", adc_up<Adc0>(base));
    Adc0::select(AdcInput::scaled_supply);
    const uint32_t right = mean_of<Adc0>(16);

    // The verdicts below compare means of the same internal input through
    // the same converter: the shifts and the gain correction are exact
    // arithmetic, so the figures differ by the means' noise (a fraction of
    // a count, table 45-24's 2 mV rms over 8..16 conversions) and their
    // truncations: +-4 counts.
    // ---- LEFTADJ ----------------------------------------------------------
    AdcConfig left = base;
    left.left_adjust = true;
    bool nibbles_empty = true;
    uint32_t sum = 0;
    if (adc_up<Adc0>(left)) {
        Adc0::select(AdcInput::scaled_supply);
        Adc0::discard(2);
        for (uint8_t i = 0; i < 8u; ++i) {
            const uint16_t v = Adc0::read();
            nibbles_empty = nibbles_empty && (v & 0x000Fu) == 0u;
            sum += static_cast<uint32_t>(v >> 4);
        }
    }
    const uint32_t left_mean = (sum + 4u) / 8u;
    print(serial, "  VDDANA/4: right-adjusted mean ", right, ", left-adjusted >> 4 mean ",
          left_mean, crlf);
    bench.verdict("LEFTADJ: every reading's low four bits are empty",
                  nibbles_empty && sum != 0u);
    bench.verdict("and the reading is the right-adjusted one shifted up by four (within 4)",
                  near(left_mean, right, 4));

    // ---- GAINCORR ---------------------------------------------------------
    AdcConfig half = base;
    half.correction = true;
    half.gain_correction = 0x400;
    uint32_t g_half = 0, g_one_half = 0;
    if (adc_up<Adc0>(half)) {
        Adc0::select(AdcInput::scaled_supply);
        g_half = mean_of<Adc0>(16);
        if (Adc0::gain_correction(0xC00)) {
            g_one_half = mean_of<Adc0>(16);
        }
    }
    print(serial, "  GAINCORR 0.5: ", g_half, ", 1.5: ", g_one_half, " (uncorrected ", right,
          ")", crlf);
    bench.verdict("GAINCORR 0x400 halves the reading (within 4)", near(g_half, right / 2u, 4));
    bench.verdict("and 0xC00 multiplies it by 1.5 (within 4)",
                  near(g_one_half, (right * 3u) / 2u, 4));

    // ---- WINMON and OVERRUN, each armed alone -----------------------------
    bench.verdict("ADC0 back to the plain configuration", adc_up<Adc0>(base));
    Adc0::select(AdcInput::scaled_supply);
    Adc0::discard(2);
    j_resrdy = 0;
    j_winmon = 0;
    j_overrun = 0;
    j_mode = true;
    Nvic::enable(Adc0::irq());
    const bool win = Adc0::window(AdcWindow::above_lower, static_cast<uint16_t>(right / 2u),
                                  0);
    Adc0::clear_flags(Adc0::flag_resrdy | Adc0::flag_winmon | Adc0::flag_overrun);
    Adc0::arm(Adc0::flag_winmon);
    Adc0::start();
    brio::spin_us<Ruler>(5'000);
    Adc0::disarm(Adc0::flag_winmon);
    const uint16_t winmons = j_winmon;
    (void)Adc0::window_off();
    Adc0::clear_flags(Adc0::flag_resrdy | Adc0::flag_winmon | Adc0::flag_overrun);
    Adc0::arm(Adc0::flag_overrun);
    (void)Adc0::free_running(true);
    Adc0::start();
    brio::spin_us<Ruler>(5'000);
    (void)Adc0::free_running(false);
    Adc0::disarm(Adc0::flag_overrun);
    const uint16_t overruns = j_overrun;
    Nvic::disable(Adc0::irq());
    print(serial, "  WINMON armed alone: ", winmons, " interrupt(s) for one conversion above "
          "WINLT; OVERRUN armed alone: ", overruns, " in 5 ms of unread free-running", crlf);
    bench.verdict("the WINMON interrupt drives the NVIC: once for one conversion in the "
                  "window", win && winmons == 1u);
    bench.verdict("the OVERRUN interrupt drives it as results go unread", overruns >= 1u);

    // ---- RESRDY as a wake from STANDBY -------------------------------------
    //
    // ONE SLOW RESULT started just before the sleep: CLK_ADC 48 MHz / 256
    // (187.5 kHz), 64 sampling cycles, sixteen conversions averaged - about
    // 6.5 ms, so the core is in STANDBY long before it lands (the console
    // is drained first). With RUNSTDBY the result wakes the core - one WFI,
    // ADC0's line the pending one, the 300 ms backstop silent. RUNSTDBY
    // clear: the converter stops with the core and the backstop ends the
    // sleep.
    auto wake_leg = [](bool run_standby, uint8_t& wakes, uint32_t& pend, bool& backstop,
                       uint16_t& results_seen) {
        AdcConfig c{.prescaler = AdcPresc::div256, .resolution = AdcRes::bits16,
                    .average = AdcAverage::samples16,
                    .adjust = adc_adjres_for_average(AdcAverage::samples16),
                    .sample_length = 63, .run_standby = run_standby};
        wakes = 0;
        pend = 0;
        backstop = false;
        results_seen = 0;
        if (!adc_up<Adc0>(c)) {
            return;
        }
        Adc0::select(AdcInput::scaled_supply);
        Adc0::discard(2);
        j_resrdy = 0;
        Adc0::clear_flags(Adc0::flag_resrdy | Adc0::flag_winmon | Adc0::flag_overrun);
        if (!benchsleep::backstop_arm(9830)) {    // 300 ms of 32768 Hz
            return;
        }
        Nvic::enable(Adc0::irq());
        Adc0::arm(Adc0::flag_resrdy);
        if (!console_drain()) {   // the leg reports no WFI: its verdicts fail
            Adc0::disarm(Adc0::flag_resrdy);
            Nvic::disable(Adc0::irq());
            return;
        }
        const uint16_t r0 = j_resrdy;
        Adc0::start();
        wakes = benchsleep::sleep_until<Serial>(SleepMode::standby,
                                                [r0] { return j_resrdy != r0; });
        pend = benchsleep::first_pending;
        backstop = benchsleep::rtc_fired;
        brio::spin_us<Ruler>(20'000);              // the result, whichever ended it
        Adc0::disarm(Adc0::flag_resrdy);
        Nvic::disable(Adc0::irq());
        results_seen = static_cast<uint16_t>(j_resrdy - r0);
    };
    uint8_t w_on = 0, w_off = 0;
    uint32_t p_on = 0, p_off = 0;
    bool b_on = false, b_off = false;
    uint16_t r_on = 0, r_off = 0;
    const bool rtc = benchsleep::backstop_up();
    wake_leg(true, w_on, p_on, b_on, r_on);
    wake_leg(false, w_off, p_off, b_off, r_off);

    // ---- WINMON and OVERRUN as wakes from STANDBY ---------------------------
    //
    // The same slow result with RUNSTDBY set and one other interrupt armed
    // alone: WINMON, the window open above half the awake reading, so the
    // one result lands inside it; OVERRUN, the converter free-running with
    // nothing read, so the second result (some 13 ms in) overwrites the
    // first. Either one ending the sleep is one WFI, ADC0's line pending, the
    // 300 ms backstop silent, and the counter of that interrupt moved.
    auto wake_by = [right](bool overrun, uint8_t& wakes, uint32_t& pend, bool& backstop,
                           uint16_t& seen) {
        AdcConfig c{.prescaler = AdcPresc::div256, .resolution = AdcRes::bits16,
                    .average = AdcAverage::samples16,
                    .adjust = adc_adjres_for_average(AdcAverage::samples16),
                    .sample_length = 63, .run_standby = true};
        wakes = 0;
        pend = 0;
        backstop = false;
        seen = 0;
        if (!adc_up<Adc0>(c)) {
            return;
        }
        Adc0::select(AdcInput::scaled_supply);
        Adc0::discard(2);
        const uint8_t flag = overrun ? Adc0::flag_overrun : Adc0::flag_winmon;
        if (!overrun &&
            !Adc0::window(AdcWindow::above_lower, static_cast<uint16_t>(right / 2u), 0)) {
            return;
        }
        Adc0::clear_flags(Adc0::flag_resrdy | Adc0::flag_winmon | Adc0::flag_overrun);
        if (!benchsleep::backstop_arm(9830)) {    // 300 ms of 32768 Hz
            return;
        }
        Nvic::enable(Adc0::irq());
        Adc0::arm(flag);
        if (!console_drain()) {
            Adc0::disarm(flag);
            Nvic::disable(Adc0::irq());
            return;
        }
        const uint16_t c0 = overrun ? j_overrun : j_winmon;
        if (overrun) {
            (void)Adc0::free_running(true);
        }
        Adc0::start();
        wakes = benchsleep::sleep_until<Serial>(
            SleepMode::standby,
            [overrun, c0] { return (overrun ? j_overrun : j_winmon) != c0; });
        pend = benchsleep::first_pending;
        backstop = benchsleep::rtc_fired;
        if (overrun) {
            (void)Adc0::free_running(false);
        }
        Adc0::disarm(flag);
        Nvic::disable(Adc0::irq());
        (void)Adc0::window_off();
        seen = static_cast<uint16_t>((overrun ? j_overrun : j_winmon) - c0);
    };
    uint8_t w_win = 0, w_ovr = 0;
    uint32_t p_win = 0, p_ovr = 0;
    bool b_win = false, b_ovr = false;
    uint16_t s_win = 0, s_ovr = 0;
    wake_by(false, w_win, p_win, b_win, s_win);
    wake_by(true, w_ovr, p_ovr, b_ovr, s_ovr);
    benchsleep::backstop_down();
    j_mode = false;
    constexpr uint32_t adc_bit = 1u << static_cast<uint32_t>(ADC0_IRQn);
    print(serial, "  STANDBY, WINMON armed alone: ", w_win, " WFI, pending ", hex(p_win), ", backstop ",
          b_win ? "FIRED" : "silent", ", ", s_win, " WINMON; OVERRUN armed alone: ", w_ovr, " WFI, pending ",
          hex(p_ovr), ", backstop ", b_ovr ? "FIRED" : "silent", ", ", s_ovr, " OVERRUN", crlf);
    print(serial, "  STANDBY, RUNSTDBY set: ", w_on, " WFI, pending ", hex(p_on),
          ", backstop ", b_on ? "FIRED" : "silent", "; RUNSTDBY clear: ", w_off,
          " WFI, pending ", hex(p_off), ", backstop ", b_off ? "fired" : "SILENT", crlf);
    bench.verdict("the backstop comes up", rtc);
    bench.verdict("RESRDY WAKES THE CORE FROM STANDBY with RUNSTDBY: one WFI, ADC0's line, "
                  "the backstop silent",
                  w_on == 1u && (p_on & adc_bit) != 0u && !b_on && r_on >= 1u);
    bench.verdict("without RUNSTDBY the converter stops with the core: the backstop ends "
                  "the sleep",
                  b_off && (p_off & adc_bit) == 0u);
    bench.verdict("WINMON WAKES THE CORE FROM STANDBY: one WFI, ADC0's line, the backstop silent",
                  w_win == 1u && (p_win & adc_bit) != 0u && !b_win && s_win >= 1u);
    bench.verdict("OVERRUN WAKES IT TOO: one WFI, ADC0's line, the backstop silent",
                  w_ovr == 1u && (p_ovr & adc_bit) != 0u && !b_ovr && s_ovr >= 1u);
    Adc0::release();
}

// =============================================================================
// k - FLUSH: what it does to a conversion in flight, from software and
//     from an event
// =============================================================================
//
// 38.8.17 (SWTRIG.FLUSH): "all conversions in progress will be aborted
// and lost ... After the flush, the ADC will resume where it left off;
// i.e., if a conversion was pending, the ADC will start a new
// conversion". 38.8.4, EVCTRL.FLUSHEI: "a flush and new conversion will be
// triggered on any incoming event". Both are timed on letter j's slow
// result (187.5 kHz, 64 sampling cycles, sixteen averaged: T is about
// 6.5 ms) with TC3 as a 750 kHz stopwatch (48 MHz / 64, 1.33 us a tick,
// 87 ms before it wraps) and RESRDY polled - with FLUSHEI clear, then
// set, because the measurement says the software flush depends on it.
//
// THE BOUND on "a new conversion of the full length T": a conversion
// starts on a CLK_ADC edge, up to one period (256 CPU cycles, 5.3 us, 4
// ticks) after its start or flush; a flush is issued and a RESRDY seen at
// most one poll turn late, a turn being a stopwatch read (a double
// READSYNC, ~6 us) and a ruler read (util/test_wait.hpp, ~1.5 us), 6
// ticks; and each stopwatch reading carries its own tick of quantization.
// T itself is measured the same way (its start's edge and its RESRDY's
// turn), so against 2250 + T a flushed leg lands -(4 + 6) - 2 .. 4 + 6 +
// 6 + 3 = -12..19 ticks off, judged at 19; a plain start against T, -12..
// 12, judged at 12. Every poll is bounded on the ruler too, at twice its
// stopwatch limit, so a stopwatch that stops ends the leg instead of
// hanging it.
// An event flush adds the one-shot TC2's own start: enable() crosses
// into its clock and its first prescaled tick is up to one /1024 period
// late (21.3 us, 16 ticks), and the enable itself follows the stopwatch's
// zero by under a tick; no flush issue turn, and a reading fewer:
// -12..29, judged at 29.
using Stopwatch3 = Tc<3>;
constexpr uint16_t k_none = 0xFFFFu;

bool k_stopwatch_up() {
    return Stopwatch3::init(adc_gen) &&
           Stopwatch3::configure(TcConfig{.mode = TcMode::count16,
                                          .prescaler = TcPrescaler::div64}) &&
           Stopwatch3::enable(true);
}

/// The longest a leg polls: 30000 ticks (40 ms), inside the 16-bit
/// stopwatch's half wrap, and twice that on the ruler.
constexpr uint16_t k_limit = 30000;
static_assert(brio::span_fits<16>(k_limit), "the stopwatch times the leg under its wrap");
constexpr uint32_t k_ruler_budget_us = 80'000;

/// Stopwatch ticks until RESRDY, from a stopwatch zeroed by the caller;
/// k_none when it does not come within k_limit ticks.
uint16_t k_until_result() {
    uint16_t t = 0;
    bool got = false;
    (void)brio::wait_until<Ruler>(   // the answer is `got`, read below
        [&] {
            t = Stopwatch3::count16();
            got = (Adc0::flags() & Adc0::flag_resrdy) != 0u;
            return got || t > k_limit;
        },
        k_ruler_budget_us);
    return got ? t : k_none;
}

/// Spin until the stopwatch reaches `until`; false when it does not
/// within the ruler's bound.
bool k_wait_ticks(uint16_t until) {
    return brio::wait_until<Ruler>([until] { return Stopwatch3::count16() >= until; },
                                   k_ruler_budget_us);
}

/// One leg: a software START at stopwatch zero, then at `flush_at` a
/// software flush (when `flush_at` is not k_none), then the time of the
/// next RESRDY - and SWTRIG read right after the flush.
struct KLeg {
    uint16_t result_at;
    uint8_t swtrig;
};
KLeg k_leg(bool start, uint16_t flush_at) {
    (void)Adc0::result();
    Adc0::clear_flags(Adc0::flag_resrdy | Adc0::flag_overrun);
    (void)Stopwatch3::set_count16(0);
    if (start) {
        Adc0::start();
    }
    uint8_t sw = 0;
    if (flush_at != k_none) {
        if (!k_wait_ticks(flush_at)) {
            return KLeg{k_none, 0};   // a stopwatch that stopped: no result
        }
        Adc0::flush();
        sw = Adc0::regs().ADC_SWTRIG;
    }
    return KLeg{k_until_result(), sw};
}

void tk_flush() {
    constexpr AdcConfig slow{.prescaler = AdcPresc::div256, .resolution = AdcRes::bits16,
                             .average = AdcAverage::samples16,
                             .adjust = adc_adjres_for_average(AdcAverage::samples16),
                             .sample_length = 63};
    bench.verdict("the stopwatch runs at 750 kHz", k_stopwatch_up());
    bench.verdict("ADC0 up with the slow result", adc_up<Adc0>(slow));
    Adc0::select(AdcInput::scaled_supply);
    Adc0::discard(2);

    // EVCTRL.FLUSHEI clear: T, then a flush 3 ms into a conversion, then a
    // flush with nothing in flight. Every leg runs on a quiet console: a
    // line going out would put its interrupt inside the poll turns the
    // bound counts.
    auto k_down = [] {
        (void)Pacer::enable(false);
        (void)Adc0::enable(false);
        (void)Adc0::stop_events();
        Evsys::release_channel(ev_start_channel);
        Pacer::release();
        Stopwatch3::release();
        Adc0::release();
    };
    if (!window_ready()) {
        k_down();
        return;
    }
    const KLeg plain = k_leg(true, k_none);
    const KLeg sw_busy = k_leg(true, 2250);
    const KLeg sw_idle = k_leg(false, 0);

    // EVCTRL.FLUSHEI set, its user on TC2's one-shot overflow: 47
    // prescaled ticks at /1024 after the TC's enable, 752 stopwatch ticks.
    const TcConfig shot{.mode = TcMode::count8, .prescaler = TcPrescaler::div1024,
                        .one_shot = true};
    Evsys::bus_clock(true);
    const bool ev_up =
        Pacer::init(adc_gen) && Pacer::configure(shot) && Pacer::set_period8(46) &&
        Pacer::event_config(shot, TcEventConfig{.overflow_out = true}) &&
        Adc0::enable(false) &&
        Adc0::flush_on(ev_start_channel,
                       EventChannelConfig{.generator = Pacer::overflow_generator,
                                          .path = EventPath::asynchronous}) &&
        Adc0::enable(true);
    bench.verdict("TC2's one-shot overflow reaches ADC0's FLUSH user", ev_up);
    constexpr uint16_t shot_ticks = 752;
    auto fire = [](bool start) {
        (void)Pacer::enable(false);
        (void)Pacer::set_count8(0);
        (void)Adc0::result();
        Adc0::clear_flags(Adc0::flag_resrdy | Adc0::flag_overrun);
        (void)Stopwatch3::set_count16(0);
        if (start) {
            Adc0::start();
        }
        (void)Pacer::enable(true);
        return k_until_result();
    };
    if (!window_ready()) {   // the verdict above went out
        k_down();
        return;
    }
    const KLeg ei_sw_busy = k_leg(true, 2250);
    const KLeg ei_sw_idle = k_leg(false, 0);
    const uint16_t ev_idle = fire(false);
    const uint16_t ev_busy = fire(true);
    const uint16_t ev_idle_again = fire(false);
    const KLeg after = k_leg(true, k_none);
    k_down();

    auto t = [](uint16_t v) { return v == k_none ? 0u : static_cast<uint32_t>(v); };
    print(serial, "  stopwatch ticks of 1.33 us, 0 = no result in 40 ms. FLUSHEI clear: "
          "plain T = ", t(plain.result_at), "; flush at 2250 into it -> ", t(sw_busy.result_at),
          " (SWTRIG ", hex(sw_busy.swtrig), "); flush with nothing in flight -> ",
          t(sw_idle.result_at), crlf);
    print(serial, "  FLUSHEI set: software flush at 2250 into a conversion -> ",
          t(ei_sw_busy.result_at), " (SWTRIG ", hex(ei_sw_busy.swtrig), "), with nothing "
          "in flight -> ", t(ei_sw_idle.result_at), "; the event (", shot_ticks,
          " ticks in) on an idle converter -> ", t(ev_idle), ", into a software start -> ",
          t(ev_busy), ", on the idle converter again -> ", t(ev_idle_again),
          "; a plain start after -> ", t(after.result_at), crlf);
    auto close = [](uint16_t got, uint32_t want, uint32_t band) {
        return got != k_none && near(got, want, band);
    };
    const uint32_t T = plain.result_at;
    bench.verdict("a plain slow conversion lands", plain.result_at != k_none && T > 4000u);
    bench.verdict("WITH FLUSHEI CLEAR A FLUSH LOSES THE CONVERSION IN FLIGHT AND "
                  "STARTS NONE: no result in 40 ms, SWTRIG reads FLUSH alone",
                  sw_busy.result_at == k_none && sw_busy.swtrig == ADC_SWTRIG_FLUSH_Msk);
    bench.verdict("WITH FLUSHEI SET THE SAME FLUSH RE-ARMS START (SWTRIG reads "
                  "both) AND THE RESULT LANDS ONE WHOLE T AFTER THE FLUSH",
                  close(ei_sw_busy.result_at, 2250u + T, 19u) &&
                      ei_sw_busy.swtrig == (ADC_SWTRIG_FLUSH_Msk | ADC_SWTRIG_START_Msk));
    bench.verdict("a flush with nothing in flight starts nothing, FLUSHEI or not",
                  sw_idle.result_at == k_none && ei_sw_idle.result_at == k_none);
    bench.verdict("THE FLUSH EVENT STARTS A CONVERSION ON AN IDLE CONVERTER - 'a flush "
                  "and new conversion' (EVCTRL.FLUSHEI) - every time",
                  close(ev_idle, shot_ticks + T, 29u) &&
                      close(ev_idle_again, shot_ticks + T, 29u));
    bench.verdict("BUT INTO A CONVERSION IN FLIGHT IT LOSES IT and starts none",
                  ev_busy == k_none);
    bench.verdict("and the converter is whole after all of it: a plain start takes T",
                  close(after.result_at, T, 12u));
}

void banner() {
    print(serial, crlf,
          "test_samc_adc - SAMC21J18A ADC (ch. 38): both converters, the "
          "references, averaging, the window, both event directions and the "
          "sampler AO, wireless, clk=",
          SysClock::hz, " Hz", crlf);
    bench.menu();
}

} // namespace

extern "C" void SysTick_Handler() { brio::Ticker::tick(); }
extern "C" void SERCOM5_Handler() { (void)Serial::isr(); }
extern "C" void RTC_Handler() { benchsleep::backstop_isr(); }

/// The ISR glue util/analog_sampler.hpp's file comment describes, in the
/// application where a vector name is allowed to appear: the selected
/// input is read WITH the value, so attribution never depends on the
/// sampler's dispatch being on time. While letter h captures, the same
/// vector stores the result into its buffer instead - reading RESULT is
/// what clears RESRDY (38.8.7) in both shapes.
extern "C" void ADC0_Handler() {
    const uint8_t pending = brio::Adc<0>::isr();
    if (j_mode) {
        if ((pending & brio::Adc<0>::flag_overrun) != 0u) {
            j_overrun = static_cast<uint16_t>(j_overrun + 1u);
        }
        if ((pending & brio::Adc<0>::flag_winmon) != 0u) {
            j_winmon = static_cast<uint16_t>(j_winmon + 1u);
        }
        if ((pending & brio::Adc<0>::flag_resrdy) != 0u) {
            j_resrdy = static_cast<uint16_t>(j_resrdy + 1u);
        }
        if ((pending & (brio::Adc<0>::flag_resrdy | brio::Adc<0>::flag_winmon)) != 0u) {
            (void)brio::Adc<0>::resrdy();
        }
        return;
    }
    if ((pending & brio::Adc<0>::flag_resrdy) == 0u) {
        return;
    }
    if (chain_capture) {
        const uint16_t value = brio::Adc<0>::resrdy();
        chain_seen = static_cast<uint16_t>(chain_seen + 1u);
        const uint16_t n = chain_taken;
        if (n < chain_results) {
            results[n] = value;
            chain_taken = static_cast<uint16_t>(n + 1u);
        }
        return;
    }
    const uint8_t input = brio::Adc<0>::selected();
    const uint16_t value = brio::Adc<0>::resrdy();
    const uint16_t seen = adc_interrupts;
    if (seen != UINT16_MAX) {
        adc_interrupts = static_cast<uint16_t>(seen + 1u);
    }
    brio::post<Sampler>(brio::Sampled{value, input});
}

int main() {
    const bool clock_ok = SysClock::init();
    const bool serial_ok = Serial::init(clock, 115200);
    const bool tick_ok = brio::Ticker::init(clock);

    brio::enable_interrupts();

    bench.letter('a', "the block, its vocabularies, the calibration, the refusals",
                 ta_block);
    bench.letter('b', "the rails and the internal supply channels", tb_rails);
    bench.letter('c', "INTREF, VREFOE and where VDD really is", tc_bandgap);
    bench.letter('d', "one pad, two converters", td_two_converters);
    bench.letter('e', "averaging and oversampling, and what they buy",
                 te_averaging);
    bench.letter('f', "conversion time against the formula, on the crystal",
                 tf_timing);
    bench.letter('g', "the window monitor, and MODE4's ambiguity settled",
                 tg_window);
    bench.letter('h', "the event chain: event in, interrupt out, events out",
                 th_event_chain);
    bench.letter('i', "AnalogSampler inside a real kernel", ti_sampler_ao);
    bench.letter('j', "LEFTADJ, GAINCORR, WINMON and OVERRUN, the STANDBY wake", tj_more);
    bench.letter('k', "FLUSH from software and from an event, timed", tk_flush);

    if (serial_ok) {
        print(serial, crlf, "boot: clk=", clock_ok ? "OSC48M" : "FAILED",
              " tick=", tick_ok ? "SysTick" : "FAILED", crlf);
        banner();
    }
    bench.prompt();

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
        bench.prompt();
    }
}
