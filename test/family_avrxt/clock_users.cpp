// The clock users' verbs, instantiated: every avrxt driver whose figure a
// rate may fail to make - the TCB and TCA tasks, TcdPwm, the USART tasks,
// the SPI host's ceiling - and the two clients that keep a readback, listed
// in one DynamicClock, each user's serves(), prepare(), commit() and
// fail_over() called the way the clock's round and its forced commit call
// them. Nothing else in the tree instantiates the verbs of a user no
// program switches, so this TU is what compiles them on every package.
// TcdPwm joins where TCD0 exists (not on the AVR EA). Below them, the
// solvers the clock verbs call checked at compile time against the
// arithmetic of the init() each mirrors.
#include <avr/io.h>

#include "avrxt/clock.hpp"
#include "avrxt/evsys.hpp"
#include "avrxt/spi.hpp"
#include "avrxt/tca.hpp"
#include "avrxt/tcb.hpp"
#if defined(TCD0)
#include "avrxt/tcd.hpp"
#endif
#include "avrxt/twi.hpp"
#include "avrxt/usart.hpp"
#include "util/clock.hpp"

using namespace brio;

using Boot = Clock<ClockSource::internal, has_oschf_frqsel ? 24'000'000 : 20'000'000>;

using Tick = PeriodicTick<Tcb<0>>;
using Watch = Timeout<Tcb<1>>;
using Pulse = OneShotPulse<Tcb<2>>;
using Gen = FrequencyGenerator<0, 'A'>;
using Beat = Heartbeat<0, 'A'>;
using Line = OneWire<0>;
using Bus485 = Rs485<0>;
using Sync = SyncHost<0>;
using Mspi = MspiHost<1>;
using Ir = IrdaLink<0>;
using Ab = AutoBaud<0>;
using Host = SpiHost<0>;
using SpiPeer = SpiClient<0>;
using TwiPeer = I2cClient<0>;

template <typename U>
void verbs(uint32_t hz) {
    static_assert(ClockUser<U> && fail_over_user<U>,
                  "a user a rate can refuse has prepare()'s cannot and fail_over()");
    static_assert(U::serves(1'000'000u));
    if (U::prepare(hz) == ClockReady::ready) {
        U::commit(hz);
    }
    (void)U::fail_over(hz);
}

#if defined(TCD0)
using Pwm = TcdPwm<TcdRoute::def>;
using Dyn = DynamicClock<Boot, Tick, Watch, Pulse, Gen, Beat, Line, Bus485, Sync, Mspi, Ir, Ab,
                         Host, SpiPeer, TwiPeer, Pwm>;
#else
using Dyn = DynamicClock<Boot, Tick, Watch, Pulse, Gen, Beat, Line, Bus485, Sync, Mspi, Ir, Ab,
                         Host, SpiPeer, TwiPeer>;
#endif

void clock_users(uint32_t hz) {
    (void)Dyn::init();
    (void)Tick::init(Dyn{}, 1000);
    (void)Tick::init_us(Dyn{}, 500);
    (void)Watch::init(Dyn{}, 1000, EventChannel<2>{});
    (void)Pulse::init(Dyn{}, 100, EventChannel<1>{});
    (void)Gen::init(Dyn{}, 1000);
    (void)Beat::init(Dyn{}, 100, 0x01);
    (void)Line::init(Dyn{}, 115'200u);
    (void)Sync::init(Dyn{}, 1'000'000u);
    (void)Mspi::init(Dyn{}, 1'000'000u);
    (void)Host::init(Dyn{}, 100'000u);
    (void)SpiPeer::init(Dyn{});
    (void)TwiPeer::init(Dyn{}, {.address = 0x42});
    verbs<Tick>(hz);
    verbs<Watch>(hz);
    verbs<Pulse>(hz);
    verbs<Gen>(hz);
    verbs<Beat>(hz);
    verbs<Line>(hz);
    verbs<Bus485>(hz);
    verbs<Sync>(hz);
    verbs<Mspi>(hz);
    verbs<Ir>(hz);
    verbs<Ab>(hz);
    verbs<Host>(hz);
    (void)SpiPeer::prepare(hz);
    SpiPeer::commit(hz);
    (void)SpiPeer::can_follow(1'000'000u);
    (void)TwiPeer::prepare(hz);
    TwiPeer::commit(hz);
#if defined(TCD0)
    (void)Pwm::init(Dyn{}, {.hz = 50'000, .dead_time_ticks = 4});
    verbs<Pwm>(hz);
#endif
    // Each timer task handed back: a round then neither asks it nor writes.
    Tick::release();
    Watch::release();
    Pulse::release();
    Gen::release();
    Beat::release();
    verbs<Tick>(hz);
    verbs<Beat>(hz);
}

// ---- the solver written twice, proven one ---------------------------------
// Where a clock verb tests a figure through a solver of its own while the
// init() it mirrors keeps its arithmetic in line (that body is not edited,
// so no image with a fixed clock moves), the two are checked here against
// each other, the init() side transcribed as it is spelled, over every
// rung of the three source rates the bench boards run (24, 20 and 16 MHz
// over the twelve main prescalers) and figures across each test's edges.

constexpr uint32_t sources[] = {24'000'000u, 20'000'000u, 16'000'000u};
constexpr uint32_t rungs[] = {1, 2, 4, 6, 8, 10, 12, 16, 24, 32, 48, 64};

// Timeout's set() and OneShotPulse's init(): tcb_timing_for_us(), refused
// at 0 ticks or above 0xFFFF (TOP is the ticks themselves).
constexpr bool tcb_counts_agree() {
    constexpr uint32_t widths[] = {0, 1, 2, 3, 10, 100, 1000, 2730, 2731, 2732, 5461, 5462,
                                   8000, 10922, 10923, 65535, 100000, 1'000'000};
    for (const uint32_t src : sources) {
        for (const uint32_t div : rungs) {
            const uint32_t clk = src / div;
            for (const uint32_t us : widths) {
                const TcbTiming w = tcb_timing_for_us(clk, us);
                const bool init_takes = !(w.ticks == 0 || w.ticks > 0xFFFFu);
                const TcbTiming v = tcb_count_for_us(clk, us);
                if (init_takes != (v.ticks != 0)) return false;
                if (init_takes && (v.ticks != w.ticks || v.clock != w.clock)) return false;
            }
        }
    }
    return true;
}
static_assert(tcb_counts_agree(), "tcb_count_for_us() and the time-out's init() disagree");

#if defined(TCD0)
// TcdPwm's apply(): the period from the rate (or the ticks), refused out of
// 4..4096 or short of the two dead times.
constexpr uint32_t apply_period(uint32_t cnt_hz, uint32_t hz, uint16_t period_ticks, uint16_t dead) {
    uint32_t period = period_ticks;
    if (hz != 0) {
        if (cnt_hz == 0) return 0;
        period = (cnt_hz + hz / 2u) / hz;
    }
    if (period < 4 || period > static_cast<uint32_t>(tcd_compare_max) + 1u) return 0;
    if (static_cast<uint32_t>(dead) * 2u + 2u > period) return 0;
    return period;
}
constexpr bool tcd_periods_agree() {
    constexpr TcdSyncPrescaler syncs[] = {TcdSyncPrescaler::div1, TcdSyncPrescaler::div2,
                                          TcdSyncPrescaler::div4, TcdSyncPrescaler::div8};
    constexpr TcdCountPrescaler counts[] = {TcdCountPrescaler::div1, TcdCountPrescaler::div4,
                                            TcdCountPrescaler::div32};
    constexpr uint32_t rates[] = {0, 1, 100, 1000, 5859, 5860, 20'000, 100'000, 1'000'000, 6'000'000};
    constexpr uint16_t deads[] = {0, 1, 60, 299, 300, 2047};
    constexpr uint16_t ticks[] = {0, 3, 4, 1200, 4096, 4097};
    for (const uint32_t src : sources) {
        for (const uint32_t div : rungs) {
            for (const TcdSyncPrescaler sp : syncs) {
                for (const TcdCountPrescaler cp : counts) {
                    const uint32_t cnt = tcd_counter_hz(src / div, sp, cp);
                    for (const uint32_t hz : rates) {
                        for (const uint16_t dead : deads) {
                            for (const uint16_t t : ticks) {
                                if (apply_period(cnt, hz, t, dead) != tcd_pwm_period(cnt, hz, t, dead)) {
                                    return false;
                                }
                            }
                        }
                    }
                }
            }
        }
    }
    return true;
}
static_assert(tcd_periods_agree(), "tcd_pwm_period() and TcdPwm's apply() disagree");
#endif

// SyncHost's and MspiHost's init(): refused above CLK_PER/2, or where
// BAUD[15:6] has no divisor - against the solver their clock verbs call.
struct SyncSolver : UsartTaskBase<0, UsartRoute::def, UsartMode::sync> {
    static constexpr uint16_t reg(uint32_t hz, uint32_t xck) { return host_xck_reg(hz, xck); }
};
constexpr bool xck_agree() {
    constexpr uint32_t xcks[] = {1, 100, 11'718, 11'719, 100'000, 1'000'000, 5'000'000,
                                 6'000'000, 8'000'000, 10'000'000, 12'000'000, 13'000'000};
    for (const uint32_t src : sources) {
        for (const uint32_t div : rungs) {
            const uint32_t hz = src / div;
            for (const uint32_t xck : xcks) {
                const uint16_t r = xck > Usart<0>::max_host_xck_hz(hz) ? 0 : usart_baud_reg(hz, xck, 2);
                if (r != SyncSolver::reg(hz, xck)) return false;
            }
        }
    }
    return true;
}
static_assert(xck_agree(), "host_xck_reg() and the synchronous hosts' init() disagree");
