// test_stm32h5_serial - the reference bench suite for the STM32H5's USART
// on a link to a FOREIGN receiver and sender (stm32h5/usart.hpp over the
// st_usart IP, RM0481 ch. 56): USART2 crossed to the other board of the
// pair, which runs the STM32H5 `usart_peer` and is driven IN BAND over the
// link under test with usart_link.hpp's protocol (an ack before every
// action, a bounded action, the peer back in command mode by itself) and
// usart_link_h5.hpp's additions.
//
// A test_<target>_<subject> suite is a menu of single-letter tests over the
// console, judged by brio's "ALL: N pass, M fail" grammar
// (util/testbench.hpp). Two sets: `z` runs the letters one board judges
// alone, `y` the letters that need the peer.
//
// THE LINK: PA2 (USART2_TX, AF7) to the other board's PA3, PA3 (USART2_RX)
// from its PA2, the grounds joined (docs/stm32h5/README.md, "The boards").
// Both boards build both images; the pair is run in both orientations.
// The peer keeps both pads dark (inputs, no pull) until a frame checks out,
// so the single-board letter walks them with its own pulls.
//
// THE PEER THE `y` SET NEEDS is the pair's partner
// (stm32h5pair::peer_kind, stm32h5_pair.hpp): an STM32H5 board on this family's `usart_peer`
// beside an STM32H562 board, the STM32G0B1CB on the STM32G0's `usart_peer`
// (stm32g0/src/apps/usart_peer.cpp) beside the STM32H523CE. Both serve
// usart_link.hpp's numbered stream and brk's sixteenths; every bound the
// partner enters - its stamps, its divisor's lattice, its ceiling - is
// derived for the partner the build names, beside the bound.
//
// THE TIME BASE: PLL1 at 250 MHz from this board's 8 MHz crystal, USART2's
// kernel clock its bus clock at the same rate, every span on the DWT cycle
// counter; no SysTick runs here, and every timed window opens with the
// console drained and USART2's vector off, so a stamp here is late by one
// turn of a polling loop at most, never by a handler. An STM32H5 peer runs
// the same, from its own crystal. The STM32G0 peer runs its HSI16 through
// its PLL at 64 MHz, measured all the time against its board's 32.768 kHz
// LSE crystal (stm32g0/lse_tracker.hpp), every span and every stated rate
// converted at the core's rate over that span's own window, and a SysTick
// beside its stamps (far_end_ns_x10 below). What one end times of the other's frames is
// the two crystals' offset beside the divisor's own error - letter p
// measures the offset where both divisors are exact (1 Mbaud, 250 kernel
// periods a bit on both ends) and every rate verdict after it is taken
// against it.
//
// THE BOUND A RATE ACROSS THE WIRE IS JUDGED WITHIN, DERIVED (run_err_ppm).
// A rate figure is the span between the run's two ends against the frames'
// nominal time at the rate asked. Each end is the median of three stamps
// (usart_link.hpp's robust_span). A stamp is late, never early, by at most
//  - THE RECEIVER'S REPORT, half a bit: a USART of this IP reports a
//    character at the end of its stop bit, but on a gapless stream from a
//    faster sender it now and then defers the report until some 7/16 of a
//    bit after the NEXT start edge (6/16 under OVER8) - on either receiver
//    of the pair (letter E; docs/st_usart/README.md, "The receiver's
//    deferred report"). Letter E measured every report, on time or
//    deferred, between 638/64 and 670/64 of the receiver's bit after its
//    start edge (both receivers, either oversampling, the receiver -3168
//    to +3016 ppm against the sender, 4800 to 19200 baud, and 115200 on
//    this one; at 19200 the STM32G0B1CB's reached 671/64, where its loop
//    turn is 0.8/64): one stamp's place against another's moves by under
//    half a bit, the sample grid's sixteenth inside it. Two of three
//    consecutive reports deferred carry the deferral through the median -
//    5 and 14 windows in 99 900 near parity, none at +1000 ppm, 41 015 and
//    44 246 at some +3000 - so the term is charged whole at every span;
//    the median keeps the printed figure off it;
//  - one turn of the stamping loop: here_turn_cycles here (collect()),
//    far_turn_cycles at the peer (its receive_window()), counted in the
//    release listings;
//  - at the peer, the span's conversion to 24 MHz ticks and the nominal
//    span's rounding (usart_link.hpp's nominal_span()): two ticks.
// Two stamps each late by [0, e] part by at most e, so a span of S errs by
// e / S, rounded up, plus the figure's own whole ppm. The transmitters
// add nothing: each run's frames are gapless on the sender's kernel
// clock, a FIFO eight frames deep topped up by a polled loop - no vector
// runs here, and the one that runs on the STM32G0 peer, its SysTick
// (some 1 us), is shorter than the eight frames the FIFO holds at its
// fastest rate (8 us at 8 Mbaud). A far sender's STATED rate carries its
// own error (stated_err_ppm), charged where a verdict takes it.
//
// THE CRYSTALS: two commodity crystals, 50 ppm each (the bound the clock
// suite holds the 8 MHz ones to, docs/stm32h5/clock.md; the STM32G0 peer's
// 32.768 kHz LSE is held to the same), so their offset lies within 100 ppm. The HSI and the CSI are bounded by DS14258 tables 45 and
// 46 (1.6 % and 5.6 %), the LSE crystal by the same 50 ppm.
//
// What is exercised, letter by letter:
//   a  the link's pads and the instance: PA2 and PA3 follow their own pulls
//      (nothing on the far end drives them), USART2's FIFO bit sticks, its
//      kernel-clock field takes the six codes
// The peer letters (`y`):
//   p  the peer: a ping, its ident, a NAK for a bad checksum, a frame cut
//      after its length forgotten on a quiet line, two refusals; the crystals' offset three times at 1
//      Mbaud (agreeing within the runs' error, within the crystals' 100
//      ppm), and the far blast timed here at minus that offset
//   r  the rate ladder on the bus clock, 9600 to 10 Mbaud (6.4 against the
//      STM32G0 peer, its 8 Mbaud ceiling printed), against the
//      crystals' offset measured anew at its start: an echo, this
//      transmitter timed by the far receiver, the far blast timed by this
//      receiver, 1024 frames through the interrupt receiver and through the
//      receive engine; 12.5 and 15.6 Mbaud run and printed, not judged
//   k  the other kernel clocks timed by the far crystal, both ends asked
//      for the rate the divisor gives: the HSI (32 MHz) and the CSI (4 MHz)
//      within their data sheet's accuracy, the LSE within its crystal's 50
//      ppm at two rates that agree
//   f  the frame matrix: every word length, parity and stop code echoed at
//      115200 and 1 Mbaud, and each frame's length on the wire timed by the
//      far receiver against an 8N1 run
//   e  the receiver's errors from a foreign sender: PE, FE and ORE on the
//      polled resource (FIFO on and off) and through the task (its counters
//      and its skip epoch, a seven-bit frame's byte without its parity bit),
//      the break as an FE, LIN's break detection at
//      both lengths, this end's break request at the far receiver
//   i  the idle line and the receiver time-out after the far bursts: one
//      IDLE and one RTOF a burst, the time-out's 20 bits between RTO 10 and
//      30 on the wire
//   s  a numbered stream of 65536 frames at r's top rung through the interrupt
//      receiver and the receive engine, every byte placed; the engine again
//      under thirteen GPDMA copies at its own priority (item 7b)
//   g  the receive-integrity contract: a consumer that stops reading while
//      the far stream runs, on both receivers, and the interrupts masked
//      past the FIFO - every run handed out consecutive, every jump in the
//      numbering behind a move of the skip epoch, the stream's end
//      delivered
// Outside both all-keys, by hand:
//   X  r's 9600 rung, legs b and c twenty times each, each run's figure
//      beside its plain first-to-last one and its frames' detail: the
//      instrument of the late stamp the span's ends are charged for
//   E  where a late stamp comes from: the far blast's start edges on PA3
//      against USART2's reports, this receiver's bit set from the
//      sender's measured one, at parity and a thousandth and three
//      thousandths each way (some twenty-five minutes), no verdict
//
// build: boards = h562rg,h562vg,h523ce
// build: monitor_speed = 115200

#include <stdint.h>

#include <optional>
#include <span>

#include "board.hpp"
#include "stm32h5/clock.hpp"
#include "stm32h5/dma.hpp"
#include "stm32h5/dwt.hpp"
#include "stm32h5/flash.hpp"
#include "stm32h5/nvic.hpp"
#include "stm32h5/pin.hpp"
#include "stm32h5/usart.hpp"
#include "util/print.hpp"
#include "util/test_wait.hpp"
#include "util/testbench.hpp"

#include "copy_load_h5.hpp"
#include "stm32h5_pair.hpp"
#include "usart_link_h5.hpp"

using SysClock = board::Clock;
constexpr SysClock clock{};

namespace {

/// The far board's peer, the pair's fact (stm32h5_pair.hpp): an STM32H5 usart_peer, or
/// the STM32G0B1CB's beside the STM32H523CE.
constexpr uint8_t partner = stm32h5pair::peer_kind;
constexpr bool g0_partner = partner == link::peer_stm32g0;
static_assert(partner == link::peer_stm32h5 || g0_partner,
              "the y set's bounds are derived for an STM32H5 or the STM32G0 peer alone");

using namespace brio;
using link::Op;

struct Ruler {
    static uint32_t now() { return CycleCounter::now(); }
    static constexpr uint32_t hz() { return SysClock::hz; }
};
static_assert(CycleRuler<Ruler>);

constexpr UartPins console_pins{.tx = board::console_tx, .rx = board::console_rx};
using Serial = Uart<board::console_usart, console_pins>;
constexpr Serial serial;
TwoKeyTestBench<Serial, 'y'> bench;

bool drain_console() { return console_drain<Ruler, Serial>(); }
void settle_ms(uint32_t ms) { spin_us<Ruler>(ms * 1000u); }

// =============================================================================
// The link: the resource, the pads, the tasks, the vectors
// =============================================================================

using L = Usart<2>;
using TxPad = Pin<'A', 2>;
using RxPad = Pin<'A', 3>;
constexpr PinFunction link_af = PinFunction::af7;   // DS14258 table 15
/// DS14258 table 63: medium speed is 40 MHz into 50 pF, the link's top
/// rung a 7.8 MHz square wave (the flying wires are no faster pad's case).
constexpr PinSpeed link_speed = PinSpeed::medium;
constexpr UartPins link_pins{.tx = {'A', 2, PinFunction::af7}, .rx = {'A', 3, PinFunction::af7}};
constexpr uint32_t pclk_hz = usart_kernel_clock_hz<SysClock>(UsartClock::pclk);
static_assert(pclk_hz == 250'000'000u, "the rates and the bounds below assume USART2's kernel at 250 MHz");

constexpr UartOptions link_opts{.tx_speed = link_speed};
using RxEng = DmaRxEngine<1, 0>;
using LinkIrq = Uart<2, link_pins, 1024, 16, NoDmaEngine, NoDmaEngine, link_opts>;
using LinkDma = Uart<2, link_pins, 1024, 16, NoDmaEngine, RxEng, link_opts>;
/// The integrity letter's smaller rings: a hold of a few milliseconds
/// fills them many times over.
using SmallIrq = Uart<2, link_pins, 256, 16, NoDmaEngine, NoDmaEngine, link_opts>;
using SmallDma = Uart<2, link_pins, 512, 16, NoDmaEngine, RxEng, link_opts>;

/// Which task USART2's and the channel's vectors serve.
enum class Mode : uint8_t { none, irq, dma, small_irq, small_dma };
volatile Mode link_mode = Mode::none;
volatile uint32_t usart_entries = 0;
volatile uint32_t dma_entries = 0;

void task_down() {
    switch (link_mode) {
        case Mode::irq: LinkIrq::release(); break;
        case Mode::dma: LinkDma::release(); break;
        case Mode::small_irq: SmallIrq::release(); break;
        case Mode::small_dma: SmallDma::release(); break;
        default: break;
    }
    link_mode = Mode::none;
}

template <typename T>
constexpr Mode mode_of() {
    if constexpr (std::is_same_v<T, LinkIrq>) {
        return Mode::irq;
    } else if constexpr (std::is_same_v<T, LinkDma>) {
        return Mode::dma;
    } else if constexpr (std::is_same_v<T, SmallIrq>) {
        return Mode::small_irq;
    } else {
        static_assert(std::is_same_v<T, SmallDma>, "a task the vectors serve");
        return Mode::small_dma;
    }
}

/// A task up at `rate` (8N1 unless `fmt` says), the vectors pointed at it,
/// its counters cleared.
template <typename T>
bool task_up(uint32_t rate, const UartFormat& fmt = {}) {
    task_down();
    usart_entries = 0;
    dma_entries = 0;
    link_mode = mode_of<T>();
    if (!T::init(clock, rate, fmt)) {
        link_mode = Mode::none;
        return false;
    }
    T::clear_errors();
    return true;
}

// =============================================================================
// The link's resource, polled: the command channel and the timed legs
// =============================================================================

/// What this end makes of a Cfg on a kernel of `ker_hz`: the frame, the stop
/// code, the divisor and its oversampling - the peer's rules (OVER16 where
/// the divisor reaches 16, OVER8 above it), so both ends divide alike.
struct DutSetup {
    UartFormat format{};
    UartStop stop = UartStop::one;
    uint16_t brr = 0;
    bool over8 = false;
    uint64_t num = 0;   ///< the rate is num / den baud
    uint64_t den = 1;
};

std::optional<DutSetup> dut_setup(const link::Cfg& c, uint32_t ker_hz = pclk_hz) {
    DutSetup s{};
    const bool parity = c.parity != 0u;
    s.format.parity = c.parity == 1u ? UartParity::even : c.parity == 2u ? UartParity::odd : UartParity::none;
    switch (c.bits) {
        case 6:
            if (!parity) return std::nullopt;
            s.format.bits = UartBits::seven;
            break;
        case 7: s.format.bits = parity ? UartBits::eight : UartBits::seven; break;
        case 8: s.format.bits = parity ? UartBits::nine : UartBits::eight; break;
        case link::bits9_low:
            if (parity) return std::nullopt;
            s.format.bits = UartBits::nine;
            break;
        default: return std::nullopt;
    }
    if (c.stop == 2u) {
        s.format.stop_bits = 2;
    } else if (c.stop == link::stop_half) {
        s.stop = UartStop::half;
    } else if (c.stop == link::stop_one_half) {
        s.stop = UartStop::one_and_half;
    }
    if (const std::optional<uint16_t> b16 = usart_brr(ker_hz, c.rate)) {
        s.brr = *b16;
        s.num = ker_hz;
        s.den = *b16;
        return s;
    }
    const std::optional<uint16_t> b8 = usart_brr_over8(ker_hz, c.rate);
    if (!b8) {
        return std::nullopt;
    }
    s.brr = *b8;
    s.over8 = true;
    s.num = 2ull * ker_hz;
    s.den = (static_cast<uint32_t>(*b8) & 0xFFF0u) | ((static_cast<uint32_t>(*b8) & 0x7u) << 1);
    return s;
}

/// The divisor's rate against the rate asked, in ppm (positive fast).
int32_t div_ppm(const DutSetup& s, uint32_t rate) { return link::rate_error_ppm(s.num, s.den, rate); }

/// A 12-bit frame at the link's present rate, in microseconds (dut_link()
/// sets it; command mode's at boot).
uint32_t link_frame_us = 105;

/// The extras a timed leg puts on the resource.
struct Extra {
    UsartClock kernel = UsartClock::pclk;
    uint32_t ker_hz = pclk_hz;
    bool fifo = true;
    bool lin = false;
    bool lbdl11 = false;
    uint32_t rto = 0;   ///< receiver time-out in bit times, 0 off
};

/// The cycle counter at the last flush (letter X's lead).
uint32_t flush_at = 0;

void rx_flush() {
    flush_at = Ruler::now();
    L::request(UsartRequest::flush_receive);
    L::clear_flags(UsartClear::receive_errors | UsartClear::idle | UsartClear::lbdf | UsartClear::rtof);
}

/// This end's link in a commanded configuration: the block reset and
/// programmed with the pads off it (PA2 an input on its pull-up, so the line
/// stays high through TE's idle frame), then the pads handed over.
bool dut_link(const link::Cfg& c, const Extra& x = {}) {
    task_down();
    const std::optional<DutSetup> s = dut_setup(c, x.ker_hz);
    if (!s) {
        return false;
    }
    Nvic::disable(L::irq());
    TxPad::input(PinPull::up);
    L::bus_clock(true);
    L::enable(false);
    L::reset();
    if (!L::kernel_clock(x.kernel) || !L::configure(s->format, s->brr) || (s->over8 && !L::oversampling(true)) ||
        (s->stop != UartStop::one && !L::stop_bits(s->stop))) {
        return false;
    }
    if (x.lin ? !L::lin(LinConfig{.break_11bit = x.lbdl11}) : (x.fifo && !L::fifo(true))) {
        return false;
    }
    if (x.rto != 0u && (!L::receiver_timeout(x.rto) || !L::receiver_timeout_enable(true))) {
        return false;
    }
    L::enable(true);
    link_frame_us = static_cast<uint32_t>((12ull * s->den * 1'000'000u) / s->num) + 1u;
    // TE's idle frame, 12 bits at most, on the pull-up: no edge reaches the
    // far receiver.
    spin_us<Ruler>(link_frame_us + 20u);
    TxPad::function(link_af, {.speed = link_speed});
    RxPad::function(link_af, {.pull = PinPull::up});
    rx_flush();
    return true;
}

link::Decoder dec;
const uint8_t no_payload[1] = {0};
bool leg_refused = false;
bool link_quiet = false;

bool link_command_mode() {
    dec.reset();
    return dut_link(link::Cfg{});
}

/// The link's pads back to analog and the block off: what every letter
/// leaves, so the next one (and the single-board letter) finds them as
/// reset left them.
void link_release() {
    task_down();
    L::bus_clock(true);   // the enable written with its clock running
    L::enable(false);
    L::bus_clock(false);
    TxPad::analog();
    RxPad::analog();
}

/// One word out on the link: room in the transmit FIFO waited for - one
/// frame's time frees a place; 50 ms is more than a frame at any rate this
/// suite runs (20 ms at 600 baud) - then written. A word written into a
/// full FIFO is lost, and the far end's checksum or count is what says so,
/// so the wait's answer is not needed here.
void put1(uint16_t w) {
    if (!L::flag(UsartFlag::txfnf)) {
        (void)wait_until<Ruler>([] { return L::flag(UsartFlag::txfnf); }, 50'000);
    }
    L::write_word(w);
}
void put_link(uint8_t b) { put1(b); }

/// The last frame off the wire (TC), bounded by what can still be queued:
/// the transmit FIFO's eight frames and the shifter's, 12 bits at most each
/// (a start, nine data bits, two stops), at the link's rate, and 10 ms more.
/// A frame that never left gets no answer, which the caller sees, so the
/// wait's own answer is not needed.
void wait_tc() {
    (void)wait_until<Ruler>([] { return L::flag(UsartFlag::tc); }, 9u * link_frame_us + 10'000u);
}

bool recv_frame(link::Frame& out, uint32_t ms) {
    dec.reset();
    const uint32_t budget = ms * (SysClock::hz / 1000u);
    const uint32_t t0 = Ruler::now();
    while (Ruler::now() - t0 < budget) {
        const uint32_t st = L::status();
        if ((st & UsartFlag::rxne) == 0u) {
            if ((st & UsartFlag::ore) != 0u) {
                L::clear_flags(UsartClear::ore);
            }
            continue;
        }
        if ((st & UsartFlag::receive_errors) != 0u) {
            L::clear_flags(st & UsartClear::receive_errors);   // before the pop
        }
        const uint8_t b = L::read_data();
        if ((st & UsartFlag::receive_errors) != 0u) {
            dec.reset();
            continue;
        }
        if (dec.feed(b) == link::Decoder::Result::frame) {
            out = dec.frame();
            return true;
        }
    }
    return false;
}

bool command_once(Op op, const uint8_t* p, uint8_t len, uint32_t ms) {
    rx_flush();
    link::write_frame(put_link, op, p, len);
    wait_tc();
    link::Frame f;
    if (!recv_frame(f, ms)) {
        return false;
    }
    return f.op == Op::ack && f.len == 2u && f.data[0] == link::byte_of(op);
}

/// The recovery guarantee in action: three attempts, each after a quiet
/// longer than the peer's partial-frame reset.
bool command(Op op, const uint8_t* p = no_payload, uint8_t len = 0, uint32_t ms = 80) {
    for (uint8_t k = 0; k < 3u; ++k) {
        if (command_once(op, p, len, ms)) {
            return true;
        }
        // A link that does not come up fails the next attempt, which is
        // what this loop counts.
        (void)link_command_mode();
        settle_ms(70);
    }
    if (!link_quiet) {
        print(serial, "    LINK FAILURE op ", hex(link::byte_of(op)),
              ": no ack - is the other board running usart_peer?", crlf);
    }
    return false;
}

bool query(Op op, link::Frame& data, uint32_t ms = 80) {
    return command(op, no_payload, 0, ms) && recv_frame(data, ms);
}

/// The second set's peer proof (util/testbench.hpp, "The peer proved
/// first"): a ping in command mode, which usart_peer alone acknowledges
/// with an ack frame - what no dark board, no console and no floating wire
/// produces. Quiet; no verdict.
bool peer_answers() {
    link_quiet = true;
    bool found = false;
    for (uint8_t k = 0; k < 3u && !found; ++k) {
        found = link_command_mode() && command(Op::ping);
    }
    link_quiet = false;
    if (!found) {
        print(serial, "  THE PEER DID NOT ANSWER: the other board must run `usart_peer`", crlf);
    }
    return found;
}

constexpr char peer_wire[] = "the USART2 link (usart_peer's ping in command mode)";

bool need_peer() { return bench.peer(peer_answers, peer_wire, false); }

bool peer_ident(link::Ident& d) {
    link::Frame f;
    if (!query(Op::ident, f) || f.op != Op::ident_data || f.len != link::ident_size) {
        return false;
    }
    d = link::get_ident(f.data);
    return true;
}

/// The report of the last action. A refusal raises leg_refused and says so.
bool peer_report(link::Report& r, uint32_t after_ms) {
    task_down();
    (void)link_command_mode();   // a link that does not come up fails the query below
    if (after_ms != 0u) {
        settle_ms(after_ms);
    }
    for (uint8_t k = 0; k < 4u; ++k) {
        link::Frame f;
        const bool answered = query(Op::report, f) && f.op == Op::report_data;
        if (answered && f.len != link::report_size) {
            print(serial, "  the peer's REPORT is ", f.len, " bytes, this DUT reads ", link::report_size,
                  " - flash both boards from one tree", crlf);
            return false;
        }
        if (answered) {
            r = link::get_report(f.data);
            if ((r.flags & link::report_cfg_failed) != 0u && !leg_refused) {
                leg_refused = true;
                print(serial, "  the peer REFUSED op ", hex(r.op), crlf);
            }
            return true;
        }
        settle_ms(40);
    }
    return false;
}

/// The peer back in command mode after an action whose report this leg does
/// not read: the query is the proof it finished. A report that does not
/// come is said; the next leg's command then retries (command()).
void peer_back() {
    link::Report r{};
    if (!peer_report(r, 0)) {
        print(serial, "    the peer's report did not come back after the leg", crlf);
    }
}

/// Command an action and wait link::settle_ms: the peer takes up its link
/// first (usart_link_h5.hpp's timing).
bool peer_act(Op op, const link::Params& a) {
    leg_refused = false;
    uint8_t p[link::params_size] = {};
    link::put_params(p, a);
    if (!command(op, p, link::params_size)) {
        return false;
    }
    settle_ms(link::settle_ms);
    return true;
}

/// The data mask of a Cfg's word.
uint16_t cfg_mask(const link::Cfg& c) {
    return c.bits >= link::bits9_low ? 0x1FFu : c.bits == 8u ? 0xFFu : c.bits == 7u ? 0x7Fu : 0x3Fu;
}

/// Milliseconds `frames` frames of 12 bits need at `rate`, one and a half
/// times over plus 100 ms, inside four seconds.
uint16_t bound_ms(uint32_t rate, uint32_t frames) {
    const uint32_t ms = static_cast<uint32_t>((uint64_t{frames} * 12u * 1500u) / (rate != 0u ? rate : 1u)) + 100u;
    return ms > 4000u ? 4000u : static_cast<uint16_t>(ms);
}

/// The DUT sends no earlier than usart_link_h5's dut_send_after_ms after
/// its link is up: the peer's window is open by then.
void wait_for_peer_window() { settle_ms(link_h5::dut_send_after_ms); }

/// `n` frames back to back: TDR written whenever the transmit FIFO has
/// room, eight frames ahead of the shifter, so the line never idles.
void dut_blast(uint32_t n, uint16_t mask) {
    USART_TypeDef& u = L::regs();
    for (uint32_t i = 0; i < n; ++i) {
        if ((u.ISR & UsartFlag::txfnf) == 0u &&
            !wait_until<Ruler>([] { return L::flag(UsartFlag::txfnf); }, 50'000)) {
            break;
        }
        u.TDR = static_cast<uint16_t>((0x55u + i) & mask);
    }
    wait_tc();
}

/// What this end's receiver made of a run, polled: frames, errors, the
/// first and last word, the span between the run's two ends in cycles
/// (each the median of three stamps, usart_link.hpp's robust_span).
struct Drain {
    uint32_t frames = 0;
    uint8_t fe = 0, pe = 0, ne = 0, ore = 0;
    uint16_t first = 0, last = 0;
    uint32_t span = 0;
    uint32_t wrong = 0;   ///< words not the counting sequence from the first (when asked)
    /// Letter X's detail, in cycles: the plain first-to-last span, frames
    /// 1 and 2 apart, the last two apart, the last flush to frame 1.
    uint32_t plain = 0, d12 = 0, dlast = 0, lead = 0;
};

uint8_t sat_inc(uint8_t v) { return v == 0xFFu ? v : static_cast<uint8_t>(v + 1u); }

/// THE RULER'S LOOP: a character costs the ISR load, the stamp, the RDR
/// load and the count; the errors and the deadline sit off that path
/// (here_turn_cycles counts it in the listing).
Drain collect(uint32_t ms, uint32_t want, uint16_t mask = 0x1FFu) {
    Drain d{};
    USART_TypeDef& u = L::regs();
    // The span's ends (usart_link.hpp's robust_span): the first three
    // stamps, and the last three in a ring of three slots - a store and an
    // index per frame, nothing carried around the idle turn.
    uint32_t head[3] = {0, 0, 0};
    uint32_t ring[3] = {0, 0, 0};
    uint32_t slot = 0;
    uint32_t frames = 0;
    uint16_t first = 0, last = 0;
    const uint32_t budget = ms * (SysClock::hz / 1000u);
    const uint32_t t0 = Ruler::now();
    for (;;) {
        const uint32_t st = u.ISR;
        if ((st & UsartFlag::rxne) != 0u) {
            const uint32_t stamp = Ruler::now();
            if ((st & UsartFlag::receive_errors) != 0u) [[unlikely]] {
                u.ICR = st & UsartClear::receive_errors;
                if ((st & UsartFlag::fe) != 0u) d.fe = sat_inc(d.fe);
                if ((st & UsartFlag::pe) != 0u) d.pe = sat_inc(d.pe);
                if ((st & UsartFlag::ne) != 0u) d.ne = sat_inc(d.ne);
                if ((st & UsartFlag::ore) != 0u) d.ore = sat_inc(d.ore);
            }
            const uint16_t w = static_cast<uint16_t>(u.RDR & mask);
            if (frames == 0u) {
                first = w;
            } else if (w != static_cast<uint16_t>((first + frames) & mask)) {
                ++d.wrong;
            }
            if (frames < 3u) head[frames] = stamp;
            ring[slot] = stamp;
            slot = slot == 2u ? 0u : slot + 1u;
            last = w;
            if (++frames >= want) {
                break;
            }
            continue;
        }
        if ((st & UsartFlag::ore) != 0u) {
            d.ore = sat_inc(d.ore);
            u.ICR = UsartClear::ore;
        }
        if (Ruler::now() - t0 >= budget) {
            break;
        }
    }
    d.frames = frames;
    d.first = first;
    d.last = last;
    // slot is the oldest of the three: newest first is slot + 2, + 1, + 0.
    const uint32_t tail[3] = {ring[(slot + 2u) % 3u], ring[(slot + 1u) % 3u], ring[slot]};
    d.span = frames >= 2u ? link::robust_span(head, tail, frames) : 0u;
    d.plain = tail[0] - head[0];
    d.d12 = head[1] - head[0];
    d.dlast = tail[0] - tail[1];
    d.lead = head[0] - flush_at;
    return d;
}

/// A judged verdict, unless the peer refused the leg: then a skip.
void judge(const char* name, const char* suffix, bool ok) {
    if (leg_refused) {
        bench.skip(name, " (the peer refused the leg)");
        return;
    }
    bench.verdict(name, suffix, ok);
}

void print_ppm(int32_t ppm) {
    const uint32_t m = static_cast<uint32_t>(ppm < 0 ? -ppm : ppm);
    print(serial, ppm < 0 ? "-" : "+", m, " ppm");
}

bool near(int64_t a, int64_t b, int64_t tol) { return a - b <= tol && b - a <= tol; }

char num_buf[12];
const char* num(uint32_t v) {
    uint8_t i = 11;
    num_buf[i] = 0;
    if (v == 0u) num_buf[--i] = '0';
    while (v != 0u && i != 0u) {
        num_buf[--i] = static_cast<char>('0' + (v % 10u));
        v /= 10u;
    }
    return &num_buf[i];
}

// =============================================================================
// The bounds
// =============================================================================

/// One turn of each stamping loop, in cycles at 250 MHz, read in the
/// release listings: collect()'s idle turn is ten instructions (the ISR
/// load, the RXFNE and ORE tests, the cycle counter's load, the deadline's
/// subtraction and compare, four taken branches); the peer's
/// receive_window() turn is twelve (the count's load and compare against
/// the want, one more branch, not taken); in both the stamp is the fourth
/// instruction after the ISR load. One APB load of a few cycles, one load
/// from the private bus, the rest single-cycle or a taken branch's two or
/// three, from the instruction cache: under 30 cycles for the turn and the
/// stamp's distance, 40 charged.
constexpr uint32_t here_turn_cycles = 40;
constexpr uint32_t far_turn_cycles = 40;
constexpr uint32_t cycle_ns_x10 = 40;   ///< 4.0 ns a cycle at 250 MHz, in tenths
constexpr uint32_t tick_ns_x10 = 417;   ///< a 24 MHz tick, 41.7 ns, in tenths
/// THE STM32G0 PEER'S STAMPS (stm32g0/src/apps/usart_peer.cpp, run_echo()),
/// in tenths of a nanosecond: its idle turn - fourteen instructions in its
/// release listing, the ISR load, the RXFNE test, the millisecond's load
/// and compare, two literal loads and three branches, some 35 counts at 64
/// MHz behind the flash's two wait states - and its stamp, the TIM2 load
/// four instructions after the ISR's: 48 counts charged (0.75 us);
/// one SysTick handler on a stamp, 64 counts (1 us: test_stm32_serial's
/// figure for the same core and flash); the conversion's two ticks; and
/// its LSE tracker's error over the span's window, 0.47 us
/// (test_stm32_serial's agree_tracker_ns, measured over 90 windows).
constexpr uint32_t g0_turn_counts = 48;
constexpr uint32_t g0_count_ns_x10 = 156;   ///< 15.6 ns a count at 64 MHz, in tenths
constexpr uint32_t g0_systick_ns_x10 = 10'000;
constexpr uint32_t g0_tracker_ns_x10 = 4'700;
/// Each end's stamp lateness beside the receiver's report, in tenths of
/// a nanosecond: the far end's turn and two ticks (and, for the STM32G0
/// peer, its SysTick and its tracker), this end's turn.
constexpr uint32_t far_end_ns_x10 =
    g0_partner ? g0_turn_counts * g0_count_ns_x10 + g0_systick_ns_x10 + 2u * tick_ns_x10 + g0_tracker_ns_x10
               : far_turn_cycles * cycle_ns_x10 + 2u * tick_ns_x10;
constexpr uint32_t here_end_ns_x10 = here_turn_cycles * cycle_ns_x10;

/// The receiver's report, in 64ths of a bit (the header's first term).
constexpr uint32_t report_late_x64 = 32;
/// The error of a span of `frames` frames of `half_bits` half bits at
/// `rate`: one stamp's lateness - the receiver's report, half a bit, plus
/// `end_ns_x10` - over the span, rounded up, plus one for the figure's own
/// rounding. In ppm: e / S x 1e6 with e = 1e9 / (2 rate) + end ns and
/// S = (frames - 1) x half_bits x 1e9 / (2 rate), so
/// ceil((5e8 + end_ns x rate) x 2 / (1000 x (frames - 1) x half_bits)) + 1.
constexpr int32_t run_err_ppm(uint32_t rate, uint32_t frames, uint32_t half_bits, uint32_t end_ns_x10) {
    if (frames < 2u || half_bits == 0u) {
        return 1'000'000;
    }
    const uint64_t num = (report_late_x64 * 156'250'000ull + uint64_t{end_ns_x10} * rate) * 2u;   // tenths of ns
    const uint64_t den = 10'000ull * (frames - 1u) * half_bits;
    return static_cast<int32_t>((num + den - 1u) / den) + 1;
}
static_assert(run_err_ppm(1'000'000, 40'000, 20, far_end_ns_x10) == (g0_partner ? 9 : 3),
              "letter p's runs: 40000 frames at 1 Mbaud, 0.4 s, err 3 ppm (9 on the STM32G0 peer) - move the "
              "verdict text with it");

/// The error of the far end's STATED rate (a far blast's Report::aux16),
/// in ppm, over a blast of `frames` frames of `half_bits` half bits at
/// `rate`. The STM32H5 peer states its divisor's arithmetic on a crystal
/// kernel: nothing beyond the whole ppm every verdict charges. The STM32G0
/// peer states its LSE tracker's reading of its kernel over the blast's own
/// window (stm32g0/src/apps/usart_peer.cpp, the blast's statement): the
/// tracker's error, g0_tracker_ns_x10 over that window, rounded up, and
/// one more for the statement's rounding to a whole ppm (an int16).
constexpr int32_t stated_err_ppm(uint32_t rate, uint32_t frames, uint32_t half_bits) {
    if (!g0_partner) {
        return 0;
    }
    if (frames < 2u || half_bits == 0u) {
        return 1'000'000;
    }
    const uint64_t num = uint64_t{g0_tracker_ns_x10} * rate * 2u;
    const uint64_t den = 10'000ull * (frames - 1u) * half_bits;
    return static_cast<int32_t>((num + den - 1u) / den) + 1;
}
static_assert(stated_err_ppm(9600, 384, 20) == (g0_partner ? 3 : 0),
              "the 9600 rung's far blast: 0.4 s, the tracker's 0.47 us is 1.2 ppm, 2 rounded up, and the "
              "statement's whole ppm");

/// Frames enough for a span of 0.4 s at `rate`, from 64 to 40000.
uint32_t span_frames(uint32_t rate) {
    uint32_t n = rate / 25u;
    if (n < 64u) n = 64u;
    if (n > 40'000u) n = 40'000u;
    return n;
}

/// The ppm of a span in cycles here against `frames - 1` frames of
/// `half_bits` at `rate` (positive: the far sender fast).
int32_t here_ppm(uint32_t span_cycles, uint32_t rate, uint32_t half_bits, uint32_t frames) {
    if (span_cycles == 0u || frames < 2u) return 0;
    const int64_t nominal = static_cast<int64_t>((uint64_t{frames - 1u} * half_bits * SysClock::hz) / (2ull * rate));
    return static_cast<int32_t>((nominal - span_cycles) * 1'000'000 / static_cast<int64_t>(span_cycles));
}

/// The same for a span the peer reports in 24 MHz ticks (positive: this
/// transmitter fast) - computed here, not read from the report's int16.
int32_t far_ppm(uint32_t span_ticks, uint32_t rate, uint32_t half_bits, uint32_t frames) {
    const uint32_t nominal = link::nominal_span(rate, static_cast<uint16_t>(half_bits), static_cast<uint16_t>(frames));
    if (nominal == 0u || span_ticks == 0u) return 0;
    return static_cast<int32_t>((static_cast<int64_t>(nominal) - span_ticks) * 1'000'000 /
                                static_cast<int64_t>(span_ticks));
}

/// a and b in ppm composed: (1 + a)(1 + b) - 1.
int32_t compose(int32_t a, int32_t b) {
    return static_cast<int32_t>(a + b + (static_cast<int64_t>(a) * b) / 1'000'000);
}
/// a against b: (1 + a) / (1 + b) - 1.
int32_t against(int32_t a, int32_t b) {
    return static_cast<int32_t>((static_cast<int64_t>(1'000'000 + a) * 1'000'000) / (1'000'000 + b) - 1'000'000);
}

/// THE CRYSTALS' OFFSET: this board's against the peer's, in ppm, positive
/// when this one runs fast (letter p, or one run of a letter that needs it).
int32_t offset_ppm = 0;
bool offset_known = false;
constexpr uint32_t offset_rate = 1'000'000;
constexpr uint32_t offset_frames = 40'000;
constexpr int32_t offset_err = run_err_ppm(offset_rate, offset_frames, 20, far_end_ns_x10);
/// Two commodity crystals of 50 ppm each.
constexpr int32_t crystals_ppm = 100;

// =============================================================================
// The far receiver times this transmitter
// =============================================================================

struct Calib {
    bool ok = false;
    uint32_t frames = 0;
    uint32_t span = 0;   ///< 24 MHz ticks
    int32_t ppm = 0;     ///< this transmitter against the far clock
    uint8_t ferr = 0;
};

Calib calibrate(const link::Cfg& c, uint32_t n, const Extra& x = {}) {
    Calib k{};
    link::Params a{};
    a.cfg = c;
    a.count = static_cast<uint16_t>(n);
    a.ms = bound_ms(c.rate, n);
    if (!peer_act(Op::calibrate, a) || !dut_link(c, x)) {
        return k;
    }
    wait_for_peer_window();
    const bool quiet = drain_console();   // a console line would put gaps between the frames
    dut_blast(n, cfg_mask(c));
    link::Report r{};
    if (!peer_report(r, 5) || leg_refused) {
        return k;
    }
    const uint16_t half = link::frame_half_bits(c.bits, c.parity, c.stop);
    k.frames = r.count;
    k.span = r.span;
    k.ferr = r.ferr;
    k.ok = quiet && r.count == n && r.span != 0u && r.ferr == 0u && r.perr == 0u && r.ovf == 0u;
    k.ppm = far_ppm(r.span, c.rate, half, r.count);
    if (!k.ok) {
        print(serial, "    calibrate at ", c.rate, ": the peer counted ", r.count, " of ", n, ", FE ", r.ferr, " PE ",
              r.perr, " ORE ", r.ovf, " span ", r.span, crlf);
    }
    return k;
}

/// The far blast timed here: frames, errors and this ruler's figure.
struct FarBlast {
    bool up = false;
    bool have = false;
    bool stated = false;
    bool quiet = false;
    int32_t far = 0;   ///< the far divisor's own error, stated
    Drain d{};
    int32_t ppm = 0;
};

FarBlast far_blast(const link::Cfg& c, uint32_t n, const Extra& x = {}) {
    FarBlast b{};
    link::Params a{};
    a.cfg = c;
    a.count = static_cast<uint16_t>(n);
    a.ms = bound_ms(c.rate, n);
    b.quiet = drain_console();
    const bool acted = peer_act(Op::blast, a);
    b.up = acted && dut_link(c, x);
    if (b.up) {
        b.d = collect(a.ms, n, cfg_mask(c));
    }
    link::Report r{};
    b.have = peer_report(r, 0);
    b.stated = b.have && (r.flags & link::report_rate_stated) != 0u;
    b.far = static_cast<int16_t>(r.aux16);
    b.ppm = here_ppm(b.d.span, c.rate, link::frame_half_bits(c.bits, c.parity, c.stop), b.d.frames);
    return b;
}

bool offset_ready() {
    if (!offset_known) {
        link::Cfg c{};
        c.rate = offset_rate;
        const Calib k = calibrate(c, offset_frames);
        if (k.ok) {
            offset_ppm = k.ppm;
            offset_known = true;
        }
    }
    return offset_known;
}

// =============================================================================
// a - the link's pads and the instance, one board
// =============================================================================

template <class Pad>
bool pull_walks() {
    Pad::input(PinPull::up);
    settle_ms(1);
    const bool hi = Pad::read();
    Pad::input(PinPull::down);
    settle_ms(1);
    const bool lo = !Pad::read();
    Pad::analog();
    return hi && lo;
}

/// Both pads walk, within the time a peer that has just been engaged
/// takes to go dark again (usart_link.hpp's rediscover_ms, and half a
/// second): a run of `z` right after `y` waits it out.
bool pads_walk() {
    const uint32_t t0 = Ruler::now();
    const uint32_t budget = (link::rediscover_ms + 500u) * (SysClock::hz / 1000u);
    for (;;) {
        if (pull_walks<TxPad>() && pull_walks<RxPad>()) {
            return true;
        }
        if (Ruler::now() - t0 >= budget) {
            return false;
        }
        settle_ms(50);
    }
}

void ta_instance() {
    link_release();
    // A pad that follows its own pull is driven by nothing else: the far
    // board dark (usart_peer searching, or any other image of this family,
    // which leaves PA2/PA3 at reset's analog).
    const bool walk = pads_walk();
    bench.verdict("PA2 and PA3 follow their own pulls up and down (the far end dark within its 3 s)", walk);
    L::bus_clock(true);
    L::enable(false);
    L::reset();
    bench.verdict("USART2 out of reset: CR1 and BRR zero", L::regs().CR1 == 0u && L::brr() == 0u);
    bench.verdict("FIFOEN sticks on USART2 (table 625's FIFO row)", L::fifo(true) && L::fifo());
    bool codes = true;
    for (const UsartClock k : {UsartClock::pll2_q, UsartClock::pll3_q, UsartClock::hsi, UsartClock::csi,
                               UsartClock::lse, UsartClock::pclk}) {
        codes = codes && L::kernel_clock(k) && L::kernel_clock() == k;
    }
    bench.verdict("USART2's kernel-clock field takes the six codes and reads each back (11.8.40)", codes);
    link_release();
}

// =============================================================================
// p - the peer, and the crystals
// =============================================================================

void tp_peer() {
    if (!need_peer()) {
        link_release();
        return;
    }
    link::Ident d{};
    const bool got = peer_ident(d);
    char label[9] = {};
    for (uint8_t i = 0; i < 8u; ++i) label[i] = d.label[i];
    if (got) {
        print(serial, "  peer '", label, "' fw ", hex(d.version), " xtal=", d.xtal, crlf);
    }
    if constexpr (g0_partner) {
        bench.verdict("IDENT answered by the STM32G0's usart_peer",
                      got && d.sanity == link::ident_sanity && link::peer_kind(d.version) == partner);
    } else {
        bench.verdict("IDENT answered by the STM32H5's usart_peer",
                      got && d.sanity == link::ident_sanity && link::peer_kind(d.version) == link::peer_stm32h5);
    }
    const uint32_t w0 = DeviceUid::read().word[0];
    bool same = true;
    for (uint8_t i = 0; i < 8u; ++i) {
        const uint8_t nib = static_cast<uint8_t>((w0 >> (28u - 4u * i)) & 0xFu);
        same = same && label[i] == static_cast<char>(nib < 10 ? '0' + nib : 'a' + nib - 10);
    }
    bench.verdict("it is another die (its label is not this chip's unique ID), its time base a crystal",
                  got && !same && d.xtal == 1u);

    rx_flush();
    put1(link::magic);
    put1(link::byte_of(Op::ping));
    put1(0);
    put1(0x00);   // not the checksum
    wait_tc();
    link::Frame bad;
    bench.verdict("a bad checksum comes back as a NAK", recv_frame(bad, 120) && bad.op == Op::nak);
    // A frame begun and never finished - the magic, an op, a length of 32,
    // then nothing: the peer's decoder owes 33 bytes, and only its reset on
    // a quiet line (usart_link.hpp, 50 ms in the peer) lets the next ping
    // through. One attempt, no retry, after twice that quiet.
    put1(link::magic);
    put1(link::byte_of(Op::ping));
    put1(link::max_payload);
    wait_tc();
    settle_ms(100);
    bench.verdict("a frame cut after its length is forgotten on a quiet line: the next ping, sent once, is acked",
                  command_once(Op::ping, no_payload, 0, 80));

    // THE REFUSAL PATH: a synchronous client (no CK wired on the pair) and
    // a five-bit word (no word length for it, 56.5.5 here, RM0444 33.5.5 on
    // the STM32G0: the same block) are acked, reported refused, and the peer is back in command mode at once.
    bool refused_both = true;
    for (uint8_t leg = 0; leg < 2u; ++leg) {
        link::Params a{};
        a.cfg.rate = 115'200;
        if (leg == 0u) {
            a.cfg.mode = link::Mode::sync_client;
        } else {
            a.cfg.bits = 5;
        }
        a.ms = 50;
        link::Report r{};
        refused_both = refused_both && peer_act(Op::set_link, a) && peer_report(r, 0) && leg_refused &&
                       (r.flags & link::report_ran) == 0u;
    }
    leg_refused = false;
    bench.verdict("the peer refuses a synchronous client and a five-bit word, and answers at once after",
                  refused_both && command(Op::ping));

    // THE CRYSTALS, three times: 1 Mbaud is 250 kernel periods a bit on
    // both ends, so what the far receiver reads is the two crystals'
    // offset alone.
    link::Cfg c{};
    c.rate = offset_rate;
    Calib k[3];
    bool all = true;
    for (Calib& x : k) {
        x = calibrate(c, offset_frames);
        all = all && x.ok;
    }
    print(serial, "  this crystal against the far one, three runs of ", offset_frames, " frames at 1 Mbaud: ", k[0].ppm,
          ", ", k[1].ppm, ", ", k[2].ppm, " ppm (each within ", offset_err, ")", crlf);
    int32_t lo = k[0].ppm, hi = k[0].ppm;
    for (const Calib& x : k) {
        lo = x.ppm < lo ? x.ppm : lo;
        hi = x.ppm > hi ? x.ppm : hi;
    }
    bench.verdict("the far receiver timed three gapless runs of 40000 frames at 1 Mbaud", all);
    if constexpr (g0_partner) {
        // 2 x 9 = 18 ppm: two runs, each within offset_err.
        bench.verdict("and the three agree within twice one run's derived error (18 ppm)",
                      all && hi - lo <= 2 * offset_err);
        // 50 + 50 = 100 ppm, this 8 MHz crystal's and the far LSE's, + 9
        // the run's.
        bench.verdict("the two crystals' offset lies within their 50 ppm each (100, and the run's 9)",
                      all && near(k[0].ppm, 0, crystals_ppm + offset_err));
    } else {
        bench.verdict("and the three agree within twice one run's derived error (6 ppm)",
                      all && hi - lo <= 2 * offset_err);
        bench.verdict("the two crystals' offset lies within their 50 ppm each (100, and the run's 3)",
                      all && near(k[0].ppm, 0, crystals_ppm + offset_err));
    }
    if (all && hi - lo <= 2 * offset_err) {
        offset_ppm = (k[0].ppm + k[1].ppm + k[2].ppm) / 3;
        offset_known = true;
    }

    // The other direction: the far crystal's 1 Mbaud blast on this ruler
    // reads minus the offset (against(), the far divisor exact), within this
    // end's run error, the offset's, the far statement's and one whole ppm.
    const FarBlast b = far_blast(c, offset_frames);
    const int32_t want = against(b.far, offset_ppm);
    const int32_t tol = run_err_ppm(offset_rate, b.d.frames, 20, here_end_ns_x10) + offset_err +
                        stated_err_ppm(offset_rate, offset_frames, 20) + 1;
    print(serial, "  the far blast on this ruler: ", b.d.frames, " frames, ");
    print_ppm(b.ppm);
    print(serial, "; expected ", want, " within ", tol, crlf);
    bench.verdict("the far 1 Mbaud blast arrives whole, its rate here minus the crystals' offset within the derived "
                  "error",
                  b.up && b.have && b.stated && b.quiet && offset_known && b.d.frames == offset_frames &&
                      b.d.fe == 0u && b.d.ore == 0u && b.d.wrong == 0u && near(b.ppm, want, tol));
    link_release();
}

// =============================================================================
// r - the rate ladder on the bus clock
// =============================================================================

/// The judged rungs, and the two above them run and printed. 250 MHz over
/// 26042, 2170, 271, 250, 125, 50 and 25; then 20 and 16, OVER16's last
/// divisor. AGAINST THE STM32G0 PEER the top rungs are where its lattice,
/// its 64 MHz kernel over a whole n from 8 (RM0444 33.5.7: OVER8 adds no
/// resolution), meets this one: 250 MHz / 82 and 64 MHz / 21 (3.05 Mbaud,
/// 0.04 % apart), 250 MHz / 39 and 64 MHz / 10 (6.4 Mbaud, 0.16 %). Its
/// ceiling is its receiver's: 64 MHz / 8, its divisor's floor - 8 Mbaud,
/// 0.8 % from 250 MHz / 31 - run and printed; the 10 Mbaud past it is
/// not run, a line printed in its place.
constexpr uint32_t judged_rates[] = {9600,
                                     115'200,
                                     921'600,
                                     1'000'000,
                                     2'000'000,
                                     g0_partner ? 3'047'619u : 5'000'000u,
                                     g0_partner ? 6'400'000u : 10'000'000u};
constexpr uint32_t printed_rates[] = {12'500'000, 15'625'000};

uint32_t echo_mismatches(uint32_t n, uint16_t mask) {
    uint32_t bad = 0;
    wait_for_peer_window();
    for (uint32_t i = 0; i < n; ++i) {
        const uint16_t v = static_cast<uint16_t>((0x5Au + i * 37u) & mask);
        if (!wait_until<Ruler>([] { return L::flag(UsartFlag::txfnf); }, 50'000)) {
            ++bad;
            continue;
        }
        L::write_word(v);
        uint16_t got = 0;
        uint32_t st = 0;
        const bool came = wait_until<Ruler>(
            [&] {
                st = L::status();
                return (st & UsartFlag::rxne) != 0u;
            },
            20'000);
        if (came) {
            L::clear_flags(st & UsartClear::receive_errors);   // before the pop
            got = static_cast<uint16_t>(L::read_word() & mask);
        }
        if (!came || got != v || (st & UsartFlag::receive_errors) != 0u) {
            ++bad;
        }
    }
    return bad;
}

/// Release `n` bytes of T's receive ring: true when they were intact as
/// read (a receive engine's consume() answers whether the channel wrote over
/// them while held; an interrupt receiver's ring cannot, and answers nothing).
template <typename T>
bool release_run(uint32_t n) {
    if constexpr (std::is_same_v<decltype(T::consume(n)), bool>) {
        return T::consume(n);
    } else {
        T::consume(n);
        return true;
    }
}

/// `n` frames of the peer's counting blast through a task, read as runs:
/// how many arrived in order.
template <typename T>
uint32_t task_receive(uint32_t n, uint32_t ms) {
    uint32_t got = 0;
    bool broken = false;
    const uint32_t budget = ms * (SysClock::hz / 1000u);
    const uint32_t t0 = Ruler::now();
    while (got < n && !broken && Ruler::now() - t0 < budget) {
        const std::span<const uint8_t> run = T::read_span();
        uint32_t k = 0;
        for (const uint8_t b : run) {
            if (b != static_cast<uint8_t>(got)) {
                broken = true;
                break;
            }
            ++got;
            ++k;
        }
        if (!release_run<T>(k)) {
            broken = true;   // the channel wrote over the run while it was read
        }
    }
    return got;
}

template <typename T>
bool task_leg(uint32_t rate, const char* name, bool judged) {
    link::Params a{};
    a.cfg.rate = rate;
    a.count = 1024;
    a.ms = bound_ms(rate, 1024);
    a.pattern = link::pattern_counting;
    const bool acted = peer_act(Op::blast, a);
    const bool up = acted && task_up<T>(rate);
    // The skip epoch is never cleared (util/stream.hpp's SkippingSource, init()
    // included): what this leg judges is its move during the leg.
    const uint32_t skips0 = up ? T::rx_skips() : 0u;
    const uint32_t got = up ? task_receive<T>(1024, a.ms) : 0u;
    const uint32_t skips = up ? T::rx_skips() - skips0 : 0u;
    const uint8_t ore = up ? T::hw_overruns() : 0u;
    task_down();
    peer_back();
    const bool ok = up && got == 1024u && skips == 0u && ore == 0u;
    if (!ok || !judged) {
        print(serial, "    ", name, ": ", got, " of 1024 in order, skips ", skips, " ORE ", ore, crlf);
    }
    return ok;
}

/// One rung: an echo, this transmitter on the far ruler, the far blast on
/// this ruler, the two task receivers. Printed always, judged when asked.
void rung(uint32_t rate, bool judged) {
    link::Cfg c{};
    c.rate = rate;
    const DutSetup s = *dut_setup(c);
    const int32_t dp = div_ppm(s, rate);
    print(serial, "  ", rate, " baud: BRR ", s.brr, s.over8 ? " (OVER8)" : "", ", the divisor ", dp, " ppm", crlf);
    const char* rl = num(rate);   // the verdicts' label; num() is not called again in this rung
    auto verdict = [judged, rl](const char* what, bool ok) {
        if (judged) {
            judge(rl, what, ok);
        } else if (!ok) {
            print(serial, "    (printed, not judged) ", what, ": NO", crlf);
        }
    };
    // a. An echo of 16 frames.
    {
        link::Params a{};
        a.cfg = c;
        a.count = 16;
        a.ms = bound_ms(rate, 32);
        const bool acted = peer_act(Op::echo, a);
        const bool up = acted && dut_link(c);
        const uint32_t bad = up ? echo_mismatches(16, 0xFFu) : 16u;
        link::Report r{};
        const bool have = peer_report(r, 5);
        verdict(" baud: 16 frames echoed by the far chip, every one equal, the far chip counting 16 clean",
                up && bad == 0u && have && r.count == 16u && r.ferr == 0u && r.perr == 0u && r.ovf == 0u);
    }
    // b. This transmitter timed by the far receiver: the divisor's error
    //    composed with the crystals' offset, within the run's error, the
    //    offset's and one whole ppm.
    {
        const uint32_t n = span_frames(rate);
        const Calib k = calibrate(c, n);
        const int32_t want = compose(dp, offset_ppm);
        const int32_t tol = run_err_ppm(rate, n, 20, far_end_ns_x10) + offset_err + 1;
        print(serial, "    this transmitter on the far ruler, ", n, " frames: ");
        print_ppm(k.ppm);
        print(serial, ", expected ", want, " within ", tol, crlf);
        verdict(" baud: this transmitter's rate on the far ruler is the divisor's and the crystals' offset, within "
                "the run's derived error",
                k.ok && offset_known && near(k.ppm, want, tol));
    }
    // c. The far blast on this ruler: the far divisor's stated error against
    //    the offset, within this end's run error, the offset's, the far
    //    statement's (stated_err_ppm) and one whole ppm.
    {
        const uint32_t n = span_frames(rate);
        const FarBlast b = far_blast(c, n);
        const int32_t want = against(b.far, offset_ppm);
        const int32_t tol =
            run_err_ppm(rate, b.d.frames, 20, here_end_ns_x10) + offset_err + stated_err_ppm(rate, n, 20) + 1;
        print(serial, "    the far blast on this ruler: ", b.d.frames, " of ", n, ", FE ", b.d.fe, " ORE ", b.d.ore,
              " out of order ", b.d.wrong, ", ");
        print_ppm(b.ppm);
        print(serial, ", expected ", want, " within ", tol, crlf);
        verdict(" baud: the far blast arrives whole on the polled receiver, its rate the far divisor's against the "
                "offset within the run's derived error",
                b.up && b.have && b.stated && b.quiet && offset_known && b.d.frames == n && b.d.fe == 0u &&
                    b.d.ore == 0u && b.d.wrong == 0u && near(b.ppm, want, tol));
    }
    // d. The two task receivers.
    const bool irq = task_leg<LinkIrq>(rate, "the interrupt receiver", judged);
    verdict(" baud: 1024 frames whole through the interrupt receiver", irq);
    const bool dma = task_leg<LinkDma>(rate, "the receive engine", judged);
    verdict(" baud: 1024 frames whole through the receive engine", dma);
}

// X - letter r's 9600 rung, legs b and c, twenty times each (outside
// both all-keys). A receiver's stamp is now and then late by some seven
// sixteenths of a bit (letter E; usart_link.hpp's robust_span); at 9600
// that is some 110 ppm on the 0.4 s span, so this rung is where it shows.
// Each run's verdict figure is printed with this end's plain first-to-last
// figure, frames 1 and 2 apart and the last two apart in sixteenths of a
// bit off the mean, and the last flush to frame 1 - a far blast whose
// first frame began before this end's flush reads a lead under one frame
// (1.04 ms). The count of legs outside the bound closes it; its verdict is
// that count at zero.
void tX_first_frame() {
    if (!need_peer() || !offset_ready()) {
        bench.verdict("the peer and the crystals' offset", false);
        link_release();
        return;
    }
    link::Cfg c{};
    c.rate = 9600;
    const DutSetup s = *dut_setup(c);
    const int32_t dp = div_ppm(s, c.rate);
    const uint32_t n = span_frames(c.rate);
    const uint16_t half = link::frame_half_bits(c.bits, c.parity, c.stop);
    uint32_t red_b = 0, red_c = 0;
    for (uint32_t i = 0; i < 20u; ++i) {
        const Calib k = calibrate(c, n);
        const int32_t want_b = compose(dp, offset_ppm);
        const int32_t tol_b = run_err_ppm(c.rate, n, 20, far_end_ns_x10) + offset_err + 1;
        const bool red = !(k.ok && near(k.ppm, want_b, tol_b));
        red_b += red ? 1u : 0u;
        print(serial, "  X b ", i, red ? " OUT" : " in", " ppm ", k.ppm, " want ", want_b, " tol ", tol_b, crlf);
        const FarBlast b = far_blast(c, n);
        const int32_t want_c = against(b.far, offset_ppm);
        const int32_t tol_c =
            run_err_ppm(c.rate, b.d.frames, 20, here_end_ns_x10) + offset_err + stated_err_ppm(c.rate, n, 20) + 1;
        const bool red2 = !(b.up && b.have && b.stated && b.d.frames == n && b.d.wrong == 0u &&
                            near(b.ppm, want_c, tol_c));
        red_c += red2 ? 1u : 0u;
        const int32_t plain = here_ppm(b.d.plain, c.rate, half, b.d.frames);
        // The mean frame in cycles x 16, and each interval's distance from
        // it in sixteenths of a bit (a bit at 9600 is 26042 cycles).
        const int64_t mean16 = b.d.frames >= 2u ? static_cast<int64_t>(b.d.plain) * 16 / (b.d.frames - 1u) : 0;
        const int32_t o12 = static_cast<int32_t>((static_cast<int64_t>(b.d.d12) * 16 - mean16) / 26042);
        const int32_t olast = static_cast<int32_t>((static_cast<int64_t>(b.d.dlast) * 16 - mean16) / 26042);
        print(serial, "  X c ", i, red2 ? " OUT" : " in", " ppm ", b.ppm, " want ", want_c, " tol ", tol_c,
              " plain ", plain, " d12 ", o12, "/16 dlast ", olast, "/16 lead_us ", b.d.lead / 250u,
              b.quiet ? "" : " NOISY", crlf);
    }
    print(serial, "  X outside the bound: b ", red_b, " of 20, c ", red_c, " of 20", crlf);
    bench.verdict("the 9600 rung's legs b and c, twenty each, every one within its derived bound",
                  red_b == 0u && red_c == 0u);
    link_release();
}

// =============================================================================
// E - where a late stamp comes from: the start bit's falling edge on the
//     receive pad against the receiver's report (outside both all-keys;
//     some twenty-five minutes, no verdict)
// =============================================================================
//
// A receiver's stamp of a frame is now and then some seven sixteenths of
// a bit late (usart_link.hpp's robust_span). Either the frame is late on
// the wire - the far transmitter left a gap - or the receiver reported a
// frame that arrived on time, late. This letter tells the two apart. The
// far peer blasts frames back to back; one polled loop reads PA3's input
// register - the pad is sampled into IDR in its alternate function too,
// every AHB cycle (RM0481 13.3.10) - and USART2's ISR, and stamps each on
// the cycle counter: a START EDGE when the pad reads low after high and at least nine
// and a half bits after the last start edge (inside a frame the data's own
// falls come earlier; past the stop bit's middle the next fall is the next
// start bit), the report when RXFNE (RXNE with the FIFO off) is set, with
// the word it reports. Edge to edge is the wire's frame time; edge to
// report the receiver's own delay. Each stamp trails its event by at most
// one turn of the loop, twelve instructions and two peripheral loads in the
// listing (some 30 cycles at 250 MHz, 0.12 us; a sixteenth of a bit is 6.5
// us at 9600, 0.54 us at 115200). No interrupt runs here.
//
// THE RATIO IS MEASURED, NOT ASSUMED. Whether a receiver defers a report
// hangs on how its bit compares with the sender's, and a divisor computed
// for a nominal rate leaves that ratio to the two clocks' errors. So each
// leg opens with one blast stamped at the link's divisor, takes the
// sender's bit as the mean of its start edges' intervals over the frame's
// bits - on a counter clocked with this USART's kernel, so in kernel
// cycles - and sets this receiver's divisor to that bit times (1 + the
// leg's ratio), at the leg's oversampling (RM0481 56.5.8);
// it then prints the ratio as measured over all its frames, the divisor's
// quantization included.
//
// The legs, 8N1 counting unless named: at 9600, 100 000 frames each with
// this receiver's bit at the sender's, then a thousandth and three
// thousandths longer (a slower receiver), then shorter; at a thousandth
// longer, 20 000 frames each: every frame 0xFF; the sender alone at two
// stop bits (an idle bit on the wire); this receiver alone at two; the
// FIFO off; the oversampling the link did not choose, there and at three
// thousandths; then 4800, 19200 and 115200 at a thousandth longer.
//
// Per leg, every count over EVERY paired frame (the "L" lines a sample of
// twenty): edge to report in sixteenths of a bit, apart for the words
// whose last data bit is 0 and 1, and in 64ths of this receiver's bit;
// edge to edge in sixteenths; a frame is LATE when its delay passes ten
// of this receiver's bits by three sixteenths or more (it reports on time
// at the end of its tenth, the stop bit's), LATE ON THE WIRE when its
// interval is off the frame by more than an eighth of a bit and two turns
// of the loop. For the late reports: where each falls after the NEXT start
// edge (64ths of a bit, and the extremes in hundredths of a sixteenth),
// how many fall before it or have no next edge stamped (a chunk's last
// frame), the frames between two late reports, and how many windows of
// three consecutive frames hold two or three late reports - what a median
// of three stamps carries.

/// The letter's buffers: a chunk of frames stamped raw, read after the
/// chunk.
constexpr uint32_t edge_chunk = 2000u;
uint32_t edge_at[edge_chunk + 8u];
uint32_t report_at[edge_chunk];
uint8_t word_at[edge_chunk];

struct EdgeChunk {
    uint32_t edges = 0, reports = 0;
    uint8_t fe = 0, ne = 0, ore = 0;
    bool timed_out = false;
};

/// THE LOOP: the pad, the stopwatch, the status; a start edge adds the
/// guard's subtraction and a store, a report two stores, the RDR load and
/// the count. `guard` is nine and a half bits in cycles.
[[gnu::noinline]] EdgeChunk edge_collect(uint32_t n, uint32_t budget, uint32_t guard) {
    EdgeChunk k{};
    USART_TypeDef& u = L::regs();
    const volatile uint32_t& cnt = DWT->CYCCNT;
    const volatile uint32_t& idr = GPIOA->IDR;
    constexpr uint32_t bit = 1u << 3;
    uint32_t high = idr & bit;
    uint32_t ne = 0, nr = 0;
    const uint32_t t0 = cnt;
    uint32_t last = t0 - guard;
    while (nr < n) {
        const uint32_t level = idr & bit;
        const uint32_t now = cnt;
        if (level != high) {
            high = level;
            if (level == 0u && now - last >= guard && ne < edge_chunk + 8u) {
                edge_at[ne++] = now;
                last = now;
            }
        }
        const uint32_t st = u.ISR;
        if ((st & UsartFlag::rxne) != 0u) {
            report_at[nr] = cnt;
            if ((st & UsartFlag::receive_errors) != 0u) [[unlikely]] {
                u.ICR = st & UsartClear::receive_errors;
                if ((st & UsartFlag::fe) != 0u && k.fe < 255u) ++k.fe;
                if ((st & UsartFlag::ne) != 0u && k.ne < 255u) ++k.ne;
                if ((st & UsartFlag::ore) != 0u && k.ore < 255u) ++k.ore;
            }
            word_at[nr] = static_cast<uint8_t>(u.RDR);
            ++nr;
            continue;
        }
        if (now - t0 >= budget) {
            k.timed_out = true;
            break;
        }
    }
    k.edges = ne;
    k.reports = nr;
    return k;
}

/// One leg's tallies, across its chunks (static: some 5 KB). Every count
/// is over EVERY paired frame of the leg; the "L" lines are a sample.
struct EdgeTally {
    uint32_t delay[2][256];   ///< edge to report, sixteenths of a bit, by the word's last data bit
    uint32_t fine[128];       ///< edge to report, 64ths of THIS receiver's bit, from 9.5 bits
    uint32_t interval[256];   ///< edge to edge, sixteenths of a bit
    uint32_t next[64];        ///< a late report past the NEXT start edge, 64ths of a bit
    uint32_t gap[128];        ///< frames from one late report to the next in a chunk (from 64: 64 a bin)
    uint64_t isum;            ///< the edge-to-edge intervals' sum, cycles
    uint32_t icount;
    uint32_t frames, unpaired, chunks_short, errors;
    uint32_t late_rx, late_wire, late_both;
    uint32_t late_after_next;   ///< a late report past the next start edge
    uint32_t late_before_next;  ///< a late report still before the next start edge
    uint32_t late_no_next;      ///< a late report with no next start edge stamped
    uint32_t late_last;         ///< the chunk's last frame reported late
    uint32_t triples, triples_two;   ///< three consecutive paired frames; two or three of them late
    uint32_t printed;
    uint32_t dmin, dmax;      ///< the on-time delays' extremes, cycles
    uint32_t nmin, nmax;      ///< a late report past the next start edge: the extremes, cycles
};
EdgeTally edge_tally;

/// Cycles as sixteenths of a bit at `rate`, clamped to a byte.
uint32_t sixteenths(uint32_t cycles, uint32_t rate) {
    const uint64_t s = (uint64_t{cycles} * 16u * rate) / SysClock::hz;
    return s > 255u ? 255u : static_cast<uint32_t>(s);
}

/// Cycles in 64ths of this receiver's bit, `rx_q` that bit in sixteenths
/// of a cycle.
uint32_t sixty_fourths(uint32_t cycles, uint32_t rx_q) {
    return static_cast<uint32_t>((uint64_t{cycles} * 1024u) / rx_q);
}

/// Cycles printed as sixteenths of this receiver's bit, two decimals.
void print_sixteenths(uint32_t cycles, uint32_t rx_q) {
    const uint32_t h = static_cast<uint32_t>((uint64_t{cycles} * 25'600u) / rx_q);
    print(serial, h / 100u, ".", (h % 100u) / 10u, h % 10u);
}

/// One chunk read: each report paired with the start edge ten bits (8 to
/// 11) before it, every frame tallied, the first late ones printed. A far
/// frame is `frame_bits` long; this receiver's bit is `rx_q` sixteenths of
/// a cycle.
void edge_read(EdgeTally& t, const EdgeChunk& k, uint32_t rate, uint32_t frame_bits, uint32_t chunk, uint32_t rx_q) {
    uint32_t off = 0;
    while (off < k.edges && off < 4u) {
        const uint32_t dc = report_at[0] - edge_at[off];
        const uint32_t d = sixteenths(dc, rate);
        if (dc < 0x8000'0000u && d >= 128u && d < 176u) {
            break;
        }
        ++off;
    }
    uint16_t local[256] = {};
    for (uint32_t j = 0; j + off < k.edges && j < k.reports; ++j) {
        ++local[sixteenths(report_at[j] - edge_at[j + off], rate)];
    }
    uint32_t mode = 1;
    for (uint32_t b = 1; b < 256u; ++b) {
        if (local[b] > local[mode]) mode = b;
    }
    const uint32_t bit_cycles = SysClock::hz / rate;
    const uint32_t frame_cycles = static_cast<uint32_t>((uint64_t{frame_bits} * SysClock::hz) / rate);
    const uint32_t wire_slack = bit_cycles / 8u + 64u;   // an eighth of a bit and two turns of the loop
    uint32_t last_late = 0xFFFF'FFFFu;
    uint32_t run = 0;
    bool late1 = false, late2 = false;   // the two paired frames before this one
    for (uint32_t j = 0; j < k.reports; ++j) {
        const uint32_t dc = j + off < k.edges ? report_at[j] - edge_at[j + off] : 0u;
        const uint32_t d = sixteenths(dc, rate);
        if (j + off >= k.edges || d < 128u || d >= 176u) {
            ++t.unpaired;
            run = 0;
            continue;
        }
        ++t.frames;
        ++t.delay[word_at[j] >> 7][d];
        const uint32_t f = sixty_fourths(dc, rx_q);
        ++t.fine[f < 608u ? 0u : f - 608u > 127u ? 127u : f - 608u];
        // LATE: three sixteenths of this receiver's bit or more past the
        // end of its tenth bit, where it reports a character on time.
        const bool late_rx = f >= 640u + 12u;
        if (!late_rx) {
            t.dmin = dc < t.dmin ? dc : t.dmin;
            t.dmax = dc > t.dmax ? dc : t.dmax;
        }
        const uint32_t before = j + off >= 1u ? edge_at[j + off] - edge_at[j + off - 1u] : 0u;
        const uint32_t after = j + off + 1u < k.edges ? edge_at[j + off + 1u] - edge_at[j + off] : 0u;
        if (before != 0u) {
            ++t.interval[sixteenths(before, rate)];
            t.isum += before;
            ++t.icount;
        }
        const uint32_t off_wire = before > frame_cycles ? before - frame_cycles : frame_cycles - before;
        const bool late_wire = before != 0u && off_wire > wire_slack;
        ++run;
        if (run >= 3u) {
            ++t.triples;
            if (static_cast<uint32_t>(late_rx) + static_cast<uint32_t>(late1) + static_cast<uint32_t>(late2) >= 2u) {
                ++t.triples_two;
            }
        }
        late2 = late1;
        late1 = late_rx;
        if (late_rx) {
            if (last_late != 0xFFFF'FFFFu) {
                const uint32_t g = j - last_late;
                ++t.gap[g < 64u ? g : 64u + (g / 64u > 63u ? 63u : g / 64u)];
            }
            last_late = j;
            if (j + 1u == k.reports) ++t.late_last;
            if (j + off + 1u >= k.edges) {
                ++t.late_no_next;
            } else if (report_at[j] - edge_at[j + off + 1u] < 0x8000'0000u) {
                const uint32_t nc = report_at[j] - edge_at[j + off + 1u];
                const uint32_t n = sixty_fourths(nc, rx_q);
                ++t.next[n > 63u ? 63u : n];
                ++t.late_after_next;
                t.nmin = nc < t.nmin ? nc : t.nmin;
                t.nmax = nc > t.nmax ? nc : t.nmax;
            } else {
                ++t.late_before_next;
            }
        }
        if (!late_rx && !late_wire) {
            continue;
        }
        if (late_rx && late_wire) ++t.late_both;
        else if (late_rx) ++t.late_rx;
        else ++t.late_wire;
        if (t.printed < 20u) {
            ++t.printed;
            print(serial, "    L ", chunk, " ", j, late_rx ? " RX" : "", late_wire ? " WIRE" : "", " d ", d, "/16 (",
                  dc, " c, mode ", mode, ") iv ", before, " ", after, " c, bit ", bit_cycles, " c, w ",
                  word_at[j], " prev ", j != 0u ? word_at[j - 1u] : 0u, " t ",
                  (report_at[j] - report_at[0]) / (SysClock::hz / 1'000'000u), " us", crlf);
        }
    }
    t.errors += k.fe + k.ne + k.ore;
    if (k.timed_out || k.reports != edge_chunk) {
        ++t.chunks_short;
    }
}

/// A histogram's non-empty bins, `base` added to each bin's number.
template <size_t N>
void edge_print(const char* what, const uint32_t (&h)[N], uint32_t base = 0) {
    print(serial, "  ", what, ":");
    for (uint32_t b = 0; b < N; ++b) {
        if (h[b] != 0u) {
            print(serial, " ", b + base, ":", h[b]);
        }
    }
    print(serial, crlf);
}

/// One leg of the letter.
struct EdgeLeg {
    uint32_t rate;
    uint32_t chunks;
    int32_t ppm;              ///< this receiver's bit against the sender's MEASURED bit: + longer (slower), - shorter
    uint8_t far_stop = 1;     ///< the sender's stop bits
    uint8_t near_stop = 1;    ///< this receiver's
    bool fifo = true;
    uint8_t pattern = link::pattern_counting;
    bool other = false;       ///< the oversampling the link did NOT choose
};

/// One blast of edge_chunk frames into this receiver, stamped; `brr` 0
/// leaves dut_link()'s divisor, else it is written at `eight`.
EdgeChunk edge_blast(const EdgeLeg& g, uint16_t brr, bool eight, bool& ok) {
    link::Cfg far{};
    far.rate = g.rate;
    far.stop = g.far_stop;
    link::Cfg near = far;
    near.stop = g.near_stop;
    const uint32_t frame_ms = (edge_chunk * (9u + g.far_stop) * 1000u) / g.rate;
    link::Params a{};
    a.cfg = far;
    a.count = static_cast<uint16_t>(edge_chunk);
    a.ms = static_cast<uint16_t>(2u * frame_ms + 200u);
    a.value = g.pattern == link::pattern_fixed ? 0xFFu : 0u;
    a.pattern = g.pattern;
    (void)drain_console();
    const bool acted = peer_act(Op::blast, a);
    Extra x{};
    x.fifo = g.fifo;
    bool up = acted && dut_link(near, x);
    if (up && brr != 0u) {
        // CR1.OVER8 and BRR are UE-protected (56.8.1); the FIFO is dut_link()'s.
        L::enable(false);
        up = L::oversampling(eight);
        L::set_brr(brr);
        L::enable(true);
        rx_flush();
    }
    const uint32_t guard = static_cast<uint32_t>((uint64_t{19u} * SysClock::hz) / (2u * g.rate));
    const EdgeChunk k =
        up ? edge_collect(edge_chunk, (2u * frame_ms + 100u) * (SysClock::hz / 1000u), guard) : EdgeChunk{};
    link::Report r{};
    const bool have = peer_report(r, 0);
    ok = up && have && r.count == edge_chunk;
    return k;
}

/// The far sender's bit in sixteenths of a cycle - the cycle counter and
/// USART2's kernel both run at 250 MHz from one PLL, so the figure is in
/// this receiver's kernel cycles: one blast at the link's divisor, the mean of its start edges'
/// intervals over the frame's bits. 0 if no interval was read.
uint32_t edge_sender_q(const EdgeLeg& g) {
    bool ok = false;
    const EdgeChunk k = edge_blast(g, 0, false, ok);
    const uint32_t bits = 9u + g.far_stop;
    const uint32_t nominal = static_cast<uint32_t>((uint64_t{bits} * SysClock::hz) / g.rate);
    uint64_t sum = 0;
    uint32_t n = 0;
    for (uint32_t j = 1; j < k.edges; ++j) {
        const uint32_t iv = edge_at[j] - edge_at[j - 1u];
        if (iv > nominal - nominal / 16u && iv < nominal + nominal / 16u) {
            sum += iv;
            ++n;
        }
    }
    return n == 0u ? 0u : static_cast<uint32_t>((sum * 16u) / (uint64_t{n} * bits));
}

/// The divisor that gives this receiver a bit of `q` sixteenths of a kernel
/// cycle (56.5.8: OVER16, the bit is USARTDIV cycles and BRR = USARTDIV;
/// OVER8, the bit is USARTDIV / 2 and BRR[2:0] = USARTDIV[3:0] >> 1).
uint16_t edge_brr(uint32_t q, bool eight) {
    if (!eight) {
        return static_cast<uint16_t>((q + 8u) / 16u);
    }
    const uint32_t div = (q + 4u) / 8u;
    return static_cast<uint16_t>((div & ~0xFu) | ((div & 0xFu) >> 1));
}

/// This receiver's bit in sixteenths of a kernel cycle, from its divisor.
uint32_t edge_rx_q(uint16_t brr, bool eight) {
    if (!eight) {
        return uint32_t{brr} * 16u;
    }
    return ((uint32_t{brr} & ~0xFu) | ((uint32_t{brr} & 0x7u) << 1)) * 8u;
}

/// One leg: the sender's bit measured, this receiver's divisor set from it,
/// `chunks` blasts tallied, the figures printed.
void edge_rate(const EdgeLeg& g) {
    EdgeTally& t = edge_tally;
    t = EdgeTally{};
    t.dmin = 0xFFFF'FFFFu;
    t.nmin = 0xFFFF'FFFFu;
    const uint32_t sender_q = edge_sender_q(g);
    const bool eight = L::oversampling() != g.other;
    const uint32_t want =
        static_cast<uint32_t>((uint64_t{sender_q} * static_cast<uint32_t>(1'000'000 + g.ppm)) / 1'000'000u);
    const uint16_t brr = sender_q == 0u ? 0u : edge_brr(want, eight);
    const uint32_t rx_q = edge_rx_q(brr, eight);
    const uint32_t frame_bits = 9u + g.far_stop;
    print(serial, "  ", g.rate, " baud, the sender 8N", g.far_stop, ", this receiver 8N", g.near_stop, ", FIFO ",
          g.fifo ? "on" : "off", ", oversampling by ", eight ? "8" : "16", g.other ? " (not the link's)" : " (the link's)", ", ",
          g.chunks, " x ", edge_chunk, " frames ", g.pattern == link::pattern_fixed ? "of 0xFF" : "counting",
          "; this receiver's bit asked ", g.ppm, " ppm against the sender's measured one, BRR ", brr, crlf);
    if (brr == 0u) {
        print(serial, "    the sender's bit was not measured: leg skipped", crlf);
        return;
    }
    for (uint32_t ch = 0; ch < g.chunks; ++ch) {
        bool ok = false;
        const EdgeChunk k = edge_blast(g, brr, eight, ok);
        if (!ok) {
            print(serial, "    chunk ", ch, " not whole: ", k.reports, " reports", crlf);
        }
        if (k.reports != 0u) {
            edge_read(t, k, g.rate, frame_bits, ch, rx_q);
        }
    }
    edge_print("edge to report, last data bit 0 (sixteenths: count)", t.delay[0]);
    edge_print("edge to report, last data bit 1 (sixteenths: count)", t.delay[1]);
    edge_print("edge to report (64ths of this receiver's bit: count)", t.fine, 608u);
    edge_print("edge to edge (sixteenths: count)", t.interval);
    const int64_t ratio = t.isum == 0u ? 0
                                       : static_cast<int64_t>((uint64_t{rx_q} * frame_bits * t.icount * 1'000'000u) /
                                                              (16u * t.isum)) -
                                             1'000'000;
    print(serial, "  this receiver's bit against the sender's, measured over ", t.icount, " intervals: ",
          ratio >= 0 ? "+" : "", static_cast<int32_t>(ratio), " ppm (asked ", g.ppm, ")", crlf);
    print(serial, "  ", t.frames, " frames paired, ", t.unpaired, " unpaired, ", t.chunks_short, " chunks short, ",
          t.errors, " errors; the on-time delay ");
    print_sixteenths(t.dmin, rx_q);
    print(serial, "..");
    print_sixteenths(t.dmax, rx_q);
    print(serial, " sixteenths", crlf);
    print(serial, "  late: receiver only ", t.late_rx, ", wire only ", t.late_wire, ", both ", t.late_both, crlf);
    print(serial, "  late reports: ", t.late_after_next, " past the next start edge, ", t.late_before_next,
          " before it, ", t.late_no_next, " with none stamped; the chunk's last frame late ", t.late_last, crlf);
    if (t.late_after_next != 0u) {
        edge_print("late report after the next start edge (64ths of a bit: count)", t.next);
        print(serial, "  late report after the next start edge: ");
        print_sixteenths(t.nmin, rx_q);
        print(serial, "..");
        print_sixteenths(t.nmax, rx_q);
        print(serial, " sixteenths", crlf);
    }
    print(serial, "  frames between two late reports (from 64: the bin's first count / 64 + 64):");
    for (uint32_t b = 0; b < 128u; ++b) {
        if (t.gap[b] != 0u) {
            print(serial, " ", b < 64u ? b : (b - 64u) * 64u, b < 64u ? "" : "+", ":", t.gap[b]);
        }
    }
    print(serial, crlf);
    print(serial, "  three consecutive frames with two or three late: ", t.triples_two, " of ", t.triples, crlf);
}

void tE_edges() {
    bench.figures_only("figures for a person to read: no bound judges them");
    if (!need_peer()) {
        link_release();
        return;
    }
    constexpr uint8_t fixed = link::pattern_fixed;
    constexpr uint8_t counting = link::pattern_counting;
    edge_rate({9600, 50, 0});
    edge_rate({9600, 50, 1000});
    edge_rate({9600, 50, 3000});
    edge_rate({9600, 50, -1000});
    edge_rate({9600, 50, -3000});
    edge_rate({9600, 10, 1000, 1, 1, true, fixed});
    edge_rate({9600, 10, 1000, 2, 1});
    edge_rate({9600, 10, 1000, 1, 2});
    edge_rate({9600, 10, 1000, 1, 1, false});
    edge_rate({9600, 10, 1000, 1, 1, true, counting, true});
    edge_rate({9600, 10, 3000, 1, 1, true, counting, true});
    edge_rate({4800, 10, 1000});
    edge_rate({19'200, 20, 1000});
    edge_rate({115'200, 20, 1000});
    link_release();
}

void tr_rates() {
    if (!need_peer()) {
        link_release();
        return;
    }
    // Measured at every entry (0.4 s): the verdicts below hold the ladder to
    // a few ppm, which an offset taken minutes earlier, the crystals
    // wandering since, would not carry.
    offset_known = false;
    const bool off = offset_ready();
    print(serial, "  the crystals' offset, measured now: ", offset_ppm, " ppm",
          off ? "" : " (NOT MEASURED: the rate verdicts fail)", crlf);
    for (const uint32_t rate : judged_rates) {
        rung(rate, true);
    }
    if constexpr (g0_partner) {
        rung(8'000'000, false);
        print(serial, "  10000000 baud and up: past the STM32G0 peer's ceiling (64 MHz / 8), not run", crlf);
    } else {
        for (const uint32_t rate : printed_rates) {
            rung(rate, false);
        }
    }
    link_release();
}

// =============================================================================
// k - the other kernel clocks, timed by the far crystal
// =============================================================================

/// THE LSE LEGS' LENGTH. Two seconds of frames against an STM32H5 peer
/// (its cycle counter has no window to leave). The STM32G0 peer converts a
/// span at its core's rate over the span's own window, walked back from the
/// conversion through its tracker's ring: 8192 captures of eight LSE
/// periods less the walk's guard and one, 8183 x 244.14 us = 1.9978 s
/// (stm32g0/lse_tracker.hpp, `most`), and
/// a span longer than that falls back to the rate before the action, the
/// HSI16's wander left in it (measured: the 600 baud leg's 119 frame times,
/// 1.9962 s, read -186 to +185 ppm over nine runs). So against it each leg
/// keeps its span under 1.94 s: 235 frame times at 1214 baud (BRR 27) and
/// 115 at 596 (BRR 55), 1.936 and 1.929 s. The runs' errors widen by the
/// ratio, 239/235 and 119/115 (some 2 and 3 %).
constexpr uint32_t lse_frames_1200 = g0_partner ? 236u : 240u;
constexpr uint32_t lse_frames_600 = g0_partner ? 116u : 120u;
static_assert(!g0_partner || ((lse_frames_1200 - 1u) * 10u * 1'000'000ull / 1214u < 1'940'000u &&
                               (lse_frames_600 - 1u) * 10u * 1'000'000ull / 596u < 1'940'000u),
              "each LSE leg's span under 1.94 s, inside the STM32G0 peer's 1.9978 s walk");

struct KernelLeg {
    const char* name;
    UsartClock kernel;
    uint32_t hz;
    uint32_t rate;
    uint32_t frames;
    int32_t accuracy_ppm;   ///< the oscillator's bound against nominal
};

/// The peer's divisor at `rate`, its rule (usart_peer.cpp, setup_of()):
/// OVER16 through the smallest prescaler whose divisor fits 16 bits, against
/// the rate, in ppm.
int32_t peer_divisor_ppm(uint32_t rate) {
    if constexpr (g0_partner) {
        // The STM32G0 peer divides its MEASURED kernel (its HSI16 through the
        // PLL, a few tenths of a per cent off 64 MHz) by the nearest whole n,
        // through the smallest prescaler whose n fits 16 bits (its
        // rate_setup()): its error is half a step at most, 1 / (2n), with n
        // read off the nominal 64 MHz less 1 % for the HSI16's trim.
        constexpr uint32_t g0_hz = 63'360'000;
        for (uint8_t code = 0; code <= static_cast<uint8_t>(UsartPrescaler::div256); ++code) {
            const uint32_t div = usart_prescaler_divisor(static_cast<UsartPrescaler>(code));
            const uint32_t n = g0_hz / div / rate;
            if (n <= 0xFFFFu) {
                return static_cast<int32_t>((1'000'000u + 2u * n - 1u) / (2u * (n == 0u ? 1u : n)));
            }
        }
        return 0;
    }
    for (uint8_t code = 0; code <= static_cast<uint8_t>(UsartPrescaler::div256); ++code) {
        const uint32_t div = usart_prescaler_divisor(static_cast<UsartPrescaler>(code));
        if (const std::optional<uint16_t> b = usart_brr(pclk_hz / div, rate)) {
            return link::rate_error_ppm(pclk_hz, uint64_t{div} * *b, rate);
        }
    }
    return 0;
}

/// What a kernel leg read: the oscillator against the far crystal, and the
/// error the figure carries.
struct KernelRead {
    std::optional<int32_t> osc;
    int32_t err = 0;
};

/// One leg: this transmitter on `leg.kernel` at the rate its divisor gives
/// for `leg.rate` on the nominal kernel, to the nearest baud - the rate the
/// peer's receiver is asked for, so the two ends part by little more than
/// the oscillator's own error. Answers the oscillator's error against the
/// far crystal, the divisor taken out, and the figure's error:
///  - the run's (run_err_ppm);
///  - THE TWO ENDS' PARTING: measured on both boards, a rate figure taken
///    while the sender and the far receiver part by m reads m / (frames - 1)
///    away from the truth - one frame's worth of the parting over the span
///    (the LSE at 600 baud, m = -7036 ppm over 120 frames: 59 predicted, 56
///    read; at 1200, +11358 ppm over 240: 48 predicted, 46 to 98 read, a
///    sample's spread beside it). The cause inside the receiver is not
///    located; the term is charged here, rounded up, with m bounded by the
///    divisor's error at the asked rate, the peer's and the oscillator's
///    accuracy;
///  - one whole ppm for the figure.
KernelRead kernel_leg(const KernelLeg& leg) {
    KernelRead out{};
    link::Cfg c{};
    c.rate = leg.rate;
    const std::optional<DutSetup> s0 = dut_setup(c, leg.hz);
    if (!s0) {
        return out;
    }
    // The divisor's rate on the nominal kernel, to the nearest baud; the same
    // divisor answers it (the rate is within half a baud of kernel / BRR).
    const uint32_t ask = static_cast<uint32_t>((s0->num + s0->den / 2u) / s0->den);
    c.rate = ask;
    const std::optional<DutSetup> s = dut_setup(c, leg.hz);
    if (!s) {
        return out;
    }
    const Extra x{.kernel = leg.kernel, .ker_hz = leg.hz};
    const Calib k = calibrate(c, leg.frames, x);
    const int32_t dp = div_ppm(*s, ask);
    const int32_t pp = peer_divisor_ppm(ask);
    const uint32_t parting = static_cast<uint32_t>((dp < 0 ? -dp : dp) + (pp < 0 ? -pp : pp)) +
                             static_cast<uint32_t>(leg.accuracy_ppm);
    out.err = run_err_ppm(ask, leg.frames, 20, far_end_ns_x10) +
              static_cast<int32_t>((parting + leg.frames - 2u) / (leg.frames - 1u)) + 1;
    const int32_t osc = against(k.ppm, dp);
    print(serial, "  ", leg.name, " for ", leg.rate, " baud: BRR ", s->brr, ", ", ask, " baud asked of both ends (the "
          "divisor ", dp, " ppm, the peer's ", pp, "): the far ruler reads ", k.ppm, " ppm, the oscillator ");
    print_ppm(osc);
    print(serial, " against the far crystal (", against(osc, offset_ppm), " against this board's), within ", out.err,
          crlf);
    if (k.ok) {
        out.osc = osc;
    }
    return out;
}

void tk_kernels() {
    if (!need_peer()) {
        link_release();
        return;
    }
    // The offset only converts the printed figures to this board's crystal;
    // no verdict here rests on it.
    (void)offset_ready();
    // A USART's kernel request starts no oscillator in Run mode
    // (docs/stm32h5/usart.md): each is started here, and the HSI and the
    // CSI put back as found. The LSE is left running - it takes two seconds
    // to start, and no letter here minds it.
    const bool hsi_was = Rcc::hsi_ready();
    Rcc::hsi_enable(true);
    const bool hsi = wait_until<Ruler>([] { return Rcc::hsi_ready(); }, 10'000);
    const bool csi_was = Rcc::csi_ready();
    Rcc::csi_enable(true);
    const bool csi = wait_until<Ruler>([] { return Rcc::csi_ready(); }, 10'000);
    // The LSE as another letter or suite left it running, at whatever drive,
    // or started here: DS14258's tSU(LSE) is 2 s typical; three allowed.
    const bool lse = Rcc::lse_ready() || (Rcc::lse_enable(LseDrive::medium_high) &&
                                          wait_until<Ruler>([] { return Rcc::lse_ready(); }, 3'000'000));
    constexpr uint32_t hsi_hz = usart_kernel_clock_hz<SysClock>(UsartClock::hsi);
    static_assert(hsi_hz == 32'000'000u, "under PLL1 the clock task leaves HSIDIV at 32 MHz (usart.md)");
    // DS14258 table 45: the HSI within 1.6 % over -20..105 C and the supply;
    // table 46: the CSI within 5.6 % over 0..85 C; the LSE crystal 50 ppm,
    // the far crystal's 50 beside it.
    const KernelLeg legs[] = {
        {"the HSI (32 MHz)", UsartClock::hsi, hsi_hz, 115'200, span_frames(115'200), 16'000 + 50},
        {"the HSI (32 MHz)", UsartClock::hsi, hsi_hz, 1'000'000, span_frames(1'000'000), 16'000 + 50},
        {"the CSI (4 MHz)", UsartClock::csi, csi_hz, 9600, span_frames(9600), 56'000 + 50},
        {"the CSI (4 MHz)", UsartClock::csi, csi_hz, 115'200, span_frames(115'200), 56'000 + 50},
    };
    for (const KernelLeg& leg : legs) {
        if ((leg.kernel == UsartClock::csi && !csi) || (leg.kernel == UsartClock::hsi && !hsi)) {
            bench.verdict(leg.name, " started for its leg", false);
            continue;
        }
        const KernelRead kr = kernel_leg(leg);
        const std::optional<int32_t> osc = kr.osc;
        const int32_t tol = leg.accuracy_ppm + kr.err;
        bench.verdict(leg.name, " carries this transmitter to the far receiver whole, its rate within the "
                                "oscillator's data-sheet accuracy",
                      osc.has_value() && near(*osc, 0, tol));
    }
    // The LSE at two rates, some two seconds of frames each (lse_frames_1200):
    // its error against
    // the far crystal within the two crystals' 100 ppm, and the two rates
    // agreeing within their runs' errors - one crystal under both divisors.
    if (!lse) {
        bench.verdict("the LSE crystal started (3 s) for its legs", false);
    } else {
        const KernelLeg l1{"the LSE (32768 Hz)", UsartClock::lse, 32'768, 1200, lse_frames_1200, 100};
        const KernelLeg l2{"the LSE (32768 Hz)", UsartClock::lse, 32'768, 600, lse_frames_600, 100};
        const KernelRead ra = kernel_leg(l1);
        const KernelRead rb = kernel_leg(l2);
        const std::optional<int32_t> a = ra.osc;
        const std::optional<int32_t> b = rb.osc;
        bench.verdict("the LSE at 1200 and 600 baud: its rate on the far ruler within the two crystals' 100 ppm",
                      a.has_value() && b.has_value() && near(*a, 0, 100 + ra.err) && near(*b, 0, 100 + rb.err));
        bench.verdict("and the two rates read one crystal, within the two runs' errors",
                      a.has_value() && b.has_value() && near(*a, *b, ra.err + rb.err));
    }
    link_release();
    Rcc::csi_enable(csi_was);
    if (!hsi_was) {
        Rcc::hsi_enable(false);
    }
}

// =============================================================================
// f - the frame matrix
// =============================================================================

struct Fmt {
    uint8_t bits;
    uint8_t parity;
    uint8_t stop;
    const char* name;
};

constexpr Fmt formats[] = {
    {8, 0, 1, "8N1"},  {8, 1, 1, "8E1"},  {8, 2, 1, "8O1"},  {7, 0, 1, "7N1"},  {7, 1, 1, "7E1"},
    {7, 2, 1, "7O1"},  {6, 1, 1, "6E1"},  {link::bits9_low, 0, 1, "9N1"},       {8, 0, 2, "8N2"},
    {8, 1, 2, "8E2"},  {8, 0, link::stop_half, "8N0.5"},                        {8, 0, link::stop_one_half, "8N1.5"},
};

uint16_t mask_of(const Fmt& f) {
    return f.bits >= link::bits9_low ? 0x1FFu : f.bits == 8u ? 0xFFu : f.bits == 7u ? 0x7Fu : 0x3Fu;
}

void tf_frames() {
    if (!need_peer()) {
        link_release();
        return;
    }
    for (const uint32_t rate : {115'200u, 1'000'000u}) {
        for (const Fmt& fm : formats) {
            link::Cfg c{};
            c.rate = rate;
            c.bits = fm.bits;
            c.parity = fm.parity;
            c.stop = fm.stop;
            link::Params a{};
            a.cfg = c;
            a.count = 8;
            a.ms = bound_ms(rate, 24);
            const bool acted = peer_act(Op::echo, a);
            const bool up = acted && dut_link(c);
            const uint32_t bad = up ? echo_mismatches(8, mask_of(fm)) : 8u;
            link::Report r{};
            const bool have = peer_report(r, 5);
            if (bad != 0u) {
                print(serial, "    ", fm.name, " at ", rate, ": wrong ", bad, ", the peer counted ", r.count, " FE ",
                      r.ferr, " PE ", r.perr, crlf);
            }
            judge(fm.name, rate == 115'200u ? " at 115200 across the wire, echoed byte-exact by the far chip"
                                            : " at 1 Mbaud across the wire, echoed byte-exact by the far chip",
                  up && bad == 0u && have && r.count == 8u && r.ferr == 0u && r.perr == 0u);
        }
    }
    // THE LENGTHS ON THE WIRE: a gapless run at 1 Mbaud timed by the far
    // receiver against frames of the format's half bits reads the crystals'
    // offset alone - an 8N1 run's figure - when every frame is that long; a
    // half bit too many or too few is 25000 ppm off. Within the two runs'
    // errors and two whole ppm.
    link::Cfg ref{};
    ref.rate = 1'000'000;
    const Calib r0 = calibrate(ref, offset_frames);
    for (const Fmt& fm : formats) {
        if (fm.bits == 8u && fm.parity == 0u && fm.stop == 1u) {
            continue;
        }
        link::Cfg c = ref;
        c.bits = fm.bits;
        c.parity = fm.parity;
        c.stop = fm.stop;
        const Calib k = calibrate(c, offset_frames);
        const uint16_t half = link::frame_half_bits(fm.bits, fm.parity, fm.stop);
        const int32_t tol = run_err_ppm(1'000'000, offset_frames, 20, far_end_ns_x10) +
                            run_err_ppm(1'000'000, offset_frames, half, far_end_ns_x10) + 2;
        print(serial, "  ", fm.name, " at 1 Mbaud, frames of ", half, " half bits: ", k.ppm, " ppm against 8N1's ",
              r0.ppm, ", within ", tol, crlf);
        judge(fm.name, ": every frame on the wire is its length, timed by the far receiver against an 8N1 run",
              r0.ok && k.ok && near(k.ppm, r0.ppm, tol));
    }
    link_release();
}

// =============================================================================
// e - the receiver's errors from a foreign sender
// =============================================================================

/// A peer `send` of `n` frames of `cfg` from `value` counting.
bool peer_send(const link::Cfg& cfg, uint16_t n, uint8_t value, uint8_t pattern = link::pattern_counting) {
    link::Params a{};
    a.cfg = cfg;
    a.count = n;
    a.value = value;
    a.pattern = pattern;
    a.ms = bound_ms(cfg.rate, n);
    return peer_act(Op::send, a);
}

/// Everything a task holds, as runs: the bytes, and whether they count on
/// from `from`.
template <typename T>
void task_take(uint32_t ms, uint8_t from, bool& in_order, uint32_t& n) {
    n = 0;
    in_order = true;
    const uint32_t t0 = Ruler::now();
    while (Ruler::now() - t0 < ms * (SysClock::hz / 1000u)) {
        const std::span<const uint8_t> run = T::read_span();
        for (const uint8_t b : run) {
            in_order = in_order && b == static_cast<uint8_t>(from + n);
            ++n;
        }
        in_order = release_run<T>(static_cast<uint32_t>(run.size())) && in_order;
    }
}

/// The LIN break detector's answer to a far break of `bits` + `sixteenths`.
bool lin_detects(bool lbdl11, uint16_t bits, uint8_t sixteenths, bool& ran) {
    link::Cfg c{};
    c.rate = 115'200;
    link::Params a{};
    a.cfg = c;
    a.count = bits;
    a.aux8 = sixteenths;
    a.ms = 50;
    ran = peer_act(Op::brk, a) && dut_link(c, Extra{.fifo = false, .lin = true, .lbdl11 = lbdl11});
    bool seen = false;
    if (ran) {
        seen = wait_until<Ruler>([] { return L::flag(UsartFlag::lbdf); }, 30'000);
    }
    link::Report r{};
    // usart_link.hpp's brk: the Report's count is the whole bit times held.
    ran = ran && peer_report(r, 5) && r.count == bits;
    return seen;
}

void te_errors() {
    if (!need_peer()) {
        link_release();
        return;
    }
    link::Cfg c8{};
    c8.rate = 115'200;
    // 1. Odd parity into an even receiver: PE on every frame, the data
    //    readable (56.5.10's flag, the entry's own).
    {
        link::Cfg pc = c8;
        pc.parity = 2;
        link::Cfg dc = c8;
        dc.parity = 1;
        const bool up = peer_send(pc, 16, 0x10) && dut_link(dc);
        const Drain d = up ? collect(50, 16, 0xFF) : Drain{};
        peer_back();
        print(serial, "  8O1 into 8E1: ", d.frames, " frames, PE ", d.pe, " FE ", d.fe, ", first ", hex(d.first), crlf);
        judge("a foreign parity: ", "every frame of 16 flagged PE on the resource, the data intact",
              up && d.frames == 16u && d.pe == 16u && d.fe == 0u && d.first == 0x10u && d.wrong == 0u);
    }
    // The task: the 16 odd frames dropped and counted, then 16 even ones
    // delivered, the skip epoch moved.
    {
        link::Cfg pc = c8;
        pc.parity = 2;
        link::Cfg ec = c8;
        ec.parity = 1;
        const UartFormat f8e1{.bits = UartBits::nine, .parity = UartParity::even};
        bool ok = peer_send(pc, 16, 0x10) && task_up<SmallIrq>(115'200, f8e1);
        const uint32_t skips0 = SmallIrq::rx_skips();
        bool in_order = false;
        uint32_t n = 0;
        if (ok) {
            task_take<SmallIrq>(20, 0x20, in_order, n);
        }
        const uint8_t pe = SmallIrq::parity_errors();
        const uint32_t n_bad = n;
        const uint32_t moved = SmallIrq::rx_skips() - skips0;   // read before init() clears the ring
        // The even frames, from the task still up: a peer send needs the
        // command channel, so the task goes down and comes back.
        task_down();
        peer_back();
        ok = ok && peer_send(ec, 16, 0x20) && task_up<SmallIrq>(115'200, f8e1);
        if (ok) {
            task_take<SmallIrq>(20, 0x20, in_order, n);
        }
        const uint8_t pe2 = SmallIrq::parity_errors();
        task_down();
        peer_back();
        print(serial, "  the task under 8E1: 16 odd frames -> PE ", pe, ", delivered ", n_bad, ", the epoch moved ",
              moved, "; 16 even ones -> delivered ", n, " in order ", in_order, " PE ", pe2, crlf);
        bench.verdict("the task drops 16 foreign-parity frames, counts 16 PE and moves its skip epoch; 16 good frames "
                      "after them whole",
                      ok && pe == 16u && n_bad == 0u && moved != 0u && n == 16u && in_order && pe2 == 0u);
    }
    // A SEVEN-BIT FRAME'S BYTE through the task: 16 7E1 frames of 0x5B -
    // five ones in seven bits, so the even parity bit is a one, and RDR
    // holds it as the word's most significant bit (M counts the parity bit:
    // an eight-bit word, the USART chapter's parity control and its table of
    // frame formats) - each delivered as its seven data bits.
    {
        link::Cfg sc = c8;
        sc.bits = 7;
        sc.parity = 1;
        // First the word as RDR holds it, unmasked, polled through the
        // resource: 0xDB, the parity bit as bit 7 - the fact the task's
        // mask stands on. collect() ends at the sixteenth frame or at
        // 50 ms (16 frames of ten bits are 1.4 ms at 115200, after
        // the peer's settle_ms).
        const bool raw_up = peer_send(sc, 16, 0x5B, link::pattern_fixed) && dut_link(sc);
        const Drain d = raw_up ? collect(50, 16, 0x1FFu) : Drain{};
        peer_back();
        print(serial, "  7E1 frames of 0x5B polled raw: ", d.frames, " frames, the first word ", hex(d.first),
              ", the last ", hex(d.last), ", PE ", d.pe, crlf);
        judge("a seven-bit frame's word ", "holds its parity bit as bit 7: 16 frames, the first and the last "
              "raw word 0xDB, no PE",
              raw_up && d.frames == 16u && d.first == 0xDBu && d.last == 0xDBu && d.pe == 0u);
        const UartFormat f7e1{.bits = UartBits::eight, .parity = UartParity::even};
        const bool ok = peer_send(sc, 16, 0x5B, link::pattern_fixed) && task_up<SmallIrq>(115'200, f7e1);
        uint32_t got = 0;
        uint32_t right = 0;
        const uint32_t t0 = Ruler::now();
        while (ok && Ruler::now() - t0 < 20u * (SysClock::hz / 1000u)) {
            const std::span<const uint8_t> run = SmallIrq::read_span();
            for (const uint8_t b : run) {
                ++got;
                right += b == 0x5Bu ? 1u : 0u;
            }
            (void)release_run<SmallIrq>(static_cast<uint32_t>(run.size()));
        }
        const uint8_t pe = SmallIrq::parity_errors();
        task_down();
        peer_back();
        print(serial, "  7E1 frames of 0x5B (parity bit one) through the task: ", got, " delivered, ", right,
              " as sent, PE ", pe, crlf);
        bench.verdict("a seven-bit frame's byte is its seven data bits: 16 frames delivered as sent, the parity bit "
                      "taken off",
                      ok && got == 16u && right == 16u && pe == 0u);
    }
    // 2. A nine-bit word whose ninth bit is 0 into an 8N1 receiver: the
    //    stop bit's sample reads 0, FE on every frame, the low byte intact.
    {
        link::Cfg pc = c8;
        pc.bits = link::bits9_low;
        const bool up = peer_send(pc, 16, 0x41) && dut_link(c8);
        const Drain d = up ? collect(50, 16, 0xFF) : Drain{};
        peer_back();
        print(serial, "  9N1 (bit 8 clear) into 8N1: ", d.frames, " frames, FE ", d.fe, " PE ", d.pe, ", first ",
              hex(d.first), crlf);
        judge("a stop bit at 0: ", "every frame of 16 flagged FE on the resource, the low byte intact",
              up && d.frames == 16u && d.fe == 16u && d.first == 0x41u && d.wrong == 0u);
        const bool tup = peer_send(pc, 16, 0x41) && task_up<SmallIrq>(115'200);
        const uint32_t skips0 = tup ? SmallIrq::rx_skips() : 0u;
        bool in_order = false;
        uint32_t n = 0;
        if (tup) {
            task_take<SmallIrq>(20, 0x41, in_order, n);
        }
        const uint8_t fe = SmallIrq::frame_errors();
        const uint32_t moved = SmallIrq::rx_skips() - skips0;
        task_down();
        peer_back();
        bench.verdict("the task drops 16 framing errors, counts 16 FE and moves its skip epoch",
                      tup && fe == 16u && n == 0u && moved != 0u);
    }
    // 3. ORE on the resource: 32 frames into a receiver nobody reads. With
    //    the FIFO (56.5.4) the first eight stay, in order; without it the
    //    first alone (RDR keeps its character until read).
    for (const bool fifo : {true, false}) {
        link::Params a{};
        a.cfg = c8;
        a.count = 32;
        a.ms = bound_ms(115'200, 32);
        const bool up = peer_act(Op::blast, a) && dut_link(c8, Extra{.fifo = fifo});
        settle_ms(link_h5::traffic_lead_ms + 10u);   // 32 frames, 2.8 ms, after the peer's lead
        const bool ore = L::flag(UsartFlag::ore);
        uint16_t got[12] = {};
        uint8_t k = 0;
        while (k < 12u && L::flag(UsartFlag::rxne)) {
            L::clear_flags(UsartClear::receive_errors);
            got[k++] = L::read_word();
        }
        peer_back();
        bool first_ok = k >= (fifo ? 8u : 1u);
        for (uint8_t i = 0; i < (fifo ? 8u : 1u) && first_ok; ++i) {
            first_ok = got[i] == i;
        }
        print(serial, "  32 frames unread, FIFO ", fifo ? "on" : "off", ": ORE ", ore, ", ", k, " entries:");
        for (uint8_t i = 0; i < k; ++i) print(serial, " ", got[i]);
        print(serial, crlf);
        bench.verdict(fifo ? "ORE with the FIFO on: the flag up, the first eight frames kept in order"
                           : "ORE with the FIFO off: the flag up, the first frame kept",
                      up && ore && first_ok);
    }
    // ORE through the task: its vector masked past the FIFO's eight and the
    // shift register (64 frames, 5.6 ms, masked 20 ms from before the
    // peer's lead): one ORE counted, the epoch moved, nothing delivered out
    // of order; then a clean run of 64 whole.
    {
        link::Params a{};
        a.cfg = c8;
        a.count = 64;
        a.ms = bound_ms(115'200, 64);
        bool ok = peer_act(Op::blast, a) && task_up<SmallIrq>(115'200);
        const uint32_t skips0 = ok ? SmallIrq::rx_skips() : 0u;
        if (ok) {
            InterruptGuard masked;
            spin_us<Ruler>(20'000);
        }
        bool in_order = false;
        uint32_t n = 0;
        if (ok) {
            task_take<SmallIrq>(5, 0, in_order, n);
        }
        const uint8_t ore = SmallIrq::hw_overruns();
        const uint32_t moved = SmallIrq::rx_skips() - skips0;
        task_down();
        peer_back();
        print(serial, "  the task masked through 64 frames: ORE ", ore, ", the epoch moved ", moved, ", delivered ",
              n, " in order ", in_order, crlf);
        bench.verdict("the task counts the overrun its masked vector let happen and moves its skip epoch, "
                      "delivering nothing out of order",
                      ok && ore >= 1u && moved != 0u && (n == 0u || in_order));
        const bool clean = task_leg<SmallIrq>(115'200, "after the overrun", true);
        bench.verdict("and the next 1024 frames arrive whole", clean);
    }
    // 4. A far break of 20 bits into 8N1: one FE frame of 0, nothing else
    //    (56.5.10, "Break character").
    {
        link::Params a{};
        a.cfg = c8;
        a.count = 20;
        a.ms = 50;
        const bool up = peer_act(Op::brk, a) && dut_link(c8);
        const Drain d = up ? collect(20, 4, 0x1FF) : Drain{};
        link::Report r{};
        const bool have = peer_report(r, 0);
        print(serial, "  a 20-bit break: ", d.frames, " frames, FE ", d.fe, ", the word ", d.first, crlf);
        judge("a far break: ", "one frame, flagged FE, its word 0",
              up && have && r.count == a.count && d.frames == 1u && d.fe == 1u && d.first == 0u);
    }
    // 5. LIN's detector (56.5.12): LBDL 11 takes a 20-bit break; a break of
    //    10 bits and 4 sixteenths covers the samples of ten bits and not the
    //    eleventh - each bit sampled at its middle, a sixteenth late at most
    //    after the start edge's detection, so the tenth sample falls by 9.7
    //    bits and the eleventh after 10.5 - so LBDL 10 takes it and LBDL 11
    //    does not.
    {
        bool r1 = false, r2 = false, r3 = false;
        const bool long11 = lin_detects(true, 20, 0, r1);
        const bool short10 = lin_detects(false, 10, 4, r2);
        const bool short11 = lin_detects(true, 10, 4, r3);
        bench.verdict("LIN, 11-bit detection: a far break of 20 bits sets LBDF", r1 && long11);
        bench.verdict("LIN, 10-bit detection: a far break of 10.25 bits sets LBDF", r2 && short10);
        bench.verdict("LIN, 11-bit detection: the same 10.25 bits does not", r3 && !short11);
    }
    // 6. This end's break request (SBKRQ, 56.5.13) at the far receiver: one
    //    frame, FE, its word 0.
    {
        link::Params a{};
        a.cfg = c8;
        a.count = 1;
        a.ms = 60;
        const bool up = peer_act(Op::sink, a) && dut_link(c8);
        bool sent = false;
        if (up) {
            wait_for_peer_window();
            L::send_break();
            // SBKF falls during the break's stop bit (56.8.10): a frame of
            // zeros and its stop at 115200 is about 0.1 ms; 5 ms is the bound.
            sent = wait_until<Ruler>([] { return !L::flag(UsartFlag::sbkf); }, 5'000);
            wait_tc();
        }
        link::Report r{};
        const bool have = peer_report(r, 40);
        print(serial, "  this end's break at the far receiver: count ", r.count, " FE ", r.ferr, " sum ", r.sum, crlf);
        judge("this end's break request: ", "one frame at the far receiver, flagged FE, its word 0",
              up && sent && have && r.count == 1u && r.ferr == 1u && r.sum == 0u);
    }
    link_release();
}

// =============================================================================
// i - the idle line and the receiver time-out
// =============================================================================

struct IdleRun {
    uint32_t idles = 0;
    uint32_t rtofs = 0;
    uint32_t frames = 0;
    uint32_t idle_sum = 0;   ///< cycles from each burst's last character to its flag, summed
    uint32_t rto_sum = 0;
    bool early = false;      ///< a flag seen inside a burst
};

/// idle_run()'s own loop, read in the release listing: the idle turn is
/// thirteen instructions (the deadline's two loads and compare, the ISR load
/// with the stamp right after it, three flag tests, four taken branches),
/// and the turn that clears and stamps IDLE or RTOF about thirty more
/// (ICR's store, the sums, the burst test) - under 50 cycles at 250 MHz,
/// 60 charged for a stamp taken one turn late.
constexpr uint32_t idle_turn_cycles = 60;

/// Four far bursts of 16 frames, 2 ms apart; the resource polled, each
/// burst's last RXFNE and its IDLE and RTOF stamped.
IdleRun idle_run(uint32_t rate, uint32_t rto) {
    IdleRun ir{};
    link::Cfg c{};
    c.rate = rate;
    link::Params a{};
    a.cfg = c;
    a.count = 16;
    a.aux16 = 4;
    a.aux8 = 20;
    a.ms = 200;
    if (!peer_act(Op::blast, a) || !dut_link(c, Extra{.rto = rto})) {
        return ir;
    }
    // An idle line seen at the enable may raise IDLE once: 20 bit times,
    // then both flags cleared, before the peer's lead is over.
    spin_us<Ruler>(20'000'000u / rate + 1u);
    rx_flush();
    USART_TypeDef& u = L::regs();
    uint32_t last_rx = 0;
    uint32_t in_burst = 0;
    const uint32_t t0 = Ruler::now();
    while (Ruler::now() - t0 < 60u * (SysClock::hz / 1000u)) {
        const uint32_t st = u.ISR;
        const uint32_t now = Ruler::now();
        if ((st & UsartFlag::rxne) != 0u) {
            (void)u.RDR;   // the read pops the entry; the word is not this letter's
            last_rx = now;
            ++ir.frames;
            ++in_burst;
            continue;
        }
        if ((st & UsartFlag::idle) != 0u) {
            u.ICR = UsartClear::idle;
            ++ir.idles;
            ir.idle_sum += now - last_rx;
            ir.early = ir.early || (in_burst % 16u) != 0u;
        }
        if ((st & UsartFlag::rtof) != 0u) {
            u.ICR = UsartClear::rtof;
            ++ir.rtofs;
            ir.rto_sum += now - last_rx;
            ir.early = ir.early || (in_burst % 16u) != 0u;
        }
    }
    peer_back();
    return ir;
}

void ti_idle() {
    if (!need_peer()) {
        link_release();
        return;
    }
    for (const uint32_t rate : {115'200u, 1'000'000u}) {
        const char* rl = num(rate);   // the verdicts' label
        const IdleRun r10 = idle_run(rate, 10);
        const IdleRun r30 = idle_run(rate, 30);
        const uint32_t bit = SysClock::hz / rate;   // cycles a bit (exact at both rates to a cycle)
        const uint32_t i10 = r10.idles != 0u ? r10.idle_sum / r10.idles : 0u;
        const uint32_t t10 = r10.rtofs != 0u ? r10.rto_sum / r10.rtofs : 0u;
        const uint32_t t30 = r30.rtofs != 0u ? r30.rto_sum / r30.rtofs : 0u;
        print(serial, "  ", rate, " baud: frames ", r10.frames, "/", r30.frames, ", IDLE ", r10.idles, " RTOF ", r10.rtofs,
              "/", r30.rtofs, "; from the last character: IDLE ", (i10 * 100u) / bit, " hundredths of a bit, RTO 10 ",
              (t10 * 100u) / bit, ", RTO 30 ", (t30 * 100u) / bit, crlf);
        bench.verdict(rl, " baud: four far bursts, one IDLE and one RTOF each, none inside a burst",
                      r10.frames == 64u && r30.frames == 64u && r10.idles == 4u && r10.rtofs == 4u &&
                          r30.rtofs == 4u && !r10.early && !r30.early);
        // 56.5.17: the time-out counts RTO bit times from the end of the
        // stop bit, so RTO 30 rises 20 bits after RTO 10 from the same
        // character's end. Each mean errs by the flag's own sampling (two
        // samples, a sixteenth of a bit each, as the time-out's resolution),
        // the start detection behind the last character (one sample) and two
        // turns of idle_run()'s loop (its stamps of RXFNE and of the flag):
        // 6/16 bit and four turns between the two.
        const int64_t diff = static_cast<int64_t>(t30) - static_cast<int64_t>(t10);
        const int64_t want = 20ll * bit;
        const int64_t tol = (6ll * bit) / 16 + 4ll * idle_turn_cycles;
        bench.verdict(rl, " baud: RTO 30 rises 20 bit times after RTO 10, within 6/16 bit and the loop's turns",
                      r10.rtofs == 4u && r30.rtofs == 4u && near(diff, want, tol));
    }
    link_release();
}

// =============================================================================
// s - the numbered stream at the top judged rate
// =============================================================================

/// The top judged rung of letter r (6.4 Mbaud against the STM32G0 peer).
constexpr uint32_t top_rate = judged_rates[std::size(judged_rates) - 1u];
constexpr uint16_t stream_chunk = 16'384;
constexpr uint16_t stream_repeats = 4;   // 65536 frames, the numbered stream whole

template <uint8_t n, uint8_t ch>
using Load = h5load::Load<Ruler, n, ch>;
using h5load::LoadSet;
/// Thirteen copies, the set test_stm32h5_dma judges its loop under: GPDMA1
/// channels 2 to 7 and GPDMA2 channels 0 to 6 (GPDMA1 channel 0 is the
/// receive engine's).
using Copies = LoadSet<Load<1, 2>, Load<1, 3>, Load<1, 4>, Load<1, 5>, Load<1, 6>, Load<1, 7>, Load<2, 0>, Load<2, 1>,
                       Load<2, 2>, Load<2, 3>, Load<2, 4>, Load<2, 5>, Load<2, 6>>;
static_assert(Copies::count == 13u);

struct Stream {
    bool up = false;
    uint32_t off = 0;       ///< bytes not where the numbering says
    uint32_t refused = 0;   ///< runs the channel wrote over while they were read
    uint32_t delivered = 0;
    uint32_t wrong = 0;
    uint32_t last = 0;
    uint32_t skips = 0;
    uint8_t ore = 0;
    uint8_t faults = 0;
    uint32_t usart = 0;
    uint32_t dma = 0;
};

/// The far numbered stream through task T, followed byte by byte from
/// frame 0; `load` pumps the copies meanwhile.
template <typename T>
Stream stream_leg(uint32_t rate, uint16_t chunk, uint16_t repeats, bool load) {
    Stream s{};
    link::Params a{};
    a.cfg.rate = rate;
    a.count = chunk;
    a.aux16 = repeats;
    a.pattern = link_h5::pattern_numbered;
    a.ms = bound_ms(rate, uint32_t{chunk} * repeats);
    const uint32_t total = uint32_t{chunk} * repeats;
    s.up = peer_act(Op::blast, a) && task_up<T>(rate);
    if (!s.up) {
        return s;
    }
    const uint32_t skips0 = T::rx_skips();
    link_h5::NumberedFollower f;
    f.start_at_zero();
    const uint32_t budget = uint32_t{a.ms} * (SysClock::hz / 1000u);
    const uint32_t t0 = Ruler::now();
    while (f.delivered() + f.wrong() < total && Ruler::now() - t0 < budget) {
        if (load) {
            Copies::pump();
        }
        const std::span<const uint8_t> run = T::read_span();
        for (const uint8_t b : run) {
            if (!f.feed(b)) {
                ++s.off;   // the follower counts it too; kept here for the print
            }
        }
        if (!release_run<T>(static_cast<uint32_t>(run.size()))) {
            ++s.refused;
        }
    }
    s.delivered = f.delivered();
    s.wrong = f.wrong();
    s.last = f.last();
    s.skips = T::rx_skips() - skips0;
    s.ore = T::hw_overruns();
    s.faults = T::dma_faults();
    s.usart = usart_entries;
    s.dma = dma_entries;
    task_down();
    peer_back();
    return s;
}

void print_stream(const char* name, const Stream& s) {
    print(serial, "  ", name, ": delivered ", s.delivered, " of 65536, wrong ", s.wrong, ", last ", s.last, ", skips ",
          s.skips, " ORE ", s.ore, " dma faults ", s.faults, "; vectors: USART2 ", s.usart, ", the channel ", s.dma,
          crlf);
}

bool stream_whole(const Stream& s) {
    return s.up && s.delivered == 65'536u && s.wrong == 0u && s.off == 0u && s.refused == 0u && s.last == 65'535u &&
           s.skips == 0u && s.ore == 0u && s.faults == 0u;
}

void ts_stream() {
    if (!need_peer()) {
        link_release();
        return;
    }
    const Stream a = stream_leg<LinkIrq>(top_rate, stream_chunk, stream_repeats, false);
    print_stream("the interrupt receiver", a);
    if constexpr (g0_partner) {
        bench.verdict("65536 numbered frames at 6.4 Mbaud through the interrupt receiver, every byte in its place, "
                      "no skip",
                      stream_whole(a));
    } else {
        bench.verdict("65536 numbered frames at 10 Mbaud through the interrupt receiver, every byte in its place, no "
                      "skip",
                      stream_whole(a));
    }
    const Stream b = stream_leg<LinkDma>(top_rate, stream_chunk, stream_repeats, false);
    print_stream("the receive engine", b);
    if constexpr (g0_partner) {
        bench.verdict("65536 numbered frames at 6.4 Mbaud through the receive engine, every byte in its place, no "
                      "skip",
                      stream_whole(b));
    } else {
        bench.verdict("65536 numbered frames at 10 Mbaud through the receive engine, every byte in its place, no skip",
                      stream_whole(b));
    }
    // 7b: the engine at its own level (`high`, usart.md's traits) against
    // thirteen copies at the same level - the worst a program can arm
    // against it - every byte, every copy word, the engine's faults none.
    Copies::arm(DmaPriority::high);
    Copies::prime();
    const Stream c = stream_leg<LinkDma>(top_rate, stream_chunk, stream_repeats, true);
    const bool copies_ok = Copies::settle_and_check();
    print_stream("the receive engine under thirteen copies", c);
    print(serial, "  the copies: ", Copies::blocks(), " blocks of 2 Kbytes, every word ", copies_ok ? "equal" : "NOT",
          crlf);
    bench.verdict("the same through the receive engine under thirteen GPDMA copies at its level, every byte, the "
                  "copies whole and running",
                  stream_whole(c) && copies_ok && Copies::blocks() > 100u);   // 13 copies, each a block in
                                                                               // 221 us at worst over 65 ms
    link_release();
}

// =============================================================================
// g - the receive-integrity contract: the drop epoch and the jump
// =============================================================================

struct Integrity {
    bool up = false;
    uint32_t delivered = 0;
    uint32_t unplaced = 0;
    uint32_t unflagged = 0;   ///< bytes off the stream with the epoch unmoved
    uint32_t jumps = 0;       ///< epoch moves the consumer saw
    uint32_t refused = 0;     ///< held runs the engine wrote over (consume() false)
    uint32_t last = 0;
    bool end_seen = false;
    uint32_t holds = 0;
};

/// The far numbered stream of `total` frames at `rate` through task T, the
/// consumer reading `read_between` bytes, then holding off `hold_us` (or,
/// with `mask`, masking every interrupt that long), again and again. Every
/// run is copied before its release and judged only once the release says
/// it was intact.
template <typename T>
Integrity integrity_leg(uint32_t rate, uint32_t total, uint32_t read_between, uint32_t hold_us, bool mask) {
    Integrity g{};
    link::Params a{};
    a.cfg.rate = rate;
    a.count = static_cast<uint16_t>(total);
    a.pattern = link_h5::pattern_numbered;
    a.ms = bound_ms(rate, total);
    g.up = peer_act(Op::blast, a) && task_up<T>(rate);
    if (!g.up) {
        return g;
    }
    link_h5::NumberedFollower f;
    f.start_at_zero();
    uint32_t epoch = T::rx_skips();
    uint32_t since_hold = 0;
    uint8_t copy[256];
    const uint32_t budget = uint32_t{a.ms} * (SysClock::hz / 1000u);
    const uint32_t t0 = Ruler::now();
    uint32_t quiet_from = Ruler::now();
    while (Ruler::now() - t0 < budget) {
        // Holds stop 8192 frames short of the end - more than a hold loses and a
        // ring holds - so the stream's last bytes are read, not held over.
        if (since_hold >= read_between && f.placed() && f.last() + 8192u < total) {
            if (mask) {
                InterruptGuard masked;
                spin_us<Ruler>(hold_us);
            } else {
                spin_us<Ruler>(hold_us);
            }
            ++g.holds;
            since_hold = 0;
        }
        const std::span<const uint8_t> run = T::read_span();
        if (run.empty()) {
            // The stream's end: 2 ms of nothing after the last byte.
            if (f.placed() && f.last() + 1u == total && Ruler::now() - quiet_from > 2u * (SysClock::hz / 1000u)) {
                break;
            }
            continue;
        }
        quiet_from = Ruler::now();
        const uint32_t n = run.size() < sizeof(copy) ? static_cast<uint32_t>(run.size()) : uint32_t{sizeof(copy)};
        for (uint32_t i = 0; i < n; ++i) {
            copy[i] = run[i];
        }
        const bool intact = release_run<T>(n);
        const uint32_t now_epoch = T::rx_skips();
        if (!intact) {
            ++g.refused;
        }
        if (now_epoch != epoch) {
            // The gap is behind this run's look: the stream may jump here.
            ++g.jumps;
            epoch = now_epoch;
            f.resync();
        }
        if (!intact) {
            continue;   // the run's bytes are not the stream's: judged none of them
        }
        for (uint32_t i = 0; i < n; ++i) {
            if (!f.feed(copy[i])) {
                ++g.unflagged;   // off the stream with no epoch move before it
            }
        }
        since_hold += n;
    }
    g.delivered = f.delivered();
    g.unplaced = f.unplaced();
    g.last = f.last();
    g.end_seen = f.placed() && f.last() + 1u == total;
    task_down();
    peer_back();
    return g;
}

void print_integrity(const char* name, const Integrity& g, uint32_t total) {
    print(serial, "  ", name, ": holds ", g.holds, ", epoch moves seen ", g.jumps, ", delivered ", g.delivered, " of ",
          total, " (", g.unplaced, " unplaced), off the stream with no move ", g.unflagged, ", held runs refused ",
          g.refused, ", last ", g.last, crlf);
}

void tg_integrity() {
    if (!need_peer()) {
        link_release();
        return;
    }
    // 1 Mbaud, a frame every 10 us: a hold of 10 ms is 1000 frames, some
    // 740 past a 256-byte ring, the FIFO's eight and the shift register, and
    // the channel's lap of a 512-byte ring and most of a second.
    constexpr uint32_t rate = 1'000'000;
    constexpr uint32_t total = 32'768;
    const Integrity a = integrity_leg<SmallIrq>(rate, total, 2048, 10'000, false);
    print_integrity("the interrupt receiver, a consumer that stops", a, total);
    bench.verdict("the interrupt receiver: every byte handed out in its place or after an epoch move, none off the "
                  "stream unflagged",
                  a.up && a.unflagged == 0u);
    bench.verdict("its epoch moved for the holds, and the stream's last byte arrives after the last jump",
                  a.up && a.jumps != 0u && a.holds != 0u && a.end_seen && a.delivered < total);
    const Integrity b = integrity_leg<SmallDma>(rate, total, 2048, 10'000, false);
    print_integrity("the receive engine, a consumer that stops", b, total);
    bench.verdict("the receive engine: every byte handed out in its place or after an epoch move, none off the "
                  "stream unflagged",
                  b.up && b.unflagged == 0u);
    bench.verdict("its epoch moved for the holds, and the stream's last byte arrives after the last jump",
                  b.up && b.jumps != 0u && b.holds != 0u && b.end_seen && b.delivered < total);
    // The vector masked past the FIFO's eight and the shift register: 300
    // us, thirty frames, each hold an overrun in the silicon and no more
    // than the ring holds.
    const Integrity c = integrity_leg<SmallIrq>(rate, total, 2048, 300, true);
    print_integrity("the interrupt receiver, its vector masked 300 us", c, total);
    bench.verdict("an overrun behind a masked vector: every byte handed out in its place or after an epoch move",
                  c.up && c.unflagged == 0u);
    bench.verdict("its epoch moved for the overruns, and the stream's last byte arrives",
                  c.up && c.jumps != 0u && c.end_seen && c.delivered < total);
    link_release();
}

// =============================================================================
// The menu
// =============================================================================

void banner() {
    print(serial, crlf,
          "test_stm32h5_serial - USART2 against the far board's usart_peer on the crossed PA2/PA3 "
          "(z: one board, y: the pair)",
          crlf);
    bench.menu();
}

}  // namespace

// The bodies' answers say the receive ring has bytes - a line reader's cue;
// this suite's consumers poll their rings, so no vector needs them.
extern "C" void USART1_IRQHandler() { (void)Serial::isr(); }

extern "C" void USART2_IRQHandler() {
    usart_entries = usart_entries + 1u;
    switch (link_mode) {
        case Mode::irq: (void)LinkIrq::isr(); break;
        case Mode::dma: (void)LinkDma::isr(); break;
        case Mode::small_irq: (void)SmallIrq::isr(); break;
        case Mode::small_dma: (void)SmallDma::isr(); break;
        default: break;
    }
}

extern "C" void GPDMA1_Channel0_IRQHandler() {
    dma_entries = dma_entries + 1u;
    if (link_mode == Mode::small_dma) {
        (void)SmallDma::dma_isr();
    } else {
        (void)LinkDma::dma_isr();
    }
}

int main() {
    const bool clock_ok = SysClock::init();
    const bool cycles_ok = brio::CycleCounter::init();
    const bool serial_ok = Serial::init(clock, 115200);
    brio::enable_interrupts();

    bench.peer_proof(peer_answers, peer_wire);

    bench.letter('a', "the link's pads and the instance: the pulls, FIFOEN, the kernel-clock field", ta_instance);
    bench.second_letter('p', "the peer, and the two crystals' offset at 1 Mbaud", tp_peer);
    if constexpr (g0_partner) {
        bench.second_letter('r', "the rate ladder on the bus clock, 9600 to 6.4 Mbaud, timed at both ends", tr_rates);
    } else {
        bench.second_letter('r', "the rate ladder on the bus clock, 9600 to 10 Mbaud, timed at both ends", tr_rates);
    }
    bench.second_letter('k', "the HSI, CSI and LSE kernel clocks timed by the far crystal", tk_kernels);
    bench.second_letter('f', "the frame matrix: echoed, and each frame's length timed", tf_frames);
    bench.second_letter('e', "the receiver's errors from a foreign sender: PE, FE, ORE, the break, LIN", te_errors);
    bench.second_letter('i', "the idle line and the receiver time-out after far bursts", ti_idle);
    if constexpr (g0_partner) {
        bench.second_letter('s', "a numbered stream at 6.4 Mbaud through both receivers, and under thirteen copies",
                            ts_stream);
    } else {
        bench.second_letter('s', "a numbered stream at 10 Mbaud through both receivers, and under thirteen copies",
                            ts_stream);
    }
    bench.second_letter('g', "the receive-integrity contract: the drop epoch and the jump", tg_integrity);
    bench.letter('X', "letter r's 9600 rung, legs b and c twenty times each, with the span's detail",
                 tX_first_frame, false);
    bench.letter('E', "where a late stamp comes from: the start bit's edge on the pad against the report, fourteen legs, "
                      "no verdict",
                 tE_edges, false);

    if (serial_ok) {
        brio::print(serial, brio::crlf, "boot: clk=", clock_ok ? "PLL1" : "FAILED",
                    " cycles=", cycles_ok ? "DWT" : "FAILED (every span and wait of this suite is wrong)", brio::crlf);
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
            bench.handle(static_cast<char>(c));
        }
        bench.prompt();
    }
}
