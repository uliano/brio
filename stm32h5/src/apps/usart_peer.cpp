// usart_peer - the INSTRUMENT half of a two-board USART test on the
// STM32H5: the scriptable peer the far board's serial suite
// (test_stm32h5_serial, the DUT) drives IN BAND over the very link under
// test, speaking usart_link.hpp (avrxt/src/apps/usart_link.hpp, every
// family's USART protocol) with the two additions of usart_link_h5.hpp.
//
// Not a kernel app: one polled loop that reads USART2, decodes a command
// frame, acknowledges it and becomes for a bounded moment what the DUT
// needs at the other end - an echo, a sink that times what it hears, a
// generator, a break. Every action carries a frame count and a millisecond
// deadline, after which the peer is back in command mode BY ITSELF (the
// protocol's recovery guarantee).
//
// LINK: USART2 on the pair's crossed wires (docs/stm32h5/README.md, "The
// boards"; DS14258 table 15, AF7) -
//   PA2  USART2_TX  to the far board's PA3
//   PA3  USART2_RX  from the far board's PA2
//
// WHAT THIS SILICON MAKES OF THE REPERTOIRE (RM0481 ch. 56):
//  - THE FIFOS ARE USED (56.5.4): eight deep each way. The echo and the sink
//    drain the receive FIFO polled, the ISR word read before each RDR, and an
//    entry's PE/FE/NE cleared through ICR BEFORE the RDR read that pops it,
//    so each entry's flags are its own; a blast keeps the transmit FIFO
//    topped up, gapless to the link's top rate with no DMA. TRANSMIT DMA
//    DECLINED: eight frames of slack under a loop of a few dozen cycles a
//    frame at 250 MHz, and a frame at 15.6 Mbaud is 160 cycles.
//  - EVERY RATE FROM THE CRYSTAL: the board's 8 MHz HSE under PLL1 to 250
//    MHz; USART2's kernel clock is its bus clock, PCLK1, which the clock
//    task runs at HCLK (docs/stm32h5/usart.md). A divisor's rate is 250 MHz
//    over a whole number, stated in every send and blast report
//    (report_rate_stated). The other kernel clocks DECLINED: the HSI and the
//    CSI are RC oscillators the DUT's own letter times, and an instrument
//    whose time base is not the crystal would measure itself.
//  - THE OVERSAMPLING: OVER16 wherever the divisor reaches 16 (to 15.6
//    Mbaud), OVER8 above it or under flag_clk2x (56.5.7): on this block
//    OVER8 buys range, not resolution - BRR[2:0] = USARTDIV[3:0] >> 1 drops
//    the divisor's last bit, so both divide the kernel by a whole number.
//  - THE PRESCALER (USART_PRESC, 56.8.12) below 3815 baud, where 250 MHz
//    over the rate passes BRR's 16 bits: the smallest of its codes that
//    brings the divisor back under 65536 (2, 4, 6, 8, 10 ...), so the rate
//    keeps the finest step it can - 1200 baud is 250 MHz / 4 / 52083, 600
//    baud / 8 / 52083. The divisor's rate carries the prescaler.
//  - FRAMES: CR1.M counts the parity bit (56.5.5), so the protocol's 6+P,
//    7, 7+P, 8, 8+P and 9 are served; 5 and 6 data bits without parity and 9
//    with parity have no word length and are REFUSED. Every code of
//    CR2.STOP is served: one, two, 0.5 and 1.5.
//  - REFUSED: the synchronous modes and IrDA (a CK pad or an ENDEC the pair
//    has not wired), flag_mpcm and flag_invert_xck, and every op but ping,
//    ident, report, set_link, echo, sink, send, blast, brk and calibrate.
//  - THE BREAK (brk): PA2 taken from the USART to a GPIO driven low for the
//    commanded bit times plus brk's sixteenths (usart_link_h5.hpp), timed on
//    the cycle counter, then high and back to the USART: the edges within a
//    few cycles of 250 MHz, where the USART's own SBKRQ sends 13 bits and
//    nothing else (56.5.13).
//  - NO INTERRUPT IN AN ACTION: the peer runs no SysTick; every deadline
//    and stamp is the DWT's cycle counter at 250 MHz, and the console's
//    vector is quiet while an action runs: its line per command is printed
//    after the action, and drained before the next action's ack. A stamp
//    is late by one turn of the polling loop at most (its listing: a few
//    dozen cycles), never by a handler.
//
// TIME (usart_link.hpp, TIME IN THE PAYLOAD): every tick reported is a 24
// MHz tick, from the cycle counter: ticks = cycles x 12 / 125.
//
// THE DARK DISCIPLINE (usart_link.hpp): searching, PA2 is an input with no
// pull and PA3 the USART's receive pad with no pull: the far board's
// single-board letters walk both wires with their own pulls. A frame that
// checks out proves the wiring: PA2 goes to the USART (push-pull at medium
// speed - DS14258 table 63's 40 MHz into 50 pF - idling high) and PA3
// takes its pull-up; link::rediscover_ms of quiet takes both back. A bad
// checksum is nak'ed only while ENGAGED, and a frame begun and left unfinished
// for 50 ms is forgotten (the quiet-line reset usart_link.hpp promises), so
// a byte invented on the dark line or a command cut short eats no later one.
//
// Console: USART1 PA9/PA10 at 115200 on the probe's virtual COM port,
// observability only - a banner at boot, then one line per command (op,
// length, the report's flags and count) whenever its ring has room:
//   ? help | i status and counters | 0 back to command mode, dark |
//   3 trace the commands
//
// The ident label is the 96-bit unique ID's first word in hex; ident.xtal
// is 1 (the boards' 8 MHz crystal under PLL1).
//
// build: boards = h562rg,h562vg,h523ce
// build: monitor_speed = 115200

#include <stdint.h>

#include <optional>

#include "board.hpp"
#include "stm32h5/clock.hpp"
#include "stm32h5/dwt.hpp"
#include "stm32h5/flash.hpp"
#include "stm32h5/nvic.hpp"
#include "stm32h5/pin.hpp"
#include "stm32h5/usart.hpp"
#include "util/print.hpp"

#include "usart_link_h5.hpp"

using SysClock = board::Clock;
constexpr SysClock clock{};

namespace {

using namespace brio;
using link::Op;

constexpr UartPins console_pins{.tx = board::console_tx, .rx = board::console_rx};
using Console = Uart<board::console_usart, console_pins>;
constexpr Console console;

constexpr uint16_t firmware_version = static_cast<uint16_t>((link::peer_stm32h5 << 8) | 0x01u);

// ---------------------------------------------------------------------------
// The link's pads, the instance, the time base
// ---------------------------------------------------------------------------

using Link = Usart<2>;
using TxPad = Pin<'A', 2>;
using RxPad = Pin<'A', 3>;
constexpr PinFunction link_af = PinFunction::af7;
constexpr PinSpeed link_speed = PinSpeed::medium;
constexpr uint32_t ker_hz = usart_kernel_clock_hz<SysClock>(UsartClock::pclk);
static_assert(ker_hz == 250'000'000u, "the peer's divisors and ticks assume PCLK1 at 250 MHz");
constexpr uint32_t cycles_ms = SysClock::hz / 1000u;

uint32_t now() { return CycleCounter::now(); }

/// Milliseconds since boot from the cycle counter, folded at every call:
/// the counter wraps in 17 s, and the main loop calls this far more often.
uint32_t ms_now() {
    static uint32_t last = 0;
    static uint32_t acc = 0;
    static uint32_t ms = 0;
    const uint32_t t = now();
    acc += t - last;
    last = t;
    while (acc >= cycles_ms) {
        acc -= cycles_ms;
        ++ms;
    }
    return ms;
}

void spin_ms(uint32_t ms) {
    const uint32_t t0 = now();
    while (now() - t0 < ms * cycles_ms) {
    }
}

/// A span of cycles in 24 MHz ticks (usart_link.hpp's TIME).
uint32_t ticks_of(uint32_t cycles) { return static_cast<uint32_t>((uint64_t{cycles} * 12u) / 125u); }

// ---------------------------------------------------------------------------
// State
// ---------------------------------------------------------------------------

link::Decoder decoder;
link::Report last_report{};
uint32_t frame_us = 105;   ///< a 12-bit frame at the link's rate, in us (command mode's)
uint32_t last_byte_ms = 0; ///< the last byte the command channel heard
bool engaged = false;      ///< a frame checked out within rediscover_ms
bool wired = false;        ///< the pads are the USART's (proven), not dark
uint32_t last_good_ms = 0; ///< the last frame that checked out, or an action's end
bool trace = false;
uint32_t commands = 0, actions = 0, naks = 0, refusals = 0, lines_skipped = 0;

// ---------------------------------------------------------------------------
// The link's configuration
// ---------------------------------------------------------------------------

/// What this end makes of a Cfg: the frame, the stop code, the divisor and
/// the oversampling, and the rate as the fraction num / den baud.
struct Setup {
    UartFormat format{};
    UartStop stop = UartStop::one;
    UsartPrescaler presc = UsartPrescaler::div1;
    uint16_t brr = 0;
    bool over8 = false;
    uint64_t num = 0;
    uint64_t den = 1;
};

constexpr std::optional<Setup> setup_of(const link::Cfg& c) {
    if (c.mode != link::Mode::async || (c.flags & (link::flag_mpcm | link::flag_invert_xck)) != 0u ||
        c.parity > 2u) {
        return std::nullopt;
    }
    Setup s{};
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
        case link::bits9_high:
            if (parity) return std::nullopt;
            s.format.bits = UartBits::nine;
            break;
        default: return std::nullopt;
    }
    switch (c.stop) {
        case 1: break;
        case 2: s.format.stop_bits = 2; break;
        case link::stop_half: s.stop = UartStop::half; break;
        case link::stop_one_half: s.stop = UartStop::one_and_half; break;
        default: return std::nullopt;
    }
    const bool force8 = (c.flags & link::flag_clk2x) != 0u;
    if (!force8) {
        // OVER16 through the smallest prescaler whose divisor fits BRR.
        for (uint8_t code = 0; code <= static_cast<uint8_t>(UsartPrescaler::div256); ++code) {
            const UsartPrescaler p = static_cast<UsartPrescaler>(code);
            const uint32_t div = usart_prescaler_divisor(p);
            if (const std::optional<uint16_t> b16 = usart_brr(ker_hz / div, c.rate)) {
                s.presc = p;
                s.brr = *b16;
                s.num = ker_hz;
                s.den = uint64_t{div} * *b16;
                return s;
            }
            if (c.rate > ker_hz / div / 16u) {
                break;   // too fast for OVER16 at any prescaler: OVER8 below
            }
        }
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

/// Drop what the receiver holds, and its flags.
void flush_rx() {
    Link::request(UsartRequest::flush_receive);
    Link::clear_flags(UsartClear::receive_errors | UsartClear::idle | UsartClear::lbdf | UsartClear::rtof);
}

/// The block reset and programmed with the pads off it, then the pads
/// handed over: PA2 an input on its pull-up while TE sends its idle frame
/// (the line stays high), the USART's after it. `dark` leaves both pads
/// without a pull and PA2 an input - the search's state.
bool link_up(const Setup& s, bool dark) {
    TxPad::input(dark ? PinPull::none : PinPull::up);
    Link::bus_clock(true);
    Link::enable(false);
    Link::reset();
    if (!Link::kernel_clock(UsartClock::pclk) || !Link::configure(s.format, s.brr) ||
        (s.presc != UsartPrescaler::div1 && !Link::prescaler(s.presc)) ||   // configure() wrote PRESC 0
        (s.over8 && !Link::oversampling(true)) || (s.stop != UartStop::one && !Link::stop_bits(s.stop)) ||
        !Link::fifo(true)) {
        return false;
    }
    frame_us = static_cast<uint32_t>((12ull * s.den * 1'000'000u) / s.num) + 1u;
    Link::enable(true);
    // The idle frame TE sends: 11 bits at most at the rate (8E2), plus a
    // margin for the enable itself.
    const uint32_t frame_cycles = static_cast<uint32_t>((12ull * s.den * SysClock::hz) / s.num);
    const uint32_t t0 = now();
    while (now() - t0 < frame_cycles + 5'000u) {
    }
    if (!dark) {
        TxPad::function(link_af, {.speed = link_speed});
    }
    RxPad::function(link_af, {.pull = dark ? PinPull::none : PinPull::up});
    flush_rx();
    wired = !dark;
    return true;
}

constexpr Setup command_setup = *setup_of(link::Cfg{});

bool go_command(bool dark) {
    decoder.reset();
    return link_up(command_setup, dark);
}

// ---------------------------------------------------------------------------
// The command channel
// ---------------------------------------------------------------------------

void put1(uint16_t w) {
    while (!Link::flag(UsartFlag::txfnf)) {
    }
    Link::write_word(w);
}

void put_link(uint8_t b) { put1(b); }

/// The last frame off the wire (TC), bounded by what can still be queued:
/// the transmit FIFO's eight frames and the shifter's, of 12 bits at most
/// (a start, nine data bits, two stops) at the link's rate, and 5 ms more.
void wait_tc() {
    const uint32_t budget = (9u * frame_us + 5'000u) * (SysClock::hz / 1'000'000u);
    const uint32_t t0 = now();
    while (!Link::flag(UsartFlag::tc) && now() - t0 < budget) {
    }
}

void answer(Op op, const uint8_t* p, uint8_t len) {
    link::write_frame(put_link, op, p, len);
    wait_tc();
}

void ack(const link::Frame& f) {
    const uint8_t p[2] = {link::byte_of(f.op), f.sum};
    answer(Op::ack, p, 2);
}

// ---------------------------------------------------------------------------
// The actions
// ---------------------------------------------------------------------------

/// What a receive window saw.
struct Window {
    uint16_t count = 0;
    uint16_t sum = 0;
    uint8_t fe = 0, pe = 0, ore = 0;
    uint32_t first = 0, last = 0;
    bool timed_out = false;
};

uint8_t sat_inc(uint8_t v) { return v == 0xFFu ? v : static_cast<uint8_t>(v + 1u); }

/// THE RECEIVE WINDOW (echo, sink, calibrate): every frame stamped as the
/// loop sees it complete, its entry's flags cleared before the pop. The
/// loop's character path is the ISR load, the stamp, the RDR load, the count
/// and the sum; the echo's write and the deadline sit off it.
Window receive_window(uint16_t count, uint16_t ms, bool echo, uint16_t mask) {
    Window w{};
    USART_TypeDef& u = Link::regs();
    const uint32_t budget = static_cast<uint32_t>(ms) * cycles_ms;
    const uint32_t t0 = now();
    while (w.count < count) {
        const uint32_t st = u.ISR;
        if ((st & UsartFlag::rxne) != 0u) {
            const uint32_t stamp = now();
            if ((st & UsartFlag::receive_errors) != 0u) [[unlikely]] {
                u.ICR = st & UsartClear::receive_errors;
                if ((st & UsartFlag::fe) != 0u) w.fe = sat_inc(w.fe);
                if ((st & UsartFlag::pe) != 0u) w.pe = sat_inc(w.pe);
                if ((st & UsartFlag::ore) != 0u) w.ore = sat_inc(w.ore);
            }
            const uint16_t v = static_cast<uint16_t>(u.RDR & mask);
            if (w.count == 0u) {
                w.first = stamp;
            }
            w.last = stamp;
            ++w.count;
            w.sum = static_cast<uint16_t>(w.sum + v);
            if (echo) {
                while ((u.ISR & UsartFlag::txfnf) == 0u) {
                }
                u.TDR = v;
            }
            continue;
        }
        if ((st & UsartFlag::ore) != 0u) {
            w.ore = sat_inc(w.ore);
            u.ICR = UsartClear::ore;
        }
        if (now() - t0 >= budget) {
            w.timed_out = true;
            break;
        }
    }
    if (echo) {
        wait_tc();
    }
    return w;
}

uint16_t mask_of(const link::Cfg& c) {
    return c.bits >= link::bits9_low ? 0x1FFu : c.bits == 8u ? 0xFFu : c.bits == 7u ? 0x7Fu : 0x3Fu;
}

/// The value of frame i of `pattern` from `seed` (usart_link's three, or
/// the numbered stream).
struct Gen {
    uint8_t pattern;
    link::Stream st;
    uint32_t i = 0;
    Gen(uint8_t p, uint8_t seed) : pattern(p), st(p == link_h5::pattern_numbered ? link::pattern_fixed : p, seed) {}
    uint8_t next() {
        if (pattern == link_h5::pattern_numbered) {
            return link_h5::numbered_value(i++);
        }
        ++i;
        return st.next();
    }
};

/// THE GENERATOR (send, blast): `count` frames a repeat, gapless - the
/// transmit FIFO topped up whenever it has room - `repeats` times with
/// aux8 x 100 us between them, the pattern running on across repeats; the
/// deadline checked between repeats. Answers the frames generated.
uint32_t generate(const link::Params& a, uint16_t repeats, uint16_t mask, bool& timed_out) {
    USART_TypeDef& u = Link::regs();
    Gen g(a.pattern, a.value);
    const uint32_t budget = static_cast<uint32_t>(a.ms) * cycles_ms;
    const uint32_t t0 = now();
    uint32_t sent = 0;
    for (uint16_t r = 0; r < repeats; ++r) {
        if (r != 0u) {
            if (now() - t0 >= budget) {
                timed_out = true;
                break;
            }
            wait_tc();
            const uint32_t g0 = now();
            while (now() - g0 < static_cast<uint32_t>(a.aux8) * (SysClock::hz / 10'000u)) {
            }
        }
        for (uint16_t i = 0; i < a.count; ++i) {
            const uint16_t v = static_cast<uint16_t>(g.next() & mask);
            while ((u.ISR & UsartFlag::txfnf) == 0u) {
            }
            u.TDR = v;
            ++sent;
        }
    }
    wait_tc();
    return sent;
}

/// THE BREAK: PA2 low for count + aux8 / 16 bit times, from the GPIO, then
/// high and back to the USART.
void hold_break(const link::Params& a, const Setup& s) {
    const uint64_t sixteenths = uint64_t{a.count} * 16u + a.aux8;
    const uint32_t cycles = static_cast<uint32_t>((sixteenths * s.den * SysClock::hz) / (16u * s.num));
    TxPad::output(true, {.speed = link_speed});
    TxPad::clear();
    const uint32_t t0 = now();
    while (now() - t0 < cycles) {
    }
    TxPad::set();
    spin_ms(1);
    TxPad::function(link_af, {.speed = link_speed});
}

void run_action(const link::Frame& f) {
    link::Params a = link::get_params(f.data);
    // Every deadline inside the cycle counter's wrap and the main loop's
    // millisecond fold: ten seconds at most (the suites ask four).
    if (a.ms > 10'000u) {
        a.ms = 10'000u;
    }
    link::Report r{};
    r.op = link::byte_of(f.op);
    const uint32_t t_start = now();
    const std::optional<Setup> s = setup_of(a.cfg);
    const bool known = f.op == Op::set_link || f.op == Op::echo || f.op == Op::sink || f.op == Op::send ||
                       f.op == Op::blast || f.op == Op::brk || f.op == Op::calibrate;
    const bool numbered = a.pattern == link_h5::pattern_numbered;
    if (!known || (a.cfg.apply != 0u && !s) || f.len < link::params_size ||
        (numbered && uint32_t{a.count} * (f.op == Op::blast && a.aux16 != 0u ? a.aux16 : 1u) >
                         link_h5::numbered_frames_most)) {
        r.flags = link::report_cfg_failed;
        ++refusals;
        last_report = r;
        return;
    }
    const Setup cur = a.cfg.apply != 0u ? *s : command_setup;
    if (!link_up(cur, false)) {
        r.flags = link::report_cfg_failed;
        ++refusals;
        last_report = r;
        // Back to command mode: its Setup is the one link_up() has just
        // accepted at boot, and a refusal here leaves the status line ('i')
        // showing the block disabled - nothing better to do from here.
        (void)go_command(false);
        return;
    }
    const uint16_t mask = mask_of(a.cfg.apply != 0u ? a.cfg : link::Cfg{});
    r.flags = link::report_ran;
    switch (f.op) {
        case Op::echo:
        case Op::sink:
        case Op::calibrate: {
            spin_ms(link_h5::window_lead_ms);
            flush_rx();
            const Window w = receive_window(a.count, a.ms, f.op == Op::echo, mask);
            r.count = w.count;
            r.sum = w.sum;
            r.ferr = w.fe;
            r.perr = w.pe;
            r.ovf = w.ore;
            if (w.timed_out) r.flags |= link::report_timed_out;
            r.span = w.count >= 2u ? ticks_of(w.last - w.first) : 0u;
            if (f.op == Op::calibrate) {
                const uint16_t half = link::frame_half_bits(a.cfg.bits, a.cfg.parity, a.cfg.stop);
                r.aux16 = static_cast<uint16_t>(
                    link::calibrate_ppm(link::nominal_span(a.cfg.rate, half, w.count), r.span));
            }
            break;
        }
        case Op::send:
        case Op::blast: {
            // send: aux16 milliseconds of lead-in more, one run; blast:
            // aux16 repeats (usart_link.hpp's Params).
            const bool is_send = f.op == Op::send;
            spin_ms(link_h5::traffic_lead_ms + (is_send ? a.aux16 : 0u));
            const uint16_t repeats = is_send || a.aux16 == 0u ? uint16_t{1} : a.aux16;
            bool timed_out = false;
            const uint32_t sent = generate(a, repeats, mask, timed_out);
            r.count = static_cast<uint16_t>(sent);
            if (timed_out) r.flags |= link::report_timed_out;
            r.aux16 = static_cast<uint16_t>(link::rate_error_ppm(cur.num, cur.den, a.cfg.rate));
            r.flags |= link::report_rate_stated;
            break;
        }
        case Op::brk:
            spin_ms(link_h5::traffic_lead_ms);
            hold_break(a, cur);
            r.count = 1;
            break;
        default: {   // set_link: the link as commanded until the bound
            spin_ms(a.ms);
            break;
        }
    }
    const uint32_t took = (now() - t_start) / cycles_ms;
    r.ms = took > 255u ? 255u : static_cast<uint8_t>(took);
    last_report = r;
    (void)go_command(false);   // command mode's Setup, accepted at boot (main()'s link_ok)
}

/// Wait until the console has sent everything it holds, 25 ms at most (its
/// 256-byte ring at 115200 baud is 22 ms); past that the action runs anyway
/// and a late console byte is a few hundred cycles in one stamp.
void drain_console() {
    const uint32_t t0 = now();
    while (!Console::tx_idle() && now() - t0 < 25u * cycles_ms) {
    }
}

void on_frame(const link::Frame& f) {
    ++commands;
    if (!wired) {
        // The wiring proven: the pads are the USART's from here on. The
        // frame was heard with PA2 dark; the answer needs it driven.
        TxPad::function(link_af, {.speed = link_speed});
        RxPad::pull(PinPull::up);
        wired = true;
    }
    engaged = true;
    switch (f.op) {
        case Op::ping: ack(f); break;
        case Op::ident: {
            ack(f);
            link::Ident d{};
            const uint32_t w0 = DeviceUid::read().word[0];
            for (uint8_t i = 0; i < 8u; ++i) {
                const uint8_t nib = static_cast<uint8_t>((w0 >> (28u - 4u * i)) & 0xFu);
                d.label[i] = static_cast<char>(nib < 10 ? '0' + nib : 'a' + nib - 10);
            }
            d.xtal = 1;
            d.sanity = link::ident_sanity;
            d.version = firmware_version;
            uint8_t p[link::ident_size];
            link::put_ident(p, d);
            answer(Op::ident_data, p, link::ident_size);
            break;
        }
        case Op::report: {
            ack(f);
            uint8_t p[link::report_size];
            link::put_report(p, last_report);
            answer(Op::report_data, p, link::report_size);
            break;
        }
        default:
            // The console's last lines off the wire BEFORE the ack: an action's
            // stamps allow no vector, and the DUT waits 80 ms for an ack, so
            // the drain (a 256-byte ring at 115200 is 22 ms) costs it nothing
            // and moves no lead time after the ack.
            drain_console();
            ack(f);
            ++actions;
            run_action(f);
            break;
    }
    last_good_ms = ms_now();
    // ONE LINE A COMMAND on the console, after the answer and the action, so
    // the bench sees the peer work: written only when the console's ring has
    // room for it whole (tx_room(), never a wait), since a print that waited
    // for the console would leave the link's eight-deep receive FIFO unread
    // under the DUT's next command. A line that did not fit is counted ('i').
    constexpr uint32_t line_most = 48;   // "  cmd 0x0b len 24 -> flags 0x8 count 65535" and the crlf
    if (Console::tx_room() >= line_most) {
        print(console, "  cmd ", hex(link::byte_of(f.op)), " len ", f.len, " -> flags ", hex(last_report.flags),
              " count ", last_report.count, crlf);
    } else {
        ++lines_skipped;
    }
    if (trace) {
        print(console, "    report: fe ", last_report.ferr, " pe ", last_report.perr, " ore ", last_report.ovf,
              " aux16 ", last_report.aux16, " span ", last_report.span, " ms ", last_report.ms, crlf);
    }
}

/// The quiet that ends a frame begun and never finished (usart_link.hpp's
/// quiet-line reset): a command frame of 36 bytes at 115200 is 3.1 ms on
/// the wire, so 50 ms of nothing inside one is no command's.
constexpr uint32_t partial_quiet_ms = 50;

/// One pass of command mode, polled.
void service_link() {
    if (decoder.partial() && ms_now() - last_byte_ms > partial_quiet_ms) {
        decoder.reset();   // a frame that stops half way must not eat the next one
    }
    const uint32_t st = Link::status();
    if ((st & UsartFlag::rxne) == 0u) {
        if ((st & UsartFlag::ore) != 0u) {
            Link::clear_flags(UsartClear::ore);
        }
        return;
    }
    if ((st & UsartFlag::receive_errors) != 0u) {
        Link::clear_flags(st & UsartClear::receive_errors);
    }
    const uint8_t b = Link::read_data();
    last_byte_ms = ms_now();
    if ((st & UsartFlag::receive_errors) != 0u) {
        decoder.reset();
        return;
    }
    switch (decoder.feed(b)) {
        case link::Decoder::Result::frame: on_frame(decoder.frame()); break;
        case link::Decoder::Result::bad_checksum:
            if (engaged && ms_now() - last_good_ms < link::engage_ms) {
                const uint8_t p[2] = {link::byte_of(decoder.pending_op()), decoder.frame().sum};
                answer(Op::nak, p, 2);
                ++naks;
            }
            break;
        default: break;
    }
}

void help() {
    print(console, "usart_peer: ? help | i status | 0 back to command mode, dark | 3 trace (each report's figures)",
          crlf);
}

void status() {
    print(console, "  USART2 enabled=", Link::enabled(), " ISR=", hex(Link::status()), " BRR=", Link::brr(),
          " wired=", wired, " engaged=", engaged, " PA2 ", TxPad::read() ? "high" : "LOW", " PA3 ",
          RxPad::read() ? "high" : "LOW", crlf);
    print(console, "  commands=", commands, " actions=", actions, " naks=", naks, " refusals=", refusals,
          " console lines skipped=", lines_skipped, crlf);
    print(console, "  last report: op=", hex(last_report.op), " count=", last_report.count, " sum=",
          hex(last_report.sum), " fe=", last_report.ferr, " pe=", last_report.perr, " ore=", last_report.ovf,
          " flags=", hex(last_report.flags), " aux16=", last_report.aux16, " span=", last_report.span,
          " ms=", last_report.ms, crlf);
}

}  // namespace

// The console's vector: init() arms its interrupt, and the first print raises
// it. The body's answer says the receive ring has bytes, which only a line
// reader needs; the main loop polls the ring.
extern "C" void USART1_IRQHandler() { (void)Console::isr(); }

int main() {
    const bool clock_ok = SysClock::init();
    const bool console_ok = Console::init(clock, 115200);
    const bool cycles_ok = brio::CycleCounter::init();
    brio::enable_interrupts();

    char label8[9] = {};
    const uint32_t w0 = brio::DeviceUid::read().word[0];
    for (uint8_t i = 0; i < 8; ++i) {
        const uint8_t nib = static_cast<uint8_t>((w0 >> (28u - 4u * i)) & 0xFu);
        label8[i] = static_cast<char>(nib < 10 ? '0' + nib : 'a' + nib - 10);
    }
    // The banner first: every wait from here on is timed on the cycle
    // counter, so a counter that did not start is said before anything can
    // wait on it.
    print(console, crlf, "usart_peer - USART instrument (STM32H5 board ", label8, ", fw ", hex(firmware_version), ")",
          crlf);
    print(console, "link USART2 AF7: TX PA2, RX PA3 (crossed to the far board); command mode 8N1 115200, dark until a "
                   "frame checks out; one line per command",
          crlf);
    print(console, "boot: clk=", clock_ok ? "PLL 250 MHz" : "FAILED", " cycles=", cycles_ok ? "DWT" : "FAILED",
          " console=", console_ok ? "USART1" : "FAILED", crlf);
    const bool link_ok = go_command(true);
    print(console, "link=", link_ok ? "up, listening" : "FAILED", crlf);
    help();
    print(console, "> ");

    for (;;) {
        uint8_t c;
        if (Console::read_byte(c)) {
            if (c != '\r' && c != '\n') {
                print(console, static_cast<char>(c), crlf);
                if (c == '?') {
                    help();
                } else if (c == 'i') {
                    status();
                } else if (c == '0') {
                    engaged = false;
                    const bool ok = go_command(true);
                    print(console, ok ? "  command mode restored, dark" : "  command mode REFUSED", crlf);
                } else if (c == '3') {
                    trace = !trace;
                    print(console, trace ? "  trace on" : "  trace off", crlf);
                } else {
                    print(console, "? for help", crlf);
                }
                print(console, "> ");
            }
        }
        service_link();
        // The dark discipline: a proven wiring quiet for rediscover_ms is
        // given back; an engagement lapses after engage_ms.
        const uint32_t ms = ms_now();
        if (engaged && ms - last_good_ms >= link::engage_ms) {
            engaged = false;
        }
        if (wired && ms - last_good_ms >= link::rediscover_ms) {
            (void)go_command(true);   // command mode's Setup, accepted at boot (main()'s link_ok)
        }
    }
}
