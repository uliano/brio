// usart_peer - the INSTRUMENT half of a two-board USART test on the
// STM32H5: the scriptable peer the far board's serial suite (the DUT:
// test_stm32h5_serial on another STM32H5, test_stm32_serial on the
// STM32G0B1CB) drives IN BAND over the very link under test, speaking
// usart_link.hpp (avrxt/src/apps/usart_link.hpp, every family's USART
// protocol, with its numbered stream and brk's sixteenths) and the timing
// of usart_link_h5.hpp.
//
// Not a kernel app: one polled loop that reads USART2, decodes a command
// frame, acknowledges it and becomes for a bounded moment what the DUT
// needs at the other end - an echo, a sink that times what it hears, a
// generator, a break, a foreign auto-baud sender, a bit-banger no clean
// UART could be, a node on a shared wire. Every action carries a frame
// count and a millisecond deadline, after which the peer is back in command
// mode BY ITSELF (the protocol's recovery guarantee).
//
// LINK: USART2 on the pair's crossed wires (docs/stm32h5/README.md, "The
// boards"; DS14258 table 15 and DS14540 table 14, AF7) -
//   PA2  USART2_TX  to the far board's RX;  TIM2_CH3 (AF1)
//   PA3  USART2_RX  from the far board's TX; TIM2_CH4 (AF1)
// NO TOPOLOGY IS GUESSED: the desk fixes the crossed pair, so the peer is
// full duplex always and goes onto a shared wire only inside onewire and
// collide.
//
// WHAT THIS SILICON MAKES OF THE REPERTOIRE (RM0481 ch. 56):
//  - THE FIFOS ARE USED (56.5.4): eight deep each way. The echo and the sink
//    drain the receive FIFO polled, the ISR word read before each RDR, and an
//    entry's PE/FE/NE cleared through ICR BEFORE the RDR read that pops it,
//    so each entry's flags are its own; a blast keeps the transmit FIFO
//    topped up, gapless to the link's top rate with no DMA. TRANSMIT DMA
//    DECLINED: eight frames of slack under a loop of a few dozen cycles a
//    frame at 250 MHz, and a frame at 15.6 Mbaud is 160 cycles. Not in
//    IrDA, which takes FIFOEN clear (the IP's irda() verb refuses it set).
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
//    CR2.STOP is served: one, two, 0.5 and 1.5 - except in IrDA, which wants
//    one.
//  - IrDA SIR (56.5.18): IREN, the rate capped at 115200 as the chapter
//    caps it, the FIFO off, GTPR.PSC from rxpl in normal mode (the glitch
//    filter: pulses under two PSC periods of the kernel rejected) and from
//    txpl in low power (IRLP, a pulse of three PSC periods; at 250 MHz PSC
//    reaches 1.02 us, the chapter's 1.42 to 2.12 MHz low-power frequency
//    included). NO INVERSION: the ENDEC stays as 56.5.18 draws it, the
//    encoder's high pulses on a low idle for a transceiver's TXD, the
//    decoder taking a transceiver's RXD, low pulses on a high idle ("the
//    transmit encoder output has the opposite polarity to the decoder
//    input"). Two such ENDECs on a bare wire want ONE inversion each way,
//    and it is the DUT's to make: its TXINV and RXINV are what its letter
//    judges, against a far ENDEC of the chapter's own polarity, and its
//    control - the inversion left off - is a standing pulse this decoder
//    takes nothing right from.
//  - send_mpcm: address frames with the ninth bit set (the address mark of
//    the multiprocessor wake, 56.5.10), each followed by its data frames,
//    from the transmit FIFO.
//  - THE WAVEFORM ENGINE for bitbang, glitch, drive_rxd, collide and
//    stage: TIM2, whose CH3 is on PA2 and CH4 on PA3 (AF1, DS14540 table
//    14) - the link's own pads - a 32-bit counter at HCLK (TIM2 and TIM5
//    are this family's 32-bit general-purpose timers), so an edge is placed
//    to 4 ns with no prescaler and a run of 17 s never wraps. The pad is
//    re-muxed from the USART to the timer with the channel FORCED HIGH first
//    (both idle high: no edge), the channel turned to TOGGLE mode with CCR
//    preload off, its first compare written by the CPU and every later one
//    by GPDMA1 channel 0 on the channel's own compare request (RM0481 table
//    142: tim2_cc3_dma 74, tim2_cc4_dma 75), a word a request from a table
//    of ABSOLUTE compare values - no CPU between edges, no interrupt in the
//    run, no accumulation. The shortest interval the DMA can follow is the
//    floor below, measured. The cycle-counted loop is DECLINED for the
//    drawn shapes: a turn behind the flash's wait states is a function of
//    its alignment, and a stage pulse is a quarter of a bit at 1 Mbaud. The
//    plain BREAK (brk, and autobaud_tx's) is one low span the cycle counter
//    times on the pad's GPIO: two edges, each within a turn of the
//    counter's loop.
//  - HDSEL for onewire and collide (56.5.15): the single wire on PA2, this
//    board's TX wire, which the far board's SWAP puts its single wire on;
//    open drain on the pad's pull-up for the length of the action, PA3
//    dark meanwhile.
//  - REFUSED: the synchronous modes (a CK pad the pair has not wired),
//    flag_mpcm and flag_invert_xck, standby and hold_pad.
//  - NO INTERRUPT IN AN ACTION: the peer runs no SysTick; every deadline
//    and stamp is the DWT's cycle counter at 250 MHz, every deadline folded
//    into milliseconds as it runs (an action of 65 s outlasts the counter's
//    17 s), and the console's vector is quiet while an action runs: its
//    line per command is printed after the action, and drained before the
//    next action's ack. A stamp is late by one turn of the polling loop at
//    most (its listing: a few dozen cycles), never by a handler.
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
//   3 trace the commands | 4 the engine's self-test on PA2 (the far board
//   dark or listening)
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
#include "stm32h5/dma.hpp"
#include "stm32h5/dwt.hpp"
#include "stm32h5/flash.hpp"
#include "stm32h5/nvic.hpp"
#include "stm32h5/pin.hpp"
#include "stm32h5/tim.hpp"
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

constexpr uint16_t firmware_version = static_cast<uint16_t>((link::peer_stm32h5 << 8) | 0x02u);

// ---------------------------------------------------------------------------
// The link's pads, the instance, the engine, the time base
// ---------------------------------------------------------------------------

using Link = Usart<2>;
using TxPad = Pin<'A', 2>;   // USART2_TX AF7, TIM2_CH3 AF1
using RxPad = Pin<'A', 3>;   // USART2_RX AF7, TIM2_CH4 AF1
constexpr PinFunction link_af = PinFunction::af7;
constexpr PinFunction timer_af = PinFunction::af1;
constexpr PinSpeed link_speed = PinSpeed::medium;
constexpr uint32_t ker_hz = usart_kernel_clock_hz<SysClock>(UsartClock::pclk);
static_assert(ker_hz == 250'000'000u, "the peer's divisors and ticks assume PCLK1 at 250 MHz");
constexpr uint32_t cycles_ms = SysClock::hz / 1000u;
constexpr uint32_t cycles_us = SysClock::hz / 1'000'000u;

using Engine = Tim<2>;
static_assert(Engine::counter_bits == 32u, "the engine's edges are absolute 32-bit compares");
constexpr uint8_t tx_channel = 2;   // TIM2_CH3, 0-based as every channel verb
constexpr uint8_t rx_channel = 3;   // TIM2_CH4
/// RM0481 table 142: the GPDMA request of TIM2's compare on CH3 and CH4.
constexpr uint8_t tim2_cc3_request = 74;
constexpr uint8_t tim2_cc4_request = 75;
using EdgeDma = DmaChannel<1, 0>;
/// The channel this peer programs by hand: its tag owns it
/// (util/dma_owner.hpp, one tag a slot).
struct EdgeHand {};
static_assert(dma_claim<DmaSlotId<1, 0>, EdgeHand>);

uint32_t now() { return CycleCounter::now(); }

/// Milliseconds since boot from the cycle counter, folded at every call:
/// the counter wraps in 17 s, and every loop that waits calls this far
/// more often.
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

void spin_cycles(uint32_t n) {
    const uint32_t t0 = now();
    while (now() - t0 < n) {
    }
}

void spin_ms(uint32_t ms) { spin_cycles(ms * cycles_ms); }

/// A span of cycles in 24 MHz ticks (usart_link.hpp's TIME), and back.
uint32_t ticks_of(uint32_t cycles) { return static_cast<uint32_t>((uint64_t{cycles} * 12u) / 125u); }
uint32_t cycles_of(uint32_t ticks) { return static_cast<uint32_t>((uint64_t{ticks} * 125u + 6u) / 12u); }

// ---------------------------------------------------------------------------
// State
// ---------------------------------------------------------------------------

link::Decoder decoder;
link::Report last_report{};
uint32_t frame_us = 105;   ///< a 12-bit frame at the link's rate, in us (command mode's)
uint32_t last_byte_ms = 0; ///< the last byte the command channel heard
bool engaged = false;      ///< a frame checked out within rediscover_ms
bool wired = false;        ///< the pads are the USART's (proven), not dark
bool engine_ok = false;
uint32_t last_good_ms = 0; ///< the last frame that checked out, or an action's end
bool trace = false;
uint32_t commands = 0, actions = 0, naks = 0, refusals = 0, lines_skipped = 0;
uint32_t engine_runs = 0, engine_broken = 0;

// ---------------------------------------------------------------------------
// The link's configuration
// ---------------------------------------------------------------------------

/// What this end makes of a Cfg: the frame, the stop code, the divisor and
/// the oversampling, IrDA's register, and the rate as the fraction num /
/// den baud.
struct Setup {
    UartFormat format{};
    UartStop stop = UartStop::one;
    UsartPrescaler presc = UsartPrescaler::div1;
    uint16_t brr = 0;
    bool over8 = false;
    bool irda = false;
    IrdaConfig irda_cfg{};
    uint64_t num = 0;
    uint64_t den = 1;
};

/// A PSC code of GTPR from a span of 24 MHz ticks divided by `per`, in
/// kernel periods: 1..255 (code 0 is reserved, 56.8.10).
constexpr uint8_t psc_of(uint32_t ticks, uint32_t per) {
    const uint32_t v = static_cast<uint32_t>((uint64_t{ticks} * 125u) / 12u) / per;
    return static_cast<uint8_t>(v == 0u ? 1u : (v > 255u ? 255u : v));
}

constexpr std::optional<Setup> setup_of(const link::Cfg& c) {
    const bool ir = c.mode == link::Mode::ircom;
    if ((c.mode != link::Mode::async && !ir) || (c.flags & (link::flag_mpcm | link::flag_invert_xck)) != 0u ||
        c.parity > 2u) {
        return std::nullopt;
    }
    if (ir && (c.rate > 115'200u || c.stop != 1u || (c.flags & link::flag_clk2x) != 0u)) {
        return std::nullopt;   // 56.5.18: SIR to 115.2 kbaud, one stop bit, the OVER16 formula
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
    if (ir) {
        s.irda = true;
        if (c.txpl != 0u) {
            // Low power: the pulse is three PSC periods (56.5.18); txpl is
            // its length in 24 MHz ticks.
            s.irda_cfg.low_power = true;
            s.irda_cfg.prescaler = psc_of(c.txpl, 3u);
        } else {
            // Normal mode: PSC is the glitch filter alone - pulses under two
            // PSC periods are rejected; rxpl asks for that width.
            s.irda_cfg.prescaler = psc_of(c.rxpl, 2u);
        }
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
    if (ir) {
        return std::nullopt;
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

/// The block reset and programmed from a Setup, the pads off it; `hdsel`
/// joins the receiver to the transmitter's pad (56.5.15). False when a
/// verb refused.
bool program(const Setup& s, bool hdsel) {
    Link::bus_clock(true);
    Link::enable(false);
    Link::reset();
    if (!Link::kernel_clock(UsartClock::pclk) || !Link::configure(s.format, s.brr) ||
        (s.presc != UsartPrescaler::div1 && !Link::prescaler(s.presc)) ||   // configure() wrote PRESC 0
        (s.over8 && !Link::oversampling(true)) || (s.stop != UartStop::one && !Link::stop_bits(s.stop)) ||
        (!s.irda && !Link::fifo(true)) || (hdsel && !Link::half_duplex(true))) {
        return false;
    }
    if (s.irda && !Link::irda(s.irda_cfg)) {
        return false;
    }
    frame_us = static_cast<uint32_t>((12ull * s.den * 1'000'000u) / s.num) + 1u;
    Link::enable(true);
    // The idle frame TE sends: 11 bits at most at the rate (8E2), plus a
    // margin for the enable itself.
    spin_cycles(static_cast<uint32_t>((12ull * s.den * SysClock::hz) / s.num) + 5'000u);
    return true;
}

/// The link up from a Setup: PA2 an input on its pull-up while TE sends its
/// idle frame (the line stays high), the USART's after it. `dark` leaves
/// both pads without a pull and PA2 an input - the search's state.
bool link_up(const Setup& s, bool dark) {
    TxPad::input(dark ? PinPull::none : PinPull::up);
    if (!program(s, false)) {
        return false;
    }
    if (!dark) {
        TxPad::function(link_af, {.speed = link_speed});
    }
    RxPad::function(link_af, {.pull = dark ? PinPull::none : PinPull::up});
    flush_rx();
    wired = !dark;
    return true;
}

/// THE DESK'S SHARED WIRE is this board's TX wire (PA2), where the far
/// board's SWAP puts its single wire: HDSEL joins the receiver to PA2
/// (56.5.15), open drain on the pad's pull-up, the transmitter released
/// between frames - so the peer only ever pulls the wire low, and only to
/// reply. PA3 is dark meanwhile.
bool wire_join(const Setup& s) {
    TxPad::input(PinPull::up);
    RxPad::input(PinPull::none);
    if (!program(s, true)) {
        return false;
    }
    TxPad::function(link_af, {.pull = PinPull::up, .open_drain = true, .speed = link_speed});
    flush_rx();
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
    const uint32_t budget = (9u * frame_us + 5'000u) * cycles_us;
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
// The waveform engine: TIM2 toggling on its compares, GPDMA1 channel 0
// writing each next ABSOLUTE compare
// ---------------------------------------------------------------------------

/// The edge list: times in core cycles from the run's start, strictly
/// increasing, alternating FALL (even index) and RISE (odd) from an
/// idle-high line, ending on a rise. A stage of 64 frames of thirteen cells
/// with a pulse in each is some 1000 edges.
constexpr uint16_t edge_most = 1024;
uint32_t edges[edge_most];
uint32_t table[edge_most];   ///< the compares the DMA writes, absolute
uint16_t edge_n = 0;
bool edge_overflow = false;

void edges_clear() {
    edge_n = 0;
    edge_overflow = false;
}

/// Append a level change at `t`; a level the line already has is ignored.
void edge_level(uint32_t t, bool high) {
    const bool line_high = (edge_n & 1u) == 0u;
    if (high == line_high) {
        return;
    }
    if (edge_n >= edge_most) {
        edge_overflow = true;
        return;
    }
    edges[edge_n++] = t;
}

/// THE ENGINE'S FLOOR, in cycles of 250 MHz: the shortest interval between
/// two consecutive edges the DMA can follow - the compare matches, the
/// request reaches the GPDMA, the channel reads the next table entry from
/// SRAM and writes CCR across APB1, and only then may the counter reach the
/// new value. The console's '4' measures it on the STM32H523CE: two edges
/// 14 cycles apart play, 12 apart stall the channel (a compare written
/// behind the counter never matches), every run alike - a turn of 13 to 14
/// cycles with the CPU's sampling loop on the bus beside it. The floor is
/// twice that: 112 ns, a ninth of a bit at 1 Mbaud.
constexpr uint32_t engine_floor_cycles = 28;
/// The run's lead: from the counter's restart (EGR.UG) to the first
/// compare, the channel turned to toggle and the DMA started in between.
constexpr uint32_t lead_floor_cycles = 2'500;   // 10 us

bool engine_up() {
    Engine::init();
    if (!Engine::configure({.prescaler = 0, .period = 0xFFFF'FFFFu})) {
        return false;
    }
    for (const uint8_t ch : {tx_channel, rx_channel}) {
        if (!Engine::output_channel(ch, {.mode = TimOutputMode::force_active, .preload = false})) {
            return false;
        }
    }
    Engine::enable(true);
    Dma<1>::init();
    return EdgeDma::reset();
}

/// Play the list on channel `ch` (its pad already the timer's), `lead`
/// cycles from the counter's restart, no interval under `floor`. Returns
/// whether the run played whole: the DMA done without an error, the last
/// edge passed in time, the pad high at the end. While the DMA plays, the
/// CPU SAMPLES THE PAD and counts its transitions - the engine checked on
/// every run, not assumed: an edge the DMA wrote too late never comes (the
/// 32-bit counter does not wrap inside a run), so the channel stalls and
/// the bound ends the run. A list with an interval under a few turns of the
/// sampling loop is judged on its timing and end level alone.
template <typename Pad>
bool play(uint8_t ch, uint32_t lead, uint32_t floor = engine_floor_cycles) {
    if (edge_overflow || edge_n < 2u || (edge_n & 1u) != 0u) {
        return false;
    }
    if (lead < lead_floor_cycles) {
        lead = lead_floor_cycles;
    }
    uint32_t shortest = 0xFFFF'FFFFu;
    for (uint16_t i = 1; i < edge_n; ++i) {
        if (edges[i] <= edges[i - 1]) {
            return false;
        }
        const uint32_t d = edges[i] - edges[i - 1];
        if (d < shortest) shortest = d;
    }
    if (shortest < floor || lead + edges[edge_n - 1u] > 0x7FFF'FFFFu) {
        return false;
    }
    for (uint16_t i = 0; i < edge_n; ++i) {
        table[i] = lead + edges[i];
    }
    const bool judge_count = shortest >= 64u;
    const uint32_t last = table[edge_n - 1u];
    const uint32_t bound = last + cycles_ms;
    DmaBlock b{};
    b.source = reinterpret_cast<uint32_t>(&table[1]);
    b.destination = reinterpret_cast<uint32_t>(Engine::ccr_address(ch));
    b.bytes = 4u * (edge_n - 1u);
    b.source_width = DmaWidth::word;
    b.destination_width = DmaWidth::word;
    b.source_increment = true;
    b.destination_increment = false;
    b.source_port = 1;
    b.destination_port = 0;
    b.software_request = false;
    b.request = ch == tx_channel ? tim2_cc3_request : tim2_cc4_request;
    b.destination_request = true;
    b.priority = DmaPriority::high;
    if (!EdgeDma::reset() || !EdgeDma::load(b)) {
        return false;
    }
    Engine::update();   // CNT = 0
    (void)Engine::set_compare(ch, table[0]);
    (void)Engine::output_mode(ch, TimOutputMode::toggle);
    Engine::clear_flags(0xFFFF'FFFFu);
    EdgeDma::enable();
    Engine::interrupts(Engine::compare_dma(ch), true);

    const uint32_t c0 = now();
    // The line is high at the start: the sampler's first level is known,
    // not read - the first edge may come before the first look.
    bool prev = true;
    uint32_t seen = 0;
    bool ok = true;
    for (;;) {
        const bool level = Pad::read();
        if (level != prev) {
            ++seen;
            prev = level;
        }
        const uint32_t fl = EdgeDma::flags();
        if ((fl & DmaFlag::error) != 0u) {
            ok = false;
            break;
        }
        if ((fl & DmaFlag::complete) != 0u && Engine::count() > last) {
            break;
        }
        if (now() - c0 > bound) {
            ok = false;
            break;
        }
    }
    (void)Engine::output_mode(ch, TimOutputMode::force_active);
    Engine::interrupts(Engine::compare_dma(ch), false);
    (void)EdgeDma::reset();
    for (uint8_t k = 0; k < 4u; ++k) {
        const bool level = Pad::read();
        if (level != prev) {
            ++seen;
            prev = level;
        }
    }
    if (!Pad::read()) {
        ok = false;
    }
    if (judge_count && seen != edge_n) {
        ok = false;
    }
    ++engine_runs;
    if (!ok) {
        ++engine_broken;
    }
    return ok;
}

/// A pad from its USART function to the timer's, the channel forced high
/// already (no edge: the USART idles high too).
template <typename Pad>
void pad_to_timer(bool open_drain = false) {
    Pad::function(timer_af, {.pull = open_drain ? PinPull::up : PinPull::none, .open_drain = open_drain,
                             .speed = link_speed});
}

/// A bit at `rate` in sixteenths of a cycle: the unit every precomputed
/// edge is built from (sixteenths keep a bit's fraction from drifting over
/// a run).
uint32_t bit_q4(uint32_t rate) {
    if (rate == 0u) {
        rate = 9600u;
    }
    return static_cast<uint32_t>((uint64_t{SysClock::hz} * 16u) / rate);
}
uint32_t q4_cycles(uint32_t q4) { return (q4 + 8u) >> 4; }
bool bits_fit(uint32_t q, uint32_t n) { return n == 0u || q <= 0x7FFF'FFFFu / n; }

/// One 8N1 frame's ten cells from `at` (sixteenths of a cycle), cell
/// `cell` stretched by `pct`; returns the position after the stop bit.
uint32_t frame_edges(uint32_t at, uint32_t q, uint8_t value, int8_t cell, int8_t pct) {
    for (int8_t i = 0; i < 10; ++i) {
        const bool high = i == 0 ? false : (i == 9 ? true : ((value >> (i - 1)) & 1u) != 0u);
        edge_level(q4_cycles(at), high);
        int32_t w = static_cast<int32_t>(q);
        if (cell == i && pct != 0) {
            w += (static_cast<int32_t>(q) / 100) * pct;
        }
        if (w < 16 * static_cast<int32_t>(engine_floor_cycles)) w = 16 * static_cast<int32_t>(engine_floor_cycles);
        at += static_cast<uint32_t>(w);
    }
    return at;
}

/// A bit in 24 MHz ticks, for the Report's aux16 (bitbang's, stage's).
uint16_t bit_ticks(uint32_t q) {
    const uint32_t t = ticks_of(q4_cycles(q));
    return static_cast<uint16_t>(t > 0xFFFFu ? 0xFFFFu : t);
}

// ---------------------------------------------------------------------------
// The actions
// ---------------------------------------------------------------------------

/// A deadline of `ms` from now, in the folded milliseconds: the actions
/// outlast the cycle counter's 17 s.
struct Deadline {
    uint32_t t0;
    uint32_t ms;
    explicit Deadline(uint32_t m) : t0(ms_now()), ms(m) {}
    bool passed() const { return ms_now() - t0 >= ms; }
};

/// What a receive window saw.
struct Window {
    uint16_t count = 0;
    uint16_t sum = 0;
    uint8_t fe = 0, pe = 0, ore = 0;
    /// The span's ends (usart_link.hpp's robust_span): the first three
    /// stamps, and the last three, newest first.
    uint32_t head[3] = {0, 0, 0};
    uint32_t tail[3] = {0, 0, 0};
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
    // The deadline on the idle turn alone, in whole milliseconds caught up
    // from the cycle counter: one load and a compare a turn, no call, so the
    // turn that stamps stays short. A run of frames with no idle turn
    // between them is caught up at its end (the counter wraps in 17 s, and
    // no run of frames is that long without a turn between two of them).
    uint32_t mark = now();
    uint32_t left = ms;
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
            if (w.count < 3u) w.head[w.count] = stamp;
            w.tail[2] = w.tail[1];
            w.tail[1] = w.tail[0];
            w.tail[0] = stamp;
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
        if (now() - mark >= cycles_ms) {
            mark += cycles_ms;
            if (left == 0u || --left == 0u) {
                w.timed_out = true;
                break;
            }
        }
    }
    if (echo) {
        wait_tc();
    }
    (void)ms_now();   // the fold kept, for a window of more than 17 s
    return w;
}

uint16_t mask_of(const link::Cfg& c) {
    return c.bits >= link::bits9_low ? 0x1FFu : c.bits == 8u ? 0xFFu : c.bits == 7u ? 0x7Fu : 0x3Fu;
}

/// The value of frame i of `pattern` from `seed` (usart_link's patterns, the
/// numbered stream among them).
struct Gen {
    uint8_t pattern;
    link::Stream st;
    uint32_t i = 0;
    Gen(uint8_t p, uint8_t seed) : pattern(p), st(p == link::pattern_numbered ? link::pattern_fixed : p, seed) {}
    uint8_t next() {
        if (pattern == link::pattern_numbered) {
            return link::numbered_value(i++);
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
    const Deadline dl(a.ms);
    uint32_t sent = 0;
    for (uint16_t r = 0; r < repeats; ++r) {
        if (r != 0u) {
            if (dl.passed()) {
                timed_out = true;
                break;
            }
            wait_tc();
            spin_cycles(static_cast<uint32_t>(a.aux8) * 100u * cycles_us);
        }
        for (uint16_t i = 0; i < a.count; ++i) {
            const uint16_t v = static_cast<uint16_t>(g.next() & mask);
            while ((u.ISR & UsartFlag::txfnf) == 0u) {
                (void)ms_now();   // a repeat may outlast the counter's 17 s: the fold kept
            }
            u.TDR = v;
            ++sent;
        }
    }
    wait_tc();
    return sent;
}

/// THE BREAK: PA2 low for `sixteenths` sixteenths of a bit, from the GPIO
/// and the cycle counter, then high; the caller hands the pad back.
void hold_break(uint64_t sixteenths, const Setup& s) {
    const uint32_t cycles = static_cast<uint32_t>((sixteenths * s.den * SysClock::hz) / (16u * s.num));
    TxPad::output(true, {.speed = link_speed});
    TxPad::clear();
    spin_cycles(cycles);
    TxPad::set();
}

/// Address frames (the ninth bit set) and their data frames, per group:
/// the pairs after the Params.
void run_send_mpcm(link::Report& r, const link::Params& a, const uint8_t* pairs, uint8_t pairs_len) {
    uint8_t seq = a.value;
    const uint8_t groups = a.groups <= pairs_len / 2u ? a.groups : static_cast<uint8_t>(pairs_len / 2u);
    for (uint8_t g = 0; g < groups; ++g) {
        const uint16_t addr = static_cast<uint16_t>(0x100u | pairs[2 * g]);
        put1(addr);
        r.sum = static_cast<uint16_t>(r.sum + addr);
        ++r.count;
        for (uint8_t k = 0; k < pairs[2 * g + 1]; ++k) {
            const uint16_t v = seq++;
            put1(v);
            r.sum = static_cast<uint16_t>(r.sum + v);
            ++r.count;
        }
    }
    wait_tc();
}

/// The foreign sender: a break of aux16 bit times (16 by default), two
/// bits of idle, then the sync character and aux8 payload frames 0xA0,
/// 0xA1 ... from the USART at the commanded rate, the crystal's.
void run_autobaud_tx(link::Report& r, const link::Params& a, const Setup& s) {
    const uint32_t n = a.aux16 != 0u ? a.aux16 : 16u;
    hold_break(uint64_t{n} * 16u, s);
    spin_cycles(static_cast<uint32_t>((2ull * s.den * SysClock::hz) / s.num));
    TxPad::function(link_af, {.speed = link_speed});
    put1(a.value);   // the sync field
    r.sum = a.value;
    ++r.count;
    for (uint8_t k = 0; k < a.aux8; ++k) {
        const uint8_t v = static_cast<uint8_t>(0xA0 + k);
        put1(v);
        r.sum = static_cast<uint16_t>(r.sum + v);
        ++r.count;
    }
    wait_tc();
    r.aux16 = Link::brr();
}

/// `count` frames of `value` with a clean four-bit idle between them, and
/// aux16 bit times of break ahead (0 = none) - the whole run precomputed,
/// then played by the engine on `Pad`. The Report's aux16 is a bit's
/// nominal length in 24 MHz ticks.
template <typename Pad>
void run_bitbang(link::Report& r, const link::Params& a, uint8_t ch) {
    const uint32_t q = bit_q4(a.cfg.rate);
    if (!bits_fit(q, static_cast<uint32_t>(a.aux16) + 16u * a.count + 2u)) {
        r.flags |= link::report_cfg_failed;
        return;
    }
    edges_clear();
    uint32_t at = 0;
    if (a.aux16 != 0u) {
        edge_level(0, false);
        at = q * a.aux16;
        edge_level(q4_cycles(at), true);
        at += 2u * q;
    }
    for (uint16_t i = 0; i < a.count; ++i) {
        at = frame_edges(at, q, a.value, a.cell, a.pct);
        at += 4u * q;
        r.sum = static_cast<uint16_t>(r.sum + a.value);
        ++r.count;
    }
    if (edge_overflow) {
        r.flags |= link::report_cfg_failed;
        return;
    }
    pad_to_timer<Pad>();
    if (!play<Pad>(ch, q4_cycles(2u * q))) {
        r.flags |= link::report_mismatch;
    }
    r.aux16 = bit_ticks(q);
}

/// `count` low pulses of aux16 ticks, aux8 microseconds apart, on PA2.
void run_glitch(link::Report& r, const link::Params& a) {
    const uint32_t w = cycles_of(a.aux16 != 0u ? a.aux16 : 1u);
    const uint32_t gap = static_cast<uint32_t>(a.aux8 ? a.aux8 : 1u) * cycles_us;
    edges_clear();
    uint32_t at = 0;
    for (uint16_t i = 0; i < a.count; ++i) {
        edge_level(at, false);
        edge_level(at + w, true);
        at += w + gap;
    }
    if (edge_overflow || w < engine_floor_cycles) {
        // Narrower than the DMA can follow, or more edges than the table:
        // a capability this engine has not got.
        r.flags |= link::report_cfg_failed;
        return;
    }
    pad_to_timer<TxPad>();
    if (!play<TxPad>(tx_channel, lead_floor_cycles)) {
        r.flags |= link::report_mismatch;
    }
    r.count = a.count;
    r.aux16 = a.aux16;
}

/// stage (usart_link.hpp): a frame train drawn whole by the engine on PA2
/// - every cell of every frame from usart_link's own cell table, the
/// PULSE inside each frame (the line driven to the level opposite its
/// cell's for aux8 per cent of a bit, from pct per cent into cell `cell`),
/// the idle between frames in sixteenths of a bit - at the crystal's
/// cycles, so the rate is the crystal's and not a divisor's. Each frame
/// is a run of boundaries in time order (its cell starts, the pulse's two
/// ends, the next slot's start), the level at each one read off the
/// frame: the edge list holds only real changes (edge_level drops the
/// rest). Refused where the engine cannot draw it: a pulse narrower than
/// the floor, or more edges than the table holds.
void run_stage(link::Report& r, const link::Params& a) {
    const uint8_t data = a.cfg.bits >= link::bits9_low ? 9u : a.cfg.bits;
    const uint8_t parity = a.cfg.parity;
    if (data < 5u || data > 9u || parity > 2u || (a.cfg.stop != 1u && a.cfg.stop != 2u)) {
        r.flags |= link::report_cfg_failed;
        return;
    }
    const uint8_t cells = static_cast<uint8_t>(1u + data + (parity != 0u ? 1u : 0u) + a.cfg.stop);
    const uint32_t q = bit_q4(a.cfg.rate);
    const uint32_t gap = static_cast<uint32_t>((uint64_t{q} * a.aux16) / 16u);
    const uint32_t slot = q * cells + gap;
    const bool pulse = a.cell >= 0 && a.cell < static_cast<int8_t>(cells) && a.aux8 != 0u && a.pct >= 0 &&
                       a.pct < 100;
    const uint32_t p0 = pulse ? q * static_cast<uint8_t>(a.cell) +
                                    static_cast<uint32_t>((uint64_t{q} * static_cast<uint8_t>(a.pct)) / 100u)
                              : 0u;
    const uint32_t p1 = pulse ? p0 + static_cast<uint32_t>((uint64_t{q} * a.aux8) / 100u) : 0u;
    if (!bits_fit(slot, a.count + 1u) || (pulse && (q4_cycles(p1 - p0) < engine_floor_cycles || p1 > slot))) {
        r.flags |= link::report_cfg_failed;
        return;
    }
    const uint16_t dmask = static_cast<uint16_t>((1u << data) - 1u);
    edges_clear();
    link::Stream st(a.pattern, a.value);
    uint32_t at = 0;
    for (uint16_t i = 0; i < a.count; ++i) {
        const uint16_t v = static_cast<uint16_t>(st.next() & dmask);
        // The boundaries in time order: the cell starts (the last one the
        // idle's), the pulse's two ends merged in where they fall.
        uint32_t when[link::stage_cells_most + 3];
        uint8_t n = 0;
        for (uint8_t k = 0; k <= cells; ++k) {
            when[n++] = q * k;
        }
        if (pulse) {
            for (const uint32_t tt : {p0, p1}) {
                uint8_t j = n++;
                while (j != 0u && when[j - 1u] > tt) {
                    when[j] = when[j - 1u];
                    --j;
                }
                when[j] = tt;
            }
        }
        // The pulse's level is the opposite of ITS cell's in THIS frame.
        const bool pulse_level = pulse && !link::stage_cell_high(v, data, parity, static_cast<uint8_t>(a.cell));
        for (uint8_t j = 0; j < n; ++j) {
            const uint32_t tt = when[j];
            const bool level = (pulse && tt >= p0 && tt < p1) ? pulse_level
                               : tt >= q * cells            ? true
                                                            : link::stage_cell_high(v, data, parity,
                                                                                    static_cast<uint8_t>(tt / q));
            edge_level(q4_cycles(at + tt), level);
        }
        at += slot;
        r.sum = static_cast<uint16_t>(r.sum + v);
        ++r.count;
    }
    if (edge_overflow) {
        r.flags |= link::report_cfg_failed;
        return;
    }
    for (uint16_t i = 1; i < edge_n; ++i) {
        if (edges[i] - edges[i - 1] < engine_floor_cycles) {
            r.flags |= link::report_cfg_failed;   // two edges closer than the engine follows
            return;
        }
    }
    pad_to_timer<TxPad>();
    if (!play<TxPad>(tx_channel, q4_cycles(2u * q))) {
        r.flags |= link::report_mismatch;
    }
    r.aux16 = bit_ticks(q);
}

/// onewire: every frame heard on the shared wire answered with its
/// complement, after a guard of four bits at the wire's rate (the DUT turns
/// its line round only after its stop bit is out); the reply's own echo
/// (HDSEL hears the pad) waited for, two bit times at most, and flushed.
void run_onewire(link::Report& r, const link::Params& a, const Setup& s) {
    const uint32_t bit = static_cast<uint32_t>((s.den * SysClock::hz) / s.num);
    USART_TypeDef& u = Link::regs();
    const Deadline dl(a.ms);
    while (r.count < a.count) {
        const uint32_t st = u.ISR;
        if ((st & UsartFlag::rxne) != 0u) {
            if ((st & UsartFlag::receive_errors) != 0u) {
                u.ICR = st & UsartClear::receive_errors;   // before the pop
                if ((st & UsartFlag::fe) != 0u) r.ferr = sat_inc(r.ferr);
                if ((st & UsartFlag::pe) != 0u) r.perr = sat_inc(r.perr);
                if ((st & UsartFlag::ore) != 0u) r.ovf = sat_inc(r.ovf);
            }
            const uint16_t d = static_cast<uint16_t>(u.RDR);
            r.sum = static_cast<uint16_t>(r.sum + (d & 0xFFu));
            ++r.count;
            spin_cycles(4u * bit);
            put1(static_cast<uint16_t>((d ^ 0xFFu) & 0xFFu));
            wait_tc();
            const uint32_t c0 = now();
            while ((u.ISR & UsartFlag::rxne) == 0u && now() - c0 < 2u * bit) {
            }
            flush_rx();
            continue;
        }
        if (dl.passed()) {
            r.flags |= link::report_timed_out;
            break;
        }
    }
}

/// collide: one trigger frame waited for on the shared wire, then `value`
/// put into the DUT's NEXT frame aux16 microseconds later - OPEN DRAIN: PA2
/// handed to TIM2_CH3 as an open-drain output on its pull-up, so the
/// engine's high is a release and its low a pull.
void run_collide(link::Report& r, const link::Params& a) {
    const uint32_t q = bit_q4(a.cfg.rate ? a.cfg.rate : link::command_baud);
    edges_clear();
    (void)frame_edges(0, q, a.value, -1, 0);   // ends on its stop bit: high
    const uint32_t lead = static_cast<uint32_t>(a.aux16) * cycles_us;
    USART_TypeDef& u = Link::regs();
    const Deadline dl(a.ms);
    while (!dl.passed()) {
        const uint32_t st = u.ISR;
        if ((st & UsartFlag::rxne) != 0u) {
            if ((st & UsartFlag::receive_errors) != 0u) {
                u.ICR = st & UsartClear::receive_errors;   // before the pop
            }
            (void)u.RDR;
            ++r.count;
            pad_to_timer<TxPad>(true);
            if (!play<TxPad>(tx_channel, lead)) {
                r.flags |= link::report_mismatch;
            }
            TxPad::function(link_af, {.pull = PinPull::up, .open_drain = true, .speed = link_speed});
            r.aux16 = a.value;
            return;
        }
    }
    r.flags |= link::report_timed_out;
}

void run_action(const link::Frame& f) {
    const link::Params a = link::get_params(f.data);
    link::Report r{};
    r.op = link::byte_of(f.op);
    const uint32_t t_start = ms_now();
    // The drawn shapes run on the engine, not the USART; the shared wire is
    // 8N1 at the Cfg's rate whatever else the Cfg says.
    const bool drawn = f.op == Op::bitbang || f.op == Op::glitch || f.op == Op::drive_rxd || f.op == Op::stage;
    const bool on_wire = f.op == Op::onewire || f.op == Op::collide;
    const bool engined = drawn || f.op == Op::collide;
    link::Cfg wire_cfg{};
    wire_cfg.rate = a.cfg.rate != 0u ? a.cfg.rate : link::command_baud;
    const std::optional<Setup> s = on_wire ? setup_of(wire_cfg) : setup_of(a.cfg);
    const bool known = f.op == Op::set_link || f.op == Op::echo || f.op == Op::sink || f.op == Op::send ||
                       f.op == Op::blast || f.op == Op::brk || f.op == Op::calibrate || f.op == Op::send_mpcm ||
                       f.op == Op::autobaud_tx || drawn || on_wire;
    const bool numbered = a.pattern == link::pattern_numbered;
    if (!known || (engined && !engine_ok) || (!drawn && (a.cfg.apply != 0u || on_wire) && !s) ||
        f.len < link::params_size ||
        (numbered && uint32_t{a.count} * (f.op == Op::blast && a.aux16 != 0u ? a.aux16 : 1u) >
                         link::numbered_frames_most)) {
        r.flags = link::report_cfg_failed;
        ++refusals;
        last_report = r;
        return;
    }
    const Setup cur = !drawn && (a.cfg.apply != 0u || on_wire) ? *s : command_setup;
    const bool up = drawn ? true : on_wire ? wire_join(cur) : link_up(cur, false);
    if (!up) {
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
            r.span = w.count >= 2u ? ticks_of(link::robust_span(w.head, w.tail, w.count)) : 0u;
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
        case Op::send_mpcm:
            spin_ms(link_h5::traffic_lead_ms);
            run_send_mpcm(r, a, f.data + link::params_size,
                          static_cast<uint8_t>(f.len > link::params_size ? f.len - link::params_size : 0u));
            break;
        case Op::brk:
            spin_ms(link_h5::traffic_lead_ms);
            hold_break(uint64_t{a.count} * 16u + a.aux8, cur);
            spin_ms(1);
            TxPad::function(link_af, {.speed = link_speed});
            r.count = a.count;
            r.aux16 = Link::brr();
            break;
        case Op::autobaud_tx:
            spin_ms(link_h5::traffic_lead_ms);
            run_autobaud_tx(r, a, cur);
            break;
        case Op::bitbang:
            spin_ms(link_h5::traffic_lead_ms);
            run_bitbang<TxPad>(r, a, tx_channel);
            break;
        // The DUT's TX pad is reached through this board's RX pad on the
        // crossed pair: the bit-banger drives THE OTHER BOARD's TX wire.
        case Op::drive_rxd:
            spin_ms(link_h5::traffic_lead_ms);
            run_bitbang<RxPad>(r, a, rx_channel);
            break;
        case Op::glitch:
            spin_ms(link_h5::traffic_lead_ms);
            run_glitch(r, a);
            break;
        case Op::stage:
            spin_ms(link_h5::traffic_lead_ms);
            run_stage(r, a);
            break;
        case Op::onewire:
            spin_ms(link_h5::window_lead_ms);
            flush_rx();
            run_onewire(r, a, cur);
            break;
        case Op::collide:
            spin_ms(link_h5::window_lead_ms);
            flush_rx();
            run_collide(r, a);
            break;
        default: {   // set_link: the link as commanded until the bound
            spin_ms(a.ms);
            break;
        }
    }
    if ((r.flags & link::report_cfg_failed) != 0u) {
        r.flags = static_cast<uint8_t>(r.flags & ~link::report_ran);
        ++refusals;
    }
    const uint32_t took = ms_now() - t_start;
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
    print(console, "usart_peer: ? help | i status | 0 back to command mode, dark | 3 trace (each report's figures) "
                   "| 4 engine self-test on PA2",
          crlf);
}

void status() {
    print(console, "  USART2 enabled=", Link::enabled(), " ISR=", hex(Link::status()), " BRR=", Link::brr(),
          " wired=", wired, " engaged=", engaged, " PA2 ", TxPad::read() ? "high" : "LOW", " PA3 ",
          RxPad::read() ? "high" : "LOW", crlf);
    print(console, "  commands=", commands, " actions=", actions, " naks=", naks, " refusals=", refusals,
          " console lines skipped=", lines_skipped, "; engine ", engine_ok ? "up" : "DOWN", ", runs ", engine_runs,
          " broken ", engine_broken, crlf);
    print(console, "  last report: op=", hex(last_report.op), " count=", last_report.count, " sum=",
          hex(last_report.sum), " fe=", last_report.ferr, " pe=", last_report.perr, " ore=", last_report.ovf,
          " flags=", hex(last_report.flags), " aux16=", last_report.aux16, " span=", last_report.span,
          " ms=", last_report.ms, crlf);
}

/// Console '4': the engine on PA2 alone - two glitches of w cycles for w
/// from 8 to 64, played with the floor lowered under them (the floor's
/// own measurement: a run under the DMA's turn stalls and says BROKEN),
/// then four pulses of 300 ticks and a 9600-baud 0x55
/// frame at the floor in force, each run's verdict printed. PA2 meets the
/// far board's RX, an input: run it with that board dark or listening.
void engine_self_test() {
    wait_tc();
    TxPad::output(true, {.speed = link_speed});
    pad_to_timer<TxPad>();
    for (const uint32_t w : {8u, 10u, 12u, 14u, 16u, 20u, 28u, 64u}) {
        edges_clear();
        edge_level(0, false);
        edge_level(w, true);
        edge_level(w + 5'000u, false);
        edge_level(w + 5'000u + w, true);
        const bool ok = play<TxPad>(tx_channel, lead_floor_cycles, 4u);
        print(console, "  two glitches of ", w, " cycles: ", ok ? "played" : "BROKEN", crlf);
    }
    edges_clear();
    uint32_t at = 0;
    for (uint8_t i = 0; i < 4; ++i) {
        edge_level(at, false);
        edge_level(at + cycles_of(300), true);
        at += cycles_of(2400);
    }
    (void)frame_edges(at * 16u, bit_q4(9600), 0x55, -1, 0);
    const uint16_t n = edge_n;
    const bool ok = play<TxPad>(tx_channel, lead_floor_cycles);
    print(console, "  four pulses of 300 ticks and a 9600-baud 0x55: ", n, " edges, ", ok ? "whole" : "BROKEN",
          crlf);
    (void)go_command(!wired);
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
    // The pads dark first, then the engine under them: TIM2's channels
    // forced high, and no pad handed to them until an action does.
    TxPad::input(PinPull::none);
    engine_ok = engine_up();
    const bool link_ok = go_command(true);
    print(console, "link=", link_ok ? "up, listening" : "FAILED",
          " engine=", engine_ok ? "TIM2 and GPDMA1 channel 0" : "FAILED", crlf);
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
                } else if (c == '4') {
                    engine_self_test();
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
