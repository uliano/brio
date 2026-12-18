// test_stm32h5_i2c - the reference bench suite for the STM32H5's I2C
// (stm32h5/i2c.hpp, RM0481 ch. 53): the resource, the host on the
// interrupt and on the GPDMA's engines, the client - the last through the
// STM32H5 `twi_peer` on the other board of the pair, and this board's own
// client served by the peer's host.
//
// A test_<target>_<subject> suite is a menu of single-letter tests over the
// console, judged by brio's "ALL: N pass, M fail" grammar
// (util/testbench.hpp). Two sets: `z` runs the letters one board judges
// alone, `y` the letters that need the peer.
//
// THE BUS: PB6 (SCL) and PB7 (SDA), straight to the other board's same
// pads, with pull-ups to one board's 3.3 V (stm32h5pair::i2c_pullup_ohm,
// stm32h5_pair.hpp, 1.5 kOhm on every pair): I2C1 at AF4, I2C4 at AF6, on
// both boards. The single-board letters put tenures on the same
// wires, addressed to nobody (twi_link's deaf_addr, 0x5D), with the other
// board on its console or on `twi_peer` in command mode, whose client
// answers 0x6B alone; no letter drives B6/B7 push-pull or walks their
// pulls (the external pull-ups sit there); letter d's I2C2 and I2C3 run on
// pads of their own (the pads section). A loop of two instances of
// one board is not possible on this wiring: a pad takes one alternate
// function at a time (RM0481 13.3.2's AFR), and no wire joins a second
// pair of pads to PB6/PB7. The STM32H523 has no I2C4: there every I2C4
// host leg is compiled out with a printed line, and the verdicts name
// I2C1's hosts alone.
//
// THE DERIVED BUS FACTS every rate bound below uses, from the pull-up R the
// pair header states (stm32h5pair::i2c_pullup_ohm). 1.5 kOhm to 3.3 V sinks
// (3.3 - 0.4) / 1.5 kOhm = 1.93 mA at VOL = 0.4 V; the
// bus capacitance is estimated at most 100 pF (two boards' pads, about 10
// pF, and some 40 cm of flying wire and breadboard). What the SCL period
// sees is the rise from 0 V to VIH = 0.7 VDD, R x C x ln(1/0.3) = 1.2 x R x
// C, 180 ns at that estimate under 1.5 kOhm
// (rise_to_vih_ns, which the ceilings below charge); the standard's tr is
// the 30 % to 70 % transition, R x C x ln(0.7/0.3) = 0.85 x R x C, within
// Fm+'s 120 ns below 94 pF under 1.5 kOhm.
// Letter c prints the bound its PCLK periods put on the capacitance.
//
// THE PEER THE `y` SET NEEDS is the pair's partner
// (stm32h5pair::peer_kind, `partner` below) on `twi_peer`. An STM32H5 peer,
// for every leg an STM32H562 one: letter p judges its ident, and the
// letters past it speak twi_link_h5.hpp's additions. On an STM32H523
// build with an STM32H5 partner letters q and v ask the peer's I2C4 client
// only when the ident names the STM32H5 peer; the ident names no part, so
// an STM32H523 peer is asked and refuses those legs. An STM32G0 peer (the STM32H523CE's partner,
// the STM32G0B1CB) serves the additions its silicon has; the legs it has
// not (I2C4, ADDRACLR and STOPFACLR, the CSI) are compiled out for it, each
// printing its reason, and letter s's and h's bounds count its HSI16.
//
// THE KERNEL CLOCKS' RATES: the PCLK is the core's own clock (PLL1 from the
// board's 8 MHz crystal), exact against the cycle counter; the HSI is within
// 1.6 % (DS14258 table 45, calibration and drift together) and the CSI within
// 5.6 % (table 46), and every bound below on a period they time takes that.
//
// The hosts' kernel clock is the HSI at 32 MHz (the driver's default)
// unless a letter says otherwise; letters c and v take PLL3's R output at
// 50 MHz, from the crystal like the PCLK and as exact against the cycle
// counter.
//
// What is exercised, letter by letter:
//   a  the four instances' registers out of reset; the three CR1 bits this
//      generation adds; what PE write-protects; the kernel-clock field
//   b  the refusals: reserved addresses (nothing on the wire), `dma` on an
//      engineless host, a speed the kernel cannot make, the configuration
//      rules, the wake's conditions
//   c  the timing on the wire: SCL's period measured on the pad against
//      the arithmetic's floor and its derived ceiling, four kernels
//   d  the address NACK: every shape, I2C1 and I2C4, both mechanisms,
//      one interrupt a tenure, the bus and TXDR clean after; I2C2 and I2C3
//      on pads of their own under the pads' own pull-ups, at Sm on the
//      interrupt, each pad's level printed first and an instance whose pad
//      reads low under its pull-up skipped
//   f  recover(), unstick() on a healthy wire, the idle sweep
// The peer letters (`y`):
//   p  the peer: a ping, its ident
//   q  integrity: I2C1 and I2C4 hosts, interrupt and dma, against I2C1 and
//      I2C4 clients, writes, reads, a write-then-read, three speeds
//   n  NACKs: a data byte refused mid-write, an address nobody holds, then a
//      clean tenure on the same engines
//   s  clock stretching by a slow target: the tenure's time against the
//      holds that stretch it, every byte intact, both mechanisms
//   r  the reserved addresses against a target that acknowledges every
//      address: none reaches the wire
//   t  10-bit addressing on the resource against a 10-bit client: write,
//      read with the full header, a write-then-read with HEAD10R; what a
//      10-bit header nobody answers does
//   g  the rates with a target: 255-byte tenures at Sm, Fm and Fm+, and at
//      Fm+ again with the Fm+ drive on both ends, against the wire's period
//   u  ADDRACLR and STOPFACLR in the target's path: a target on the GPDMA
//      alone, with and without each
//   e  ES0565 2.14.1 staged: a setup time under the target's kernel period
//   k  the cost: core cycles a pumped byte, the pump's fixed part, the
//      engines' whole cost, at Sm, Fm and Fm+; the pump against the wire
//   v  the hosts on PLL3's R (50 MHz, the suite's clock type asks for it):
//      I2C1 and I2C4, interrupt and dma, against I2C1 and I2C4 clients at
//      Sm and Fm, every byte; Fm+ printed; the kernel field and rate
//   w  this board's client written and read by the peer's host, polled
//      and then driven from its two vectors (isr(), error_isr())
//   x  the wake from Stop: this board's client woken by the peer's host
//      addressing it, the write whole once the clock is back
//   j  the contention test: the engines under twelve copy engines (GPDMA
//      memory-to-memory blocks), every byte, every interrupt, every answer;
//      then the copies above the receive channel, started for each short
//      read's last byte, which comes late at STOPF: i2c_ok exact or
//      i2c_dma_fault, never a wrong byte under i2c_ok, the late rate printed
//   l  a transfer error on the engines: a write whose channel reads past the
//      SRAMs, a read whose channel writes to the core's private bus; the
//      status, the bus released within a byte and the STOP, the peer's
//      count of matches and STOPs, the next tenure exact with no recover()
//   h  held lines: the peer stretches SCL 60 ms at the address (no
//      completion within 20 ms, recover() under the hold, both lines sampled
//      under it and after, and the arbiter's next request started at once
//      under the hold - a probe of nobody, no unstick() - judged by its
//      status, i2c_line_held inside start(), and the peer's count; then
//      unstick() inside the stretch, answering i2c_unstick_clock_held with
//      nothing driven); the peer holds SDA (a tenure into it answered
//      i2c_bus_busy inside start(), then after a PE cycle i2c_line_held
//      inside start(), no SCL fall at the peer, the bus free at the peer's
//      STOP); SDA held until three SCL falls (unstick()); a tenure exact
//      after each
//
// build: boards = h562rg,h562vg,h523ce
// build: monitor_speed = 115200

#include <stdint.h>

#include <span>

#include "board.hpp"
#include "stm32h5/clock.hpp"
#include "stm32h5/dma.hpp"
#include "stm32h5/dwt.hpp"
#include "stm32h5/i2c.hpp"
#include "stm32h5/nvic.hpp"
#include "stm32h5/pin.hpp"
#include "stm32h5/platform.hpp"
#include "stm32h5/pwr.hpp"
#include "stm32h5/sleep.hpp"
#include "stm32h5/ticker.hpp"
#include "stm32h5/usart.hpp"
#include "util/print.hpp"
#include "util/test_wait.hpp"
#include "util/testbench.hpp"

#include "copy_load_h5.hpp"
#include "stm32h5_pair.hpp"
#include "twi_link_h5.hpp"

/// The board's clock, 250 MHz from the 8 MHz crystal, with PLL3's R output
/// at 50 MHz from the same crystal for letters c and v.
using SysClock = brio::Clock<brio::ClockSource::pll_hse, 250'000'000, board::hse_hz, brio::HseMode::crystal,
                             brio::PllOutputs{.pll3_r = 50'000'000}>;
constexpr SysClock clock{};

namespace {

using namespace brio;
using twilink::Op;

struct Ruler {
    static uint32_t now() { return CycleCounter::now(); }
    static constexpr uint32_t hz() { return SysClock::hz; }
};
static_assert(CycleRuler<Ruler>);

constexpr UartPins console_pins{.tx = board::console_tx, .rx = board::console_rx};
using Serial = Uart<board::console_usart, console_pins>;
constexpr Serial serial;
TwoKeyTestBench<Serial, 'y'> bench;

/// THE PARTNER (stm32h5pair::peer_kind): the peer the far board runs,
/// decided at compile time. The STM32H5 peer (kind 0x0A) serves every leg
/// here; the STM32G0 peer (kind 0x03, the STM32G0B1CB beside the
/// STM32H523CE) has no I2C4, no ADDRACLR or STOPFACLR and no CSI (RM0444
/// ch. 32 and 5), so the legs that ask for them are compiled out for it,
/// each with a line saying so.
constexpr uint8_t partner = stm32h5pair::peer_kind;
constexpr bool partner_g0 = partner == twilink::peer_stm32g0;
static_assert(partner == twilink::peer_stm32h5 || partner_g0,
              "test_stm32h5_i2c: the peer letters are written for an STM32H5 or an STM32G0 partner");

bool drain_console() { return console_drain<Ruler, Serial>(); }
void settle_ms(uint32_t ms) { spin_us<Ruler>(ms * 1000u); }

// =============================================================================
// The pads, the hosts, the vectors
// =============================================================================

constexpr I2cPins pins1{.scl = {'B', 6, PinFunction::af4}, .sda = {'B', 7, PinFunction::af4}};
using Host1 = I2cHost<1, pins1>;
using Host1D = I2cHost<1, pins1, DmaTxEngine<1, 0>, DmaRxEngine<1, 1>>;
#if defined(I2C4_BASE)
constexpr I2cPins pins4{.scl = {'B', 6, PinFunction::af6}, .sda = {'B', 7, PinFunction::af6}};
using Host4 = I2cHost<4, pins4>;
using Host4D = I2cHost<4, pins4, DmaTxEngine<1, 2>, DmaRxEngine<1, 3>>;
#endif
using Client1 = I2cClient<1, pins1>;
using Raw1 = I2c<1>;
#if defined(I2C4_BASE)
using Raw4 = I2c<4>;
#endif
using SclPin = Pin<'B', 6>;
using SdaPin = Pin<'B', 7>;

// I2C2 and I2C3 for letter d, each on its own pads, pulled up by the pads'
// own pull-ups (no resistor on any of them): I2C2 on PB10 (SCL) and PB12
// (SDA), I2C3 on PA8 (SCL) and PC9 (SDA), all at AF4 (DS14258 table 15).
// The STM32H523's LQFP48 bonds no PC9: I2C3's SDA is PB4 there, at AF9
// (DS14540 table 15), a pad no wire reaches.
// PB11, I2C2's other SDA, is not bonded on either package; PA8 is I2C3's
// one SCL bonded on both. PB10 and PB12 reach no wire; PC9 also runs to the
// board's microSD socket (SDMMC1_D1), which must hold no card (its trace is
// counted in letter d's 20 pF); PA8 is the pair's fifth SPI wire, so the far
// board must leave its PA8 undriven (twi_peer and console do: a pad out of
// reset is analog).
constexpr I2cPins pins2{.scl = {'B', 10, PinFunction::af4}, .sda = {'B', 12, PinFunction::af4}};
constexpr I2cPins pins3 = board::is("h523ce")
                              ? I2cPins{.scl = {'A', 8, PinFunction::af4}, .sda = {'B', 4, PinFunction::af9}}
                              : I2cPins{.scl = {'A', 8, PinFunction::af4}, .sda = {'C', 9, PinFunction::af4}};
using Host2 = I2cHost<2, pins2>;
using Host3 = I2cHost<3, pins3>;

/// The address nobody on this bus holds (twi_link.hpp's deaf_addr).
constexpr uint8_t nobody = twilink::deaf_addr;
/// The address the peer's client takes in the serve actions.
constexpr uint8_t peer_addr = 0x42;
/// The fault code tenure() answers when its own bound ran out.
constexpr uint8_t tenure_timed_out = 0xEE;

enum class Live : uint8_t { none, h1, h1d, h4, h4d, h2, h3, client, client_irq };
volatile uint32_t wake_entries = 0;
volatile Live live = Live::none;
volatile bool host_done = false;
volatile uint8_t host_status = 0;

/// What the vectors saw: entries per line. The glue counts and nothing else
/// (letter k's cost figures carry it: one load, add and store an entry).
struct Tally {
    volatile uint32_t ev;
    volatile uint32_t er;
    volatile uint32_t dma;
    void clear() {
        ev = 0;
        er = 0;
        dma = 0;
    }
};
Tally tally{};

template <typename H>
constexpr Live live_of() {
    if constexpr (std::is_same_v<H, Host1>) {
        return Live::h1;
    } else if constexpr (std::is_same_v<H, Host1D>) {
        return Live::h1d;
#if defined(I2C4_BASE)
    } else if constexpr (std::is_same_v<H, Host4>) {
        return Live::h4;
#endif
    } else if constexpr (std::is_same_v<H, Host2>) {
        return Live::h2;
    } else if constexpr (std::is_same_v<H, Host3>) {
        return Live::h3;
    } else {
        return Live::h4d;
    }
}

void release_all() {
    live = Live::none;
    Host1::release();
    Host1D::release();
#if defined(I2C4_BASE)
    Host4::release();
    Host4D::release();
#endif
    Host2::release();
    Host3::release();
    Client1::release();
}

/// The pair's bus as a program would state it to init() (I2cBusTiming):
/// rise pair_rise_ns, the 30 % to 70 % rise of the bus letter c bounds
/// (at most 67 pF on the H562 pair's PCLK periods) rounded up to 25 ns:
/// 0.85 x 1.5 kOhm x 67 pF = 85 ns, so 100; fall 120 ns, Fm+'s tf(max),
/// which only raises SDADEL; setup 250 ns, Sm's tSU;DAT(min), the strictest
/// row, since one statement serves the three speeds. It makes Sm on the 250
/// MHz PCLK: 100 + 250 ns of tSCLDEL fit the field's 1024.
constexpr uint32_t pair_rise_ns =
    ((85u * stm32h5pair::i2c_pullup_ohm * 67u / 100u + 999u) / 1000u + 24u) / 25u * 25u;
constexpr I2cBusTiming pair_bus{.rise_ns = pair_rise_ns, .fall_ns = 120, .setup_ns = 250, .sync_ns = 0};

/// Host H up on the pair's pads on kernel k (with the pair's stated bus when
/// `stated`), every other user of them released first; nothing done when it
/// is already so. A refused init() leaves no host live.
I2cClock live_kernel = I2cClock::hsi;
bool live_stated = false;
template <typename H>
bool bring(I2cClock k = I2cClock::hsi, bool stated = false) {
    if (live == live_of<H>() && live_kernel == k && live_stated == stated) {
        return true;
    }
    release_all();
    const bool ok = stated ? H::init(clock, k, I2cFilters{}, pair_bus) : H::init(clock, k);
    live = ok ? live_of<H>() : Live::none;
    live_kernel = k;
    live_stated = stated;
    return ok;
}

/// One tenure on host H, waited for (at most `budget_us`); recover() and
/// tenure_timed_out when the bound runs out.
template <typename H>
uint8_t tenure(uint8_t addr, const uint8_t* tx, uint8_t txn, uint8_t* rx, uint8_t rxn, I2cSpeed s,
               I2cEngine e = I2cEngine::interrupt, uint32_t budget_us = 200'000u) {
    typename H::Request r{};
    r.addr = addr;
    r.tx = lend<Lease::reply>(tx);
    r.tx_len = txn;
    r.rx = lend<Lease::reply>(rx);
    r.rx_len = rxn;
    r.speed = s;
    r.engine = e;
    host_done = false;
    if (H::start(r)) {
        return H::status();
    }
    if (!wait_until<Ruler>([] { return host_done; }, budget_us)) {
        (void)H::recover();
        return tenure_timed_out;
    }
    return host_status;
}

/// Host H on its own pads `p` with the pads' own pull-ups (letter d's I2C2
/// and I2C3): init() on the HSI, the pulls raised once init() has handed the pads to
/// the block (its pad configuration has none), 100 us for the lines to rise
/// (the arithmetic in letter d), then a PE cycle that clears whatever the
/// block latched while they floated. True when init() and the PE cycle
/// succeeded and both lines read high.
template <typename H, I2cPins p>
bool bring_pulled() {
    release_all();
    const bool ok = H::init(clock);
    live = ok ? live_of<H>() : Live::none;
    using Scl = Pin<p.scl.port, p.scl.pin>;
    using Sda = Pin<p.sda.port, p.sda.pin>;
    Scl::pull(PinPull::up);
    Sda::pull(PinPull::up);
    spin_us<Ruler>(100);
    const bool rec = H::recover();
    return ok && rec && Scl::read() && Sda::read();
}

// =============================================================================
// The peer, over the bus itself (twi_link.hpp)
// =============================================================================

constexpr I2cSpeed command_speed = I2cSpeed::fast_400k;
uint8_t frame_buf[40];
uint8_t resp_buf[twilink::response_bytes];
twilink::Decoder dec;
bool link_quiet = false;

bool send_frame(Op op, const uint8_t* p, uint8_t len) {
    uint8_t n = 0;
    twilink::write_frame(
        [&](uint8_t b) {
            if (n < sizeof frame_buf) {
                frame_buf[n++] = b;
            }
        },
        op, p, len);
    (void)bring<Host1>();
    return tenure<Host1>(twilink::command_addr, frame_buf, n, nullptr, 0, command_speed) == i2c_ok;
}

bool recv_frame(twilink::Frame& out) {
    dec.reset();
    for (uint8_t& b : resp_buf) {
        b = 0;
    }
    (void)bring<Host1>();
    if (tenure<Host1>(twilink::command_addr, nullptr, 0, resp_buf, twilink::response_bytes, command_speed) != i2c_ok) {
        return false;
    }
    for (uint8_t b : resp_buf) {
        if (dec.feed(b) == twilink::Decoder::Result::frame) {
            out = dec.frame();
            return true;
        }
    }
    return false;
}

bool command_once(Op op, const uint8_t* p, uint8_t len) {
    if (!send_frame(op, p, len)) {
        return false;
    }
    settle_ms(1);
    twilink::Frame f;
    if (!recv_frame(f)) {
        return false;
    }
    return f.op == Op::ack && f.len == 2 && f.data[0] == twilink::byte_of(op);
}

const uint8_t no_payload[1] = {0};

/// Three attempts, with the peer's recovery bound between them.
bool command(Op op, const uint8_t* p = no_payload, uint8_t len = 0) {
    for (uint8_t k = 0; k < 3; ++k) {
        if (command_once(op, p, len)) {
            settle_ms(twilink::arm_ms);
            return true;
        }
        settle_ms(300);
    }
    if (!link_quiet) {
        print(serial, "    LINK FAILURE op ", hex(twilink::byte_of(op)),
              ": the other board must run `twi_peer`; check PB6/PB7, the pull-ups and GND", crlf);
    }
    return false;
}

bool query(Op op, twilink::Frame& data) {
    if (!command(op)) {
        return false;
    }
    settle_ms(1);
    return recv_frame(data);
}

bool peer_report(twilink::Report& r) {
    for (uint8_t k = 0; k < 4; ++k) {
        twilink::Frame f;
        if (query(Op::report, f) && f.op == Op::report_data && f.len == twilink::report_size) {
            r = twilink::get_report(f.data);
            return true;
        }
        settle_ms(50);
    }
    return false;
}

bool peer_act(Op op, const twilink::Params& a) {
    uint8_t p[twilink::params_size];
    twilink::put_params(p, a);
    return command(op, p, twilink::params_size);
}

/// The second set's peer proof (util/testbench.hpp, "The peer proved
/// first"): a ping on the command address, which twi_peer alone
/// acknowledges with an ack frame - what no pulled-up bus, no dark board
/// and no other device produces. Three tries; quiet; no verdict.
bool peer_answers() {
    link_quiet = true;
    for (uint8_t k = 0; k < 3; ++k) {
        if (command(Op::ping)) {
            link_quiet = false;
            return true;
        }
    }
    link_quiet = false;
    print(serial, "  THE PEER DID NOT ANSWER: the other board must run `twi_peer`", crlf);
    return false;
}

/// The wire the peer proof names.
constexpr char peer_wire[] = "the I2C link (twi_peer's ping on the command address)";

/// Every two-board letter asks first, wherever it runs (by name, or under
/// the second key after the bench's own proof): the peer proof again, and
/// a peer that does not answer is a failing verdict - "no peer answered on
/// <wire>" (util/testbench.hpp's peer()) - never a skip.
bool need_peer() { return bench.peer(peer_answers, peer_wire, false); }

/// A serve_h5 action's Params with the serve's defaults.
twilink::Params serve_params(uint16_t count, uint8_t opt = 0u, uint16_t ms = 300u) {
    twilink::Params a{};
    a.count = count;
    a.ms = ms;
    a.addr = peer_addr;
    a.seed = 0x30;
    a.pattern = twilink::pattern_counting;
    a.aux8 = opt;
    a.target = 2;
    return a;
}

uint8_t xorshift8(uint32_t& x) {
    x ^= x << 13;
    x ^= x >> 17;
    x ^= x << 5;
    return static_cast<uint8_t>(x);
}

// =============================================================================
// a - the registers
// =============================================================================

template <uint8_t n>
bool reset_values(bool& gated_clean) {
    using S = I2c<n>;
    S::bus_clock(true);
    S::reset();
    I2C_TypeDef& r = S::regs();
    const bool ok = r.CR1 == 0u && r.CR2 == 0u && r.OAR1 == 0u && r.OAR2 == 0u && r.TIMINGR == 0u &&
                    r.TIMEOUTR == 0u && r.ISR == 0x1u && r.PECR == 0u;
    if (!ok) {
        print(serial, "    I2C", n, ": CR1 ", hex(r.CR1), " CR2 ", hex(r.CR2), " ISR ", hex(r.ISR), " TIMINGR ",
              hex(r.TIMINGR), crlf);
    }
    // The three bits this generation adds take a write and read back, PE clear.
    r.CR1 = I2C_CR1_STOPFACLR | I2C_CR1_ADDRACLR | I2C_CR1_FMP;
    gated_clean = gated_clean && r.CR1 == (I2C_CR1_STOPFACLR | I2C_CR1_ADDRACLR | I2C_CR1_FMP);
    r.CR1 = 0u;
    S::bus_clock(false);
    return ok;
}

void ta_registers() {
    release_all();
    bool new_bits = true;
    bool reset_ok = reset_values<1>(new_bits) && reset_values<2>(new_bits);
#if defined(I2C3_BASE)
    reset_ok = reset_ok && reset_values<3>(new_bits);
#endif
#if defined(I2C4_BASE)
    reset_ok = reset_ok && reset_values<4>(new_bits);
#endif
    bench.verdict("every instance reads 53.9's reset values after the RCC pulse (ISR 0x1: TXE, the rest 0)",
                  reset_ok);
    bench.verdict("STOPFACLR, ADDRACLR and FMP (I2C_CR1 bits 31, 30, 24) take a write and read back", new_bits);

    // What PE protects: the silicon's answer, and the resource's refusal.
    using S = Raw1;
    S::bus_clock(true);
    S::reset();
    S::regs().TIMINGR = 0x10420F13u;
    S::enable();
    S::regs().TIMINGR = 0x30420F13u;
    const uint32_t timing_under_pe = S::regs().TIMINGR;
    S::regs().CR1 = S::regs().CR1 | (3u << I2C_CR1_DNF_Pos) | I2C_CR1_ANFOFF;
    const uint32_t cr1_under_pe = S::regs().CR1;
    const bool refused = !S::timing(I2cTiming{}) && !S::filters(I2cFilters{}) && !S::configure(I2cConfig{}) &&
                         !S::no_stretch(true);
    print(serial, "  under PE: a TIMINGR write reads back ", hex(timing_under_pe), ", CR1 with DNF and ANFOFF written ",
          hex(cr1_under_pe), crlf);
    bench.verdict("the silicon ignores a TIMINGR write and a DNF and ANFOFF write under PE (53.4.5): TIMINGR reads "
                  "0x10420F13, CR1 PE alone",
                  timing_under_pe == 0x10420F13u && cr1_under_pe == I2C_CR1_PE);
    bench.verdict("the resource refuses TIMINGR, the filters, NOSTRETCH and configure() while PE is set (53.4.5's "
                  "cautions)",
                  refused);
    (void)S::disable();
    // The kernel selector: the four codes read back, 01 PLL3's R (the suite's
    // clock runs it), and a code past the field refused.
    bool sel = true;
    for (I2cClock c : {I2cClock::pclk, I2cClock::pll3_r, I2cClock::hsi, I2cClock::csi}) {
        sel = sel && S::kernel_clock(c) && S::kernel_clock() == static_cast<uint8_t>(c);
    }
    sel = sel && !S::kernel_clock(static_cast<I2cClock>(4));
    (void)S::kernel_clock(I2cClock::pclk);
    S::bus_clock(false);
    bench.verdict("I2C1SEL takes the PCLK (00), PLL3's R (01), the HSI (10) and the CSI (11) and reads them back "
                  "(11.8.43); a code past the field is refused",
                  sel);
}

// =============================================================================
// b - the refusals
// =============================================================================

void tb_refusals() {
    (void)bring<Host1>();
    tally.clear();
    static uint8_t one = 0xA5;
    bool all_refused = true;
    bool none_on_wire = true;
    for (uint16_t a = 0; a < 0x80u; ++a) {
        if (i2c_address_in_range(static_cast<uint8_t>(a))) {
            continue;
        }
        Host1::Request r{};
        r.addr = static_cast<uint8_t>(a);
        r.tx = lend<Lease::reply>(static_cast<const uint8_t*>(&one));
        r.tx_len = 1;
        const bool sync = Host1::start(r);
        all_refused = all_refused && sync && Host1::status() == i2c_rejected;
        none_on_wire = none_on_wire && !Raw1::starting() && !Raw1::busy();
    }
    spin_us<Ruler>(200);   // two Sm bit times: a START would have raised BUSY and an entry
    none_on_wire = none_on_wire && !Raw1::busy() && tally.ev == 0u && tally.er == 0u;
    bench.verdict("each of the sixteen reserved addresses is answered i2c_rejected inside start()", all_refused);
    bench.verdict("... with nothing on the wire: no START, BUSY never up, no interrupt", none_on_wire);

    Host1::Request d{};
    d.addr = nobody;
    d.engine = I2cEngine::dma;
    const bool dma_refused = Host1::start(d) && Host1::status() == i2c_rejected && !Raw1::busy();
    bench.verdict("`dma` on a host with no engines bound is refused, nothing on the wire", dma_refused);

    (void)bring<Host1>(I2cClock::csi);
    const bool csi_rows = Host1::speed_ok(I2cSpeed::standard_100k) && !Host1::speed_ok(I2cSpeed::fast_400k) &&
                          !Host1::speed_ok(I2cSpeed::fast_plus_1m);
    Host1::Request f{};
    f.addr = nobody;
    f.speed = I2cSpeed::fast_400k;
    const bool fm_refused = Host1::start(f) && Host1::status() == i2c_rejected;
    bench.verdict("on the CSI's 4 MHz only Sm is offered (ES0565 2.14.1's floor), and an Fm request is refused",
                  csi_rows && fm_refused);
    // The PCLK at 250 MHz with the standard's edges: Sm's setup condition
    // wants 1000 + 250 ns of tSCLDEL, 313 kernel periods, and the field holds
    // 16 x 16 = 256 - and Sm is every Request's default speed, so init()
    // refuses the kernel. The pair's stated bus wants 100 + 250 ns, 88.
    const bool pclk_refused = !bring<Host1>(I2cClock::pclk);
    const bool pclk_stated = bring<Host1>(I2cClock::pclk, true) && Host1::speed_ok(I2cSpeed::standard_100k) &&
                             Host1::speed_ok(I2cSpeed::fast_400k) && Host1::speed_ok(I2cSpeed::fast_plus_1m);
    bench.verdict("on the 250 MHz PCLK with the standard's worst edges init() is refused: Sm, a Request's default "
                  "speed, needs 313 kernel periods of tSCLDEL against SCLDEL's 256",
                  pclk_refused);
    static_assert(pair_rise_ns == 100u || pair_rise_ns == 150u, "brio test: the verdict below names the rise");
    bench.verdict(pair_rise_ns == 100u
                      ? "... and with the pair's stated bus (rise 100 ns, setup 250 ns) init() takes it, Sm, Fm and "
                        "Fm+ offered"
                      : "... and with the pair's stated bus (rise 150 ns, setup 250 ns) init() takes it, Sm, Fm and "
                        "Fm+ offered",
                  pclk_stated);

    const bool rules = !i2c_config_valid(I2cConfig{.no_stretch = true, .byte_control = true}) &&
                       !i2c_config_valid(I2cConfig{.filters = {true, 1}, .wake_from_stop = true}) &&
                       !i2c_config_valid(I2cConfig{.no_stretch = true, .wake_from_stop = true}) &&
                       i2c_config_valid(I2cConfig{.wake_from_stop = true});
    bench.verdict("the configuration's rules: SBC with NOSTRETCH, WUPEN with DNF or NOSTRETCH refused", rules);

    // The wake's conditions, asked of the silicon through the resource.
    release_all();
    using S = Raw1;
    S::bus_clock(true);
    S::reset();
    (void)S::kernel_clock(I2cClock::pclk);
    const bool pclk_wake = !S::wake_from_stop(true) && !S::wake_from_stop();
    (void)S::kernel_clock(I2cClock::hsi);
    (void)S::filters(I2cFilters{true, 2});
    const bool dnf_wake = !S::wake_from_stop(true);
    (void)S::filters(I2cFilters{});
    const bool ok_wake = S::wake_from_stop(true) && S::wake_from_stop();
    (void)S::wake_from_stop(false);
    (void)S::no_stretch(true);
    const bool sbc = !S::byte_control(true);
    S::bus_clock(false);
    bench.verdict("the resource refuses WUPEN on the PCLK kernel and with DNF set, and takes it on the HSI with DNF 0 "
                  "(53.4.16, 53.9.1's note)",
                  pclk_wake && dnf_wake && ok_wake);
    bench.verdict("SBC refused under NOSTRETCH (53.4.8's caution)", sbc);
}

// =============================================================================
// c - the timing on the wire
// =============================================================================

/// The SCL pad's falling edges during one tenure, stamped by a tight poll of
/// the input register, which the pad's input path feeds in its alternate
/// function (RM0481 13.3.2). Returns the edges caught.
uint8_t falling_edges(uint32_t* t, uint8_t max, uint32_t budget) {
    uint8_t got = 0;
    const uint32_t t0 = CycleCounter::now();
    bool last = SclPin::read();
    while (got < max && CycleCounter::now() - t0 < budget && !host_done) {
        const bool now = SclPin::read();
        if (last && !now) {
            t[got++] = CycleCounter::now();
        }
        last = now;
    }
    return got;
}

/// The poll loop's period in core cycles: the resolution of an edge's stamp.
uint32_t poll_period() {
    const uint32_t t0 = CycleCounter::now();
    uint32_t k = 0;
    bool last = SclPin::read();
    for (uint32_t i = 0; i < 1000u; ++i) {
        const bool now = SclPin::read();
        k += (last && !now) ? 1u : 0u;
        last = now;
    }
    return (CycleCounter::now() - t0 + 999u) / 1000u + k;
}

struct Rate {
    uint32_t measured;   ///< SCL period, core cycles, averaged over eight
    uint32_t nominal;    ///< the arithmetic's floor at the kernel's nominal rate, core cycles
    uint32_t low;        ///< that floor less the kernel clock's tolerance, core cycles
    uint32_t high;       ///< the derived ceiling (the worst slopes, the tolerance), core cycles
    uint32_t res;        ///< the stamp's resolution, core cycles
    bool caught;
};

/// The tolerance of kernel k's rate against the core's, in thousandths (the
/// file header): the PCLK and PLL3's R (one crystal's) none, the HSI 16,
/// the CSI 56.
constexpr uint32_t kernel_tolerance_permille(I2cClock k) {
    return k == I2cClock::pclk || k == I2cClock::pll3_r ? 0u : (k == I2cClock::hsi ? 16u : 56u);
}

/// The bounds on host H's SCL period at speed s on its live kernel, in core
/// cycles: floor = (SCLL + 1 + SCLH + 1) x tPRESC + 53.4.9's tSYNC floor (two
/// kernel periods and tAF(min) an edge, no slope), at the kernel's nominal
/// rate and then shortened by its tolerance; ceiling = the same with three
/// kernel periods and tAF(max) an edge, plus the rise to VIH (1.2 x R x 100
/// pF, rise_to_vih_ns, the file header) and 30 ns of fall, lengthened by the
/// tolerance (the filters and the edges are not the kernel's, so the
/// tolerance on them only widens the bound).
/// The file header's rise from 0 V to VIH at the 100 pF estimate,
/// 1.2 x R x C rounded up: 180 ns under 1.5 kOhm.
constexpr uint32_t rise_to_vih_ns = (12u * stm32h5pair::i2c_pullup_ohm * 100u / 10u + 999u) / 1000u;
/// 1.2 x R in tenths of a nanosecond per picofarad, rounded down (so the
/// capacitance judge_rate() prints from it is never understated): 18
/// under 1.5 kOhm.
constexpr uint32_t rise_tenth_ns_per_pf = 12u * stm32h5pair::i2c_pullup_ohm / 1000u;

template <typename H>
Rate rate_bounds(I2cSpeed s) {
    Rate m{};
    const I2cTiming t = H::timing_of(s);
    const uint32_t ker = H::kernel_hz();
    const uint32_t tol = kernel_tolerance_permille(live_kernel);
    const uint32_t core_per_ker_x16 = static_cast<uint32_t>((static_cast<uint64_t>(SysClock::hz) * 16u) / ker);
    const uint32_t body = i2c_scll_cycles(t) + i2c_sclh_cycles(t);
    const uint32_t af_min = i2c_ns_cycles_down(SysClock::hz, i2c_analog_filter_min_ns);
    const uint32_t af_max = i2c_ns_cycles_up(SysClock::hz, i2c_analog_filter_max_ns);
    m.nominal = (body + 4u) * core_per_ker_x16 / 16u + 2u * af_min;
    m.low = m.nominal * (1000u - tol) / 1000u;
    const uint32_t high = (body + 6u) * core_per_ker_x16 / 16u + 2u * af_max + i2c_ns_cycles_up(SysClock::hz, rise_to_vih_ns + 30u);
    m.high = (high * (1000u + tol) + 999u) / 1000u;
    return m;
}

/// The period host H makes at speed s, the address nobody answers: nine
/// clocks (the address and its NACK), the first eight periods measured,
/// against rate_bounds().
template <typename H>
Rate measure_rate(I2cSpeed s) {
    Rate m = rate_bounds<H>(s);
    m.res = poll_period();
    uint32_t stamps[12] = {};
    Raw1::clear(I2cClear::all);
    typename H::Request r{};
    r.addr = nobody;
    r.speed = s;
    host_done = false;
    if (H::start(r)) {
        return m;
    }
    const uint8_t got = falling_edges(stamps, 12, Ruler::hz() / 500u);
    (void)wait_until<Ruler>([] { return host_done; }, 10'000u);
    if (got >= 9u) {
        m.measured = (stamps[8] - stamps[0] + 4u) / 8u;
        m.caught = true;
    }
    return m;
}

/// The verdict on one period: inside [floor - res, ceiling + res], the
/// stamp's resolution on each end. On the PCLK, whose rate is exact, the
/// excess over the nominal floor bounds the bus: it holds SCL's rise to VIH
/// (1.2 x R x C) with the falling edge, the filters' delay past tAF(min)
/// and the synchronization's third kernel period, so charging it whole to
/// the rise gives C <= excess / (1.2 x R), printed in pF.
bool judge_rate(const char* name, const Rate& m, bool exact_kernel) {
    const uint32_t ns = static_cast<uint32_t>(static_cast<uint64_t>(m.measured) * 1'000'000'000ULL / SysClock::hz);
    const uint32_t extra = m.measured > m.nominal ? m.measured - m.nominal : 0u;
    const uint32_t extra_ns = static_cast<uint32_t>(static_cast<uint64_t>(extra) * 1'000'000'000ULL / SysClock::hz);
    print(serial, "    ", name, ": SCL period ", m.measured, " cycles (", ns, " ns, ",
          m.measured == 0u ? 0u : SysClock::hz / m.measured, " Hz), nominal floor ", m.nominal, ", bounds ", m.low,
          "..", m.high, ", above the nominal floor ", extra, " cycles, stamp resolution ", m.res);
    if (exact_kernel) {
        print(serial, "; the bus at most ", (extra_ns * 10u + rise_tenth_ns_per_pf - 1u) / rise_tenth_ns_per_pf, " pF");
    }
    print(serial, crlf);
    return m.caught && m.measured + m.res >= m.low && m.measured <= m.high + m.res;
}

void tc_rates() {
    drain_console();
    bool all = true;
    (void)bring<Host1>();
    for (I2cSpeed s : {I2cSpeed::standard_100k, I2cSpeed::fast_400k, I2cSpeed::fast_plus_1m}) {
        const I2cTiming t = Host1::timing_of(s);
        print(serial, "  HSI 32 MHz, ", i2c_speed_hz(s) / 1000u, " kHz: TIMINGR ", hex(i2c_timingr(t)),
              ", ceiling by the arithmetic ", Host1::scl_hz(s), " Hz", crlf);
        all = judge_rate("HSI", measure_rate<Host1>(s), false) && all;
    }
    all = bring<Host1>(I2cClock::pclk, true) && all;
    for (I2cSpeed s : {I2cSpeed::standard_100k, I2cSpeed::fast_400k, I2cSpeed::fast_plus_1m}) {
        print(serial, "  PCLK 250 MHz, the pair's stated bus, ", i2c_speed_hz(s) / 1000u, " kHz: TIMINGR ",
              hex(i2c_timingr(Host1::timing_of(s))), crlf);
        all = judge_rate("PCLK", measure_rate<Host1>(s), true) && all;
    }
    all = bring<Host1>(I2cClock::csi) && all;
    print(serial, "  CSI 4 MHz, 100 kHz: TIMINGR ", hex(i2c_timingr(Host1::timing_of(I2cSpeed::standard_100k))), crlf);
    all = judge_rate("CSI", measure_rate<Host1>(I2cSpeed::standard_100k), false) && all;
    all = bring<Host1>(I2cClock::pll3_r) && all;
    for (I2cSpeed s : {I2cSpeed::standard_100k, I2cSpeed::fast_400k, I2cSpeed::fast_plus_1m}) {
        print(serial, "  PLL3 R 50 MHz, ", i2c_speed_hz(s) / 1000u, " kHz: TIMINGR ",
              hex(i2c_timingr(Host1::timing_of(s))), crlf);
        all = judge_rate("PLL3 R", measure_rate<Host1>(s), true) && all;
    }
    (void)bring<Host1>();
    bench.verdict("SCL's measured period sits between the arithmetic's floor and the derived ceiling at every speed "
                  "on four kernel clocks (the asked rate a ceiling), the HSI's and the CSI's tolerance in the bounds",
                  all);
}

// =============================================================================
// d - the address NACK
// =============================================================================

template <typename H>
uint16_t nack_shapes(I2cEngine e, uint16_t& bad_entries, I2cSpeed speed = I2cSpeed::fast_400k,
                     uint32_t settle_us = 30, const char* who = "") {
    static uint8_t out[4] = {1, 2, 3, 4};
    static uint8_t in[4];
    struct Shape {
        uint8_t txn;
        uint8_t rxn;
    };
    constexpr Shape shapes[] = {{1, 0}, {4, 0}, {0, 1}, {0, 4}, {1, 4}, {0, 0}};
    uint16_t wrong = 0;
    for (const Shape& sh : shapes) {
        tally.clear();
        const uint8_t st = tenure<H>(nobody, sh.txn ? out : nullptr, sh.txn, sh.rxn ? in : nullptr, sh.rxn, speed, e);
        spin_us<Ruler>(settle_us);
        const bool clean = !Raw1::busy() &&
#if defined(I2C4_BASE)
                           !Raw4::busy() &&
#endif
                           !H::Resource::busy() &&
                           (H::Resource::flags() & I2cFlag::txe) != 0u;
        if (st != i2c_nack_addr || !clean) {
            ++wrong;
            print(serial, "   ", who, " tx ", sh.txn, " rx ", sh.rxn, ": status ", st, " ISR ", hex(H::Resource::flags()),
                  crlf);
        }
        if (tally.ev != 1u || tally.er != 0u || tally.dma != 0u) {
            ++bad_entries;
        }
    }
    return wrong;
}

/// Pad P's level under its own pull-up and under its own pull-down, the pad
/// an input, then released to analog. THE SETTLE, 100 us a pull: 50 kOhm
/// (RPU's and RPD's ceiling, DS14258 table 58) into at most 100 pF (PA8's
/// wire, the most loaded of the four) is 5 us, twenty time constants.
template <typename P>
void pad_levels(bool& up, bool& down) {
    P::input(PinPull::up);
    spin_us<Ruler>(100);
    up = P::read();
    P::input(PinPull::down);
    spin_us<Ruler>(100);
    down = P::read();
    P::release();
}

/// Letter d's leg on host H at its own pads `p`: both pads' levels under
/// each pull printed; with both high under the pull-up, the host brought up
/// on them (bring_pulled()) and every shape run to nobody at Sm on the
/// interrupt, judged; otherwise the leg's two verdicts skipped with `why`.
template <typename H, I2cPins p>
void own_pads_leg(const char* name, const char* why) {
    release_all();
    using Scl = Pin<p.scl.port, p.scl.pin>;
    using Sda = Pin<p.sda.port, p.sda.pin>;
    bool scl_up = false, scl_down = true, sda_up = false, sda_down = true;
    pad_levels<Scl>(scl_up, scl_down);
    pad_levels<Sda>(sda_up, sda_down);
    print(serial, " ", name, " released, under the pull-up then the pull-down: SCL ", scl_up ? 1 : 0,
          scl_down ? 1 : 0, ", SDA ", sda_up ? 1 : 0, sda_down ? 1 : 0, " (10 is a free pad)", crlf);
    if (!scl_up || !sda_up) {
        bench.skip(why, name);
        bench.skip(why, name);
        return;
    }
    const bool high = bring_pulled<H, p>();
    uint16_t bad = 0;
    const uint16_t wrong = nack_shapes<H>(I2cEngine::interrupt, bad, I2cSpeed::standard_100k, 100, name);
    bench.verdict("up on the pads' own pull-ups: both lines read high before the first tenure", name, high);
    bench.verdict("an address nobody holds, every shape at Sm on the interrupt: i2c_nack_addr, the bus free and "
                  "TXDR empty after, each in one interrupt (the STOPF entry)",
                  name, wrong == 0u && bad == 0u);
}

void td_nack_address() {
    uint16_t wrong = 0;
    uint16_t bad_entries = 0;
    (void)bring<Host1>();
    wrong += nack_shapes<Host1>(I2cEngine::interrupt, bad_entries);
    (void)bring<Host1D>();
    wrong += nack_shapes<Host1D>(I2cEngine::interrupt, bad_entries);
    wrong += nack_shapes<Host1D>(I2cEngine::dma, bad_entries);
#if defined(I2C4_BASE)
    (void)bring<Host4>();
    wrong += nack_shapes<Host4>(I2cEngine::interrupt, bad_entries);
    (void)bring<Host4D>();
    wrong += nack_shapes<Host4D>(I2cEngine::dma, bad_entries);
    const bool tx_free = !DmaTxEngine<1, 0>::busy() && !DmaTxEngine<1, 2>::busy();
    (void)bring<Host1>();
    bench.verdict("an address nobody holds: every shape on I2C1 and I2C4, interrupt and dma, ends i2c_nack_addr, "
                  "the bus free and TXDR empty after",
                  wrong == 0u);
#else
    print(serial, "  I2C4's shapes: compiled out, no I2C4 on this part", crlf);
    const bool tx_free = !DmaTxEngine<1, 0>::busy();
    (void)bring<Host1>();
    bench.verdict("an address nobody holds: every shape on I2C1, interrupt and dma, ends i2c_nack_addr, "
                  "the bus free and TXDR empty after",
                  wrong == 0u);
#endif
    bench.verdict("... each in one interrupt, the STOPF entry (no NACK, error or channel entry)", bad_entries == 0u);
    bench.verdict("... and no transmit channel is left claimed", tx_free);

    // I2C2 and I2C3 on their own pads under the pads' own pull-ups (the pads
    // section). The interrupt mechanism alone: every channel of both
    // controllers is claimed in this image (I2C1's and I2C4's engines, letter
    // j's twelve copies), and a channel has one owner (util/dma_owner.hpp).
    // THE PULL-UPS' ARITHMETIC, at Sm only: RPU at most 50 kOhm (DS14258
    // table 58), the unwired pads PB10, PB12 and PC9 at most 20 pF (CIO 5 pF
    // and the board's trace to its header or, for PC9, to the empty microSD
    // socket), PA8 at most 100 pF (the pair's
    // wire, the bus estimate above). A rise from 0 V to VIH = 0.7 VDD takes
    // 1.2 x R x C: 1.2 us on an unwired pad, 6 us on PA8. SCL's rise only
    // lengthens the period (the controller counts SCLH from the level it
    // reads, 53.4.5's synchronization); an SDA bit has the whole SCL low
    // time, 4.7 us at Sm, less SDADEL, to rise, and the driver's Sm row
    // already takes Sm's tr(max), 1000 ns (i2c_bus_timing()). Fm's 1.3 us
    // low time does not leave the 1.2 us, so Fm and Fm+ are not asked. The
    // settle after each tenure, 100 us, is twenty of PA8's time constants
    // (R x C = 5 us).
    // EACH PAD'S PREMISE FIRST: an instance runs only where both its pads,
    // released inputs, read high under their own pull-up (pad_levels()). A
    // pad that reads low there is held by something on its board or its
    // wire harder than 40 kOhm - the far board's end of PA8, a resistor on
    // the near board - a fact of the desk and not of the driver, which no
    // tenure could pass: that instance is skipped, its pads' levels printed
    // so the desk can name the net.
    own_pads_leg<Host2, pins2>(" (I2C2: PB10, PB12)",
                               "the instance's pads are not both high under their own pull-ups (above)");
    if constexpr (board::is("h523ce")) {
        own_pads_leg<Host3, pins3>(" (I2C3: PA8, PB4)",
                                   "the instance's pads are not both high under their own pull-ups (above)");
    } else {
        own_pads_leg<Host3, pins3>(" (I2C3: PA8, PC9)",
                                   "the instance's pads are not both high under their own pull-ups (above)");
    }
    release_all();
    (void)bring<Host1>();
}

// =============================================================================
// f - recover(), unstick(), the idle sweep
// =============================================================================

void tf_recovery() {
    (void)bring<Host1>();
    const bool lines_high = SclPin::read() && SdaPin::read();
    const uint8_t pulses = Host1::unstick();
    bench.verdict("unstick() on a healthy wire pulses nothing and answers 0", lines_high && pulses == 0u);
    const bool rec = Host1::recover();
    const uint8_t st = tenure<Host1>(nobody, nullptr, 0, nullptr, 0, I2cSpeed::fast_400k);
    bench.verdict("recover()'s PE cycle reads back and the next tenure runs (i2c_nack_addr)",
                  rec && st == i2c_nack_addr);
    // A stray level with no tenure: a probe run on the resource by hand
    // leaves STOPF and NACKF standing; STOPIE armed by hand reaches isr().
    (void)Raw1::transfer_now(nobody, false, 0, true);
    (void)wait_until<Ruler>([] { return Raw1::flag(I2cFlag::stop); }, 2000u);
    tally.clear();
    Raw1::interrupt(I2cInterrupt::stop, true);
    spin_us<Ruler>(20);
    const bool swept = tally.ev == 1u && (Raw1::interrupts() & I2cInterrupt::stop) == 0u &&
                       !Raw1::flag(I2cFlag::stop) && Host1::idle();
    bench.verdict("a flag with no tenure owning it is swept and disarmed in one entry", swept);
}

// =============================================================================
// p - the peer
// =============================================================================

void tp_peer() {
    if (!need_peer()) {
        return;
    }
    bench.verdict("the peer answers a ping", true);
    twilink::Frame f;
    const bool got = query(Op::ident, f) && f.op == Op::ident_data && f.len == twilink::ident_size;
    const twilink::Ident d = twilink::get_ident(f.data);
    if (got) {
        char label[9] = {};
        for (uint8_t i = 0; i < 8; ++i) {
            label[i] = d.label[i];
        }
        print(serial, "  peer ", label, " fw ", hex(d.version), crlf);
    }
    bench.verdict(partner_g0 ? "its ident names the STM32G0 peer (kind 0x03), the partner's, and carries the sanity byte"
                             : "its ident names the STM32H5 peer (kind 0x0A) and carries the sanity byte",
                  got && twilink::peer_kind(d.version) == partner && d.sanity == twilink::ident_sanity);
}

// =============================================================================
// q - integrity both ways
// =============================================================================

struct Run {
    uint8_t w[16];
    uint8_t r1[16];
    uint8_t wtr[2];
    uint8_t r2[16];
};
Run run_buf{};

/// One serve action of three tenures - a write of 16, a read of 16, a
/// write of 2 then a read of 16 behind a repeated START - on host H, judged
/// at both ends: the reads against the peer's counting pattern (its index
/// running across the action), the peer's tally of what it received, its
/// address matches (four) and STOPs (three). `entries_ok` falls when a
/// tenure took other than the interrupts the host's class comment counts:
/// on the pump 16, 16 and 18 (1 TXIS, TC, 15 RXNE, STOPF), on the engines
/// 1, 1 and 2 (TC, STOPF).
template <typename H>
bool integrity_run(uint8_t client_opt, I2cSpeed s, I2cEngine e, uint8_t seed, bool& entries_ok,
                   I2cClock kernel = I2cClock::hsi) {
    twilink::Params a = serve_params(16u + 16u + 2u + 16u, client_opt);
    a.seed = seed;
    if (!peer_act(h5twi::serve_h5, a)) {
        return false;
    }
    uint32_t x = 0x9E3779B9u ^ seed;
    uint16_t sum = 0;
    for (uint8_t& b : run_buf.w) {
        b = xorshift8(x);
        sum = static_cast<uint16_t>(sum + b);
    }
    for (uint8_t& b : run_buf.wtr) {
        b = xorshift8(x);
        sum = static_cast<uint16_t>(sum + b);
    }
    for (uint8_t i = 0; i < 16u; ++i) {
        run_buf.r1[i] = 0xEE;
        run_buf.r2[i] = 0xEE;
    }
    (void)bring<H>(kernel);
    tally.clear();
    const uint8_t s1 = tenure<H>(peer_addr, run_buf.w, 16, nullptr, 0, s, e);
    const uint32_t e1 = tally.ev + tally.er + tally.dma;
    tally.clear();
    const uint8_t s2 = tenure<H>(peer_addr, nullptr, 0, run_buf.r1, 16, s, e);
    const uint32_t e2 = tally.ev + tally.er + tally.dma;
    tally.clear();
    const uint8_t s3 = tenure<H>(peer_addr, run_buf.wtr, 2, run_buf.r2, 16, s, e);
    const uint32_t e3 = tally.ev + tally.er + tally.dma;
    const bool pump = e != I2cEngine::dma;
    if (e1 != (pump ? 16u : 1u) || e2 != (pump ? 16u : 1u) || e3 != (pump ? 18u : 2u)) {
        entries_ok = false;
        print(serial, "    entries ", e1, "/", e2, "/", e3, crlf);
    }
    bool reads = true;
    for (uint8_t i = 0; i < 16u; ++i) {
        reads = reads && run_buf.r1[i] == static_cast<uint8_t>(seed + i) &&
                run_buf.r2[i] == static_cast<uint8_t>(seed + 16u + i);
    }
    twilink::Report rep{};
    const bool got = peer_report(rep);
    const bool ok = s1 == i2c_ok && s2 == i2c_ok && s3 == i2c_ok && reads && got && rep.aux0 == 18u &&
                    rep.aux1 == 32u && rep.sum == sum && rep.first == run_buf.w[0] && rep.addr_hits == 4u &&
                    rep.stops == 3u;
    if (!ok) {
        print(serial, "    statuses ", s1, "/", s2, "/", s3, " reads ", reads, " peer rx ", rep.aux0, " tx ", rep.aux1,
              " sum ", hex(rep.sum), "/", hex(sum), " hits ", rep.addr_hits, " stops ", rep.stops, crlf);
    }
    return ok;
}

#if !defined(I2C4_BASE)
/// Whether the peer's I2C4 client is asked for (letters q and v): only of
/// a peer whose ident names the STM32H5 implementation (kind 0x0A). The
/// ident names no part, so an STM32H523 peer, which has no I2C4, is asked
/// too and refuses (the file header).
bool peer_i2c4 = true;
bool peer_is_stm32h5() {
    twilink::Frame f;
    const bool got = query(Op::ident, f) && f.op == Op::ident_data && f.len == twilink::ident_size;
    return got && twilink::peer_kind(twilink::get_ident(f.data).version) == twilink::peer_stm32h5;
}
#endif

template <typename H>
uint16_t integrity_host(I2cEngine e, const char* name, uint8_t& seed, bool& entries_ok) {
    uint16_t bad = 0;
    for (uint8_t client : {uint8_t{0}, h5twi::opt_i2c4}) {
#if !defined(I2C4_BASE)
        if (client != 0u && !peer_i2c4) {
            continue;
        }
#endif
        for (I2cSpeed s : {I2cSpeed::standard_100k, I2cSpeed::fast_400k, I2cSpeed::fast_plus_1m}) {
            seed = static_cast<uint8_t>(seed + 37u);
            if (!integrity_run<H>(client, s, e, seed, entries_ok)) {
                ++bad;
                print(serial, "    ", name, " -> client I2C", client ? 4 : 1, " at ", i2c_speed_hz(s) / 1000u,
                      " kHz FAILED", crlf);
            }
        }
    }
    return bad;
}

void tq_integrity() {
    if (!need_peer()) {
        return;
    }
#if !defined(I2C4_BASE)
    if constexpr (partner_g0) {
        peer_i2c4 = false;
        print(serial, "  the partner's I2C4 client legs: compiled out, the STM32G0 has no I2C4", crlf);
    } else {
        peer_i2c4 = peer_is_stm32h5();
        if (!peer_i2c4) {
            print(serial, "  the peer's ident is not the STM32H5's: its I2C4 client is not asked for", crlf);
        }
    }
#endif
    // Five host configurations (I2C1 on the interrupt, I2C1 on the engines,
    // I2C4 on the interrupt, I2C4 on the engines, I2C4's engined host on the
    // interrupt) x two clients x three speeds: thirty actions.
    uint8_t seed = 0x11;
    uint16_t bad = 0;
    bool entries_ok = true;
    bad += integrity_host<Host1>(I2cEngine::interrupt, "I2C1 interrupt", seed, entries_ok);
    bad += integrity_host<Host1D>(I2cEngine::dma, "I2C1 dma", seed, entries_ok);
#if defined(I2C4_BASE)
    bad += integrity_host<Host4>(I2cEngine::interrupt, "I2C4 interrupt", seed, entries_ok);
    bad += integrity_host<Host4D>(I2cEngine::dma, "I2C4 dma", seed, entries_ok);
    bad += integrity_host<Host4D>(I2cEngine::interrupt, "I2C4 engined host on the interrupt", seed, entries_ok);
    print(serial, "  ", 30u - bad, " of 30 actions exact (90 tenures)", crlf);
    bench.verdict("I2C1 and I2C4 hosts, interrupt and dma, against I2C1 and I2C4 clients at Sm, Fm and Fm+: every "
                  "write, read and write-then-read exact at both ends, one repeated START each",
                  bad == 0u);
#else
    // No I2C4 here: the two I2C1 hosts against both of the peer's clients
    // (its I2C4 asked only of an STM32H5 peer, peer_i2c4).
    print(serial, "  I2C4's three hosts: compiled out, no I2C4 on this part", crlf);
    const uint16_t actions = peer_i2c4 ? 12u : 6u;
    print(serial, "  ", actions - bad, " of ", actions, " actions exact (", 3u * actions, " tenures)", crlf);
    bench.verdict("I2C1 hosts, interrupt and dma, against I2C1 and I2C4 clients at Sm, Fm and Fm+: every "
                  "write, read and write-then-read exact at both ends, one repeated START each",
                  bad == 0u);
#endif
    bench.verdict("... each tenure in the interrupts counted: on the pump a write or a read of 16 in 16 and the write "
                  "of 2 then read of 16 in 18, on the engines 1, 1 and 2 (TC and STOPF)",
                  entries_ok);
}

// =============================================================================
// v - the hosts on PLL3's R
// =============================================================================

void tv_pll_hosts() {
    if (!need_peer()) {
        return;
    }
    // I2C1 and I2C4, on the interrupt and on the engines, kernel PLL3's R at
    // 50 MHz, against the peer's I2C1 and I2C4 at Sm and Fm: sixteen actions;
    // Fm+ printed.
    uint8_t seed = 0x2B;
    uint16_t bad = 0;
    bool entries_ok = true;
    uint16_t runs = 0;
#if !defined(I2C4_BASE)
    if constexpr (partner_g0) {
        peer_i2c4 = false;
        print(serial, "  the partner's I2C4 client legs: compiled out, the STM32G0 has no I2C4", crlf);
    } else {
        peer_i2c4 = peer_is_stm32h5();
        if (!peer_i2c4) {
            print(serial, "  the peer's ident is not the STM32H5's: its I2C4 client is not asked for", crlf);
        }
    }
#endif
    for (uint8_t client : {uint8_t{0}, h5twi::opt_i2c4}) {
#if !defined(I2C4_BASE)
        if (client != 0u && !peer_i2c4) {
            continue;
        }
#endif
        for (I2cSpeed s : {I2cSpeed::standard_100k, I2cSpeed::fast_400k}) {
#if defined(I2C4_BASE)
            for (uint8_t h = 0; h < 4u; ++h) {
                seed = static_cast<uint8_t>(seed + 37u);
                const bool ok = h == 0 ? integrity_run<Host1>(client, s, I2cEngine::interrupt, seed, entries_ok, I2cClock::pll3_r)
                                : h == 1 ? integrity_run<Host1D>(client, s, I2cEngine::dma, seed, entries_ok, I2cClock::pll3_r)
                                : h == 2 ? integrity_run<Host4>(client, s, I2cEngine::interrupt, seed, entries_ok, I2cClock::pll3_r)
                                         : integrity_run<Host4D>(client, s, I2cEngine::dma, seed, entries_ok, I2cClock::pll3_r);
#else
            for (uint8_t h = 0; h < 2u; ++h) {   // no I2C4 on this part: hosts 2 and 3 compiled out
                seed = static_cast<uint8_t>(seed + 37u);
                const bool ok = h == 0 ? integrity_run<Host1>(client, s, I2cEngine::interrupt, seed, entries_ok, I2cClock::pll3_r)
                                       : integrity_run<Host1D>(client, s, I2cEngine::dma, seed, entries_ok, I2cClock::pll3_r);
#endif
                ++runs;
                if (!ok) {
                    ++bad;
                    print(serial, "    host ", h, " -> client I2C", client ? 4 : 1, " at ", i2c_speed_hz(s) / 1000u,
                          " kHz FAILED", crlf);
                }
            }
        }
    }
    print(serial, "  ", runs - bad, " of ", runs, " actions exact on PLL3's R (", 3u * runs, " tenures)", crlf);
#if defined(I2C4_BASE)
    bench.verdict("I2C1 and I2C4 hosts on PLL3's R, interrupt and dma, against I2C1 and I2C4 clients at Sm and Fm: "
                  "every write, read and write-then-read exact at both ends",
                  bad == 0u && entries_ok);
#else
    print(serial, "  I2C4's hosts: compiled out, no I2C4 on this part", crlf);
    bench.verdict("I2C1 hosts on PLL3's R, interrupt and dma, against I2C1 and I2C4 clients at Sm and Fm: "
                  "every write, read and write-then-read exact at both ends",
                  bad == 0u && entries_ok);
#endif
    bool plus = true;
    plus = integrity_run<Host1>(0, I2cSpeed::fast_plus_1m, I2cEngine::interrupt, seed, entries_ok, I2cClock::pll3_r);
    print(serial, "  Fm+ on PLL3's R, I2C1 to I2C1: ", plus ? "exact" : "NOT exact", " (printed, not judged)", crlf);
#if defined(I2C4_BASE)
    bench.verdict("each host's kernel field reads code 01, PLL3's R (11.8.43), and its kernel rate is the type's",
                  bring<Host4>(I2cClock::pll3_r) && I2c<4>::kernel_clock() == 1u &&
                      Host4::kernel_hz() == SysClock::pll3_r_hz);
#else
    bench.verdict("each host's kernel field reads code 01, PLL3's R (11.8.43), and its kernel rate is the type's",
                  bring<Host1>(I2cClock::pll3_r) && I2c<1>::kernel_clock() == 1u &&
                      Host1::kernel_hz() == SysClock::pll3_r_hz);
#endif
    (void)bring<Host1>();
}

// =============================================================================
// n - NACKs
// =============================================================================

template <typename H>
bool nack_data_run(I2cEngine e) {
    twilink::Params a = serve_params(3, 0);
    a.nack_at = 3;
    if (!peer_act(h5twi::serve_h5, a)) {
        return false;
    }
    static uint8_t out[8] = {0x10, 0x11, 0x12, 0x13, 0x14, 0x15, 0x16, 0x17};
    (void)bring<H>();
    const uint8_t st = tenure<H>(peer_addr, out, 8, nullptr, 0, I2cSpeed::fast_400k, e);
    twilink::Report rep{};
    const bool got = peer_report(rep);
    const bool ok = st == i2c_nack_data && got && rep.aux0 == 3u && (rep.flags & twilink::report_nacked) != 0u;
    if (!ok) {
        print(serial, "    nack at 3: status ", st, " peer rx ", rep.aux0, " flags ", hex(rep.flags), crlf);
    }
    return ok;
}

template <typename H>
bool nack_addr_run(I2cEngine e) {
    twilink::Params a = serve_params(0, 0, 40);
    a.flags = twilink::flag_deaf;
    if (!peer_act(h5twi::serve_h5, a)) {
        return false;
    }
    static uint8_t out[4] = {1, 2, 3, 4};
    static uint8_t in[4];
    (void)bring<H>();
    const uint8_t s1 = tenure<H>(peer_addr, out, 4, nullptr, 0, I2cSpeed::fast_400k, e);
    const uint8_t s2 = tenure<H>(peer_addr, nullptr, 0, in, 4, I2cSpeed::fast_400k, e);
    const uint8_t s3 = tenure<H>(peer_addr, out, 1, in, 4, I2cSpeed::fast_400k, e);
    settle_ms(45);
    return s1 == i2c_nack_addr && s2 == i2c_nack_addr && s3 == i2c_nack_addr;
}

template <typename H>
bool clean_after(I2cEngine e) {
    twilink::Params a = serve_params(8, 0);
    if (!peer_act(h5twi::serve_h5, a)) {
        return false;
    }
    static uint8_t out[8] = {9, 8, 7, 6, 5, 4, 3, 2};
    (void)bring<H>();
    const uint8_t st = tenure<H>(peer_addr, out, 8, nullptr, 0, I2cSpeed::fast_400k, e);
    twilink::Report rep{};
    return st == i2c_ok && peer_report(rep) && rep.aux0 == 8u && rep.sum == 44u;
}

void tn_nack() {
    if (!need_peer()) {
        return;
    }
#if defined(I2C4_BASE)
    const bool d1 = nack_data_run<Host1>(I2cEngine::interrupt) && nack_data_run<Host1D>(I2cEngine::dma) &&
                    nack_data_run<Host4>(I2cEngine::interrupt);
    bench.verdict("a data byte refused mid-write (the peer's byte control, byte 3 of 8) ends i2c_nack_data, the peer "
                  "having taken three, interrupt and dma, I2C1 and I2C4",
                  d1);
#else
    const bool d1 = nack_data_run<Host1>(I2cEngine::interrupt) && nack_data_run<Host1D>(I2cEngine::dma);
    print(serial, "  I2C4's leg: compiled out, no I2C4 on this part", crlf);
    bench.verdict("a data byte refused mid-write (the peer's byte control, byte 3 of 8) ends i2c_nack_data, the peer "
                  "having taken three, interrupt and dma, I2C1",
                  d1);
#endif
    const bool c1 = clean_after<Host1D>(I2cEngine::dma);
    bench.verdict("the next tenure on the same engines runs exact (the transmit channel given back)", c1);
    const bool a1 = nack_addr_run<Host1>(I2cEngine::interrupt) && nack_addr_run<Host1D>(I2cEngine::dma);
    bench.verdict("with the peer parked at another address a write, a read and a write-then-read end i2c_nack_addr",
                  a1);
}

// =============================================================================
// s - clock stretching by a slow target
// =============================================================================

template <typename H>
bool stretch_run(I2cEngine e, bool read, uint32_t& took_us) {
    constexpr uint16_t hold = 400;
    twilink::Params a = serve_params(read ? 9u : 8u, 0);
    a.hold_us = hold;
    if (!peer_act(h5twi::serve_h5, a)) {
        return false;
    }
    static uint8_t out[8] = {0x21, 0x22, 0x23, 0x24, 0x25, 0x26, 0x27, 0x28};
    static uint8_t in[8];
    (void)bring<H>();
    drain_console();
    const uint32_t t0 = CycleCounter::now();
    const uint8_t st = read ? tenure<H>(peer_addr, nullptr, 0, in, 8, I2cSpeed::fast_400k, e)
                            : tenure<H>(peer_addr, out, 8, nullptr, 0, I2cSpeed::fast_400k, e);
    took_us = (CycleCounter::now() - t0) / (SysClock::hz / 1'000'000u);
    twilink::Report rep{};
    const bool got = peer_report(rep);
    bool bytes = got;
    if (read) {
        for (uint8_t i = 0; i < 8u; ++i) {
            bytes = bytes && in[i] == static_cast<uint8_t>(0x30u + i);
        }
    } else {
        bytes = bytes && rep.aux0 == 8u && rep.sum == 0x124u;
    }
    // The peer holds `hold` before answering the address match and before
    // each byte (twi_peer.cpp), each hold at most its poll turn (2 us) late;
    // a hold stretches SCL only where 53.4.7 says a receiver or a
    // transmitter stretches, and the next byte shifts under it.
    // A write (the peer receiving): the match's hold, then byte 1's nine
    // clocks, then a hold per byte read, under which the next byte shifts
    // in and stretches with RXNE still up; byte 8 arrives with RXDR empty,
    // so its hold falls after the STOP: eight holds, and outside them the
    // address with its ACK (9 clocks), byte 1 (9) and byte 8's ACK (1), 19
    // periods, with the START and the STOP.
    // A read (the peer transmitting): the match's hold, then a hold before
    // each byte is written, under which the byte before shifts out; byte 8
    // and its NACK shift under the hold for a ninth byte nobody takes: nine
    // whole holds, and outside them the address (9 clocks) and byte 8 with
    // its NACK (9), 18 periods, with the START and the STOP.
    // The bus is Fm on the HSI: a period between rate_bounds()'s floor and
    // ceiling (letter c's, the HSI's 1.6 % in both). lo = holds x hold +
    // periods x floor; hi = holds x (hold + 2) + (periods + 2, the START and
    // the STOP) x ceiling + 50 us for start() and the STOPF entry.
    const Rate fm = rate_bounds<H>(I2cSpeed::fast_400k);
    const uint32_t per_us = SysClock::hz / 1'000'000u;
    const uint32_t holds = read ? 9u : 8u;
    const uint32_t periods = read ? 18u : 19u;
    // THE STM32G0 PEER'S HOLD is counted in its core's cycles (delay_us on
    // its SysTick), and its core runs on the HSI16 through the PLL, inside
    // DS13560 table 44's -1.85 .. +1.56 %: a 400 us hold lasts 393.9 to
    // 407.5 us, taken as hold - 7 and hold + 8. Its turn, counted in the
    // release listing of twi_peer's serve loop: a flag that rises just after
    // it was polled waits one idle turn (52 instructions, 76 cycles with no
    // wait state, 108 with the flash's two on each of its eight taken
    // branches and two on each of its seven I2C reads), then the path to
    // the hold (64 cycles, 88), the call into delay_us and back (52, 62)
    // and the byte written after it (20, 24): 212 cycles with no wait state
    // and 282 with them, 4.4 us at 64 MHz at most, taken as 5 us. The STM32H5 peer's is counted on its
    // crystal, its turn 2 us.
    constexpr uint32_t hold_lo = partner_g0 ? hold - (hold * 16u + 999u) / 1000u : hold;
    constexpr uint32_t hold_hi = partner_g0 ? hold + (hold * 19u + 999u) / 1000u + 5u : hold + 2u;
    const uint32_t lo = holds * hold_lo + periods * fm.low / per_us;
    const uint32_t hi = holds * hold_hi + ((periods + 2u) * fm.high + per_us - 1u) / per_us + 50u;
    const bool ok = st == i2c_ok && bytes && took_us >= lo && took_us <= hi;
    if (!ok) {
        print(serial, "    ", read ? "read" : "write", ": status ", st, " took ", took_us, " us (", lo, "..", hi, ")",
              crlf);
    }
    return ok;
}

void ts_stretch() {
    if (!need_peer()) {
        return;
    }
    uint32_t t1 = 0, t2 = 0, t3 = 0, t4 = 0;
    const bool w = stretch_run<Host1>(I2cEngine::interrupt, false, t1) && stretch_run<Host1D>(I2cEngine::dma, false, t2);
    const bool r = stretch_run<Host1>(I2cEngine::interrupt, true, t3) && stretch_run<Host1D>(I2cEngine::dma, true, t4);
    print(serial, "  eight bytes under a 400 us hold a byte: write ", t1, " / ", t2, " us, read ", t3, " / ", t4,
          " us (interrupt / dma)", crlf);
    bench.verdict("a target holding 400 us at the match and before each byte, at Fm on the HSI: the write takes eight "
                  "holds and 19 to 21 periods, every byte intact, interrupt and dma",
                  w);
    bench.verdict("... the read nine holds and 18 to 20 periods", r);
}

// =============================================================================
// r - the reserved addresses, against a target that takes every address
// =============================================================================

void tr_reserved() {
    if (!need_peer()) {
        return;
    }
    twilink::Params a = serve_params(1, h5twi::opt_wide, 150);
    if (!peer_act(h5twi::serve_h5, a)) {
        return;
    }
    (void)bring<Host1>();
    static uint8_t one = 0x5A;
    bool refused = true;
    for (uint16_t ad = 0; ad < 0x80u; ++ad) {
        if (!i2c_address_in_range(static_cast<uint8_t>(ad))) {
            refused = refused && tenure<Host1>(static_cast<uint8_t>(ad), &one, 1, nullptr, 0, I2cSpeed::fast_400k) ==
                                     i2c_rejected;
        }
    }
    const uint8_t legal = tenure<Host1>(0x22, &one, 1, nullptr, 0, I2cSpeed::fast_400k);
    twilink::Report rep{};
    const bool got = peer_report(rep);
    print(serial, "  the wide target saw ", rep.addr_hits, " address match(es), the last ", hex(rep.last_addr), ", ",
          rep.stops, " STOP(s)", crlf);
    bench.verdict("the sixteen reserved addresses are refused before the wire: a target acknowledging every address "
                  "and the general call saw one match alone, the legal 0x22 after them",
                  refused && legal == i2c_ok && got && rep.addr_hits == 1u && rep.last_addr == 0x22u && rep.stops == 1u);
}

// =============================================================================
// t - 10-bit addressing on the resource
// =============================================================================

/// One 10-bit tenure on the resource, polled: a write half and/or a read
/// half, the read behind a repeated START with HEAD10R when both are named
/// (53.4.9's sequence), or with the complete header when alone. False on a
/// NACK, an error or a bound run out.
bool raw10(uint16_t addr, const uint8_t* tx, uint8_t txn, uint8_t* rx, uint8_t rxn) {
    using S = Raw1;
    S::clear(I2cClear::all);
    const bool both = txn != 0u && rxn != 0u;
    if (!S::transfer_now(addr, txn == 0u, txn != 0u ? txn : rxn, !both, false, I2cAddressMode::ten_bit)) {
        return false;
    }
    uint8_t i = 0;
    const uint32_t budget = Ruler::hz() / 100u;
    const uint32_t t0 = CycleCounter::now();
    bool reading = txn == 0u;
    for (;;) {
        if (CycleCounter::now() - t0 > budget) {
            (void)S::cycle();
            return false;
        }
        const uint32_t f = S::flags();
        if ((f & (I2cFlag::nack | I2cFlag::errors)) != 0u) {
            (void)wait_until<Ruler>([] { return Raw1::flag(I2cFlag::stop); }, 1000u);
            S::clear(I2cClear::all);
            return false;
        }
        if (!reading && (f & I2cFlag::txis) != 0u) {
            S::data(tx[i++]);
            continue;
        }
        if (reading && (f & I2cFlag::rxne) != 0u) {
            rx[i++] = S::data();
            continue;
        }
        if ((f & I2cFlag::transfer_complete) != 0u) {
            reading = true;
            i = 0;
            (void)S::transfer_now(addr, true, rxn, true, false, I2cAddressMode::ten_bit, true);
            continue;
        }
        if ((f & I2cFlag::stop) != 0u) {
            S::clear(I2cClear::stop);
            return true;
        }
    }
}

void tt_ten_bit() {
    if (!need_peer()) {
        return;
    }
    constexpr uint16_t addr10 = 0x2C5;
    twilink::Params a = serve_params(8u + 8u + 2u + 8u, h5twi::opt_ten_bit);
    a.aux16 = addr10;
    a.seed = 0x60;
    if (!peer_act(h5twi::serve_h5, a)) {
        return;
    }
    (void)bring<Host1>();
    Raw1::enables(0);   // the resource polled: no interrupt of the host's
    static uint8_t out[8] = {0xA0, 0xA1, 0xA2, 0xA3, 0xA4, 0xA5, 0xA6, 0xA7};
    static uint8_t in1[8];
    static uint8_t in2[8];
    const bool w = raw10(addr10, out, 8, nullptr, 0);
    const bool r = raw10(addr10, nullptr, 0, in1, 8);
    const bool wr = raw10(addr10, out, 2, in2, 8);
    bool reads = true;
    for (uint8_t i = 0; i < 8u; ++i) {
        reads = reads && in1[i] == static_cast<uint8_t>(0x60u + i) && in2[i] == static_cast<uint8_t>(0x68u + i);
    }
    twilink::Report rep{};
    const bool got = peer_report(rep);
    print(serial, "  10-bit 0x2C5: peer rx ", rep.aux0, " tx ", rep.aux1, " hits ", rep.addr_hits, " stops ", rep.stops,
          " last ADDCODE ", hex(rep.last_addr), crlf);
    bench.verdict("a 10-bit write, a read with the complete header and a write-then-read with HEAD10R, exact at both "
                  "ends (the peer's 10-bit OA1)",
                  w && r && wr && reads && got && rep.aux0 == 10u && rep.sum == static_cast<uint16_t>(0x51Cu + 0x141u) &&
                      rep.stops == 3u);
    bench.verdict("ADDCODE reads the 10-bit header 0b11110xx (53.9.7): 0x78 | the address's two MSBs",
                  got && rep.last_addr == static_cast<uint8_t>(0x78u | (addr10 >> 8)));

    // A 10-bit header nobody acknowledges. 53.4.9 says the controller
    // "keeps resending the target address in a loop until the first address
    // byte ... is acknowledged", ADDRCF quitting it; the NACK rule of the
    // same section sends a STOP after any NACK. What the silicon does is
    // counted over 2 ms: the NACKs, the STOPs, and whether START or BUSY
    // still stand.
    (void)bring<Host1>();
    Raw1::enables(0);
    Raw1::clear(I2cClear::all);
    (void)Raw1::transfer_now(0x155, false, 1, true, false, I2cAddressMode::ten_bit);
    uint32_t nacks = 0;
    uint32_t stops = 0;
    const uint32_t t0 = CycleCounter::now();
    while (CycleCounter::now() - t0 < Ruler::hz() / 500u) {   // 2 ms
        const uint32_t f = Raw1::flags();
        if ((f & I2cFlag::nack) != 0u) {
            ++nacks;
            Raw1::clear(I2cClear::nack);
        }
        if ((f & I2cFlag::stop) != 0u) {
            ++stops;
            Raw1::clear(I2cClear::stop);
        }
    }
    const bool still = Raw1::starting() || Raw1::busy();
    print(serial, "  a 10-bit header nobody answers: ", nacks, " NACK(s) and ", stops, " STOP(s) in 2 ms, START or BUSY "
                  "still up ", still, crlf);
    bench.verdict("a 10-bit header nobody acknowledges ends at one NACK and its STOP, as a 7-bit address does - the "
                  "resending loop 53.4.9 describes does not run",
                  nacks == 1u && stops == 1u && !still);
    (void)Raw1::cycle();
    Raw1::clear(I2cClear::all);
}

// =============================================================================
// g - the rates with a target
// =============================================================================

alignas(4) uint8_t big[255];

template <typename H>
bool rate_run(I2cSpeed s, bool fmp, uint32_t& period, const Rate& model) {
    twilink::Params a = serve_params(255, fmp ? h5twi::opt_fmp : uint8_t{0}, 400);
    if (!peer_act(h5twi::serve_h5, a)) {
        return false;
    }
    uint32_t x = 0xC0FFEEu;
    uint16_t sum = 0;
    for (uint8_t& b : big) {
        b = xorshift8(x);
        sum = static_cast<uint16_t>(sum + b);
    }
    (void)bring<H>();
    H::fast_plus_drive(fmp);
    drain_console();
    const uint32_t t0 = CycleCounter::now();
    const uint8_t st = tenure<H>(peer_addr, big, 255, nullptr, 0, s, I2cEngine::dma, 300'000u);
    const uint32_t took = CycleCounter::now() - t0;
    H::fast_plus_drive(false);
    // 256 bytes of nine clocks; the START's and the STOP's own time is one
    // period each, so the tenure is 2306 periods to within two.
    period = took / 2306u;
    twilink::Report rep{};
    const bool got = peer_report(rep);
    const bool ok = st == i2c_ok && got && rep.aux0 == 255u && rep.sum == sum && period + 2u * model.res >= model.low &&
                    period <= model.high + model.high / 100u + 2u * model.res;
    print(serial, "    ", i2c_speed_hz(s) / 1000u, " kHz", fmp ? " (Fm+ drive)" : "", ": 255 bytes in ",
          took / (SysClock::hz / 1'000'000u), " us, a period of ", period, " cycles (", SysClock::hz / (period ? period : 1u),
          " Hz; model ", model.low, "..", model.high, "), peer sum ", ok ? "exact" : "WRONG", crlf);
    return ok;
}

void tg_rates() {
    if (!need_peer()) {
        return;
    }
    (void)bring<Host1D>();
    Rate model[3];
    // The model of letter c, measured here on the bus with the peer attached
    // (its address nobody's): the target's own min stretch after each edge
    // (53.4.5's note) is shorter than this host's SCLL at each speed.
    uint8_t i = 0;
    for (I2cSpeed s : {I2cSpeed::standard_100k, I2cSpeed::fast_400k, I2cSpeed::fast_plus_1m}) {
        model[i++] = measure_rate<Host1D>(s);
    }
    uint32_t p[4] = {};
    const bool sm = rate_run<Host1D>(I2cSpeed::standard_100k, false, p[0], model[0]);
    const bool fm = rate_run<Host1D>(I2cSpeed::fast_400k, false, p[1], model[1]);
    const bool fp = rate_run<Host1D>(I2cSpeed::fast_plus_1m, false, p[2], model[2]);
    const bool fpd = rate_run<Host1D>(I2cSpeed::fast_plus_1m, true, p[3], model[2]);
    bench.verdict("255-byte writes at Sm, Fm and Fm+ arrive exact, the period inside the address phase's floor and "
                  "ceiling (no stretch from the target)",
                  sm && fm && fp);
    bench.verdict("Fm+ with the 20 mA drive (I2C_CR1.FMP) on both ends: exact, the same period", fpd);
}

// =============================================================================
// u - ADDRACLR and STOPFACLR in the target's path
// =============================================================================

void tu_autoclear() {
    if constexpr (partner_g0) {
        bench.skip_rest("ADDRACLR and STOPFACLR: compiled out, the partner's I2C (the STM32G0's, RM0444 ch. 32) has "
                        "neither");
        return;
    }
    if (!need_peer()) {
        return;
    }
    static uint8_t out[8] = {0x81, 0x82, 0x83, 0x84, 0x85, 0x86, 0x87, 0x88};
    // (1) A receiving target on the GPDMA alone: with ADDRACLR the match
    // stretches nothing and both writes land; without it the first write
    // stands at the address until the target's deadline releases the bus.
    twilink::Params a = serve_params(16, h5twi::opt_addr_aclr, 100);
    a.spare = h5twi::dma_receive;
    bool with_ok = peer_act(h5twi::serve_h5, a);
    (void)bring<Host1>();
    const uint8_t s1 = tenure<Host1>(peer_addr, out, 8, nullptr, 0, I2cSpeed::fast_400k);
    const uint8_t s2 = tenure<Host1>(peer_addr, out, 8, nullptr, 0, I2cSpeed::fast_400k);
    twilink::Report r1{};
    with_ok = with_ok && peer_report(r1) && s1 == i2c_ok && s2 == i2c_ok && r1.count == 16u &&
              r1.sum == 2u * 0x424u && r1.first == 0u;
    print(serial, "  ADDRACLR, DMA alone: statuses ", s1, "/", s2, ", landed ", r1.count, ", ADDR standing ", r1.first,
          crlf);
    bench.verdict("a target on the GPDMA alone with ADDRACLR takes two writes whole with no CPU action, ADDR never "
                  "standing",
                  with_ok);
    a.aux8 = 0;
    a.ms = 60;
    bool without_ok = peer_act(h5twi::serve_h5, a);
    (void)bring<Host1>();
    const uint32_t t0 = CycleCounter::now();
    const uint8_t s3 = tenure<Host1>(peer_addr, out, 8, nullptr, 0, I2cSpeed::fast_400k, I2cEngine::interrupt,
                                     200'000u);
    const uint32_t stood_us = (CycleCounter::now() - t0) / (SysClock::hz / 1'000'000u);
    twilink::Report r2{};
    without_ok = without_ok && peer_report(r2);
    print(serial, "  without ADDRACLR: the write stood ", stood_us, " us (status ", s3, "), landed ", r2.count,
          ", ADDR standing ", r2.first, crlf);
    // The peer's deadline is 60 ms from its ack, the tenure starting 3 ms
    // (arm_ms) and a command's read after it: at least 50 ms of the stretch.
    bench.verdict("... without it the match stretches SCL until the target lets go (at least 50 ms here)",
                  without_ok && stood_us >= 50'000u && r2.first == 1u);

    // (2) A NOSTRETCH transmitter on the GPDMA alone, STOPF never cleared by
    // software: the second read's first byte underruns without STOPFACLR
    // (53.4.8), and not with it; the bytes are the pattern's either way.
    static uint8_t in[16];
    bool ovr_case[2] = {false, false};
    bool bytes_case[2] = {false, false};
    for (uint8_t k = 0; k < 2u; ++k) {
        twilink::Params b = serve_params(17, static_cast<uint8_t>(h5twi::opt_no_stretch | (k ? h5twi::opt_stop_aclr : 0u)),
                                         80);
        b.spare = h5twi::dma_transmit;
        b.seed = 0x50;
        if (!peer_act(h5twi::serve_h5, b)) {
            continue;
        }
        (void)bring<Host1>();
        const uint8_t q1 = tenure<Host1>(peer_addr, nullptr, 0, in, 8, I2cSpeed::standard_100k);
        const uint8_t q2 = tenure<Host1>(peer_addr, nullptr, 0, in + 8, 8, I2cSpeed::standard_100k);
        twilink::Report r{};
        const bool got = peer_report(r);
        bool exact = q1 == i2c_ok && q2 == i2c_ok;
        for (uint8_t i = 0; i < 16u; ++i) {
            exact = exact && in[i] == static_cast<uint8_t>(0x50u + i);
        }
        ovr_case[k] = got && r.mstatus == 1u;
        bytes_case[k] = exact;
        print(serial, "  NOSTRETCH DMA transmitter, STOPFACLR ", k, ": OVR standing ", r.mstatus, ", STOPF standing ",
              r.stops, ", bytes ", exact ? "exact" : "WRONG", crlf);
    }
    bench.verdict("without STOPFACLR a STOPF left standing makes the next read's first byte an underrun (OVR, 53.4.8)",
                  ovr_case[0]);
    bench.verdict("with STOPFACLR no underrun; the bytes are the pattern's in both cases", !ovr_case[1] &&
                                                                                            bytes_case[0] &&
                                                                                            bytes_case[1]);
}

// =============================================================================
// e - ES0565 2.14.1 staged
// =============================================================================

/// 64 bytes written to the peer with this board's TIMINGR replaced by hand
/// (after the host's own, at Sm) when `word` is not zero; the peer's
/// kernel is the CSI when `csi`. Answers the bytes the peer got wrong, or
/// 0xFFFF when the tenure did not complete.
uint16_t staged_errors(uint32_t word, bool csi) {
    twilink::Params a = serve_params(64, csi ? h5twi::opt_csi : uint8_t{0}, 200);
    a.target = 0;
    if (!peer_act(h5twi::serve_h5, a)) {
        return 0xFFFFu;
    }
    uint32_t x = 0x1234567u;
    uint16_t sum = 0;
    for (uint8_t i = 0; i < 64u; ++i) {
        big[i] = xorshift8(x);
        sum = static_cast<uint16_t>(sum + big[i]);
    }
    (void)bring<Host1>();
    if (word != 0u) {
        // The host's applied speed stays Sm, so its next start() keeps this word.
        (void)Raw1::disable();
        Raw1::regs().TIMINGR = word;
        Raw1::enable();
    }
    const uint8_t st = tenure<Host1>(peer_addr, big, 64, nullptr, 0, I2cSpeed::standard_100k);
    release_all();
    twilink::Report rep{};
    if (!peer_report(rep)) {
        return 0xFFFFu;
    }
    print(serial, "    word ", hex(word), csi ? ", peer on the CSI" : ", peer on the HSI", ": status ", st, ", peer got ",
          rep.aux0, " bytes, sum ", hex(rep.sum), " (", hex(sum), ")", crlf);
    if (st == i2c_ok && rep.aux0 == 64u && rep.sum == sum) {
        return 0;
    }
    return st == i2c_ok ? 1u : 2u;
}

void te_erratum() {
    if constexpr (partner_g0) {
        bench.skip_rest("ES0565 2.14.1 is the STM32H5 target's, staged with its kernel on the CSI: compiled out, the "
                        "partner is an STM32G0 (no CSI, and not the erratum's silicon)");
        return;
    }
    if (!need_peer()) {
        return;
    }
    // The short-setup word, at the HSI's 32 MHz: PRESC 3 (125 ns), SDADEL 15
    // (1875 ns of hold, plus a kernel period), SCLDEL 0, SCLL = SCLH = 15
    // (2 us each). SCL's low lasts the longer of tSCLL and 53.4.5's minimum
    // stretch, [(15 + 0 + 1) x 4 + 1] x 31.25 = 2031 ns, so SDA changes
    // 1906 ns into it and the setup on the wire is 125 ns (less the rise):
    // under the CSI's 250 ns kernel period, over the HSI's 31.25 ns. Both
    // targets meet 53.4.3 at this tLOW (2 us - 160 ns over 4 is 460 ns).
    constexpr uint32_t short_setup = (3u << I2C_TIMINGR_PRESC_Pos) | (0u << I2C_TIMINGR_SCLDEL_Pos) |
                                     (15u << I2C_TIMINGR_SDADEL_Pos) | (15u << I2C_TIMINGR_SCLH_Pos) |
                                     (15u << I2C_TIMINGR_SCLL_Pos);
    // And 94 ns: PRESC 2 (93.75 ns), the same fields; SCL low [(16) x 3 + 1]
    // x 31.25 = 1531 ns, (1531 - 160) / 4 = 343 ns over the CSI's period.
    constexpr uint32_t shorter_setup = (2u << I2C_TIMINGR_PRESC_Pos) | (15u << I2C_TIMINGR_SDADEL_Pos) |
                                       (15u << I2C_TIMINGR_SCLH_Pos) | (15u << I2C_TIMINGR_SCLL_Pos);
    const uint16_t staged = staged_errors(short_setup, true);
    const uint16_t staged2 = staged_errors(shorter_setup, true);
    const uint16_t control_hsi = staged_errors(short_setup, false);
    const uint16_t control_setup = staged_errors(0u, true);
    print(serial, "  ES0565 2.14.1 staged (a 4 MHz target): at 125 ns of setup ",
          staged == 0u ? "no fault seen" : (staged == 0xFFFFu ? "no answer" : "FAULT"), ", at 94 ns ",
          staged2 == 0u ? "no fault seen" : (staged2 == 0xFFFFu ? "no answer" : "FAULT"), crlf);
    bench.verdict("the same short setup to a target on the HSI's 32 MHz arrives exact", control_hsi == 0u);
    bench.verdict("the CSI target takes the host's own Sm word (1250 ns of setup) exact", control_setup == 0u);
    bench.verdict("the staged cases completed and were judged (the outcome printed above)",
                  staged != 0xFFFFu && staged2 != 0xFFFFu);
}

// =============================================================================
// k - the cost
// =============================================================================

/// The main loop's turns until the tenure ends or `limit` turns: one
/// function for the calibration and the measurement, so both count the
/// same instructions.
[[gnu::noinline]] uint32_t spin_turns(uint32_t limit) {
    uint32_t turns = 0;
    while (!host_done && turns < limit) {
        ++turns;
    }
    return turns;
}

/// The core cycles a tenure takes from the main loop: the elapsed time
/// less what the loop's own turns account for, so every entry, exit and
/// body of every vector counts, and start() too.
template <typename H>
uint32_t stolen(uint8_t* tx, uint8_t txn, uint8_t* rx, uint8_t rxn, I2cSpeed s, I2cEngine e, uint32_t turn_x16,
                uint8_t& st, uint32_t& took) {
    typename H::Request r{};
    r.addr = peer_addr;
    r.tx = lend<Lease::reply>(static_cast<const uint8_t*>(tx));
    r.tx_len = txn;
    r.rx = lend<Lease::reply>(rx);
    r.rx_len = rxn;
    r.speed = s;
    r.engine = e;
    host_done = false;
    const uint32_t t0 = CycleCounter::now();
    (void)H::start(r);
    const uint32_t turns = spin_turns(0xFFFF'FFFFu);
    took = CycleCounter::now() - t0;
    st = host_status;
    const uint32_t looped = static_cast<uint32_t>((static_cast<uint64_t>(turns) * turn_x16) / 16u);
    return took > looped ? took - looped : 0u;
}

/// The loop's turn in sixteenths of a cycle, over 100000 turns with no
/// tenure running.
uint32_t loop_turn_x16() {
    host_done = false;
    const uint32_t t0 = CycleCounter::now();
    const uint32_t turns = spin_turns(100'000u);
    return (CycleCounter::now() - t0) * 16u / turns;
}

/// The smallest length N from `from` with E <= F + (N - 1) x b
/// (docs/design/i2c-bus.md's inequality, the pump taking no entry for a
/// write's first byte nor a read's last).
uint32_t crossover(uint32_t e, uint32_t f, uint32_t b, uint32_t from) {
    if (b == 0u) {
        return 0u;
    }
    const uint32_t n = e > f ? (e - f + b - 1u) / b + 1u : 1u;
    return n > from ? n : from;
}

void tk_cost() {
    if (!need_peer()) {
        return;
    }
    static uint8_t out[32];
    static uint8_t in[32];
    for (uint8_t i = 0; i < 32u; ++i) {
        out[i] = static_cast<uint8_t>(i * 7u);
    }
    // Writes and reads of 2 and 32 bytes, on the pump and on the engines, at
    // each speed. The glue's share of every figure is its entry count (one
    // load, add and store) and the suite's dispatch to the live host.
    bool all_ok = true;
    bool all_quiet = true;
    bool entries_ok = true;
    bool pace_ok = true;
    bool cheaper = true;
    uint32_t lengthened = 0;
    uint32_t late = 0;
    (void)bring<Host1D>();
    const uint32_t turn = loop_turn_x16();
    for (I2cSpeed s : {I2cSpeed::standard_100k, I2cSpeed::fast_400k, I2cSpeed::fast_plus_1m}) {
        uint32_t c[2][2][2] = {};   // [dma][read][long]
        uint32_t wall[2][2] = {};   // [dma][read], 32 bytes
        uint32_t entries[2][2] = {};
        for (uint8_t dma = 0; dma < 2u; ++dma) {
            for (uint8_t rd = 0; rd < 2u; ++rd) {
                for (uint8_t lg = 0; lg < 2u; ++lg) {
                    const uint8_t n = lg ? 32u : 2u;
                    // A tick inside the tenure would add its handler to the
                    // figure, and a 32-byte tenure at Sm outlasts the tick's
                    // millisecond: the ticker is paused for the measured
                    // tenure, and a run the witness still calls lengthened is
                    // repeated, at most six times (util/test_wait.hpp's rule).
                    bool quiet = false;
                    for (uint8_t attempt = 0; attempt < 6u && !quiet; ++attempt) {
                        twilink::Params a = serve_params(n, 0, 100);
                        if (!peer_act(h5twi::serve_h5, a)) {
                            all_ok = false;
                            break;
                        }
                        (void)bring<Host1D>();
                        // The speed applied before the measured tenure: a
                        // request at another speed than the last pays a PE
                        // cycle and a TIMINGR store in start(), which a
                        // program running at one speed pays once.
                        (void)tenure<Host1D>(nobody, nullptr, 0, nullptr, 0, s);
                        drain_console();
                        tally.clear();
                        uint8_t st = 0;
                        uint32_t took = 0;
                        const TickWitness<Stm32h5Platform<>> witness;
                        const I2cEngine e = dma ? I2cEngine::dma : I2cEngine::interrupt;
                        Ticker::pause();
                        c[dma][rd][lg] = rd ? stolen<Host1D>(nullptr, 0, in, n, s, e, turn, st, took)
                                            : stolen<Host1D>(out, n, nullptr, 0, s, e, turn, st, took);
                        Ticker::resume();
                        quiet = witness.quiet();
                        lengthened += quiet ? 0u : 1u;
                        late += Host1D::late_reads();
                        if (lg) {
                            wall[dma][rd] = took;
                            entries[dma][rd] = tally.ev + tally.er + tally.dma;
                        }
                        twilink::Report rep{};
                        all_ok = all_ok && st == i2c_ok && peer_report(rep);
                    }
                    all_quiet = all_quiet && quiet;
                }
            }
        }
        // The pump: b the cycles a byte (from 2 to 32 bytes), F what a half
        // costs beyond its N - 1 byte entries (start() and the STOPF entry):
        // a half of 2 is F + b.
        uint32_t b[2] = {};
        uint32_t f[2] = {};
        uint32_t e[2] = {};
        uint32_t nn[2] = {};
        for (uint8_t rd = 0; rd < 2u; ++rd) {
            b[rd] = c[0][rd][1] > c[0][rd][0] ? (c[0][rd][1] - c[0][rd][0]) / 30u : 0u;
            f[rd] = c[0][rd][0] > b[rd] ? c[0][rd][0] - b[rd] : 0u;
            e[rd] = c[1][rd][0] > c[1][rd][1] ? c[1][rd][0] : c[1][rd][1];
            // A write of one starts no channel, so a write's N starts at 2.
            nn[rd] = crossover(e[rd], f[rd], b[rd], rd ? 1u : 2u);
        }
        print(serial, "  ", i2c_speed_hz(s) / 1000u, " kHz: the pump write ", c[0][0][0], " / ", c[0][0][1],
              " cycles for 2 / 32 bytes (b ", b[0], ", F ", f[0], "), read ", c[0][1][0], " / ", c[0][1][1], " (b ", b[1],
              ", F ", f[1], "); the engines write ", c[1][0][0], " / ", c[1][0][1], ", read ", c[1][1][0], " / ",
              c[1][1][1], "; N ", nn[0], " written, ", nn[1], " read", crlf);
        print(serial, "    32 bytes: entries pump ", entries[0][0], " / ", entries[0][1], ", engines ", entries[1][0],
              " / ", entries[1][1], "; wall ", wall[0][0], " / ", wall[0][1], " vs ", wall[1][0], " / ", wall[1][1],
              " cycles", crlf);
        entries_ok = entries_ok && entries[0][0] == 32u && entries[0][1] == 32u && entries[1][0] == 1u &&
                     entries[1][1] == 1u;
        // The pump keeps the wire's pace when a byte's entry ends before the
        // wire needs it: a transmitter's TXIS rises as its byte enters the
        // shifter and SCL stretches only if TXDR is still empty after that
        // byte's ACK, a receiver's RXNE rises with its byte and SCL
        // stretches only if RXDR is still full when the next byte's eighth
        // bit is in (53.4.7) - eight periods of slack either way, at least
        // eight of rate_bounds()'s floor. b holds the whole entry, exception
        // entry and exit included, so b under that slack means no stretch
        // while no other interrupt runs between. The walls of the 32-byte
        // tenures are printed, not judged: on the HSI they carry its rate's
        // wander between two tenures, which no table bounds.
        const Rate rb = rate_bounds<Host1D>(s);
        for (uint8_t rd = 0; rd < 2u; ++rd) {
            pace_ok = pace_ok && b[rd] != 0u && b[rd] < 8u * rb.low;
            cheaper = cheaper && c[1][rd][1] < c[0][rd][1];
        }
    }
    bench.verdict("every cost tenure completed i2c_ok", all_ok);
    bench.verdict("the pump takes one interrupt a byte past the first: 32 for a write of 32 (31 TXIS and STOPF), 32 "
                  "for a read (31 RXNE and STOPF); the engines one, the STOPF entry, none from a channel - at each speed",
                  entries_ok);
    bench.verdict("the pump's byte (b, entry and exit included) fits the eight periods of slack a byte leaves, at each "
                  "speed: with no other interrupt between its entries it never stretches the clock",
                  pace_ok);
    print(serial, "  runs repeated for a tick inside them: ", lengthened, "; reads late at STOPF: ", late, crlf);
    bench.verdict("the engines cost the core less than the pump at 32 bytes, each way, at each speed, every judged run "
                  "free of a tick",
                  all_quiet && cheaper);
}

// =============================================================================
// w - this board's client, written and read by the peer's host
// =============================================================================

/// Serve one tenure of the peer's host as a polled client at dut_addr:
/// the peer's host catches the bus busy (this board's probe to nobody),
/// waits `lead_us` and runs its tenure. Returns the bytes moved.
uint16_t client_window(bool give, uint8_t seed, uint16_t& sum, uint32_t ms) {
    (void)bring<Host1>();
    (void)tenure<Host1>(nobody, nullptr, 0, nullptr, 0, I2cSpeed::standard_100k);   // the rendezvous
    release_all();
    if (!Client1::init(clock, {.own = twilink::dut_addr}, I2cSpeed::fast_400k)) {
        return 0;
    }
    uint16_t moved = 0;
    sum = 0;
    bool stop = false;
    const uint32_t t0 = Ticker::millis();
    while (!stop && Ticker::millis() - t0 < ms) {
        if (Client1::addressed()) {
            if (Client1::host_reads()) {
                Client1::flush();
            }
            Client1::answer_address();
        } else if (Client1::data_ready()) {
            const uint8_t v = Client1::take();
            sum = static_cast<uint16_t>(sum + v);
            ++moved;
        } else if (Client1::data_wanted()) {
            Client1::give(static_cast<uint8_t>(seed + moved));
            ++moved;
        } else if (Client1::host_nacked()) {
            Client1::clear_nack();
            Client1::flush();
            if (moved != 0u) {
                --moved;   // the byte standing in TXDR never left
            }
        } else if (Client1::stop_seen()) {
            Client1::clear_stop();
            stop = true;
        }
    }
    (void)give;
    Client1::release();
    return moved;
}

/// The client of the vector-driven window: what the event line's glue moved
/// (client_ev() below the namespace), the entries of each line, and the
/// error flags the error line saw.
struct ClientIrq {
    volatile uint16_t moved;
    volatile uint16_t sum;
    volatile uint8_t seed;
    volatile bool stop;
    volatile uint32_t ev;
    volatile uint32_t er;
    volatile uint32_t er_flags;
};
ClientIrq cirq{};

/// The window of client_window() with the protocol run by the vectors:
/// I2C1_EV_IRQHandler runs it on Client1::isr()'s flags, I2C1_ER_IRQHandler
/// clears Client1::error_isr()'s, and the main context only waits for the
/// STOP (at most `ms`). Returns the bytes moved.
uint16_t client_window_irq(uint8_t seed, uint16_t& sum, uint32_t ms) {
    (void)bring<Host1>();
    (void)tenure<Host1>(nobody, nullptr, 0, nullptr, 0, I2cSpeed::standard_100k);   // the rendezvous
    release_all();
    if (!Client1::init(clock, {.own = twilink::dut_addr}, I2cSpeed::fast_400k)) {
        return 0;
    }
    cirq.moved = 0;
    cirq.sum = 0;
    cirq.seed = seed;
    cirq.stop = false;
    cirq.ev = 0;
    cirq.er = 0;
    cirq.er_flags = 0;
    live = Live::client_irq;
    Client1::interrupt(I2cInterrupt::addr | I2cInterrupt::rx | I2cInterrupt::tx | I2cInterrupt::nack |
                           I2cInterrupt::stop | I2cInterrupt::error,
                       true);
    (void)wait_until<Ruler>([] { return cirq.stop; }, ms * 1000u);
    Client1::interrupt(I2cInterrupt::all, false);
    live = Live::none;
    Client1::release();
    sum = cirq.sum;
    return cirq.moved;
}

void tw_client() {
    if (!need_peer()) {
        return;
    }
    // The peer's host writes eight bytes (seed 0x70) to this board's client.
    twilink::Params a{};
    a.count = 8;
    a.ms = 200;
    a.target = twilink::dut_addr;
    a.seed = 0x70;
    a.aux16 = 3000;
    bool wr = peer_act(Op::arb, a);
    uint16_t sum = 0;
    const uint16_t got = wr ? client_window(false, 0, sum, 100) : 0u;
    twilink::Report r1{};
    wr = wr && peer_report(r1) && got == 8u && sum == static_cast<uint16_t>(8u * 0x70u + 28u) &&
         (r1.flags & twilink::report_host_ok) != 0u;
    print(serial, "  the peer's host wrote: client took ", got, " bytes, sum ", hex(sum), ", peer status ", r1.mstatus,
          crlf);
    bench.verdict("this board's client (I2C1, polled) takes the peer host's eight-byte write exact", wr);
    // And reads eight back (this board's pattern from 0x90).
    twilink::Params b{};
    b.count = 8;
    b.ms = 200;
    b.target = twilink::dut_addr;
    b.aux16 = 3000;
    bool rd = peer_act(Op::host_read, b);
    const uint16_t gave = rd ? client_window(true, 0x90, sum, 100) : 0u;
    twilink::Report r2{};
    rd = rd && peer_report(r2) && r2.count == 8u && r2.first == 0x90u &&
         r2.sum == static_cast<uint16_t>(8u * 0x90u + 28u) && (r2.flags & twilink::report_host_ok) != 0u;
    print(serial, "  the peer's host read: client gave ", gave, ", peer read ", r2.count, " sum ", hex(r2.sum), crlf);
    bench.verdict("... and serves the peer host's eight-byte read exact, the tally giving back the byte left in TXDR",
                  rd && gave == 8u);

    // THE SAME CLIENT ON ITS VECTORS: isr() and error_isr() bound to I2C1's
    // two lines, the protocol run by the event line's glue, the main context
    // only waiting. THE ENTRIES' BOUND: each entry serves every flag standing
    // when it reads them, so a tenure takes at most one entry per event it
    // raises - the write ten (ADDR, eight RXNE, STOPF), the read twelve (ADDR,
    // nine TXIS - the eight bytes and the one loaded for the ninth the host
    // refuses - NACKF, STOPF) - and at least two (the match and the end are
    // a byte apart, 22.5 us at the peer host's 400 kHz, against an entry of
    // well under a microsecond). The error line armed, entered never.
    twilink::Params c = a;
    c.seed = 0x58;
    bool wv = peer_act(Op::arb, c);
    const uint16_t got_v = wv ? client_window_irq(0, sum, 100) : 0u;
    const uint32_t ev_w = cirq.ev;
    const uint32_t er_w = cirq.er;
    twilink::Report r3{};
    wv = wv && peer_report(r3) && got_v == 8u && sum == static_cast<uint16_t>(8u * 0x58u + 28u) &&
         (r3.flags & twilink::report_host_ok) != 0u;
    twilink::Params d = b;
    bool rv = peer_act(Op::host_read, d);
    const uint16_t gave_v = rv ? client_window_irq(0xB0, sum, 100) : 0u;
    const uint32_t ev_r = cirq.ev;
    const uint32_t er_r = cirq.er;
    const uint32_t er_flags = cirq.er_flags;
    twilink::Report r4{};
    rv = rv && peer_report(r4) && r4.count == 8u && r4.first == 0xB0u &&
         r4.sum == static_cast<uint16_t>(8u * 0xB0u + 28u) && (r4.flags & twilink::report_host_ok) != 0u;
    print(serial, "  on the vectors: the write took ", got_v, " bytes in ", ev_w, " event entries; the read gave ",
          gave_v, " (the peer read ", r4.count, ") in ", ev_r, " event entries; error entries ", er_w + er_r,
          " flags ", hex(er_flags), crlf);
    bench.verdict("this board's client driven from its vectors (isr() on the event line) takes the peer host's "
                  "eight-byte write exact, in 2 to 10 entries",
                  wv && ev_w >= 2u && ev_w <= 10u);
    bench.verdict("... and serves the peer host's eight-byte read exact, in 2 to 12 entries", rv && gave_v == 8u &&
                                                                                                  ev_r >= 2u &&
                                                                                                  ev_r <= 12u);
    bench.verdict("... the error line (error_isr()) armed and never entered", er_w + er_r == 0u);
}

// =============================================================================
// x - the wake from Stop on an address match
// =============================================================================

using Site = Stm32h5SleepSite<SysClock>;

/// This board's client at dut_addr armed to wake the device (53.4.16: the
/// HSI as its kernel, DNF 0, stretching on), the device put in Stop at
/// SVOS3 with interrupts masked from before the WFI to after the clock is
/// back (a pending line ends a WFI under PRIMASK, PM0264 2.7.2.1), and the
/// peer's host writing eight bytes 20 ms after the rendezvous - this
/// board's address-only tenure to nobody, which the peer sees as the bus
/// going busy. The address match's interrupt is the one wake source armed:
/// the tick is paused for the trip and no other line can end a Stop here.
void tx_wake() {
    if (!need_peer()) {
        return;
    }
    // The console drained before the rendezvous: a line still leaving would
    // make the way to the Stop longer than the peer's lead, its address then
    // landing before the Stop (found so: the match served awake, ADDRIE taken
    // down, and no wake source left for the Stop).
    drain_console();
    twilink::Params a{};
    a.count = 8;
    a.ms = 300;
    a.target = twilink::dut_addr;
    a.seed = 0x44;
    a.aux16 = 20000;
    if (!peer_act(Op::arb, a)) {
        return;
    }
    (void)bring<Host1>();
    (void)tenure<Host1>(nobody, nullptr, 0, nullptr, 0, I2cSpeed::standard_100k);   // the rendezvous
    release_all();
    const bool up = Client1::init(clock, {.own = twilink::dut_addr}, I2cSpeed::fast_400k);
    live = Live::client;
    wake_entries = 0;
    const bool armed = up && Client1::wake_from_stop(true);
    Ticker::pause();
    SCB->ICSR = SCB_ICSR_PENDSTCLR_Msk;
    Pwr::clear_mode_flags();
    __disable_irq();
    bool match_at_wake = false;
    // The Stop only while the match has not come: with it served already
    // nothing would end the Stop.
    const bool early = Client1::addressed() || wake_entries != 0u;
    if (armed && !early) {
        (void)Pwr::arm(PwrMode::stop, stop_fast);
        __DSB();
        __WFI();
        // The match already standing at the wake: the peer addresses this
        // board 20 ms after the probe, so a wake from anything else would
        // find no ADDR yet.
        match_at_wake = Client1::addressed();
        (void)Pwr::arm(PwrMode::sleep);
    }
    const bool restored = Site::resume_clock();
    __enable_irq();
    Ticker::resume();
    const bool stopped = Pwr::stop_flag();   // PWR's Stop flag: the device did stop
    // The match stands, SCL stretched, until it is answered: the bytes then.
    uint16_t got = 0;
    uint16_t sum = 0;
    bool stop = false;
    const uint32_t t0 = Ticker::millis();
    while (!stop && Ticker::millis() - t0 < 50u) {
        if (Client1::addressed()) {
            Client1::answer_address();
        } else if (Client1::data_ready()) {
            sum = static_cast<uint16_t>(sum + Client1::take());
            ++got;
        } else if (Client1::stop_seen()) {
            Client1::clear_stop();
            stop = true;
        }
    }
    (void)Client1::wake_from_stop(false);
    Client1::release();
    live = Live::none;
    twilink::Report r{};
    const bool rep = peer_report(r);
    print(serial, "  the wake: armed ", armed, ", the match before the Stop ", early, ", ADDR standing at the wake ",
          match_at_wake, ", PWR's Stop flag ", stopped, ", clock back ", restored, ", the match's entries ",
          static_cast<uint32_t>(wake_entries), ", bytes ", got, " sum ", hex(sum), ", peer status ", r.mstatus, crlf);
    bench.verdict("an address match wakes the device from Stop (PWR's Stop flag read after the wake, ADDR standing at "
                  "it), the match's interrupt the one entry",
                  armed && !early && match_at_wake && stopped && restored && wake_entries == 1u);
    bench.verdict("... and the write that woke it arrives whole once the clock is back, the peer's host answered "
                  "i2c_ok",
                  rep && got == 8u && sum == static_cast<uint16_t>(8u * 0x44u + 28u) &&
                      (r.flags & twilink::report_host_ok) != 0u);
}

// =============================================================================
// j - the contention test: the engines under twelve copies
// =============================================================================

/// The copy load (copy_load_h5.hpp): its settle bounded once for every suite.
template <uint8_t n, uint8_t ch>
using Load = h5load::Load<Ruler, n, ch>;
using h5load::LoadSet;
using Copies = LoadSet<Load<1, 4>, Load<1, 5>, Load<1, 6>, Load<1, 7>, Load<2, 0>, Load<2, 1>, Load<2, 2>, Load<2, 3>,
                       Load<2, 4>, Load<2, 5>, Load<2, 6>, Load<2, 7>>;
static_assert(Copies::count == 12u);

/// One tenure on Host1D under the copies, pumped from the main loop for
/// the whole tenure and a little past its end.
uint8_t loaded_tenure(const uint8_t* tx, uint8_t txn, uint8_t* rx, uint8_t rxn) {
    Host1D::Request r{};
    r.addr = peer_addr;
    r.tx = lend<Lease::reply>(tx);
    r.tx_len = txn;
    r.rx = lend<Lease::reply>(rx);
    r.rx_len = rxn;
    r.speed = I2cSpeed::fast_plus_1m;
    r.engine = I2cEngine::dma;
    host_done = false;
    if (Host1D::start(r)) {
        return Host1D::status();
    }
    const uint32_t t0 = CycleCounter::now();
    while (!host_done && CycleCounter::now() - t0 < Ruler::hz() / 5u) {
        Copies::pump();
    }
    for (uint32_t m = 0; m < 200u; ++m) {
        Copies::pump();
    }
    if (!host_done) {
        (void)Host1D::recover();
        return tenure_timed_out;
    }
    return host_status;
}

alignas(4) uint8_t big_in[255];

/// One read of `n` bytes on Host1D's engines at Fm+ with the copies pumped
/// only for its last byte: from the moment the receive channel has one byte
/// left to read (BNDT 1), and for a one-byte read, whose BNDT is 1 from the
/// start, from 9 us after start() (START and the address at 1 MHz). THE
/// BOUNDS: the wait for BNDT 1 is the wire's time to there, three bytes and
/// the address at Fm+, 37 us, given 1 ms; the read itself is under 50 us of
/// wire (address, four bytes, the STOP) and nothing stretches it but its
/// last beat, which SCL does not wait for, so the 20 ms bound is four
/// hundred times the read; a read past it is recovered and answered
/// tenure_timed_out.
uint8_t late_read(uint8_t* rx, uint8_t n) {
    Host1D::Request r{};
    r.addr = peer_addr;
    r.rx = lend<Lease::reply>(rx);
    r.rx_len = n;
    r.speed = I2cSpeed::fast_plus_1m;
    r.engine = I2cEngine::dma;
    host_done = false;
    if (Host1D::start(r)) {
        return Host1D::status();
    }
    if (n == 1u) {
        spin_us<Ruler>(9);
    } else {
        (void)wait_until<Ruler>([] { return DmaChannel<1, 1>::remaining_bytes() <= 1u || host_done; }, 1'000u);
    }
    const uint32_t t0 = CycleCounter::now();
    while (!host_done && CycleCounter::now() - t0 < Ruler::hz() / 50u) {
        Copies::pump();
    }
    if (!host_done) {
        (void)Host1D::recover();
        return tenure_timed_out;
    }
    return host_status;
}

void tj_contention() {
    if (!need_peer()) {
        return;
    }
    Copies::arm();
    Copies::prime();
    constexpr uint8_t runs = 10;
    uint8_t good = 0;
    uint32_t extra_irq = 0;
    uint32_t late = 0;
    for (uint8_t k = 0; k < runs; ++k) {
        twilink::Params a = serve_params(255u + 255u, 0, 400);
        a.seed = static_cast<uint8_t>(0x10u + 13u * k);
        if (!peer_act(h5twi::serve_h5, a)) {
            continue;
        }
        uint32_t x = 0xA5A5'0000u + k;
        uint16_t sum = 0;
        for (uint8_t& b : big) {
            b = xorshift8(x);
            sum = static_cast<uint16_t>(sum + b);
        }
        for (uint8_t& b : big_in) {
            b = 0xEE;
        }
        (void)bring<Host1D>();
        tally.clear();
        const uint8_t s1 = loaded_tenure(big, 255, nullptr, 0);
        const uint32_t e1 = tally.ev + tally.er + tally.dma;
        tally.clear();
        const uint8_t s2 = loaded_tenure(nullptr, 0, big_in, 255);
        const uint32_t e2 = tally.ev + tally.er + tally.dma;
        late += Host1D::late_reads();
        bool reads = true;
        for (uint16_t i = 0; i < 255u; ++i) {
            reads = reads && big_in[i] == static_cast<uint8_t>(a.seed + i);
        }
        twilink::Report rep{};
        const bool got = peer_report(rep);
        extra_irq += (e1 != 1u ? 1u : 0u) + (e2 != 1u ? 1u : 0u);
        if (s1 == i2c_ok && s2 == i2c_ok && reads && got && rep.aux0 == 255u && rep.sum == sum && e1 == 1u &&
            e2 == 1u) {
            ++good;
        } else {
            print(serial, "    run ", k, ": statuses ", s1, "/", s2, " reads ", reads, " peer rx ", rep.aux0, " sum ",
                  hex(rep.sum), "/", hex(sum), " entries ", e1, "/", e2, crlf);
        }
    }
    const bool copies_ok = Copies::settle_and_check();
    print(serial, "  ", good, " of ", runs, " runs (a 255-byte write and a 255-byte read at Fm+ on the engines) exact "
                  "under twelve copies; ",
          Copies::blocks(), " copy blocks of 2 Kbytes; reads late at STOPF: ", late, crlf);
    bench.verdict("under twelve copy engines every write and read on the engines is exact at both ends and answers "
                  "i2c_ok",
                  good == runs);
    bench.verdict("one interrupt a tenure under the load (STOPF), none from a channel", extra_irq == 0u);
    bench.verdict("the copies ran throughout (more than 1000 blocks) and every last block is exact",
                  copies_ok && Copies::blocks() > 1000u);

    // ---- THE COPIES ABOVE THE RECEIVE CHANNEL: a read late at STOPF -------
    // The same twelve copies armed at `high`, the GPDMA's fixed-priority
    // class (16.4.11, figure 93), above the receive channel's
    // low_weight_high: the four on GPDMA1 (channels 4 to 7) take every grant
    // of its ports while they request, the eight on GPDMA2 meet it at the
    // bus matrix. A read's last byte has no next byte to stretch SCL for, so
    // when its beat is held the STOPF entry finds the channel still running
    // and settles it (settle_late_read(): the byte read by hand from RXDR, or
    // the bytes the channel read let land, each wait bounded by
    // late_beat_turns, else i2c_dma_fault). ONLY THE LAST BYTE MEETS THE
    // COPIES (late_read()): they are started once the receive channel has
    // one byte left to read (BNDT 1), so every earlier beat is served on a
    // quiet controller and stretches nothing - the read takes the wire's
    // time, and its bound is the wire's, not a starvation measured
    // elsewhere. Reads of one byte (BNDT is 1 from the start, so the copies
    // start 9 us later, as the address ends) and of four, at Fm+, 96 bytes
    // in all, every status judged: i2c_ok with every byte the peer's, or
    // i2c_dma_fault - never i2c_ok over a wrong byte; one interrupt each; the
    // peer's counts whole. THE RATE: the copies start one byte, 9 us at Fm+,
    // before the last byte's beat is requested, and the STOPF entry follows
    // it by the NACK, the STOP and the entry, about 2 us; GPDMA1's four
    // first blocks of 2 Kbytes are 16 Kbytes of traffic on two 32-bit ports,
    // at least 2048 cycles (8.2 us) even at a word a cycle on each, and the
    // channels' measured rates (docs/stm32h5/dma.md) make it several times
    // that, so the copies should still hold the ports at most STOPF
    // entries. Not forced: the late count is printed, and at least one is
    // required, or the letter has not reached the path.
    Copies::arm(DmaPriority::high);
    Copies::prime();
    constexpr uint8_t reads1 = 32;
    constexpr uint8_t reads4 = 16;
    constexpr uint8_t reads = reads1 + reads4;
    constexpr uint16_t read_bytes = reads1 + 4u * reads4;
    twilink::Params ra = serve_params(read_bytes, 0, 1500);
    ra.seed = 0x61;
    const bool ra_armed = peer_act(h5twi::serve_h5, ra);
    (void)bring<Host1D>();
    const uint16_t late0 = Host1D::late_reads();
    uint8_t ok_reads = 0;
    uint8_t fault_reads = 0;
    uint8_t bad_reads = 0;
    uint8_t bad_entries = 0;
    uint16_t at = 0;   // the peer's pattern index of the next byte
    for (uint8_t k = 0; k < reads && ra_armed; ++k) {
        const uint8_t len = k < reads1 ? 1u : 4u;
        static uint8_t in4[4];
        for (uint8_t& b : in4) {
            b = 0xEE;
        }
        tally.clear();
        const uint8_t st = late_read(in4, len);
        if (tally.ev + tally.er + tally.dma != 1u) {
            ++bad_entries;
        }
        if (st == i2c_ok) {
            bool exact = true;
            for (uint8_t i = 0; i < len; ++i) {
                exact = exact && in4[i] == static_cast<uint8_t>(ra.seed + at + i);
            }
            if (exact) {
                ++ok_reads;
            } else {
                ++bad_reads;
                print(serial, "    read ", k, " of ", len, ": i2c_ok over ", hex(in4[0]), " ", hex(in4[1]), " ",
                      hex(in4[2]), " ", hex(in4[3]), crlf);
            }
        } else if (st == i2c_dma_fault) {
            ++fault_reads;
        } else {
            ++bad_reads;
            print(serial, "    read ", k, " of ", len, ": status ", st, crlf);
            if (st == tenure_timed_out) {
                break;   // the bus was recovered mid-tenure: the pattern's index is lost
            }
        }
        at = static_cast<uint16_t>(at + len);
    }
    const uint16_t late_hi = static_cast<uint16_t>(Host1D::late_reads() - late0);
    const bool copies_hi = Copies::settle_and_check();
    twilink::Report rr{};
    const bool rgot = peer_report(rr);
    print(serial, "  the copies at high: ", reads, " reads (", reads1, " of one byte, ", reads4, " of four): ", ok_reads,
          " i2c_ok exact, ", fault_reads, " i2c_dma_fault, ", bad_reads, " otherwise; late at STOPF ", late_hi, " of ",
          reads, "; the peer sent ", rr.aux1, " in ", rr.addr_hits, " matches and ", rr.stops, " STOPs; ",
          Copies::blocks(), " copy blocks", crlf);
    bench.verdict("the stage: with the copies above the receive channel at least one read came late at STOPF",
                  ra_armed && late_hi >= 1u);
    bench.verdict("every read ends i2c_ok with every byte the peer's, or i2c_dma_fault; none ends i2c_ok over a wrong "
                  "byte",
                  ra_armed && bad_reads == 0u && ok_reads + fault_reads == reads);
    bench.verdict("... each in one interrupt (STOPF), and the peer sent every byte over one match and one STOP a read",
                  bad_entries == 0u && rgot && rr.aux1 == read_bytes && rr.addr_hits == reads && rr.stops == reads);
    bench.verdict("the copies above it ran and every last block is exact", copies_hi && Copies::blocks() > 0u);
}

// =============================================================================
// l - a transfer error on the engines
// =============================================================================

/// The bus released after a tenure's end: SCL and SDA high and BUSY clear,
/// waited for at most one byte and the STOP - 10 bits at 400 kHz, 25 us,
/// the HSI 1.6 % slow (25.4 us), and the 0.2 us rise of the pair's bus
/// (the file header): 26 us.
constexpr uint32_t release_bound_us = 26;
bool bus_released() {
    return wait_until<Ruler>([] { return SclPin::read() && SdaPin::read() && !Raw1::busy(); }, release_bound_us);
}

/// One tenure on the engined I2C1 whose channel faults: a write whose bytes
/// after the first (the one start() stores itself) are read from the first
/// address past the SRAMs, SRAM3's end (stm32h5/device_tables.hpp; RM0481
/// 2.3's map: reserved up to the secure alias), so the transmit channel's
/// first beat reports a bus error
/// (16.4.17); or a read whose bytes go to 0xE000_E000, on the core's private
/// bus, which no GPDMA master reaches. The peer serves eight bytes at Fm.
struct Faulted {
    bool armed;        ///< the peer took the serve
    bool ended;        ///< the tenure completed within its bound
    uint8_t status;    ///< its status
    uint32_t span;     ///< start() to the completion, cycles
    bool released;     ///< the bus released within release_bound_us of the completion
    uint32_t isr;      ///< I2C_ISR after that wait
    bool scl, sda;     ///< the lines after it
    bool reported;     ///< the peer's report read
    twilink::Report rep;
    bool next;         ///< the next tenure on the same host, no recover(), exact
};

/// The whole tenure's wire at Fm: the address and eight bytes, 81 bits at
/// 400 kHz, 203 us; the HSI 1.6 % slow, 206 us; and letter k's 1000 cycles
/// for the start and the end: 51 500 + 1 000 cycles at 250 MHz.
constexpr uint32_t fault_bound_cycles = 206u * (SysClock::hz / 1'000'000u) + 1'000u;

Faulted fault_once(bool write) {
    Faulted o{};
    twilink::Params a = serve_params(8, 0, 60);
    o.armed = peer_act(h5twi::serve_h5, a);
    if (!o.armed) {
        return o;
    }
    (void)bring<Host1D>();
    tally.clear();
    Host1D::Request r{};
    r.addr = peer_addr;
    if (write) {
        r.tx = lend<Lease::reply>(reinterpret_cast<const uint8_t*>(sram3_base + sram3_bytes - 1u));
        r.tx_len = 8;
    } else {
        r.rx = lend<Lease::reply>(reinterpret_cast<uint8_t*>(0xE000'E000u));
        r.rx_len = 8;
    }
    r.speed = I2cSpeed::fast_400k;
    r.engine = I2cEngine::dma;
    host_done = false;
    const uint32_t t0 = CycleCounter::now();
    if (Host1D::start(r)) {
        o.ended = true;
        o.status = Host1D::status();
    } else {
        o.ended = wait_until<Ruler>([] { return host_done; },
                                    fault_bound_cycles / (SysClock::hz / 1'000'000u) + 1u);
        o.status = o.ended ? host_status : tenure_timed_out;
    }
    o.span = CycleCounter::now() - t0;
    o.released = bus_released();
    o.isr = Raw1::flags();
    o.scl = SclPin::read();
    o.sda = SdaPin::read();
    if (!o.released) {
        // A held bus answers no command: the peer's count and the next
        // tenure are not asked (their verdicts fail), and the bus is put
        // back by the arbiter's verbs for the letters after this one.
        (void)Host1D::recover();
        (void)Host1D::unstick();
        settle_ms(70);
        return o;
    }
    settle_ms(70);   // the serve's 60 ms deadline, which a short tenure leaves to run out
    o.reported = peer_report(o.rep);
    o.next = clean_after<Host1D>(I2cEngine::dma);
    return o;
}

void print_faulted(const char* name, const Faulted& o) {
    print(serial, "  ", name, ": ", o.ended ? "ended, status " : "did not end within the bound, ",
          o.ended ? o.status : 0u, " in ", o.span, " cycles (bound ", fault_bound_cycles, "); the bus ",
          o.released ? "released" : "NOT released", " (ISR ", hex(o.isr), ", SCL ", o.scl ? 1 : 0, ", SDA ",
          o.sda ? 1 : 0, ")", crlf);
    if (o.reported) {
        print(serial, "    the peer: matches ", o.rep.addr_hits, ", STOPs ", o.rep.stops, ", received ", o.rep.aux0,
              ", sent ", o.rep.aux1, ", flags ", hex(o.rep.flags), crlf);
    }
}

void tl_dma_fault() {
    if (!need_peer()) {
        return;
    }
    const Faulted w = fault_once(true);
    print_faulted("a write whose channel reads past the SRAMs", w);
    const Faulted rd = fault_once(false);
    print_faulted("a read whose channel writes to the core's private bus", rd);
    (void)bring<Host1>();
    bench.verdict("the stage: each tenure ends i2c_dma_fault (the channel's transfer error reached dma_isr()), "
                  "within the whole tenure's wire and 1000 cycles",
                  w.armed && rd.armed && w.ended && rd.ended && w.status == i2c_dma_fault &&
                      rd.status == i2c_dma_fault && w.span <= fault_bound_cycles && rd.span <= fault_bound_cycles);
    bench.verdict("the bus is released within one byte and the STOP of the completion (26 us): SCL and SDA high, "
                  "BUSY clear, both directions",
                  w.released && rd.released);
    bench.verdict("the peer saw the tenure end on the wire: one address match and one STOP, both directions",
                  w.reported && rd.reported && w.rep.addr_hits == 1u && w.rep.stops == 1u &&
                      rd.rep.addr_hits == 1u && rd.rep.stops == 1u);
    bench.verdict("the next tenure on the same engines, with no recover() between, runs exact at both ends",
                  w.next && rd.next);
}

// =============================================================================
// h - held lines: a stretch past the bound, a held SDA, arbitration lost
// =============================================================================

/// Wait for a tenure on host H already started, at most `us`.
bool done_within(uint32_t us) {
    return wait_until<Ruler>([] { return host_done; }, us);
}

/// The bound the families' arbiters are shown with (design/i2c-bus.md, "The
/// per-bus timeout"): 20 ms.
constexpr uint32_t arbiter_limit_us = 20'000u;

void th_held() {
    if (!need_peer()) {
        return;
    }
    static const uint8_t four[4] = {0x21, 0x22, 0x23, 0x24};

    // ---- SCL held by the target: the peer stretches 60 ms at the address --
    // twi_peer's hold_us is spent before it answers the match, with SCL held
    // (53.4.8): 60 ms, three times the limit, against a write of four bytes.
    twilink::Params a = serve_params(4, 0, 300);
    a.hold_us = 60'000u;
    const bool armed = peer_act(h5twi::serve_h5, a);
    const uint32_t t_act = CycleCounter::now();
    (void)bring<Host1>();
    Host1::Request r{};
    r.addr = peer_addr;
    r.tx = lend<Lease::reply>(four);
    r.tx_len = 4;
    r.speed = I2cSpeed::fast_400k;
    host_done = false;
    const bool async = !Host1::start(r);
    const bool early = done_within(arbiter_limit_us);
    const bool scl_held = !SclPin::read();
    const bool rec = Host1::recover();
    const bool idle = Host1::idle();
    tally.clear();   // the entries the tenure took before the recover() are its own
    // Both lines sampled under the hold, right after the recover().
    const bool scl_under = SclPin::read();
    const bool sda_under = SdaPin::read();
    const bool busy_under = Raw1::busy();
    // THE ARBITER'S NEXT REQUEST, AT ONCE. A timed bus (util/bus_master.hpp)
    // calls recover() and starts the next queued request in the same turn,
    // with no unstick(): here a probe of the address nobody holds, started
    // with the peer still holding SCL. recover()'s PE cycle cleared BUSY, so
    // the block reads the bus free over a low SCL: start() reads the pads and
    // answers i2c_line_held at once, nothing written (util/i2c_bus.hpp). THE
    // BOUND on "at once": under 20 us. The refusal is under a hundred
    // instructions (the Request's fields, three compares, one ISR load, one
    // IDR load, two stores), 5000 cycles at 250 MHz leave room for a tick and
    // a console interrupt landing inside it, and the answer it is told from -
    // a START into the held clock, bounded by the tenure's own 200 ms - is ten
    // thousand times longer; the ruler's 1 us truncation is inside the room.
    const uint32_t t_probe = CycleCounter::now();
    const uint8_t probe = tenure<Host1>(nobody, nullptr, 0, nullptr, 0, I2cSpeed::fast_400k);
    const uint32_t probe_us = (CycleCounter::now() - t_probe) / (SysClock::hz / 1'000'000u);
    spin_us<Ruler>(100);
    // And both lines after it.
    const bool scl_after = SclPin::read();
    const bool sda_after = SdaPin::read();
    // UNSTICK() UNDER THE STRETCH: the call a program makes next after a
    // fault, still inside the peer's hold. The hold began at the address,
    // some 25 us after start(); this call comes after the 20 ms wait, the
    // recover(), the probe (under 20 us) and 100 us more, so between 20.1
    // and about 21 ms in, and the hold lasts 60 ms: 39 ms of margin on both
    // the call and the read of SCL right after it. unstick() releases both
    // pads, waits half a bit and reads SCL first (util/i2c_bus.hpp): low, it
    // answers i2c_unstick_clock_held having pulsed nothing. Judged: that
    // answer, SCL still held when it returns (the answer was read under the
    // hold, not at its end), SDA high (nothing driven it low), and the
    // peer's count of bytes received still zero.
    const uint8_t pulses = Host1::unstick();
    const bool scl_held_after_unstick = !SclPin::read();
    const bool sda_high_after_unstick = SdaPin::read();
    // The serve's 300 ms deadline from its start, then its report.
    (void)wait_until<Ruler>([t_act] { return CycleCounter::now() - t_act > 320u * (SysClock::hz / 1000u); },
                            400'000u);
    twilink::Report rep{};
    const bool got = peer_report(rep);
    const bool next = clean_after<Host1>(I2cEngine::interrupt);
    print(serial, "  a 60 ms stretch at the address: completion within 20 ms ", early ? "yes" : "no", ", SCL held ",
          scl_held ? 1 : 0, "; recover() ", rec ? 1 : 0, " idle ", idle ? 1 : 0, "; under the hold SCL ",
          scl_under ? "high" : "LOW", " SDA ", sda_under ? "high" : "LOW", " BUSY ", busy_under ? 1 : 0,
          "; the next request at once (a probe of nobody): ", probe, " (i2c_line_held ", i2c_line_held, ") in ",
          probe_us, " us, then SCL ", scl_after ? "high" : "LOW", " SDA ", sda_after ? "high" : "LOW",
          "; unstick() under the hold ", pulses, " (i2c_unstick_clock_held ", i2c_unstick_clock_held, "), SCL then ",
          scl_held_after_unstick ? "LOW" : "high", " SDA ", sda_high_after_unstick ? "high" : "LOW",
          "; the peer: matches ", rep.addr_hits, ", received ", rep.aux0,
          ", STOPs ", rep.stops, ", flags ", hex(rep.flags), crlf);
    bench.verdict("the stage: a write into a 60 ms stretch has no completion within the 20 ms limit, SCL held low "
                  "by the peer",
                  armed && async && !early && scl_held);
    bench.verdict("recover() under the held SCL reads PE back clear and leaves the host idle", rec && idle);
    bench.verdict("the arbiter's next request started at once after recover(), under the hold, no unstick() between, "
                  "a probe of an address nobody holds: i2c_line_held inside start(), under 20 us, and the peer took no "
                  "byte of it (one match, nothing received)",
                  probe == i2c_line_held && probe_us < 20u && got && rep.addr_hits == 1u && rep.aux0 == 0u);
    bench.verdict("unstick() inside the peer's stretch answers i2c_unstick_clock_held with nothing driven: SCL "
                  "still held when it returns, SDA high, the peer having received no byte",
                  pulses == i2c_unstick_clock_held && scl_held_after_unstick && sda_high_after_unstick && got &&
                      rep.aux0 == 0u);
    bench.verdict("the next tenure on the same host, with no init(), runs exact at both ends", next);

    // ---- SDA held by the peer, taken on a quiet wire ----------------------
    // The peer releases I2C1 and pulls SDA low from its pad once both lines
    // have been high 40 us, a START the DUT's peripheral sees (BUSY), and lets
    // it go at its 200 ms deadline (aux8 = 0: no SCL edge releases it).
    twilink::Params h{};
    h.ms = 200;
    h.aux8 = 0;
    const bool held_armed = peer_act(Op::hold_sda, h);
    const bool sda_low = wait_until<Ruler>([] { return !SdaPin::read(); }, 100'000u);
    const bool busy_seen = Raw1::busy();
    // THE WIRE BEFORE THE START (util/i2c_bus.hpp): the peer's SDA fall with
    // SCL high is a START the block saw, so BUSY stands - another owner's
    // tenure as far as the block knows - and start() answers i2c_bus_busy at
    // once; after recover()'s PE cycle BUSY is clear over the still-held SDA,
    // and start() reads the pads and answers i2c_line_held at once. Neither
    // puts a byte on the wire: the peer counts SCL falls (aux0), and none
    // may come. The line_held answer's bound is the probe's above, 20 us. The
    // bus_busy answer comes after judge_wire()'s watch with BUSY standing
    // (i2c.hpp): 3125 polls at 250 MHz, each more than 8 cycles (100 us) and
    // under 64 - some twenty instructions, three loads across the bus bridge at
    // up to ten cycles each - so 100 to 800 us, plus the probe's 20: from 100 to
    // under 900 us, still two hundred times inside the tenure's own bound it is
    // told from.
    static const uint8_t one[1] = {0x55};
    tally.clear();
    host_done = false;
    Host1::Request r1{};
    r1.addr = peer_addr;
    r1.tx = lend<Lease::reply>(one);
    r1.tx_len = 1;
    r1.speed = I2cSpeed::fast_400k;
    const uint32_t t1 = CycleCounter::now();
    const bool sync1 = Host1::start(r1);
    const uint32_t us1 = (CycleCounter::now() - t1) / (SysClock::hz / 1'000'000u);
    const uint8_t st1 = Host1::status();
    const bool idle1 = Host1::idle();
    const bool rec1 = Host1::recover();
    const bool busy_after_rec = Raw1::busy();
    const uint32_t t2 = CycleCounter::now();
    const bool sync2 = Host1::start(r1);
    const uint32_t us2 = (CycleCounter::now() - t2) / (SysClock::hz / 1'000'000u);
    const uint8_t st2 = Host1::status();
    const bool idle2 = Host1::idle();
    const bool quiet = !done_within(1'000u) && tally.ev == 0u && tally.er == 0u;
    // The hold's 200 ms deadline from the action's start, of which a few ms
    // have gone: 200 ms more are waited for SDA to rise, which with SCL high
    // is a STOP on the wire.
    // The STM32G0 peer's 200 ms are its HSI16's, up to 1.85 % long (DS13560
    // table 44), 3.7 ms more, and it reads its deadline every 256 turns of
    // its loop, at most 60 us (twi_peer's run_hold_sda, counted in its
    // release listing): 203.8 ms, taken as 210.
    constexpr uint32_t back_us = partner_g0 ? 210'000u : 200'000u;
    const bool sda_back = wait_until<Ruler>([] { return SdaPin::read() && SclPin::read(); }, back_us);
    spin_us<Ruler>(100);
    const bool free_after = !Raw1::busy();
    twilink::Report hr{};
    const bool hgot = peer_report(hr);
    const bool next2 = clean_after<Host1>(I2cEngine::interrupt);
    print(serial, "  SDA held by the peer: low ", sda_low ? 1 : 0, ", BUSY ", busy_seen ? 1 : 0,
          "; a tenure into it: ", sync1 ? "answered in start() " : "ON THE WIRE ", st1, " (i2c_bus_busy ",
          i2c_bus_busy, ") in ", us1, " us; after recover() (", rec1 ? 1 : 0, ", BUSY ", busy_after_rec ? 1 : 0,
          ") another: ", sync2 ? "answered in start() " : "ON THE WIRE ", st2, " (i2c_line_held ", i2c_line_held,
          ") in ", us2, " us; SDA back ", sda_back ? 1 : 0, ", BUSY after it ", free_after ? 0 : 1,
          "; the peer counted ", hr.aux0, " SCL falls", crlf);
    bench.verdict("the stage: the peer holds SDA low and the host's peripheral reads the bus busy", held_armed &&
                  sda_low && busy_seen);
    bench.verdict("a tenure into the bus the block reads BUSY is answered i2c_bus_busy inside start(), in 100 to 900 us, "
                  "the host idle",
                  sync1 && st1 == i2c_bus_busy && us1 < 900u && us1 >= 100u && idle1);
    bench.verdict("after a PE cycle (BUSY clear over the held SDA) the next is answered i2c_line_held inside start(), "
                  "under 20 us, the host idle, no vector entered within 1 ms",
                  rec1 && !busy_after_rec && sync2 && st2 == i2c_line_held && us2 < 20u && idle2 && quiet);
    bench.verdict("nothing of either reached the wire: the peer counted no SCL fall under its hold",
                  hgot && hr.aux0 == 0u);
    bench.verdict("when the peer lets SDA go (a STOP on the wire) BUSY clears, and the next tenure with no "
                  "recover() runs exact at both ends",
                  sda_back && free_after && hgot && next2);

    // ---- SDA held until SCL clocks it free: unstick() ---------------------
    // The peer lets go after three SCL falling edges; no tenure runs into the
    // hold, so all three are unstick()'s pulses.
    h.ms = 400;
    h.aux8 = 3;
    const bool u_armed = peer_act(Op::hold_sda, h);
    const bool u_low = wait_until<Ruler>([] { return !SdaPin::read(); }, 100'000u);
    const uint8_t freed_at = Host1::unstick();
    const bool u_high = SdaPin::read() && SclPin::read();
    settle_ms(5);
    twilink::Report ur{};
    const bool ugot = peer_report(ur);
    const bool next3 = clean_after<Host1>(I2cEngine::interrupt);
    print(serial, "  SDA held for three SCL falls: unstick() answered ", freed_at, ", the lines high ",
          u_high ? 1 : 0, "; the peer counted ", ur.aux0, " falls", crlf);
    bench.verdict("unstick() clocks a held SDA free: three pulses, the lines high after its STOP, the peer having "
                  "counted three falls",
                  u_armed && u_low && freed_at == 3u && u_high && ugot && ur.aux0 == 3u);
    bench.verdict("and the next tenure runs exact at both ends", next3);
}

void banner() {
    print(serial, crlf, "test_stm32h5_i2c - the I2C: the resource, the host on the interrupt and on the engines, the "
                        "client through the peer (z: one board, y: the pair)",
          crlf);
    bench.menu();
}

} // namespace

template <typename H>
[[gnu::always_inline]] inline void ev_glue() {
    tally.ev = tally.ev + 1u;
    if (H::isr()) {
        host_status = H::status();
        host_done = true;
    }
}
template <typename H>
[[gnu::always_inline]] inline void er_glue() {
    tally.er = tally.er + 1u;
    if (H::error_isr()) {
        host_status = H::status();
        host_done = true;
    }
}
template <typename H>
[[gnu::always_inline]] inline void dma_glue() {
    tally.dma = tally.dma + 1u;
    if (H::dma_isr()) {
        host_status = H::status();
        host_done = true;
    }
}

/// Letter w's client on its vectors: every flag isr() reports served in one
/// entry, the match first (a read's TXDR flushed before it is answered),
/// the refused byte given back to the tally, the STOP last.
[[gnu::always_inline]] inline void client_ev() {
    cirq.ev = cirq.ev + 1u;
    const uint32_t p = Client1::isr();
    if ((p & brio::I2cFlag::addr) != 0u) {
        if (Client1::host_reads()) {
            Client1::flush();
        }
        Client1::answer_address();
    }
    if ((p & brio::I2cFlag::rxne) != 0u) {
        cirq.sum = static_cast<uint16_t>(cirq.sum + Client1::take());
        cirq.moved = static_cast<uint16_t>(cirq.moved + 1u);
    }
    if ((p & brio::I2cFlag::txis) != 0u) {
        Client1::give(static_cast<uint8_t>(cirq.seed + cirq.moved));
        cirq.moved = static_cast<uint16_t>(cirq.moved + 1u);
    }
    if ((p & brio::I2cFlag::nack) != 0u) {
        Client1::clear_nack();
        Client1::flush();
        if (cirq.moved != 0u) {
            cirq.moved = static_cast<uint16_t>(cirq.moved - 1u);   // the byte standing in TXDR never left
        }
    }
    if ((p & brio::I2cFlag::stop) != 0u) {
        Client1::clear_stop();
        cirq.stop = true;
    }
}
[[gnu::always_inline]] inline void client_er() {
    cirq.er = cirq.er + 1u;
    const uint32_t e = Client1::error_isr();
    cirq.er_flags = cirq.er_flags | e;
    Client1::clear(e);   // the error flags' ICR bits sit at their flags' positions (I2cClear)
}

extern "C" void I2C1_EV_IRQHandler() {
    if (live == Live::client_irq) {
        client_ev();
        return;
    }
    if (live == Live::client) {
        // The wake's match: ADDRIE down so the standing ADDR (SCL held until
        // it is answered) does not storm; the letter's loop answers it.
        brio::I2c<1>::interrupt(brio::I2cInterrupt::addr, false);
        wake_entries = wake_entries + 1u;
        return;
    }
    if (live == Live::h1d) {
        ev_glue<Host1D>();
    } else {
        ev_glue<Host1>();
    }
}
extern "C" void I2C1_ER_IRQHandler() {
    if (live == Live::client_irq) {
        client_er();
        return;
    }
    if (live == Live::h1d) {
        er_glue<Host1D>();
    } else {
        er_glue<Host1>();
    }
}
#if defined(I2C4_BASE)
extern "C" void I2C4_EV_IRQHandler() {
    if (live == Live::h4d) {
        ev_glue<Host4D>();
    } else {
        ev_glue<Host4>();
    }
}
extern "C" void I2C4_ER_IRQHandler() {
    if (live == Live::h4d) {
        er_glue<Host4D>();
    } else {
        er_glue<Host4>();
    }
}
#endif
extern "C" void I2C2_EV_IRQHandler() { ev_glue<Host2>(); }
extern "C" void I2C2_ER_IRQHandler() { er_glue<Host2>(); }
extern "C" void I2C3_EV_IRQHandler() { ev_glue<Host3>(); }
extern "C" void I2C3_ER_IRQHandler() { er_glue<Host3>(); }
extern "C" void GPDMA1_Channel0_IRQHandler() { dma_glue<Host1D>(); }
extern "C" void GPDMA1_Channel1_IRQHandler() { dma_glue<Host1D>(); }
#if defined(I2C4_BASE)
extern "C" void GPDMA1_Channel2_IRQHandler() { dma_glue<Host4D>(); }
extern "C" void GPDMA1_Channel3_IRQHandler() { dma_glue<Host4D>(); }
#endif
extern "C" void USART1_IRQHandler() { (void)Serial::isr(); }
extern "C" void SysTick_Handler() { brio::Ticker::tick(); }

int main() {
    const bool clock_ok = SysClock::init();
    (void)brio::CycleCounter::init();
    const bool serial_ok = Serial::init(clock, 115200);
    (void)brio::Ticker::init(clock);
    brio::enable_interrupts();

    bench.peer_proof(peer_answers, peer_wire);

    bench.letter('a', "the registers: reset values, the three new CR1 bits, PE's protection, the kernel field",
                 ta_registers);
    bench.letter('b', "the refusals: reserved addresses, dma with no engines, speeds, the rules", tb_refusals);
    bench.letter('c', "the timing on the wire: SCL's period against the arithmetic, four kernels", tc_rates);
    bench.letter('d', "the address NACK: every shape, both instances, both mechanisms, one interrupt", td_nack_address);
    bench.letter('f', "recover(), unstick() on a healthy wire, the idle sweep", tf_recovery);
    bench.second_letter('p', "the peer: ping and ident", tp_peer);
    bench.second_letter('q', "integrity: two hosts, two clients, both mechanisms, three speeds", tq_integrity);
    bench.second_letter('n', "NACKs: on a data byte, on the address, then a clean tenure", tn_nack);
    bench.second_letter('s', "clock stretching by a slow target", ts_stretch);
    bench.second_letter('r', "the reserved addresses against a target that takes every address", tr_reserved);
    bench.second_letter('t', "10-bit addressing on the resource; a header nobody answers", tt_ten_bit);
    bench.second_letter('g', "the rates with a target: Sm, Fm, Fm+ and the Fm+ drive", tg_rates);
    bench.second_letter('u', "ADDRACLR and STOPFACLR in the target's path", tu_autoclear);
    bench.second_letter('e', "ES0565 2.14.1 staged", te_erratum);
    bench.second_letter('k', "the cost at Sm, Fm and Fm+: the pump's byte and fixed part, the engines' cost", tk_cost);
    bench.second_letter('v', "the hosts on PLL3's R: both instances, both mechanisms, Sm and Fm", tv_pll_hosts);
    bench.second_letter('w', "this board's client, written and read by the peer's host", tw_client);
    bench.second_letter('x', "the wake from Stop on an address match", tx_wake);
    bench.second_letter('j', "the contention test: the engines under twelve copies", tj_contention);
    bench.second_letter('l', "a transfer error on the engines: the status, the bus, the next tenure", tl_dma_fault);
    bench.second_letter('h', "held lines: a stretch past the limit, a held SDA, arbitration lost, unstick()",
                        th_held);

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
