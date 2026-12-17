// twi_peer - a scriptable second chip on the bus for the other end of a
// two-board I2C test: the far board is the DUT and the bus host
// (test_stm32h5_i2c) and drives this one IN BAND over the bus both are
// testing, every command a checksummed frame of twi_link.hpp
// (avrxt/src/apps/twi_link.hpp) written to the command address and its
// answer read back. What this peer adds to that protocol - a serve on
// I2C4, a 10-bit address, the two automatic clears, NOSTRETCH, a slow
// kernel clock, a target that acknowledges every address, and a target
// that moves its data on the GPDMA alone - is twi_link_h5.hpp's.
//
// What this silicon makes of the protocol:
//
//  - ONE I2C IS HOST OR TARGET: the `arb` and `host_read` actions switch
//    I2C1 to the controller (stm32h5/i2c.hpp's I2cHost) for their bounded
//    moment and back; meanwhile this board's target is absent.
//  - THE TARGET STRETCHES BY CONSTRUCTION: ADDR, RXNE and TXIS hold SCL
//    until software answers (RM0481 53.4.8), so the commanded per-byte hold
//    is a wait spent before the answer, at the address match as well as
//    before every data byte (the last byte's hold falls after a write's
//    STOP otherwise).
//  - A TARGET CANNOT NACK ITS OWN ADDRESS: the address is acknowledged
//    before ADDR rises, so `flag_deaf` is a re-init at `deaf_addr`, and
//    refusing a byte rides target byte control (SBC, NBYTES re-armed to one
//    a byte, the decision taken at TCR).
//  - A TARGET TRANSMITTER IS ASKED FOR ONE BYTE MORE THAN THE CONTROLLER
//    TAKES: TXIS rises as soon as TXDR empties, so the byte standing there
//    at the closing NACK never reaches the wire; flush() throws it away and
//    the tally gives it back.
//  - THE CLIENT'S SPEED IS ITS SDADEL/SCLDEL, NOT A RATE (53.4.5's note):
//    command mode is solved for Fm+, the fastest row, so the same delays
//    serve every rung the DUT walks.
//
// COEXISTENCE: the command channel is ONE exact target address (0x6B) on
// I2C1 - no mask, no general call, no second address - so nothing the
// DUT's single-board letters do can wake this board.
//
// Bus: PB6 SCL, PB7 SDA, straight to the DUT's same pads, with the pair's
// external pull-ups (board::i2c_pair_pullup_ohm): I2C1 at AF4, I2C4 at
// AF6 under opt_i2c4 (a serve asked on I2C4 reports it never ran on a part
// with none, the STM32H523). The kernel clock is the HSI's 32 MHz (the
// CSI's 4 MHz under opt_csi). The GPDMA options take GPDMA1 channels 0
// (receive) and 1 (transmit), I2C1 alone. Console: USART1 PA9/PA10 at 115200 on the probe's virtual COM
// port, observability only:
//   ? help | i status and counters | 0 back to command mode | 3 trace
//
// `hold_sda` is a stuck target by hand: I2C1 off the pads, SDA pulled low
// from its pad once both lines have been high for 40 us (a START every
// peripheral on the bus sees, and never inside a byte or under the DUT's
// STOP of the read that collected the ack), let go after `aux8` SCL falling
// edges or at the `ms` deadline (aux16 is not used: the deadline covers
// every hold the suite asks). Its report: aux0 the falls counted, aux1 SDA's
// level after the release, report_timed_out when the deadline ended it.
// The ident label is the 96-bit unique ID's first word in hex;
// ident.xtal is 1 (the boards' 8 MHz crystal under PLL1).
//
// build: boards = h562rg,h562vg,h523ce
// build: monitor_speed = 115200

#include <stdint.h>

#include <span>
#include <type_traits>

#include "board.hpp"
#include "stm32h5/clock.hpp"
#include "stm32h5/dma.hpp"
#include "stm32h5/dwt.hpp"
#include "stm32h5/flash.hpp"
#include "stm32h5/i2c.hpp"
#include "stm32h5/nvic.hpp"
#include "stm32h5/pin.hpp"
#include "stm32h5/ticker.hpp"
#include "stm32h5/usart.hpp"
#include "util/print.hpp"

#include "twi_link_h5.hpp"

using SysClock = board::Clock;
constexpr SysClock clock{};

namespace {

using namespace brio;
using twilink::Op;

constexpr UartPins console_pins{.tx = board::console_tx, .rx = board::console_rx};
using Console = Uart<board::console_usart, console_pins>;
constexpr Console console;

constexpr I2cPins pins1{.scl = {'B', 6, PinFunction::af4}, .sda = {'B', 7, PinFunction::af4}};
using Client1 = I2cClient<1, pins1>;
#if defined(I2C4_BASE)
constexpr I2cPins pins4{.scl = {'B', 6, PinFunction::af6}, .sda = {'B', 7, PinFunction::af6}};
using Client4 = I2cClient<4, pins4>;
#else
/// No I2C4 on this part: nothing to release, and no serve is run on it.
struct Client4 {
    static void release() {}
};
#endif
using Host1 = I2cHost<1, pins1>;
using Raw1 = I2c<1>;
using SclPin = Pin<'B', 6>;
using SdaPin = Pin<'B', 7>;
using RxEng = DmaRxEngine<1, 0>;
using TxEng = DmaTxEngine<1, 1>;

/// Command mode's delays: the fastest row, so every rung the DUT walks is
/// served (the header).
constexpr I2cSpeed client_speed = I2cSpeed::fast_plus_1m;

bool trace = false;
twilink::Decoder decoder;
twilink::Report last_report;
twilink::Counters counters_now;
uint16_t drops_total = 0;
uint32_t commands = 0, actions = 0, naks = 0, answers = 0;

uint8_t resp_[twilink::response_bytes];
uint8_t resp_len_ = 0;
uint8_t resp_pos_ = 0;
bool read_done_ = false;
Op pending_ = Op::ping;
bool has_pending_ = false;
twilink::Params pending_params_{};

/// The host actions' completion, set by I2C1's vectors while the instance
/// is the controller.
volatile bool host_live = false;
volatile bool host_done = false;
volatile uint8_t host_status = i2c_ok;
volatile uint16_t stray = 0;

alignas(4) uint8_t dma_buf[256];

void wait_ms(uint32_t ms) {
    const uint32_t t0 = Ticker::millis();
    while (Ticker::millis() - t0 < ms) {
    }
}

/// A hold of arbitrary length in chunks delay_us takes (it is capped below
/// one SysTick period by design).
void hold_us(uint32_t us) {
    while (us >= 500u) {
        (void)delay_us(clock, 500u);
        us -= 500u;
    }
    if (us != 0u) {
        (void)delay_us(clock, us);
    }
}

template <typename R>
uint8_t status_byte() {
    return static_cast<uint8_t>(R::flags() & 0xFFu);
}

// ---- the standing configuration ---------------------------------------------------

/// COMMAND MODE: I2C1, one exact address, nothing else.
bool go_command() {
    host_live = false;
    Client4::release();
    const bool ok = Client1::init(clock, {.own = twilink::command_addr}, client_speed);
    decoder.reset();
    resp_pos_ = 0;
    read_done_ = false;
    return ok;
}

void prepare(const twilink::Frame& f);
void prepare_nak(Op op, uint8_t sum);

/// One pass of the command-mode target, POLLED. RXNE before STOPF (a sweep
/// clearing STOPF first eats the edge a tenure waits for), and the closing
/// NACK of a read says the answer has been collected.
void service_command() {
    if (Client1::addressed()) {
        if (Client1::host_reads()) {
            resp_pos_ = 0;
            Client1::flush();   // a stale TXDR byte would go out first
        } else {
            decoder.reset();
        }
        Client1::answer_address();
        return;
    }
    if (Client1::data_ready()) {
        const uint8_t v = Client1::take();
        switch (decoder.feed(v)) {
            case twilink::Decoder::Result::frame:
                if (h5twi::is_command(decoder.frame().op)) {
                    prepare(decoder.frame());
                } else {
                    prepare_nak(decoder.frame().op, decoder.frame().sum);
                }
                break;
            case twilink::Decoder::Result::bad_checksum: prepare_nak(decoder.pending_op(), decoder.frame().sum); break;
            default: break;
        }
        return;
    }
    if (Client1::data_wanted()) {
        Client1::give(resp_pos_ < resp_len_ ? resp_[resp_pos_++] : 0x00u);
        return;
    }
    if (Client1::host_nacked()) {
        Client1::clear_nack();
        Client1::flush();
        read_done_ = true;
        return;
    }
    if (Client1::stop_seen()) {
        Client1::clear_stop();
        return;
    }
    if ((Raw1::flags() & I2cFlag::errors) != 0u) {
        Client1::clear(I2cClear::errors);
    }
}

void set_response(Op op, const uint8_t* p, uint8_t len) {
    uint8_t n = 0;
    twilink::write_frame(
        [&](uint8_t b) {
            if (n < sizeof resp_) {
                resp_[n++] = b;
            }
        },
        op, p, len);
    resp_len_ = n;
    resp_pos_ = 0;
    ++answers;
}

void prepare_nak(Op op, uint8_t sum) {
    const uint8_t p[2] = {twilink::byte_of(op), sum};
    set_response(Op::nak, p, 2);
    has_pending_ = false;
    ++naks;
}

/// ACK BEFORE ACT: the action starts once the DUT has collected the ack.
void prepare(const twilink::Frame& f) {
    ++commands;
    if (trace) {
        print(console, "  [cmd op=", hex(twilink::byte_of(f.op)), " len=", f.len, "]", crlf);
    }
    if (h5twi::is_action(f.op) && f.len < twilink::params_size) {
        prepare_nak(f.op, f.sum);
        return;
    }
    const uint8_t p[2] = {twilink::byte_of(f.op), f.sum};
    set_response(Op::ack, p, 2);
    pending_ = f.op;
    has_pending_ = true;
    if (h5twi::is_action(f.op)) {
        pending_params_ = twilink::get_params(f.data);
    }
}

// ---- serve: the polled target ------------------------------------------------------

/// Bring client C up as the action asks: the address (deaf, 10-bit, the
/// command's or the action's), the kernel, the delays' row, NOSTRETCH, then
/// the verbs PE does not gate (the automatic clears, the general call, the
/// wide second address's enable lives in addresses(), the Fm+ drive).
template <typename C, typename R>
bool bring_up(const twilink::Params& a, uint8_t opt) {
    host_live = false;
    if constexpr (std::is_same_v<C, Client4>) {
        Client1::release();   // one instance on the pads at a time
    }
    const bool ten = (opt & h5twi::opt_ten_bit) != 0u;
    const bool wide = (opt & h5twi::opt_wide) != 0u;
    I2cAddressConfig ac{};
    ac.own = ten ? static_cast<uint16_t>(a.aux16 & 0x3FFu)
                 : static_cast<uint16_t>((a.flags & twilink::flag_deaf) ? twilink::deaf_addr
                                                                         : (a.addr ? a.addr : twilink::command_addr));
    ac.mode = ten ? I2cAddressMode::ten_bit : I2cAddressMode::seven_bit;
    if (wide) {
        ac.second = 0x10;
        ac.second_mask = I2cOa2Mask::all;
        ac.second_enable = true;
    }
    const bool csi = (opt & h5twi::opt_csi) != 0u;
    const I2cSpeed row = csi ? I2cSpeed::standard_100k : static_cast<I2cSpeed>(a.target <= 2u ? a.target : 2u);
    if (!C::init(clock, ac, row, csi ? I2cClock::csi : I2cClock::hsi, {}, (opt & h5twi::opt_no_stretch) != 0u)) {
        return false;
    }
    C::auto_clear((opt & h5twi::opt_addr_aclr) != 0u, (opt & h5twi::opt_stop_aclr) != 0u);
    if ((a.flags & twilink::flag_general_call) != 0u || wide) {
        C::general_call(true);
    }
    R::fast_plus((opt & h5twi::opt_fmp) != 0u);
    return true;
}

/// The polled target: stretch, NACK, the general call, deafness, the
/// shared-address fixed byte (coll), and the H5 options. The refusal rides
/// target byte control: NBYTES armed to one at the match, the decision at
/// TCR, TCIE never armed (a transfer-complete interrupt with no owner is a
/// level no ICR bit clears).
template <typename C, typename R>
twilink::Report run_serve_on(const twilink::Params& a, bool fixed_byte, uint8_t opt) {
    twilink::Report r{};
    if (!bring_up<C, R>(a, opt)) {
        return r;
    }
    const bool refusing = a.nack_at != 0u;
    const bool no_stretch = (opt & h5twi::opt_no_stretch) != 0u;
    if (refusing) {
        (void)C::byte_control(true);
    }
    uint16_t rx = 0, tx = 0, decided = 0, drops = 0;
    bool first_taken = false;
    bool reached = false;
    bool done = false;
    if (no_stretch) {
        // 53.4.8: with NOSTRETCH the first byte must stand in TXDR before the
        // address, ADDR stretching nothing.
        C::flush();
        C::give(fixed_byte ? a.seed : twilink::pattern_value(a.pattern, a.seed, 0));
        tx = 1;
    }
    const uint32_t t0 = Ticker::millis();
    for (;;) {
        if (Ticker::millis() - t0 >= a.ms) {
            r.flags |= twilink::report_timed_out;
            break;
        }
        if (done) {
            break;
        }
        if (a.count != 0u && static_cast<uint16_t>(rx + tx) >= a.count) {
            reached = true;
        }
        const uint32_t f = R::flags();
        if ((f & I2cFlag::addr) != 0u) {
            ++r.addr_hits;
            r.last_addr = C::matched_address();
            if (refusing && !C::host_reads()) {
                (void)R::reload(1, true, false);
            }
            if (a.hold_us != 0u) {
                hold_us(a.hold_us);
            }
            C::answer_address();
            continue;
        }
        if ((f & I2cFlag::transfer_reload) != 0u) {
            ++decided;
            const bool refuse = decided >= a.nack_at;
            if (refuse) {
                r.flags |= twilink::report_nacked;
            }
            (void)C::answer_byte(!refuse);
            continue;
        }
        if ((f & I2cFlag::rxne) != 0u) {
            if (a.hold_us != 0u) {
                hold_us(a.hold_us);
            }
            const uint8_t v = C::take();
            if (!first_taken) {
                r.first = v;
                first_taken = true;
            }
            r.sum = static_cast<uint16_t>(r.sum + v);
            ++rx;
            continue;
        }
        if ((f & I2cFlag::txis) != 0u) {
            if (a.hold_us != 0u) {
                hold_us(a.hold_us);
            }
            C::give(fixed_byte ? a.seed : twilink::pattern_value(a.pattern, a.seed, tx));
            ++tx;
            continue;
        }
        if ((f & I2cFlag::nack) != 0u) {
            r.mstatus = status_byte<R>();
            if (!no_stretch && tx != 0u) {
                --tx;   // the byte standing in TXDR never reached the wire
                ++drops;
                C::flush();
            }
            C::clear_nack();
            continue;
        }
        if ((f & I2cFlag::stop) != 0u) {
            if (r.stops < 255u) {
                ++r.stops;
            }
            C::clear_stop();
            done = reached;   // the count met: the action ends with the tenure that met it
            continue;
        }
        if ((f & I2cFlag::errors) != 0u) {
            if ((f & I2cFlag::arb_lost) != 0u) {
                r.flags |= twilink::report_arblost;
            }
            if ((f & I2cFlag::bus_error) != 0u) {
                r.flags |= twilink::report_buserr;
            }
            if ((f & I2cFlag::overrun) != 0u && r.aux1 < 255u) {
                ++r.aux1;   // OVR events, moved to mstatus below
            }
            C::clear(I2cClear::errors);
        }
    }
    if (refusing) {
        (void)C::byte_control(false);
    }
    const uint8_t ovr = r.aux1;
    r.count = static_cast<uint16_t>(rx + tx);
    r.aux0 = static_cast<uint8_t>(rx);
    r.aux1 = static_cast<uint8_t>(tx);
    if ((opt != 0u) || a.spare != 0u) {
        r.mstatus = ovr;
    }
    r.sstatus = status_byte<R>();
    counters_now.drops = drops;
    drops_total = static_cast<uint16_t>(drops_total + drops);
    C::release();
    return r;
}

/// THE DMA-ONLY TARGET (twi_link_h5.hpp's dma options): I2C1 moves its data
/// on GPDMA1 and the CPU touches no I2C flag until the block completes or
/// the deadline - the target ADDRACLR and STOPFACLR exist for (53.9.1).
twilink::Report run_dma_target(const twilink::Params& a, uint8_t opt) {
    twilink::Report r{};
    if ((opt & h5twi::opt_i2c4) != 0u || a.count == 0u || a.count > sizeof dma_buf ||
        !bring_up<Client1, Raw1>(a, opt)) {
        return r;
    }
    const bool rx = (a.spare & h5twi::dma_receive) != 0u;
    if (rx) {
        RxEng::arm(Raw1::rx_address(), Raw1::dma_rx_request(), DmaPriority::high, DmaIrq::none);
        for (uint16_t i = 0; i < a.count; ++i) {
            dma_buf[i] = 0xEE;
        }
        (void)RxEng::start(std::span<uint8_t>(dma_buf, a.count));
        Raw1::dma_receive(true);
    } else {
        for (uint16_t i = 0; i < a.count; ++i) {
            dma_buf[i] = twilink::pattern_value(a.pattern, a.seed, i);
        }
        TxEng::arm(Raw1::tx_address(), Raw1::dma_tx_request(), DmaPriority::low_weight_high, DmaIrq::none);
        (void)TxEng::start(std::span<const uint8_t>(dma_buf, a.count));
        Raw1::dma_transmit(true);
        Raw1::raise_txis();   // the first byte into TXDR before the address (53.4.8, 53.9.7)
    }
    const uint32_t t0 = Ticker::millis();
    while (Ticker::millis() - t0 < a.ms) {
        if (rx && RxEng::idle()) {
            break;
        }
    }
    // The block's last byte is in memory before its acknowledge goes out:
    // the bus is let go idle (BUSY read, nothing cleared) before the release,
    // or the PE clear would cut that acknowledge short.
    while (rx && Raw1::busy() && Ticker::millis() - t0 < a.ms) {
    }
    const uint32_t f = Raw1::flags();
    r.first = (f & I2cFlag::addr) != 0u ? 1u : 0u;
    r.stops = (f & I2cFlag::stop) != 0u ? 1u : 0u;
    r.mstatus = (f & I2cFlag::overrun) != 0u ? 1u : 0u;
    r.sstatus = static_cast<uint8_t>(f & 0xFFu);
    if (rx) {
        const uint16_t landed = RxEng::take();
        r.aux0 = static_cast<uint8_t>(landed);
        r.count = landed;
        for (uint16_t i = 0; i < landed; ++i) {
            r.sum = static_cast<uint16_t>(r.sum + dma_buf[i]);
        }
        Raw1::dma_receive(false);
        RxEng::stop();
    } else {
        const uint16_t read = static_cast<uint16_t>(a.count - TxEng::source_left());
        r.aux1 = static_cast<uint8_t>(read);
        r.count = read;
        Raw1::dma_transmit(false);
        TxEng::stop();
    }
    if (Ticker::millis() - t0 >= a.ms) {
        r.flags |= twilink::report_timed_out;
    }
    Client1::release();
    return r;
}

// ---- the host actions: I2C1 switched to the controller ----------------------------

/// The rendezvous: the DUT makes the bus busy (its own tenure, or a probe),
/// this end catches BUSY with the instance as a controller, waits aux16
/// microseconds and runs one tenure of its own.
twilink::Report run_host(const twilink::Params& a, bool read) {
    twilink::Report r{};
    Client1::release();
    host_live = true;
    if (!Host1::init(clock)) {
        host_live = false;
        return r;
    }
    const uint32_t t0 = Ticker::millis();
    bool armed = false;
    while (Ticker::millis() - t0 < a.ms) {
        if (Raw1::busy()) {
            armed = true;
            break;
        }
    }
    if (!armed) {
        r.flags |= twilink::report_timed_out;
        host_live = false;
        Host1::release();
        return r;
    }
    if (a.aux16 != 0u) {
        hold_us(a.aux16);
    }
    static uint8_t burst[32];
    const uint8_t n = a.count < sizeof burst ? static_cast<uint8_t>(a.count) : static_cast<uint8_t>(sizeof burst);
    const uint8_t reads = read ? static_cast<uint8_t>(a.aux8 == 0u ? 1u : (a.aux8 > 4u ? 4u : a.aux8)) : uint8_t{1};
    const I2cSpeed speed = a.aux8 == 1u && !read ? I2cSpeed::fast_400k : I2cSpeed::standard_100k;
    r.flags |= twilink::report_host_ran;
    for (uint8_t k = 0; k < reads; ++k) {
        if (!read) {
            for (uint8_t i = 0; i < n; ++i) {
                burst[i] = twilink::pattern_value(a.pattern, a.seed, i);
            }
        }
        host_done = false;
        Host1::Request q{};
        q.addr = a.target;
        if (read) {
            q.rx = lend<Lease::reply>(burst);
            q.rx_len = n;
        } else {
            q.tx = lend<Lease::reply>(static_cast<const uint8_t*>(burst));
            q.tx_len = n;
        }
        q.speed = speed;
        if (Host1::start(q)) {
            host_status = Host1::status();
            host_done = true;
        } else {
            while (!host_done && Ticker::millis() - t0 < a.ms) {
            }
        }
        if (!host_done) {
            r.flags |= twilink::report_timed_out;
            (void)Host1::recover();
            break;
        }
        r.mstatus = host_status;
        if (host_status != i2c_ok) {
            if (host_status == i2c_arb_lost) {
                r.flags |= twilink::report_arblost;
            }
            break;
        }
        ++r.addr_hits;
        if (read) {
            for (uint8_t i = 0; i < n; ++i) {
                r.sum = static_cast<uint16_t>(r.sum + burst[i]);
            }
            if (k == 0u) {
                r.first = burst[0];
            }
            r.aux0 = burst[0];
            r.count = static_cast<uint16_t>(r.count + n);
        } else {
            r.count = n;
        }
    }
    if (r.mstatus == i2c_ok && (r.flags & twilink::report_timed_out) == 0u) {
        r.flags |= twilink::report_host_ok;
    }
    r.aux1 = n;
    host_live = false;
    Host1::release();
    return r;
}

/// Both lines high for `quiet_us` microseconds in a row, before the
/// deadline `ms` from `t0`: false when the deadline came first.
bool wait_wire_quiet(uint32_t t0, uint32_t ms, uint32_t quiet_us) {
    uint32_t quiet = 0;
    while (Ticker::millis() - t0 < ms) {
        if (SclPin::read() && SdaPin::read()) {
            (void)delay_us(clock, 1);
            ++quiet;
            if (quiet >= quiet_us) {
                return true;
            }
        } else {
            quiet = 0;
        }
    }
    return false;
}

/// THE STUCK TARGET (the header): SDA held low from the pad, open drain over
/// a clear output bit; released as a floating input, the pair's pull-ups
/// taking the line back.
twilink::Report run_hold_sda(const twilink::Params& a) {
    twilink::Report r{};
    Client1::release();
    SclPin::input(PinPull::none);
    SdaPin::input(PinPull::none);
    const uint32_t t0 = Ticker::millis();
    if (!wait_wire_quiet(t0, a.ms, 40u)) {
        r.flags |= twilink::report_timed_out;
        return r;
    }
    SdaPin::output(false, PinConfig{.pull = PinPull::none, .open_drain = true});
    r.flags |= twilink::report_host_ran;
    uint16_t falls = 0;
    bool prev = SclPin::read();
    for (;;) {
        const bool now = SclPin::read();
        if (prev && !now) {
            ++falls;
            if (a.aux8 != 0u && falls >= a.aux8) {
                break;
            }
        }
        prev = now;
        if (Ticker::millis() - t0 >= a.ms) {
            r.flags |= twilink::report_timed_out;
            break;
        }
    }
    SdaPin::input(PinPull::none);
    r.count = falls;
    r.aux0 = static_cast<uint8_t>(falls);
    r.aux1 = SdaPin::read() ? 1u : 0u;
    return r;
}

twilink::Report run_quiet(const twilink::Params& a) {
    twilink::Report r{};
    Client1::release();
    wait_ms(a.ms);
    r.count = 1;
    return r;
}

void run_pending() {
    const Op op = pending_;
    has_pending_ = false;
    if (op == Op::ping) {
        return;
    }
    if (op == Op::ident) {
        twilink::Ident d{};
        const uint32_t w0 = DeviceUid::read().word[0];
        for (uint8_t i = 0; i < 8; ++i) {
            const uint8_t nib = static_cast<uint8_t>((w0 >> (28u - 4u * i)) & 0xFu);
            d.label[i] = static_cast<char>(nib < 10 ? '0' + nib : 'a' + nib - 10);
        }
        d.xtal = 1;
        d.sanity = twilink::ident_sanity;
        d.version = h5twi::firmware_version;
        uint8_t p[twilink::ident_size];
        twilink::put_ident(p, d);
        set_response(Op::ident_data, p, twilink::ident_size);
        return;
    }
    if (op == Op::report) {
        uint8_t p[twilink::report_size];
        twilink::put_report(p, last_report);
        set_response(Op::report_data, p, twilink::report_size);
        return;
    }
    if (op == Op::counters) {
        counters_now.drops_total = drops_total;
        counters_now.stray = stray;
        counters_now.commands = static_cast<uint16_t>(commands);
        uint8_t p[twilink::counters_size];
        twilink::put_counters(p, counters_now);
        set_response(Op::counters_data, p, twilink::counters_size);
        return;
    }
    ++actions;
    counters_now.drops = 0;
    const twilink::Params a = pending_params_;
    const uint32_t started = Ticker::millis();
    twilink::Report r{};
    if (op == Op::serve || op == Op::coll) {
        r = run_serve_on<Client1, Raw1>(a, op == Op::coll, 0u);
    } else if (op == h5twi::serve_h5) {
        if (a.spare != 0u) {
            r = run_dma_target(a, a.aux8);
        } else if ((a.aux8 & h5twi::opt_i2c4) != 0u) {
#if defined(I2C4_BASE)
            r = run_serve_on<Client4, I2c<4>>(a, false, a.aux8);
#else
            // No I2C4 on this part: the report says it never ran (no report_ran).
#endif
        } else {
            r = run_serve_on<Client1, Raw1>(a, false, a.aux8);
        }
    } else if (op == Op::arb) {
        r = run_host(a, false);
    } else if (op == Op::host_read) {
        r = run_host(a, true);
    } else if (op == Op::hold_sda) {
        r = run_hold_sda(a);
    } else if (op == Op::quiet) {
        r = run_quiet(a);
    }
    r.flags |= twilink::report_ran;
    const uint32_t took = Ticker::millis() - started;
    r.ms = took > 255u ? 255u : static_cast<uint8_t>(took);
    r.op = twilink::byte_of(op);
    last_report = r;
    (void)go_command();
}

// ---- the console ------------------------------------------------------------------

void help() { print(console, "twi_peer: ? help | i status | 0 back to command mode | 3 trace", crlf); }

void status() {
    print(console, "  I2C1 enabled=", Raw1::enabled(), " ISR=", hex(Raw1::flags()), " own=", hex(Raw1::own_address()),
          " SDA ", SdaPin::read() ? "high" : "LOW", " SCL ", SclPin::read() ? "high" : "LOW", crlf);
    print(console, "  commands=", commands, " actions=", actions, " naks=", naks, " answers=", answers,
          " stray=", static_cast<uint32_t>(stray), crlf);
    print(console, "  last report: op=", hex(last_report.op), " count=", last_report.count, " rx/tx=", last_report.aux0,
          "/", last_report.aux1, " hits=", last_report.addr_hits, " stops=", last_report.stops,
          " flags=", hex(last_report.flags), " sum=", hex(last_report.sum), " first=", hex(last_report.first),
          " mstatus=", last_report.mstatus, " ms=", last_report.ms, crlf);
}

}  // namespace

extern "C" void SysTick_Handler() { brio::Ticker::tick(); }
extern "C" void USART1_IRQHandler() { (void)Console::isr(); }

/// I2C1's two lines: the HOST action's bodies while the instance is the
/// controller; otherwise the target is polled with nothing armed, and a
/// stray level is disarmed and swept rather than spun on.
extern "C" void I2C1_EV_IRQHandler() {
    if (host_live) {
        if (Host1::isr()) {
            host_status = Host1::status();
            host_done = true;
        }
        return;
    }
    stray = static_cast<uint16_t>(stray + 1u);
    brio::I2c<1>::interrupt(brio::I2cInterrupt::all, false);
    brio::I2c<1>::clear(brio::I2cClear::all);
}
extern "C" void I2C1_ER_IRQHandler() {
    if (host_live) {
        if (Host1::error_isr()) {
            host_status = Host1::status();
            host_done = true;
        }
        return;
    }
    brio::I2c<1>::interrupt(brio::I2cInterrupt::all, false);
    brio::I2c<1>::clear(brio::I2cClear::all);
}
#if defined(I2C4_BASE)
extern "C" void I2C4_EV_IRQHandler() {
    stray = static_cast<uint16_t>(stray + 1u);
    brio::I2c<4>::interrupt(brio::I2cInterrupt::all, false);
    brio::I2c<4>::clear(brio::I2cClear::all);
}
extern "C" void I2C4_ER_IRQHandler() {
    brio::I2c<4>::interrupt(brio::I2cInterrupt::all, false);
    brio::I2c<4>::clear(brio::I2cClear::all);
}
#endif

int main() {
    const bool clock_ok = SysClock::init();
    const bool console_ok = Console::init(clock, 115200);
    const bool tick_ok = brio::Ticker::init(clock);
    (void)brio::CycleCounter::init();
    brio::enable_interrupts();

    char label8[9] = {};
    const uint32_t w0 = brio::DeviceUid::read().word[0];
    for (uint8_t i = 0; i < 8; ++i) {
        const uint8_t nib = static_cast<uint8_t>((w0 >> (28u - 4u * i)) & 0xFu);
        label8[i] = static_cast<char>(nib < 10 ? '0' + nib : 'a' + nib - 10);
    }
    const bool client_ok = go_command();

    print(console, crlf, "twi_peer - I2C instrument target (STM32H5 board ", label8, ", fw ",
          hex(h5twi::firmware_version), ")", crlf);
#if defined(I2C4_BASE)
    print(console, "target I2C1 AF4 (I2C4 AF6 on request): SCL PB6, SDA PB7; command address ",
          hex(twilink::command_addr), " exactly; the HSI's 32 MHz the kernel clock, the delays solved for Fm+", crlf);
#else
    print(console, "target I2C1 AF4 (no I2C4 on this part): SCL PB6, SDA PB7; command address ",
          hex(twilink::command_addr), " exactly; the HSI's 32 MHz the kernel clock, the delays solved for Fm+", crlf);
#endif
    print(console, "boot: clk=", clock_ok ? "PLL 250 MHz" : "FAILED", " tick=", tick_ok ? "SysTick" : "FAILED",
          " console=", console_ok ? "USART1" : "FAILED", " target=", client_ok ? "up" : "FAILED", crlf);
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
                    has_pending_ = false;
                    (void)go_command();
                    print(console, "  command-mode target restored", crlf);
                } else if (c == '3') {
                    trace = !trace;
                    print(console, trace ? "  trace on" : "  trace off", crlf);
                } else {
                    print(console, "? for help", crlf);
                }
                print(console, "> ");
            }
        }
        service_command();
        if (read_done_) {
            read_done_ = false;
            if (has_pending_) {
                run_pending();
            }
        }
    }
}
