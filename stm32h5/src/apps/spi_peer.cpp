// spi_peer - a scriptable SPI CLIENT for the other end of a two-board bus
// test: the far board is the bus host and the DUT (test_stm32h5_spi) and
// drives this one IN BAND over the bus both are testing, every command a
// checksummed frame of spi_link.hpp (avrxt/src/apps/spi_link.hpp) in the
// same traffic. What this peer adds to that protocol - an exchange on
// SPI6, with the RDY output, with an underrun, the framed window that
// judges a command phase and its D/C line, and the pad watcher that times
// the far host's select and clock - is spi_link_h5.hpp's.
//
// What this silicon makes of the protocol:
//
//  - EVERY WINDOW IS ONE CALL OF A DRIVER RUN (SpiClient::exchange,
//    receive, answer - stm32h5/spi.hpp) with the window's count in TSIZE:
//    the answers fill the FIFO with the select still high, EOT ends the
//    run. The command listener is the one window armed endless (TSIZE 0),
//    read a frame at a time by poll(), and armed again after an overrun,
//    which would leave it deaf: the far suite's single-board letters clock
//    the shared wire faster than a polled listener reads (main()).
//  - THE DARK LISTENER: the command-mode client never drives MISO (the pad
//    left in analog); the answer line wakes for one answer window after a
//    frame that checked out; an unknown op is dropped in silence; a bad
//    checksum is nak'ed only while engaged. The select wire is held up by
//    this board's pull-up on PA4 (PUPDR applies in the alternate function,
//    RM0481 13.3.10), which every SpiClient::init() gives the NSS pad. PA8
//    (RDY) is driven only by a window that asked for it (flag_ready), read
//    as the host's D/C line by a framed window, analog otherwise.
//  - THE EXCHANGE: P_B(i) answered while P_A(i) is received, judged here
//    and reported; spare_wide gives 16-bit frames, spare_receive_only a
//    window with MISO dark, spare_answer_only the answers alone, spare_crc
//    the CRC unit on the command's polynomial (its top bit added for the
//    frame's width, or CRC33_17 on SPI6's 16-bit frames, 58.5.3).
//    spare_polled_pump is ignored: every serve here is the polled run.
//  - host_burst, sink_slow, ss_pulse and mspi are answered
//    report_cfg_failed: the STM32H5 suite exercises this family's client in
//    this peer, judged from the host's side, and asks none of them.
//  - FOR AN STM32G0 HOST (stm32h5_pair.hpp names the STM32G0 peer: the
//    far board runs the STM32G0 suite), three things the STM32G0 suite asks
//    and the STM32H5 suite does not, decided at compile time so no other
//    board's image carries them. host_burst: this end becomes the bus host
//    for a bounded burst, SPI1 on the same pads with the select PA4 driven
//    as a GPIO for the whole burst, aux16 a division of the host's 32 MHz
//    kernel clock (the HSI's), the BR code that gives at most 32 MHz /
//    aux16. A select pulse with no clock under it does not end a window: a
//    run that the select closes before its first frame is armed again until
//    the deadline (the STM32G0 suite's letter K stages exactly that).
//    Under spare_crc the report's aux3 is RXCRC's low byte, the CRC this
//    client computed over what it received (letter w compares it with the
//    host's).
//
// Link: SPI1 at AF5 (SPI6 at AF8 for flag_spi6) on the same pads as the
// DUT, straight wires: PA4 NSS (input here, pulled up), PA5 SCK, PA6 MISO
// (this end's output, driven only to answer), PA7 MOSI, PA8 RDY (SPI1's,
// driven only under flag_ready; an input in a framed window). On a part
// with no SPI6 (the STM32H523) an exchange asked on SPI6 is answered
// report_cfg_failed, and the boot line says so. Console: USART1 PA9/PA10 at 115200 on the
// probe's virtual COM port, observability only:
//   ? help | i status and counters | 0 back to the dark client | 3 trace
//
// The ident label is the 96-bit unique ID's first word in hex; ident.xtal
// is 1 (the boards' 8 MHz crystal under PLL1).
//
// build: boards = h562rg,h562vg,h523ce
// build: monitor_speed = 115200

#include <stdint.h>

#include <span>

#include "board.hpp"
#include "stm32h5/clock.hpp"
#include "stm32h5/dwt.hpp"
#include "stm32h5/flash.hpp"
#include "stm32h5/nvic.hpp"
#include "stm32h5/pin.hpp"
#include "stm32h5/spi.hpp"
#include "stm32h5/ticker.hpp"
#include "stm32h5/usart.hpp"
#include "util/print.hpp"
#include "util/test_wait.hpp"

#include "spi_link_h5.hpp"
#include "stm32h5_pair.hpp"

using SysClock = board::Clock;
constexpr SysClock clock{};

namespace {

using namespace brio;
using spilink::Op;

constexpr UartPins console_pins{.tx = board::console_tx, .rx = board::console_rx};
using Console = Uart<board::console_usart, console_pins>;
constexpr Console console;

/// The instrument's ruler: the DWT's cycle counter, started in main().
struct Ruler {
    static uint32_t now() { return CycleCounter::now(); }
    static constexpr uint32_t hz() { return SysClock::hz; }
};
static_assert(CycleRuler<Ruler>);

// ---- the link's pads, the three clients ------------------------------------------

constexpr SpiPins pins1{
    .sck = {'A', 5, PinFunction::af5},
    .miso = {'A', 6, PinFunction::af5},
    .mosi = {'A', 7, PinFunction::af5},
    .nss = {'A', 4, PinFunction::af5},
};
constexpr SpiPins pins1r{
    .sck = {'A', 5, PinFunction::af5},
    .miso = {'A', 6, PinFunction::af5},
    .mosi = {'A', 7, PinFunction::af5},
    .nss = {'A', 4, PinFunction::af5},
    .rdy = {'A', 8, PinFunction::af5},
};
using C1 = SpiClient<1, pins1>;
using C1R = SpiClient<1, pins1r>;
#if defined(SPI6_BASE)
constexpr SpiPins pins6{
    .sck = {'A', 5, PinFunction::af8},
    .miso = {'A', 6, PinFunction::af8},
    .mosi = {'A', 7, PinFunction::af8},
    .nss = {'A', 4, PinFunction::af8},
};
using C6 = SpiClient<6, pins6>;
#else
/// No SPI6 on this part: nothing to release, and no exchange is served on it.
struct C6 {
    static void release() {}
};
#endif
using NssPin = Pin<'A', 4>;
using SckPin = Pin<'A', 5>;

/// The far board runs the STM32G0 suite (the file header).
constexpr bool g0_host = stm32h5pair::peer_kind == spilink::peer_stm32g0;
/// The STM32H5 peer's revision 7: revision 6 (spi_link_h5.hpp) with the three
/// additions for an STM32G0 host.
constexpr uint16_t firmware_version =
    g0_host ? static_cast<uint16_t>((spilink::peer_stm32h5 << 8) | 0x07u) : h5link::firmware_version;
using RdyPin = Pin<'A', 8>;
using PortA = Port<'A'>;

bool trace = false;
spilink::Decoder decoder;
spilink::Report last_report;
uint32_t commands = 0, actions = 0, naks = 0, serves = 0, overruns = 0;
uint32_t last_byte_ms = 0;
uint32_t engaged_until = 0;

bool engaged() { return engaged_until != 0 && Ticker::millis() < engaged_until; }

/// A run's spin budget for `ms` milliseconds: a spin is one poll of SR that
/// found nothing, at least a few cycles (the listing), so this is a bound of
/// the right order and never shorter than the time.
constexpr uint32_t spins_for_ms(uint32_t ms) { return ms * (SysClock::hz / 1000u); }

/// The answer is dropped: every caller goes on either way, and the exchange
/// reports what it saw of the select (aux2 bit 0).
void wait_nss_high(uint16_t ms) {
    (void)brio::wait_until<Ruler>([] { return NssPin::read(); }, ms * 1000u);
}

/// DARK: SPI1 as a client, mode 0, MISO not driven, RDY analog, the select
/// pulled up, the window endless. Everything returns here.
void go_dark() {
    // A client reconfigures BETWEEN windows: the host raises the select some
    // tens of microseconds after its last edge.
    wait_nss_high(50);
    C6::release();
    RdyPin::release();
    (void)C1::init(clock, {.mode = SpiMode::mode0, .bits = SpiDataSize::bits8, .drive_output = false});
    (void)C1::arm(0);
    decoder.reset();
}

// ---- answering ----------------------------------------------------------------------

/// ONE answer window: the frame padded with zeros to the most the host
/// clocks, served by the answer run with its count armed.
void serve(const uint8_t* buf, uint8_t n) {
    wait_nss_high(50);
    if (!C1::init(clock, {.mode = SpiMode::mode0, .bits = SpiDataSize::bits8, .drive_output = true})) {
        go_dark();
        return;
    }
    uint8_t padded[spilink::answer_bytes] = {};
    for (uint8_t i = 0; i < n && i < spilink::answer_bytes; ++i) {
        padded[i] = buf[i];
    }
    (void)C1::answer(std::span<const uint8_t>(padded, spilink::answer_bytes), spins_for_ms(spilink::serve_ms));
    ++serves;
    go_dark();
}

void answer(Op op, const uint8_t* p, uint8_t len) {
    uint8_t buf[spilink::max_payload + 4];
    uint8_t n = 0;
    spilink::write_frame(
        [&](uint8_t b) {
            if (n < sizeof buf) {
                buf[n++] = b;
            }
        },
        op, p, len);
    serve(buf, n);
}

void ack(Op op, uint8_t sum, bool good) {
    const uint8_t p[2] = {spilink::byte_of(op), sum};
    answer(good ? Op::ack : Op::nak, p, 2);
}

// ---- the exchange -------------------------------------------------------------------

constexpr uint16_t exchange_cap = 512;
alignas(4) uint16_t x_out[exchange_cap];
alignas(4) uint16_t x_in[exchange_cap];
uint8_t* out_bytes() { return reinterpret_cast<uint8_t*>(x_out); }
uint8_t* in_bytes() { return reinterpret_cast<uint8_t*>(x_in); }

/// Judge `frames` received frames against the host's stream, their bytes in
/// memory order (spi_link.hpp's extended accounting).
void judge(spilink::Report& r, const spilink::Params& a, uint16_t frames, bool wide) {
    const bool reversed = (a.flags & spilink::flag_expect_reversed) != 0;
    const uint8_t* const got = in_bytes();
    const uint16_t bytes = static_cast<uint16_t>(wide ? frames * 2u : frames);
    for (uint16_t i = 0; i < bytes; ++i) {
        const uint8_t want = spilink::wide_byte(a.pattern, a.seed_a, i, wide, reversed);
        if (got[i] != want) {
            if (r.mism == 0) {
                r.idx = static_cast<uint8_t>(i < 255u ? i : 255u);
                r.got = got[i];
                r.exp = want;
            }
            ++r.mism;
        }
        r.sum = static_cast<uint16_t>(r.sum + got[i]);
    }
    r.count = frames;
}

SpiMode mode_of(uint8_t m) {
    switch (m & 0x03u) {
        case 1: return SpiMode::mode1;
        case 2: return SpiMode::mode2;
        case 3: return SpiMode::mode3;
        default: return SpiMode::mode0;
    }
}

/// The command's polynomial as CRCPOLY wants it: the top bit of a
/// polynomial one bit longer than the frame added, or, where the frame is
/// the class's widest, CRC33_17 (58.5.3).
struct CrcSetting {
    uint32_t poly;
    bool full;
};
constexpr CrcSetting crc_setting(uint16_t poly, uint8_t bits, uint8_t max_bits) {
    if (bits >= max_bits) {
        return {poly, true};
    }
    return {static_cast<uint32_t>(poly) | (1u << bits), false};
}

/// The window on client C: the run the command asked for, then the report.
template <typename C, typename T>
spilink::Report exchange_on(const spilink::Params& a, uint16_t n, bool wide) {
    spilink::Report r{};
    r.flags |= spilink::report_extended;
    const bool crc = (a.spare & spilink::spare_crc) != 0;
    const bool receive_only = (a.spare & spilink::spare_receive_only) != 0;
    const bool answer_only = !receive_only && (a.spare & spilink::spare_answer_only) != 0;
    const bool ready = (a.flags & h5link::flag_ready) != 0;
    const bool under = (a.flags & h5link::flag_underrun) != 0;
    const uint8_t bits = wide ? 16u : 8u;
    const CrcSetting cs = crc_setting(a.aux16, bits, C::Resource::max_bits);
    wait_nss_high(50);
    C6::release();
    RdyPin::release();
    typename C::Config cfg{};
    cfg.mode = mode_of(a.cfg.mode);
    cfg.bits = wide ? SpiDataSize::bits16 : SpiDataSize::bits8;
    cfg.lsb_first = a.cfg.dord != 0;
    cfg.crc = crc;
    cfg.crc_bits = bits;
    cfg.crc_polynomial = cs.poly;
    cfg.crc_full = cs.full;
    cfg.underrun = (a.flags & h5link::flag_repeat) != 0 ? SpiUnderrun::repeat : SpiUnderrun::pattern;
    cfg.underrun_pattern = under ? a.aux16 : 0u;
    cfg.drive_output = !receive_only;
    if ((crc && (receive_only || a.aux16 == 0u)) || !C::init(clock, cfg)) {
        r.flags |= spilink::report_cfg_failed;
        go_dark();
        return r;
    }
    const T* const out = reinterpret_cast<const T*>(x_out);
    T* const in = reinterpret_cast<T*>(x_in);
    const uint32_t spins = spins_for_ms(a.ms);
    const uint32_t t0 = Ticker::millis();
    typename C::Run run{0, C::RunEnd::stalled};
    uint8_t fifo_at_pause = 0;
    bool saw_ovr = false;
    bool saw_udr = false;
    if (ready || under) {
        // The run written over the client's verbs, so it can pause (RDY) or
        // stop answering (the underrun) at a frame the command names.
        const uint16_t answers = under ? (a.aux8 < n ? a.aux8 : n) : n;
        const uint16_t pause_at = ready ? a.aux8 : 0u;
        (void)C::arm(n);
        uint16_t w = 0;
        uint16_t i = 0;
        while (w < answers && C::writable()) {
            C::write(out[w++]);
        }
        uint32_t left = spins;
        while (!C::selected() && --left != 0u) {
        }
        bool closed = false;
        while (i < n && left != 0u) {
            bool idle = true;
            if (const auto v = C::poll()) {
                in[i++] = static_cast<T>(*v);
                idle = false;
                if (pause_at != 0u && i == pause_at) {
                    brio::spin_us<Ruler>(a.aux16);
                    // The frames received and not read, counted without a
                    // ceiling: those the block has clocked (TSIZE less CTSIZE,
                    // read while RDY holds the host, so with no traffic on the
                    // bus - 58.11.6's condition) less those read.
                    const uint16_t clocked = static_cast<uint16_t>(n - C::Resource::remaining());
                    const uint16_t unread = clocked > i ? static_cast<uint16_t>(clocked - i) : uint16_t{0};
                    fifo_at_pause = static_cast<uint8_t>(unread > 255u ? 255u : unread);
                    saw_ovr = saw_ovr || C::overrun();
                }
            }
            if (w < answers && C::writable()) {
                C::write(out[w++]);
                idle = false;
            }
            if (C::ended()) {
                while (i < n) {
                    in[i++] = static_cast<T>(C::read());
                }
                break;
            }
            if (idle) {
                if (!C::selected()) {
                    closed = true;
                    break;
                }
                --left;
            }
        }
        saw_ovr = saw_ovr || C::overrun();
        saw_udr = C::underrun();
        run = {i, i == n ? C::RunEnd::complete : (closed ? C::RunEnd::closed : C::RunEnd::stalled)};
    } else if constexpr (g0_host) {
        const auto once = [&] {
            if (receive_only) {
                return C::receive(std::span<T>(in, n), spins);
            }
            if (answer_only) {
                return C::answer(std::span<const T>(out, n), spins);
            }
            return C::exchange(std::span<const T>(out, n), std::span<T>(in, n), spins);
        };
        run = once();
        // A select that fell and rose with no frame under it: the window
        // armed again, until the command's deadline.
        while (run.end == C::RunEnd::closed && run.count == 0u && Ticker::millis() - t0 < a.ms) {
            wait_nss_high(20);
            run = once();
        }
    } else if (receive_only) {
        run = C::receive(std::span<T>(in, n), spins);
    } else if (answer_only) {
        run = C::answer(std::span<const T>(out, n), spins);
    } else {
        run = C::exchange(std::span<const T>(out, n), std::span<T>(in, n), spins);
    }
    const uint32_t dt = Ticker::millis() - t0;
    wait_nss_high(20);   // the select's close, then the status: CRCE is decided on the last frame
    const uint32_t sr = C::status();
    saw_ovr = saw_ovr || (sr & SpiFlag::overrun) != 0u;
    saw_udr = saw_udr || (sr & SpiFlag::underrun) != 0u;
    r.aux0 = static_cast<uint8_t>(sr);
    r.aux1 = run.count == 0u ? 255u : (dt > 254u ? 254u : static_cast<uint8_t>(dt));
    if (C::selected()) r.aux2 |= 0x01;
    if (run.end == C::RunEnd::closed) r.aux2 |= 0x02;
    if (saw_ovr) r.aux2 |= 0x04;
    if (saw_udr) r.aux2 |= 0x08;
    r.aux3 = fifo_at_pause;
    if constexpr (g0_host) {
        if (crc) {
            r.aux3 = static_cast<uint8_t>(C::Resource::rx_crc());
        }
    }
    if (crc && (sr & SpiFlag::crc_error) != 0u) {
        r.flags |= spilink::report_crcerr;
    }
    if (saw_ovr) {
        r.flags |= spilink::report_bufovf;
    }
    if (answer_only) {
        r.count = run.count;
    } else {
        judge(r, a, run.count > n ? n : run.count, wide);
    }
    if (r.count < a.count) {
        r.flags |= spilink::report_timed_out;
    }
    go_dark();
    return r;
}

spilink::Report run_exchange(const spilink::Params& a) {
    const bool wide = (a.spare & spilink::spare_wide) != 0;
    const uint16_t n = a.count < exchange_cap ? a.count : exchange_cap;
    {
        spilink::Stream out(a.pattern, a.seed_b);
        uint8_t* const o = out_bytes();
        const uint16_t bytes = static_cast<uint16_t>(wide ? 2u * n : n);
        for (uint16_t i = 0; i < bytes; ++i) {
            o[i] = out.next();
        }
        uint8_t* const in = in_bytes();
        for (uint16_t i = 0; i < sizeof x_in; ++i) {
            in[i] = 0;
        }
    }
    if (n == 0u) {
        spilink::Report r{};
        r.flags |= spilink::report_cfg_failed;
        return r;
    }
    const bool ready = (a.flags & h5link::flag_ready) != 0;
    const bool spi6 = (a.flags & h5link::flag_spi6) != 0;
    if (ready) {
        return wide ? exchange_on<C1R, uint16_t>(a, n, wide) : exchange_on<C1R, uint8_t>(a, n, wide);
    }
    if (spi6) {
#if defined(SPI6_BASE)
        return wide ? exchange_on<C6, uint16_t>(a, n, wide) : exchange_on<C6, uint8_t>(a, n, wide);
#else
        spilink::Report r{};
        r.flags |= spilink::report_cfg_failed;   // no SPI6 on this part
        return r;
#endif
    }
    return wide ? exchange_on<C1, uint16_t>(a, n, wide) : exchange_on<C1, uint8_t>(a, n, wide);
}

// ---- the framed window ------------------------------------------------------------------

/// A FRAMED WINDOW (spi_link_h5.hpp, op framed): SPI1, 8-bit frames, one
/// window of `count` frames, the first `aux8` the host's command phase. PA8
/// is read as the host's D/C line at every frame received: frame i is read
/// while frame i + 1 is on the wire, so a command frame but the last reads
/// the command phase's D/C, and the last one races the host's move to the
/// data phase (reported, not judged).
spilink::Report run_framed(const spilink::Params& a) {
    spilink::Report r{};
    r.flags |= spilink::report_extended;
    const uint16_t n = a.count < exchange_cap ? a.count : exchange_cap;
    const uint8_t cmd = a.aux8;
    const bool tail_ones = (a.flags & h5link::framed_tail_ones) != 0;
    uint8_t* const out = out_bytes();
    uint8_t* const in = in_bytes();
    {
        spilink::Stream st(a.pattern, a.seed_b);
        for (uint16_t i = 0; i < n; ++i) {
            out[i] = st.next();
            in[i] = 0;
        }
    }
    wait_nss_high(50);
    C6::release();
    RdyPin::input(PinPull::down);
    if (n == 0u || !C1::init(clock, {.mode = mode_of(a.cfg.mode), .bits = SpiDataSize::bits8,
                                     .lsb_first = a.cfg.dord != 0, .drive_output = true})) {
        r.flags |= spilink::report_cfg_failed;
        RdyPin::release();
        go_dark();
        return r;
    }
    (void)C1::arm(n);
    uint16_t w = 0;
    uint16_t i = 0;
    while (w < n && C1::writable()) {
        C1::write(out[w++]);
    }
    uint32_t left = spins_for_ms(a.ms);
    while (!C1::selected() && --left != 0u) {
    }
    uint8_t cmd_low = 0;      // command frames but the last that read D/C low
    uint16_t data_high = 0;   // data frames that read D/C high
    uint8_t last_cmd = 0xFF;  // the last command frame's D/C read
    bool closed = false;
    const auto note = [&](uint16_t k, bool dc) {
        if (cmd != 0u && k + 1u < cmd) {
            if (!dc) ++cmd_low;
        } else if (cmd != 0u && k + 1u == cmd) {
            last_cmd = dc ? 1u : 0u;
        } else if (dc) {
            ++data_high;
        }
    };
    while (i < n && left != 0u) {
        bool idle = true;
        if (const auto v = C1::poll()) {
            note(i, RdyPin::read());
            in[i++] = static_cast<uint8_t>(*v);
            idle = false;
        }
        if (w < n && C1::writable()) {
            C1::write(out[w++]);
            idle = false;
        }
        if (C1::ended()) {
            while (i < n) {
                note(i, RdyPin::read());
                in[i++] = static_cast<uint8_t>(C1::read());
            }
            break;
        }
        if (idle) {
            if (!C1::selected()) {
                closed = true;
                break;
            }
            --left;
        }
    }
    wait_nss_high(20);
    const uint32_t sr = C1::status();
    for (uint16_t k = 0; k < i; ++k) {
        const uint8_t want = (k >= cmd && tail_ones) ? uint8_t{0xFF} : spilink::pattern_value(a.pattern, a.seed_a, k);
        if (in[k] != want) {
            if (r.mism == 0) {
                r.idx = static_cast<uint8_t>(k < 255u ? k : 255u);
                r.got = in[k];
                r.exp = want;
            }
            ++r.mism;
        }
        r.sum = static_cast<uint16_t>(r.sum + in[k]);
    }
    r.count = i;
    r.aux0 = cmd_low;
    r.aux1 = static_cast<uint8_t>(data_high > 255u ? 255u : data_high);
    if (C1::selected()) r.aux2 |= 0x01;
    if (closed) r.aux2 |= 0x02;
    if ((sr & SpiFlag::overrun) != 0u) r.aux2 |= 0x04;
    if ((sr & SpiFlag::underrun) != 0u) r.aux2 |= 0x08;
    r.aux3 = last_cmd;
    if (r.count < n) {
        r.flags |= spilink::report_timed_out;
    }
    RdyPin::release();
    go_dark();
    return r;
}

// ---- the watcher ----------------------------------------------------------------------

constexpr uint16_t watch_cap = 1200;
uint32_t watch_t[watch_cap];
uint8_t watch_v[watch_cap];

/// THE INSTRUMENT (spi_link_h5.hpp): PA4 and PA5 as inputs with no pull (PA4
/// with its pull-up under watch_nss_pull), every change stamped by the cycle
/// counter. The poll loop's period is measured
/// first and reported: it is the resolution of every figure.
spilink::Report run_watch(const spilink::Params& a) {
    spilink::Report r{};
    C1::release();
    C6::release();
    RdyPin::release();
    NssPin::input((a.flags & h5link::watch_nss_pull) != 0u ? PinPull::up : PinPull::none);
    SckPin::input(PinPull::none);
    constexpr uint32_t nss_bit = 1u << 4;
    constexpr uint32_t sck_bit = 1u << 5;
    constexpr uint32_t both = nss_bit | sck_bit;
    uint16_t n = 0;
    uint32_t last = PortA::in() & both;
    const uint32_t budget = a.ms * (SysClock::hz / 1000u);
    const uint32_t start = CycleCounter::now();
    bool fell = false;
    bool done = false;
    uint32_t turns = 0;   // the loop's own period, its resolution: the turns over the time
    // Masked for the watch, at most `ms`: an interrupt landing in the loop
    // (the tick's) would delay one stamp by its entry, body and exit and
    // shorten or lengthen one interval by that much, past the poll period
    // the report states as the resolution.
    {
        InterruptGuard masked;
        while (!done) {
            ++turns;
            const uint32_t cur = PortA::in() & both;
            const uint32_t t = CycleCounter::now();
            if (cur != last) {
                if (!fell) {
                    if ((cur & nss_bit) == 0u) {
                        fell = true;
                        watch_t[0] = t;
                        watch_v[0] = static_cast<uint8_t>(cur);
                        n = 1;
                    }
                } else {
                    watch_t[n] = t;
                    watch_v[n] = static_cast<uint8_t>(cur);
                    ++n;
                    if ((cur & nss_bit) != 0u && (last & nss_bit) == 0u && n > 2u && (a.flags & h5link::watch_count_pulses) == 0u) {
                        // The select rose: the end, unless the caller asked to
                        // count the pulses inside (flags bit 0) - then the end
                        // is the deadline or the buffer.
                        done = true;
                    }
                    if (n == watch_cap) {
                        done = true;
                    }
                }
                last = cur;
            }
            if (t - start > budget) {
                r.flags |= spilink::report_timed_out;
                done = true;
            }
        }
        {
            const uint32_t period = (CycleCounter::now() - start + turns - 1u) / turns;
            r.got = static_cast<uint8_t>(period > 255u ? 255u : period);
        }
    }
    // The figures, from the stamps.
    uint16_t edges = 0;
    uint32_t first_sck = 0;
    uint32_t last_sck = 0;
    uint32_t prev_sck = 0;
    uint32_t last_width = 0;
    uint32_t min_gap = 0xFFFF'FFFFu;
    uint32_t max_gap = 0;
    uint16_t nss_rises = 0;
    uint32_t last_fall = watch_t[0];   // the select's last fall before the first SCK edge
    uint8_t falls_before = 1;
    const uint16_t per_frame = static_cast<uint16_t>(2u * (a.aux8 != 0u ? a.aux8 : 8u));
    uint32_t halves[64] = {};
    uint8_t halves_n = 0;
    uint32_t in_sum = 0;    // every interval inside a frame, summed (watch_span)
    uint32_t in_n = 0;
    uint32_t min_half = 0xFFFF'FFFFu;   // the shortest interval inside any frame
    for (uint16_t i = 1; i < n; ++i) {
        const uint8_t d = static_cast<uint8_t>(watch_v[i] ^ watch_v[i - 1]);
        if ((d & sck_bit) != 0u) {
            const uint32_t t = watch_t[i];
            if (edges == 0u) {
                first_sck = t;
            } else {
                const uint32_t dt = t - prev_sck;
                if (edges % per_frame == 0u) {
                    if (dt < min_gap) min_gap = dt;
                    if (dt > max_gap) max_gap = dt;
                } else {
                    if (dt < min_half) min_half = dt;
                    if (halves_n < 64u) {
                        halves[halves_n++] = dt;
                    }
                    in_sum += dt;
                    ++in_n;
                }
                last_width = dt;
            }
            prev_sck = t;
            last_sck = t;
            ++edges;
        }
        if ((d & nss_bit) != 0u && (watch_v[i] & nss_bit) != 0u && edges != 0u && i + 1u < n) {
            ++nss_rises;
        }
        if ((d & nss_bit) != 0u && (watch_v[i] & nss_bit) == 0u && edges == 0u) {
            last_fall = watch_t[i];
            if (falls_before < 255u) {
                ++falls_before;
            }
        }
    }
    (void)last_sck;
    // The median half period inside the frames: a sort of at most 64 values.
    for (uint8_t i = 1; i < halves_n; ++i) {
        for (uint8_t j = i; j > 0 && halves[j - 1] > halves[j]; --j) {
            const uint32_t x = halves[j];
            halves[j] = halves[j - 1];
            halves[j - 1] = x;
        }
    }
    const uint32_t median = halves_n != 0u ? halves[halves_n / 2u] : 0u;
    const uint32_t lead = edges != 0u ? first_sck - last_fall : 0u;
    if (falls_before > 1u) {
        r.flags |= 0x80u;   // the select fell more than once before the first edge (spi_link_h5.hpp)
    }
    r.count = edges;
    r.sum = static_cast<uint16_t>(lead > 0xFFFFu ? 0xFFFFu : lead);
    r.mism = static_cast<uint16_t>(min_gap > 0xFFFFu ? 0xFFFFu : min_gap);
    r.aux0 = static_cast<uint8_t>(max_gap > 0xFFFFu ? 0xFFu : max_gap);
    r.aux1 = static_cast<uint8_t>(max_gap > 0xFFFFu ? 0xFFu : (max_gap >> 8));
    r.idx = static_cast<uint8_t>(nss_rises > 255u ? 255u : nss_rises);
    // aux2: the last SCK pulse, or with flags bit 1 the shortest pulse inside
    // any frame (a truncation anywhere in the window, a phase boundary too).
    const uint32_t width = (a.flags & h5link::watch_shortest) != 0u ? (min_half == 0xFFFF'FFFFu ? 0u : min_half)
                                                                    : last_width;
    r.aux2 = static_cast<uint8_t>(width / 4u > 255u ? 255u : width / 4u);
    r.aux3 = static_cast<uint8_t>(median / 4u > 255u ? 255u : median / 4u);
    if ((a.flags & h5link::watch_span) != 0u) {
        r.sum = static_cast<uint16_t>(in_sum & 0xFFFFu);
        r.mism = static_cast<uint16_t>(in_sum >> 16);
        r.aux0 = static_cast<uint8_t>(in_n & 0xFFu);
        r.aux1 = static_cast<uint8_t>(in_n >> 8);
    }
    // exp: from the select's first fall to its last fall before the clock, in
    // 64-cycle units (0 without a glitch): where an extra fall came from.
    const uint32_t early = (last_fall - watch_t[0]) / 64u;
    r.exp = static_cast<uint8_t>(early > 255u ? 255u : early);
    go_dark();
    return r;
}

// ---- the command handler ----------------------------------------------------------

// ---- the roles inverted, for an STM32G0 host ----------------------------------------

/// SPI1 as a HOST on the link's data pads, the select PA4 a GPIO the burst
/// holds: the STM32G0 suite's host_burst (spi_link.hpp). Its kernel is the
/// HSI at 32 MHz, the host's default (stm32h5/spi.hpp).
constexpr SpiPins host_pins{
    .sck = {'A', 5, PinFunction::af5},
    .miso = {'A', 6, PinFunction::af5},
    .mosi = {'A', 7, PinFunction::af5},
};
using BurstHost = SpiHost<1, host_pins>;
uint8_t burst_tx[1];
uint8_t burst_rx[1];

/// THE ROLES INVERT (spi_link.hpp, host_burst): the ack served, both boards
/// count the same lead-in milliseconds, then this end clocks `count` frames
/// of the seed_a stream one polled request each, spilink::gap_us apart, the
/// select low for the whole burst, and judges what comes back against the
/// seed_b stream. aux16 divides the host's kernel clock: the rate the BR
/// code gives at most that (aux1 reports the division / 4). The mode is
/// primed before the select falls (SpiHost::prime()).
spilink::Report run_host_burst(const spilink::Params& a) {
    spilink::Report r{};
    C1::release();
    NssPin::output(true);
    const uint32_t lead = a.aux8 != 0u ? a.aux8 : 20u;
    const uint32_t t0 = Ticker::millis();
    brio::spin_us<Ruler>(lead * 1000u);
    uint16_t div = a.aux16 != 0u ? a.aux16 : spilink::command_division;
    if (div < 2u) {
        div = 2u;
    }
    if (!BurstHost::init(clock)) {
        r.flags |= spilink::report_cfg_failed;
        NssPin::input(PinPull::up);
        return r;
    }
    const auto code = BurstHost::clock_for(BurstHost::reference_hz() / div);
    if (!code) {
        r.flags |= spilink::report_cfg_failed;
        BurstHost::release();
        NssPin::input(PinPull::up);
        return r;
    }
    const SpiClock rate = *code;
    r.aux1 = static_cast<uint8_t>(BurstHost::reference_hz() / BurstHost::sck_hz(rate) / 4u);
    BurstHost::bit_order(a.cfg.dord != 0);
    BurstHost::prime(mode_of(a.cfg.mode), rate);
    brio::spin_us<Ruler>(200);
    spilink::Stream out(a.pattern, a.seed_a);
    spilink::Stream want(a.pattern, a.seed_b);
    NssPin::clear();
    brio::spin_us<Ruler>(spilink::gap_us);
    while (r.count < a.count && Ticker::millis() - t0 < lead + a.ms) {
        burst_tx[0] = out.next();
        burst_rx[0] = 0;
        BurstHost::Request req{};
        req.tx = lend<Lease::reply>(static_cast<const uint8_t*>(burst_tx));
        req.rx = lend<Lease::reply>(burst_rx);
        req.len = 1;
        req.clock = rate;
        req.mode = mode_of(a.cfg.mode);
        req.engine = SpiEngine::polled;
        if (!BurstHost::start(req)) {
            break;   // a polled request completes inside start()
        }
        const uint8_t w = want.next();
        if (burst_rx[0] != w) {
            if (r.mism == 0u) {
                r.idx = static_cast<uint8_t>(r.count < 255u ? r.count : 255u);
                r.got = burst_rx[0];
                r.exp = w;
            }
            ++r.mism;
        }
        r.sum = static_cast<uint16_t>(r.sum + burst_rx[0]);
        ++r.count;
        brio::spin_us<Ruler>(spilink::gap_us);
    }
    NssPin::set();
    r.aux0 = static_cast<uint8_t>(BurstHost::status());
    if (r.count < a.count) {
        r.flags |= spilink::report_timed_out;
    }
    BurstHost::release();
    NssPin::input(PinPull::up);
    return r;
}

char label8[9] = {};

void handle(const spilink::Frame& f) {
    const Op op = f.op;
    ++commands;
    engaged_until = Ticker::millis() + spilink::engage_ms;
    if (trace) {
        print(console, "  [cmd op=", hex(spilink::byte_of(op)), " len=", f.len, "]", crlf);
    }
    if (op == Op::ping) {
        ack(op, f.sum, true);
        return;
    }
    if (op == Op::ident) {
        ack(op, f.sum, true);
        spilink::Ident d{};
        for (uint8_t i = 0; i < 8; ++i) {
            d.label[i] = label8[i];
        }
        d.xtal = 1;
        d.sanity = spilink::ident_sanity;
        d.version = firmware_version;
        uint8_t p[spilink::ident_size];
        spilink::put_ident(p, d);
        answer(Op::ident_data, p, spilink::ident_size);
        return;
    }
    if (op == Op::report) {
        ack(op, f.sum, true);
        uint8_t p[spilink::report_size];
        spilink::put_report(p, last_report);
        answer(Op::report_data, p, spilink::report_size);
        return;
    }
    if (f.len < spilink::params_size) {
        ack(op, f.sum, false);
        ++naks;
        return;
    }
    ack(op, f.sum, true);
    ++actions;
    const spilink::Params a = spilink::get_params(f.data);
    const uint32_t started = Ticker::millis();
    spilink::Report r{};
    if (op == Op::exchange) {
        r = run_exchange(a);
    } else if (op == h5link::watch) {
        r = run_watch(a);
    } else if (op == h5link::framed) {
        r = run_framed(a);
    } else {
        bool served = false;
        if constexpr (g0_host) {
            if (op == Op::host_burst) {
                r = run_host_burst(a);
                served = true;
            }
        }
        if (!served) {
            r.flags |= spilink::report_cfg_failed;   // the header: not asked of this peer
        }
    }
    if ((r.flags & spilink::report_cfg_failed) == 0) {
        r.flags |= spilink::report_ran;
    }
    const uint32_t took = Ticker::millis() - started;
    r.ms = took > 255u ? 255u : static_cast<uint8_t>(took);
    r.op = spilink::byte_of(op);
    last_report = r;
    engaged_until = Ticker::millis() + spilink::engage_ms;
    go_dark();
}

void help() { print(console, "spi_peer: ? help | i status | 0 back to the dark client | 3 trace", crlf); }

void status() {
    print(console, "  client SPI1 AF5, NSS pad ", NssPin::read() ? "high" : "LOW", ", SR=",
          hex(Spi<1>::status()), crlf);
    print(console, "  commands=", commands, " actions=", actions, " naks=", naks, " served=", serves,
          " overruns=", overruns, engaged() ? "  (ENGAGED)" : "  (dark, mute)", crlf);
    print(console, "  last report: op=", hex(last_report.op), " count=", last_report.count,
          " mism=", last_report.mism, " sum=", hex(last_report.sum), " flags=", hex(last_report.flags),
          " idx=", last_report.idx, " got=", hex(last_report.got), " exp=", hex(last_report.exp), crlf);
    print(console, "               aux=", hex(last_report.aux0), " ", hex(last_report.aux1), " ",
          hex(last_report.aux2), " ", hex(last_report.aux3), " ms=", last_report.ms, crlf);
}

}  // namespace

extern "C" void SysTick_Handler() { brio::Ticker::tick(); }
extern "C" void USART1_IRQHandler() { (void)Console::isr(); }

int main() {
    const bool clock_ok = SysClock::init();
    const bool console_ok = Console::init(clock, 115200);
    const bool tick_ok = brio::Ticker::init(clock);
    (void)brio::CycleCounter::init();
    brio::enable_interrupts();

    const uint32_t w0 = brio::DeviceUid::read().word[0];
    for (uint8_t i = 0; i < 8; ++i) {
        const uint8_t nib = static_cast<uint8_t>((w0 >> (28u - 4u * i)) & 0xFu);
        label8[i] = static_cast<char>(nib < 10 ? '0' + nib : 'a' + nib - 10);
    }
    NssPin::input(PinPull::up);

    print(console, crlf, "spi_peer - SPI instrument client (STM32H5 board ", label8, ", fw ",
          hex(firmware_version), ")", crlf);
#if defined(SPI6_BASE)
    print(console, "client SPI1 AF5 (SPI6 AF8 on request): NSS PA4 (pulled up), SCK PA5, MISO PA6, MOSI PA7, "
                   "RDY PA8 on request; command mode = SPI mode 0, MSb first",
          crlf);
#else
    print(console, "client SPI1 AF5 (no SPI6 on this part): NSS PA4 (pulled up), SCK PA5, MISO PA6, MOSI PA7, "
                   "RDY PA8 on request; command mode = SPI mode 0, MSb first",
          crlf);
#endif
    print(console, "boot: clk=", clock_ok ? "PLL 250 MHz" : "FAILED", " tick=", tick_ok ? "SysTick" : "FAILED",
          " console=", console_ok ? "USART1" : "FAILED", crlf);
    go_dark();
    last_byte_ms = Ticker::millis();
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
                    engaged_until = 0;
                    go_dark();
                    print(console, "  dark client restored, engagement dropped", crlf);
                } else if (c == '3') {
                    trace = !trace;
                    print(console, trace ? "  trace on" : "  trace off", crlf);
                } else {
                    print(console, "? for help", crlf);
                }
                print(console, "> ");
            }
        }
        if (decoder.partial() && Ticker::millis() - last_byte_ms > 100u) {
            decoder.reset();
        }
        const auto v = C1::poll();
        if (!v) {
            // THE LISTENER HEARS NOTHING ONCE IT HAS OVERRUN: "the newly
            // received value is discarded and all data transmitted
            // subsequently are lost" until OVRC or SPE low (RM0481 58.5.2,
            // 58.11.6). The far suite's single-board letters clock this wire
            // at rates no polled listener keeps up with, so the overrun is
            // met here, once the frames received before it are read and
            // decoded, and the window opened again: the next command finds a
            // client that hears.
            if (C1::overrun()) {
                ++overruns;
                go_dark();
            }
            continue;
        }
        last_byte_ms = Ticker::millis();
        switch (decoder.feed(static_cast<uint8_t>(*v))) {
            case spilink::Decoder::Result::frame:
                if (spilink::is_command(decoder.frame().op) || h5link::is_command(decoder.frame().op)) {
                    handle(decoder.frame());
                }
                break;
            case spilink::Decoder::Result::bad_checksum:
                if ((spilink::is_command(decoder.pending_op()) || h5link::is_command(decoder.pending_op())) &&
                    engaged()) {
                    ack(decoder.pending_op(), decoder.frame().sum, false);
                    ++naks;
                }
                break;
            default: break;
        }
    }
}
