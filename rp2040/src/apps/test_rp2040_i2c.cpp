// test_rp2040_i2c - the reference bench suite for the RP2040's I2C
// (rp2040/i2c.hpp over datasheet 4.3, the Synopsys DW_apb_i2c): the block
// wireless, then the host and the client on a wire to a SECOND CHIP - every
// tenure shape, the vocabulary produced on the wire, the three speeds
// measured, the DMA engines, util/i2c_bus.hpp's arbiter with its timed
// bus, the stuck bus, arbitration between two hosts, and this board as the
// far host's client.
//
// A test_<target>_<subject> suite is a menu of single-letter tests over
// the console, judged by brio's "ALL: N pass, M fail" grammar
// (util/testbench.hpp). It is a REFERENCE test.
//
// THE WIRE IS THE DESK PARTNER'S: I2C1 on GP2 (SDA) / GP3 (SCL), each line
// with 1.5 kOhm to THIS board's 3V3, to the WeAct RP2350B's I2C0 on
// GP36/GP37 (docs/boards/weact-rp2040.md). That board runs `twi_peer`
// (rp2350/src/apps/twi_peer.cpp, on either half), commanded IN BAND over
// the bus under test through avrxt/src/apps/twi_link.hpp; the letters are
// the ones both Raspberry Pi suites share, rp_i2c_pair.hpp beside this
// file, whose header states what they ask of a suite. No letter here
// drives a link pad but the I2C's two.
//
// THE RULER IS THE SYSTEM TIMER (rp2040/timer.hpp), one microsecond; the
// unstick's half bit is paced by SysTick's delay (rp2040/delay.hpp), which
// the ticker starts.
//
// What is exercised, letter by letter:
//   a  the block, WIRELESS: table 279 as the driver states it, the
//      timing arithmetic (the three speeds at 125 MHz, table 450's
//      floors reproduced), the reset state, the FIFO depths the block
//      reports, the refusals, the enable and the disable through
//      IC_ENABLE_STATUS
//   b  THE SCAN: every address 0x08..0x77 probed, the peer's 0x6B alone
//      answering, nobody-home as i2c_nack_addr at the address's NACK
//   c  THE PEER: ident (kind 0x09, on its crystal), thirty command round
//      trips, ten at each speed
//   d  the tenure shapes against the peer: write, read, write-then-read
//      with the repeated START counted from the far end, the probe, reads
//      across the peer's refills, a 200-byte write through the pump
//   e  the vocabulary: nack_addr from a deaf client, 0x7A, the general
//      call and `dma` on the engineless host refused inside start() with
//      nothing on the wire, nack_data at the first and at the third data
//      byte, the client's stretch priced on a read and absent on a write
//   f  THE THREE SPEEDS byte-exact both ways and MEASURED on the ruler
//   g  THE DMA ENGINES (channels 4 and 5), every request naming its
//      engine: a 64-byte read timed, a write-then-read, reads of one and
//      two bytes on the receive engine, writes under `dma` on the pump,
//      `interrupt` at 64 bytes touching no channel, the fault path, the
//      bursts, and a data NACK with the read half's engines launched
//   r  A RELEASED REQUESTER, THE SAME OWNER AGAIN: the host released with its DMA
//      enables set, initialized again, no request standing and one engined read
//      exact - and the control with no reset, the channel moving at once
//   h  THE KERNEL: I2cBus over I2cHost, the NACK in its place, the
//      rejection, both votes, and THE TIMED BUS - the peer holding SCL -
//      answered by the arbiter's per-bus timeout
//   i  THE STUCK BUS: the peer holding SDA, unstick() counting the clocks
//      until it lets go, then a line nine clocks cannot free, a request into
//      it answered i2c_line_held inside start()
//   k  ARBITRATION on the wire, both directions, and an engined read
//      losing it - the two hosts started after one STOP, never inside the
//      window, this board's start() swept across the peer's lag in loop turns
//      (coarse, then fine) so every run meets the race; the crossing, the
//      collisions and their lags printed
//   l  THE ROLES INVERT: this board's client written to and read from by
//      the peer's host, and a general call commanded of that host refused
//      there, nothing reaching this client
//   u  A READ'S CHANNEL BEHIND THE STOP, under load: reads of 1 to 255 at the three
//      speeds under HIGH_PRIORITY byte copies in SRAM, across the bridge and out of
//      the uncached flash, core 1 too; the channel's state in the vector's first
//      loads, every cell at the reply and a millisecond later, the lag polled
//   s  THE SAME STAGED: the entry made to find the channel counting, a byte nobody
//      has, and a request left over a stopped channel
//   x  (outside z) the hand-made window traced: what the block reports of
//      a START and a STOP it did not make, and a tenure written inside it
//
// THE TWO KEYS (util/testbench.hpp, "A second set"): `z` runs letter a,
// the block alone, whatever image the far board runs; `w` runs the
// two-board letters (b to s, every one but a) with that board on
// `twi_peer`. Each letter of `w` proves its peer first - a ping on the
// command address 0x6B, which twi_peer alone acknowledges with an ack
// frame (rp_i2c_pair.hpp's peer_answers()) - and fails on "no peer
// answered" without it.
//
// build: boards = pico,weact2040
// build: monitor_speed = 115200

#include <stdint.h>

#include <variant>

#include "kernel/event_queue.hpp"
#include "kernel/fsm.hpp"
#include "kernel/post.hpp"
#include "kernel/tenuto.hpp"
#include "kernel/time.hpp"
#include "kernel/time_event.hpp"
#include "rp2040/clock.hpp"
#include "rp2040/dma.hpp"
#include "rp2040/flash.hpp"
#include "rp2040/i2c.hpp"
#include "rp2040/multicore.hpp"
#include "rp2040/nvic.hpp"
#include "rp2040/pin.hpp"
#include "rp2040/platform.hpp"
#include "rp2040/ticker.hpp"
#include "rp2040/timer.hpp"
#include "rp2040/uart.hpp"
#include "util/i2c_bus.hpp"
#include "util/power.hpp"
#include "util/print.hpp"
#include "util/test_wait.hpp"
#include "util/testbench.hpp"

// THE PROTOCOL HEADER IS SHARED, NOT COPIED: one file for every board
// that speaks it.
#include "../../../avrxt/src/apps/twi_link.hpp"

namespace {

using namespace brio;

using SysClock = Clock<ClockSource::pll, 125'000'000>;
constexpr SysClock clock;
using P = Rp2040Platform<>;

constexpr UartPins console_pins{
    .tx = {0, PinFunction::uart},
    .rx = {1, PinFunction::uart},
};
using Serial = Uart<0, console_pins>;
constexpr Serial serial;

TwoKeyTestBench<Serial, 'w', 16> bench;

/// The ruler every wait and span here is read on (util/test_wait.hpp):
/// the system timer's microsecond count (rp2040/timer.hpp): one bus read,
/// legal in any context, which a clk_sys change does not move.
struct Ruler {
    static uint32_t now() { return Timer::now_low(); }
    static constexpr uint32_t hz() { return 1'000'000u; }
};
static_assert(brio::CycleRuler<Ruler>);
/// Every line of the XIP cache dropped: letter g's cold read.
void xip_empty() { Xip::flush(); }

// I2C1 on the pair's wires: GP3 (SCL), GP2 (SDA).
constexpr I2cPins link_pins{.scl = 3, .sda = 2};
using Host = I2cHost<1, link_pins>;
using DmaTx = DmaTxEngine<4, uint16_t>;
using DmaRx = DmaRxEngine<5>;
// The suite's RAM image (test_rp2040_i2c_ram.cpp) places the engined host and the two vectors in
// SRAM, the one way a vector comes before a copy of the flash lets it: letter u's question.
#if defined(I2C_SUITE_IN_RAM)
using DmaHot = InRam;
#define I2C_SUITE_VECTOR [[gnu::section(".fast_text"), gnu::flatten]]
#else
using DmaHot = InFlash;
#define I2C_SUITE_VECTOR
#endif
using DmaHost = I2cHost<1, link_pins, DmaTx, DmaRx, DmaHot>;
using Client = I2cClient<1, link_pins>;
using Raw = DwApbI2c<1>;
using SdaPin = Pin<2>;
using SclPin = Pin<3>;
constexpr uint8_t partner_kind = twilink::peer_rp2350;
constexpr const char* partner_text = "the WeAct RP2350B";

/// Letters u and s: clk_sys cycles, SysTick's position composed with the tick count.
uint32_t late_cycles() { return Ticker::cycles(); }
void late_line(bool on) {
    if (on) {
        Nvic::enable(Raw::irq());
    } else {
        Nvic::disable(Raw::irq());
    }
}
const uint8_t* late_flash(uint8_t i) {
    return reinterpret_cast<const uint8_t*>(static_cast<uintptr_t>(xip_nocache_noalloc_base + 0x8000u * i));
}

// THE TWO-BOARD LETTERS, over the names above.
/// Letter k's collision bands below the crossing, in loop turns, measured on
/// this board against the RP2350A's twi_peer over seven runs: aiming high
/// 2828..2832 for a crossing at 2880 (48..52 below), aiming low 2768..2770
/// (110..112), the engined read 2694..2712 for a crossing at 2752 (40..58,
/// its centre 49) - rp_i2c_pair.hpp's seek starts there.
constexpr uint32_t race_band_high = 50;
constexpr uint32_t race_band_low = 111;
constexpr uint32_t race_band_dma = 49;

#include "rp_i2c_pair.hpp"

// =============================================================================
// a - the block, wireless
// =============================================================================
void ta_block() {
    bench.verdict("table 279 as the driver states it: I2C0 SDA on 0/4/../28 and SCL on 1/5/../29, I2C1 "
                  "SDA on 2/6/../26 and SCL on 3/7/../27",
                  i2c_sda_pin(0, 0) && i2c_sda_pin(0, 28) && i2c_scl_pin(0, 1) && i2c_scl_pin(0, 29) &&
                      i2c_sda_pin(1, 2) && i2c_sda_pin(1, 26) && i2c_scl_pin(1, 3) && i2c_scl_pin(1, 27) &&
                      !i2c_sda_pin(0, 2) && !i2c_scl_pin(1, 13) && !i2c_sda_pin(1, 30) &&
                      !i2c_pins_valid(0, {.scl = 12, .sda = 13}));
    for (uint8_t s = 0; s < i2c_speed_count; ++s) {
        const auto sp = static_cast<I2cSpeed>(s);
        const auto t = i2c_timing_for(SysClock::hz, sp);
        print(serial, "  ", i2c_speed_hz(sp) / 1000u, " kHz at ", SysClock::hz / 1'000'000u, " MHz: HCNT ",
              t ? t->hcnt : 0u, " LCNT ", t ? t->lcnt : 0u, " SPKLEN ", t ? t->spklen : 0u, " hold ",
              t ? t->sda_tx_hold : 0u, " setup ", t ? t->sda_setup : 0u, " -> ",
              t ? i2c_scl_hz(SysClock::hz, *t) : 0u, " Hz on an ideal wire", crlf);
    }
    bench.verdict("the timing arithmetic: the three speeds solved at 125 MHz produce their asked rate on "
                  "an ideal wire (the SPKLEN + 8 cycles the block adds subtracted from the counts)",
                  i2c_scl_hz(SysClock::hz, *i2c_timing_for(SysClock::hz, I2cSpeed::standard_100k)) == 100'000u &&
                      i2c_scl_hz(SysClock::hz, *i2c_timing_for(SysClock::hz, I2cSpeed::fast_400k)) >= 399'000u &&
                      i2c_scl_hz(SysClock::hz, *i2c_timing_for(SysClock::hz, I2cSpeed::fast_plus_1m)) == 1'000'000u);
    bench.verdict("table 450's floors reproduced: fast mode at 12 MHz is (LCNT 15, HCNT 6), standard at 2.7 "
                  "MHz is (12, 6), fast-mode-plus needs 32 MHz, a hertz below each is refused",
                  i2c_timing_for(12'000'000u, I2cSpeed::fast_400k)->lcnt == 15u &&
                      i2c_timing_for(12'000'000u, I2cSpeed::fast_400k)->hcnt == 6u &&
                      i2c_timing_for(2'700'000u, I2cSpeed::standard_100k)->lcnt == 12u &&
                      !i2c_timing_for(11'999'999u, I2cSpeed::fast_400k).has_value() &&
                      !i2c_timing_for(31'999'999u, I2cSpeed::fast_plus_1m).has_value() &&
                      i2c_timing_for(32'000'000u, I2cSpeed::fast_plus_1m).has_value());
    using S = DwApbI2c<0>;
    const bool reset_ok = S::reset();
    const uint32_t con = S::con();
    print(serial, "  I2C0 after reset: IC_CON=", hex(con), " SPKLEN=", S::timing(I2cSpeed::fast_400k).spklen,
          " SDA_HOLD=", S::timing(I2cSpeed::fast_400k).sda_tx_hold, " enabled=", S::enabled(), " status=", hex(S::flags()),
          " IC_COMP_PARAM_1=", hex(S::regs().IC_COMP_PARAM_1), crlf);
    bench.verdict("the block's reset state: a host with its client half disabled, fast speed code, "
                  "restarts enabled (IC_CON 0x65), the spike filter at 7, the hold at 1, disabled, both "
                  "FIFOs empty - and the component parameter register reading zero, as 4.3.17 says",
                  reset_ok && con == 0x65u && S::timing(I2cSpeed::fast_400k).spklen == 7u &&
                      S::timing(I2cSpeed::fast_400k).sda_tx_hold == 1u && !S::enabled() && S::tx_empty() &&
                      !S::rx_not_empty() && S::regs().IC_COMP_PARAM_1 == 0u);
    // The transmit FIFO's depth, measured: entries queued under
    // TX_CMD_BLOCK until the FIFO says full, then flushed by a disable.
    S::enable();
    S::command_block(true);
    uint8_t depth = 0;
    while (S::tx_not_full() && depth < 64u) {
        S::push(i2c_write_entry(depth));
        ++depth;
    }
    const uint8_t counted = S::tx_count();
    const bool over = (S::raw_pending() & I2cInterrupt::tx_over) == 0u;
    S::push(i2c_write_entry(0xFF));   // one too many
    const bool over_now = (S::raw_pending() & I2cInterrupt::tx_over) != 0u;
    (void)S::disable();
    S::command_block(false);
    S::clear_all();
    print(serial, "  the transmit FIFO under TX_CMD_BLOCK: full after ", depth, " entries (TXFLR ", counted, "), TX_OVER ",
          over_now ? "raised" : "NOT raised", " on the next; after the disable TXFLR ", S::tx_count(), crlf);
    bench.verdict("the transmit FIFO is sixteen deep (4.3.1), measured under TX_CMD_BLOCK: full at sixteen, "
                  "TX_OVER on the seventeenth, flushed by the disable",
                  depth == 16u && counted == 16u && over && over_now && S::tx_count() == 0u);
    const bool cfg = S::configure({.speed = I2cSpeed::fast_plus_1m}) &&
                     S::timing(*i2c_timing_for(SysClock::hz, I2cSpeed::fast_plus_1m)) && S::target(0x42);
    const I2cTiming back = S::timing(I2cSpeed::fast_plus_1m);
    bench.verdict("a configuration, a timing and a target are taken with the block disabled and read back",
                  cfg && back.hcnt == 36u && back.lcnt == 74u && S::target() == 0x42u &&
                      (S::con() & I2C_IC_CON_SPEED_BITS) == (2u << I2C_IC_CON_SPEED_LSB));
    S::enable();
    const bool running = S::running();
    const bool refused = !S::configure({}) && !S::timing(back) && !S::target(0x10) && !S::own_address(0x11);
    (void)S::target(0x10);   // ignored by the hardware too
    bench.verdict("enabled: IC_ENABLE_STATUS reports it, and the configuration, the timing, the target "
                  "and the own address are refused",
                  running && refused && S::target() == 0x42u);
    const uint32_t t0 = Ruler::now();
    const bool off = S::disable();
    const uint32_t took = Ruler::now() - t0;
    print(serial, "  disable on an idle bus: ", off ? "reported" : "NOT reported", " in ", took, " us", crlf);
    bench.verdict("the disable of an idle block is reported by IC_ENABLE_STATUS within a few microseconds",
                  off && took < 20u);
    S::hold();
}

void banner() {
    print(serial, crlf, "test_rp2040_i2c - the RP2040 I2C (datasheet 4.3, DW_apb_i2c): the block wireless, then "
          "I2C1 on GP3/GP2 against the RP2350B's twi_peer; clk_sys=", SysClock::hz, " Hz", crlf);
    bench.menu();
}

}  // namespace

// ---- target glue ------------------------------------------------------------
extern "C" void isr_uart0() { (void)Serial::isr(); }
extern "C" void isr_systick() { brio::Ticker::tick(); }
extern "C" I2C_SUITE_VECTOR void isr_i2c1() { pair_i2c_isr(); }
extern "C" I2C_SUITE_VECTOR void isr_dma_0() { pair_dma_isr(); }

int main() {
    const bool clock_ok = SysClock::init();
    const bool timer_ok = brio::Timer::init(clock);
    const bool serial_ok = Serial::init(clock, 115200);
    const bool tick_ok = brio::Ticker::init(clock);
    const bool dma_ok = brio::Dma::init();
    brio::enable_interrupts();

    bench.peer_proof(peer_answers, peer_wire);

    bench.letter('a', "the block, wireless", ta_block);
    bench.second_letter('b', "the scan", tb_scan);
    bench.second_letter('c', "the peer: ident and the command channel", tc_peer);
    bench.second_letter('d', "the tenure shapes", td_shapes);
    bench.second_letter('e', "the vocabulary on the wire, the stretch priced", te_vocabulary);
    bench.second_letter('f', "the three speeds, measured", tf_speeds);
    bench.second_letter('g', "the DMA engines", tg_dma);
    bench.second_letter('r', "a released requester: the same owner initialized again", tr_released_requester);
    bench.second_letter('h', "the kernel: I2cBus over I2cHost, the timed bus", th_kernel);
    bench.second_letter('i', "the stuck bus", ti_unstick);
    bench.second_letter('k', "arbitration on the wire", tk_arbitration);
    bench.second_letter('l', "the roles invert: this board as the peer's client", tl_roles);
    bench.second_letter('m', "the client's edges: the overrun, the disable inside a tenure", tm_client_edges);
    bench.second_letter('u', "a read's channel behind the STOP, under load", tu_late_load);
    bench.second_letter('s', "a read's channel behind the STOP, staged", ts_late_stage);
    bench.letter('x', "the hand-made window, traced (outside z)", tx_window, false);

    if (serial_ok) {
        brio::print(serial, brio::crlf, "boot: clk=", clock_ok ? "PLL125" : "FAILED", " timer=", timer_ok ? "1us" : "FAILED",
                    " tick=", tick_ok ? "SysTick" : "FAILED",
                    " dma=", dma_ok ? "released" : "FAILED", brio::crlf);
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
        brio::print(serial, static_cast<char>(c), brio::crlf);
        if (c == '?') {
            banner();
        } else {
            bench.handle(static_cast<char>(c));   // a key it does not hold answered by the bench
        }
        bench.prompt();
    }
}
