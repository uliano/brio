// test_stm32h5_spi - the reference bench suite for the STM32H5's SPI
// (stm32h5/spi.hpp, RM0481 ch. 58): the resource, the host polled and on
// the GPDMA's engines, the client - the last through the STM32H5
// `spi_peer` on the other board of the pair.
//
// A test_<target>_<subject> suite is a menu of single-letter tests over the
// console, judged by brio's "ALL: N pass, M fail" grammar
// (util/testbench.hpp). Two sets: `z` runs the letters one board judges
// alone, `y` the letters that need the peer.
//
// THE SINGLE-BOARD LETTERS run on pads no wire reaches: SPI1 (AF5) and
// SPI6 (AF8) on PB3 (SCK), PB4 (MISO), PB5 (MOSI), the select a GPIO on
// PB0, the hardware NSS on PA15 (SPI1's AF5, SPI6's AF7) - the JTAG pads
// the SWD probe does not use (PB3 is also TRACESWO: a probe that takes the
// trace output would collide with these letters; the bench's does not).
// The receive side reads MISO's own pull: all ones under the pull-up, all
// zeros under the pull-down. They never touch the link's pads (the pair's
// rule for single-board letters). Letter c also runs SPI2 on PB13..PB15
// (AF5) and, on the LQFP100, SPI4 on PE12..PE14 (AF5), pads no wire reaches
// either; SPI5 has no SCK pad on either package.
//
// THE STM32H523 has SPI1 to SPI4 alone (DS14540), and its one instance of
// the 16-bit class, SPI4, reaches no pad these letters may take: its SCK is
// PA0 (the board's key), its MISO PB7 and its MOSI PA8 (the pair's I2C and
// RDY wires; DS14540 tables 14 and 15). Letter a reads SPI4's registers,
// which needs no pad; every SPI6 leg of the other letters is compiled out
// with a printed line, and the hosts there are SPI1, SPI2 and SPI3.
//
// THE PEER LETTERS run on the pair's straight wires PA4 (the select, a
// GPIO here), PA5 (SCK), PA6 (MISO), PA7 (MOSI) and PA8 (SPI1's RDY, or a
// D/C line the host drives as a GPIO in letter v), with
// the other board running `spi_peer` (spi_link.hpp and spi_link_h5.hpp):
// this board hosts on SPI1 or SPI6, the peer serves on SPI1 or SPI6, so
// both classes of table 645 serve both roles. The roles swap by flashing
// the two images the other way round.
//
// THE PEER THE `y` SET NEEDS is the pair's partner
// (stm32h5pair::peer_kind, `partner` below) on `spi_peer`. An STM32H5 peer,
// for every leg an STM32H562 one: letter p judges its ident, and the
// letters past it speak spi_link_h5.hpp's additions. On an STM32H523 build
// with an STM32H5 partner letter q asks the peer's SPI6 client; the partner
// names no part, so an STM32H523 peer is asked too and refuses those legs.
// An STM32G0 peer (the STM32H523CE's partner, the
// STM32G0B1CB) serves the instrument ops spi_link.hpp states (watch,
// framed); the legs its silicon has not (SPI6, RDY, the underrun) are
// compiled out for it, each printing its reason, and the timing bounds
// count its 64 MHz core on the HSI16.
//
// The kernel clock of every host here but letter w's is the HSI at 32 MHz
// (the driver's default): bypass 32 MHz, /2 16 MHz, /4 8 MHz, /8 4 MHz, /16
// 2 MHz, /32 1 MHz, /256 125 kHz of SCK. On the wires the judged rates stop
// at /8, the pads at medium (the bench's rule for flying wires); /4 is
// printed. Letter w's hosts run on PLL2's P (80 MHz) and PLL3's Q (40 MHz),
// which the suite's clock type asks for beside the board's 250 MHz.
//
// What is exercised, letter by letter:
//   a  every instance's registers out of reset; table 645's two classes in
//      the reserved bits; what SPE write-protects; SR across a disable and
//      an enable; the kernel-clock field
//   b  the refusals: the configuration's rules, the host's refusals before
//      anything moves (no engines, a frame the class lacks, an unaligned
//      buffer, a block past 65535 bytes, a polled bound past 32 bits, a
//      request while one is on the engines)
//   c  the host alone: every frame of a polled run reads MISO's pull, four
//      modes, 4/8/12/16/32 bits on SPI1 and SPI2 and 4/8/12/16 on SPI6 and
//      (on the LQFP100) SPI4, five rates; the SCK pad idle when start()
//      returns; CTSIZE run out
//   d  TSIZE, TXTF and the packets: the FIFO's depth counted by TXP, a write
//      past the run discarded, RXP at a four-frame packet, RXPLVL/RXWNE
//   e  MASRX: a receive-only master suspends on a full FIFO, no overrun;
//      without it, the overrun
//   f  the CRC: TXCRC and RXCRC against a computed reference at 8, 16 and
//      32 bits on SPI1 (the 32 with CRC33_17), at 8 and 16 on SPI6 (the 16
//      with CRC33_17), CRCE as the computation predicts; TSIZE 0xFFFF
//      refused with the CRC on
//   g  AFCNTR: a disabled host's SCK at its polarity, and at its pull without
//   h  MODF on the hardware select input: MASTER and SPE cleared, SPE
//      refused until the flag is cleared
//   i  the hardware select output: NSS framing the run, SSOM's pulses,
//      MSSI's lead read on the board's own pads
//   k  the cost: polled cycles a frame against the wire's, both shapes; on
//      the engines one interrupt a request, the fixed parts E and F, the
//      exception's entry and exit timed on a spare line
//   l  a transfer error on the engines (spi_dma_fault), a receive channel
//      left enabled behind the host (spi_rejected, and spi_dma_fault after a
//      command phase) and a stall (the kernel clock disabled, spi_stalled),
//      each followed by a clean request
//   m  the client's select: init()'s pull toward the inactive level, both
//      polarities read by selected() and written by select(); a run given
//      a budget of zero ending stalled at once; arm()
//      refusing 0xFFFF frames with the CRC on; host and client refusing a
//      per_ck moved off the HSI
//   o  a starved receive channel on the engines: a request of 1024 bytes at
//      the bypass rate on SPI1 (8, 16, 32 bits) and SPI6 (8, 16), and at /2
//      in 4-bit frames on both, its receive channel suspended for 100 us
//      right behind start(), must end spi_overrun within the wire, the hold
//      and the end's own cost; no request ends spi_ok with a byte not
//      MISO's pull, and the request after it runs exact
// The peer letters (`y`):
//   p  the peer: a ping, its ident
//   q  integrity both ways: SPI1 and SPI6 hosts against SPI1 and SPI6
//      clients, four modes, 8 and 16 bits, polled and on the engines; the
//      rates; the bit order; a receive-only and an answer-only client
//      window (the host's request carrying both buffers)
//   r  RDY: the client stops reading for 2 ms mid-run, the host suspends and
//      resumes, every frame intact, polled and on the engines; the control
//      without RDY overruns the client
//   u  the client's underrun: UDRDR's pattern after the dummy figure 827
//      shows, and UDRCFG's repeat
//   t  MSSI, MIDI and SSOM measured by the peer's pad watcher; where an
//      early fall of the select comes from, the steps spread apart, the
//      peer's end of PA4 floating and pulled (printed)
//   x  ES0565 2.18.2 seen from the far side: the last SCK pulse after a
//      disable right behind EOT, and after the host's own end; every SCK
//      pulse of a command-and-data request whole in the four modes, polled
//      and on the engines (the disable between the phases)
//   v  the shared Request's other paths against the peer: a command phase
//      with its D/C line, polled, on a host with engines, and before the
//      engines' data; the engines with no tx and with no rx; a command alone
//      on the engines; Config::frame_gap; a RDY pad's ready level low;
//      prime() with a null select; recover()
//   w  the hosts on PLL outputs (letter w's kernel clocks, below): SPI1 on
//      PLL2's P and SPI6 on PLL3's Q against the peer's SPI1 and SPI6, four
//      modes, 8 and 16 bits, polled and on the engines, at 2.5 MHz, 5 MHz
//      printed; SCK at kernel / 256 timed by the peer's pad watcher
//   j  exchanges on the engines under twelve copy engines (the worst DMA
//      load the chip offers): every byte, every interrupt, every answer
//
// build: boards = h562rg,h562vg,h523ce
// build: monitor_speed = 115200

#include <stdint.h>

#include <span>

#include "board.hpp"
#include "stm32h5/clock.hpp"
#include "stm32h5/dma.hpp"
#include "stm32h5/dwt.hpp"
#include "stm32h5/nvic.hpp"
#include "stm32h5/pin.hpp"
#include "stm32h5/platform.hpp"
#include "stm32h5/spi.hpp"
#include "stm32h5/ticker.hpp"
#include "stm32h5/usart.hpp"
#include "util/print.hpp"
#include "util/test_spi_refusal.hpp"
#include "util/test_wait.hpp"
#include "util/testbench.hpp"

#include "copy_load_h5.hpp"

#include "spi_link_h5.hpp"
#include "stm32h5_pair.hpp"

/// The board's clock, 250 MHz from the 8 MHz crystal, with two kernel
/// outputs for letter w: PLL2's P at 80 MHz (SPI1..3's) and PLL3's Q at
/// 40 MHz (SPI4..6's), from the same crystal.
using SysClock = brio::Clock<brio::ClockSource::pll_hse, 250'000'000, board::hse_hz, brio::HseMode::crystal,
                             brio::PllOutputs{.pll2_p = 80'000'000, .pll3_q = 40'000'000}>;
constexpr SysClock clock{};

namespace {

using namespace brio;
using spilink::Op;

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

/// THE PARTNER (stm32h5pair::peer_kind): the peer the far board runs, decided
/// at compile time. The STM32H5 peer (kind 0x0A) serves every leg here; the
/// STM32G0 peer (kind 0x03, the STM32G0B1CB beside the STM32H523CE) has no
/// SPI6, no RDY output and no underrun pattern (RM0444 ch. 35), so those
/// legs are compiled out for it, each with a line saying so.
constexpr uint8_t partner = stm32h5pair::peer_kind;
constexpr bool partner_g0 = partner == spilink::peer_stm32g0;
static_assert(partner == spilink::peer_stm32h5 || partner_g0,
              "test_stm32h5_spi: the peer letters are written for an STM32H5 or an STM32G0 partner");
/// The unit of the peer's pad watcher (spi_link.hpp, Op::watch): cycles of
/// its nominal core clock - the STM32H5 peer's 250 MHz from its crystal,
/// the STM32G0 peer's 64 MHz, the HSI16 through the PLL read against its
/// LSE crystal and its counts scaled to the nominal.
constexpr uint32_t peer_hz = partner_g0 ? 64'000'000u : SysClock::hz;
/// The peer's cycles in one microsecond: an SCK period at /32 on this
/// board's 32 MHz kernel.
constexpr uint32_t peer_per_us = peer_hz / 1'000'000u;
/// The HSI's share of a watched span of `cycles` of the peer's: its
/// tolerance (below), rounded up.
constexpr uint32_t hsi_share(uint32_t cycles);

/// The hosts' kernel clock, the HSI at 32 MHz: 7.8125 core cycles a kernel
/// cycle at 250 MHz.
constexpr uint32_t kernel_hz = 32'000'000u;

/// THE RATE THE PEER LETTERS JUDGE UP TO against the STM32G0 peer, the
/// STM32G0B1CB on the breadboard, 11 cm of wire: the lower of what its data
/// sheet promises its client on this wiring and what the data sheets rate
/// the pads that drive the wire to, at the load row two pads and the wire
/// fit (CIO 5 pF a pad, DS14540 table 56 and DS13560 table 55, the wire some
/// 1 pF a centimetre with its contacts, some 25 pF in all, not measured: the
/// 30 pF both SPI tables are characterized at; on DS13560 table 58, whose
/// medium rows are 10 and 50 pF, the 50 pF row).
///  - The client: 32 MHz in full duplex at 2.7..3.6 V (DS13560 table 76),
///    at OSPEEDR 11; with its tv(SO) of 14 ns and this host's tsu(MI) of 3.5
///    ns (DS14540 table 109), 1 / (2 x 17.5 ns) = 28.5 MHz. Its MISO runs at
///    medium (spi_peer's answer class against this board), which table 76
///    does not characterize: DS13560 table 58, medium (01) at 50 pF, 10 MHz.
///  - The pads: this end's SCK and MOSI at the driver's default, medium,
///    DS14540 table 61, 50 MHz at 30 pF.
/// The lowest, 10 MHz, the peer's MISO pad. Every rate these letters judge
/// sits under it (the static_asserts at q and j; w's 2.5 MHz); the faster
/// rungs, /4 at 8 MHz among them, are printed.
constexpr uint32_t g0_judged_hz = 10'000'000u;
/// One frame of `bits` at `div` in core cycles, rounded up (the wire).
constexpr uint32_t wire_cycles(uint32_t div, uint32_t bits) {
    return static_cast<uint32_t>((static_cast<uint64_t>(div) * bits * SysClock::hz + kernel_hz - 1u) / kernel_hz);
}

// =============================================================================
// The pads and the hosts
// =============================================================================

constexpr SpiPins solo1{.sck = {'B', 3, PinFunction::af5}, .miso = {'B', 4, PinFunction::af5},
                        .mosi = {'B', 5, PinFunction::af5}};
constexpr SpiPins solo6{.sck = {'B', 3, PinFunction::af8}, .miso = {'B', 4, PinFunction::af8},
                        .mosi = {'B', 5, PinFunction::af8}};
using SoloSck = Pin<'B', 3>;
using SoloMiso = Pin<'B', 4>;
using SoloMosi = Pin<'B', 5>;
using SoloCs = Pin<'B', 0>;
using HwNss = Pin<'A', 15>;
// SPI3 on the same pads (SCK and MISO at AF6, MOSI at AF7) with its RDY on
// PA0 (AF6), which no wire reaches either: letter l's RDY host, its client's
// level played by the pad's own pull.
constexpr SpiPins solo3r{.sck = {'B', 3, PinFunction::af6}, .miso = {'B', 4, PinFunction::af6},
                         .mosi = {'B', 5, PinFunction::af7}, .rdy = {'A', 0, PinFunction::af6}};
using SoloRdy = Pin<'A', 0>;
// SPI1 as a client on the same pads, its select the NSS pad PA15 (AF5):
// letter m, the select's level played by the pad's own pull.
constexpr SpiPins client_solo{.sck = {'B', 3, PinFunction::af5}, .mosi = {'B', 5, PinFunction::af5},
                              .nss = {'A', 15, PinFunction::af5}};

// SPI2 on PB13 (SCK), PB14 (MISO), PB15 (MOSI), all AF5 and bonded on both
// packages, which no wire reaches: letter c's matrix, MISO's own pull read.
// SPI4's pads, port E, are letter c's (solo4_pads()).
constexpr SpiPins solo2{.sck = {'B', 13, PinFunction::af5}, .miso = {'B', 14, PinFunction::af5},
                        .mosi = {'B', 15, PinFunction::af5}};
using Solo2Sck = Pin<'B', 13>;
using Solo2Miso = Pin<'B', 14>;

constexpr SpiPins link1{.sck = {'A', 5, PinFunction::af5}, .miso = {'A', 6, PinFunction::af5},
                        .mosi = {'A', 7, PinFunction::af5}};
constexpr SpiPins link1r{.sck = {'A', 5, PinFunction::af5}, .miso = {'A', 6, PinFunction::af5},
                         .mosi = {'A', 7, PinFunction::af5}, .rdy = {'A', 8, PinFunction::af5}};
constexpr SpiPins link6{.sck = {'A', 5, PinFunction::af8}, .miso = {'A', 6, PinFunction::af8},
                        .mosi = {'A', 7, PinFunction::af8}};
using LinkCs = Pin<'A', 4>;
using LinkSck = Pin<'A', 5>;
using LinkMiso = Pin<'A', 6>;
using LinkMosi = Pin<'A', 7>;
using LinkRdy = Pin<'A', 8>;

// SPI1's engines on GPDMA1's channels 0 and 1, SPI6's on 2 and 3 - the
// 8-byte FIFO channels (table 140); the copies of letter j take the rest.
using Tx1 = DmaTxEngine<1, 0, uint32_t>;
using Rx1 = DmaRxEngine<1, 1, uint32_t>;
using Tx6 = DmaTxEngine<1, 2, uint16_t>;
using Rx6 = DmaRxEngine<1, 3, uint16_t>;

using Solo1 = SpiHost<1, solo1>;
using Solo6 = SpiHost<6, solo6>;
using Solo1Dma = SpiHost<1, solo1, Tx1, Rx1>;
using Solo6Dma = SpiHost<6, solo6, Tx6, Rx6>;
using Link1 = SpiHost<1, link1>;
using Link6 = SpiHost<6, link6>;
using Link1Dma = SpiHost<1, link1, Tx1, Rx1>;
using Link6Dma = SpiHost<6, link6, Tx6, Rx6>;
using Link1R = SpiHost<1, link1r>;
using Link1RDma = SpiHost<1, link1r, Tx1, Rx1>;
/// Letter w's hosts: SPI1 on PLL2's P, SPI6 on PLL3's Q.
using Link1Pll = SpiHost<1, link1, NoDmaEngine, NoDmaEngine, SpiKernel::pll2_p>;
using Link1PllDma = SpiHost<1, link1, Tx1, Rx1, SpiKernel::pll2_p>;
using Link6Pll = SpiHost<6, link6, NoDmaEngine, NoDmaEngine, SpiKernel::pll3_q>;
using Link6PllDma = SpiHost<6, link6, Tx6, Rx6, SpiKernel::pll3_q>;
using Solo3R = SpiHost<3, solo3r>;
using Solo2 = SpiHost<2, solo2>;
using SoloClient = SpiClient<1, client_solo>;

/// Which host the four channel vectors serve.
enum class Live : uint8_t { none, solo1, solo6, link1, link6, link1r, link1pll, link6pll };
volatile Live live = Live::none;
volatile bool host_done = false;
volatile uint8_t host_status = 0;
volatile uint32_t isr_entries[4] = {};
volatile uint32_t isr_cycles = 0;
volatile uint32_t spare_in = 0;    ///< letter k: the spare handler's first stamp
volatile uint32_t spare_out = 0;   ///< and its last
volatile uint8_t nss_flip = 0;     ///< letter m: 1 pulls PA15 down at the next tick, 2 up

void release_all() {
    Solo1::release();
#if defined(SPI6_BASE)
    Solo6::release();
#endif
    Link1::release();
#if defined(SPI6_BASE)
    Link6::release();
#endif
    Link1R::release();
    Solo3R::release();
    Solo2::release();
}

// =============================================================================
// Buffers and helpers
// =============================================================================

alignas(4) uint8_t tx_buf[1024];
alignas(4) uint8_t rx_buf[1024];

uint32_t xorshift(uint32_t& x) {
    x ^= x << 13;
    x ^= x >> 17;
    x ^= x << 5;
    return x;
}

/// A polled or engined request on host H, the select a GPIO the host
/// drives, waited for. False when it did not end within `us`.
template <typename H, typename Cs>
bool run_request(const uint8_t* tx, uint8_t* rx, uint16_t n, SpiClock c, SpiMode m, SpiDataSize bits,
                 SpiEngine e, uint8_t setup_us = 0, uint32_t us = 200'000) {
    typename H::Request r{};
    r.cs = Cs::ref();
    r.tx = lend<Lease::reply>(tx);
    r.rx = lend<Lease::reply>(rx);
    r.len = n;
    r.clock = c;
    r.mode = m;
    r.bits = bits;
    r.engine = e;
    r.cs_setup_us = setup_us;
    host_done = false;
    if (const BusStart answer = bus_start<H>(r); answer.ended) {
        host_status = answer.status;
        return true;
    }
    return brio::wait_until<Ruler>([] { return host_done; }, us);
}

bool all_bytes(const uint8_t* p, uint32_t n, uint8_t v) {
    for (uint32_t i = 0; i < n; ++i) {
        if (p[i] != v) {
            return false;
        }
    }
    return true;
}

SpiMode mode_of(uint8_t m) { return static_cast<SpiMode>(m & 3u); }

/// The HSI's tolerance in the derived bounds, in thousandths: DS14258 table
/// 45's factory calibration (63.7..64.3 MHz at 30 C, 4.7) plus its drift
/// over TJ -20..105 C (10) and over VDD (1.2): 15.9, taken as 16.
constexpr uint32_t hsi_tolerance_permille = 16;
constexpr uint32_t hsi_share(uint32_t cycles) { return (cycles * hsi_tolerance_permille + 999u) / 1000u; }


/// A raw instance for the resource letters: gate open, RCC pulse, the HSI as
/// its kernel clock (per_ck on SPI1, the HSI's code on SPI6) - what a host's
/// init() does first. SPIxSEL survives the pulse, so each letter sets it.
template <uint8_t N>
void raw_on() {
    Spi<N>::bus_clock(true);
    Spi<N>::reset();
    Spi<N>::kernel_clock(spi_kernel_code(N, SpiKernel::hsi));
}

const char* clock_name(SpiClock c) {
    switch (c) {
        case SpiClock::div2: return "/2";
        case SpiClock::div4: return "/4";
        case SpiClock::div8: return "/8";
        case SpiClock::div16: return "/16";
        case SpiClock::div32: return "/32";
        case SpiClock::div64: return "/64";
        case SpiClock::div128: return "/128";
        case SpiClock::div256: return "/256";
        default: return "bypass";
    }
}

// =============================================================================
// a - the registers
// =============================================================================

template <uint8_t N>
bool at_reset() {
    using S = Spi<N>;
    S::bus_clock(true);
    S::reset();
    SPI_TypeDef& r = S::regs();
    const bool ok = r.CR1 == 0u && r.CR2 == 0u && r.CFG1 == 0x0007'0007u && r.CFG2 == 0u && r.IER == 0u &&
                    r.SR == 0x0000'1002u && r.CRCPOLY == 0x107u && r.UDRDR == 0u;
    if (!ok) {
        print(serial, "    SPI", N, ": CR1 ", hex(r.CR1), " CR2 ", hex(r.CR2), " CFG1 ", hex(r.CFG1), " CFG2 ",
              hex(r.CFG2), " SR ", hex(r.SR), " CRCPOLY ", hex(r.CRCPOLY), crlf);
    }
    return ok;
}

/// What the reserved bits of one class read after all ones are written.
template <uint8_t N>
void class_bits(uint32_t& cfg1, uint32_t& poly, uint32_t& udrdr, uint32_t& cr2) {
    using S = Spi<N>;
    S::reset();
    SPI_TypeDef& r = S::regs();
    r.CFG1 = SPI_CFG1_DSIZE_Msk | SPI_CFG1_FTHLV_Msk | SPI_CFG1_CRCSIZE_Msk;
    r.CRCPOLY = 0xFFFF'FFFFu;
    r.UDRDR = 0xFFFF'FFFFu;
    r.CR2 = 0xFFFFu;
    cfg1 = r.CFG1;
    poly = r.CRCPOLY;
    udrdr = r.UDRDR;
    cr2 = r.CR2;
    r.CFG1 = 3u;   // DSIZE 4 bits: kept, or forced (58.11.3's notes on "limited" instances)
    if ((r.CFG1 & SPI_CFG1_DSIZE_Msk) != 3u) {
        print(serial, "    SPI", N, ": DSIZE = 4 bits reads back ", r.CFG1 & SPI_CFG1_DSIZE_Msk, crlf);
    }
    S::reset();
}

void ta_registers() {
#if defined(SPI6_BASE)
    const bool all = at_reset<1>() && at_reset<2>() && at_reset<3>() && at_reset<4>() && at_reset<5>() &&
                     at_reset<6>();
    bench.verdict("all six instances read 58.11's reset values after the RCC pulse (CFG1 0x00070007, SR 0x1002, "
                  "CRCPOLY 0x107, the rest 0)",
                  all);

    uint32_t c1 = 0, p1 = 0, u1 = 0, t1 = 0, c6 = 0, p6 = 0, u6 = 0, t6 = 0;
    class_bits<1>(c1, p1, u1, t1);
    class_bits<6>(c6, p6, u6, t6);
    print(serial, "  all ones written: SPI1 CFG1 ", hex(c1), " CRCPOLY ", hex(p1), " UDRDR ", hex(u1), " TSIZE ",
          hex(t1), crlf, "                    SPI6 CFG1 ", hex(c6), " CRCPOLY ", hex(p6), " UDRDR ", hex(u6),
          " TSIZE ", hex(t6), crlf);
#else
    // SPI1 to SPI4 on this part; SPI4 is its one instance of the 16-bit
    // class (RM0481 table 645), read here in SPI6's place.
    const bool all = at_reset<1>() && at_reset<2>() && at_reset<3>() && at_reset<4>();
    bench.verdict("all four instances read 58.11's reset values after the RCC pulse (CFG1 0x00070007, SR 0x1002, "
                  "CRCPOLY 0x107, the rest 0)",
                  all);

    uint32_t c1 = 0, p1 = 0, u1 = 0, t1 = 0, c6 = 0, p6 = 0, u6 = 0, t6 = 0;
    class_bits<1>(c1, p1, u1, t1);
    class_bits<4>(c6, p6, u6, t6);
    print(serial, "  all ones written: SPI1 CFG1 ", hex(c1), " CRCPOLY ", hex(p1), " UDRDR ", hex(u1), " TSIZE ",
          hex(t1), crlf, "                    SPI4 CFG1 ", hex(c6), " CRCPOLY ", hex(p6), " UDRDR ", hex(u6),
          " TSIZE ", hex(t6), crlf);
#endif
    bench.verdict("SPI1 (the 32-bit class) keeps DSIZE and CRCSIZE at 32 bits and every bit of CRCPOLY and UDRDR",
                  (c1 & SPI_CFG1_DSIZE_Msk) == 31u && ((c1 & SPI_CFG1_CRCSIZE_Msk) >> SPI_CFG1_CRCSIZE_Pos) == 31u &&
                      p1 == 0xFFFF'FFFFu && u1 == 0xFFFF'FFFFu);
#if defined(SPI6_BASE)
    bench.verdict("SPI6 (the 16-bit class) drops DSIZE[4], CRCSIZE[4] and the top half of CRCPOLY and UDRDR "
                  "(58.11.3, 58.11.10, 58.11.13)",
                  (c6 & SPI_CFG1_DSIZE_Msk) == 15u && ((c6 & SPI_CFG1_CRCSIZE_Msk) >> SPI_CFG1_CRCSIZE_Pos) == 15u &&
                      p6 == 0xFFFFu && u6 == 0xFFFFu);
#else
    bench.verdict("SPI4 (the 16-bit class) drops DSIZE[4], CRCSIZE[4] and the top half of CRCPOLY and UDRDR "
                  "(58.11.3, 58.11.10, 58.11.13)",
                  (c6 & SPI_CFG1_DSIZE_Msk) == 15u && ((c6 & SPI_CFG1_CRCSIZE_Msk) >> SPI_CFG1_CRCSIZE_Pos) == 15u &&
                      p6 == 0xFFFFu && u6 == 0xFFFFu);
#endif
    bench.verdict("both classes take the whole 16-bit TSIZE and four FTHLV bits (no limited instance on the H5)",
                  t1 == 0xFFFFu && t6 == 0xFFFFu && (c1 & SPI_CFG1_FTHLV_Msk) == SPI_CFG1_FTHLV_Msk &&
                      (c6 & SPI_CFG1_FTHLV_Msk) == SPI_CFG1_FTHLV_Msk);

    // Write protection: CFG1, CFG2, CRCPOLY, UDRDR and TSIZE under SPE.
    using S = Spi<1>;
    S::reset();
    const bool cfg = S::configure(SpiConfig{.clock = SpiClock::div256, .keep_outputs = false});
    const bool en = S::enable();
    SPI_TypeDef& r = S::regs();
    const uint32_t cfg1 = r.CFG1, cfg2 = r.CFG2;
    r.CFG1 = cfg1 ^ SPI_CFG1_MBR_0;
    r.CFG2 = cfg2 ^ SPI_CFG2_CPOL;
    r.CRCPOLY = 0x1D5u;
    r.UDRDR = 0x55u;
    r.CR2 = 7u;
    const bool held = r.CFG1 == cfg1 && r.CFG2 == cfg2 && r.CRCPOLY == 0x107u && r.UDRDR == 0u;
    const uint32_t tsize_written = r.CR2;
    const bool refused = !S::configure(SpiConfig{}) && !S::size(3);
    const uint32_t sr_on = r.SR;
    S::disable();
    const uint32_t sr_off = r.SR;
    (void)S::enable();
    const uint32_t sr_again = r.SR;
    S::disable();
    print(serial, "  TSIZE written under SPE reads ", tsize_written, "; SR enabled ", hex(sr_on), ", disabled ",
          hex(sr_off), ", enabled again ", hex(sr_again), crlf);
    bench.verdict("under SPE the silicon ignores writes to CFG1, CFG2, CRCPOLY and UDRDR (58.11.1)",
                  cfg && en && held);
    bench.verdict("and the resource refuses configure() and size() there", refused);

    // The kernel-clock field: SPI1SEL and SPI6SEL written and read back.
    const uint8_t k1 = Spi<1>::kernel_clock();
    Spi<1>::kernel_clock(4);
#if defined(SPI6_BASE)
    Spi<6>::kernel_clock(3);
    bench.verdict("SPI1SEL takes per_ck (100) and SPI6SEL the HSI (011) (11.8.42); per_ck is on the HSI (CKPERSEL 00)",
                  Spi<1>::kernel_clock() == 4u && Spi<6>::kernel_clock() == 3u && Spi<1>::per_ck() == 0u);
#else
    Spi<4>::kernel_clock(spi_kernel_code(4, SpiKernel::hsi));
    bench.verdict("SPI1SEL takes per_ck (100) and SPI4SEL the HSI (11.8.42); per_ck is on the HSI (CKPERSEL 00)",
                  Spi<1>::kernel_clock() == 4u && Spi<4>::kernel_clock() == spi_kernel_code(4, SpiKernel::hsi) &&
                      Spi<1>::per_ck() == 0u);
#endif
    print(serial, "  SPI1SEL as found ", k1, " (0, its reset value, selects pll1_q_ck, which the clock task leaves off)", crlf);
}

// =============================================================================
// b - the refusals
// =============================================================================

void tb_refusals() {
    bench.verdict("spi_config_valid refuses AFCNTR and SSOE on a client, MASRX on a client",
                  !spi_config_valid(1, SpiConfig{.role = SpiRole::client, .keep_outputs = true}) &&
                      !spi_config_valid(1, SpiConfig{.role = SpiRole::client, .nss = SpiNss::hardware_output}) &&
                      !spi_config_valid(1, SpiConfig{.role = SpiRole::client, .receive_suspend = true}));
#if defined(SPI6_BASE)
    bench.verdict("... 17..32-bit frames on SPI6, RDY below 8 bits, a packet past half the FIFO, SSOM without a "
                  "gap of two, MSSI without SSOE",
                  !spi_config_valid(6, SpiConfig{.bits = SpiDataSize::bits17}) &&
                      !spi_config_valid(1, SpiConfig{.bits = SpiDataSize::bits7, .ready = true}) &&
                      !spi_config_valid(6, SpiConfig{.fifo_threshold = 5}) &&
                      !spi_config_valid(1, SpiConfig{.nss = SpiNss::hardware_pulse, .frame_gap = 1}) &&
                      !spi_config_valid(1, SpiConfig{.select_lead = 3}));
#else
    bench.verdict("... 17..32-bit frames on SPI4, RDY below 8 bits, a packet past half the FIFO, SSOM without a "
                  "gap of two, MSSI without SSOE",
                  !spi_config_valid(4, SpiConfig{.bits = SpiDataSize::bits17}) &&
                      !spi_config_valid(1, SpiConfig{.bits = SpiDataSize::bits7, .ready = true}) &&
                      !spi_config_valid(4, SpiConfig{.fifo_threshold = 5}) &&
                      !spi_config_valid(1, SpiConfig{.nss = SpiNss::hardware_pulse, .frame_gap = 1}) &&
                      !spi_config_valid(1, SpiConfig{.select_lead = 3}));
#endif
    bench.verdict("... a CRC polynomial no longer than the frame, a CRC not a multiple of the frame",
                  !spi_config_valid(1, SpiConfig{.bits = SpiDataSize::bits8, .crc = true, .crc_bits = 8,
                                                 .crc_polynomial = 0xD5u}) &&
                      !spi_config_valid(1, SpiConfig{.bits = SpiDataSize::bits8, .crc = true, .crc_bits = 12,
                                                     .crc_polynomial = 0x180Fu}));

    // The host's refusals: nothing moves - the select stays high, the block
    // is not enabled. On SPI6, or on SPI1 where there is no SPI6 (the
    // STM32H523): the same pads, the same refusals but the host's refusal
    // of a 24-bit frame, which SPI6's class alone makes (table 645; the
    // configuration verdicts above judge that class's refusal on SPI4
    // there).
#if defined(SPI6_BASE)
    using RBare = Solo6;
    using REng = Solo6Dma;
    constexpr Live refusal_live = Live::solo6;
#else
    using RBare = Solo1;
    using REng = Solo1Dma;
    constexpr Live refusal_live = Live::solo1;
#endif
    release_all();
    SoloCs::output(true);
    const bool ok1 = Solo1::init(clock);
    const bool ok6 = REng::init(clock);
    live = refusal_live;
    tx_buf[0] = 0x55;
    // An engineless host refuses a request naming the engines.
    (void)RBare::init(clock);
    const bool sel0 = SoloCs::read();
    (void)run_request<RBare, SoloCs>(tx_buf, rx_buf, 4, SpiClock::div8, SpiMode::mode0, SpiDataSize::bits8,
                                     SpiEngine::dma);
    const bool r1 = host_status == spi_rejected && SoloCs::read() && sel0;
#if defined(SPI6_BASE)
    // SPI6 refuses a 24-bit frame (table 645).
    (void)run_request<RBare, SoloCs>(tx_buf, rx_buf, 4, SpiClock::div8, SpiMode::mode0, SpiDataSize::bits24,
                                     SpiEngine::polled);
    const bool r2 = host_status == spi_rejected && SoloCs::read();
#endif
    // The engines refuse a 16-bit run off a half-word.
    (void)REng::init(clock);
    (void)run_request<REng, SoloCs>(tx_buf + 1, rx_buf, 4, SpiClock::div8, SpiMode::mode0,
                                        SpiDataSize::bits16, SpiEngine::dma);
    const bool r3 = host_status == spi_rejected && SoloCs::read();
    // The engines refuse a block past BNDT's 65535 bytes (16.8.12): 32768
    // frames of 16 bits. Both buffers null (the held cells), so a request
    // that were not refused would write no memory; the next request runs.
    live = refusal_live;
    (void)run_request<REng, SoloCs>(nullptr, nullptr, 32768, SpiClock::div8, SpiMode::mode0,
                                        SpiDataSize::bits16, SpiEngine::dma);
    const bool r4 = host_status == spi_rejected && SoloCs::read();
    const bool r4_next = run_request<REng, SoloCs>(tx_buf, rx_buf, 4, SpiClock::div8, SpiMode::mode0,
                                                       SpiDataSize::bits16, SpiEngine::dma, 0, 10'000) &&
                         host_status == spi_ok;
    // A RDY host refuses frames under 8 bits (58.11.4) - compiled, not run on
    // the link's PA8 here: the refusal comes before any pad moves.
    bench.verdict("an engineless host refuses a request on the engines, nothing moved (the select high)", ok1 && r1);
#if defined(SPI6_BASE)
    bench.verdict("SPI6 refuses a 24-bit frame (spi_rejected)", r2);
#endif
    bench.verdict("the engines refuse a 16-bit run off a half-word (spi_rejected)", ok6 && r3);
    bench.verdict("the engines refuse a block past 65535 bytes (32768 frames of 16 bits) before the select moves; "
                  "the next request runs",
                  r4 && r4_next);

    // The busy check: a request while one is on the engines is refused before
    // the select moves (and the first one still completes).
    for (uint32_t i = 0; i < 512u; ++i) {
        tx_buf[i] = static_cast<uint8_t>(i);
    }
    REng::Request first{};
    first.cs = SoloCs::ref();
    first.tx = lend<Lease::reply>(static_cast<const uint8_t*>(tx_buf));
    first.rx = lend<Lease::reply>(rx_buf);
    first.len = 256;
    first.clock = SpiClock::div64;
    first.engine = SpiEngine::dma;
    host_done = false;
    const bool async = !REng::start(first);
    REng::Request second = first;
    second.cs = HwNss::ref();
    HwNss::output(true);
    // The refusal is start()'s returned value alone (util/spi_bus.hpp's SpiStart).
    const SpiStart second_answer = REng::start(second);
    const bool refused = second_answer.ended && second_answer.status == spi_rejected && HwNss::read();
    const bool finished = brio::wait_until<Ruler>([] { return host_done; }, 100'000);
    if (!(async && refused && finished && host_status == spi_ok)) {
        print(serial, "    busy check: async ", async, " refused ", refused, " finished ", finished, " status ",
              host_status, crlf);
    }
    bench.verdict("a request while one is on the engines is refused before its select moves; the first completes",
                  async && refused && finished && host_status == spi_ok);
    HwNss::release();

    // A REFUSAL IS NEVER READ AS spi_ok (util/test_spi_refusal.hpp): 256 leads
    // of 8 frames at /64 on the engines (4096 kernel cycles of wire alone, tens
    // of calls of a few tens of core cycles each at 250 MHz), each overrun by
    // polled two-frame requests until one starts after its end. The stage - the
    // lead's end landing inside a refused call or before its answer is read -
    // is met at least once every 64 rounds: the helper
    // sweeps the calls' phase (util/test_spi_refusal.hpp).
    {
        REng::Request lead = first;
        lead.len = 8;
        REng::Request over = first;
        static uint8_t over_rx[2];
        over.rx = lend<Lease::reply>(static_cast<uint8_t*>(over_rx));
        over.len = 2;
        over.engine = SpiEngine::polled;
        const SpiRefusalTally t =
            spi_refusal_stage<REng, Ruler>(lead, over, host_done, over_rx, 2, 256);
        print(serial, "  256 leads: ", t.refusals, " refused, ", t.ran, " ran after the lead, ", t.lies,
              " answered spi_ok with nothing received, ", t.wrong, " other faults, leads ended spi_ok ", t.leads_ok, " of ", t.leads_seen, " read",
              "; the lead's end beside a refused call in ", t.staged, " rounds", crlf);
        bench.verdict("A REFUSAL IS NEVER READ AS spi_ok: every request over a lead on the engines is answered "
                      "spi_rejected inside start(), or runs once the lead has ended; every lead whose own status could be read ended spi_ok",
                      t.lies == 0u && t.wrong == 0u && t.refusals != 0u && t.leads_ok == t.leads_seen);
        bench.verdict("the stage: the lead's end landed beside a refused call in at least one of 256 rounds",
                      t.staged != 0u);
    }
    live = Live::none;

    // A polled bound past 32 bits: 65535 frames of 32 bits at /256 with a gap
    // of 15 are 65537 x 94 000 cycles of bound. Refused before the select
    // moves; both buffers null again.
    const bool gap_ok = Solo1::init(clock, Solo1::Config{.frame_gap = 15});
    const uint32_t t_refuse = CycleCounter::now();
    (void)run_request<Solo1, SoloCs>(nullptr, nullptr, 65535, SpiClock::div256, SpiMode::mode0,
                                     SpiDataSize::bits32, SpiEngine::polled);
    const uint32_t refuse_cycles = CycleCounter::now() - t_refuse;
    const bool r5 = host_status == spi_rejected && SoloCs::read();
    print(serial, "  the polled bound past 32 bits refused in ", refuse_cycles, " cycles", crlf);
    bench.verdict("a polled request whose bound passes 32 bits is refused before the select moves", gap_ok && r5);
    release_all();
    SoloCs::release();
}

// =============================================================================
// c - the host alone, polled
// =============================================================================

template <typename H, typename Sck = SoloSck, typename Miso = SoloMiso>
bool solo_pass(SpiMode m, SpiDataSize bits, SpiClock c, PinPull pull, uint16_t n, bool& idle_ok) {
    Miso::pull(pull);
    const uint8_t w = spi_access_bytes(spi_data_bits(bits));
    const uint32_t bytes = static_cast<uint32_t>(n) * w;
    for (uint32_t i = 0; i < bytes; ++i) {
        rx_buf[i] = 0x5A;
        tx_buf[i] = static_cast<uint8_t>(i * 7u);
    }
    const bool done = run_request<H, SoloCs>(tx_buf, rx_buf, n, c, m, bits, SpiEngine::polled);
    const bool idle = Sck::read() == spi_cpol(m);
    idle_ok = idle_ok && idle;
    // The pull's level in every received bit: all ones, or all zeros, the
    // unused bits of a frame narrower than its access zero (58.4.9).
    const uint8_t b = spi_data_bits(bits);
    bool ok = done && host_status == spi_ok && Spi<H::Resource::index>::remaining() == 0u &&
              (Spi<H::Resource::index>::status() & SPI_SR_EOT) != 0u;
    for (uint32_t f = 0; f < n && ok; ++f) {
        uint32_t v = 0;
        for (uint8_t k = 0; k < w; ++k) {
            v |= static_cast<uint32_t>(rx_buf[f * w + k]) << (8u * k);
        }
        const uint32_t want = pull == PinPull::up ? (b == 32u ? 0xFFFF'FFFFu : ((1u << b) - 1u)) : 0u;
        ok = v == want;
    }
    return ok;
}

template <typename H, uint8_t max_bits, typename Sck = SoloSck, typename Miso = SoloMiso>
void solo_matrix(const char* name) {
    release_all();
    SoloCs::output(true);
    const bool init = H::init(clock);
    constexpr SpiClock rates[] = {SpiClock::div256, SpiClock::div16, SpiClock::div4, SpiClock::div2,
                                  SpiClock::bypass};
    constexpr SpiDataSize widths[] = {SpiDataSize::bits8, SpiDataSize::bits16, SpiDataSize::bits32,
                                      SpiDataSize::bits4, SpiDataSize::bits12};
    uint32_t runs = 0, good = 0;
    bool idle_ok = true;
    for (SpiDataSize d : widths) {
        if (spi_data_bits(d) > max_bits) {
            continue;
        }
        for (uint8_t m = 0; m < 4u; ++m) {
            for (SpiClock c : rates) {
                for (PinPull p : {PinPull::up, PinPull::down}) {
                    ++runs;
                    if (solo_pass<H, Sck, Miso>(mode_of(m), d, c, p, 40, idle_ok)) {
                        ++good;
                    } else if (runs - good <= 3u) {
                        print(serial, "    ", name, " mode ", m, " bits ", spi_data_bits(d), " ", clock_name(c),
                              p == PinPull::up ? " up" : " down", ": status ", H::status(), " rx ", hex(rx_buf[0]),
                              " ", hex(rx_buf[1]), crlf);
                    }
                }
            }
        }
    }
    Miso::pull(PinPull::none);
    print(serial, "  ", name, ": ", good, " of ", runs, " runs exact", crlf);
    bench.verdict("every frame of every polled run reads MISO's pull (four modes, five rates, the widths of the "
                  "class)",
                  name, init && good == runs);
    bench.verdict("the SCK pad reads the mode's idle level when start() returns (the wire has ended)", name,
                  idle_ok);
    H::release();   // SPI4 is in no release_all(): its pads handed back here
    release_all();
    SoloCs::release();
}

/// SPI4's pads, port E, bonded on the LQFP100 alone: a value that depends on
/// the package, so that the host type naming them is formed only where the
/// port exists.
template <Package P>
constexpr SpiPins solo4_pads() {
    return {.sck = {'E', 12, PinFunction::af5}, .miso = {'E', 13, PinFunction::af5},
            .mosi = {'E', 14, PinFunction::af5}};
}

template <Package P = package>
void solo4_matrix() {
    if constexpr (P == Package::lqfp100) {
        constexpr SpiPins pads = solo4_pads<P>();
        solo_matrix<SpiHost<4, pads>, 16, Pin<pads.sck.port, pads.sck.pin>, Pin<pads.miso.port, pads.miso.pin>>(
            " (SPI4)");
    } else if constexpr (P == Package::lqfp48) {
        print(serial, "  SPI4: its pads here are PA0 (the key), PB7 and PA8 (the pair's wires): not run", crlf);
    } else {
        print(serial, "  SPI4: its pads are all on port E, which this package does not bond", crlf);
    }
}

void tc_alone() {
    solo_matrix<Solo1, 32>(" (SPI1)");
#if defined(SPI6_BASE)
    solo_matrix<Solo6, 16>(" (SPI6)");
#else
    print(serial, "  SPI6: compiled out, not on this part", crlf);
#endif
    // SPI2 and SPI4 on pads of their own, the same matrix (the pads section);
    // SPI2's SCK on PB13, whose 3 MHz ceiling (DS14258 table 115) the host
    // clamps every faster rate to (/16 of the HSI, 2 MHz:
    // spi_sck_pad_ceiling_hz()).
    // SPI5 has no SCK on either package (PF7 and PH6 are not bonded).
    // PB13 and PB14 are UCPD1's CC1 and CC2, which can leave the reset with
    // the Type-C dead-battery pull-down on them, stronger than the pad's own
    // pull (docs/stm32h5/port.md; on the bench chips the option bit clears
    // it from CC1 alone, so PB14, SPI2's MISO, still carries it): released
    // first, and the matrix runs only once the release reads back - with the
    // pull-down standing every pull-up run would read zeros over a sound host.
    const bool released = ucpd_dead_battery_release();
    bench.verdict("UCPD1's dead-battery pull-downs on PB13 and PB14 released (PWR_UCPDR.UCPD_DBDIS reads back)",
                  released);
    if (released) {
        solo_matrix<Solo2, 32, Solo2Sck, Solo2Miso>(" (SPI2)");
    }
    solo4_matrix();
    print(serial, "  SPI5: its SCK pads (PF7, PH6) are bonded on neither package", crlf);

    // prime() for a caller that frames the select itself: the mode's idle
    // level on SCK before the select falls, then a request with a null cs.
    release_all();
    SoloCs::output(true);
    const bool init = Solo1::init(clock);
    SoloMiso::pull(PinPull::up);
    bool primed = init;
    bool exact = init;
    for (uint8_t m : {2, 0, 3, 1}) {
        Solo1::prime(mode_of(m), SpiClock::div16);
        brio::spin_us<Ruler>(5);
        primed = primed && SoloSck::read() == spi_cpol(mode_of(m));
        SoloCs::clear();
        for (uint32_t i = 0; i < 16u; ++i) {
            rx_buf[i] = 0;
        }
        Solo1::Request r{};
        r.rx = lend<Lease::reply>(rx_buf);
        r.len = 16;
        r.clock = SpiClock::div16;
        r.mode = mode_of(m);
        exact = exact && bus_ended_with<Solo1>(r, spi_ok) && all_bytes(rx_buf, 16, 0xFFu) &&
                !SoloCs::read() && SoloSck::read() == spi_cpol(mode_of(m));
        SoloCs::set();
    }
    bench.verdict("prime() puts SCK at the mode's idle level before the caller's select falls; a request with a "
                  "null cs then runs exact, the select left to the caller",
                  primed && exact);
    release_all();
    SoloMiso::pull(PinPull::none);
    SoloCs::release();
}

// =============================================================================
// d - TSIZE, TXTF, the packets
// =============================================================================

template <uint8_t N>
uint32_t fifo_depth(uint8_t threshold) {
    using S = Spi<N>;
    raw_on<N>();
    (void)S::configure(SpiConfig{.clock = SpiClock::div256, .fifo_threshold = threshold, .keep_outputs = true});
    (void)S::size(0);
    (void)S::enable();
    uint32_t n = 0;
    while ((S::status() & SPI_SR_TXP) != 0u && n < 64u) {
        *S::txdr8() = 0;
        ++n;
    }
    S::disable();
    return n;
}

template <uint8_t N>
void packets(const char* name, PinFunction af) {
    using S = Spi<N>;
    SoloSck::function(af, {.speed = PinSpeed::medium});
    SoloMiso::function(af, {.pull = PinPull::up});
    SoloMosi::function(af, {.speed = PinSpeed::medium});
    const uint32_t d1 = fifo_depth<N>(1);
    const uint32_t d4 = fifo_depth<N>(4);
    print(serial, "  ", name, ": frames written while TXP stands, packet of 1: ", d1, ", packet of 4: ", d4, crlf);
    bench.verdict("TXP counts the transmit FIFO: sixteen byte frames on SPI1..3, eight on SPI4..6 (table 645), "
                  "and a four-frame packet stops it three early",
                  name, d1 == S::fifo_bytes && d4 == S::fifo_bytes - 3u);

    // A run of 3 with 6 written: TXTF after the third, the rest discarded.
    S::reset();
    (void)S::configure(SpiConfig{.clock = SpiClock::div64, .keep_outputs = true});
    (void)S::size(3);
    (void)S::enable();
    *S::txdr8() = 1;
    *S::txdr8() = 2;
    const bool no_txtf = (S::status() & SPI_SR_TXTF) == 0u;
    *S::txdr8() = 3;
    const bool txtf = (S::status() & SPI_SR_TXTF) != 0u;
    *S::txdr8() = 4;
    *S::txdr8() = 5;
    *S::txdr8() = 6;
    S::start();
    const bool eot = brio::wait_until<Ruler>([] { return (S::status() & SPI_SR_EOT) != 0u; }, 1000);
    brio::spin_us<Ruler>(100);
    const uint32_t sr = S::status();
    const uint8_t standing = S::rx_frames_hint();
    print(serial, "  ", name, ": SR after a run of 3 with 6 written ", hex(sr), ", CTSIZE ", S::remaining(), crlf);
    bench.verdict("TXTF rises with the run's last frame written, not before (58.11.6)", name, no_txtf && txtf);
    bench.verdict("the run is TSIZE's: EOT, three frames received (RXPLVL 3), the writes past it discarded", name,
                  eot && standing == 3u && S::remaining() == 0u && (sr & SPI_SR_RXWNE) == 0u);
    // What a disable and an enable leave of the run's flags (58.11.6: "EOT is
    // cleared when SPI is re-enabled"; TXTF only by TXTFC).
    S::disable();
    (void)S::enable();
    const uint32_t sr_re = S::status();
    print(serial, "  ", name, ": SR after the run, a disable and an enable ", hex(sr_re), crlf);
    bench.verdict("the re-enable clears EOT and TXC and empties the FIFO; TXTF stays until TXTFC", name,
                  (sr_re & (SPI_SR_EOT | SPI_SR_TXC | SPI_SR_RXP | SPI_SR_RXWNE | SPI_SR_RXPLVL)) == 0u &&
                      (sr_re & SPI_SR_TXTF) != 0u);
    S::disable();

    // RXP at a four-frame packet: six frames, RXP with four standing.
    S::reset();
    (void)S::configure(SpiConfig{.clock = SpiClock::div64, .fifo_threshold = 4, .keep_outputs = true});
    (void)S::size(6);
    (void)S::enable();
    for (uint8_t i = 0; i < 6u; ++i) {
        *S::txdr8() = i;
    }
    S::start();
    const bool eot2 = brio::wait_until<Ruler>([] { return (S::status() & SPI_SR_EOT) != 0u; }, 1000);
    brio::spin_us<Ruler>(100);
    const uint32_t sr2 = S::status();
    for (uint8_t i = 0; i < 4u; ++i) {
        (void)*S::rxdr8();
    }
    const uint32_t sr3 = S::status();
    print(serial, "  ", name, ": six frames at a four-frame packet: SR ", hex(sr2), ", after four read ", hex(sr3),
          crlf);
    bench.verdict("RXP stands with a packet of four in, and falls with two left (RXPLVL 2: the last packet "
                  "incomplete)",
                  name, eot2 && (sr2 & SPI_SR_RXP) != 0u && (sr3 & SPI_SR_RXP) == 0u &&
                            ((sr3 & SPI_SR_RXPLVL) >> SPI_SR_RXPLVL_Pos) == 2u);
    S::disable();
    S::reset();
    S::bus_clock(false);
    SoloSck::release();
    SoloMiso::release();
    SoloMosi::release();
}

void td_packets() {
    packets<1>(" (SPI1)", PinFunction::af5);
#if defined(SPI6_BASE)
    packets<6>(" (SPI6)", PinFunction::af8);
#else
    print(serial, "  SPI6: compiled out, not on this part", crlf);
#endif
}

// =============================================================================
// e - MASRX
// =============================================================================

template <uint8_t N>
void masrx(const char* name, PinFunction af) {
    using S = Spi<N>;
    SoloSck::function(af, {.speed = PinSpeed::medium});
    SoloMiso::function(af, {.pull = PinPull::up});
    for (bool suspend : {true, false}) {
        raw_on<N>();
        (void)S::configure(SpiConfig{.clock = SpiClock::div64,
                                     .communication = SpiCommunication::receive_only,
                                     .keep_outputs = true,
                                     .receive_suspend = suspend});
        (void)S::size(0);
        (void)S::enable();
        S::start();
        // 40 frames at /64 (500 kHz): 640 us; the FIFO holds 16 or 8.
        brio::spin_us<Ruler>(640);
        const uint32_t sr = S::status();
        uint32_t frames = 0;
        bool ones = true;
        while (frames < 64u && (S::status() & (SPI_SR_RXWNE | SPI_SR_RXPLVL)) != 0u) {
            ones = ones && *S::rxdr8() == 0xFFu;
            ++frames;
        }
        print(serial, "  ", name, suspend ? " MASRX: SR " : " no MASRX: SR ", hex(sr), ", frames standing ",
              frames, crlf);
        if (suspend) {
            bench.verdict("a receive-only master with MASRX stops on a full FIFO: SUSP, no OVR, the FIFO's worth "
                          "of frames, every one the pull's",
                          name, (sr & SPI_SR_SUSP) != 0u && (sr & SPI_SR_OVR) == 0u && frames == S::fifo_bytes && ones);
            S::suspend();
            S::clear(SPI_SR_SUSP);
        } else {
            bench.verdict("without MASRX the clock runs on and OVR rises (the frames past the FIFO lost)", name,
                          (sr & SPI_SR_OVR) != 0u && (sr & SPI_SR_SUSP) == 0u);
            S::suspend();
            (void)brio::wait_until<Ruler>([] { return (S::status() & SPI_SR_SUSP) != 0u; }, 1000);
        }
        S::disable();
    }
    S::reset();
    S::bus_clock(false);
    SoloSck::release();
    SoloMiso::release();
}

void te_masrx() {
    masrx<1>(" (SPI1)", PinFunction::af5);
#if defined(SPI6_BASE)
    masrx<6>(" (SPI6)", PinFunction::af8);
#else
    print(serial, "  SPI6: compiled out, not on this part", crlf);
#endif
}

// =============================================================================
// f - the CRC
// =============================================================================

/// The CRC the block computes over `frames` frames of `bits`, MSB first,
/// unreflected, from zero: polynomial `poly` of `len` bits (its top bit
/// implied), the register `len` bits wide (58.5.3).
uint32_t crc_ref(const uint32_t* frames, uint16_t n, uint8_t bits, uint32_t poly, uint8_t len) {
    const uint32_t top = 1u << (len - 1u);
    const uint32_t mask = len == 32u ? 0xFFFF'FFFFu : ((1u << len) - 1u);
    uint32_t crc = 0;
    for (uint16_t i = 0; i < n; ++i) {
        for (int8_t b = static_cast<int8_t>(bits - 1); b >= 0; --b) {
            const bool in = ((frames[i] >> b) & 1u) != 0u;
            const bool msb = (crc & top) != 0u;
            crc = (crc << 1) & mask;
            if (in != msb) {
                crc ^= poly & mask;
            }
        }
    }
    return crc;
}

template <uint8_t N>
bool crc_case(const char* name, uint8_t bits, uint32_t polyreg, bool full, uint32_t poly, uint8_t len) {
    using S = Spi<N>;
    S::reset();
    const bool cfg = S::configure(SpiConfig{.bits = static_cast<SpiDataSize>(bits - 1u),
                                            .clock = SpiClock::div16,
                                            .crc = true,
                                            .crc_bits = bits,
                                            .crc_polynomial = polyreg,
                                            .crc_full = full,
                                            .keep_outputs = true});
    constexpr uint16_t n = 12;
    uint32_t sent[n];
    uint32_t got[n];
    uint32_t seed = 0xC0FFEEu + bits;
    const uint32_t fmask = bits == 32u ? 0xFFFF'FFFFu : ((1u << bits) - 1u);
    for (uint16_t i = 0; i < n; ++i) {
        sent[i] = xorshift(seed) & fmask;
    }
    (void)S::size(n);
    (void)S::enable();
    S::start();
    uint16_t w = 0, r = 0;
    const uint32_t t0 = CycleCounter::now();
    while (r < n && CycleCounter::now() - t0 < 2'500'000u) {
        const uint32_t sr = S::status();
        if (w < n && (sr & SPI_SR_TXP) != 0u && static_cast<uint16_t>(w - r) < 4u) {
            if (bits <= 8u) {
                *S::txdr8() = static_cast<uint8_t>(sent[w]);
            } else if (bits <= 16u) {
                *S::txdr16() = static_cast<uint16_t>(sent[w]);
            } else {
                *S::txdr32() = sent[w];
            }
            ++w;
        }
        if ((sr & (SPI_SR_RXP | SPI_SR_EOT)) != 0u && r < w) {
            got[r++] = bits <= 8u ? *S::rxdr8() : (bits <= 16u ? *S::rxdr16() : *S::rxdr32());
        }
    }
    const bool eot = brio::wait_until<Ruler>([] { return (S::status() & SPI_SR_EOT) != 0u; }, 10'000);
    const uint32_t lmask = len == 32u ? 0xFFFF'FFFFu : ((1u << len) - 1u);
    const uint32_t txc = S::tx_crc() & lmask;
    const uint32_t rxc = S::rx_crc() & lmask;
    const uint32_t want_tx = crc_ref(sent, n, bits, poly, len);
    const uint32_t want_rx = crc_ref(got, r, bits, poly, len);
    const bool crce = (S::status() & SPI_SR_CRCE) != 0u;
    // The CRC frame received is the pull's all-ones in CRCSIZE bits: CRCE
    // rises unless the computation over the received frames is all ones.
    const bool want_crce = want_rx != (len == 32u ? 0xFFFF'FFFFu : ((1u << len) - 1u));
    S::disable();
    print(serial, "  ", name, " ", bits, "-bit frames: TXCRC ", hex(txc), " (computed ", hex(want_tx), "), RXCRC ",
          hex(rxc), " (computed ", hex(want_rx), "), CRCE ", crce, crlf);
    return cfg && eot && r == n && txc == want_tx && rxc == want_rx && crce == want_crce;
}

void tf_crc() {
    SoloSck::function(PinFunction::af5, {.speed = PinSpeed::medium});
    SoloMiso::function(PinFunction::af5, {.pull = PinPull::up});
    SoloMosi::function(PinFunction::af5, {.speed = PinSpeed::medium});
    raw_on<1>();
    const bool c8 = crc_case<1>("SPI1", 8, 0x107u, false, 0x07u, 8);
    const bool c16 = crc_case<1>("SPI1", 16, 0x11021u, false, 0x1021u, 16);
    const bool c32 = crc_case<1>("SPI1", 32, 0x04C1'1DB7u, true, 0x04C1'1DB7u, 32);
    Spi<1>::reset();
    Spi<1>::bus_clock(false);
    bench.verdict("SPI1: TXCRC and RXCRC equal the computation over the frames sent and received, CRCE as "
                  "predicted, at 8, 16 and 32 bits (CRC33_17 for the 33-bit polynomial)",
                  c8 && c16 && c32);
#if defined(SPI6_BASE)
    SoloSck::function(PinFunction::af8, {.speed = PinSpeed::medium});
    SoloMiso::function(PinFunction::af8, {.pull = PinPull::up});
    SoloMosi::function(PinFunction::af8, {.speed = PinSpeed::medium});
    raw_on<6>();
    const bool d8 = crc_case<6>("SPI6", 8, 0x107u, false, 0x07u, 8);
    const bool d16 = crc_case<6>("SPI6", 16, 0x1021u, true, 0x1021u, 16);
    Spi<6>::reset();
    Spi<6>::bus_clock(false);
    bench.verdict("SPI6: the same at 8 bits, and at 16 with CRC33_17 for the 17-bit polynomial (58.5.3's "
                  "example)",
                  d8 && d16);
#else
    print(serial, "  SPI6: compiled out, not on this part", crlf);
#endif
    // 58.5.3: with the CRC on, TSIZE cannot be 0xFFFF.
    raw_on<1>();
    const bool crc_on = Spi<1>::configure(SpiConfig{.crc = true, .crc_bits = 8, .crc_polynomial = 0x107u,
                                                    .keep_outputs = true});
    const bool refused = !Spi<1>::size(0xFFFF) && Spi<1>::size() == 0u && Spi<1>::size(0xFFFE);
    const bool crc_off = Spi<1>::configure(SpiConfig{.keep_outputs = true});
    const bool taken = Spi<1>::size(0xFFFF) && Spi<1>::size() == 0xFFFFu;
    Spi<1>::reset();
    Spi<1>::bus_clock(false);
    bench.verdict("size() refuses TSIZE 0xFFFF with the CRC on (58.5.3) and takes it without",
                  crc_on && refused && crc_off && taken);
    SoloSck::release();
    SoloMiso::release();
    SoloMosi::release();
}

// =============================================================================
// g - AFCNTR
// =============================================================================

void tg_afcntr() {
    using S = Spi<1>;
    raw_on<1>();
    bool keeps = true;
    bool follows = true;
    for (bool cpol : {false, true}) {
        for (bool afcntr : {true, false}) {
            S::reset();
            (void)S::configure(SpiConfig{.mode = cpol ? SpiMode::mode2 : SpiMode::mode0, .keep_outputs = afcntr});
            // The pad's own pull opposite the polarity: a pad nobody drives
            // reads it.
            SoloSck::function(PinFunction::af5, {.pull = cpol ? PinPull::down : PinPull::up});
            brio::spin_us<Ruler>(20);
            const bool level = SoloSck::read();
            if (afcntr) {
                keeps = keeps && level == cpol;
            } else {
                follows = follows && level == !cpol;
            }
            print(serial, "  CPOL ", cpol, " AFCNTR ", afcntr, ": SCK pad reads ", level, crlf);
        }
    }
    bench.verdict("a disabled host with AFCNTR drives SCK at its polarity against the pad's opposite pull "
                  "(58.11.4)",
                  keeps);
    bench.verdict("without AFCNTR the disabled block lets the pad go: it reads its own pull", follows);
    S::reset();
    S::bus_clock(false);
    SoloSck::release();
}

// =============================================================================
// h - MODF
// =============================================================================

void th_modf() {
    using S = Spi<1>;
    raw_on<1>();
    HwNss::function(PinFunction::af5, {.pull = PinPull::down});
    brio::spin_us<Ruler>(20);
    const bool cfg = S::configure(SpiConfig{.nss = SpiNss::hardware_input});
    brio::spin_us<Ruler>(10);
    const uint32_t sr_cfg = S::status();
    const bool en = S::enable();
    brio::spin_us<Ruler>(10);
    const uint32_t sr = S::status();
    const uint32_t cfg2 = S::regs().CFG2;
    const bool spe = S::enabled();
    const bool refused = !S::enable() && !S::enabled();
    print(serial, "  NSS input pulled low: SR ", hex(sr_cfg), " once configured (SPE clear), enable() ", en,
          ", then SR ", hex(sr), " CFG2 ", hex(cfg2), " SPE ", spe, crlf);
    bench.verdict("a master whose select input goes active: MODF, MASTER and SPE cleared (58.5.2)",
                  cfg && (sr & SPI_SR_MODF) != 0u && (cfg2 & SPI_CFG2_MASTER) == 0u && !spe);
    bench.verdict("SPE refused while MODF stands", refused);
    HwNss::pull(PinPull::up);
    brio::spin_us<Ruler>(10);
    S::clear(SPI_SR_MODF);
    const uint32_t sr_clear = S::status();
    S::regs().CFG2 = SPI_CFG2_MASTER;
    const uint32_t cfg2_back = S::regs().CFG2;
    const bool en2 = S::enable();
    brio::spin_us<Ruler>(10);
    const uint32_t sr_back = S::status();
    print(serial, "  input high, MODFC: SR ", hex(sr_clear), "; MASTER written: CFG2 ", hex(cfg2_back),
          "; enable() ", en2, ", SR ", hex(sr_back), ", SPE ", S::enabled(), crlf);
    bench.verdict("MODFC clears it; with the input inactive and MASTER set again the host enables",
                  en2 && S::enabled() && (sr_back & SPI_SR_MODF) == 0u);
    S::disable();
    S::reset();
    S::bus_clock(false);
    HwNss::release();
}

// =============================================================================
// i - the hardware select output
// =============================================================================

void ti_hardware_nss() {
    using S = Spi<1>;
    raw_on<1>();
    SoloSck::function(PinFunction::af5, {.speed = PinSpeed::medium});
    SoloMiso::function(PinFunction::af5, {.pull = PinPull::up});
    SoloMosi::function(PinFunction::af5, {.speed = PinSpeed::medium});
    HwNss::function(PinFunction::af5, {.pull = PinPull::down, .speed = PinSpeed::medium});
    // What the select's pad does at the configuration itself: the pad pulled
    // up (an undriven pad reads high), CFG2 written with SSOE and AFCNTR, the
    // pad sampled at the core's pace for 30 us, then SPE set and 30 us more.
    HwNss::pull(PinPull::up);
    S::reset();
    brio::spin_us<Ruler>(20);
    uint32_t low_cfg = 0, low_en = 0, first_low = 0xFFFF'FFFFu, last_low = 0;
    {
        InterruptGuard g;
        (void)S::configure(SpiConfig{.clock = SpiClock::div256, .nss = SpiNss::hardware_output,
                                     .keep_outputs = true});
        const uint32_t t0 = CycleCounter::now();
        while (CycleCounter::now() - t0 < 7500u) {
            if (!HwNss::read()) {
                const uint32_t t = CycleCounter::now() - t0;
                ++low_cfg;
                first_low = t < first_low ? t : first_low;
                last_low = t;
            }
        }
        (void)S::size(4);
        (void)S::enable();
        const uint32_t t1 = CycleCounter::now();
        while (CycleCounter::now() - t1 < 7500u) {
            if (!HwNss::read()) {
                ++low_en;
            }
        }
    }
    print(serial, "  SSOE and AFCNTR written: the select's pad read low ", low_cfg, " times in 30 us (from ",
          first_low == 0xFFFF'FFFFu ? 0u : first_low, " to ", last_low, " cycles); after SPE ", low_en, " times",
          crlf);
    bench.verdict("the select's pad stays inactive through SSOE's configuration and the enable (read every few "
                  "cycles for 30 us each)",
                  low_cfg == 0u && low_en == 0u);
    HwNss::pull(PinPull::down);
    // SSOE: NSS low from CSTART to EOT. /256: 64 us a frame, read by polling.
    const bool high_enabled = HwNss::read();
    for (uint8_t i = 0; i < 4u; ++i) {
        *S::txdr8() = i;
    }
    // 100 us (12 SCK periods) with frames standing and no CSTART.
    brio::spin_us<Ruler>(100);
    const bool high_before = HwNss::read();
    const uint16_t ct_before = S::remaining();
    print(serial, "  SSOE, SPE set: NSS high ", high_enabled, "; four frames written, 100 us later, no CSTART: NSS "
          "high ", high_before, ", CTSIZE ", ct_before, crlf);
    S::start();
    // NSS sampled every 8 us (one SCK period at /256) through the run.
    char trace[48] = {};
    bool low_during = false;
    for (uint8_t i = 0; i < 40u; ++i) {
        const bool lv = HwNss::read();
        trace[i] = lv ? '1' : '0';
        low_during = low_during || !lv;
        brio::spin_us<Ruler>(8);
    }
    const uint32_t sr_during = S::status();
    print(serial, "  NSS every 8 us from CSTART: ", static_cast<const char*>(trace), crlf);
    const bool eot = brio::wait_until<Ruler>([] { return (S::status() & SPI_SR_EOT) != 0u; }, 2000);
    brio::spin_us<Ruler>(20);
    const bool high_after = HwNss::read();
    S::disable();
    print(serial, "  SSOE: NSS high before CSTART ", high_before, ", low during ", low_during, " (SR ",
          hex(sr_during), "), EOT ", eot, ", high after ", high_after, crlf);
    bench.verdict("SSOE: NSS inactive before CSTART, active through the run, inactive after EOT (58.4.7 a)",
                  high_before && low_during && eot && high_after);

    // SSOM with MIDI = 4: three pulses between four frames, each 3 SCK periods.
    S::reset();
    (void)S::configure(SpiConfig{.clock = SpiClock::div256, .nss = SpiNss::hardware_pulse, .keep_outputs = true,
                                 .frame_gap = 4});
    (void)S::size(4);
    (void)S::enable();
    for (uint8_t i = 0; i < 4u; ++i) {
        *S::txdr8() = i;
    }
    uint32_t rises = 0;
    bool last = HwNss::read();
    S::start();
    const uint32_t t0 = CycleCounter::now();
    while ((S::status() & SPI_SR_EOT) == 0u && CycleCounter::now() - t0 < 500'000u) {
        const bool now = HwNss::read();
        if (now && !last) {
            ++rises;
        }
        last = now;
    }
    S::disable();
    print(serial, "  SSOM, MIDI 4, four frames: NSS rose ", rises, " times inside the run", crlf);
    bench.verdict("SSOM pulses NSS between frames when MIDI > 1: three pulses for four frames (58.4.7 c)",
                  rises == 3u);

    // MSSI's lead on the board's own pads: NSS's fall to SCK's first edge,
    // at /32 (an SCK period of 1 us, 250 core cycles), MSSI 0 and 6.
    uint32_t lead[2] = {};
    uint32_t turn = 0;   // the longest turn of the two loops, measured: their resolution
    for (uint8_t k = 0; k < 2u; ++k) {
        S::reset();
        (void)S::configure(SpiConfig{.clock = SpiClock::div32, .nss = SpiNss::hardware_output, .keep_outputs = true,
                                     .select_lead = static_cast<uint8_t>(k == 0 ? 0u : 6u)});
        (void)S::size(1);
        (void)S::enable();
        *S::txdr8() = 0x5A;
        InterruptGuard g;
        S::start();
        uint32_t tn = 0;
        uint32_t turns1 = 1;
        uint32_t turns2 = 1;
        const uint32_t ts = CycleCounter::now();
        while (HwNss::read() && CycleCounter::now() - ts < 100'000u) {
            ++turns1;
        }
        tn = CycleCounter::now();
        while (!SoloSck::read() && CycleCounter::now() - ts < 100'000u) {
            ++turns2;
        }
        lead[k] = CycleCounter::now() - tn;
        const uint32_t p1 = (tn - ts + turns1 - 1u) / turns1;
        const uint32_t p2 = (lead[k] + turns2 - 1u) / turns2;
        turn = p1 > turn ? p1 : turn;
        turn = p2 > turn ? p2 : turn;
    }
    S::disable();
    print(serial, "  MSSI 0: NSS to the first SCK edge ", lead[0], " cycles; MSSI 6: ", lead[1],
          " cycles (an SCK period is 250); a turn of the watching loops at most ", turn, " cycles", crlf);
    // Six periods of SCK at /32 from a 32 MHz HSI: 6 x 250 = 1500 cycles.
    // The HSI: DS14258 table 45's calibration (63.7..64.3 MHz at 30 C,
    // 0.47 %), its drift over TJ -20..105 C (1 %) and over VDD (0.12 %):
    // 1.6 % of 1500, 24 cycles. Each lead is the time from the loop that sees
    // NSS low to the loop that sees SCK high, each pad seen at most one turn
    // late, so each lead is off by at most one turn and the difference of
    // two by two: the turn measured in the run (the elapsed time over the
    // turns counted in each loop). 1500 +- (24 + 2 x turn).
    const uint32_t extra = lead[1] - lead[0];
    const uint32_t tol_i = 24u + 2u * turn;
    bench.verdict("MSSI adds its SCK periods before the first edge: 6 x 250 cycles, the HSI's tolerance and a "
                  "loop turn each way allowed (read on own pads)",
                  extra + tol_i >= 1500u && extra <= 1500u + tol_i);
    S::reset();
    S::bus_clock(false);
    SoloSck::release();
    SoloMiso::release();
    SoloMosi::release();
    HwNss::release();
}

// =============================================================================
// k - the cost
// =============================================================================

template <typename H>
uint32_t time_request(uint16_t n, SpiClock c, bool read) {
    {
        InterruptGuard g;
        const uint32_t t0 = CycleCounter::now();
        (void)run_request<H, SoloCs>(tx_buf, read ? rx_buf : nullptr, n, c, SpiMode::mode1, SpiDataSize::bits8,
                                     SpiEngine::polled);
        return CycleCounter::now() - t0;
    }
}

void tk_cost() {
    release_all();
    SoloCs::output(true);
    (void)Solo1::init(clock);
    SoloMiso::pull(PinPull::up);
    for (uint32_t i = 0; i < 1024u; ++i) {
        tx_buf[i] = static_cast<uint8_t>(i);
    }
    constexpr SpiClock rates[] = {SpiClock::div256, SpiClock::div16, SpiClock::div4, SpiClock::div2,
                                  SpiClock::bypass};
    bool keeps = true;
    // The answer is dropped: the timings run masked, so the console's
    // interrupt cannot land in them however long the drain took.
    (void)drain_console();
    print(serial, "  polled, 8-bit frames, mode 1, cycles: F (one frame) | 257 frames | per extra frame | the "
                  "wire's frame",
          crlf);
    for (bool read : {true, false}) {
        for (SpiClock c : rates) {
            (void)time_request<Solo1>(1, c, read);   // the setting written once, outside the timing
            const uint32_t f = time_request<Solo1>(1, c, read);
            const uint32_t t = time_request<Solo1>(257, c, read);
            const uint32_t wire = wire_cycles(spi_division(c), 8);
            const uint32_t per_x16 = (t - f) * 16u / 256u;
            print(serial, read ? "  read  " : "  write ", clock_name(c), ": F ", f, " | ", t, " | ",
                  per_x16 / 16u, (per_x16 % 16u) * 100u / 16u < 10u ? ".0" : ".", (per_x16 % 16u) * 100u / 16u,
                  " | ", wire, crlf);
            // While the loop keeps up the clock runs back to back: 256 frames
            // more cost 256 of the wire's, plus what the start and the end
            // move by - CSTART's and EOT's crossings, two kernel cycles each
            // (8 core cycles each at 7.8 a kernel cycle), and a turn of the
            // loop's end, at most 64 cycles (its 13 instructions with three
            // APB accesses): 80. The wire's frame is the HSI's, within
            // hsi_tolerance_permille: 256 x wire x 1.016 + 80. Judged from /4
            // (8 MHz), where a frame is 250 cycles; at /2 and the bypass the
            // figure is printed.
            if (c != SpiClock::div2 && c != SpiClock::bypass) {
                keeps = keeps && t - f <= 256u * wire * (1000u + hsi_tolerance_permille) / 1000u + 80u;
            }
        }
    }
    bench.verdict("from /4 down, 256 frames more cost the wire's 256 frames (the HSI's drift allowed) and at most "
                  "80 cycles: the FIFO keeps the clock running, reading or writing",
                  keeps);

    // On the engines: one interrupt a request, the start and the vector timed.
    (void)Solo1Dma::init(clock);
    live = Live::solo1;
    for (uint32_t& e : const_cast<uint32_t(&)[4]>(isr_entries)) {
        e = 0;
    }
    uint32_t start_cycles = 0;
    uint32_t total = 0;
    {
        Solo1Dma::Request r{};
        r.cs = SoloCs::ref();
        r.tx = lend<Lease::reply>(static_cast<const uint8_t*>(tx_buf));
        r.rx = lend<Lease::reply>(rx_buf);
        r.len = 256;
        r.clock = SpiClock::div4;
        r.engine = SpiEngine::dma;
        host_done = false;
        (void)Solo1Dma::start(r);   // the setting written once
        (void)brio::wait_until<Ruler>([] { return host_done; }, 10'000);
        isr_entries[0] = 0;
        isr_entries[1] = 0;
        host_done = false;
        const uint32_t t0 = CycleCounter::now();
        const bool sync = Solo1Dma::start(r);
        start_cycles = CycleCounter::now() - t0;
        const bool done = !sync && brio::wait_until<Ruler>([] { return host_done; }, 10'000);
        total = CycleCounter::now() - t0;
        const uint32_t wire = 256u * wire_cycles(4, 8);
        print(serial, "  engines, 256 frames at /4: start() ", start_cycles, " cycles, the vector ", isr_cycles,
              " cycles, the request ", total, " cycles against the wire's ", wire, crlf);
        bench.verdict("one interrupt a request: the receive channel's completion, none from the transmit channel",
                      done && host_status == spi_ok && isr_entries[1] == 1u && isr_entries[0] == 0u);
        bench.verdict("every frame read MISO's pull on the engines", all_bytes(rx_buf, 256, 0xFFu));
        // The engines keep the clock running: the request is the wire (the
        // HSI's tolerance allowed, as above) and the start and the end
        // (start() and the vector, some 480 cycles, CSTART's latency of five
        // SCK periods, 160 cycles at /4, the exception's entry and exit, some
        // 30, EOT's crossing) - within 1000 cycles.
        bench.verdict("the request on the engines takes the wire's time and at most 1000 cycles more",
                      done && total <= wire * (1000u + hsi_tolerance_permille) / 1000u + 1000u);
    }
    // The exception's entry and exit, which the vector's figure leaves out
    // (its first stamp follows the prologue): an empty handler on a spare
    // line (SPI2's, whose interrupt nothing here enables: letter c's SPI2 host
    // is polled), pended from main with a DSB and an
    // ISB behind the store; the least of eight, so a SysTick landing in one
    // is dropped.
    {
        uint32_t entry = 0xFFFF'FFFFu;
        uint32_t leave = 0xFFFF'FFFFu;
        Nvic::enable(SPI2_IRQn);
        for (uint8_t k = 0; k < 8u; ++k) {
            const uint32_t t0 = CycleCounter::now();
            Nvic::set_pending(SPI2_IRQn);
            __DSB();
            __ISB();
            const uint32_t t3 = CycleCounter::now();
            const uint32_t in = spare_in - t0;
            const uint32_t out = t3 - spare_out;
            entry = in < entry ? in : entry;
            leave = out < leave ? out : leave;
        }
        Nvic::disable(SPI2_IRQn);
        print(serial, "  an interrupt's entry ", entry, " cycles (the pend's store, DSB and ISB included) and exit ",
              leave, " cycles, on an empty handler", crlf);
    }
    live = Live::none;
    release_all();
    SoloMiso::pull(PinPull::none);
    SoloCs::release();
}

// =============================================================================
// l - a transfer error, a stall
// =============================================================================

void tl_failures() {
    release_all();
    SoloCs::output(true);
    (void)Solo1Dma::init(clock);
    SoloMiso::pull(PinPull::up);
    live = Live::solo1;
    // The engines' source in the PPB, which no GPDMA master reaches (16.4.17).
    const uint8_t* const nowhere = reinterpret_cast<const uint8_t*>(0xE000'E000u);
    const bool ended = run_request<Solo1Dma, SoloCs>(nowhere, rx_buf, 64, SpiClock::div16, SpiMode::mode0,
                                                     SpiDataSize::bits8, SpiEngine::dma, 0, 10'000);
    const bool fault = ended && host_status == spi_dma_fault && SoloCs::read();
    for (uint32_t i = 0; i < 64u; ++i) {
        rx_buf[i] = 0;
    }
    const bool next = run_request<Solo1Dma, SoloCs>(tx_buf, rx_buf, 64, SpiClock::div16, SpiMode::mode0,
                                                    SpiDataSize::bits8, SpiEngine::dma, 0, 10'000) &&
                      host_status == spi_ok && all_bytes(rx_buf, 64, 0xFFu);
    bench.verdict("a source no GPDMA master reaches: the request ends spi_dma_fault, the select released", fault);
    bench.verdict("the next request runs on a clean block, every frame right (the owed reset paid)", next);

    // A CHANNEL LEFT ENABLED BEHIND THE HOST'S BACK: the state a fault the
    // host never saw would leave. The receive engine started by hand on a
    // block of its own while the host is idle - the last request ended with
    // its receive FIFO emptied, so the block raises no receive request
    // (RXDMAEN stands from init(), the driver's header) and the channel stays
    // enabled, waiting. A request then passes every check the host makes before
    // anything moves (engines_carry()), and the receive channel refuses its
    // block (an enabled channel takes none, its engine's start() reads EN):
    // with nothing moved yet the request ends spi_rejected, the select never
    // lowered, no vector entered, both channels put away; with a command
    // phase run first (polled, two frames) the select had fallen, and the
    // request ends spi_dma_fault with the select raised. Each followed by a
    // request on the engines, exact.
    alignas(4) static uint8_t stray[16];
    const auto leave_channel = [] {
        return Rx1::start(std::span<uint8_t>(stray, sizeof stray)) && DmaChannel<1, 1>::enabled();
    };
    const auto entries = [] { return isr_entries[0] + isr_entries[1]; };
    const bool left1 = leave_channel();
    const uint32_t e1 = entries();
    const bool ended1 = run_request<Solo1Dma, SoloCs>(tx_buf, rx_buf, 64, SpiClock::div16, SpiMode::mode0,
                                                      SpiDataSize::bits8, SpiEngine::dma, 0, 10'000);
    const uint8_t st_rej = host_status;
    const bool rejected = ended1 && st_rej == spi_rejected && SoloCs::read() && entries() == e1 &&
                          !DmaChannel<1, 1>::enabled() && !DmaChannel<1, 0>::enabled();
    for (uint32_t i = 0; i < 64u; ++i) {
        rx_buf[i] = 0;
    }
    const bool after_rej = run_request<Solo1Dma, SoloCs>(tx_buf, rx_buf, 64, SpiClock::div16, SpiMode::mode0,
                                                         SpiDataSize::bits8, SpiEngine::dma, 0, 10'000) &&
                           host_status == spi_ok && all_bytes(rx_buf, 64, 0xFFu);
    const bool left2 = leave_channel();
    const uint32_t e2 = entries();
    bool ended2 = false;
    uint8_t st_cmd = 0;
    {
        static const uint8_t cmd2[2] = {0x2A, 0x2B};
        Solo1Dma::Request r{};
        r.cs = SoloCs::ref();
        r.cmd = lend<Lease::reply>(cmd2);
        r.cmd_len = 2;
        r.tx = lend<Lease::reply>(static_cast<const uint8_t*>(tx_buf));
        r.rx = lend<Lease::reply>(rx_buf);
        r.len = 64;
        r.clock = SpiClock::div16;
        r.engine = SpiEngine::dma;
        host_done = false;
        const SpiStart answer = Solo1Dma::start(r);
        ended2 = answer.ended;
        st_cmd = answer.status;
    }
    const bool faulted = ended2 && st_cmd == spi_dma_fault && SoloCs::read() && entries() == e2 &&
                         !DmaChannel<1, 1>::enabled() && !DmaChannel<1, 0>::enabled();
    for (uint32_t i = 0; i < 64u; ++i) {
        rx_buf[i] = 0;
    }
    const bool after_cmd = run_request<Solo1Dma, SoloCs>(tx_buf, rx_buf, 64, SpiClock::div16, SpiMode::mode0,
                                                         SpiDataSize::bits8, SpiEngine::dma, 0, 10'000) &&
                           host_status == spi_ok && all_bytes(rx_buf, 64, 0xFFu);
    print(serial, "  a receive channel left enabled: start() answered ", st_rej, " (spi_rejected ", spi_rejected,
          "); with a command phase ", st_cmd, " (spi_dma_fault ", spi_dma_fault, ")", crlf);
    bench.verdict("a receive channel left enabled behind the host: the request ends spi_rejected inside start(), "
                  "the select never lowered, no vector, both channels put away",
                  left1 && rejected);
    bench.verdict("... and after a command phase spi_dma_fault inside start(), the select raised, no vector, both "
                  "channels put away",
                  left2 && faulted);
    bench.verdict("the request after each runs exact on the engines", after_rej && after_cmd);
    live = Live::none;
    release_all();

    // A stall: the kernel clock disabled (a reserved SPI1SEL code), so the
    // master never clocks; the polled bound runs out.
    (void)Solo1::init(clock);
    SoloMiso::pull(PinPull::up);
    Spi<1>::kernel_clock(7);
    const uint32_t t0 = CycleCounter::now();
    (void)run_request<Solo1, SoloCs>(tx_buf, rx_buf, 16, SpiClock::div16, SpiMode::mode0, SpiDataSize::bits8,
                                     SpiEngine::polled);
    const uint32_t wall = CycleCounter::now() - t0;
    const bool stalled = host_status == spi_stalled && SoloCs::read();
    // The bound: (16 + 2) frames of 8 bits at /16 = 18 x 1000 cycles, in polls
    // of at least one cycle: the stall lasts at least that.
    const uint32_t bound = 18u * wire_cycles(16, 8);
    print(serial, "  the stall: ", wall, " cycles, the bound ", bound, " polls", crlf);
    Spi<1>::kernel_clock(4);
    const bool after = run_request<Solo1, SoloCs>(tx_buf, rx_buf, 16, SpiClock::div16, SpiMode::mode0,
                                                  SpiDataSize::bits8, SpiEngine::polled) &&
                       host_status == spi_ok && all_bytes(rx_buf, 16, 0xFFu);
    bench.verdict("with the kernel clock off a polled request ends spi_stalled, the select released, no sooner "
                  "than its bound",
                  stalled && wall >= bound);
    bench.verdict("the clock back, the next request runs exact (the stall reset the block)", after);

    // recover(): a request on the engines that never ends (the kernel clock
    // off again: the master never clocks, no channel completes) holds the
    // host busy; recover(), the arbiter's verb after its timeout, raises the
    // select and puts the block and the engines back, and the next request
    // on the same host, with no init(), runs exact.
    (void)Solo1Dma::init(clock);
    SoloMiso::pull(PinPull::up);
    live = Live::solo1;
    Spi<1>::kernel_clock(7);
    bool hung = false;
    bool busy = false;
    {
        Solo1Dma::Request r{};
        r.cs = SoloCs::ref();
        r.tx = lend<Lease::reply>(static_cast<const uint8_t*>(tx_buf));
        r.rx = lend<Lease::reply>(rx_buf);
        r.len = 64;
        r.clock = SpiClock::div16;
        r.engine = SpiEngine::dma;
        host_done = false;
        const bool async = !Solo1Dma::start(r);
        brio::spin_us<Ruler>(2000);
        hung = async && !host_done && !SoloCs::read();
        const SpiStart again = Solo1Dma::start(r);
        busy = again.ended && again.status == spi_rejected;
    }
    const bool recovered = Solo1Dma::recover() && SoloCs::read() && !host_done;
    Spi<1>::kernel_clock(4);
    for (uint32_t i = 0; i < 64u; ++i) {
        rx_buf[i] = 0;
    }
    const bool resumed = run_request<Solo1Dma, SoloCs>(tx_buf, rx_buf, 64, SpiClock::div16, SpiMode::mode0,
                                                       SpiDataSize::bits8, SpiEngine::dma, 0, 10'000) &&
                         host_status == spi_ok && all_bytes(rx_buf, 64, 0xFFu);
    live = Live::none;
    bench.verdict("a request on the engines that never ends holds the host busy (the next start() refused), the "
                  "select low",
                  hung && busy);
    bench.verdict("recover() raises the select and the next request on the same host, with no init(), runs exact",
                  recovered && resumed);

    // A RDY host whose client never says ready: SPI3 on the same pads, its
    // RDY on PA0 with no wire, init() pulling the pad toward not ready. The
    // request ends spi_stalled no sooner than its bound - 18 frames of the
    // wire and Config::ready_wait_min_us = 1000 at 250 polls a microsecond,
    // in polls of at least a cycle - and the pad pulled to the ready level
    // lets the next request run. Both polarities (RDIOP).
    for (bool low : {false, true}) {
        release_all();
        SoloCs::output(true);
        const bool ok = Solo3R::init(clock, Solo3R::Config{.ready_wait_min_us = 1000, .ready_active_low = low});
        SoloMiso::pull(PinPull::up);
        brio::spin_us<Ruler>(20);
        const uint32_t t1 = CycleCounter::now();
        (void)run_request<Solo3R, SoloCs>(tx_buf, rx_buf, 16, SpiClock::div16, SpiMode::mode0, SpiDataSize::bits8,
                                          SpiEngine::polled);
        const uint32_t held = CycleCounter::now() - t1;
        const bool stall = host_status == spi_stalled && SoloCs::read();
        const uint32_t polls = 18u * wire_cycles(16, 8) + 1000u * (SysClock::hz / 1'000'000u);
        print(serial, "  RDY ready level ", low ? "low" : "high", ", the pad at its pull: held ", held,
              " cycles for a bound of ", polls, " polls (", held / polls,
              (held % polls) * 100u / polls < 10u ? ".0" : ".", (held % polls) * 100u / polls,
              " cycles a poll)", crlf);
        SoloRdy::pull(low ? PinPull::down : PinPull::up);
        brio::spin_us<Ruler>(20);
        for (uint32_t i = 0; i < 16u; ++i) {
            rx_buf[i] = 0;
        }
        const bool go = run_request<Solo3R, SoloCs>(tx_buf, rx_buf, 16, SpiClock::div16, SpiMode::mode0,
                                                    SpiDataSize::bits8, SpiEngine::polled) &&
                        host_status == spi_ok && all_bytes(rx_buf, 16, 0xFFu);
        bench.verdict("a RDY host's pad at its pull (not ready): the request ends spi_stalled, the select released, "
                      "no sooner than its bound",
                      low ? " (ready low)" : " (ready high)", ok && stall && held >= polls);
        bench.verdict("the pad pulled to the ready level: the next request runs exact (SPI3)",
                      low ? " (ready low)" : " (ready high)", go);
    }
    release_all();
    SoloRdy::release();
    SoloMiso::pull(PinPull::none);
    SoloCs::release();
}

// =============================================================================
// o - a starved receive channel on the engines
// =============================================================================

/// One request's outcome under letter o's stage.
struct Starved {
    bool control;     ///< the same request with no hold: spi_ok, every frame read, within its bound
    bool held;        ///< SUSPF read while the hold stood: the receive channel stopped taking frames
    bool ended;       ///< the staged request ended within 10 ms
    uint32_t span;    ///< start() to the end seen, cycles
    uint32_t hold;    ///< the hold, cycles
    uint32_t bound;   ///< the derived bound on span
    uint32_t sr;      ///< the SPI's SR at the end of the hold
    uint32_t wrong;   ///< bytes of the zeroed buffer not MISO's pull after the staged request
    uint8_t status;   ///< the staged request's status
    bool exact;       ///< not ended spi_ok, or ended spi_ok with every frame MISO's pull
    bool next;        ///< the request after it ran exact
};

/// One request of `frames` frames (1024 bytes) on host H with its engines, at
/// rate `c`, MISO at its pull-up.
template <typename H>
typename H::Request starved_request(uint16_t frames, SpiDataSize bits, SpiClock c) {
    typename H::Request r{};
    r.cs = SoloCs::ref();
    r.tx = lend<Lease::reply>(static_cast<const uint8_t*>(tx_buf));
    r.rx = lend<Lease::reply>(rx_buf);
    r.len = frames;
    r.clock = c;
    r.mode = SpiMode::mode0;
    r.bits = bits;
    r.engine = SpiEngine::dma;
    return r;
}

/// A request of `sck` SCK periods at rate `c` of the HSI at 32 MHz (7.8125
/// core cycles a kernel cycle), at the HSI's slowest
/// (hsi_tolerance_permille), plus letter k's 1000 cycles for the start and
/// the end (start(), CSTART's latency, the vector, the exception, EOT's
/// crossing). CSTART's latency is some five SCK periods (letter i), inside
/// the 1000 cycles only at a fast rate - 39 cycles at the bypass, 78 at /2,
/// letter o's rates; at a slow rate it is counted in `sck` (letter x's
/// 40 000 cycles at /256).
constexpr uint32_t starved_bound(SpiClock c, uint32_t sck) {
    return wire_cycles(spi_division(c), sck) * (1000u + hsi_tolerance_permille) / 1000u + 1000u;
}

uint32_t bytes_not(const uint8_t* p, uint32_t n, uint8_t v) {
    uint32_t k = 0;
    for (uint32_t i = 0; i < n; ++i) {
        k += p[i] != v ? 1u : 0u;
    }
    return k;
}

/// Letter o's stage on host H (SPI N), its receive channel RxCh, at rate
/// `c`: a control request, then the same request with the receive channel
/// suspended (CxCR.SUSP, 16.4.4) right behind start() for 100 us - 400
/// frames of 8 bits at the bypass, 400 of 4 bits at /2, against a receive
/// FIFO of 16 frames at most - and resumed; then a request that must run
/// exact.
template <typename H, uint8_t N, typename RxCh>
Starved starve_once(Live which, SpiDataSize bits, SpiClock c) {
    Starved o{};
    release_all();
    SoloCs::output(true);
    (void)H::init(clock);
    SoloMiso::pull(PinPull::up);
    live = which;
    const uint8_t b = spi_data_bits(bits);
    // The pull's level in every received bit, the unused bits of a frame
    // narrower than its byte zero (58.4.9, letter c).
    const uint8_t pull = b < 8u ? static_cast<uint8_t>((1u << b) - 1u) : uint8_t{0xFF};
    const uint16_t frames = static_cast<uint16_t>(1024u / spi_access_bytes(b));
    const uint32_t wire = starved_bound(c, static_cast<uint32_t>(frames) * b);
    const typename H::Request r = starved_request<H>(frames, bits, c);
    // The control, which also writes the setting outside the timed request.
    for (uint32_t i = 0; i < 1024u; ++i) {
        rx_buf[i] = 0;
    }
    host_done = false;
    uint32_t t0 = CycleCounter::now();
    const bool control_async = !H::start(r);
    const bool control_ended = control_async && brio::wait_until<Ruler>([] { return host_done; }, 10'000);
    const uint32_t control_span = CycleCounter::now() - t0;
    o.control = control_ended && host_status == spi_ok && control_span <= wire && all_bytes(rx_buf, 1024, pull);

    for (uint32_t i = 0; i < 1024u; ++i) {
        rx_buf[i] = 0;
    }
    DMA_Channel_TypeDef& ch = RxCh::regs();
    host_done = false;
    t0 = CycleCounter::now();
    const bool async = !H::start(r);
    // SUSP written with EN clear, as DmaChannel::reset() writes it: a write
    // of EN = 0 is ignored on a running channel (16.8.9), and a channel that
    // ended is not enabled again. Resumed the same way.
    const uint32_t cr = ch.CCR;
    ch.CCR = (cr & ~DMA_CCR_EN) | DMA_CCR_SUSP;
    const uint32_t h0 = CycleCounter::now();
    brio::spin_us<Ruler>(100);
    o.held = (ch.CSR & DMA_CSR_SUSPF) != 0u;
    o.sr = Spi<N>::status();
    ch.CCR = cr & ~(DMA_CCR_EN | DMA_CCR_SUSP);
    o.hold = CycleCounter::now() - h0;
    ch.CFCR = DMA_CFCR_SUSPF;
    o.ended = async && brio::wait_until<Ruler>([] { return host_done; }, 10'000);
    o.span = CycleCounter::now() - t0;
    // The bound: the wire and letter k's start and end, and the hold, which
    // the request's end follows by the channel's drain of the FIFO.
    o.bound = wire + o.hold;
    o.status = o.ended ? host_status : uint8_t{0xFF};
    o.wrong = bytes_not(rx_buf, 1024, pull);
    o.exact = !o.ended || host_status != spi_ok || o.wrong == 0u;
    if (!o.ended) {
        // The arbiter's verb after its timeout, so the next request and the
        // letters after this one start on a clean host.
        (void)H::recover();
    }
    for (uint32_t i = 0; i < 1024u; ++i) {
        rx_buf[i] = 0;
    }
    host_done = false;
    const bool next_async = !H::start(r);
    o.next = next_async && brio::wait_until<Ruler>([] { return host_done; }, 10'000) && host_status == spi_ok &&
             all_bytes(rx_buf, 1024, pull);
    live = Live::none;
    H::release();
    return o;
}

void to_starved() {
    struct Case {
        const char* name;
        Starved o;
    };
    // The frames of 4 bits at /2, so that a frame takes the 0.25 us an
    // 8-bit frame takes at the bypass, the pace the control proves the
    // engines keep; the wider frames at the bypass.
    constexpr SpiClock by = SpiClock::bypass;
    constexpr SpiClock half = SpiClock::div2;
    Case cases[] = {
        {"SPI1, 4 bits at /2", starve_once<Solo1Dma, 1, DmaChannel<1, 1>>(Live::solo1, SpiDataSize::bits4, half)},
        {"SPI1, 8 bits", starve_once<Solo1Dma, 1, DmaChannel<1, 1>>(Live::solo1, SpiDataSize::bits8, by)},
        {"SPI1, 16 bits", starve_once<Solo1Dma, 1, DmaChannel<1, 1>>(Live::solo1, SpiDataSize::bits16, by)},
        {"SPI1, 32 bits", starve_once<Solo1Dma, 1, DmaChannel<1, 1>>(Live::solo1, SpiDataSize::bits32, by)},
#if defined(SPI6_BASE)
        {"SPI6, 4 bits at /2", starve_once<Solo6Dma, 6, DmaChannel<1, 3>>(Live::solo6, SpiDataSize::bits4, half)},
        {"SPI6, 8 bits", starve_once<Solo6Dma, 6, DmaChannel<1, 3>>(Live::solo6, SpiDataSize::bits8, by)},
        {"SPI6, 16 bits", starve_once<Solo6Dma, 6, DmaChannel<1, 3>>(Live::solo6, SpiDataSize::bits16, by)},
#endif
    };
    release_all();
    SoloMiso::pull(PinPull::none);
    SoloCs::release();
    bool control = true;
    bool held = true;
    bool ended = true;
    bool exact = true;
    bool next = true;
    for (const Case& c : cases) {
        const Starved& o = c.o;
        print(serial, "  ", c.name, ": hold ", o.hold, " cycles, SUSPF ", o.held ? 1 : 0, ", SR ", hex(o.sr),
              " (OVR ", (o.sr & SPI_SR_OVR) != 0u ? 1 : 0, ", SUSP ", (o.sr & SPI_SR_SUSP) != 0u ? 1 : 0, "); ",
              o.ended ? "ended, status " : "did not end in 10 ms", o.ended ? o.status : 0u, ", ", o.span,
              " cycles for a bound of ", o.bound, "; bytes not the pull ", o.wrong, ", exact ", o.exact ? 1 : 0,
              ", next ", o.next ? 1 : 0, crlf);
        control = control && o.control;
        held = held && o.held;
        // spi_overrun on every case: the hold covers 400 frames, the FIFO
        // holds 16 at most, and
        // with no suspension the clock runs on, so OVR rises every time and
        // the completion reads it.
        ended = ended && o.ended && o.span <= o.bound && o.status == spi_overrun;
        exact = exact && o.exact;
        next = next && o.next;
    }
    bench.verdict("the control: a request of 1024 frames' bytes on the engines ends spi_ok within the wire and "
                  "1000 cycles, every frame MISO's pull",
                  control);
    bench.verdict("the stage: the receive channel suspended (SUSPF) for 100 us, 400 frames against a FIFO of 16 "
                  "frames at most",
                  held);
    bench.verdict("every starved request ends spi_overrun, within the wire, the hold and 1000 cycles", ended);
    bench.verdict("no request ends spi_ok with a byte that is not MISO's pull", exact);
    bench.verdict("the request after the stage runs exact (the reset the overrun owed, or recover(), paid)", next);
}

// =============================================================================
// m - the client's select
// =============================================================================

void tm_client_select() {
    release_all();
    // Active low (the default): init() pulls the NSS pad up, over a pull-down
    // the program left on it before, and nothing drives the pad.
    HwNss::input(PinPull::down);
    const bool i1 = SoloClient::init(clock, {});
    SoloSck::pull(PinPull::down);   // SCK held at mode 0's idle: no frame from a floating pad
    brio::spin_us<Ruler>(20);
    const bool pad1 = HwNss::read();
    const bool sel1 = SoloClient::selected();
    HwNss::pull(PinPull::down);   // the pad's pull now plays a host's active level
    brio::spin_us<Ruler>(20);
    const bool sel1b = SoloClient::selected();
    // Active high: init() pulls the pad down.
    HwNss::pull(PinPull::up);
    const bool i2 = SoloClient::init(clock, {.nss_active_high = true});
    SoloSck::pull(PinPull::down);
    brio::spin_us<Ruler>(20);
    const bool pad2 = HwNss::read();
    const bool sel2 = SoloClient::selected();
    HwNss::pull(PinPull::up);
    brio::spin_us<Ruler>(20);
    const bool sel2b = SoloClient::selected();
    print(serial, "  active low: the pad after init() ", pad1, ", selected() ", sel1, ", pulled down ", sel1b,
          "; active high: the pad after init() ", pad2, ", selected() ", sel2, ", pulled up ", sel2b, crlf);
    bench.verdict("init() pulls the select toward its inactive level (up when active low, down when active high), "
                  "over the program's earlier pull",
                  i1 && i2 && pad1 && !pad2);
    bench.verdict("selected() reads the pad at the configured polarity", !sel1 && sel1b && !sel2 && sel2b);

    // The runs read the select at its polarity too: a receive run waiting with
    // the select active ends `closed` when the next tick moves it inactive.
    uint8_t in[4] = {};
    bool closed_ok = true;
    for (bool high : {false, true}) {
        (void)SoloClient::init(clock, {.nss_active_high = high});
        SoloSck::pull(PinPull::down);
        HwNss::pull(high ? PinPull::up : PinPull::down);   // active
        brio::spin_us<Ruler>(20);
        nss_flip = high ? 1u : 2u;                          // inactive at the next tick
        const auto run = SoloClient::receive(std::span<uint8_t>(in), 25'000'000u);
        nss_flip = 0;
        print(serial, "  a receive run, the select active then inactive (active ", high ? "high" : "low",
              "): count ", run.count, ", end ", static_cast<uint8_t>(run.end), crlf);
        closed_ok = closed_ok && run.end == SoloClient::RunEnd::closed && run.count == 0u;
    }
    bench.verdict("a run waits on the select at its polarity and ends `closed` when it goes inactive, both "
                  "polarities",
                  closed_ok);

    // select() under the software select: SSI equal to SSIOP when selected
    // (58.4.7), the other level when not.
    bool ssi_ok = true;
    for (bool high : {false, true}) {
        (void)SoloClient::init(clock, {.nss = SpiNss::software, .nss_active_high = high});
        SoloClient::select(true);
        const bool on = (Spi<1>::regs().CR1 & SPI_CR1_SSI) != 0u;
        SoloClient::select(false);
        const bool off = (Spi<1>::regs().CR1 & SPI_CR1_SSI) != 0u;
        ssi_ok = ssi_ok && on == high && off == !high;
    }
    bench.verdict("select() writes SSI equal to SSIOP when selecting, the other level when not", ssi_ok);

    // A ZERO BUDGET ENDS AT ONCE (util/spi_bus.hpp, spi_run_budget()): the
    // select inactive on init()'s pull, answer() given spins 0 is taken as a
    // budget of one - it preloads its frames, looks at the select once and
    // ends stalled - where a decrement from zero would wrap and wait some
    // four billion looks. Timed two ways: the DWT, and the tick's
    // milliseconds, which do not wrap inside any run this leg can make (the
    // DWT wraps in 17.2 s at 250 MHz; a wrapped budget at three cycles a
    // look or more takes over 48 s). The bound: the run's path - arm()'s
    // stores, the FIFO's preload, one look - is a few hundred cycles; 10 000
    // (40 us) leaves room for a SysTick and a console entry inside it, and
    // the run straddles one tick at the most.
    {
        (void)SoloClient::init(clock, {});
        static const uint8_t answers[4] = {0x11, 0x22, 0x33, 0x44};
        const uint32_t ms0 = brio::Ticker::millis();
        const uint32_t t0 = Ruler::now();
        const auto run = SoloClient::answer(std::span<const uint8_t>(answers), 0u);
        const uint32_t cycles = Ruler::now() - t0;
        const uint32_t ms = brio::Ticker::millis() - ms0;
        print(serial, "  answer() with a zero budget and no select: end ", static_cast<uint8_t>(run.end), " (stalled is ",
              static_cast<uint8_t>(SoloClient::RunEnd::stalled), "), ", cycles, " core cycles, ", ms, " ms", crlf);
        bench.verdict("a client run given a budget of zero and no select ends stalled at once: at most 10 000 core "
                      "cycles and one tick",
                      run.end == SoloClient::RunEnd::stalled && cycles <= 10'000u && ms <= 1u);
    }

    // arm() refuses 0xFFFF frames with the CRC on (58.5.3).
    (void)SoloClient::init(clock, {.crc = true, .crc_bits = 8, .crc_polynomial = 0x107u});
    const bool arm_refused = !SoloClient::arm(0xFFFF) && SoloClient::arm(0xFFFE);
    bench.verdict("a client's arm() refuses 0xFFFF frames with the CRC on and takes 0xFFFE", arm_refused);

    // per_ck moved off the HSI (CKPERSEL = 01, the CSI): the host and the
    // client of SPI1..3 refuse it at init(); back at 00 both take it.
    SoloClient::release();
    (void)Rcc::kernel_clock(5, RCC_CCIPR5_CKERPSEL_Pos, 2, 1);
    const bool c_refused = !SoloClient::init(clock, {});
    const bool h_refused = !Solo1::init(clock);
    (void)Rcc::kernel_clock(5, RCC_CCIPR5_CKERPSEL_Pos, 2, 0);
    const bool c_taken = SoloClient::init(clock, {});
    SoloClient::release();
    const bool h_taken = Solo1::init(clock);
    bench.verdict("with per_ck moved off the HSI the host's and the client's init() answer false; back on it, true",
                  c_refused && h_refused && c_taken && h_taken);
    release_all();
    SoloClient::release();
    HwNss::release();
}

// =============================================================================
// The peer: spi_link.hpp over the wires
// =============================================================================

/// The command channel: SPI1 at /64 (500 kHz), mode 0; the select the
/// host's own, with 30 us of setup.
constexpr SpiClock link_clock = SpiClock::div64;
uint8_t frame_buf[spilink::max_payload + 8];
uint8_t answer_buf[spilink::answer_bytes];
uint8_t dummy_buf[spilink::answer_bytes];
spilink::Decoder dec;
bool link_quiet = false;

void link_mode() {
    release_all();
    LinkCs::output(true);
    (void)Link1::init(clock);
}

void settle() { brio::spin_us<Ruler>(spilink::settle_ms * 1000u); }

bool link_xfer(const uint8_t* tx, uint8_t* rx, uint16_t n) {
    const bool done = run_request<Link1, LinkCs>(tx, rx, n, link_clock, SpiMode::mode0, SpiDataSize::bits8,
                                                 SpiEngine::polled, 30);
    brio::spin_us<Ruler>(30);
    return done;
}

void send_frame(Op op, const uint8_t* p, uint8_t len) {
    uint8_t n = 0;
    spilink::write_frame(
        [&](uint8_t b) {
            if (n < sizeof frame_buf) {
                frame_buf[n++] = b;
            }
        },
        op, p, len);
    (void)link_xfer(frame_buf, nullptr, n);
}

bool recv_frame(spilink::Frame& out) {
    dec.reset();
    for (uint16_t i = 0; i < spilink::answer_bytes; ++i) {
        dummy_buf[i] = 0;
        answer_buf[i] = 0xEE;
    }
    (void)link_xfer(dummy_buf, answer_buf, spilink::answer_bytes);
    for (uint16_t i = 0; i < spilink::answer_bytes; ++i) {
        if (dec.feed(answer_buf[i]) == spilink::Decoder::Result::frame) {
            out = dec.frame();
            return true;
        }
    }
    return false;
}

const uint8_t no_payload[1] = {0};

bool command(Op op, const uint8_t* p = no_payload, uint8_t len = 0) {
    for (uint8_t k = 0; k < 3; ++k) {
        send_frame(op, p, len);
        settle();
        spilink::Frame f;
        if (recv_frame(f) && f.op == Op::ack && f.len == 2 && f.data[0] == spilink::byte_of(op)) {
            return true;
        }
        link_mode();
        brio::spin_us<Ruler>(400'000);
    }
    if (!link_quiet) {
        print(serial, "    LINK FAILURE op ", hex(spilink::byte_of(op)), ": the first answer bytes ",
              hex(answer_buf[0]), " ", hex(answer_buf[1]), " ", hex(answer_buf[2]), crlf);
    }
    return false;
}

bool query(Op op, spilink::Frame& data) {
    if (!command(op)) {
        return false;
    }
    settle();
    return recv_frame(data);
}

bool peer_report(spilink::Report& r) {
    link_mode();
    for (uint8_t k = 0; k < 4; ++k) {
        spilink::Frame f;
        if (query(Op::report, f) && f.op == Op::report_data && f.len == spilink::report_size) {
            r = spilink::get_report(f.data);
            return true;
        }
        brio::spin_us<Ruler>(60'000);
    }
    return false;
}

bool peer_act(Op op, const spilink::Params& a) {
    link_mode();
    uint8_t p[spilink::params_size];
    spilink::put_params(p, a);
    if (!command(op, p, spilink::params_size)) {
        return false;
    }
    settle();
    return true;
}

/// The second set's peer proof (util/testbench.hpp, "The peer proved
/// first"): a ping spi_peer alone acknowledges with an ack frame, which no
/// echo, loop-back, floating MISO or dark board produces. Two tries;
/// quiet; no verdict.
bool peer_answers() {
    link_quiet = true;
    link_mode();
    for (uint8_t k = 0; k < 2; ++k) {
        if (command(Op::ping)) {
            link_quiet = false;
            return true;
        }
    }
    link_quiet = false;
    print(serial, "  THE PEER DID NOT ANSWER: the other board must run `spi_peer` (its console '0' restores "
                  "the dark client)",
          crlf);
    return false;
}

/// The wire the peer proof names.
constexpr char peer_wire[] = "the SPI link (spi_peer's ping)";

/// Every two-board letter asks first, wherever it runs (by name, or under
/// the second key after the bench's own proof): the peer proof again, and
/// a peer that does not answer is a failing verdict - "no peer answered on
/// <wire>" (util/testbench.hpp's peer()) - never a skip.
bool need_peer() { return bench.peer(peer_answers, peer_wire, false); }

// ---- one exchange, commanded and clocked ------------------------------------------------

struct Exchange {
    uint8_t host = 1;           ///< 1 or 6
    bool ready = false;         ///< the RDY host (SPI1 only)
    bool engines = false;
    uint8_t mode = 0;
    bool wide = false;
    bool lsb = false;
    SpiClock rate = SpiClock::div8;
    uint16_t count = 64;
    uint8_t seed_a = 0x13;
    uint8_t seed_b = 0x57;
    uint8_t flags = 0;          ///< spi_link + spi_link_h5 flags
    uint8_t spare = 0;
    uint8_t aux8 = 0;
    uint16_t aux16 = 0;
    uint16_t ms = 400;
    bool pll = false;           ///< letter w: the host on a PLL output (SPI1 PLL2 P, SPI6 PLL3 Q)
    uint32_t request_cycles = 0;   ///< filled: the host's request, start to end
    uint8_t status = 0;            ///< filled: the host's answer
};

template <typename H>
bool clock_window(Exchange& e) {
    release_all();
    LinkCs::output(true);
    typename H::Config cfg{};
    cfg.ready_wait_min_us = 10'000;
    if (!H::init(clock, cfg)) {
        return false;
    }
    H::bit_order(e.lsb);
    const uint16_t n = e.count;
    const uint32_t t0 = CycleCounter::now();
    const bool done = run_request<H, LinkCs>(tx_buf, rx_buf, n, e.rate, mode_of(e.mode),
                                             e.wide ? SpiDataSize::bits16 : SpiDataSize::bits8,
                                             e.engines ? SpiEngine::dma : SpiEngine::polled, 30, 500'000);
    e.request_cycles = CycleCounter::now() - t0;
    e.status = host_status;
    brio::spin_us<Ruler>(50);
    H::release();
    return done;
}

bool do_exchange(Exchange& e) {
    spilink::Params a{};
    a.cfg = spilink::Cfg{.apply = 1, .mode = e.mode, .dord = static_cast<uint8_t>(e.lsb ? 1u : 0u),
                         .regime = spilink::regime_buffer_wait};
    a.count = e.count;
    a.ms = e.ms;
    a.seed_a = e.seed_a;
    a.seed_b = e.seed_b;
    a.pattern = spilink::pattern_prbs;
    a.flags = e.flags;
    a.spare = static_cast<uint8_t>(e.spare | (e.wide ? spilink::spare_wide : 0u));
    a.aux8 = e.aux8;
    a.aux16 = e.aux16;
    if (!peer_act(Op::exchange, a)) {
        return false;
    }
    spilink::Stream out(a.pattern, e.seed_a);
    const uint16_t bytes = static_cast<uint16_t>(e.wide ? 2u * e.count : e.count);
    for (uint16_t i = 0; i < bytes; ++i) {
        tx_buf[i] = out.next();
        rx_buf[i] = 0xEE;
    }
    bool ok;
#if defined(SPI6_BASE)
    if (e.pll) {
        live = e.host == 6 ? Live::link6pll : Live::link1pll;
        ok = e.host == 6 ? (e.engines ? clock_window<Link6PllDma>(e) : clock_window<Link6Pll>(e))
                         : (e.engines ? clock_window<Link1PllDma>(e) : clock_window<Link1Pll>(e));
    } else if (e.host == 6) {
        live = Live::link6;
        ok = e.engines ? clock_window<Link6Dma>(e) : clock_window<Link6>(e);
    } else if (e.ready) {
#else
    if (e.pll) {   // SPI1 alone: no SPI6 on this part
        live = Live::link1pll;
        ok = e.engines ? clock_window<Link1PllDma>(e) : clock_window<Link1Pll>(e);
    } else if (e.ready) {
#endif
        live = Live::link1r;
        ok = e.engines ? clock_window<Link1RDma>(e) : clock_window<Link1R>(e);
    } else {
        live = Live::link1;
        ok = e.engines ? clock_window<Link1Dma>(e) : clock_window<Link1>(e);
    }
    live = Live::none;
    return ok;
}

/// The host's read-back against the peer's stream.
uint16_t host_mismatches(const Exchange& e, uint16_t& first) {
    uint16_t mism = 0;
    first = 0xFFFF;
    const uint16_t bytes = static_cast<uint16_t>(e.wide ? 2u * e.count : e.count);
    for (uint16_t i = 0; i < bytes; ++i) {
        const uint8_t want = spilink::wide_byte(spilink::pattern_prbs, e.seed_b, i, e.wide, false);
        if (rx_buf[i] != want) {
            if (mism == 0u) {
                first = i;
            }
            ++mism;
        }
    }
    return mism;
}

bool exchange_exact(Exchange& e, spilink::Report& r, bool print_fail = true) {
    const bool ran = do_exchange(e);
    const bool rep = ran && peer_report(r);
    uint16_t first = 0;
    const uint16_t hm = host_mismatches(e, first);
    const bool ok = ran && rep && e.status == spi_ok && hm == 0u && r.mism == 0u && r.count == e.count;
    if (!ok && print_fail) {
        print(serial, "    host SPI", e.host, e.engines ? " dma" : " polled", " mode ", e.mode, e.wide ? " 16" : " 8",
              " ", clock_name(e.rate), ": ran ", ran, " report ", rep, " status ", e.status, " host mism ", hm,
              " (first ", first, ") peer count ", r.count, " mism ", r.mism, " flags ", hex(r.flags), " aux2 ",
              hex(r.aux2), crlf);
    }
    return ok;
}

// =============================================================================
// p - the peer
// =============================================================================

void tp_peer() {
    if (!need_peer()) {
        return;
    }
    bench.verdict("the peer answers a ping", true);
    spilink::Frame f;
    const bool got = query(Op::ident, f) && f.op == Op::ident_data && f.len == spilink::ident_size;
    const spilink::Ident d = got ? spilink::get_ident(f.data) : spilink::Ident{};
    char label[9] = {};
    for (uint8_t i = 0; i < 8; ++i) {
        label[i] = d.label[i];
    }
    print(serial, "  peer ", label, " version ", hex(d.version), crlf);
    bench.verdict(partner_g0 ? "its ident names the STM32G0 peer (kind 0x03), the partner's, and carries the sanity byte"
                             : "its ident names the STM32H5 peer (kind 0x0A) and carries the sanity byte",
                  got && spilink::peer_kind(d.version) == partner && d.sanity == spilink::ident_sanity);
}

// =============================================================================
// q - integrity both ways
// =============================================================================

void tq_integrity() {
    if (!need_peer()) {
        return;
    }
    uint32_t runs = 0, good = 0;
#if defined(SPI6_BASE)
    for (uint8_t host : {1, 6}) {
#else
    // The peer's SPI6 client is asked of an STM32H5 partner alone; the
    // partner names no part, so an STM32H523 peer, which has no SPI6, is
    // asked too and refuses (the file header).
    constexpr bool peer_spi6 = !partner_g0;
    if constexpr (!peer_spi6) {
        print(serial, "  the partner's SPI6 client legs: compiled out, the STM32G0 has no SPI6", crlf);
    }
    for (uint8_t host : {1}) {   // no SPI6 host on this part; the peer's SPI6 client served where it has one
#endif
        for (bool client6 : {false, true}) {
#if !defined(SPI6_BASE)
            if (client6 && !peer_spi6) {
                continue;
            }
#endif
            for (bool engines : {false, true}) {
                for (bool wide : {false, true}) {
                    for (uint8_t m = 0; m < 4u; ++m) {
                        Exchange e{};
                        e.host = host;
                        e.engines = engines;
                        e.wide = wide;
                        e.mode = m;
                        e.flags = client6 ? h5link::flag_spi6 : 0u;
                        e.seed_a = static_cast<uint8_t>(0x11 + m + (wide ? 4 : 0));
                        e.seed_b = static_cast<uint8_t>(0x71 + m + (engines ? 8 : 0));
                        spilink::Report r{};
                        ++runs;
                        if (exchange_exact(e, r)) {
                            ++good;
                        }
                    }
                }
            }
        }
    }
    print(serial, "  64 frames at /8 (4 MHz): ", good, " of ", runs, " exchanges exact at both ends", crlf);
#if defined(SPI6_BASE)
    bench.verdict("SPI1 and SPI6 hosts against SPI1 and SPI6 clients, four modes, 8 and 16 bits, polled and on "
                  "the engines: every frame both ways",
                  good == runs);
#else
    bench.verdict("SPI1 hosts against SPI1 and SPI6 clients, four modes, 8 and 16 bits, polled and on "
                  "the engines: every frame both ways",
                  good == runs);
#endif

    // The rates, SPI1 host against SPI1 client: /32 to /8 judged, /4 printed.
    static_assert(!partner_g0 || kernel_hz / 8u <= g0_judged_hz, "q judges /8 against the STM32G0 peer");
    bool rates_ok = true;
    for (SpiClock c : {SpiClock::div32, SpiClock::div16, SpiClock::div8, SpiClock::div4}) {
        for (bool engines : {false, true}) {
            Exchange e{};
            e.rate = c;
            e.engines = engines;
            e.count = 256;
            spilink::Report r{};
            const bool ok = exchange_exact(e, r, c != SpiClock::div4);
            print(serial, "  256 frames at ", clock_name(c), engines ? " on the engines: " : " polled: ",
                  ok ? "exact" : "NOT exact", crlf);
            if (c != SpiClock::div4) {
                rates_ok = rates_ok && ok;
            }
        }
    }
    bench.verdict("256 frames at /32, /16 and /8, polled and on the engines, exact at both ends", rates_ok);

    // The bit order, a receive-only window and an answer-only window.
    Exchange lsb{};
    lsb.lsb = true;
    spilink::Report r1{};
    bench.verdict("LSB first at both ends: every frame both ways", exchange_exact(lsb, r1));
    Exchange ro{};
    ro.spare = spilink::spare_receive_only;
    spilink::Report r2{};
    const bool ran2 = do_exchange(ro) && peer_report(r2);
    bench.verdict("a receive-only client (MISO dark) gets every frame the host sends", ran2 && r2.mism == 0u &&
                                                                                       r2.count == ro.count);
    Exchange ao{};
    ao.spare = spilink::spare_answer_only;
    spilink::Report r3{};
    const bool ran3 = do_exchange(ao) && peer_report(r3);
    uint16_t first = 0;
    bench.verdict("an answer-only client's answers reach the host exact", ran3 && host_mismatches(ao, first) == 0u);
}

// =============================================================================
// r - RDY
// =============================================================================

void tr_ready() {
    if constexpr (partner_g0) {
        bench.skip_rest("RDY: compiled out, the partner's SPI (the STM32G0's, RM0444 ch. 35) has no RDY output");
        return;
    }
    if (!need_peer()) {
        return;
    }
    // 64 frames at /16 (2 MHz, 4 us a frame); the client stops reading for
    // 2000 us after frame 24.
    constexpr uint16_t pause_us = 2000;
    for (bool engines : {false, true}) {
        Exchange e{};
        e.ready = true;
        e.engines = engines;
        e.rate = SpiClock::div16;
        e.flags = h5link::flag_ready;
        e.aux8 = 24;
        e.aux16 = pause_us;
        spilink::Report r{};
        const bool exact = exchange_exact(e, r);
        const uint32_t us = e.request_cycles / (SysClock::hz / 1'000'000u);
        print(serial, engines ? "  on the engines" : "  polled", ": the request took ", us, " us; at the pause's "
              "end the client had ", r.aux3, " frames received and unread (TSIZE - CTSIZE - read); OVR ",
              (r.aux2 & 0x04) != 0, ", UDR ", (r.aux2 & 0x08) != 0, crlf);
        // After the pause starts the host can clock at most the client's FIFO
        // (16 frames) and the frame in its shifter before RDY stops it, so the
        // 39 frames left after frame 25 cannot finish before the pause ends:
        // the request lasts at least the pause.
        bench.verdict("the client pausing 2 ms mid-run: every frame intact both ways, no overrun or underrun at "
                      "the client",
                      engines ? " (engines)" : " (polled)", exact && (r.aux2 & 0x0C) == 0u);
        bench.verdict("the host suspended for the pause: the request lasted at least 2000 us",
                      engines ? " (engines)" : " (polled)", us >= pause_us);
    }
    // The control: the same client, its RDY ignored by a host without it.
    Exchange c{};
    c.rate = SpiClock::div16;
    c.flags = h5link::flag_ready;
    c.aux8 = 24;
    c.aux16 = pause_us;
    spilink::Report r{};
    const bool ran = do_exchange(c) && peer_report(r);
    uint16_t first = 0;
    const uint16_t hm = host_mismatches(c, first);
    print(serial, "  control without RDY: the client counted ", r.count, " frames, ", r.mism, " wrong, OVR ",
          (r.aux2 & 0x04) != 0, "; the host read ", hm, " wrong", crlf);
    bench.verdict("the control: without RDY the host runs on and the paused client overruns", ran &&
                                                                                          (r.aux2 & 0x04) != 0u);
}

// =============================================================================
// u - the client's underrun
// =============================================================================

void tu_underrun() {
    if constexpr (partner_g0) {
        bench.skip_rest("the client's underrun: compiled out, the partner's SPI (the STM32G0's, RM0444 ch. 35) has "
                        "no UDRDR or UDRCFG");
        return;
    }
    if (!need_peer()) {
        return;
    }
    // Four answers, then UDRDR = 0x5A for the rest of 16 frames.
    Exchange e{};
    e.count = 16;
    e.rate = SpiClock::div16;
    e.flags = h5link::flag_underrun;
    e.aux8 = 4;
    e.aux16 = 0x5A;
    spilink::Report r{};
    const bool ran = do_exchange(e) && peer_report(r);
    print(serial, "  UDRCFG 0, four answers, UDRDR 0x5A: the host read");
    for (uint16_t i = 0; i < 16u; ++i) {
        print(serial, " ", hex(rx_buf[i]));
    }
    print(serial, crlf);
    bool answers = true;
    for (uint16_t i = 0; i < 4u; ++i) {
        answers = answers && rx_buf[i] == spilink::pattern_value(spilink::pattern_prbs, e.seed_b, i);
    }
    // Figure 827: one dummy between the last answer and the pattern.
    bool pattern = true;
    for (uint16_t i = 6; i < 16u; ++i) {
        pattern = pattern && rx_buf[i] == 0x5Au;
    }
    bench.verdict("UDRCFG 0: the four answers, then UDRDR's pattern from the sixth frame on (figure 827's one "
                  "dummy at the fifth), and UDR at the client",
                  ran && answers && pattern && (r.aux2 & 0x08) != 0u && r.mism == 0u);

    Exchange p{};
    p.count = 16;
    p.rate = SpiClock::div16;
    p.flags = h5link::flag_underrun | h5link::flag_repeat;
    p.aux8 = 4;
    spilink::Report r2{};
    const bool ran2 = do_exchange(p) && peer_report(r2);
    print(serial, "  UDRCFG 1, four answers: the host read");
    for (uint16_t i = 0; i < 16u; ++i) {
        print(serial, " ", hex(rx_buf[i]));
    }
    print(serial, crlf, "                          the host sent");
    for (uint16_t i = 0; i < 16u; ++i) {
        print(serial, " ", hex(tx_buf[i]));
    }
    print(serial, crlf);
    // Figure 827: after the last answer the client sends what it received,
    // one frame behind (frame i carries the host's frame i - 1).
    bool repeat = true;
    for (uint16_t i = 5; i < 16u; ++i) {
        repeat = repeat && rx_buf[i] == tx_buf[i - 1u];
    }
    bench.verdict("UDRCFG 1: after the answers the client repeats the host's frames one frame behind (figure 827)",
                  ran2 && repeat && r2.mism == 0u);
}

// =============================================================================
// t - MSSI, MIDI and SSOM, timed by the peer
// =============================================================================

struct Watch {
    uint16_t edges;
    uint32_t lead;
    uint32_t min_gap;
    uint32_t max_gap;
    uint8_t pulses;
    uint32_t last_width;
    uint32_t half;
    uint8_t poll;
    bool ok;
    bool glitch;
    uint32_t early;   ///< the select's first fall to its last fall before the clock
};

/// The spacing of a watched run's three steps, in microseconds: the pads
/// handed to the block (`af_us` before the configuration), the
/// configuration (`cfg_us` before the enable), the enable (`en_us` before
/// the frames and CSTART); and whether the peer's end of the select is
/// pulled up too (watch_nss_pull).
struct Steps {
    uint16_t af_us = 0;
    uint16_t cfg_us = 20;
    uint16_t en_us = 20;
    bool peer_pull = false;
};

/// One watched run: the peer watching, this board a raw SPI1 master on the
/// link's pads with SSOE on PA4 (AF5).
Watch watched(uint8_t mssi, uint8_t midi, bool pulse, uint16_t frames, bool count_pulses, Steps st = {}) {
    Watch w{};
    spilink::Params a{};
    a.aux8 = 8;
    a.ms = 60;
    a.flags = static_cast<uint8_t>((count_pulses ? h5link::watch_count_pulses : 0u) |
                                   (st.peer_pull ? h5link::watch_nss_pull : 0u));
    if (!peer_act(h5link::watch, a)) {
        return w;
    }
    release_all();
    using S = Spi<1>;
    raw_on<1>();
    // The select's pad pulled up: until SSOE drives it, the wire (the peer's
    // input has no pull while it watches) must read inactive.
    LinkCs::function(PinFunction::af5, {.pull = PinPull::up, .speed = PinSpeed::medium});
    LinkSck::function(PinFunction::af5, {.speed = PinSpeed::medium});
    LinkMosi::function(PinFunction::af5, {.speed = PinSpeed::medium});
    if (st.af_us != 0u) {
        brio::spin_us<Ruler>(st.af_us);
    }
    const bool cfg = S::configure(SpiConfig{.clock = SpiClock::div32,
                                            .nss = pulse ? SpiNss::hardware_pulse : SpiNss::hardware_output,
                                            .keep_outputs = true,
                                            .frame_gap = midi,
                                            .select_lead = mssi});
    // The spacing between the configuration, the enable and the start: the
    // peer's stamps then say which an early fall of the select follows.
    brio::spin_us<Ruler>(st.cfg_us);
    (void)S::size(frames);
    (void)S::enable();
    brio::spin_us<Ruler>(st.en_us);
    // The frames first, then CSTART: the select falls on CSTART's crossing
    // (letter i: some five SCK periods after it) and the clock follows from
    // the hardware alone, so the lead the peer times is the block's.
    for (uint16_t i = 0; i < frames; ++i) {
        *S::txdr8() = static_cast<uint8_t>(0xA5u ^ i);
    }
    S::start();
    const bool eot = brio::wait_until<Ruler>([] { return (S::status() & SPI_SR_EOT) != 0u; }, 5000);
    brio::spin_us<Ruler>(count_pulses ? 70'000 : 200);
    S::disable();
    S::reset();
    S::bus_clock(false);
    LinkCs::output(true);
    LinkSck::release();
    LinkMosi::release();
    spilink::Report r{};
    const bool rep = peer_report(r);
    w.edges = r.count;
    w.lead = r.sum;
    w.min_gap = r.mism;
    w.max_gap = static_cast<uint32_t>(r.aux0) | (static_cast<uint32_t>(r.aux1) << 8);
    w.pulses = r.idx;
    w.last_width = 4u * r.aux2;
    w.half = 4u * r.aux3;
    w.poll = r.got;
    w.ok = cfg && eot && rep && (r.flags & spilink::report_ran) != 0u;
    w.glitch = (r.flags & 0x80u) != 0u;
    w.early = 64u * r.exp;
    return w;
}

void tt_timing() {
    if (!need_peer()) {
        return;
    }
    // At /32 an SCK period is 1 us: peer_per_us cycles of the peer's
    // nominal clock (250 on the STM32H5 peer, its crystal's few tens of ppm
    // under a cycle here; 64 on the STM32G0 peer, its counts scaled against
    // its LSE crystal, the tracker's few ppm likewise), the host's HSI within
    // hsi_tolerance_permille (1.6 %) - so d periods measure d x peer_per_us
    // +- (hsi_share() of that + 2 polls), a difference of two stamps being
    // one poll period off at most at each end.
    Watch base = watched(0, 0, false, 4, false);
    Watch m4 = watched(4, 0, false, 4, false);
    Watch m9 = watched(9, 0, false, 4, false);
    print(serial, "  the peer's poll period ", base.poll, " cycles; SCK half period ", base.half, " cycles", crlf);
    print(serial, "  MSSI 0, 4, 9: the select's fall to the first edge ", base.lead, ", ", m4.lead, ", ", m9.lead,
          " cycles; the select fell more than once before the clock: ", base.glitch, m4.glitch, m9.glitch,
          ", the first fall ", base.early, " cycles before the last", crlf);
    const auto near = [](uint32_t got, uint32_t want, uint32_t tol) {
        return got + tol >= want && got <= want + tol;
    };
    const uint32_t p = base.poll;
    bench.verdict("the watcher saw four 8-bit frames (64 edges) each time", base.ok && m4.ok && m9.ok &&
                                                                              base.edges == 64u && m4.edges == 64u &&
                                                                              m9.edges == 64u);
    // 4 x 64 = 256 +- 5 and 9 x 64 = 576 +- 10 of the STM32G0 peer's cycles
    // (4 x 250 = 1000 +- 16 and 9 x 250 = 2250 +- 36 of the STM32H5's), each
    // + 2 polls: hsi_share() is 16 / 1000 of the span, rounded up.
    bench.verdict(partner_g0 ? "MSSI adds its periods before the first edge: 4 and 9 periods of 64 of the peer's "
                               "cycles, measured across the wire"
                             : "MSSI adds its periods before the first edge: 4 and 9 periods of 250 cycles, measured "
                               "across the wire",
                  near(m4.lead - base.lead, 4u * peer_per_us, hsi_share(4u * peer_per_us) + 2u * p) &&
                      near(m9.lead - base.lead, 9u * peer_per_us, hsi_share(9u * peer_per_us) + 2u * p));

    Watch g3 = watched(0, 3, false, 4, false);
    Watch g7 = watched(0, 7, false, 4, false);
    print(serial, "  MIDI 0, 3, 7: the shortest gap between frames ", base.min_gap, ", ", g3.min_gap, ", ",
          g7.min_gap, " cycles; the longest ", base.max_gap, ", ", g3.max_gap, ", ", g7.max_gap, crlf);
    // 3 x 64 = 192 +- 4 and 7 x 64 = 448 +- 8 of the STM32G0 peer's cycles
    // (3 x 250 = 750 +- 12 and 7 x 250 = 1750 +- 28 of the STM32H5's), each
    // + 2 polls.
    bench.verdict(partner_g0 ? "MIDI adds its periods between frames: 3 and 7 periods of 64 of the peer's cycles over "
                               "MIDI 0's gap"
                             : "MIDI adds its periods between frames: 3 and 7 periods of 250 cycles over MIDI 0's gap",
                  g3.ok && g7.ok && near(g3.min_gap - base.min_gap, 3u * peer_per_us, hsi_share(3u * peer_per_us) + 2u * p) &&
                      near(g7.max_gap - base.max_gap, 7u * peer_per_us, hsi_share(7u * peer_per_us) + 2u * p));

    Watch s = watched(0, 4, true, 4, true);
    print(serial, "  SSOM, MIDI 4: the select rose ", s.pulses, " times between the first and the last edge", crlf);
    bench.verdict("SSOM pulses the select between frames: three rises among four frames, seen across the wire",
                  s.ok && s.pulses == 3u);

    // WHERE AN EARLY FALL OF THE SELECT COMES FROM. The three steps spread
    // apart - the pads handed to the block, 12 us, the configuration, 24 us,
    // the enable, 12 us, the frames and CSTART - so the peer's stamp of an
    // early fall, read as its distance to the select's last fall before the
    // clock (the report's exp, 64-cycle units: 0.256 us of the STM32H5 peer,
    // saturating at 65 us; 1 us of the STM32G0 peer's 64 MHz),
    // falls in one step's window: a step T before CSTART puts it at T plus
    // CSTART's own lag to the fall (letter i: some five SCK periods, 5 us at
    // /32, taken as 0 to 10 us): the pads [48, 58] us, the configuration
    // [36, 46], the enable [12, 22]; anything else is printed as elsewhere.
    // Three runs with the peer's end of PA4 floating (this board's pull-up
    // alone, 40 kOhm, until SSOE drives it) and three with the peer's
    // pull-up too (two in parallel, 15 to 25 kOhm). Printed, not judged: the
    // stage is (the peer's revision 4 serves watch_nss_pull; every run timed
    // four frames). The rate seen is the finding.
    spilink::Frame idf;
    const bool idgot = query(Op::ident, idf) && idf.op == Op::ident_data && idf.len == spilink::ident_size;
    const uint16_t peer_ver = idgot ? spilink::get_ident(idf.data).version : uint16_t{0};
    // watch_nss_pull: the STM32H5 peer from its revision 4, the STM32G0 peer
    // from its revision 3 (its first with the instrument ops).
    constexpr uint8_t pull_revision = partner_g0 ? 3u : 4u;
    const bool pull_served = (peer_ver & 0xFFu) >= pull_revision && spilink::peer_kind(peer_ver) == partner;
    bool stage = pull_served;
    for (bool pulled : {false, true}) {
        uint8_t early[4] = {};   // the pads, the configuration, the enable, elsewhere
        uint8_t clean = 0;
        for (uint8_t k = 0; k < 3u; ++k) {
            const Watch e = watched(0, 0, false, 4, false, Steps{.af_us = 12, .cfg_us = 24, .en_us = 12,
                                                                 .peer_pull = pulled});
            stage = stage && e.ok && e.edges == 64u;
            if (!e.glitch) {
                ++clean;
                continue;
            }
            const uint32_t us = e.early / peer_per_us;
            const uint8_t at = (us >= 48u && us <= 58u)   ? 0u
                               : (us >= 36u && us <= 46u) ? 1u
                               : (us >= 12u && us <= 22u) ? 2u
                                                          : 3u;
            ++early[at];
            print(serial, "    ", pulled ? "pulled" : "floating", " run ", k, ": an early fall ", us,
                  " us before the last", crlf);
        }
        print(serial, "  the select with the peer's end ", pulled ? "pulled up" : "floating", ": ", clean,
              " of 3 runs fell once; early falls after the pads ", early[0], ", the configuration ", early[1],
              ", the enable ", early[2], ", elsewhere ", early[3], crlf);
    }
    print(serial, "  the peer's version ", hex(peer_ver), crlf);
    bench.verdict(partner_g0 ? "the early-fall stage: the peer serves watch_nss_pull (revision 3) and timed four frames "
                               "in each of six runs, three with its end of PA4 floating and three pulled up"
                             : "the early-fall stage: the peer serves watch_nss_pull (revision 4) and timed four frames "
                               "in each of six runs, three with its end of PA4 floating and three pulled up",
                  stage);
}

// =============================================================================
// x - ES0565 2.18.2 from the far side
// =============================================================================

/// One command-and-data request on host H at /256, mode `m`, watched by the
/// peer for its shortest pulse (spi_link_h5.hpp, watch_shortest): two frames
/// of command and two of data, the select a GPIO on PA4.
template <typename H>
bool two_phase_watch(uint8_t m, bool engines, uint16_t& edges, uint32_t& width, uint8_t& poll) {
    spilink::Params a{};
    a.aux8 = 8;
    a.ms = 60;
    a.flags = h5link::watch_shortest;
    if (!peer_act(h5link::watch, a)) {
        return false;
    }
    release_all();
    LinkCs::output(true);
    if (!H::init(clock)) {
        return false;
    }
    live = engines ? Live::link1 : Live::none;
    tx_buf[0] = 0x81;
    tx_buf[1] = 0x42;
    tx_buf[2] = 0x24;
    tx_buf[3] = 0x18;
    typename H::Request r{};
    r.cs = LinkCs::ref();
    r.cmd = lend<Lease::reply>(static_cast<const uint8_t*>(tx_buf));
    r.cmd_len = 2;
    r.tx = lend<Lease::reply>(static_cast<const uint8_t*>(tx_buf + 2));
    r.rx = lend<Lease::reply>(rx_buf);
    r.len = 2;
    r.clock = SpiClock::div256;
    r.mode = mode_of(m);
    r.engine = engines ? SpiEngine::dma : SpiEngine::polled;
    r.cs_setup_us = 50;
    host_done = false;
    bool done = H::start(r);
    if (done) {
        host_status = H::status();
    } else {
        done = brio::wait_until<Ruler>([] { return host_done; }, 10'000);
    }
    live = Live::none;
    brio::spin_us<Ruler>(50);
    H::release();
    spilink::Report rep{};
    if (!peer_report(rep)) {
        return false;
    }
    edges = rep.count;
    width = 4u * rep.aux2;
    poll = rep.got;
    return done && host_status == spi_ok && (rep.flags & spilink::report_ran) != 0u;
}

void tx_truncation() {
    if (!need_peer()) {
        return;
    }
    // /256: a half period of 4 us, 4 x peer_per_us of the peer's cycles
    // (1000 of the STM32H5 peer's, 256 of the STM32G0 peer's). One frame,
    // mode 0, the select a GPIO on PA4.
    spilink::Params a{};
    a.aux8 = 8;
    a.ms = 60;
    // The raw sequence: SPE cleared as soon as EOT reads set.
    const bool raw_act = peer_act(h5link::watch, a);
    release_all();
    using S = Spi<1>;
    raw_on<1>();
    LinkSck::function(PinFunction::af5, {.speed = PinSpeed::medium});
    LinkMosi::function(PinFunction::af5, {.speed = PinSpeed::medium});
    (void)S::configure(SpiConfig{.clock = SpiClock::div256, .keep_outputs = true});
    (void)S::size(1);
    (void)S::enable();
    *S::txdr8() = 0x81;
    LinkCs::clear();
    brio::spin_us<Ruler>(50);
    // THE BUDGET, a frame that never ends failing the leg instead of
    // hanging the suite. EOT reads set at most 14 SCK periods after CSTART:
    // the select falls four to five periods after CSTART and the first edge
    // comes one period after the fall (letter i), half a period into the
    // frame in mode 0, whose last pulse is 7.5 periods on - 13.5, taken as
    // 14 (letter k's one-frame request at /256, 26 287 cycles with its
    // software, is 13.1 periods of 2000 cycles). starved_bound(): 14 x 2000
    // = 28 000 cycles, 28 448 at the HSI's slowest, and 1000 for start()
    // and EOT's crossing, 29 448 - 118 whole microseconds.
    //
    // THE POLL inside the window (wait_until()'s loop, out of line, in the
    // release listing; stm32h5/usb.hpp's cost model, six cycles an access to
    // SPI1 or to the cycle counter): a turn that finds EOT clear is SR's
    // load, its test, the counter's load and compare - 7 instructions, 2
    // taken branches, 2 accesses, 32 cycles; from the SR load that finds EOT
    // set to the CR1 store that clears SPE, the loop's exit and return, the
    // answer kept in a register and disable() - 12 instructions, 3 taken
    // branches, a literal, a pop of two, 3 accesses (SR, CR1 read and
    // written), 54 cycles. SPE clears within 32 + 54 = 86 cycles of EOT's
    // rise, under a tenth of the 1000-cycle half period the verdict compares
    // the cut pulse against.
    constexpr uint32_t raw_budget_us = starved_bound(SpiClock::div256, 8u + 6u) / (SysClock::hz / 1'000'000u) + 1u;
    static_assert(raw_budget_us == 118u, "the arithmetic above is for 250 MHz and a 32 MHz HSI");
    bool raw_eot = false;
    {
        InterruptGuard g;
        S::start();
        raw_eot = wait_until<Ruler>([] { return (S::status() & SPI_SR_EOT) != 0u; }, raw_budget_us);
        S::disable();
    }
    brio::spin_us<Ruler>(50);
    LinkCs::set();
    S::reset();
    S::bus_clock(false);
    LinkSck::release();
    LinkMosi::release();
    // The peer's report is read whenever its watch was started, so a leg
    // that failed still prints what the wire carried.
    spilink::Report r1{};
    const bool raw_report = raw_act && peer_report(r1);
    const bool raw_ok = raw_act && raw_eot && raw_report;
    // The host's own end: the request ends after the idle pad, the block
    // left enabled.
    bool own_ok = peer_act(h5link::watch, a);
    release_all();
    LinkCs::output(true);
    (void)Link1::init(clock);
    tx_buf[0] = 0x81;
    own_ok = own_ok && run_request<Link1, LinkCs>(tx_buf, rx_buf, 1, SpiClock::div256, SpiMode::mode0,
                                                  SpiDataSize::bits8, SpiEngine::polled, 50) &&
             host_status == spi_ok;
    brio::spin_us<Ruler>(50);
    Link1::release();
    spilink::Report r2{};
    own_ok = own_ok && peer_report(r2);
    const uint32_t half = 4u * r2.aux3;
    print(serial, "  the raw leg: watch started ", raw_act, ", EOT within ", raw_budget_us, " us ", raw_eot,
          ", report ", raw_report, crlf);
    print(serial, "  the last SCK pulse: after SPE cleared at EOT ", 4u * r1.aux2, " cycles, after the host's end ",
          4u * r2.aux2, " cycles; the half period ", half, " (", 4u * r1.aux3, ")", crlf);
    // The full last pulse is a half period: 4 x peer_per_us cycles, the HSI's
    // 1.6 % of it (16 of the STM32H5 peer's 1000, 5 of the STM32G0 peer's
    // 256), a poll period at each end and the report's four-cycle unit.
    constexpr uint32_t half_tol = hsi_share(4u * peer_per_us);
    const uint32_t tol = half_tol + 2u * r2.got + 4u;
    bench.verdict("the host's own end leaves the last pulse whole: a half period, measured across the wire",
                  own_ok && r2.count == 16u && 4u * r2.aux2 + tol >= half && 4u * r2.aux2 <= half + tol);
    bench.verdict("ES0565 2.18.2 reproduced: SPE cleared right at EOT cuts the last pulse short (CPHA 0)",
                  raw_ok && r1.count == 16u && 4u * r1.aux2 + tol < half);

    // The disable between a command phase and its data phase, the select low:
    // two command frames and two data frames at /256, the watcher reporting
    // the shortest pulse inside any frame. Whole in every mode, polled and on
    // the engines, means no pulse of the window was cut - the command
    // phase's last one included.
    bool phases_ok = true;
    uint32_t shortest = 0xFFFF'FFFFu;
    for (uint8_t m = 0; m < 4u; ++m) {
        for (bool engines : {false, true}) {
            uint16_t edges = 0;
            uint32_t width = 0;
            uint8_t poll = 0;
            const bool ran = engines ? two_phase_watch<Link1Dma>(m, true, edges, width, poll)
                                     : two_phase_watch<Link1>(m, false, edges, width, poll);
            const uint32_t t = half_tol + 2u * poll + 4u;
            const bool ok = ran && edges == 64u && width + t >= half && width <= half + t;
            if (!ok) {
                print(serial, "    mode ", m, engines ? " engines" : " polled", ": ran ", ran, ", edges ", edges,
                      ", the shortest pulse ", width, crlf);
            }
            shortest = width < shortest ? width : shortest;
            phases_ok = phases_ok && ok;
        }
    }
    print(serial, "  command and data at /256, four modes, polled and on the engines: the shortest pulse ", shortest,
          " cycles (the half period ", half, ")", crlf);
    bench.verdict("between a command phase and its data phase every SCK pulse stays whole, in the four modes, "
                  "polled and on the engines",
                  phases_ok);
}

// =============================================================================
// v - the shared Request's other paths
// =============================================================================

struct Framed {
    uint8_t mode = 0;
    uint8_t cmd = 4;          ///< command frames, D/C low
    uint16_t len = 60;        ///< data frames, D/C high
    bool tx_null = false;     ///< the data phase sends all-ones
    bool rx_null = false;     ///< the data phase reads nothing
    SpiEngine engine = SpiEngine::polled;
    uint8_t seed_a = 0x35;
    uint8_t seed_b = 0x97;
};

/// One request on host H with a command phase and its D/C line on PA8 (a
/// GPIO here, read by the peer at every frame: spi_link_h5.hpp, op framed),
/// the command and the data one stream of the host's, judged at both ends.
template <typename H>
bool framed_exact(const Framed& f, const char* what) {
    spilink::Params a{};
    a.cfg = spilink::Cfg{.apply = 1, .mode = f.mode, .dord = 0, .regime = spilink::regime_buffer_wait};
    a.count = static_cast<uint16_t>(f.cmd + f.len);
    a.ms = 400;
    a.seed_a = f.seed_a;
    a.seed_b = f.seed_b;
    a.pattern = spilink::pattern_prbs;
    a.aux8 = f.cmd;
    a.flags = f.tx_null ? h5link::framed_tail_ones : uint8_t{0};
    if (!peer_act(h5link::framed, a)) {
        print(serial, "    ", what, ": the peer did not take the window", crlf);
        return false;
    }
    spilink::Stream out(a.pattern, f.seed_a);
    for (uint16_t i = 0; i < a.count; ++i) {
        tx_buf[i] = out.next();
        rx_buf[i] = 0xEE;
    }
    release_all();
    LinkCs::output(true);
    LinkRdy::output(true);   // the D/C, parked high
    bool ok = H::init(clock);
    live = Live::link1;
    typename H::Request r{};
    r.cs = LinkCs::ref();
    r.dc = LinkRdy::ref();
    if (f.cmd != 0u) {
        r.cmd = lend<Lease::reply>(static_cast<const uint8_t*>(tx_buf));
    }
    r.cmd_len = f.cmd;
    if (!f.tx_null) {
        r.tx = lend<Lease::reply>(static_cast<const uint8_t*>(tx_buf + f.cmd));
    }
    if (!f.rx_null) {
        r.rx = lend<Lease::reply>(rx_buf);
    }
    r.len = f.len;
    r.clock = SpiClock::div8;
    r.mode = mode_of(f.mode);
    r.engine = f.engine;
    r.cs_setup_us = 30;
    host_done = false;
    bool done = H::start(r);
    if (done) {
        host_status = H::status();
    } else {
        done = brio::wait_until<Ruler>([] { return host_done; }, 200'000);
    }
    const bool dc_high = LinkRdy::read();
    live = Live::none;
    brio::spin_us<Ruler>(50);
    H::release();
    LinkRdy::release();
    spilink::Report rep{};
    const bool got = peer_report(rep);
    uint16_t hm = 0;
    if (!f.rx_null) {
        for (uint16_t j = 0; j < f.len; ++j) {
            if (rx_buf[j] != spilink::pattern_value(spilink::pattern_prbs, f.seed_b, static_cast<uint16_t>(f.cmd + j))) {
                ++hm;
            }
        }
    }
    const uint8_t cmd_low = f.cmd != 0u ? static_cast<uint8_t>(f.cmd - 1u) : uint8_t{0};
    ok = ok && done && got && host_status == spi_ok && dc_high && rep.count == a.count && rep.mism == 0u &&
         hm == 0u && rep.aux0 == cmd_low && rep.aux1 == (f.len > 255u ? 255u : f.len) && (rep.aux2 & 0x02u) == 0u;
    if (!ok) {
        print(serial, "    ", what, " mode ", f.mode, ": done ", done, " status ", host_status, " peer count ",
              rep.count, " mism ", rep.mism, " (first ", rep.idx, ": ", hex(rep.got), " for ", hex(rep.exp),
              ") host mism ", hm, " D/C low ", rep.aux0, " high ", rep.aux1, " aux2 ", hex(rep.aux2), crlf);
    }
    return ok;
}

/// A polled request of four frames at /32 on host H with Config::frame_gap
/// = `gap`, watched by the peer: the shortest gap between frames.
template <typename H>
bool host_gap_watch(uint8_t gap, uint32_t& min_gap, uint8_t& poll) {
    spilink::Params a{};
    a.aux8 = 8;
    a.ms = 60;
    if (!peer_act(h5link::watch, a)) {
        return false;
    }
    release_all();
    LinkCs::output(true);
    const bool init = H::init(clock, typename H::Config{.frame_gap = gap});
    const bool done = run_request<H, LinkCs>(tx_buf, nullptr, 4, SpiClock::div32, SpiMode::mode0, SpiDataSize::bits8,
                                             SpiEngine::polled, 50) &&
                      host_status == spi_ok;
    brio::spin_us<Ruler>(50);
    H::release();
    spilink::Report rep{};
    if (!peer_report(rep)) {
        return false;
    }
    min_gap = rep.mism;
    poll = rep.got;
    return init && done && rep.count == 64u;
}

void tv_request_paths() {
    if (!need_peer()) {
        return;
    }
    bool polled_ok = true;
    for (uint8_t m = 0; m < 4u; ++m) {
        polled_ok = framed_exact<Link1>(Framed{.mode = m}, "polled") && polled_ok;
    }
    bench.verdict("a command phase of 4 frames and 60 of data in one select window, polled, the four modes: every "
                  "frame both ways, D/C low through the command and high through the data",
                  polled_ok);
    bench.verdict("the same request polled on a host with engines bound",
                  framed_exact<Link1Dma>(Framed{.engine = SpiEngine::polled}, "polled, engined host"));
    bool engines_ok = true;
    for (uint8_t m = 0; m < 4u; ++m) {
        engines_ok = framed_exact<Link1Dma>(Framed{.mode = m, .engine = SpiEngine::dma}, "engines") && engines_ok;
    }
    bench.verdict("the command in the loop, then the data on the engines, the four modes: every frame both ways, "
                  "D/C as above",
                  engines_ok);
    bench.verdict("the engines with no tx (the transmit channel's fixed all-ones), one command frame and 64 read: "
                  "the shape of the page's smallest use",
                  framed_exact<Link1Dma>(Framed{.cmd = 1, .len = 64, .tx_null = true, .engine = SpiEngine::dma},
                                         "engines, no tx"));
    bench.verdict("the engines with no rx (the receive channel's discard): every frame reaches the peer",
                  framed_exact<Link1Dma>(Framed{.rx_null = true, .engine = SpiEngine::dma}, "engines, no rx"));
    bench.verdict("a command alone on the engines (8 frames, no data phase): every frame, D/C low",
                  framed_exact<Link1Dma>(Framed{.cmd = 8, .len = 0, .engine = SpiEngine::dma}, "command alone"));

    // Config::frame_gap on the host: MIDI's idle periods between frames,
    // timed across the wire as letter t times the resource's.
    uint32_t g0 = 0, g7 = 0;
    uint8_t p0 = 0, p7 = 0;
    const bool w0 = host_gap_watch<Link1>(0, g0, p0);
    const bool w7 = host_gap_watch<Link1>(7, g7, p7);
    const uint8_t p = p0 > p7 ? p0 : p7;
    print(serial, "  the host's frame_gap 0 and 7 at /32: the shortest gap between frames ", g0, " and ", g7,
          " cycles (the peer's poll ", p, ")", crlf);
    // 7 periods of peer_per_us cycles, the HSI's 1.6 % of them and a poll at
    // each end: 7 x 64 = 448 +- 8 of the STM32G0 peer's cycles, 7 x 250 =
    // 1750 +- 28 of the STM32H5 peer's, each + 2 polls.
    constexpr uint32_t gap7 = 7u * peer_per_us;
    constexpr uint32_t gap7_tol = hsi_share(gap7);
    bench.verdict("Config::frame_gap = 7 adds 7 SCK periods between the host's frames, measured across the wire",
                  w0 && w7 && g7 - g0 + gap7_tol + 2u * p >= gap7 && g7 - g0 <= gap7 + gap7_tol + 2u * p);
}

// =============================================================================
// w - the hosts on PLL outputs
// =============================================================================

/// One request of host H, `frames` 8-bit frames at `c` behind the GPIO
/// select, watched by the peer under watch_span: the mean interval between
/// two SCK edges inside a frame in the PEER's cycles, times 1000, how many
/// intervals made it, the peer's poll period and the edges it saw.
struct PllWatch {
    bool ok = false;
    uint32_t half_x1000 = 0;
    uint32_t intervals = 0;
    uint8_t poll = 0;
    uint16_t edges = 0;
};

template <typename H>
PllWatch pll_watch(SpiClock c, uint16_t frames) {
    PllWatch w{};
    spilink::Params a{};
    a.aux8 = 8;
    a.ms = 60;
    a.flags = h5link::watch_span;
    if (!peer_act(h5link::watch, a)) {
        return w;
    }
    release_all();
    LinkCs::output(true);
    if (!H::init(clock)) {
        return w;
    }
    for (uint16_t i = 0; i < frames; ++i) {
        tx_buf[i] = static_cast<uint8_t>(0xA5u ^ i);
    }
    const bool done = run_request<H, LinkCs>(tx_buf, rx_buf, frames, c, SpiMode::mode0, SpiDataSize::bits8,
                                             SpiEngine::polled, 30, 200'000);
    brio::spin_us<Ruler>(200);
    H::release();
    spilink::Report r{};
    const bool rep = peer_report(r);
    const uint32_t sum = static_cast<uint32_t>(r.sum) | (static_cast<uint32_t>(r.mism) << 16);
    w.intervals = static_cast<uint32_t>(r.aux0) | (static_cast<uint32_t>(r.aux1) << 8);
    w.half_x1000 = w.intervals != 0u ? static_cast<uint32_t>(static_cast<uint64_t>(sum) * 1000u / w.intervals) : 0u;
    w.poll = r.got;
    w.edges = r.count;
    w.ok = done && rep && (r.flags & spilink::report_ran) != 0u;
    return w;
}

/// SCK at kernel / 256 timed by the peer: the half period against the
/// kernel's, judged. The bound: the two boards' crystals, 50 ppm each; for
/// the STM32G0 peer, whose figures are its LSE crystal's (its counts scaled
/// by the core's rate read against the crystal over the watch's own span),
/// that conversion's fixed time of error, 0.47 us over the span
/// (docs/stm32g0/clock.md, "Its error, measured"), the span at least the 64
/// frames' 512 SCK periods; and the stamps, each late by up to one turn of
/// the peer's loop (`poll` cycles), so a frame's fifteen intervals sum to
/// its span within one turn, which over a frame's 15 half periods is poll /
/// (15 x half) of the mean.
template <typename H>
bool pll_sck_line(const char* name) {
    const PllWatch w = pll_watch<H>(SpiClock::div256, 64);
    const uint32_t ker = H::reference_hz();
    // The peer counts its nominal clock: half = peer_hz / (2 x ker / 256).
    const uint32_t want_x1000 = static_cast<uint32_t>(1000ULL * 256u * peer_hz / (2ULL * ker));
    const uint32_t err = want_x1000 > w.half_x1000 ? want_x1000 - w.half_x1000 : w.half_x1000 - want_x1000;
    const uint32_t ppm = want_x1000 != 0u ? static_cast<uint32_t>(static_cast<uint64_t>(err) * 1'000'000u / want_x1000) : 0u;
    // The STM32G0 peer's conversion: 470 ns over the span, at least 64 x 8
    // SCK periods of 256 kernel cycles - at 80 MHz 1 638 400 ns, 287 ppm
    // (rounded up); at 40 MHz 3 276 800 ns, 144 ppm.
    const uint64_t span_ns = 64ULL * 8u * 256u * 1'000'000'000ULL / ker;
    const uint32_t lse_ppm = partner_g0 ? static_cast<uint32_t>((470ULL * 1'000'000u + span_ns - 1u) / span_ns) : 0u;
    const uint32_t clocks_ppm = 100u + lse_ppm;
    const uint32_t bound = clocks_ppm + static_cast<uint32_t>(1'000'000ULL * w.poll * 1000u / (15ULL * want_x1000));
    // Hundredths of a cycle, two digits: 400.05 is not 400.5.
    const auto hundredths = [](uint32_t x1000) {
        const uint32_t f = (x1000 % 1000u) / 10u;
        print(serial, x1000 / 1000u, f < 10u ? ".0" : ".", f);
    };
    print(serial, "  ", name, ": kernel ", ker, " Hz, SCK ", ker / 256u, " Hz; the peer saw ", w.edges, " edges, ",
          w.intervals, " intervals inside the frames, a mean half period of ");
    hundredths(w.half_x1000);
    print(serial, " of its cycles against ");
    hundredths(want_x1000);
    print(serial, ": ", ppm, " ppm (bound ", bound, ", its poll ", w.poll, " cycles)", crlf);
    return w.ok && w.edges == 64u * 16u && ppm <= bound;
}

void tw_pll_hosts() {
    if (!need_peer()) {
        return;
    }
    // Integrity: each host polled and on the engines, four modes, 8 and 16
    // bits, at 2.5 MHz (SPI1 on PLL2's 80 MHz / 32, SPI6 on PLL3's 40 MHz /
    // 16) - the moderate rates the flying wires are judged at.
    uint32_t runs = 0;
    uint32_t good = 0;
#if defined(SPI6_BASE)
    for (uint8_t host : {1, 6}) {
#else
    for (uint8_t host : {1}) {   // no SPI6 on this part
#endif
        for (bool engines : {false, true}) {
            for (bool wide : {false, true}) {
                for (uint8_t m = 0; m < 4u; ++m) {
                    Exchange e{};
                    e.pll = true;
                    e.host = host;
                    e.engines = engines;
                    e.wide = wide;
                    e.mode = m;
                    e.rate = host == 6 ? SpiClock::div16 : SpiClock::div32;
                    e.flags = host == 6 ? h5link::flag_spi6 : 0u;
                    e.seed_a = static_cast<uint8_t>(0x21 + m + (wide ? 4 : 0));
                    e.seed_b = static_cast<uint8_t>(0x61 + m + (engines ? 8 : 0));
                    spilink::Report r{};
                    ++runs;
                    if (exchange_exact(e, r)) {
                        ++good;
                    }
                }
            }
        }
    }
    print(serial, "  64 frames at 2.5 MHz: ", good, " of ", runs, " exchanges exact at both ends", crlf);
#if defined(SPI6_BASE)
    bench.verdict("SPI1 on PLL2's P and SPI6 on PLL3's Q against the peer's SPI1 and SPI6, four modes, 8 and 16 "
                  "bits, polled and on the engines: every frame both ways",
                  good == runs);
#else
    print(serial, "  SPI6 on PLL3's Q: compiled out, not on this part", crlf);
    bench.verdict("SPI1 on PLL2's P against the peer's SPI1, four modes, 8 and 16 "
                  "bits, polled and on the engines: every frame both ways",
                  good == runs);
#endif
    // A faster rung, printed: 5 MHz, 256 frames, polled and on the engines.
#if defined(SPI6_BASE)
    for (uint8_t host : {1, 6}) {
#else
    for (uint8_t host : {1}) {
#endif
        for (bool engines : {false, true}) {
            Exchange e{};
            e.pll = true;
            e.host = host;
            e.engines = engines;
            e.count = 256;
            e.rate = host == 6 ? SpiClock::div8 : SpiClock::div16;
            e.flags = host == 6 ? h5link::flag_spi6 : 0u;
            spilink::Report r{};
            const bool ok = exchange_exact(e, r, false);
            print(serial, "  SPI", host, " on its PLL output at 5 MHz, 256 frames", engines ? " on the engines: " : " polled: ",
                  ok ? "exact" : "NOT exact", " (printed, not judged)", crlf);
        }
    }
    bench.verdict("SPI1's SCK on PLL2's P, timed by the peer, is 80 MHz / 256 within the crystals and the stamps",
                  pll_sck_line<Link1Pll>("SPI1 on PLL2 P"));
#if defined(SPI6_BASE)
    bench.verdict("SPI6's SCK on PLL3's Q, timed by the peer, is 40 MHz / 256 within the same",
                  pll_sck_line<Link6Pll>("SPI6 on PLL3 Q"));
#endif
    release_all();
}

// =============================================================================
// j - the engines under twelve copies
// =============================================================================

/// The copy load (copy_load_h5.hpp): its settle bounded once for every suite.
template <uint8_t n, uint8_t ch>
using Load = h5load::Load<Ruler, n, ch>;
using h5load::LoadSet;
using Copies = LoadSet<Load<1, 4>, Load<1, 5>, Load<1, 6>, Load<1, 7>, Load<2, 0>, Load<2, 1>, Load<2, 2>,
                       Load<2, 3>, Load<2, 4>, Load<2, 5>, Load<2, 6>, Load<2, 7>>;
static_assert(Copies::count == 12u);

void tj_contention() {
    if (!need_peer()) {
        return;
    }
    Copies::arm();
    Copies::prime();
    static_assert(!partner_g0 || kernel_hz / 8u <= g0_judged_hz, "j judges /8 against the STM32G0 peer");
    constexpr uint8_t runs = 10;
    uint8_t good = 0;
    uint32_t extra_irq = 0;
    for (uint8_t k = 0; k < runs; ++k) {
        Exchange e{};
        e.engines = true;
        e.count = 256;
        e.rate = SpiClock::div8;
        e.seed_a = static_cast<uint8_t>(0x21 + k);
        e.seed_b = static_cast<uint8_t>(0x63 + k);
        spilink::Params a{};
        a.cfg = spilink::Cfg{.apply = 1, .mode = 0, .dord = 0, .regime = spilink::regime_buffer_wait};
        a.count = e.count;
        a.ms = e.ms;
        a.seed_a = e.seed_a;
        a.seed_b = e.seed_b;
        a.pattern = spilink::pattern_prbs;
        if (!peer_act(Op::exchange, a)) {
            continue;
        }
        spilink::Stream out(a.pattern, e.seed_a);
        for (uint16_t i = 0; i < e.count; ++i) {
            tx_buf[i] = out.next();
            rx_buf[i] = 0xEE;
        }
        release_all();
        LinkCs::output(true);
        (void)Link1Dma::init(clock);
        live = Live::link1;
        isr_entries[0] = 0;
        isr_entries[1] = 0;
        Link1Dma::Request r{};
        r.cs = LinkCs::ref();
        r.tx = lend<Lease::reply>(static_cast<const uint8_t*>(tx_buf));
        r.rx = lend<Lease::reply>(rx_buf);
        r.len = e.count;
        r.clock = e.rate;
        r.engine = SpiEngine::dma;
        r.cs_setup_us = 30;
        host_done = false;
        const bool async = !Link1Dma::start(r);
        // The copies run back to back for the whole request.
        const uint32_t t0 = CycleCounter::now();
        while (!host_done && CycleCounter::now() - t0 < 50'000'000u) {
            Copies::pump();
        }
        for (uint32_t m = 0; m < 2000u; ++m) {
            Copies::pump();   // and a little past its end, the vector's tail inside the load
        }
        const bool done = host_done;
        const uint8_t st = host_status;
        live = Live::none;
        brio::spin_us<Ruler>(50);
        Link1Dma::release();
        spilink::Report rep{};
        const bool got = peer_report(rep);
        uint16_t first = 0;
        const uint16_t hm = host_mismatches(e, first);
        extra_irq += isr_entries[0] + (isr_entries[1] != 1u ? 1u : 0u);
        if (async && done && st == spi_ok && got && hm == 0u && rep.mism == 0u && rep.count == e.count &&
            isr_entries[1] == 1u && isr_entries[0] == 0u) {
            ++good;
        } else {
            print(serial, "    run ", k, ": done ", done, " status ", st, " host mism ", hm, " peer mism ", rep.mism,
                  " count ", rep.count, " rx irq ", isr_entries[1], " tx irq ", isr_entries[0], crlf);
        }
    }
    const bool copies_ok = Copies::settle_and_check();
    print(serial, "  ", good, " of ", runs, " exchanges of 256 frames at /8 exact under twelve copies; ",
          Copies::blocks(), " copy blocks of 2 Kbytes", crlf);
    bench.verdict("under twelve copy engines every exchange on the engines is exact at both ends and answers "
                  "spi_ok",
                  good == runs);
    bench.verdict("one interrupt a request under the load (the receive channel's, never the transmit one's)",
                  extra_irq == 0u);
    bench.verdict("the copies ran throughout (more than 1000 blocks) and every last block is exact",
                  copies_ok && Copies::blocks() > 1000u);
}

void banner() {
    print(serial, crlf, "test_stm32h5_spi - the SPI: the resource, the host polled and on the engines, the client "
                        "through the peer (z: one board, y: the pair)",
          crlf);
    bench.menu();
}

} // namespace

template <typename Fn>
[[gnu::always_inline]] inline void timed_vector(uint8_t ch, Fn&& fn) {
    const uint32_t t0 = brio::CycleCounter::now();
    if (fn()) {
        host_status = [] {
            switch (live) {
                case Live::solo1: return Solo1Dma::status();
#if defined(SPI6_BASE)
                case Live::solo6: return Solo6Dma::status();
#endif
                case Live::link1: return Link1Dma::status();
#if defined(SPI6_BASE)
                case Live::link6: return Link6Dma::status();
#endif
                case Live::link1r: return Link1RDma::status();
                case Live::link1pll: return Link1PllDma::status();
#if defined(SPI6_BASE)
                case Live::link6pll: return Link6PllDma::status();
#endif
                default: return uint8_t{0};
            }
        }();
        host_done = true;
        isr_cycles = brio::CycleCounter::now() - t0;
    }
    isr_entries[ch] = isr_entries[ch] + 1u;
}

/// SPI1's engine vectors: whichever SPI1 host is live.
[[gnu::always_inline]] inline bool spi1_dma_isr() {
    switch (live) {
        case Live::solo1: return Solo1Dma::dma_isr();
        case Live::link1r: return Link1RDma::dma_isr();
        case Live::link1pll: return Link1PllDma::dma_isr();
        default: return Link1Dma::dma_isr();
    }
}
#if defined(SPI6_BASE)
/// SPI6's.
[[gnu::always_inline]] inline bool spi6_dma_isr() {
    switch (live) {
        case Live::solo6: return Solo6Dma::dma_isr();
        case Live::link6pll: return Link6PllDma::dma_isr();
        default: return Link6Dma::dma_isr();
    }
}
#endif

extern "C" void GPDMA1_Channel0_IRQHandler() { timed_vector(0, [] { return spi1_dma_isr(); }); }
extern "C" void GPDMA1_Channel1_IRQHandler() { timed_vector(1, [] { return spi1_dma_isr(); }); }
#if defined(SPI6_BASE)
extern "C" void GPDMA1_Channel2_IRQHandler() { timed_vector(2, [] { return spi6_dma_isr(); }); }
extern "C" void GPDMA1_Channel3_IRQHandler() { timed_vector(3, [] { return spi6_dma_isr(); }); }
#endif
extern "C" void SPI2_IRQHandler() {
    spare_in = brio::CycleCounter::now();
    spare_out = brio::CycleCounter::now();
}
extern "C" void USART1_IRQHandler() { (void)Serial::isr(); }
extern "C" void SysTick_Handler() {
    brio::Ticker::tick();
    // Letter m's select moved from the tick: the run in progress sees it go.
    if (nss_flip != 0u) {
        HwNss::pull(nss_flip == 1u ? brio::PinPull::down : brio::PinPull::up);
        nss_flip = 0;
    }
}

int main() {
    const bool clock_ok = SysClock::init();
    (void)brio::CycleCounter::init();
    const bool serial_ok = Serial::init(clock, 115200);
    (void)brio::Ticker::init(clock);
    brio::enable_interrupts();

    bench.peer_proof(peer_answers, peer_wire);

    bench.letter('a', "the registers: reset values, the two classes, SPE's protection, the kernel clock",
                 ta_registers);
    bench.letter('b', "the refusals: the rules, the host's refusals before anything moves", tb_refusals);
    bench.letter('c', "the host alone: polled runs read MISO's pull, the SCK pad idle at the end", tc_alone);
    bench.letter('d', "TSIZE, TXTF and the packets", td_packets);
    bench.letter('e', "MASRX", te_masrx);
    bench.letter('f', "the CRC against a computed reference", tf_crc);
    bench.letter('g', "AFCNTR", tg_afcntr);
    bench.letter('h', "MODF", th_modf);
    bench.letter('i', "the hardware select output: SSOE, SSOM, MSSI", ti_hardware_nss);
    bench.letter('k', "the cost: polled against the wire, one interrupt on the engines", tk_cost);
    bench.letter('l', "a transfer error and two stalls, each followed by a clean request", tl_failures);
    bench.letter('m', "the client's select: the pull, both polarities, select(); the per_ck refusals",
                 tm_client_select);
    bench.letter('o', "a starved receive channel on the engines: the request ends", to_starved);
    bench.second_letter('p', "the peer: ping and ident", tp_peer);
    bench.second_letter('q', "integrity both ways: two hosts, two clients, modes, widths, engines, rates",
                        tq_integrity);
    bench.second_letter('r', "RDY: the client pauses, the host waits", tr_ready);
    bench.second_letter('u', "the client's underrun (UDRDR, UDRCFG)", tu_underrun);
    bench.second_letter('t', "MSSI, MIDI and SSOM timed by the peer", tt_timing);
    bench.second_letter('x', "ES0565 2.18.2 seen from the far side", tx_truncation);
    bench.second_letter('v', "the Request's other paths: command and D/C, no tx, no rx, a command alone, frame_gap",
                        tv_request_paths);
    bench.second_letter('w', "the hosts on PLL outputs: SPI1 on PLL2's P, SPI6 on PLL3's Q, bytes and SCK", tw_pll_hosts);
    bench.second_letter('j', "the engines under twelve copies (the worst DMA load)", tj_contention);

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
