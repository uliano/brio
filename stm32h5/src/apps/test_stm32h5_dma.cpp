// test_stm32h5_dma - the reference bench suite for the STM32H5's two GPDMA
// controllers (stm32h5/dma.hpp, RM0481 ch. 16): the channels, the copy
// engine, and the USART's transmit and receive engines over the GPDMA.
//
// A test_<target>_<subject> suite is a menu of single-letter tests over
// the console, judged by brio's "ALL: N pass, M fail" grammar
// (util/testbench.hpp owns that grammar). It is a REFERENCE test: it is
// meant to keep passing through every later restructuring of the code
// under it.
//
// NOTHING TO WIRE. Memory to memory needs no pad, and the serial engines
// run on USART3 in single-wire half duplex on PB10 (AF7), a pad no board
// connects: the receiver hears its own transmitter on the pad, so a
// transmit engine and a receive ring meet on one pin. The console (USART1
// on PA9/PA10, the WeAct MiniDebug's virtual COM port) carries the
// transmit engine's console letter, its bit rate the ruler.
//
// The raw-channel letters (a, b, e, h, i) program channels the engines
// below also own, in the engines' idle time: the suite is the one program
// that sweeps every channel, and it claims none by hand.
//
// What is exercised, letter by letter:
//   a  the controllers: the gates and the reset values of all sixteen
//      channels, and what a channel reset (16.4.4) leaves in CxCR
//   b  a memory-to-memory block on every channel of both controllers,
//      byte-exact, with CxSR, BNDT, CxSAR and CxDAR after it
//   c  what the engines refuse, and that a refusal writes nothing
//   d  the copy engine at every beat and source and destination offset
//      0..7, copy and fill, across a 1-Kbyte boundary, on an 8-byte and a
//      32-byte FIFO channel, and abandon() mid-block
//   e  the throughput ladder: bytes per core cycle for each beat, burst,
//      port allocation and memory placement, beside the CPU's memcpy, and
//      what a poll loop that touches SRAM costs a copy
//   f  the receive ring and the transmit engine on USART3's own echo at
//      1 and 10 Mbaud: every byte, the laps counted, two interrupts a lap,
//      the ring never re-armed, and the cycles each vector costs
//   g  the console through the transmit engine: one block, one interrupt,
//      the wire time to the frame, what the CPU spent
//   h  a transfer error (an address no GPDMA master reaches) and a setting
//      error, the channel stopped and usable again after its reset
//   i  a released requester: USART3's transmit request staged at register
//      level, never served and served, behind a closed gate, reopened
//      without a reset, UE dropped and raised, and reset as init() does;
//      behind the task's own release(); then the transport initialized
//      again over a gated USART, its request held or lost
//   j  (item 7b) letter f's loop at 10 Mbaud with copies running back to
//      back on thirteen of the fourteen other channels of both controllers
//      (all but GPDMA2's channel 7, the console's in letter g): every byte,
//      every interrupt, every answer, the copies' content; then the ring
//      ranked below copies at `high` with the interrupt transmitter keeping
//      the wire full, the copies started once 1024 bytes have come back:
//      the overrun counted (ORE and the skip epoch), the stream in order up
//      to the first counted loss (1024 bytes or more), and the receiver
//      after it whole
//   k  the arbiter's weights: two copies of one controller on one pair of
//      ports at each pair of levels, the share each took
//   l  what a copy costs the core: the start, the refusal and the last
//      busy() in cycles, and a whole copy beside the CPU's memcpy from 16 to
//      2048 bytes (printed; judged is that every start answers as it must,
//      the refusal under a mask over a block that outlasts its window)
//   m  abandon() at every moment of a block and past its end: the time it
//      takes, what it counts, and the channel after it
//   n  what busy() stands on: short blocks whose CxCR, CxSR and last
//      element are read in the next access after the start and after the
//      end, alone and under twelve copies; and blocks that fail
//   o  the receive ring's vector held under PRIMASK for 1.5 laps of the
//      wire from the second lap's last four elements (one completion flag
//      for two wraps), at 1 and 10 Mbaud: the bytes judged by content, a
//      stream whose bytes say where they stand, and every gap they show
//      required in the skip epoch
//   p  a copy that never ends (its channel suspended mid-block) under the
//      copy load's settle, which every suite of this family shares: it must
//      answer false within the longest a running copy takes, the block
//      abandoned, and the channel run the next copy exact
//   q  the transmit engine's stop() swept across its block's end on
//      USART3's echo at 10 Mbaud: a prefix of the block back at every
//      moment, nothing kept for the next block, the stop's time, the
//      channel and the task's loop whole after it
//   r  every serial instance's transmit request but USART1's and USART3's
//      (table 142), raised by the instance on TXE alone with no pad and
//      served by a raw channel, a channel on another request quiet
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
#include "stm32h5/platform.hpp"
#include "stm32h5/ticker.hpp"
#include "stm32h5/usart.hpp"
#include "util/print.hpp"
#include "util/test_wait.hpp"
#include "util/testbench.hpp"

#include "copy_load_h5.hpp"

extern "C" uint8_t __bss_end;

using SysClock = board::Clock;
constexpr SysClock clock;

namespace {

using namespace brio;

/// The ruler: the DWT's cycle counter, started once in main().
struct Ruler {
    static uint32_t now() { return CycleCounter::now(); }
    static constexpr uint32_t hz() { return SysClock::hz; }
};
static_assert(CycleRuler<Ruler>);

// ---- the console, and its transmit-engine twin ---------------------------------

constexpr UartPins console_pins{.tx = board::console_tx, .rx = board::console_rx};
using Serial = Uart<board::console_usart, console_pins>;
constexpr Serial serial;
/// The same USART1 with a transmit engine on GPDMA2's channel 7 (letter g):
/// the same request, one owner, the two types taken in turn.
using ConsoleDma = Uart<board::console_usart, console_pins, 64, 2048, DmaTxEngine<2, 7>, NoDmaEngine>;

TestBench<Serial> bench;

// ---- the loop: USART3 in half duplex on PB10 -------------------------------------

constexpr UartPins loop_pins{.tx = {'B', 10, PinFunction::af7}, .rx = {'B', 10, PinFunction::af7}};
constexpr UartOptions loop_opts{.half_duplex = true, .tx_speed = PinSpeed::medium, .single_wire_push_pull = true};
using LoopTx = DmaTxEngine<1, 0>;
using LoopRx = DmaRxEngine<1, 1>;
constexpr uint32_t loop_ring = 512;
using LoopHi = Uart<3, loop_pins, loop_ring, 2048, LoopTx, LoopRx, loop_opts>;
constexpr UartOptions loop_lo_opts{.half_duplex = true,
                                   .tx_speed = PinSpeed::medium,
                                   .single_wire_push_pull = true,
                                   .rx_priority = DmaPriority::low_weight_low};
using LoopLo = Uart<3, loop_pins, loop_ring, 2048, LoopTx, LoopRx, loop_lo_opts>;
/// The same ring below the copies with the interrupt transmitter (letter j):
/// the copies at `high` starve a transmit channel as they starve the ring,
/// and the CPU's transmitter keeps the wire full while the ring starves.
using LoopLoIrq = Uart<3, loop_pins, loop_ring, 2048, NoDmaEngine, LoopRx, loop_lo_opts>;

/// Which task the shared vectors serve: 0 none, 1 LoopHi, 2 LoopLo,
/// 3 LoopLoIrq; and the console's: false Serial, true ConsoleDma.
volatile uint8_t loop_mode = 0;
volatile bool console_dma = false;

/// The vectors' tallies: entries and the cycles spent in each body.
struct IsrTally {
    volatile uint32_t entries;
    volatile uint32_t cycles;
    void reset() {
        entries = 0;
        cycles = 0;
    }
};
IsrTally tx_tally{};
IsrTally rx_tally{};
IsrTally usart_tally{};
IsrTally console_tx_tally{};
IsrTally console_usart_tally{};

// ---- the copy load: thirteen copy engines --------------------------------------

/// The copy load (copy_load_h5.hpp): its settle bounded once for every suite.
template <uint8_t n, uint8_t ch>
using Load = h5load::Load<Ruler, n, ch>;
using h5load::LoadSet;

using Copies = LoadSet<Load<1, 2>, Load<1, 3>, Load<1, 4>, Load<1, 5>, Load<1, 6>, Load<1, 7>, Load<2, 0>, Load<2, 1>,
                       Load<2, 2>, Load<2, 3>, Load<2, 4>, Load<2, 5>, Load<2, 6>>;
static_assert(Copies::count == 13u);

// ---- shared buffers ----------------------------------------------------------------

alignas(32) uint8_t buf_a[8192];
alignas(32) uint8_t buf_b[8192];

uint32_t xorshift(uint32_t& x) {
    x ^= x << 13;
    x ^= x >> 17;
    x ^= x << 5;
    return x;
}

void fill_pattern(uint8_t* p, uint32_t n, uint32_t seed) {
    uint32_t x = seed;
    for (uint32_t i = 0; i < n; ++i) {
        p[i] = static_cast<uint8_t>(xorshift(x));
    }
}

uint32_t addr(const volatile void* p) { return static_cast<uint32_t>(reinterpret_cast<uintptr_t>(p)); }

bool drain_console() { return console_drain<Ruler, Serial>(); }

// ---- the waits for a block, bounded ---------------------------------------------
/// The longest a block of this suite takes while it runs: its longest
/// block, 8192 bytes (buf_a's whole), at docs/stm32h5/dma.md's slowest rate,
/// 0.25 byte a cycle (byte single, SRAM1 to SRAM3 on one port), times 3/2
/// for a channel with an 8-byte FIFO (1.33 against 1.99 in the same table):
/// 49 152 cycles alone; and at worst a thirteenth of the bus (letter n's
/// twelve copies beside it, letter j's thirteen and the ring): 638 976
/// cycles, 2.56 ms at 250 MHz.
constexpr uint32_t block_bound_cycles = 638'976u;
constexpr uint32_t block_bound_us = block_bound_cycles / (SysClock::hz / 1'000'000u) + 1u;

/// Wait for `done` at most block_bound_us; a block that outlasts it is a
/// failing verdict where it happens, never a suite that waits for ever.
template <typename F>
bool block_done(F&& done) {
    if (wait_until<Ruler>(done, block_bound_us)) {
        return true;
    }
    bench.verdict("a block ended within the longest a running block takes (block_bound_cycles)", false);
    return false;
}
/// A copy engine's block waited out (block_done()), abandoned when it
/// outlasts the bound so the next start finds the engine free.
template <typename E>
bool copy_done() {
    if (block_done([] { return !E::busy(); })) {
        return true;
    }
    (void)E::abandon();
    return false;
}

/// THE SAME WAIT INSIDE A TIMED SPAN. A measurement of a copy's whole time
/// (letters b, e and l) or of the access after the end (letter n) must poll
/// as the bare loop `while (!done()) {}` does, or the instrument changes
/// what it measures: block_done()'s loop is a call whose turns read the
/// cycle counter and may keep words on the stack, which is in SRAM3, the
/// far copies' destination (letter e's poll that stores to its stack ran a
/// copy at 2.48 bytes a cycle); measured through it, letter e's far copy
/// read 2.57 against the bare poll's 2.82 (docs/stm32h5/dma.md). Here
/// `done` is inlined into a loop of 256 bare turns, the cycle
/// counter (on the core's private bus, no SRAM) read once between runs of
/// them, every word in a register; the exit after the turn that saw `done`
/// true is the next instruction. `done` is a lambda marked always_inline
/// at every call (gcc keeps an unmarked one out of line, a call a turn).
/// The bound is block_done()'s.
template <typename F>
[[gnu::always_inline]] inline bool block_done_timed(F&& done) {
    const uint32_t t0 = CycleCounter::now();
    for (;;) {
        for (uint32_t k = 0; k < 256u; ++k) {
            if (done()) {
                return true;
            }
        }
        if (CycleCounter::now() - t0 >= block_bound_cycles) [[unlikely]] {
            bench.verdict("a block ended within the longest a running block takes (block_bound_cycles)", false);
            return false;
        }
    }
}
template <typename E>
[[gnu::always_inline]] inline bool copy_done_timed() {
    if (block_done_timed([]() __attribute__((always_inline)) { return !E::busy(); })) {
        return true;
    }
    (void)E::abandon();
    return false;
}

// =============================================================================
// a - the controllers
// =============================================================================
template <uint8_t N, uint8_t C>
bool channel_at_reset() {
    DMA_Channel_TypeDef& r = DmaChannel<N, C>::regs();
    return r.CCR == 0u && r.CSR == DMA_CSR_IDLEF && r.CTR1 == 0u && r.CTR2 == 0u && r.CBR1 == 0u &&
           r.CSAR == 0u && r.CDAR == 0u && r.CLLR == 0u && r.CLBAR == 0u;
}
template <uint8_t N, uint8_t... C>
bool all_at_reset(std::integer_sequence<uint8_t, C...>) {
    return (channel_at_reset<N, C>() && ...);
}

void ta_controllers() {
    const bool g1 = Dma<1>::bus_clock();
    const bool g2 = Dma<2>::bus_clock();
    print(serial, "  gates as found: GPDMA1 ", g1, ", GPDMA2 ", g2, " (RCC_AHB1ENR reset value 0xD0000100)", crlf);
    Dma<1>::init();
    Dma<2>::init();
    Dma<1>::reset();
    Dma<2>::reset();
    const bool r1 = all_at_reset<1>(std::make_integer_sequence<uint8_t, 8>{});
    const bool r2 = all_at_reset<2>(std::make_integer_sequence<uint8_t, 8>{});
    bench.verdict("after the RCC pulse all sixteen channels read 16.8's reset values (CxSR 0x1, the rest 0)",
                  r1 && r2);
    bench.verdict("GPDMA_MISR reads 0 on both controllers after the pulse",
                  Dma<1>::pending() == 0u && Dma<2>::pending() == 0u);

    // What CxCR.RESET leaves: a channel loaded with a level and enables,
    // reset while disabled.
    using Ch = DmaChannel<1, 4>;
    DMA_Channel_TypeDef& r = Ch::regs();
    r.CCR = (2u << DMA_CCR_PRIO_Pos) | DMA_CCR_TCIE | DMA_CCR_LAP;
    r.CTR2 = DMA_CTR2_SWREQ;
    r.CTR1 = DMA_CTR1_SINC | DMA_CTR1_DINC;
    const bool reset_ok = Ch::reset();
    print(serial, "  after CxCR.RESET on a disabled channel: CCR=", hex(r.CCR), " TR1=", hex(r.CTR1), " TR2=",
          hex(r.CTR2), crlf);
    bench.verdict("a reset clears EN and SUSP (16.8.9) - what the engines rely on",
                  reset_ok && (r.CCR & (DMA_CCR_EN | DMA_CCR_SUSP)) == 0u);
    Dma<1>::reset();
}

// =============================================================================
// b - a block on every channel
// =============================================================================
template <uint8_t N, uint8_t C>
bool block_on() {
    using Ch = DmaChannel<N, C>;
    constexpr uint32_t bytes = 1028;   // crosses a 1-Kbyte boundary, a whole number of words
    fill_pattern(buf_a, bytes, 0xC0FF'EE00u + N * 8u + C);
    for (uint32_t i = 0; i < bytes; ++i) {
        buf_b[i] = 0;
    }
    if (!Ch::load(DmaBlock{.source = addr(buf_a),
                           .destination = addr(buf_b),
                           .bytes = bytes,
                           .source_width = DmaWidth::word,
                           .destination_width = DmaWidth::word,
                           .source_burst = 4,
                           .destination_burst = 4})) {
        return false;
    }
    Ch::enable();
    if (!wait_until<Ruler>([] { return (Ch::status() & DmaFlag::complete) != 0u; }, 1000u)) {
        return false;
    }
    const uint32_t sr = Ch::status();
    bool same = true;
    for (uint32_t i = 0; i < bytes; ++i) {
        same = same && buf_b[i] == buf_a[i];
    }
    const bool regs = (sr & (DmaFlag::complete | DmaFlag::idle)) == (DmaFlag::complete | DmaFlag::idle) &&
                      (sr & DmaFlag::error) == 0u && !Ch::enabled() && Ch::remaining_bytes() == 0u &&
                      Ch::source() == addr(buf_a) + bytes && Ch::destination() == addr(buf_b) + bytes;
    if (!same || !regs) {
        print(serial, "  GPDMA", N, " ch", C, ": same=", same, " SR=", hex(sr), " BNDT=", Ch::remaining_bytes(),
              " SAR-src=", Ch::source() - addr(buf_a), " DAR-dst=", Ch::destination() - addr(buf_b), crlf);
    }
    Ch::clear(DmaFlag::all);
    return same && regs;
}
template <uint8_t N, uint8_t... C>
uint8_t blocks_on(std::integer_sequence<uint8_t, C...>) {
    return static_cast<uint8_t>((static_cast<uint8_t>(block_on<N, C>() ? 1u : 0u) + ...));
}

void tb_blocks() {
    Dma<1>::init();
    Dma<2>::init();
    Dma<1>::reset();
    Dma<2>::reset();
    const uint8_t ok1 = blocks_on<1>(std::make_integer_sequence<uint8_t, 8>{});
    const uint8_t ok2 = blocks_on<2>(std::make_integer_sequence<uint8_t, 8>{});
    print(serial, "  channels that moved 1028 bytes exactly: GPDMA1 ", ok1, "/8, GPDMA2 ", ok2, "/8", crlf);
    bench.verdict("every channel of both controllers moves a block byte-exact; after it TCF and IDLEF, EN clear, "
                  "BNDT 0, CxSAR and CxDAR one past the block (16.8.14, 16.8.15)",
                  ok1 == 8u && ok2 == 8u);
}

// =============================================================================
// c - the refusals
// =============================================================================
void tc_refusals() {
    using Copier = DmaCopyEngine<1, 4>;
    Copier::arm();
    DMA_Channel_TypeDef& r = DmaChannel<1, 4>::regs();
    r.CSAR = 0x1111'1110u;
    r.CBR1 = 0u;
    const uint32_t sar = r.CSAR;
    auto* w = reinterpret_cast<uint32_t*>(buf_a);
    auto* d = reinterpret_cast<uint32_t*>(buf_b);
    const bool empty = Copier::copy(d, w, 0u);
    const bool too_long = Copier::copy(d, w, 16384u) ||          // 65536 bytes
                          Copier::copy(d, w, 0x4000'0001u);     // whose bytes, in 32 bits, are 4
    const bool src_odd = Copier::copy(d, reinterpret_cast<const uint32_t*>(buf_a + 2), 4u);
    const bool dst_odd = Copier::copy(reinterpret_cast<uint32_t*>(buf_b + 1), w, 4u);
    const bool half_odd = Copier::copy(reinterpret_cast<uint16_t*>(buf_b + 1), reinterpret_cast<uint16_t*>(buf_a), 4u);
    const bool nulls = Copier::fill(d, static_cast<const uint32_t*>(nullptr), 4u);
    bench.verdict("the copy engine refuses an empty block, one past 65535 bytes, an unaligned source or "
                  "destination and a null cell",
                  !empty && !too_long && !src_odd && !dst_odd && !half_odd && !nulls);
    bench.verdict("a refusal writes nothing (CxSAR and CxBR1 as left, EN clear)",
                  r.CSAR == sar && r.CBR1 == 0u && (r.CCR & DMA_CCR_EN) == 0u);
    const bool longest = Copier::copy(buf_b, buf_a, 8192u);   // the longest a test buffer holds
    const bool second = Copier::copy(buf_b, buf_a, 4u);
    bench.verdict("a block in flight refuses the next one", longest && !second);
    (void)copy_done<Copier>();   // a block that outlasts the bound is its own failing verdict

    // The transmit engine, by hand on a scratch word.
    static volatile uint32_t sink = 0;
    LoopTx::arm(&sink, 0u, DmaPriority::low_weight_high, DmaIrq::none);
    const uint32_t dar = DmaChannel<1, 0>::regs().CDAR;
    const bool tx_empty = LoopTx::start(std::span<const uint8_t>());
    // Request 0 (adc1_dma) never comes: the first block waits in flight.
    const bool tx_first = LoopTx::start(std::span<const uint8_t>(buf_a, 8192u));
    const bool tx_second = LoopTx::start(std::span<const uint8_t>(buf_a, 8192u));
    LoopTx::stop();
    bench.verdict("the transmit engine refuses an empty run and a second block while one is in flight, and "
                  "its binding stands after stop()",
                  !tx_empty && tx_first && !tx_second && dar == addr(&sink) &&
                      DmaChannel<1, 0>::regs().CDAR == addr(&sink) && !LoopTx::busy());
    Dma<1>::reset();
}

// =============================================================================
// d - the copy engine at every beat and offset
// =============================================================================
template <typename E, typename T>
bool copy_case(uint32_t so, uint32_t dof, uint32_t count, bool fill) {
    constexpr uint32_t span = 1100;
    fill_pattern(buf_a, span + 64, 0xABCD'0000u + so * 97u + dof);
    for (uint32_t i = 0; i < span + 64; ++i) {
        buf_b[i] = 0x5Au;
    }
    T* dst = reinterpret_cast<T*>(buf_b + dof * sizeof(T));
    const T* src = reinterpret_cast<const T*>(buf_a + so * sizeof(T));
    const uint32_t faults = E::faults();
    const bool started = fill ? E::fill(dst, src, count) : E::copy(dst, src, count);
    if (!started || !copy_done<E>()) {
        return false;
    }
    for (uint32_t i = 0; i < count; ++i) {
        const T want = fill ? src[0] : src[i];
        if (dst[i] != want) {
            return false;
        }
    }
    // The guards: nothing before the destination or after its end touched.
    for (uint32_t i = 0; i < dof * sizeof(T); ++i) {
        if (buf_b[i] != 0x5Au) {
            return false;
        }
    }
    for (uint32_t i = (dof + count) * sizeof(T); i < (dof + count) * sizeof(T) + 16u; ++i) {
        if (buf_b[i] != 0x5Au) {
            return false;
        }
    }
    return E::faults() == faults;
}

template <typename E>
uint32_t copy_matrix() {
    uint32_t bad = 0;
    for (uint32_t so = 0; so < 8u; ++so) {
        for (uint32_t dof = 0; dof < 8u; ++dof) {
            bad += copy_case<E, uint8_t>(so, dof, 1037u, false) ? 0u : 1u;
            bad += copy_case<E, uint16_t>(so, dof, 517u, false) ? 0u : 1u;
            bad += copy_case<E, uint32_t>(so, dof, 259u, false) ? 0u : 1u;
            bad += copy_case<E, uint8_t>(so, dof, 1037u, true) ? 0u : 1u;
            bad += copy_case<E, uint16_t>(so, dof, 517u, true) ? 0u : 1u;
            bad += copy_case<E, uint32_t>(so, dof, 259u, true) ? 0u : 1u;
        }
    }
    return bad;
}

void td_copy() {
    using Big = DmaCopyEngine<1, 4>;     // 32-byte FIFO: sixteen-byte bursts
    using Small = DmaCopyEngine<2, 2>;   // 8-byte FIFO: four-byte bursts
    Big::arm();
    Small::arm();
    const uint32_t bad_big = copy_matrix<Big>();
    const uint32_t bad_small = copy_matrix<Small>();
    print(serial, "  384 cases a channel: GPDMA1 ch4 ", bad_big, " wrong, GPDMA2 ch2 ", bad_small, " wrong", crlf);
    bench.verdict("copy and fill at every beat, source and destination offset 0..7, across a 1-Kbyte boundary, "
                  "byte-exact with the guards intact, on a 32- and an 8-byte FIFO channel",
                  bad_big == 0u && bad_small == 0u);

    // abandon() mid-block: 8192 bytes, given up after 200 cycles.
    for (uint32_t i = 0; i < 8192u; ++i) {
        buf_b[i] = 0;
    }
    fill_pattern(buf_a, 8192u, 0x77u);
    const uint32_t f0 = Big::faults();
    const bool started = Big::copy(buf_b, buf_a, 8192u);
    const uint32_t t0 = Ruler::now();
    while (Ruler::now() - t0 < 200u) {
    }
    const bool abandoned = Big::abandon();
    uint32_t moved = 0;
    while (moved < 8192u && buf_b[moved] == buf_a[moved]) {
        ++moved;
    }
    print(serial, "  abandoned after 200 cycles: ", moved, " bytes in place", crlf);
    bench.verdict("abandon() stops a block mid-way, counts it, and the channel is stopped",
                  started && abandoned && Big::faults() == f0 + 1u && moved > 0u && moved < 8192u &&
                      !DmaChannel<1, 4>::enabled() && !Big::busy());
    const bool again = copy_case<Big, uint32_t>(0, 0, 259u, false);
    bench.verdict("the same channel copies right after abandon()", again);
}

// =============================================================================
// e - the throughput ladder
// =============================================================================
/// One raw copy of `bytes` with the given beat and bursts, timed from the
/// enable to TCF; returns cycles (0 on a failure).
template <uint8_t N, uint8_t C>
uint32_t timed_block(uint32_t src, uint32_t dst, uint32_t bytes, DmaWidth w, uint8_t burst, uint8_t sport,
                     uint8_t dport) {
    using Ch = DmaChannel<N, C>;
    (void)Ch::reset();
    if (!Ch::load(DmaBlock{.source = src,
                           .destination = dst,
                           .bytes = bytes,
                           .source_width = w,
                           .destination_width = w,
                           .source_burst = burst,
                           .destination_burst = burst,
                           .source_port = sport,
                           .destination_port = dport})) {
        return 0;
    }
    DMA_Channel_TypeDef& r = Ch::regs();
    const uint32_t cr = r.CCR | DMA_CCR_EN;
    const uint32_t t0 = Ruler::now();
    r.CCR = cr;
    const bool ended = block_done_timed(
        [&r]() __attribute__((always_inline)) { return (r.CSR & (DMA_CSR_TCF | DmaFlag::error)) != 0u; });
    const uint32_t t = Ruler::now() - t0;
    const bool ok = ended && (r.CSR & DmaFlag::error) == 0u;
    r.CFCR = DmaFlag::all;
    return ok ? t : 0u;
}

void print_rate(uint32_t bytes, uint32_t cycles) {
    // bytes per cycle in hundredths
    const uint32_t c100 = cycles == 0u ? 0u : (bytes * 100u + cycles / 2u) / cycles;
    print(serial, " ", c100 / 100u, ".", (c100 % 100u) / 10u, c100 % 10u);
}

/// The far buffers, 8192 bytes each, placed from the device header's SRAM
/// map (stm32h5/device_tables.hpp): one at SRAM2's base, one in SRAM3. The
/// stack sits at SRAM3's top, so the SRAM3 buffer goes 64 Kbytes in where
/// SRAM3 is larger than that (the H562/H563's 320 Kbytes) and at its base
/// where it is not (the H523's 64 Kbytes); far3_clear is how far above it
/// the stack pointer must be found: the buffer's 8 Kbytes and more than
/// any letter's stack below the top.
constexpr uint32_t far2_at = sram2_base;
constexpr uint32_t far3_at = sram3_bytes > 0x10000u ? sram3_base + 0x10000u : sram3_base;
constexpr uint32_t far3_clear = sram3_bytes > 0x10000u ? 0x10000u : 0x8000u;
static_assert(far3_at + far3_clear <= sram3_base + sram3_bytes, "brio test: the SRAM3 far buffer fits below the top");

void te_ladder() {
    Dma<1>::init();
    const uint32_t bss_end = addr(&__bss_end);
    uint32_t sp = 0;
    asm volatile("mov %0, sp" : "=r"(sp));
    constexpr uint32_t sram2 = far2_at;
    constexpr uint32_t sram3 = far3_at;
    const bool far_ok = bss_end <= sram2 && sp > sram3 + far3_clear;
    print(serial, "  .bss ends at ", hex(bss_end), ", sp ", hex(sp), crlf);
    if (!far_ok) {
        bench.skip("the image's RAM reaches SRAM2: the far buffers are not free");
        return;
    }
    constexpr uint32_t bytes = 8192;
    const uint32_t s1 = addr(buf_a);
    const uint32_t d1 = addr(buf_b);
    print(serial, "  bytes per core cycle at 250 MHz, 8192 bytes a block; columns: SRAM1->SRAM1 one port, "
          "split ports; SRAM1->SRAM3 one port, split ports; SRAM2->SRAM3 split", crlf);
    struct Row {
        DmaWidth w;
        uint8_t burst;
        const char* name;
    };
    constexpr Row rows[] = {{DmaWidth::byte, 1, "byte single "},  {DmaWidth::byte, 16, "byte INCR16 "},
                            {DmaWidth::half, 1, "half single "},  {DmaWidth::half, 8, "half INCR8  "},
                            {DmaWidth::word, 1, "word single "},  {DmaWidth::word, 4, "word INCR4  "},
                            {DmaWidth::word, 8, "word INCR8  "},  {DmaWidth::word, 16, "word INCR16 "}};
    uint32_t engine_word = 0;
    uint32_t single_word = 0;
    uint32_t best_near = 0;
    uint32_t best_far = 0;
    for (const Row& row : rows) {
        print(serial, "  ch4 ", row.name);
        const uint32_t a = timed_block<1, 4>(s1, d1, bytes, row.w, row.burst, 0, 0);
        const uint32_t b = timed_block<1, 4>(s1, d1, bytes, row.w, row.burst, 0, 1);
        const uint32_t c = timed_block<1, 4>(s1, sram3, bytes, row.w, row.burst, 0, 0);
        const uint32_t d = timed_block<1, 4>(s1, sram3, bytes, row.w, row.burst, 0, 1);
        const uint32_t e = timed_block<1, 4>(sram2, sram3, bytes, row.w, row.burst, 0, 1);
        print_rate(bytes, a);
        print_rate(bytes, b);
        print_rate(bytes, c);
        print_rate(bytes, d);
        print_rate(bytes, e);
        print(serial, crlf);
        if (row.w == DmaWidth::word && row.burst == 4u) {
            engine_word = b;
        }
        if (row.w == DmaWidth::word && row.burst == 1u) {
            single_word = a;
        }
        if (row.w == DmaWidth::word) {
            const uint32_t near = a < b ? a : b;
            const uint32_t far = c < d ? c : d;
            best_near = best_near == 0u || (near != 0u && near < best_near) ? near : best_near;
            best_far = best_far == 0u || (far != 0u && far < best_far) ? far : best_far;
        }
    }
    // What one access to a channel's registers costs the core: the
    // engines' block starts are a handful of them.
    {
        DMA_Channel_TypeDef& r = DmaChannel<1, 4>::regs();
        uint32_t sink = 0;
        const uint32_t l0 = Ruler::now();
        sink += r.CSR;
        sink += r.CSR;
        sink += r.CSR;
        sink += r.CSR;
        sink += r.CSR;
        sink += r.CSR;
        sink += r.CSR;
        sink += r.CSR;
        const uint32_t loads = Ruler::now() - l0;
        const uint32_t s0 = Ruler::now();
        r.CSAR = sink;
        r.CDAR = sink;
        r.CSAR = sink;
        r.CDAR = sink;
        r.CSAR = sink;
        r.CDAR = sink;
        r.CSAR = sink;
        r.CDAR = sink;
        asm volatile("dsb" ::: "memory");
        const uint32_t stores = Ruler::now() - s0;
        print(serial, "  eight loads of CxSR take ", loads, " cycles, eight stores to CxSAR/CxDAR and a DSB ", stores,
              crlf);
    }
    print(serial, "  ch0 (8-byte FIFO) word single, word INCR4:");
    const uint32_t s0 = timed_block<1, 0>(s1, d1, bytes, DmaWidth::word, 1, 0, 1);
    const uint32_t s4 = timed_block<1, 0>(s1, d1, bytes, DmaWidth::word, 4, 0, 1);
    print_rate(bytes, s0);
    print_rate(bytes, s4);
    print(serial, crlf);

    // The engine itself in both placements (its port chosen by the
    // addresses), its start alone, and the CPU's memcpy beside it.
    using Copier = DmaCopyEngine<1, 4>;
    Copier::arm();
    auto* far = reinterpret_cast<uint32_t*>(sram3);
    uint32_t launch = 0;
    uint32_t near_engine = 0;
    for (uint8_t pass = 0; pass < 2u; ++pass) {   // the second pass from the instruction cache
        const uint32_t l0 = Ruler::now();
        (void)Copier::copy(reinterpret_cast<uint32_t*>(buf_b), reinterpret_cast<const uint32_t*>(buf_a),
                           bytes / 4u);
        launch = Ruler::now() - l0;
        (void)copy_done_timed<Copier>();   // its own failing verdict past the bound
        near_engine = Ruler::now() - l0;
    }
    const uint32_t f0 = Ruler::now();
    (void)Copier::copy(far, reinterpret_cast<const uint32_t*>(buf_a), bytes / 4u);
    (void)copy_done_timed<Copier>();
    const uint32_t far_engine = Ruler::now() - f0;
    const uint32_t m0 = Ruler::now();
    __builtin_memcpy(buf_b, buf_a, bytes);
    asm volatile("" ::: "memory");
    const uint32_t mem = Ruler::now() - m0;
    const uint32_t m1 = Ruler::now();
    __builtin_memcpy(reinterpret_cast<void*>(sram3), buf_a, bytes);
    asm volatile("" ::: "memory");
    const uint32_t mem_far = Ruler::now() - m1;
    print(serial, "  DmaCopyEngine<1, 4> words, start to retire: SRAM1->SRAM1");
    print_rate(bytes, near_engine);
    print(serial, ", SRAM1->SRAM3");
    print_rate(bytes, far_engine);
    print(serial, "; its start alone ", launch, " cycles; the CPU's memcpy:");
    print_rate(bytes, mem);
    print_rate(bytes, mem_far);
    print(serial, " (one 32-bit AHB port: 4 bytes a cycle at most)", crlf);

    // A poll loop that touches SRAM while it waits, beside busy()'s, which
    // touches none: the same copy into SRAM3 waited for by a loop that
    // stores and reloads four words of its stack each turn (the stack is
    // at the top of the RAM, in SRAM3), as a call that saves four
    // registers would, and by one that also reads a word in SRAM1, where
    // the engine's state lives. Printed, not judged.
    {
        volatile uint32_t frame[4] = {};
        static volatile uint32_t near_word = 0;
        uint32_t t = 0;
        const uint32_t p0 = Ruler::now();
        (void)Copier::copy(far, reinterpret_cast<const uint32_t*>(buf_a), bytes / 4u);
        if (!block_done_timed([&frame, &t]() __attribute__((always_inline)) {
                frame[0] = t;
                frame[1] = t;
                frame[2] = t;
                frame[3] = t;
                t = frame[0] + frame[1] + frame[2] + frame[3];
                return !Copier::busy();
            })) {
            (void)Copier::abandon();
        }
        const uint32_t stack_poll = Ruler::now() - p0;
        const uint32_t p1 = Ruler::now();
        (void)Copier::copy(far, reinterpret_cast<const uint32_t*>(buf_a), bytes / 4u);
        if (!block_done_timed([&frame, &t]() __attribute__((always_inline)) {
                frame[0] = t;
                frame[1] = t;
                frame[2] = t;
                frame[3] = t;
                t = frame[0] + frame[1] + frame[2] + frame[3] + near_word;
                return !Copier::busy();
            })) {
            (void)Copier::abandon();
        }
        const uint32_t both_poll = Ruler::now() - p1;
        print(serial, "  SRAM1->SRAM3 under a poll loop that stores and reloads four stack words a turn:");
        print_rate(bytes, stack_poll);
        print(serial, ", and also reads a word in SRAM1:");
        print_rate(bytes, both_poll);
        print(serial, " (busy() alone:");
        print_rate(bytes, far_engine);
        print(serial, ")", crlf);
    }
    bench.verdict("every rung completed without an error", engine_word != 0u && single_word != 0u && s0 != 0u &&
                                                                 s4 != 0u && best_near != 0u && best_far != 0u);
    // The engine's copy is the best word rung of its placement plus its own
    // start and the poll that retires it: the start measured above, and the
    // poll's last turn, one CxCR load over AHB1 behind the channel's own
    // traffic and the bounded wait's read of the cycle counter, on the
    // core's private bus (under 50 cycles together); 1 % of the block beside
    // it for the bus.
    bench.verdict("the engine's words within one SRAM run at the best rung of that placement (+start +50 +1 %)",
                  near_engine <= best_near + launch + 50u + best_near / 100u);
    bench.verdict("the engine's words between two SRAMs run at the best rung of that placement (+start +50 +1 %)",
                  far_engine <= best_far + launch + 50u + best_far / 100u);
    Dma<1>::reset();
}

// =============================================================================
// f - the receive ring and the transmit engine on USART3's own echo
// =============================================================================
struct LoopResult {
    uint32_t sent;
    uint32_t received;
    uint32_t wrong;
    uint32_t laps;
    uint32_t cycles;
    uint8_t overruns;
    uint8_t hw_overruns;
    uint8_t faults;
    uint32_t skips;     ///< the skip epoch's moves during the run
    uint32_t writes;
    uint32_t judged;    ///< bytes released before the first counted loss
    uint32_t wrong_early; ///< of them, bytes not the stream's
};

template <typename L>
constexpr uint8_t loop_mode_of() {
    if constexpr (std::is_same_v<L, LoopHi>) {
        return 1u;
    } else if constexpr (std::is_same_v<L, LoopLo>) {
        return 2u;
    } else {
        static_assert(std::is_same_v<L, LoopLoIrq>, "a loop task the vectors serve");
        return 3u;
    }
}

/// N bytes of the xorshift sequence through the loop task `L`, at `baud`,
/// pumping the copy load meanwhile when `load` is set, from the moment
/// `load_from` bytes have come back (0: from the start). Counts and checks
/// every byte in order; the bytes of each run released while the skip
/// epoch still stands where init() left it are also counted apart
/// (`judged`, `wrong_early`): the stream up to its first counted loss.
template <typename L>
LoopResult run_loop(uint32_t baud, uint32_t n, bool load, uint32_t load_from = 0) {
    LoopResult res{};
    tx_tally.reset();
    rx_tally.reset();
    usart_tally.reset();
    if (!L::init(clock, baud)) {
        return res;
    }
    loop_mode = loop_mode_of<L>();
    const uint32_t skips0 = L::rx_skips();
    bool lost = false;
    uint32_t tx_seed = 0x2468'ACE1u;
    uint32_t rx_seed = 0x2468'ACE1u;
    uint8_t stage[256];
    uint32_t staged = 0;
    uint32_t staged_at = 0;
    const uint32_t budget = static_cast<uint32_t>((uint64_t{n} * 10u * SysClock::hz) / baud) * 4u + 25'000'000u;
    const uint32_t t0 = Ruler::now();
    while (res.received < n && Ruler::now() - t0 < budget) {
        if (load && res.received >= load_from) {
            Copies::pump();
        }
        if (res.sent < n) {
            if (staged_at == staged) {
                staged = n - res.sent < sizeof(stage) ? n - res.sent : static_cast<uint32_t>(sizeof(stage));
                for (uint32_t i = 0; i < staged; ++i) {
                    stage[i] = static_cast<uint8_t>(xorshift(tx_seed));
                }
                staged_at = 0;
            }
            const uint32_t q = L::write_bulk(std::span<const uint8_t>(stage + staged_at, staged - staged_at));
            if (q != 0u) {
                res.writes = res.writes + 1u;
                staged_at += q;
                res.sent += q;
            }
        }
        const auto run = L::read_span();
        if (!run.empty()) {
            uint32_t bad = 0;
            for (const uint8_t b : run) {
                if (b != static_cast<uint8_t>(xorshift(rx_seed))) {
                    bad = bad + 1u;
                }
            }
            res.wrong += bad;
            const uint32_t size = static_cast<uint32_t>(run.size());
            if (L::consume(size)) {
                res.received += size;
            }
            // The epoch read after the release, which counts a run torn
            // under the consumer, and after the vectors that count an
            // overrun had their chance: a run released before any loss
            // was counted is the stream's, byte for byte.
            if (!lost && L::rx_skips() == skips0) {
                res.judged += size;
                res.wrong_early += bad;
            } else {
                lost = true;
            }
        }
    }
    res.cycles = Ruler::now() - t0;
    // The line's IDLE after the last byte, then the counters.
    const uint32_t t1 = Ruler::now();
    while (Ruler::now() - t1 < 2'500'000u) {   // 10 ms
        if (load) {
            Copies::pump();
        }
    }
    res.laps = LoopRx::laps();
    res.overruns = L::rx_overruns();
    res.hw_overruns = L::hw_overruns();
    res.faults = L::dma_faults();
    res.skips = L::rx_skips() - skips0;
    L::release();
    loop_mode = 0;
    return res;
}

void print_loop(const LoopResult& r) {
    print(serial, "  sent ", r.sent, " received ", r.received, " wrong ", r.wrong, " laps ", r.laps, " ring overruns ",
          r.overruns, " ORE ", r.hw_overruns, " dma faults ", r.faults, " skips ", r.skips, crlf);
    print(serial, "  before the first counted loss: ", r.judged, " bytes, ", r.wrong_early, " of them wrong", crlf);
    print(serial, "  vectors: tx dma ", tx_tally.entries, " (", tx_tally.cycles, " cyc), rx dma ", rx_tally.entries,
          " (", rx_tally.cycles, " cyc), usart3 ", usart_tally.entries, " (", usart_tally.cycles, " cyc), writes ",
          r.writes, crlf);
}

bool loop_whole(const LoopResult& r, uint32_t n) {
    return r.sent == n && r.received == n && r.wrong == 0u && r.overruns == 0u && r.hw_overruns == 0u &&
           r.faults == 0u && r.skips == 0u;
}

void tf_loop() {
    constexpr uint32_t n = 16384;   // 32 laps of the 512-byte ring
    const uint32_t bauds[2] = {1'000'000u, 10'000'000u};
    for (const uint32_t baud : bauds) {
        if (!drain_console()) {
            bench.verdict("the console drained before the window", false);
            return;
        }
        const LoopResult r = run_loop<LoopHi>(baud, n, false);
        print(serial, "  at ", baud, " baud:", crlf);
        print_loop(r);
        bench.verdict("every byte arrives, in order, nothing lost or counted lost", loop_whole(r, n));
        // 16384 bytes from the ring's first element: 32 whole laps.
        bench.verdict("the laps counted are the bytes over the ring (32)", r.laps == n / loop_ring);
        // The half and the full mark of each lap, each its own entry: a half
        // lap is 256 bytes, 2.56 ms at 1 Mbaud and 256 us at 10 Mbaud, far
        // longer than the handler.
        bench.verdict("the receive channel's vector ran twice a lap (half and full marks), never more",
                      rx_tally.entries == 2u * r.laps);
        // Each write_bulk() that queued bytes starts at most one block on an
        // idle engine, and each completion starts at most one more for the
        // ring's remaining contiguous run, which wraps n / 2048 times.
        bench.verdict("transmit blocks: at most one per write and one per wrap of the 2048-byte ring",
                      tx_tally.entries <= r.writes + n / 2048u + 1u && tx_tally.entries >= n / 2048u);
        if (r.received != 0u) {
            const uint32_t per_kb = (rx_tally.cycles + tx_tally.cycles) * 1024u / r.received;
            print(serial, "  both DMA vectors: ", per_kb, " cycles per 1024 bytes moved", crlf);
        }
    }
    bench.verdict("the receive ring was never re-armed (the channel never stopped)", LoopRx::faults() == 0u);
}

// =============================================================================
// g - the console through the transmit engine
// =============================================================================
void tg_console() {
    static char text[1024];
    for (uint32_t i = 0; i < sizeof(text); ++i) {
        text[i] = (i % 64u) == 62u ? '\r' : (i % 64u) == 63u ? '\n' : static_cast<char>('a' + (i % 26u));
    }
    print(serial, "  1024 bytes (16 lines) through the console's transmit engine follow:", crlf);
    if (!drain_console()) {
        bench.verdict("the console drained before the block", false);
        return;
    }
    Serial::release();
    console_tx_tally.reset();
    console_usart_tally.reset();
    const bool up = ConsoleDma::init(clock, 115200);
    console_dma = true;
    const uint32_t t0 = Ruler::now();
    const uint32_t queued = ConsoleDma::write_bulk(std::span<const uint8_t>(reinterpret_cast<const uint8_t*>(text),
                                                                            sizeof(text)));
    const uint32_t cpu = Ruler::now() - t0;
    const bool idle = wait_until<Ruler>([] { return ConsoleDma::tx_idle(); }, 200'000u);
    const uint32_t span = Ruler::now() - t0;
    const uint32_t entries = console_tx_tally.entries;
    const uint32_t usart_entries = console_usart_tally.entries;
    const uint32_t vec_cycles = console_tx_tally.cycles;
    const uint8_t faults = ConsoleDma::dma_faults();
    ConsoleDma::release();
    console_dma = false;
    (void)Serial::init(clock, 115200);
    print(serial, crlf, "  queued ", queued, " in ", cpu, " cycles; tx_idle after ", span, " cycles; dma vector ",
          entries, " entry (", vec_cycles, " cycles); usart1 vector ", usart_entries, crlf);
    // 1024 frames of 10 bits at BRR 2170 (250 MHz / 115200, 115207 baud):
    // 1024 * 10 * 2170 = 22 220 800 cycles from the first start bit to the
    // last stop bit. Ahead of them, what is left of the idle frame init()'s
    // TE sends (56.5.5: "an idle frame is sent", 10 bits, 21 700 cycles),
    // and behind them wait_until()'s poll of tx_idle(), under 1000 cycles a
    // turn: [22 220 800, 22 220 800 + 21 700 + 1000].
    bench.verdict("the block took the wire time to the frame (22 220 800 .. 22 243 500 cycles)",
                  up && idle && span >= 22'220'800u && span <= 22'243'500u);
    bench.verdict("one block, one interrupt: the channel's completion, no USART entry, no fault",
                  queued == sizeof(text) && entries == 1u && usart_entries == 0u && faults == 0u);
}

// =============================================================================
// h - the errors
// =============================================================================
void th_errors() {
    using Ch = DmaChannel<1, 5>;
    Dma<1>::init();
    (void)Ch::reset();
    // 0xE000ED00 is the SCB on the core's private bus: no GPDMA master
    // reaches it (RM0481 2.1.5 lists what they reach).
    const bool loaded = Ch::load(DmaBlock{.source = 0xE000'ED00u,
                                          .destination = addr(buf_b),
                                          .bytes = 16u,
                                          .source_width = DmaWidth::word,
                                          .destination_width = DmaWidth::word});
    Ch::enable();
    const bool done = wait_until<Ruler>([] { return (Ch::status() & DmaFlag::error) != 0u; }, 1000u);
    const uint32_t sr = Ch::status();
    print(serial, "  a source on the core's private bus: SR=", hex(sr), " CCR=", hex(Ch::control()), crlf);
    bench.verdict("a source no master reaches: DTEF, IDLEF, EN cleared by the hardware (16.4.17)",
                  loaded && done && (sr & DmaFlag::data_error) != 0u && (sr & DmaFlag::idle) != 0u &&
                      !Ch::enabled());
    // 16.4.17: a reset before the next enable; then a good block.
    const bool reset = Ch::reset();
    fill_pattern(buf_a, 64u, 0x99u);
    const bool reload = Ch::load(DmaBlock{.source = addr(buf_a),
                                          .destination = addr(buf_b),
                                          .bytes = 64u,
                                          .source_width = DmaWidth::word,
                                          .destination_width = DmaWidth::word});
    Ch::enable();
    const bool done2 = wait_until<Ruler>([] { return (Ch::status() & DmaFlag::complete) != 0u; }, 1000u);
    bool same = true;
    for (uint32_t i = 0; i < 64u; ++i) {
        same = same && buf_b[i] == buf_a[i];
    }
    bench.verdict("after the reset the same channel moves a good block", reset && reload && done2 && same);

    // A setting error: BNDT not a whole number of the source's words.
    (void)Ch::reset();
    DMA_Channel_TypeDef& r = Ch::regs();
    r.CTR1 = (2u << DMA_CTR1_SDW_LOG2_Pos) | (2u << DMA_CTR1_DDW_LOG2_Pos) | DMA_CTR1_SINC | DMA_CTR1_DINC;
    r.CTR2 = DMA_CTR2_SWREQ;
    r.CBR1 = 6u;
    r.CSAR = addr(buf_a);
    r.CDAR = addr(buf_b);
    r.CCR = DMA_CCR_EN;
    const bool use = wait_until<Ruler>([] { return (Ch::status() & DmaFlag::error) != 0u; }, 1000u);
    const uint32_t sr2 = Ch::status();
    print(serial, "  BNDT 6 at word beats: SR=", hex(sr2), crlf);
    bench.verdict("a block of 6 bytes at word beats is a setting error: USEF, the channel disabled",
                  use && (sr2 & DmaFlag::setting_error) != 0u && !Ch::enabled());
    // The copy engine through a source it cannot reach: counted, freed.
    using Copier = DmaCopyEngine<1, 5>;
    Copier::arm();
    const uint32_t f0 = Copier::faults();
    const bool started = Copier::copy(reinterpret_cast<uint32_t*>(buf_b), reinterpret_cast<const uint32_t*>(0xE000'ED00u),
                                      4u);
    const bool failed_ended = copy_done<Copier>();
    const bool after = Copier::copy(reinterpret_cast<uint32_t*>(buf_b), reinterpret_cast<const uint32_t*>(buf_a), 16u);
    const bool after_ended = copy_done<Copier>();
    bench.verdict("the copy engine counts the error, resets the channel, and copies again",
                  started && failed_ended && Copier::faults() == f0 + 1u && after && after_ended &&
                      Copier::faults() == f0 + 1u);
    Dma<1>::reset();
}

// =============================================================================
// i - a released requester
// =============================================================================
uint32_t stray_moved(uint32_t wait_cycles, uint8_t request = gpdma_usart_tx_request(3)) {
    using Ch = DmaChannel<1, 0>;
    static volatile uint32_t scratch = 0;
    static const uint8_t cell[4] = {0xA1, 0xB2, 0xC3, 0xD4};
    (void)Ch::reset();
    (void)Ch::load(DmaBlock{.source = addr(cell),
                            .destination = addr(&scratch),
                            .bytes = 4u,
                            .source_width = DmaWidth::byte,
                            .destination_width = DmaWidth::byte,
                            .destination_increment = false,
                            .software_request = false,
                            .request = request,
                            .destination_request = true});
    Ch::enable();
    const uint32_t t0 = Ruler::now();
    while (Ruler::now() - t0 < wait_cycles) {
    }
    const uint32_t left = Ch::remaining_bytes();
    (void)Ch::reset();
    return 4u - left;
}

/// USART3 out of reset with UE, TE and DMAT set: TXFNF stands, so its
/// transmit request does. The channels below write a scratch word, not
/// TDR, so the request never falls on its own.
void stage_usart3() {
    constexpr UsartBusClock bc = usart_bus_clock(3);
    Rcc::apb1l_clock(bc.mask, true);
    Rcc::apb1l_reset(bc.mask);
    USART3->BRR = 25u;
    USART3->CR3 = USART_CR3_DMAT;
    USART3->CR1 = USART_CR1_UE | USART_CR1_TE;
}

void ti_released() {
    constexpr UsartBusClock bc = usart_bus_clock(3);
    static_assert(bc.bus == UsartBus::apb1l);
    Dma<1>::init();
    // A request no channel has served yet, behind a closed gate: a channel
    // enabled there, and one enabled after the gate reopens, then the
    // pulse init() starts from (docs/design/dma.md, the release contract).
    stage_usart3();
    Rcc::apb1l_clock(bc.mask, false);
    const uint32_t held_gated = stray_moved(25'000u);
    Rcc::apb1l_clock(bc.mask, true);
    const uint32_t held_reopened = stray_moved(25'000u);
    Rcc::apb1l_reset(bc.mask);
    const uint32_t held_cr3 = USART3->CR3;
    const uint32_t held_reset = stray_moved(25'000u);
    // A request a channel has served (the control: the channel's four
    // bytes), then gated with UE, TE and DMAT standing - what a program
    // that stopped a running transport some other way, or a debugger,
    // leaves.
    stage_usart3();
    const uint32_t live = stray_moved(25'000u);
    Rcc::apb1l_clock(bc.mask, false);
    const uint32_t gated = stray_moved(25'000u);
    Rcc::apb1l_clock(bc.mask, true);
    const uint32_t cr1_reopened = USART3->CR1;
    const uint32_t cr3_reopened = USART3->CR3;
    const uint32_t isr_reopened = USART3->ISR;
    const uint32_t reopened = stray_moved(25'000u);
    // UE dropped and raised again, ES0565 2.16.2's workaround for a USART
    // that stopped raising its transmit request.
    USART3->CR1 = USART_CR1_TE;
    USART3->CR1 = USART_CR1_UE | USART_CR1_TE;
    const uint32_t ue_toggled = stray_moved(25'000u);
    // The pulse init() starts from.
    Rcc::apb1l_reset(bc.mask);
    const uint32_t cr3_after = USART3->CR3;
    const uint32_t after_reset = stray_moved(25'000u);
    // The task's own release(): UE cleared, the engines stopped, the gate
    // closed, DMAT and DMAR left set behind it.
    (void)LoopHi::init(clock, 1'000'000u);
    loop_mode = 1;
    LoopHi::release();
    loop_mode = 0;
    const uint32_t task_released = stray_moved(25'000u);
    // The transport initialized again over a gated USART left enabled: a
    // request held (never served), then a request lost (served, gated,
    // reopened, gated again).
    stage_usart3();
    Rcc::apb1l_clock(bc.mask, false);
    const LoopResult over_held = run_loop<LoopHi>(1'000'000u, 1024u, false);
    print(serial, "  the task's init() over a gated USART, its request held:", crlf);
    print_loop(over_held);
    stage_usart3();
    (void)stray_moved(25'000u);
    Rcc::apb1l_clock(bc.mask, false);
    Rcc::apb1l_clock(bc.mask, true);
    const uint32_t lost = stray_moved(25'000u);
    Rcc::apb1l_clock(bc.mask, false);
    const LoopResult over_lost = run_loop<LoopHi>(1'000'000u, 1024u, false);
    Rcc::apb1l_clock(bc.mask, false);
    print(serial, "  bytes a channel on usart3_tx took (of 4), a request never served: behind the gate ", held_gated,
          ", reopened ", held_reopened, ", after the reset pulse ", held_reset, " (CR3=", hex(held_cr3), ")", crlf);
    print(serial, "  a request served (the control ", live, "): gated ", gated, ", reopened without a reset ", reopened,
          " (CR1=", hex(cr1_reopened), " CR3=", hex(cr3_reopened), " ISR=", hex(isr_reopened),
          "), UE dropped and raised ", ue_toggled, ", after the reset pulse ", after_reset, " (CR3=", hex(cr3_after),
          ")", crlf);
    print(serial, "  behind the task's release() ", task_released, crlf);
    print(serial, "  the task's init() over a gated USART, its request lost (", lost, " bytes before):", crlf);
    print_loop(over_lost);
    bench.verdict("a request no channel has served stands behind a closed gate (a channel enabled there takes its "
                  "four bytes, and another after the gate reopens), and the reset pulse withdraws it (CR3 0)",
                  held_gated == 4u && held_reopened == 4u && held_reset == 0u &&
                      (held_cr3 & (USART_CR3_DMAT | USART_CR3_DMAR)) == 0u);
    bench.verdict("the control: with UE, TE and DMAT set the request moves the channel's four bytes", live == 4u);
    bench.verdict("a request a channel has served is lost behind a closed gate and stays lost when it reopens "
                  "(TXFNF set in ISR); UE dropped and raised brings it back (ES0565 2.16.2's workaround)",
                  gated == 0u && reopened == 0u && (isr_reopened & USART_ISR_TXE_TXFNF) != 0u && ue_toggled == 4u);
    bench.verdict("after the reset init() pulses, a channel on the USART's request moves nothing",
                  after_reset == 0u && (cr3_after & (USART_CR3_DMAT | USART_CR3_DMAR)) == 0u);
    bench.verdict("behind the task's own release() (UE cleared, the gate closed) a channel on its request moves nothing",
                  task_released == 0u);
    bench.verdict("the transport initialized again over a gated USART, its request held or lost, carries every byte",
                  loop_whole(over_held, 1024u) && lost == 0u && loop_whole(over_lost, 1024u));
    Dma<1>::reset();
}

// =============================================================================
// j - under contention
// =============================================================================
void tj_contention() {
    constexpr uint32_t n = 16384;
    constexpr uint32_t baud = 10'000'000u;
    Copies::prime();
    Copies::arm(DmaPriority::low_weight_low);
    if (!drain_console()) {
        bench.verdict("the console drained before the window", false);
        return;
    }
    const LoopResult r = run_loop<LoopHi>(baud, n, true);
    const uint32_t blocks = Copies::blocks();
    const bool copies_ok = Copies::settle_and_check();
    print(serial, "  ring at its default level (high), thirteen copies at low_weight_low, 10 Mbaud:", crlf);
    print_loop(r);
    print(serial, "  copies: ", blocks, " blocks of 2 Kbytes (", blocks * 2u, " Kbytes) while the loop ran", crlf);
    bench.verdict("every byte arrives, in order, nothing lost or counted lost, under the load", loop_whole(r, n));
    bench.verdict("two receive interrupts a lap, the laps the bytes over the ring",
                  r.laps == n / loop_ring && rx_tally.entries == 2u * r.laps);
    // The load is real: thirteen channels each start a block whenever the
    // loop finds them idle; 16384 bytes at 10 Mbaud take 16.4 ms, and one
    // 2-Kbyte block takes some 2 us alone, so even a hundredth of the bus
    // gives the thirteen together more than a thousand blocks.
    bench.verdict("the copies ran throughout (more than 1000 blocks) and every last block is exact",
                  blocks > 1000u && copies_ok);

    // The knob turned down: the ring at low_weight_low, the copies at high.
    // The bytes leave from the interrupt transmitter, which no copy starves:
    // a transmit channel at low_weight_high starves below the copies with
    // the ring, and a wire that carries a few dozen bytes overruns the
    // receiver on some runs only (docs/stm32h5/dma.md, letter j). At 10
    // Mbaud a frame is 1 us, and the receive FIFO and the shift register
    // hold nine: a ring that is not granted for 9 us overruns. The copies
    // run back to back at `high` on both controllers for the whole 16 ms,
    // so the letter requires the overrun: a run that saw none did not
    // reach the stage, and fails here rather than passing on nothing.
    Copies::arm(DmaPriority::high);
    Copies::prime();
    if (!drain_console()) {
        bench.verdict("the console drained before the starved window", false);
        return;
    }
    // The copies start once 1024 bytes have come back: until then nothing
    // outranks the ring, so the stream up to the first counted loss holds
    // those 1024 bytes at least, and its order is judged on them.
    constexpr uint32_t clean_head = 1024;
    const LoopResult lo = run_loop<LoopLoIrq>(baud, n, true, clean_head);
    const bool lo_copies = Copies::settle_and_check();
    print(serial, "  ring at low_weight_low, copies at high, the interrupt transmitter:", crlf);
    print_loop(lo);
    bench.verdict("the starved ring overran, and said so: the USART's overrun (ORE) counted, the skip epoch moved",
                  lo.sent == n && lo.hw_overruns != 0u && lo.skips != 0u);
    bench.verdict("the 1024 bytes before the copies and every byte released after them before the first counted "
                  "loss are the stream's, in order",
                  lo.judged >= clean_head && lo.wrong_early == 0u);
    // The receiver after the starvation, with no kick (Stm32h5Usart's
    // rx_request_restart is false): a quiet line, then a burst alone, on
    // the transport the ring serves by default.
    const LoopResult after = run_loop<LoopHi>(baud, 4096u, false);
    print(serial, "  the receiver after it, no load:", crlf);
    print_loop(after);
    bench.verdict("after a ring starved into overrun the next burst arrives whole: no wedge without the kick",
                  loop_whole(after, 4096u) && lo_copies);
}

// =============================================================================
// k - the arbiter's weights
// =============================================================================
void tk_weights() {
    using A = DmaChannel<1, 4>;
    using B = DmaChannel<1, 5>;
    Dma<1>::init();
    constexpr uint32_t half = 4096;   // each channel's block
    struct Pair {
        DmaPriority a;
        DmaPriority b;
        const char* name;
    };
    constexpr Pair pairs[] = {{DmaPriority::low_weight_low, DmaPriority::low_weight_low, "0 vs 0"},
                              {DmaPriority::low_weight_low, DmaPriority::low_weight_mid, "0 vs 1"},
                              {DmaPriority::low_weight_low, DmaPriority::low_weight_high, "0 vs 2"},
                              {DmaPriority::low_weight_low, DmaPriority::high, "0 vs 3"}};
    uint32_t done_a[4] = {};
    uint32_t done_b[4] = {};
    bool b_ahead = true;
    bool equal_share = true;
    bool weights = false;
    for (const uint8_t burst : {uint8_t{4}, uint8_t{1}}) {
    print(serial, "  bursts of ", burst, burst == 4u ? " words (half the FIFO):" : " word (a quarter of half the FIFO):",
          crlf);
    for (uint8_t i = 0; i < 4u; ++i) {
        (void)A::reset();
        (void)B::reset();
        // Both channels read SRAM1 over port 0 and write SRAM1 over port 1,
        // in four-word bursts: one pair of ports, one slave each way.
        const DmaBlock base{.source = addr(buf_a),
                            .destination = addr(buf_b),
                            .bytes = half,
                            .source_width = DmaWidth::word,
                            .destination_width = DmaWidth::word,
                            .source_burst = burst,
                            .destination_burst = burst};
        DmaBlock ba = base;
        ba.priority = pairs[i].a;
        DmaBlock bb = base;
        bb.source = addr(buf_a + half);
        bb.destination = addr(buf_b + half);
        bb.priority = pairs[i].b;
        (void)A::load(ba);
        (void)B::load(bb);
        DMA_Channel_TypeDef& ra = A::regs();
        DMA_Channel_TypeDef& rb = B::regs();
        const uint32_t ca = ra.CCR | DMA_CCR_EN;
        const uint32_t cb = rb.CCR | DMA_CCR_EN;
        uint32_t left_a = 0;
        uint32_t left_b = 0;
        {
            InterruptGuard guard;   // two enables two stores apart, the sample 600 cycles on
            rb.CCR = cb;
            ra.CCR = ca;
            const uint32_t t0 = Ruler::now();
            while (Ruler::now() - t0 < 600u) {
            }
            left_a = ra.CBR1 & DMA_CBR1_BNDT_Msk;
            left_b = rb.CBR1 & DMA_CBR1_BNDT_Msk;
        }
        (void)block_done([] {   // its own failing verdict past the bound
            return (A::status() & (DmaFlag::complete | DmaFlag::error)) != 0u &&
                   (B::status() & (DmaFlag::complete | DmaFlag::error)) != 0u;
        });
        done_a[i] = half - left_a;
        done_b[i] = half - left_b;
        print(serial, "  levels ", pairs[i].name, ": 600 cycles in, A read ", done_a[i], " and B ", done_b[i],
              " bytes", crlf);
        A::clear(DmaFlag::all);
        B::clear(DmaFlag::all);
    }
    for (uint8_t i = 0; i < 4u; ++i) {
        b_ahead = b_ahead && done_b[i] + 16u >= done_a[i];
    }
    equal_share = equal_share && done_a[0] * 4u >= done_b[0] * 3u && done_b[0] * 4u >= done_a[0] * 3u;
    if (burst == 1u) {
        // Single beats: 16.4.11's weights, B/A = 3 at level 1 and 5 at
        // level 2 (example 1), and fixed priority at level 3, A then held to
        // what it read before B's first grant (one 16-byte half FIFO). The
        // counts are whole words; +-10 % covers a word either side of a
        // couple of hundred and the FIFO's pipelining at the sample.
        weights = done_a[1] * 27u <= done_b[1] * 10u && done_b[1] * 10u <= done_a[1] * 33u &&
                  done_a[2] * 45u <= done_b[2] * 10u && done_b[2] * 10u <= done_a[2] * 55u && done_a[3] <= 16u;
    }
    }
    // 16.4.11's example 1 for two requests always active: equal levels
    // share equally, level 1 takes three times level 0's share, level 2
    // five times, level 3 all of it. Judged here is what two copies on one
    // pair of ports show: each level against 0 takes at least what equal
    // levels did, and B moves at least as much as A at every pair; the
    // ratios are printed. A burst is 16 bytes either side of the sample.
    bench.verdict("at every pair of levels and both bursts B, the higher, moved at least as much as A", b_ahead);
    bench.verdict("equal levels share: the two within a quarter of each other at both bursts", equal_share);
    bench.verdict("single beats: B/A within 10 % of 3 at level 1 and of 5 at level 2, A held to one half FIFO at "
                  "level 3 (16.4.11)",
                  weights);
    Dma<1>::reset();
}

void banner() {
    print(serial, crlf,
          "test_stm32h5_dma - the GPDMA: the channels, the copy engine, the USART's engines on its own echo, "
          "under contention",
          crlf);
    bench.menu();
}

// =============================================================================
// l - what a copy costs the core
// =============================================================================
/// The least and the most of a series of cycle counts.
struct Span {
    uint32_t least = ~0u;
    uint32_t most = 0;
    void take(uint32_t v) {
        least = v < least ? v : least;
        most = v > most ? v : most;
    }
};
void print_span(const Span& s) {
    print(serial, " ", s.least);
    if (s.most != s.least) {
        print(serial, "..", s.most);
    }
}

void tl_cost() {
    using Copier = DmaCopyEngine<1, 4>;
    constexpr uint32_t runs = 32;
    constexpr uint32_t far_at = far3_at;   // in SRAM3, clear of the stack (letter e's check)
    uint32_t sp = 0;
    asm volatile("mov %0, sp" : "=r"(sp));
    if (addr(&__bss_end) > far_at || sp <= far_at + far3_clear) {
        bench.skip("the image's RAM reaches the far buffer");
        return;
    }
    Copier::arm();
    auto* near = reinterpret_cast<uint32_t*>(buf_b);
    auto* far = reinterpret_cast<uint32_t*>(far_at);
    const auto* src = reinterpret_cast<const uint32_t*>(buf_a);
    fill_pattern(buf_a, 8192u, 0x1357u);

    Span ruler{};
    for (uint32_t i = 0; i < runs; ++i) {
        const uint32_t t0 = Ruler::now();
        ruler.take(Ruler::now() - t0);
    }
    print(serial, "  two reads of the ruler are");
    print_span(ruler);
    print(serial, " cycles apart; every figure below includes them", crlf);

    // The start alone, the block before it retired by busy(), the first run
    // (the instruction cache cold) thrown away.
    Span start_near{};
    Span start_far{};
    Span start_fill{};
    Span start_unretired{};
    Span refused{};
    Span last_poll{};
    static uint32_t cell = 0xC311'C311u;
    const uint32_t f0 = Copier::faults();
    bool started = true;
    const auto ended = [] { (void)block_done([] { return !DmaChannel<1, 4>::enabled(); }); };
    // THE REFUSAL IS JUDGED UNDER A MASK, OVER A BLOCK THAT OUTLASTS ITS
    // WINDOW BY CONSTRUCTION. From the first start's enable to the second
    // start's read of CxCR run the first start's tail, two ruler reads, a
    // take() and the second start up to its load - under the two spans
    // printed (start and refusal, some 67 and 33 cycles) and a few more,
    // so under 120 cycles. The block is 1024 bytes, and no copy moves more
    // than the 4 bytes a cycle of one 32-bit port (the page's fastest
    // measured copy is 2.89, 72 % of that), so it runs at least 256 cycles.
    // What could still end it inside the window is an interrupt longer than
    // the block's remainder - the tick, the console's transmitter - and the
    // mask keeps every one out of it.
    for (uint32_t i = 0; i <= runs; ++i) {
        const bool keep = i != 0u;
        uint32_t t0 = 0;
        uint32_t t = 0;
        bool ok = false;
        {
            InterruptGuard guard;
            t0 = Ruler::now();
            ok = Copier::copy(near, src, 256u);
            t = Ruler::now() - t0;
            if (keep) {
                start_near.take(t);
            }
            started = started && ok;
            t0 = Ruler::now();
            ok = Copier::copy(near, src, 256u);   // the block above still runs
            t = Ruler::now() - t0;
            if (keep) {
                refused.take(t);
            }
            started = started && !ok;
        }
        ended();
        t0 = Ruler::now();
        ok = Copier::busy();                 // the one answer of a block that retires it
        t = Ruler::now() - t0;
        if (keep) {
            last_poll.take(t);
        }
        started = started && !ok;

        t0 = Ruler::now();
        ok = Copier::copy(far, src, 64u);
        t = Ruler::now() - t0;
        if (keep) {
            start_far.take(t);
        }
        started = started && ok && copy_done<Copier>();

        t0 = Ruler::now();
        ok = Copier::fill(near, &cell, 64u);
        t = Ruler::now() - t0;
        if (keep) {
            start_fill.take(t);
        }
        started = started && ok;
        ended();
        t0 = Ruler::now();
        ok = Copier::copy(near, src, 64u);   // the block above never asked about
        t = Ruler::now() - t0;
        if (keep) {
            start_unretired.take(t);
        }
        started = started && ok && copy_done<Copier>();
    }
    print(serial, "  start, words within SRAM1:");
    print_span(start_near);
    print(serial, "; SRAM1 to SRAM3:");
    print_span(start_far);
    print(serial, "; a fill:");
    print_span(start_fill);
    print(serial, "; after a block nobody asked about:");
    print_span(start_unretired);
    print(serial, crlf, "  a start refused while a block runs:");
    print_span(refused);
    print(serial, "; the busy() that answers false:");
    print_span(last_poll);
    print(serial, crlf);

    // The whole of a copy and the CPU's own, by length: from the call to the
    // answer that the block is done.
    print(serial, "  bytes: the engine within SRAM1, to SRAM3; memcpy within SRAM1, to SRAM3 (cycles)", crlf);
    uint32_t wins_at = 0;
    for (uint32_t bytes = 16; bytes <= 2048u; bytes <<= 1) {
        Span e_near{};
        Span e_far{};
        Span m_near{};
        Span m_far{};
        for (uint32_t i = 0; i <= runs; ++i) {
            uint32_t t0 = Ruler::now();
            started = Copier::copy(near, src, bytes / 4u) && copy_done_timed<Copier>() && started;
            const uint32_t a = Ruler::now() - t0;
            t0 = Ruler::now();
            started = Copier::copy(far, src, bytes / 4u) && copy_done_timed<Copier>() && started;
            const uint32_t b = Ruler::now() - t0;
            t0 = Ruler::now();
            __builtin_memcpy(near, src, bytes);
            asm volatile("" ::: "memory");
            const uint32_t c = Ruler::now() - t0;
            t0 = Ruler::now();
            __builtin_memcpy(far, src, bytes);
            asm volatile("" ::: "memory");
            const uint32_t d = Ruler::now() - t0;
            if (i != 0u) {
                e_near.take(a);
                e_far.take(b);
                m_near.take(c);
                m_far.take(d);
            }
        }
        print(serial, "  ", bytes, ":");
        print_span(e_near);
        print(serial, ",");
        print_span(e_far);
        print(serial, ";");
        print_span(m_near);
        print(serial, ",");
        print_span(m_far);
        print(serial, crlf);
        if (wins_at == 0u && start_near.most < m_near.least) {
            wins_at = bytes;
        }
    }
    print(serial, "  the start alone costs the core less than memcpy from ", wins_at, " bytes on", crlf);
    bench.verdict("every start started, every start over a running block was refused, and no fault was counted",
                  started && Copier::faults() == f0);
    Dma<1>::reset();
}

// =============================================================================
// m - abandon() swept across a block's end
// =============================================================================
/// `n` (0..7) single cycles, for the phase a loop over the ruler has not got.
[[gnu::noinline]] void few_cycles(uint32_t n) {
    switch (n) {
    case 7: asm volatile("nop"); [[fallthrough]];
    case 6: asm volatile("nop"); [[fallthrough]];
    case 5: asm volatile("nop"); [[fallthrough]];
    case 4: asm volatile("nop"); [[fallthrough]];
    case 3: asm volatile("nop"); [[fallthrough]];
    case 2: asm volatile("nop"); [[fallthrough]];
    case 1: asm volatile("nop"); break;
    default: break;
    }
}

void tm_abandon() {
    using Copier = DmaCopyEngine<1, 4>;
    Copier::arm();
    auto* dst = reinterpret_cast<uint32_t*>(buf_b);
    const auto* src = reinterpret_cast<const uint32_t*>(buf_a);
    constexpr uint32_t words = 64;
    fill_pattern(buf_a, words * 4u, 0x2468u);
    uint32_t stopped = 0;
    uint32_t over = 0;
    uint32_t slow = 0;
    uint32_t slow_first = 0;
    uint32_t slow_csr = 0;
    uint32_t slow_ccr = 0;
    uint32_t miscounted = 0;
    uint32_t left_running = 0;
    uint32_t bad_after = 0;
    Span took{};
    for (uint32_t wait = 0; wait < 320u; ++wait) {
        for (uint32_t phase = 0; phase < 8u; ++phase) {
            const uint32_t f0 = Copier::faults();
            if (!Copier::copy(dst, src, words)) {
                ++bad_after;
                Copier::arm();
                continue;
            }
            const uint32_t t0 = Ruler::now();
            while (Ruler::now() - t0 < wait) {
            }
            few_cycles(phase);
            const uint32_t a0 = Ruler::now();
            const bool gave_up = Copier::abandon();
            const uint32_t t = Ruler::now() - a0;
            took.take(t);
            (gave_up ? stopped : over) += 1u;
            // A suspension waits for the bursts under way, sixteen bytes on
            // each port, some tens of cycles with the stop's own code; the
            // limit of a wait for a flag that never comes is 200 000 turns,
            // millions of cycles. 2000 is far from both.
            if (t > 2000u) {
                if (slow == 0u) {
                    slow_first = wait * 8u + phase;
                    slow_csr = DmaChannel<1, 4>::status();
                    slow_ccr = DmaChannel<1, 4>::control();
                }
                ++slow;
            }
            miscounted += Copier::faults() - f0 == (gave_up ? 1u : 0u) ? 0u : 1u;
            left_running += DmaChannel<1, 4>::enabled() || Copier::busy() ? 1u : 0u;
            if (slow > 20u) {
                break;
            }
        }
        if (slow > 20u) {
            break;
        }
        // The channel as the sweep leaves it copies a block whole.
        for (uint32_t i = 0; i < words; ++i) {
            dst[i] = 0;
        }
        bool ok = Copier::copy(dst, src, words) && copy_done<Copier>();
        for (uint32_t i = 0; ok && i < words; ++i) {
            ok = dst[i] == src[i];
        }
        bad_after += ok ? 0u : 1u;
    }
    print(serial, "  ", stopped, " blocks stopped, ", over, " found over; abandon() took");
    print_span(took);
    print(serial, " cycles; past 2000: ", slow);
    if (slow != 0u) {
        print(serial, " (first at step ", slow_first, ", CxSR ", hex(slow_csr), ", CxCR ", hex(slow_ccr), ")");
    }
    print(serial, "; counted wrong ", miscounted, ", left running ", left_running, ", bad copies after ", bad_after,
          crlf);
    bench.verdict("abandon() at every moment of a block and past its end answers without waiting for a flag that "
                  "does not come, and counts what it stopped",
                  stopped != 0u && over != 0u && slow == 0u && miscounted == 0u);
    bench.verdict("the channel is stopped after each, and the next copy is exact",
                  left_running == 0u && bad_after == 0u);
    Dma<1>::reset();
}

// =============================================================================
// n - what busy() stands on
// =============================================================================
/// Every copy engine but GPDMA1's channel 4, which the letter drives.
using OtherCopies = LoadSet<Load<1, 2>, Load<1, 3>, Load<1, 5>, Load<1, 6>, Load<1, 7>, Load<2, 0>, Load<2, 1>,
                            Load<2, 2>, Load<2, 3>, Load<2, 4>, Load<2, 5>, Load<2, 6>>;

struct EndCounts {
    uint32_t blocks = 0;
    uint32_t refused = 0;
    uint32_t enable_unseen = 0;   // EN clear right after the start, and no flag
    uint32_t flag_late = 0;       // EN clear, TCF not yet set in the next load
    uint32_t element_late = 0;    // EN clear, the last element not yet in memory
};

/// `n` blocks of one to 64 elements of T from buf_a to `to`, their lengths
/// and first elements drawn, each one's last element read in the very next
/// access after EN reads clear.
template <typename T>
void short_blocks(EndCounts& c, uint32_t n, uint32_t to, bool load) {
    using Copier = DmaCopyEngine<1, 4>;
    DMA_Channel_TypeDef& r = DmaChannel<1, 4>::regs();
    auto* dst = reinterpret_cast<T*>(to);
    const auto* src = reinterpret_cast<const T*>(buf_a);
    uint32_t x = 0x0BAD'5EEDu;
    for (uint32_t i = 0; i < n; ++i) {
        if (load) {
            OtherCopies::pump();
        }
        const uint32_t count = 1u + (xorshift(x) & 63u);
        const uint32_t first = (x >> 8) & 255u;
        const T want = src[first + count - 1u];
        volatile T* const last = dst + count - 1u;
        *last = static_cast<T>(~want);
        const bool ok = Copier::copy(dst, src + first, count);
        const uint32_t cr = r.CCR;
        const uint32_t f = r.CSR;
        // The element read in the access after the poll that saw EN clear:
        // the wait's last access is that load of CxCR.
        (void)block_done_timed([&r]() __attribute__((always_inline)) { return (r.CCR & DMA_CCR_EN) == 0u; });
        if ((i & 1u) != 0u) {
            c.element_late += *last == want ? 0u : 1u;
        } else {
            c.flag_late += (r.CSR & DmaFlag::complete) != 0u ? 0u : 1u;
        }
        c.refused += ok ? 0u : 1u;
        // EN read clear is a block over already: its flags say so.
        c.enable_unseen += (cr & DMA_CCR_EN) != 0u || (f & DmaFlag::complete) != 0u ? 0u : 1u;
        r.CFCR = DmaFlag::all;   // the next block's TCF is its own
        ++c.blocks;
    }
}

void tn_ending() {
    using Copier = DmaCopyEngine<1, 4>;
    DMA_Channel_TypeDef& r = DmaChannel<1, 4>::regs();
    constexpr uint32_t far_at = far3_at;   // in SRAM3, clear of the stack (letter e's check)
    uint32_t sp = 0;
    asm volatile("mov %0, sp" : "=r"(sp));
    if (addr(&__bss_end) > far_at || sp <= far_at + far3_clear) {
        bench.skip("the image's RAM reaches the far buffer");
        return;
    }
    fill_pattern(buf_a, 8192u, 0xE4Du);
    Copier::arm();
    for (uint8_t load = 0; load < 2u; ++load) {
        if (load != 0u) {
            OtherCopies::arm(DmaPriority::high);
            OtherCopies::prime();
        }
        EndCounts c{};
        short_blocks<uint32_t>(c, 4000u, addr(buf_b), load != 0u);
        short_blocks<uint32_t>(c, 4000u, far_at, load != 0u);
        short_blocks<uint8_t>(c, 4000u, addr(buf_b), load != 0u);
        short_blocks<uint8_t>(c, 4000u, far_at, load != 0u);
        const bool others = load == 0u || OtherCopies::settle_and_check();
        print(serial, load != 0u ? "  under twelve copies at `high`: " : "  alone: ", c.blocks, " short blocks, refused ",
              c.refused, ", EN not seen after the start ", c.enable_unseen, ", EN clear before TCF ", c.flag_late,
              ", before the last element ", c.element_late, crlf);
        bench.verdict("EN reads set from the start on, and once it reads clear TCF stands and the last element is in "
                      "memory",
                      c.refused == 0u && c.enable_unseen == 0u && c.flag_late == 0u && c.element_late == 0u && others);
    }

    // The same of an error: the flag beside EN's clearing, the block counted
    // by the busy() that answers false, or by the next start when nobody
    // asked. 0xE000ED00 is letter h's address no master reaches.
    auto* const bad = reinterpret_cast<uint32_t*>(0xE000'ED00u);
    auto* const good = reinterpret_cast<uint32_t*>(buf_b);
    const auto* const src = reinterpret_cast<const uint32_t*>(buf_a);
    Copier::arm(DmaPriority::high);
    const uint32_t level = r.CCR;
    uint32_t late = 0;
    uint32_t miscounted = 0;
    uint32_t level_lost = 0;
    uint32_t wrong = 0;
    uint32_t x = 0x51DEu;
    constexpr uint32_t errors = 4000;
    for (uint32_t i = 0; i < errors; ++i) {
        const uint32_t f0 = Copier::faults();
        const uint32_t count = 1u + (xorshift(x) & 15u);
        const bool from_bad = (i & 1u) != 0u;
        const bool ok = from_bad ? Copier::copy(good, static_cast<const uint32_t*>(bad), count)
                                 : Copier::copy(bad, src, count);
        (void)block_done([&r] { return (r.CCR & DMA_CCR_EN) == 0u; });
        late += (r.CSR & DmaFlag::error) != 0u ? 0u : 1u;
        if ((i & 2u) != 0u) {
            (void)copy_done<Copier>();
            miscounted += Copier::faults() == f0 + 1u ? 0u : 1u;
        }
        level_lost += r.CCR == level ? 0u : 1u;
        good[count - 1u] = ~src[count - 1u];
        const bool next = Copier::copy(good, src, count) && copy_done<Copier>();
        wrong += ok && next && good[0] == src[0] && good[count - 1u] == src[count - 1u] ? 0u : 1u;
        miscounted += Copier::faults() == f0 + 1u ? 0u : 1u;
        level_lost += r.CCR == level ? 0u : 1u;
    }
    print(serial, "  ", errors, " blocks to or from an address no master reaches: EN clear before the error flag ", late,
          ", counted wrong ", miscounted, ", the next copy wrong ", wrong, ", CxCR's level lost ", level_lost, " (CxCR ",
          hex(level), ")", crlf);
    bench.verdict("an error's flag stands once EN reads clear, each is counted once - by busy() or by the next start - "
                  "and the next copy is exact at the same level",
                  late == 0u && miscounted == 0u && wrong == 0u && level_lost == 0u);
    Dma<1>::reset();
    Dma<2>::reset();
}

// =============================================================================
// o - the receive ring's vector held past a lap
// =============================================================================
/// Byte `p` of letter o's stream: a hash of its position, so that after a
/// gap the reader finds where it is from the bytes alone (a counting byte
/// would hide a gap of a whole number of 256-byte steps, and a lap of the
/// 512-byte ring is two of them).
uint8_t stream_byte(uint32_t p) {
    uint32_t x = p * 0x9E37'79B1u;
    x ^= x >> 15;
    x *= 0x85EB'CA77u;
    x ^= x >> 13;
    x *= 0xC2B2'AE3Du;
    x ^= x >> 16;
    return static_cast<uint8_t>(x);
}

/// What the bytes received say against the stream, by content alone.
struct StreamJudge {
    uint32_t matched;   ///< bytes that are the stream's next one
    uint32_t gaps;      ///< places where the stream jumped ahead, its missing tail one of them
    uint32_t lost;      ///< bytes the jumps passed over
    uint32_t strays;    ///< bytes that are no byte of the stream ahead
};

/// The bytes received judged against the first `length` bytes of the
/// stream. In step, a byte is the next one's. Out of step, the eight bytes
/// from there are looked for in the stream ahead of the byte expected: found,
/// the jump is one gap of that many bytes; not found, the first of them is a
/// stray and the window moves on by one. Eight hashed bytes match a wrong
/// place with odds of 2^-64 for each of the at most 2047 places tried.
StreamJudge judge_stream(const uint8_t* got, uint32_t count, uint32_t length) {
    constexpr uint32_t window = 8;
    StreamJudge j{};
    uint32_t expect = 0;
    uint32_t i = 0;
    while (i < count) {
        if (expect < length && got[i] == stream_byte(expect)) {
            expect = expect + 1u;
            i = i + 1u;
            j.matched = j.matched + 1u;
            continue;
        }
        bool found = false;
        if (count - i >= window) {
            for (uint32_t p = expect + 1u; p + window <= length && !found; ++p) {
                uint32_t k = 0;
                while (k < window && got[i + k] == stream_byte(p + k)) {
                    k = k + 1u;
                }
                if (k == window) {
                    j.gaps = j.gaps + 1u;
                    j.lost += p - expect;
                    expect = p;
                    found = true;
                }
            }
        }
        if (!found) {
            j.strays = j.strays + 1u;
            i = i + 1u;
        }
    }
    if (expect < length) {
        j.gaps = j.gaps + 1u;
        j.lost += length - expect;
    }
    return j;
}

constexpr uint32_t lap_stream = 2047;   // the transmit ring's capacity: one block

struct LapStage {
    bool up;              ///< init() and the whole stream queued as one block
    bool staged;          ///< the mask came up inside the window, laps() still 1
    uint32_t remaining_at;  ///< the ring's remaining() under the mask, at its start
    uint32_t moved;       ///< bytes the transmit channel read while the mask was up
    uint32_t left_at;     ///< bytes its block still had to read when the mask came up
    uint32_t laps_end;    ///< laps() after the stream: three wraps in 2047 bytes
    uint32_t received;    ///< bytes captured from runs released intact
    uint32_t skips;       ///< the skip epoch's moves
    uint8_t hw_overruns;
    uint8_t faults;
    StreamJudge judge;
};

/// One pass: letter o's stream through LoopHi at `baud`, the receive
/// vector held under PRIMASK for 1.5 laps of the wire from the second
/// lap's last four elements, every byte of every run released intact
/// captured and judged after the window closes.
LapStage lap_stage(uint32_t baud) {
    using TxChannel = DmaChannel<LoopTx::controller, LoopTx::channel>;
    LapStage st{};
    rx_tally.reset();
    tx_tally.reset();
    usart_tally.reset();
    for (uint32_t p = 0; p < lap_stream; ++p) {
        buf_b[p] = stream_byte(p);
    }
    if (!LoopHi::init(clock, baud)) {
        return st;
    }
    loop_mode = 1;
    const uint32_t skips0 = LoopHi::rx_skips();
    // init() leaves the transmit ring empty at its first slot, so the run
    // it hands the idle engine is the whole stream: one block of 2047
    // bytes, which runs on with every interrupt masked.
    st.up = LoopHi::write_bulk(std::span<const uint8_t>(buf_b, lap_stream)) == lap_stream;
    const uint32_t frame = 10u * SysClock::hz / baud;   // 2500 cycles at 1 Mbaud, 250 at 10
    // The hold: 1.5 laps of the wire, 768 frames. From the second lap's
    // last four elements (the head at 1020..1023) the ring wraps at 1024 and
    // again at 1536, 517 frames or fewer later, and the hold ends near 1788,
    // short of the stream's end at 2047: both wraps under one hold, one
    // completion flag latched for the two.
    const uint32_t hold_us = static_cast<uint32_t>(uint64_t{3u * loop_ring / 2u} * 10u * 1'000'000u / baud);
    const uint32_t budget = (lap_stream + 64u) * frame + 2'500'000u;   // the stream, then 10 ms
    bool armed = st.up;
    uint32_t got = 0;
    const uint32_t t0 = Ruler::now();
    while (Ruler::now() - t0 < budget) {
        if (armed && LoopRx::laps() == 1u && LoopRx::remaining() <= 64u) {
            armed = false;
            // The ring holds what is unread; the window is the lap's last
            // four elements, 4 frames, and a turn of this loop is a few
            // cycles. Bounded at 70 frames: the 64 elements and some.
            const uint32_t w0 = Ruler::now();
            while (LoopRx::laps() == 1u && LoopRx::remaining() > 4u && Ruler::now() - w0 < 70u * frame) {
            }
            disable_interrupts();
            const uint32_t laps_at = LoopRx::laps();
            st.remaining_at = LoopRx::remaining();
            st.left_at = TxChannel::remaining_bytes();
            spin_us<Ruler>(hold_us);
            const uint32_t left_after = TxChannel::remaining_bytes();
            enable_interrupts();
            st.moved = st.left_at - left_after;
            st.staged = laps_at == 1u && st.remaining_at <= 4u;
        }
        const auto run = LoopHi::read_span();
        if (!run.empty()) {
            const uint32_t size = static_cast<uint32_t>(run.size());
            const uint32_t room = static_cast<uint32_t>(sizeof(buf_a)) - got;
            const uint32_t take = size < room ? size : room;
            for (uint32_t k = 0; k < take; ++k) {
                buf_a[got + k] = run[k];
            }
            // A run released false was written over while it was held: the
            // ring counted it and it is not the stream, so it is dropped.
            if (LoopHi::consume(size)) {
                got += take;
            }
        }
    }
    st.laps_end = LoopRx::laps();
    st.received = got;
    st.skips = LoopHi::rx_skips() - skips0;
    st.hw_overruns = LoopHi::hw_overruns();
    st.faults = LoopHi::dma_faults();
    LoopHi::release();
    loop_mode = 0;
    st.judge = judge_stream(buf_a, got, lap_stream);
    return st;
}

void to_held_lap() {
    const uint32_t bauds[2] = {1'000'000u, 10'000'000u};
    constexpr uint32_t passes = 3;
    bool staged = true;
    bool lost = true;
    bool counted = true;
    bool clean = true;
    for (const uint32_t baud : bauds) {
        for (uint32_t k = 0; k < passes; ++k) {
            if (!drain_console()) {
                bench.verdict("the console drained before the window", false);
                return;
            }
            const LapStage st = lap_stage(baud);
            print(serial, "  ", baud, " baud: remaining ", st.remaining_at, " at the mask, ", st.moved,
                  " bytes read by the transmit channel under it (", st.left_at, " left), laps ", st.laps_end,
                  " for 3 wraps; received ", st.received, ", gaps ", st.judge.gaps, " (", st.judge.lost,
                  " bytes), strays ", st.judge.strays, ", skips ", st.skips, ", ORE ", st.hw_overruns,
                  ", dma faults ", st.faults, crlf);
            // The window: the head at 1020..1023 when the mask came up, the
            // wraps at 1024 and 1536 under it need 517 frames on the wire or
            // more, and the transmit channel runs ahead of the wire by at
            // most nine bytes (the transmit FIFO's eight and the shift
            // register): 526 bytes read or more; and the block still running
            // when the mask went down, so the stream goes on after it.
            staged = staged && st.up && st.staged && st.moved >= 526u && st.moved < st.left_at;
            // The ring holds 511 unread bytes; the mask put 517 or more over
            // the tail, which stood at the head or behind it: some bytes are
            // gone, and the content must show at least one gap.
            lost = lost && st.judge.gaps >= 1u;
            counted = counted && st.judge.gaps <= st.skips;
            clean = clean && st.judge.strays == 0u && st.hw_overruns == 0u && st.faults == 0u;
        }
    }
    bench.verdict("every pass held the receive vector from the second lap's last four elements across two wraps "
                  "(526 bytes or more read under the mask, the block still running after it)",
                  staged);
    bench.verdict("the hold lost bytes: the content shows a gap in every pass", lost);
    bench.verdict("every gap the content shows is counted in the skip epoch (gaps <= skips), every pass", counted);
    bench.verdict("between the gaps every byte is the stream's, with no ORE and no fault (the channel ran under "
                  "the mask)",
                  clean);
}

// =============================================================================
// p - a copy that never ends, under the copy load's settle
// =============================================================================

/// What the copy load's settle may take on a copy that never ends, from
/// letter p's reading of the cycle counter to its next, counted in the
/// release listing (stm32h562rg-release) with stm32h5/usb.hpp's cost model:
/// two cycles an instruction, three more a taken branch, two more a literal
/// load, one more each register a push or pop moves beyond its first, and
/// six (four HCLK, two of the bus behind) each access to a GPDMA register or
/// the cycle counter.
///  - The budget: settle_us whole microseconds of the ruler, 222 at 250 MHz,
///    55 500 cycles, which the loop compares against (copy_settle_cycles,
///    55 296, rounded up).
///  - The loop's granularity: from one read of the counter to the next is
///    one turn - the compare and its taken branch back (3 instructions),
///    the call into the busy() lambda and its body (8, with its push, its
///    literal, the CxCR load, the taken branch out and the pop), the test
///    of its answer (taken) and the counter's load (2): 13 instructions,
///    5 taken branches, 1 literal, 2 registers, 2 accesses - 57 cycles; the
///    read that sees the budget spent is at most one turn past it.
///  - The exit: the last turn's compare (3), the budget's last busy() (8),
///    its test (2), abandon() inline (6: two literals, CxCR, the call), the
///    channel's reset() (19: the SUSP store, CSR finding SUSPF, the RESET
///    and CFCR stores, its push and pop), the fault count and the return
///    (9), letter p's literal and counter load (1): 48 instructions,
///    9 taken branches, 6 literals, 9 registers, 7 accesses - 186 cycles.
///  - The entry: letter p's call, the settle's push, its constant and its
///    literal before its own counter read: 4 instructions, 1 taken branch,
///    1 literal, 3 registers - 16 cycles, and 2 for the read: 18.
///  - Interrupts: the console drained before, at most one SysTick in the
///    222 us (its period 1 ms): the handler's 19 instructions, 3 literals
///    and its return (47 cycles) and the exception's entry, 27 cycles
///    measured from a NOP (test_stm32h5_exti's letter l), and its return,
///    taken as long: 101.
/// 55 500 + 57 + 186 + 18 + 101 = 55 862.
constexpr uint32_t settle_bound_cycles = Load<1, 2>::settle_us * (SysClock::hz / 1'000'000u) + 57u + 186u + 18u + 101u;
static_assert(settle_bound_cycles == 55'862u, "the arithmetic above is for 250 MHz and a 222 us budget");

/// A copy whose channel is suspended (CxCR.SUSP, 16.4.4) right behind its
/// start never ends: EN stays set and busy() answers true for good. The copy
/// load's settle (copy_load_h5.hpp, every suite's) is asked about it: it
/// must answer false within the longest a running copy takes, the block
/// abandoned, not wait for ever; and the next copy on the channel must run
/// exact.
void tp_never_ends() {
    using L = Load<1, 2>;
    DMA_Channel_TypeDef& ch = DmaChannel<1, 2>::regs();
    L::Engine::arm(DmaPriority::high);
    L::prime(0x5EED'1234u);
    L::pump();
    // SUSP written with EN clear, as DmaChannel::reset() writes it (a write
    // of EN = 0 is ignored on a running channel, 16.8.9); the block of 2048
    // bytes takes 1540 cycles at least, the store follows the start by a few.
    const uint32_t cr = ch.CCR;
    ch.CCR = (cr & ~DMA_CCR_EN) | DMA_CCR_SUSP;
    const bool held = wait_until<Ruler>([&ch] { return (ch.CSR & DMA_CSR_SUSPF) != 0u; }, 100u) &&
                      L::Engine::busy() && L::blocks == 1u;
    bench.verdict("the stage: a copy of 2 Kbytes started and its channel suspended mid-block (SUSPF, EN set), "
                  "busy() true",
                  held);
    (void)drain_console();
    const uint32_t t0 = CycleCounter::now();
    const bool settled = L::settle_and_check();
    const uint32_t took = CycleCounter::now() - t0;
    print(serial, "  the settle answered ", settled ? "true" : "false", " after ", took, " cycles (the bound ",
          settle_bound_cycles, ")", crlf);
    bench.verdict("the settle answers false for a copy that never ends, within the longest a running copy of 2 "
                  "Kbytes takes and the abandon() (settle_bound_cycles), the channel stopped",
                  !settled && took <= settle_bound_cycles && !L::Engine::busy());
    L::prime(0x0BAD'5EEDu);
    L::pump();
    const bool next = L::blocks == 1u && L::settle_and_check();
    bench.verdict("after abandon() the next copy on the channel runs exact", next);
}

// =============================================================================
// r - every serial instance's transmit request on a raw channel
// =============================================================================
void bus_gate(UsartBusClock b, bool on) {
    switch (b.bus) {
        case UsartBus::apb1l: Rcc::apb1l_clock(b.mask, on); break;
        case UsartBus::apb1h: Rcc::apb1h_clock(b.mask, on); break;
        case UsartBus::apb2: Rcc::apb2_clock(b.mask, on); break;
        case UsartBus::apb3: Rcc::apb3_clock(b.mask, on); break;
        default: break;
    }
}
void bus_reset(UsartBusClock b) {
    switch (b.bus) {
        case UsartBus::apb1l: Rcc::apb1l_reset(b.mask); break;
        case UsartBus::apb1h: Rcc::apb1h_reset(b.mask); break;
        case UsartBus::apb2: Rcc::apb2_reset(b.mask); break;
        case UsartBus::apb3: Rcc::apb3_reset(b.mask); break;
        default: break;
    }
}

/// The bytes a raw channel on `request` moves while the instance at `base`
/// (behind gate `b`) stands out of reset with UE, TE and DMAT - its TXE set,
/// so its transmit request raised, and never lowered, the channel writing a
/// scratch word and not TDR (stray_moved()) - and, the control, the bytes a
/// channel on USART3's transmit request moves meanwhile, USART3 reset and
/// its gate closed. The instance is reset and gated again after.
uint32_t request_moves(uintptr_t base, UsartBusClock b, uint8_t request, uint32_t brr, uint32_t& control) {
    // USART3 reset, then gated: a request it left standing behind a closed
    // gate would move the control's bytes (letter i), and the reset pulse
    // withdraws one.
    constexpr UsartBusClock bc3 = usart_bus_clock(3);
    Rcc::apb1l_clock(bc3.mask, true);
    Rcc::apb1l_reset(bc3.mask);
    Rcc::apb1l_clock(bc3.mask, false);
    bus_gate(b, true);
    bus_reset(b);
    USART_TypeDef& u = *reinterpret_cast<USART_TypeDef*>(base);
    u.BRR = brr;
    u.CR3 = USART_CR3_DMAT;
    u.CR1 = USART_CR1_UE | USART_CR1_TE;
    const uint32_t moved = stray_moved(25'000u, request);
    control = stray_moved(25'000u, gpdma_usart_tx_request(3));
    bus_reset(b);
    bus_gate(b, false);
    return moved;
}

/// Each serial instance's transmit request (RM0481 table 142, as
/// gpdma_usart_tx_request() and gpdma_lpuart_tx_request() transcribe it)
/// raised by the instance itself and served by a raw channel: the number,
/// the gate and the reset each engine relies on, instance by instance, with
/// no pad (a request stands on TXE alone). USART1 is the console here (its
/// request is letter g's) and USART3 letter f's. THE WAIT, 25 000 cycles: four
/// single-byte beats of a few bus cycles each once the request is seen,
/// three orders of magnitude inside it. BRR 25 on a USART, 0x300 on the
/// LPUART (57.4.8: "it is forbidden to write values lower than 0x300"); the rate is
/// never on a wire. What the receive request (19 + 2n) does is not staged:
/// it needs a received byte, and a byte needs a pad.
void tr_requests() {
    Dma<1>::init();
    struct Unit {
        const char* name;
        uintptr_t base;
        UsartBusClock gate;
        uint8_t request;
        uint32_t brr;
    };
    constexpr Unit units[] = {
        {"USART2", usart_base(2), usart_bus_clock(2), gpdma_usart_tx_request(2), 25u},
        {"UART4", usart_base(4), usart_bus_clock(4), gpdma_usart_tx_request(4), 25u},
        {"UART5", usart_base(5), usart_bus_clock(5), gpdma_usart_tx_request(5), 25u},
        {"USART6", usart_base(6), usart_bus_clock(6), gpdma_usart_tx_request(6), 25u},
        {"UART7", usart_base(7), usart_bus_clock(7), gpdma_usart_tx_request(7), 25u},
        {"UART8", usart_base(8), usart_bus_clock(8), gpdma_usart_tx_request(8), 25u},
        {"UART9", usart_base(9), usart_bus_clock(9), gpdma_usart_tx_request(9), 25u},
        {"USART10", usart_base(10), usart_bus_clock(10), gpdma_usart_tx_request(10), 25u},
        {"USART11", usart_base(11), usart_bus_clock(11), gpdma_usart_tx_request(11), 25u},
        {"UART12", usart_base(12), usart_bus_clock(12), gpdma_usart_tx_request(12), 25u},
        {"LPUART1", lpuart_base(1), lpuart_bus_clock(1), gpdma_lpuart_tx_request(1), 0x300u},
    };
    uint32_t present = 0;
    uint32_t right = 0;
    uint32_t quiet = 0;
    for (const Unit& u : units) {
        if (u.base == 0u || u.gate.bus == UsartBus::none || u.request == 0xFFu) {
            continue;   // not on this part
        }
        ++present;
        uint32_t control = 0;
        const uint32_t moved = request_moves(u.base, u.gate, u.request, u.brr, control);
        right += moved == 4u ? 1u : 0u;
        quiet += control == 0u ? 1u : 0u;
        print(serial, "  ", u.name, " request ", u.request, ": ", moved, " of 4 moved; the control ", control, crlf);
    }
    constexpr uint32_t expected = [&] {
        uint32_t n = 0;
        for (const Unit& u : units) {
            n += u.base != 0u && u.gate.bus != UsartBus::none && u.request != 0xFFu ? 1u : 0u;
        }
        return n;
    }();
    static_assert(expected == (expected_dev_id == 0x484u ? 11u : 5u),
                  "USART2, 4 to 12 and LPUART1 on the STM32H562, USART2, 4, 5, 6 and LPUART1 on the STM32H523");
    if constexpr (expected == 11u) {
        bench.verdict("every serial instance but the console's and the loop's raises its transmit request on table 142's "
                      "number: a raw channel on it moves its four bytes (eleven instances on the STM32H562)",
                      present == expected && right == present);
    } else {
        bench.verdict("every serial instance but the console's and the loop's raises its transmit request on table 142's "
                      "number: a raw channel on it moves its four bytes (five instances on the STM32H523)",
                      present == expected && right == present);
    }
    bench.verdict("the control: a channel on USART3's transmit request, its gate closed, moves nothing meanwhile",
                  quiet == present);
    Dma<1>::reset();
}

// =============================================================================
// q - the transmit engine's stop() swept across its block's end
// =============================================================================
/// The bytes USART3's echo has landed in the loop's receive ring, drained:
/// how many, and how many of them differ from `want` in order (a count past
/// `n` is all wrong).
uint32_t drain_echo(const uint8_t* want, uint32_t n, uint32_t& wrong) {
    uint32_t got = 0;
    for (;;) {
        const auto run = LoopHi::read_span();
        if (run.empty()) {
            break;
        }
        for (const uint8_t b : run) {
            if (got >= n || b != want[got]) {
                wrong = wrong + 1u;
            }
            ++got;
        }
        (void)LoopHi::consume(static_cast<uint32_t>(run.size()));
    }
    return got;
}

/// The paced channel's stop: USART3's loop at 10 Mbaud (BRR 25 on the
/// 250 MHz PCLK, a 10-bit frame 250 cycles), its transmit engine driven by
/// the letter itself - a block of 16 bytes started, stop() called after a
/// wait swept from 0 to 5500 cycles in steps of 25 and eight one-cycle
/// phases, what the echo brought back judged. THE CROSSING: the task runs
/// USART3 with its FIFO on (UartTask::fifo_mode, an instance with a FIFO),
/// eight deep, so the channel's first nine bytes go at once - one to the
/// shifter, eight into the FIFO - and byte k after that enters as byte k - 9
/// leaves the shifter: the sixteenth 7 frames after the start, 1750 cycles,
/// and the block's EN falls with it. A stop before then leaves the bytes
/// already in the FIFO and the shifter to the wire and discards what the
/// channel holds (its FIFO reset, 16.4.4): a strict prefix comes back. A
/// stop after it finds the channel disabled: all sixteen come back. The
/// sweep's first steps stop well inside the block (the stop follows the
/// start by the wait, at most 7 cycles and the call), its last ones 3750
/// cycles past the crossing, so both outcomes must appear. Every block's
/// bytes are the next 16 of one xorshift stream, so a byte the stopped
/// channel kept and let out into the next block would be read as wrong.
/// THE SETTLE after each stop, 30 us: at most nine bytes left (the FIFO and
/// the shifter), 9 frames, the line's IDLE one frame later, the harvest's
/// entry under a microsecond - 11 us, taken nearly three times over. THE
/// STOP'S BOUND,
/// 2000 cycles: DmaChannel::reset() waits for the suspension of a channel
/// that is either waiting for USART3's request or finishing one write of
/// TDR across the APB bridge, tens of cycles with its own code; the limit of
/// a wait for a flag that never comes is dma_suspend_spins turns, millions of
/// cycles. The task's own transmit path stays out of it: the channel's NVIC
/// line is disabled for the sweep, and the receive channel's for each block
/// (its vector would service the transmit channel's completion flag, which
/// the stop clears).
void tq_tx_stop() {
    if (!drain_console()) {
        bench.verdict("the console drained before the sweep", false);
        return;
    }
    const bool up = LoopHi::init(clock, 10'000'000u);
    loop_mode = 1;
    Nvic::disable(DmaChannel<1, 0>::irq());
    constexpr uint32_t len = 16;
    alignas(4) static uint8_t block[len];
    uint32_t seed = 0x1357'9BDFu;
    uint32_t cut = 0;
    uint32_t whole = 0;
    uint32_t first_whole = 0;   // the first wait (cycles) a whole block came back at
    uint32_t refused = 0;
    uint32_t bad = 0;           // not a prefix, or longer than the block
    uint32_t slow = 0;
    uint32_t left_running = 0;
    Span took{};
    for (uint32_t wait = 0; wait <= 5500u && up; wait += 25u) {
        for (uint32_t phase = 0; phase < 8u; ++phase) {
            for (uint8_t& b : block) {
                b = static_cast<uint8_t>(xorshift(seed));
            }
            Nvic::disable(DmaChannel<1, 1>::irq());
            if (!LoopTx::start(std::span<const uint8_t>(block, len))) {
                ++refused;
                LoopTx::stop();
                Nvic::enable(DmaChannel<1, 1>::irq());
                continue;
            }
            const uint32_t t0 = Ruler::now();
            while (Ruler::now() - t0 < wait) {
            }
            few_cycles(phase);
            const uint32_t a0 = Ruler::now();
            LoopTx::stop();
            const uint32_t t = Ruler::now() - a0;
            took.take(t);
            slow += t > 2000u ? 1u : 0u;
            left_running += DmaChannel<1, 0>::enabled() || LoopTx::busy() ? 1u : 0u;
            Nvic::enable(DmaChannel<1, 1>::irq());
            spin_us<Ruler>(30);
            uint32_t wrong = 0;
            const uint32_t got = drain_echo(block, len, wrong);
            if (wrong != 0u) {
                ++bad;
            } else if (got == len) {
                if (whole == 0u) {
                    first_whole = wait;
                }
                ++whole;
            } else {
                ++cut;
            }
        }
    }
    // The channel as the sweep leaves it: a block not stopped, whole.
    for (uint8_t& b : block) {
        b = static_cast<uint8_t>(xorshift(seed));
    }
    Nvic::disable(DmaChannel<1, 1>::irq());
    const bool started = up && LoopTx::start(std::span<const uint8_t>(block, len));
    const bool ended = started && wait_until<Ruler>([] { return !DmaChannel<1, 0>::enabled(); }, 100u);
    LoopTx::stop();   // the completion the disabled vector did not see: the engine's state put back
    Nvic::enable(DmaChannel<1, 1>::irq());
    spin_us<Ruler>(30);
    uint32_t wrong_after = 0;
    const bool after = ended && drain_echo(block, len, wrong_after) == len && wrong_after == 0u;
    Nvic::clear_pending(DmaChannel<1, 0>::irq());
    LoopHi::release();
    loop_mode = 0;
    // And the task over the same engine, through its own path.
    const LoopResult r = run_loop<LoopHi>(10'000'000u, 1024u, false);
    print(serial, "  ", cut + whole + bad, " blocks stopped: ", cut, " cut short (a prefix back), ", whole,
          " whole (the first at a wait of ", first_whole, " cycles; the crossing is about 1750), ", bad,
          " not a prefix; refused starts ", refused, "; stop() took");
    print_span(took);
    print(serial, " cycles, past 2000: ", slow, "; left running ", left_running, crlf);
    print(serial, "  the task after it:", crlf);
    print_loop(r);
    bench.verdict("the sweep crossed the block's end: stops that cut it short and stops that found it whole",
                  up && cut != 0u && whole != 0u && refused == 0u);
    bench.verdict("every stop leaves a prefix of the block on the wire, in order, nothing of it kept for later",
                  bad == 0u);
    bench.verdict("stop() answers within 2000 cycles at every moment and leaves the channel disabled, the engine "
                  "free",
                  slow == 0u && left_running == 0u);
    bench.verdict("after the sweep a block runs whole on the same channel, and the task's own loop carries every byte",
                  after && loop_whole(r, 1024u));
}

} // namespace

extern "C" void USART1_IRQHandler() {
    if (console_dma) {
        const uint32_t t0 = brio::CycleCounter::now();
        (void)ConsoleDma::isr();
        console_usart_tally.cycles = console_usart_tally.cycles + (brio::CycleCounter::now() - t0);
        console_usart_tally.entries = console_usart_tally.entries + 1u;
    } else {
        (void)Serial::isr();
    }
}
extern "C" void GPDMA2_Channel7_IRQHandler() {
    const uint32_t t0 = brio::CycleCounter::now();
    (void)ConsoleDma::dma_isr();
    console_tx_tally.cycles = console_tx_tally.cycles + (brio::CycleCounter::now() - t0);
    console_tx_tally.entries = console_tx_tally.entries + 1u;
}
template <typename Fn>
[[gnu::always_inline]] inline void tallied(IsrTally& t, Fn&& fn) {
    const uint32_t t0 = brio::CycleCounter::now();
    fn();
    t.cycles = t.cycles + (brio::CycleCounter::now() - t0);
    t.entries = t.entries + 1u;
}
extern "C" void GPDMA1_Channel0_IRQHandler() {
    tallied(tx_tally, [] { (void)(loop_mode == 2u ? LoopLo::dma_isr() : LoopHi::dma_isr()); });
}
extern "C" void GPDMA1_Channel1_IRQHandler() {
    tallied(rx_tally, [] {
        switch (loop_mode) {
            case 2u: (void)LoopLo::dma_isr(); break;
            case 3u: (void)LoopLoIrq::dma_isr(); break;
            default: (void)LoopHi::dma_isr(); break;
        }
    });
}
extern "C" void USART3_IRQHandler() {
    tallied(usart_tally, [] {
        switch (loop_mode) {
            case 2u: (void)LoopLo::isr(); break;
            case 3u: (void)LoopLoIrq::isr(); break;
            default: (void)LoopHi::isr(); break;
        }
    });
}
extern "C" void SysTick_Handler() { brio::Ticker::tick(); }

int main() {
    const bool clock_ok = SysClock::init();
    (void)brio::CycleCounter::init();
    const bool serial_ok = Serial::init(clock, 115200);
    (void)brio::Ticker::init(clock);
    brio::enable_interrupts();

    bench.letter('a', "the controllers: gates, reset values, a channel's reset", ta_controllers);
    bench.letter('b', "a block on every channel of both controllers", tb_blocks);
    bench.letter('c', "the refusals, and that a refusal writes nothing", tc_refusals);
    bench.letter('d', "the copy engine at every beat and offset, abandon()", td_copy);
    bench.letter('e', "the throughput ladder", te_ladder);
    bench.letter('f', "the receive ring and the transmit engine on USART3's echo", tf_loop);
    bench.letter('g', "the console through the transmit engine", tg_console);
    bench.letter('h', "a transfer error and a setting error", th_errors);
    bench.letter('i', "a released requester", ti_released);
    bench.letter('j', "the loop under thirteen copies (7b)", tj_contention);
    bench.letter('k', "the arbiter's weights", tk_weights);
    bench.letter('l', "what a copy costs the core", tl_cost);
    bench.letter('m', "abandon() swept across a block's end", tm_abandon);
    bench.letter('n', "what busy() stands on: EN, the flags and the last element", tn_ending);
    bench.letter('o', "the receive ring's vector held past a lap", to_held_lap);
    bench.letter('p', "a copy that never ends, under the copy load's settle", tp_never_ends);
    bench.letter('q', "the transmit engine's stop() swept across its block's end", tq_tx_stop);
    bench.letter('r', "every serial instance's transmit request on a raw channel", tr_requests);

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
