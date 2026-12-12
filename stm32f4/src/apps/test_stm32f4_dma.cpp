// test_stm32f4_dma - the reference bench suite for the STM32F4's two DMA
// controllers: the stream, its FIFO, its eight channels, the double
// buffer, the flow controller, the five flags and the two engines a byte
// transport plugs into - stm32f4/dma.hpp.
//
// A test_<target>_<subject> suite is a menu of single-letter tests over
// the console, judged by brio's "ALL: N pass, M fail" grammar
// (util/testbench.hpp owns that grammar). It is a REFERENCE test: it is
// meant to keep passing through every later restructuring of the code
// under it.
//
// NOTHING TO WIRE. This chapter is the one that needs no pad at all,
// because a DMA controller's own memory-to-memory mode is an instrument:
// DMA2 moves a block of RAM into another block of RAM with no peripheral
// in the path, so every width, every burst, every FIFO threshold and
// every error can be measured against a byte-exact expectation and a
// cycle count. What memory-to-memory cannot show - circular mode, the
// double buffer, a stream paced by a peripheral's request - is measured
// on THE CONSOLE'S OWN TRANSMITTER, whose bit rate is the ruler and whose
// output the host sees.
//
// What is exercised, letter by letter:
//   a  the two controllers: the gates closed at reset, the reset values,
//      the sixteen vectors, and which controller reaches the bus matrix
//   b  a memory-to-memory block, byte-exact, with its flags in order
//   c  what the driver refuses, and that a refusal writes nothing
//   d  the FIFO: table 49 accepted and refused cell by cell, and every
//      accepted one moving its block exactly
//   e  the throughput ladder: bytes per core cycle for each width and
//      each memory burst
//   f  the counting rules: table 48, the alignments, a packed transfer
//   g  circular mode on the console's transmitter: laps, the reload, and
//      where the half-transfer flag falls
//   h  the double buffer: the two halves in turn, CT read back, and the
//      idle half replaced under a running stream
//   i  the abort and 10.3.14's resume: how long EN takes to come down
//      and what SxNDTR holds when it does
//   j  a transfer error: an address no DMA master reaches
//   k  priority arbitration between two streams of one controller
//   l  the console through the DMA engines: the Uart task with both
//      slots filled, measured against its own bit rate
//   m  the receive engine in its circular shape, on the transmitter's
//      own echo (single-wire half duplex): every byte, the laps counted,
//      the stream never re-armed, and what one harvest() costs
//   n  the circular receive's two edges: a lap the consumer slept
//      through, counted and skipped, and the vectors' edge re-opened by a
//      drain
//   t  the receive ring bound again after a transfer error: the running
//      stream moved to an address no DMA master reaches, the byte that
//      faults it, the transport's count, the consumer's look re-binding it,
//      and 32 bytes after it by content
//   q  (the STM32F411 alone) ES0287 2.2.11: DMA2 writing PB0's BSRR from a
//      set/reset table paced by TIM1, through the peripheral port and
//      through the memory port, beside SPI1's transmit stream - PB0's
//      edges counted on its EXTI line against the table's
//   w  (by name, outside z) THE READ-BACK WEDGE SWEPT: SxCR loaded 0 to 12
//      sixteen-bit instructions after a memory-to-memory block's EN store,
//      alone and beside a very_high rival, the span measured in cycles, a
//      failed block read and classed and the stream recovered by
//      Dma<2>::init(); STAGED or NOT STAGED printed per part
//   o  the receive ring's vector held under PRIMASK for 1.5 laps of the
//      wire from the second lap's last four elements (one completion flag
//      for two wraps), at 115200: the bytes judged by content, a stream
//      whose bytes say where they stand, every gap they show required
//      in the skip epoch, and the lap count equal to the wraps
//   r  a released requester: USART6's transmit, SPI1's transmit, TIM1's
//      update and ADC1's conversion, each with its request standing and
//      released five ways, then a stream on its own cell - what the reset
//      at init() buys the same owner on this silicon, and its control
//   s  the copy engine's three beats at every source and destination
//      offset from 0 to 15, copy and fill, the guards beside them, the
//      unaligned element refused, and abandon() mid-block
//   u  (outside z) brio stress: the host's stream into the receive
//      engine at 115200, 460800 and 921600, the consumer looking at most
//      once a millisecond and only after an edge from the vectors - every
//      byte accounted: brio stress --letters u --board <board>
//   p  (outside z) brio stress: letter u's sink at 115200 and 921600 with
//      four copies kept busy on DMA2 at low and at very_high, the
//      console's ring at its default level - every byte accounted:
//      brio stress --letters p --board <board>
//
// build: boards = f429zi,f446re,f411ce,f469ni
// build: monitor_speed = 115200

#include <stdint.h>

#include <span>
#include <utility>

#include "stm32f4/adc.hpp"
#include "stm32f4/clock.hpp"
#include "stm32f4/dma.hpp"
#include "stm32f4/dwt.hpp"
#include "stm32f4/exti.hpp"
#include "stm32f4/nvic.hpp"
#include "stm32f4/pin.hpp"
#include "stm32f4/spi.hpp"
#include "stm32f4/ticker.hpp"
#include "stm32f4/tim.hpp"
#include "stm32f4/usart.hpp"
#include "util/print.hpp"
#include "util/test_wait.hpp"
#include "util/testbench.hpp"

#if defined(STM32F411xE)
using SysClock = brio::Clock<brio::ClockSource::pll_hse, 100'000'000, 25'000'000>;
#elif defined(STM32F429xx) || defined(STM32F469xx)
using SysClock = brio::Clock<brio::ClockSource::pll_hse, 180'000'000, 8'000'000>;
#else
using SysClock = brio::Clock<brio::ClockSource::pll_hse, 180'000'000, 8'000'000, brio::HseMode::bypass>;
#endif
constexpr SysClock clock;

namespace {

using namespace brio;

/// The ruler: the DWT's cycle counter, started once in main(). It counts
/// with interrupts masked too, so a span taken under a mask reads on it.
struct Ruler {
    static uint32_t now() { return CycleCounter::now(); }
    static constexpr uint32_t hz() { return SysClock::hz; }
};
static_assert(CycleRuler<Ruler>);

// ---- the console, and the cells its requests sit on --------------------------
//
// The board's console instance decides which (controller, stream,
// channel) the two engines take: USART1 is DMA2's stream 7 channel 4 out
// and stream 2 channel 4 in; USART2 is DMA1's stream 6 and stream 5, both
// channel 4 (RM0090 tables 43 and 44, and their RM0390 / RM0383 twins);
// USART3 is DMA1's stream 3 channel 4 out and stream 1 channel 4 in
// (RM0386 table 29). The Uart checks the cells at compile time - these
// lines only have to name the right ones.
#if defined(STM32F446xx)
constexpr UartPins console_pins{.tx = {'A', 2, PinFunction::af7}, .rx = {'A', 3, PinFunction::af7}};
constexpr uint8_t console_instance = 2;
using ConsoleTxStream = DmaStream<1, 6>;
using ConsoleRxStream = DmaStream<1, 5>;
using ConsoleTxEngine = DmaTxEngine<1, 6, 4>;
using ConsoleRxEngine = DmaRxEngine<1, 5, 4>;
#elif defined(STM32F469xx)
constexpr UartPins console_pins{.tx = {'B', 10, PinFunction::af7}, .rx = {'B', 11, PinFunction::af7}};
constexpr uint8_t console_instance = 3;
using ConsoleTxStream = DmaStream<1, 3>;
using ConsoleRxStream = DmaStream<1, 1>;
using ConsoleTxEngine = DmaTxEngine<1, 3, 4>;
using ConsoleRxEngine = DmaRxEngine<1, 1, 4>;
#else
constexpr UartPins console_pins{.tx = {'A', 9, PinFunction::af7}, .rx = {'A', 10, PinFunction::af7}};
constexpr uint8_t console_instance = 1;
using ConsoleTxStream = DmaStream<2, 7>;
using ConsoleRxStream = DmaStream<2, 2>;
using ConsoleTxEngine = DmaTxEngine<2, 7, 4>;
using ConsoleRxEngine = DmaRxEngine<2, 2, 4>;
#endif
constexpr uint8_t console_tx_channel = 4;

using Console = Usart<console_instance>;
using Serial = Uart<console_instance, console_pins>;
constexpr Serial serial;

/// The same port with both engine slots filled - a SECOND type on the
/// same instance, so letter l can hand the peripheral over and take it
/// back without either transport knowing about the other.
constexpr uint32_t rx_ring_bytes = 64;
using DmaSerial = Uart<console_instance, console_pins, rx_ring_bytes, 256, ConsoleTxEngine,
                       ConsoleRxEngine>;

/// And the same port again in SINGLE-WIRE HALF DUPLEX, which is what
/// gives the receive engine a stimulus with no wire at all: with HDSEL
/// the receiver listens on the transmit pad, so everything the port
/// sends it also hears (30.3.10). Both engines, both directions, one
/// pad.
constexpr UartOptions loop_options{.half_duplex = true};
using LoopSerial = Uart<console_instance, console_pins, rx_ring_bytes, 256, ConsoleTxEngine,
                        ConsoleRxEngine, loop_options>;

/// And once more with a ring sized for letter u's pace: a consumer that
/// looks once a millisecond must hold a millisecond of the fastest rung,
/// 92 bytes at 921600, and a lap of 256 holds 2.7 ms of it.
constexpr uint32_t stress_ring_bytes = 256;
using StressSerial = Uart<console_instance, console_pins, stress_ring_bytes, 256,
                          ConsoleTxEngine, ConsoleRxEngine>;
/// The least a sink leg must receive to be called fed: two laps of that
/// ring (letters u and p).
constexpr uint32_t sink_fed_floor = 2u * stress_ring_bytes;

/// The letters registered below: 21 on every board, 22 on the STM32F411
/// (letter q is that part's alone). main() keeps every
/// registration's answer: a refused one is named on the boot line, and the
/// bench fails every all-key run for it.
TestBench<Serial, 24> bench;

// ---- the wireless instrument: memory to memory on DMA2 ------------------------

using Block = Dma<2>;
using Work = DmaStream<2, 0>;    ///< the worker of most letters
using Rival = DmaStream<2, 3>;   ///< the second stream of the arbitration letter

// ONE OWNER A STREAM (docs/design/dma.md, "The ownership rule"). This suite
// programs DMA2's streams 0, 3, 5 and 6 by hand - Work and Rival, and the
// cells letter r stages its requesters on (ADC1's on stream 0, SPI1's on 3,
// TIM1's update on 5, USART6's transmit on 6) - and runs copy engines on 1
// (letter s) and 3 to 6 (letter p's load). Each stream has one owner for the
// whole image: stream 0 the suite's tag, every stream a copy engine runs on
// that engine's own tag (DmaCopyOwner, which the engine claims itself), the
// suite's hand programming of the same stream being the same owner's. The
// console's two streams are its Uart's.
template <uint8_t n, uint8_t s>
struct Hand {};
static_assert(dma_claim<DmaSlotId<2, 0>, Hand<2, 0>>);
static_assert(dma_claim<DmaSlotId<2, 3>, DmaCopyOwner<2, 3>>);
static_assert(dma_claim<DmaSlotId<2, 5>, DmaCopyOwner<2, 5>>);
static_assert(dma_claim<DmaSlotId<2, 6>, DmaCopyOwner<2, 6>>);

constexpr uint16_t buffer_bytes = 2048;
alignas(4) volatile uint8_t src[buffer_bytes];
alignas(4) volatile uint8_t dst[buffer_bytes];

constexpr uint16_t rival_bytes = 512;
alignas(4) volatile uint8_t rival_src[rival_bytes];
alignas(4) volatile uint8_t rival_dst[rival_bytes];

/// The core-coupled memory's address. On the parts that HAVE a CCM it is
/// the one RAM the bus matrix does not let a DMA master reach (RM0090
/// 2.3: the CCM hangs off the CPU's own D-bus); on the parts that have
/// not, nothing is mapped there. Either way a stream pointed at it takes
/// a bus error, which is letter j's whole point.
constexpr uint32_t unreachable_address = 0x1000'0000u;

void fill_source() {
    for (uint16_t i = 0; i < buffer_bytes; ++i) {
        src[i] = static_cast<uint8_t>(i * 7u + 1u);
        dst[i] = 0;
    }
}

bool same(uint16_t bytes) {
    for (uint16_t i = 0; i < bytes; ++i) {
        if (dst[i] != src[i]) {
            return false;
        }
    }
    return true;
}

bool untouched_after(uint16_t bytes) {
    for (uint16_t i = bytes; i < buffer_bytes; ++i) {
        if (dst[i] != 0u) {
            return false;
        }
    }
    return true;
}

/// A memory-to-memory transfer of `count` items of `width`, source and
/// destination both walking. Direct mode is forbidden here (10.3.6), so
/// the FIFO is always on and the threshold is an argument.
DmaTransfer mem_to_mem(uint16_t count, DmaWidth width, DmaBurst memory_burst,
                       DmaFifoThreshold threshold, DmaPriority priority = DmaPriority::low) {
    DmaTransfer t{};
    t.peripheral = src;
    t.memory = dst;
    t.count = count;
    t.config.direction = DmaDirection::memory_to_memory;
    t.config.peripheral_increment = true;
    t.config.memory_increment = true;
    t.config.peripheral_width = width;
    t.config.memory_width = width;
    t.config.memory_burst = memory_burst;
    t.config.priority = priority;
    t.config.use_fifo = true;
    t.config.fifo_threshold = threshold;
    return t;
}

/// Wait for a stream to raise its completion flag. Bounded: a wrong
/// configuration must show as a failed letter, never as a dead board. The
/// default budget, 20 ms, covers the longest block a letter waits on, the
/// console's 120 bytes at 115200 (10.4 ms); a memory-to-memory block of
/// this suite is over in tens of microseconds.
template <typename Stream>
bool wait_complete(uint32_t budget_us = 20'000u) {
    return brio::wait_until<Ruler>([] { return Stream::flag(DmaFlag::complete); }, budget_us);
}

// ---- the ruler's spans --------------------------------------------------------

constexpr uint32_t cycles_per_us = SysClock::hz / 1'000'000u;

/// Run one memory-to-memory transfer and report the core cycles it took,
/// or 0 when it did not complete.
uint32_t timed_block(const DmaTransfer& t) {
    if (!Work::prepare(t)) {
        return 0;
    }
    const uint32_t t0 = Ruler::now();
    if (!Work::trigger()) {
        return 0;
    }
    if (!wait_complete<Work>()) {
        return 0;
    }
    return Ruler::now() - t0;
}

// ---- what the registers held before this program touched them ----------------

struct BootState {
    bool gate1 = false, gate2 = false;
    uint32_t lisr1 = 0, hisr1 = 0, lisr2 = 0, hisr2 = 0;
    uint32_t cr = 0, fcr = 0, ndtr = 0;
};
BootState boot;

// ---- the console, quiesced -----------------------------------------------------
//
// Letters g, h and i drive the console's TRANSMITTER from a DMA stream,
// which means taking the data register from the interrupt-driven
// transport for the length of the letter. The handover is safe only with
// the ring drained and the shifter empty, and 10.3.17's warning says the
// stream goes off before the peripheral's request bit does.
//
// tx_idle() answers for the ring and for TC, the shifter's last stop bit
// (stm32f4/usart.hpp). A console that does not drain in 200 ms is wedged;
// the handover goes on regardless, since what a wedged console costs is
// the host's view of the next lines, and every verdict after it reads the
// streams' own flags and counts.
void console_drain() {
    (void)brio::console_drain<Ruler, Serial>();
}

void release_console_stream() {
    ConsoleTxStream::stop();
    Console::dma_transmit(false);
}

// ---- a  the two controllers ----------------------------------------------------

void ta_block() {
    bench.verdict("both gates are closed at reset", !boot.gate1 && !boot.gate2);
    print(serial, "  reset: LISR1=", hex(boot.lisr1), " HISR1=", hex(boot.hisr1),
          " LISR2=", hex(boot.lisr2), " HISR2=", hex(boot.hisr2), crlf);
    bench.verdict("no flag stands at reset",
                  boot.lisr1 == 0u && boot.hisr1 == 0u && boot.lisr2 == 0u && boot.hisr2 == 0u);
    print(serial, "  reset: S0CR=", hex(boot.cr), " S0FCR=", hex(boot.fcr), " S0NDTR=",
          boot.ndtr, crlf);
    bench.verdict("a stream comes up idle, its FIFO register at 0x21",
                  boot.cr == 0u && boot.fcr == 0x21u && boot.ndtr == 0u);

    Block::init();
    bench.verdict("init opens the gate", Block::bus_clock());

    // The reset line puts a configured stream back where it started.
    (void)Work::configure(DmaStreamConfig{.channel = 5, .priority = DmaPriority::very_high});
    const bool written = Work::channel() == 5u;
    Block::reset();
    bench.verdict("a configured stream is written and the block reset clears it",
                  written && Work::control() == 0u && Work::fifo_control() == 0x21u);

    print(serial, "  streams=", static_cast<uint32_t>(Block::streams),
          " channels=", static_cast<uint32_t>(dma_channels),
          " fifo=", static_cast<uint32_t>(dma_fifo_words), " words", crlf);
    bench.verdict("eight streams, eight channels, a four-word FIFO",
                  Block::streams == 8u && dma_channels == 8u && dma_fifo_words == 4u);

    // Sixteen vectors and no two the same: checked here over the whole
    // pair, because a shared line would make an ISR body answer for
    // somebody else's stream.
    bool distinct = true;
    for (uint8_t a = 0; a < 16u; ++a) {
        for (uint8_t b = static_cast<uint8_t>(a + 1u); b < 16u; ++b) {
            const IRQn_Type ia = dma_stream_irq(static_cast<uint8_t>(1u + a / 8u), a % 8u);
            const IRQn_Type ib = dma_stream_irq(static_cast<uint8_t>(1u + b / 8u), b % 8u);
            if (ia == ib) {
                distinct = false;
            }
        }
    }
    bench.verdict("one vector per stream, sixteen of them, all distinct", distinct);

    bench.verdict("memory to memory is DMA2's alone",
                  Dma<2>::memory_to_memory && !Dma<1>::memory_to_memory);
}

// ---- b  a memory-to-memory block -----------------------------------------------

void tb_memory_to_memory() {
    Block::init();
    fill_source();
    constexpr uint16_t bytes = 256;
    const DmaTransfer t = mem_to_mem(bytes, DmaWidth::byte, DmaBurst::single,
                                     DmaFifoThreshold::full);
    bench.verdict("the transfer is accepted", Work::prepare(t));
    bench.verdict("prepared and not running", !Work::enabled() && Work::count() == bytes);
    const bool up = Work::trigger();
    const bool done = wait_complete<Work>();
    bench.verdict("it starts on the enable alone - no peripheral asks", up && done);

    print(serial, "  ", bytes, " bytes, NDTR=", Work::count(), " flags=", hex(Work::flags()),
          " EN=", Work::enabled() ? 1u : 0u, crlf);
    bench.verdict("the block is byte-exact", same(bytes));
    bench.verdict("and nothing past it was written", untouched_after(bytes));
    bench.verdict("NDTR reached zero", Work::count() == 0u);
    bench.verdict("the hardware cleared EN at the end", !Work::enabled());
    bench.verdict("the completion flag stands, alone",
                  Work::flag(DmaFlag::complete) && !Work::flag(DmaFlag::errors));
    Work::clear(DmaFlag::all);
    bench.verdict("and the clear register takes it away", Work::flags() == 0u);

    // THE READ-BACK THAT WEDGES: on the STM32F446 a load of SxCR in the
    // cycles after the EN store wedges the stream every other time -
    // sixteen bytes into the FIFO, nothing drains, EN standing, no flag,
    // until the controller is reset. Four blocks enabled with a read of
    // EN right after the store, reported and not judged (the F429 takes
    // them all, the F411 wedges like the F446); then four with the store
    // left alone, which is
    // what enable() does, and which every part completes. The 256-byte
    // block takes about 1.4 us, so a block not done in 1 ms is wedged.
    uint8_t wedged = 0;
    for (uint8_t k = 0; k < 4u; ++k) {
        Work::stop();
        if (Work::enabled()) {
            Block::init();
        }
        (void)Work::prepare(t);
        Work::regs().CR = Work::regs().CR | DMA_SxCR_EN;
        (void)Work::enabled();   // the load right after the store
        if (!wait_complete<Work>(1'000u)) {
            ++wedged;
        }
    }
    print(serial, "  four blocks enabled with SxCR read back right after the store: ", wedged,
          " wedged (NDTR ", Work::count(), " of ", bytes, " on the last)", crlf);
    if (Work::enabled()) {
        Block::init();
    }
    uint8_t alone = 0;
    for (uint8_t k = 0; k < 4u; ++k) {
        Work::stop();
        if (Work::prepare(t) && Work::trigger() && wait_complete<Work>(1'000u) && same(bytes)) {
            ++alone;
        }
    }
    bench.verdict("four blocks back to back with the enable's store left alone all complete",
                  alone == 4u);

    // AND THE ENABLE IS THE ONE STORE THAT DOES NOT READ BACK AT ONCE.
    // A plain register - SxNDTR here, which has no side effect on a
    // stopped stream - is visible to the very next load; EN is not, and
    // the verdict above is what stands guard over that: enable() polls
    // its read-back, and a version that trusted one read reported this
    // running stream as a refused one.
    Work::stop();
    (void)Work::set_count(0x5A5Au);
    uint32_t slack = 0;
    while (Work::count() != 0x5A5Au && slack < 8u) {
        ++slack;
    }
    print(serial, "  SxNDTR reads back after ", slack, " stale read(s); EN takes one more",
          crlf);
    bench.verdict("a plain stream register reads back at once", slack == 0u);
    Work::stop();
}

// ---- c  what the driver refuses ------------------------------------------------

void tc_refusals() {
    Block::init();
    Dma<1>::init();
    const DmaTransfer good = mem_to_mem(64, DmaWidth::byte, DmaBurst::single,
                                        DmaFifoThreshold::full);

    bench.verdict("memory to memory on DMA1 is refused - its peripheral port "
                  "does not reach the bus matrix",
                  !DmaStream<1, 0>::configure(good.config));
    bench.verdict("and accepted on DMA2", Work::configure(good.config));

    DmaStreamConfig c = good.config;
    c.circular = true;
    bench.verdict("memory to memory with circular mode is refused",
                  !Work::configure(c));
    c = good.config;
    c.use_fifo = false;
    bench.verdict("memory to memory in direct mode is refused", !Work::configure(c));
    c = good.config;
    c.double_buffer = true;
    bench.verdict("memory to memory with the double buffer is refused",
                  !Work::configure(c));
    c = good.config;
    c.peripheral_flow_control = true;
    c.circular = true;
    c.direction = DmaDirection::peripheral_to_memory;
    bench.verdict("a circular stream under the peripheral flow controller is refused",
                  !Work::configure(c));
    c = good.config;
    c.direction = DmaDirection::peripheral_to_memory;
    c.use_fifo = false;
    c.memory_width = DmaWidth::word;
    bench.verdict("direct mode with two different widths is refused", !Work::configure(c));
    c.memory_width = DmaWidth::byte;
    c.memory_burst = DmaBurst::incr4;
    bench.verdict("direct mode with a burst is refused", !Work::configure(c));
    c = good.config;
    c.channel = 8;
    bench.verdict("a ninth channel is refused", !Work::configure(c));

    // A refusal writes NOTHING: the register still holds what the last
    // accepted configuration put there.
    (void)Work::configure(good.config);
    const uint32_t before = Work::control();
    c = good.config;
    c.channel = 8;
    (void)Work::configure(c);
    bench.verdict("a refused configuration leaves the register alone",
                  Work::control() == before);

    // Transfers, not configurations.
    DmaTransfer t = good;
    t.memory = nullptr;
    bench.verdict("a transfer with no destination is refused", !Work::prepare(t));
    t = good;
    t.count = 0;
    bench.verdict("a zero count is refused - it would serve nothing", !Work::prepare(t));
    t = good;
    t.config.peripheral_width = DmaWidth::word;
    t.config.memory_width = DmaWidth::word;
    t.peripheral = &src[1];
    bench.verdict("a word transfer from an unaligned address is refused",
                  !Work::prepare(t));

    // And SxCR is read-only while EN is set, so configure() refuses then
    // instead of storing into a register the silicon ignores.
    const DmaTransfer big = mem_to_mem(buffer_bytes, DmaWidth::byte, DmaBurst::single,
                                       DmaFifoThreshold::full);
    (void)Work::load(big);
    const bool refused_running = !Work::configure(good.config);
    (void)wait_complete<Work>();
    Work::stop();
    bench.verdict("a running stream refuses to be reconfigured", refused_running);
}

// ---- d  the FIFO, table 49 ------------------------------------------------------
//
// RM0090 table 49 ("FIFO threshold configurations"; RM0390 table 34, the
// same rows) as the manual prints it, written here and not taken from the
// driver: [memory width][threshold][memory burst], the threshold a quarter
// to full, the burst single, INCR4, INCR8, INCR16. A single beat is always
// legal; a burst is legal where the threshold's bytes are a whole number
// of bursts and the burst fits the four-word FIFO.

constexpr DmaFifoThreshold fifo_thresholds[4] = {
    DmaFifoThreshold::quarter, DmaFifoThreshold::half, DmaFifoThreshold::three_quarters,
    DmaFifoThreshold::full};
constexpr DmaBurst fifo_bursts[4] = {DmaBurst::single, DmaBurst::incr4, DmaBurst::incr8,
                                     DmaBurst::incr16};
constexpr DmaWidth fifo_widths[3] = {DmaWidth::byte, DmaWidth::half, DmaWidth::word};

constexpr bool table49[3][4][4] = {
    // byte:      single  INCR4  INCR8  INCR16
    {{true, true, false, false},     // 1/4: 1 burst of 4
     {true, true, true, false},      // 1/2: 2 of 4, 1 of 8
     {true, true, false, false},     // 3/4: 3 of 4
     {true, true, true, true}},      // full: 4 of 4, 2 of 8, 1 of 16
    // half-word:
    {{true, false, false, false},    // 1/4: forbidden
     {true, true, false, false},     // 1/2: 1 burst of 4
     {true, false, false, false},    // 3/4: forbidden
     {true, true, true, false}},     // full: 2 of 4, 1 of 8
    // word:
    {{true, false, false, false},
     {true, false, false, false},
     {true, false, false, false},
     {true, true, false, false}},    // full: 1 burst of 4
};

/// The driver's predicate against the manual's table, all 48 cells, at
/// compile time; the letter then judges what prepare() does at run time.
constexpr bool driver_predicate_is_table49() {
    for (uint8_t w = 0; w < 3u; ++w) {
        for (uint8_t th = 0; th < 4u; ++th) {
            for (uint8_t b = 0; b < 4u; ++b) {
                if (dma_fifo_burst_valid(fifo_thresholds[th], fifo_bursts[b], fifo_widths[w],
                                         DmaBurst::single, fifo_widths[w]) != table49[w][th][b]) {
                    return false;
                }
            }
        }
    }
    return true;
}
static_assert(driver_predicate_is_table49(),
              "dma_fifo_burst_valid() is table 49, cell by cell, for a single-beat peripheral "
              "port of the memory's width");

void td_fifo() {
    Block::init();
    fill_source();

    uint8_t accepted = 0, refused = 0, agree = 0, exact = 0, moved = 0;
    for (uint8_t w = 0; w < 3u; ++w) {
        for (uint8_t th = 0; th < 4u; ++th) {
            for (uint8_t b = 0; b < 4u; ++b) {
                const uint16_t items =
                    static_cast<uint16_t>(256u / dma_width_bytes(fifo_widths[w]));
                const DmaTransfer t =
                    mem_to_mem(items, fifo_widths[w], fifo_bursts[b], fifo_thresholds[th]);
                for (uint16_t i = 0; i < buffer_bytes; ++i) {
                    dst[i] = 0;
                }
                const bool taken = Work::prepare(t);
                if (taken == table49[w][th][b]) {
                    ++agree;
                }
                if (!taken) {
                    ++refused;
                    continue;
                }
                ++accepted;
                if (!Work::trigger() || !wait_complete<Work>()) {
                    continue;
                }
                ++moved;
                if (same(256) && untouched_after(256) && !Work::flag(DmaFlag::fifo_error)) {
                    ++exact;
                }
                Work::stop();
            }
        }
    }
    print(serial, "  table 49 over 48 cells: ", accepted, " accepted, ", refused,
          " refused, ", agree, " as the table says, ", moved, " run, ", exact,
          " byte-exact with no FIFO error", crlf);
    // Twelve single-burst cells are always legal; table 49 adds seven for
    // the byte width, three for the half-word and one for the word.
    bench.verdict("every cell of table 49 answers as the table says", agree == 48u);
    bench.verdict("twenty-three of the forty-eight are legal", accepted == 23u);
    bench.verdict("and every legal one moves its block exactly", exact == accepted);
}

// ---- e  the throughput ladder ---------------------------------------------------

void te_throughput() {
    Block::init();
    fill_source();

    // Every rung is timed first and printed after, behind a drained console:
    // a line going out while a block runs puts the transmit interrupt inside
    // its span (util/test_wait.hpp).
    if (!brio::console_drain<Ruler, Serial>()) {
        bench.skip("the console did not drain: the ladder's spans would carry its handler");
        return;
    }
    constexpr DmaBurst bursts[3] = {DmaBurst::single, DmaBurst::incr4, DmaBurst::incr8};
    constexpr DmaWidth widths[3] = {DmaWidth::byte, DmaWidth::half, DmaWidth::word};
    struct Rung {
        uint8_t bytes_per;
        uint8_t beats;
        uint32_t cycles;
        bool ok;
    };
    Rung rungs[9] = {};
    uint8_t ran = 0, exact = 0;
    uint32_t single_of[3] = {0, 0, 0};   ///< the single-beat cycles per width
    uint32_t burst_best[3] = {0, 0, 0};  ///< the best BURST cycles per width
    for (uint8_t w = 0; w < 3u; ++w) {
        for (uint8_t b = 0; b < 3u; ++b) {
            const uint8_t bytes_per = dma_width_bytes(widths[w]);
            const uint16_t items = static_cast<uint16_t>(buffer_bytes / bytes_per);
            // BOTH PORTS BURST TOGETHER, which is the configuration a
            // real block copy would use; table 49's arithmetic is what
            // decides whether the pair exists at all.
            if (!dma_fifo_burst_valid(DmaFifoThreshold::full, bursts[b], widths[w], bursts[b],
                                      widths[w])) {
                continue;
            }
            for (uint16_t i = 0; i < buffer_bytes; ++i) {
                dst[i] = 0;
            }
            DmaTransfer t = mem_to_mem(items, widths[w], bursts[b], DmaFifoThreshold::full);
            t.config.peripheral_burst = bursts[b];
            const uint32_t cycles = timed_block(t);
            Work::stop();
            const bool ok = cycles != 0u && same(buffer_bytes);
            rungs[ran] = {bytes_per, static_cast<uint8_t>(dma_burst_beats(bursts[b])), cycles, ok};
            ++ran;
            if (ok) {
                ++exact;
            }
            if (b == 0u) {
                single_of[w] = cycles;
            } else if (cycles != 0u && (burst_best[w] == 0u || cycles < burst_best[w])) {
                burst_best[w] = cycles;
            }
        }
    }

    print(serial, "  ", buffer_bytes, " bytes at ", SysClock::hz / 1'000'000u,
          " MHz, memory to memory, source and destination in SRAM:", crlf);
    for (uint8_t k = 0; k < ran; ++k) {
        const Rung& g = rungs[k];
        const uint32_t per100 = g.cycles == 0u ? 0u : (buffer_bytes * 100u) / g.cycles;
        print(serial, "    ", static_cast<uint32_t>(g.bytes_per), "-byte beats, burst ",
              static_cast<uint32_t>(g.beats), ": ", g.cycles, " cycles (", per100,
              " bytes per 100 cycles, ", g.cycles / cycles_per_us, " us)",
              g.ok ? "" : "  MISMATCH", crlf);
    }
    bench.verdict("every width and burst moved the block exactly", ran != 0u && exact == ran);
    // The WIDTH is what buys the throughput - a word beat moves four
    // bytes for the same two bus accesses a byte beat pays for.
    bench.verdict("the wider the beat, the fewer the cycles",
                  single_of[2] != 0u && single_of[2] < single_of[1] &&
                      single_of[1] < single_of[0]);
    print(serial, "    bursting both ports against single beats: ", single_of[0], " -> ",
          burst_best[0], " (byte), ", single_of[1], " -> ", burst_best[1], " (half), ",
          single_of[2], " -> ", burst_best[2], " (word) cycles", crlf);
}

// ---- f  the counting rules ------------------------------------------------------

void tf_counting() {
    Block::init();
    fill_source();

    // Table 48: a peripheral port narrower than the memory port packs,
    // and the last access would be incomplete unless the count divides.
    DmaTransfer t = mem_to_mem(64, DmaWidth::byte, DmaBurst::single, DmaFifoThreshold::full);
    t.config.memory_width = DmaWidth::word;
    t.count = 63;
    bench.verdict("table 48: a byte source into word writes refuses a count of 63",
                  !Work::prepare(t));
    t.count = 64;
    const bool taken = Work::prepare(t);
    const bool ran = taken && Work::trigger() && wait_complete<Work>();
    print(serial, "  packed 64 bytes into 16 words, NDTR=", Work::count(), crlf);
    bench.verdict("and accepts 64", taken);
    bench.verdict("the packed block is byte-exact, little-endian", ran && same(64));
    bench.verdict("NDTR counts PERIPHERAL-side items, so it reached zero from 64",
                  Work::count() == 0u);
    Work::stop();

    // Alignment: the address is aligned on the width of the accesses
    // made through it, both ends.
    t = mem_to_mem(32, DmaWidth::half, DmaBurst::single, DmaFifoThreshold::full);
    t.memory = &dst[1];
    bench.verdict("a half-word destination at an odd address is refused",
                  !Work::prepare(t));
    t.memory = &dst[2];
    bench.verdict("and accepted two bytes along", Work::prepare(t));
    Work::stop();

    // The circular note of 10.3.8: under CIRC a memory burst must divide
    // the block. Checked as a refusal, since a circular memory-to-memory
    // stream does not exist to run.
    DmaStreamConfig c{};
    c.direction = DmaDirection::peripheral_to_memory;
    c.circular = true;
    c.memory_increment = true;
    c.memory_burst = DmaBurst::incr8;
    c.use_fifo = true;
    c.fifo_threshold = DmaFifoThreshold::full;
    DmaTransfer ct{};
    ct.peripheral = Console::data_address();
    ct.memory = dst;
    ct.config = c;
    ct.count = 12;
    bench.verdict("10.3.8: a circular block that is not a whole number of memory "
                  "bursts is refused",
                  !Rival::prepare(ct));
    ct.count = 16;
    bench.verdict("and one that is, accepted", Rival::prepare(ct));
    Rival::stop();
}

// ---- g  circular mode, on the console's transmitter ------------------------------

void tg_circular() {
    Block::init();
    Dma<1>::init();
    constexpr uint8_t lap_bytes = 16;
    static const char table[lap_bytes] = {'[', 'c', 'i', 'r', 'c', 'u', 'l', 'a',
                                          'r', ' ', 'l', 'a', 'p', ']', '\r', '\n'};

    console_drain();
    Console::dma_transmit(true);

    DmaTransfer t{};
    t.peripheral = Console::data_address();
    t.memory = const_cast<char*>(table);
    t.count = lap_bytes;
    t.config.channel = console_tx_channel;
    t.config.direction = DmaDirection::memory_to_peripheral;
    t.config.circular = true;
    t.config.memory_increment = true;
    const bool taken = ConsoleTxStream::load(t);

    // Five laps at the console's own bit rate: every lap is the same
    // sixteen bytes and the host sees them all. Nothing re-arms anything
    // - the controller reloads NDTR and the address itself.
    // Five laps of sixteen bytes at 115200 are 6.9 ms; the time-out is
    // 50 ms, and the lap count is what the verdict below judges.
    uint8_t laps = 0;
    uint16_t half_seen = 0;
    (void)brio::wait_until<Ruler>(
        [&] {
            if (ConsoleTxStream::flag(DmaFlag::half) && half_seen == 0u) {
                half_seen = ConsoleTxStream::count();
            }
            if (ConsoleTxStream::flag(DmaFlag::complete)) {
                ConsoleTxStream::clear(DmaFlag::complete | DmaFlag::half);
                ++laps;
            }
            return laps >= 5u;
        },
        50'000);
    const uint16_t reloaded = ConsoleTxStream::count();
    const bool still_running = ConsoleTxStream::enabled();
    release_console_stream();
    console_drain();

    bench.verdict("the circular transfer is accepted", taken);
    print(serial, "  laps=", laps, " NDTR after the wrap=", reloaded,
          " half-transfer flag at NDTR=", half_seen, crlf);
    bench.verdict("five laps ran with nothing re-arming them", laps == 5u);
    bench.verdict("the stream is still enabled after the wrap", still_running);
    bench.verdict("NDTR reloaded itself", reloaded != 0u && reloaded <= lap_bytes);
    bench.verdict("the half-transfer flag falls at the half", half_seen != 0u &&
                                                                  half_seen <= lap_bytes / 2u);
}

// ---- h  the double buffer ---------------------------------------------------------

void th_double_buffer() {
    Block::init();
    Dma<1>::init();
    constexpr uint8_t lap_bytes = 12;
    static const char first[lap_bytes] = {'[', 'b', 'u', 'f', 'f', 'e',
                                          'r', ' ', 'A', ']', '\r', '\n'};
    static const char second[lap_bytes] = {'[', 'b', 'u', 'f', 'f', 'e',
                                           'r', ' ', 'B', ']', '\r', '\n'};
    static const char third[lap_bytes] = {'[', 'b', 'u', 'f', 'f', 'e',
                                          'r', ' ', 'C', ']', '\r', '\n'};

    console_drain();
    Console::dma_transmit(true);

    DmaTransfer t{};
    t.peripheral = Console::data_address();
    t.memory = const_cast<char*>(first);
    t.memory1 = const_cast<char*>(second);
    t.count = lap_bytes;
    t.config.channel = console_tx_channel;
    t.config.direction = DmaDirection::memory_to_peripheral;
    t.config.double_buffer = true;
    t.config.memory_increment = true;
    const bool taken = ConsoleTxStream::load(t);
    const bool circular_forced = ConsoleTxStream::circular();
    const bool starts_on_m0 = !ConsoleTxStream::current_target_is_m1();

    // Four laps, reading CT at each: the hardware swaps the target at
    // every end of transaction, which is what makes the mode worth its
    // name.
    uint8_t laps = 0, flips = 0;
    bool target = ConsoleTxStream::current_target_is_m1();
    bool swapped_live = false;
    // Four laps of twelve bytes at 115200 are 4.2 ms; the time-out is
    // 50 ms, and the lap count is what the verdict below judges.
    (void)brio::wait_until<Ruler>(
        [&] {
            if (ConsoleTxStream::flag(DmaFlag::complete)) {
                ConsoleTxStream::clear(DmaFlag::complete | DmaFlag::half);
                ++laps;
                const bool now = ConsoleTxStream::current_target_is_m1();
                if (now != target) {
                    ++flips;
                }
                target = now;
                if (laps == 2u) {
                    // 10.3.9's window: at the completion the target has
                    // just changed, so the OTHER half is the one that may
                    // be written - and the driver reads CT to know which.
                    swapped_live = ConsoleTxStream::set_idle_buffer(const_cast<char*>(third));
                }
            }
            return laps >= 4u;
        },
        50'000);
    const bool no_error = !ConsoleTxStream::flag(DmaFlag::transfer_error);
    release_console_stream();
    console_drain();

    bench.verdict("the double-buffer transfer is accepted", taken);
    bench.verdict("the double buffer forces circular mode", circular_forced);
    bench.verdict("the first lap runs from memory 0", starts_on_m0);
    print(serial, "  laps=", laps, " target flips=", flips, crlf);
    bench.verdict("four laps ran", laps == 4u);
    bench.verdict("the target flipped at every one", flips == 4u);
    bench.verdict("the idle half was replaced under a running stream", swapped_live);
    bench.verdict("and writing the idle half raised no transfer error", no_error);
}

// ---- i  the abort, and 10.3.14's resume --------------------------------------------

void ti_abort() {
    Block::init();
    Dma<1>::init();
    fill_source();

    // First: how long EN takes to come down on a stream that is not
    // running at all, and on one in the middle of a memory-to-memory
    // block. The chapter's claim is that the disable waits for the
    // current transfer AND the FIFO flush. The two spans are tens of
    // cycles, so a console byte's handler (or the tick's) landing in the
    // idle one would make it the longer: the console is drained first and
    // each span taken under the mask, on the cycle counter that counts
    // there.
    if (!brio::console_drain<Ruler, Serial>()) {
        bench.skip("the console did not drain: the two abort spans would carry its handler");
        return;
    }
    bool idle_down = false;
    uint32_t idle_cycles = 0;
    {
        const InterruptGuard masked;
        const uint32_t t0 = Ruler::now();
        idle_down = Work::abort();
        idle_cycles = Ruler::now() - t0;
    }

    (void)Work::load(mem_to_mem(buffer_bytes, DmaWidth::byte, DmaBurst::single,
                                DmaFifoThreshold::full));
    bool mid_down = false;
    uint32_t mid_cycles = 0;
    {
        const InterruptGuard masked;
        const uint32_t t1 = Ruler::now();
        mid_down = Work::abort();
        mid_cycles = Ruler::now() - t1;
    }
    const uint16_t left = Work::count();
    const bool flushed_complete = Work::flag(DmaFlag::complete);
    Work::stop();

    print(serial, "  abort: idle ", idle_cycles, " cycles, mid-block ", mid_cycles,
          " cycles, NDTR left ", left, " of ", buffer_bytes, crlf);
    bench.verdict("EN comes down on an idle stream at once", idle_down);
    bench.verdict("and on a running one, after the flush", mid_down);
    bench.verdict("the disable costs more than the idle one", mid_cycles >= idle_cycles);
    bench.verdict("SxNDTR says how much of the block was left", left != 0u &&
                                                                    left < buffer_bytes);
    bench.verdict("10.3.14: the flush raises the completion flag as well",
                  flushed_complete);

    // Then the resume of 10.3.14, on the console's transmitter because it
    // is slow enough to be interrupted in the middle: send 120 bytes
    // (10.4 ms of line), stop after two milliseconds, and finish the rest
    // from where SxNDTR says the block got to.
    constexpr uint16_t run = 120;
    static char line[run];
    for (uint16_t i = 0; i < run; ++i) {
        line[i] = static_cast<char>('0' + (i % 10u));
    }
    line[run - 2] = '\r';
    line[run - 1] = '\n';

    console_drain();
    Console::dma_transmit(true);
    DmaTransfer t{};
    t.peripheral = Console::data_address();
    t.memory = line;
    t.count = run;
    t.config.channel = console_tx_channel;
    t.config.direction = DmaDirection::memory_to_peripheral;
    t.config.memory_increment = true;
    const bool started = ConsoleTxStream::load(t);
    brio::spin_us<Ruler>(2'000);
    const bool stopped = ConsoleTxStream::abort();
    const uint16_t remaining = ConsoleTxStream::count();
    ConsoleTxStream::clear(DmaFlag::all);

    // The three steps the chapter names: the address forward by what was
    // sent, the count to what is left, the enable again.
    t.memory = &line[run - remaining];
    t.count = remaining;
    const bool resumed = remaining != 0u && ConsoleTxStream::load(t);
    const bool finished = resumed && wait_complete<ConsoleTxStream>();
    release_console_stream();
    console_drain();

    print(serial, "  suspended after ", run - remaining, " of ", run,
          " bytes, resumed and finished", crlf);
    bench.verdict("a peripheral-paced block starts", started);
    bench.verdict("and stops in the middle", stopped && remaining != 0u &&
                                                  remaining < run);
    bench.verdict("10.3.14's resume finishes the rest", finished);
}

// ---- j  a transfer error ------------------------------------------------------------

void tj_transfer_error() {
    Block::init();
    fill_source();

    DmaTransfer t = mem_to_mem(64, DmaWidth::byte, DmaBurst::single, DmaFifoThreshold::full);
    t.memory = reinterpret_cast<volatile void*>(unreachable_address);
    const bool taken = Work::prepare(t);
    const bool up = Work::trigger();

    // The bus error comes on the first beat, cycles after the enable; the
    // time-out is 1 ms, and the flags read next are what the verdicts judge.
    (void)brio::wait_until<Ruler>([] { return Work::flag(DmaFlag::transfer_error); }, 1'000);
    const uint32_t flags = Work::flags();
    const bool still_enabled = Work::enabled();
    const uint16_t left = Work::count();

    // With the error standing the stream is dead where it is: its
    // destination has not changed, so an enable faults again on the
    // first beat. What proves the stream RECOVERS is a good block after
    // the flags are cleared.
    (void)Work::abort();
    Work::clear(DmaFlag::all);
    fill_source();
    const bool recovered = Work::load(mem_to_mem(64, DmaWidth::byte, DmaBurst::single,
                                                 DmaFifoThreshold::full)) &&
                           wait_complete<Work>() && same(64);
    Work::stop();

    print(serial, "  writing to ", hex(unreachable_address), ": flags=", hex(flags),
          " EN=", still_enabled ? 1u : 0u, " NDTR=", left, " of 64", crlf);
    bench.verdict("the transfer is accepted - nothing in the driver knows the address "
                  "is unreachable",
                  taken);
    print(serial, "  the enable answered ", up ? "true" : "false",
          " - it stores EN and reads nothing back, so it says nothing of the block",
          crlf);
    bench.verdict("an address no DMA master reaches raises TEIF",
                  (flags & DmaFlag::transfer_error) != 0u);
    bench.verdict("and the hardware clears EN with it", !still_enabled);
    bench.verdict("no FIFO or direct-mode error came with it",
                  (flags & (DmaFlag::fifo_error | DmaFlag::direct_mode_error)) == 0u);
    bench.verdict("SxNDTR says where the block died", left != 0u && left < 64u);
    bench.verdict("a cleared stream takes the next block", recovered);
}

// ---- k  priority arbitration ----------------------------------------------------------

void tk_priority() {
    Block::init();
    for (uint16_t i = 0; i < rival_bytes; ++i) {
        rival_src[i] = static_cast<uint8_t>(i);
        rival_dst[i] = 0;
    }
    fill_source();

    // The same block on two streams of one controller, competing for the
    // same two AHB ports. Only the software half of the arbitration is
    // configurable (10.3.4); the hardware half is the stream index, and
    // stream 0 outranks stream 3 on a tie - which is why the letter runs
    // the pair BOTH WAYS and compares.
    // `gap` puts a few cycles between the two enables. Back to back, the
    // second stream can STALL after its first FIFO fill on one part of the
    // family (measured below, reported and not judged); the timed races
    // keep the gap so that what they measure is the arbitration.
    // Every race is run first and printed after, behind a drained console:
    // a line going out while the streams race puts the transmit interrupt
    // inside the spans (util/test_wait.hpp).
    struct Stall {
        bool seen = false;
        bool enabled = false;
        uint32_t ndtr = 0;
        uint32_t flags = 0;
    };
    static Stall stall;
    auto race = [](DmaPriority work, DmaPriority rival, bool gap) {
        DmaTransfer a = mem_to_mem(rival_bytes, DmaWidth::byte, DmaBurst::single,
                                   DmaFifoThreshold::full, work);
        DmaTransfer b = a;
        b.peripheral = rival_src;
        b.memory = rival_dst;
        b.config.priority = rival;
        (void)Work::prepare(a);
        (void)Rival::prepare(b);
        const uint32_t t0 = Ruler::now();
        (void)Work::trigger();
        if (gap) {
            for (uint8_t k = 0; k < 8u; ++k) {
                __NOP();
            }
        }
        (void)Rival::trigger();
        // Each block takes 2300 to 4400 cycles; the time-out is 2 ms, and a
        // stream not done by then is reported below as stalled.
        uint32_t first = 0, second = 0;
        (void)brio::wait_until<Ruler>(
            [&] {
                if (first == 0u && Work::flag(DmaFlag::complete)) {
                    first = Ruler::now() - t0;
                }
                if (second == 0u && Rival::flag(DmaFlag::complete)) {
                    second = Ruler::now() - t0;
                }
                return first != 0u && second != 0u;
            },
            2'000);
        if (second == 0u && !stall.seen) {
            stall = {true, Rival::enabled(), Rival::regs().NDTR, Rival::flags()};
        }
        Work::stop();
        Rival::stop();
        return static_cast<uint64_t>(first) << 32 | second;
    };

    stall = Stall{};
    if (!brio::console_drain<Ruler, Serial>()) {
        bench.skip("the console did not drain: the races' spans would carry its handler");
        return;
    }
    // What the same block costs with nobody to share the ports with -
    // the yardstick both racers are measured against.
    const uint32_t alone =
        timed_block(mem_to_mem(rival_bytes, DmaWidth::byte, DmaBurst::single,
                               DmaFifoThreshold::full));
    Work::stop();

    // First the back-to-back start, both ways, as a probe: does the second
    // enable's stream run at all?
    const uint64_t bb = race(DmaPriority::very_high, DmaPriority::low, false);
    const bool stalled = static_cast<uint32_t>(bb) == 0u;
    const Stall bb_stall = stall;
    const uint64_t low_high = race(DmaPriority::low, DmaPriority::very_high, true);
    const uint32_t s0_low = static_cast<uint32_t>(low_high >> 32);
    const uint32_t s3_high = static_cast<uint32_t>(low_high);
    const uint64_t high_low = race(DmaPriority::very_high, DmaPriority::low, true);
    const uint32_t s0_high = static_cast<uint32_t>(high_low >> 32);
    const uint32_t s3_low = static_cast<uint32_t>(high_low);

    print(serial, "  two enables back to back, the low stream second:", crlf);
    if (bb_stall.seen) {
        print(serial, "    the second stream STALLED: EN=", bb_stall.enabled ? 1u : 0u,
              " NDTR=", bb_stall.ndtr, " of ", rival_bytes, " flags=", hex(bb_stall.flags),
              crlf);
    }
    print(serial, "    ", stalled ? "the low stream stalled and never finished"
                                  : "both streams finished", crlf);
    if (stall.seen && !bb_stall.seen) {
        print(serial, "    a timed race's second stream STALLED: EN=", stall.enabled ? 1u : 0u,
              " NDTR=", stall.ndtr, " of ", rival_bytes, " flags=", hex(stall.flags), crlf);
    }
    print(serial, "  ", rival_bytes, " bytes alone: ", alone, " cycles", crlf);
    print(serial, "  with a few cycles between the two enables:", crlf);
    print(serial, "  ", rival_bytes, " bytes each, both streams started together:", crlf);
    print(serial, "    stream 0 low + stream 3 very high: ", s0_low, " / ", s3_high,
          " cycles", crlf);
    print(serial, "    stream 0 very high + stream 3 low: ", s0_high, " / ", s3_low,
          " cycles", crlf);
    bench.verdict("both races finished", s0_low != 0u && s3_high != 0u && s0_high != 0u &&
                                             s3_low != 0u);
    bench.verdict("the very high stream finishes first, whichever index it has",
                  s3_high < s0_low && s0_high < s3_low);
    bench.verdict("and the loser pays for it", s0_low > s0_high && s3_low > s3_high);
    print(serial, "  what the winner pays for the company: ", s3_high, " and ", s0_high,
          " against ", alone, " alone - within the measurement", crlf);
    bench.verdict("both blocks arrived whole", same(rival_bytes));
    bench.verdict("and a stalled stream, if there was one, was recovered by stop()",
                  !Rival::enabled());
}

// ---- l  the console through the DMA engines ---------------------------------------

/// What letters l and m leave behind for the verdicts, which can only be
/// printed once the plain console is back.
struct EngineRun {
    bool up = false;
    uint32_t queued = 0;
    uint32_t millis = 0;
    uint8_t faults = 0;
    bool drained = false;
    uint16_t harvested = 0;
    bool rx_running = false;
    uint8_t hw_overruns = 0;    ///< ORE: a byte the receiver lost in silicon
    uint8_t rx_overruns = 0;    ///< laps the consumer did not keep up with
    uint8_t line_errors = 0;    ///< NE, FE, PE: each costs the byte in DR
    uint16_t first_gap = 0;     ///< where the echo first left the pattern
    uint32_t laps = 0;          ///< the receive engine's completions, at the end
    uint16_t rx_remaining = 0;  ///< the receive stream's SxNDTR, at the end
    bool circular = false;      ///< the receive stream still circular, at the end
    uint32_t ruler = 0;         ///< an empty pair of ruler reads, core cycles
    uint32_t harvest_idle = 0;  ///< one harvest() with nothing new, the ruler included
    uint32_t harvest_busy = 0;  ///< one harvest() with bytes waiting, the ruler included
};

/// Which transport owns the port right now, for the USART's and the two
/// stream vectors to dispatch on: 0 the plain interrupt-driven one, 1 the
/// engined console, 2 the engined half-duplex loop, 3 letter u's.
volatile uint8_t engined_console = 0;
/// The edges the engined transports' vectors reported: what a program
/// would post RxActivity on.
volatile uint32_t engined_edges = 0;

/// Wait for `Port`'s transmit ring to drain and its last frame to leave
/// the shifter (its tx_idle() answers for both), then `ms` more for the
/// line to settle. A port that does not drain in 200 ms shows in the
/// counts its callers judge, so the answer is dropped here.
template <typename Port>
void wait_line(uint32_t ms) {
    (void)brio::console_drain<Ruler, Port>();
    brio::spin_us<Ruler>(ms * 1000u);
}

/// What one harvest() costs on the port `Port` holds - the least of three
/// tries, once with nothing new and once with eight bytes waiting for the
/// consumer - with the ruler's own pair beside it. Run on the half-duplex
/// loop, whose transmitter is the stimulus; the port must be idle.
template <typename Port>
void time_harvest(EngineRun& r) {
    static const uint8_t poke[8] = {'0', '1', '2', '3', '4', '5', '6', '7'};
    uint8_t byte = 0;
    r.ruler = 0xFFFF'FFFFu;
    r.harvest_idle = 0xFFFF'FFFFu;
    r.harvest_busy = 0xFFFF'FFFFu;
    for (uint8_t k = 0; k < 3u; ++k) {
        while (Port::read_byte(byte)) {
        }
        (void)Port::harvest();
        uint32_t t0 = Ruler::now();
        uint32_t d = Ruler::now() - t0;
        r.ruler = d < r.ruler ? d : r.ruler;
        t0 = Ruler::now();
        (void)Port::harvest();
        d = Ruler::now() - t0;
        r.harvest_idle = d < r.harvest_idle ? d : r.harvest_idle;
        // Whole: eight bytes into an idle port's ring (the caller's duty above).
        (void)Port::write_bulk(std::span<const uint8_t>(poke, sizeof(poke)));
        wait_line<Port>(2);
        t0 = Ruler::now();
        (void)Port::harvest();
        d = Ruler::now() - t0;
        r.harvest_busy = d < r.harvest_busy ? d : r.harvest_busy;
    }
    while (Port::read_byte(byte)) {
    }
}

/// Hand the port to `Port` (an engined Uart type), send `block` bytes
/// through the transmit stream, harvest for `rx_window_ms`, and give it
/// back. Nothing may print between the two swaps: the verdicts wait for
/// the plain console to come home. With `timed`, what one harvest()
/// costs is measured before the port goes back.
template <typename Port>
EngineRun run_engined(uint8_t which, uint16_t block, uint32_t rx_window_ms, bool timed = false) {
    EngineRun r{};
    static uint8_t line[64];
    for (uint16_t i = 0; i < sizeof(line); ++i) {
        line[i] = static_cast<uint8_t>('a' + (i % 26u));
    }
    line[sizeof(line) - 2] = '\r';
    line[sizeof(line) - 1] = '\n';

    console_drain();
    Serial::release();
    engined_console = which;
    r.up = Port::init(clock, 115200);
    if (!r.up) {
        engined_console = 0;
        (void)Serial::init(clock, 115200);
        return r;
    }
    r.rx_running = !ConsoleRxEngine::idle();
    Port::clear_errors();   // what the handover itself left behind is not the run's

    // THE CONSUMER DRAINS AS IT SENDS, the edge being the vectors' to
    // report. On the half-duplex loop everything sent comes straight
    // back, so the two directions are busy at once.
    const uint32_t t0 = Ticker::millis();
    for (;;) {
        if (r.queued < block) {
            r.queued += Port::write_bulk(std::span<const uint8_t>(line, sizeof(line)));
        }
        uint8_t taken = 0;
        while (Port::read_byte(taken)) {
            if (r.first_gap == 0u && taken != line[r.harvested % sizeof(line)]) {
                r.first_gap = static_cast<uint16_t>(r.harvested + 1u);
            }
            ++r.harvested;
        }
        if (r.queued >= block && Port::tx_idle()) {
            break;
        }
        if (Ticker::millis() - t0 > 3000u) {
            break;
        }
    }
    r.millis = Ticker::millis() - t0;
    r.drained = Port::tx_idle();

    // The tail: whatever is still in flight after the last byte left.
    const uint32_t r0 = Ticker::millis();
    while (Ticker::millis() - r0 <= rx_window_ms) {
        uint8_t byte = 0;
        while (Port::read_byte(byte)) {
            if (r.first_gap == 0u && byte != line[r.harvested % sizeof(line)]) {
                r.first_gap = static_cast<uint16_t>(r.harvested + 1u);
            }
            ++r.harvested;
        }
    }
    r.faults = Port::dma_faults();
    r.hw_overruns = Port::hw_overruns();
    r.rx_overruns = Port::rx_overruns();
    r.line_errors = static_cast<uint8_t>(Port::noise_errors() + Port::frame_errors() +
                                         Port::parity_errors());
    r.laps = ConsoleRxEngine::laps();
    r.rx_remaining = ConsoleRxStream::count();
    r.circular = ConsoleRxStream::circular();
    if (timed) {
        time_harvest<Port>(r);
    }

    Port::release();
    engined_console = 0;
    (void)Serial::init(clock, 115200);
    return r;
}

void tl_engines() {
    Block::init();
    Dma<1>::init();
    const EngineRun r = run_engined<DmaSerial>(1, 512, 0);

    bench.verdict("the port comes up with both engine slots filled", r.up);
    bench.verdict("the receive engine is running from the first byte", r.rx_running);
    print(serial, "  ", r.queued, " bytes through the transmit stream in ", r.millis,
          " ms (", r.millis == 0u ? 0u : r.queued * 1000u / r.millis,
          " bytes/s at 115200 baud), dma faults ", r.faults, crlf);
    bench.verdict("the whole block was queued", r.queued >= 512u);
    bench.verdict("the ring drained through the stream", r.drained);
    bench.verdict("no block was thrown away", r.faults == 0u);
    // A byte is ten bits on the wire at 115200, so the block's own
    // length says how long it must have taken: the time measures the
    // LINE and not the ring, which is the whole claim of a DMA console.
    // The bound, derived: r.millis is the difference of two reads of the
    // 1 kHz tick count, so it reads the true span T to within one tick
    // either way (T - 1 < millis < T + 1). T is the line's time
    // queued x 10 / baud: `expected` truncates it to whole milliseconds
    // (0 to 1 ms low), the BRR's rounding to the nearest sixteenth of
    // USARTDIV leaves the rate within 0.5 / (16 x 24.4) = 0.13 % of 115200
    // on the slowest console clock here, 45 MHz (0.07 ms on 575 bytes), and
    // the crystal adds under 0.05 ms even at 1000 ppm. The stream's re-arm
    // between two ring runs happens while DR and the shifter still hold
    // two frames (174 us), so the line never idles inside the block. So
    // expected - 1.12 < millis < expected + 2.12: in whole milliseconds,
    // expected - 1 to expected + 2.
    const uint32_t expected = r.queued * 10'000u / 115200u;
    print(serial, "  the line's own time for ", r.queued, " bytes is ", expected,
          " ms (the bound ", expected - 1u, " to ", expected + 2u, " ms)", crlf);
    bench.verdict("the time is the line's, not the CPU's",
                  r.millis + 1u >= expected && r.millis <= expected + 2u);
}

// ---- m  the circular receive, on the transmitter's own echo ---------------------------

void tm_receive() {
    Block::init();
    Dma<1>::init();
    // SINGLE-WIRE HALF DUPLEX IS THE WIRE THIS BOARD HAS NOT GOT: with
    // HDSEL the receiver listens on the transmit pad, so a block sent by
    // the transmit stream arrives back at the receive stream. The host
    // sees the block too - the pad is still the console's. 128 bytes
    // through a ring of 64 is two whole laps.
    const EngineRun r = run_engined<LoopSerial>(2, 128, 20, true);

    print(serial, "  sent ", r.queued, " byte(s) in ", r.millis, " ms and read ", r.harvested,
          " back through the receive stream; ", r.laps, " lap(s), SxNDTR ", r.rx_remaining,
          "; ", r.rx_overruns, " lap(s) the consumer missed, ", r.hw_overruns,
          " overrun(s) in silicon, ", r.line_errors, " line error(s), ", r.faults,
          " fault(s)", crlf);
    bench.verdict("the port comes up in half duplex with both slots filled", r.up);
    bench.verdict("the receive engine is running from the first byte", r.rx_running);
    bench.verdict("the transmit stream drained the ring", r.drained);
    // THE ECHO ARRIVES WHOLE: the stream writes the ring lap after lap and
    // is never re-armed, so there is no moment between two runs at which
    // a byte can arrive with nobody serving the receiver.
    bench.verdict("every byte of the echo arrives, in order", r.harvested == r.queued &&
                                                                  r.first_gap == 0u);
    bench.verdict("the laps are the stream's own: two of 64 bytes for 128",
                  r.laps == r.queued / rx_ring_bytes);
    bench.verdict("SxNDTR was reloaded by the hardware at the last wrap",
                  r.rx_remaining == rx_ring_bytes - (r.queued % rx_ring_bytes));
    bench.verdict("the stream is still circular: nothing re-armed it", r.circular);
    bench.verdict("no lap missed, no overrun, no line error",
                  r.rx_overruns == 0u && r.hw_overruns == 0u && r.line_errors == 0u);
    bench.verdict("no block was thrown away", r.faults == 0u);
    print(serial, "  one harvest() costs ", r.harvest_idle - r.ruler, " cycles with nothing new and ",
          r.harvest_busy - r.ruler, " with bytes waiting (the least of three; the ruler's own ",
          r.ruler, " taken off)", crlf);
}

// ---- n  the circular receive's two edges ----------------------------------------------

/// The stream letter n sends: position `k` of it is a printable
/// character, so what the host sees on the shared pad is legible.
constexpr uint8_t loop_byte(uint16_t k) { return static_cast<uint8_t>(0x20u + k % 95u); }

/// Positions `from` .. `from + count - 1` of that stream through the
/// half-duplex loop, and the line settled after them.
void loop_send(uint16_t from, uint16_t count) {
    if (count == 0u) {
        wait_line<LoopSerial>(2);
        return;
    }
    static uint8_t block[192];
    for (uint16_t i = 0; i < count && i < sizeof(block); ++i) {
        block[i] = loop_byte(static_cast<uint16_t>(from + i));
    }
    uint16_t sent = 0;
    const uint32_t t0 = Ticker::millis();
    while (sent < count && Ticker::millis() - t0 < 1000u) {
        sent = static_cast<uint16_t>(
            sent + LoopSerial::write_bulk(std::span<const uint8_t>(block + sent, count - sent)));
    }
    wait_line<LoopSerial>(2);
}

/// Every byte the loop holds, judged against the stream from position
/// `from` on; the count read, and in `in_order` whether each was the one
/// expected.
uint16_t loop_drain(uint16_t from, bool& in_order) {
    uint16_t got = 0;
    in_order = true;
    uint8_t byte = 0;
    while (LoopSerial::read_byte(byte)) {
        if (byte != loop_byte(static_cast<uint16_t>(from + got))) {
            in_order = false;
        }
        ++got;
    }
    return got;
}

void tn_receive_edges() {
    Block::init();
    Dma<1>::init();
    console_drain();
    Serial::release();
    engined_console = 2;
    const bool up = LoopSerial::init(clock, 115200);
    LoopSerial::clear_errors();

    // THE EDGE, FROM THE VECTORS. The USART's idle line and a burst's
    // first frame, and the lap's marks, report bytes once per idle-to-busy
    // transition of the consumer: once, not again to a consumer that has
    // not drained, and again once it has. harvest() asks the same gate
    // from the consumer's side, and finds it closed once a vector told.
    const uint32_t k0 = engined_edges;
    loop_send(0, 16);
    const bool e_first = engined_edges != k0;
    const bool e_harvest = LoopSerial::harvest();
    const uint32_t k1 = engined_edges;
    loop_send(16, 0);   // the line settled again: nothing new
    const bool e_again = engined_edges != k1;
    bool order1 = false;
    const uint16_t d1 = loop_drain(0, order1);
    const bool e_empty = LoopSerial::harvest();
    const uint32_t k2 = engined_edges;
    loop_send(16, 16);
    const bool e_next = engined_edges != k2;
    bool order2 = false;
    const uint16_t d2 = loop_drain(16, order2);

    // THE LAP SLEPT THROUGH. 160 bytes go by with nobody looking: the
    // ring of 64 is written over two and a half times, and only the lap
    // count can say so. The first look counts it once and SKIPS to the
    // stream's head - skip rather than tear - and what arrives after it
    // reads whole.
    const uint32_t laps0 = ConsoleRxEngine::laps();
    const uint32_t k_lap = engined_edges;
    loop_send(32, 160);
    const bool e_lap = engined_edges != k_lap;
    const uint32_t laps1 = ConsoleRxEngine::laps();
    const uint32_t pending = LoopSerial::rx_pending();
    const uint8_t missed = LoopSerial::rx_overruns();
    loop_send(192, 32);
    bool order3 = false;
    const uint16_t d3 = loop_drain(192, order3);
    const uint8_t missed_after = LoopSerial::rx_overruns();
    const uint8_t faults = LoopSerial::dma_faults();
    const uint8_t hw = LoopSerial::hw_overruns();

    LoopSerial::release();
    engined_console = 0;
    (void)Serial::init(clock, 115200);

    print(serial, "  the edge: ", e_first ? 1u : 0u, " at the first bytes, ", e_harvest ? 1u : 0u,
          " from harvest() after it, ", e_again ? 1u : 0u, " again undrained, ", e_empty ? 1u : 0u,
          " from harvest() drained and empty, ", e_next ? 1u : 0u, " at the next bytes; drained ",
          d1, " and ", d2, crlf);
    bench.verdict("the port comes up in half duplex", up);
    bench.verdict("the vectors report the first bytes", e_first);
    bench.verdict("and harvest() asked after them answers false: the gate is one", !e_harvest);
    bench.verdict("no second edge to a consumer that has not drained", !e_again);
    bench.verdict("harvest() reports no empty ring", !e_empty);
    bench.verdict("the vectors report the next bytes once the consumer has drained", e_next);
    bench.verdict("both drains read their 16 bytes in order",
                  d1 == 16u && d2 == 16u && order1 && order2);
    print(serial, "  a consumer asleep for ", laps1 - laps0, " lap(s): ", pending,
          " byte(s) offered at its first look, ", missed, " lap(s) counted missed, then ",
          d3, " byte(s) read after the skip", crlf);
    bench.verdict("160 bytes through a ring of 64 from byte 32 on: three laps went by",
                  laps1 - laps0 == 3u);
    bench.verdict("the first look counts the lap once and skips to the stream's head",
                  missed == 1u && pending == 0u);
    bench.verdict("what arrives after the skip is read whole and in order",
                  d3 == 32u && order3 && missed_after == 1u);
    bench.verdict("the sleeping consumer was told once, at the stream's first bytes", e_lap);
    bench.verdict("no overrun in silicon, no fault", hw == 0u && faults == 0u);
}

// ---- t  the ring bound again after a transfer error --------------------------------
//
// A transfer error stops a receive stream in hardware (RM0383 9.5.5, the EN
// bit's own description, and its RM0090 and RM0390 twins: TEIF clears EN),
// and the Uart's ring cannot go on
// by itself: its vector counts the fault and leaves the restart to the
// consumer, whose next look - harvest() or any read verb - binds the stream
// again, the ring restarted empty (stm32f4/usart.hpp, dma_isr() and
// harvest()). A bus error on the receive stream wants a memory address no
// DMA master reaches, and the transport's ring is its own storage, so the
// letter MOVES the running stream there: the stream disabled with its
// vector held off (EN cleared, which raises TCIF on its own, 9.3.14 - taken
// down before the vector could count it as a lap), SxM0AR pointed at letter
// j's unreachable_address (the CCM, which no DMA master reaches, or nothing
// at all on the parts without one) and read back, the flags cleared, EN set
// again. The next byte
// on the half-duplex loop is the stream's first write there: TEIF, the
// transport's vector, its fault. Then the consumer's look, and 32 bytes
// more through the loop, each judged by content.

void tt_restart_after_error() {
    Block::init();
    Dma<1>::init();
    console_drain();
    Serial::release();
    engined_console = 2;
    const bool up = LoopSerial::init(clock, 115200);
    LoopSerial::clear_errors();

    // The ring working: 16 bytes through it.
    loop_send(0, 16);
    bool order1 = false;
    const uint16_t d1 = loop_drain(0, order1);
    const uint32_t ring_at = ConsoleRxStream::regs().M0AR;
    const uint8_t faults0 = LoopSerial::dma_faults();

    // The stream moved under the transport, its vector held off.
    bool moved = false;
    {
        Nvic::disable(ConsoleRxStream::irq());
        DMA_Stream_TypeDef& r = ConsoleRxStream::regs();
        r.CR = r.CR & ~DMA_SxCR_EN;
        // EN reads clear once the current beat is over: a few bus cycles; a
        // time-out of 100 us.
        const bool down = brio::wait_until<Ruler>([&r] { return (r.CR & DMA_SxCR_EN) == 0u; }, 100);
        r.M0AR = unreachable_address;
        // Read back BEFORE the EN store: a load of the stream's registers in
        // the cycles after it is the read-back that wedges a stream on the
        // STM32F446 and the STM32F411 (letter w, and the page).
        moved = down && r.M0AR == unreachable_address;
        const uint32_t on = r.CR | DMA_SxCR_EN;
        ConsoleRxStream::clear(DmaFlag::all);
        Nvic::clear_pending(ConsoleRxStream::irq());
        r.CR = on;
        Nvic::enable(ConsoleRxStream::irq());
    }
    // One byte into the hole: the stream's first write there.
    loop_send(16, 1);
    const bool stopped = (ConsoleRxStream::regs().CR & DMA_SxCR_EN) == 0u;
    const uint8_t faults1 = LoopSerial::dma_faults();
    // The consumer's look binds the stream again. Nothing of the stream is
    // read until the 32 bytes have crossed: the bytes are the proof it runs.
    (void)LoopSerial::harvest();
    loop_send(17, 32);
    bool order2 = false;
    const uint16_t d2 = loop_drain(17, order2);
    const uint32_t rebound_at = ConsoleRxStream::regs().M0AR;
    const uint8_t hw = LoopSerial::hw_overruns();

    LoopSerial::release();
    engined_console = 0;
    (void)Serial::init(clock, 115200);

    print(serial, "  the ring at ", hex(ring_at), ": ", d1, " bytes before; the stream moved to ",
          hex(unreachable_address), moved ? "" : " (NOT MOVED)", ", after one byte its EN ",
          stopped ? "clear" : "STILL SET", " and the faults ", faults0, " -> ", faults1,
          "; after the look ", d2, " bytes, the stream at ", hex(rebound_at), crlf);
    bench.verdict("the port comes up in half duplex and its ring carries 16 bytes in order",
                  up && d1 == 16u && order1);
    bench.verdict("THE STAGE: the stream moved to an address no DMA master reaches stops at its next byte "
                  "(EN cleared by the transfer error) and the transport's vector counts the fault",
                  moved && stopped && faults1 == faults0 + 1u);
    bench.verdict("THE CONSUMER'S LOOK BINDS IT AGAIN: the 32 bytes after it read whole and in order through "
                  "the transport's own ring, no overrun in silicon",
                  d2 == 32u && order2 && hw == 0u && rebound_at == ring_at);
}

// ---- w  the read-back wedge, swept ---------------------------------------------
//
// The finding the page states (docs/stm32f4/dma.md, "A load of SxCR in the
// cycles after the EN store WEDGES the stream"), per part as it was seen:
//   - on the STM32F446RE, a memory-to-memory block whose SxCR is read one
//     instruction after its EN store stops with its FIFO full, EN standing and
//     no flag, every other block, until the controller is reset through the
//     RCC - Dma<n>::init(), the page's way back, which letter b runs there;
//   - on the STM32F411CE letter b's same read-back has read "0 wedged" in
//     every run kept, and the one stall recorded was a `low` stream enabled
//     right after a `very_high` one on the same controller, with its enable
//     read back;
//   - the STM32F429ZI takes the read-back without harm.
// How far after the store the load stays dangerous was never measured. This
// letter sweeps it, on one stream and then with a rival running:
//   - THE ONE-STREAM ROWS: the EN store and the SxCR load in ONE asm block,
//     D sixteen-bit ADDS between them (eight to a 16-byte flash line, so the
//     prefetch keeps ahead of them at every latency of the family), D from 0
//     to 12, sixteen 64-byte blocks at each, every interrupt masked; and the
//     same sixteen with no load at all - enable() as the driver has it - as the
//     control;
//   - THE TWO-STREAM ROWS, the STM32F411CE's recorded condition: a 512-byte
//     block on the rival stream (3) at very_high enabled first, then the swept
//     stream's (0, low) store and load at each distance.
// THE AXIS IS MEASURED, not assumed: the cycle counter is read in the same asm
// block right before the store and right after the load, so each row prints
// the store-to-load span its blocks really had (fewest and most, in core
// cycles, the two counter loads included).
// A WEDGE is told apart from every other way a block can fail to complete: a
// block not complete 100 us after its enable (64 bytes take some 280 cycles at
// this beat, the page's ladder: 2.8 us at 100 MHz) is read - SxCR, its flags,
// SxFCR's FIFO status - and counted WEDGED only with EN standing and no flag
// up, the page's state; anything else is counted apart and printed. Every
// failed block is followed by Dma<2>::init() and a plain block on the same
// stream, which must complete byte-exact. The run prints, per part, STAGED
// when any block wedged and NOT STAGED when none did; the recovery verdict is
// judged only when there was something to recover. Until its first runs on
// each part the letter is asked for by name: a recovery that fails would take
// the letters after it in `z` with it.

constexpr uint8_t sweep_blocks = 16;
constexpr uint8_t sweep_distances = 13;

struct SweepRow {
    uint8_t wedged = 0;
    uint8_t other = 0;        ///< not complete and not the wedge's state
    uint8_t exact = 0;        ///< completed byte-exact
    uint8_t recovered = 0;    ///< failed, then a plain block byte-exact after Dma<2>::init()
    uint8_t failed = 0;       ///< wedged + other
    uint16_t ndtr = 0;        ///< the last failed block's NDTR
    uint32_t cr = 0;          ///< its SxCR
    uint32_t flags = 0;       ///< its flags
    uint32_t fcr = 0;         ///< its SxFCR (FS: the FIFO's level)
    uint32_t fewest = 0xFFFF'FFFFu;   ///< the store-to-load span, core cycles
    uint32_t most = 0;
    bool rival_ok = true;     ///< every rival block completed
};

/// CYCCNT, the EN store, D sixteen-bit ADDS, the SxCR load, CYCCNT - one asm
/// block, low registers throughout so every instruction between is 16 bits.
template <uint8_t D>
[[gnu::always_inline]] inline uint32_t enable_then_load(uint32_t on) {
    volatile uint32_t* const cr = &Work::regs().CR;
    volatile uint32_t* const cyc = &DWT->CYCCNT;
    uint32_t t0 = 0;
    uint32_t t1 = 0;
    uint32_t out = 0;
    uint32_t scratch = 0;
    asm volatile("ldr %[t0], [%[cyc]]\n\t"
                 "str %[on], [%[cr]]\n\t"
                 ".rept %c[n]\n\tadds %[s], #1\n\t.endr\n\t"
                 "ldr %[out], [%[cr]]\n\t"
                 "ldr %[t1], [%[cyc]]"
                 : [t0] "=&l"(t0), [t1] "=&l"(t1), [out] "=&l"(out), [s] "+l"(scratch)
                 : [cr] "l"(cr), [cyc] "l"(cyc), [on] "l"(on), [n] "i"(D)
                 : "cc", "memory");
    (void)out;
    return t1 - t0;
}

constexpr uint8_t sweep_control = 255;

/// The rival's block: 512 bytes at very_high on stream 3, enabled at once.
void start_rival() {
    for (uint16_t i = 0; i < rival_bytes; ++i) {
        rival_src[i] = static_cast<uint8_t>(i ^ 0x5Au);
        rival_dst[i] = 0;
    }
    DmaTransfer r = mem_to_mem(rival_bytes, DmaWidth::byte, DmaBurst::single, DmaFifoThreshold::full);
    r.peripheral = rival_src;
    r.memory = rival_dst;
    r.config.priority = DmaPriority::very_high;
    (void)Rival::prepare(r);
    (void)Rival::trigger();
}

bool rival_done() {
    const bool done = brio::wait_until<Ruler>([] { return Rival::flag(DmaFlag::complete); }, 1'000);
    bool same_bytes = true;
    for (uint16_t i = 0; i < rival_bytes; ++i) {
        same_bytes = same_bytes && rival_dst[i] == static_cast<uint8_t>(i ^ 0x5Au);
    }
    Rival::stop();
    return done && same_bytes;
}

/// One block: prepared, enabled the way `D` says, waited for; a failed one
/// read, classed, recovered as the file says.
template <uint8_t D, bool with_rival>
void sweep_block(SweepRow& row) {
    fill_source();
    const DmaTransfer t = mem_to_mem(64, DmaWidth::byte, DmaBurst::single, DmaFifoThreshold::full);
    if (!Work::prepare(t)) {
        ++row.other;
        ++row.failed;
        return;
    }
    const uint32_t on = Work::regs().CR | DMA_SxCR_EN;   // read before the store: EN is clear
    {
        InterruptGuard masked;
        if constexpr (with_rival) {
            start_rival();
        }
        if constexpr (D == sweep_control) {
            (void)Work::trigger();
        } else {
            const uint32_t span = enable_then_load<D>(on);
            row.fewest = span < row.fewest ? span : row.fewest;
            row.most = span > row.most ? span : row.most;
        }
    }
    const bool done = brio::wait_until<Ruler>([] { return Work::flag(DmaFlag::complete); }, 100);
    if constexpr (with_rival) {
        row.rival_ok = rival_done() && row.rival_ok;
    }
    if (done) {
        if (same(64)) {
            ++row.exact;
        }
        Work::stop();
        return;
    }
    // Read once, after the 100 us: the stream is long past its store.
    row.cr = Work::regs().CR;
    row.flags = Work::flags();
    row.fcr = Work::regs().FCR;
    row.ndtr = Work::count();
    if ((row.cr & DMA_SxCR_EN) != 0u && row.flags == 0u) {
        ++row.wedged;
    } else {
        ++row.other;
    }
    ++row.failed;
    Block::init();   // the RCC's reset: the page's way back
    fill_source();
    const bool again = Work::load(mem_to_mem(64, DmaWidth::byte, DmaBurst::single, DmaFifoThreshold::full)) &&
                       brio::wait_until<Ruler>([] { return Work::flag(DmaFlag::complete); }, 100) && same(64);
    Work::stop();
    if (again) {
        ++row.recovered;
    }
}

template <uint8_t D, bool with_rival>
SweepRow sweep_row() {
    SweepRow row{};
    for (uint8_t k = 0; k < sweep_blocks; ++k) {
        sweep_block<D, with_rival>(row);
    }
    return row;
}

template <bool with_rival, uint8_t... Ds>
void sweep_all(SweepRow* rows, std::integer_sequence<uint8_t, Ds...>) {
    ((rows[Ds] = sweep_row<Ds, with_rival>()), ...);
}

void print_row(const char* what, uint8_t d, const SweepRow& r) {
    print(serial, "  ", what, d, " ADDS (", r.fewest, " to ", r.most, " cycles from the counter's load before the "
          "store to its load after the SxCR load): ", r.wedged, " of ", sweep_blocks, " wedged");
    if (r.other != 0u) {
        print(serial, ", ", r.other, " failed otherwise");
    }
    if (r.failed != 0u) {
        print(serial, " (the last: SxCR ", hex(r.cr), ", flags ", hex(r.flags), ", SxFCR ", hex(r.fcr), ", NDTR ",
              r.ndtr, "), ", r.recovered, " recovered");
    }
    print(serial, ", ", r.exact, " byte-exact", crlf);
}

void tw_wedge_sweep() {
    Block::init();
    SweepRow alone[sweep_distances]{};
    SweepRow rivalled[sweep_distances]{};
    sweep_all<false>(alone, std::make_integer_sequence<uint8_t, sweep_distances>{});
    sweep_all<true>(rivalled, std::make_integer_sequence<uint8_t, sweep_distances>{});
    const SweepRow control = sweep_row<sweep_control, false>();
    const SweepRow control_rival = sweep_row<sweep_control, true>();
    Block::init();
    uint16_t wedges = 0;
    bool all_recovered = true;
    bool all_accounted = true;
    bool rival_ok = control_rival.rival_ok;
    for (uint8_t d = 0; d < sweep_distances; ++d) {
        print_row("one stream, ", d, alone[d]);
        print_row("beside a very_high rival, ", d, rivalled[d]);
        for (const SweepRow* r : {&alone[d], &rivalled[d]}) {
            wedges = static_cast<uint16_t>(wedges + r->wedged);
            all_recovered = all_recovered && r->recovered == r->failed;
            all_accounted = all_accounted && r->exact + r->failed == sweep_blocks;
        }
        rival_ok = rival_ok && rivalled[d].rival_ok;
    }
    print(serial, "  the controls, no load after the store: ", control.wedged + control.other, " failed alone, ",
          control_rival.wedged + control_rival.other, " beside the rival; ", control.exact, " and ",
          control_rival.exact, " byte-exact of ", sweep_blocks, crlf);
    print(serial, "  THE STAGE: ", wedges != 0u ? "STAGED - " : "NOT STAGED - ", wedges,
          " block(s) wedged (EN standing, no flag) on this part", crlf);
    bench.verdict("THE CONTROLS: with nothing read after the EN store, alone and beside the rival, every block "
                  "completes byte-exact",
                  control.exact == sweep_blocks && control_rival.exact == sweep_blocks);
    bench.verdict("every block of the sweep either completed byte-exact or failed and was read and classed; every "
                  "rival block completed byte-exact",
                  all_accounted && rival_ok);
    if (wedges != 0u) {
        bench.verdict("EVERY FAILED STREAM CAME BACK through Dma<2>::init(): the next block on it completed byte-exact",
                      all_recovered);
    } else {
        bench.skip("the recovery through Dma<2>::init(): not staged - no block wedged on this part");
    }
}

// ---- o  the receive ring's vector held past a lap -----------------------------------
//
// Letter n's consumer sleeps while the vectors run, and the lap count sees
// every wrap. Here the VECTORS sleep: the receive stream's handler held off
// under PRIMASK while the stream wraps twice, which leaves one completion
// flag latched for two laps. The bytes say where they stand in the stream,
// so what the ring hands out is judged by content: every gap it shows must
// be a skip the ring counted.

/// Byte `p` of letter o's stream: a hash of its position folded into the
/// 94 printable characters from '!' to '~' (the host sees the shared pad,
/// and a control character in its transcript is noise), so that after a
/// gap the reader finds where it is from the bytes alone. A counting byte
/// would hide a gap of its own period, and a lap of the 64-byte ring is
/// the one gap this letter looks for.
constexpr uint8_t lap_byte(uint32_t p) {
    uint32_t x = p * 0x9E37'79B1u;
    x ^= x >> 15;
    x *= 0x85EB'CA77u;
    x ^= x >> 13;
    x *= 0xC2B2'AE3Du;
    x ^= x >> 16;
    return static_cast<uint8_t>(0x21u + x % 94u);
}

/// What the bytes received say against the stream, by content alone.
struct LapJudge {
    uint32_t matched = 0;   ///< bytes that are the stream's next one
    uint32_t gaps = 0;      ///< places where the stream jumped ahead, its missing tail one of them
    uint32_t lost = 0;      ///< bytes the jumps passed over
    uint32_t strays = 0;    ///< bytes that are no byte of the stream ahead
};

/// The bytes received judged against the first `length` bytes of the
/// stream. In step, a byte is the next one's. Out of step, the eight bytes
/// from there are looked for in the stream ahead of the byte expected:
/// found, the jump is one gap of that many bytes; not found, the first of
/// them is a stray and the window moves on by one. Eight bytes of 94
/// values match a wrong place with odds of 94^-8, under 2 x 10^-16, for
/// each of the at most 255 places tried.
LapJudge judge_lap_stream(const uint8_t* got, uint32_t count, uint32_t length) {
    constexpr uint32_t window = 8;
    LapJudge j{};
    uint32_t expect = 0;
    uint32_t i = 0;
    while (i < count) {
        if (expect < length && got[i] == lap_byte(expect)) {
            expect = expect + 1u;
            i = i + 1u;
            j.matched = j.matched + 1u;
            continue;
        }
        bool found = false;
        if (count - i >= window) {
            for (uint32_t p = expect + 1u; p + window <= length && !found; ++p) {
                uint32_t k = 0;
                while (k < window && got[i + k] == lap_byte(p + k)) {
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

/// The stream: the transmit ring's capacity, which init() leaves empty at
/// its first slot, so write_bulk() hands the idle transmit stream the whole
/// of it as one block, and the block runs on with every interrupt masked.
constexpr uint32_t lap_stream = LoopSerial::tx_capacity();
static_assert(lap_stream == 255u, "the window arithmetic below is for a 255-byte stream");
static_assert(rx_ring_bytes == 64u, "the window arithmetic below is for a 64-byte receive ring");
/// The one rate the shared pad carries legibly to the host, the console's.
constexpr uint32_t lap_baud = 115200;
/// The least the transmit stream must read under the mask for the hold to
/// span both wraps, derived: SxNDTR 1..4 with laps() at 1 under the mask
/// puts the head at 124..127, so the wraps at 128 and 192 need 68 bytes
/// landed under the mask or more. The transmit stream reads at most four
/// bytes ahead of the receive stream's last write - its direct mode's one
/// preloaded datum (10.3.11), DR, the frame in the shifter, and the
/// receiver's DR before its stream moves it - so 68 + 4.
constexpr uint32_t lap_moved_floor = 68u + 4u;

struct LapStage {
    bool up = false;            ///< init() and the whole stream queued as one block
    bool staged = false;        ///< the mask came up inside the window, laps() still 1
    uint32_t remaining_at = 0;  ///< the receive stream's SxNDTR under the mask, at its start
    uint32_t left_at = 0;       ///< items the transmit block still had to read then
    uint32_t moved = 0;         ///< items the transmit stream read while the mask was up
    uint32_t laps_end = 0;      ///< laps() after the stream: three wraps in 255 bytes
    uint32_t received = 0;      ///< bytes captured from runs released intact
    uint32_t skips = 0;         ///< the skip epoch's moves
    uint8_t hw_overruns = 0;
    uint8_t faults = 0;
    LapJudge judge{};
};

/// The bytes of one pass, captured for the judge.
uint8_t lap_captured[lap_stream];

/// One pass, with LoopSerial's owner already set: the stream through the
/// half-duplex loop, the receive vector held under PRIMASK for 1.5 laps
/// of the wire from the second lap's last four elements, every byte of
/// every run released intact captured and judged after the window closes.
LapStage lap_stage() {
    LapStage st{};
    static uint8_t block[lap_stream];
    for (uint32_t p = 0; p < lap_stream; ++p) {
        block[p] = lap_byte(p);
    }
    if (!LoopSerial::init(clock, lap_baud)) {
        return st;
    }
    LoopSerial::clear_errors();
    const uint32_t skips0 = LoopSerial::rx_skips();
    st.up = LoopSerial::write_bulk(std::span<const uint8_t>(block, lap_stream)) == lap_stream;
    // One frame in core cycles: 8680 at 100 MHz, 15 625 at 180 MHz.
    const uint32_t frame = 10u * SysClock::hz / lap_baud;
    // The hold: 1.5 laps of the wire, 96 frames, 8333 us. From the second
    // lap's last four elements (the head at 124..127) the ring wraps at 128
    // and again at 192, 68 frames or fewer later, and the hold ends near
    // the head's 223, short of the stream's end at 255: both wraps under
    // one hold, one completion flag latched for the two (the half mark at
    // 160 latched beside it).
    const uint32_t hold_us =
        static_cast<uint32_t>(uint64_t{3u * rx_ring_bytes / 2u} * 10u * 1'000'000u / lap_baud);
    // 24 frames, 2083 us: the window's wait (below).
    const uint32_t window_us = 24u * 10u * 1'000'000u / lap_baud;
    // The stream and 64 frames more, then 10 ms: the loop's whole budget.
    const uint32_t budget = (lap_stream + 64u) * frame + SysClock::hz / 100u;
    bool armed = st.up;
    uint32_t got = 0;
    const uint32_t t0 = Ruler::now();
    while (Ruler::now() - t0 < budget) {
        if (armed && ConsoleRxEngine::laps() == 1u && ConsoleRxEngine::remaining() <= 16u) {
            armed = false;
            // The window is the lap's last four elements, four frames, and a
            // turn of the wait is a few cycles. Bounded at 24 frames: the
            // twelve from SxNDTR's 16 to its 4, and as many again. A wait
            // that runs out leaves the pass unstaged, which the verdict
            // below reads under the mask, so its answer is not needed here.
            (void)wait_until<Ruler>(
                [] { return ConsoleRxEngine::laps() != 1u || ConsoleRxEngine::remaining() <= 4u; },
                window_us);
            disable_interrupts();
            const uint32_t laps_at = ConsoleRxEngine::laps();
            st.remaining_at = ConsoleRxEngine::remaining();
            st.left_at = ConsoleTxStream::count();
            spin_us<Ruler>(hold_us);
            const uint32_t left_after = ConsoleTxStream::count();
            enable_interrupts();
            st.moved = st.left_at - left_after;
            st.staged = laps_at == 1u && st.remaining_at <= 4u;
        }
        const auto run = LoopSerial::read_span();
        if (!run.empty()) {
            const uint32_t size = static_cast<uint32_t>(run.size());
            const uint32_t room = lap_stream - got;
            const uint32_t take = size < room ? size : room;
            for (uint32_t k = 0; k < take; ++k) {
                lap_captured[got + k] = run[k];
            }
            // A run released false was written over while it was held: the
            // ring counted it and it is not the stream, so it is dropped.
            if (LoopSerial::consume(size)) {
                got += take;
            }
        }
    }
    st.laps_end = ConsoleRxEngine::laps();
    st.received = got;
    st.skips = LoopSerial::rx_skips() - skips0;
    st.hw_overruns = LoopSerial::hw_overruns();
    st.faults = LoopSerial::dma_faults();
    LoopSerial::release();
    st.judge = judge_lap_stream(lap_captured, got, lap_stream);
    return st;
}

void to_held_lap() {
    Block::init();
    Dma<1>::init();
    constexpr uint32_t passes = 5;
    LapStage stages[passes];
    console_drain();
    Serial::release();
    engined_console = 2;
    for (uint32_t k = 0; k < passes; ++k) {
        stages[k] = lap_stage();
    }
    engined_console = 0;
    (void)Serial::init(clock, 115200);
    // The stream's bytes reached the host on the shared pad, unterminated.
    print(serial, crlf);

    bool staged = true;
    bool lost = true;
    bool counted = true;
    bool laps_counted = true;
    bool clean = true;
    for (const LapStage& st : stages) {
        print(serial, "  SxNDTR ", st.remaining_at, " at the mask, ", st.moved,
              " bytes read by the transmit stream under it (the floor ", lap_moved_floor, ", ", st.left_at,
              " left), laps ", st.laps_end,
              " for 3 wraps; received ", st.received, ", gaps ", st.judge.gaps, " (", st.judge.lost,
              " bytes), strays ", st.judge.strays, ", skips ", st.skips, ", ORE ", st.hw_overruns,
              ", dma faults ", st.faults, crlf);
        // The window: lap_moved_floor read under the mask or more (its
        // arithmetic beside it), and the block still running when the mask
        // went down, so the stream goes on after it.
        staged = staged && st.up && st.staged && st.moved >= lap_moved_floor && st.moved < st.left_at;
        // The ring holds 63 unread bytes; the mask put 65 or more over the
        // tail, which stood at the head or behind it: some bytes are gone,
        // and the content must show at least one gap.
        lost = lost && st.judge.gaps >= 1u;
        counted = counted && st.judge.gaps <= st.skips;
        // The marks, derived: under the hold the full mark at 128, the half
        // at 160 and the full at 192 (and the half at 224 if the hold reaches
        // it), so the entry after it finds both and counts two laps; the one
        // before it counted the full mark at 64, and after it the half mark
        // at 224 alone counts none, the stream ending at 255 short of the
        // wrap at 256: three laps, the count equal to the wraps.
        laps_counted = laps_counted && st.laps_end == 3u;
        clean = clean && st.judge.strays == 0u && st.hw_overruns == 0u && st.faults == 0u;
    }
    bench.verdict("every pass held the receive vector from the second lap's last four elements across two wraps "
                  "(both wraps' bytes read under the mask, the block still running after it)",
                  staged);
    bench.verdict("the hold lost bytes: the content shows a gap in every pass", lost);
    bench.verdict("every gap the content shows is counted in the skip epoch (gaps <= skips), every pass", counted);
    bench.verdict("the entry after the hold counts both marks as two laps: three for the three wraps, every pass",
                  laps_counted);
    bench.verdict("between the gaps every byte is the stream's, with no ORE and no fault (the stream ran under "
                  "the mask)",
                  clean);
}

// ---- u  brio stress: the host's stream into the receive engine (OUTSIDE z) ------------
//
// brio stress (cli/bench/stress.py) is the host end: the board prints one
// "HOST sink mode baud format window count" line, the script moves its own
// port to that rate after a settle of its own and pumps its xorshift for
// the window less half a second, then goes quiet. The board runs the
// circular receive at the announced rate and judges every byte against
// the same generator. THE CONSUMER IS PACED BY THE TICK - one look a
// millisecond, a TimeEvent's pace - because that is what the receive
// engine has to survive in a program: a consumer that is not always
// looking.

uint32_t lfsr_state = 0x12345678u;

/// brio stress's generator: three shifts, the low byte a step.
constexpr uint32_t lfsr_step(uint32_t s) {
    s ^= s << 13;
    s ^= s >> 17;
    s ^= s << 5;
    return s;
}

struct SinkLeg {
    uint32_t baud = 0;
    bool up = false;
    uint32_t in = 0;         ///< bytes received
    uint32_t gaps = 0;       ///< places the stream skipped positions
    uint32_t lost = 0;       ///< positions skipped there, in all
    uint32_t bad = 0;        ///< bytes matching no position near the expected one
    uint32_t first_gap = 0;  ///< which received byte first left the stream, 0 for none
    uint32_t looks = 0;      ///< consumer turns: at most one a millisecond, after an edge
    uint32_t seen = 0;       ///< the vectors' edge count at the last turn
    uint8_t rx_overruns = 0;
    uint8_t hw_overruns = 0;
    uint8_t line_errors = 0;
    uint8_t faults = 0;
    bool load_drained = true;   ///< the copies of letter p's load finished at the window's end
};

/// A run of received bytes against the host's stream. A byte that is not
/// the next position's is looked for among the next 255, confirmed by the
/// byte after it where the run has one: the positions stepped over were
/// LOST, one GAP, and the judge carries on from where the pair fits. A
/// byte that fits nowhere near is BAD and stands in for the position.
void judge(SinkLeg& leg, const uint8_t* run, uint32_t n) {
    constexpr uint32_t horizon = 255;
    for (uint32_t i = 0; i < n; ++i) {
        ++leg.in;
        const uint32_t s = lfsr_step(lfsr_state);
        if (static_cast<uint8_t>(s) == run[i]) {
            lfsr_state = s;
            continue;
        }
        if (leg.first_gap == 0u) {
            leg.first_gap = leg.in;
        }
        uint32_t t = s;
        bool found = false;
        for (uint32_t k = 1; k <= horizon; ++k) {
            t = lfsr_step(t);
            if (static_cast<uint8_t>(t) == run[i] &&
                (i + 1u == n || static_cast<uint8_t>(lfsr_step(t)) == run[i + 1u])) {
                leg.lost += k;
                ++leg.gaps;
                lfsr_state = t;
                found = true;
                break;
            }
        }
        if (!found) {
            ++leg.bad;
            lfsr_state = s;
        }
    }
}

// ---- p's load: copies kept busy on DMA2 beside the console's ring ----------------
//
// Four copy engines on DMA2's streams 3 to 6 - above stream 2, the ring's
// on the parts whose console is USART1, so a tie of levels is the ring's
// - each restarted the moment its last block ends, 4 KB of words a block.

alignas(16) uint32_t load_src[4][1024];
alignas(16) uint32_t load_dst[4][1024];
using LoadA = DmaCopyEngine<2, 3>;
using LoadB = DmaCopyEngine<2, 4>;
using LoadC = DmaCopyEngine<2, 5>;
using LoadD = DmaCopyEngine<2, 6>;
uint8_t load_copies = 0;      ///< how many of the four a sink leg keeps busy
uint32_t load_blocks = 0;     ///< blocks they started in the leg
/// Milliseconds of the leg's window in which none of them was restarted.
/// A 4 KB block of words takes about 21000 cycles at most with four copies
/// sharing the controller's one memory port (2616 cycles for 2 KB alone at
/// letter e's slowest word beat, times two for the size and four for the
/// company): 117 us at 180 MHz, 210 us at 100 MHz - so a copy kept busy is
/// restarted several times in every millisecond, and a millisecond with no
/// restart is a part of the window the copies did not cover.
uint32_t load_idle_ms = 0;

// ---- s: the copy engine at every width and misalignment, and abandon() ------------
//
// The engine bursts a port only from a sixteen-byte boundary and beats it
// singly elsewhere (stm32f4/dma.hpp), so every source and destination
// offset from 0 to 15 in steps of the element is a different burst
// arrangement: 37 elements (an odd count, so no width divides it into
// whole bursts) copied and filled at each, the result checked against the
// pattern and the sixteen bytes on either side against their guard.

alignas(16) uint8_t cp_src[256];
alignas(16) uint8_t cp_dst[256];
using Copier = DmaCopyEngine<2, 1>;
constexpr uint32_t cp_elems = 37;
constexpr uint8_t cp_guard = 0xEE;

/// A copy of this letter's is over in microseconds (the longest, 1024
/// words, in about 4000 cycles); a block not done in 10 ms is a failure.
constexpr uint32_t cp_budget_us = 10'000;

/// True when dst[at, at + len) is `want(i)` and the guard stands on both
/// sides of it, sixteen bytes each (dst has room: at + len + 16 <= 256).
template <typename F>
bool cp_check(uint32_t at, uint32_t len, F want) {
    for (uint32_t i = 0; i < sizeof(cp_dst); ++i) {
        const bool inside = i >= at && i < at + len;
        const bool near = i + 16u >= at && i < at + len + 16u;
        if (inside ? cp_dst[i] != want(i - at) : (near && cp_dst[i] != cp_guard)) {
            return false;
        }
    }
    return true;
}

template <typename T>
uint32_t cp_sweep(uint32_t& cases) {
    uint32_t fails = 0;
    for (uint32_t so = 0; so < 16u; so += sizeof(T)) {
        for (uint32_t d = 0; d < 16u; d += sizeof(T)) {
            const uint32_t at = 16u + d;
            for (uint32_t i = 0; i < sizeof(cp_src); ++i) {
                cp_src[i] = static_cast<uint8_t>(i * 37u + so + 1u);
                cp_dst[i] = cp_guard;
            }
            const bool ok = Copier::copy(reinterpret_cast<T*>(cp_dst + at),
                                         reinterpret_cast<const T*>(cp_src + so), cp_elems) &&
                            brio::wait_until<Ruler>([] { return !Copier::busy(); },
                                                    cp_budget_us) &&
                            cp_check(at, cp_elems * sizeof(T), [so](uint32_t k) {
                                return cp_src[so + k];
                            });
            ++cases;
            fails += ok ? 0u : 1u;
        }
    }
    // fill(): the cell read at every beat, single.
    for (uint32_t d = 0; d < 16u; d += sizeof(T)) {
        const uint32_t at = 16u + d;
        for (uint8_t& b : cp_dst) {
            b = cp_guard;
        }
        alignas(4) static T cell;
        uint8_t pattern[4] = {0x5A, 0xC3, 0x96, 0x3C};
        __builtin_memcpy(&cell, pattern, sizeof(T));
        const bool ok = Copier::fill(reinterpret_cast<T*>(cp_dst + at), &cell, cp_elems) &&
                        brio::wait_until<Ruler>([] { return !Copier::busy(); },
                                                cp_budget_us) &&
                        cp_check(at, cp_elems * sizeof(T), [&pattern](uint32_t k) {
                            return pattern[k % sizeof(T)];
                        });
        ++cases;
        fails += ok ? 0u : 1u;
    }
    return fails;
}

void ts_copy_widths() {
    Copier::arm();
    uint32_t c8 = 0, c16 = 0, c32 = 0;
    const uint32_t f8 = cp_sweep<uint8_t>(c8);
    const uint32_t f16 = cp_sweep<uint16_t>(c16);
    const uint32_t f32 = cp_sweep<uint32_t>(c32);
    print(serial, "  37-element copies and fills at every source and destination "
          "offset 0..15: bytes ", c8 - f8, "/", c8, ", half-words ", c16 - f16, "/", c16,
          ", words ", c32 - f32, "/", c32, " exact with their guards standing", crlf);
    bench.verdict("THE COPY ENGINE AT EVERY WIDTH AND EVERY MISALIGNMENT: bytes, "
                  "half-words and words, burst from a sixteen-byte boundary and beaten "
                  "singly off one, land exact and touch nothing beside them",
                  f8 == 0u && f16 == 0u && f32 == 0u && c8 == 272u && c16 == 72u &&
                      c32 == 20u);
    bench.verdict("and an unaligned element is refused before anything starts",
                  !Copier::copy(reinterpret_cast<uint16_t*>(cp_dst + 1),
                                reinterpret_cast<const uint16_t*>(cp_src), 4u) &&
                      !Copier::copy(reinterpret_cast<uint32_t*>(cp_dst),
                                    reinterpret_cast<const uint32_t*>(cp_src + 2), 4u) &&
                      !Copier::busy());

    // abandon(): a 1024-word block stopped two microseconds after its
    // first word landed - true, the engine free, the block counted lost,
    // part of it landed - and the engine copies whole again right after.
    // Why part of it, derived: the first word has landed before the clock
    // starts, so at least one did; and the memory port is one AHB master,
    // one 32-bit data phase a cycle at most, so the other 1023 words need
    // at least 1023 HCLK cycles (5.7 us at 180 MHz, 10.2 us at 100 MHz),
    // while abandon() is reached 2 us (delay_us) plus a few dozen
    // instructions after the first word - masked, so no handler lands in
    // between - and the stream stops issuing beats when EN falls.
    for (uint32_t i = 0; i < 1024u; ++i) {
        load_src[0][i] = 0xA5A50000u + i;
        load_dst[0][i] = 0u;
    }
    const uint32_t faults0 = Copier::faults();
    bool started = false;
    bool first_word = false;
    bool stopped = false;
    {
        const InterruptGuard masked;
        started = Copier::copy(&load_dst[0][0], &load_src[0][0], 1024u);
        volatile const uint32_t* const head = &load_dst[0][0];
        // A word copy of this letter starts within microseconds; 100 us
        // is the time-out, and a block that never started is judged below.
        first_word = brio::wait_until<Ruler>([head] { return *head != 0u; }, 100);
        (void)delay_us(clock, 2);
        stopped = Copier::abandon();
    }
    uint32_t landed = 0;
    for (const uint32_t w : load_dst[0]) {
        landed += w != 0u ? 1u : 0u;
    }
    const bool freed = !Copier::busy() && Copier::faults() == faults0 + 1u;
    const bool again = Copier::copy(&load_dst[1][0], &load_src[0][0], 1024u) &&
                       brio::wait_until<Ruler>([] { return !Copier::busy(); }, cp_budget_us) &&
                       load_dst[1][1023] == 0xA5A503FFu && load_dst[1][0] == 0xA5A50000u;
    print(serial, "  abandon() 2 us after the first word of a 1024-word block",
          first_word ? "" : " (the first word NEVER landed)", ": ", stopped ? "true" : "false",
          ", ", landed, " words had landed, the engine ", freed ? "free" : "NOT free",
          ", the next block ", again ? "whole" : "WRONG", crlf);
    bench.verdict("abandon(): a running block stopped where it is and counted lost, part "
                  "of it landed, and the engine copies whole again at once",
                  started && first_word && stopped && landed > 0u && landed < 1024u && freed &&
                      again && !Copier::abandon());
}


template <typename E>
void keep_loaded(uint8_t i) {
    if (!E::busy() && E::copy(load_dst[i], load_src[i], 1024u)) {
        ++load_blocks;
    }
}

void arm_load(DmaPriority level) {
    LoadA::arm(level);
    LoadB::arm(level);
    LoadC::arm(level);
    LoadD::arm(level);
    load_blocks = 0;
}

/// Restart whichever copies are free; the blocks started so far are
/// load_blocks.
void run_load() {
    if (load_copies >= 1u) { keep_loaded<LoadA>(0); }
    if (load_copies >= 2u) { keep_loaded<LoadB>(1); }
    if (load_copies >= 3u) { keep_loaded<LoadC>(2); }
    if (load_copies >= 4u) { keep_loaded<LoadD>(3); }
}

/// Let the copies in flight finish (a block takes at most about 210 us,
/// above; the time-out is 10 ms) and stop restarting them. False when one did
/// not finish: it is abandoned, and the leg that kept it busy fails.
bool end_load() {
    const bool drained = brio::wait_until<Ruler>(
        [] { return !LoadA::busy() && !LoadB::busy() && !LoadC::busy() && !LoadD::busy(); },
        10'000);
    if (!drained) {
        (void)LoadA::abandon();
        (void)LoadB::abandon();
        (void)LoadC::abandon();
        (void)LoadD::abandon();
    }
    load_copies = 0;
    return drained;
}

template <typename Port>
SinkLeg sink_leg(uint32_t baud, uint32_t window_ms) {
    SinkLeg leg{};
    leg.baud = baud;
    print(serial, "HOST sink 3 ", baud, " 8N1 ", window_ms, " 0", crlf);
    const uint32_t t_line = Ticker::millis();
    console_drain();
    Serial::release();
    engined_console = 3;
    leg.up = Port::init(clock, baud);
    if (leg.up) {
        // The host settles 140 ms before it pumps: what comes before that
        // is the switch's, not the stream's.
        while (Ticker::millis() - t_line < 100u) {
        }
        uint8_t junk = 0;
        while (Port::read_byte(junk)) {
        }
        Port::clear_errors();
        leg.seen = engined_edges - 1u;   // the first turn looks
        lfsr_state = 0x12345678u;
        uint8_t chunk[64];
        uint32_t last = Ticker::millis();
        load_idle_ms = 0;
        uint32_t blocks_at_ms = load_blocks;
        while (Ticker::millis() - t_line < window_ms) {
            run_load();
            const uint32_t now = Ticker::millis();
            if (now == last) {
                continue;
            }
            last = now;
            if (load_copies != 0u) {
                if (load_blocks == blocks_at_ms) {
                    ++load_idle_ms;
                }
                blocks_at_ms = load_blocks;
            }
            if (engined_edges == leg.seen) {
                continue;   // no edge since the last look: nothing to read
            }
            leg.seen = engined_edges;
            ++leg.looks;
            for (;;) {
                const uint32_t n = Port::read_bulk(std::span<uint8_t>(chunk, sizeof(chunk)));
                if (n == 0u) {
                    break;
                }
                judge(leg, chunk, n);
            }
        }
        leg.rx_overruns = Port::rx_overruns();
        leg.hw_overruns = Port::hw_overruns();
        leg.line_errors = static_cast<uint8_t>(Port::noise_errors() + Port::frame_errors() +
                                               Port::parity_errors());
        leg.faults = Port::dma_faults();
        leg.load_drained = end_load();
        Port::release();
    }
    engined_console = 0;
    (void)Serial::init(clock, 115200);
    // A SILENCE BEFORE THE REPORT, the script's contract: it reads until
    // the wire has been quiet, and whatever it still had in flight lands
    // in the plain console's ring - thrown away here, it is no letter.
    brio::spin_us<Ruler>(500'000);
    uint8_t junk = 0;
    while (Serial::read_byte(junk)) {
    }
    Serial::clear_errors();
    return leg;
}

void tu_stress() {
    print(serial, "  this letter needs brio stress on the other end of the console:", crlf,
          "  brio stress --letters u --board <board>", crlf);
    Block::init();
    Dma<1>::init();
    constexpr uint32_t rungs[] = {115200, 460800, 921600};
    constexpr uint32_t window_ms = 1500;
    bool all_whole = true;
    bool all_fed = true;
    for (const uint32_t baud : rungs) {
        const SinkLeg leg = sink_leg<StressSerial>(baud, window_ms);
        print(serial, "  sink at ", baud, ": ", leg.in, " byte(s) in, ", leg.gaps, " gap(s) of ",
              leg.lost, " lost in all, ", leg.bad, " bad, the first gap at byte ", leg.first_gap,
              "; ", leg.looks, " look(s), laps missed ", leg.rx_overruns, ", ORE ",
              leg.hw_overruns, ", line errors ", leg.line_errors, ", faults ", leg.faults, crlf);
        // FED means the host's stream exercised what the letter judges: at
        // least two laps of the receive ring, so the circular stream wrapped
        // under the consumer twice. How much more the host sends is the
        // bridge's carriage, which no document here states (printed above).
        if (!leg.up || leg.in < sink_fed_floor) {
            all_fed = false;
        }
        if (leg.gaps != 0u || leg.bad != 0u || leg.first_gap != 0u || leg.rx_overruns != 0u ||
            leg.hw_overruns != 0u || leg.line_errors != 0u || leg.faults != 0u) {
            all_whole = false;
        }
    }
    bench.verdict("the host fed every rung, two laps of the receive ring at least (brio "
                  "stress on the other end)", all_fed);
    bench.verdict("and every byte it sent arrived, in order, at every rung: none lost "
                  "between laps, no lap missed, no overrun in silicon",
                  all_whole);
}

// ---- p  brio stress: the console's ring beside four copies on DMA2 (OUTSIDE z) -----
//
// Letter u's sink, at 115200 and at the bridge's 921600, with four copies
// kept busy on DMA2 the whole window: at their own level (low, the copy
// engine's) and at very_high. The console's ring arms at its default
// level. Where the console is USART1 (the F429 and the F411) the ring is
// DMA2's stream 2 and shares the arbiter with the copies; where it is
// USART2 or USART3 (the F446, the F469) it is DMA1's, and the copies reach
// it only through the bus matrix. Every byte the host sent is judged.
//
//   brio stress --letters p --board <board>

void tp_ring_beside_copies() {
    print(serial, "  this letter needs brio stress on the other end of the console:", crlf,
          "  brio stress --letters p --board <board>", crlf);
    for (uint32_t k = 0; k < 4u; ++k) {
        for (uint32_t i = 0; i < 1024u; ++i) {
            load_src[k][i] = (i ^ k) * 2246822519u;
        }
    }
    Block::init();
    Dma<1>::init();
    constexpr uint32_t rungs[] = {115200, 921600};
    constexpr uint32_t window_ms = 1500;
    static constexpr DmaPriority levels[] = {DmaPriority::low, DmaPriority::very_high};
    bool all_whole = true;
    bool all_fed = true;
    bool all_loaded = true;
    for (const uint32_t baud : rungs) {
        for (const DmaPriority level : levels) {
            arm_load(level);
            load_copies = 4;
            const SinkLeg leg = sink_leg<StressSerial>(baud, window_ms);
            print(serial, "  sink at ", baud, " beside four copies at ",
                  level == DmaPriority::low ? "low" : "very_high", " (", load_blocks,
                  " blocks of 4 KB, ", load_idle_ms, " ms with no restart",
                  leg.load_drained ? "" : ", a copy that never finished", "): ", leg.in, " byte(s) in, ", leg.gaps, " gap(s) of ",
                  leg.lost, " lost, ", leg.bad, " bad; laps missed ", leg.rx_overruns,
                  ", ORE ", leg.hw_overruns, ", line errors ", leg.line_errors, ", faults ",
                  leg.faults, crlf);
            if (!leg.up || leg.in < sink_fed_floor) {
                all_fed = false;
            }
            // The whole window: a restart in every millisecond of it (the
            // bound beside load_idle_ms), and every copy done at its end.
            if (load_blocks == 0u || load_idle_ms != 0u || !leg.load_drained) {
                all_loaded = false;
            }
            if (leg.gaps != 0u || leg.bad != 0u || leg.first_gap != 0u ||
                leg.rx_overruns != 0u || leg.hw_overruns != 0u || leg.line_errors != 0u ||
                leg.faults != 0u) {
                all_whole = false;
            }
        }
    }
    bench.verdict("the host fed every leg, two laps of the receive ring at least (brio "
                  "stress on the other end)", all_fed);
    bench.verdict("the four copies ran the whole window, block after block", all_loaded);
    bench.verdict("THE RING AT ITS DEFAULT LEVEL LOSES NOTHING beside four copies on DMA2, at "
                  "their own level and at very_high: every byte in order, no overrun",
                  all_whole);
}

// ---- r  a released requester (the release contract, no wire) -----------------------
//
// docs/design/dma.md's release contract: a transport's release() gates
// its clock and pulses no reset, its init() starts from the reset line.
// Under one owner a stream, the only stream a request held across a
// release can reach is its own owner's, on its own cell, when that owner
// is initialized again - so the letter measures exactly that, with no
// wire: a requester brought up with its request standing and no stream
// listening, released one of five ways, then a stream on the requester's
// OWN CELL - four items between memory and the requester's own register,
// the direction its owner uses - enabled for 12 us. Every item it
// moves before its owner runs a block is a request that outlived the
// release. Where the requester's clock was gated it is opened again
// afterwards, no reset, and the count read once more.
//
//   A  THE CONTRACT: released as the transports release - block disabled,
//      the DMA enable LEFT SET, clock gated, no reset - then init()'s
//      first step, the clock opened and the reset pulsed, before the
//      stream; then the owner brought up again runs the stream's block
//   B  the DMA enable cleared, block disabled, clock gated (no reset)
//   C  THE CONTROL: as A with the reset at init removed - the DMA enable
//      left set, clock gated, no reset; the stream enabled under the gate,
//      then the clock opened
//   D  the DMA enable cleared, block disabled, clock left on (no reset)
//   E  nothing released - the request is live (the detector's control)
//
// The requesters, none of them with a pad: USART6's transmit (TXE behind
// DMAT), SPI1's transmit (TXE behind TXDMAEN, a host under software
// select), TIM1's update (one UG behind UDE, the counter never started)
// and ADC1's end of conversion (one software-started conversion behind
// CR2.DMA). The ADC is the one whose reset line is shared - one line
// resets every converter and the common block (RM0090 6.3.9, "common to
// all ADCs") - so its init() clears CR2 and CR1 with the clock on instead
// of a pulse, and A takes that for it; F is its release() itself, CR2
// cleared with the clock on and gated.
//
// MEASURED on the STM32F446RE: a cleared DMA enable withdraws a raised
// request, the clock on or gated, but a gated clock does NOT - with the
// enable left set the stream on the requester's cell takes an item while
// the requester's clock is still gated, and more when it returns (C). The
// reset at init takes it away (A).

enum class Release : uint8_t { contract, enable_cleared_gated, enable_set_gated,
                               enable_cleared_clocked, live, driver };

struct Handover {
    uint16_t moved = 0;           ///< items the stream moved before its owner ran a block
    uint16_t moved_ungated = 0;   ///< and after the clock was opened again (B, C, F)
    uint16_t block = 0;           ///< A: items the stream moved once the owner ran its block
};

constexpr DmaPlacement u6_cell = usart_dma_placements(6, true).at[0];
constexpr DmaPlacement spi1_cell = spi_dma_placements(1, true).at[0];
constexpr DmaPlacement adc1_cell = adc_dma_placements(1).at[0];
/// TIM1_UP's cell, the same in the three tables (RM0090 table 44, RM0390
/// table 29, RM0383 table 28): the timers' rows are not in the reserve.
constexpr DmaPlacement tim1_up_cell{2, 5, 6};
static_assert(u6_cell.controller == 2u && spi1_cell.controller == 2u &&
                  adc1_cell.controller == 2u,
              "the four cells below are DMA2's streams");
static_assert(u6_cell.stream != spi1_cell.stream && u6_cell.stream != adc1_cell.stream &&
                  u6_cell.stream != tim1_up_cell.stream &&
                  spi1_cell.stream != adc1_cell.stream &&
                  spi1_cell.stream != tim1_up_cell.stream &&
                  adc1_cell.stream != tim1_up_cell.stream,
              "four requesters, four streams");
static_assert(adc1_cell.stream == 0u && spi1_cell.stream == 3u && tim1_up_cell.stream == 5u &&
                  u6_cell.stream == 6u,
              "the four cells are on the streams this suite claims by hand (Hand, above)");

alignas(4) volatile uint16_t handover_items[4];

/// How long the detector's stream is left enabled: 12 us, 2160 core cycles
/// at 180 MHz and 1200 at 100 MHz. A request standing at the enable is
/// served within a few bus cycles; what moves after that is paced by the
/// requester (a USART frame is 87 us at the divisor below).
constexpr uint32_t detector_us = 12;

/// The detector: a stream on the requester's own `cell`, four items of
/// `width` between memory and the requester's register `data`, given
/// detector_us.
template <uint8_t s>
uint16_t incoming(uint8_t channel, volatile void* data, DmaDirection direction, DmaWidth width) {
    using In = DmaStream<2, s>;
    for (auto& v : handover_items) {
        v = 0;
    }
    In::stop();
    In::clear(DmaFlag::all);
    DmaTransfer t{};
    t.peripheral = data;
    t.memory = handover_items;
    t.count = 4;
    t.config.channel = channel;
    t.config.direction = direction;
    t.config.memory_increment = true;
    t.config.peripheral_width = width;
    t.config.memory_width = width;
    (void)In::load(t);
    brio::spin_us<Ruler>(detector_us);
    return static_cast<uint16_t>(4u - In::count());
}
template <uint8_t s>
uint16_t incoming_moved() {
    return static_cast<uint16_t>(4u - DmaStream<2, s>::count());
}
template <uint8_t s>
void incoming_stop() {
    DmaStream<2, s>::stop();
    DmaStream<2, s>::clear(DmaFlag::all);
}

bool gated(Release how) {
    return how == Release::enable_cleared_gated || how == Release::enable_set_gated ||
           how == Release::driver;
}

Handover usart6_handover(Release how) {
    using U = Usart<6>;
    U::bus_clock(true);
    U::reset();
    (void)U::configure(UartFormat{}, 781);
    U::dma_transmit(true);
    U::transmitter(true);
    U::enable(true);
    brio::spin_us<Ruler>(100);
    switch (how) {
        case Release::contract:
            U::enable(false);   // DMAT left set, as Uart::release() leaves it
            U::bus_clock(false);
            U::bus_clock(true);   // init()'s first step: the clock, then the reset
            U::reset();
            break;
        case Release::driver:
            U::enable(false);
            U::reset();
            U::bus_clock(false);
            break;
        case Release::enable_cleared_gated:
            U::enable(false);
            U::dma_transmit(false);
            U::bus_clock(false);
            break;
        case Release::enable_set_gated:
            U::enable(false);
            U::bus_clock(false);
            break;
        case Release::enable_cleared_clocked:
            U::enable(false);
            U::dma_transmit(false);
            break;
        case Release::live:
            break;
    }
    Handover h{};
    h.moved = incoming<u6_cell.stream>(u6_cell.channel, U::data_address(),
                                       DmaDirection::memory_to_peripheral, DmaWidth::byte);
    if (gated(how)) {
        U::bus_clock(true);
        brio::spin_us<Ruler>(detector_us);
    }
    h.moved_ungated = incoming_moved<u6_cell.stream>();
    if (how == Release::contract) {
        // The owner up again, its block on the stream: four frames at the
        // divisor's pace, a millisecond and some.
        (void)U::configure(UartFormat{}, 781);
        U::dma_transmit(true);
        U::transmitter(true);
        U::enable(true);
        brio::spin_us<Ruler>(4'000);
        h.block = incoming_moved<u6_cell.stream>();
    }
    incoming_stop<u6_cell.stream>();
    U::bus_clock(true);
    U::enable(false);
    U::reset();
    U::bus_clock(false);
    return h;
}

Handover spi1_handover(Release how) {
    using S1 = Spi<1>;
    S1::bus_clock(true);
    S1::reset();
    (void)S1::configure(SpiConfig{.dma_transmit = true});
    S1::enable();
    brio::spin_us<Ruler>(100);
    switch (how) {
        case Release::contract:
            (void)S1::disable();   // TXDMAEN left set, as SpiHost::release() leaves it
            S1::bus_clock(false);
            S1::bus_clock(true);   // init()'s first step: the clock, then the reset
            S1::reset();
            break;
        case Release::driver:
            (void)S1::disable();
            S1::reset();
            S1::bus_clock(false);
            break;
        case Release::enable_cleared_gated:
            (void)S1::disable();
            S1::dma_transmit(false);
            S1::bus_clock(false);
            break;
        case Release::enable_set_gated:
            (void)S1::disable();
            S1::bus_clock(false);
            break;
        case Release::enable_cleared_clocked:
            (void)S1::disable();
            S1::dma_transmit(false);
            break;
        case Release::live:
            break;
    }
    Handover h{};
    h.moved = incoming<spi1_cell.stream>(spi1_cell.channel, S1::data_address(),
                                         DmaDirection::memory_to_peripheral, DmaWidth::byte);
    if (gated(how)) {
        S1::bus_clock(true);
        brio::spin_us<Ruler>(detector_us);
    }
    h.moved_ungated = incoming_moved<spi1_cell.stream>();
    if (how == Release::contract) {
        // The owner up again, its block on the stream: four frames clocked
        // into nobody at the reset rate.
        (void)S1::configure(SpiConfig{.dma_transmit = true});
        S1::enable();
        brio::spin_us<Ruler>(100);
        h.block = incoming_moved<spi1_cell.stream>();
    }
    incoming_stop<spi1_cell.stream>();
    S1::bus_clock(true);
    (void)S1::disable();
    S1::reset();
    S1::bus_clock(false);
    return h;
}

/// TIM1's update request: UDE and one software update, the counter never
/// started - one request raised, none after it. The detector writes
/// zeros through TIMx_DMAR, which with DCR at its reset value lands in CR1:
/// the counter stays stopped.
Handover tim1_handover(Release how) {
    using T1 = Tim<1>;
    T1::init();
    (void)T1::configure(TimConfig{.prescaler = 0, .period = 0xFFFFu});
    T1::interrupts(T1::update_dma, true);
    T1::update();
    brio::spin_us<Ruler>(1);
    switch (how) {
        case Release::contract:
            T1::bus_clock(false);   // UDE left set: the worst case, staged by hand
            T1::init();             // init(): the clock, then the reset
            break;
        case Release::driver:
            T1::release();
            break;
        case Release::enable_cleared_gated:
            T1::interrupts(T1::update_dma, false);
            T1::bus_clock(false);
            break;
        case Release::enable_set_gated:
            T1::bus_clock(false);
            break;
        case Release::enable_cleared_clocked:
            T1::interrupts(T1::update_dma, false);
            break;
        case Release::live:
            break;
    }
    Handover h{};
    h.moved = incoming<tim1_up_cell.stream>(tim1_up_cell.channel, T1::dmar_address(),
                                            DmaDirection::memory_to_peripheral, DmaWidth::half);
    if (gated(how)) {
        T1::bus_clock(true);
        brio::spin_us<Ruler>(detector_us);
    }
    h.moved_ungated = incoming_moved<tim1_up_cell.stream>();
    if (how == Release::contract) {
        // The owner up again, one update behind UDE: one item.
        (void)T1::configure(TimConfig{.prescaler = 0, .period = 0xFFFFu});
        T1::interrupts(T1::update_dma, true);
        T1::update();
        brio::spin_us<Ruler>(detector_us);
        h.block = incoming_moved<tim1_up_cell.stream>();
    }
    incoming_stop<tim1_up_cell.stream>();
    T1::bus_clock(true);
    T1::release();
    return h;
}

/// ADC1's request: one software-started conversion behind CR2.DMA (DDS
/// clear: no request after the stream's last item, and none was served).
/// The detector reads DR into memory, a half-word an item.
Handover adc1_handover(Release how) {
    using A1 = Adc<1>;
    AdcCommon::reset();
    (void)A1::init(clock, AdcConfig{.dma = true});
    A1::start();
    brio::spin_us<Ruler>(10);   // one conversion and then some
    switch (how) {
        case Release::contract:
            A1::bus_clock(false);                // CR2.DMA left set: the worst case
            (void)A1::init(clock, AdcConfig{});  // init(): the clock, CR2 and CR1 cleared
            break;
        case Release::driver:
            A1::release();
            break;
        case Release::enable_cleared_gated:
            (void)A1::configure(AdcConfig{});
            A1::bus_clock(false);
            break;
        case Release::enable_set_gated:
            A1::bus_clock(false);
            break;
        case Release::enable_cleared_clocked:
            (void)A1::configure(AdcConfig{});
            break;
        case Release::live:
            break;
    }
    Handover h{};
    h.moved = incoming<adc1_cell.stream>(adc1_cell.channel, A1::data_address(),
                                         DmaDirection::peripheral_to_memory, DmaWidth::half);
    if (gated(how)) {
        A1::bus_clock(true);
        brio::spin_us<Ruler>(detector_us);
    }
    h.moved_ungated = incoming_moved<adc1_cell.stream>();
    if (how == Release::contract) {
        // The owner up again, one conversion behind CR2.DMA: one item.
        (void)A1::configure(AdcConfig{.dma = true});
        A1::start();
        brio::spin_us<Ruler>(10);
        h.block = incoming_moved<adc1_cell.stream>();
    }
    incoming_stop<adc1_cell.stream>();
    A1::bus_clock(true);
    A1::release();
    AdcCommon::reset();
    return h;
}

void tr_released_requester() {
    Block::init();
    const char* names[6] = {"A contract (init resets)  ", "B enable cleared, gated   ",
                            "C enable set, no reset    ", "D enable cleared, clocked ",
                            "E live (control)          ", "F reset; ADC release()    "};
    Handover u[6];
    Handover sp[6];
    Handover t[6];
    Handover ad[6];
    for (uint8_t i = 0; i < 6u; ++i) {
        u[i] = usart6_handover(static_cast<Release>(i));
        sp[i] = spi1_handover(static_cast<Release>(i));
        t[i] = tim1_handover(static_cast<Release>(i));
        ad[i] = adc1_handover(static_cast<Release>(i));
    }
    for (uint8_t i = 0; i < 6u; ++i) {
        print(serial, "  ", names[i], ": USART6_TX ", u[i].moved, "/", u[i].moved_ungated,
              "  SPI1_TX ", sp[i].moved, "/", sp[i].moved_ungated, "  TIM1_UP ", t[i].moved,
              "/", t[i].moved_ungated, "  ADC1 ", ad[i].moved, "/", ad[i].moved_ungated,
              "  (items moved of 4 / after the clock reopened)", crlf);
    }
    print(serial, "  A, the owner's block after its init(): USART6_TX ", u[0].block, "  SPI1_TX ", sp[0].block,
          "  TIM1_UP ", t[0].block, "  ADC1 ", ad[0].block, "  (of 4, 4, 1, 1)", crlf);
    bench.verdict("THE DETECTOR'S CONTROL: a live request moves the stream's items on all four "
                  "requesters - the detector sees a request",
                  u[4].moved >= 1u && sp[4].moved >= 1u && t[4].moved >= 1u &&
                      ad[4].moved >= 1u);
    bench.verdict("THE CONTROL OF THE CONTRACT: A GATED CLOCK DOES NOT WITHDRAW A RAISED REQUEST - "
                  "with the DMA enable left set and no reset, the stream on the owner's own cell "
                  "moved an item WHILE the requester's clock was gated, on all four (C)",
                  u[2].moved >= 1u && sp[2].moved >= 1u && t[2].moved >= 1u &&
                      ad[2].moved >= 1u);
    bench.verdict("A CLEARED DMA ENABLE DOES: gated or clocked, nothing reached the stream, "
                  "nor when the clock returned (B, D)",
                  u[1].moved == 0u && sp[1].moved == 0u && t[1].moved == 0u &&
                      ad[1].moved == 0u && u[1].moved_ungated == 0u &&
                      sp[1].moved_ungated == 0u && t[1].moved_ungated == 0u &&
                      ad[1].moved_ungated == 0u && u[3].moved == 0u && sp[3].moved == 0u &&
                      t[3].moved == 0u && ad[3].moved == 0u);
    bench.verdict("THE CONTRACT: released with the DMA enable left set and the clock gated, then "
                  "initialized from the reset line (the ADC: CR2 and CR1 cleared with the clock "
                  "on), the stream on the owner's own cell moves nothing before the owner runs its "
                  "block - and the block moves exactly its items, four frames, one update, one "
                  "conversion (A)",
                  u[0].moved == 0u && sp[0].moved == 0u && t[0].moved == 0u &&
                      ad[0].moved == 0u && u[0].moved_ungated == 0u &&
                      sp[0].moved_ungated == 0u && t[0].moved_ungated == 0u &&
                      ad[0].moved_ungated == 0u && u[0].block == 4u && sp[0].block == 4u &&
                      t[0].block == 1u && ad[0].block == 1u);
    bench.verdict("THE ADC's OWN RELEASE LEAVES NOTHING without the shared reset: CR2 "
                  "cleared with the clock on, then the gate - nothing moved, nothing when the "
                  "clock returns (F)",
                  ad[5].moved == 0u && ad[5].moved_ungated == 0u);
}

#if defined(STM32F411xE)
// ---- q  ES0287 2.2.11: DMA2 writing a GPIO register beside an APB2 peripheral ------
//
// The erratum: "When the DMA2 is managing concurrent requests of AHB and APB2
// peripherals, the transfer on the AHB can be performed several times", a
// GPIO register written in memory-to-peripheral mode through DMA2's AHB
// PERIPHERAL port among the impacted ones; the workaround writes the GPIO
// through the MEMORY port instead (the stream turned round: peripheral-to-
// memory, SxPAR the SRAM table read through the peripheral port with PINC,
// SxM0AR the GPIO register written through the memory port, AN4031). This
// part's driver states it as a caller obligation; this letter measures it.
//
// THE STAGE, no wire: TIM1's update request (DMA2 stream 5 channel 6, the
// cell letter r stages it on) paces a stream writing PB0's BSRR from a table
// that alternates the set and the reset of the pin - every write an edge -
// one write every 10 us (TIM1 at 1 MHz, ARR 9), 2000 writes a run; beside it
// SPI1, enabled at PCLK2/2 with TXDMAEN, fed by a circular stream on DMA2
// stream 3 channel 3 (letter r's SPI1 cell): an APB2 request every frame, 16
// core cycles. PB0's own EXTI line counts its edges (an output pad feeds its
// input stage, RM0383 8.3.10), 10 us apart against a handler of well under a
// microsecond. A write performed twice in place is invisible on a set/reset
// pair; one performed again AFTER the next would put back the level the next
// one changed, two edges more than the table's. So: 2000 edges is the
// table's own count; more is the erratum's corruption, seen.
//
// What is judged: the workaround's run and the runs with no APB2 load show
// exactly 2000 edges, ten runs each (a count that must not move). How often
// the peripheral port beside the load shows more is printed - the erratum
// says "in some specific cases", and these runs establish this board's rate.

using GpioWriter = DmaStream<2, 5>;
using SpiLoad = DmaStream<2, 3>;
static_assert(spi1_cell.stream == 3u, "letter q feeds SPI1 on letter r's cell, stream 3");
using EdgePad = Pin<'B', 0>;
using EdgeWatch = ExtInt<EdgePad>;
volatile uint32_t pad_edges = 0;
constexpr uint16_t gpio_writes = 2000;
alignas(4) uint32_t bsrr_table[gpio_writes];
alignas(4) uint8_t spi_feed[64];

struct GpioRun {
    bool done = false;
    uint32_t edges = 0;
    bool low_at_end = false;
};

GpioRun gpio_run(bool memory_port, bool load) {
    using S1 = Spi<1>;
    using T1 = Tim<1>;
    GpioRun g{};
    EdgePad::output(false);
    pad_edges = 0;
    (void)EdgeWatch::select();
    (void)EdgeWatch::configure(ExtiSense::both);
    (void)EdgeWatch::clear();
    (void)EdgeWatch::arm(true);
    Nvic::enable(EdgeWatch::irq());
    if (load) {
        S1::bus_clock(true);
        S1::reset();
        (void)S1::configure(SpiConfig{.clock = SpiClock::div2, .dma_transmit = true});
        DmaTransfer f{};
        f.peripheral = S1::data_address();
        f.memory = spi_feed;
        f.count = sizeof spi_feed;
        f.config = DmaStreamConfig{.channel = spi1_cell.channel,
                                   .direction = DmaDirection::memory_to_peripheral,
                                   .circular = true,
                                   .memory_increment = true};
        (void)SpiLoad::load(f);
        S1::enable();
    }
    T1::init();
    (void)T1::configure(TimConfig{.prescaler = static_cast<uint16_t>(T1::clock_hz(clock) / 1'000'000u - 1u),
                                  .period = 9});
    T1::interrupts(T1::update_dma, true);
    DmaTransfer w{};
    w.count = gpio_writes;
    if (memory_port) {
        w.peripheral = bsrr_table;
        w.memory = &GPIOB->BSRR;
        w.config = DmaStreamConfig{.channel = 6,
                                   .direction = DmaDirection::peripheral_to_memory,
                                   .peripheral_increment = true,
                                   .memory_increment = false,
                                   .peripheral_width = DmaWidth::word,
                                   .memory_width = DmaWidth::word};
    } else {
        w.peripheral = &GPIOB->BSRR;
        w.memory = bsrr_table;
        w.config = DmaStreamConfig{.channel = 6,
                                   .direction = DmaDirection::memory_to_peripheral,
                                   .memory_increment = true,
                                   .peripheral_width = DmaWidth::word,
                                   .memory_width = DmaWidth::word};
    }
    const bool started = GpioWriter::load(w);
    T1::enable(true);
    // 2000 writes 10 us apart: 20 ms; 100 ms is a time-out only.
    g.done = started && brio::wait_until<Ruler>([] { return GpioWriter::flag(DmaFlag::complete); }, 100'000);
    T1::release();
    GpioWriter::stop();
    if (load) {
        SpiLoad::stop();
        (void)S1::disable();
        S1::reset();
        S1::bus_clock(false);
    }
    brio::spin_us<Ruler>(50);   // an edge in flight to the EXTI counted
    (void)EdgeWatch::arm(false);
    Nvic::disable(EdgeWatch::irq());
    (void)EdgeWatch::clear();
    g.edges = pad_edges;
    g.low_at_end = !EdgePad::read();
    EdgePad::release();
    return g;
}

void tq_gpio_erratum() {
    Block::init();
    for (uint16_t i = 0; i < gpio_writes; ++i) {
        bsrr_table[i] = (i % 2u) == 0u ? (1UL << 0) : (1UL << 16);   // set PB0, then reset it
    }
    for (uint8_t i = 0; i < sizeof spi_feed; ++i) {
        spi_feed[i] = static_cast<uint8_t>(0xA5u ^ i);
    }
    struct Mode {
        bool memory_port;
        bool load;
        const char* name;
    };
    constexpr Mode modes[] = {
        {false, false, "peripheral port, no APB2 load"},
        {true, true, "memory port (the workaround), SPI1 beside it"},
        {false, true, "peripheral port, SPI1 beside it"},
    };
    bool controls_exact = true;
    for (const Mode& m : modes) {
        uint8_t exact = 0;
        uint8_t more = 0;
        uint8_t fewer = 0;
        uint8_t done = 0;
        uint32_t worst = gpio_writes;
        for (uint8_t k = 0; k < 10u; ++k) {
            const GpioRun g = gpio_run(m.memory_port, m.load);
            done = static_cast<uint8_t>(done + (g.done && g.low_at_end ? 1u : 0u));
            if (g.edges == gpio_writes) {
                ++exact;
            } else if (g.edges > gpio_writes) {
                ++more;
            } else {
                ++fewer;
            }
            if (g.edges != gpio_writes && (worst == gpio_writes || g.edges > worst)) {
                worst = g.edges;
            }
        }
        print(serial, "  ", m.name, ": ", done, " of 10 ran out their 2000 writes with the pad low at the end; ",
              exact, " exact, ", more, " with MORE edges, ", fewer, " with fewer (the farthest ", worst, ")", crlf);
        if (!(m.load && !m.memory_port)) {
            controls_exact = controls_exact && done == 10u && exact == 10u;
        }
    }
    bench.verdict("THE CONTROLS: with no APB2 load, and through the memory port (ES0287 2.2.11's workaround) beside "
                  "SPI1's stream, every run shows exactly the table's 2000 edges on PB0",
                  controls_exact);
}

}   // namespace

extern "C" void EXTI0_IRQHandler() {
    if (EdgeWatch::pending()) {
        (void)EdgeWatch::clear();
        pad_edges = pad_edges + 1u;
    }
}

namespace {
#endif

// ---- the menu -----------------------------------------------------------------------

void banner() {
    print(serial, crlf, "test_stm32f4_dma - the DMA controllers", crlf);
    bench.menu();
}

}   // namespace

// The console's own two streams are the only ones this suite ever arms an
// interrupt on: the engines do it in their arm(), and the vector is one
// stream's alone on this family.
namespace {
/// One body for both stream vectors: whichever engined transport owns
/// the port answers for its own streams, and nobody answers while the
/// plain interrupt-driven console has it.
[[gnu::always_inline]] inline void serve_engined() {
    bool edge = false;
    if (engined_console == 1u) {
        edge = DmaSerial::dma_isr();
    } else if (engined_console == 2u) {
        edge = LoopSerial::dma_isr();
    } else if (engined_console == 3u) {
        edge = StressSerial::dma_isr();
    }
    if (edge) {
        engined_edges = engined_edges + 1u;
    }
}
/// The USART's vector: the plain console's, or the engined transport's -
/// whose idle-line and first-frame edges live here.
[[gnu::always_inline]] inline void serve_usart() {
    bool edge = false;
    if (engined_console == 0u) {
        (void)Serial::isr();
    } else if (engined_console == 1u) {
        edge = DmaSerial::isr();
    } else if (engined_console == 2u) {
        edge = LoopSerial::isr();
    } else if (engined_console == 3u) {
        edge = StressSerial::isr();
    }
    if (edge) {
        engined_edges = engined_edges + 1u;
    }
}
}   // namespace

#if defined(STM32F446xx)
extern "C" void DMA1_Stream6_IRQHandler() { serve_engined(); }
extern "C" void DMA1_Stream5_IRQHandler() { serve_engined(); }
extern "C" void USART2_IRQHandler() { serve_usart(); }
#elif defined(STM32F469xx)
extern "C" void DMA1_Stream3_IRQHandler() { serve_engined(); }
extern "C" void DMA1_Stream1_IRQHandler() { serve_engined(); }
extern "C" void USART3_IRQHandler() { serve_usart(); }
#else
extern "C" void DMA2_Stream7_IRQHandler() { serve_engined(); }
extern "C" void DMA2_Stream2_IRQHandler() { serve_engined(); }
extern "C" void USART1_IRQHandler() { serve_usart(); }
#endif

extern "C" void SysTick_Handler() { brio::Ticker::tick(); }

int main() {
    // What the silicon held before a line of this program ran. The two
    // gates are read out of the RCC, so reading them does not open them;
    // a stream's own registers need the clock, so DMA2's is opened for
    // the reading and the reset values are what it finds.
    boot.gate1 = brio::Dma<1>::bus_clock();
    boot.gate2 = brio::Dma<2>::bus_clock();
    brio::Dma<1>::bus_clock(true);
    brio::Dma<2>::bus_clock(true);
    boot.lisr1 = brio::Dma<1>::low_flags();
    boot.hisr1 = brio::Dma<1>::high_flags();
    boot.lisr2 = brio::Dma<2>::low_flags();
    boot.hisr2 = brio::Dma<2>::high_flags();
    boot.cr = Work::control();
    boot.fcr = Work::fifo_control();
    boot.ndtr = Work::count();

    const bool clock_ok = SysClock::init();
    (void)brio::CycleCounter::init();   // every Cortex-M4F here implements CYCCNT (DWT_CTRL.NOCYCCNT reads 0)
    const bool serial_ok = Serial::init(clock, 115200);
    const bool tick_ok = brio::Ticker::init(clock);
    brio::enable_interrupts();

    bool registered = true;
    const auto add = [&registered](char key, const char* title, void (*fn)(), bool in_all = true) {
        registered = bench.letter(key, title, fn, in_all) && registered;
    };
    add('a', "the two controllers and their sixteen vectors", ta_block);
    add('b', "a memory-to-memory block, byte-exact", tb_memory_to_memory);
    add('c', "what the driver refuses", tc_refusals);
    add('d', "the FIFO, table 49 cell by cell", td_fifo);
    add('e', "the throughput ladder", te_throughput);
    add('f', "the counting and alignment rules", tf_counting);
    add('g', "circular mode on the console's transmitter", tg_circular);
    add('h', "the double buffer", th_double_buffer);
    add('i', "the abort and the resume", ti_abort);
    add('j', "a transfer error", tj_transfer_error);
    add('k', "priority arbitration between two streams", tk_priority);
    add('l', "the console through the DMA engines", tl_engines);
    add('m', "the circular receive, on the transmitter's own echo", tm_receive);
    add('n', "the circular receive's two edges: a lap missed, the drain",
                 tn_receive_edges);
    add('o', "the receive ring's vector held past a lap", to_held_lap);
    add('t', "the receive ring bound again after a transfer error", tt_restart_after_error);
    add('w', "the read-back wedge swept: the load's distance from the EN store, alone and beside a rival",
        tw_wedge_sweep, false);
#if defined(STM32F411xE)
    add('q', "ES0287 2.2.11: DMA2 writing PB0's BSRR beside SPI1, both ports", tq_gpio_erratum);
#endif
    add('s', "the copy engine at every width and misalignment, and abandon()",
                 ts_copy_widths);
    add('r', "a released requester: what its own stream sees after init(), and the control",
                 tr_released_requester);
    add('u', "brio stress: the host's stream into the receive engine", tu_stress,
                 false);
    add('p', "brio stress: the console's ring beside four copies on DMA2",
                 tp_ring_beside_copies, false);

    if (serial_ok) {
        brio::print(serial, brio::crlf, "boot: clk=", clock_ok ? "PLL" : "FAILED", " tick=",
                    tick_ok ? "SysTick" : "FAILED", registered ? "" : " A LETTER WAS REFUSED AT REGISTRATION",
                    brio::crlf);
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
