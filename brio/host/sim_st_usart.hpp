/*
 * sim_st_usart.hpp
 *
 * ST's USART made of RAM, and the chip traits over it: what
 * brio/st_usart/usart.hpp asks of a family (`StUsartChip`), answered by
 * no family at all. `SimStUsart` is the traits type (a struct of types,
 * constants and static functions the IP templates read) that the STM32G0
 * supplies for its silicon in stm32g0/usart.hpp; here it stands over four
 * register blocks that are plain memory, so the IP's resources and task
 * run in a host test with no chip anywhere (docs/st_usart/README.md, "The
 * proof that it knows no chip"; docs/host/README.md).
 *
 * The smallest use, as test/test_st_usart spells it: the templates named
 * over SimStUsart with a clock of the test's choosing, the bench put back
 * to power-on before each case, the core played by the test - the handler
 * run while the line is raised - and the wire a verb the test calls:
 *
 *     using Clock = SimStUsartClock<64'000'000>;
 *     constexpr SimStUsartPins pins{.tx = {1}, .rx = {2}};
 *     using Port = UartTask<StUsart<SimStUsart, 1>, pins>;
 *
 *     SimStUsart::reset_all();
 *     HostPlatform::reset();
 *     Port::init(Clock{}, 115200);
 *     (void)Port::write_byte(0x55);
 *     while (SimStUsart::line_raised(0)) { (void)Port::isr(); }
 *     const auto b = SimStUsart::shift(0);   // the wire takes the oldest entry
 *
 * Contexts: a single-threaded test is every party at once - the program,
 * the core that takes an interrupt (calling isr() while line_raised()
 * says so), and the far end of the wire (shift(), receive(), raise()).
 * Nothing waits and nothing runs by itself: no time passes unless the
 * test makes it. The traits' Guard and Platform are HostPlatform's
 * (brio/host/platform.hpp), whose critical section only counts.
 *
 * The instances, chosen to exercise every row of the implementation
 * table the IP refuses on: USART1 full (the FIFO, every mode), USART2
 * basic as the STM32G0 has it (no FIFO, no prescaler, no multiplexer, no
 * wake, synchronous mode alone), USART3 basic as the STM32H5 has it (the
 * FIFO and every mode but synchronous and smartcard), LPUART1 low-power.
 *
 * What it models. The register map is the IP's, at its offsets. The two
 * FIFOs are modelled as deep as CR1.FIFOEN makes them - eight entries,
 * or the one data register without it: a write of TDR is an entry (one
 * into a full FIFO is counted as the byte the silicon would lose), the
 * wire is a verb the test calls (`shift(i)` takes the oldest entry, and
 * TC rises when it takes the last), a frame landing (`receive(i, byte,
 * errors)`) is an entry with its FE, NE and PE beside it (33.5.4: the
 * FIFO stores them per entry), and its flags show in ISR when it reaches
 * the head - where an ICR write clears them, as on silicon - and a frame
 * landing on a full FIFO is lost and raises ORE. ISR's FIFO conditions
 * (RXNE/RXFNE, TXE/TXFNF, TXFE, RXFF, RXFT, TXFT at CR3's codes) are
 * computed from the entries at every read; the sticky flags clear only
 * through ICR (ORE above all: the storm a handler that leaves it
 * standing would run); RQR's two flushes act. The line is the OR of every
 * enabled cause, so a handler that leaves one standing runs again at
 * once. IDLE, RTOF and WUF need time and are raised by hand (`raise()`).
 * No shifter, no baud rate: a byte leaves when the wire takes it.
 *
 * What it records, beside the registers: the order of the acts of a
 * bring-up - each pad's claim and how it was handed over, and when UE
 * rose - so a test can assert the order the IP's init() promises (the
 * pads before the enable, 33.5.5's idle frame); and every write of a
 * UE-protected field while UE stood (`protected_writes`), which the IP's
 * enable rule says never happens and which no bench can see.
 */

#pragma once

#include <stddef.h>
#include <stdint.h>

#include <optional>

#include "host/platform.hpp"
#include "st_usart/lpuart.hpp"

namespace brio {

/// A register whose read or write acts, one word at its offset: `last`
/// keeps the last word written. The acts are the chip's (defined below
/// it, which owns the state); `Role` says which register this is.
enum class SimStUsartRole : uint8_t { cr1, cr2, cr3, brr, presc, rqr, isr, icr, rdr, tdr };

template <SimStUsartRole role>
struct SimStUsartWord {
    volatile uint32_t last;
    SimStUsartWord& operator=(uint32_t v);
    operator uint32_t() const;
};

/// The block's register map as plain memory, the names and the offsets
/// every family's device description spells the same way.
struct SimStUsartRegs {
    SimStUsartWord<SimStUsartRole::cr1> CR1;     ///< 0x00
    SimStUsartWord<SimStUsartRole::cr2> CR2;     ///< 0x04
    SimStUsartWord<SimStUsartRole::cr3> CR3;     ///< 0x08
    SimStUsartWord<SimStUsartRole::brr> BRR;     ///< 0x0C
    volatile uint32_t GTPR;                      ///< 0x10
    volatile uint32_t RTOR;                      ///< 0x14
    SimStUsartWord<SimStUsartRole::rqr> RQR;     ///< 0x18
    SimStUsartWord<SimStUsartRole::isr> ISR;     ///< 0x1C
    SimStUsartWord<SimStUsartRole::icr> ICR;     ///< 0x20
    SimStUsartWord<SimStUsartRole::rdr> RDR;     ///< 0x24
    SimStUsartWord<SimStUsartRole::tdr> TDR;     ///< 0x28
    SimStUsartWord<SimStUsartRole::presc> PRESC; ///< 0x2C
};

static_assert(sizeof(SimStUsartWord<SimStUsartRole::isr>) == 4u &&
              offsetof(SimStUsartRegs, ISR) == 0x1Cu && offsetof(SimStUsartRegs, PRESC) == 0x2Cu,
              "a register of the block is one word at its offset");

/// The interrupt line of one instance - a number, since there is no
/// controller here to give it a meaning.
enum class SimStUsartLine : uint8_t { usart1 = 0, usart2 = 1, usart3 = 2, lpuart1 = 3 };

/// The interrupt controller: the two verbs the IP calls, and the state
/// they leave.
struct SimStUsartInterrupts {
    SimStUsartInterrupts() = delete;

    static inline bool line_enabled[4]{};

    static void enable(SimStUsartLine line) { line_enabled[static_cast<uint8_t>(line)] = true; }
    static void disable(SimStUsartLine line) { line_enabled[static_cast<uint8_t>(line)] = false; }
    static void reset() {
        for (bool& e : line_enabled) {
            e = false;
        }
    }
};

/// The EXTI's mask for the wake lines (any number below 64 is a line).
struct SimStUsartWake {
    SimStUsartWake() = delete;

    static inline uint64_t mask = 0;

    static bool interrupt(uint8_t line, bool on) {
        if (line >= 64u) {
            return false;
        }
        mask = on ? (mask | (uint64_t{1} << line)) : (mask & ~(uint64_t{1} << line));
        return true;
    }
    static bool interrupt(uint8_t line) {
        return line < 64u && (mask & (uint64_t{1} << line)) != 0u;
    }
};

/// One pad of this imaginary chip: a number below 16, and whether it is
/// named at all (the default PinSel names nothing, as a family's does).
struct SimStUsartPinSel {
    uint8_t pad = 0xFF;
    constexpr bool valid() const { return pad < 16u; }
};

struct SimStUsartPins {
    SimStUsartPinSel tx;
    SimStUsartPinSel rx;
};

enum class SimStUsartSpeed : uint8_t { low, medium, high, very_high };

/// The kernel clocks of this imaginary RCC: the bus clock and the core's
/// own follow the program's clock; the other two are fixed and survive
/// Stop.
enum class SimStUsartClockCode : uint8_t { pclk = 0, sysclk = 1, hsi = 2, lse = 3 };

enum class SimStUsartPriority : uint8_t { low, medium, high, very_high };

/// How a pad was handed over - each of the IP's setups leaves its own.
enum class SimStUsartPadUse : uint8_t {
    none, output, input_pulled, single_wire_open_drain, single_wire_push_pull,
    open_drain_pulled, held_high, held_low,
};

/// What the pads remember, the stamp that orders the acts of a bring-up,
/// and the enable-rule witness.
struct SimStUsartBench {
    SimStUsartBench() = delete;

    static inline SimStUsartPadUse pad_use[16]{};
    static inline SimStUsartSpeed pad_speed[16]{};
    static inline uint32_t pad_claimed_at[16]{};
    static inline uint32_t pad_released_at[16]{};

    static inline uint32_t stamp = 0;
    static inline uint32_t enabled_at[4]{};        ///< when CR1.UE last rose
    static inline uint32_t protected_writes[4]{};  ///< UE-protected fields written with UE set
    static inline uint32_t resets[4]{};
    static inline bool bus_clock[4]{};
    static inline uint8_t kernel_clock[4]{};
    static inline uint32_t breaks[4]{};            ///< RQR.SBKRQ strobes

    static uint32_t tick() { return ++stamp; }

    static void reset() {
        for (uint8_t i = 0; i < 16u; ++i) {
            pad_use[i] = SimStUsartPadUse::none;
            pad_speed[i] = SimStUsartSpeed::low;
            pad_claimed_at[i] = 0;
            pad_released_at[i] = 0;
        }
        stamp = 0;
        for (uint8_t i = 0; i < 4u; ++i) {
            enabled_at[i] = 0;
            protected_writes[i] = 0;
            resets[i] = 0;
            bus_clock[i] = false;
            kernel_clock[i] = 0;
            breaks[i] = 0;
        }
    }
};

/// A pad's setup as the IP asks for it: how it is handed over, and the
/// slew class where that matters.
struct SimStUsartPadSetup {
    SimStUsartPadUse use = SimStUsartPadUse::output;
    SimStUsartSpeed speed = SimStUsartSpeed::low;
};

/// One pad as a type, with the three verbs the IP calls on one: handed
/// to the block (the function code is the one a selection carries, and
/// is not judged here), held at a level by a pull, given back.
template <SimStUsartPinSel sel>
struct SimStUsartPad {
    static_assert(sel.valid(), "this imaginary chip has sixteen pads");

    static void function(uint8_t code, SimStUsartPadSetup setup = {}) {
        (void)code;
        SimStUsartBench::pad_use[sel.pad] = setup.use;
        SimStUsartBench::pad_speed[sel.pad] = setup.speed;
        SimStUsartBench::pad_claimed_at[sel.pad] = SimStUsartBench::tick();
    }
    static void input(bool high) {
        function(0, {.use = high ? SimStUsartPadUse::held_high : SimStUsartPadUse::held_low});
    }
    static void release() {
        SimStUsartBench::pad_use[sel.pad] = SimStUsartPadUse::none;
        SimStUsartBench::pad_released_at[sel.pad] = SimStUsartBench::tick();
    }
};

/// The empty engine slot, this imaginary chip's spelling.
struct SimStUsartNoEngine {
    SimStUsartNoEngine() = delete;
    static constexpr bool present = false;
};

/// The two FIFOs of one instance and what crossed them.
struct SimStUsartFifo {
    static constexpr uint8_t depth = 8;
    uint16_t rx[depth]{};      ///< a byte (nine bits) and its FE/NE/PE above bit 9
    uint8_t rx_head = 0;
    uint8_t rx_count = 0;
    uint8_t tx[depth]{};
    uint8_t tx_head = 0;
    uint8_t tx_count = 0;
    uint32_t sticky = 0;       ///< the ISR flags that stay until ICR clears them
    uint32_t rx_lost = 0;      ///< frames that landed on a full receive FIFO
    uint32_t tx_written = 0;
    uint32_t tx_lost = 0;      ///< writes into a full transmit FIFO: lost on silicon
    uint32_t tx_sent = 0;
};

/**
 * The chip that is not a chip: every member `StUsartChip` asks for, over
 * four register blocks in RAM - USART1, USART2, USART3 and LPUART1 at
 * indices 0..3.
 */
struct SimStUsart {
    SimStUsart() = delete;

    using Regs = SimStUsartRegs;
    using Irq = SimStUsartLine;
    using Interrupts = SimStUsartInterrupts;
    using Guard = HostPlatform::CriticalSection;
    using Platform = HostPlatform;
    using Wake = SimStUsartWake;
    using Pins = SimStUsartPins;
    using PinSel = SimStUsartPinSel;
    using PinSpeed = SimStUsartSpeed;
    using KernelClock = SimStUsartClockCode;
    using DmaRequest = uint8_t;
    using DmaPriority = SimStUsartPriority;
    using NoEngine = SimStUsartNoEngine;
    using Options = StUartOptions<SimStUsart>;

    static constexpr PinSpeed default_tx_speed = SimStUsartSpeed::low;
    static constexpr DmaPriority rx_dma_priority = SimStUsartPriority::very_high;
    static constexpr DmaPriority tx_dma_priority = SimStUsartPriority::high;
    static constexpr uint8_t fifo_depth = SimStUsartFifo::depth;
    /// write_bulk()'s memcpy crossover: no core is measured here, and the
    /// value only decides which of the two copies a host case takes.
    static constexpr uint32_t copy_crossover = 16;
    /// The kick is modelled, as on the STM32G0, so the host cases reach it.
    static constexpr bool rx_request_restart = true;

    static constexpr uint8_t instances = 4;
    static inline Regs block[instances]{};
    static inline SimStUsartFifo fifo[instances]{};

    /// The ISR reset value's sticky half: TC set (33.8.9), the transmitter
    /// having sent nothing.
    static constexpr uint32_t sticky_reset = UsartFlag::tc;

    static constexpr uint8_t index_of(StUsartKind k, uint8_t n) {
        return k == StUsartKind::lpuart ? uint8_t{3} : static_cast<uint8_t>(n - 1u);
    }

    template <StUsartKind k, uint8_t n>
    static constexpr bool present() {
        return k == StUsartKind::usart ? (n >= 1u && n <= 3u) : n == 1u;
    }
    template <StUsartKind k, uint8_t n>
    static Regs& regs() { return block[index_of(k, n)]; }
    template <StUsartKind k, uint8_t n>
    static constexpr Irq irq() { return static_cast<Irq>(index_of(k, n)); }

    template <StUsartKind k, uint8_t n>
    static constexpr StUsartFeatures features() {
        if constexpr (k == StUsartKind::lpuart) {
            return {.fifo = true, .prescaler = true, .clock_select = true, .exti_line = 40};
        } else if constexpr (n == 1) {
            return {.full = true, .fifo = true, .prescaler = true, .clock_select = true,
                    .synchronous = true, .smartcard = true, .irda = true, .lin = true,
                    .receiver_timeout = true, .auto_baud = true, .exti_line = 41};
        } else if constexpr (n == 2) {
            return {.synchronous = true};
        } else {
            return {.fifo = true, .prescaler = true, .clock_select = true, .irda = true,
                    .lin = true, .receiver_timeout = true, .auto_baud = true, .exti_line = 43};
        }
    }

    /// The "header" here is the table itself: a second opinion that agrees.
    template <StUsartKind k, uint8_t n, StUsartHeaderFact f>
    static bool header_has() {
        constexpr StUsartFeatures t = features<k, n>();
        switch (f) {
            case StUsartHeaderFact::fifo: return t.fifo;
            case StUsartHeaderFact::auto_baud: return t.auto_baud;
            case StUsartHeaderFact::lin: return t.lin;
            case StUsartHeaderFact::irda: return t.irda;
            case StUsartHeaderFact::smartcard: return t.smartcard;
            case StUsartHeaderFact::wake_from_stop: return t.exti_line != 0xFF;
            case StUsartHeaderFact::synchronous: return t.synchronous;
            default: return true;
        }
    }

    template <StUsartKind k, uint8_t n>
    static void bus_clock(bool on) { SimStUsartBench::bus_clock[index_of(k, n)] = on; }
    template <StUsartKind k, uint8_t n>
    static void reset() { reset_block(index_of(k, n)); }
    template <StUsartKind k, uint8_t n>
    static bool select_kernel_clock(KernelClock c) {
        SimStUsartBench::kernel_clock[index_of(k, n)] = static_cast<uint8_t>(c);
        return true;
    }
    template <StUsartKind k, uint8_t n>
    static KernelClock kernel_clock() {
        return static_cast<KernelClock>(SimStUsartBench::kernel_clock[index_of(k, n)]);
    }
    template <StUsartKind k, uint8_t n>
    static constexpr DmaRequest dma_rx_request() { return static_cast<uint8_t>(2u * index_of(k, n)); }
    template <StUsartKind k, uint8_t n>
    static constexpr DmaRequest dma_tx_request() {
        return static_cast<uint8_t>(2u * index_of(k, n) + 1u);
    }

    static constexpr bool follows_core(KernelClock c) {
        return c == KernelClock::pclk || c == KernelClock::sysclk;
    }
    /// The bus clock runs at half the core here, so the divisor the IP
    /// asks for is exercised; the core's own clock is the rate itself.
    static constexpr uint32_t core_divisor(KernelClock c) { return c == KernelClock::pclk ? 2u : 1u; }
    static constexpr uint32_t fixed_kernel_hz(KernelClock c) {
        return c == KernelClock::hsi ? 16'000'000u : 32768u;
    }
    /// Every source but the bus clock stops when a test says so.
    static inline bool sources_off = false;
    static bool kernel_clock_running(KernelClock c) { return c == KernelClock::pclk || !sources_off; }
    static constexpr bool survives_stop(KernelClock c) {
        return c == KernelClock::hsi || c == KernelClock::lse;
    }
    template <typename Clock>
    static constexpr uint32_t kernel_clock_hz(KernelClock c) {
        return follows_core(c) ? Clock::hz / core_divisor(c) : fixed_kernel_hz(c);
    }

    static constexpr bool pins_valid(const Pins& p) {
        return p.tx.valid() && p.rx.valid() && p.tx.pad != p.rx.pad;
    }
    static constexpr bool pins_valid_single(const Pins& p) { return p.tx.valid(); }
    static constexpr bool pad_valid(const PinSel& s) { return s.valid(); }

    template <PinSel sel>
    using Pad = SimStUsartPad<sel>;
    static constexpr uint8_t pad_function(const PinSel&) { return 7; }
    static constexpr SimStUsartPadSetup pad_output(PinSpeed s) {
        return {.use = SimStUsartPadUse::output, .speed = s};
    }
    static constexpr SimStUsartPadSetup pad_pulled() { return {.use = SimStUsartPadUse::input_pulled}; }
    static constexpr SimStUsartPadSetup pad_single_wire(bool open_drain, PinSpeed s) {
        return {.use = open_drain ? SimStUsartPadUse::single_wire_open_drain
                                  : SimStUsartPadUse::single_wire_push_pull,
                .speed = s};
    }
    static constexpr SimStUsartPadSetup pad_open_drain_pulled() {
        return {.use = SimStUsartPadUse::open_drain_pulled};
    }
    static constexpr bool pad_hold(bool high) { return high; }

    template <typename Tx, typename Rx>
    static constexpr bool engines_distinct() { return !(Tx::present && Rx::present); }
    template <typename Engine, typename Owner>
    static constexpr bool engine_claimed() { return true; }

    /// Back to power-on, registers and bench alike.
    static void reset_all() {
        for (uint8_t i = 0; i < instances; ++i) {
            reset_block(i);
        }
        SimStUsartBench::reset();
        SimStUsartInterrupts::reset();
        SimStUsartWake::mask = 0;
    }

    static void reset_block(uint8_t i) {
        block[i] = Regs{};
        fifo[i] = SimStUsartFifo{};
        fifo[i].sticky = sticky_reset;
        SimStUsartBench::resets[i] = SimStUsartBench::resets[i] + 1u;
    }

    // ---- the block's own state, as its registers read it ----------------------

    static bool fifo_on(uint8_t i) { return (block[i].CR1.last & UsartBits::cr1_fifoen) != 0u; }
    static bool enabled(uint8_t i) { return (block[i].CR1.last & UsartBits::cr1_ue) != 0u; }
    static uint8_t depth(uint8_t i) { return fifo_on(i) ? fifo_depth : uint8_t{1}; }

    /// CR3's threshold codes in entries: 1/8, 1/4, 1/2, 3/4, 7/8, all.
    static uint8_t level(uint32_t code) {
        constexpr uint8_t eighths[] = {1, 2, 4, 6, 7, 8};
        return static_cast<uint8_t>(fifo_depth * eighths[code < 6u ? code : 5u] / 8u);
    }

    /// ISR, read: the sticky flags and the FIFO conditions of this moment.
    static uint32_t status(uint8_t i) {
        const SimStUsartFifo& f = fifo[i];
        uint32_t s = f.sticky;
        if (f.rx_count != 0u) { s |= UsartFlag::rxne; }
        if (f.tx_count < depth(i)) { s |= UsartFlag::txe; }
        if (enabled(i) && (block[i].CR1.last & UsartBits::cr1_te) != 0u) { s |= UsartFlag::teack; }
        if (enabled(i) && (block[i].CR1.last & UsartBits::cr1_re) != 0u) { s |= UsartFlag::reack; }
        if (fifo_on(i)) {
            const uint32_t cr3 = block[i].CR3.last;
            if (f.tx_count == 0u) { s |= UsartFlag::txfe; }
            if (f.rx_count == fifo_depth) { s |= UsartFlag::rxff; }
            const uint32_t rx_code = (cr3 & UsartBits::cr3_rxftcfg) >> UsartBits::cr3_rxftcfg_pos;
            const uint32_t tx_code = (cr3 & UsartBits::cr3_txftcfg) >> UsartBits::cr3_txftcfg_pos;
            if (f.rx_count >= level(rx_code)) { s |= UsartFlag::rxft; }
            if (static_cast<uint8_t>(fifo_depth - f.tx_count) >= level(tx_code)) { s |= UsartFlag::txft; }
        }
        return s;
    }

    /// The line as the interrupt controller sees it: enabled, and some
    /// enabled cause standing (33.7's table: ORE with RXNEIE, the errors
    /// with EIE, each flag with its own enable).
    static bool line_raised(uint8_t i) {
        if (!SimStUsartInterrupts::line_enabled[i]) {
            return false;
        }
        const uint32_t s = status(i);
        const uint32_t cr1 = block[i].CR1.last;
        const uint32_t cr3 = block[i].CR3.last;
        bool raised = false;
        raised |= (cr1 & UsartBits::cr1_rxneie_rxfneie) != 0u && (s & (UsartFlag::rxne | UsartFlag::ore)) != 0u;
        raised |= (cr1 & UsartBits::cr1_txeie_txfnfie) != 0u && (s & UsartFlag::txe) != 0u;
        raised |= (cr1 & UsartBits::cr1_tcie) != 0u && (s & UsartFlag::tc) != 0u;
        raised |= (cr1 & UsartBits::cr1_idleie) != 0u && (s & UsartFlag::idle) != 0u;
        raised |= (cr1 & UsartBits::cr1_peie) != 0u && (s & UsartFlag::pe) != 0u;
        raised |= (cr1 & UsartBits::cr1_rtoie) != 0u && (s & UsartFlag::rtof) != 0u;
        raised |= (cr1 & UsartBits::cr1_cmie) != 0u && (s & UsartFlag::cmf) != 0u;
        raised |= (cr1 & UsartBits::cr1_txfeie) != 0u && (s & UsartFlag::txfe) != 0u;
        raised |= (cr1 & UsartBits::cr1_rxffie) != 0u && (s & UsartFlag::rxff) != 0u;
        raised |= (cr3 & UsartBits::cr3_eie) != 0u &&
                  (s & (UsartFlag::fe | UsartFlag::ne | UsartFlag::ore)) != 0u;
        raised |= (cr3 & UsartBits::cr3_wufie) != 0u && (s & UsartFlag::wuf) != 0u;
        raised |= (cr3 & UsartBits::cr3_rxftie) != 0u && (s & UsartFlag::rxft) != 0u;
        raised |= (cr3 & UsartBits::cr3_txftie) != 0u && (s & UsartFlag::txft) != 0u;
        return raised;
    }

    /// The flags of the entry at the head show in ISR when it gets there.
    static void head_flags(uint8_t i) {
        SimStUsartFifo& f = fifo[i];
        if (f.rx_count != 0u) {
            f.sticky |= (f.rx[f.rx_head] >> 9) & (UsartFlag::fe | UsartFlag::ne | UsartFlag::pe);
        }
    }

    // ---- the wire, for a test that plays the far end and the core --------------

    /// The wire takes instance i's oldest transmit entry and hands it
    /// back; nothing when the FIFO is empty. TC rises with the last.
    static std::optional<uint16_t> shift(uint8_t i) {
        SimStUsartFifo& f = fifo[i];
        if (f.tx_count == 0u) {
            return std::nullopt;
        }
        const uint8_t b = f.tx[f.tx_head];
        f.tx_head = static_cast<uint8_t>((f.tx_head + 1u) % fifo_depth);
        f.tx_count = static_cast<uint8_t>(f.tx_count - 1u);
        f.tx_sent = f.tx_sent + 1u;
        if (f.tx_count == 0u) {
            f.sticky |= UsartFlag::tc;
        }
        return b;
    }

    /// The wire lands one frame on instance i, its error flags (a
    /// UsartFlag mask of FE, NE and PE) beside it - or, the receive FIFO
    /// full, a frame lost and ORE raised. A receiver that is off hears
    /// nothing.
    static void receive(uint8_t i, uint16_t byte, uint32_t errors = 0u) {
        SimStUsartFifo& f = fifo[i];
        if (!enabled(i) || (block[i].CR1.last & UsartBits::cr1_re) == 0u) {
            return;
        }
        if (f.rx_count == depth(i)) {
            f.rx_lost = f.rx_lost + 1u;
            f.sticky |= UsartFlag::ore;
            return;
        }
        const uint8_t tail = static_cast<uint8_t>((f.rx_head + f.rx_count) % fifo_depth);
        f.rx[tail] = static_cast<uint16_t>((byte & 0x1FFu) |
                                           ((errors & (UsartFlag::fe | UsartFlag::ne | UsartFlag::pe)) << 9));
        f.rx_count = static_cast<uint8_t>(f.rx_count + 1u);
        if (f.rx_count == 1u) {
            head_flags(i);
        }
    }

    /// A flag that needs time - IDLE, RTOF, WUF - raised by hand.
    static void raise(uint8_t i, uint32_t flags) { fifo[i].sticky |= flags; }

    // ---- the acts of the registers ------------------------------------------------

    static uint8_t instance_of(const volatile void* reg) {
        const auto* p = static_cast<const volatile uint8_t*>(reg);
        for (uint8_t i = 0; i < instances; ++i) {
            const auto* b = reinterpret_cast<const volatile uint8_t*>(&block[i]);
            if (p >= b && p < b + sizeof(Regs)) {
                return i;
            }
        }
        return 0;
    }

    /// CR1's frame fields - everything but UE and the interrupt enables -
    /// are UE-protected (33.8.1); so is all of CR2 and BRR and PRESC; CR3
    /// but its interrupt enables, DMAT, DMAR and SCARCNT written to zero
    /// (33.8.4).
    static constexpr uint32_t cr1_free = UsartBits::cr1_ue | UsartBits::cr1_re | UsartBits::cr1_te |
                                         UsartBits::cr1_idleie | UsartBits::cr1_rxneie_rxfneie |
                                         UsartBits::cr1_tcie | UsartBits::cr1_txeie_txfnfie |
                                         UsartBits::cr1_peie | UsartBits::cr1_cmie |
                                         UsartBits::cr1_rtoie | UsartBits::cr1_eobie |
                                         UsartBits::cr1_txfeie | UsartBits::cr1_rxffie |
                                         UsartBits::cr1_mme | UsartBits::cr1_uesm;
    static constexpr uint32_t cr3_free = UsartBits::cr3_eie | UsartBits::cr3_ctsie |
                                         UsartBits::cr3_dmat | UsartBits::cr3_dmar |
                                         UsartBits::cr3_rxftie | UsartBits::cr3_txftie |
                                         UsartBits::cr3_wufie | (1u << 24);

    static void write(uint8_t i, SimStUsartRole role, uint32_t old, uint32_t v) {
        SimStUsartFifo& f = fifo[i];
        const bool ue = enabled(i);
        switch (role) {
            case SimStUsartRole::cr1:
                if ((old & UsartBits::cr1_ue) != 0u && (v & UsartBits::cr1_ue) != 0u &&
                    ((old ^ v) & ~cr1_free) != 0u) {
                    witness(i);
                }
                if ((old & UsartBits::cr1_ue) == 0u && (v & UsartBits::cr1_ue) != 0u) {
                    SimStUsartBench::enabled_at[i] = SimStUsartBench::tick();
                }
                break;
            case SimStUsartRole::cr2:
            case SimStUsartRole::brr:
            case SimStUsartRole::presc:
                if (ue && old != v) {
                    witness(i);
                }
                break;
            case SimStUsartRole::cr3: {
                const uint32_t changed = (old ^ v) & ~cr3_free;
                const bool retries_stopped = changed == UsartBits::cr3_scarcnt &&
                                             (v & UsartBits::cr3_scarcnt) == 0u;
                if (ue && changed != 0u && !retries_stopped) {
                    witness(i);
                }
                break;
            }
            case SimStUsartRole::rqr:
                if ((v & UsartBits::rqr_rxfrq) != 0u) {
                    f.rx_count = 0;
                }
                if ((v & UsartBits::rqr_txfrq) != 0u) {
                    f.tx_count = 0;
                }
                if ((v & UsartBits::rqr_abrrq) != 0u) {
                    f.sticky &= ~(UsartFlag::abrf | UsartFlag::abre);
                }
                if ((v & UsartBits::rqr_sbkrq) != 0u) {
                    SimStUsartBench::breaks[i] = SimStUsartBench::breaks[i] + 1u;
                }
                break;
            case SimStUsartRole::icr:
                f.sticky &= ~(v & UsartClear::all);
                break;
            case SimStUsartRole::tdr:
                if (f.tx_count == depth(i)) {
                    f.tx_lost = f.tx_lost + 1u;
                    break;
                }
                f.tx[(f.tx_head + f.tx_count) % fifo_depth] = static_cast<uint8_t>(v);
                f.tx_count = static_cast<uint8_t>(f.tx_count + 1u);
                f.tx_written = f.tx_written + 1u;
                f.sticky &= ~UsartFlag::tc;
                break;
            default:
                break;
        }
    }

    static uint32_t read(uint8_t i, SimStUsartRole role, uint32_t last) {
        SimStUsartFifo& f = fifo[i];
        switch (role) {
            case SimStUsartRole::isr:
                return status(i);
            case SimStUsartRole::rdr: {
                if (f.rx_count == 0u) {
                    return 0u;
                }
                const uint16_t e = f.rx[f.rx_head];
                f.rx_head = static_cast<uint8_t>((f.rx_head + 1u) % fifo_depth);
                f.rx_count = static_cast<uint8_t>(f.rx_count - 1u);
                head_flags(i);
                return e & 0x1FFu;
            }
            case SimStUsartRole::icr:
            case SimStUsartRole::rqr:
                return 0u;
            default:
                return last;
        }
    }

    static void witness(uint8_t i) {
        SimStUsartBench::protected_writes[i] = SimStUsartBench::protected_writes[i] + 1u;
    }
};

static_assert(StUsartChip<SimStUsart>);

template <SimStUsartRole role>
inline SimStUsartWord<role>& SimStUsartWord<role>::operator=(uint32_t v) {
    const uint32_t old = last;
    last = v;
    SimStUsart::write(SimStUsart::instance_of(this), role, old, v);
    return *this;
}

template <SimStUsartRole role>
inline SimStUsartWord<role>::operator uint32_t() const {
    return SimStUsart::read(SimStUsart::instance_of(this), role, last);
}

/// A static clock for the tests over SimStUsart: the rate a family's own
/// Clock type would carry.
template <uint32_t rate>
struct SimStUsartClock {
    static constexpr bool is_static = true;
    static constexpr uint32_t hz = rate;
};

} // namespace brio
