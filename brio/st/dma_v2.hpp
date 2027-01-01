/*
 * dma_v2.hpp
 *
 * ST's DMA controller, version 2: eight streams, each moving one block of
 * data items between a peripheral's register and memory, or between two
 * memories, with no CPU in the path, through a FIFO of four words of its
 * own. The STM32F4 carries it, two controllers a part (RM0090 chapter 10;
 * RM0368, RM0383, RM0386 and RM0390 describe the same block in their
 * chapter 9). Section numbers below are RM0090's. The registers are
 * brio/st/regs/dma_v2.hpp, the document docs/st/dma_v2.md.
 *
 * What a program does with it: a serial port's or a bus's blocks, a serial
 * line landing in a ring, a block of memory copied or filled. Most programs
 * meet it only by naming an engine in a transport's template (the Uart, the
 * SpiHost and the I2cHost take a transmit and a receive engine as optional
 * slots). A program never names the types below: its family's dma.hpp
 * (brio/stm32f4/dma.hpp) binds them to the chip and calls them
 *
 *   Dma<n>                  the block: its bus clock, its reset, the two
 *                           status registers every stream reports into and
 *                           the two clear registers beside them, and
 *                           whether it can move memory to memory;
 *   DmaStream<n, s>         the resource: one stream's six registers, the
 *                           enable discipline of 10.3.17, the FIFO with the
 *                           burst rules of table 49, the double buffer, the
 *                           flow controller, the five flags and one
 *                           interrupt body;
 *   DmaTxEngine / DmaRxEngine
 *                           the two tasks a transport wants (a task is a
 *                           driver class with state of its own, which a
 *                           util service or a transport calls): drain a run
 *                           into a peripheral, fill a run from one - or, the
 *                           receive engine's second shape, fill a ring from
 *                           one for ever, the stream's own count being the
 *                           ring's producer index (util/ring.hpp's
 *                           HardwareRing reads it);
 *   DmaCopyEngine           the task memory wants: copy and fill, the beat
 *                           and the bursts chosen for each block from its
 *                           alignment.
 *
 * and those names are used from here on. The smallest use, a copy with no
 * peripheral and no request:
 *
 *     using Copier = brio::DmaCopyEngine<2, 4>;   // any stream of DMA2
 *     Copier::arm(brio::DmaPriority::high);
 *     (void)Copier::copy(frame_out, frame_in, 1024);   // 1024 uint32_t
 *     while (Copier::busy()) { }
 *
 * HOW A REQUEST REACHES A STREAM. A stream chooses with CHSEL between eight
 * request lines, its channels, and which peripheral drives which line is
 * wired: a table of cells (stream, channel) in each part's manual (10.3.3).
 * So a peripheral is served by the one or the few cells the table gives it,
 * and an engine here has its stream AND its channel in its type, where the
 * peripheral's driver checks them against the part's table when the program
 * compiles. This file takes a channel's number and knows no peripheral.
 *
 * A stream has one owner for the whole image, whichever of its eight
 * channels it listens to, checked when the program compiles
 * (util/dma_owner.hpp, docs/design/dma.md "The ownership rule"): a transport
 * claims the engines in its slots for its request and a copy engine its
 * stream for its own tag; a program that arms an engine by hand, or drives a
 * DmaStream itself, makes the claim beside it.
 *
 * Who calls what. An engine's arm(), DmaStream's configure(), prepare() and
 * load(), Dma<n>'s init() and reset() are setup verbs, for main() or the
 * owning driver's init(). A block is started from an active object's handler
 * (kernel/active_object.hpp) or from the owner's completion handler; an
 * owner that starts blocks from both takes the claim under its own guard
 * (DmaTxEngine's claim() and start_claimed() say how). service() and
 * service_ring() are the stream's interrupt body, called from the vector the
 * program binds and nowhere else; complete() and abandon() are called on the
 * flags they report. The readings - remaining(), laps(), progress(), busy(),
 * flags() - are one register or one word read from any context; take() is
 * none of them, it stores what it has counted, and belongs to the one
 * context that starts the runs.
 *
 * What waits: abort(), stop(), an engine's arm(), abandon() and stop() wait
 * for EN to read 0, dma_disable_spins reads at most; prepare() and load()
 * wait the same way, since they stop what runs before they write. A block's
 * start never waits: it refuses while the stream still runs. What masks
 * interrupts, each for a few instructions: DmaStream::arm() and stop(),
 * around a register's read and store; an engine's abandon() and stop(),
 * where they take a block's end and where they give the engine back;
 * DmaCopyEngine::busy(), where a block's end is taken, and its start, around
 * the store that marks it busy and the one that sets EN.
 *
 * The memory an engine is handed stays the caller's and must stay put: a run
 * or a cell until the block ends (complete(), busy() answering false, a
 * receive engine's take() for what has arrived), a ring until stop();
 * nothing is copied and nothing checks it. What the program stored there
 * before a start is in memory when the stream runs: every start has a compiler
 * fence (std::atomic_signal_fence, no instruction) before the store of EN. A
 * buffer the stream writes is read back by the program through a volatile
 * access, for the compiler knows nothing of the stream's writes.
 *
 * THE LEVEL AN ENGINE ARMS AT IS ITS PERIPHERAL'S (docs/design/dma.md). Each
 * controller arbitrates its streams by level and then by number, the lower
 * first, separately for each of its two ports (10.3.4). So the defaults are
 * the rule's, by direction: the receive engine at very_high (its peripheral
 * overruns), the transmit engine at high (its peripheral waits), the copy at
 * low (no request paces it); a transport names its own level at the call.
 *
 * FOUR FACTS OF THIS CONTROLLER SHAPE EVERYTHING BELOW.
 *
 *  - Clearing EN is a request and not an act. The store "is not immediately
 *    effective since it is actually written to 0 once all the current
 *    transfers have finished" (10.3.17), and a stream that writes memory
 *    first flushes its FIFO there (10.3.12). EN reads 1 until then, and
 *    until then the registers are not to be written. abort() is that wait,
 *    spelled once; every configuring verb refuses while EN reads 1.
 *
 *  - Nothing here reads SxCR right after setting EN. Two things are measured
 *    on the STM32F4 that no manual says (docs/stm32f4/dma.md, "Bench
 *    findings"): EN reads 0 in the load that follows its store and 1 in the
 *    next one; and on the STM32F446 and the STM32F411 that load can wedge a
 *    memory-to-memory stream, which then moves nothing and raises no flag
 *    until the controller is reset. So enable() and the engines' starts
 *    store EN last and read nothing after it. A PROGRAM KEEPS THE SAME RULE
 *    with every verb that loads SxCR: the readings, enabled(), idle(),
 *    control() and the mode bits, and the verbs that stop, abort(), stop(),
 *    abandon() and an engine's arm(), which load it to clear EN. None of
 *    them is called on a memory-to-memory stream in the cycles after its
 *    start, and nothing here refuses it.
 *
 *  - The FIFO is a configuration and not a buffer the caller sees. Table 49
 *    says which memory bursts a threshold can feed; the others raise FEIF at
 *    the enable and the stream disables itself. dma_fifo_burst_valid() is
 *    that table as arithmetic, so a forbidden cell is refused before the
 *    enable and not reported after it.
 *
 *  - A request is a level, served on enable. The controller answers a
 *    request that stands, and the peripheral takes it down when it is
 *    acknowledged (10.3.2): a stream enabled while its peripheral already
 *    asks is served at once, so no verb kicks a first item.
 */

#pragma once

#include <stddef.h>
#include <stdint.h>

#include <atomic>
#include <concepts>
#include <span>
#include <type_traits>

#include "kernel/shared.hpp"
#include "st/chip.hpp"
#include "st/regs/dma_v2.hpp"
#include "util/dma_owner.hpp"
#include "util/ring.hpp"

namespace brio {

/**
 * What the driver asks of a chip beyond StChip (st/chip.hpp): the
 * controllers it has, numbered from 1 as the manual numbers them. A
 * controller the part has not answers false to dma_present() and is asked
 * nothing else.
 */
template <typename C>
concept DmaV2Chip = StChip<C> && requires(bool on, const volatile void* at) {
    { C::template dma_present<1>() } -> std::same_as<bool>;
    { C::template dma_regs<1>() } -> std::same_as<DmaV2Regs::Block<typename C::Word>&>;
    /// The controller's clock gate.
    C::template dma_clock<1>(on);
    { C::template dma_clock<1>() } -> std::same_as<bool>;
    /// Every register of the controller back to its reset value.
    C::template dma_reset<1>();
    /// The interrupt line stream s reports on, one a stream.
    { C::template dma_irq<1>(uint8_t{0}) } -> std::same_as<typename C::Irq>;
    /// Whether the controller's peripheral port reaches the memories, which a
    /// copy from memory to memory reads its source through. It is wiring: no
    /// register says so.
    { C::template dma_memory_to_memory<1>() } -> std::same_as<bool>;
    /// An address as SxPAR, SxM0AR and SxM1AR hold it.
    { C::dma_address(at) } -> std::same_as<uint32_t>;
} && static_cast<uint8_t>(C::dma_level_copy) == 0u && static_cast<uint8_t>(C::dma_level_waits) == 2u &&
    static_cast<uint8_t>(C::dma_level_loses) == 3u;   // DmaPriority's codes are SxCR.PL's

// ---- vocabulary ---------------------------------------------------------------

/// SxCR.PSIZE / SxCR.MSIZE (10.5.5): the width of one bus access. The code
/// is not the width - `dma_width_bytes()` is.
enum class DmaWidth : uint8_t {
    byte = 0,
    half = 1,
    word = 2,
};

constexpr uint8_t dma_width_bytes(DmaWidth w) {
    switch (w) {
        case DmaWidth::byte: return 1;
        case DmaWidth::half: return 2;
        default: return 4;
    }
}

/**
 * THE ELEMENT TYPE IS THE ACCESS WIDTH. One `sizeof` decides PSIZE, MSIZE
 * and the address arithmetic together, so they cannot disagree.
 *
 * Only the three widths the silicon has are element types: anything else is
 * a compile error at the engine that named it, where a programmer can read
 * it.
 */
template <typename Elem>
constexpr DmaWidth dma_width_of() {
    static_assert(sizeof(Elem) == 1 || sizeof(Elem) == 2 || sizeof(Elem) == 4,
                  "a DMA element is one bus access wide: 1, 2 or 4 bytes "
                  "(SxCR.PSIZE/MSIZE have no other code)");
    return sizeof(Elem) == 1   ? DmaWidth::byte
           : sizeof(Elem) == 2 ? DmaWidth::half
                               : DmaWidth::word;
}

/**
 * SxCR.DIR (10.5.5, table 45). It names WHICH SIDE IS THE SOURCE; the two
 * ends keep their registers whatever it says: SxPAR is the address on the
 * peripheral port and SxM0AR the one on the memory port, even between two
 * memories, where the names say only which of the controller's two bus ports
 * each access goes out of.
 */
enum class DmaDirection : uint8_t {
    peripheral_to_memory = 0,   ///< SxPAR is read, SxM0AR written
    memory_to_peripheral = 1,   ///< SxM0AR is read, SxPAR written
    memory_to_memory = 2,       ///< SxPAR is read, SxM0AR written; no request paces it
};

/// SxCR.MBURST / SxCR.PBURST (10.3.11): how many beats one bus burst
/// carries. A burst is indivisible, the bus matrix does not take the bus
/// from the controller inside one.
enum class DmaBurst : uint8_t {
    single = 0,
    incr4 = 1,
    incr8 = 2,
    incr16 = 3,
};

constexpr uint8_t dma_burst_beats(DmaBurst b) {
    switch (b) {
        case DmaBurst::single: return 1;
        case DmaBurst::incr4: return 4;
        case DmaBurst::incr8: return 8;
        default: return 16;
    }
}

/// Every stream's FIFO is four words (10.3.12), and CHSEL picks one of eight
/// request lines (10.3.3).
inline constexpr uint8_t dma_v2_fifo_bytes = 16;
inline constexpr uint8_t dma_v2_channels = 1u << DmaV2Regs::Cr::chsel.width;

/// SxFCR.FTH (10.5.10): how full the FIFO gets before it is drained. Unused
/// in direct mode.
enum class DmaFifoThreshold : uint8_t {
    quarter = 0,
    half = 1,
    three_quarters = 2,
    full = 3,
};

/// The threshold in BYTES: 4, 8, 12 or 16. Table 49's arithmetic is written
/// in these.
constexpr uint8_t dma_fifo_threshold_bytes(DmaFifoThreshold t) {
    return static_cast<uint8_t>(4u * (static_cast<uint8_t>(t) + 1u));
}

/// SxFCR.FS (10.5.10), read-only and meaningless in direct mode.
enum class DmaFifoStatus : uint8_t {
    below_quarter = 0,
    quarter_to_half = 1,
    half_to_three_quarters = 2,
    three_quarters_to_full = 3,
    empty = 4,
    full = 5,
};

/**
 * The five flags one stream has in its status register, and their clears in
 * the clear register (10.5.1 to 10.5.4), brought down to stream 0's place.
 */
struct DmaFlag {
    DmaFlag() = delete;
    static constexpr uint32_t fifo_error = DmaV2Regs::Lisr::feif;
    static constexpr uint32_t direct_mode_error = DmaV2Regs::Lisr::dmeif;
    static constexpr uint32_t transfer_error = DmaV2Regs::Lisr::teif;
    static constexpr uint32_t half = DmaV2Regs::Lisr::htif;
    static constexpr uint32_t complete = DmaV2Regs::Lisr::tcif;
    /// Everything a stream can raise.
    static constexpr uint32_t all = fifo_error | direct_mode_error | transfer_error | half | complete;
    /// The three that mean something went wrong. A transfer error, and a FIFO
    /// error raised by a burst its threshold cannot feed, disable the stream
    /// in hardware; a FIFO under- or overrun and a direct mode error do not
    /// (10.3.18).
    static constexpr uint32_t errors = fifo_error | direct_mode_error | transfer_error;
};

/// The turns a stop waits for EN to come down before it gives up. What it
/// waits for is the transfer in progress and, on a stream that writes
/// memory, the FIFO's sixteen bytes: a few bus accesses, so on a stream
/// whose bus answers the bound is never met. It is there for one whose bus
/// does not.
inline constexpr uint32_t dma_disable_spins = 200'000u;

/**
 * Everything about a stream that is not an address or a length: SxCR's
 * configuration fields and SxFCR's two. Most of them cannot be written while
 * EN reads 1 and the rest must not be (10.5.5), so configure() refuses then.
 */
template <typename Priority>
struct DmaV2Config {
    uint8_t channel = 0;                  ///< CHSEL: which of the eight request lines
    DmaDirection direction = DmaDirection::peripheral_to_memory;
    bool circular = false;                ///< CIRC: reload and keep going
    bool double_buffer = false;           ///< DBM: swap SxM0AR and SxM1AR at every end (forces CIRC)
    bool current_target_is_m1 = false;    ///< CT's initial value
    bool peripheral_flow_control = false; ///< PFCTRL: the peripheral says when it is done
    bool peripheral_increment = false;    ///< PINC
    bool memory_increment = true;         ///< MINC
    /// PINCOS: step 4 whatever PSIZE says. With the FIFO and a single
    /// peripheral burst alone: the enable clears it otherwise.
    bool peripheral_increment_fixed4 = false;
    DmaWidth peripheral_width = DmaWidth::byte;   ///< PSIZE
    DmaWidth memory_width = DmaWidth::byte;       ///< MSIZE
    DmaBurst peripheral_burst = DmaBurst::single; ///< PBURST
    DmaBurst memory_burst = DmaBurst::single;     ///< MBURST
    Priority priority = static_cast<Priority>(0); ///< PL, the lowest level
    /// SxFCR.DMDIS: false is direct mode, the reset state, in which the
    /// threshold is not used.
    bool use_fifo = false;
    DmaFifoThreshold fifo_threshold = DmaFifoThreshold::half;
};

/**
 * Table 49 as arithmetic, plus the note under it. A memory burst carries
 * beats x MSIZE bytes and the FIFO drains at the threshold, so the threshold
 * must be a whole number of bursts, and a burst must fit in the FIFO at all.
 * Those two conditions give every cell of the table, the forbidden ones
 * included.
 *
 * The note's own clause: with PBURST x PSIZE equal to the whole FIFO, a 3/4
 * threshold leaves too little room and the FIFO under- or overruns for ever.
 */
constexpr bool dma_fifo_burst_valid(DmaFifoThreshold threshold, DmaBurst memory_burst,
                                    DmaWidth memory_width, DmaBurst peripheral_burst,
                                    DmaWidth peripheral_width) {
    const uint32_t level = dma_fifo_threshold_bytes(threshold);
    const uint32_t mchunk =
        static_cast<uint32_t>(dma_burst_beats(memory_burst)) * dma_width_bytes(memory_width);
    if (memory_burst != DmaBurst::single && (mchunk > dma_v2_fifo_bytes || (level % mchunk) != 0u)) {
        return false;
    }
    const uint32_t pchunk =
        static_cast<uint32_t>(dma_burst_beats(peripheral_burst)) * dma_width_bytes(peripheral_width);
    if (peripheral_burst != DmaBurst::single) {
        if (pchunk > dma_v2_fifo_bytes) {
            return false;
        }
        if (pchunk == dma_v2_fifo_bytes && threshold == DmaFifoThreshold::three_quarters) {
            return false;
        }
    }
    return true;
}

/**
 * Every rule of table 50 and of the paragraphs it summarizes, as one
 * predicate. `memory_to_memory` is whether the stream's controller can do
 * that mode at all (DmaV2Chip).
 */
template <typename Priority>
constexpr bool dma_v2_config_valid(const DmaV2Config<Priority>& c, bool memory_to_memory) {
    if (c.channel >= dma_v2_channels) {
        return false;
    }
    if (c.direction == DmaDirection::memory_to_memory) {
        // 10.3.6: no circular mode and no direct mode; table 46: no double
        // buffer; 10.3.15: the DMA is always the flow controller.
        if (!memory_to_memory || c.circular || c.double_buffer || !c.use_fifo || c.peripheral_flow_control) {
            return false;
        }
    }
    // 10.3.15: "The Circular mode is forbidden in the peripheral flow
    // controller mode" - and the double buffer forces circular.
    if (c.peripheral_flow_control && (c.circular || c.double_buffer)) {
        return false;
    }
    // 10.5.5, PINCOS: "forced low by hardware when the stream is enabled ...
    // if the direct mode is selected or if PBURST are different from 00".
    // The address would step by PSIZE and nothing would say so.
    if (c.peripheral_increment_fixed4 && (!c.use_fifo || c.peripheral_burst != DmaBurst::single)) {
        return false;
    }
    if (!c.use_fifo) {
        // 10.3.12, direct mode: the two widths are equal and PSIZE's, and
        // neither port may burst; the hardware forces both. Refused rather
        // than silently corrected, so what the caller wrote is what the
        // stream does.
        return c.memory_width == c.peripheral_width && c.memory_burst == DmaBurst::single &&
               c.peripheral_burst == DmaBurst::single;
    }
    return dma_fifo_burst_valid(c.fifo_threshold, c.memory_burst, c.memory_width,
                                c.peripheral_burst, c.peripheral_width);
}

/**
 * SxCR's CONFIGURATION as one word: every field of `c` at its place, and
 * neither the four interrupt enables nor EN. configure() writes it beside
 * the enables it keeps; an engine computes its own once, at arm(), and a
 * block's start never builds it again.
 */
template <typename Priority>
constexpr uint32_t dma_v2_control_word(const DmaV2Config<Priority>& c) {
    using Cr = DmaV2Regs::Cr;
    uint32_t cr = Cr::chsel.of(c.channel);
    cr |= Cr::mburst.of(static_cast<uint32_t>(c.memory_burst));
    cr |= Cr::pburst.of(static_cast<uint32_t>(c.peripheral_burst));
    cr |= c.current_target_is_m1 ? Cr::ct : 0u;
    cr |= c.double_buffer ? Cr::dbm : 0u;
    cr |= Cr::pl.of(static_cast<uint32_t>(c.priority));
    cr |= c.peripheral_increment_fixed4 ? Cr::pincos : 0u;
    cr |= Cr::msize.of(static_cast<uint32_t>(c.memory_width));
    cr |= Cr::psize.of(static_cast<uint32_t>(c.peripheral_width));
    cr |= c.memory_increment ? Cr::minc : 0u;
    cr |= c.peripheral_increment ? Cr::pinc : 0u;
    cr |= c.circular ? Cr::circ : 0u;
    cr |= Cr::dir.of(static_cast<uint32_t>(c.direction));
    cr |= c.peripheral_flow_control ? Cr::pfctrl : 0u;
    return cr;
}

/// SxFCR's two configuration fields, DMDIS and FTH (FEIE is an enable and
/// not configuration; FS is read-only).
template <typename Priority>
constexpr uint32_t dma_v2_fifo_word(const DmaV2Config<Priority>& c) {
    using Fcr = DmaV2Regs::Fcr;
    return c.use_fifo ? (Fcr::dmdis | Fcr::fth.of(static_cast<uint32_t>(c.fifo_threshold))) : 0u;
}

/// PSIZE and MSIZE both at `w` - a beat the two ports agree on, which is
/// what direct mode demands (10.3.12) and what an engine's start writes.
constexpr uint32_t dma_beat_word(DmaWidth w) {
    return DmaV2Regs::Cr::psize.of(static_cast<uint32_t>(w)) | DmaV2Regs::Cr::msize.of(static_cast<uint32_t>(w));
}

/// One block transfer: both ends, the double buffer's second memory, and
/// how many data items. The count is in items of the PERIPHERAL port's width
/// (10.3.10), whichever side that port is.
template <typename Priority>
struct DmaV2Transfer {
    volatile void* peripheral = nullptr;   ///< SxPAR
    volatile void* memory = nullptr;       ///< SxM0AR
    volatile void* memory1 = nullptr;      ///< SxM1AR, the double buffer's other half
    uint16_t count = 0;                    ///< SxNDTR, in peripheral-width items
    DmaV2Config<Priority> config{};
};

/// The alignment 10.3.6 demands: an address is aligned on the width of the
/// accesses made through it.
constexpr bool dma_address_aligned(uint32_t address, DmaWidth w) {
    return (address & (dma_width_bytes(w) - 1u)) == 0u;
}

/**
 * Table 48 and the rules of 10.3.6, 10.3.8 and 10.5.6, as one predicate over
 * a whole transfer.
 *
 *  - a null end, or a zero count where the DMA is the flow controller, moves
 *    nothing (10.5.6: "no transaction can be served even if the stream is
 *    enabled");
 *  - every address is aligned on the width of the accesses through it;
 *  - table 48: with PSIZE below MSIZE the last memory access would be
 *    incomplete unless the count is a multiple of MSIZE/PSIZE;
 *  - 10.3.8, a circular block: its bytes are a whole number of memory
 *    bursts, and where the peripheral port bursts its count is "a multiple of
 *    the Peripheral burst size multiplied by the peripheral data size", the
 *    beats times the width in bytes. Taken to the letter, which for
 *    half-words and words asks for two and four whole bursts. A port of
 *    single accesses (PBURST 00) has no burst size, and any count goes;
 *  - a double buffer needs its second memory.
 *
 * What it does not check: a burst that would cross a 1 Kbyte boundary, "an
 * AHB error ... that is not reported by the DMA registers" (10.3.11).
 * DmaCopyEngine never makes one; a program that sets bursts itself aligns
 * its addresses on the burst.
 */
template <typename C>
bool dma_v2_transfer_valid(const DmaV2Transfer<typename C::DmaPriority>& t, bool memory_to_memory) {
    if (!dma_v2_config_valid(t.config, memory_to_memory) || t.peripheral == nullptr || t.memory == nullptr ||
        (t.config.double_buffer && t.memory1 == nullptr) ||
        (t.count == 0u && !t.config.peripheral_flow_control)) {
        return false;
    }
    const DmaWidth pw = t.config.peripheral_width;
    const DmaWidth mw = t.config.memory_width;   // direct mode: equal, checked above
    if (!dma_address_aligned(C::dma_address(t.peripheral), pw) ||
        !dma_address_aligned(C::dma_address(t.memory), mw) ||
        (t.memory1 != nullptr && !dma_address_aligned(C::dma_address(t.memory1), mw))) {
        return false;
    }
    const uint32_t pb = dma_width_bytes(pw);
    const uint32_t mb = dma_width_bytes(mw);
    if (mb > pb && (t.count % (mb / pb)) != 0u) {
        return false;   // table 48
    }
    if (t.config.circular || t.config.double_buffer) {
        const uint32_t mchunk = static_cast<uint32_t>(dma_burst_beats(t.config.memory_burst)) * mb;
        const uint32_t pchunk = static_cast<uint32_t>(dma_burst_beats(t.config.peripheral_burst)) * pb;
        if (((static_cast<uint32_t>(t.count) * pb) % mchunk) != 0u ||
            (t.config.peripheral_burst != DmaBurst::single && (t.count % pchunk) != 0u)) {
            return false;
        }
    }
    return true;
}

/// How far a running stream has got. The reading costs one load and is never
/// refused: SxNDTR counts down as the stream works and software may read it
/// at any time (10.5.6).
struct DmaProgress {
    uint16_t remaining = 0;   ///< data items still to move
    uint16_t done = 0;        ///< data items moved in the current block
};

/// What SxNDTR holds once a stream whose peripheral is the flow controller is
/// enabled: "whatever the value written, it is forced by hardware to 0xFFFF"
/// (10.3.15), and the count transferred is that minus what remains.
inline constexpr uint16_t dma_flow_control_count = 0xFFFFu;

// ---- the block ----------------------------------------------------------------

/**
 * Dma<n>: one controller. Four registers of its own - the two status
 * registers and the two that clear them - a clock and a reset; everything
 * else belongs to a stream.
 *
 * The streams' configuring verbs open the gate too, so a program that
 * configures a stream need not call init(). It is for the case where the
 * block is wanted before any stream is. reset() takes every stream of the
 * controller with it, whoever owns them: a program with a live stream uses
 * that stream's stop() instead.
 */
template <DmaV2Chip C, uint8_t n>
struct DmaV2 {
    static_assert(C::template dma_present<n>(),
                  "brio Dma: this device has no such DMA controller (they are numbered from ONE)");

    DmaV2() = delete;

    static constexpr uint8_t instance = n;
    static constexpr uint8_t streams = DmaV2Regs::stream_count;
    static constexpr bool memory_to_memory = C::template dma_memory_to_memory<n>();

    [[gnu::always_inline]] static DmaV2Regs::Block<typename C::Word>& regs() { return C::template dma_regs<n>(); }

    static void bus_clock(bool on) { C::template dma_clock<n>(on); }
    static bool bus_clock() { return C::template dma_clock<n>(); }

    /// Open the gate and leave every register at its reset value.
    static void init() { reset(); }

    /// Every register of THIS CONTROLLER back to its reset value, the gate
    /// left open. Another controller is untouched.
    static void reset() {
        bus_clock(true);
        C::template dma_reset<n>();
    }

    /// The status registers whole: streams 0 to 3, and 4 to 7.
    static uint32_t low_flags() { return regs().LISR; }
    static uint32_t high_flags() { return regs().HISR; }

    /// Where stream `s`'s group of flags starts in its register (10.5.1).
    static constexpr uint32_t flag_shift(uint8_t s) { return DmaV2Regs::flags_at(s); }

    /// Stream `s`'s five flags, shifted down to DmaFlag's positions.
    static uint32_t stream_flags(uint8_t s) {
        const uint32_t bank = s < 4u ? regs().LISR : regs().HISR;
        return (bank >> flag_shift(s)) & DmaFlag::all;
    }

    /// Clear some of stream `s`'s flags. Writing 1 clears and writing 0
    /// changes nothing, so this is one store and never a read and a store:
    /// safe in a handler while another stream's owner does the same.
    static void clear(uint8_t s, uint32_t mask) {
        const uint32_t bits = (mask & DmaFlag::all) << flag_shift(s);
        if (s < 4u) {
            regs().LIFCR = bits;
        } else {
            regs().HIFCR = bits;
        }
    }

    /// The interrupt line stream `s` reports on.
    static constexpr typename C::Irq irq(uint8_t s) { return C::template dma_irq<n>(s); }
};

// ---- the stream ---------------------------------------------------------------

/**
 * DmaStream<n, s>: one stream of controller n, numbered as the silicon
 * numbers it, 0 to 7.
 *
 * THE ENABLE DISCIPLINE IS THE CHAPTER'S. 10.3.17's first step: clear EN,
 * read it back until it is 0, and clear every flag the last block left
 * before setting EN again. load() is that sequence, and the verbs that write
 * a configuring register refuse outright while EN reads 1.
 *
 * A BLOCK CAN BE SUSPENDED AND RESUMED, and it is the caller's to drive:
 * 10.3.14 says to read SxNDTR once the disable has come down, adjust the
 * addresses, write the remainder and enable again. progress() and the
 * address setters are what that needs; no verb here does it, because only
 * the caller knows how its addresses advance.
 */
template <DmaV2Chip C, uint8_t n, uint8_t s>
class DmaV2Stream {
    using Cr = DmaV2Regs::Cr;
    using Fcr = DmaV2Regs::Fcr;

public:
    static_assert(C::template dma_present<n>(), "brio DmaStream: this device has no such DMA controller");
    static_assert(s < DmaV2Regs::stream_count,
                  "brio DmaStream: a controller has EIGHT streams, numbered 0 to 7");

    DmaV2Stream() = delete;

    using Block = DmaV2<C, n>;
    using Priority = typename C::DmaPriority;
    using Config = DmaV2Config<Priority>;
    using Transfer = DmaV2Transfer<Priority>;

    static constexpr uint8_t controller = n;
    static constexpr uint8_t index = s;
    static constexpr bool memory_to_memory_capable = Block::memory_to_memory;

    /// The stream's six registers.
    [[gnu::always_inline]] static DmaV2Regs::Stream<typename C::Word>& regs() { return Block::regs().stream[s]; }

    static constexpr typename C::Irq irq() { return Block::irq(s); }

    // -- enable ------------------------------------------------------------

    static bool enabled() { return (regs().CR & Cr::en) != 0u; }

    /**
     * Set EN, in a store of its own (10.3.17's last step), and read nothing
     * back: the file header's second fact says why. It answers true always.
     * The one refusal the silicon can make here - a threshold the memory
     * burst does not divide - is refused by configure() before the store; a
     * caller that wants to know whether the stream is running asks enabled()
     * or the flags later, as a handler or a poll would anyway.
     */
    static bool enable() {
        std::atomic_signal_fence(std::memory_order_seq_cst);   // dma_v2_detail::run() says why
        regs().CR = regs().CR | Cr::en;
        return true;
    }

    /**
     * Clear EN AND WAIT FOR IT TO READ 0. The stream first ends the transfer
     * in progress and, when it writes memory, flushes its FIFO there; TCIF
     * rises for that end as for any other (10.3.14), so a caller that reads
     * the flags after this sees a completion that is an abort.
     *
     * False when EN still reads 1 after `spins` reads: the stream is then
     * not safe to program.
     */
    static bool abort(uint32_t spins = dma_disable_spins) {
        regs().CR = regs().CR & ~Cr::en;
        while (enabled()) {
            if (spins-- == 0u) {
                return false;
            }
        }
        return true;
    }

    // -- configuration -----------------------------------------------------

    /**
     * Write SxCR's configuration fields and SxFCR. REFUSED while the stream
     * is enabled, and for a combination table 49 or table 50 forbids:
     * nothing is written in either case.
     *
     * The interrupt enables are NOT touched: arm() owns them, so a
     * reconfiguration cannot disarm a handler by omission.
     */
    static bool configure(const Config& c) {
        if (!dma_v2_config_valid(c, memory_to_memory_capable)) {
            return false;
        }
        Block::bus_clock(true);
        if (enabled()) {
            return false;
        }
        const uint32_t armed_cr = regs().CR & cr_enables;
        const uint32_t armed_fcr = regs().FCR & Fcr::feie;
        // SxFCR first: while DMDIS is 0 the hardware forces PBURST to 0 (10.5.5).
        regs().FCR = armed_fcr | dma_v2_fifo_word(c);
        regs().CR = armed_cr | dma_v2_control_word(c);
        return true;
    }

    static uint32_t control() { return regs().CR; }
    static uint32_t fifo_control() { return regs().FCR; }

    /// The mode bits a caller may want to ASK about rather than remember.
    /// Each is a read of SxCR or SxFCR, and so not for the cycles right after
    /// an enable (the file header's second fact).
    static uint8_t channel() { return static_cast<uint8_t>(Cr::chsel.in(regs().CR)); }
    static bool circular() { return (regs().CR & Cr::circ) != 0u; }
    static Priority priority() { return static_cast<Priority>(Cr::pl.in(regs().CR)); }
    static bool double_buffer() { return (regs().CR & Cr::dbm) != 0u; }
    static bool flow_controlled() { return (regs().CR & Cr::pfctrl) != 0u; }
    /// True while the FIFO is bypassed.
    static bool direct_mode() { return (regs().FCR & Fcr::dmdis) == 0u; }
    static DmaDirection direction() { return static_cast<DmaDirection>(Cr::dir.in(regs().CR)); }
    static DmaFifoStatus fifo_status() { return static_cast<DmaFifoStatus>(Fcr::fs.in(regs().FCR)); }

    /// The count and the three addresses, each written only with the stream
    /// disabled: false, and nothing written, otherwise. They are for a stream
    /// that has been prepared, and do not open the controller's gate: a store
    /// behind a closed one is lost, and the answer is true all the same.
    static bool set_count(uint16_t count) { return set(regs().NDTR, count); }
    static bool set_peripheral(volatile void* address) { return set(regs().PAR, C::dma_address(address)); }
    static bool set_memory(volatile void* address) { return set(regs().M0AR, C::dma_address(address)); }
    static bool set_memory1(volatile void* address) { return set(regs().M1AR, C::dma_address(address)); }

    static uint16_t count() { return static_cast<uint16_t>(regs().NDTR); }

    // -- the double buffer -------------------------------------------------

    /// SxCR.CT: which memory the stream is using now, flipped by the
    /// hardware at every end of a block.
    static bool current_target_is_m1() { return (regs().CR & Cr::ct) != 0u; }

    /**
     * Replace the half the stream is NOT using, without stopping it - the
     * one write into an address register that a running stream allows
     * (10.3.9): SxM1AR while CT is 0, SxM0AR while CT is 1. The wrong one
     * raises TEIF and stops the stream, so this verb takes the address for
     * the idle half, reads CT once and writes whichever register that is.
     * False, and nothing written, on a stream that is not in double-buffer
     * mode.
     *
     * CALL IT SOON AFTER TCIF, as the chapter advises: the target has just
     * changed, and a whole block passes before it changes again. A block
     * that ended between this verb's read and its store would make the store
     * the wrong one, and nothing here can prevent it.
     */
    static bool set_idle_buffer(volatile void* address) {
        const uint32_t cr = regs().CR;
        if ((cr & Cr::dbm) == 0u) {
            return false;
        }
        const uint32_t v = C::dma_address(address);
        if ((cr & Cr::ct) != 0u) {
            regs().M0AR = v;
        } else {
            regs().M1AR = v;
        }
        return true;
    }

    // -- loading -----------------------------------------------------------

    /**
     * The whole configuration procedure of 10.3.17 up to but NOT including
     * the enable: stop the stream, wait for EN to come down, clear every
     * flag the last block left, then the addresses, the count, SxFCR and
     * SxCR. False, and nothing touched, for a transfer the rules refuse;
     * false too when the stream did not stop, its interrupt enables down.
     *
     * The enables armed are taken down with EN and put back at the end: the
     * stop raises TCIF (10.3.14), and under a standing TCIE the handler would
     * hear of an end that the block it stops never had.
     *
     * Separate from load() because a peripheral may have to be set up once
     * the stream is ready and before it is enabled.
     */
    static bool prepare(const Transfer& t) {
        if (!dma_v2_transfer_valid<C>(t, memory_to_memory_capable)) {
            return false;
        }
        Block::bus_clock(true);
        auto& r = regs();
        const uint32_t armed_cr = r.CR & cr_enables;
        r.CR = r.CR & ~cr_enables & ~Cr::en;
        if (!abort()) {
            return false;
        }
        clear(DmaFlag::all);
        r.PAR = C::dma_address(t.peripheral);
        r.M0AR = C::dma_address(t.memory);
        if (t.memory1 != nullptr) {
            r.M1AR = C::dma_address(t.memory1);
        }
        r.NDTR = t.count;
        if (!configure(t.config)) {
            return false;
        }
        r.CR = r.CR | armed_cr;
        return true;
    }

    /// prepare() and then the enable: the sequence that leaves the stream
    /// running. False when anything in the transfer was refused, and nothing
    /// is enabled then; a stream that dies after its enable says so in its
    /// flags (TEIF), not here.
    static bool load(const Transfer& t) { return prepare(t) && enable(); }

    /// Start a stream that has been prepared.
    static bool trigger() { return enable(); }

    // -- flags and interrupts ----------------------------------------------

    /// Where this stream's group sits in its status register: a constant, so
    /// the two verbs below are a load and a shift, and a store.
    static constexpr uint32_t flag_shift = Block::flag_shift(s);

    /// This stream's five flags, at DmaFlag's positions.
    [[gnu::always_inline]] static uint32_t flags() {
        if constexpr (s < 4u) {
            return (Block::regs().LISR >> flag_shift) & DmaFlag::all;
        } else {
            return (Block::regs().HISR >> flag_shift) & DmaFlag::all;
        }
    }
    static bool flag(uint32_t mask) { return (flags() & mask) != 0u; }
    /// One store, safe from any context (Dma<n>::clear() says why).
    [[gnu::always_inline]] static void clear(uint32_t mask) {
        if constexpr (s < 4u) {
            Block::regs().LIFCR = (mask & DmaFlag::all) << flag_shift;
        } else {
            Block::regs().HIFCR = (mask & DmaFlag::all) << flag_shift;
        }
    }

    /**
     * The five interrupt enables, `mask` in DmaFlag's bits: four are in SxCR
     * and one, the FIFO error's, in SxFCR.
     *
     * WITH THE STREAM DISABLED, which the caller sees to: 10.5.5 forbids
     * writing either register while EN reads 1, and a block that ended
     * between this verb's read of SxCR and its store would have EN written
     * back as one. stop() disarms a running stream. The caller clears a flag
     * before arming its enable, as prepare() does, or the enable raises an
     * interrupt at once (10.4). It opens the controller's gate: an enable
     * armed before the first load() stands.
     */
    static void arm(uint32_t mask, bool on) {
        uint32_t bits = 0;
        if ((mask & DmaFlag::complete) != 0u) {
            bits |= Cr::tcie;
        }
        if ((mask & DmaFlag::half) != 0u) {
            bits |= Cr::htie;
        }
        if ((mask & DmaFlag::transfer_error) != 0u) {
            bits |= Cr::teie;
        }
        if ((mask & DmaFlag::direct_mode_error) != 0u) {
            bits |= Cr::dmeie;
        }
        Block::bus_clock(true);
        typename C::Guard guard;
        if (bits != 0u) {
            regs().CR = on ? (regs().CR | bits) : (regs().CR & ~bits);
        }
        if ((mask & DmaFlag::fifo_error) != 0u) {
            regs().FCR = on ? (regs().FCR | Fcr::feie) : (regs().FCR & ~Fcr::feie);
        }
    }

    static uint32_t armed() {
        const uint32_t cr = regs().CR;
        uint32_t mask = 0;
        if ((cr & Cr::tcie) != 0u) {
            mask |= DmaFlag::complete;
        }
        if ((cr & Cr::htie) != 0u) {
            mask |= DmaFlag::half;
        }
        if ((cr & Cr::teie) != 0u) {
            mask |= DmaFlag::transfer_error;
        }
        if ((cr & Cr::dmeie) != 0u) {
            mask |= DmaFlag::direct_mode_error;
        }
        if ((regs().FCR & Fcr::feie) != 0u) {
            mask |= DmaFlag::fifo_error;
        }
        return mask;
    }

    /**
     * The stream's ISR BODY: read this stream's flags, keep the ARMED ones,
     * clear exactly those, hand them back. A flag whose enable is off stays
     * where it is: the hardware raises HTIF whether or not HTIE is on, and a
     * body that swallowed it would consume a flag its owner polls for.
     */
    [[gnu::always_inline]] static uint32_t isr() {
        const uint32_t pending = flags() & armed();
        if (pending != 0u) {
            clear(pending);
        }
        return pending;
    }

    // -- progress ----------------------------------------------------------

    /**
     * Where the current block has got to. `programmed` is the count the
     * caller wrote - or dma_flow_control_count where the peripheral is the
     * flow controller, the subtraction being 10.3.15's own formula.
     */
    static DmaProgress progress(uint16_t programmed) {
        const uint16_t remaining = count();
        return DmaProgress{remaining, static_cast<uint16_t>(remaining > programmed ? 0u : programmed - remaining)};
    }

    /**
     * Stop the stream and put its flags and interrupt enables back: after
     * this it is safe to program again.
     *
     * ONE STORE disarms and disables. Clearing EN on a running stream ends
     * the block with TCIF (10.3.14); with TCIE cleared in the same store that
     * TCIF raises nothing, where an abort under a standing TCIE would enter
     * the stream's vector and report a block that never completed. A disarm
     * of its own before the abort would write a running stream's SxCR, and
     * could write EN back as one; this store writes EN only as zero. The load
     * and the store are masked, a handler may be writing SxCR too.
     *
     * Then EN is waited down, FEIE cleared and every flag cleared. An
     * interrupt already pending for a flag raised before the store still
     * enters its handler: an owner drops its block in flight before it calls
     * this, as the engines below do.
     */
    static void stop() {
        Block::bus_clock(true);
        {
            typename C::Guard guard;
            regs().CR = regs().CR & ~(Cr::en | cr_enables);
        }
        for (uint32_t spins = dma_disable_spins; enabled() && spins != 0u; --spins) {
        }
        arm(DmaFlag::fifo_error, false);
        clear(DmaFlag::all);
    }

private:
    static constexpr uint32_t cr_enables = Cr::tcie | Cr::htie | Cr::teie | Cr::dmeie;

    static bool set(typename C::Word& word, uint32_t value) {
        if (enabled()) {
            return false;
        }
        word = value;
        return true;
    }
};

// ---- the engines: what they share ------------------------------------------------

/**
 * EVERY ENGINE BELOW HAS TWO MOMENTS.
 *
 *   arm()    is the BINDING, once: the clock gate, the stream stopped, the
 *            peripheral's register (SxPAR), the FIFO (SxFCR), and SxCR's
 *            configuration word - the channel, the direction, the level, the
 *            interrupt enables - written and KEPT IN THE ENGINE, because a
 *            block's start needs it.
 *   a start  writes what a block changes: the flags cleared, the memory
 *            address, the count, EN. SxCR is compared with the word the
 *            block needs and stored only when it differs, the beat and the
 *            memory increment being the block's own: a run of bytes after a
 *            run of bytes stores nothing there.
 *
 * A BLOCK'S START NEVER WAITS. An engine's stream between two blocks is
 * already stopped, because the hardware clears EN at the end of a block that
 * is not circular (10.3.13) and at a transfer error (10.5.5), and the verbs
 * that stop it wait for EN themselves. So a start reads SxCR ONCE, before
 * anything is stored, and refuses if EN still stands; it reads nothing after
 * the store that sets EN (the file header's second fact).
 *
 * THE BEAT IS THE RUN'S OWN ELEMENT. `Elem` is the WIDEST beat a binding
 * allows, the width of the register the stream is pointed at, and a start is
 * overloaded on every narrower one: one engine takes the byte runs of an SPI
 * in 8-bit frames and the half-word runs of the same SPI in 16-bit frames. A
 * run whose address is not aligned on its beat is refused (10.3.6).
 *
 * DIRECT MODE for the two transport engines: one item moves on each request,
 * with one preloaded towards the peripheral (10.3.12), which is what a
 * peripheral's register wants; the FIFO would put table 49's rules on every
 * run length, and hold received items back until its threshold.
 *
 * STOPPING AN ENGINE WHILE ITS INTERRUPT IS ALIVE. The interrupt that ends a
 * block can enter at any instruction of abandon() or stop(), and its handler
 * may start the next block. So an engine is marked before its stream is
 * touched, a start asked for under the mark is refused and touches nothing,
 * and the mark comes down after the last register is written. A stop inside
 * another (a handler's, under the program's) leaves the mark to the outer
 * one.
 */
namespace dma_v2_detail {

/// The SxCR enables a choice of events stands for: the end and the transfer
/// error, the transfer error alone, or, for a chip that has a third choice,
/// nothing.
template <typename C>
constexpr uint32_t enables(typename C::DmaIrq irq) {
    using Cr = DmaV2Regs::Cr;
    return irq == C::dma_irq_end ? (Cr::tcie | Cr::teie) : irq == C::dma_irq_error ? static_cast<uint32_t>(Cr::teie) : 0u;
}
/// The same choice as the flags service() reports.
template <typename C>
constexpr uint32_t flags(typename C::DmaIrq irq) {
    return irq == C::dma_irq_end     ? (DmaFlag::complete | DmaFlag::transfer_error)
           : irq == C::dma_irq_error ? DmaFlag::transfer_error
                                     : 0u;
}

/// The engines' ISR body: this stream's flags, those the binding armed (the
/// engine's own record: SxCR is not read), cleared and handed back. One load
/// of the status register and, when something is pending, one store.
template <typename Stream>
[[gnu::always_inline]] inline uint32_t service(uint32_t armed) {
    const uint32_t pending = Stream::flags() & armed;
    if (pending != 0u) {
        Stream::clear(pending);
    }
    return pending;
}

/// A run the count can carry, from memory aligned on its beat.
template <typename C, typename T>
[[gnu::always_inline]] inline bool run_ok(const volatile T* first, size_t count) {
    return first != nullptr && count != 0u && count <= DmaV2Regs::Ndtr::ndt.mask && C::beat_aligned(first, sizeof(T));
}

/// A block's start, first half: the one read of SxCR, before every store.
/// False when the stream still runs, and nothing written; else SxCR holds
/// the block's word, EN clear, and the flags of the last block are gone.
template <typename Stream>
[[gnu::always_inline]] inline bool settle(uint32_t want) {
    const uint32_t now = Stream::regs().CR;
    if ((now & DmaV2Regs::Cr::en) != 0u) {
        return false;
    }
    if (now != want) {
        Stream::regs().CR = want;
    }
    Stream::clear(DmaFlag::all);
    return true;
}
/// The second half: the block, and EN. Nothing reads SxCR after it. What the
/// engine remembers of the block it has stored by now, for a block of one
/// item may be over before the next instruction. And so has the program what
/// it put into the block: SxM0AR takes an address as a number and the stores
/// here are volatile, which orders them among themselves and not after the
/// program's plain ones, so a compiler fence stands before EN - with a start
/// inlined, GCC drops what the program stored into the block when it stores
/// there again after the block's end.
template <typename Stream>
[[gnu::always_inline]] inline void run(uint32_t want, uint32_t address, size_t count) {
    auto& r = Stream::regs();
    r.M0AR = address;
    r.NDTR = static_cast<uint32_t>(count);
    std::atomic_signal_fence(std::memory_order_seq_cst);
    r.CR = want | DmaV2Regs::Cr::en;
}

}  // namespace dma_v2_detail

// ---- the byte-transport engines ------------------------------------------------

/**
 * DmaTxEngine<n, s, ch, Elem> - "drain a run of memory into a peripheral's
 * data register".
 *
 * The engine owns a stream and nothing else: the peripheral's data address is
 * handed in at arm() by whoever owns the peripheral, so this type knows
 * nothing of USARTs and serves an SPI or a DAC unchanged.
 *
 * THE CLAIM IS ITS OWN VERB. start() is claim() and the block's start. A
 * transport whose two contexts can race for the stream (a print in the loop,
 * the completion handler starting the ring's next run) masks claim() alone,
 * a test and a set, and calls start_claimed() with the mask off: a claimed
 * stream has no block in flight, so no completion can run under the start.
 * mark_busy() is the set without the test, for an owner whose own state
 * already says no block of its is in flight. Nor is there a block for
 * abandon() between the two: it is for what a start has started, and a
 * handler that calls it on its peripheral's word alone is kept out from the
 * claim to start_claimed()'s return.
 */
template <typename C, uint8_t n, uint8_t s, uint8_t ch, typename Elem = uint8_t>
class DmaV2TxEngine {
    using Stream = DmaV2Stream<C, n, s>;
    using Cr = DmaV2Regs::Cr;

public:
    static_assert(ch < dma_v2_channels, "brio DmaTxEngine: a stream chooses between EIGHT channels, 0 to 7");
    static_assert(sizeof(Elem) == 1 || sizeof(Elem) == 2 || sizeof(Elem) == 4,
                  "brio DmaTxEngine: the element type is the widest bus access - 1, 2 or 4 bytes");

    DmaV2TxEngine() = delete;

    static constexpr bool present = true;
    static constexpr uint8_t controller = n;
    static constexpr uint8_t stream = s;
    static constexpr uint8_t channel = ch;
    /// The WIDEST beat this binding takes; start() takes every narrower one.
    static constexpr DmaWidth width = dma_width_of<Elem>();
    using element = Elem;

    /// The bits service() reports, published BY THE ENGINE so a driver that
    /// owns one never has to name DmaFlag, or include this file's stream
    /// types, to read the answer.
    static constexpr uint8_t flag_complete = DmaFlag::complete;
    static constexpr uint8_t flag_half = DmaFlag::half;
    static constexpr uint8_t flag_error = DmaFlag::transfer_error;
    static constexpr uint8_t flag_fifo_error = DmaFlag::fifo_error;

    /**
     * The stream's ISR BODY: its flags, those the binding armed, cleared and
     * handed back. IT ACTS ON NOTHING. What a completion or an error means is
     * the owner's to decide, with complete() and abandon(), because only the
     * owner can see its peripheral's state.
     */
    [[gnu::always_inline]] static uint8_t service() {
        return static_cast<uint8_t>(dma_v2_detail::service<Stream>(st_.irq_flags));
    }

    /// The binding: `data` is the register the runs are poured into, `irqs`
    /// what the stream interrupts for. A block in flight is dropped, counted
    /// as nothing; the stream's interrupt line is enabled, or disabled when
    /// `irqs` asks for nothing. A setup verb. The level is by default the one
    /// of a peripheral that waits for its stream and loses nothing; a DAC
    /// does lose, its trigger finding no sample ready, so a program that
    /// plays one beside copies on the same controller names a higher one.
    static void arm(volatile void* data, typename C::DmaPriority priority = C::dma_level_waits,
                    typename C::DmaIrq irqs = C::dma_irq_end) {
        const bool under_another = take_end();
        Stream::stop();
        st_.data = data;
        st_.control = dma_v2_control_word(DmaV2Config<typename C::DmaPriority>{
                          .channel = ch,
                          .direction = DmaDirection::memory_to_peripheral,
                          .memory_increment = false,   // the block's own, at its start
                          .priority = priority}) |
                      dma_v2_detail::enables<C>(irqs);
        st_.irq_flags = static_cast<uint8_t>(dma_v2_detail::flags<C>(irqs));
        bind();
        if (st_.irq_flags == 0u) {
            C::Interrupts::disable(Stream::irq());
        } else {
            C::Interrupts::enable(Stream::irq());
        }
        give_back(under_another);
    }

    /// The claim: take the stream for one block, or answer false because a
    /// block holds it or a stop is under way. A test and a set and nothing
    /// else, the one step a caller with two racing contexts masks; it masks
    /// nothing itself.
    [[gnu::always_inline]] static bool claim() {
        if (st_.busy) {
            return false;
        }
        st_.busy = true;
        return true;
    }

    /// claim()'s second half, the flag set with no test: for an owner that
    /// knows no block of its is in flight (an I2C host, whose tenures end
    /// their blocks). A start_claimed() must follow, which takes the flag
    /// down if it refuses. From the engine's owner, in the one context that
    /// starts its blocks.
    [[gnu::always_inline]] static void mark_busy() { st_.busy = true; }

    /// Start moving `run`: claim() and the block's start. The buffer is the
    /// CALLER'S and must stay put until complete() reports the block. False,
    /// and nothing started, when a block holds the stream, the run is empty
    /// or longer than SxNDTR counts, its address is not aligned on its beat,
    /// or the stream had not stopped.
    [[gnu::always_inline]] static bool start(std::span<const uint8_t> run) {
        return claim() && launch(run.data(), run.size(), Cr::minc);
    }
    [[gnu::always_inline]] static bool start(std::span<const uint16_t> run)
        requires(sizeof(Elem) >= 2)
    {
        return claim() && launch(run.data(), run.size(), Cr::minc);
    }
    [[gnu::always_inline]] static bool start(std::span<const uint32_t> run)
        requires(sizeof(Elem) >= 4)
    {
        return claim() && launch(run.data(), run.size(), Cr::minc);
    }

    /// The block's start on a stream the caller has already claimed or
    /// marked busy; the flag is given back if the start is refused. False,
    /// and nothing touched, under an abandon() or a stop() this call
    /// interrupted, which a mark_busy() does not see.
    [[gnu::always_inline]] static bool start_claimed(std::span<const uint8_t> run) {
        return !st_.ending && launch(run.data(), run.size(), Cr::minc);
    }
    [[gnu::always_inline]] static bool start_claimed(std::span<const uint16_t> run)
        requires(sizeof(Elem) >= 2)
    {
        return !st_.ending && launch(run.data(), run.size(), Cr::minc);
    }
    [[gnu::always_inline]] static bool start_claimed(std::span<const uint32_t> run)
        requires(sizeof(Elem) >= 4)
    {
        return !st_.ending && launch(run.data(), run.size(), Cr::minc);
    }

    /**
     * The same block from ONE CELL, sent `length` times: the memory pointer
     * does not move. What a full-duplex bus needs for the transmit side of a
     * READ: the clock has to run, so something must be shifted out, and the
     * dummy is one element of the caller's that stays put for the whole
     * block. The cell's type is the beat.
     */
    [[gnu::always_inline]] static bool start_fixed(const uint8_t* cell, uint16_t length) {
        return claim() && launch(cell, length, 0u);
    }
    [[gnu::always_inline]] static bool start_fixed(const uint16_t* cell, uint16_t length)
        requires(sizeof(Elem) >= 2)
    {
        return claim() && launch(cell, length, 0u);
    }
    [[gnu::always_inline]] static bool start_fixed(const uint32_t* cell, uint16_t length)
        requires(sizeof(Elem) >= 4)
    {
        return claim() && launch(cell, length, 0u);
    }

    /// The block ended - called from the stream's handler when its
    /// completion flag is up, or by an owner that has proof of the end from
    /// elsewhere in a context no handler of this engine preempts. Returns the
    /// elements the block carried, so the owner can release exactly that much
    /// of its ring; 0 when no block runs or abandon() or stop() has already
    /// taken its end.
    static uint16_t complete() {
        if (!st_.busy || st_.ending) {
            return 0;
        }
        const uint16_t moved = st_.in_flight;
        st_.in_flight = 0;
        st_.busy = false;   // last: a claim may follow at once
        return moved;
    }

    static bool busy() { return st_.busy; }
    static uint16_t in_flight() { return st_.busy ? st_.in_flight : 0u; }
    static DmaProgress progress() { return Stream::progress(st_.in_flight); }

    /**
     * Throw away the block in flight and free the stream, the binding written
     * back. THE CALLER DECIDES, because only the peripheral's owner can read
     * the flags that make "dead" a fact rather than a timeout. What is lost
     * is the untransmitted tail, and it is counted in faults().
     *
     * Exactly one of complete() and abandon() ends a block. The decision - a
     * block running, its end not taken, the end taken, the fault counted -
     * is made with interrupts masked, because abandon() runs in the program
     * (a host's recover()) beside a handler's complete(), and in handlers
     * beside the program. The work, the stream's stop and the binding, runs
     * unmasked with the engine still busy, so nothing claims it and a
     * complete() meanwhile reports nothing. False, and nothing done, when no
     * block runs or its end is already taken.
     */
    static bool abandon() {
        {
            typename C::Guard guard;
            if (!st_.busy || st_.ending) {
                return false;
            }
            st_.ending = true;
            st_.faults = st_.faults + 1u;
        }
        Stream::stop();
        bind();
        give_back(false);
        return true;
    }

    static uint32_t faults() { return st_.faults; }
    static void clear_faults() { st_.faults = 0; }

    /// Stop the stream and forget the block in flight, counted as nothing;
    /// the binding stands, and the next start() writes the configuration word
    /// back, enables included. The owner's verb when it puts its peripheral
    /// away, and to be called BEFORE the peripheral is switched off (10.3.17's
    /// warning). Until it returns, a completion that raced it reports nothing
    /// through complete() and claim() answers false.
    static void stop() {
        const bool under_another = take_end();
        Stream::stop();
        give_back(under_another);
    }

private:
    template <typename T>
    [[gnu::always_inline]] static bool launch(const T* first, size_t count, uint32_t increment) {
        const uint32_t want = st_.control | dma_beat_word(dma_width_of<T>()) | increment;
        if (!dma_v2_detail::run_ok<C>(first, count) || !dma_v2_detail::settle<Stream>(want)) {
            st_.busy = false;
            return false;
        }
        st_.in_flight = static_cast<uint16_t>(count);
        dma_v2_detail::run<Stream>(want, C::dma_address(first), count);
        return true;
    }

    /// The block in flight dropped and its end taken, so nothing claims the
    /// engine and complete() reports nothing. True when a stop that was
    /// interrupted has them already.
    static bool take_end() {
        typename C::Guard guard;
        const bool under_another = st_.ending;
        st_.busy = true;
        st_.ending = true;
        return under_another;
    }

    /// The engine free again. Under one guard: a handler that found it free
    /// between these stores would start a block and lose its end.
    static void give_back(bool under_another) {
        if (under_another) {
            return;
        }
        typename C::Guard guard;
        st_.in_flight = 0;
        st_.ending = false;
        st_.busy = false;
    }

    /// The binding's registers, on a stopped stream.
    static void bind() {
        auto& r = Stream::regs();
        r.PAR = C::dma_address(st_.data);
        r.FCR = 0u;   // direct mode, FEIE clear
        r.CR = st_.control;
    }

    /// The engine's state in ONE object, so a block's start loads one base
    /// address and reaches every field by an offset from it.
    struct State {
        uint32_t control;             ///< SxCR's binding word, EN and the beat clear
        volatile void* data;          ///< what SxPAR points at
        volatile uint32_t faults;     ///< abandon() runs in handlers too
        volatile uint16_t in_flight;  ///< written by a start, taken by complete() in the handler
        uint8_t irq_flags;            ///< what service() reports
        volatile bool busy;
        /// The running block's end is taken: complete() reports nothing until
        /// the engine is given back.
        volatile bool ending;
    };
    static inline State st_{};
};

/**
 * DmaRxEngine<n, s, ch, Elem> - "fill memory from a peripheral's data
 * register", in TWO SHAPES.
 *
 * THE ONE-SHOT SHAPE is the transmit engine's two moments mirrored:
 * arm(data, priority, interrupts) is the binding, start(run) a block. It is
 * what a BOUNDED block wants: the data phase of a bus read, a block of
 * conversions. A receive block completes only when the run FILLS, which on an
 * idle line may be never, so its owner may also ASK, with take(), what has
 * arrived since the last question: one load of SxNDTR and a subtraction, for
 * SxNDTR may be read at any time (10.5.6). An owner that starts runs does so
 * from one context.
 *
 * THE CIRCULAR SHAPE is what an UNBOUNDED stream wants, a serial line. Under
 * CIRC the count "is automatically reloaded ... and the DMA requests continue
 * to be served" (10.3.8), the memory pointer back at SxM0AR, so a stream
 * pointed at a whole ring never stops and never needs a start again.
 * arm(data, ring, priority) is therefore the binding AND the only start there
 * is. From then on the engine is the PRODUCER of util/ring.hpp's
 * HardwareRing, a RingCounter:
 *
 *  - remaining() is SxNDTR, read live: the elements still to come in the
 *    current lap. In direct mode an item taken from the peripheral is
 *    "immediately drained and stored into the destination" (10.3.6), and
 *    the count's decrement is the last of a transfer's three operations
 *    (10.3.2), so the count says only what memory already holds;
 *  - laps() counts the laps the stream's handler has reported through
 *    service_ring() since the binding, every completion being the end of a
 *    lap. It lags the counter by the handler's latency, and leads it only by
 *    the lap service_ring() counts for both marks found at one entry
 *    (util/ring.hpp's ring_laps_of_marks()), which the view reads as an
 *    overrun.
 *
 * The half mark and the full one both interrupt, always. They are the receive
 * edge of a byte stream with no silence in it, and they tell a handler held
 * past half a lap from one served in time: a flag latches any number of
 * wraps, so a handler held for more than a lap finds one TCIF for two of
 * them, and the half mark beside it is what gives that away.
 *
 * What the circular shape cannot do is stop for a consumer that has not
 * caught up: the stream writes over what was not read, and the view counts
 * that as its overrun. take(), full(), capacity() and taken() are the
 * one-shot shape's and answer nothing useful in the other.
 */
template <typename C, uint8_t n, uint8_t s, uint8_t ch, typename Elem = uint8_t>
class DmaV2RxEngine {
    using Stream = DmaV2Stream<C, n, s>;
    using Cr = DmaV2Regs::Cr;

public:
    static_assert(ch < dma_v2_channels, "brio DmaRxEngine: a stream chooses between EIGHT channels, 0 to 7");
    static_assert(sizeof(Elem) == 1 || sizeof(Elem) == 2 || sizeof(Elem) == 4,
                  "brio DmaRxEngine: the element type is the widest bus access - 1, 2 or 4 bytes");

    DmaV2RxEngine() = delete;

    static constexpr bool present = true;
    static constexpr uint8_t controller = n;
    static constexpr uint8_t stream = s;
    static constexpr uint8_t channel = ch;
    /// The WIDEST beat this binding takes; start() takes every narrower one.
    static constexpr DmaWidth width = dma_width_of<Elem>();
    using element = Elem;

    static constexpr uint8_t flag_complete = DmaFlag::complete;
    static constexpr uint8_t flag_half = DmaFlag::half;
    static constexpr uint8_t flag_error = DmaFlag::transfer_error;
    static constexpr uint8_t flag_fifo_error = DmaFlag::fifo_error;

    /// The one-shot shape's ISR BODY, the transmit engine's: this stream's
    /// armed flags, cleared and handed back, acting on nothing.
    [[gnu::always_inline]] static uint8_t service() {
        return static_cast<uint8_t>(dma_v2_detail::service<Stream>(st_.irq_flags));
    }

    /// The circular shape's ISR BODY: service(), and the marks it reports
    /// COUNTED as laps. The full mark alone is one lap, the half mark alone
    /// none, and both at one entry two, one more than they prove: the handler
    /// was held past half a lap, the wraps it missed are unknown, and the lap
    /// counted beyond them makes the view's next look an overrun and a skip,
    /// never a lap handed out as the stream. Its own verb, so the one-shot
    /// shape's owners pay nothing for a count they have no use for; whoever
    /// bound the ring binds the vector to this one.
    [[gnu::always_inline]] static uint8_t service_ring() {
        const uint32_t pending = dma_v2_detail::service<Stream>(st_.irq_flags);
        if (pending != 0u) {
            // Stored only when it moves: the half mark alone, every other
            // entry, costs a test and a branch and no store.
            const uint32_t laps =
                ring_laps_of_marks((pending & DmaFlag::half) != 0u, (pending & DmaFlag::complete) != 0u);
            if (laps != 0u) {
                st_.laps = st_.laps + laps;
            }
        }
        return static_cast<uint8_t>(pending);
    }

    /// THE ONE-SHOT BINDING: `data` is the register the blocks are filled
    /// from, `irqs` what the stream interrupts for. Whatever the stream was
    /// doing is stopped and forgotten; the stream's interrupt line is
    /// enabled, or disabled when `irqs` asks for nothing. A setup verb. The
    /// level is by default the one of a peripheral that loses data when its
    /// stream is starved.
    static void arm(volatile void* data, typename C::DmaPriority priority = C::dma_level_loses,
                    typename C::DmaIrq irqs = C::dma_irq_end) {
        const bool under_another = put_away();
        bind(data, priority, dma_v2_detail::enables<C>(irqs), dma_v2_detail::flags<C>(irqs));
        if (st_.irq_flags == 0u) {
            C::Interrupts::disable(Stream::irq());
        } else {
            C::Interrupts::enable(Stream::irq());
        }
        st_.stopping = under_another;
    }

    /**
     * THE CIRCULAR BINDING, which is also the stream's only start: `ring` is
     * the caller's WHOLE storage, filled from its first element lap after lap
     * for as long as the binding stands, `data` the register it is filled
     * from. The half mark, the end and the transfer error interrupt, and the
     * stream's vector must call service_ring().
     *
     * False, and nothing touched, for a ring that is empty, longer than
     * SxNDTR counts (65535) or not aligned on its element. A stream that is
     * running is stopped first, so calling it again restarts the ring at its
     * first element with laps() at zero: the moment to clear() the
     * HardwareRing over the same storage.
     */
    static bool arm(volatile void* data, std::span<uint8_t> ring,
                    typename C::DmaPriority priority = C::dma_level_loses) {
        return arm_ring(data, ring.data(), ring.size(), priority);
    }
    static bool arm(volatile void* data, std::span<uint16_t> ring,
                    typename C::DmaPriority priority = C::dma_level_loses)
        requires(sizeof(Elem) >= 2)
    {
        return arm_ring(data, ring.data(), ring.size(), priority);
    }
    static bool arm(volatile void* data, std::span<uint32_t> ring,
                    typename C::DmaPriority priority = C::dma_level_loses)
        requires(sizeof(Elem) >= 4)
    {
        return arm_ring(data, ring.data(), ring.size(), priority);
    }

    /// SxNDTR, live: the elements still to come in the current lap of the
    /// circular shape, or in the current block of the one-shot one.
    [[gnu::always_inline]] static uint32_t remaining() { return static_cast<uint16_t>(Stream::regs().NDTR); }

    /// The laps service_ring() has counted since the binding.
    [[gnu::always_inline]] static uint32_t laps() { return st_.laps; }

    /// True while the stream runs no block at all: it filled up, it failed,
    /// or it was never started. A read of SxCR: not in the cycles right after
    /// a start (the file header's second fact).
    static bool idle() { return !Stream::enabled(); }

    /// Point the stream at a run of free memory and start filling it. False,
    /// and nothing touched, for a run the transmit engine would refuse, while
    /// the stream runs, and until an abandon() or a stop() this call
    /// interrupted has returned.
    [[gnu::always_inline]] static bool start(std::span<uint8_t> run) {
        return launch(run.data(), run.size(), Cr::minc);
    }
    [[gnu::always_inline]] static bool start(std::span<uint16_t> run)
        requires(sizeof(Elem) >= 2)
    {
        return launch(run.data(), run.size(), Cr::minc);
    }
    [[gnu::always_inline]] static bool start(std::span<uint32_t> run)
        requires(sizeof(Elem) >= 4)
    {
        return launch(run.data(), run.size(), Cr::minc);
    }

    /**
     * `length` elements into ONE CELL, thrown away: the memory pointer does
     * not move. What a full-duplex bus needs for the receive side of a WRITE:
     * every frame clocked out brings one back, and a receiver left unread
     * would overrun. The cell's type is the beat.
     */
    [[gnu::always_inline]] static bool start_discard(uint8_t* cell, uint16_t length) {
        return launch(cell, length, 0u);
    }
    [[gnu::always_inline]] static bool start_discard(uint16_t* cell, uint16_t length)
        requires(sizeof(Elem) >= 2)
    {
        return launch(cell, length, 0u);
    }
    [[gnu::always_inline]] static bool start_discard(uint32_t* cell, uint16_t length)
        requires(sizeof(Elem) >= 4)
    {
        return launch(cell, length, 0u);
    }

    /// How many elements have arrived since the last take(). One load of
    /// SxNDTR; nothing is suspended and nothing can be refused, so the return
    /// is a plain number. Asked in one context, the one that starts the runs,
    /// or with the handler that does either masked: what was counted is read
    /// and then stored, and an end served in between would be counted twice.
    static uint16_t take() {
        const uint16_t capacity = st_.capacity;
        if (capacity == 0u) {
            return 0;
        }
        const uint16_t remaining = Stream::count();
        const uint16_t filled = remaining > capacity ? capacity : static_cast<uint16_t>(capacity - remaining);
        const uint16_t taken = st_.taken;
        if (filled <= taken) {
            return 0;
        }
        st_.taken = filled;
        return static_cast<uint16_t>(filled - taken);
    }

    /// True once the run is full and taken: the owner must hand over a new
    /// one or the peripheral piles its own losses up.
    static bool full() { return st_.capacity != 0u && st_.taken >= st_.capacity; }
    static uint16_t capacity() { return st_.capacity; }
    static uint16_t taken() { return st_.taken; }

    /// Give up the run or the ring in flight, counted, and leave the stream
    /// stopped with its one-shot binding written back. A ring is started
    /// again by arm(). From any context.
    static bool abandon() {
        increment_masked<typename C::Guard>(st_.faults);   // a handler counts here too
        const bool under_another = put_away();
        bind();
        st_.stopping = under_another;
        return true;
    }

    static uint32_t faults() { return st_.faults; }
    static void clear_faults() { st_.faults = 0; }

    /// Stop the stream and forget the run or the ring, counted as nothing;
    /// a one-shot binding stands for the next start(). The owner's verb when
    /// it puts its peripheral away, and to be called BEFORE the peripheral is
    /// switched off (10.3.17's warning).
    ///
    /// The run may end while the stream is being stopped, and its handler
    /// enter to chain the next: until the verb returns, start() and
    /// start_discard() answer false there, so the stream is stopped when the
    /// verb returns.
    static void stop() { st_.stopping = put_away(); }

private:
    template <typename T>
    [[gnu::always_inline]] static bool launch(T* first, size_t count, uint32_t increment) {
        const uint32_t want = st_.control | dma_beat_word(dma_width_of<T>()) | increment;
        if (!dma_v2_detail::run_ok<C>(first, count) || st_.stopping || !dma_v2_detail::settle<Stream>(want)) {
            return false;
        }
        st_.capacity = static_cast<uint16_t>(count);
        st_.taken = 0;
        dma_v2_detail::run<Stream>(want, C::dma_address(first), count);
        return true;
    }

    /// The circular binding: the one-shot binding, then the ring's address
    /// and length, SxCR with CIRC, the increment and the beat, and EN in a
    /// store of its own. CIRC is not kept in the binding word: a start(run)
    /// after a transfer error stopped the ring is an ordinary block.
    template <typename T>
    static bool arm_ring(volatile void* data, T* first, size_t count, typename C::DmaPriority priority) {
        if (!dma_v2_detail::run_ok<C>(first, count)) {
            return false;
        }
        const bool under_another = put_away();
        bind(data, priority, dma_v2_detail::enables<C>(C::dma_irq_end) | Cr::htie,
             dma_v2_detail::flags<C>(C::dma_irq_end) | DmaFlag::half);
        const uint32_t word = st_.control | dma_beat_word(dma_width_of<T>()) | Cr::minc | Cr::circ;
        Stream::regs().CR = word;
        C::Interrupts::enable(Stream::irq());
        dma_v2_detail::run<Stream>(word, C::dma_address(first), count);
        st_.stopping = under_another;
        return true;
    }

    /// The stream stopped and what it was filling forgotten, a start refused
    /// from the first store on. The answer is what the caller stores into
    /// `stopping` when it has finished: the mark as it was found, so a stop
    /// in a handler leaves it standing for the one it interrupted.
    static bool put_away() {
        const bool under_another = st_.stopping;
        st_.stopping = true;
        Stream::stop();
        st_.capacity = 0;
        st_.taken = 0;
        return under_another;
    }

    /// The binding composed and written, on a stopped stream.
    static void bind(volatile void* data, typename C::DmaPriority priority, uint32_t enables, uint32_t flags) {
        st_.data = data;
        st_.control = dma_v2_control_word(DmaV2Config<typename C::DmaPriority>{
                          .channel = ch,
                          .direction = DmaDirection::peripheral_to_memory,
                          .memory_increment = false,   // the block's own, at its start
                          .priority = priority}) |
                      enables;
        st_.irq_flags = static_cast<uint8_t>(flags);
        bind();
    }
    static void bind() {
        auto& r = Stream::regs();
        r.PAR = C::dma_address(st_.data);
        r.FCR = 0u;   // direct mode, FEIE clear
        r.CR = st_.control;
        st_.laps = 0;
    }

    /// One object, for the transmit engine's reason.
    struct State {
        uint32_t control;             ///< SxCR's binding word, EN and the beat clear
        volatile void* data;          ///< what SxPAR points at
        volatile uint32_t faults;     ///< abandon() runs in handlers too
        volatile uint32_t laps;       ///< written by the handler, read by the ring's consumer
        volatile uint16_t capacity;   ///< the run's length, 0 for none
        volatile uint16_t taken;
        uint8_t irq_flags;            ///< what service() reports
        volatile bool stopping;       ///< the stream is being put away: a start refuses
    };
    static inline State st_{};
};

/**
 * DmaCopyEngine<n, s> - copy and fill, memory to memory, on one stream of a
 * controller that can: no request paces it, the stream starts on EN and runs
 * until its count is out (10.3.6).
 *
 * THE ELEMENT IS THE BEAT. copy() and fill() count ELEMENTS of a type one
 * bus access wide, and the stream moves them as beats of that width at both
 * ports: a block of pixels as half-words, a block of words as words. An
 * address not aligned on its element is refused (10.3.6).
 *
 * THE FIFO, BECAUSE DIRECT MODE IS FORBIDDEN HERE (10.3.12), and it buys the
 * BURST: sixteen bytes a burst on each port - a word INCR4, a half-word
 * INCR8 or a byte INCR16, the one burst every beat has with a full threshold
 * (table 49). A port bursts only from a sixteen-byte boundary: a burst must
 * not cross a 1 Kbyte one (10.3.11), and sixteen bytes from a sixteen-byte
 * boundary cannot. A port whose address is not on one moves single beats.
 *
 * FILL is a copy whose source does not move: the stream reads the caller's
 * CELL, one element in memory, at every beat, single, because an
 * incrementing burst has no meaning on a fixed address.
 *
 * NO INTERRUPT AND NO READ OF SxCR. The end of a block is read in the status
 * register by busy(), one load, harmless at any distance from the enable. A
 * start asks busy() and nothing else: a block that ended, by TCIF or by TEIF,
 * has cleared EN (10.3.13, 10.5.5).
 *
 * Blocks are started from one context, the owner's; busy() and abandon()
 * may be called from any.
 */
template <uint8_t n, uint8_t s>
struct DmaCopyOwner {};   // the tag a copy owns its stream by (util/dma_owner.hpp)

template <typename C, uint8_t n, uint8_t s>
class DmaV2CopyEngine {
    static_assert(C::template dma_memory_to_memory<n>(),
                  "brio DmaCopyEngine: this controller cannot move memory to memory - its "
                  "peripheral port, the source of such a block, is not connected to the bus "
                  "matrix (RM0090 10.3.6, figures 33 and 34 note 1: DMA2 alone)");
    // No request paces a copy, so the engine is its stream's owner: the tag
    // DmaCopyOwner<n, s> claims it for the whole image (util/dma_owner.hpp),
    // and a transport or a claimed stream on the same number does not
    // compile. A bare DmaTxEngine there claims nothing, so only the program's
    // own claim beside it would be refused.
    static_assert(dma_claim<DmaSlotId<n, s>, DmaCopyOwner<n, s>>);

    using Stream = DmaV2Stream<C, n, s>;
    using Cr = DmaV2Regs::Cr;
    using Config = DmaV2Config<typename C::DmaPriority>;

    template <typename T>
    static constexpr bool beat =
        std::is_same_v<T, uint8_t> || std::is_same_v<T, uint16_t> || std::is_same_v<T, uint32_t>;

public:
    DmaV2CopyEngine() = delete;

    static constexpr uint8_t controller = n;
    static constexpr uint8_t stream = s;

    /// The binding: the gate, the stream stopped, the FIFO at a full
    /// threshold, the configuration word kept, the stream's interrupt line
    /// disabled. A setup verb. The level is by default the lowest: no request
    /// paces a copy, it asks for the bus at every burst of its block.
    static void arm(typename C::DmaPriority priority = C::dma_level_copy) {
        st_.control = dma_v2_control_word(Config{
            .direction = DmaDirection::memory_to_memory,
            .memory_increment = true,
            .priority = priority});
        Stream::stop();
        Stream::regs().FCR = dma_v2_fifo_word(Config{.use_fifo = true, .fifo_threshold = DmaFifoThreshold::full});
        Stream::regs().CR = st_.control;
        C::Interrupts::disable(Stream::irq());
        st_.busy = false;
    }

    /// `count` elements from `src` to `dst`, memcpy's shape (no overlap), the
    /// element the beat. Returns once the block is started, without waiting
    /// for it: both arrays are lent to the stream until busy() answers false.
    /// False, and nothing started, while a block runs, for a null address, an
    /// empty block or one past SxNDTR's 65535, or for an address not aligned
    /// on its element.
    template <typename T>
        requires beat<T>
    static bool copy(T* dst, const T* src, uint32_t count) {
        return launch(dst, src, count, Cr::pinc);
    }

    /// `count` copies of the element at `cell` from `dst` on: a clear, a
    /// rectangle of pixels. The cell is read by the stream at every beat: it
    /// stays put until busy() answers false.
    template <typename T>
        requires beat<T>
    static bool fill(T* dst, const T* cell, uint32_t count) {
        return launch(dst, cell, count, 0u);
    }

    /// True while the last block runs. One load of the status register, and
    /// the block's end taken when it shows there; a transfer error is counted
    /// in faults(). Waits for nothing: a poll loop is the caller's.
    static bool busy() {
        return st_.busy && ((Stream::flags() & ended) == 0u || !end());
    }

    /// Stop a running block where it is, the FIFO flushed into the
    /// destination first, and free the engine. The block is lost and counted
    /// in faults(); false when none ran, or another abandon() has it.
    static bool abandon() {
        {
            typename C::Guard guard;
            if (st_.ending || !st_.busy || take()) {
                return false;
            }
            st_.ending = true;
            st_.faults = st_.faults + 1u;
        }
        Stream::stop();
        Stream::regs().CR = st_.control;
        typename C::Guard guard;
        st_.ending = false;
        st_.busy = false;
        return true;
    }

    /// Blocks a transfer error ended (a bus error at either port, 10.3.18) or
    /// abandon() threw away.
    static uint32_t faults() { return st_.faults; }

private:
    static constexpr uint32_t ended = DmaFlag::complete | DmaFlag::transfer_error;

    /// The end busy() saw, taken once: two contexts may ask at one time. The
    /// flags of a block being abandoned are abandon()'s.
    static bool end() {
        typename C::Guard guard;
        return !st_.busy || (!st_.ending && take());
    }
    /// Under the caller's guard: whether the block that runs has ended, and
    /// if so the engine freed.
    static bool take() {
        const uint32_t f = Stream::flags();
        if ((f & ended) == 0u) {
            return false;
        }
        if ((f & DmaFlag::transfer_error) != 0u) {
            st_.faults = st_.faults + 1u;
        }
        st_.busy = false;
        return true;
    }

    template <typename T>
    static bool launch(T* dst, const T* src, uint32_t count, uint32_t source_increment) {
        if (!dma_v2_detail::run_ok<C>(src, count) || !dma_v2_detail::run_ok<C>(dst, count) || busy()) {
            return false;
        }
        const uint32_t to = C::dma_address(dst);
        const uint32_t from = C::dma_address(src);
        // Sixteen bytes a burst at every beat: INCR4 words, INCR8 half-words,
        // INCR16 bytes.
        constexpr DmaWidth w = dma_width_of<T>();
        constexpr uint32_t burst = static_cast<uint32_t>(sizeof(T) == 4u   ? DmaBurst::incr4
                                                         : sizeof(T) == 2u ? DmaBurst::incr8
                                                                           : DmaBurst::incr16);
        uint32_t cr = st_.control | source_increment | dma_beat_word(w);
        if (source_increment != 0u && (from & 15u) == 0u) {
            cr |= Cr::pburst.of(burst);
        }
        if ((to & 15u) == 0u) {
            cr |= Cr::mburst.of(burst);
        }
        // The last block's flags go before the engine is busy again, and busy
        // and EN are one step: a busy() or an abandon() in a handler finds no
        // block, or the one that runs.
        auto& r = Stream::regs();
        Stream::clear(DmaFlag::all);
        r.PAR = from;
        r.M0AR = to;
        r.NDTR = count;
        r.CR = cr;
        std::atomic_signal_fence(std::memory_order_seq_cst);   // dma_v2_detail::run() says why
        typename C::Guard guard;
        st_.busy = true;
        r.CR = cr | Cr::en;
        return true;
    }

    /// One object, for the transmit engine's reason.
    struct State {
        uint32_t control;          ///< SxCR's binding word, the block's fields clear
        volatile uint32_t faults;
        volatile bool busy;
        volatile bool ending;      ///< abandon() has the block that runs
    };
    static inline State st_{};
};

} // namespace brio
