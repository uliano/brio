/*
 * gpdma_v1.hpp
 *
 * ST's general purpose direct memory access controller (GPDMA), version 1,
 * for a program that wants data moved without the CPU: a serial line
 * landing in a ring, a run of memory poured into a peripheral's data
 * register, a block of memory copied or filled.
 *
 * One driver for every chip that carries this version of the block. What
 * the block is - its registers (brio/st/regs/gpdma_v1.hpp), its FIFOs, its
 * arbiter, its sequences - is here, written from RM0481 ch. 16, whose
 * section numbers these are. What a chip decides around it - where the
 * controllers sit, their gates and interrupt lines, which channel has which
 * FIFO, which addresses share a slave of the bus matrix, the numbers of the
 * requests - comes from the chip's table, the parameter `C` of everything
 * below, and GpdmaV1Chip says what a table states. A program names neither: it
 * includes its family's dma.hpp (brio/stm32h5/dma.hpp), which gives the
 * types here the names every brio target uses, and they are the names of
 * this comment. Most programs meet it only as the engine template arguments
 * of a transport (stm32h5/usart.hpp's Uart); the smallest use of its own
 * is a copy:
 *
 *     using Copier = brio::DmaCopyEngine<1, 4>;   // GPDMA1's channel 4
 *     Copier::arm();
 *     if (Copier::copy(frame_out, frame_in, 1024u)) {   // 1024 uint32_t
 *         while (Copier::busy()) { }
 *     }   // busy() answering false is a compiler fence: frame_out reads next
 *
 * A channel has one owner for the whole image, checked when the program
 * compiles (util/dma_owner.hpp, docs/design/dma.md "The ownership rule"):
 * a transport claims the engines in its slots for its requests, a copy
 * engine its channel for its own tag; a program that arms an engine by
 * hand, or drives a DmaChannel itself, writes the claim beside it.
 *
 * It holds four layers. In brio a driver is a TASK over a RESOURCE
 * (docs/design/overview.md, "A driver is a task over a resource"): the
 * resource is the bare instance - its registers, its identity as a type,
 * no policy - and a task is the layer that owns the instance's whole
 * configuration for one use and that a program or a transport calls. Here
 * the first two layers are resources and the last two tasks:
 *
 *   Dma<n>                the controller (GpdmaV1 below): its gate and
 *                         reset, and the masked interrupt status of its
 *                         eight channels (GPDMA_MISR);
 *   DmaChannel<n, ch>     one channel's register file (GpdmaV1Channel), its
 *                         class from the chip's table (an 8- or a 32-byte
 *                         FIFO, 2D addressing on 6 and 7), 16.4.4's suspend
 *                         and reset, the flags, and a raw block (DmaBlock) a
 *                         program or a suite programs field by field;
 *   DmaTxEngine / DmaRxEngine
 *                         the two tasks a transport wants (GpdmaV1TxEngine,
 *                         GpdmaV1RxEngine): drain a run into a peripheral
 *                         (bound once, a block four stores), fill a run
 *                         from one (a one-shot block eight stores and a
 *                         load); and the receive engine's second shape, a
 *                         ring the channel fills lap after lap through a
 *                         one-word linked list, its producer index the
 *                         channel's own destination address;
 *   DmaLoopEngine         the player (GpdmaV1LoopEngine): one table poured
 *                         into a peripheral for ever (a DAC's waveform), the
 *                         receive ring's one-word item turned round to
 *                         restore the source address at every lap;
 *   DmaCopyEngine         the task memory wants (GpdmaV1CopyEngine): copy and
 *                         fill, memory to memory on a software request, in
 *                         bursts of half the channel's FIFO.
 *
 * (An engine is a task that owns one channel and moves a run - a buffer
 * and its length - per block.)
 *
 * Who calls what. The bindings - an engine's arm(), DmaChannel's load()
 * and reset(), Dma<n>'s init() and reset() - are setup verbs, for main or
 * the owner's setup; DmaChannel::reset(), the engines' stop() and
 * abandon() and the receive ring's start() wait for a running channel to
 * suspend (16.4.4) or to end its block, at most `dma_suspend_spins` turns.
 * No block start waits. The transmit engine's start reads no register of
 * the channel: it refuses while the engine's own busy flag says a block is
 * in flight. The receive engine's one-shot start reads CxCR once and the
 * copy engine's CxCR and CxSR, to refuse while the channel runs and, for
 * the copy, to find a transfer error standing. Interrupts are masked for a
 * few instructions alone, where abandon() and stop() decide who ends a
 * block and count it; an engine's claim() is the test-and-set a transport
 * with two racing contexts masks itself. The ISR bodies (the engines' service())
 * are called by the program's handler for the channel's own vector - one
 * line a channel - and nowhere else. A run handed to a
 * start, and the cell of a fill or a fixed start, is the caller's and is
 * lent to the channel until the block ends, which nothing checks. What the
 * program stored there before a start is in memory when the channel runs:
 * every engine's start has a compiler fence (std::atomic_signal_fence, no
 * instruction) before the store of EN, for the channel's registers are
 * volatile, which orders them among themselves and not after the program's
 * plain stores.
 *
 * The controller's shape, and what each part of it costs (the inventory is
 * docs/st/gpdma_v1.md's, "The silicon's offer, and what this driver
 * takes"):
 *
 *  - EVERY TRANSFER GOES THROUGH THE CHANNEL'S FIFO (16.4.10: "a single
 *    transfer operation mode: the FIFO mode"): a source burst into it over
 *    one master port, a destination burst out of it over the port
 *    CxTR1.DAP names, pipelined. So BNDT, the count of source bytes still
 *    to read, falls AHEAD of what memory holds: CxSR.FIFOL is the
 *    difference ("to know how many data have been transferred to the
 *    destination", 16.8.8's note). The
 *    receive engines read their progress from CxDAR instead, which
 *    advances "after each completed destination burst" (16.8.15): an
 *    element counted there is in memory.
 *  - A REQUEST ON ANY CHANNEL. CxTR2.REQSEL takes table 142's number,
 *    with no multiplexer in front; the transport supplies it, so this
 *    file knows nothing about USARTs. One request on two enabled channels
 *    is forbidden and not reported (16.8.11's caution): the ownership
 *    check's second direction.
 *  - THE REGISTER FILE IS WRITTEN WITH EN CLEAR, and EN clears itself at
 *    the end of a block, at an error, and at a reset (16.8.9): writing 0
 *    to EN is ignored, so a running channel is stopped by 16.4.4's
 *    suspend-then-reset and by nothing else.
 *  - A RING NEEDS NO CPU BETWEEN LAPS. 16.4.13: a linked-list item that
 *    points at itself and updates CxDAR alone (CxLLR.UDA, LA its own
 *    offset, ULL clear) restores the destination after every block, and
 *    BNDT is "internally restored with the programmed value" (16.8.12);
 *    the item is one word, the ring's first address, read over the port
 *    CxCR.LAP names.
 *  - FOUR LEVELS, TWO TIERS (16.4.11): the family's DmaPriority
 *    (stm32h5/dma_engine.hpp) says how the engines use them.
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
#include "st/regs/gpdma_v1.hpp"
#include "util/dma_owner.hpp"
#include "util/ring.hpp"

namespace brio {

/**
 * What the driver asks of a chip beyond StChip: the controllers of a
 * family. The STM32H5's is Stm32h5Gpdma (brio/stm32h5/dma.hpp), the host's
 * SimGpdma, each checked by a static_assert beside its definition. The
 * answers are templates on the controller's and the channel's numbers, so
 * each is a compile-time constant but for the last two.
 */
template <typename C>
concept GpdmaV1Chip =
    StChip<C> &&
    requires {
        /// Every event of a channel silent, for an owner that polls it.
        { C::DmaIrq::none } -> std::convertible_to<typename C::DmaIrq>;
        { C::DmaIrq::error_only } -> std::convertible_to<typename C::DmaIrq>;
        { C::DmaIrq::complete_and_error } -> std::convertible_to<typename C::DmaIrq>;
        /// The four levels, each enumerator's value CxCR.PRIO's code.
        requires static_cast<uint8_t>(C::DmaPriority::low_weight_low) == 0u;
        requires static_cast<uint8_t>(C::DmaPriority::low_weight_mid) == 1u;
        requires static_cast<uint8_t>(C::DmaPriority::low_weight_high) == 2u;
        requires static_cast<uint8_t>(C::DmaPriority::high) == 3u;
    } &&
    requires(bool on, const volatile void* at, uint32_t a, uint32_t b) {
        /// The controller itself: whether the chip has it and it is this
        /// version, where its registers are.
        { C::template present<1>() } -> std::same_as<bool>;
        { C::template regs<1>() } -> std::same_as<GpdmaV1Regs::Block<typename C::Word>&>;
        /// Its bus clock gate, written and read, and its reset pulse.
        C::template bus_clock<1>(on);
        { C::template bus_clock<1>() } -> std::same_as<bool>;
        C::template reset<1>();
        /// Channel 0 of controller 1: its interrupt line, its FIFO in bytes,
        /// whether it has the second dimension's registers (table 140).
        { C::template irq<1, 0>() } -> std::same_as<typename C::Irq>;
        { C::template fifo_bytes<1, 0>() } -> std::same_as<uint8_t>;
        { C::template two_d<1, 0>() } -> std::same_as<bool>;
        /// An address as the controller's masters put it on the bus.
        { C::address(at) } -> std::same_as<uint32_t>;
        /// Whether two addresses are on one slave of the bus matrix, as far
        /// as a copy's choice of ports cares (GpdmaV1CopyEngine).
        { C::one_slave(a, b) } -> std::same_as<bool>;
    };

// ---- vocabulary ---------------------------------------------------------------------

/// CxTR1.SDW_LOG2 / DDW_LOG2 (16.8.10): the width of one beat, the code
/// its base-two logarithm. 11 (a double word) is a setting error.
enum class DmaWidth : uint8_t {
    byte = 0,
    half = 1,
    word = 2,
};

constexpr uint8_t dma_width_bytes(DmaWidth w) { return static_cast<uint8_t>(1u << static_cast<uint8_t>(w)); }

template <typename T>
constexpr DmaWidth dma_width_of() {
    static_assert(sizeof(T) == 1 || sizeof(T) == 2 || sizeof(T) == 4,
                  "brio DMA: a beat is 1, 2 or 4 bytes (CxTR1's width codes)");
    return sizeof(T) == 1 ? DmaWidth::byte : sizeof(T) == 2 ? DmaWidth::half : DmaWidth::word;
}

/// GPDMA_CxSR's event flags, at the positions CxFCR clears them by and CxCR
/// enables their interrupts by (16.8.7 to 16.8.9), and the one-byte form an
/// engine's service() hands back: the same bits shifted down by eight (TCF,
/// bit 8, is 0x01).
struct DmaFlag {
    static constexpr uint32_t idle = GpdmaV1Regs::Csr::idlef;
    static constexpr uint32_t complete = GpdmaV1Regs::Csr::tcf;
    static constexpr uint32_t half = GpdmaV1Regs::Csr::htf;
    static constexpr uint32_t data_error = GpdmaV1Regs::Csr::dtef;
    static constexpr uint32_t link_error = GpdmaV1Regs::Csr::ulef;
    static constexpr uint32_t setting_error = GpdmaV1Regs::Csr::usef;
    static constexpr uint32_t suspended = GpdmaV1Regs::Csr::suspf;
    static constexpr uint32_t trigger_overrun = GpdmaV1Regs::Csr::tof;
    /// The three a channel stops on (16.4.17).
    static constexpr uint32_t error = data_error | link_error | setting_error;
    static constexpr uint32_t all = complete | half | error | suspended | trigger_overrun;

    /// The byte form.
    static constexpr uint8_t shift = GpdmaV1Regs::Csr::tcf.pos;
    static constexpr uint8_t byte(uint32_t f) { return static_cast<uint8_t>(f >> shift); }
};

/// The turns a stop may wait before reset() gives up: 16.4.3's suspension
/// waits for "any ongoing GPDMA transfer over its master ports", at most
/// one burst of sixteen beats on a stalled AHB slave. A turn of an STM32H5's
/// release build is one CxSR and one CxCR load (about four cycles each,
/// docs/st/gpdma_v1.md) and seven instructions with a taken branch, some
/// seventeen cycles, so 200 000 turns are some 14 ms at 250 MHz, past any
/// burst a working bus can hold.
inline constexpr uint32_t dma_suspend_spins = 200'000u;

/// The most bytes one block carries: BNDT is sixteen bits of BYTES
/// (16.8.12), whatever the beat.
inline constexpr uint32_t gpdma_max_bytes = GpdmaV1Regs::Cbr1::bndt;

namespace gpdma_detail {

/// CxCR's level bits.
template <typename Priority>
constexpr uint32_t prio_bits(Priority p) {
    return static_cast<uint32_t>(p) << GpdmaV1Regs::Ccr::prio.pos;
}

/// CxCR's enables for an engine armed with `i`: the three errors always
/// (each stops the channel, 16.4.17), the completion unless told not to.
template <typename Irq>
constexpr uint32_t irq_enables(Irq i) {
    return i == Irq::complete_and_error ? (DmaFlag::complete | DmaFlag::error)
           : i == Irq::error_only       ? DmaFlag::error
                                        : 0u;
}

/// CxTR1 with one beat width on both sides, the increments and the ports.
/// A burst length is in beats, 1..64 (SBL_1/DBL_1 hold the length less
/// one).
constexpr uint32_t tr1_word(DmaWidth source, bool source_increment, uint8_t source_beats,
                            uint8_t source_port, DmaWidth destination, bool destination_increment,
                            uint8_t destination_beats, uint8_t destination_port) {
    using Ctr1 = GpdmaV1Regs::Ctr1;
    return Ctr1::sdw_log2.of(static_cast<uint32_t>(source)) | Ctr1::sinc.of(source_increment ? 1u : 0u) |
           Ctr1::sbl_1.of(source_beats - 1u) | Ctr1::sap.of(source_port != 0u ? 1u : 0u) |
           Ctr1::ddw_log2.of(static_cast<uint32_t>(destination)) |
           Ctr1::dinc.of(destination_increment ? 1u : 0u) | Ctr1::dbl_1.of(destination_beats - 1u) |
           Ctr1::dap.of(destination_port != 0u ? 1u : 0u);
}

/// Is a run fit for one block: present, not empty, aligned on its beat
/// (16.8.14, 16.8.15: an unaligned address is a setting error) and no
/// longer than BNDT's 65535 bytes.
template <typename T>
[[gnu::always_inline]] inline bool run_ok(const volatile T* first, size_t count) {
    return first != nullptr && count != 0u && count <= gpdma_max_bytes / sizeof(T) &&
           (reinterpret_cast<uintptr_t>(first) & (sizeof(T) - 1u)) == 0u;
}

} // namespace gpdma_detail

// ---- the controller ---------------------------------------------------------------

/**
 * GpdmaV1<C, n>: the family's Dma<n>, controller n. Its own registers are the
 * TrustZone and privilege attributes, which the driver leaves at their reset
 * values (every channel nonsecure and unprivileged), and the masked
 * interrupt status.
 */
template <GpdmaV1Chip C, uint8_t n>
struct GpdmaV1 {
    static_assert(C::template present<n>(),
                  "brio Dma: this device has no such GPDMA controller, or its controller is one whose manual "
                  "this driver was not written from (the family's dma.hpp says which parts)");

    GpdmaV1() = delete;

    using Chip = C;
    using Regs = GpdmaV1Regs;

    static Regs::Block<typename C::Word>& regs() { return C::template regs<n>(); }

    /// The gate. A table whose bus needs time before the controller's
    /// registers answer waits for it in the enable.
    static void bus_clock(bool on) { C::template bus_clock<n>(on); }
    static bool bus_clock() { return C::template bus_clock<n>(); }

    /// The gate opened if it was closed, nothing else: an engine's arm()
    /// calls it, and a channel another owner runs is left running.
    static void init() {
        if (!bus_clock()) {
            bus_clock(true);
        }
    }

    /// Every channel of the controller back to its reset state, through
    /// the RCC's pulse - a setup verb for a program that owns the whole
    /// controller; an engine never calls it.
    static void reset() { C::template reset<n>(); }

    /// GPDMA_MISR: bit x set while channel x has an enabled event standing.
    static uint32_t pending() { return regs().MISR; }
};

// ---- a raw block -----------------------------------------------------------------

/**
 * One block, field by field, the family's DmaBlock: what DmaChannel::load()
 * writes. The engines
 * below build their words themselves and never use it; it is the
 * resource-level door for a program, or a suite, that programs a channel
 * by hand (and so writes the ownership claim itself).
 *
 * A burst is in beats (1..64); a burst larger than half the channel's
 * FIFO, or one that crosses a 1-Kbyte boundary, or longer than sixteen
 * beats, is cut by the hardware into smaller ones "without any user
 * constraint" (16.4.10), at the price of a re-arbitration between them.
 * Port 0 and port 1 are the controller's two AHB masters; both reach
 * every memory and peripheral (RM0481 2.1.5), and each is arbitrated
 * apart (16.4.11).
 */
template <typename Priority>
struct GpdmaV1Block {
    uint32_t source = 0;
    uint32_t destination = 0;
    uint32_t bytes = 0;   ///< BNDT: from the source, a whole number of source beats
    DmaWidth source_width = DmaWidth::byte;
    DmaWidth destination_width = DmaWidth::byte;
    bool source_increment = true;
    bool destination_increment = true;
    uint8_t source_burst = 1;
    uint8_t destination_burst = 1;
    uint8_t source_port = 0;
    uint8_t destination_port = 1;
    bool software_request = true;    ///< SWREQ: memory to memory
    uint8_t request = 0;             ///< REQSEL, table 142, when not a software request
    bool destination_request = false;   ///< DREQ: the peripheral is the destination
    Priority priority = Priority::low_weight_low;
};

/// The rules a block must meet before the channel is enabled, as
/// arithmetic - each one a setting error the channel would report
/// (16.4.17) or a field that does not hold the value: a non-zero size no
/// larger than BNDT, a whole number of source beats; each address aligned
/// on its beat; equal widths (packing and padding, PAM, are not offered
/// here); bursts of 1..64 beats.
template <typename Priority>
constexpr bool dma_block_valid(const GpdmaV1Block<Priority>& b) {
    const uint32_t sw = dma_width_bytes(b.source_width);
    const uint32_t dw = dma_width_bytes(b.destination_width);
    return b.bytes != 0u && b.bytes <= gpdma_max_bytes && (b.bytes % sw) == 0u &&
           (b.source % sw) == 0u && (b.destination % dw) == 0u && sw == dw &&
           b.source_burst >= 1u && b.source_burst <= 64u && b.destination_burst >= 1u &&
           b.destination_burst <= 64u && b.source_port <= 1u && b.destination_port <= 1u;
}

// ---- the channel -------------------------------------------------------------------

/**
 * GpdmaV1Channel<C, n, ch>: the family's DmaChannel<n, ch>, channel ch
 * (0..7) of controller n - its register file, its class (table 140), its
 * interrupt line, 16.4.4's stop, and a raw block.
 */
template <GpdmaV1Chip C, uint8_t n, uint8_t ch>
class GpdmaV1Channel {
    static_assert(ch < 8u, "brio DmaChannel: a GPDMA has eight channels, 0 to 7 (16.3.2)");
    static_assert(sizeof(GpdmaV1<C, n>) > 0u, "the controller's own checks, at the channel's name");

public:
    using Controller = GpdmaV1<C, n>;

    using Regs = GpdmaV1Regs;
    using Registers = Regs::Channel<typename C::Word>;
    using Ccr = Regs::Ccr;
    using Ctr2 = Regs::Ctr2;

    GpdmaV1Channel() = delete;

    /// Table 140: the FIFO in bytes, and whether the channel has 2D
    /// addressing.
    static constexpr uint8_t fifo_bytes = C::template fifo_bytes<n, ch>();
    static constexpr bool two_d = C::template two_d<n, ch>();

    static Registers& regs() { return C::template regs<n>().channel[ch]; }
    static constexpr typename C::Irq irq() { return C::template irq<n, ch>(); }

    static bool enabled() { return (regs().CCR & Ccr::en) != 0u; }
    static uint32_t control() { return regs().CCR; }
    /// GPDMA_CxSR whole: the flags, IDLEF and FIFOL.
    static uint32_t status() { return regs().CSR; }
    static bool idle() { return (regs().CSR & Regs::Csr::idlef) != 0u; }
    static uint32_t flags() { return regs().CSR & DmaFlag::all; }
    static void clear(uint32_t mask) { regs().CFCR = mask & DmaFlag::all; }
    /// CxSR.FIFOL: the beats of the destination width the FIFO holds -
    /// steady only on a suspended channel (16.8.8's note).
    static uint8_t fifo_level() {
        return static_cast<uint8_t>(Regs::Csr::fifol.in(regs().CSR));
    }
    /// BNDT: the source bytes still to read in the current block.
    static uint16_t remaining_bytes() { return static_cast<uint16_t>(regs().CBR1 & Regs::Cbr1::bndt); }
    static uint32_t source() { return regs().CSAR; }
    static uint32_t destination() { return regs().CDAR; }

    /**
     * Stop the channel and leave it reset (16.4.4): a running one
     * suspended first - SUSP, then CxSR.SUSPF, waited for at most `spins`
     * turns - then CxCR.RESET, which "causes the reset of the FIFO, the
     * reset of the channel internal state, the reset of the
     * GPDMA_CxCR.EN bit, and the reset of the GPDMA_CxCR.SUSP bit". A
     * disabled channel is reset at once: the reset "is effective when the
     * channel is in steady state", suspended or disabled-and-idle. A block
     * close to its end when SUSP is written completes instead: EN clears,
     * TCF rises and SUSPF never does (measured on a copy,
     * docs/st/gpdma_v1.md), so the wait ends on either. SUSP is written with EN
     * clear, which 16.8.9 ignores on a running channel, so that a block
     * that ended since CxCR was read is not enabled again. The flags are
     * cleared after. False, with the channel left suspended or running,
     * when neither came. A setup verb, and the error path's; it masks
     * nothing.
     */
    static bool reset(uint32_t spins = dma_suspend_spins) {
        Registers& r = regs();
        const uint32_t cr = r.CCR;
        if ((cr & Ccr::en) != 0u) {
            r.CCR = (cr & ~Ccr::en) | Ccr::susp;
            uint32_t i = 0;
            while ((r.CSR & Regs::Csr::suspf) == 0u && (r.CCR & Ccr::en) != 0u) {
                if (++i >= spins) {
                    return false;
                }
            }
        }
        r.CCR = (cr & ~(Ccr::en | Ccr::susp)) | Ccr::reset;
        r.CFCR = DmaFlag::all;
        return true;
    }

    /// The block written, the channel left disabled with its flags clear:
    /// TR1, TR2, BR1, SAR, DAR, LLR (0: no linked list) and CR's level.
    /// False, and nothing written, for a block dma_block_valid() refuses
    /// or a channel still enabled. enable() starts it.
    static bool load(const GpdmaV1Block<typename C::DmaPriority>& b) {
        if (!dma_block_valid(b) || enabled()) {
            return false;
        }
        Registers& r = regs();
        r.CTR1 = gpdma_detail::tr1_word(b.source_width, b.source_increment, b.source_burst, b.source_port,
                                      b.destination_width, b.destination_increment, b.destination_burst,
                                      b.destination_port);
        r.CTR2 = (b.software_request ? Ctr2::swreq : 0u) |
                 (b.destination_request ? Ctr2::dreq : 0u) |
                 Ctr2::reqsel.of(b.request);
        r.CBR1 = b.bytes;
        r.CSAR = b.source;
        r.CDAR = b.destination;
        r.CLLR = 0u;
        r.CFCR = DmaFlag::all;
        r.CCR = gpdma_detail::prio_bits(b.priority);
        return true;
    }

    /// EN set over whatever CR holds: a loaded block starts.
    static void enable() { regs().CCR = regs().CCR | Ccr::en; }
};

// ---- the transport engines --------------------------------------------------------

/**
 * GpdmaV1TxEngine<C, n, ch, Elem> - "drain a run of memory into a peripheral's
 * data register".
 *
 * The engine owns a channel and nothing else: the peripheral's data
 * address and its request (table 142) are handed in at arm() by whoever
 * owns the peripheral, so this type knows nothing about USARTs.
 *
 * TWO MOMENTS. arm() is the BINDING and runs once: the gate opened, the
 * channel reset, CxTR2 (the request, DREQ - the peripheral is the
 * destination, so "the first memory read of a ... block ... is gated by
 * the occurrence of the corresponding and selected hardware request",
 * 16.4.11), CxDAR (the peripheral's register, fixed: DINC clear), CxLLR
 * cleared, and CxCR's word - the level and the enables - kept, because
 * every block needs it back. A block start is four stores and no load of
 * the channel: CxFCR (the flags), CxSAR, CxBR1 (the size in bytes), CxCR
 * with EN. CxTR1 carries the block's beat and memory increment, and is
 * stored only when they differ from the last block's - compared with the
 * engine's own copy, never read back - so a run of bytes after a run of
 * bytes stores nothing there. The vendor's library (HAL_DMA_Start_IT over
 * DMA_SetConfig) stores six times a block - seven with a half-transfer
 * callback, eight with a suspend one - and reads CxBR1 once and CxCR two
 * to four times, every enable a read-modify-write.
 *
 * NO WAIT AND NO READ BEFORE A START. CxCR.EN clears by itself when a
 * block completes or fails (16.8.9), and the completion interrupt "notifies
 * the software that the GPDMA channel is back in idle state" (16.4.2), so
 * the engine's busy flag, taken down by complete() in that interrupt or
 * by abandon(), is the proof that the register file may be written: no
 * register is polled.
 *
 * THE BEAT IS THE ELEMENT OF THE RUN, at both ends. `Elem` is the widest
 * beat the binding allows - the width of the register the channel points
 * at - and start() is overloaded on every narrower one. Single beats at
 * both ends: the peripheral takes one element a request; on the memory
 * side a word read unpacked into bytes (CxTR1.PAM) would need a run that
 * starts on a word (16.8.14: CxSAR aligned on the source width) and is a
 * whole number of words (16.8.12: BNDT a multiple of it), which a ring's
 * runs are not, so it is declined (docs/st/gpdma_v1.md).
 *
 * THE PORTS: memory on port 1, the peripheral on port 0, so a channel's
 * source and destination bursts never queue behind each other on one
 * master (16.4.10's two pipelined bursts).
 *
 * THE CLAIM IS ITS OWN VERB, as on every family: start() is claim() and
 * the block; a transport whose thread and completion handler both start
 * blocks masks claim() alone and calls launch() unmasked - a claimed
 * channel has no block in flight, so no completion can run under the
 * programming. Nor is there a block for abandon() between the two: it is
 * for what a launch() has started, and a handler that calls it on its
 * peripheral's word alone is kept out from the claim to the launch's return.
 */
template <GpdmaV1Chip C, uint8_t n, uint8_t ch, typename Elem = uint8_t>
class GpdmaV1TxEngine {
    using Channel = GpdmaV1Channel<C, n, ch>;
    using Registers = typename Channel::Registers;
    using Ccr = GpdmaV1Regs::Ccr;
    using Ctr1 = GpdmaV1Regs::Ctr1;
    using Ctr2 = GpdmaV1Regs::Ctr2;

public:
    static_assert(sizeof(Elem) == 1 || sizeof(Elem) == 2 || sizeof(Elem) == 4,
                  "brio DmaTxEngine: the element type is the widest beat - 1, 2 or 4 bytes");

    GpdmaV1TxEngine() = delete;

    static constexpr bool present = true;
    static constexpr uint8_t controller = n;
    static constexpr uint8_t channel = ch;
    static constexpr DmaWidth width = dma_width_of<Elem>();
    using element = Elem;

    /// The bits service() reports (DmaFlag's byte form), published by the
    /// engine so its owner never names DmaFlag.
    static constexpr uint8_t flag_complete = DmaFlag::byte(DmaFlag::complete);
    static constexpr uint8_t flag_half = DmaFlag::byte(DmaFlag::half);
    static constexpr uint8_t flag_error = DmaFlag::byte(DmaFlag::error);

    /**
     * The channel's ISR BODY: its armed flags, cleared and handed back -
     * one load of CxSR and one store into CxFCR. The channel has a vector
     * of its own, so nothing else is read. It acts on nothing: what a
     * completion or an error means is the owner's to decide.
     */
    [[gnu::always_inline]] static uint8_t service() {
        Registers& r = Channel::regs();
        const uint32_t pending = r.CSR & st_.armed;
        if (pending != 0u) {
            r.CFCR = pending;
        }
        return DmaFlag::byte(pending);
    }

    /// The binding: `data` is the register the runs are poured into,
    /// `request` its number in table 142, `irq` what interrupts. Opens the
    /// controller's gate, resets the channel (DmaChannel::reset()'s wait),
    /// writes everything a block does not change and enables or disables
    /// the channel's interrupt line by `irq`. A setup verb, once per binding.
    /// `low_weight_high` by default: a peripheral a transmit channel feeds
    /// waits for it and loses nothing (DmaPriority's rule).
    static void arm(volatile void* data, uint8_t request,
                    typename C::DmaPriority priority = C::DmaPriority::low_weight_high,
                    typename C::DmaIrq irq = C::DmaIrq::complete_and_error) {
        GpdmaV1<C, n>::init();
        st_.data = C::address(data);
        st_.tr2 = Ctr2::dreq | Ctr2::reqsel.of(request);
        st_.cr = gpdma_detail::prio_bits(priority) | gpdma_detail::irq_enables(irq);
        st_.armed = gpdma_detail::irq_enables(irq);
        bind();
        if (irq == C::DmaIrq::none) {
            C::Interrupts::disable(Channel::irq());
        } else {
            C::Interrupts::enable(Channel::irq());
        }
    }

    /// The claim alone: true and the engine is the caller's, or false and
    /// a block is in flight. Not masked here.
    [[gnu::always_inline]] static bool claim() {
        if (st_.busy) {
            return false;
        }
        st_.busy = true;
        return true;
    }
    /// Give back a claim that started nothing.
    [[gnu::always_inline]] static void unclaim() {
        st_.busy = false;
        st_.in_flight = 0;
    }
    /// claim()'s second half with no test, for an owner whose own state
    /// says no block of its is in flight. A launch() must follow.
    [[gnu::always_inline]] static void mark_busy() { st_.busy = true; }

    /// Start moving `run`: claim() and the block. The buffer is the
    /// caller's until complete() reports the block. False, nothing
    /// started, while a block is in flight, for an empty run, one longer
    /// than 65535 bytes, or one not aligned on its beat.
    [[gnu::always_inline]] static bool start(std::span<const uint8_t> run) {
        return claim() && go(run.data(), run.size(), Ctr1::sinc);
    }
    [[gnu::always_inline]] static bool start(std::span<const uint16_t> run)
        requires(sizeof(Elem) >= 2)
    {
        return claim() && go(run.data(), run.size(), Ctr1::sinc);
    }
    [[gnu::always_inline]] static bool start(std::span<const uint32_t> run)
        requires(sizeof(Elem) >= 4)
    {
        return claim() && go(run.data(), run.size(), Ctr1::sinc);
    }

    /// The same block from ONE CELL sent `length` times (SINC clear): the
    /// transmit side of a full-duplex read. The cell's type is the beat.
    [[gnu::always_inline]] static bool start_fixed(const uint8_t* cell, uint16_t length) {
        return claim() && go(cell, length, 0u);
    }
    [[gnu::always_inline]] static bool start_fixed(const uint16_t* cell, uint16_t length)
        requires(sizeof(Elem) >= 2)
    {
        return claim() && go(cell, length, 0u);
    }
    [[gnu::always_inline]] static bool start_fixed(const uint32_t* cell, uint16_t length)
        requires(sizeof(Elem) >= 4)
    {
        return claim() && go(cell, length, 0u);
    }

    /// The block on an engine claimed or marked busy - start() less the
    /// claim; the flag is given back if the run is refused.
    [[gnu::always_inline]] static bool launch(std::span<const uint8_t> run) {
        return go(run.data(), run.size(), Ctr1::sinc);
    }
    [[gnu::always_inline]] static bool launch(std::span<const uint16_t> run)
        requires(sizeof(Elem) >= 2)
    {
        return go(run.data(), run.size(), Ctr1::sinc);
    }
    [[gnu::always_inline]] static bool launch(std::span<const uint32_t> run)
        requires(sizeof(Elem) >= 4)
    {
        return go(run.data(), run.size(), Ctr1::sinc);
    }

    /// The block ended - from the channel's handler on its completion
    /// flag, or by an owner holding another proof in a context no handler
    /// of this engine preempts. Returns the elements it carried, so the
    /// owner releases exactly that much of its ring; 0 when no block runs
    /// or abandon() has already taken its end (abandon()).
    static uint16_t complete() {
        if (!st_.busy || st_.ending) {
            return 0;
        }
        st_.busy = false;
        const uint16_t moved = st_.in_flight;
        st_.in_flight = 0;
        return moved;
    }

    static bool busy() { return st_.busy; }
    static uint16_t in_flight() { return st_.busy ? st_.in_flight : 0u; }

    /// The bytes of the block the channel has still to read from memory:
    /// CxBR1.BNDT (16.8.12), one load. It falls as a beat enters the
    /// channel's FIFO, ahead of the beat's write into the peripheral (16.8.8's
    /// note on FIFOL), and it stands at the block's length until the first
    /// request is served, the block's first memory read being gated by it
    /// (16.4.11). What an owner asks to learn whether the peripheral ever
    /// asked for a beat.
    static uint16_t source_left() { return Channel::remaining_bytes(); }

    /**
     * Throw away a block the silicon has stopped and free the channel,
     * counted. The channel is reset (16.4.17: after a transfer error "the
     * user must issue a channel reset ... before the user enables again
     * the same channel") and the binding written back, so the next start
     * needs nothing re-armed. Cold and out of line: the error path, never
     * flattened into a vector's body.
     *
     * Exactly one of complete() and abandon() ends a block. The decision -
     * a block running and its end not taken, the end taken, the fault
     * counted - is made with interrupts masked, because abandon() runs in
     * the program (a host's recover()) beside a handler's complete() and
     * in handlers beside the program; the reset and the binding, the work,
     * run unmasked, the engine still busy so nothing claims it, and a
     * complete() meanwhile reports nothing. False, and nothing done, when
     * no block runs or complete() took its end first.
     */
    [[gnu::noinline, gnu::cold]] static bool abandon() {
        {
            typename C::Guard guard;
            if (!st_.busy || st_.ending) {
                return false;
            }
            st_.ending = true;
            st_.faults = st_.faults + 1u;
        }
        bind();
        return true;
    }

    static uint32_t faults() { return st_.faults; }
    static void clear_faults() { st_.faults = 0; }

    /// Stop the channel (DmaChannel::reset()) and forget the block,
    /// counted as nothing; the binding is written back for the next
    /// start. The owner's verb when it puts its peripheral away. The block
    /// in flight is dropped before the channel stops, as abandon() takes its
    /// end: masked for the two stores, the engine marked busy and its end
    /// taken, so a block that completes while reset() suspends the channel
    /// (TCF instead of SUSPF, reset()'s comment) reports nothing through
    /// complete() and no claim() starts a block under the stop; bind() takes
    /// both down.
    static void stop() {
        {
            typename C::Guard guard;
            st_.busy = true;
            st_.ending = true;
        }
        bind();
    }

private:
    template <typename T>
    [[gnu::always_inline]] static bool go(const T* first, size_t count, uint32_t increment) {
        static_assert(sizeof(T) <= sizeof(Elem),
                      "brio DmaTxEngine: a beat wider than the engine's element");
        if (!gpdma_detail::run_ok(first, count)) {
            st_.busy = false;
            st_.in_flight = 0;
            return false;
        }
        Registers& r = Channel::regs();
        constexpr DmaWidth w = dma_width_of<T>();
        const uint32_t tr1 = gpdma_detail::tr1_word(w, false, 1u, 1u, w, false, 1u, 0u) | increment;
        if (tr1 != st_.tr1) {
            r.CTR1 = tr1;
            st_.tr1 = tr1;
        }
        r.CFCR = DmaFlag::all;
        r.CSAR = C::address(first);
        r.CBR1 = static_cast<uint32_t>(count * sizeof(T));
        st_.in_flight = static_cast<uint16_t>(count);
        std::atomic_signal_fence(std::memory_order_seq_cst);   // the program's stores into the run before EN
        r.CCR = st_.cr | Ccr::en;
        return true;
    }

    /// The binding written: the channel reset, then TR2, DAR, LLR, CR's
    /// word. TR1 is the first block's (the kept copy invalidated). arm(),
    /// abandon() and stop() are the same act.
    static void bind() {
        (void)Channel::reset();
        Registers& r = Channel::regs();
        r.CTR2 = st_.tr2;
        r.CDAR = st_.data;
        r.CLLR = 0u;
        r.CCR = st_.cr;
        st_.tr1 = ~0u;
        st_.in_flight = 0;
        st_.ending = false;
        st_.busy = false;
    }

    /// The engine's state in ONE object, so a block start loads one base
    /// address and reaches every field by an offset from it.
    struct State {
        uint32_t cr;               ///< CxCR's binding word, EN clear
        uint32_t tr1;              ///< CxTR1 as last stored (~0: store at the next block)
        uint32_t tr2;              ///< CxTR2: the request, DREQ
        uint32_t data;             ///< CxDAR
        uint32_t armed;            ///< the flags service() reports, at CxSR's positions
        volatile uint32_t faults;  ///< abandon() runs in handlers too; read by the thread
        volatile uint16_t in_flight;   ///< complete() zeroes it in the handler; in_flight() reads it
        volatile bool busy;
        /// abandon() has taken the running block's end: complete() reports
        /// nothing until bind() frees the channel.
        volatile bool ending;
    };
    static inline State st_{};
};

/**
 * GpdmaV1RxEngine<C, n, ch, Elem> - "fill memory from a peripheral's data
 * register", in TWO SHAPES on one binding.
 *
 * THE ONE-SHOT SHAPE fills a run and stops - the data phase of a bus read,
 * a block of conversions. arm(data, request, priority, irq) is the binding
 * (the transmit engine's, mirrored: CxSAR the peripheral's register, DREQ
 * clear). A block start reads CxCR once (a running channel refuses it) and
 * stores eight times - CxTR1, CxTR2, CxSAR, CxLLR, CxFCR, CxDAR, CxBR1 and
 * CxCR with EN - because the circular start below shares the binding and
 * writes its own CxTR1 and CxLLR over it; a start that stores only what the
 * last block changed is born with the bus hosts that measure this shape
 * (docs/st/gpdma_v1.md, "Not covered yet"). A receive
 * block completes only when the run fills, so its owner may ASK what has
 * arrived with take() - from CxDAR, the address the channel writes next,
 * which advances after each completed destination burst (16.8.15): a
 * count read there is in memory, where BNDT counts what has left the
 * peripheral for the FIFO.
 *
 * THE CIRCULAR SHAPE fills a RING for ever, and needs no CPU between laps.
 * arm(data, request, storage, priority) binds the ring's whole storage:
 * CxBR1 its length, CxDAR its first element, and a linked-list item of
 * ONE WORD - the same first address - that the channel reloads CxDAR from
 * at the end of every block (16.4.13): CxLLR names the item with UDA set,
 * every other update bit clear and LA its own offset, so "the last LLI is
 * recursive" and the channel "may never be completed" (16.4.7), and BNDT
 * is "internally restored with the programmed value" (16.8.12). The item
 * lives in the engine (`lli_`), in SRAM, within the 64 Kbytes CxLBAR names;
 * it is read over port 1, the memory port (CxCR.LAP). start() runs the
 * ring. From then on the engine is util/ring.hpp's RingCounter for
 * HardwareRing:
 *
 *  - remaining() is the ring's end less CxDAR, in elements - live, one
 *    load of the channel (and two of the engine's state, the ring's end and
 *    the shift to elements): what is yet to land in the current lap.
 *    During the link transfer it reads zero, the lap's end;
 *  - laps() counts the completions complete() was handed by the channel's
 *    handler since start(): the completion is set at the end of every
 *    block (CxTR2.TCEM = 00, block level), so the count lags the address
 *    by the handler's latency and never leads it. Between CxDAR's reload
 *    and the handler, the address says "a new lap" while laps() still
 *    counts the old one; HardwareRing reads laps() first and the address
 *    second, and adds back the lap a head that went backwards shows
 *    (util/ring.hpp's HardwareRing, "Positions, not indices"). The one
 *    lead is the lap a transport counts for both marks found at one entry
 *    (util/ring.hpp's ring_laps_of_marks()), which the view reads as an
 *    overrun.
 *
 * The half and the full marks both interrupt (HTIE, TCIE): the ring's
 * receive edge on a stream with no silence in it - "half of the source
 * block size bytes ... transferred to the destination" (16.7) raises the
 * half mark, the block's end the full one. The two marks are also what
 * tells a handler held past half a lap from one served in time, a flag
 * latching any number of wraps: the transport counts the marks of one
 * entry with util/ring.hpp's ring_laps_of_marks().
 *
 * NO PACKING ON THE MEMORY SIDE. A destination burst of words packed from
 * bytes (PAM) would hold up to three received bytes in the FIFO until a
 * fourth came, and the tail of a burst would never land: single beats of
 * the element width, so every element is in memory as soon as it arrives.
 *
 * STOPPING A RING HAS AN ORDER, the owner's: the peripheral's requests
 * first, the channel after (the USART task's release() disables the USART
 * before it stops the engines).
 */
template <GpdmaV1Chip C, uint8_t n, uint8_t ch, typename Elem = uint8_t>
class GpdmaV1RxEngine {
    using Channel = GpdmaV1Channel<C, n, ch>;
    using Registers = typename Channel::Registers;
    using Clbar = GpdmaV1Regs::Clbar;
    using Ccr = GpdmaV1Regs::Ccr;
    using Ctr1 = GpdmaV1Regs::Ctr1;
    using Ctr2 = GpdmaV1Regs::Ctr2;
    using Cllr = GpdmaV1Regs::Cllr;

public:
    static_assert(sizeof(Elem) == 1 || sizeof(Elem) == 2 || sizeof(Elem) == 4,
                  "brio DmaRxEngine: the element type is the widest beat - 1, 2 or 4 bytes");

    GpdmaV1RxEngine() = delete;

    static constexpr bool present = true;
    static constexpr uint8_t controller = n;
    static constexpr uint8_t channel = ch;
    static constexpr DmaWidth width = dma_width_of<Elem>();
    using element = Elem;

    static constexpr uint8_t flag_complete = DmaFlag::byte(DmaFlag::complete);
    static constexpr uint8_t flag_half = DmaFlag::byte(DmaFlag::half);
    static constexpr uint8_t flag_error = DmaFlag::byte(DmaFlag::error);

    /// The channel's ISR BODY (the transmit engine's).
    [[gnu::always_inline]] static uint8_t service() {
        Registers& r = Channel::regs();
        const uint32_t pending = r.CSR & st_.armed;
        if (pending != 0u) {
            r.CFCR = pending;
        }
        return DmaFlag::byte(pending);
    }

    /// THE ONE-SHOT BINDING: `data` is the register the runs are filled
    /// from, `request` its number in table 142. It leaves a ring an
    /// earlier circular arm() bound where it was, so start() with no run
    /// still runs that ring. `high` by default: a peripheral a receive
    /// channel empties overruns when starved (DmaPriority's rule).
    static void arm(volatile void* data, uint8_t request, typename C::DmaPriority priority = C::DmaPriority::high,
                    typename C::DmaIrq irq = C::DmaIrq::complete_and_error) {
        GpdmaV1<C, n>::init();
        st_.data = C::address(data);
        st_.tr2 = Ctr2::reqsel.of(request);
        st_.cr = gpdma_detail::prio_bits(priority) | gpdma_detail::irq_enables(irq);
        st_.oneshot_armed = gpdma_detail::irq_enables(irq);
        st_.armed = st_.oneshot_armed;
        st_.capacity = 0;
        st_.taken = 0;
        (void)Channel::reset();
        C::Interrupts::enable(Channel::irq());
    }

    /**
     * Bind the channel to a peripheral AND a ring's whole storage, for
     * good: the CIRCULAR shape. `storage` is the caller's array - the
     * HardwareRing's own storage - its element the beat, its length the
     * block every lap reloads (2..65535 bytes in all, a compile-time
     * fact, checked here). The channel comes out reset: start() runs the
     * ring and reports both marks and the errors through service(); a
     * start(run) is a one-shot run on the same binding that replaces the
     * ring until the next start(). `high` by default.
     */
    template <typename T, size_t N>
    static void arm(volatile void* data, uint8_t request, T (&storage)[N],
                    typename C::DmaPriority priority = C::DmaPriority::high) {
        static_assert(sizeof(T) <= sizeof(Elem),
                      "brio DmaRxEngine: a ring wider than the engine's element");
        static_assert(!std::is_const_v<T> && !std::is_volatile_v<T>,
                      "brio DmaRxEngine: the ring is plain storage the channel writes");
        static_assert(N >= 2u && N * sizeof(T) <= gpdma_max_bytes,
                      "brio DmaRxEngine: a ring of two elements up to 65535 bytes - BNDT is the "
                      "lap every block reloads, and it is sixteen bits of bytes (16.8.12)");
        arm(data, request, priority, C::DmaIrq::complete_and_error);
        constexpr DmaWidth w = dma_width_of<T>();
        st_.ring_tr1 = gpdma_detail::tr1_word(w, false, 1u, 0u, w, true, 1u, 1u);
        st_.ring_first = C::address(&storage[0]);
        st_.ring_end = st_.ring_first + static_cast<uint32_t>(N * sizeof(T));
        st_.ring_bytes = static_cast<uint16_t>(N * sizeof(T));
        st_.ring_shift = static_cast<uint8_t>(w);
        st_.ring_length = static_cast<uint16_t>(N);
        lli_ = st_.ring_first;
        st_.laps = 0;
    }

    /// The bytes of the one-shot run the channel has still to read from the
    /// peripheral: CxBR1.BNDT (16.8.12), one load. It falls as a beat is read
    /// into the channel's FIFO, ahead of the beat's write into memory, which
    /// take() counts (CxDAR, 16.8.15).
    static uint16_t source_left() { return Channel::remaining_bytes(); }

    /// True while the channel runs no block at all: a filled one-shot run,
    /// a transfer error, a reset, or no start yet. A ring never ends on
    /// its own (16.4.7), so for it idle() means an error or no start().
    /// One load of CxCR.
    static bool idle() { return !Channel::enabled(); }

    /// A one-shot run of free memory, filled from the peripheral. False
    /// for an empty run, one longer than 65535 bytes, one not aligned on
    /// its beat, while the channel runs, or in a handler that entered under
    /// a stop() or an abandon().
    static bool start(std::span<uint8_t> run) { return begin(run.data(), run.size(), Ctr1::dinc); }
    static bool start(std::span<uint16_t> run)
        requires(sizeof(Elem) >= 2)
    {
        return begin(run.data(), run.size(), Ctr1::dinc);
    }
    static bool start(std::span<uint32_t> run)
        requires(sizeof(Elem) >= 4)
    {
        return begin(run.data(), run.size(), Ctr1::dinc);
    }

    /**
     * (Re)start the RING at its first element with the lap count at zero:
     * the whole register file written - CxTR1, CxTR2, CxBR1, CxSAR, CxDAR,
     * CxLBAR, CxLLR - and EN. Once after the circular arm(); again only
     * after the channel stopped (an error, a stop()), the consumer's view
     * cleared with it. False on a binding with no ring, or a channel that
     * does not stop.
     */
    static bool start() {
        if (st_.ring_first == 0u || !Channel::reset()) {
            return false;
        }
        const uint32_t item = C::address(&lli_);
        Registers& r = Channel::regs();
        st_.laps = 0;
        st_.capacity = 0;
        st_.taken = 0;
        st_.armed = DmaFlag::complete | DmaFlag::half | DmaFlag::error;
        r.CTR1 = st_.ring_tr1;
        r.CTR2 = st_.tr2;
        r.CBR1 = st_.ring_bytes;
        r.CSAR = st_.data;
        r.CDAR = st_.ring_first;
        r.CLBAR = item & Clbar::lba;
        r.CLLR = Cllr::uda | (item & Cllr::la);
        r.CFCR = DmaFlag::all;
        // The level, LAP and the enables while EN is clear (16.8.9: "must
        // be written when EN = 0"), then EN in a store of its own.
        const uint32_t cr = st_.cr | Ccr::htie | Ccr::lap;
        r.CCR = cr;
        std::atomic_signal_fence(std::memory_order_seq_cst);   // the item above, and the program's own stores
        r.CCR = cr | Ccr::en;
        return true;
    }

    /// `length` elements into ONE CELL, thrown away (DINC clear): the
    /// receive side of a full-duplex write. take() answers nothing for it.
    static bool start_discard(uint8_t* cell, uint16_t length) { return begin(cell, length, 0u); }
    static bool start_discard(uint16_t* cell, uint16_t length)
        requires(sizeof(Elem) >= 2)
    {
        return begin(cell, length, 0u);
    }
    static bool start_discard(uint32_t* cell, uint16_t length)
        requires(sizeof(Elem) >= 4)
    {
        return begin(cell, length, 0u);
    }

    /// How many elements of the one-shot run have landed since the last
    /// take(): one load of CxDAR and a subtraction. Asked in one context, the
    /// one that starts the runs, or with the handler that does either masked:
    /// what was counted is read and then stored, and an end served in between
    /// would be counted twice.
    static uint16_t take() {
        if (st_.capacity == 0u) {
            return 0;
        }
        const uint32_t landed = (Channel::regs().CDAR - st_.run_first) >> st_.run_shift;
        const uint16_t filled = landed > st_.capacity ? st_.capacity : static_cast<uint16_t>(landed);
        if (filled <= st_.taken) {
            return 0;
        }
        const uint16_t fresh = static_cast<uint16_t>(filled - st_.taken);
        st_.taken = filled;
        return fresh;
    }

    static bool full() { return st_.capacity != 0u && st_.taken >= st_.capacity; }
    static uint16_t capacity() { return st_.capacity; }
    static uint16_t taken() { return st_.taken; }

    // -- the ring's counter (util/ring.hpp's RingCounter) ---------------------

    /// The elements still to land in the current lap: the ring's end less
    /// CxDAR, one load of the channel. In [0, length].
    [[gnu::always_inline]] static uint32_t remaining() {
        return (st_.ring_end - Channel::regs().CDAR) >> st_.ring_shift;
    }

    /// The laps completed since start(), complete()'s count. A volatile
    /// word: written by the handler, read by the consumer.
    [[gnu::always_inline]] static uint32_t laps() { return st_.laps; }

    /// The completion's verb, from the channel's handler when service()
    /// reports it: on the ring a LAP, counted - the channel has reloaded
    /// itself and nothing is re-armed. Returns the elements a lap holds.
    static uint16_t complete() {
        st_.laps = st_.laps + 1u;
        return st_.ring_length;
    }

    /// The ring's verb in the channel's handler, in place of complete(): the
    /// marks service() handed back for one entry (`f`) counted as laps - the
    /// full mark alone one, the half mark alone none, both two, one more than
    /// they prove, so a lap a held handler missed reads to the view as an
    /// overrun (util/ring.hpp's ring_laps_of_marks()). Always inline: a
    /// handler calls it.
    [[gnu::always_inline]] static void count_marks(uint8_t f) {
        st_.laps = st_.laps + ring_laps_of_marks((f & flag_half) != 0u, (f & flag_complete) != 0u);
    }

    /// Give up the block or ring in flight, counted, and leave the channel
    /// reset with its binding standing (16.4.17's reset after an error).
    /// A handler that enters meanwhile starts no run: stop()'s rule. Cold and
    /// out of line.
    [[gnu::noinline, gnu::cold]] static bool abandon() {
        increment_masked<typename C::Guard>(st_.faults);   // a handler counts here too
        put_away();
        return true;
    }

    static uint32_t faults() { return st_.faults; }
    static void clear_faults() { st_.faults = 0; }

    /// Stop the channel - the run or the ring - and forget it, counted as
    /// nothing; the binding stands for the next start(). After the
    /// peripheral's requests are stopped.
    ///
    /// The run may end while the channel is being stopped, and its handler
    /// enter to chain the next: until the verb returns, start(run) and
    /// start_discard() answer FALSE in that handler and touch nothing, so the
    /// channel is stopped when the verb returns. The ring's start() is not
    /// refused: a handler that restarts a ring is kept out by its owner.
    static void stop() { put_away(); }

private:
    /// The channel reset and the run forgotten, begin() refusing from the
    /// first store to the last. The mark is given back as it was found: an
    /// abandon() in a handler that entered under a stop() leaves it standing
    /// for the stop().
    static void put_away() {
        const bool under_another = st_.stopping;
        st_.stopping = true;
        (void)Channel::reset();
        st_.capacity = 0;
        st_.taken = 0;
        st_.stopping = under_another;
    }

    template <typename T>
    static bool begin(T* first, size_t count, uint32_t increment) {
        static_assert(sizeof(T) <= sizeof(Elem),
                      "brio DmaRxEngine: a beat wider than the engine's element");
        if (!gpdma_detail::run_ok(first, count) || st_.stopping || Channel::enabled()) {
            return false;
        }
        Registers& r = Channel::regs();
        constexpr DmaWidth w = dma_width_of<T>();
        st_.run_first = C::address(first);
        st_.run_shift = static_cast<uint8_t>(w);
        st_.capacity = increment != 0u ? static_cast<uint16_t>(count) : uint16_t{0};
        st_.taken = 0;
        st_.armed = st_.oneshot_armed;
        r.CTR1 = gpdma_detail::tr1_word(w, false, 1u, 0u, w, false, 1u, 1u) | increment;
        r.CTR2 = st_.tr2;
        r.CSAR = st_.data;
        r.CLLR = 0u;
        r.CFCR = DmaFlag::all;
        r.CDAR = st_.run_first;
        r.CBR1 = static_cast<uint32_t>(count * sizeof(T));
        std::atomic_signal_fence(std::memory_order_seq_cst);   // none of the program's stores falls into the run later
        r.CCR = st_.cr | Ccr::en;
        return true;
    }

    /// One object, for the transmit engine's reason.
    struct State {
        uint32_t cr;              ///< CxCR's binding word, EN clear
        uint32_t tr2;             ///< CxTR2: the request
        uint32_t data;            ///< CxSAR
        uint32_t armed;           ///< the flags service() reports, at CxSR's positions
        uint32_t oneshot_armed;   ///< a one-shot run's, arm()'s DmaIrq
        uint32_t ring_tr1;        ///< the ring's CxTR1
        uint32_t ring_first;      ///< the ring's first element; 0: no ring bound
        uint32_t ring_end;        ///< one past its last
        uint32_t run_first;       ///< a one-shot run's first element
        volatile uint32_t faults; ///< abandon() runs in handlers too
        /// Laps complete() counted since start(): written by the handler,
        /// read by the consumer's HardwareRing.
        volatile uint32_t laps;
        uint16_t ring_bytes;
        uint16_t ring_length;
        // Rewritten by whichever context takes or restarts (a handler's
        // abandon() among them), read back by full(), capacity(), taken().
        volatile uint16_t capacity;
        volatile uint16_t taken;
        uint8_t ring_shift;
        uint8_t run_shift;
        /// stop() or abandon() is putting the channel away: begin() refuses.
        volatile bool stopping;
    };
    static inline State st_{};
    /// The ring's linked-list item: one word, the ring's first address,
    /// which the channel reads into CxDAR at the end of every lap.
    alignas(4) static inline uint32_t lli_ = 0;
};

// ---- the player ------------------------------------------------------------------

/**
 * GpdmaV1LoopEngine<C, n, ch, Elem> - "play one table into a peripheral, for
 * ever": util/block_stream.hpp's BlockPlayer on this controller, the
 * shape a DAC waveform wants.
 *
 * THE RECEIVE RING TURNED ROUND. The channel's block is the whole table;
 * a linked-list item of ONE WORD - the table's first address - restores
 * CxSAR at the end of every block (16.4.13: CxLLR.USA set, every other
 * update bit clear, LA its own offset, so "the last LLI is recursive" and
 * the channel "may never be completed", 16.4.7), and BNDT is "internally
 * restored with the programmed value" (16.8.12). So the table repeats with
 * no CPU in the path: no re-arm from an interrupt, no window at a lap
 * boundary in which the peripheral goes unserved. The item lives in the
 * engine (`lli_`), read over port 1 (CxCR.LAP), the memory's.
 *
 * THE COMPLETION ONLY COUNTS. The transfer-complete flag rises at the end
 * of every block (CxTR2.TCEM = 00), so complete(), called from the
 * channel's handler, counts a lap; an interrupt late or masked delays the
 * COUNT, never the stream. A transfer error stops the channel in hardware
 * (16.4.17): running() then reads false, abandon() counts the fault and
 * resets the channel.
 *
 * TWO MOMENTS. arm() is the binding (the gate, the channel reset, the
 * request with DREQ - the peripheral is the destination -, the
 * peripheral's register in CxDAR, CxCR's level and enables kept); start()
 * resets the channel (DmaChannel::reset(): on a disabled channel one load
 * of CxCR and stores of CxCR and CxFCR; on a running one the suspension
 * first, a store and a bounded poll of CxSR), then writes the table's
 * block and enables in ten stores: CxTR1 (the table's beat, the memory
 * increment, memory on port 1 and the peripheral on port 0), CxTR2, CxBR1,
 * CxSAR, CxDAR, CxLBAR, CxLLR, CxFCR, CxCR twice (16.8.9: LAP and the
 * enables written while EN is clear, then EN) - besides three loads and
 * three stores of the engine's own state in SRAM, once a waveform (read in
 * the release disassembly).
 *
 * THE BEAT IS THE TABLE'S ELEMENT at both ends: equal widths (packing is
 * not offered, as on the transport engines); a DAC wants words (its
 * registers "have to be accessed by words", RM0481 30.7), so its tables
 * are uint32_t - one sample a word, or two in the DAC's double-data mode.
 *
 * THE TABLE IS LENT for as long as the channel plays it: the caller keeps
 * it in scope and unchanged (a change lands at the next pass, a tear
 * included) until stop().
 */
template <GpdmaV1Chip C, uint8_t n, uint8_t ch, typename Elem = uint32_t>
class GpdmaV1LoopEngine {
    using Channel = GpdmaV1Channel<C, n, ch>;
    using Registers = typename Channel::Registers;
    using Clbar = GpdmaV1Regs::Clbar;
    using Ccr = GpdmaV1Regs::Ccr;
    using Ctr1 = GpdmaV1Regs::Ctr1;
    using Ctr2 = GpdmaV1Regs::Ctr2;
    using Cllr = GpdmaV1Regs::Cllr;

public:
    static_assert(sizeof(Elem) == 1 || sizeof(Elem) == 2 || sizeof(Elem) == 4,
                  "brio DmaLoopEngine: the element type is the widest beat - 1, 2 or 4 bytes");

    GpdmaV1LoopEngine() = delete;

    static constexpr bool present = true;
    static constexpr uint8_t controller = n;
    static constexpr uint8_t channel = ch;
    static constexpr DmaWidth width = dma_width_of<Elem>();
    using element = Elem;

    static constexpr uint8_t flag_complete = DmaFlag::byte(DmaFlag::complete);
    static constexpr uint8_t flag_half = DmaFlag::byte(DmaFlag::half);
    static constexpr uint8_t flag_error = DmaFlag::byte(DmaFlag::error);

    /// The channel's ISR BODY (the transmit engine's): the armed flags,
    /// cleared and handed back - one load of CxSR, one store into CxFCR.
    [[gnu::always_inline]] static uint8_t service() {
        Registers& r = Channel::regs();
        const uint32_t pending = r.CSR & st_.armed;
        if (pending != 0u) {
            r.CFCR = pending;
        }
        return DmaFlag::byte(pending);
    }

    /// The binding: `data` the register every beat is written to, `request`
    /// its number in table 142. Opens the controller's gate, resets the
    /// channel (DmaChannel::reset()'s wait), keeps everything a table does
    /// not change, and enables or disables the channel's interrupt line by
    /// `irq`. A setup verb. `low_weight_high` by default: a paced output
    /// that waits for its beat (DmaPriority's rule) - a DAC whose request
    /// goes unserved until the next trigger reports an underrun, so a
    /// program that loads the controllers heavily ranks it `high`.
    static void arm(volatile void* data, uint8_t request,
                    typename C::DmaPriority priority = C::DmaPriority::low_weight_high,
                    typename C::DmaIrq irq = C::DmaIrq::complete_and_error) {
        GpdmaV1<C, n>::init();
        st_.data = C::address(data);
        st_.tr2 = Ctr2::dreq | Ctr2::reqsel.of(request);
        st_.cr = gpdma_detail::prio_bits(priority) | gpdma_detail::irq_enables(irq);
        st_.armed = gpdma_detail::irq_enables(irq);
        st_.length = 0;
        (void)Channel::reset();
        if (irq == C::DmaIrq::none) {
            C::Interrupts::disable(Channel::irq());
        } else {
            C::Interrupts::enable(Channel::irq());
        }
    }

    /// Play `table` for ever, from its first element, the lap count at
    /// zero. False, nothing started, for an empty table, one longer than
    /// 65535 bytes or not aligned on its beat, or a channel that does not
    /// stop (DmaChannel::reset()).
    template <typename T>
    static bool start(std::span<const T> table) {
        static_assert(sizeof(T) <= sizeof(Elem), "brio DmaLoopEngine: a beat wider than the engine's element");
        if (!gpdma_detail::run_ok(table.data(), table.size()) || !Channel::reset()) {
            return false;
        }
        constexpr DmaWidth w = dma_width_of<T>();
        const uint32_t first = C::address(table.data());
        lli_ = first;
        const uint32_t item = C::address(&lli_);
        Registers& r = Channel::regs();
        st_.laps = 0;
        st_.length = static_cast<uint16_t>(table.size());
        r.CTR1 = gpdma_detail::tr1_word(w, true, 1u, 1u, w, false, 1u, 0u);
        r.CTR2 = st_.tr2;
        r.CBR1 = static_cast<uint32_t>(table.size() * sizeof(T));
        r.CSAR = first;
        r.CDAR = st_.data;
        r.CLBAR = item & Clbar::lba;
        r.CLLR = Cllr::usa | (item & Cllr::la);
        r.CFCR = DmaFlag::all;
        const uint32_t cr = st_.cr | Ccr::lap;
        r.CCR = cr;
        std::atomic_signal_fence(std::memory_order_seq_cst);   // the table and the item are written by now
        r.CCR = cr | Ccr::en;
        return true;
    }
    template <typename T, size_t N>
    static bool start(const T (&table)[N]) {
        return start(std::span<const T>(table, N));
    }

    /// The completion's verb, from the channel's handler when service()
    /// reports it: a LAP, counted; nothing is re-armed. Returns the
    /// elements a lap holds.
    static uint16_t complete() {
        st_.laps = st_.laps + 1u;
        return st_.length;
    }

    /// Laps counted since start(): written by the handler, read anywhere.
    static uint32_t laps() { return st_.laps; }
    /// The table's length in elements, 0 before the first start().
    static uint16_t length() { return st_.length; }
    /// The elements of the current lap still to be read from the table:
    /// BNDT over the beat - it counts what has left memory for the FIFO,
    /// so it runs one beat or a FIFO's worth ahead of the peripheral.
    static uint16_t remaining() {
        return static_cast<uint16_t>(Channel::remaining_bytes() >> static_cast<uint8_t>(width));
    }
    /// True while the channel plays: false after a transfer error, a
    /// stop(), or before the first start(). One load of CxCR.
    static bool running() { return Channel::enabled(); }

    /// A channel the silicon stopped on an error, counted and reset (its
    /// binding standing for the next start()). Cold and out of line.
    [[gnu::noinline, gnu::cold]] static bool abandon() {
        increment_masked<typename C::Guard>(st_.faults);   // a handler counts here too
        (void)Channel::reset();
        return true;
    }

    static uint32_t faults() { return st_.faults; }
    static void clear_faults() { st_.faults = 0; }

    /// Stop playing and leave the channel reset, counted as nothing - after
    /// the peripheral's requests are stopped (its DMA enable cleared), so
    /// no request is left standing behind the reset.
    static void stop() { (void)Channel::reset(); }

private:
    /// One object, for the transmit engine's reason.
    struct State {
        uint32_t cr;               ///< CxCR's binding word, EN clear
        uint32_t tr2;              ///< CxTR2: the request, DREQ
        uint32_t data;             ///< CxDAR
        uint32_t armed;            ///< the flags service() reports
        volatile uint32_t faults;  ///< abandon() runs in handlers too
        volatile uint32_t laps;    ///< written by the handler
        volatile uint16_t length;  ///< start() and stop() against length() and progress()
    };
    static inline State st_{};
    /// The recursive item: the table's first address, read into CxSAR at
    /// the end of every lap.
    alignas(4) static inline uint32_t lli_ = 0;
};

// ---- memory to memory ------------------------------------------------------------

/**
 * GpdmaV1CopyEngine<C, n, ch> - copy and fill, memory to memory, on one channel.
 *
 * NO REQUEST: CxTR2.SWREQ, "a software request for a memory-to-memory
 * transfer" (16.8.11), so the channel moves its block as soon as EN is
 * set and the arbiter grants it, and no peripheral reaches it. Any channel
 * of either controller does it.
 *
 * THE ELEMENT IS THE BEAT at both ends. copy() and fill() count elements
 * of uint8_t, uint16_t or uint32_t, and an address not aligned on its
 * element is refused (16.8.14, 16.8.15). A block is at most 65535 bytes.
 *
 * THE BURST IS HALF THE FIFO. A source burst is scheduled once the FIFO
 * has room for it and a destination burst once the FIFO holds it, and a
 * burst larger than half the FIFO is cut into smaller ones (16.4.10), so
 * a burst of half the FIFO is the largest the channel issues whole: four
 * bytes on channels 0 to 3 (one word, two half-words, four bytes), sixteen
 * on 4 to 7 (INCR4 words, INCR8 half-words, INCR16 bytes). The hardware
 * shortens a burst at a 1-Kbyte boundary and at the block's end by itself.
 * A fill reads the caller's cell at every beat (SINC clear; a
 * fixed-address burst is legal, table 147).
 *
 * THE PORTS ARE THE ADDRESSES' CHOICE, made per block: the source over
 * port 0, the destination over port 1 when the two are on different slaves
 * of the bus matrix, so their bursts overlap (two SRAMs: 2.89 bytes a
 * cycle for words, measured, against 1.59 over one port), and over port 0
 * too when they are on one slave, where two ports only queue at it (one
 * SRAM: 1.99 over one port, 1.77 split) - C::one_slave(), a dozen
 * instructions and no branch.
 *
 * TWO MOMENTS: arm() resets the channel and writes CxTR2 and CxCR's level,
 * which stand from block to block; a block is CxTR1 (its beat, increment
 * and ports are the block's), CxSAR, CxDAR, CxBR1 and CxCR with EN - five
 * stores, after one load of CxCR and one of CxSR.
 *
 * THE CHANNEL IS THE STATE. The engine keeps no flag of its own in SRAM:
 * EN, which the hardware clears at the end of a block or at an error
 * (16.8.9), says whether a block runs, CxSR's error flags whether the last
 * one failed, and CxCR's own word carries the level back into the enable.
 * docs/st/gpdma_v1.md measures what that rests on: EN reads set from the
 * start on, and once it reads clear the last element is in memory and the
 * completion or error flag stands. The completion is POLLED, by busy(); no
 * interrupt is armed, so a program that must not spin polls from a timer or
 * between other work (an interrupt on the completion is born with its first
 * user, docs/st/gpdma_v1.md).
 *
 * Which channel to give it: table 140 recommends channels 4 to 7 for
 * transfers "from/to external memories" and demanding peripherals, and
 * the sixteen-byte burst is theirs; 6 and 7 add the 2D addressing a
 * display's rectangles want, so a copy is best placed on 4 or 5.
 */
template <uint8_t n, uint8_t ch>
struct DmaCopyOwner {};   // the tag a copy owns its channel by (util/dma_owner.hpp)

template <GpdmaV1Chip C, uint8_t n, uint8_t ch>
class GpdmaV1CopyEngine {
    using Channel = GpdmaV1Channel<C, n, ch>;
    using Registers = typename Channel::Registers;
    using Ccr = GpdmaV1Regs::Ccr;
    using Ctr1 = GpdmaV1Regs::Ctr1;
    using Ctr2 = GpdmaV1Regs::Ctr2;

    // No request paces a copy, so the engine is its channel's owner: the
    // tag DmaCopyOwner<n, ch> claims it for the whole image
    // (util/dma_owner.hpp), and a transport or a claimed channel on the same
    // number does not compile. A bare DmaTxEngine there claims nothing, so
    // only the program's own claim beside it would be refused.
    static_assert(dma_claim<DmaSlotId<n, ch>, DmaCopyOwner<n, ch>>);

    template <typename T>
    static constexpr bool beat =
        std::is_same_v<T, uint8_t> || std::is_same_v<T, uint16_t> || std::is_same_v<T, uint32_t>;

public:
    GpdmaV1CopyEngine() = delete;

    static constexpr uint8_t controller = n;
    static constexpr uint8_t channel = ch;
    /// The burst in bytes: half the channel's FIFO.
    static constexpr uint8_t burst_bytes = static_cast<uint8_t>(Channel::fifo_bytes / 2u);

    /// The binding: the gate, the channel reset, the request word and the
    /// level written, the channel's interrupt off (the completion is polled).
    /// A setup verb. `low_weight_low` by default: no request paces a copy,
    /// it asks for a port at every burst of its block (DmaPriority's rule).
    static void arm(typename C::DmaPriority priority = C::DmaPriority::low_weight_low) {
        GpdmaV1<C, n>::init();
        (void)Channel::reset();
        Registers& r = Channel::regs();
        r.CTR2 = Ctr2::swreq;
        r.CLLR = 0u;
        r.CCR = gpdma_detail::prio_bits(priority);
        C::Interrupts::disable(Channel::irq());
    }

    /// `count` elements from `src` to `dst`, memcpy's shape (no overlap),
    /// the element the beat. Returns once the block is started, without
    /// waiting: both arrays are lent to the channel until busy() answers
    /// false. False, nothing started, while a block runs, for an empty
    /// block or one past 65535 bytes, or an address not aligned on its
    /// element.
    template <typename T>
        requires beat<T>
    [[gnu::always_inline]] static bool copy(T* dst, const T* src, uint32_t count) {
        return launch(dst, src, count, Ctr1::sinc);
    }

    /// `count` copies of the element at `cell` from `dst` on. The cell is
    /// read at every beat: it stays put until busy() answers false.
    template <typename T>
        requires beat<T>
    [[gnu::always_inline]] static bool fill(T* dst, const T* cell, uint32_t count) {
        return launch(dst, cell, count, 0u);
    }

    /// True while the last block runs: one load of CxCR (EN still set) and
    /// nothing else, inline in the caller, so a poll loop over busy()
    /// touches no SRAM - where it would compete at the bus matrix with the
    /// copy it waits for (2.1.7: round robin between masters;
    /// docs/st/gpdma_v1.md times a copy into SRAM3 under a poll
    /// loop that stores and reloads four stack words a turn there). Once EN
    /// is clear, one load of CxSR: a block a transfer error ended is counted
    /// in faults() and the channel reset (16.4.17). Answering false is a
    /// compiler fence (std::atomic_signal_fence): what the channel wrote may
    /// be read right after. Waits for nothing: a poll loop is the caller's.
    [[gnu::always_inline]] static bool busy() {
        if (Channel::enabled()) {
            return true;
        }
        if ((Channel::regs().CSR & DmaFlag::error) != 0u) {
            failed();
        }
        std::atomic_signal_fence(std::memory_order_seq_cst);
        return false;
    }

    /// Stop a running block where it is (DmaChannel::reset()'s suspension)
    /// and free the engine; the block is lost and counted in faults(), one
    /// that ended by itself while it was being stopped included. False when
    /// none ran, or when the channel did not stop within reset()'s limit:
    /// busy() then goes on answering true.
    static bool abandon() {
        if (!busy() || !Channel::reset()) {
            return false;
        }
        faults_ = faults_ + 1u;
        return true;
    }

    /// Blocks a transfer error ended or abandon() threw away. A block's error
    /// is counted by the busy() that answers false for it, or by the next
    /// start.
    static uint32_t faults() { return faults_; }

private:
    /// A transfer error standing on a channel it has disabled: counted, and
    /// the reset it wants before the next enable (16.4.17), which clears the
    /// flag and keeps CxCR's level.
    [[gnu::noinline, gnu::cold]] static void failed() {
        faults_ = faults_ + 1u;
        (void)Channel::reset();
    }

    /// The block's start. Everything it asks, it asks the channel: EN says a
    /// block runs, the error flags that the last one failed, and CxCR's own
    /// word, read for EN, carries the level arm() wrote - with SUSP cleared,
    /// which a stop that timed out may have left set. The completion flags
    /// are left standing: nothing here reads them, no interrupt is enabled on
    /// them, and 16.4.2's sequence has no clear before an enable. A failed
    /// block nobody asked about is counted here and the channel reset
    /// (16.4.17) - the two stores of DmaChannel::reset() on a disabled
    /// channel, in line so that the start makes no call.
    template <typename T>
    static bool launch(T* dst, const volatile T* src, uint32_t count, uint32_t source_increment) {
        if (!gpdma_detail::run_ok(src, count) || dst == nullptr ||
            (reinterpret_cast<uintptr_t>(dst) & (sizeof(T) - 1u)) != 0u) {
            return false;
        }
        Registers& r = Channel::regs();
        const uint32_t cr = r.CCR;
        if ((cr & Ccr::en) != 0u) {
            return false;
        }
        if ((r.CSR & DmaFlag::error) != 0u) {
            faults_ = faults_ + 1u;
            r.CCR = (cr & ~Ccr::susp) | Ccr::reset;
            r.CFCR = DmaFlag::all;
        }
        constexpr DmaWidth w = dma_width_of<T>();
        constexpr uint8_t beats = static_cast<uint8_t>(burst_bytes / sizeof(T));
        constexpr uint32_t one_port = gpdma_detail::tr1_word(w, false, beats, 0u, w, true, beats, 0u);
        const uint32_t from = C::address(src);
        const uint32_t to = C::address(dst);
        r.CTR1 = (C::one_slave(from, to) ? one_port : one_port | Ctr1::dap) | source_increment;
        r.CSAR = from;
        r.CDAR = to;
        r.CBR1 = count * static_cast<uint32_t>(sizeof(T));
        // The caller's stores into the source (and the fill's cell) are
        // emitted before the enable that hands the block to the channel.
        std::atomic_signal_fence(std::memory_order_seq_cst);
        // SUSP CLEARED WITH THE ENABLE. A stop whose suspension never came
        // within its limit (DmaChannel::reset() answering false) leaves
        // SUSP set, and only a RESET clears it (RM0481 16.8.9); a block
        // that then ends by itself clears EN and nothing else, so CxCR
        // reads idle with SUSP still standing, and enabled from that word
        // the next copy would suspend at once and read busy for good.
        r.CCR = (cr & ~Ccr::susp) | Ccr::en;
        return true;
    }

    static inline volatile uint32_t faults_ = 0;   ///< read by any context
};

} // namespace brio
