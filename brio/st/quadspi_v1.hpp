/*
 * quadspi_v1.hpp
 *
 * ST's Quad-SPI memory interface, version 1, written once for the STM32F4
 * and the STM32G4: for a program whose board carries a serial flash on those
 * pads. It reads the flash's identity, erases and programs it a command at a
 * time, and reads it back either through the FIFO or as plain memory in a
 * window of the address space.
 *
 *  QuadspiV1<Chip>   the block. A class with static members and no
 *                    instances, because a part has one interface or none.
 *
 * A program never writes this name. It includes its family's quadspi.hpp,
 * which binds the driver to the chip's table as `Quadspi` and refuses a part
 * without the block at compile time.
 *
 *   using namespace brio;
 *   constexpr QspiConfig cfg{.prescaler = 1, .fifo_threshold = 4,
 *                            .address_bits = 24, .cs_high_cycles = 5};
 *   Quadspi::init<cfg>();                          // HCLK/2, a 16 MB device
 *   constexpr QspiCommand read_id{.instruction = 0x9E, .data_lines = QspiLines::one};
 *   uint8_t id[20];
 *   Quadspi::read(read_id, 0, id, sizeof id);      // an indirect read
 *   Quadspi::map(fast_read_quad);                  // then plain loads
 *   const uint8_t b = Quadspi::window()[0x1000];
 *
 * (`fast_read_quad` is the program's read command; docs/st/quadspi_v1.md
 * writes out a whole sequence for one flash: write enable, page program, the
 * status poll, the window.) The pads are the program's: init() hands none of
 * them to the block, so the board's six are put in their alternate function
 * first. The prescaler is applied to whatever HCLK runs, so a device's
 * ceiling holds at the rate the divisor was computed for.
 *
 * Who calls what. Every verb is the main context's - setup, or an
 * active object's handler (an active object is a component of a brio
 * program with its own event queue, served one event at a time by the
 * kernel) - and one context at a time: the block holds one command. Every
 * verb waits, with a bound (`default_spins` polls, generous for a
 * device's erase), and answers what happened: init() false and nothing
 * written for a configuration outside the fields; command(), write(),
 * read() and poll() a QspiStatus (`refused` with nothing written, which
 * a block still BUSY when the verb's entry wait runs out answers too;
 * `error` for TEF; `timeout` for the wait after the command that ran
 * out, a failed command aborted so the block is at rest); a verb before
 * init() is refused.
 * Nothing here masks interrupts. A caller's buffer is read or written
 * inside the call and is the caller's again when it returns. isr() is
 * the body of the program's handler for QUADSPI_IRQHandler and is called
 * from nowhere else; a program that arms the interrupt does not also
 * rely on the flags it clears (fact 7 below), which is why the blocking
 * verbs complete on BUSY.
 *
 * What the block is. A command engine in front of a serial flash: every
 * command is up to five phases - an instruction, an address of one to
 * four bytes, one to four alternate bytes, a run of dummy cycles and the
 * data - each phase on one, two or four lines or skipped (13.3.3), and
 * the whole thing in one of three functional modes: indirect, where the
 * program writes the registers and pumps a FIFO (32 bytes on the STM32F4,
 * 16 on the STM32G4, which is all the two differ by); automatic
 * status-polling, where the block repeats a read on its own and raises a
 * flag when the masked answer matches; and memory-mapped, where a load
 * from the window becomes the programmed read command and
 * the flash is seen as memory (13.3.5, 13.3.6, 13.3.7). Only reads go
 * through the window; a write is always indirect.
 *
 * Section numbers without a document are RM0386 Rev 6's (the STM32F469's
 * manual, chapter 13). RM0390 Rev 6 chapter 12 (STM32F446) and RM0440 Rev 9
 * chapter 20 (STM32G4) have the same sections under their own chapter
 * number.
 *
 * The facts that shape the file.
 *
 * 1. A command starts on the last register it needs (13.3.5): on the CCR
 *    write when there is no address and no data to give, on the AR write
 *    when an address is needed and nothing is to be sent, on the first DR
 *    write when data is. The verbs below write the registers in exactly
 *    that order, ABR before CCR because the alternate bytes never start
 *    anything and must be there first, and DLR before CCR because the
 *    length is part of what the command is.
 * 2. The clock is HCLK divided, not a clock of the RCC: PRESCALER makes
 *    CLK = HCLK / (PRESCALER + 1) (13.5.1), so a device's ceiling is met by
 *    a divisor a program chooses knowing HCLK - qspi_prescaler_for() is
 *    that arithmetic. An odd divisor gives a clock that is low one cycle
 *    longer than high.
 * 3. The flash's size is part of the contract. FSIZE + 1 is the number of
 *    address bits (13.3.8), and an indirect access whose address or whose
 *    address plus length passes the size raises TEF (13.3.13); in
 *    memory-mapped mode the same mistake is a bus error to the master
 *    that made it. `QspiConfig::address_bits` is that field in the
 *    manual's own unit.
 * 4. NCS's high time is a device parameter. CSHT + 1 cycles between two
 *    commands (13.3.8); a flash wants a deselect time in nanoseconds after
 *    a command, and qspi_cs_high_cycles_for() turns it into the field at
 *    the clock in force - refused when eight cycles are not enough.
 * 5. The memory-mapped window is the chip's, an address of its memory map:
 *    the table states it, and map() refuses on a part whose table does not
 *    know it.
 * 6. BUSY means different things per mode (13.3.14): in indirect mode it
 *    falls when the command is done and the FIFO empty; in status-polling
 *    mode it stays up between the periodic reads until a match with APMS
 *    or an abort; in memory-mapped mode it stays up from the first access,
 *    prefetching, until an abort. `abort()` is the one way down that works
 *    in every mode, and it flushes the FIFO.
 * 7. The poller and the handler must not want the same flag. TCF is what
 *    isr() reports and clears; a blocking verb that waited for TCF would
 *    be robbed by that handler and time out (measured, finish() below),
 *    so the blocking verbs complete on BUSY falling.
 *
 * The errata: five items, the same on both sheets read - ES0321 Rev 14
 * 2.4.1 to 2.4.5 (STM32F469) and ES0298 Rev 8 2.4.1 to 2.4.5 (STM32F446).
 * The STM32G4's sheet was not read, so what the five ask for is done on
 * every chip. Four of them are code here:
 *  - 2.4.2, "first nibble of data not written after dummy phase": an
 *    indirect write with dummy cycles loses its first nibble. write()
 *    refuses a command with dummy cycles; a device that wants latency
 *    before the data of a write gets it as alternate bytes, the sheet's
 *    own workaround.
 *  - 2.4.3, "wrong data from memory-mapped read after an indirect mode
 *    operation" when AR's two low bits are set on entry: map() clears AR
 *    before it writes the memory-mapped command, every time, by the
 *    sheet's measure for the indirect write mode (map() says how and why).
 *  - 2.4.4, "memory-mapped read operations may fail when timeout counter
 *    is enabled": TCEN is never set - there is no timeout option in
 *    QspiConfig at all - and NCS is raised by unmap()'s abort, the sheet's
 *    workaround.
 *  - 2.4.1, "extra data written in the FIFO at the end of a read
 *    transfer" (quad, DDR, prescaler 1): once it has its bytes, read()
 *    takes out and discards whatever else the FIFO holds until BUSY falls,
 *    the sheet's first workaround. BUSY waits for an empty FIFO, so a wait
 *    that left the extra byte there would never end.
 *  - 2.4.5, "memory-mapped access in indirect mode clearing QUADSPI_AR":
 *    no code can cover a load a program makes from the window while the
 *    block is in indirect mode; window() is handed out by map() and the
 *    verbs write AR right before every command they start, so a program
 *    that keeps to the verbs never meets it.
 *
 * Not here, by design: the flash's own command set. This file speaks the
 * chapter's language - phases, lines, sizes - and a device's opcodes,
 * dummy counts and registers are the device's datasheet's, spelled as
 * `QspiCommand` values where the device is.
 */

#pragma once

#include <stdint.h>

#include <concepts>

#include "st/regs/quadspi_v1.hpp"
#include "st/regs/quadspi_v1_g4.hpp"
#include "util/register.hpp"

namespace brio {

// =============================================================================
// The vocabulary
// =============================================================================

/// How many lines a phase uses: IMODE/ADMODE/ABMODE/DMODE's codes (13.5.6).
enum class QspiLines : uint8_t { none = 0, one = 1, two = 2, four = 3 };

/// ADSIZE and ABSIZE: the phase's width in bytes, coded (13.5.6).
enum class QspiWidth : uint8_t { bits8 = 0, bits16 = 1, bits24 = 2, bits32 = 3 };

/**
 * One command as the chapter draws it (13.3.3): the instruction and its
 * lines, the address phase, the alternate bytes, the dummy cycles, the
 * data phase. A phase whose lines are `none` is skipped. The functional
 * mode - indirect read or write, polling, memory-mapped - is the VERB's
 * and not the command's, which is what lets one read command serve an
 * indirect read and the window alike.
 */
struct QspiCommand {
    uint8_t instruction = 0;
    QspiLines instruction_lines = QspiLines::one;
    QspiLines address_lines = QspiLines::none;
    QspiWidth address_width = QspiWidth::bits24;
    QspiLines alternate_lines = QspiLines::none;
    QspiWidth alternate_width = QspiWidth::bits8;
    uint32_t alternate = 0;
    uint8_t dummy_cycles = 0;     ///< 0..31 CLK cycles (DCYC)
    QspiLines data_lines = QspiLines::none;
    bool ddr = false;             ///< DDRM: address, alternate and data on both edges
    bool ddr_hold = false;        ///< DHHC: the DDR output delayed a quarter cycle
    bool instruction_once = false;   ///< SIOO (13.3.12)
};

/// The chapter's rules on a command: at most 31 dummy cycles, and at
/// least one of the instruction, address, alternate and data phases
/// (13.3.3).
constexpr bool qspi_command_ok(const QspiCommand& c) {
    if (c.dummy_cycles > 31u) {
        return false;
    }
    return c.instruction_lines != QspiLines::none || c.address_lines != QspiLines::none ||
           c.alternate_lines != QspiLines::none || c.data_lines != QspiLines::none;
}

/// Whether a command RECEIVES data on more than one line, which 13.3.3
/// says needs at least one dummy cycle for the turn-around.
constexpr bool qspi_read_needs_turnaround(const QspiCommand& c) {
    return (c.data_lines == QspiLines::two || c.data_lines == QspiLines::four) &&
           c.dummy_cycles == 0u;
}

/**
 * The block's configuration (13.3.10): the prescaler, the sampling shift,
 * the FIFO threshold, and the device's three parameters of DCR - its size
 * as a number of address bits, the chip-select high time in cycles, the
 * idle level of CLK.
 */
struct QspiConfig {
    uint8_t prescaler = 1;         ///< CLK = HCLK / (prescaler + 1)
    bool sample_shift = false;     ///< SSHIFT: sample half a cycle later (never with DDR)
    uint8_t fifo_threshold = 4;    ///< FTHRES + 1: 1 to the FIFO's bytes
    uint8_t address_bits = 24;     ///< FSIZE + 1: the flash holds 2^address_bits bytes, 1..32
    uint8_t cs_high_cycles = 1;    ///< CSHT + 1: NCS high between commands, 1..8 cycles
    bool clock_mode3 = false;      ///< CKMODE: CLK high while NCS is high
};

/// Whether every member of a configuration fits its field, over a FIFO of
/// `fifo_bytes`. A family's header gives a program the same question for its
/// own FIFO, qspi_config_ok().
constexpr bool quadspi_v1_config_ok(const QspiConfig& c, uint8_t fifo_bytes) {
    return c.fifo_threshold >= 1u && c.fifo_threshold <= fifo_bytes && c.address_bits >= 1u &&
           c.address_bits <= 32u && c.cs_high_cycles >= 1u && c.cs_high_cycles <= 8u;
}

/// CLK for a prescaler code at a given HCLK (13.5.1).
constexpr uint32_t qspi_clock_hz(uint32_t hclk_hz, uint8_t prescaler) {
    return hclk_hz / (static_cast<uint32_t>(prescaler) + 1u);
}

/// The smallest prescaler code whose CLK does not exceed `max_hz`: the
/// fastest legal clock for a device with that ceiling. 255 when even
/// HCLK/256 is too fast - a device that slow is not this block's.
constexpr uint8_t qspi_prescaler_for(uint32_t hclk_hz, uint32_t max_hz) {
    if (max_hz == 0u) {
        return 255u;
    }
    for (uint32_t p = 0; p < 256u; ++p) {
        if (hclk_hz / (p + 1u) <= max_hz) {
            return static_cast<uint8_t>(p);
        }
    }
    return 255u;
}

/// The CSHT + 1 cycles that cover `ns` of deselect time at `clk_hz`,
/// rounded up; 0 when more than the field's eight are needed.
constexpr uint8_t qspi_cs_high_cycles_for(uint32_t clk_hz, uint32_t ns) {
    const uint64_t cycles = (static_cast<uint64_t>(ns) * clk_hz + 999'999'999u) / 1'000'000'000u;
    if (cycles > 8u) {
        return 0u;
    }
    return cycles == 0u ? 1u : static_cast<uint8_t>(cycles);
}

/// The address bits of a flash of `bytes` (a power of two): FSIZE + 1.
/// 0 when `bytes` is not a power of two or is not addressable.
constexpr uint8_t qspi_address_bits(uint64_t bytes) {
    if (bytes == 0u || (bytes & (bytes - 1u)) != 0u) {
        return 0u;
    }
    uint8_t bits = 0;
    while ((1ull << bits) < bytes) {
        ++bits;
    }
    return bits > 32u ? 0u : bits;
}

/// What an indirect verb reports.
enum class QspiStatus : uint8_t {
    ok,
    refused,   ///< the command or the arguments break a rule above; nothing was written
    error,     ///< TEF: the address or address + length passed the flash size
    timeout,   ///< the bounded wait ran out with BUSY still up
};

/// The five events that can interrupt (13.4).
struct QspiEvents {
    bool timeout = false;
    bool status_match = false;
    bool fifo_threshold = false;
    bool transfer_complete = false;
    bool transfer_error = false;
};

// =============================================================================
// What a chip owes
// =============================================================================

/**
 * The chip's table for this block (brio/st/chip.hpp says what a table is).
 * The block sits on the AHB and divides that bus's clock, HCLK.
 */
template <typename C>
concept QuadspiV1Chip = requires(bool on) {
    /// Whether the part has the block; false refuses every use of it.
    { C::present } -> std::convertible_to<bool>;
    /// The version's description, whose FIFO is the chip's, and the
    /// registers under the chip's word.
    typename C::Regs;
    typename C::Word;
    { C::Regs::fifo_bytes } -> std::convertible_to<uint8_t>;
    { C::regs() } -> std::same_as<typename C::Regs::template Block<typename C::Word>&>;
    typename C::Irq;
    { C::irq() } -> std::same_as<typename C::Irq>;
    /// The clock gate, opened, closed and read, and the reset line pulsed.
    C::clock(on);
    { C::clock() } -> std::same_as<bool>;
    C::reset();
    /// The memory-mapped window: whether the chip's manual gives its place
    /// (map() refuses where it does not), how long it is, and the pointer a
    /// program loads through, null where the place is not known.
    { C::window_facts.known } -> std::convertible_to<bool>;
    { C::window_facts.bytes } -> std::convertible_to<uint32_t>;
    { C::window() } -> std::same_as<const volatile uint8_t*>;
};

// =============================================================================
// The block
// =============================================================================

template <QuadspiV1Chip C>
struct QuadspiV1 {
    QuadspiV1() = delete;
    static_assert(C::present, "brio Quadspi: this part has no Quad-SPI interface");

    using Chip = C;
    using Regs = typename C::Regs;
    using Cr = typename Regs::Cr;
    using Dcr = typename Regs::Dcr;
    using Sr = typename Regs::Sr;
    using Fcr = typename Regs::Fcr;
    using Ccr = typename Regs::Ccr;

    [[gnu::always_inline]] static auto& regs() { return C::regs(); }

    static constexpr typename C::Irq irq = C::irq();

    /// The memory-mapped window on the chip's memory map.
    static constexpr auto window_facts = C::window_facts;

    /// The bytes the FIFO holds.
    static constexpr uint8_t fifo_bytes = Regs::fifo_bytes;

    /// A bounded wait's default: generous, because a status-polling wait
    /// for an erase is a device's hundreds of milliseconds and not the
    /// block's microseconds.
    static constexpr uint32_t default_spins = 40'000'000u;

    // ---- the clock gate and the reset line --------------------------------------

    static void clock(bool on) { C::clock(on); }
    static bool clock() { return C::clock(); }
    /// The RCC's reset of the block: every register back to zero, an
    /// operation in flight abandoned on the block's side.
    static void reset_block() { C::reset(); }

    // ---- bring-up ---------------------------------------------------------------

    /// The two-phase configuration of 13.3.10 in one verb: the gate opened,
    /// an operation in flight aborted, the block disabled, CR (prescaler,
    /// sample shift, FIFO threshold) and DCR (size, chip-select high time,
    /// clock mode) written, the block enabled. False and nothing written
    /// when a member does not fit its field. A setup verb, main
    /// context; it waits only for an abort of a command in flight, bounded,
    /// and hands no pad over (the pads are the program's).
    template <QspiConfig cfg>
    static bool init() {
        static_assert(quadspi_v1_config_ok(cfg, fifo_bytes),
                      "brio Quadspi: the FIFO threshold is 1 byte to the whole FIFO (32 on the STM32F4, 16 on "
                      "the STM32G4), the flash 1..32 address bits, the chip-select high time 1..8 cycles "
                      "(RM0386 13.5.1, 13.5.2)");
        return init(cfg);
    }

    static bool init(const QspiConfig& cfg) {
        if (!quadspi_v1_config_ok(cfg, fifo_bytes)) {
            return false;
        }
        clock(true);
        if (busy()) {
            (void)abort();
        }
        regs().CR = regs().CR & ~Cr::en;
        const uint32_t cr = Cr::prescaler.of(cfg.prescaler) | (cfg.sample_shift ? Cr::sshift : 0u) |
                            Cr::fthres.of(cfg.fifo_threshold - 1u);
        regs().CR = cr;
        regs().DCR = Dcr::fsize.of(cfg.address_bits - 1u) | Dcr::csht.of(cfg.cs_high_cycles - 1u) |
                     (cfg.clock_mode3 ? Dcr::ckmode : 0u);
        clear_flags();
        regs().CR = cr | Cr::en;
        return true;
    }

    /// The block disabled and its gate closed; an operation in flight is
    /// aborted first. The pads are the program's.
    static void release() {
        if (clock()) {
            (void)abort();
            regs().CR = regs().CR & ~Cr::en;
            clock(false);
        }
    }

    static bool enabled() { return (regs().CR & Cr::en) != 0u; }

    /// What CR holds as the block's configuration, read back.
    static uint8_t prescaler() { return static_cast<uint8_t>(Cr::prescaler.in(regs().CR)); }
    static uint8_t address_bits() { return static_cast<uint8_t>(Dcr::fsize.in(regs().DCR) + 1u); }
    static uint8_t cs_high_cycles() { return static_cast<uint8_t>(Dcr::csht.in(regs().DCR) + 1u); }
    static uint8_t fifo_threshold() { return static_cast<uint8_t>(Cr::fthres.in(regs().CR) + 1u); }

    // ---- the status register (13.5.3) --------------------------------------------

    static bool busy() { return (regs().SR & Sr::busy) != 0u; }
    /// FLEVEL: the bytes the FIFO holds, 0 to fifo_bytes.
    static uint8_t fifo_level() { return static_cast<uint8_t>(Sr::flevel.in(regs().SR)); }
    static bool transfer_complete() { return (regs().SR & Sr::tcf) != 0u; }
    static bool transfer_error() { return (regs().SR & Sr::tef) != 0u; }
    static bool status_match() { return (regs().SR & Sr::smf) != 0u; }
    static bool fifo_threshold_reached() { return (regs().SR & Sr::ftf) != 0u; }
    static bool timed_out() { return (regs().SR & Sr::tof) != 0u; }

    /// The four flags that clear by a write of one to FCR (13.5.4); FTF
    /// clears itself when the threshold condition ends.
    static void clear_flags() {
        regs().FCR = Fcr::ctof | Fcr::csmf | Fcr::ctcf | Fcr::ctef;
    }

    /// ABORT (13.3.14): the operation in flight stopped, BUSY and ABORT
    /// back to zero, the FIFO flushed. True when the block came to rest
    /// inside the bound.
    static bool abort(uint32_t spins = default_spins) {
        regs().CR = regs().CR | Cr::abort;
        for (; spins != 0u; --spins) {
            if ((regs().CR & Cr::abort) == 0u && !busy()) {
                clear_flags();
                return true;
            }
        }
        return false;
    }

    // ---- the interrupt (13.4) ----------------------------------------------------

    /// The five enables of CR, set together.
    static void interrupts(const QspiEvents& e) {
        uint32_t v = regs().CR & ~(Cr::toie | Cr::smie | Cr::ftie | Cr::tcie | Cr::teie);
        if (e.timeout) v |= Cr::toie;
        if (e.status_match) v |= Cr::smie;
        if (e.fifo_threshold) v |= Cr::ftie;
        if (e.transfer_complete) v |= Cr::tcie;
        if (e.transfer_error) v |= Cr::teie;
        regs().CR = v;
    }

    /// The ISR body: which of the five events stand, the four that are
    /// flags cleared on the way out. The FIFO threshold is left as it is -
    /// it clears when the FIFO is served, which is the handler's business.
    [[gnu::always_inline]] static QspiEvents isr() {
        const uint32_t sr = regs().SR;
        QspiEvents e{};
        e.timeout = (sr & Sr::tof) != 0u;
        e.status_match = (sr & Sr::smf) != 0u;
        e.fifo_threshold = (sr & Sr::ftf) != 0u;
        e.transfer_complete = (sr & Sr::tcf) != 0u;
        e.transfer_error = (sr & Sr::tef) != 0u;
        regs().FCR = sr & (Sr::tof | Sr::smf | Sr::tcf | Sr::tef);   // FCR's bits are at SR's places
        return e;
    }

    // ---- the command word (13.5.6) -----------------------------------------------

    /// CCR from a command and a functional mode, one of the description's four
    /// codes (Ccr::indirect_write and its siblings). A
    /// skipped phase leaves its width field zero too, so the word says
    /// exactly what the command has.
    static constexpr uint32_t ccr_word(const QspiCommand& c, uint32_t fmode) {
        const bool has_address = c.address_lines != QspiLines::none;
        const bool has_alternate = c.alternate_lines != QspiLines::none;
        return (c.ddr ? Ccr::ddrm : 0u) | (c.ddr_hold ? Ccr::dhhc : 0u) | (c.instruction_once ? Ccr::sioo : 0u) |
               Ccr::fmode.of(fmode) | Ccr::dmode.of(static_cast<uint32_t>(c.data_lines)) |
               Ccr::dcyc.of(c.dummy_cycles) |
               (has_alternate ? Ccr::absize.of(static_cast<uint32_t>(c.alternate_width)) : 0u) |
               Ccr::abmode.of(static_cast<uint32_t>(c.alternate_lines)) |
               (has_address ? Ccr::adsize.of(static_cast<uint32_t>(c.address_width)) : 0u) |
               Ccr::admode.of(static_cast<uint32_t>(c.address_lines)) |
               Ccr::imode.of(static_cast<uint32_t>(c.instruction_lines)) | Ccr::instruction.of(c.instruction);
    }

    // ---- indirect mode (13.3.5) ---------------------------------------------------

    /**
     * A command with no data phase - WRITE ENABLE, an erase with its
     * address, a reset - started and waited for. The address phase is
     * present when the command's `address_lines` say so; `address` is
     * ignored otherwise. Refused (nothing written) when the command breaks
     * the chapter's rules or names a data phase, or the block is not
     * enabled. Main context; it waits, bounded by `spins`, for the block
     * to be idle and then for the command to end.
     */
    static QspiStatus command(const QspiCommand& c, uint32_t address = 0,
                              uint32_t spins = default_spins) {
        if (!qspi_command_ok(c) || c.data_lines != QspiLines::none || !ready(spins)) {
            return QspiStatus::refused;
        }
        clear_flags();
        regs().ABR = c.alternate;
        regs().CCR = ccr_word(c, Ccr::indirect_write);   // starts here when there is no address
        if (c.address_lines != QspiLines::none) {
            regs().AR = address;       // ... or here
        }
        return finish(spins);
    }

    /**
     * An indirect WRITE of `len` bytes: the command's phases, then the data
     * pumped through the FIFO. Refused with dummy cycles (ES0321 2.4.2 /
     * ES0298 2.4.2: the first nibble is lost - alternate bytes are the
     * latency a write may have), with no data phase, with a zero length, or
     * with the block busy. Main context; it returns when the block has
     * sent the last byte (BUSY down), not when the device has written
     * them - that is the device's status, poll()'s to wait for. `data` is
     * read inside the call and is the caller's again on return.
     */
    static QspiStatus write(const QspiCommand& c, uint32_t address, const uint8_t* data,
                            uint32_t len, uint32_t spins = default_spins) {
        if (!qspi_command_ok(c) || c.data_lines == QspiLines::none || c.dummy_cycles != 0u ||
            len == 0u || data == nullptr || !ready(spins)) {
            return QspiStatus::refused;
        }
        clear_flags();
        regs().DLR = len - 1u;
        regs().ABR = c.alternate;
        regs().CCR = ccr_word(c, Ccr::indirect_write);
        if (c.address_lines != QspiLines::none) {
            regs().AR = address;
        }
        // The first DR write is what starts the command (13.3.5); the FIFO
        // is short and a store into a full one stalls the bus, so the
        // level is watched instead.
        for (uint32_t i = 0; i < len; ++i) {
            uint32_t guard = spins;
            while (fifo_level() >= fifo_bytes) {
                if (transfer_error()) {
                    return fail(QspiStatus::error);
                }
                if (guard == 0u) {
                    return fail(QspiStatus::timeout);   // tested before the decrement: a zero `spins` cannot wrap
                }
                --guard;
            }
            store8(regs().DR, data[i]);
        }
        return finish(spins);
    }

    /**
     * An indirect READ of `len` bytes into `data`. A read on two or four
     * lines needs a dummy cycle for the turn-around (13.3.3) and is refused
     * without one. A byte the FIFO holds beyond the `len` is taken out and
     * dropped (ES0321 2.4.1's extra byte, when it comes).
     * Main context; it waits, bounded, and `data` is written inside the
     * call only.
     */
    static QspiStatus read(const QspiCommand& c, uint32_t address, uint8_t* data, uint32_t len,
                           uint32_t spins = default_spins) {
        if (!qspi_command_ok(c) || c.data_lines == QspiLines::none ||
            qspi_read_needs_turnaround(c) || len == 0u || data == nullptr || !ready(spins)) {
            return QspiStatus::refused;
        }
        clear_flags();
        regs().DLR = len - 1u;
        regs().ABR = c.alternate;
        regs().CCR = ccr_word(c, Ccr::indirect_read);   // starts here when there is no address
        if (c.address_lines != QspiLines::none) {
            regs().AR = address;       // ... or here
        }
        // The pump takes whatever the FIFO holds in one go - the level is
        // read once per burst, not once per byte - and in words while four
        // bytes are there, which is what lets a four-line read at 90 MHz
        // (45 Mbyte/s) be the wire's pace and not the loop's.
        uint32_t i = 0;
        while (i < len) {
            uint32_t level = fifo_level();
            if (level == 0u) {
                uint32_t guard = spins;
                do {
                    if (transfer_error()) {
                        return fail(QspiStatus::error);
                    }
                    if (!busy() && fifo_level() == 0u) {
                        // The block says it is done and holds nothing
                        // more: the read ends short, which the caller
                        // learns as a timeout rather than as silently
                        // short data.
                        return fail(QspiStatus::timeout);
                    }
                    if (guard == 0u) {
                        return fail(QspiStatus::timeout);   // tested before the decrement: a zero `spins` cannot wrap
                    }
                    --guard;
                    level = fifo_level();
                } while (level == 0u);
            }
            uint32_t take = len - i < level ? len - i : level;
            while (take >= 4u) {
                const uint32_t w = regs().DR;
                data[i] = static_cast<uint8_t>(w);
                data[i + 1u] = static_cast<uint8_t>(w >> 8);
                data[i + 2u] = static_cast<uint8_t>(w >> 16);
                data[i + 3u] = static_cast<uint8_t>(w >> 24);
                i += 4u;
                take -= 4u;
            }
            while (take != 0u) {
                data[i] = load8(regs().DR);
                ++i;
                --take;
            }
        }
        return finish<true>(spins);
    }

    // ---- automatic status-polling mode (13.3.6) ---------------------------------

    /**
     * The block reads `bytes` (1..4) of status with `c` every `interval`
     * CLK cycles and stops on the first match (APMS): with `match_any` the
     * OR rule, otherwise AND, over the bits `mask` selects. `status` gets
     * the last bytes read. Refused when the command has no data phase or
     * asks more than four bytes; a timeout leaves the block aborted.
     */
    static QspiStatus poll(const QspiCommand& c, uint32_t address, uint8_t bytes, uint32_t mask,
                           uint32_t match, uint16_t interval, bool match_any, uint32_t& status,
                           uint32_t spins = default_spins) {
        if (!qspi_command_ok(c) || c.data_lines == QspiLines::none || bytes == 0u ||
            bytes > 4u || !ready(spins)) {
            return QspiStatus::refused;
        }
        clear_flags();
        regs().PSMKR = mask;
        regs().PSMAR = match;
        regs().PIR = interval;
        regs().DLR = bytes - 1u;
        uint32_t cr = regs().CR | Cr::apms;
        cr = match_any ? (cr | Cr::pmm) : (cr & ~Cr::pmm);
        regs().CR = cr;
        regs().ABR = c.alternate;
        regs().CCR = ccr_word(c, Ccr::status_polling);
        if (c.address_lines != QspiLines::none) {
            regs().AR = address;
        }
        for (; spins != 0u; --spins) {
            if (status_match()) {
                status = regs().DR;
                uint32_t guard = default_spins;
                while (busy() && --guard != 0u) {
                }
                clear_flags();
                return busy() ? fail(QspiStatus::timeout) : QspiStatus::ok;
            }
            if (transfer_error()) {
                return fail(QspiStatus::error);
            }
        }
        status = regs().DR;
        return fail(QspiStatus::timeout);
    }

    // ---- memory-mapped mode (13.3.7) ----------------------------------------------

    /**
     * The window opened over the flash with `c` as the read every load
     * becomes. Refused, nothing written, where the chip's table does not
     * know the window's address, with a command that is not a read, and
     * with the block not enabled.
     *
     * THE ORDER OF THE STORES. AR's two low bits must not both be set when
     * the mode is entered (ES0321 2.4.3), so AR is cleared first, and that
     * store has two traps. It is ignored while BUSY is up or CCR says
     * memory-mapped (13.5.7); and it STARTS the command CCR still holds, at
     * address 0, when that one has an address and no data (13.3.5) - a
     * sector erase that ended in an error with the flash's write enable
     * latch still up would erase sector 0. So BUSY is brought down by an
     * abort, then CCR gets `c` itself in indirect WRITE mode: a command with
     * data to send, which only a store of DR would start. AR is cleared
     * under it, the sheet's measure for that mode, and nothing has started
     * when the memory-mapped word is written.
     */
    static bool map(const QspiCommand& c, uint32_t spins = default_spins) {
        if (!window_facts.known || !qspi_command_ok(c) || c.data_lines == QspiLines::none ||
            qspi_read_needs_turnaround(c) || !enabled()) {
            return false;
        }
        if (!abort(spins)) {
            return false;
        }
        regs().CCR = ccr_word(c, Ccr::indirect_write);
        regs().AR = 0u;
        regs().ABR = c.alternate;
        regs().CCR = ccr_word(c, Ccr::memory_mapped);
        return true;
    }

    /// Whether CCR holds the memory-mapped mode.
    static bool mapped() {
        return Ccr::fmode.in(regs().CCR) == Ccr::memory_mapped;
    }

    /// The window closed: the prefetch aborted, NCS raised (2.4.4's way of
    /// raising it, the timeout counter never being armed), the block left
    /// idle for the next indirect command.
    static bool unmap(uint32_t spins = default_spins) { return abort(spins); }

    /// The flash as memory - valid after map() answered true and until
    /// unmap(); a load through it with the block disabled is the bus
    /// error 13.3.13 describes, and one with the block in indirect mode is
    /// erratum 2.4.5's case (the opening comment). Null where the window
    /// is not known.
    static const volatile uint8_t* window() { return C::window(); }

private:
    /// The block idle - or an operation still running past the bound.
    static bool ready(uint32_t spins) {
        if (!enabled()) {
            return false;
        }
        for (; spins != 0u && busy(); --spins) {
        }
        return !busy();
    }

    /// The tail of every indirect command: BUSY down, which in indirect
    /// mode means the command sequence done and the FIFO empty (13.3.14),
    /// TEF read before the flags are cleared. BUSY and not TCF, on
    /// purpose: TCF is the event an interrupt handler reports and clears
    /// (isr()), and a poller that waited for it would be robbed by that
    /// handler and time out - measured: the wait ran out, the abort of the
    /// failure path set TCF anew, and the vector was entered twice for one
    /// read. With `drain`, a read's tail: a byte left in the FIFO is dropped,
    /// for BUSY waits for an empty one (ES0321 2.4.1).
    template <bool drain = false>
    static QspiStatus finish(uint32_t spins) {
        for (; spins != 0u; --spins) {
            if (transfer_error()) {
                return fail(QspiStatus::error);
            }
            if constexpr (drain) {
                if (fifo_level() != 0u) {
                    (void)load8(regs().DR);
                }
            }
            if (!busy()) {
                clear_flags();
                return QspiStatus::ok;
            }
        }
        return fail(QspiStatus::timeout);
    }

    /// A command that did not end well is aborted so that the block is at
    /// rest for the next one, and the status handed back unchanged.
    static QspiStatus fail(QspiStatus st) {
        (void)abort();
        return st;
    }
};

} // namespace brio
