/*
 * pio.hpp
 *
 * The RP2350's programmable I/O (datasheet chapter 11) for a program
 * that needs an interface the chip has no dedicated block for, or one
 * more of a kind it has: a serial port on any pad, a square wave, a PWM,
 * a sampler, or a protocol of its own written as a PIO program. The
 * smallest use, a serial port on two pads joined by a wire (each pad a
 * system GPIO number; `clock` the program's clock tag, rp2350/clock.hpp):
 *
 *     (void)brio::Pio<0>::reset();                  // the block out of reset
 *     using Tx = brio::PioUartTx<0, 0, 13>;         // PIO0, machine 0, GPIO 13
 *     using Rx = brio::PioUartRx<0, 1, 15>;
 *     Tx::init(clock, 115'200);
 *     Rx::init(clock, 115'200);
 *     Tx::write_wait('A');
 *     if (const auto b = Rx::read_wait()) { ... }
 *
 * Every block is held in reset at power-up (rp2350/resets.hpp) and no
 * task's init() releases it: Pio<n>::reset() does, a cycle through the
 * reset controller that also clears this file's map of the instruction
 * memory. The clock task runs first, because every divider here is
 * computed from the rate the clock type claims.
 *
 * Who calls what. Nothing in this file masks interrupts or keeps a
 * caller's storage. The setup verbs - Pio<n>::reset(), gpio_base(),
 * load()/add(), PioSm::configure()/init(), the tasks' init() and
 * release() - belong to main() or to an active object's handler (a brio
 * component with an event queue the kernel serves one event at a time),
 * and the instruction-memory map they keep has no guard, so one context
 * places programs. The waits are bounded spins: Pio<n>::reset(), the
 * reset controller's wait for RESET_DONE (rp2350/resets.hpp), exec_wait()
 * (100 000 polls), push_wait()/pop_wait() and the tasks'
 * write_wait()/read_wait() (1 000 000), drain_tx() (64 instructions);
 * none blocks for ever. The four tasks are polled and use no interrupt; a
 * program that wants the block's interrupt lines binds the vector itself
 * and calls Pio<n>::isr(line) from it, the body that clears the flag
 * sources it returns. disable_across() reads and writes CTRL whole, so no
 * other context may enable a machine of the same block across it (the
 * comment at it says why).
 *
 * A block is four state machines executing sixteen-bit programs from a
 * shared memory of thirty-two instructions - nine instructions, one
 * cycle each, a delay of up to 31 cycles and a side-set of up to five
 * pins folded into every one -, each machine with two 32-bit scratch
 * registers, an output and an input shift register with their counters,
 * a four-deep FIFO each way (joinable into one of eight, or turned into
 * four randomly addressed registers), a 16.8 clock divider, four pin
 * ranges (OUT, SET, IN, side-set) and a pin to branch on, eight flags
 * shared by the machines of a block and reaching the two system
 * interrupt lines, and a DMA request per FIFO. This chip has three such
 * blocks. Three layers over them - an assembler, then the resource and
 * task layering brio's drivers share:
 *
 *  - The assembler (rp2350/pio_program.hpp, which a PC includes too): the
 *    nine instructions as constexpr encoders
 *    (`pio_jmp` .. `pio_set`, and this chip's `pio_put` / `pio_get`), the
 *    side-set and delay folded in by `pio_side_delay`, a program as
 *    `PioProgram<N>` with its wrap points and side-set shape, JMP
 *    addresses relocated at load. Every program is written here in these
 *    words - there is no pioasm in this tree.
 *  - `Pio<n>` is the block: the reset gate, the GPIO window, the
 *    instruction memory with a first-fit placer, the enables and restarts
 *    in lockstep (CTRL) reaching the neighbouring blocks as well, the
 *    FIFO status and debug words, what the pads are being driven with,
 *    the eight flags, the two interrupt lines with their sixteen sources,
 *    the ISR body.
 *  - `PioSm<n, sm>` is the resource of one machine: its configuration
 *    (the divider, the execution controls, the shift controls, the pin
 *    ranges), the FIFOs and their register face, an instruction executed
 *    at once (SMx_INSTR), the pins claimed through a SET executed on the
 *    side.
 *  - The tasks are the chapter's own programs: `PioUartTx` and
 *    `PioUartRx` (11.6.3, 11.6.4: a serial port on any pin at eight
 *    cycles a bit), `PioSquareWave` (11.2.1's four-cycle wave), `PioPwm`
 *    (11.6.8: a util/pwm_channel.hpp PwmChannel counted by a program).
 *    Any other program is the application's, written with the encoders
 *    above.
 *
 * What this chip added, none of it the RP2040's file retyped (11.1.1
 * states the list; every item below has a verb here):
 *
 *  - A third block. Twelve state machines, three interrupt line pairs,
 *    three sets of DMA requests, and PIO2 as a pin function of its own
 *    (F8). `Pio<n>` takes n < 3, and the three form a ring for the
 *    cross-block features below: the block after PIO2 is PIO0.
 *  - VERSION. DBG_CFGINFO.VERSION reads 1 here and read 0 on the RP2040,
 *    so a program can ask the silicon whether the features of this file
 *    exist at all. `Pio<n>::version()`.
 *  - GPIOBASE, and it is the one thing that changes the meaning of every
 *    pin number in this file. A block still sees 32 GPIOs at a time, but
 *    which 32 is a register: 0 selects GPIO0..31, 16 selects GPIO16..47,
 *    and those two are the only values the bit accepts. Its own
 *    description is that it "relocates GPIO 0 from PIO's point of view",
 *    so the four pin ranges in `PioSmConfig`, EXECCTRL's JMP_PIN and the
 *    index of a WAIT GPIO are all the block's own 0..31 and not the
 *    system's GPIO number - `Pio<n>::pin_index(gpio)` is the single
 *    conversion, and the tasks take system numbers and do it themselves,
 *    refusing a pad outside the window instead of driving the wrong one.
 *  - CTRL's neighbour masks. One write to a block's CTRL can start, stop
 *    or restart the clock dividers of state machines in the block before
 *    and after it, on the same cycle as its own - which is the only way
 *    to put machines of different blocks in lockstep. `enable_across`,
 *    `disable_across`, `restart_clocks_across`.
 *  - All eight flags reach the lines. On the RP2040 only flags 0..3 could
 *    be masked into an interrupt request; here IRQ0_INTE and IRQ1_INTE
 *    are sixteen bits wide and the upper eight are the eight flags, so
 *    `PioInterrupt::flag(f)` takes 0..7.
 *  - SHIFTCTRL.IN_COUNT masks the IN-mapped pins above a count to zero -
 *    which is what makes `MOV X, PINS` usable, that instruction having
 *    had no other way to say how many pins it meant.
 *  - The RX FIFO as four registers. FJOIN_RX_PUT turns a machine's
 *    receive FIFO into four cells the machine writes in any order (the
 *    PUT instruction) and the system reads at RXFn_PUTGETm - a status
 *    register a program keeps up to date and no one blocks on.
 *    FJOIN_RX_GET is the mirror: the system writes, the machine reads.
 *    Both set together give the machine four more scratch registers and
 *    shut the system out. `PioFifoJoin` carries those three modes beside
 *    the two the RP2040 had.
 *  - New instruction forms (11.4): WAIT on JMP_PIN plus an offset of 0..3
 *    (a wait whose pin is the machine's own branch pin and not the IN
 *    mapping); MOV to PINDIRS, which turns every OUT-mapped pin around in
 *    one instruction; the IRQ flags as a source for MOV X, STATUS, so a
 *    program can branch on a flag instead of blocking on it; and an IRQ
 *    index that names a flag of the previous or the next block, with no
 *    cycle of delay between blocks. `PioIrqScope` is that index mode, and
 *    it is where the RP2040's single `relative` flag went: relative is
 *    one of its four values.
 *
 * The pins: any of the GPIOs the package bonds, under function 6 (PIO0),
 * 7 (PIO1) or 8 (PIO2) - every pin of this chip offers all three (9.4). A
 * machine's four ranges are bases and counts modulo 32 over the block's
 * window; on one cycle the highest-numbered machine writing a pin wins,
 * and a side-set beats an OUT or SET of the same machine (11.5.6.1). An
 * input passes a two-flip-flop synchronizer unless INPUT_SYNC_BYPASS says
 * otherwise.
 *
 * The relocation: a JMP carries an absolute address (11.4.2), so a
 * program written from 0 is moved to its load offset by adding the offset
 * to every JMP's target - which is why programs here name their targets
 * from 0 and load() does the adding; an instruction executed through OUT
 * EXEC or MOV EXEC is the application's to relocate.
 *
 * The FIFOs and the DMA: a word pushed to TXFx, a word popped from RXFx;
 * the request of each rises with room or data (12.6.4.1). PIO0's and
 * PIO1's sixteen requests keep the numbers they had on the RP2040 and
 * PIO2's eight are new behind them, which is what pushed every other
 * peripheral's request up the table (rp2350/dma_engine.hpp). A byte-wide
 * read of RXFx + 3 takes the top byte of an entry, where a right-shifting
 * IN leaves eight bits (11.6.4).
 *
 * No erratum of appendix D names this block. What does reach it is
 * RP2350-E9, which is the pads': a floating pad with its input buffer
 * enabled reads high on stepping A2, so a program that watches an
 * undriven pin is watching the leak and not the wire (rp2350/pin.hpp).
 */

#pragma once

#include <stdint.h>
#include <array>
#include <optional>

#include "rp2350/device.hpp"

#include "rp2350/core.hpp"
#include "rp2350/dma_engine.hpp"
#include "rp2350/pin.hpp"
#include "rp2350/pio_program.hpp"
#include "rp2350/resets.hpp"
#include "util/clock.hpp"
#include "util/pwm_channel.hpp"

namespace brio {

/// The SIXTEEN sources of a block's interrupt line (INTR / IRQn_INTE):
/// the four receive FIFOs, the four transmit FIFOs, and ALL EIGHT FLAGS -
/// where the RP2040 offered the lower four alone.
struct PioInterrupt {
    static constexpr uint32_t rx_not_empty(uint8_t sm) { return 1u << (sm & 3u); }
    static constexpr uint32_t tx_not_full(uint8_t sm) { return 1u << (4u + (sm & 3u)); }
    /// Flag 0..7 raised by a machine, or by IRQ_FORCE.
    static constexpr uint32_t flag(uint8_t f) { return 1u << (8u + (f & 7u)); }
    /// The eight flag sources together.
    static constexpr uint32_t all_flags = 0xFF00u;
    static constexpr uint32_t all = 0xFFFFu;
};

/// Which state machines of the block BEFORE and AFTER this one a CTRL
/// write reaches (CTRL's PREV_PIO_MASK and NEXT_PIO_MASK): four bits
/// each, and zero means the write is this block's alone.
struct PioNeighbours {
    uint8_t next = 0;
    uint8_t prev = 0;
    constexpr bool any() const { return (next | prev) != 0u; }
};

// =============================================================================
// The block
// =============================================================================

template <uint8_t n>
struct Pio {
    static_assert(n < pio_block_count, "the RP2350 has PIO0, PIO1 and PIO2 (the RP2040 had two)");
    Pio() = delete;

    static constexpr uint8_t index = n;
    /// The ring the cross-block features run round (11.4.11): the block
    /// after the last one is the first.
    static constexpr uint8_t next_index = static_cast<uint8_t>((n + 1u) % pio_block_count);
    static constexpr uint8_t prev_index = static_cast<uint8_t>((n + pio_block_count - 1u) % pio_block_count);

    static constexpr uint32_t base = n == 0 ? PIO0_BASE : (n == 1 ? PIO1_BASE : PIO2_BASE);
    static constexpr uint32_t reset_bit = n == 0 ? ResetBlock::pio0 : (n == 1 ? ResetBlock::pio1 : ResetBlock::pio2);
    static constexpr PinFunction pin_function =
        n == 0 ? PinFunction::pio0 : (n == 1 ? PinFunction::pio1 : PinFunction::pio2);
    static constexpr IRQn_Type irq(uint8_t line) {
        if constexpr (n == 0) {
            return line == 0 ? PIO0_IRQ_0_IRQn : PIO0_IRQ_1_IRQn;
        } else if constexpr (n == 1) {
            return line == 0 ? PIO1_IRQ_0_IRQn : PIO1_IRQ_1_IRQn;
        } else {
            return line == 0 ? PIO2_IRQ_0_IRQn : PIO2_IRQ_1_IRQn;
        }
    }
    static constexpr Dreq dreq_tx(uint8_t sm) {
        constexpr uint8_t first = n == 0 ? static_cast<uint8_t>(Dreq::pio0_tx0)
                                         : (n == 1 ? static_cast<uint8_t>(Dreq::pio1_tx0) : static_cast<uint8_t>(Dreq::pio2_tx0));
        return static_cast<Dreq>(first + (sm & 3u));
    }
    static constexpr Dreq dreq_rx(uint8_t sm) {
        constexpr uint8_t first = n == 0 ? static_cast<uint8_t>(Dreq::pio0_rx0)
                                         : (n == 1 ? static_cast<uint8_t>(Dreq::pio1_rx0) : static_cast<uint8_t>(Dreq::pio2_rx0));
        return static_cast<Dreq>(first + (sm & 3u));
    }

    static volatile uint32_t& reg(uint32_t offset) { return reg_at(base, offset); }

    /// The block from its reset state: every machine stopped, GPIOBASE
    /// back at zero, the memory as it was (the reset does not clear it),
    /// the placer's map cleared. What a program calls before the first
    /// task or machine of the block is set up - no init() of this file
    /// releases the block - from setup or an active object's handler;
    /// false when RESET_DONE did not rise within its bounded wait.
    static bool reset() {
        used_ = 0;
        return Resets::cycle(reset_bit);
    }
    static void hold() { Resets::hold(reset_bit); }

    // ---- the GPIO window (11.1.1) -------------------------------------------------
    //
    // A block sees 32 GPIOs at a time and GPIOBASE says which 32. Only 0
    // and 16 are writable values, so the two windows are GPIO0..31 and
    // GPIO16..47, and pins 16..31 are in both.

    static constexpr uint8_t gpio_window = 32;

    static uint8_t gpio_base() {
        return static_cast<uint8_t>(reg(PIO_GPIOBASE_OFFSET) & 0x10u);
    }
    /// Move the window. True when `base` is one of the two values the
    /// register accepts; nothing is written otherwise. EVERY MACHINE OF
    /// THE BLOCK follows, so this is a block-level decision and not a
    /// program's.
    static bool gpio_base(uint8_t base_gpio) {
        if (base_gpio != 0u && base_gpio != 16u) {
            return false;
        }
        reg(PIO_GPIOBASE_OFFSET) = base_gpio;
        return true;
    }
    /// The block's own index for a system GPIO: the number every pin
    /// field of PioSmConfig, JMP_PIN and WAIT GPIO is written in. Nothing
    /// for a pad this package has not got, or one outside the window.
    static std::optional<uint8_t> pin_index(uint8_t gpio) {
        if (!Gpio::bonded(gpio)) {
            return {};
        }
        const uint8_t b = gpio_base();
        if (gpio < b || gpio >= b + gpio_window) {
            return {};
        }
        return static_cast<uint8_t>(gpio - b);
    }
    /// Whether the block can reach this pad at all as it stands.
    static bool sees(uint8_t gpio) { return pin_index(gpio).has_value(); }

    // ---- the instruction memory ---------------------------------------------------

    /// Write `program` at `offset`, its JMPs relocated; the slots are
    /// marked used. Refused past the memory or over a used slot.
    template <uint8_t N>
    static bool load(const PioProgram<N>& program, uint8_t offset) {
        if (!program.valid() || offset + N > pio_instruction_count) {
            return false;
        }
        const uint32_t mask = static_cast<uint32_t>(((1ULL << N) - 1u) << offset);
        if ((used_ & mask) != 0u) {
            return false;
        }
        for (uint8_t i = 0; i < N; ++i) {
            reg(PIO_INSTR_MEM0_OFFSET + 4u * (offset + i)) = pio_relocate(program.code[i], offset);
        }
        used_ |= mask;
        return true;
    }
    /// The first free run of N slots, or nullopt.
    template <uint8_t N>
    static std::optional<uint8_t> place(const PioProgram<N>&) {
        for (uint8_t offset = 0; offset + N <= pio_instruction_count; ++offset) {
            const uint32_t mask = static_cast<uint32_t>(((1ULL << N) - 1u) << offset);
            if ((used_ & mask) == 0u) {
                return offset;
            }
        }
        return {};
    }
    /// place() then load(): the offset the program landed at.
    template <uint8_t N>
    static std::optional<uint8_t> add(const PioProgram<N>& program) {
        const auto at = place(program);
        if (!at || !load(program, *at)) {
            return {};
        }
        return at;
    }
    static void unload(uint8_t offset, uint8_t length) {
        used_ &= ~static_cast<uint32_t>(((1ULL << length) - 1u) << offset);
    }
    static uint32_t used_slots() { return used_; }

    // ---- the machines together (CTRL) ---------------------------------------------------
    static void enable(uint8_t mask) { hw_set(reg(PIO_CTRL_OFFSET), mask & 0xFu); }
    static void disable(uint8_t mask) { hw_clear(reg(PIO_CTRL_OFFSET), mask & 0xFu); }
    static uint8_t enabled() { return static_cast<uint8_t>(reg(PIO_CTRL_OFFSET) & PIO_CTRL_SM_ENABLE_BITS); }
    /// SM_RESTART: the machine's internal state cleared - both shift
    /// counters, the contents of the INPUT shift register, the delay
    /// counter, the waiting-on-IRQ state, any stalled instruction written
    /// to SMx_INSTR or run by an EXEC, and a pin write OUT_STICKY was
    /// holding. THE PC, THE OSR, X AND Y AND THE FIFOS ARE LEFT, which is
    /// what makes this the way to drop a stall without losing a
    /// measurement a program left in a scratch register.
    static void restart(uint8_t mask) { hw_set(reg(PIO_CTRL_OFFSET), static_cast<uint32_t>(mask & 0xFu) << PIO_CTRL_SM_RESTART_LSB); }
    /// CLKDIV_RESTART: the dividers of `mask` restarted from phase 0
    /// together - machines with one divisor then run in lockstep.
    static void restart_clocks(uint8_t mask) {
        hw_set(reg(PIO_CTRL_OFFSET), static_cast<uint32_t>(mask & 0xFu) << PIO_CTRL_CLKDIV_RESTART_LSB);
    }

    // ---- and the machines of the neighbouring blocks with them (11.1.1) ------------------
    //
    // The three operations that have a NEXTPREV twin are all of them
    // SIMULTANEITY verbs: the point is that the enable, the disable or the
    // divider restart lands on the same cycle in two blocks, which nothing
    // else on this chip can arrange. So each is ONE bus write.
    //
    // Enable and the divider restart are pure ORs, so they go through the
    // SET alias and read nothing. A disable is not: the local SM_ENABLE
    // bits must go DOWN while the NEXTPREV bits go UP, and no single alias
    // does both - so that one reads CTRL and writes it whole, which is a
    // read-modify-write and wants no other context enabling a machine of
    // this block across it.

    static void enable_across(uint8_t mask, PioNeighbours nb) {
        hw_set(reg(PIO_CTRL_OFFSET), static_cast<uint32_t>(mask & 0xFu) | PIO_CTRL_NEXTPREV_SM_ENABLE_BITS | neighbour_bits(nb));
    }
    static void disable_across(uint8_t mask, PioNeighbours nb) {
        const uint32_t live = static_cast<uint32_t>(enabled()) & ~static_cast<uint32_t>(mask & 0xFu);
        reg(PIO_CTRL_OFFSET) = live | PIO_CTRL_NEXTPREV_SM_DISABLE_BITS | neighbour_bits(nb);
    }
    static void restart_clocks_across(uint8_t mask, PioNeighbours nb) {
        hw_set(reg(PIO_CTRL_OFFSET), (static_cast<uint32_t>(mask & 0xFu) << PIO_CTRL_CLKDIV_RESTART_LSB) |
                                         PIO_CTRL_NEXTPREV_CLKDIV_RESTART_BITS | neighbour_bits(nb));
    }

    // ---- the status words ---------------------------------------------------------------
    static uint32_t fifo_status() { return reg(PIO_FSTAT_OFFSET); }
    static uint32_t fifo_debug() { return reg(PIO_FDEBUG_OFFSET); }
    static void clear_fifo_debug(uint32_t mask) { reg(PIO_FDEBUG_OFFSET) = mask; }
    static uint32_t fifo_levels() { return reg(PIO_FLEVEL_OFFSET); }
    /// DBG_CFGINFO: what the silicon was built with. `version()` is this
    /// chip's addition and the way a program tells the two PIOs apart.
    static uint8_t version() {
        return static_cast<uint8_t>((reg(PIO_DBG_CFGINFO_OFFSET) & PIO_DBG_CFGINFO_VERSION_BITS) >> PIO_DBG_CFGINFO_VERSION_LSB);
    }
    static uint8_t memory_size() { return static_cast<uint8_t>((reg(PIO_DBG_CFGINFO_OFFSET) & PIO_DBG_CFGINFO_IMEM_SIZE_BITS) >> PIO_DBG_CFGINFO_IMEM_SIZE_LSB); }
    static uint8_t machine_count() { return static_cast<uint8_t>((reg(PIO_DBG_CFGINFO_OFFSET) & PIO_DBG_CFGINFO_SM_COUNT_BITS) >> PIO_DBG_CFGINFO_SM_COUNT_LSB); }
    static uint8_t fifo_depth() { return static_cast<uint8_t>(reg(PIO_DBG_CFGINFO_OFFSET) & PIO_DBG_CFGINFO_FIFO_DEPTH_BITS); }
    /// What the block is driving onto the pads of its window, level and
    /// direction: the one way to see a machine's output without a wire.
    static uint32_t pad_out() { return reg(PIO_DBG_PADOUT_OFFSET); }
    static uint32_t pad_oe() { return reg(PIO_DBG_PADOE_OFFSET); }
    /// The synchronizer bypass, one bit per pin of the window.
    static void sync_bypass(uint32_t mask) { reg(PIO_INPUT_SYNC_BYPASS_OFFSET) = mask; }
    static uint32_t sync_bypass() { return reg(PIO_INPUT_SYNC_BYPASS_OFFSET); }

    // ---- the eight flags ----------------------------------------------------------------
    static uint8_t flags() { return static_cast<uint8_t>(reg(PIO_IRQ_OFFSET) & 0xFFu); }
    static bool flag(uint8_t f) { return (flags() & (1u << (f & 7u))) != 0u; }
    /// Write-one-to-clear.
    static void clear_flags(uint8_t mask) { reg(PIO_IRQ_OFFSET) = mask; }
    /// IRQ_FORCE: raised as a machine would, visible to the machines.
    static void raise_flags(uint8_t mask) { reg(PIO_IRQ_FORCE_OFFSET) = mask; }

    // ---- the two interrupt lines --------------------------------------------------------
    static volatile uint32_t& inte(uint8_t line) { return reg(line == 0 ? PIO_IRQ0_INTE_OFFSET : PIO_IRQ1_INTE_OFFSET); }
    static volatile uint32_t& intf(uint8_t line) { return reg(line == 0 ? PIO_IRQ0_INTF_OFFSET : PIO_IRQ1_INTF_OFFSET); }
    static volatile uint32_t& ints(uint8_t line) { return reg(line == 0 ? PIO_IRQ0_INTS_OFFSET : PIO_IRQ1_INTS_OFFSET); }
    static void interrupts(uint8_t line, uint32_t mask, bool on) {
        if (on) { hw_set(inte(line), mask & PioInterrupt::all); } else { hw_clear(inte(line), mask & PioInterrupt::all); }
    }
    static void interrupts_only(uint8_t line, uint32_t mask) { inte(line) = mask & PioInterrupt::all; }
    static uint32_t raw_pending() { return reg(PIO_INTR_OFFSET) & PioInterrupt::all; }
    static uint32_t pending(uint8_t line) { return ints(line) & PioInterrupt::all; }
    static void force(uint8_t line, uint32_t mask, bool on) {
        if (on) { hw_set(intf(line), mask & PioInterrupt::all); } else { hw_clear(intf(line), mask & PioInterrupt::all); }
    }
    /// The ISR body of `line`: the raised-and-enabled sources; a flag
    /// source is cleared here (the FIFO sources clear by moving data).
    [[gnu::always_inline]] static uint32_t isr(uint8_t line) {
        const uint32_t up = pending(line);
        if ((up & PioInterrupt::all_flags) != 0u) {
            clear_flags(static_cast<uint8_t>((up >> 8) & 0xFFu));
        }
        return up;
    }

private:
    static constexpr uint32_t neighbour_bits(PioNeighbours nb) {
        return (static_cast<uint32_t>(nb.next & 0xFu) << PIO_CTRL_NEXT_PIO_MASK_LSB) |
               (static_cast<uint32_t>(nb.prev & 0xFu) << PIO_CTRL_PREV_PIO_MASK_LSB);
    }
    static inline uint32_t used_ = 0;
};

// =============================================================================
// The resource: one machine
// =============================================================================

template <uint8_t n, uint8_t sm>
struct PioSm {
    static_assert(sm < pio_sm_count, "a PIO block has four state machines, 0..3");
    PioSm() = delete;

    using Block = Pio<n>;
    static constexpr uint8_t index = sm;
    static constexpr uint8_t bit = static_cast<uint8_t>(1u << sm);
    static constexpr uint32_t stride = PIO_SM1_CLKDIV_OFFSET - PIO_SM0_CLKDIV_OFFSET;
    static constexpr Dreq dreq_tx = Block::dreq_tx(sm);
    static constexpr Dreq dreq_rx = Block::dreq_rx(sm);

    static volatile uint32_t& clkdiv() { return Block::reg(PIO_SM0_CLKDIV_OFFSET + stride * sm); }
    static volatile uint32_t& execctrl() { return Block::reg(PIO_SM0_EXECCTRL_OFFSET + stride * sm); }
    static volatile uint32_t& shiftctrl() { return Block::reg(PIO_SM0_SHIFTCTRL_OFFSET + stride * sm); }
    static volatile uint32_t& pinctrl() { return Block::reg(PIO_SM0_PINCTRL_OFFSET + stride * sm); }
    static volatile uint32_t& txf() { return Block::reg(PIO_TXF0_OFFSET + 4u * sm); }
    static volatile uint32_t& rxf() { return Block::reg(PIO_RXF0_OFFSET + 4u * sm); }
    static volatile void* tx_address() { return &txf(); }
    static volatile void* rx_address() { return &rxf(); }
    /// The top byte of an RX entry, for a byte-wide reader of a
    /// right-shifted eight-bit word (11.6.4).
    static volatile void* rx_top_byte_address() {
        return reinterpret_cast<volatile uint8_t*>(&rxf()) + 3;
    }
    /// The receive FIFO's four cells as REGISTERS (11.4.8, 11.4.9): the
    /// system's end of FJOIN_RX_PUT (read) and FJOIN_RX_GET (write). With
    /// neither join bit set, or with both, this address answers nothing
    /// useful - the storage belongs to the queue, or to the machine.
    static volatile uint32_t& putget(uint8_t entry) {
        return Block::reg(PIO_RXF0_PUTGET0_OFFSET + 16u * sm + 4u * (entry & 3u));
    }

    /// The four registers written, the machine DISABLED first (the caller
    /// enables); refused for a value out of range. CHANGING THE JOIN
    /// DISCARDS WHAT THE FIFOS HELD (11.5.3).
    static bool configure(const PioSmConfig& c) {
        if (!pio_sm_config_valid(c)) {
            return false;
        }
        Block::disable(bit);
        clkdiv() = c.clock.reg();
        execctrl() = pio_execctrl_of(c);
        shiftctrl() = pio_shiftctrl_of(c);
        pinctrl() = pio_pinctrl_of(c);
        return true;
    }
    /// The whole start: configured with the program's wrap points at
    /// `offset`, restarted, its divider restarted, the FIFOs drained, the
    /// PC put at `offset` (a JMP executed) - still disabled.
    template <uint8_t N>
    static bool init(const PioProgram<N>& program, uint8_t offset, PioSmConfig c) {
        c.wrap_bottom = static_cast<uint8_t>(offset + program.wrap_bottom);
        c.wrap_top = static_cast<uint8_t>(offset + program.wrap_top);
        c.side = program.side;
        if (!configure(c)) {
            return false;
        }
        Block::restart(bit);
        Block::restart_clocks(bit);
        drain_tx();
        drain_rx();
        exec(pio_jmp(PioJmp::always, offset));
        return true;
    }
    static void enable(bool on) {
        if (on) { Block::enable(bit); } else { Block::disable(bit); }
    }
    static bool enabled() { return (Block::enabled() & bit) != 0u; }
    static void restart() { Block::restart(bit); }
    static void clock(PioClockDiv d) { clkdiv() = d.reg(); }

    // ---- an instruction now ------------------------------------------------------------
    /// SMx_INSTR: executed at once, the program resumed after; a JMP moves
    /// the PC. A DISABLED machine executes these and nothing else, which
    /// is what makes them the way to set a machine up. Refused while a
    /// previous one still stalls.
    static bool exec(PioInstr i) {
        if (exec_stalled()) {
            return false;
        }
        Block::reg(PIO_SM0_INSTR_OFFSET + stride * sm) = i;
        return true;
    }
    /// The same, waited for (bounded): true once it completed.
    static bool exec_wait(PioInstr i, uint32_t spins = 100'000u) {
        if (!exec(i)) {
            return false;
        }
        while (exec_stalled() && spins-- != 0u) {
        }
        return !exec_stalled();
    }
    static bool exec_stalled() { return (execctrl() & PIO_SM0_EXECCTRL_EXEC_STALLED_BITS) != 0u; }
    /// The PC, and the instruction under it.
    static uint8_t address() { return static_cast<uint8_t>(Block::reg(PIO_SM0_ADDR_OFFSET + stride * sm) & 0x1Fu); }
    static PioInstr instruction() { return static_cast<PioInstr>(Block::reg(PIO_SM0_INSTR_OFFSET + stride * sm) & 0xFFFFu); }

    /// The pins `base`..`base + count - 1` OF THE BLOCK'S WINDOW set as
    /// outputs or inputs, and driven, through a SET executed on the side
    /// with PINCTRL borrowed for the moment - the vendor's way to claim
    /// pins for a program before it runs. Up to five at a time; more take
    /// several. `base` is what `Pio<n>::pin_index` returns, not a system
    /// GPIO number.
    static void pin_directions(uint8_t base, uint8_t count, bool output) {
        set_range(base, count, PioSetTo::pindirs, output ? 0x1Fu : 0u);
    }
    static void pin_levels(uint8_t base, uint8_t count, bool high) {
        set_range(base, count, PioSetTo::pins, high ? 0x1Fu : 0u);
    }

    // ---- the FIFOs --------------------------------------------------------------------------
    static bool tx_full() { return (Block::fifo_status() & (PIO_FSTAT_TXFULL_BITS & (1u << (16u + sm)))) != 0u; }
    static bool tx_empty() { return (Block::fifo_status() & (1u << (24u + sm))) != 0u; }
    static bool rx_full() { return (Block::fifo_status() & (1u << sm)) != 0u; }
    static bool rx_empty() { return (Block::fifo_status() & (1u << (8u + sm))) != 0u; }
    static uint8_t tx_level() { return static_cast<uint8_t>((Block::fifo_levels() >> (8u * sm)) & 0xFu); }
    static uint8_t rx_level() { return static_cast<uint8_t>((Block::fifo_levels() >> (8u * sm + 4u)) & 0xFu); }
    static void push(uint32_t word) { txf() = word; }
    static uint32_t pop() { return rxf(); }
    /// Blocking, bounded: false when the FIFO stayed full / empty.
    static bool push_wait(uint32_t word, uint32_t spins = 1'000'000u) {
        while (tx_full() && spins-- != 0u) {
        }
        if (tx_full()) {
            return false;
        }
        push(word);
        return true;
    }
    static std::optional<uint32_t> pop_wait(uint32_t spins = 1'000'000u) {
        while (rx_empty() && spins-- != 0u) {
        }
        if (rx_empty()) {
            return {};
        }
        return pop();
    }
    static void drain_rx() {
        while (!rx_empty()) {
            (void)pop();
        }
    }
    /// The TX FIFO emptied the vendor's way: one word consumed per
    /// instruction executed on the side - an OUT NULL, 32 under autopull,
    /// a non-blocking PULL otherwise -, the machine disabled meanwhile;
    /// bounded.
    static void drain_tx() {
        const bool was = enabled();
        Block::disable(bit);
        const bool autopull = (shiftctrl() & PIO_SM0_SHIFTCTRL_AUTOPULL_BITS) != 0u;
        const PioInstr eat = autopull ? pio_out(PioOut::null, 32) : pio_pull(false, false);
        for (uint8_t spins = 0; !tx_empty() && spins < 64u; ++spins) {
            (void)exec_wait(eat, 1000);
        }
        if (was) {
            Block::enable(bit);
        }
    }
    /// FDEBUG's four sticky flags of this machine, and their clear.
    static bool tx_stalled() { return (Block::fifo_debug() & (1u << (24u + sm))) != 0u; }
    static bool tx_overflowed() { return (Block::fifo_debug() & (1u << (16u + sm))) != 0u; }
    static bool rx_underflowed() { return (Block::fifo_debug() & (1u << (8u + sm))) != 0u; }
    static bool rx_stalled() { return (Block::fifo_debug() & (1u << sm)) != 0u; }
    static void clear_fifo_debug() { Block::clear_fifo_debug((1u << (24u + sm)) | (1u << (16u + sm)) | (1u << (8u + sm)) | (1u << sm)); }

    /// This machine's two interrupt sources (11.7's IRQ0_INTE).
    static constexpr uint32_t interrupt_rx_not_empty = PioInterrupt::rx_not_empty(sm);
    static constexpr uint32_t interrupt_tx_not_full = PioInterrupt::tx_not_full(sm);

private:
    static void set_range(uint8_t base, uint8_t count, PioSetTo what, uint8_t value) {
        const uint32_t saved = pinctrl();
        while (count > 0u) {
            const uint8_t now = count > 5u ? 5u : count;
            pinctrl() = (static_cast<uint32_t>(now) << PIO_SM0_PINCTRL_SET_COUNT_LSB) |
                        (static_cast<uint32_t>(base & 0x1Fu) << PIO_SM0_PINCTRL_SET_BASE_LSB);
            (void)exec_wait(pio_set(what, value));
            base = static_cast<uint8_t>(base + now);
            count = static_cast<uint8_t>(count - now);
        }
        pinctrl() = saved;
    }
};

// =============================================================================
// The chapter's own programs, as tasks
// =============================================================================

/**
 * PioUartTx<n, sm, pin>: a transmitter on any pin at eight machine cycles
 * a bit. The FIFO is joined into eight entries of one byte each; the DMA
 * request is `Sm::dreq_tx` on `tx_address()`.
 *
 * `pin` is a system GPIO number and init() converts it through the
 * block's GPIO window, refusing a pad the window does not cover.
 *
 * init(clock, baud) is a setup verb on a block already out of reset
 * (Pio<n>::reset()): false, and the machine not started, when no divider
 * reaches eight cycles a bit at the clock's claimed rate, when the
 * window does not cover the pad, or when the instruction memory has no
 * free run of four slots. write() pushes with no check (a byte written
 * to a full FIFO is lost, FDEBUG's TXOVER); write_wait() spins, bounded,
 * for room and answers false when none came. Both from one context.
 */
template <uint8_t n, uint8_t sm, uint8_t pin>
struct PioUartTx {
    PioUartTx() = delete;
    static_assert(pin < gpio_count, "brio PioUartTx: no such GPIO in this package");
    using Block = Pio<n>;
    using Sm = PioSm<n, sm>;

    template <typename Clock>
    static bool init(Clock clock, uint32_t baud) {
        const auto div = pio_clock_div_for(clock_hz(clock), baud * 8u);
        const auto at_pin = Block::pin_index(pin);
        if (!div || !at_pin) {
            return false;
        }
        const auto at = Block::add(pio_uart_tx_program);
        if (!at) {
            return false;
        }
        offset_ = *at;
        Sm::pin_levels(*at_pin, 1, true);
        Sm::pin_directions(*at_pin, 1, true);
        Pin<pin>::function(Block::pin_function);
        PioSmConfig c{};
        c.clock = *div;
        c.out_shift_right = true;
        c.autopull = false;
        c.pull_threshold = 32;
        c.out_base = *at_pin;
        c.out_count = 1;
        c.sideset_base = *at_pin;
        c.fifo_join = PioFifoJoin::tx;
        if (!Sm::init(pio_uart_tx_program, offset_, c)) {
            return false;
        }
        Sm::enable(true);
        return true;
    }
    static bool writable() { return !Sm::tx_full(); }
    static void write(uint8_t byte) { Sm::push(byte); }
    static bool write_wait(uint8_t byte) { return Sm::push_wait(byte); }
    static bool idle() { return Sm::tx_empty() && Sm::address() == offset_; }
    static volatile void* tx_address() { return Sm::tx_address(); }
    static void release() {
        Sm::enable(false);
        Block::unload(offset_, pio_uart_tx_program.length);
        Pin<pin>::release();
    }

private:
    static inline uint8_t offset_ = 0;
};

/**
 * PioUartRx<n, sm, pin>: a receiver on any pin, the byte in the top eight
 * bits of each RX entry (`read()` takes it), a frame without its stop bit
 * counted in flag 4 + sm (`frame_error()`), the FIFO joined into eight;
 * the DMA request is `Sm::dreq_rx` on `rx_top_byte_address()` for a byte
 * engine.
 *
 * init(clock, baud, pull) is a setup verb on a block already out of
 * reset, the pad pulled up by default: false for the same three reasons
 * as the transmitter's (the divider, the window, nine free slots).
 * read_wait() spins, bounded, and answers nothing when no byte came;
 * read() pops with no check.
 *
 * A FULL FIFO LOSES FRAMES, AND overrun() SAYS SO. The program ends each
 * good frame on a blocking push: with the eight entries full the machine
 * waits there, and every frame that crosses the pad meanwhile is never
 * sampled; when a read frees an entry the push completes and the machine
 * waits for the next start bit wherever the line is. The wait sets the
 * machine's RXSTALL in FDEBUG (FDEBUG's description, 11.7), which stays set
 * until written: overrun() reads it and clears it, so it answers whether
 * the machine waited on a full FIFO since init() or the last overrun(),
 * the may-have-lost flag a reader polls - frames were lost if any began
 * during the wait. A reader that keeps the FIFO from filling never sees
 * it. AND THE BYTES AFTER AN OVERRUN ARE SUSPECT UNTIL THE LINE IDLES: a
 * push that completes while a frame is on the wire leaves the machine
 * waiting for a start bit in the middle of that frame, where the next
 * data bit at zero passes for one; its samples then straddle two frames,
 * and when the bit its stop check falls on is one, it pushes a byte
 * nobody sent (the program's arithmetic, pio_uart_rx_program; letter o of
 * the PIO suite stages it). The machine is back in step at the first
 * start bit after an idle stretch of a frame.
 */
template <uint8_t n, uint8_t sm, uint8_t pin>
struct PioUartRx {
    PioUartRx() = delete;
    static_assert(pin < gpio_count, "brio PioUartRx: no such GPIO in this package");
    using Block = Pio<n>;
    using Sm = PioSm<n, sm>;
    static constexpr uint8_t frame_flag = static_cast<uint8_t>(4u + sm);
    /// The machine's RXSTALL bit in FDEBUG.
    static constexpr uint32_t rx_stall_bit = 1u << sm;

    template <typename Clock>
    static bool init(Clock clock, uint32_t baud, PinPull pull = PinPull::up) {
        const auto div = pio_clock_div_for(clock_hz(clock), baud * 8u);
        const auto at_pin = Block::pin_index(pin);
        if (!div || !at_pin) {
            return false;
        }
        const auto at = Block::add(pio_uart_rx_program);
        if (!at) {
            return false;
        }
        offset_ = *at;
        Sm::pin_directions(*at_pin, 1, false);
        Pin<pin>::function(Block::pin_function, {.pull = pull});
        PioSmConfig c{};
        c.clock = *div;
        c.in_base = *at_pin;
        c.jmp_pin = *at_pin;
        c.in_shift_right = true;
        c.autopush = false;
        c.push_threshold = 32;
        c.fifo_join = PioFifoJoin::rx;
        if (!Sm::init(pio_uart_rx_program, offset_, c)) {
            return false;
        }
        Block::clear_flags(static_cast<uint8_t>(1u << frame_flag));
        Block::clear_fifo_debug(rx_stall_bit);   // a stall left by an earlier program is not this receiver's
        Sm::enable(true);
        return true;
    }
    static bool readable() { return !Sm::rx_empty(); }
    static uint8_t read() { return static_cast<uint8_t>(Sm::pop() >> 24); }
    static std::optional<uint8_t> read_wait(uint32_t spins = 1'000'000u) {
        const auto w = Sm::pop_wait(spins);
        if (!w) {
            return {};
        }
        return static_cast<uint8_t>(*w >> 24);
    }
    /// A frame arrived without its stop bit (or the line broke): the flag
    /// the program raises, cleared here.
    static bool frame_error() {
        const bool up = Block::flag(frame_flag);
        if (up) {
            Block::clear_flags(static_cast<uint8_t>(1u << frame_flag));
        }
        return up;
    }
    /// The machine waited on a full FIFO since init() or the last call
    /// (the struct's comment): RXSTALL read and, when set, cleared. Any
    /// frame that began during the wait was lost. One register read, and
    /// a write-one-to-clear when set (idempotent), from any context; the
    /// caller decides what a loss means to its stream.
    static bool overrun() {
        const bool up = (Block::fifo_debug() & rx_stall_bit) != 0u;
        if (up) {
            Block::clear_fifo_debug(rx_stall_bit);
        }
        return up;
    }
    static volatile void* rx_top_byte_address() { return Sm::rx_top_byte_address(); }
    static void release() {
        Sm::enable(false);
        Block::unload(offset_, pio_uart_rx_program.length);
        Pin<pin>::release();
    }

private:
    static inline uint8_t offset_ = 0;
};

/**
 * PioSquareWave<n, sm, pin>: a 50 % wave at a quarter of the machine's
 * clock - `hz` asked for, the divider solved for four times it.
 */
template <uint8_t n, uint8_t sm, uint8_t pin>
struct PioSquareWave {
    PioSquareWave() = delete;
    static_assert(pin < gpio_count, "brio PioSquareWave: no such GPIO in this package");
    using Block = Pio<n>;
    using Sm = PioSm<n, sm>;

    template <typename Clock>
    static bool init(Clock clock, uint32_t hz) {
        const auto div = pio_clock_div_for(clock_hz(clock), hz * 4u);
        const auto at_pin = Block::pin_index(pin);
        if (!div || !at_pin) {
            return false;
        }
        const auto at = Block::add(pio_square_wave_program);
        if (!at) {
            return false;
        }
        offset_ = *at;
        Sm::pin_directions(*at_pin, 1, true);
        Pin<pin>::function(Block::pin_function);
        PioSmConfig c{};
        c.clock = *div;
        c.set_base = *at_pin;
        c.set_count = 1;
        if (!Sm::init(pio_square_wave_program, offset_, c)) {
            return false;
        }
        Sm::enable(true);
        return true;
    }
    static void release() {
        Sm::enable(false);
        Block::unload(offset_, pio_square_wave_program.length);
        Pin<pin>::release();
    }

private:
    static inline uint8_t offset_ = 0;
};

/**
 * PioPwm<n, sm, pin, period>: 11.6.8's PWM as a util/pwm_channel.hpp
 * PwmChannel - `max` = period, the level pulled from the FIFO once per
 * pulse and kept when none arrives. A pulse takes (period + 1) x 3
 * machine cycles (the count loop is three instructions).
 */
template <uint8_t n, uint8_t sm, uint8_t pin, uint16_t period = 0xFFFF>
struct PioPwm {
    PioPwm() = delete;
    static_assert(pin < gpio_count, "brio PioPwm: no such GPIO in this package");
    static_assert(period > 0u, "a PWM period of zero has no duty to set");
    using Block = Pio<n>;
    using Sm = PioSm<n, sm>;
    static constexpr uint16_t max = period;
    static constexpr uint32_t cycles_per_pulse = (static_cast<uint32_t>(period) + 1u) * 3u;

    /// The machine at `divider`; the period loaded into the ISR through
    /// the FIFO and two instructions executed on the side (11.6.8).
    static bool init(PioClockDiv divider = {}) {
        const auto at_pin = Block::pin_index(pin);
        if (!at_pin) {
            return false;
        }
        const auto at = Block::add(pio_pwm_program);
        if (!at) {
            return false;
        }
        offset_ = *at;
        Sm::pin_directions(*at_pin, 1, true);
        Pin<pin>::function(Block::pin_function);
        PioSmConfig c{};
        c.clock = divider;
        c.sideset_base = *at_pin;
        if (!Sm::init(pio_pwm_program, offset_, c)) {
            return false;
        }
        Sm::push(period);
        // The period into ISR by two forced instructions, each bounded: one
        // that does not complete leaves no period, and init() says so.
        if (!Sm::exec_wait(pio_pull(false, false)) || !Sm::exec_wait(pio_out(PioOut::isr, 32))) {
            return false;
        }
        Sm::push(0);
        Sm::enable(true);
        return true;
    }
    static void duty(uint16_t v) { Sm::push(v > max ? max : v); }
    static void release() {
        Sm::enable(false);
        Block::unload(offset_, pio_pwm_program.length);
        Pin<pin>::release();
    }

private:
    static inline uint8_t offset_ = 0;
};

// =============================================================================
// What this file claims, pinned at compile time
// =============================================================================

// The field positions of rp2350/pio_program.hpp are the device header's.
static_assert(pio_field::execctrl_inline_out_en_bits == PIO_SM0_EXECCTRL_INLINE_OUT_EN_BITS);
static_assert(pio_field::execctrl_jmp_pin_lsb == PIO_SM0_EXECCTRL_JMP_PIN_LSB);
static_assert(pio_field::execctrl_out_en_sel_lsb == PIO_SM0_EXECCTRL_OUT_EN_SEL_LSB);
static_assert(pio_field::execctrl_out_sticky_bits == PIO_SM0_EXECCTRL_OUT_STICKY_BITS);
static_assert(pio_field::execctrl_side_en_bits == PIO_SM0_EXECCTRL_SIDE_EN_BITS);
static_assert(pio_field::execctrl_side_pindir_bits == PIO_SM0_EXECCTRL_SIDE_PINDIR_BITS);
static_assert(pio_field::execctrl_status_n_lsb == PIO_SM0_EXECCTRL_STATUS_N_LSB);
static_assert(pio_field::execctrl_status_sel_bits == PIO_SM0_EXECCTRL_STATUS_SEL_BITS);
static_assert(pio_field::execctrl_status_sel_lsb == PIO_SM0_EXECCTRL_STATUS_SEL_LSB);
static_assert(pio_field::execctrl_wrap_bottom_lsb == PIO_SM0_EXECCTRL_WRAP_BOTTOM_LSB);
static_assert(pio_field::execctrl_wrap_top_lsb == PIO_SM0_EXECCTRL_WRAP_TOP_LSB);
static_assert(pio_field::pinctrl_in_base_lsb == PIO_SM0_PINCTRL_IN_BASE_LSB);
static_assert(pio_field::pinctrl_out_base_lsb == PIO_SM0_PINCTRL_OUT_BASE_LSB);
static_assert(pio_field::pinctrl_out_count_lsb == PIO_SM0_PINCTRL_OUT_COUNT_LSB);
static_assert(pio_field::pinctrl_set_base_lsb == PIO_SM0_PINCTRL_SET_BASE_LSB);
static_assert(pio_field::pinctrl_set_count_lsb == PIO_SM0_PINCTRL_SET_COUNT_LSB);
static_assert(pio_field::pinctrl_sideset_base_lsb == PIO_SM0_PINCTRL_SIDESET_BASE_LSB);
static_assert(pio_field::pinctrl_sideset_count_lsb == PIO_SM0_PINCTRL_SIDESET_COUNT_LSB);
static_assert(pio_field::shiftctrl_autopull_bits == PIO_SM0_SHIFTCTRL_AUTOPULL_BITS);
static_assert(pio_field::shiftctrl_autopush_bits == PIO_SM0_SHIFTCTRL_AUTOPUSH_BITS);
static_assert(pio_field::shiftctrl_fjoin_rx_bits == PIO_SM0_SHIFTCTRL_FJOIN_RX_BITS);
static_assert(pio_field::shiftctrl_fjoin_rx_get_bits == PIO_SM0_SHIFTCTRL_FJOIN_RX_GET_BITS);
static_assert(pio_field::shiftctrl_fjoin_rx_put_bits == PIO_SM0_SHIFTCTRL_FJOIN_RX_PUT_BITS);
static_assert(pio_field::shiftctrl_fjoin_tx_bits == PIO_SM0_SHIFTCTRL_FJOIN_TX_BITS);
static_assert(pio_field::shiftctrl_in_count_bits == PIO_SM0_SHIFTCTRL_IN_COUNT_BITS);
static_assert(pio_field::shiftctrl_in_count_lsb == PIO_SM0_SHIFTCTRL_IN_COUNT_LSB);
static_assert(pio_field::shiftctrl_in_shiftdir_bits == PIO_SM0_SHIFTCTRL_IN_SHIFTDIR_BITS);
static_assert(pio_field::shiftctrl_out_shiftdir_bits == PIO_SM0_SHIFTCTRL_OUT_SHIFTDIR_BITS);
static_assert(pio_field::shiftctrl_pull_thresh_lsb == PIO_SM0_SHIFTCTRL_PULL_THRESH_LSB);
static_assert(pio_field::shiftctrl_push_thresh_lsb == PIO_SM0_SHIFTCTRL_PUSH_THRESH_LSB);

static_assert(PwmChannel<PioPwm<2, 0, 17, 999>>);

// The three blocks are a ring, and each one's requests, reset line, pin
// function and pair of interrupt lines are its own.
static_assert(Pio<0>::next_index == 1u && Pio<1>::next_index == 2u && Pio<2>::next_index == 0u);
static_assert(Pio<0>::prev_index == 2u && Pio<1>::prev_index == 0u && Pio<2>::prev_index == 1u);
static_assert(Pio<0>::pin_function == PinFunction::pio0 && Pio<2>::pin_function == PinFunction::pio2);
static_assert(PioSm<0, 2>::dreq_rx == Dreq::pio0_rx2 && PioSm<1, 3>::dreq_tx == Dreq::pio1_tx3);
static_assert(PioSm<2, 0>::dreq_tx == Dreq::pio2_tx0 && PioSm<2, 3>::dreq_rx == Dreq::pio2_rx3);
static_assert(Pio<2>::irq(0) == PIO2_IRQ_0_IRQn && Pio<2>::irq(1) == PIO2_IRQ_1_IRQn);
static_assert(PioInterrupt::flag(7) == 0x8000u && PioInterrupt::flag(0) == 0x0100u && PioInterrupt::all == 0xFFFFu);

} // namespace brio
