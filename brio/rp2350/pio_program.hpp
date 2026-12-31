/*
 * pio_program.hpp
 *
 * A PIO program and the settings of the machine that runs it, as plain
 * constants (RP2350 datasheet, chapter 11): the nine instructions as
 * constexpr encoders, a program as an array of their words with its wrap
 * points and side-set shape, and one state machine's configuration with
 * the register words it makes. A program of two instructions, a pin that
 * toggles every cycle:
 *
 *     constexpr brio::PioProgram<2> toggle{.code = {
 *         brio::pio_set(brio::PioSetTo::pins, 1),
 *         brio::pio_set(brio::PioSetTo::pins, 0),
 *     }};
 *
 * Nothing here touches a register and no device header is included, so
 * the same words are built on a chip, where rp2350/pio.hpp loads them into
 * a block, and on a PC, where the model of a block runs them
 * (brio/host/sim_pio.hpp).
 *
 * JMP addresses are written from 0 and moved to where the program lands
 * when it is loaded (pio_relocate); every pin number in PioSmConfig is the
 * block's own 0..31. The chapter's own programs that brio offers as tasks
 * are at the end of the file as constants.
 */

#pragma once

#include <stdint.h>
#include <array>
#include <optional>

namespace brio {

// =============================================================================
// The assembler
// =============================================================================

using PioInstr = uint16_t;

/// This chip's PIO, as built (11.1, and DBG_CFGINFO reports each of them
/// back at run time).
inline constexpr uint8_t pio_block_count = 3;
inline constexpr uint8_t pio_instruction_count = 32;
inline constexpr uint8_t pio_sm_count = 4;
inline constexpr uint8_t pio_fifo_depth = 4;
inline constexpr uint8_t pio_flag_count = 8;
/// DBG_CFGINFO.VERSION: 0 was the RP2040's PIO, 1 is this one.
inline constexpr uint8_t pio_version = 1;

/// JMP's condition (11.4.2).
enum class PioJmp : uint8_t { always = 0, x_zero = 1, x_dec = 2, y_zero = 3, y_dec = 4, x_ne_y = 5, pin = 6, osr_not_empty = 7 };
/// WAIT's source (11.4.3). `jmppin` is this chip's own: the pin EXECCTRL's
/// JMP_PIN names, plus an offset of 0..3, which gives a WAIT a pin
/// mapping of its own independent of the IN range.
enum class PioWaitOn : uint8_t { gpio = 0, pin = 1, irq = 2, jmppin = 3 };
/// IN's source (11.4.4).
enum class PioIn : uint8_t { pins = 0, x = 1, y = 2, null = 3, isr = 6, osr = 7 };
/// OUT's destination (11.4.5).
enum class PioOut : uint8_t { pins = 0, x = 1, y = 2, null = 3, pindirs = 4, pc = 5, isr = 6, exec = 7 };
/// MOV's destination, operation and source (11.4.10). `pindirs` is this
/// chip's own (destination 3, reserved on the RP2040): MOV PINDIRS, NULL
/// and MOV PINDIRS, ~NULL turn every OUT-mapped pin around at once.
enum class PioMovTo : uint8_t { pins = 0, x = 1, y = 2, pindirs = 3, exec = 4, pc = 5, isr = 6, osr = 7 };
enum class PioMovOp : uint8_t { none = 0, invert = 1, reverse = 2 };
enum class PioMovFrom : uint8_t { pins = 0, x = 1, y = 2, null = 3, status = 5, isr = 6, osr = 7 };
/// SET's destination (11.4.12).
enum class PioSetTo : uint8_t { pins = 0, x = 1, y = 2, pindirs = 4 };

/// How an IRQ or a WAIT IRQ names its flag (11.4.11's IdxMode, the two
/// most significant bits of the index field). `relative` is the RP2040's
/// one modifier; the other two reach ACROSS BLOCKS, with no cycle of
/// delay, and wrap around the ring of three.
enum class PioIrqScope : uint8_t {
    here = 0,       ///< a flag of this block
    prev = 1,       ///< the block before this one (PIO0's previous is PIO2)
    relative = 2,   ///< this block, the machine's number added modulo four to the low two bits
    next = 3,       ///< the block after this one (PIO2's next is PIO0)
};

constexpr PioInstr pio_jmp(PioJmp cond, uint8_t address) {
    return static_cast<PioInstr>((0u << 13) | (static_cast<uint16_t>(cond) << 5) | (address & 0x1Fu));
}
constexpr PioInstr pio_wait(bool polarity, PioWaitOn on, uint8_t index) {
    return static_cast<PioInstr>((1u << 13) | (polarity ? 1u << 7 : 0u) | (static_cast<uint16_t>(on) << 5) | (index & 0x1Fu));
}
/// A WAIT on a flag, the scope in the index's two most significant bits.
constexpr PioInstr pio_wait_irq(bool polarity, uint8_t flag, PioIrqScope scope = PioIrqScope::here) {
    return pio_wait(polarity, PioWaitOn::irq, static_cast<uint8_t>((flag & 7u) | (static_cast<uint8_t>(scope) << 3)));
}
/// A WAIT on the machine's OWN branch pin (EXECCTRL's JMP_PIN) plus an
/// offset of 0..3 - the source this chip added.
constexpr PioInstr pio_wait_jmppin(bool polarity, uint8_t offset = 0) {
    return pio_wait(polarity, PioWaitOn::jmppin, static_cast<uint8_t>(offset & 3u));
}
/// Bit counts 1..32, 32 encoded as 0.
constexpr PioInstr pio_in(PioIn from, uint8_t bits) {
    return static_cast<PioInstr>((2u << 13) | (static_cast<uint16_t>(from) << 5) | (bits & 0x1Fu));
}
constexpr PioInstr pio_out(PioOut to, uint8_t bits) {
    return static_cast<PioInstr>((3u << 13) | (static_cast<uint16_t>(to) << 5) | (bits & 0x1Fu));
}
constexpr PioInstr pio_push(bool if_full = false, bool block = true) {
    return static_cast<PioInstr>((4u << 13) | (if_full ? 1u << 6 : 0u) | (block ? 1u << 5 : 0u));
}
constexpr PioInstr pio_pull(bool if_empty = false, bool block = true) {
    return static_cast<PioInstr>((4u << 13) | (1u << 7) | (if_empty ? 1u << 6 : 0u) | (block ? 1u << 5 : 0u));
}
/// PUT (11.4.8): the ISR written into RX FIFO entry `entry`, which wants
/// SHIFTCTRL's FJOIN_RX_PUT. The same opcode space as PUSH, told apart by
/// bit 4, which PUSH leaves clear. There are four entries and the
/// hardware indexes them by the field's TWO low bits, so 0..3 is the
/// range the chapter gives and anything above it aliases.
constexpr PioInstr pio_put(uint8_t entry) {
    return static_cast<PioInstr>((4u << 13) | (1u << 4) | (1u << 3) | (entry & 7u));
}
/// PUT with the entry taken from the two low bits of scratch Y.
constexpr PioInstr pio_put_y() { return static_cast<PioInstr>((4u << 13) | (1u << 4)); }
/// GET (11.4.9): RX FIFO entry `entry` read into the OSR, which wants
/// FJOIN_RX_GET. PULL's bit 7, and bit 4 again.
constexpr PioInstr pio_get(uint8_t entry) {
    return static_cast<PioInstr>((4u << 13) | (1u << 7) | (1u << 4) | (1u << 3) | (entry & 7u));
}
/// GET with the entry taken from the two low bits of scratch Y.
constexpr PioInstr pio_get_y() { return static_cast<PioInstr>((4u << 13) | (1u << 7) | (1u << 4)); }
constexpr PioInstr pio_mov(PioMovTo to, PioMovFrom from, PioMovOp op = PioMovOp::none) {
    return static_cast<PioInstr>((5u << 13) | (static_cast<uint16_t>(to) << 5) | (static_cast<uint16_t>(op) << 3) |
                                 static_cast<uint16_t>(from));
}
/// IRQ: set (wait = the machine stalls until the flag is cleared) or
/// clear the flag; `scope` names WHOSE flag (11.4.11).
constexpr PioInstr pio_irq(uint8_t flag, bool clear = false, bool wait = false, PioIrqScope scope = PioIrqScope::here) {
    return static_cast<PioInstr>((6u << 13) | (clear ? 1u << 6 : 0u) | (wait ? 1u << 5 : 0u) | (flag & 7u) |
                                 (static_cast<uint16_t>(static_cast<uint8_t>(scope)) << 3));
}
constexpr PioInstr pio_set(PioSetTo to, uint8_t data) {
    return static_cast<PioInstr>((7u << 13) | (static_cast<uint16_t>(to) << 5) | (data & 0x1Fu));
}
/// The assembler's nop: MOV Y, Y.
constexpr PioInstr pio_nop() { return pio_mov(PioMovTo::y, PioMovFrom::y); }

/// How a program uses bits 12:8 of every instruction: `sideset_count`
/// MSBs are the side-set (the enable bit included when `side_en`), the
/// rest the delay.
struct PioSideSet {
    uint8_t count = 0;        ///< PINCTRL_SIDESET_COUNT, 0..5, the enable bit included
    bool optional = false;    ///< EXECCTRL_SIDE_EN: the MSB is an enable, the width one less
    bool pindirs = false;     ///< EXECCTRL_SIDE_PINDIR: directions instead of levels
    constexpr uint8_t data_bits() const { return static_cast<uint8_t>(optional ? count - 1u : count); }
    constexpr uint8_t delay_bits() const { return static_cast<uint8_t>(5u - count); }
    constexpr bool valid() const { return count <= 5u && (!optional || count >= 1u); }
};

/// The delay and the side-set folded into an instruction under `s`:
/// `side` the value for the side-set pins (nullopt = no side-set, legal
/// only when the side-set is optional), `delay` under 2^(5 - count).
constexpr PioInstr pio_side_delay(PioInstr instr, const PioSideSet& s, std::optional<uint8_t> side, uint8_t delay = 0) {
    uint16_t field = 0;
    if (side) {
        uint16_t v = static_cast<uint16_t>(*side & ((1u << s.data_bits()) - 1u));
        if (s.optional) {
            v |= static_cast<uint16_t>(1u << s.data_bits());
        }
        field = static_cast<uint16_t>(v << s.delay_bits());
    }
    field |= static_cast<uint16_t>(delay & ((1u << s.delay_bits()) - 1u));
    return static_cast<PioInstr>((instr & 0xE0FFu) | (field << 8));
}
/// A delay alone.
constexpr PioInstr pio_delay(PioInstr instr, uint8_t cycles, const PioSideSet& s = {}) {
    return pio_side_delay(instr, s, std::nullopt, cycles);
}

constexpr bool pio_is_jmp(PioInstr i) { return (i >> 13) == 0u; }
/// A JMP moved to its load offset; anything else unchanged.
constexpr PioInstr pio_relocate(PioInstr i, uint8_t offset) {
    return pio_is_jmp(i) ? static_cast<PioInstr>((i & 0xFFE0u) | ((i + offset) & 0x1Fu)) : i;
}

/// A program: its instructions written from address 0, the wrap points
/// (relative, the whole program by default) and its side-set shape.
template <uint8_t N>
struct PioProgram {
    static_assert(N >= 1u && N <= pio_instruction_count, "a PIO program is 1..32 instructions");
    std::array<PioInstr, N> code{};
    uint8_t wrap_bottom = 0;
    uint8_t wrap_top = N - 1;
    PioSideSet side{};
    static constexpr uint8_t length = N;
    constexpr bool valid() const { return wrap_bottom < N && wrap_top < N && wrap_bottom <= wrap_top && side.valid(); }
};

/// The 16.8 divider (SMx_CLKDIV): `integer` 1..65535, or 0 for 65536.
struct PioClockDiv {
    uint16_t integer = 1;
    uint8_t frac = 0;
    constexpr uint32_t reg() const { return (static_cast<uint32_t>(integer) << 16) | (static_cast<uint32_t>(frac) << 8); }
    constexpr uint32_t x256() const { return static_cast<uint32_t>(integer == 0u ? 65536u : integer) * 256u + frac; }
    constexpr bool valid() const { return integer != 0u || frac == 0u; }
    constexpr bool operator==(const PioClockDiv&) const = default;
};

/// The divider for a machine clock of `hz` at `sys_hz`, to the nearest
/// 1/256; nullopt under one or over 65536.
constexpr std::optional<PioClockDiv> pio_clock_div_for(uint32_t sys_hz, uint32_t hz) {
    if (hz == 0u || sys_hz == 0u) {
        return {};
    }
    const uint64_t x256 = (static_cast<uint64_t>(sys_hz) * 256u + hz / 2u) / hz;
    if (x256 < 256u || x256 > 65536u * 256u) {
        return {};
    }
    const uint32_t integer = static_cast<uint32_t>(x256 / 256u);
    return PioClockDiv{static_cast<uint16_t>(integer == 65536u ? 0u : integer), static_cast<uint8_t>(x256 % 256u)};
}
/// The machine's clock at `sys_hz` under a divider.
constexpr uint32_t pio_sm_hz(uint32_t sys_hz, PioClockDiv d) {
    return static_cast<uint32_t>((static_cast<uint64_t>(sys_hz) * 256u) / d.x256());
}

/// What a machine's pair of FIFOs is (SHIFTCTRL's four join bits). The
/// first three are the RP2040's; the last three are this chip's, and they
/// turn the receive FIFO's four cells into REGISTERS reached at random
/// instead of a queue (11.4.8, 11.4.9).
enum class PioFifoJoin : uint8_t {
    none,       ///< four entries each way
    tx,         ///< eight to the transmit side, no receive FIFO
    rx,         ///< eight to the receive side, no transmit FIFO
    rx_put,     ///< the machine writes the four cells (PUT), the system reads them
    rx_get,     ///< the system writes the four cells, the machine reads them (GET)
    rx_putget,  ///< the machine reads and writes them; the system cannot reach them
};

/// MOV x, STATUS's source (EXECCTRL.STATUS_SEL). `irq_flag` is this
/// chip's own: a flag as an all-ones or all-zeroes value, so a program
/// can BRANCH on a flag rather than block on it.
enum class PioStatus : uint8_t { tx_level = 0, rx_level = 1, irq_flag = 2 };

/// Whose flag MOV x, STATUS looks at when STATUS_SEL is `irq_flag`. These
/// are not the instruction's IdxMode codes - the field is STATUS_N and it
/// has no relative mode - so they are spelled apart on purpose.
enum class PioStatusIrq : uint8_t { here = 0x00, prev = 0x08, next = 0x10 };

/// The STATUS_N value that names flag `flag` of `where`.
constexpr uint8_t pio_status_irq(uint8_t flag, PioStatusIrq where = PioStatusIrq::here) {
    return static_cast<uint8_t>((flag & 7u) | static_cast<uint8_t>(where));
}

/// One machine's configuration - the four registers a program needs set
/// before it runs. EVERY PIN NUMBER HERE IS THE BLOCK'S OWN 0..31, which
/// is the system GPIO minus the block's GPIOBASE (`Pio<n>::pin_index`).
struct PioSmConfig {
    PioClockDiv clock{};
    uint8_t wrap_bottom = 0;          ///< ABSOLUTE addresses (init() adds the offset)
    uint8_t wrap_top = 31;
    PioSideSet side{};
    uint8_t jmp_pin = 0;              ///< EXECCTRL_JMP_PIN: the pin JMP PIN and WAIT JMPPIN use
    bool out_sticky = false;
    bool inline_out_enable = false;
    uint8_t out_enable_bit = 0;       ///< OUT_EN_SEL
    PioStatus status_select = PioStatus::tx_level;
    uint8_t status_n = 0;             ///< a FIFO level, or pio_status_irq()'s value
    PioFifoJoin fifo_join = PioFifoJoin::none;
    uint8_t pull_threshold = 32;      ///< 1..32
    uint8_t push_threshold = 32;      ///< 1..32
    bool out_shift_right = true;
    bool in_shift_right = true;
    bool autopull = false;
    bool autopush = false;
    uint8_t in_count = 32;            ///< 1..32: IN-mapped pins above this read 0
    uint8_t out_base = 0;
    uint8_t out_count = 0;            ///< 0..32
    uint8_t set_base = 0;
    uint8_t set_count = 5;            ///< 0..5
    uint8_t sideset_base = 0;
    uint8_t in_base = 0;
};

constexpr bool pio_sm_config_valid(const PioSmConfig& c) {
    const bool level_status = c.status_select != PioStatus::irq_flag;
    return c.clock.valid() && c.wrap_bottom < 32u && c.wrap_top < 32u && c.side.valid() && c.jmp_pin < 32u &&
           c.out_enable_bit < 32u && c.status_n < 32u && (!level_status || c.status_n <= 2u * pio_fifo_depth) &&
           c.pull_threshold >= 1u && c.pull_threshold <= 32u && c.push_threshold >= 1u && c.push_threshold <= 32u &&
           c.in_count >= 1u && c.in_count <= 32u && c.out_base < 32u && c.out_count <= 32u && c.set_base < 32u &&
           c.set_count <= 5u && c.sideset_base < 32u && c.in_base < 32u;
}

/// Where the fields of a machine's three control registers sit (11.7's
/// SM0_EXECCTRL, SM0_SHIFTCTRL and SM0_PINCTRL, the same for every
/// machine): the two suffixes are the device header's, `_bits` a mask and
/// `_lsb` a position, and rp2350/pio.hpp holds each equal to it.
namespace pio_field {
// SMx_EXECCTRL
inline constexpr uint32_t execctrl_side_en_bits = 0x40000000u;
inline constexpr uint32_t execctrl_side_pindir_bits = 0x20000000u;
inline constexpr uint8_t execctrl_jmp_pin_lsb = 24;
inline constexpr uint8_t execctrl_out_en_sel_lsb = 19;
inline constexpr uint32_t execctrl_inline_out_en_bits = 0x00040000u;
inline constexpr uint32_t execctrl_out_sticky_bits = 0x00020000u;
inline constexpr uint8_t execctrl_wrap_top_lsb = 12;
inline constexpr uint8_t execctrl_wrap_bottom_lsb = 7;
inline constexpr uint32_t execctrl_status_sel_bits = 0x00000060u;
inline constexpr uint8_t execctrl_status_sel_lsb = 5;
inline constexpr uint8_t execctrl_status_n_lsb = 0;
// SMx_SHIFTCTRL
inline constexpr uint32_t shiftctrl_fjoin_rx_bits = 0x80000000u;
inline constexpr uint32_t shiftctrl_fjoin_tx_bits = 0x40000000u;
inline constexpr uint8_t shiftctrl_pull_thresh_lsb = 25;
inline constexpr uint8_t shiftctrl_push_thresh_lsb = 20;
inline constexpr uint32_t shiftctrl_out_shiftdir_bits = 0x00080000u;
inline constexpr uint32_t shiftctrl_in_shiftdir_bits = 0x00040000u;
inline constexpr uint32_t shiftctrl_autopull_bits = 0x00020000u;
inline constexpr uint32_t shiftctrl_autopush_bits = 0x00010000u;
inline constexpr uint32_t shiftctrl_fjoin_rx_put_bits = 0x00008000u;
inline constexpr uint32_t shiftctrl_fjoin_rx_get_bits = 0x00004000u;
inline constexpr uint32_t shiftctrl_in_count_bits = 0x0000001Fu;
inline constexpr uint8_t shiftctrl_in_count_lsb = 0;
// SMx_PINCTRL
inline constexpr uint8_t pinctrl_sideset_count_lsb = 29;
inline constexpr uint8_t pinctrl_set_count_lsb = 26;
inline constexpr uint8_t pinctrl_out_count_lsb = 20;
inline constexpr uint8_t pinctrl_in_base_lsb = 15;
inline constexpr uint8_t pinctrl_sideset_base_lsb = 10;
inline constexpr uint8_t pinctrl_set_base_lsb = 5;
inline constexpr uint8_t pinctrl_out_base_lsb = 0;
} // namespace pio_field

constexpr uint32_t pio_execctrl_of(const PioSmConfig& c) {
    return (c.side.optional ? pio_field::execctrl_side_en_bits : 0u) | (c.side.pindirs ? pio_field::execctrl_side_pindir_bits : 0u) |
           (static_cast<uint32_t>(c.jmp_pin) << pio_field::execctrl_jmp_pin_lsb) |
           (static_cast<uint32_t>(c.out_enable_bit) << pio_field::execctrl_out_en_sel_lsb) |
           (c.inline_out_enable ? pio_field::execctrl_inline_out_en_bits : 0u) | (c.out_sticky ? pio_field::execctrl_out_sticky_bits : 0u) |
           (static_cast<uint32_t>(c.wrap_top) << pio_field::execctrl_wrap_top_lsb) |
           (static_cast<uint32_t>(c.wrap_bottom) << pio_field::execctrl_wrap_bottom_lsb) |
           (static_cast<uint32_t>(c.status_select) << pio_field::execctrl_status_sel_lsb) |
           (static_cast<uint32_t>(c.status_n) << pio_field::execctrl_status_n_lsb);
}
constexpr uint32_t pio_shiftctrl_of(const PioSmConfig& c) {
    const bool rx = c.fifo_join == PioFifoJoin::rx;
    const bool tx = c.fifo_join == PioFifoJoin::tx;
    const bool put = c.fifo_join == PioFifoJoin::rx_put || c.fifo_join == PioFifoJoin::rx_putget;
    const bool get = c.fifo_join == PioFifoJoin::rx_get || c.fifo_join == PioFifoJoin::rx_putget;
    return (rx ? pio_field::shiftctrl_fjoin_rx_bits : 0u) | (tx ? pio_field::shiftctrl_fjoin_tx_bits : 0u) |
           (put ? pio_field::shiftctrl_fjoin_rx_put_bits : 0u) | (get ? pio_field::shiftctrl_fjoin_rx_get_bits : 0u) |
           (static_cast<uint32_t>(c.pull_threshold & 0x1Fu) << pio_field::shiftctrl_pull_thresh_lsb) |
           (static_cast<uint32_t>(c.push_threshold & 0x1Fu) << pio_field::shiftctrl_push_thresh_lsb) |
           (c.out_shift_right ? pio_field::shiftctrl_out_shiftdir_bits : 0u) | (c.in_shift_right ? pio_field::shiftctrl_in_shiftdir_bits : 0u) |
           (c.autopull ? pio_field::shiftctrl_autopull_bits : 0u) | (c.autopush ? pio_field::shiftctrl_autopush_bits : 0u) |
           (static_cast<uint32_t>(c.in_count & 0x1Fu) << pio_field::shiftctrl_in_count_lsb);
}
constexpr uint32_t pio_pinctrl_of(const PioSmConfig& c) {
    return (static_cast<uint32_t>(c.side.count) << pio_field::pinctrl_sideset_count_lsb) |
           (static_cast<uint32_t>(c.set_count) << pio_field::pinctrl_set_count_lsb) |
           (static_cast<uint32_t>(c.out_count) << pio_field::pinctrl_out_count_lsb) |
           (static_cast<uint32_t>(c.in_base) << pio_field::pinctrl_in_base_lsb) |
           (static_cast<uint32_t>(c.sideset_base) << pio_field::pinctrl_sideset_base_lsb) |
           (static_cast<uint32_t>(c.set_base) << pio_field::pinctrl_set_base_lsb) |
           (static_cast<uint32_t>(c.out_base) << pio_field::pinctrl_out_base_lsb);
}

// =============================================================================
// The chapter's own programs
// =============================================================================

/// 11.6.3: an 8n1 transmitter, one bit every eight machine cycles, the
/// line high while idle (side-set on the pin), stalled on an empty FIFO
/// with the line idle.
inline constexpr PioProgram<4> pio_uart_tx_program = [] {
    constexpr PioSideSet s{.count = 2, .optional = true};
    PioProgram<4> p{};
    p.side = s;
    p.code = {
        pio_side_delay(pio_pull(false, true), s, 1, 7),            // pull side 1 [7]: the stop bit, or idle
        pio_side_delay(pio_set(PioSetTo::x, 7), s, 0, 7),          // set x, 7 side 0 [7]: the start bit
        pio_out(PioOut::pins, 1),                                  // bitloop: out pins, 1
        pio_delay(pio_jmp(PioJmp::x_dec, 2), 6, s),                // jmp x-- bitloop [6]
    };
    return p;
}();

/// 11.6.4: an 8n1 receiver with framing: the start bit waited for, eight
/// samples at the bit's middle, the stop bit checked on JMP PIN, a frame
/// that fails raising flag 4 + sm and the line waited idle.
inline constexpr PioProgram<9> pio_uart_rx_program = [] {
    PioProgram<9> p{};
    p.code = {
        pio_wait(false, PioWaitOn::pin, 0),                        // start: wait 0 pin 0
        pio_delay(pio_set(PioSetTo::x, 7), 10),                    // set x, 7 [10]
        pio_in(PioIn::pins, 1),                                    // bitloop: in pins, 1
        pio_delay(pio_jmp(PioJmp::x_dec, 2), 6),                   // jmp x-- bitloop [6]
        pio_jmp(PioJmp::pin, 8),                                   // jmp pin good_stop
        pio_irq(4, false, false, PioIrqScope::relative),           // irq 4 rel
        pio_wait(true, PioWaitOn::pin, 0),                         // wait 1 pin 0
        pio_jmp(PioJmp::always, 0),                                // jmp start
        pio_push(false, true),                                     // good_stop: push
    };
    return p;
}();

/// 11.2.1's square wave: the pin high two cycles, low two - a period of
/// four machine cycles.
inline constexpr PioProgram<3> pio_square_wave_program = [] {
    PioProgram<3> p{};
    p.code = {
        pio_delay(pio_set(PioSetTo::pins, 1), 1),                  // set pins, 1 [1]
        pio_set(PioSetTo::pins, 0),                                // set pins, 0
        pio_jmp(PioJmp::always, 0),                                // jmp again
    };
    return p;
}();

/// 11.6.8: a PWM counted by the machine - the period in the ISR, the
/// level pulled from the FIFO or kept when none arrives, the pin on the
/// side-set.
inline constexpr PioProgram<7> pio_pwm_program = [] {
    constexpr PioSideSet s{.count = 2, .optional = true};
    PioProgram<7> p{};
    p.side = s;
    p.code = {
        pio_side_delay(pio_pull(false, false), s, 0),              // pull noblock side 0
        pio_mov(PioMovTo::x, PioMovFrom::osr),                     // mov x, osr
        pio_mov(PioMovTo::y, PioMovFrom::isr),                     // mov y, isr
        pio_jmp(PioJmp::x_ne_y, 5),                                // countloop: jmp x != y noset
        pio_side_delay(pio_jmp(PioJmp::always, 6), s, 1),          // jmp skip side 1
        pio_nop(),                                                 // noset: nop
        pio_jmp(PioJmp::y_dec, 3),                                 // skip: jmp y-- countloop
    };
    return p;
}();

// =============================================================================
// The chapter's own encodings, pinned at compile time
// =============================================================================

// 11.4's opcodes, and the examples' own words. The nine instructions of
// the RP2040 encode identically here, which is why the transmitter's
// assembled words below are the ones that chapter prints too.
static_assert(pio_jmp(PioJmp::always, 0) == 0x0000u && pio_jmp(PioJmp::x_dec, 2) == 0x0042u);
static_assert(pio_wait(false, PioWaitOn::pin, 0) == 0x2020u && pio_wait(true, PioWaitOn::gpio, 15) == 0x208Fu);
static_assert(pio_in(PioIn::pins, 1) == 0x4001u && pio_in(PioIn::null, 32) == 0x4060u);
static_assert(pio_out(PioOut::pins, 1) == 0x6001u && pio_out(PioOut::isr, 32) == 0x60C0u);
static_assert(pio_push() == 0x8020u && pio_pull() == 0x80A0u && pio_pull(false, false) == 0x8080u);
static_assert(pio_mov(PioMovTo::x, PioMovFrom::osr) == 0xA027u && pio_nop() == 0xA042u);
static_assert(pio_irq(4, false, false, PioIrqScope::relative) == 0xC014u && pio_irq(0, false, true) == 0xC020u &&
              pio_irq(1, true) == 0xC041u);
static_assert(pio_set(PioSetTo::x, 7) == 0xE027u && pio_set(PioSetTo::pindirs, 1) == 0xE081u && pio_set(PioSetTo::pins, 0) == 0xE000u);
// The delay and the side-set: `set pins, 1 [1]` is 0xE101; the UART
// transmitter's `pull side 1 [7]` under an optional one-pin side-set (an
// enable bit, a data bit, three delay bits) is 0x9FA0 and its `set x, 7
// side 0 [7]` 0xF727 - the vendor's assembled words.
static_assert(pio_delay(pio_set(PioSetTo::pins, 1), 1) == 0xE101u);
static_assert(pio_uart_tx_program.code[0] == 0x9FA0u && pio_uart_tx_program.code[1] == 0xF727u);
static_assert(pio_uart_tx_program.code[2] == 0x6001u && pio_uart_tx_program.code[3] == 0x0642u);
static_assert(pio_uart_rx_program.code[1] == 0xEA27u && pio_uart_rx_program.code[4] == 0x00C8u && pio_uart_rx_program.code[5] == 0xC014u);
static_assert(pio_relocate(pio_jmp(PioJmp::x_dec, 2), 10) == 0x004Cu && pio_relocate(pio_set(PioSetTo::x, 7), 10) == 0xE027u);

// AND THE FORMS THIS CHIP ADDED (11.1.1, 11.4). The IRQ index's two most
// significant bits are the scope, which is why the RP2040's `relative`
// keeps its 0x10: it is scope 2 of four.
static_assert(pio_irq(3, false, false, PioIrqScope::next) == 0xC01Bu);
static_assert(pio_irq(3, true, false, PioIrqScope::prev) == 0xC04Bu);
static_assert(pio_wait_irq(true, 3, PioIrqScope::prev) == 0x20CBu);
static_assert(pio_wait_irq(true, 4, PioIrqScope::relative) == 0x20D4u);
static_assert(pio_wait_jmppin(true) == 0x20E0u && pio_wait_jmppin(false, 3) == 0x2063u);
static_assert(pio_mov(PioMovTo::pindirs, PioMovFrom::null) == 0xA063u);
static_assert(pio_mov(PioMovTo::pindirs, PioMovFrom::null, PioMovOp::invert) == 0xA06Bu);
// PUT and GET share PUSH and PULL's opcode and are told apart by bit 4,
// which a PUSH or a PULL always leaves clear; bit 3 says the entry is the
// instruction's own and not scratch Y's.
static_assert(pio_put(0) == 0x8018u && pio_put(2) == 0x801Au && pio_put_y() == 0x8010u);
static_assert(pio_get(0) == 0x8098u && pio_get(1) == 0x8099u && pio_get_y() == 0x8090u);
static_assert(pio_status_irq(5) == 0x05u && pio_status_irq(5, PioStatusIrq::prev) == 0x0Du &&
              pio_status_irq(5, PioStatusIrq::next) == 0x15u);

// The register words a configuration makes, for the fields this chip
// added: IN_COUNT sits at the bottom of SHIFTCTRL (32 encoded as 0), and
// the two new join bits are its 15 and 14.
static_assert((pio_shiftctrl_of(PioSmConfig{}) & pio_field::shiftctrl_in_count_bits) == 0u);
static_assert((pio_shiftctrl_of(PioSmConfig{.in_count = 5}) & pio_field::shiftctrl_in_count_bits) == 5u);
static_assert((pio_shiftctrl_of(PioSmConfig{.fifo_join = PioFifoJoin::rx_put}) & pio_field::shiftctrl_fjoin_rx_put_bits) != 0u);
static_assert((pio_shiftctrl_of(PioSmConfig{.fifo_join = PioFifoJoin::rx_get}) & pio_field::shiftctrl_fjoin_rx_get_bits) != 0u);
static_assert((pio_shiftctrl_of(PioSmConfig{.fifo_join = PioFifoJoin::rx_putget}) &
               (pio_field::shiftctrl_fjoin_rx_put_bits | pio_field::shiftctrl_fjoin_rx_get_bits)) ==
              (pio_field::shiftctrl_fjoin_rx_put_bits | pio_field::shiftctrl_fjoin_rx_get_bits));
static_assert((pio_execctrl_of(PioSmConfig{.status_select = PioStatus::irq_flag, .status_n = pio_status_irq(2)}) &
               pio_field::execctrl_status_sel_bits) == (2u << pio_field::execctrl_status_sel_lsb));
static_assert(!pio_sm_config_valid(PioSmConfig{.in_count = 0}));
static_assert(!pio_sm_config_valid(PioSmConfig{.status_n = 9}));
static_assert(pio_sm_config_valid(PioSmConfig{.status_select = PioStatus::irq_flag, .status_n = pio_status_irq(7, PioStatusIrq::next)}));

static_assert(pio_clock_div_for(150'000'000, 150'000'000)->integer == 1u && pio_clock_div_for(150'000'000, 921'600)->integer == 162u);
static_assert(pio_clock_div_for(150'000'000, 1'000'000'000) == std::nullopt);
static_assert(pio_sm_hz(150'000'000, {1, 0}) == 150'000'000u && pio_sm_hz(150'000'000, {2, 128}) == 60'000'000u);
static_assert(pio_uart_tx_program.valid() && pio_uart_rx_program.valid() && pio_square_wave_program.valid() && pio_pwm_program.valid());

} // namespace brio
