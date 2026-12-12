/*
 * i2c.hpp
 *
 * The Synopsys DesignWare I2C (DW_apb_i2c), written once for every
 * family that carries it: the I2C of the RP2040 and the RP2350, as a bus
 * host an application's active objects share through the bus arbiter,
 * or as a client (a target address) on someone else's bus. This is an IP
 * stratum - a directory of brio/ named for a peripheral design that
 * several vendors license into their chips (an "IP block") rather than
 * for a silicon - and it sits where a core stratum sits, above util/ and
 * below the families (docs/dw_apb_i2c/README.md, this file's document,
 * and the rule in docs/design/overview.md: "A core stratum sits between
 * util/ and the families that share a core").
 *
 * Three layers, the arrangement every brio bus driver has:
 *
 *  DwApbI2cBlock<Chip, n>  the resource: the register block behind the
 *                          family's gate, the configuration under the
 *                          block's rule (IC_CON, the counts, the
 *                          addresses and the hold times take a write
 *                          only with ENABLE clear), the command
 *                          register, the flags, the thirteen interrupt
 *                          sources with their read-to-clear registers,
 *                          the abort source decoded. It decides nothing.
 *  DwApbI2cHost<Chip, n, pins, TxEngine, RxEngine, Placement>
 *                          the engine util/i2c_bus.hpp's I2cBus drives
 *                          (the arbiter: util/bus_master.hpp's active
 *                          object that serializes every client's
 *                          requests to one bus). The Request is the one
 *                          every stratum's I2C host takes, util/i2c_bus.hpp's
 *                          and docs/design/i2c-bus.md's - {addr, tx span,
 *                          rx span, reply, speed}, one bus tenure (the
 *                          time one transaction holds the bus) that is a
 *                          write, a read, a write-then-read with a
 *                          repeated START, or the probe - and the outcome
 *                          vocabulary is i2c_bus.hpp's, read off
 *                          IC_TX_ABRT_SOURCE.
 *  DwApbI2cClient<Chip, n, pins>
 *                          the target side: a polled surface and one ISR
 *                          body reporting one event per call,
 *                          deliberately thin, because a client is a
 *                          protocol and which protocol is the
 *                          application's.
 *
 * An application never writes these names. A family supplies the chip's
 * facts as a traits type - a struct of types, constants and static
 * functions this file reads, checked against the `DwApbI2cChip` concept
 * below - and keeps, in its own header, the public names apps use as
 * aliases of the three templates:
 *
 *   RP2040   Rp2040DwApbI2c in brio/rp2040/i2c.hpp: DwApbI2c<n>,
 *            I2cHost<n, pins, TxEngine, RxEngine, Placement> and
 *            I2cClient<n, pins>
 *   RP2350   Rp2350DwApbI2c in brio/rp2350/i2c.hpp: the same three names
 *   host     SimDwApbI2c in brio/host/sim_dw_apb_i2c.hpp: a block made of
 *            RAM over a modelled wire, for the host suite test_dw_apb_i2c,
 *            which names the templates
 *
 * The smallest use, a host under the arbiter on the RP2040 as
 * brio/rp2040/i2c.hpp and docs/rp2040/i2c.md spell it:
 *
 *   constexpr brio::I2cPins pins{.scl = 13, .sda = 12};
 *   using Bus = brio::I2cHost<0, pins>;
 *   using I2c = brio::I2cBus<Bus, P, 4, brio::BusPassThrough,
 *                            brio::ticks_from_ms<P>(20)>;     // the arbiter
 *
 *   Bus::init(clock);
 *
 *   Bus::Request r{};
 *   r.addr = 0x48;
 *   r.tx = brio::lend<brio::Lease::reply>(reg);   r.tx_len = 1;    // the register
 *   r.rx = brio::lend<brio::Lease::reply>(value); r.rx_len = 2;    // then its value
 *   r.speed = brio::I2cSpeed::fast_400k;
 *   r.reply = brio::reply_to<Sensor, brio::I2cDone>();
 *   brio::post<I2c>(r);
 *
 *   extern "C" void isr_i2c0() {
 *       if (Bus::isr()) { brio::post<I2c>(brio::TransferDone{Bus::status()}); }
 *   }
 *
 * Who calls what, and from where.
 *  - init(), commit() and release() are setup verbs, in main: init()
 *    after the clock and before interrupts are enabled globally (the SCL
 *    counts are solved from the rate the family's traits call ic_clk -
 *    clk_sys on both RP chips - so the clock comes first), commit() with
 *    the bus idle.
 *  - A requester - an active object that uses the bus, not the I2C
 *    client role below - never calls the host: it posts a Request to the
 *    arbiter from its own dispatch (an active object's handler - an
 *    active object is a component with its own event queue, served one
 *    event at a time by the kernel) or from main, and gets an I2cDone
 *    event back. The arbiter calls start() from its dispatch, in main
 *    context (code that is not an interrupt handler: main and every
 *    dispatch), one request at a time, and recover() on a tenure its
 *    timeout ended.
 *  - start() follows the engine contract of util/bus_master.hpp, where
 *    true means "completed without the interrupt": it moves the wire and
 *    returns false, the tenure completing on
 *    the interrupt; it answers true at once for the refusals that move
 *    nothing (a speed the clock cannot produce, a block that would not
 *    disable). When the address or the speed moves it disables the block
 *    first and waits, bounded, for the block's own shutdown, which follows
 *    the bus timing and is paid in the dispatch (the family's document has
 *    the figure at each speed).
 *  - isr() is the instance's interrupt body and dma_isr() the body of
 *    the DMA line the engines report on: the program's handler for each
 *    calls it and nothing else does. Each returns true when the tenure
 *    has just completed, the edge on which the handler posts
 *    TransferDone to the arbiter. Both run to completion, as every
 *    interrupt handler in brio does.
 *  - unstick() is the application's, from main or a dispatch, when the
 *    arbiter's timeout answered i2c_timeout: it drives up to nine SCL
 *    pulses and a STOP by hand, spinning half a bit of standard mode
 *    between edges, with the instance's line masked for its duration.
 *  - What masks: init(), recover(), unstick() and release() mask the
 *    instance's own line while they work; nothing of the transfer path
 *    takes a critical section. The family's set_bits() and clear_bits()
 *    are one bus write where the chip has atomic register aliases (both
 *    RP chips use theirs), a guarded read-modify-write otherwise.
 *  - Storage: a Request's spans are lent (`Lease::reply`,
 *    kernel/borrowed.hpp) from the post until its I2cDone arrives, and
 *    the requester leaves them untouched for that whole time.
 *  - The client: init() in main, then service() and the polled verbs
 *    from the program's handler for the instance's vector (the client's
 *    class comment shows the glue); none waits but the bounded disable
 *    of acknowledge(), flush_tx() and release().
 *
 * This file knows no chip. It includes kernel/ and util/ and nothing
 * else: no vendor header, no family header, and it never names a reset
 * controller, a clock, a pad function, an interrupt controller or a DMA
 * request. What a family owes it is the `DwApbI2cChip` concept below,
 * satisfied by one traits type the family's own header defines; that
 * header also keeps the public names apps use (`DwApbI2c<n>`,
 * `I2cHost<n, pins, ...>`, `I2cClient<n, pins>`) as aliases of these
 * three templates, so nothing above ever spells a Chip. Every register
 * bit below is spelled as the block's own description gives it, in this
 * file's words; a family whose vendor device description names the same
 * bits checks the two against each other once, in its own header.
 *
 * The machine this block prescribes is a command FIFO, not an event
 * machine: a host writes IC_DATA_CMD entries - a data byte to write, or
 * a read command - each carrying a RESTART bit and a STOP bit, and the
 * controller strings them into a transaction: the first entry issues
 * START and the address held in IC_TAR, a direction change (or the
 * RESTART bit) issues a repeated START, the STOP bit issues STOP after
 * that entry. An empty transmit FIFO with no STOP holds SCL low (the bus
 * stalls until the next entry), which is why the last entry of every
 * tenure carries STOP and the pump keeps the FIFO ahead of the wire.
 * Nothing stands for an address-only frame: the controller cannot issue
 * START, the address and STOP with no data entry, so the probe on this
 * block is a one-byte read - START, the address with the read bit, one
 * byte taken and not acknowledged, STOP - the answer still being the
 * acknowledge on the address (i2c_nack_addr when nobody is home). A
 * NACK, a lost arbitration and every other failure come back as one
 * interrupt, TX_ABRT, with the reason in IC_TX_ABRT_SOURCE, and the
 * FIFOs are flushed and held so until IC_CLR_TX_ABRT is read.
 *
 * The SCL timing is two counts per speed (HCNT, LCNT in ic_clk cycles,
 * the rate the family names), the spike filter (SPKLEN), and the SDA
 * hold and setup times, under the block's floors (LCNT at least SPKLEN +
 * 7, HCNT at least SPKLEN + 5) and with the cycles the block adds (the
 * low period is LCNT + 1, the high period is HCNT + SPKLEN + 7), so
 * `i2c_timing_for` subtracts them and a bus asked for 100 kHz runs at
 * 100 kHz, not at 96. The speed's minimum high and low times (the I2C
 * specification's) bound the split, and a clock too slow to meet them
 * makes the speed unreachable - answered i2c_rejected.
 *
 * The program names the engine of every request (the Request's `engine`,
 * util/i2c_bus.hpp): the host's interrupt by default, or the DMA engines,
 * and the host never chooses. The engines serve the read phase, at any
 * length: the bytes come back through the receive engine, the read
 * commands between the first and the last are one constant halfword the
 * transmit engine pours from a fixed cell (the command register ignores
 * the width of a write and replicates a byte across the word, so a
 * command is written as a halfword), and the first command (RESTART) and
 * the last (STOP) are the pump's - the last written on TX_EMPTY when the
 * engine's block left no room, because the request is a level the DMA
 * banks credits on while the FIFO is empty and spends in a burst that can
 * fill it. A read of one or two bytes has no command between the first
 * and the last, so the pump writes its commands and the receive engine
 * alone runs. A write entry is the request's byte with the command bits
 * above it clear, and a byte beat at the register's own address arrives
 * replicated across the word, its copy in bit 8 a read command (the
 * family's document names the section). So the write phase is the chip's
 * question, `Chip::byte_beat_alias`: on a family with an alias of the
 * register that drives the unused byte lanes to zero the transmit engine is
 * bound there, and a pure write of three bytes or more under `dma` rides it
 * from the request's own buffer, its first entry and its last (STOP) the
 * pump's as a read's are; on a family without one, and for every other
 * write, the write phase stays on the pump under either engine.
 *
 * Where the host's hot path runs is the program's choice, by the host's
 * last template parameter, util/placement.hpp's tag: start(), isr() and
 * dma_isr() run their bodies through `Hot<Placement>` - where they would
 * be without it under `InFlash`, the default, one flattened instance each
 * in `.fast_text.brio` under `InRam`, on a family whose chip traits say
 * `places_fast_text` (what it buys: the family's platform document, "A
 * handler in SRAM"). `InRam` reaches what those three bodies call on a
 * path a correct program takes: the late read's settling and the channels
 * put away at a NACK, each one more instance there, and the word the
 * transmit channel pours. It stops at the three: init(), recover(),
 * release(), unstick() and commit() stay in the flash, and so do the vector
 * that calls isr(), the arbiter that calls start(), the kernel around them
 * and the client, the program's own code to place (docs/dw_apb_i2c/README.md,
 * "What `InRam` promises").
 *
 * Not built, each with its reason in docs/dw_apb_i2c/README.md: the
 * high-speed mode, SMBus, the stuck-bus timeouts, the bus clear of the
 * blocks that have one.
 */

#pragma once

#include <stddef.h>
#include <stdint.h>
#include <atomic>
#include <concepts>
#include <optional>
#include <type_traits>

#include "kernel/borrowed.hpp"
#include "kernel/post.hpp"
#include "util/clock.hpp"
#include "util/dma_owner.hpp"
#include "util/i2c_bus.hpp"
#include "util/placement.hpp"
#include "util/vector_need.hpp"

namespace brio {

// =============================================================================
// What a family owes this file
// =============================================================================

/**
 * The absent engine, as the concept measures a family's
 * `engines_distinct` against it: `present` is all this file ever asks of
 * an engine slot, and a family's own empty-slot tag says the same.
 */
struct DwApbI2cAbsentEngine {
    DwApbI2cAbsentEngine() = delete;
    static constexpr bool present = false;
};

/**
 * THE CONTRACT: what a family's chip-traits type states so that this
 * file can drive the block without knowing which silicon carries it.
 * Every member is here because some line below needs it.
 *
 * The one thing the concept names and cannot check here is
 * `ic_clk_hz(clock)` - it is a template over the family's OWN clock
 * types, of which this file knows none - so it has a concept of its own,
 * `DwApbI2cChipClock`, checked at the two call sites that need it, the
 * host's and the client's init().
 */
template <typename C>
concept DwApbI2cChip =
    requires {
        /// The register block of one instance, as the family's device
        /// description spells it: the member names are the block's own
        /// (IC_CON, IC_DATA_CMD, IC_TX_ABRT_SOURCE, ...).
        typename C::Regs;
        /// What the family's interrupt controller calls a line.
        typename C::Irq;
        /// That controller: enable and disable one line. A family may
        /// carry an NVIC under one architecture and something else under
        /// another, so this file never names one.
        typename C::Interrupts;
        /// The family's pin-set type, one pad per line: which pads exist
        /// and which function routes an I2C to them is the family's
        /// table, never this file's.
        typename C::Pins;
        /// What the family's DMA calls a peripheral request.
        typename C::DmaRequest;
        /// The family's microsecond ruler, as a value computed once per
        /// clock change: the unstick drives the wire by hand and needs
        /// half a bit of standard mode.
        typename C::SpinRate;
        /// How many instances this family carries, and how deep the two
        /// FIFOs were synthesized.
        { C::instances } -> std::convertible_to<uint8_t>;
        { C::fifo_depth } -> std::convertible_to<uint8_t>;
        /// The offset from a register's address at which a byte beat lands
        /// with the unused byte lanes zero, so as a plain write entry in
        /// IC_DATA_CMD; 0 when this chip's fabric offers no such alias and a
        /// write phase cannot ride a transmit engine from its own buffer.
        { C::byte_beat_alias } -> std::convertible_to<uint32_t>;
    } &&
    requires(volatile uint32_t& reg, uint32_t bits, typename C::Pins pins, uint8_t instance,
             typename C::Irq line, typename C::SpinRate rate, uint32_t hz, uint32_t us) {
        /// Instance 0 answers every per-instance question; so does every
        /// other instance the family has. Each is a template on the
        /// instance number so the answer is a compile-time constant - a
        /// register address, a line, a request.
        { C::template regs<0>() } -> std::same_as<typename C::Regs&>;
        { C::template irq<0>() } -> std::same_as<typename C::Irq>;
        /// The block from its reset state, held, and whether it is out:
        /// on one family a reset controller, on another a clock gate.
        { C::template reset<0>() } -> std::same_as<bool>;
        { C::template released<0>() } -> std::same_as<bool>;
        C::template hold<0>();
        /// The two request numbers a host hands its engines.
        { C::template tx_request<0>() } -> std::same_as<typename C::DmaRequest>;
        { C::template rx_request<0>() } -> std::same_as<typename C::DmaRequest>;
        /// One bus write that sets or clears bits of a register, with no
        /// read-modify-write: the enable, the abort and the command
        /// block are single bits of IC_ENABLE, and the interrupt mask is
        /// touched from two contexts.
        C::set_bits(reg, bits);
        C::clear_bits(reg, bits);
        /// The pads: is this pin set legal for this instance, and which
        /// pad carries each line. Then the PAD ITSELF as a type, with
        /// the function code that routes an I2C to it and the electrical
        /// setup the two lines want - and the five verbs the unstick
        /// drives an open-drain line with by hand, the output enable
        /// being the drive over an output register holding a zero.
        { C::pins_valid(instance, pins) } -> std::same_as<bool>;
        { C::scl_pad(pins) } -> std::same_as<uint8_t>;
        { C::sda_pad(pins) } -> std::same_as<uint8_t>;
        C::template Pad<0>::function(C::pad_function, C::pad_config);
        C::template Pad<0>::release();
        C::template Pad<0>::input(C::open_drain_pull);
        C::template Pad<0>::clear();
        { C::template Pad<0>::read() } -> std::same_as<bool>;
        C::template Pad<0>::drive_low();
        C::template Pad<0>::release_drive();
        /// Two engines of one host must not name one DMA channel; what
        /// "the same channel" means is the family's DMA's business.
        { C::template engines_distinct<DwApbI2cAbsentEngine, DwApbI2cAbsentEngine>() }
            -> std::same_as<bool>;
        /// The line's two verbs, on the family's own controller.
        C::Interrupts::enable(line);
        C::Interrupts::disable(line);
        /// The microsecond ruler: the factor for a rate, computed at
        /// every clock change, and the wait itself.
        { C::spin_rate(hz) } -> std::same_as<typename C::SpinRate>;
        C::spin_us(rate, us);
    };

/**
 * WHICH CLOCK OF THIS FAMILY'S TREE IS ic_clk - the half of the contract
 * that is a template over the family's clock types and so can only be
 * checked where a clock is in hand (the two init()s).
 */
template <typename C, typename Clock>
concept DwApbI2cChipClock = requires(Clock clock) {
    { C::ic_clk_hz(clock) } -> std::same_as<uint32_t>;
};

// =============================================================================
// The vocabulary
// =============================================================================

/// The three speeds the block runs (no high-speed mode here).
enum class I2cSpeed : uint8_t { standard_100k = 0, fast_400k = 1, fast_plus_1m = 2 };

inline constexpr uint8_t i2c_speed_count = 3;

constexpr uint32_t i2c_speed_hz(I2cSpeed s) {
    switch (s) {
        case I2cSpeed::fast_plus_1m: return 1'000'000UL;
        case I2cSpeed::fast_400k: return 400'000UL;
        default: return 100'000UL;
    }
}

/// IC_CON: the role, the speed and the seven behaviour bits.
struct I2cControl {
    static constexpr uint32_t host_mode = 1u << 0;
    static constexpr uint32_t speed_lsb = 1;
    static constexpr uint32_t speed_bits = 0x3u << speed_lsb;
    static constexpr uint32_t ten_bit_client = 1u << 3;
    static constexpr uint32_t ten_bit_host = 1u << 4;
    static constexpr uint32_t restart_enable = 1u << 5;
    static constexpr uint32_t client_disable = 1u << 6;
    static constexpr uint32_t stop_det_if_addressed = 1u << 7;
    static constexpr uint32_t tx_empty_late = 1u << 8;
    static constexpr uint32_t hold_when_rx_full = 1u << 9;
    /// IC_CON.SPEED's two codes: standard is 1, fast and fast-mode-plus
    /// share 2.
    static constexpr uint8_t speed_standard = 1;
    static constexpr uint8_t speed_fast = 2;
};

/// IC_CON.SPEED: standard is 1, fast and fast-mode-plus share 2.
constexpr uint8_t i2c_speed_code(I2cSpeed s) {
    return s == I2cSpeed::standard_100k ? I2cControl::speed_standard : I2cControl::speed_fast;
}

/// The minimum ic_clk a speed needs: the rate at which the block's own
/// floors (SPKLEN + 5 and SPKLEN + 7 cycles, with the spike filter at
/// the specification's 50 ns) still fit the specification's high and low
/// times. Each family's data sheet tabulates the same three numbers.
constexpr uint32_t i2c_min_clk_hz(I2cSpeed s) {
    switch (s) {
        case I2cSpeed::fast_plus_1m: return 32'000'000UL;
        case I2cSpeed::fast_400k: return 12'000'000UL;
        default: return 2'700'000UL;
    }
}

/// The specification's minimum high and low periods per speed, in ns.
constexpr uint32_t i2c_min_high_ns(I2cSpeed s) {
    switch (s) {
        case I2cSpeed::fast_plus_1m: return 260;
        case I2cSpeed::fast_400k: return 600;
        default: return 4000;
    }
}
constexpr uint32_t i2c_min_low_ns(I2cSpeed s) {
    switch (s) {
        case I2cSpeed::fast_plus_1m: return 500;
        case I2cSpeed::fast_400k: return 1300;
        default: return 4700;
    }
}

/// The data hold this side provides as a transmitter (the
/// specification's 300 ns bridge across SCL's falling edge; 120 ns in
/// fast-mode-plus, the vendor's choice) and the data setup a client
/// transmitter gives before SCL rises (tSU;DAT: 250 / 100 / 50 ns).
constexpr uint32_t i2c_sda_hold_ns(I2cSpeed s) { return s == I2cSpeed::fast_plus_1m ? 120 : 300; }
constexpr uint32_t i2c_sda_setup_ns(I2cSpeed s) {
    switch (s) {
        case I2cSpeed::fast_plus_1m: return 50;
        case I2cSpeed::fast_400k: return 100;
        default: return 250;
    }
}

/// The maximum spike the filter swallows, the specification's tSP.
inline constexpr uint32_t i2c_spike_ns = 50;

/// What the count registers hold for one speed at one ic_clk.
struct I2cTiming {
    uint16_t hcnt = 0;        ///< IC_*_SCL_HCNT: the high period less SPKLEN + 7
    uint16_t lcnt = 0;        ///< IC_*_SCL_LCNT: the low period less 1
    uint8_t spklen = 1;       ///< IC_FS_SPKLEN
    uint16_t sda_tx_hold = 1; ///< IC_SDA_HOLD[15:0]
    uint8_t sda_setup = 2;    ///< IC_SDA_SETUP
    I2cSpeed speed = I2cSpeed::standard_100k;
};

constexpr uint32_t i2c_cycles_ceil(uint32_t hz, uint32_t ns) {
    return static_cast<uint32_t>((static_cast<uint64_t>(hz) * ns + 999'999'999ULL) / 1'000'000'000ULL);
}

/// The block's arithmetic. The wire period is hz / speed cycles, split
/// into a high of at least the specification's minimum (and at least
/// what HCNT's floor allows) and a low of the rest, the low taking the
/// larger share (3/5, the vendor's ratio) when the period leaves room;
/// the cycles the block adds (SPKLEN + 7 to the high, 1 to the low) are
/// subtracted from the programmed counts. Nullopt when the clock is
/// below the speed's floor, when the split cannot meet both minima, or
/// when the hold could not fit the low period (IC_SDA_HOLD's rule: at
/// most LCNT - 2).
constexpr std::optional<I2cTiming> i2c_timing_for(uint32_t hz, I2cSpeed speed) {
    if (hz < i2c_min_clk_hz(speed)) {
        return {};
    }
    const uint32_t baud = i2c_speed_hz(speed);
    const uint32_t period = (hz + baud / 2u) / baud;
    uint32_t spklen = i2c_cycles_ceil(hz, i2c_spike_ns);
    if (spklen < 1u) { spklen = 1u; }
    if (spklen > 255u) { return {}; }
    // The floors, as the data sheets' own minimum-clock rows have them
    // (HCNT = SPKLEN + 5, LCNT = SPKLEN + 7 at every speed's minimum
    // clock; the block's "larger than" is read as those rows set it):
    // high >= 2 x SPKLEN + 12, low >= SPKLEN + 8.
    const uint32_t high_floor = 2u * spklen + 12u;
    const uint32_t low_floor = spklen + 8u;
    uint32_t high_min = i2c_cycles_ceil(hz, i2c_min_high_ns(speed));
    if (high_min < high_floor) { high_min = high_floor; }
    uint32_t low_min = i2c_cycles_ceil(hz, i2c_min_low_ns(speed));
    if (low_min < low_floor) { low_min = low_floor; }
    uint32_t high = period * 2u / 5u;
    if (high < high_min) { high = high_min; }
    uint32_t low = period > high ? period - high : 0u;
    if (low < low_min) {
        low = low_min;
        high = period > low ? period - low : 0u;
        if (high < high_min) {
            return {};
        }
    }
    const uint32_t hcnt = high - (spklen + 7u);
    const uint32_t lcnt = low - 1u;
    if (hcnt > 0xFFFFu || lcnt > 0xFFFFu) {
        return {};
    }
    uint32_t hold = i2c_cycles_ceil(hz, i2c_sda_hold_ns(speed)) + 1u;
    if (hold + 2u > lcnt) {
        return {};
    }
    uint32_t setup = i2c_cycles_ceil(hz, i2c_sda_setup_ns(speed)) + 1u;
    if (setup < 2u) { setup = 2u; }
    if (setup > 255u) { setup = 255u; }
    return I2cTiming{static_cast<uint16_t>(hcnt), static_cast<uint16_t>(lcnt), static_cast<uint8_t>(spklen),
                     static_cast<uint16_t>(hold), static_cast<uint8_t>(setup), speed};
}

/// What a timing really produces on an ideal wire (the rise and fall
/// times at zero): hz over the two periods the block generates.
constexpr uint32_t i2c_scl_hz(uint32_t hz, const I2cTiming& t) {
    const uint32_t cycles = (static_cast<uint32_t>(t.hcnt) + t.spklen + 7u) + (static_cast<uint32_t>(t.lcnt) + 1u);
    return cycles == 0u ? 0u : hz / cycles;
}

enum class I2cRole : uint8_t { client = 0, host = 1 };

/// The whole of IC_CON.
struct I2cConfig {
    I2cRole role = I2cRole::host;
    I2cSpeed speed = I2cSpeed::standard_100k;
    bool ten_bit_host = false;      ///< the host addresses in 10 bits
    bool ten_bit_client = false;    ///< the client answers a 10-bit address
    bool restart_enabled = true;    ///< repeated STARTs allowed (a direction change needs one)
    bool stop_if_addressed = true;  ///< the client's STOP_DET only for its own tenures
    bool tx_empty_late = true;      ///< TX_EMPTY only once the last popped entry has left the shifter
    bool hold_when_rx_full = true;  ///< SCL held instead of an overrun with the receive FIFO full
};

constexpr uint32_t i2c_con_of(const I2cConfig& c) {
    uint32_t v = static_cast<uint32_t>(i2c_speed_code(c.speed)) << I2cControl::speed_lsb;
    if (c.role == I2cRole::host) {
        v |= I2cControl::host_mode | I2cControl::client_disable;
    }
    if (c.ten_bit_host) { v |= I2cControl::ten_bit_host; }
    if (c.ten_bit_client) { v |= I2cControl::ten_bit_client; }
    if (c.restart_enabled) { v |= I2cControl::restart_enable; }
    if (c.stop_if_addressed) { v |= I2cControl::stop_det_if_addressed; }
    if (c.tx_empty_late) { v |= I2cControl::tx_empty_late; }
    if (c.hold_when_rx_full) { v |= I2cControl::hold_when_rx_full; }
    return v;
}

/// IC_DATA_CMD: the byte, the read command and the two flags an entry
/// carries, and the first-data-byte status a read reports.
struct I2cData {
    static constexpr uint32_t byte = 0xFFu;
    static constexpr uint32_t read = 1u << 8;
    static constexpr uint32_t stop = 1u << 9;
    static constexpr uint32_t restart = 1u << 10;
    static constexpr uint32_t first_data_byte = 1u << 11;
};

/// One IC_DATA_CMD entry's flags.
struct I2cCmd {
    bool restart = false;
    bool stop = false;
};

constexpr uint16_t i2c_write_entry(uint8_t byte, I2cCmd c = {}) {
    return static_cast<uint16_t>(byte | (c.restart ? I2cData::restart : 0u) |
                                 (c.stop ? I2cData::stop : 0u));
}
constexpr uint16_t i2c_read_entry(I2cCmd c = {}) {
    return static_cast<uint16_t>(I2cData::read | (c.restart ? I2cData::restart : 0u) |
                                 (c.stop ? I2cData::stop : 0u));
}

/// IC_ENABLE: the enable, the abort and the command block.
struct I2cEnable {
    static constexpr uint32_t enable = 1u << 0;
    static constexpr uint32_t abort = 1u << 1;
    static constexpr uint32_t command_block = 1u << 2;
};

/// IC_ENABLE_STATUS: what the hardware says about a disable.
struct I2cEnableStatus {
    static constexpr uint32_t running = 1u << 0;
    static constexpr uint32_t client_disabled_while_busy = 1u << 1;
    static constexpr uint32_t client_rx_data_lost = 1u << 2;
};

/// IC_STATUS's flags.
struct I2cFlag {
    static constexpr uint32_t activity = 1u << 0;
    static constexpr uint32_t tx_not_full = 1u << 1;
    static constexpr uint32_t tx_empty = 1u << 2;
    static constexpr uint32_t rx_not_empty = 1u << 3;
    static constexpr uint32_t rx_full = 1u << 4;
    static constexpr uint32_t host_active = 1u << 5;
    static constexpr uint32_t client_active = 1u << 6;
};

/// The thirteen interrupt sources: one layout for IC_INTR_MASK,
/// IC_RAW_INTR_STAT and IC_INTR_STAT. TX_EMPTY and RX_FULL are levels
/// the hardware sets and clears; every other one clears by reading its
/// IC_CLR_* register.
struct I2cInterrupt {
    static constexpr uint32_t rx_under = 1u << 0;
    static constexpr uint32_t rx_over = 1u << 1;
    static constexpr uint32_t rx_full = 1u << 2;       ///< the receive FIFO at or above RX_TL + 1
    static constexpr uint32_t tx_over = 1u << 3;
    static constexpr uint32_t tx_empty = 1u << 4;      ///< the transmit FIFO at or below TX_TL
    static constexpr uint32_t rd_req = 1u << 5;        ///< a host reads this client: SCL held until a byte is given
    static constexpr uint32_t tx_abrt = 1u << 6;       ///< the transaction failed: the source says why
    static constexpr uint32_t rx_done = 1u << 7;       ///< the host did not acknowledge a byte this client gave
    static constexpr uint32_t activity = 1u << 8;
    static constexpr uint32_t stop_det = 1u << 9;
    static constexpr uint32_t start_det = 1u << 10;
    static constexpr uint32_t gen_call = 1u << 11;
    static constexpr uint32_t restart_det = 1u << 12;
    static constexpr uint32_t all = 0x1FFFu;
};

/// The reasons IC_TX_ABRT_SOURCE names, as the resource decodes them.
struct I2cAbort {
    static constexpr uint32_t addr_noack = (1u << 0) |    ///< no ACK on a 7-bit address
                                           (1u << 1) |    ///< no ACK on a 10-bit address's first byte
                                           (1u << 2) |    ///< no ACK on its second
                                           (1u << 4);     ///< no ACK on the general call
    static constexpr uint32_t data_noack = 1u << 3;
    static constexpr uint32_t arb_lost = 1u << 12;
    static constexpr uint32_t client_flush = 1u << 13;      ///< a read arrived with stale bytes queued
    static constexpr uint32_t client_arb_lost = 1u << 14;
    static constexpr uint32_t client_read_cmd = 1u << 15;   ///< a client wrote a READ command
    static constexpr uint32_t user_abort = 1u << 16;
    static constexpr uint32_t flush_count_lsb = 23;
};

/// util/i2c_bus.hpp's code for an abort source.
constexpr uint8_t i2c_status_of_abort(uint32_t source) {
    if ((source & I2cAbort::arb_lost) != 0u) { return i2c_arb_lost; }
    if ((source & I2cAbort::addr_noack) != 0u) { return i2c_nack_addr; }
    if ((source & I2cAbort::data_noack) != 0u) { return i2c_nack_data; }
    return i2c_bus_error;
}

/// IC_SDA_HOLD's two halves: the transmit hold in the low sixteen bits,
/// the receive extension in the eight above them.
struct I2cHoldField {
    static constexpr uint32_t tx = 0xFFFFu;
    static constexpr uint32_t rx = 0xFFu << 16;
    static constexpr uint32_t rx_lsb = 16;
};

/// IC_TAR and IC_SAR: ten bits of address, and IC_TAR's SPECIAL bit -
/// the general call instead of the address.
struct I2cAddressField {
    static constexpr uint32_t address = 0x3FFu;
    static constexpr uint32_t special = 1u << 11;
};

/// IC_TXFLR and IC_RXFLR: how many entries are in a FIFO.
struct I2cLevelField {
    static constexpr uint32_t count = 0x1Fu;
};

/// IC_DMA_CR's two request enables, and the field of the two watermark
/// registers IC_DMA_TDLR / IC_DMA_RDLR.
struct I2cDmaControl {
    static constexpr uint32_t rx = 1u << 0;
    static constexpr uint32_t tx = 1u << 1;
    static constexpr uint32_t level = 0xFu;
};

// =============================================================================
// The resource
// =============================================================================

template <DwApbI2cChip Chip, uint8_t n>
struct DwApbI2cBlock {
    static_assert(n < Chip::instances, "this family has no DW_apb_i2c with that number");
    DwApbI2cBlock() = delete;

    using Regs = typename Chip::Regs;

    static constexpr uint8_t index = n;
    static constexpr uint8_t fifo_depth = Chip::fifo_depth;
    static constexpr typename Chip::DmaRequest dreq_tx = Chip::template tx_request<n>();
    static constexpr typename Chip::DmaRequest dreq_rx = Chip::template rx_request<n>();

    static Regs& regs() { return Chip::template regs<n>(); }
    static constexpr typename Chip::Irq irq() { return Chip::template irq<n>(); }
    static volatile void* data_address() { return &regs().IC_DATA_CMD; }
    /// Where a transmit engine is bound: IC_DATA_CMD through the family's
    /// zero-filling alias where it has one. A halfword command lands there
    /// as at the register's own address, the block reading no bit above the
    /// low sixteen, and a byte beat lands as a plain write entry, so one
    /// address serves both widths and no request writes it.
    static volatile void* command_address() {
        return reinterpret_cast<volatile void*>(reinterpret_cast<uintptr_t>(&regs().IC_DATA_CMD) +
                                                static_cast<uint32_t>(Chip::byte_beat_alias));
    }

    /// The block from its reset state: held, released, ready.
    static bool reset() { return Chip::template reset<n>(); }
    static bool released() { return Chip::template released<n>(); }
    static void hold() { Chip::template hold<n>(); }

    // ---- enable ---------------------------------------------------------------

    static bool enabled() { return (regs().IC_ENABLE & I2cEnable::enable) != 0u; }
    /// What the hardware says (IC_ENABLE_STATUS.IC_EN): a disable takes
    /// until the bus activity under way completes.
    static bool running() { return (regs().IC_ENABLE_STATUS & I2cEnableStatus::running) != 0u; }
    static void enable() { Chip::set_bits(regs().IC_ENABLE, I2cEnable::enable); }
    /// Disable and wait, bounded, for the hardware to report it: true
    /// when it did. A host mid-command with no STOP in sight never
    /// disables (the block's own note) - abort() first.
    static bool disable(uint32_t spins = 100'000u) {
        Chip::clear_bits(regs().IC_ENABLE, I2cEnable::enable);
        while (running() && spins-- != 0u) {
        }
        return !running();
    }
    /// IC_ENABLE.ABORT: STOP after the entry under way, the transmit
    /// FIFO flushed, TX_ABRT raised with ABRT_USER_ABRT. A host verb;
    /// ignored unless enabled.
    static void abort() { Chip::set_bits(regs().IC_ENABLE, I2cEnable::abort); }
    static bool aborting() { return (regs().IC_ENABLE & I2cEnable::abort) != 0u; }
    /// The two facts a disable reports about a client tenure it cut.
    static bool client_disabled_while_busy() {
        return (regs().IC_ENABLE_STATUS & I2cEnableStatus::client_disabled_while_busy) != 0u;
    }
    static bool client_rx_data_lost() {
        return (regs().IC_ENABLE_STATUS & I2cEnableStatus::client_rx_data_lost) != 0u;
    }

    // ---- configuration (ENABLE clear) ------------------------------------------

    /// IC_CON whole; refused while enabled (the block's rule: a write
    /// then has no effect).
    static bool configure(const I2cConfig& c) {
        if (enabled()) {
            return false;
        }
        regs().IC_CON = i2c_con_of(c);
        return true;
    }
    static uint32_t con() { return regs().IC_CON; }

    /// The counts of a speed into that speed's pair (standard into
    /// IC_SS_*, the two fast ones into IC_FS_*), the spike filter, the
    /// hold and the setup; refused while enabled.
    static bool timing(const I2cTiming& t) {
        if (enabled()) {
            return false;
        }
        if (t.speed == I2cSpeed::standard_100k) {
            regs().IC_SS_SCL_HCNT = t.hcnt;
            regs().IC_SS_SCL_LCNT = t.lcnt;
        } else {
            regs().IC_FS_SCL_HCNT = t.hcnt;
            regs().IC_FS_SCL_LCNT = t.lcnt;
        }
        regs().IC_FS_SPKLEN = t.spklen;
        regs().IC_SDA_HOLD = (regs().IC_SDA_HOLD & I2cHoldField::rx) | t.sda_tx_hold;
        regs().IC_SDA_SETUP = t.sda_setup;
        return true;
    }
    /// The receive-side hold (IC_SDA_HOLD[23:16]), 0 by default.
    static bool sda_rx_hold(uint8_t cycles) {
        if (enabled()) {
            return false;
        }
        regs().IC_SDA_HOLD = (regs().IC_SDA_HOLD & I2cHoldField::tx) |
                             (static_cast<uint32_t>(cycles) << I2cHoldField::rx_lsb);
        return true;
    }
    static I2cTiming timing(I2cSpeed s) {
        I2cTiming t{};
        t.speed = s;
        if (s == I2cSpeed::standard_100k) {
            t.hcnt = static_cast<uint16_t>(regs().IC_SS_SCL_HCNT);
            t.lcnt = static_cast<uint16_t>(regs().IC_SS_SCL_LCNT);
        } else {
            t.hcnt = static_cast<uint16_t>(regs().IC_FS_SCL_HCNT);
            t.lcnt = static_cast<uint16_t>(regs().IC_FS_SCL_LCNT);
        }
        t.spklen = static_cast<uint8_t>(regs().IC_FS_SPKLEN);
        t.sda_tx_hold = static_cast<uint16_t>(regs().IC_SDA_HOLD & I2cHoldField::tx);
        t.sda_setup = static_cast<uint8_t>(regs().IC_SDA_SETUP);
        return t;
    }

    /// The address the host's next transaction goes to (IC_TAR, 7 or 10
    /// bits; `general_call` sends the general call address instead);
    /// refused while enabled.
    static bool target(uint16_t addr, bool general_call = false) {
        if (enabled()) {
            return false;
        }
        regs().IC_TAR = (static_cast<uint32_t>(addr) & I2cAddressField::address) |
                        (general_call ? I2cAddressField::special : 0u);
        return true;
    }
    static uint16_t target() { return static_cast<uint16_t>(regs().IC_TAR & I2cAddressField::address); }
    /// The client's own address (IC_SAR); refused while enabled.
    static bool own_address(uint16_t addr) {
        if (enabled()) {
            return false;
        }
        regs().IC_SAR = static_cast<uint32_t>(addr) & I2cAddressField::address;
        return true;
    }
    static uint16_t own_address() { return static_cast<uint16_t>(regs().IC_SAR & I2cAddressField::address); }
    /// Whether the client answers the general call (0x00).
    static void ack_general_call(bool on) { regs().IC_ACK_GENERAL_CALL = on ? 1u : 0u; }
    /// IC_SLV_DATA_NACK_ONLY: a client that refuses every data byte
    /// (the byte is not stored); written with the block disabled and
    /// the client idle, refused otherwise.
    static bool nack_data(bool on) {
        if (enabled() || (flags() & I2cFlag::client_active) != 0u) {
            return false;
        }
        regs().IC_SLV_DATA_NACK_ONLY = on ? 1u : 0u;
        return true;
    }

    /// The FIFO thresholds: RX_FULL at `rx` + 1 entries or more,
    /// TX_EMPTY at `tx` entries or fewer. Live.
    static void rx_threshold(uint8_t entries_minus_one) { regs().IC_RX_TL = entries_minus_one; }
    static void tx_threshold(uint8_t entries) { regs().IC_TX_TL = entries; }

    // ---- data and status --------------------------------------------------------

    static uint32_t flags() { return regs().IC_STATUS; }
    static bool tx_not_full() { return (flags() & I2cFlag::tx_not_full) != 0u; }
    static bool tx_empty() { return (flags() & I2cFlag::tx_empty) != 0u; }
    static bool rx_not_empty() { return (flags() & I2cFlag::rx_not_empty) != 0u; }
    static bool rx_full() { return (flags() & I2cFlag::rx_full) != 0u; }
    static bool activity() { return (flags() & I2cFlag::activity) != 0u; }
    static bool host_active() { return (flags() & I2cFlag::host_active) != 0u; }
    static bool client_active() { return (flags() & I2cFlag::client_active) != 0u; }
    static uint8_t tx_count() { return static_cast<uint8_t>(regs().IC_TXFLR & I2cLevelField::count); }
    static uint8_t rx_count() { return static_cast<uint8_t>(regs().IC_RXFLR & I2cLevelField::count); }

    /// One IC_DATA_CMD entry (i2c_write_entry / i2c_read_entry).
    static void push(uint16_t entry) { regs().IC_DATA_CMD = entry; }
    /// One received byte.
    static uint8_t pop() { return static_cast<uint8_t>(regs().IC_DATA_CMD & I2cData::byte); }
    /// Whether the last pop() was the first byte after an address phase.
    static bool first_data_byte() { return (regs().IC_DATA_CMD & I2cData::first_data_byte) != 0u; }
    static void flush_rx() {
        while (rx_not_empty()) {
            (void)regs().IC_DATA_CMD;
        }
    }

    // ---- interrupts ---------------------------------------------------------------

    static void interrupts(uint32_t mask, bool on) {
        if (on) { Chip::set_bits(regs().IC_INTR_MASK, mask); } else { Chip::clear_bits(regs().IC_INTR_MASK, mask); }
    }
    static void interrupts_only(uint32_t mask) { regs().IC_INTR_MASK = mask; }
    static uint32_t interrupts() { return regs().IC_INTR_MASK; }
    static uint32_t raw_pending() { return regs().IC_RAW_INTR_STAT; }
    static uint32_t pending() { return regs().IC_INTR_STAT; }

    /// Clear the read-to-clear sources named in `mask` (the two levels
    /// clear by moving data and are ignored here).
    static void clear_pending(uint32_t mask) {
        if ((mask & I2cInterrupt::rx_under) != 0u) { (void)regs().IC_CLR_RX_UNDER; }
        if ((mask & I2cInterrupt::rx_over) != 0u) { (void)regs().IC_CLR_RX_OVER; }
        if ((mask & I2cInterrupt::tx_over) != 0u) { (void)regs().IC_CLR_TX_OVER; }
        if ((mask & I2cInterrupt::rd_req) != 0u) { (void)regs().IC_CLR_RD_REQ; }
        if ((mask & I2cInterrupt::tx_abrt) != 0u) { (void)regs().IC_CLR_TX_ABRT; }
        if ((mask & I2cInterrupt::rx_done) != 0u) { (void)regs().IC_CLR_RX_DONE; }
        if ((mask & I2cInterrupt::activity) != 0u) { (void)regs().IC_CLR_ACTIVITY; }
        if ((mask & I2cInterrupt::stop_det) != 0u) { (void)regs().IC_CLR_STOP_DET; }
        if ((mask & I2cInterrupt::start_det) != 0u) { (void)regs().IC_CLR_START_DET; }
        if ((mask & I2cInterrupt::gen_call) != 0u) { (void)regs().IC_CLR_GEN_CALL; }
        if ((mask & I2cInterrupt::restart_det) != 0u) { (void)regs().IC_CLR_RESTART_DET; }
    }
    /// Every read-to-clear source at once (IC_CLR_INTR), the abort
    /// source with them.
    static void clear_all() { (void)regs().IC_CLR_INTR; }

    /// Why the last TX_ABRT happened (I2cAbort's bits; the count of
    /// flushed entries in the top nine). Standing until the abort is
    /// cleared.
    static uint32_t abort_source() { return regs().IC_TX_ABRT_SOURCE; }
    static uint16_t flushed_entries() { return static_cast<uint16_t>(abort_source() >> I2cAbort::flush_count_lsb); }
    /// Read the abort away: the FIFOs come out of their flushed state.
    /// Returns the source it stood for.
    static uint32_t clear_abort() {
        const uint32_t src = abort_source();
        (void)regs().IC_CLR_TX_ABRT;
        return src;
    }

    /// The raised-and-enabled sources, the answer every brio resource's
    /// ISR body gives; nothing cleared - each source's owner clears it.
    [[gnu::always_inline]] static uint32_t isr() { return pending(); }

    /// The DMA request enables (IC_DMA_CR).
    static void dma_requests(bool tx, bool rx) {
        regs().IC_DMA_CR = (tx ? I2cDmaControl::tx : 0u) | (rx ? I2cDmaControl::rx : 0u);
    }
    /// The DMA watermarks (IC_DMA_TDLR / IC_DMA_RDLR), 0 at reset and
    /// left there: the block requests single transfers.
    static void dma_levels(uint8_t tx, uint8_t rx) {
        regs().IC_DMA_TDLR = tx & I2cDmaControl::level;
        regs().IC_DMA_RDLR = rx & I2cDmaControl::level;
    }

    /// IC_ENABLE.TX_CMD_BLOCK: entries queue and nothing executes until
    /// it is cleared (set only with the FIFO empty and the host idle).
    static void command_block(bool on) {
        if (on) { Chip::set_bits(regs().IC_ENABLE, I2cEnable::command_block); }
        else { Chip::clear_bits(regs().IC_ENABLE, I2cEnable::command_block); }
    }
};

// =============================================================================
// The host engine
// =============================================================================

/// A DMA block the engines could not finish: the engine's own code, in
/// the range util/bus_master.hpp leaves to engines and above the four
/// util/i2c_bus.hpp holds.
inline constexpr uint8_t i2c_dma_fault = bus_engine_status + 4;

/// The claim a host makes for one of its engine slots (docs/design/dma.md,
/// "The ownership rule"): the slot the engine publishes goes to this
/// instance's request. An empty slot has no `dma_slot` and claims nothing, and
/// neither does an engine of a chip with no DMA controller behind it (the
/// simulated block's). True, so that it reads as a static_assert.
template <typename Engine, uint8_t n, DmaSignal signal>
constexpr bool dw_apb_i2c_engine_claimed() {
    if constexpr (requires { typename Engine::dma_slot; }) {
        return dma_claim<typename Engine::dma_slot, DmaOwner<DmaPeriph::i2c, n, signal>>;
    } else {
        return true;
    }
}

/**
 * DwApbI2cHost<Chip, n, pins, TxEngine, RxEngine, Placement>
 *
 * The engine I2cBus (util/i2c_bus.hpp = BusMaster) drives. One Request
 * is one bus tenure: START, the address, tx_len bytes written, then - if
 * rx_len is not zero - a repeated START, the address again with the read
 * bit and rx_len bytes taken with the last one NACKed, then STOP. Both
 * spans empty is the PROBE, served as a one-byte read (the file header:
 * this controller has no address-only entry) - the ACK on the address is
 * still the answer. Every outcome the wire can give comes back as
 * util/i2c_bus.hpp's codes through TransferDone{status()}.
 *
 * The pump runs at half a FIFO. It writes IC_DATA_CMD entries into the
 * room the transmit FIFO has (one level read, then stores) and refills on
 * TX_EMPTY (TX_TL at the FIFO's half); it takes the bytes read on RX_FULL
 * (RX_TL at the receive FIFO's half: eight bytes an interrupt on the RP
 * chips' 16-entry FIFOs, one level
 * read, then loads) and the tail at the STOP; and every tenure ends on
 * its STOP_DET - a write, a read and the probe alike - or on TX_ABRT
 * with the abort source decoded. A tenure of a FIFO or less is one
 * interrupt; a longer one, one per half FIFO, the two levels of a long
 * read rising within a byte of each other and served by one entry. The
 * slack is the other half: eight byte times for a handler to come, with
 * the block holding SCL (an empty command FIFO, a full receive one under
 * RX_FIFO_FULL_HLD_CTRL) rather than losing a byte if none does. TX_EMPTY
 * is a level: it is enabled only while entries remain to be written.
 *
 * `speed` names a row of the timing table init() solves for ic_clk; a
 * speed the clock cannot produce, and an address outside 0x08..0x77
 * (util/i2c_bus.hpp), are answered i2c_rejected inside start(), no byte
 * moved - a synchronous completion (the other is the
 * block that will not disable, below), and the arbiter replies with
 * status() for it. The address and
 * the speed go into the block under a disable/enable pair (IC_TAR and
 * IC_CON take a write only with ENABLE clear) only when they move, or
 * when the last tenure did not end on its own STOP: a block whose last
 * tenure ended on STOP_DET keeps both, idle, its FIFOs empty, and the
 * next tenure's entries go straight in. A block that will not disable -
 * a command under way with no STOP, which a finished tenure never
 * leaves - is answered i2c_bus_error the same way.
 *
 * The engine slots: a transmit engine of uint16_t and a receive engine
 * of uint8_t on any two of the family's DMA channels, both or neither.
 * THE PROGRAM NAMES THE ENGINE of every Request (Request::engine,
 * util/i2c_bus.hpp's I2cEngine), and the host never chooses:
 *
 *   interrupt  the default: the pump above, the channels untouched, at
 *              any length
 *   dma        the READ half on the engines at any length (the file
 *              header): the receive engine collects every byte; the
 *              transmit engine pours the plain read command from a
 *              fixed cell for the entries between the first and the
 *              last, and the pump writes the first entry (RESTART) and,
 *              once the block of commands is in, the last (STOP). A read
 *              of one or two bytes has no such entry: the pump writes
 *              both commands and the receive engine collects. On a family
 *              with a zero-filling alias (`dma_carries_writes`) a PURE WRITE
 *              of `dma_write_min` bytes or more takes the same shape: the
 *              pump writes its first entry and, once the block is in, its
 *              last (STOP), the transmit engine pours the bytes between in
 *              byte beats from the request's own buffer, with no copy. Every
 *              other write half and the probe stay on the pump - a half the
 *              engines cannot carry - and the request completes; it is not
 *              refused.
 *
 * `dma` on a host with no engines bound is answered i2c_rejected inside
 * start(), nothing on the wire. On a host with engines a wrong choice costs
 * core cycles, and correctness only if a DMA load outlasts the arbiter's
 * timeout (docs/design/i2c-bus.md); the family's document gives the length
 * from which `dma` costs the core less at each speed. The receive engine is armed to
 * report a bus error alone (the family's Report::errors), and the tenure
 * ends on the STOP like every other. The STOP entry reads whether the
 * channel has finished, one load; a channel still counting is stopped there
 * and what it had not moved taken from the FIFO, so the requester has every
 * byte or i2c_dma_fault, and nothing moves after the reply unless the abort's
 * poll ran out (settle_late_read()). Two interrupts an engined
 * read of three bytes or more, the transmit block's end and the STOP; one
 * or two host entries (the STOP, and TX_EMPTY when the commands did not
 * fit) for a shorter one; a write on the transmit engine the same two,
 * the block's end and the STOP, and a TX_EMPTY when the block's end found
 * no room for its last entry. Both channels are this host's alone, the compiler
 * checking that no other owner names them (docs/design/dma.md, "The ownership
 * rule"), so nothing can stand on the transmit engine when the read half
 * starts (launch_dma()); a program does not call the engine's verbs itself.
 */
template <DwApbI2cChip Chip, uint8_t n, typename Chip::Pins pins,
          typename TxEngine = DwApbI2cAbsentEngine, typename RxEngine = DwApbI2cAbsentEngine,
          typename Placement = InFlash>
class DwApbI2cHost {
    using S = DwApbI2cBlock<Chip, n>;
    static_assert(Chip::pins_valid(n, pins),
                  "these pads cannot carry this instance's lines: an I2C's SCL and SDA pads are "
                  "fixed per instance, each under the one function that routes the I2C to it - "
                  "see the family's own pin table");
    static_assert(sizeof(TxEngine) > 0 && sizeof(RxEngine) > 0, "the engine slots must name a complete type");
    static_assert(TxEngine::present == RxEngine::present,
                  "brio I2cHost: name both DMA engines or neither - a read phase needs the commands poured "
                  "and the bytes collected");
    static_assert(Chip::template engines_distinct<TxEngine, RxEngine>(),
                  "brio I2cHost: the two engines must ride two different DMA channels");
    // One owner a channel and one channel a request, for the whole image: a
    // second peripheral on either channel, or this request on a second channel
    // (the DREQ rule: RP2040 2.5.3.2, RP2350 12.6.4.2), does not compile.
    static_assert(dw_apb_i2c_engine_claimed<TxEngine, n, DmaSignal::tx>());
    static_assert(dw_apb_i2c_engine_claimed<RxEngine, n, DmaSignal::rx>());
    static constexpr bool placed_in_ram = std::same_as<Placement, InRam>;
    static_assert(HotPlacement<Placement, Chip>,
                  "brio I2cHost: the placement is InFlash, or InRam on a family whose chip traits say "
                  "places_fast_text (util/placement.hpp)");
    static_assert([] {
        if constexpr (TxEngine::present) {
            return std::is_same_v<typename TxEngine::element, uint16_t> &&
                   std::is_same_v<typename RxEngine::element, uint8_t>;
        } else {
            return true;
        }
    }(), "brio I2cHost: the transmit engine carries uint16_t entries (IC_DATA_CMD is a command word and "
         "a narrow write is replicated across it), the receive engine uint8_t bytes");

    using SclPad = typename Chip::template Pad<Chip::scl_pad(pins)>;
    using SdaPad = typename Chip::template Pad<Chip::sda_pad(pins)>;

public:
    DwApbI2cHost() = delete;
    using Resource = S;
    /// What a wire shared with another host asks of the arbiter
    /// (util/i2c_bus.hpp's OnSharedWire): a timeout. Once another master
    /// holds the bus no other can take it until its STOP leaves the bus
    /// idle (RP2040 4.3.8, RP2350 12.2.8), and the block counts that idle
    /// itself (IC_SS_SCL_HCNT's note, RP2040 4.3.17), so a tenure written
    /// while another host holds the bus waits for its STOP (own_stop()
    /// below, measured on the RP pair): a foreign START taken
    /// between start()'s read of the pads and the first command leaves the
    /// request behind a tenure that, if it never ends, only the arbiter's
    /// timeout answers.
    static constexpr bool shared_wire_needs_timeout = true;
    static constexpr typename Chip::Pins pin_set = pins;
    static constexpr bool has_engines = TxEngine::present;
    /// The name util/i2c_bus.hpp's I2cEngine speaks of: are DMA engines
    /// bound? A Request naming `I2cEngine::dma` on a host where this is
    /// false is answered i2c_rejected by start(); a program that depends
    /// on the engines may `static_assert(Bus::has_dma)` instead.
    static constexpr bool has_dma = has_engines;
    /// Whether a pure write under `dma` rides the transmit engine: engines
    /// bound, on a family whose chip traits name a zero-filling alias. False,
    /// the write half stays on the pump.
    static constexpr bool dma_carries_writes = has_engines && Chip::byte_beat_alias != 0u;
    /// The shortest write the engine carries: its first entry and its last
    /// are the pump's, so three bytes leave it the one between.
    static constexpr uint8_t dma_write_min = 3;

    struct Request {
        /// The 7-bit client address, unshifted: 0x08 to 0x77
        /// (util/i2c_bus.hpp, i2c_address_in_range), any other
        /// answered i2c_rejected by start() with nothing on the wire.
        uint8_t addr;
        /// Bytes written after START, LENT until the reply lands (may be
        /// null if tx_len == 0).
        Borrowed<const uint8_t, Lease::reply> tx;
        uint8_t tx_len;
        /// Where the bytes read after the (repeated) START+R land; LENT
        /// until the reply lands.
        Borrowed<uint8_t, Lease::reply> rx;
        uint8_t rx_len;
        ReplyTo<I2cDone> reply;
        I2cSpeed speed = I2cSpeed::standard_100k;
        /// Which mechanism moves the data (util/i2c_bus.hpp): the host's
        /// interrupt by default; under `dma` the receive engine collects
        /// every byte read, at any length, and the transmit engine pours the
        /// read commands between the first and the last when there is one,
        /// and on a host with `dma_carries_writes` the bytes between the
        /// first and the last of a pure write of `dma_write_min` or more.
        /// Every other write half and the probe stay on the interrupt under
        /// either value (the class comment), and the request completes. `dma`
        /// on a host with no engines bound is answered i2c_rejected with
        /// nothing on the wire.
        I2cEngine engine = I2cEngine::interrupt;
    };
    static_assert(std::is_trivially_copyable_v<Request>);
    static_assert(sizeof(Request) == offsetof(Request, speed) + alignof(Request),
                  "the engine field must stay in the padding after the speed");

    // ---- lifecycle ----------------------------------------------------------

    /// Bring the instance up as a bus host. `clock` is the app's Clock
    /// tag, and the family's traits say which of its rates is ic_clk.
    /// The three speeds are solved here and at commit(); one the clock
    /// cannot produce is marked unreachable (speed_ok()) and a Request
    /// naming it is answered i2c_rejected. False when not even
    /// standard_100k is legal (a clock under 2.7 MHz) or the block did
    /// not come up. Main context, after the clock and before interrupts
    /// are enabled globally.
    template <typename Clock>
    static bool init(Clock clock) {
        static_assert(DwApbI2cChipClock<Chip, Clock>,
                      "the family's chip traits must say which rate of this Clock type is ic_clk "
                      "(DwApbI2cChipClock's ic_clk_hz)");
        static_assert(clock_follows<Clock, DwApbI2cHost>(),
                      "this I2cHost is initialized with a DynamicClock that does not list it among its "
                      "Users: its timing table would go stale on a clock change");
        Chip::Interrupts::disable(S::irq());
        solve(Chip::ic_clk_hz(clock));
        if (!valid_[0]) {
            return false;
        }
        if (!S::reset()) {
            return false;
        }
        applied_ = I2cSpeed::standard_100k;
        config_ = I2cConfig{};
        config_.role = I2cRole::host;
        config_.speed = applied_;
        if (!S::configure(config_) || !S::timing(table_[0])) {
            return false;
        }
        S::rx_threshold(rx_level - 1u);
        S::tx_threshold(tx_level);
        S::interrupts_only(0);
        S::clear_all();
        addressed_ = false;
        if constexpr (has_engines) {
            arm_engines();
        }
        // The pads go to the peripheral with the block still disabled:
        // its outputs idle released, the pull-ups own the level.
        SclPad::function(Chip::pad_function, Chip::pad_config);
        SdaPad::function(Chip::pad_function, Chip::pad_config);
        status_ = i2c_ok;
        phase_ = Phase::idle;
        S::enable();
        [[maybe_unused]] static constexpr NeedsVector<static_cast<uint32_t>(S::irq())>
            vector_need{};   // util/vector_need.hpp
        Chip::Interrupts::enable(S::irq());
        return true;
    }

    /// ic_clk changed (a DynamicClock's commit): the three rows solved
    /// again and the applied one rewritten. The bus must be idle.
    /// The ClockUser trio (util/clock.hpp): serves() is true for every
    /// rate (a speed the new rate cannot make is refused per request
    /// afterwards); prepare() answers busy while a transfer is in flight
    /// on an engine and ready otherwise, never waiting, so a commit() that
    /// follows a ready prepare() finds the bus idle; commit() is the body
    /// below, after the switch. No fail_over(): no family with this block
    /// has a dynamic clock, so no forced commit reaches it.
    static constexpr bool serves(uint32_t) { return true; }
    static ClockReady prepare(uint32_t) { return !idle() ? ClockReady::busy : ClockReady::ready; }
    static void commit(uint32_t hz) {
        solve(hz);
        if (S::enabled() && valid_[static_cast<uint8_t>(applied_)]) {
            (void)S::disable();
            (void)S::timing(table_[static_cast<uint8_t>(applied_)]);
            S::enable();
        }
    }

    static bool speed_ok(I2cSpeed s) { return valid_[static_cast<uint8_t>(s)]; }
    static I2cTiming timing_of(I2cSpeed s) { return table_[static_cast<uint8_t>(s)]; }
    static uint32_t scl_hz(I2cSpeed s) { return i2c_scl_hz(hz_, table_[static_cast<uint8_t>(s)]); }
    static uint32_t reference_hz() { return hz_; }
    /// The ENGINE's phase, not the wire's.
    static bool idle() { return phase_ == Phase::idle; }

    // ---- the transfer -------------------------------------------------------

    /// Begin a tenure (I2cBus calls it from main context). False
    /// whenever the wire moves: the tenure completes on the vector and
    /// a TransferDone{status()} follows. True for the refusals that
    /// move nothing, answered through status(): a speed the clock
    /// cannot produce, an address outside 0x08..0x77
    /// (i2c_address_in_range) or `engine = I2cEngine::dma` on a host
    /// with no engines bound, all i2c_rejected; a block that would
    /// not disable to take the address (i2c_bus_error); and a line read low
    /// before the first command (i2c_line_held), nothing on the wire - the
    /// I2cHost contract (docs/design/i2c-bus.md).
    static bool start(const Request& r) {
        return Hot<Placement>::run([&r] { return start_body(r); });
    }

    /// The engine's completion status, for the TransferDone payload.
    static uint8_t status() { return status_; }

    /// The instance's interrupt body - call from its vector (isr_i2c0 or
    /// isr_i2c1 on the RP chips), and from nowhere else. True when
    /// the tenure just completed: the edge the app's glue posts
    /// TransferDone on.
    [[gnu::always_inline]] static bool isr() {
        return Hot<Placement>::run([] { return isr_body(); });
    }

    /// The DMA line's interrupt body - call it from the line the engines
    /// report on. The transmit block ending hands the pump the STOP
    /// entry; a bus error on either channel ends the tenure with
    /// i2c_dma_fault; the receive engine is armed quiet and its block's
    /// end is the STOP's business (isr()). Compiles away on an
    /// engineless host. True when the tenure just completed.
    [[gnu::always_inline]] static bool dma_isr() {
        if constexpr (has_engines) {
            return Hot<Placement>::run([] { return dma_isr_body(); });
        } else {
            return false;
        }
    }

private:
    /// start()'s body (util/placement.hpp: inline where the placement
    /// puts it).
    [[gnu::always_inline]] static bool start_body(const Request& r) {
        // A structure's assignment is a call of memcpy where the compiler prefers one, the
        // Cortex-M0+ and rv32 here, and memcpy lies in the flash: a placed body names the fields.
        if constexpr (placed_in_ram) {
            req_.addr = r.addr;
            req_.tx = r.tx;
            req_.tx_len = r.tx_len;
            req_.rx = r.rx;
            req_.rx_len = r.rx_len;
            req_.reply = r.reply;
            req_.speed = r.speed;
            req_.engine = r.engine;
        } else {
            req_ = r;
        }
        want_ = r.tx_len == 0u && r.rx_len == 0u ? uint8_t{1} : r.rx_len;
        total_ = static_cast<uint16_t>(r.tx_len + want_);
        issued_ = 0;
        received_ = 0;
        if constexpr (has_engines) {
            dma_active_ = false;
            poured_ = false;
        }
        // One compare refuses both an engine this host has not got (`dma`
        // with no engines bound) and a value outside the enumeration.
        if (!speed_ok(r.speed) || !i2c_address_in_range(r.addr) ||
            static_cast<uint8_t>(r.engine) > engine_last) {
            status_ = i2c_rejected;
            phase_ = Phase::idle;
            return true;
        }
        // THE WIRE BEFORE THE START (util/i2c_bus.hpp, i2c_line_held): both
        // pads must read high before the first command, which is what puts
        // the START on the wire - an enabled block with an empty transmit
        // FIFO drives nothing. A line low is held by something no START can
        // move (a client holding SDA after a cut tenure, a clock held across a
        // recover()), and a START into it is a tenure only the arbiter's
        // timeout ends. WHEN: after a tenure that ended on its own STOP_DET the
        // wire is already at rest, and the pads are read first, before the
        // disable cycle below - as close to the STOP as the request comes, so
        // that two controllers starting on one STOP both read it free and race
        // for the bus as arbitration decides. After any other end (an abort, an
        // engine's completion, a recover()) the STOP may still be leaving the
        // wire, and the pads are read after the disable below, which completes
        // only once the block has finished it. This block keeps no state for
        // another controller's tenure (IC_STATUS speaks of its own state
        // machines), so it never answers i2c_bus_busy: another controller's
        // tenure is i2c_line_held when the read meets a low line and
        // arbitration's otherwise. Two pad reads, nothing written.
        //
        // A load, not a value kept from the last start(): the handlers write
        // addressed_ between two tenures.
        const bool clean_end = *const_cast<const volatile bool*>(&addressed_);
        if (clean_end && !lines_free()) [[unlikely]] {
            status_ = i2c_line_held;
            phase_ = Phase::idle;
            return true;
        }
        // The address and the speed take a write only with ENABLE clear
        // (4.3.10.2.1 of the RP2040's chapter, the databook's master
        // initial configuration) and stay in the block across a disable
        // and across tenures ("the values stored are static"). So the
        // disable/IC_TAR/enable cycle runs only when they move, or when
        // the last tenure did not end on its own STOP (an abort, an
        // engine's completion, a recover): a block whose last tenure
        // ended on STOP_DET is idle, both FIFOs empty and nothing
        // standing that this tenure would read as its own.
        if (!clean_end || r.addr != target_ || r.speed != applied_) {
            // A finished tenure leaves the block able to disable at once
            // (its last entry carried STOP). The disable flushes both
            // FIFOs and holds them so until the enable.
            if (!S::disable()) {
                addressed_ = false;
                status_ = i2c_bus_error;
                phase_ = Phase::idle;
                return true;
            }
            apply(r.speed);
            (void)S::target(r.addr);
            target_ = r.addr;
            addressed_ = true;
            S::clear_all();
            S::enable();
        }
        if (!clean_end && !lines_free()) [[unlikely]] {
            status_ = i2c_line_held;
            phase_ = Phase::idle;
            return true;
        }
        status_ = i2c_ok;
        phase_ = r.tx_len != 0u ? Phase::write : Phase::read;
        // Every entry that fits goes in BEFORE a source is enabled: an
        // abort raised meanwhile (a NACK on the address) stands until the
        // mask lets it through, and no handler can clear it under a fill
        // still pushing - which would start a tenure of its own with
        // the rest.
        tx_armed_ = false;
        rx_armed_ = false;
        const bool more = write_on_engine() ? launch_write() : fill();
        uint32_t mask = I2cInterrupt::tx_abrt | I2cInterrupt::stop_det;
        // RX_FULL only while more than half a FIFO of bytes is owed to the
        // pump: a tail of half a FIFO or less is the STOP's to take, and a
        // read the receive engine collects never raises it.
        if (want_ > rx_level && !dma_serves()) {
            mask |= I2cInterrupt::rx_full;
            rx_armed_ = true;
        }
        if (wants_room(more)) {
            mask |= I2cInterrupt::tx_empty;
            tx_armed_ = true;
        }
        // The tenure's bookkeeping - issued_, the arms - emitted before the
        // store that unmasks: TX_EMPTY usually stands already, and its
        // handler reads them a few instructions after that store.
        std::atomic_signal_fence(std::memory_order_seq_cst);
        S::interrupts_only(mask);
        // THE DMA LINE CAN RUN INSIDE THE FILL. A transmit block short enough to end before
        // the store above (a read or a write of seventeen is fifteen beats) finds the FIFO
        // full if the peripheral has not taken the first entry yet, the first thing at 100 kHz,
        // and dma_isr() arms TX_EMPTY for the last entry; the store then takes that back and
        // nothing ever writes the entry that carries the STOP, the peripheral holding SCL
        // until the bus timeout. So the arm is looked at after the store: dma_isr() cannot
        // lose it from then on, its own set being one atomic write. Seen and staged on the
        // RP2350 (test_rp2350_i2c's letter s), TX_CMD_BLOCK holding the first entry.
        if constexpr (has_engines) {
            if ((mask & I2cInterrupt::tx_empty) == 0u && *const_cast<const volatile bool*>(&tx_armed_)) {
                S::interrupts(I2cInterrupt::tx_empty, true);
            }
        }
        return false;
    }

    /// isr()'s body (util/placement.hpp: inline where the placement puts
    /// it).
    [[gnu::always_inline]] static bool isr_body() {
        const uint32_t up = S::isr();
        if (phase_ == Phase::idle) {
            // Nothing in flight: whatever stands is stale (a STOP_DET
            // from a finished tenure, an abort already reported).
            S::clear_all();
            S::interrupts_only(0);
            return false;
        }
        if ((up & I2cInterrupt::tx_abrt) != 0u) {
            if constexpr (has_engines) {
                // The channels stop BEFORE the abort is read away: the
                // FIFOs stay flushed until IC_CLR_TX_ABRT is read (RP2040
                // 4.3.17, IC_RAW_INTR_STAT's TX_ABRT note), so a command
                // the transmit engine still pours meanwhile is dropped,
                // where after the read it would start a tenure of its
                // own. A tenure on the interrupt touched no channel, and
                // leaves none touched here.
                if (dma_active_) {
                    if constexpr (placed_in_ram) {
                        put_engines_away_in_ram();
                    } else {
                        put_engines_away();
                    }
                }
            }
            const uint32_t src = S::clear_abort();
            addressed_ = false;
            return finish(i2c_status_of_abort(src));
        }
        if constexpr (has_engines) {
            if (dma_active_) {
                // Under the engines only the commands' room and the STOP
                // reach here: the last entry's when the transmit engine
                // poured the middle block, every command's after the
                // first when it did not (a read of one or two bytes). The
                // receive engine reports errors alone (armed quiet), so the STOP
                // is the tenure's end here too. STOP_DET says the WIRE is over,
                // and the channel may be up to the FIFO's depth behind it: the
                // entry asks the channel (settle_late_read()).
                if ((up & I2cInterrupt::tx_empty) != 0u) {
                    // THE MASK BEFORE THE PUSH. TX_EMPTY is a level the FIFO holds: an entry pushed
                    // into an empty FIFO takes it down, and the block, waiting with SCL held, takes
                    // the entry at once and raises it again - an edge on the line WHILE its handler
                    // runs, which the interrupt controller can latch as a new pending entry if the
                    // source is still armed then. Masked after the push, the handler returned to an
                    // entry that found nothing (measured on the RP2040: IC_INTR_STAT zero, a third
                    // host entry on test_rp2040_i2c letter g's second engined read after every
                    // boot, and reading the mask back after the store did not cure it). So the
                    // handler masks TX_EMPTY before it pushes and arms it again only when room is
                    // still wanted - two stores on an entry that keeps it, none added to one that
                    // does not.
                    S::interrupts(I2cInterrupt::tx_empty, false);
                    tx_armed_ = false;
                    if (fill()) {
                        S::interrupts(I2cInterrupt::tx_empty, true);
                        tx_armed_ = true;
                    }
                }
                if ((up & I2cInterrupt::stop_det) != 0u) {
                    S::clear_pending(I2cInterrupt::stop_det);
                    if (issued_ >= total_entries() && own_stop()) {
                        S::dma_requests(false, false);
                        dma_active_ = false;
                        poured_ = false;
                        // One load: CTRL.BUSY goes low "when the last transfer of that
                        // sequence completes" (RP2040 2.5.7, RP2350 12.6.10); RP2350
                        // 12.6.1 has the RP2040's end at the first cycle of the last
                        // write's data phase, earlier at a write stall, which no suite
                        // stages. A pure write has no run on this channel and reads idle.
                        // A beat that lands after the request went down reads as counting,
                        // and the cold path takes it as it stands.
                        if (RxEngine::idle()) {
                            received_ = read_len();
                            return finish(i2c_ok);
                        }
                        if constexpr (placed_in_ram) {
                            return finish(settle_late_read_in_ram());
                        } else {
                            return finish(settle_late_read());
                        }
                    }
                }
                return false;
            }
        }
        // Half a FIFO of bytes, or the tail at the STOP; then the
        // commands' room. Once half a FIFO of read commands is out, the
        // bytes coming back pace the refill (the room they leave is the
        // room the handler fills) and TX_EMPTY stands down - with it on,
        // its level and RX_FULL's drift a byte apart on a long read and
        // take an entry each.
        if ((up & (I2cInterrupt::rx_full | I2cInterrupt::stop_det)) != 0u && read_len() != 0u) {
            take();
            if (rx_armed_ && static_cast<uint8_t>(want_ - received_) <= rx_level) {
                rx_armed_ = false;
                S::interrupts(I2cInterrupt::rx_full, false);
            }
        }
        if ((up & (I2cInterrupt::tx_empty | I2cInterrupt::rx_full)) != 0u && issued_ < total_entries()) {
            // THE MASK BEFORE THE PUSH (the engines' branch above): an armed
            // TX_EMPTY is taken down first and raised again when room is
            // still wanted.
            if (tx_armed_) {
                S::interrupts(I2cInterrupt::tx_empty, false);
                tx_armed_ = false;
            }
            if (wants_room(fill())) {
                S::interrupts(I2cInterrupt::tx_empty, true);
                tx_armed_ = true;
            }
        }
        // EVERY TENURE ENDS ON ITS STOP: the bus is released when the
        // requester hears, and the next start() finds the block idle.
        if ((up & I2cInterrupt::stop_det) != 0u) {
            S::clear_pending(I2cInterrupt::stop_det);
            if (issued_ >= total_entries() && own_stop()) {
                return finish(received_ >= read_len() ? i2c_ok : i2c_bus_error);
            }
        }
        return false;
    }

    /// dma_isr()'s body.
    [[gnu::always_inline]] static bool dma_isr_body() {
        if constexpr (has_engines) {
            const uint8_t tx = TxEngine::service();
            if ((tx & TxEngine::flag_error) != 0u) {
                if constexpr (placed_in_ram) {
                    put_engines_away_in_ram();
                } else {
                    put_engines_away();
                }
                S::abort();
                addressed_ = false;
                return finish(i2c_dma_fault);
            }
            if ((tx & TxEngine::flag_complete) != 0u && poured_) {
                (void)TxEngine::complete();
                poured_ = false;
                S::dma_requests(false, true);
                // The middle block, of read commands or of a write's bytes,
                // is in the FIFO - up to its whole depth at once, since the
                // request is a level the DMA banks credits on while the FIFO
                // is empty and spends in a burst (measured: a STOP entry
                // pushed here by hand was dropped with TX_OVER). The last
                // entry goes through the pump, which writes when there is
                // room and waits on TX_EMPTY otherwise. The receive request
                // stays up on a write too: an empty receive FIFO raises none,
                // and the STOP takes both down.
                issued_ = static_cast<uint16_t>(total_entries() - 1u);
                if (fill()) {
                    S::interrupts(I2cInterrupt::tx_empty, true);
                    tx_armed_ = true;
                }
            }
            const uint8_t rx = RxEngine::service();
            if ((rx & RxEngine::flag_error) != 0u && dma_active_) {
                if constexpr (placed_in_ram) {
                    put_engines_away_in_ram();
                } else {
                    put_engines_away();
                }
                S::abort();
                addressed_ = false;
                return finish(i2c_dma_fault);
            }
        }
        return false;
    }

public:
    /// The classic bus unstick: nine SCL pulses and a STOP, by hand,
    /// open-drain through the family's own software path (the pad driven
    /// low or released to the pull-up), with the pads reclaimed from the
    /// peripheral for the duration. recover() fixes the peripheral, this
    /// fixes the wire. Returns the pulses it took a stuck client to
    /// release SDA (0 = the wire was never stuck), or i2c_unstick_short
    /// (0xFF) when nine pulses and a STOP left SDA low - which it reads as
    /// a short rather than a client. A healthy wire is left alone. A clock
    /// held low is no pulse's to move: SCL is read first, both pads
    /// released, and low it answers i2c_unstick_clock_held with nothing
    /// driven (util/i2c_bus.hpp). The instance's line is masked throughout, and
    /// the pulses are spun at half a bit of standard mode (5 us) an edge.
    static uint8_t unstick() {
        Chip::Interrupts::disable(S::irq());
        SclPad::input(Chip::open_drain_pull);
        SdaPad::input(Chip::open_drain_pull);
        // Open drain by hand: the output held low, the output enable is
        // the drive.
        SclPad::clear();
        SdaPad::clear();

        // THE CLOCK FIRST (util/i2c_bus.hpp, i2c_unstick_clock_held): both
        // pads released, half a bit for the pull-up, then SCL read - low, it
        // is held by something no pulse of ours moves, and nothing is driven.
        spin_half_bit();
        bool clock_held = !SclPad::read();
        uint8_t released_at = 0xFF;
        bool free_now = SdaPad::read();
        if (clock_held) {
            free_now = true;
        } else if (!free_now) {
            uint8_t pulses = 0;
            for (uint8_t i = 0; i < 9u && released_at == 0xFF; ++i) {
                SclPad::drive_low();
                spin_half_bit();
                SclPad::release_drive();
                spin_half_bit();
                if (!SclPad::read()) {   // held at a release: not ours to clock
                    clock_held = true;
                    break;
                }
                ++pulses;
                if (SdaPad::read()) {
                    released_at = pulses;
                }
            }
            if (!clock_held) {
                // A STOP: SDA low while SCL is high, then SDA released.
                SdaPad::drive_low();
                spin_half_bit();
                if (!SclPad::read()) {   // held under the STOP: no STOP was made
                    clock_held = true;
                }
                SdaPad::release_drive();
                spin_half_bit();
            }
            free_now = SdaPad::read();
        } else {
            released_at = 0;
        }

        SclPad::function(Chip::pad_function, Chip::pad_config);
        SdaPad::function(Chip::pad_function, Chip::pad_config);
        [[maybe_unused]] static constexpr NeedsVector<static_cast<uint32_t>(S::irq())>
            vector_need{};   // util/vector_need.hpp
        Chip::Interrupts::enable(S::irq());
        if (clock_held) {
            return i2c_unstick_clock_held;
        }
        if (!free_now) {
            return i2c_unstick_short;
        }
        return released_at == 0xFF ? 0u : released_at;
    }

    /// Put the host back where start() is legal - the verb a timed
    /// I2cBus calls on a tenure that never answered: the engines put
    /// away first, so nothing still writes a lent buffer when the arbiter
    /// answers, short of an abort whose poll runs out (settle_late_read() says
    /// what that leaves; here its result is not read), the peripheral reset (a command under way with no STOP holds
    /// it enabled forever), the configuration and the timing rewritten.
    /// The wire stays the application's (unstick()).
    static bool recover() {
        Chip::Interrupts::disable(S::irq());
        if constexpr (has_engines) {
            put_engines_away();
        }
        phase_ = Phase::idle;
        dma_active_ = false;
        addressed_ = false;
        const bool ok = S::reset();
        const bool cfg = S::configure(config_) && S::timing(table_[static_cast<uint8_t>(applied_)]);
        S::rx_threshold(rx_level - 1u);
        S::tx_threshold(tx_level);
        addressed_ = false;
        S::interrupts_only(0);
        S::clear_all();
        if constexpr (has_engines) {
            arm_engines();
        }
        S::enable();
        [[maybe_unused]] static constexpr NeedsVector<static_cast<uint32_t>(S::irq())>
            vector_need{};   // util/vector_need.hpp
        Chip::Interrupts::enable(S::irq());
        return ok && cfg;
    }

    static void release() {
        if constexpr (has_engines) {
            TxEngine::stop();
            RxEngine::stop();
        }
        Chip::Interrupts::disable(S::irq());
        S::interrupts_only(0);
        (void)S::disable();
        addressed_ = false;
        SclPad::release();
        SdaPad::release();
        S::hold();
    }

    /// The FIFO levels the pump runs at: TX_EMPTY at half the transmit
    /// FIFO, RX_FULL at half the receive one. Each interrupt moves half
    /// a FIFO and leaves the other half as the wire's slack: eight byte
    /// times (72 us at 1 MHz) for a handler to come, which is what a
    /// kernel whose handlers never nest can promise.
    static constexpr uint8_t tx_level = S::fifo_depth / 2u;
    static constexpr uint8_t rx_level = S::fifo_depth / 2u;

private:
    enum class Phase : uint8_t { idle, write, read };

    /// How many bytes the read phase takes: the request's, or ONE for
    /// the probe (the file header). Solved once, at start().
    static uint8_t read_len() { return want_; }
    static uint16_t total_entries() { return total_; }

    /// Whether the engines serve this tenure's read half: the program
    /// named `dma` and there is a read half (the probe's one byte is not
    /// one). Any length: the receive engine collects every byte, and the
    /// transmit engine pours the commands between the first and the last
    /// when there are any (launch_dma()). start() refused `dma` on a host
    /// with no engines, so the field alone answers.
    static bool dma_serves() {
        if constexpr (has_engines) {
            return req_.engine == I2cEngine::dma && req_.rx_len != 0u;
        } else {
            return false;
        }
    }

    /// Whether this tenure is a pure write on the transmit engine: the
    /// chip's alias, `dma` named, nothing to read and a byte between the
    /// first entry and the last. A false constant where the family has no
    /// alias, so the path compiles away.
    static bool write_on_engine() {
        if constexpr (dma_carries_writes) {
            return req_.engine == I2cEngine::dma && req_.rx_len == 0u && req_.tx_len >= dma_write_min;
        } else {
            return false;
        }
    }

    /// Whether the transmit FIFO's room must raise its own interrupt:
    /// while entries remain and, on the pump, fewer than half a receive
    /// FIFO of read commands are out - beyond that, RX_FULL is certain to
    /// come while commands still wait, and its handler refills. Under the
    /// receive engine no RX_FULL comes, so the room alone paces the
    /// commands still to write.
    static bool wants_room(bool more) {
        if (!more) {
            return false;
        }
        if constexpr (has_engines) {
            if (dma_active_) {
                return true;
            }
        }
        const uint16_t reads = issued_ > req_.tx_len ? static_cast<uint16_t>(issued_ - req_.tx_len) : 0u;
        return static_cast<uint16_t>(reads - received_) < rx_level;
    }

    /// Was the STOP just detected THIS tenure's? STOP_DET is raised for
    /// every STOP on the wire, another host's included: a tenure written
    /// while another host holds the bus waits for its STOP (the block's
    /// multi-master rule, RP2040 4.3.8), and that STOP is detected with
    /// this tenure's entries still queued. This tenure's own STOP follows
    /// its last entry, so the transmit FIFO is empty then (measured on the
    /// RP pair: a two-byte write to an absent address, written inside a
    /// window held by hand, ended i2c_ok on the window's STOP before it had
    /// clocked a bit). An empty FIFO is not enough alone: the block takes
    /// the waiting tenure's first entry the moment that other STOP frees
    /// the bus, so a tenure of ONE entry (the probe, a one-byte read or
    /// write) can show its FIFO empty to a vector that comes a little late
    /// - measured on the RP2040 under the preemptive kernel: a probe parked
    /// behind a client holding SDA, its entry still in the FIFO (IC_TXFLR 1)
    /// at the vector's entry and gone by this read, ended i2c_bus_error on
    /// the hold's release, its START still to come. The block runs that
    /// entry with its host state machine out of IDLE (IC_STATUS.MST_ACTIVITY,
    /// RP2040 4.3.17), and after its own STOP that machine is IDLE, so the
    /// STOP is this tenure's when both FIFO and machine are at rest - one
    /// read of IC_STATUS, both bits from the same sample.
    ///
    /// An abort leaves both at rest too: it flushes the FIFOs and idles
    /// the machine. So a tenure whose START waited for another node's STOP
    /// and then lost the arbitration, its abort raised between this
    /// handler's read of IC_INTR_STAT and the read of IC_STATUS here, would
    /// pass for its own STOP - measured on the RP2040 with a control build
    /// without the read below: an engined read aimed at a higher address
    /// than the other host's, inside a window held by hand, ended i2c_ok
    /// with the host's code cold in the XIP cache (the letter run first
    /// after a boot, four boots of four) and inside test_rp2040_i2c's full
    /// key (six runs of six, the cache's state there not counted), and
    /// ended i2c_arb_lost with that code just run (the letter run again,
    /// or right after an engined read: twelve runs of twelve).
    /// TX_ABRT stands until the handler reads it away, so IC_RAW_INTR_STAT
    /// read AFTER IC_STATUS closes the race: an abort before the status
    /// read shows there, and one after it found the FIFO or the machine
    /// still busy. The next entry, the abort's, ends the tenure.
    static bool own_stop() {
        const uint32_t f = S::flags();
        if ((f & (I2cFlag::tx_empty | I2cFlag::host_active)) != I2cFlag::tx_empty) {
            return false;
        }
        return (S::raw_pending() & I2cInterrupt::tx_abrt) == 0u;
    }

    /// Both lines read high at their pads (the family's pad verb, one load
    /// each): the wire start() reads before the first command.
    [[gnu::always_inline]] static bool lines_free() {
        if (!SclPad::read()) {
            return false;
        }
        return SdaPad::read();
    }

    static bool finish(uint8_t st) {
        status_ = st;
        phase_ = Phase::idle;
        S::interrupts_only(0);
        return true;
    }

    /// Write entries into the room the transmit FIFO has - ONE level read,
    /// then stores: the write phase's bytes, then the read commands (the
    /// first with RESTART when a write preceded it, the tenure's last
    /// with STOP). True while entries remain to be written.
    static bool fill() {
        // Wide locals for the arithmetic; the runs are pointer and count
        // loops, a load and a store an entry (the release listing's word).
        const uint32_t total = total_;
        const uint32_t tx_len = req_.tx_len;
        uint32_t i = issued_;
        uint32_t room = S::fifo_depth - S::tx_count();
        if (i < tx_len && room != 0u) {
            uint32_t end = i + room;
            if (end > tx_len) {
                end = tx_len;
            }
            room -= end - i;
            const bool stop_here = end == total;   // a write alone ends in this run
            const uint8_t* p = req_.tx.get() + i;
            const uint8_t* const plain = req_.tx.get() + (stop_here ? end - 1u : end);
            while (p != plain) {
                S::push(*p++);
            }
            if (stop_here) {
                S::push(i2c_write_entry(*p, {.stop = true}));
            }
            i = end;
        }
        if (i >= tx_len && i < total && room != 0u) {
            if (i == tx_len) {
                S::push(i2c_read_entry({.restart = tx_len != 0u, .stop = i + 1u == total}));
                ++i;
                --room;
                if constexpr (has_engines) {
                    if (dma_serves()) {
                        // The first read entry is in: the receive engine
                        // takes every byte, and when the transmit engine
                        // pours the middle block dma_isr() writes the
                        // last entry. Otherwise the commands go on below.
                        issued_ = static_cast<uint16_t>(i);
                        if (launch_dma()) {
                            return false;
                        }
                    }
                }
            }
            uint32_t end = i + room;
            if (end > total) {
                end = total;
            }
            const bool stop_here = end == total && i < total;
            for (uint32_t k = (stop_here ? end - 1u : end) - i; k != 0u; --k) {
                S::push(i2c_read_entry());
            }
            if (stop_here) {
                S::push(i2c_read_entry({.stop = true}));
            }
            i = end;
        }
        issued_ = static_cast<uint16_t>(i);
        return i < total;
    }

    /// Take what the receive FIFO holds - ONE level read, then loads -
    /// into the request's buffer (the probe's byte into nothing).
    static void take() {
        const uint32_t level = S::rx_count();
        const uint32_t got = received_;
        const uint32_t owed = want_ - got;
        const uint32_t count = level < owed ? level : owed;
        uint8_t* const dst = req_.rx.get();
        if (dst != nullptr) {
            uint8_t* p = dst + got;
            uint8_t* const end = p + count;
            while (p != end) {
                *p++ = S::pop();
            }
        } else {
            for (uint32_t k = count; k != 0u; --k) {
                (void)S::pop();
            }
        }
        received_ = static_cast<uint8_t>(got + count);
        for (uint32_t k = level - count; k != 0u; --k) {
            (void)S::pop();   // more than asked: never, but never a stall
        }
    }

    /// THE RECEIVE CHANNEL STILL COUNTING AT ITS TENURE'S STOP. SCL holds only with
    /// the receive FIFO full, so the wire can finish with the channel up to the FIFO's
    /// depth behind it, which a load of DMA channels above it can make it (the family's
    /// page has the rates); the requester is about to own the buffer. So nothing may
    /// move after this returns, and the bytes still in the FIFO go by hand. The requests
    /// are already down. A pulse banked before that still spends itself on a read (the
    /// counter falls "when the transfer is issued", RP2350 12.6.4.2, RP2040 2.5.3.2), so
    /// the channel is stopped by the family's own abort before the core touches the FIFO
    /// (the user "must not access a FIFO" that is "currently being serviced by the DMA",
    /// the same sections). Bytes that landed plus the FIFO's level must be the whole read;
    /// a byte nobody has is i2c_dma_fault, never i2c_ok, and that status costs the next
    /// tenure the disable that flushes what may stand. The one thing that can still move
    /// after this returns is a beat in flight when the abort's poll ran out, the empty
    /// answer below, i2c_dma_fault again; no measured case comes near it. No wait here
    /// but the abort's own, at most 100 000 polls, and as many again if that poll runs
    /// out, the channel's rebind aborting it a second time. A read whose run is thrown
    /// away (a null buffer) keeps no count and owes no byte. Out of line and cold: the
    /// on-time path carries a load and a branch; what a late one measured, on the stage
    /// and under a load, is on the family's page.
    [[gnu::noinline, gnu::cold]] static uint8_t settle_late_read() {
        if constexpr (has_engines) {
            const uint8_t* const run = req_.rx.get();
            const std::optional<uint32_t> landed = RxEngine::settle(run);
            if (!landed) {
                addressed_ = false;
                return i2c_dma_fault;
            }
            received_ = static_cast<uint8_t>(*landed);
            take();
            if (run == nullptr || received_ >= read_len()) {
                return i2c_ok;
            }
            addressed_ = false;
            return i2c_dma_fault;
        } else {
            return i2c_ok;
        }
    }

    /// settle_late_read() in SRAM with the host that asked for it, what it calls included:
    /// one more instance in `.fast_text.brio`, behind the same load and branch. From the
    /// flash, beside a load of the DMA on the flash, this path held the vector, and no
    /// other interrupt enters, for some thirty thousand cycles (the family's page).
    [[gnu::always_inline]] static uint8_t settle_late_read_in_ram() {
        return Hot<InRam>::run([] {
            const uint8_t* const run = req_.rx.get();
            const std::optional<uint32_t> landed = RxEngine::settle_inline(run);
            if (!landed) {
                addressed_ = false;
                return i2c_dma_fault;
            }
            received_ = static_cast<uint8_t>(*landed);
            take();
            if (run == nullptr || received_ >= read_len()) {
                return i2c_ok;
            }
            addressed_ = false;
            return i2c_dma_fault;
        });
    }

    /// The read half onto the engines, with its first entry in the FIFO.
    /// True when the transmit engine took the middle block (dma_isr()
    /// writes the last entry), false when the pump writes the commands
    /// after the first: a read of one or two bytes has no middle block.
    ///
    /// Neither start can refuse what it is handed here, so neither result
    /// is read. The receive start refuses a null run, an empty one and a
    /// misaligned one: its run is the request's buffer or the sink, one
    /// byte or more, of bytes. The transmit start refuses the same three
    /// and a block already running: its cell is a halfword constant, its
    /// count want - 2 is one or more, and the channel is free, this host
    /// its one owner (the class comment) and its last block completed or
    /// abandoned before the tenure ended.
    static bool launch_dma() {
        if constexpr (has_engines) {
            const uint8_t want = read_len();
            const bool poured = want > 2u;
            dma_active_ = true;
            poured_ = poured;
            // The receive channel first: every byte of the phase,
            // including the one the pump's first entry brings back.
            if (req_.rx.get() != nullptr) {
                (void)RxEngine::start(req_.rx.get(), want);
            } else {
                (void)RxEngine::start_discard(&rx_sink_, want);
            }
            S::dma_requests(false, true);
            if (poured) {
                if constexpr (placed_in_ram) {
                    (void)TxEngine::start_fixed(&read_cmd_in_ram_, static_cast<uint32_t>(want) - 2u);
                } else {
                    (void)TxEngine::start_fixed(&read_cmd_, static_cast<uint32_t>(want) - 2u);
                }
                S::dma_requests(true, true);
            }
            return poured;
        } else {
            return false;
        }
    }

    /// A pure write onto the transmit engine: its first entry by hand,
    /// which starts the tenure, then the bytes between the first and the
    /// last in byte beats from the request's own buffer, no copy, the
    /// channel's address the alias arm_engines() bound. dma_isr() writes the
    /// last entry, with its STOP, as it does a read's. The start cannot
    /// refuse: its run is not null, one byte or more (write_on_engine()), of
    /// bytes, and the channel is free (launch_dma()). False: nothing is left
    /// for start() to wait room for.
    static bool launch_write() {
        if constexpr (dma_carries_writes) {
            const uint8_t* const bytes = req_.tx.get();
            S::push(*bytes);
            issued_ = 1u;
            dma_active_ = true;
            poured_ = true;
            (void)TxEngine::start(bytes + 1, static_cast<uint32_t>(req_.tx_len) - 2u);
            S::dma_requests(true, false);
        }
        return false;
    }

    /// The transmit engine reports its blocks (the STOP entry waits on
    /// one); the receive engine reports a bus error alone - the STOP
    /// ends its tenure. BOTH AT THE FAMILY'S NORMAL LEVEL, the rule's for
    /// a peripheral that waits (docs/design/dma.md): a starved command
    /// channel leaves the transmit FIFO empty and the block holds SCL, and
    /// a starved receive channel leaves the receive FIFO full and the
    /// block holds SCL again (RX_FIFO_FULL_HLD_CTRL, I2cConfig's default,
    /// pinned at the end of this file) - the bus slows and the FIFO never
    /// overruns. The tail is the STOP's: a channel starved there finds the
    /// wire over with bytes still standing, and the entry settles them
    /// (settle_late_read()).
    static void arm_engines() {
        if constexpr (has_engines) {
            TxEngine::arm(S::command_address(), S::dreq_tx, false);
            arm_rx_engine();
        }
    }

    /// The receive engine bound, its level and report as arm_engines()
    /// states them - every bind of it is this one.
    static void arm_rx_engine() {
        if constexpr (has_engines) {
            RxEngine::arm(S::data_address(), S::dreq_rx, false, RxEngine::Report::errors);
        }
    }

    /// The tenure's channels stopped and bound again: the transmit
    /// engine's block abandoned only when this tenure poured one.
    static void put_engines_away() {
        if constexpr (has_engines) {
            S::dma_requests(false, false);
            if (poured_) {
                (void)TxEngine::abandon();
                poured_ = false;
            }
            RxEngine::stop();
            arm_rx_engine();
            dma_active_ = false;
        }
    }

    /// put_engines_away() as a vector's path takes it under `InRam`, on a NACK under `dma`,
    /// which a correct program meets, and on a bus error: one more instance in
    /// `.fast_text.brio`. The channel the tenure read on is left as arm_rx_engine() binds it.
    [[gnu::always_inline]] static void put_engines_away_in_ram() {
        Hot<InRam>::run([] {
            S::dma_requests(false, false);
            if (poured_) {
                (void)TxEngine::abandon_inline();
                poured_ = false;
            }
            RxEngine::rebind_inline();
            dma_active_ = false;
        });
    }

    /// The block is disabled here (start() did it).
    static void apply(I2cSpeed s) {
        if (s == applied_) {
            return;
        }
        applied_ = s;
        config_.speed = s;
        (void)S::configure(config_);
        (void)S::timing(table_[static_cast<uint8_t>(s)]);
    }

    static void solve(uint32_t hz) {
        hz_ = hz;
        for (uint8_t i = 0; i < i2c_speed_count; ++i) {
            const auto t = i2c_timing_for(hz, static_cast<I2cSpeed>(i));
            valid_[i] = t.has_value();
            table_[i] = t.value_or(I2cTiming{});
        }
        spin_rate_ = Chip::spin_rate(hz);
    }

    /// Half a standard-mode bit, for the unstick.
    static void spin_half_bit() { Chip::spin_us(spin_rate_, 5); }

    static inline Request req_{};
    static inline uint8_t want_ = 0;      ///< the bytes the read phase takes
    static inline uint16_t total_ = 0;    ///< the tenure's entries, both phases
    static inline uint16_t issued_ = 0;
    static inline uint8_t received_ = 0;
    static inline volatile Phase phase_ = Phase::idle;
    static inline volatile uint8_t status_ = i2c_ok;   ///< written by the vectors, read by the thread
    /// The receive engine collects this tenure's read half.
    static inline volatile bool dma_active_ = false;
    /// And the transmit engine's block of commands is this tenure's,
    /// until its end is served (complete()) or it is abandoned.
    static inline volatile bool poured_ = false;
    /// The last I2cEngine value this host serves: `dma` with engines
    /// bound, `interrupt` alone without them (start()'s one compare).
    static constexpr uint8_t engine_last =
        static_cast<uint8_t>(has_engines ? I2cEngine::dma : I2cEngine::interrupt);
    static inline uint8_t rx_sink_ = 0;
    static constexpr uint16_t read_cmd_ = i2c_read_entry({});
    /// The same word where a placed host's transmit channel reads it: read_cmd_ lies in
    /// the flash, and a channel with the flash as its source is one more thing a flash
    /// operation on the other core has to wait for (the family's flash document).
    static inline uint16_t read_cmd_in_ram_ = i2c_read_entry({});
    static inline I2cSpeed applied_ = I2cSpeed::standard_100k;
    /// The address IC_TAR holds, and whether it and applied_ may be
    /// trusted by the next start() (false after anything but a tenure
    /// ending on its STOP).
    static inline uint8_t target_ = 0;
    static inline bool addressed_ = false;
    /// The mirror of IC_INTR_MASK.TX_EMPTY while a tenure runs: written
    /// by start() with every source masked and by the handlers after.
    static inline bool tx_armed_ = false;
    /// And of IC_INTR_MASK.RX_FULL, the same way.
    static inline bool rx_armed_ = false;
    static inline I2cConfig config_{};
    static inline uint32_t hz_ = 0;
    static inline I2cTiming table_[i2c_speed_count]{};
    static inline bool valid_[i2c_speed_count]{};
    static inline typename Chip::SpinRate spin_rate_{};
};

// =============================================================================
// The client task
// =============================================================================

/// What the client's ISR body reports: one thing per call, the app's
/// glue acts on it.
enum class I2cClientEvent : uint8_t {
    none,
    byte_received,   ///< RX_FULL: take() it
    byte_wanted,     ///< RD_REQ: give() the next, SCL held meanwhile
    stop,            ///< STOP_DET: the tenure ended
    restart,         ///< RESTART_DET: a repeated START while addressed
    nacked,          ///< RX_DONE: the host refused a byte this client gave - the end of a read
    general_call,    ///< GEN_CALL: the general call answered
    flushed,         ///< TX_ABRT with SLVFLUSH: a read arrived with stale bytes queued, thrown away
    overrun,         ///< RX_OVER: the receive FIFO overflowed
    error,           ///< TX_ABRT for any other reason
};

/**
 * DwApbI2cClient<Chip, n, pins>
 *
 * The target side. The peripheral matches IC_SAR, acknowledges, and
 * then: a byte written to it lands in the receive FIFO (RX_FULL), a read
 * of it raises RD_REQ and holds SCL until a byte is given - the clock
 * stretch is the block's own; the host's NACK at the end of a read is
 * RX_DONE; a repeated START while addressed is RESTART_DET; the STOP is
 * STOP_DET, raised for this client's tenures alone
 * (STOP_DET_IFADDRESSED). A read arriving with bytes still queued from
 * an earlier one flushes them and says so (ABRT_SLVFLUSH_TXFIFO); bytes
 * queued beyond what the host takes are flushed at its NACK the same
 * way. There is no address-match event: the tenure is known by its first
 * byte or its first read request. A disable at a read request never
 * completes - the block waits for a byte its erased FIFO cannot take,
 * holding SCL (measured, docs/dw_apb_i2c/README.md) - so acknowledge()
 * and flush_tx() are for a client between tenures, and release(), whose
 * disable is bounded and whose reset lets SCL go, is the way out of one.
 *
 *   extern "C" void isr_i2c1() { act(Peer::service()); }
 */
template <DwApbI2cChip Chip, uint8_t n, typename Chip::Pins pins>
class DwApbI2cClient {
    using S = DwApbI2cBlock<Chip, n>;
    static_assert(Chip::pins_valid(n, pins),
                  "these pads cannot carry this instance's lines - see the family's own pin table");
    using SclPad = typename Chip::template Pad<Chip::scl_pad(pins)>;
    using SdaPad = typename Chip::template Pad<Chip::sda_pad(pins)>;

public:
    DwApbI2cClient() = delete;
    using Resource = S;
    static constexpr typename Chip::Pins pin_set = pins;

    struct Config {
        uint16_t address = 0x55;        ///< 7 bits, or 10 with ten_bit
        bool ten_bit = false;
        bool general_call = false;      ///< answer 0x00 too
        /// The fastest bus this client will see: the spike filter and
        /// the setup time follow it.
        I2cSpeed speed = I2cSpeed::fast_400k;
        /// IC_CON.RX_FIFO_FULL_HLD_CTRL: SCL held while the receive FIFO
        /// is full (a stretch until take()). Off, the block still
        /// acknowledges every byte, keeps the first FIFO's worth and
        /// loses the rest, each loss an `overrun` event.
        bool hold_when_rx_full = true;
    };

    /// Bring the instance up as a bus target. `clock` is the app's Clock
    /// tag, and the family's traits say which of its rates is ic_clk.
    /// False when the block did not come up or the speed's timing cannot
    /// be met at this clock.
    template <typename Clock>
    static bool init(Clock clock, const Config& cfg) {
        static_assert(DwApbI2cChipClock<Chip, Clock>,
                      "the family's chip traits must say which rate of this Clock type is ic_clk "
                      "(DwApbI2cChipClock's ic_clk_hz)");
        Chip::Interrupts::disable(S::irq());
        if (!S::reset()) {
            return false;
        }
        const auto t = i2c_timing_for(Chip::ic_clk_hz(clock), cfg.speed);
        if (!t) {
            return false;
        }
        I2cConfig c{};
        c.role = I2cRole::client;
        c.speed = cfg.speed;
        c.ten_bit_client = cfg.ten_bit;
        c.hold_when_rx_full = cfg.hold_when_rx_full;
        if (!S::configure(c) || !S::timing(*t) || !S::own_address(cfg.address)) {
            return false;
        }
        S::ack_general_call(cfg.general_call);
        S::rx_threshold(0);
        S::interrupts_only(0);
        S::clear_all();
        SclPad::function(Chip::pad_function, Chip::pad_config);
        SdaPad::function(Chip::pad_function, Chip::pad_config);
        host_reads_ = false;
        general_call_masked_ = false;
        S::enable();
        [[maybe_unused]] static constexpr NeedsVector<static_cast<uint32_t>(S::irq())>
            vector_need{};   // util/vector_need.hpp
        Chip::Interrupts::enable(S::irq());
        return true;
    }

    /// The sources service() reports on, enabled in one word.
    static constexpr uint32_t events = I2cInterrupt::rx_full | I2cInterrupt::rd_req | I2cInterrupt::stop_det |
                                       I2cInterrupt::restart_det | I2cInterrupt::rx_done | I2cInterrupt::gen_call |
                                       I2cInterrupt::tx_abrt | I2cInterrupt::rx_over;
    static void interrupts(uint32_t mask, bool on) { S::interrupts(mask, on); }

    // ---- the protocol surface, polled -----------------------------------------

    /// Host write: a byte has arrived.
    static bool data_ready() { return S::rx_not_empty(); }
    static uint8_t take() { return S::pop(); }
    /// Host read: the shifter wants a byte and SCL is held until it gets
    /// one; give() up to the FIFO's depth ahead.
    static bool data_wanted() { return (S::raw_pending() & I2cInterrupt::rd_req) != 0u; }
    static void give(uint8_t v) { S::push(v); }
    static bool writable() { return S::tx_not_full(); }
    /// The read request answered (the flag cleared): after give().
    static void clear_read_request() { S::clear_pending(I2cInterrupt::rd_req); }
    /// A STOP arrived - the end of a tenure of this client's.
    static bool stop_seen() { return (S::raw_pending() & I2cInterrupt::stop_det) != 0u; }
    static void clear_stop() { S::clear_pending(I2cInterrupt::stop_det); }
    /// The host refused a byte this client gave: the end of a read.
    static bool host_nacked() { return (S::raw_pending() & I2cInterrupt::rx_done) != 0u; }
    static void clear_nack() { S::clear_pending(I2cInterrupt::rx_done); }
    static bool overrun() { return (S::raw_pending() & I2cInterrupt::rx_over) != 0u; }
    static void clear_overrun() { S::clear_pending(I2cInterrupt::rx_over); }
    static bool general_call_seen() { return (S::raw_pending() & I2cInterrupt::gen_call) != 0u; }
    static uint32_t flags() { return S::flags(); }
    static uint32_t raw_pending() { return S::raw_pending(); }
    /// Whether to acknowledge the data bytes that arrive from here on
    /// (IC_SLV_DATA_NACK_ONLY, which takes a write with the block
    /// disabled and idle: a disable/enable pair, refused mid-tenure).
    static bool acknowledge(bool on) {
        if (!S::disable()) {
            return false;
        }
        const bool ok = S::nack_data(!on);
        S::enable();
        return ok;
    }
    /// Throw away what is queued to give.
    static void flush_tx() {
        (void)S::disable();
        S::enable();
    }

    // ---- the ISR body -----------------------------------------------------------

    /// One event per call, the flag consumed where the block consumes
    /// it (STOP_DET, RESTART_DET, RX_DONE, GEN_CALL, TX_ABRT, RX_OVER
    /// here; RX_FULL by take(), RD_REQ by give() + clear_read_request(),
    /// which the glue owes).
    [[gnu::always_inline]] static I2cClientEvent service() {
        const uint32_t up = S::isr();
        if ((up & I2cInterrupt::tx_abrt) != 0u) {
            const uint32_t src = S::clear_abort();
            return (src & I2cAbort::client_flush) != 0u ? I2cClientEvent::flushed : I2cClientEvent::error;
        }
        if ((up & I2cInterrupt::rx_over) != 0u) {
            S::clear_pending(I2cInterrupt::rx_over);
            return I2cClientEvent::overrun;
        }
        if ((up & I2cInterrupt::gen_call) != 0u) {
            // GEN_CALL STANDS THROUGH THE ADDRESS'S ACKNOWLEDGE: a clear
            // while the bit stands does not hold, and the line re-enters
            // (traced on the RP2040 in the 8 us after the address at 100 kHz;
            // no suite re-runs it, every brio host refusing 0x00). Masked
            // from here to the general call's first data byte, so the call is
            // one event; a foreign host's call with no data byte leaves it
            // masked until this client's next received byte.
            S::clear_pending(I2cInterrupt::gen_call);
            S::interrupts(I2cInterrupt::gen_call, false);
            general_call_masked_ = true;
            return I2cClientEvent::general_call;
        }
        if ((up & I2cInterrupt::rd_req) != 0u) {
            host_reads_ = true;
            return I2cClientEvent::byte_wanted;
        }
        if ((up & I2cInterrupt::rx_full) != 0u) {
            host_reads_ = false;
            if (general_call_masked_) {
                general_call_masked_ = false;
                S::clear_pending(I2cInterrupt::gen_call);
                S::interrupts(I2cInterrupt::gen_call, true);
            }
            return I2cClientEvent::byte_received;
        }
        if ((up & I2cInterrupt::rx_done) != 0u) {
            S::clear_pending(I2cInterrupt::rx_done);
            return I2cClientEvent::nacked;
        }
        if ((up & I2cInterrupt::restart_det) != 0u) {
            S::clear_pending(I2cInterrupt::restart_det);
            return I2cClientEvent::restart;
        }
        if ((up & I2cInterrupt::stop_det) != 0u) {
            S::clear_pending(I2cInterrupt::stop_det);
            return I2cClientEvent::stop;
        }
        return I2cClientEvent::none;
    }

    /// The direction of the last event: true = the host reads, this
    /// side transmits.
    static bool host_reads() { return host_reads_; }

    static void release() {
        Chip::Interrupts::disable(S::irq());
        S::interrupts_only(0);
        (void)S::disable();
        SclPad::release();
        SdaPad::release();
        S::hold();
    }

private:
    static inline bool host_reads_ = false;
    /// GEN_CALL masked by service() between a general call's address and
    /// its first data byte.
    static inline bool general_call_masked_ = false;
};

// =============================================================================
// The block's own arithmetic, pinned at compile time
// =============================================================================

// At 125 MHz: the spike filter is 7 cycles (56 ns); standard mode's
// period is 1250 cycles, split 500 high (HCNT 486 + 14) and 750 low
// (LCNT 749 + 1); fast mode's 313 (125 + 188); fast-mode-plus's 125
// (50 + 75). Each produces its asked rate on an ideal wire.
static_assert(i2c_timing_for(125'000'000UL, I2cSpeed::standard_100k)->spklen == 7u);
static_assert(i2c_timing_for(125'000'000UL, I2cSpeed::standard_100k)->hcnt == 486u);
static_assert(i2c_timing_for(125'000'000UL, I2cSpeed::standard_100k)->lcnt == 749u);
static_assert(i2c_scl_hz(125'000'000UL, *i2c_timing_for(125'000'000UL, I2cSpeed::standard_100k)) == 100'000UL);
static_assert(i2c_timing_for(125'000'000UL, I2cSpeed::fast_400k)->hcnt == 111u);
static_assert(i2c_timing_for(125'000'000UL, I2cSpeed::fast_400k)->lcnt == 187u);
static_assert(i2c_scl_hz(125'000'000UL, *i2c_timing_for(125'000'000UL, I2cSpeed::fast_400k)) == 399'361UL);
static_assert(i2c_timing_for(125'000'000UL, I2cSpeed::fast_plus_1m)->hcnt == 36u);
static_assert(i2c_timing_for(125'000'000UL, I2cSpeed::fast_plus_1m)->lcnt == 74u);
static_assert(i2c_scl_hz(125'000'000UL, *i2c_timing_for(125'000'000UL, I2cSpeed::fast_plus_1m)) == 1'000'000UL);
// The hold: 300 ns + 1 = 39 cycles, 120 ns + 1 = 16 in fast-mode-plus.
static_assert(i2c_timing_for(125'000'000UL, I2cSpeed::standard_100k)->sda_tx_hold == 39u);
static_assert(i2c_timing_for(125'000'000UL, I2cSpeed::fast_plus_1m)->sda_tx_hold == 16u);
// The floors reproduced: at 12 MHz fast mode is the block's own minimum
// (low 16, high 14 cycles); at 2.7 MHz standard mode is (13, 14); a
// hertz below either is refused, and fast-mode-plus needs 32 MHz.
static_assert(i2c_timing_for(12'000'000UL, I2cSpeed::fast_400k)->lcnt == 15u);
static_assert(i2c_timing_for(12'000'000UL, I2cSpeed::fast_400k)->hcnt == 6u);
static_assert(i2c_timing_for(2'700'000UL, I2cSpeed::standard_100k)->lcnt == 12u);
static_assert(i2c_timing_for(2'700'000UL, I2cSpeed::standard_100k)->hcnt == 6u);
static_assert(!i2c_timing_for(11'000'000UL, I2cSpeed::fast_400k).has_value());
static_assert(!i2c_timing_for(2'000'000UL, I2cSpeed::standard_100k).has_value());
static_assert(!i2c_timing_for(31'000'000UL, I2cSpeed::fast_plus_1m).has_value());
static_assert(i2c_timing_for(32'000'000UL, I2cSpeed::fast_plus_1m).has_value());
static_assert(i2c_timing_for(48'000'000UL, I2cSpeed::fast_plus_1m).has_value());

static_assert(i2c_con_of({}) == (I2cControl::host_mode | I2cControl::client_disable |
                                 I2cControl::restart_enable | I2cControl::stop_det_if_addressed |
                                 I2cControl::tx_empty_late | I2cControl::hold_when_rx_full |
                                 (I2cControl::speed_standard << I2cControl::speed_lsb)));
static_assert(i2c_read_entry({.restart = true, .stop = true}) == 0x0700u && i2c_write_entry(0xA5, {.stop = true}) == 0x02A5u);
static_assert(i2c_status_of_abort(I2cAbort::addr_noack) == i2c_nack_addr &&
              i2c_status_of_abort(I2cAbort::data_noack) == i2c_nack_data &&
              i2c_status_of_abort(I2cAbort::arb_lost | I2cAbort::data_noack) == i2c_arb_lost &&
              i2c_status_of_abort(I2cAbort::user_abort) == i2c_bus_error);

} // namespace brio
