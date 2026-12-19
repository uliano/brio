/*
 * i2c_bus.hpp
 *
 * The I2C names of the shared bus arbiter: what a program names when
 * several active objects share one I2C bus. I2cBus is util/
 * bus_master.hpp's BusMaster, the reply is a BusDone, and the status
 * codes are the arbiter's two plus the wire-level outcomes an I2C host
 * can observe: a NACK (no acknowledge) on the address (no device answered:
 * the probe result an address scanner reads), a NACK on a data byte (the
 * device would not take it, or had finished early), arbitration lost
 * against another host, and a bus error (any other fault that ends the
 * tenure; which faults do differs by host, docs/design/i2c-bus.md, "What a
 * host does on the wire"); and the two a host answers before any of that,
 * from start() with nothing on the wire: a line held low, and a bus another
 * owner holds. The host (each target's I2cHost) reports them
 * through TransferDone{status}; the arbiter forwards them untouched. A program
 * names one arbiter per bus over the family's I2cHost and posts the
 * host's Request to it with a reply channel inside (kernel/post.hpp's
 * reply_to):
 *
 *     using Host = brio::I2cHost<1, host_pins>;   // the family's host (stm32g0/i2c.hpp's spelling)
 *     using Bus = brio::I2cBus<Host, P>;
 *     brio::post<Bus>(Host::Request{..., .reply = brio::reply_to<MyAo, brio::I2cDone>()});
 *
 * Arbitration, the pending FIFO, replies and who owns the request's
 * buffers until when are documented once, in bus_master.hpp; the stack
 * and its realizations per family are docs/design/i2c-bus.md.
 *
 * The I2C transaction shape lives in the host's Request (each
 * target's I2cHost): {addr, tx span, rx span} in one bus tenure (one
 * START to its STOP, the bus held for one request): a write, a read,
 * or a write then a read with a repeated START (the register-access
 * idiom), and the empty request as an address probe. Same rule as SPI:
 * the request is the complete script of one tenure, so nothing another
 * requester could interleave into is left to the caller.
 */

#pragma once

#include <stdint.h>
#include <type_traits>

#include "kernel/platform.hpp"
#include "util/bus_master.hpp"

namespace brio {

using I2cDone = BusDone;

inline constexpr uint8_t i2c_ok = bus_ok;
inline constexpr uint8_t i2c_rejected = bus_rejected;
inline constexpr uint8_t i2c_nack_addr = bus_engine_status + 0;  ///< no ACK on the address
inline constexpr uint8_t i2c_nack_data = bus_engine_status + 1;  ///< no ACK on a written byte
inline constexpr uint8_t i2c_arb_lost = bus_engine_status + 2;   ///< lost to another host
inline constexpr uint8_t i2c_bus_error = bus_engine_status + 3;  ///< any other fault that ends the tenure (the bus error above)
/// The tenure never answered inside the arbiter's per-bus timeout: the
/// host was recover()ed, and the wire is now the application's to
/// judge (unstick(), re-probe: the recovery ladder). On a host whose start()
/// has a bound on the last STOP, also that bound running out, with nothing of
/// the request on the wire and no recover(). Otherwise the arbiter's code,
/// not the host's: no silicon time-out staged here sees a held SDA, and of
/// those staged only the SAM C21's, armed, bound a client's hold of SCL (the
/// measurements are in docs/design/i2c-bus.md, "The per-bus timeout").
inline constexpr uint8_t i2c_timeout = bus_timeout;

// bus_engine_status + 4 is `i2c_dma_fault`, defined by every stratum whose
// host has DMA engine slots and by none that has not.

/// The wire was not free for a START: a line read low on a bus the
/// peripheral reads free. Every host's start() reads both pads (their input
/// registers, the pads left in their peripheral function) before it writes
/// the START, and answers this at once, nothing on the wire and no tenure
/// begun, where a START written into the held line would begin a tenure
/// that only the arbiter's timeout could end. A line low is held by
/// something no START can move: a client holding SDA after a cut tenure, a
/// clock still held after a recover(), a short. Nothing was recover()ed and
/// nothing needs to be; freeing the wire is the application's (the host's
/// unstick(), a power cycle of the client), and the next request after it
/// starts as any other. One limit: a foreign controller's tenure whose clock
/// stands still longer than a host's watch (100 us, twenty half bits of
/// standard mode: a client stretching past it, a controller slower than
/// 5 kHz) reads as held, so on a bus shared with another controller the
/// program retries after a while before it spends unstick(), which would
/// clock into that tenure. A host whose peripheral raises its own busy state on
/// a low line answers i2c_bus_busy for it instead (docs/design/i2c-bus.md,
/// "A wire that is not free").
inline constexpr uint8_t i2c_line_held = bus_engine_status + 5;
/// The bus is another owner's: the peripheral reads it busy (a START seen
/// on the wire and no STOP since) between this host's tenures. start()
/// answers this at once, nothing written, where a START written would wait
/// in the silicon for a bus that may never go free. Another host's tenure
/// ends by itself and the request may simply be posted again; a bus busy
/// for longer than a tenure is a held line the peripheral took for a START,
/// and the ladder of i2c_line_held applies. Which hosts can tell the two
/// apart is docs/design/i2c-bus.md's ("A wire that is not free").
inline constexpr uint8_t i2c_bus_busy = bus_engine_status + 6;

/// What a host's unstick() answers beside the pulse count (0 to 9: the
/// clocks a client holding SDA took to let it go, 0 for a wire that was
/// never stuck). The clock is read first, both pads released and half a
/// standard-mode bit let pass for the pull-up, and again after each
/// pulse's release and before the STOP's SDA rise: SCL low at any of them
/// is held by something no pulse of ours can move - a client stretching, a
/// short, a host mid-tenure - and the answer is i2c_unstick_clock_held,
/// the pulses stopped, no STOP made, and the bus not declared idle. SDA still low after nine pulses and a
/// STOP is i2c_unstick_short: something that does not count clocks.
inline constexpr uint8_t i2c_unstick_clock_held = 0xFE;
inline constexpr uint8_t i2c_unstick_short = 0xFF;
/// The unstick could not time its half bits: a host whose half bit is a
/// microsecond wait that can be refused (the core counter's wait of the
/// STM32F4, STM32G0, STM32H5, CH32V00x, CH32V203, CH32V303 and CH32X035
/// hosts: the counter not running, or the core's rate not settled - a
/// switch in progress, a deep sleep's wake before the clock's restore())
/// answers this rather than clock pulses of no length. Judged
/// before anything moves, the pads are left as they were: the case a
/// program meets (the ticker not yet started, or the call made inside a
/// switch or a deep sleep's wake window). Once the pulses began no half bit
/// is refused in a program whose counter keeps running: whatever moves the
/// rate under them runs to its end before this context resumes, so the rate
/// is settled again, and five microseconds lie inside one tick at every rate
/// of these families. Were one refused, the pulses would stop, both pads
/// released and handed back to the peripheral, no STOP made. The wire is as
/// unknown as before the call, and the program asks again once the wait can
/// be served.
inline constexpr uint8_t i2c_unstick_untimed = 0xFD;

/// The 7-bit addresses a Request may name: 0x08 to 0x77, the range the
/// I2C specification leaves to devices (NXP UM10204 3.1.12). The sixteen
/// outside it are reserved: 0x00 is the general call and, with the read
/// bit, the START byte; 0x01 is CBUS, 0x02 other bus formats, 0x03 a future
/// purpose and 0x04 to 0x07 the Hs-mode codes; 0x78 to 0x7B are the first byte of a 10-bit address, and
/// 0x7C to 0x7F the device ID and a future purpose. Every host's start()
/// asks this one function and answers an address outside the range
/// i2c_rejected at once, nothing on the wire - the path a speed the
/// clock cannot produce already takes. The reason is the wire, not
/// tidiness: the STM32F1's event machine, which several families carry,
/// sends an address of 0x78 to 0x7B as a 10-bit header, so the same
/// Request would mean two different things on two blocks. The general
/// call is refused with the rest until it is a feature of its own, and
/// 10-bit addressing is not offered by any host.
inline constexpr uint8_t i2c_address_first = 0x08;
inline constexpr uint8_t i2c_address_last = 0x77;

/// Is `addr` a 7-bit address a Request may name (i2c_address_first to
/// i2c_address_last)? One subtraction and one unsigned compare.
constexpr bool i2c_address_in_range(uint8_t addr) {
    return static_cast<uint8_t>(addr - i2c_address_first) <=
           static_cast<uint8_t>(i2c_address_last - i2c_address_first);
}

/// The SCL rate, in hertz, that a host's speed enumerator names - read by
/// its spelling, since every host spells its own enum: `standard_100k` is
/// 100 kHz, `fast_400k` 400 kHz and `fast_plus_1m` 1 MHz, whatever enum
/// type carries them (a family's I2cSpeed, the STM32F4's FmpI2cSpeed, the
/// host simulator's). A value of an enum that spells none of the three
/// answers 0, which a caller comparing against a part's ceiling reads as
/// unknown. Most families' headers keep an i2c_speed_hz() of their own enum,
/// and the AVR's and the FMPI2C's do not: this one is for code that names no
/// family, a device driver judging its speed at compile time
/// (devices/eeprom24.hpp).
template <typename Speed>
    requires std::is_enum_v<Speed>
constexpr uint32_t i2c_spelled_hz(Speed s) {
    if constexpr (requires { Speed::standard_100k; }) {
        if (s == Speed::standard_100k) {
            return 100'000u;
        }
    }
    if constexpr (requires { Speed::fast_400k; }) {
        if (s == Speed::fast_400k) {
            return 400'000u;
        }
    }
    if constexpr (requires { Speed::fast_plus_1m; }) {
        if (s == Speed::fast_plus_1m) {
            return 1'000'000u;
        }
    }
    return 0u;
}

/// Which mechanism moves a request's data bytes, named by the program in
/// the Request's `engine` field on a host that takes it. The address, the
/// repeated START and the end of a tenure are the host's interrupt in
/// every case; only the data halves - the bytes written, the bytes read -
/// move one way or the other:
///
///   interrupt  the default, what a Request that does not name the field
///              gets: the host's interrupt, one entry per byte or per FIFO
///              level, at any length
///   dma        the DMA channels bound to the host (its engines) carry
///              every half they can, at any length; a half they cannot
///              carry (the host's header names which) stays on the
///              interrupt and the request completes, not refused: the
///              interrupt path is asynchronous too, so the fallback costs
///              core cycles and changes nothing of the request's shape
///              (an SPI host refuses instead, its fallback being a loop
///              that would hold the arbiter's dispatch)
///
/// The host never chooses. A wrong choice costs core cycles, a sleep, or
/// wire time when the interrupt stretches the clock, and in one case
/// correctness: a half in a memory no DMA master reaches should end
/// i2c_dma_fault under `dma` where `interrupt` would succeed
/// (docs/design/i2c-bus.md). The length from which `dma` costs the core less
/// is in each family's document. A host with no engines bound (its
/// `has_dma` is false) answers `dma` i2c_rejected from start(), nothing
/// armed and nothing on the wire, as it answers an address outside the
/// range. A host that does not carry the field has no such member,
/// and a Request that names it does not compile there.
enum class I2cEngine : uint8_t {
    interrupt = 0,
    dma = 1,
};

/// A host on a wire it shares with another host - a controller of its own
/// that may put a START on it - as the program declares it:
///
///     using I2cHw = brio::OnSharedWire<brio::I2cHost<0>>;   // the family's host
///     using I2c = brio::I2cBus<I2cHw, P, 4, brio::BusPassThrough, brio::ticks_from_ms<P>(50)>;
///
/// It is the host itself (every verb, the Request, the interrupt body are
/// the host's, inherited), with one fact added: what such a wire asks of the
/// arbiter. Every host's start() reads the wire and answers a busy one at
/// once ("A wire that is not free", docs/design/i2c-bus.md), but a foreign
/// START taken in the instants between that read and the START this host
/// writes leaves the request in flight behind a tenure that is not this
/// host's; on a peripheral that holds a START until the bus goes free, or
/// that can lose it without an interrupt, only the arbiter's timeout ends
/// it when that tenure never does. Each host says whether it is such a
/// peripheral (`shared_wire_needs_timeout`, from its chapter), and where it
/// is, an I2cBus over OnSharedWire<Host> with timeout_ticks = 0 does not
/// compile (util/bus_master.hpp's bus_needs_timeout()). A host on a wire it
/// alone controls is named plainly and pays nothing. A DynamicClock lists
/// the plain host type, whose init() is the one that runs.
template <typename Host>
struct OnSharedWire : Host {
    static_assert(requires { Host::shared_wire_needs_timeout; },
                  "this host does not state what a wire shared with another host asks of the "
                  "arbiter (shared_wire_needs_timeout)");
    OnSharedWire() = delete;
    static constexpr bool needs_timeout = Host::shared_wire_needs_timeout;
};

/// The arbiter under I2C's name. `pending_depth` is how many requests
/// may wait while one is in flight (a further one is answered
/// i2c_rejected at once). `timeout_ticks` is per bus and in kernel ticks
/// (one wedged client starves every other device of the wire) and must
/// sit above legal clock stretching, which is flow control, not a
/// fault: a whole worst-case tenure at the slowest device on the bus,
/// not a byte; 0 for no timeout at all. ticks_from_ms<P>()
/// (kernel/time.hpp) converts.
template <typename Bus, Platform P, uint8_t pending_depth = 4,
          typename Policy = BusPassThrough, uint32_t timeout_ticks = 0>
using I2cBus = BusMaster<Bus, P, pending_depth, Policy, timeout_ticks>;

} // namespace brio
