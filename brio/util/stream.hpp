/*
 * stream.hpp
 *
 * The requirements a byte transport meets so that the services above it
 * (print.hpp, line_reader.hpp, line_writer.hpp, proto/) can be written
 * once: what a sink
 * that accepts bytes and a source that yields them must provide. They
 * are C++ concepts, compiler-checked sets of requirements on a type, so
 * a transport is a type and not a virtual interface: it inherits from
 * nothing and costs nothing to pass around, and a service templated on
 * it is resolved and inlined when the program is compiled. A program
 * meets this header through the services, not directly: it writes
 * `print(serial, ...)` and names a transport of its family; a driver
 * author meets it when writing a transport.
 *
 * The smallest contract is two static functions with try semantics:
 * `write_byte(b)` returns false when the byte cannot be accepted yet,
 * `read_byte(b)` returns false when no byte is available. Neither waits.
 * Who calls which is the transport's rule, stated by every family the
 * same way and checked by nothing: the write and read verbs belong to
 * main context (setup, or an active object's dispatch), because each
 * ring behind them has one producer and one consumer and the transport's
 * interrupt handler is the other end of both.
 *
 * The run is the unit, the byte its degenerate case. A run is a
 * contiguous stretch of bytes. A transport that queues into a ring or a
 * FIFO moves a whole run for the price of one: the bytes are copied into
 * the free room it already owns, and the transmitter is nudged at most
 * twice a run (an interrupt armed, an engine pumped, a FIFO written),
 * where a byte at a time pays that nudge per byte. So a sink may also
 * offer `write_bulk(run)` (BulkSink below), and print.hpp hands it every
 * string and every formatted number whole; the source's mirror is the
 * run lent in place (SpanSource below), which is how LineReader drains a
 * receive ring. Both are optional: a sink with the byte verb alone (a
 * test capture, a simulated port) stays a sink, and every service falls
 * back to the byte for it. The rule and its measured cost per family are
 * docs/design/serial.md, "The run is the unit, the byte its degenerate
 * case".
 *
 * A writer that must never split what it writes asks two more things of
 * a sink: how much it would take now (RoomSink's tx_room()) and when the
 * transmitter has emptied it (EdgeSink's tx_drained(), the transmit
 * edge, the mirror of the receive edge a transport's isr() returns).
 * Every serial transport of every family is both.
 *
 * A PORT says more than "not yet" (PortSink below). Its write verbs
 * answer the port's state - open, full, or closed: never brought up,
 * taken down, or, on a USB serial port, not configured by a host - and
 * it states its drain bound, the time its transmit ring takes to empty
 * at its own pace, or that it has none because the other end decides
 * (a USB host fetches when it chooses). print.hpp never waits on a port
 * with no bound (docs/design/serial.md, "Output policy: whole or refused,
 * counted"). Its received runs carry the gap before them (RxRun), and
 * its interrupt body returns its edges (PortEdges) instead of leaving
 * them for the glue to read. The USB serial port of util/usb/cdc_port.hpp
 * is the one port today; every other transport keeps the try-semantics
 * shapes, which the concepts below accept beside it.
 *
 * Monostate transports (all-static classes such as Uart<n>, with no
 * per-instance data) are passed around as empty tag instances:
 * `constexpr Uart<2> serial;` costs nothing and lets call sites read
 * naturally: print(serial, ...).
 */

#pragma once

#include <stdint.h>
#include <concepts>
#include <optional>
#include <span>

namespace brio {

// ---- a port's answers -------------------------------------------------------

/// A port's state, as its write verbs and tx_state() answer it: `open`
/// takes bytes; `full` has no room now (try again as the transmitter
/// drains); `closed` takes nothing until the port is opened again (by the
/// program's bring-up, or on a USB serial port by its host): stop writing.
enum class PortState : uint8_t { open, full, closed };

/// What a port's write_bulk() took and why it stopped: `n` bytes, the
/// oldest of the run, and the state it found - `open` when the whole run
/// went, `full` when the room ran out, `closed` with nothing taken.
struct Taken {
    uint16_t n;
    PortState state;
};

/// A port's interrupt body's result, for the glue to post on: `rx` the
/// receive edge (bytes the reader has not been told of, or a gap),
/// `tx_drained` the transmit edge (the ring ran dry), `fault` the port
/// closed by a fault. Each is told once.
struct PortEdges {
    bool rx = false;
    bool tx_drained = false;
    bool fault = false;
};

/// A received run lent in place, and whether the stream it starts is not
/// the continuation of the run handed out before it (`after_gap`). An
/// empty run with `after_gap` says the stream jumped and nothing after
/// the jump has come yet.
struct RxRun {
    std::span<const uint8_t> bytes;
    bool after_gap = false;
};

/// What a print() onto a port wrote (util/print.hpp): the bytes the port
/// took, the bytes of the text it did not, and the state it stopped on.
struct PrintOutcome {
    uint32_t written = 0;
    uint32_t dropped = 0;
    PortState state = PortState::open;
};

// ---- a baud change -----------------------------------------------------------

/// What a serial transport's set_baud(hz, baud) answers (docs/design/
/// serial.md, "A baud change never waits"). It never waits, and it writes
/// nothing unless it answers `done`: `done`, the divisor for `baud` is
/// written; `busy`, a byte is still in the transmit ring, the FIFO or the
/// shift register (tx_idle() is false), so the change would cut a frame
/// meant for the old rate - ask again once the transmitter is idle - or,
/// on a port whose receiver the change empties, characters received still
/// wait there - ask again once the burst has ended (st/usart_v4.hpp);
/// `unreachable`, no divisor makes `baud` at this clock; `closed`, the
/// port is not running (never brought up, or released).
enum class BaudChange : uint8_t { done, busy, unreachable, closed };

/// The time the frames a transmitter still holds when its ring runs dry
/// take on the wire, in microseconds, rounded up: `frames` frames (the
/// transport's `tx_tail_frames`, its FIFO's depth, or one data register,
/// plus the shift register) of `frame_bits` bits each at `baud`. The
/// default of 13 bits is the longest frame any transport here sends (a
/// start bit, nine data bits, parity and two stop bits), so the answer
/// bounds the tail whatever the format. An owner that waits for a drain
/// before set_baud() takes the transmit edge (tx_drained()), arms one
/// time event for this long, then asks again; tx_idle() stays the
/// query. Pure arithmetic, any context, in 32 bits: exact while
/// frames * frame_bits stays under 4295 (255 frames of 13 bits is 3315).
constexpr uint32_t tx_tail_us(uint8_t frames, uint32_t baud, uint8_t frame_bits = 13) {
    const uint32_t bits = uint32_t{frames} * frame_bits;
    if (baud == 0u) {
        return 0u;
    }
    return (bits * 1'000'000u + baud - 1u) / baud;
}

namespace detail {
template <typename T, typename... U>
concept one_of = (std::same_as<T, U> || ...);
}  // namespace detail

/// A sink accepts bytes: write_byte() queues one byte and returns false,
/// writing nothing, when it cannot yet (the transmit ring is full) - or,
/// on a port (PortSink), answers the port's state, `open` when it took
/// the byte. It never waits; print.hpp's write_blocking() is the wait,
/// built on it, and makes none on a port without a drain bound.
template <typename S>
concept ByteSink = requires(uint8_t b) {
    { S::write_byte(b) } -> detail::one_of<bool, PortState>;
};

/// A sink that takes a run: write_bulk() queues as many of the bytes as
/// fit, oldest first, never waits, and returns how many it took, short
/// of the run's length when the room ran out and zero when there was
/// none (a port answers a Taken, the count with the state it found). The caller's buffer is copied and is free again when the call
/// returns. Where the transmitter starts on a byte, it is started on the
/// run's first byte and the rest queued behind it, with at most two
/// nudges a run: a transport whose interrupt drains a ring pushes the
/// first byte and nudges as write_byte() does, then copies the rest and
/// nudges again behind it, its handler having perhaps disarmed on the
/// ring that byte emptied; one that writes an idle FIFO directly writes
/// the run's head into it and arms once behind what it queued. Where it
/// starts on a block (an engine, a USB packet) the run is queued whole
/// and the transmitter nudged once behind it. A refused run does what a
/// refused write_byte() does on the same transport: whatever keeps a
/// caller that spins on the refusal from spinning on a transmitter
/// nobody drains, and nothing more. An empty run queues nothing, returns
/// zero and does the same: the refusal's nudge alone, which a writer
/// waiting for room hands the transport on every turn of its wait.
template <typename S>
concept BulkSink = ByteSink<S> && requires(std::span<const uint8_t> run) {
    { S::write_bulk(run) } -> detail::one_of<uint32_t, Taken>;
};

/// A port (the header): write_byte() answers the port's state, `open`
/// when it took the byte; write_bulk() answers what it took and why it
/// stopped (Taken); tx_state() answers the state without writing, from
/// any context; drain_bound() answers how many kernel ticks the whole
/// transmit ring takes to empty at the port's own pace, or nothing when
/// the other end decides the pace (a USB serial port, a UART waiting on
/// its peer's CTS) - and print() never waits on a port without one.
/// None of these waits.
template <typename S>
concept PortSink = BulkSink<S> && requires(uint8_t b, std::span<const uint8_t> run) {
    { S::write_byte(b) } -> std::same_as<PortState>;
    { S::write_bulk(run) } -> std::same_as<Taken>;
    { S::tx_state() } -> std::same_as<PortState>;
    { S::drain_bound() } -> std::same_as<std::optional<uint32_t>>;
};

/// A sink that tells its free room: tx_room() is the number of bytes
/// write_bulk() would take now without refusing any, the transmit ring's
/// capacity less what is queued in it (zero where the transport refuses
/// every write, a USB port its host has not configured). Main context,
/// the ring's producer side; it never waits and moves nothing, and the
/// answer can only grow behind the caller's back, as the transmitter
/// drains. Where the ring's consumer is an engine (a DMA block, a USB
/// packet) the engine releases a whole run at once, so the room grows in
/// steps of a run. A writer that queues a piece only where it fits whole
/// asks this first, and while the room is short hands write_bulk() an
/// empty run each turn (BulkSink): a spin on the room alone refuses
/// nothing, so a transport that repairs a stopped transmitter on its
/// refused-write path (samc21/sercom.hpp) would never be asked to.
template <typename S>
concept RoomSink = ByteSink<S> && requires {
    { S::tx_room() } -> std::same_as<uint32_t>;
};

/// A RoomSink that tells its transmit edge: tx_drained() answers true
/// once for each time the transmitter ran the transmit ring dry - the
/// moment tx_room() is the whole ring again - and false until the next
/// time. The edge is raised in the transport's own interrupt body, at the
/// place that finds the ring empty and disarms (an interrupt
/// transmitter's dry branch, an engine's completion that finds no next
/// run, a USB IN completion with nothing left to send; and a USB port
/// whose host configures it while its ring is empty, the moment its room
/// goes from none to the whole ring), and the read clears it. It is
/// meant for the program's interrupt glue, called right after the body
/// that may raise it, in the same vector, so the read and the raise
/// never race; each transport says which vector that is. An
/// edge follows every write that queued bytes into the ring, and only
/// those: a write the transmitter took whole straight into its FIFO
/// queued nothing and leaves the room as it found it. A spare edge is
/// possible (a run whose first byte the transmitter took before the rest
/// was queued), a missing one is not. tx_idle(), where a transport has
/// it, is a different fact: the wire idle, the shift register included.
template <typename S>
concept EdgeSink = RoomSink<S> && requires {
    { S::tx_drained() } -> std::same_as<bool>;
};

/// A source yields bytes: read_byte() copies the oldest pending byte
/// into `b` and returns true, or returns false when none is pending. It
/// never waits.
template <typename S>
concept ByteSource = requires(uint8_t &b) {
    { S::read_byte(b) } -> std::same_as<bool>;
};

/// A source that lends its received bytes in place: read_span() is the
/// contiguous run ready to be read (it never wraps; the rest of a
/// wrapped ring comes on the next call; a port hands it out as an RxRun,
/// with the gap before it, which run_bytes() unwraps) and consume(n) releases the
/// first n of it, oldest first, clamped to what is queued. These are the
/// consumer half of util/ring.hpp under the ring's own names, and the
/// ring's rules hold: consumer side only, and a run valid until the
/// consumer's next operation on the source. Where the producer is the
/// hardware (a HardwareRing behind the transport) the run is valid only
/// as long as the producer has not lapped it: consume() then answers
/// whether the run was still intact when released, and a reader that
/// acted on the run before releasing it (LineReader's lines) acts on
/// that answer. Over a plain Ring consume() answers nothing.
template <typename S>
concept SpanSource = requires(uint32_t n) {
    requires std::convertible_to<decltype(S::read_span()), std::span<const uint8_t>> ||
                 std::same_as<decltype(S::read_span()), RxRun>;
    S::consume(n);
};

/// The bytes of a run, as either shape of SpanSource hands it out.
constexpr std::span<const uint8_t> run_bytes(std::span<const uint8_t> run) { return run; }
constexpr std::span<const uint8_t> run_bytes(const RxRun& run) { return run.bytes; }

/// A SpanSource that reports the gaps in its stream: rx_skips() is an
/// epoch, a counter whose value means nothing and whose change means
/// that the stream the receive ring hands out jumped (bytes dropped on a
/// full ring, lost to a hardware overrun, discarded for a frame or
/// parity error, a lap the consumer missed). It is never cleared and
/// moves on those rare paths alone. A reader that carries state across
/// its runs compares it from one run to the next, because a run handed
/// out after a gap is the stream after it, which would otherwise read as
/// following on. Only its change is meaningful: its width bounds the
/// jumps between two compares (2^8 where a SkipRing counts its skips,
/// 2^32 where a vector counts too), and a reader that compares after
/// every look sees each one. Where the ring skips at the look that finds
/// the gap (util/ring.hpp's SkipRing and HardwareRing) the epoch moves
/// between the run before the gap and the run after it, never inside
/// one. A transport whose consume() answers bool (a HardwareRing behind
/// it, whose producer can lap a run while it is held) must be one of
/// these; line_reader.hpp refuses one that is not.
template <typename S>
concept SkippingSource = SpanSource<S> && requires {
    { S::rx_skips() } -> std::convertible_to<uint32_t>;
};

/// A full duplex transport is both a sink and a source.
template <typename S>
concept ByteTransport = ByteSink<S> && ByteSource<S>;

// ---- the one writer of a transport, checked in debug builds -----------------

/// Whether this build compiles brio's debug checks: true unless NDEBUG is
/// defined, the C convention. Every cross project's release configuration
/// defines NDEBUG, so a release image carries none of them; a debug build
/// and the host tests carry all of them. A check is written
/// `if constexpr (debug_checks)`, so a release build compiles nothing of it.
#if defined(NDEBUG)
inline constexpr bool debug_checks = false;
#else
inline constexpr bool debug_checks = true;
#endif

/// The claim a writer of a transport takes (util/line_writer.hpp's
/// LineWriter, whose init() claims its transport): from then on the
/// writer is the one caller of the transport's write verbs, and in a
/// debug build those verbs call `violated` when anything else writes -
/// the writer raises `writing` while it publishes. `violated` is the
/// writer's (a panic); a host test may replace it to record the call.
/// One instance per transport type; nothing of it is touched in a
/// release build.
template <typename Transport>
struct WriterClaim {
    static inline bool claimed = false;
    static inline bool writing = false;
    static inline void (*violated)() = nullptr;
};

/// The check a transport's write_byte() and write_bulk() make first: in a
/// debug build, a write to a claimed transport from anyone but its writer
/// calls the claim's `violated`; in a release build, nothing. Any context
/// the write verbs allow; never waits.
template <typename Transport>
[[gnu::always_inline]] inline void check_one_writer() {
    if constexpr (debug_checks) {
        if (WriterClaim<Transport>::claimed && !WriterClaim<Transport>::writing &&
            WriterClaim<Transport>::violated != nullptr) {
            WriterClaim<Transport>::violated();
        }
    }
}

} // namespace brio
