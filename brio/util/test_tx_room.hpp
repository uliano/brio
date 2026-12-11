/*
 * test_tx_room.hpp
 *
 * The letter every family's serial suite runs on two promises of a
 * transmit transport and one of its platform, written once: tx_room()
 * (util/stream.hpp's RoomSink: the bytes write_bulk() would take now),
 * tx_drained() (its EdgeSink: the transmit ring run dry since the last
 * true, told once) and the platform's in_handler() (kernel/platform.hpp's
 * optional member: whether the caller runs in an interrupt handler).
 * A suite (a `test_<target>_<subject>` app, util/testbench.hpp) brings a
 * transport whose transmitter it can hear back - a loop-back on its own
 * pad - its platform's guard, and a wait of its own family built on
 * util/test_wait.hpp; the verdicts and the reasons their figures are
 * exact are here.
 *
 * The room leg. A run shorter than the transmit ring is written with
 * interrupts MASKED, so no consumer of the ring can run between the write
 * and the look that follows: the transmitter's vector is held off, and a
 * transmit engine's block releases its bytes from the ring only in its
 * completion handler, held off too. So the room read under the mask is
 * exact - the capacity less the run, no bound to derive - and so is the
 * edge (none while masked). Then the wire runs; the run is waited for on
 * tx_idle() and read back on the loop, by content, and the room after it
 * is the capacity again, the edge told once and then not again.
 *
 * The handler probe. InHandlerProbe's ask() is called from a vector's
 * glue, after the driver's body; the letter reads what it answered there
 * and asks again itself in its body and under the guard: true, false,
 * false. A critical section is not a handler - the reason in_handler()
 * reads the core's handler state, not the interrupt mask.
 *
 * Who calls what: tx_room_leg() runs in a letter, main context, with
 * interrupts enabled (the transport's vectors move the bytes) and masks
 * them only around the write and its two looks - a run of copy_part-sized
 * copies and two loads. InHandlerProbe::ask() runs in a handler; its
 * answer is one byte, written there and read by the letter.
 */

#pragma once

#include <cstdint>
#include <span>

namespace brio {

/// What one room leg read (the header's opening).
struct TxRoomLeg {
    uint32_t idle_room = 0;   ///< tx_room() on the idle port
    bool edge_before = true;  ///< tx_drained() before the write
    uint32_t taken = 0;       ///< what write_bulk() took, masked
    uint32_t held_room = 0;   ///< tx_room() right after it, masked
    bool edge_held = true;    ///< tx_drained() then, masked
    bool idle = false;        ///< tx_idle() within the suite's wait
    uint32_t after_room = 0;  ///< tx_room() after the wire time
    bool edge_first = false;  ///< tx_drained() then
    bool edge_second = true;  ///< and read again
    uint32_t back = 0;        ///< bytes the loop heard back, within the wait
    bool in_order = false;    ///< every one the byte written in its place
};

/// One room leg over `Port`, already up on its loop, its transmit ring
/// empty and its receive ring drained: `run` (shorter than the ring's
/// capacity) written under a `Guard` (the platform's CriticalSection),
/// then `wait(done)` - the suite's bounded wait of util/test_wait.hpp,
/// true when done() came true within it - for the wire to go idle and
/// for the run to come back. Main context, interrupts enabled.
template <typename Port, typename Guard, typename Wait>
TxRoomLeg tx_room_leg(std::span<const uint8_t> run, Wait&& wait) {
    TxRoomLeg l;
    l.idle_room = Port::tx_room();
    l.edge_before = Port::tx_drained();
    {
        Guard cs;
        l.taken = Port::write_bulk(run);
        l.held_room = Port::tx_room();
        l.edge_held = Port::tx_drained();
    }
    l.idle = wait([] { return Port::tx_idle(); });
    l.after_room = Port::tx_room();
    l.edge_first = Port::tx_drained();
    l.edge_second = Port::tx_drained();
    // The loop hears each frame at its stop bit, before the transmitter
    // calls the line idle: what is missing here is lost, not late - the
    // same wait bounds the reading all the same.
    uint32_t back = 0;
    bool in_order = true;
    (void)wait([&run, &back, &in_order] {
        uint8_t b = 0;
        while (back < run.size() && Port::read_byte(b)) {
            if (b != run[back]) {
                in_order = false;
            }
            ++back;
        }
        return back >= run.size();
    });
    l.back = back;
    l.in_order = in_order;
    return l;
}

/// The room leg's verdict: every figure exact (the header's opening).
constexpr bool tx_room_leg_ok(const TxRoomLeg& l, uint32_t capacity, uint32_t run) {
    return l.idle_room == capacity && !l.edge_before && l.taken == run && l.held_room == capacity - run &&
           !l.edge_held && l.idle && l.after_room == capacity && l.edge_first && !l.edge_second &&
           l.back == run && l.in_order;
}

/// Whether `P::in_handler()` answered true in a handler (the header's
/// opening). One instance per suite; ask() from the vector's glue.
template <typename P>
struct InHandlerProbe {
    /// 0 unasked, 1 false, 2 true.
    static inline volatile uint8_t said = 0;
    /// In a handler, after the driver's body: one store.
    [[gnu::always_inline]] static void ask() { said = P::in_handler() ? 2u : 1u; }
    static void reset() { said = 0; }
};

}  // namespace brio
