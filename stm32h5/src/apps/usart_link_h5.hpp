// usart_link_h5.hpp - what the STM32H5's serial suite asks of the STM32H5
// usart_peer beyond usart_link.hpp (avrxt/src/apps/usart_link.hpp, the
// protocol of every family's USART suites, whose frames, ack-before-act,
// bounds and dark discipline this file keeps). APP-LEVEL BENCH TOOLING:
// pure encoding, no register, shared by the two apps beside it.
//
// Two additions, both riding usart_link's own Params:
//
//  - pattern_numbered, a `pattern` for send and blast: a stream whose every
//    byte says where it stands. Frame i carries one half of a 15-bit pair
//    number k = i / 2: the even frame 0x80 | (k >> 7), the odd one k & 0x7F.
//    The top bit tells the half, so two consecutive bytes - a high half and
//    the low half after it - place a run in the stream wherever it starts,
//    and a stream of at most 65536 frames repeats no pair: a loss of any
//    length shows as a jump, where usart_link's counting pattern hides a
//    loss of 256 bytes (and every power-of-two ring lapped whole) behind a
//    sequence that still counts. A repeated blast runs the numbering on
//    across its repeats as every pattern does.
//  - brk's `aux8`: sixteenths of a bit added to `count` bit times, so a
//    break can be placed between the two detection lengths of LIN (10 and
//    11 bits, RM0481 56.5.12) with a margin a sixteenth-bit sampler sees.
//
// What the peer refuses (report_cfg_failed, nothing run) is in its own
// header.

#pragma once

#include <stdint.h>

#include "../../../avrxt/src/apps/usart_link.hpp"

namespace link_h5 {

/// THE PEER'S TIMING AFTER ITS ACK, the one both ends build on. The peer
/// takes up the commanded link as soon as its ack is off the wire, then:
///  - opens a RECEIVE window (echo, sink, calibrate) window_lead_ms later,
///    flushing what the DUT's own reconfiguration left on the line - the
///    DUT waits link::settle_ms, takes up its end and sends no earlier
///    than dut_send_after_ms after its link is up;
///  - starts its own TRAFFIC (send, blast, brk) traffic_lead_ms later, so
///    a DUT that waited link::settle_ms and then spent up to two frames at
///    9600 (2.1 ms, its link brought up with the pads off it) is listening
///    first, a millisecond and more to spare.
inline constexpr uint16_t window_lead_ms = link::settle_ms + 2u;
inline constexpr uint16_t traffic_lead_ms = link::settle_ms + 4u;
inline constexpr uint16_t dut_send_after_ms = 6u;
static_assert(link::settle_ms + dut_send_after_ms > window_lead_ms + 1u,
              "the DUT's first frame comes a millisecond after the peer's window opens");

/// The numbered stream's `pattern` code: outside usart_link's three, which
/// only this peer serves.
inline constexpr uint8_t pattern_numbered = 0x80;

/// The longest numbered stream whose every pair is unique.
inline constexpr uint32_t numbered_frames_most = 65536u;

/// Frame i of the numbered stream.
constexpr uint8_t numbered_value(uint32_t i) {
    const uint32_t k = (i >> 1) & 0x7FFFu;
    return (i & 1u) == 0u ? static_cast<uint8_t>(0x80u | (k >> 7)) : static_cast<uint8_t>(k & 0x7Fu);
}
static_assert(numbered_value(0) == 0x80u && numbered_value(1) == 0x00u && numbered_value(256) == 0x81u &&
                  numbered_value(257) == 0x00u && numbered_value(65535) == 0x7Fu,
              "the numbered stream: a high half with its top bit, the low half after it");

/// A consumer of the numbered stream: it follows the stream byte by byte,
/// counts the bytes that are not where the stream says, and after a
/// resync() - a gap its transport reported - places the stream again from
/// the first high half followed by its low half. `last` is the index of the
/// last byte placed.
class NumberedFollower {
public:
    /// Feed one byte; false when it is not the stream's next.
    constexpr bool feed(uint8_t b) {
        if (placed_) {
            if (b == numbered_value(next_)) {
                last_ = next_;
                ++next_;
                ++delivered_;
                return true;
            }
            ++wrong_;
            placed_ = false;   // a wrong byte: place the stream again
            hi_ = false;
            return false;
        }
        if ((b & 0x80u) != 0u) {
            hi_ = true;
            hi_byte_ = b;
            ++unplaced_;
            return true;
        }
        if (hi_) {
            const uint32_t k = (static_cast<uint32_t>(hi_byte_ & 0x7Fu) << 7) | b;
            last_ = 2u * k + 1u;
            next_ = last_ + 1u;
            placed_ = true;
            hi_ = false;
            delivered_ += 2u;    // the high half and this one
            unplaced_ -= 1u;     // the high half counted unplaced, now placed
            return true;
        }
        ++unplaced_;
        return true;
    }

    /// The transport reported a gap: the next byte may be anywhere later.
    constexpr void resync() {
        placed_ = false;
        hi_ = false;
    }

    /// A byte the stream should carry next, from a stream known to start at
    /// frame 0 (the first byte of a whole stream is placed without a pair).
    constexpr void start_at_zero() {
        placed_ = true;
        next_ = 0;
        hi_ = false;
    }

    constexpr bool placed() const { return placed_; }
    constexpr uint32_t next() const { return next_; }
    constexpr uint32_t last() const { return last_; }
    constexpr uint32_t delivered() const { return delivered_; }
    constexpr uint32_t wrong() const { return wrong_; }
    constexpr uint32_t unplaced() const { return unplaced_; }

private:
    bool placed_ = false;
    bool hi_ = false;
    uint8_t hi_byte_ = 0;
    uint32_t next_ = 0;
    uint32_t last_ = 0;
    uint32_t delivered_ = 0;
    uint32_t wrong_ = 0;
    uint32_t unplaced_ = 0;
};

/// The follower places a stream after a jump and counts what it delivered.
constexpr bool follower_places_after_a_jump() {
    NumberedFollower f;
    f.start_at_zero();
    for (uint32_t i = 0; i < 10u; ++i) {
        if (!f.feed(numbered_value(i))) return false;
    }
    f.resync();
    for (uint32_t i = 1001; i < 1010u; ++i) {   // starts on a low half: one byte unplaced
        if (!f.feed(numbered_value(i))) return false;
    }
    return f.placed() && f.last() == 1009u && f.delivered() == 18u && f.unplaced() == 1u && f.wrong() == 0u;
}
static_assert(follower_places_after_a_jump(), "the follower: ten placed, a jump, eight placed after one unplaced");

}  // namespace link_h5
