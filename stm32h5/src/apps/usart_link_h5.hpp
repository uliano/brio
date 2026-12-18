// usart_link_h5.hpp - the timing the STM32H5's serial suite and the
// STM32H5 usart_peer build on beyond usart_link.hpp (avrxt/src/apps/
// usart_link.hpp, the protocol of every family's USART suites, whose
// frames, ack-before-act, bounds and dark discipline this file keeps).
// APP-LEVEL BENCH TOOLING: pure encoding, no register, shared by the two
// apps beside it.
//
// The numbered stream (pattern_numbered, its values and its follower) and
// brk's sixteenths of a bit (aux8) are usart_link.hpp's, which every
// family's peer may serve; the names below are theirs, kept here for the
// suite that spoke them first.
//
// What the peer refuses (report_cfg_failed, nothing run) is in its own
// header.

#pragma once

#include <stdint.h>

#include "../../../avrxt/src/apps/usart_link.hpp"

namespace link_h5 {

/// THE PEER'S LEADS AFTER ITS ACK are the protocol's (usart_link.hpp's
/// window_lead_ms and traffic_lead_ms, which every peer keeps); this
/// STM32H5 peer keeps them exactly, on its cycle counter. The DUT here
/// waits link::settle_ms, takes up its end and sends no earlier than
/// dut_send_after_ms after its link is up.
inline constexpr uint16_t window_lead_ms = link::window_lead_ms;
inline constexpr uint16_t traffic_lead_ms = link::traffic_lead_ms;
inline constexpr uint16_t dut_send_after_ms = 6u;
static_assert(link::settle_ms + dut_send_after_ms > window_lead_ms + 1u,
              "the DUT's first frame comes a millisecond after the peer's window opens");

/// The numbered stream (usart_link.hpp).
inline constexpr uint8_t pattern_numbered = link::pattern_numbered;
inline constexpr uint32_t numbered_frames_most = link::numbered_frames_most;
using link::numbered_value;
using link::NumberedFollower;

}  // namespace link_h5
