// pair_peer.hpp - which peer the far board of this board's two-board
// letters runs: the kind the bench protocols allocate (spi_link.hpp,
// twi_link.hpp and usart_link.hpp under avrxt/src/apps, Ident::version's
// high byte), read by this project's suites and peers to decide at compile
// time which legs the partner's silicon can serve and whose clocks their
// bounds are derived from. APP-LEVEL BENCH TOOLING, shared by the apps
// beside it.
//
// The fact is the board file's (`board::pair_peer_kind`, boards/<type>/
// board.hpp). The Nucleo-64s of this project have no board file, and the
// build puts none on their include path: their partner is the STM32F446RE
// the desk pairs them with (docs/stm32g0/README.md), kind 0x04 - the kind
// every two-board letter here was first written against, so on those
// boards nothing keyed on the partner moves.

#pragma once

#include <stdint.h>

#if __has_include("board.hpp")
#include "board.hpp"
#endif

namespace pairing {

#if __has_include("board.hpp")
inline constexpr uint8_t peer_kind = board::pair_peer_kind;
#else
inline constexpr uint8_t peer_kind = 0x04u;   ///< the STM32F446RE's peers
#endif

/// The partner is an STM32H5 board (kind 0x0A): the STM32H523CE, on the
/// breadboard beside the STM32G0B1CB.
inline constexpr bool h5 = peer_kind == 0x0Au;

}  // namespace pairing
