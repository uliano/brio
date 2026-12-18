// stm32g0_pair.hpp - the desk pair as the board chooses it, the STM32G0
// end: which peer the far board of this board's two-board letters runs,
// by the kind the bench protocols allocate (spi_link.hpp, twi_link.hpp and
// usart_link.hpp under avrxt/src/apps, Ident::version's high byte), read by
// this project's suites and peers to decide at compile time which legs the
// partner's silicon can serve and whose clocks their bounds are derived
// from. App-level bench tooling, shared by the apps beside it; nothing in
// brio knows it exists. Constants only: no function here forms code.
//
// THE PLAN IS THE BOARD'S, keyed on the board type the build is for
// (board::type, from the board file board.hpp):
//
// - THE WEACT STM32G0B1CB, `g0b1cb`: its partner is the STM32H523CE on the
//   breadboard beside it, running the STM32H5 peer, kind 0x0A.
// - THE NUCLEO-64 AND NUCLEO-32 BOARDS of this project have no board file,
//   and the build puts none on their include path: their partner is the
//   STM32F446RE the desk pairs them with (docs/stm32g0/README.md), kind
//   0x04 - the kind every two-board letter here was first written against,
//   so on those boards nothing keyed on the partner moves.

#pragma once

#include <stdint.h>

#if __has_include("board.hpp")
#include "board.hpp"
#endif

namespace stm32g0pair {

#if __has_include("board.hpp")
static_assert(board::is("g0b1cb"), "stm32g0_pair.hpp: no pair plan for this board - the plan is the WeAct "
                                   "STM32G0B1CB's");
inline constexpr uint8_t peer_kind = 0x0Au;   ///< the STM32H523CE's peers
#else
inline constexpr uint8_t peer_kind = 0x04u;   ///< the STM32F446RE's peers
#endif

/// The partner is an STM32H5 board (kind 0x0A): the STM32H523CE, on the
/// breadboard beside the STM32G0B1CB.
inline constexpr bool h5 = peer_kind == 0x0Au;

}  // namespace stm32g0pair
