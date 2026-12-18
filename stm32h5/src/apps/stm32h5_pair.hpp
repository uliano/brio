// stm32h5_pair.hpp - the desk pair as the board chooses it, the STM32H5
// end: which peer the far board of this board's two-board letters runs,
// and the pull-ups on the pair's I2C bus. Read by this project's suites and
// peers to decide at compile time which legs the partner's silicon can
// serve and whose clocks their bounds are derived from, and to derive the
// I2C bus's figures from one number. App-level bench tooling, shared by the
// apps beside it; nothing in brio knows it exists. Constants only: no
// function here forms code.
//
// THE PLAN IS THE BOARD'S, keyed on the board type the build is for
// (board::type, from the board file board.hpp):
//
// - THE WEACT STM32H523CE, `h523ce`: its partner is the STM32G0B1CB on the
//   breadboard beside it, running the STM32G0 peers, kind 0x03.
// - THE WEACT STM32H562RG AND STM32H562VG, `h562rg` and `h562vg`: each is
//   the other's partner, running this family's peers, kind 0x0A.
//
// The kinds are those the bench protocols allocate (spi_link.hpp,
// twi_link.hpp and usart_link.hpp under avrxt/src/apps, Ident::version's
// high byte). On every plan the I2C bus leaves this board on PB6 (SCL)
// and PB7 (SDA) - for the STM32G0B1CB's PB8 and PB9 - and is pulled up to
// one board's 3.3 V by resistors on the bus, on neither board.

#pragma once

#include <stdint.h>

#include "board.hpp"

namespace stm32h5pair {

static_assert(board::is("h523ce") || board::is("h562rg") || board::is("h562vg"),
              "stm32h5_pair.hpp: no pair plan for this board - the plans are the WeAct STM32H523CE's, "
              "STM32H562RG's and STM32H562VG's");

/// The far board's peer, by its protocol kind: 0x03 the STM32G0 peers,
/// 0x0A this family's.
inline constexpr uint8_t peer_kind = board::is("h523ce") ? 0x03u : 0x0Au;

/// The pull-up on each line of the pair's I2C bus, in ohms: the value the
/// I2C and power suites and `twi_peer` derive their bus figures from.
inline constexpr uint32_t i2c_pullup_ohm = 1'500u;

}  // namespace stm32h5pair
