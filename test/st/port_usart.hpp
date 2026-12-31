/*
 * port_usart.hpp
 *
 * The requester of the DMA's suites on a board (the Port of
 * test/st/bdma_v1_suite.hpp): a USART in single-wire mode, whose receiver is
 * joined to its transmitter inside the chip (RM0444 33.5.15), its FIFO off, so
 * that each of its two requests is one flag, TXE or RXNE. The one pad it takes
 * is driven push-pull, a pull-up holding it high between two blocks, and must
 * reach nothing.
 *
 *     using Port = brio::UsartPort<brio::Usart<1>, brio::Pin<'B', 6>, brio::PinFunction::af0>;
 *
 * The family's usart.hpp and pin.hpp come first: they give the names used here.
 * The USART's kernel clock is its reset value, PCLK, which both families' desks
 * leave at the core's clock, so a bit counted in the desk's cycles is BRR.
 */

#pragma once

#include <stdint.h>

namespace brio {

template <typename U, typename Pad, PinFunction function>
struct UsartPort {
    /// Twice the least BRR takes (16): a pad and a pull, and no clean edge.
    static constexpr uint32_t shortest_bit = 32;
    /// RDR and TDR are 32-bit registers, their bits above the ninth reserved.
    static constexpr uint8_t register_bytes = 4;

    static bool open(uint32_t bit) {
        U::bus_clock(true);
        U::reset();
        Pad::function(function, {.pull = PinPull::up, .speed = PinSpeed::high});
        const bool ok = bit <= 0xFFFFu && U::configure(UartFormat{}, static_cast<uint16_t>(bit)) && U::half_duplex(true);
        U::enable(true);
        return ok;
    }
    static void close() {
        U::bus_clock(true);
        U::reset();
        U::bus_clock(false);
        Pad::release();
    }
    static volatile void* tx() { return U::tx_data_address(); }
    static volatile void* rx() { return U::rx_data_address(); }
    static constexpr uint8_t tx_request() { return U::dma_tx_request(); }
    static constexpr uint8_t rx_request() { return U::dma_rx_request(); }
    static void ask_tx(bool on) { U::dma_transmit(on); }
    static void ask_rx(bool on) { U::dma_receive(on); }
    static bool sent() { return U::flag(UsartFlag::tc); }
    static bool overrun() { return U::flag(UsartFlag::ore); }
    static void drain() {
        (void)U::read_data();
        U::clear_flags(UsartClear::ore | UsartClear::fe | UsartClear::ne);
    }
};

} // namespace brio
