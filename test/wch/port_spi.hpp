/*
 * port_spi.hpp
 *
 * The requester of the DMA's suites on a CH32 (the Port of
 * test/st/bdma_v1_suite.hpp): SPI1 as a host, 8-bit frames, its MOSI wired
 * to its MISO, so that every frame it sends comes back on its receiver. Its
 * two requests are TXE and RXNE, wired to channels 3 and 2 of the first
 * controller. A USART would need no wire, but the CH32V00x's and the
 * CH32X035's do not hear themselves in single-wire mode
 * (docs/ch32v00x/usart.md, docs/ch32x035/usart.md).
 *
 *     using Port = brio::SpiLoopPort<brio::Spi<1>, brio::Pin<'C', 6>, brio::Pin<'C', 7>>;
 *
 * THE WIRE is MOSI to MISO. SCK stays inside the chip: its pad is never
 * handed over. The family's spi.hpp and pin.hpp come first: they give the
 * names used here.
 *
 * A FRAME of eight bits lasts a power of two of the bus's cycles, not ten of
 * the suite's bits: nearest() is the shortest bit it can keep, ten of which
 * are no longer than the frame, and hardly shorter. The bus is at the
 * core's clock on every desk here, so a cycle is a cycle.
 */

#pragma once

#include <stdint.h>

namespace brio {

template <typename S, typename Mosi, typename Miso>
struct SpiLoopPort {
    static constexpr uint8_t tx_channel = S::dma_tx_channel;
    static constexpr uint8_t rx_channel = S::dma_rx_channel;

    /// Ten bits in a frame of 8 x 2^(code + 1) cycles, rounded down.
    static constexpr uint32_t bit_at(uint8_t code) { return (16u << code) / 10u; }
    static constexpr uint8_t slowest = 7;   ///< the bus over 256
    /// The bus over 32: 4.5 MHz at 144 MHz, on a wire of any kind.
    static constexpr uint32_t shortest_bit = bit_at(4);
    /// DATAR is sixteen bits, the upper eight zero with 8-bit frames (its
    /// description in every manual); no manual says what a word read finds
    /// above them.
    static constexpr uint8_t register_bytes = 2;

    static constexpr uint8_t code_for(uint32_t bit) {
        uint8_t code = 0;
        while (code < slowest && bit_at(code) < bit) {
            ++code;
        }
        return code;
    }
    static constexpr uint32_t nearest(uint32_t bit) { return bit_at(code_for(bit)); }

    static bool open(uint32_t bit) {
        S::bus_clock(true);
        S::reset();
        Mosi::function();
        Miso::input();
        const bool ok = nearest(bit) >= bit && S::configure({.clock = static_cast<SpiClock>(code_for(bit))});
        S::enable();
        return ok;
    }
    static void close() {
        S::bus_clock(true);
        S::reset();
        S::bus_clock(false);
        Mosi::release();
        Miso::release();
    }
    static volatile void* tx() { return S::data_address(); }
    static volatile void* rx() { return S::data_address(); }
    static constexpr uint8_t tx_request() { return dma_request_none; }
    static constexpr uint8_t rx_request() { return dma_request_none; }
    static void ask_tx(bool on) { S::dma_requests(on, asks_rx()); }
    static void ask_rx(bool on) { S::dma_requests(asks_tx(), on); }
    static bool sent() { return S::txe() && !S::busy(); }
    static bool overrun() { return S::overrun(); }
    static void drain() { S::clear_overrun(); }

private:
    static bool asks_tx() { return (S::regs().CTLR2 & spi_txdmaen) != 0u; }
    static bool asks_rx() { return (S::regs().CTLR2 & spi_rxdmaen) != 0u; }
};

} // namespace brio
