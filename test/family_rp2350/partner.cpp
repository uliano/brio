// The partner's roles (test/partner/) over the chip they will run on: every
// program built from settings the compiler cannot see through, every arm(),
// reading and release() instantiated over Pio<n> and PioSm<n, sm>, and the
// blocks shared as the harness shares them. Compiled, never run.

#include <stdint.h>

#include <span>

#include "../partner/fault.hpp"
#include "../partner/level.hpp"
#include "../partner/recorder.hpp"
#include "../partner/rp2350_chip.hpp"
#include "../partner/spi.hpp"
#include "../partner/uart.hpp"
#include "../partner/wave.hpp"

namespace {

using partner::Edge;
using partner::Net;
using Board = partner::Rp2350;

// PIO0 the instruments, PIO1 the ends of the links; PIO2 and its 32
// instructions are left for the I2C's.
using Recorder = partner::Recorder<Board, 0, 0, 0>;
using Fault = partner::Fault<Board, 0, 1>;
using Wave = partner::Wave<Board, 0, 2>;
using Quadrature = partner::Quadrature<Board, 0, 3, 1>;
using UartTx = partner::UartTx<Board, 1, 0, 2>;
using UartRx = partner::UartRx<Board, 1, 1, 3>;
using SpiClient = partner::SpiClient<Board, 1, 2, 4, 5>;
using SpiHost = partner::SpiHost<Board, 1, 3, 6, 7>;
using Level = partner::Level<Board>;

// What each block holds at once (brio's Pio<n> places the programs first
// fit, whole).
static_assert(partner::recorder_program({}).length + partner::fault_program({}).code.program.length +
                  partner::wave_program({}).code.program.length + partner::quadrature_program({}, 1).length ==
              29u);
static_assert(partner::uart_tx_program({}, 1).length + partner::uart_rx_program({}, 6).length +
                  partner::spi_client_program({}).length + partner::spi_host_program({}, 3).length ==
              30u);

uint32_t memory[256];
uint16_t values[4];
uint32_t frames[4];
volatile uint32_t seed;

} // namespace

/// Every setting read at run time, as a command would bring it.
uint32_t partner_roles() {
    const uint32_t n = seed;
    const Net net = static_cast<Net>(n % partner::net_count);
    const Edge edge{net, (n & 1u) != 0u};
    partner::Nets<Board>::open();
    uint32_t sum = 0;
    sum += Recorder::arm({.trigger = edge, .level = (n & 2u) != 0u, .every = static_cast<uint16_t>(n)}, memory);
    sum += Fault::arm({.watch = edge, .count = n, .wait = n, .hold = Net::nss, .level = (n & 4u) != 0u,
                       .by_edges = (n & 8u) != 0u, .length = n});
    if (const auto w = partner::wave_of(Board::sys_hz, net, n, 50, n)) {
        sum += Wave::arm(*w);
    }
    sum += Quadrature::arm({.a = Net::scl, .b = Net::sda, .steps = n, .step = n, .after = edge});
    partner::UartSettings u{.line = net, .baud = n, .bits = static_cast<uint8_t>(n), .after = edge};
    sum += UartTx::arm(u, values);
    sum += UartTx::arm_break(u, n);
    sum += UartTx::arm_wrong_parity(u, 1);
    sum += UartRx::arm(u, 4);
    sum += SpiClient::arm({.mode = static_cast<uint8_t>(n & 3u)}, frames);
    sum += SpiHost::arm({.format = {.mode = static_cast<uint8_t>(n & 3u)}, .hz = n, .after = edge}, frames);
    sum += Level::drive(net, true);
    sum += Level::pull(net, true);
    sum += Level::let_go(net);
    sum += Level::read(net);

    while (!Recorder::done() && !Fault::done() && !Wave::done() && !Quadrature::done() && !UartTx::done() &&
           !UartRx::done() && !SpiClient::done() && !SpiHost::done()) {
    }
    const partner::Samples s = Recorder::samples();
    sum += partner::edges(s, edge) + partner::periods(s, net).least + partner::widths(s, net, true).greatest;
    sum += partner::delays(s, edge, {Net::nss, false}).count + Fault::struck() + Quadrature::phase();
    sum += UartRx::frame(0).value + UartRx::received() + SpiClient::frame(0) + SpiClient::received();
    sum += SpiHost::frame(0) + SpiHost::hz();

    Recorder::release();
    Fault::release();
    Wave::release();
    Quadrature::release();
    UartTx::release();
    UartRx::release();
    SpiClient::release();
    SpiHost::release();
    Level::release();
    return sum;
}
