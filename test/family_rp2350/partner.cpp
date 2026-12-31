// The partner's roles (test/partner/) over the chip they will run on: every
// program built from settings the compiler cannot see through, every arm(),
// reading and release() instantiated over Pio<n> and PioSm<n, sm>, and the
// blocks shared as the harness shares them; then the engine over the same
// chip (partner/partner.hpp), every command of its table with it. Compiled,
// never run.

#include <stdint.h>

#include <span>

#include "../partner/fault.hpp"
#include "../partner/i2c.hpp"
#include "../partner/level.hpp"
#include "../partner/partner.hpp"
#include "../partner/recorder.hpp"
#include "../partner/rp2350_chip.hpp"
#include "../partner/spi.hpp"
#include "../partner/uart.hpp"
#include "../partner/wave.hpp"

namespace {

using partner::Edge;
using partner::Net;
using Board = partner::Rp2350;

// PIO0 the instruments, PIO1 the ends of the serial links, PIO2 the I2C's:
// the table the engine itself is built on.
using Seat = partner::Seats<Board, 256>;
using Recorder = Seat::Record;
using Fault = Seat::Strike;
using Wave = Seat::Clocked;
using Quadrature = Seat::Encoder;
using I2cEar = Seat::Ear;
using UartTx = Seat::Sender;
using UartRx = Seat::Receiver;
using SpiClient = Seat::Client;
using SpiHost = Seat::Clocker;
using I2cTarget = Seat::Target;
using I2cHost = Seat::Controller;
using Level = Seat::Hand;

// What each block holds at once (brio's Pio<n> places the programs first
// fit, whole).
static_assert(partner::recorder_program({}).length + partner::fault_program({}).code.program.length +
                  partner::wave_program({}).code.program.length + partner::quadrature_program({}, 1).length ==
              29u);
static_assert(partner::uart_tx_program({}, 1).length + partner::uart_rx_program({}, 6).length +
                  partner::spi_client_program({}).length + partner::spi_host_program({}, 3).length ==
              30u);
// With the ear in the quadrature's place; the I2C's target, which fills the
// block, or its controller.
static_assert(partner::recorder_program({}).length + partner::fault_program({}).code.program.length +
                  partner::wave_program({}).code.program.length + partner::i2c_ear_program().length ==
              30u);
static_assert(partner::i2c_target_program(1).length == 32u);
static_assert(partner::i2c_host_program({}, *partner::i2c_pace(Board::sys_hz, 400'000)).length == 13u);

/// What the engine asks of its surroundings, over variables.
struct House {
    static inline volatile uint32_t us = 0;
    static inline volatile uint32_t mv = 0;
    static inline volatile bool on = false;
    static uint64_t now_us() { return us; }
    static uint32_t supply_mv() { return mv; }
    static bool linked() { return on; }
    static void hold_reset(bool low) { on = low; }
    static void board_road(bool open) { on = open; }
    static uint8_t revision() { return static_cast<uint8_t>(mv); }
};
using Engine = partner::Partner<Board, House, 256>;

uint32_t memory[256];
uint16_t values[4];
uint8_t octets[4];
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
    sum += I2cEar::arm();
    sum += I2cTarget::arm({.address = static_cast<uint16_t>(n), .ten = (n & 16u) != 0u,
                           .second = static_cast<uint8_t>(n), .take = n, .hold = static_cast<uint8_t>(n)},
                          octets);
    sum += I2cHost::arm({.hz = n, .address = static_cast<uint16_t>(n), .read = static_cast<uint16_t>(n),
                         .cut = static_cast<uint16_t>(n), .alone = n, .after = edge},
                        octets);
    sum += Level::drive(net, true);
    sum += Level::pull(net, true);
    sum += Level::let_go(net);
    sum += Level::read(net);

    while (!Recorder::done() && !Fault::done() && !Wave::done() && !Quadrature::done() && !UartTx::done() &&
           !UartRx::done() && !SpiClient::done() && !SpiHost::done() && !I2cHost::done()) {
    }
    const partner::Samples s = Recorder::samples();
    sum += partner::edges(s, edge) + partner::periods(s, net).least + partner::widths(s, net, true).greatest;
    sum += partner::delays(s, edge, {Net::nss, false}).count + Fault::struck() + Quadrature::phase();
    sum += UartRx::frame(0).value + UartRx::received() + SpiClient::frame(0) + SpiClient::received();
    sum += SpiHost::frame(0) + SpiHost::hz();
    I2cEar::each([&](const partner::I2cEvent&) { ++sum; });
    I2cHost::each_read([&](uint16_t, uint8_t v) { sum += v; });
    sum += I2cHost::outcome().read;

    Recorder::release();
    Fault::release();
    Wave::release();
    Quadrature::release();
    UartTx::release();
    UartRx::release();
    SpiClient::release();
    SpiHost::release();
    I2cEar::release();
    I2cTarget::release();
    I2cHost::release();
    Level::release();
    return sum;
}

/// A road's characters through the engine, as the program's loop does.
uint32_t partner_engine(std::span<const uint8_t> characters) {
    partner::LineKeeper keeper{};
    partner::Answer answer{};
    uint32_t sum = 0;
    Engine::begin();
    for (const uint8_t c : characters) {
        Engine::poll();
        if (Engine::take(keeper, c, answer, (seed & 1u) != 0u)) {
            sum += answer.text().size();
        }
        while (Engine::more(answer)) {
            sum += answer.text().size();
        }
    }
    return sum + Engine::armed();
}
