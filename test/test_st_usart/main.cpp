// Host tests for ST's USART driver (brio/st_usart/usart.hpp and
// lpuart.hpp) over a chip that is not a chip: four register blocks in RAM
// (brio/host/sim_st_usart.hpp). What is judged here is what a bench
// cannot see cheaply - the exact WORDS a bring-up leaves in the block,
// the ORDER of the acts that make it, and that no UE-protected field is
// ever written while UE stands - and what a bench cannot see at all: that
// the driver compiles and runs with no silicon under it, over a feature
// table neither family has (a basic instance of each family's shape side
// by side), and the receive side's losses, each reported to the ring.
// Run with: ctest --preset host (or ctest --preset host -R test_st_usart)

#define DOCTEST_CONFIG_IMPLEMENT_WITH_MAIN
#include <doctest.h>

#include <stdint.h>

#include <span>

#include "host/sim_st_usart.hpp"
#include "st_usart/lpuart.hpp"
#include "st_usart/usart.hpp"

using namespace brio;

namespace {

using Clock = SimStUsartClock<64'000'000>;
constexpr Clock clk{};

using Sim = SimStUsart;
using Options = StUartOptions<Sim>;
using U1 = StUsart<Sim, 1>;   // full
using U2 = StUsart<Sim, 2>;   // basic, the STM32G0's shape: no FIFO
using U3 = StUsart<Sim, 3>;   // basic, the STM32H5's shape: FIFO, no synchronous, no smartcard
using L1 = StLpuart<Sim, 1>;

constexpr SimStUsartPins pins{.tx = {1}, .rx = {2}};
constexpr SimStUsartPins pins2{.tx = {3}, .rx = {4}};
constexpr SimStUsartPins pins3{.tx = {5}, .rx = {6}};
constexpr SimStUsartPins pinsl{.tx = {7}, .rx = {8}};

using Port = UartTask<U1, pins>;                    // FIFO on, RXFT + RTOF, TXFT at empty
using Plain = UartTask<U2, pins2>;                  // one register, RXNE and TXE
using Third = UartTask<U3, pins3>;                  // FIFO on, RXFT + RTOF
constexpr Options lse_opts{.kernel_clock = SimStUsartClockCode::lse};
using LowPower = UartTask<L1, pinsl, 64, 256, SimStUsartNoEngine, SimStUsartNoEngine, lse_opts>;

SimStUsartRegs& regs(uint8_t i) { return Sim::block[i]; }

void fresh() {
    Sim::reset_all();
    HostPlatform::reset();
}

// THE CORE, played by the test: the handler runs while the line is
// raised, and a handler that leaves a cause standing runs again at once.
// A storm is a failure here, not a count.
template <typename P>
uint32_t serve(uint8_t i) {
    uint32_t back_to_back = 0;
    while (Sim::line_raised(i)) {
        (void)P::isr();
        back_to_back = back_to_back + 1u;
        REQUIRE(back_to_back < 4u);
    }
    return back_to_back;
}

constexpr uint8_t pattern(uint32_t i) { return static_cast<uint8_t>((i * 7u + 3u) & 0xFFu); }

// The wire takes every entry, the core serving between frames, until the
// transmitter is quiet. Returns the bytes in wire order.
template <typename P>
uint32_t drain_wire(uint8_t i, uint8_t* out, uint32_t cap) {
    uint32_t got = 0;
    for (uint32_t guard = 0; guard < 10'000u; ++guard) {
        (void)serve<P>(i);
        const auto b = Sim::shift(i);
        if (!b) {
            break;
        }
        REQUIRE(got < cap);
        out[got] = static_cast<uint8_t>(*b);
        got = got + 1u;
    }
    return got;
}

}   // namespace

TEST_CASE("the baud arithmetic is the generators' own") {
    // 33.5.7: USARTDIV = fck / baud, rounded, 16..65535.
    CHECK(usart_brr(64'000'000, 115200).value() == 556);
    CHECK(usart_actual_baud(64'000'000, 556) == 115107u);
    CHECK(usart_brr(16'000'000, 1'000'000).value() == 16);
    CHECK_FALSE(usart_brr(16'000'000, 1'100'000).has_value());   // USARTDIV below 16
    CHECK_FALSE(usart_brr(64'000'000, 900).has_value());         // above 65535
    CHECK_FALSE(usart_brr(0, 9600).has_value());
    CHECK_FALSE(usart_brr(64'000'000, 0).has_value());
    // OVER8: USARTDIV = 2 fck / baud and the register is not the divisor -
    // BRR[3:0] = USARTDIV[3:0] >> 1, BRR[3] clear (the manual's worked
    // example: 0x683 at 8 MHz for 9600 is written 0x681).
    CHECK(usart_brr_over8(8'000'000, 9600).value() == 0x681);
    CHECK(usart_actual_baud_over8(8'000'000, 0x681) == 9603u);   // 16 MHz / 0x682
    CHECK(usart_min_hz(115200) == 1'843'200u);
    CHECK(usart_min_hz_over8(115200) == 921'600u);
    // The prescaler: twelve codes, the rest Reserved.
    CHECK(usart_prescaler_divisor(UsartPrescaler::div6) == 6u);
    CHECK(usart_kernel_hz(48'000'000, UsartPrescaler::div12) == 4'000'000u);
    CHECK(usart_prescaler_valid(UsartPrescaler::div256));
    CHECK_FALSE(usart_prescaler_valid(static_cast<UsartPrescaler>(12)));
    // 34.4.7: LPUARTDIV = 256 fck / baud, in 0x300..0xFFFFF - the 3x to
    // 4096x window as one constraint.
    CHECK(lpuart_brr(32768, 9600).value() == 874);
    CHECK(lpuart_actual_baud(32768, 874) == 9597u);
    CHECK_FALSE(lpuart_brr(32768, 19200).has_value());
    CHECK(lpuart_brr(16'000'000, 3907).has_value());
    CHECK_FALSE(lpuart_brr(16'000'000, 3906).has_value());       // 256 x 16 MHz / 3906 > 0xFFFFF
    CHECK(lpuart_min_hz(9600) == 28'800u);
    CHECK(lpuart_max_hz(9600) == 39'321'600u);
    CHECK(lpuart_actual_baud(32768, 0x2FF) == 0u);
}

TEST_CASE("the resource refuses on the row of the table, never on the class") {
    fresh();
    // The STM32G0's basic: no FIFO, no prescaler, no multiplexer, no
    // mode beyond synchronous.
    CHECK_FALSE(U2::has_fifo_mode);
    CHECK_FALSE(U2::fifo(true));
    CHECK_FALSE(U2::prescaler(UsartPrescaler::div2));
    CHECK_FALSE(U2::kernel_clock(SimStUsartClockCode::hsi));
    CHECK(U2::kernel_clock(SimStUsartClockCode::pclk));
    CHECK_FALSE(U2::lin({}));
    CHECK_FALSE(U2::irda({}));
    CHECK(U2::fifo_depth == 1u);
    CHECK(U2::exti_line == 0xFF);
    CHECK(U2::synchronous({}));
    // The STM32H5's basic: everything but synchronous and smartcard.
    CHECK_FALSE(U3::is_full);
    CHECK(U3::fifo(true));
    CHECK(U3::fifo_depth == 8u);
    CHECK(U3::prescaler(UsartPrescaler::div4));
    CHECK(regs(2).PRESC.last == 2u);
    CHECK_FALSE(U3::synchronous({}));
    CHECK_FALSE(U3::smartcard({}));
    CHECK(U3::fifo(false));
    CHECK(U3::irda({.prescaler = 1}));
    // The header's second opinion agrees with the table here.
    CHECK(U3::has_fifo());
    CHECK_FALSE(U3::has_smartcard());
    // LPUART: no OVER8, no ONEBIT, the multiplexer always written.
    CHECK_FALSE(L1::oversampling(true));
    CHECK(L1::oversampling(false));
    CHECK_FALSE(L1::one_bit_sampling(true));
    CHECK(L1::kernel_clock(SimStUsartClockCode::lse));
    CHECK(L1::kernel_clock() == SimStUsartClockCode::lse);
    CHECK(SimStUsartBench::protected_writes[0] + SimStUsartBench::protected_writes[1] +
              SimStUsartBench::protected_writes[2] + SimStUsartBench::protected_writes[3] ==
          0u);
}

TEST_CASE("the enable rule: a UE-protected field is refused while UE stands") {
    fresh();
    REQUIRE(U1::configure({}, 556));
    U1::enable(true);
    const uint32_t cr1 = regs(0).CR1.last;
    const uint32_t cr2 = regs(0).CR2.last;
    CHECK_FALSE(U1::configure({}, 100));
    CHECK_FALSE(U1::oversampling(true));
    CHECK_FALSE(U1::fifo(true));
    CHECK_FALSE(U1::swap(true));
    CHECK_FALSE(U1::stop_bits(UartStop::two));
    CHECK_FALSE(U1::prescaler(UsartPrescaler::div2));
    CHECK_FALSE(U1::half_duplex(true));
    CHECK_FALSE(U1::auto_baud(AutoBaudMode::frame_55));
    CHECK(regs(0).CR1.last == cr1);
    CHECK(regs(0).CR2.last == cr2);
    CHECK(regs(0).BRR.last == 556u);
    // The verbs 33.8.x leaves free: DMAT/DMAR, the receiver time-out's
    // value, SCARCNT to zero, the interrupt enables.
    U1::dma_transmit(true);
    CHECK(U1::receiver_timeout(1000));
    U1::stop_retries();
    U1::rxne_interrupt(true);
    CHECK(SimStUsartBench::protected_writes[0] == 0u);
}

TEST_CASE("a bring-up leaves the words the options say, the pads before the enable") {
    fresh();
    REQUIRE(Port::init(clk, 115200));
    // The bus clock is half the core here, so the divisor divides 32 MHz
    // - the traits' core_divisor - and not the clock tag's 64 MHz.
    CHECK(Port::kernel_hz<Clock>() == 32'000'000u);
    CHECK(regs(0).BRR.last == 278u);   // 32 MHz / 115200, rounded
    CHECK(Port::actual_baud(64'000'000) == 115107u);
    const uint32_t cr1 = regs(0).CR1.last;
    CHECK((cr1 & UsartBits::cr1_ue) != 0u);
    CHECK((cr1 & (UsartBits::cr1_te | UsartBits::cr1_re)) == (UsartBits::cr1_te | UsartBits::cr1_re));
    CHECK((cr1 & UsartBits::cr1_fifoen) != 0u);        // the FIFO on, unstated
    CHECK((cr1 & UsartBits::cr1_rtoie) != 0u);         // the tail on the receiver time-out
    CHECK((cr1 & UsartBits::cr1_rxneie_rxfneie) == 0u);
    CHECK((cr1 & (UsartBits::cr1_m0 | UsartBits::cr1_m1 | UsartBits::cr1_pce)) == 0u);   // 8N1
    const uint32_t cr3 = regs(0).CR3.last;
    CHECK(((cr3 & UsartBits::cr3_rxftcfg) >> UsartBits::cr3_rxftcfg_pos) == 2u);   // half
    CHECK(((cr3 & UsartBits::cr3_txftcfg) >> UsartBits::cr3_txftcfg_pos) == 5u);   // empty
    CHECK((cr3 & UsartBits::cr3_rxftie) != 0u);
    CHECK((cr3 & UsartBits::cr3_txftie) == 0u);        // armed on demand
    CHECK((regs(0).CR2.last & UsartBits::cr2_rtoen) != 0u);
    CHECK((regs(0).RTOR & UsartBits::rtor_rto) == 10u);
    CHECK(SimStUsartBench::kernel_clock[0] == static_cast<uint8_t>(SimStUsartClockCode::pclk));
    CHECK(SimStUsartBench::bus_clock[0]);
    CHECK(SimStUsartInterrupts::line_enabled[0]);
    // 33.5.5: TE sends an idle frame, so both pads are the block's first.
    CHECK(SimStUsartBench::pad_use[1] == SimStUsartPadUse::output);
    CHECK(SimStUsartBench::pad_use[2] == SimStUsartPadUse::input_pulled);
    CHECK(SimStUsartBench::pad_claimed_at[1] < SimStUsartBench::enabled_at[0]);
    CHECK(SimStUsartBench::pad_claimed_at[2] < SimStUsartBench::enabled_at[0]);
    CHECK(SimStUsartBench::protected_writes[0] == 0u);
    // Nothing raised on an idle port.
    CHECK_FALSE(Sim::line_raised(0));
}

TEST_CASE("the FIFO transmitter: one entry refills eight places, the wire in order") {
    fresh();
    REQUIRE(Port::init(clk, 115200));
    uint8_t src[40];
    for (uint32_t i = 0; i < 40u; ++i) {
        src[i] = pattern(i);
    }
    CHECK(Port::write_bulk(std::span<const uint8_t>(src, 40)) == 40u);
    // TXFT at "TXFIFO empty" stands on an empty FIFO: the first entry fills it.
    CHECK(Sim::line_raised(0));
    CHECK(serve<Port>(0) == 1u);
    CHECK(Sim::fifo[0].tx_count == 8u);
    uint8_t out[64];
    const uint32_t got = drain_wire<Port>(0, out, 64);
    CHECK(got == 40u);
    for (uint32_t i = 0; i < got; ++i) {
        CHECK(out[i] == pattern(i));
    }
    CHECK(Sim::fifo[0].tx_lost == 0u);
    // The ring found dry: disarmed, the edge told once, the wire idle.
    CHECK((regs(0).CR3.last & UsartBits::cr3_txftie) == 0u);
    CHECK(Port::tx_drained());
    CHECK_FALSE(Port::tx_drained());
    CHECK(Port::tx_idle());
    CHECK(SimStUsartBench::protected_writes[0] == 0u);
}

TEST_CASE("the one-register transmitter: a byte an entry on TXE") {
    fresh();
    REQUIRE(Plain::init(clk, 9600));
    CHECK((regs(1).CR1.last & UsartBits::cr1_fifoen) == 0u);
    CHECK((regs(1).CR1.last & UsartBits::cr1_rxneie_rxfneie) != 0u);
    for (uint32_t i = 0; i < 5u; ++i) {
        REQUIRE(Plain::write_byte(pattern(i)));
    }
    CHECK((regs(1).CR1.last & UsartBits::cr1_txeie_txfnfie) != 0u);
    uint8_t out[8];
    CHECK(drain_wire<Plain>(1, out, 8) == 5u);
    for (uint32_t i = 0; i < 5u; ++i) {
        CHECK(out[i] == pattern(i));
    }
    CHECK(Sim::fifo[1].tx_lost == 0u);
    CHECK((regs(1).CR1.last & UsartBits::cr1_txeie_txfnfie) == 0u);
    CHECK(Plain::tx_drained());
}

TEST_CASE("the paced receiver: RXFT drains the FIFO, the time-out the tail") {
    fresh();
    REQUIRE(Port::init(clk, 115200));
    // Three characters: below the half-FIFO threshold, nothing raised.
    for (uint8_t b = 0; b < 3u; ++b) {
        Sim::receive(0, static_cast<uint16_t>(0x40u + b));
    }
    CHECK_FALSE(Sim::line_raised(0));
    // The tail: RTOF after silence; one entry drains all three.
    Sim::raise(0, UsartFlag::rtof);
    REQUIRE(Sim::line_raised(0));
    CHECK(Port::isr());               // the receive edge
    CHECK_FALSE(Sim::line_raised(0));
    // A threshold's worth: four characters raise RXFT.
    for (uint8_t b = 0; b < 4u; ++b) {
        Sim::receive(0, static_cast<uint16_t>(0x50u + b));
    }
    CHECK(Sim::line_raised(0));
    CHECK_FALSE(Port::isr());         // the ring was not empty: no second edge
    uint8_t got[16];
    CHECK(Port::read_bulk(std::span<uint8_t>(got, 16)) == 7u);
    CHECK(got[0] == 0x40u);
    CHECK(got[2] == 0x42u);
    CHECK(got[3] == 0x50u);
    CHECK(got[6] == 0x53u);
}

TEST_CASE("the receive errors: each counted, a framed or parity-failed byte a skip") {
    fresh();
    REQUIRE(Port::init(clk, 115200));
    // 33.5.4: the flags travel with each entry, so ISR is read before
    // every RDR or the attribution slides by one. A framed byte is
    // dropped and told to the ring, whose consumer's next look skips past
    // the drop (util/ring.hpp's SkipRing): the byte before it goes too.
    Sim::receive(0, 0x11);
    Sim::receive(0, 0x22, UsartFlag::fe);
    Sim::raise(0, UsartFlag::rtof);
    (void)serve<Port>(0);
    CHECK(Port::frame_errors() == 1u);
    CHECK((Sim::status(0) & UsartFlag::receive_errors) == 0u);   // cleared in ICR
    uint8_t b = 0;
    CHECK_FALSE(Port::read_byte(b));
    CHECK(Port::rx_skips() == 1u);
    // A noisy byte is kept and counted apart (ES0548 2.11.1's glitch on
    // the STM32G0, ES0565 2.16.1's on the STM32H5, shows as NE first).
    Sim::receive(0, 0x33, UsartFlag::ne);
    Sim::raise(0, UsartFlag::rtof);
    (void)serve<Port>(0);
    CHECK(Port::noise_errors() == 1u);
    REQUIRE(Port::read_byte(b));
    CHECK(b == 0x33u);
    // A parity failure is the framed byte's case.
    Sim::receive(0, 0x44, UsartFlag::pe);
    Sim::raise(0, UsartFlag::rtof);
    (void)serve<Port>(0);
    CHECK(Port::parity_errors() == 1u);
    CHECK_FALSE(Port::read_byte(b));
    CHECK(Port::rx_skips() == 2u);
    CHECK(SimStUsartBench::protected_writes[0] == 0u);
}

TEST_CASE("the ORE storm: an overrun is cleared through ICR and the handler ends") {
    fresh();
    REQUIRE(Plain::init(clk, 9600));
    // The one-register receiver, starved: a second frame lands on an
    // unread RDR and is lost - ORE, which raises the line under RXNEIE
    // and which a read of RDR does not clear (33.8.9).
    Sim::receive(1, 0x61);
    Sim::receive(1, 0x62);
    CHECK(Sim::fifo[1].rx_lost == 1u);
    REQUIRE((Sim::status(1) & UsartFlag::ore) != 0u);
    (void)serve<Plain>(1);                        // REQUIREs the storm absent
    CHECK((Sim::status(1) & UsartFlag::ore) == 0u);
    CHECK(Plain::hw_overruns() == 1u);
    // RDR kept the last good byte and the entry took it - and the loss
    // the same entry found is told to the ring, so the consumer's next
    // look skips past both: no byte is handed out across a gap.
    uint8_t b = 0;
    CHECK_FALSE(Plain::read_byte(b));
    CHECK(Plain::rx_skips() == 1u);

    // The same on the FIFO receiver: nine frames into eight places.
    fresh();
    REQUIRE(Port::init(clk, 115200));
    for (uint8_t i = 0; i < 9u; ++i) {
        Sim::receive(0, i);
    }
    CHECK(Sim::fifo[0].rx_lost == 1u);
    (void)serve<Port>(0);
    CHECK(Port::hw_overruns() == 1u);
    CHECK(Port::rx_pending() == 8u);
}

TEST_CASE("set_baud never waits: closed, busy and unreachable write nothing, done writes BRR stopped") {
    fresh();
    CHECK(Port::set_baud(64'000'000, 9600) == BaudChange::closed);   // never brought up
    REQUIRE(Port::init(clk, 115200));
    const uint32_t brr = regs(0).BRR.last;

    // A byte on its way out: busy, and BRR is not touched.
    REQUIRE(Port::write_byte(0x5A));
    CHECK_FALSE(Port::tx_idle());
    CHECK(Port::set_baud(64'000'000, 9600) == BaudChange::busy);
    CHECK(Port::set_baud(64'000'000, 50) == BaudChange::unreachable);
    CHECK(regs(0).BRR.last == brr);

    // The wire takes it: TC, idle, and the change is made with UE down.
    uint8_t out[4];
    REQUIRE(drain_wire<Port>(0, out, sizeof out) == 1u);
    REQUIRE(Port::tx_idle());
    REQUIRE(Port::set_baud(64'000'000, 9600) == BaudChange::done);
    CHECK(regs(0).BRR.last == 3333u);             // 32 MHz / 9600
    CHECK((regs(0).CR1.last & UsartBits::cr1_ue) != 0u);
    CHECK(SimStUsartBench::protected_writes[0] == 0u);

    // The tail behind the transmit edge: the TXFIFO's places and the
    // shift register.
    CHECK(Port::tx_tail_frames == Sim::fifo_depth + 1u);

    Port::release();
    CHECK(Port::set_baud(64'000'000, 9600) == BaudChange::closed);
}

TEST_CASE("a clock's user: prepare asks without waiting, commit writes BRR stopped") {
    fresh();
    CHECK(Port::prepare(32'000'000) == ClockReady::ready);   // a port not running
    REQUIRE(Port::init(clk, 9600));
    static_assert(Port::serves(32'000'000));
    REQUIRE(Port::write_byte(0x5A));
    CHECK(Port::prepare(32'000'000) == ClockReady::busy);
    CHECK(Port::prepare(1'000) == ClockReady::cannot);        // no divisor makes 9600 there
    uint8_t out[4];
    REQUIRE(drain_wire<Port>(0, out, sizeof out) == 1u);
    CHECK(Port::prepare(32'000'000) == ClockReady::ready);
    Port::commit(32'000'000);                     // the core halved: the bus clock with it
    CHECK(regs(0).BRR.last == 1667u);
    CHECK((regs(0).CR1.last & UsartBits::cr1_ue) != 0u);
    CHECK(SimStUsartBench::protected_writes[0] == 0u);
}

TEST_CASE("the LPUART: its own divisor, the idle tail, a clock that does not follow") {
    fresh();
    REQUIRE(LowPower::init(clk, 9600));
    CHECK(regs(3).BRR.last == 874u);              // 256 x 32768 / 9600
    CHECK(SimStUsartBench::kernel_clock[3] == static_cast<uint8_t>(SimStUsartClockCode::lse));
    CHECK(LowPower::kernel_hz<Clock>() == 32768u);
    // No receiver time-out on an LPUART: the tail rides IDLE.
    CHECK((regs(3).CR1.last & UsartBits::cr1_idleie) != 0u);
    CHECK((regs(3).CR1.last & UsartBits::cr1_rtoie) == 0u);
    CHECK((regs(3).CR2.last & UsartBits::cr2_rtoen) == 0u);
    Sim::receive(3, 0x7E);
    Sim::raise(3, UsartFlag::idle);
    CHECK(LowPower::isr());
    CHECK((Sim::status(3) & UsartFlag::idle) == 0u);
    // A kernel clock on the LSE does not move with the core.
    CHECK(LowPower::prepare(16'000'000) == ClockReady::ready);
    LowPower::commit(16'000'000);
    CHECK(regs(3).BRR.last == 874u);
    CHECK(SimStUsartBench::protected_writes[3] == 0u);
}

TEST_CASE("a port whose kernel source is off is refused, and nothing is touched") {
    fresh();
    Sim::sources_off = true;
    CHECK_FALSE(LowPower::init(clk, 9600));
    CHECK(regs(3).CR1.last == 0u);
    CHECK(regs(3).BRR.last == 0u);
    CHECK(SimStUsartBench::kernel_clock[3] != static_cast<uint8_t>(SimStUsartClockCode::lse));
    // The bus clock asks nobody.
    CHECK(Port::init(clk, 115200));
    Sim::sources_off = false;
    CHECK(LowPower::init(clk, 9600));
    CHECK(regs(3).BRR.last == 874u);
}

TEST_CASE("the half-duplex wire, the wake from Stop and the release") {
    fresh();
    constexpr Options hd{.half_duplex = true, .tx_speed = SimStUsartSpeed::very_high,
                         .single_wire_push_pull = true};
    using Wire = UartTask<U3, pins3, 64, 256, SimStUsartNoEngine, SimStUsartNoEngine, hd>;
    REQUIRE(Wire::init(clk, 115200));
    CHECK((regs(2).CR3.last & UsartBits::cr3_hdsel) != 0u);
    CHECK(SimStUsartBench::pad_use[5] == SimStUsartPadUse::single_wire_push_pull);
    CHECK(SimStUsartBench::pad_speed[5] == SimStUsartSpeed::very_high);
    CHECK(SimStUsartBench::pad_use[6] == SimStUsartPadUse::none);   // RX not claimed
    Wire::release();
    CHECK(SimStUsartBench::pad_use[5] == SimStUsartPadUse::none);
    CHECK_FALSE(SimStUsartInterrupts::line_enabled[2]);
    CHECK_FALSE(SimStUsartBench::bus_clock[2]);

    fresh();
    constexpr Options wake{.kernel_clock = SimStUsartClockCode::hsi,
                           .wake_from_stop = UsartWakeSource::start_bit};
    using Waker = UartTask<U1, pins, 64, 256, SimStUsartNoEngine, SimStUsartNoEngine, wake>;
    REQUIRE(Waker::init(clk, 115200));
    CHECK(regs(0).BRR.last == 139u);              // HSI 16 MHz / 115200
    CHECK((regs(0).CR1.last & UsartBits::cr1_uesm) != 0u);
    CHECK(((regs(0).CR3.last & UsartBits::cr3_wus) >> UsartBits::cr3_wus_pos) == 2u);
    CHECK((regs(0).CR3.last & UsartBits::cr3_wufie) != 0u);
    CHECK(SimStUsartWake::interrupt(U1::exti_line));
    // WUF is a level: the handler clears it, or it would run for ever.
    Sim::raise(0, UsartFlag::wuf);
    (void)serve<Waker>(0);
    CHECK(Waker::wakes() == 1u);
    Waker::release();
    CHECK_FALSE(SimStUsartWake::interrupt(U1::exti_line));
}

TEST_CASE("the polled personalities over the same resource") {
    fresh();
    using Card = StSmartcard<Sim, 1, SimStUsartPinSel{9}>;
    REQUIRE(Card::init(clk, 9600, {.nack = true, .retries = 3, .guard_time = 2}));
    CHECK((regs(0).CR3.last & UsartBits::cr3_scen) != 0u);
    CHECK(((regs(0).CR3.last & UsartBits::cr3_scarcnt) >> UsartBits::cr3_scarcnt_pos) == 3u);
    CHECK(((regs(0).CR2.last & UsartBits::cr2_stop) >> UsartBits::cr2_stop_pos) == 3u);   // 1.5
    CHECK(((regs(0).GTPR & UsartBits::gtpr_gt) >> UsartBits::gtpr_gt_pos) == 2u);
    CHECK(SimStUsartBench::pad_use[9] == SimStUsartPadUse::open_drain_pulled);
    CHECK(Card::send(0x3B));
    CHECK(Sim::shift(0).value() == 0x3Bu);
    Card::release();

    fresh();
    using Sync = StSyncHost<Sim, 2, pins2, SimStUsartPinSel{10}>;
    REQUIRE(Sync::init(clk, 9600, {.clock_idle_high = true}));
    CHECK((regs(1).CR2.last & (UsartBits::cr2_clken | UsartBits::cr2_cpol)) ==
          (UsartBits::cr2_clken | UsartBits::cr2_cpol));
    CHECK(SimStUsartBench::pad_use[10] == SimStUsartPadUse::output);

    fresh();
    using Ir = StIrdaLink<Sim, 3, pins3>;
    REQUIRE(Ir::init(clk, 9600, {.prescaler = 1}, UartParity::none, {.tx = true}));
    CHECK((regs(2).CR3.last & UsartBits::cr3_iren) != 0u);
    CHECK(SimStUsartBench::pad_use[5] == SimStUsartPadUse::output);   // handed over after TEACK
    CHECK(SimStUsartBench::protected_writes[2] == 0u);
}
