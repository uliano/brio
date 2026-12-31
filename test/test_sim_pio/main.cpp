// The model of the RP2350's PIO (brio/host/sim_pio.hpp) against the data
// sheet: the chapter's own examples (11.2, 11.5, 11.6) do what their text
// says, on the cycle where it names one; brio's four programs
// (brio/rp2350/pio_program.hpp) too; and every form of the nine instructions
// (11.4), the FIFOs, the dividers, the synchronizer and the DMA's request
// each has a case that a wrong model fails. Last, the one figure that is
// silicon's and not the data sheet's: how fast a PIO SPI client is read.
//
// A cycle of SimBus is one of clk_sys here unless a case says otherwise,
// and the pads have no delay, so the string of a pad's levels IS the
// program's cycles.

#define DOCTEST_CONFIG_IMPLEMENT_WITH_MAIN
#include "doctest.h"

#include <array>
#include <cmath>
#include <string>
#include <vector>

#include "host/sim_pio.hpp"

using namespace brio;

namespace {

constexpr uint8_t tx_pad = 2;
constexpr uint8_t rx_pad = 3;
constexpr uint8_t clk_pad = 4;

using Block = SimPioBlock<0>;
template <uint8_t sm>
using Sm = SimPioSm<0, sm>;
using M0 = Sm<0>;
using M1 = Sm<1>;

const sim_detail::PioMachine& m0() { return SimPio::machine(0, 0); }

void power(const SimPioPace& pace = {}) {
    SimBus::reset();
    SimPads::reset();
    SimPio::reset(pace);
}

/// A machine loaded and enabled, on PIO0, its pads handed over.
template <typename S, uint8_t N>
uint8_t go(const PioProgram<N>& p, const PioSmConfig& c, uint8_t outputs = 0, uint8_t from = tx_pad) {
    const auto at = S::Block::add(p);
    REQUIRE(at);
    if (outputs != 0u) {
        S::pin_directions(from, outputs, true);
    }
    REQUIRE(S::init(p, *at, c));
    S::enable(true);
    return *at;
}
/// Until the pad's level is `level`, within `most` cycles.
bool until(uint8_t gpio, bool level, uint32_t most = 10'000) {
    while (SimPads::level(SimPio::pad(gpio)) != level) {
        if (most-- == 0u) {
            return false;
        }
        SimPio::run(1);
    }
    return true;
}
/// The pad's level on this cycle and the `cycles` - 1 after it.
std::string levels(uint8_t gpio, uint32_t cycles) {
    std::string s;
    while (cycles-- != 0u) {
        s += SimPads::level(SimPio::pad(gpio)) ? '1' : '0';
        SimPio::run(1);
    }
    return s;
}
std::string times(uint32_t n, const std::string& s) {
    std::string all;
    while (n-- != 0u) {
        all += s;
    }
    return all;
}
/// A machine without a program: every instruction is forced (11.5.7).
template <typename S>
void bare(const PioSmConfig& c = {}) {
    REQUIRE(S::configure(c));
    S::restart();
}
template <typename S>
void set32(PioOut to, uint32_t v) {   // by the FIFO and the OSR
    S::push(v);
    REQUIRE(S::exec_wait(pio_pull(false, true)));
    REQUIRE(S::exec_wait(pio_out(to, 32)));
}
void clean() {
    for (const std::string& b : SimBus::breaches()) {
        FAIL_CHECK(b);
    }
}

} // namespace

// =============================================================================
// 11.2, 11.5: the square wave, the wrap, autopush and autopull
// =============================================================================

TEST_CASE("square waves: four cycles by a JMP, four by the wrap, two at full speed (11.5.2)") {
    power();
    SimPioPads::function(tx_pad, 0);
    PioSmConfig c{};
    c.set_base = tx_pad;
    c.set_count = 1;
    SUBCASE("brio's, set / set / jmp") {
        go<M0>(pio_square_wave_program, c, 1);
        REQUIRE(until(tx_pad, true));
        CHECK(levels(tx_pad, 24) == times(6, "1100"));
    }
    SUBCASE("squarewave_wrap: set pindirs first, then the wrap") {
        PioProgram<3> p{};
        p.code = {pio_set(PioSetTo::pindirs, 1), pio_delay(pio_set(PioSetTo::pins, 1), 1),
                  pio_delay(pio_set(PioSetTo::pins, 0), 1)};
        p.wrap_bottom = 1;
        go<M0>(p, c);
        REQUIRE(until(tx_pad, true));
        CHECK(levels(tx_pad, 24) == times(6, "1100"));
    }
    SUBCASE("squarewave_fast: \"the output can be toggled every cycle\"") {
        PioProgram<2> p{};
        p.code = {pio_set(PioSetTo::pins, 1), pio_set(PioSetTo::pins, 0)};
        go<M0>(p, c, 1);
        REQUIRE(until(tx_pad, true));
        CHECK(levels(tx_pad, 24) == times(12, "10"));
    }
    clean();
}

TEST_CASE("a JMP taken at the wrap's top goes where it says, one not taken wraps (11.5.2)") {
    power();
    SimPioPads::function(tx_pad, 0);
    PioSmConfig c{};
    c.set_base = tx_pad;
    c.set_count = 1;
    PioProgram<4> p{};
    p.code = {pio_set(PioSetTo::x, 1),                 // not wrapped to: runs once a round of the JMP
              pio_set(PioSetTo::pins, 1), pio_set(PioSetTo::pins, 0),
              pio_jmp(PioJmp::x_zero, 0)};
    p.wrap_bottom = 1;
    go<M0>(p, c, 1);
    REQUIRE(until(tx_pad, true));
    CHECK(levels(tx_pad, 12) == times(4, "100"));      // x is 1: never taken, three cycles a round
    M0::exec(pio_set(PioSetTo::x, 0));                 // now taken, to the instruction that restores x
    SimPio::run(8);
    CHECK(m0().x == 1u);
    clean();
}

TEST_CASE("the divider: every n cycles, and a fraction by stretching some periods (11.5.5)") {
    power();
    SimPioPads::function(tx_pad, 0);
    PioSmConfig c{};
    c.set_base = tx_pad;
    c.set_count = 1;
    PioProgram<2> p{};
    p.code = {pio_set(PioSetTo::pins, 1), pio_set(PioSetTo::pins, 0)};
    SUBCASE("3.0") {
        c.clock = {3, 0};
        go<M0>(p, c, 1);
        REQUIRE(until(tx_pad, true));
        CHECK(levels(tx_pad, 24) == times(4, "111000"));
    }
    SUBCASE("2.5: Figure 53's periods of two and three in turn") {
        c.clock = {2, 128};
        go<M0>(p, c, 1);
        REQUIRE(until(tx_pad, true));
        const std::string s = levels(tx_pad, 50);
        const bool two_first = s.substr(0, 5) == "11000";
        const bool three_first = s.substr(0, 5) == "11100";
        CHECK((two_first || three_first));
        CHECK(s == times(10, s.substr(0, 5)));
    }
    SUBCASE("162 and 193/256: the mean is the divisor") {
        c.clock = {162, 193};
        go<M0>(p, c, 1);
        REQUIRE(until(tx_pad, true));
        const uint64_t from = SimPio::edges();
        for (uint32_t i = 0; i < 256; ++i) {
            REQUIRE(until(tx_pad, false));
            REQUIRE(until(tx_pad, true));
        }
        CHECK(SimPio::edges() - from == 2u * (162u * 256u + 193u));   // 512 periods of the divider: 2 x 256 x 162.75
    }
    SUBCASE("0 is 65536") {
        c.clock = {0, 0};
        go<M0>(p, c, 1);
        REQUIRE(until(tx_pad, true, 200'000));
        const uint64_t from = SimPio::edges();
        REQUIRE(until(tx_pad, false, 200'000));
        CHECK(SimPio::edges() - from == 65536u);
    }
    clean();
}

TEST_CASE("manual_pull: four bits at four cycles each, stalled with the clock high (Figure 49)") {
    power();
    SimPioPads::function(tx_pad, 0);
    SimPioPads::function(clk_pad, 0);
    constexpr PioSideSet s{.count = 1};
    PioProgram<6> p{};
    p.side = s;
    p.code = {
        pio_side_delay(pio_out(PioOut::pins, 1), s, 0),              // entry of a word: the last bit of the one before
        pio_side_delay(pio_set(PioSetTo::x, 2), s, 0),
        pio_side_delay(pio_pull(), s, 1),
        pio_side_delay(pio_out(PioOut::pins, 1), s, 0, 1),           // bitloop
        pio_side_delay(pio_jmp(PioJmp::x_dec, 3), s, 1, 1),
        pio_side_delay(pio_out(PioOut::pins, 1), s, 0),
    };
    p.wrap_bottom = 1;
    PioSmConfig c{};
    c.out_base = tx_pad;
    c.out_count = 1;
    c.sideset_base = clk_pad;
    M0::pin_directions(tx_pad, 1, true);
    M0::pin_directions(clk_pad, 1, true);
    const auto at = Block::add(p);
    REQUIRE(at);
    REQUIRE(M0::init(p, *at, c));
    M0::exec(pio_jmp(PioJmp::always, static_cast<uint8_t>(*at + 1)));
    M0::push(0b0101);
    M0::push(0b0011);
    M0::enable(true);
    REQUIRE(until(clk_pad, true));
    SimPio::run(1);
    std::string data;
    std::string clock;
    for (uint32_t i = 0; i < 32; ++i) {
        data += SimPads::level(SimPio::pad(tx_pad)) ? '1' : '0';
        clock += SimPads::level(SimPio::pad(clk_pad)) ? '1' : '0';
        SimPio::run(1);
    }
    // Bits 1,0,1,0 then 1,1,0,0, LSB first, four cycles each; the clock low
    // two, high two, but for the fourth bit's high half: one cycle, with the
    // PULL in the other's place when a word waits.
    CHECK(data == "1111000011110001111111100000000" "0");
    CHECK(clock.substr(0, 15) == "001100110011001");
    CHECK(clock.back() == '1');                                      // stalled in the PULL, clock high
    CHECK(M0::tx_stalled());
    clean();
}

TEST_CASE("auto_push_pull: one word every two clocks, a stall until the OSR has data (Figure 50)") {
    power();
    PioProgram<2> p{};
    p.code = {pio_out(PioOut::x, 32), pio_in(PioIn::x, 32)};
    PioSmConfig c{};
    c.autopull = true;
    c.autopush = true;
    const auto at = Block::add(p);
    REQUIRE(at);
    REQUIRE(M0::init(p, *at, c));
    for (uint32_t i = 1; i <= 4; ++i) {
        M0::push(i);
    }
    M0::enable(true);
    // The first OUT meets an empty OSR and stalls the one cycle that fills
    // it; then OUT, IN, OUT, IN with no stall between words.
    std::string arrivals;
    for (uint32_t i = 0; i < 10; ++i) {
        SimPio::run(1);
        arrivals += static_cast<char>('0' + SimPio::machine(0, 0).rx.words.size());
    }
    const size_t first = arrivals.find('1');
    REQUIRE(first != std::string::npos);
    CHECK(first <= 2);
    CHECK(arrivals.substr(first, 7) == "1122334");
    for (uint32_t i = 1; i <= 4; ++i) {
        CHECK(M0::pop() == i);
    }
    CHECK(M0::tx_stalled());   // it waits for a fifth
    clean();
}

TEST_CASE("the first OUT after a FIFO's word: one cycle to fill the OSR, output on the next (11.5.4.2)") {
    power();
    SimPioPads::function(tx_pad, 0);
    PioProgram<1> p{};
    p.code = {pio_out(PioOut::pins, 1)};
    PioSmConfig c{};
    c.autopull = true;
    c.pull_threshold = 8;
    c.out_base = tx_pad;
    c.out_count = 1;
    go<M0>(p, c, 1);
    SimPio::run(5);
    M0::push(0b10110101);
    M0::push(0b00001111);
    CHECK(until(tx_pad, true));
    // Sixteen bits without a gap: the refill rides on the eighth OUT.
    CHECK(levels(tx_pad, 17) == "1010110111110000" "0");
    clean();

    // The words there before the machine runs: a side-set, which takes place
    // on the OUT's first cycle whether it stalls or not, shows that cycle.
    power();
    SimPioPads::function(tx_pad, 0);
    SimPioPads::function(clk_pad, 0);
    p.side = {.count = 1};
    p.code = {pio_side_delay(pio_out(PioOut::pins, 1), p.side, 1)};
    c.sideset_base = clk_pad;
    const auto at = SimPioBlock<0>::add(p);
    REQUIRE(at);
    REQUIRE(M0::init(p, *at, c));
    M0::pin_directions(tx_pad, 1, true);
    M0::pin_directions(clk_pad, 1, true);
    M0::push(0xFF);
    M0::enable(true);
    REQUIRE(until(clk_pad, true));
    CHECK(!SimPads::level(SimPio::pad(tx_pad)));
    SimPio::run(1);
    CHECK(SimPads::level(SimPio::pad(tx_pad)));
    clean();
}

TEST_CASE("exec_example: instructions and data down the FIFO, 12345678 comes back (11.5.7)") {
    power();
    PioProgram<3> p{};
    p.code = {pio_jmp(PioJmp::always, 0), pio_out(PioOut::exec, 32), pio_jmp(PioJmp::always, 1)};
    PioSmConfig c{};
    c.autopull = true;
    const uint8_t at = go<M0>(p, c);
    SimPio::run(20);
    CHECK(m0().pc == at);                                   // hangs
    M0::exec(pio_jmp(PioJmp::always, static_cast<uint8_t>(at + 1)));
    M0::push(pio_out(PioOut::x, 32));
    M0::push(12345678);
    M0::push(pio_in(PioIn::x, 32));
    M0::push(pio_push());
    CHECK(M0::pop_wait() == 12345678u);
    clean();
}

// =============================================================================
// 11.6: the examples
// =============================================================================

TEST_CASE("SPI, CPHA 0 and 1: four cycles a bit, both ways through a wire (11.6.1)") {
    power();
    SimPioPads::function(tx_pad, 0);
    SimPioPads::function(rx_pad, 0);
    SimPioPads::function(clk_pad, 0);
    SimPads::join(SimPio::pad(tx_pad), SimPio::pad(rx_pad));
    constexpr PioSideSet s{.count = 1};
    PioProgram<2> cpha0{};
    cpha0.side = s;
    cpha0.code = {pio_side_delay(pio_out(PioOut::pins, 1), s, 0, 1), pio_side_delay(pio_in(PioIn::pins, 1), s, 1, 1)};
    PioProgram<3> cpha1{};
    cpha1.side = s;
    cpha1.code = {pio_side_delay(pio_out(PioOut::x, 1), s, 0), pio_side_delay(pio_mov(PioMovTo::pins, PioMovFrom::x), s, 1, 1),
                  pio_side_delay(pio_in(PioIn::pins, 1), s, 0)};
    PioSmConfig c{};
    c.autopull = c.autopush = true;
    c.pull_threshold = c.push_threshold = 8;
    c.out_shift_right = c.in_shift_right = false;            // MSB first, as the example's
    c.out_base = tx_pad;
    c.out_count = 1;
    c.in_base = rx_pad;
    c.sideset_base = clk_pad;
    c.clock = {4, 0};                                        // the input's two cycles are half a machine cycle
    const auto run = [&](const auto& p) {
        M0::pin_directions(tx_pad, 1, true);
        M0::pin_directions(clk_pad, 1, true);
        go<M0>(p, c);
        SimPio::run(200);
        CHECK(levels(clk_pad, 64) == times(64, "0"));        // "we stall with SCK low"
        const uint32_t rises = SimPads::rises(SimPio::pad(clk_pad));
        for (const uint32_t b : {0xA5u, 0x3Cu, 0x01u}) {
            M0::push(b << 24);
        }
        REQUIRE(until(clk_pad, true));
        CHECK(levels(clk_pad, 16 * 23) == times(23, times(8, "1") + times(8, "0")));
        SimPio::run(200);
        CHECK(SimPads::rises(SimPio::pad(clk_pad)) - rises == 24u);
        for (const uint32_t b : {0xA5u, 0x3Cu, 0x01u}) {
            CHECK(M0::pop_wait(100) == b);
        }
    };
    SUBCASE("CPHA 0") { run(cpha0); }
    SUBCASE("CPHA 1") { run(cpha1); }
    clean();
}

TEST_CASE("WS2812: a 1 is high six cycles of ten, a 0 three (11.6.2)") {
    power();
    SimPioPads::function(tx_pad, 0);
    constexpr PioSideSet s{.count = 1};
    PioProgram<4> p{};
    p.side = s;
    p.code = {pio_side_delay(pio_out(PioOut::x, 1), s, 0, 3), pio_side_delay(pio_jmp(PioJmp::x_zero, 3), s, 1, 2),
              pio_side_delay(pio_jmp(PioJmp::always, 0), s, 1, 2), pio_side_delay(pio_nop(), s, 0, 2)};
    PioSmConfig c{};
    c.autopull = true;
    c.pull_threshold = 24;
    c.out_shift_right = false;
    c.sideset_base = tx_pad;
    c.fifo_join = PioFifoJoin::tx;
    go<M0>(p, c, 1);
    M0::push(0b1011'0000'1111'0000'0101'0011u << 8);
    M0::push(0x80000000u);
    REQUIRE(until(tx_pad, true));
    std::string want;
    for (const char bit : std::string("101100001111000001010011" "1")) {
        want += bit == '1' ? "1111110000" : "1110000000";
    }
    CHECK(levels(tx_pad, static_cast<uint32_t>(want.size())) == want);
    clean();
}

TEST_CASE("UART: brio's transmitter and receiver, eight cycles a bit (11.6.3, 11.6.4)") {
    power();
    SimPioPads::function(tx_pad, 0);
    SimPads::join(SimPio::pad(tx_pad), SimPio::pad(rx_pad));
    SimPioPads::function(rx_pad, 0, SimPull::up);
    PioSmConfig t{};
    t.out_base = t.sideset_base = tx_pad;
    t.out_count = 1;
    t.fifo_join = PioFifoJoin::tx;
    M0::pin_levels(tx_pad, 1, true);
    go<M0>(pio_uart_tx_program, t, 1);
    PioSmConfig r{};
    r.in_base = r.jmp_pin = rx_pad;
    r.fifo_join = PioFifoJoin::rx;

    SUBCASE("a frame's levels: start, eight bits LSB first, stop, and the next start eight cycles on") {
        M0::push('A');
        M0::push(0x00);
        REQUIRE(until(tx_pad, false));
        CHECK(levels(tx_pad, 160) == times(8, "0") + times(8, "1") + times(40, "0") + times(8, "1") + times(8, "0") +
                                         times(8, "1") + times(72, "0") + times(8, "1"));
    }
    SUBCASE("uart_rx: every byte, back to back") {
        go<M1>(pio_uart_rx_program, r);
        for (uint32_t b = 0; b < 256; ++b) {
            REQUIRE(M0::push_wait(b));
            if (b % 8u == 7u) {
                for (uint32_t k = b - 7u; k <= b; ++k) {
                    CHECK(M1::pop_wait() == k << 24);
                }
            }
        }
        CHECK(!Block::flag(5));
    }
    SUBCASE("uart_rx_mini: autopush at eight bits") {
        PioProgram<4> mini{};
        mini.code = {pio_wait(false, PioWaitOn::pin, 0), pio_delay(pio_set(PioSetTo::x, 7), 10),
                     pio_in(PioIn::pins, 1), pio_delay(pio_jmp(PioJmp::x_dec, 2), 6)};
        r.autopush = true;
        r.push_threshold = 8;
        go<M1>(mini, r);
        for (const uint32_t b : {0x55u, 0x00u, 0xFFu, 0x81u}) {
            M0::push(b);
        }
        for (const uint32_t b : {0x55u, 0x00u, 0xFFu, 0x81u}) {
            CHECK(M1::pop_wait() == b << 24);
        }
    }
    clean();
}

TEST_CASE("uart_rx samples twelve cycles after the start bit and drops a frame without its stop (11.6.4)") {
    power();
    SimPioPads::function(rx_pad, 0, SimPull::up);
    PioSmConfig r{};
    r.in_base = r.jmp_pin = rx_pad;
    go<M0>(pio_uart_rx_program, r);
    const SimPadName line = SimPio::pad(rx_pad);
    // One pulse, high only on the cycle the first data bit is sampled: the
    // level at the wire two cycles before the IN, which is "12 cycles incl
    // wait, set" after the start bit. The WAIT itself sees the start two
    // cycles late, and the two delays cancel.
    const auto bits_seen = [&](uint32_t high_at) {
        SimPads::drive(line, false);
        SimPio::run(high_at);
        SimPads::drive(line, true);
        SimPio::run(1);
        SimPads::drive(line, false);
        SimPio::run(8u * 9u + 4u - high_at - 1u);
        SimPads::drive(line, true);                          // the stop bit
        SimPio::run(20);
        return M0::pop_wait(10);
    };
    CHECK(bits_seen(12) == 1u << 24);
    CHECK(bits_seen(11) == 0u);
    CHECK(bits_seen(13) == 0u);
    CHECK(bits_seen(12 + 8 * 3) == 8u << 24);
    CHECK(!Block::flag(4));
    SimPads::drive(line, false);                             // a break
    SimPio::run(200);
    CHECK(M0::rx_empty());
    CHECK(Block::flag(4));                                   // "irq 4 rel" of machine 0
    clean();
}

TEST_CASE("Manchester: twelve cycles a bit, three words across (11.6.5)") {
    power();
    SimPioPads::function(tx_pad, 0);
    SimPads::join(SimPio::pad(tx_pad), SimPio::pad(rx_pad));
    SimPioPads::function(rx_pad, 0);
    constexpr PioSideSet s{.count = 2, .optional = true};
    PioProgram<6> t{};
    t.side = s;
    t.code = {pio_side_delay(pio_nop(), s, 0, 5), pio_side_delay(pio_jmp(PioJmp::always, 4), s, 1, 3),
              pio_side_delay(pio_nop(), s, 1, 5), pio_side_delay(pio_nop(), s, 0, 3),
              pio_out(PioOut::x, 1), pio_jmp(PioJmp::x_zero, 2)};
    PioProgram<6> r{};
    r.code = {pio_wait(false, PioWaitOn::pin, 0), pio_delay(pio_in(PioIn::y, 1), 8), pio_jmp(PioJmp::pin, 0),
              pio_wait(true, PioWaitOn::pin, 0), pio_delay(pio_in(PioIn::x, 1), 8), pio_jmp(PioJmp::pin, 0)};
    r.wrap_bottom = 3;
    PioSmConfig c{};
    c.sideset_base = tx_pad;
    c.autopull = true;
    c.fifo_join = PioFifoJoin::tx;
    PioSmConfig d{};
    d.in_base = d.jmp_pin = rx_pad;
    d.autopush = true;
    d.fifo_join = PioFifoJoin::rx;
    const auto at_t = Block::add(t);
    const auto at_r = Block::add(r);
    REQUIRE((at_t && at_r));
    M0::pin_directions(tx_pad, 1, true);
    REQUIRE(M0::init(t, *at_t, c));
    M0::exec(pio_jmp(PioJmp::always, static_cast<uint8_t>(*at_t + 4)));
    REQUIRE(M1::init(r, *at_r, d));
    M1::exec(pio_set(PioSetTo::x, 1));
    M1::exec(pio_set(PioSetTo::y, 0));
    M1::exec(pio_wait(true, PioWaitOn::pin, 0));             // stalls, and is still there when enabled
    M1::enable(true);
    M0::enable(true);
    for (const uint32_t w : {0u, 0x0FF0A55Au, 0x12345678u}) {
        M0::push(w);
    }
    REQUIRE(until(tx_pad, true));
    CHECK(levels(tx_pad, 24) == times(2, "111111000000"));   // two zeroes
    for (const uint32_t w : {0u, 0x0FF0A55Au, 0x12345678u}) {
        CHECK(M1::pop_wait() == w);
    }
    clean();
}

TEST_CASE("differential Manchester: sixteen cycles a bit, three words across (11.6.6)") {
    power();
    SimPioPads::function(tx_pad, 0);
    SimPads::join(SimPio::pad(tx_pad), SimPio::pad(rx_pad));
    SimPioPads::function(rx_pad, 0);
    constexpr PioSideSet s{.count = 2, .optional = true};
    PioProgram<10> t{};
    t.side = s;
    t.code = {pio_out(PioOut::x, 1), pio_side_delay(pio_jmp(PioJmp::x_zero, 4), s, 1, 6), pio_nop(),
              pio_side_delay(pio_jmp(PioJmp::always, 0), s, 0, 6), pio_delay(pio_jmp(PioJmp::always, 5), 7, s),
              pio_out(PioOut::x, 1), pio_side_delay(pio_jmp(PioJmp::x_zero, 9), s, 0, 6), pio_nop(),
              pio_side_delay(pio_jmp(PioJmp::always, 5), s, 1, 6), pio_delay(pio_jmp(PioJmp::always, 0), 7, s)};
    PioProgram<10> r{};
    r.code = {pio_delay(pio_wait(true, PioWaitOn::pin, 0), 11), pio_jmp(PioJmp::pin, 4), pio_in(PioIn::x, 1),
              pio_jmp(PioJmp::always, 0), pio_delay(pio_in(PioIn::y, 1), 1),
              pio_delay(pio_wait(false, PioWaitOn::pin, 0), 11), pio_jmp(PioJmp::pin, 9), pio_in(PioIn::y, 1),
              pio_jmp(PioJmp::always, 0), pio_delay(pio_in(PioIn::x, 1), 1)};
    r.wrap_bottom = 5;
    PioSmConfig c{};
    c.sideset_base = tx_pad;
    c.autopull = true;
    PioSmConfig d{};
    d.in_base = d.jmp_pin = rx_pad;
    d.autopush = true;
    const auto at_t = Block::add(t);
    const auto at_r = Block::add(r);
    REQUIRE((at_t && at_r));
    M0::pin_directions(tx_pad, 1, true);
    REQUIRE(M0::init(t, *at_t, c));
    M0::exec(pio_pull(false, true));                         // "a blocking pull so that we maintain the initial line state"
    REQUIRE(M1::init(r, *at_r, d));
    M1::exec(pio_set(PioSetTo::x, 1));
    M1::exec(pio_set(PioSetTo::y, 0));
    M1::enable(true);
    M0::enable(true);
    for (const uint32_t w : {0x0FF0A55Au, 0u, 0x12345678u}) {
        M0::push(w);
    }
    for (const uint32_t w : {0x0FF0A55Au, 0u, 0x12345678u}) {
        CHECK(M1::pop_wait() == w);
    }
    clean();
}

TEST_CASE("PWM: (period + 1) x 3 cycles, high for the level's share, the last level kept (11.6.8)") {
    power();
    SimPioPads::function(tx_pad, 0);
    PioSmConfig c{};
    c.sideset_base = tx_pad;
    const auto at = Block::add(pio_pwm_program);
    REQUIRE(at);
    M0::pin_directions(tx_pad, 1, true);
    REQUIRE(M0::init(pio_pwm_program, *at, c));
    constexpr uint32_t period = 9;
    M0::push(period);
    REQUIRE(M0::exec_wait(pio_pull(false, false)));
    REQUIRE(M0::exec_wait(pio_out(PioOut::isr, 32)));
    CHECK(m0().isr == period);
    for (const uint32_t level : {0u, 3u, 9u}) {
        M0::push(level);
        M0::enable(true);
        SimPio::run(200);
        REQUIRE(until(tx_pad, false));
        REQUIRE(until(tx_pad, true));
        // Three cycles a count and three instructions between two rounds:
        // the pin goes up on the count that equals the level, two cycles into
        // it, and down with the PULL of the next round.
        const uint32_t high = 3u * level + 2u;
        const uint32_t whole = 3u * (period + 1u) + 3u;
        CHECK(levels(tx_pad, 2 * whole) == times(2, times(high, "1") + times(whole - high, "0")));
    }
    clean();
}

TEST_CASE("addition: two words popped, their sum pushed (11.6.9)") {
    power();
    PioProgram<9> p{};
    p.code = {pio_pull(), pio_mov(PioMovTo::x, PioMovFrom::osr, PioMovOp::invert), pio_pull(),
              pio_mov(PioMovTo::y, PioMovFrom::osr), pio_jmp(PioJmp::always, 6), pio_jmp(PioJmp::x_dec, 6),
              pio_jmp(PioJmp::y_dec, 5), pio_mov(PioMovTo::isr, PioMovFrom::x, PioMovOp::invert), pio_push()};
    go<M0>(p, {});
    const std::array<std::array<uint32_t, 2>, 4> pairs{{{0, 0}, {5, 7}, {0xFFFF'FFFFu, 3}, {0x1234'5678u, 1000}}};
    for (const auto& [a, b] : pairs) {
        M0::push(a);
        M0::push(b);
        CHECK(M0::pop_wait() == a + b);
    }
    clean();
}

// =============================================================================
// 11.4: every form of the nine instructions, forced one at a time
// =============================================================================

TEST_CASE("JMP: the eight conditions, X-- and Y-- decremented either way (11.4.2)") {
    power();
    bare<M0>({.pull_threshold = 16});
    const auto taken = [](PioJmp cond) {
        M0::exec_wait(pio_jmp(PioJmp::always, 0));
        M0::exec_wait(pio_jmp(cond, 20));
        return m0().pc == 20u;
    };
    const auto xy = [](uint32_t x, uint32_t y) {
        set32<M0>(PioOut::x, x);
        set32<M0>(PioOut::y, y);
    };
    xy(0, 2);
    CHECK(taken(PioJmp::always));
    CHECK(taken(PioJmp::x_zero));
    CHECK(!taken(PioJmp::y_zero));
    CHECK(taken(PioJmp::x_ne_y));
    CHECK(taken(PioJmp::y_dec));
    CHECK(m0().y == 1u);
    CHECK(taken(PioJmp::y_dec));
    CHECK(!taken(PioJmp::y_dec));
    CHECK(m0().y == 0xFFFF'FFFFu);
    CHECK(!taken(PioJmp::x_dec));
    CHECK(m0().x == 0xFFFF'FFFFu);
    CHECK(!taken(PioJmp::x_ne_y));
    CHECK(!taken(PioJmp::x_zero));
    // !OSRE: bits still under the pull threshold.
    M0::exec_wait(pio_mov(PioMovTo::osr, PioMovFrom::null));
    CHECK(taken(PioJmp::osr_not_empty));
    M0::exec_wait(pio_out(PioOut::null, 15));
    CHECK(taken(PioJmp::osr_not_empty));
    M0::exec_wait(pio_out(PioOut::null, 1));
    CHECK(!taken(PioJmp::osr_not_empty));
    // PIN: EXECCTRL's own pin.
    REQUIRE(M0::configure({.jmp_pin = rx_pad}));
    SimPioPads::function(rx_pad, 0);
    CHECK(!taken(PioJmp::pin));
    SimPads::drive(SimPio::pad(rx_pad), true);
    SimPio::run(3);
    CHECK(taken(PioJmp::pin));
    clean();
}

TEST_CASE("WAIT: a GPIO, an IN-mapped pin, the branch pin and its neighbours (11.4.3)") {
    power();
    bare<M0>({.jmp_pin = 2, .in_base = 3});
    for (const uint8_t gpio : {2, 3, 4, 5}) {
        SimPioPads::function(gpio, 0);
    }
    const auto met = [](PioInstr i) {
        M0::exec(i);
        SimPio::run(5);
        const bool done = !M0::exec_stalled();
        M0::restart();                                       // "any stalled instruction written to SMx_INSTR"
        return done;
    };
    SimPads::drive(SimPio::pad(4), true);
    SimPio::run(3);
    CHECK(met(pio_wait(true, PioWaitOn::gpio, 4)));
    CHECK(!met(pio_wait(true, PioWaitOn::gpio, 5)));
    CHECK(met(pio_wait(false, PioWaitOn::gpio, 5)));
    CHECK(met(pio_wait(true, PioWaitOn::pin, 1)));           // 3 + 1
    CHECK(!met(pio_wait(true, PioWaitOn::pin, 2)));
    CHECK(met(pio_wait_jmppin(true, 2)));                    // 2 + 2
    CHECK(!met(pio_wait_jmppin(true, 3)));
    CHECK(met(pio_wait_jmppin(false)));
    clean();
}

TEST_CASE("IN: each source, both directions, the count saturating at 32 (11.4.4)") {
    power();
    bare<M0>({.in_shift_right = true});
    set32<M0>(PioOut::x, 0x1234'56ABu);
    set32<M0>(PioOut::y, 0x0000'00CDu);
    M0::exec_wait(pio_in(PioIn::x, 8));
    CHECK(m0().isr == 0xAB00'0000u);
    CHECK(m0().isr_count == 8u);
    M0::exec_wait(pio_in(PioIn::y, 8));
    CHECK(m0().isr == 0xCDAB'0000u);
    M0::exec_wait(pio_in(PioIn::null, 4));
    CHECK(m0().isr == 0x0CDA'B000u);
    M0::exec_wait(pio_in(PioIn::isr, 4));
    CHECK(m0().isr == 0x00CD'AB00u);
    M0::exec_wait(pio_in(PioIn::x, 32));
    CHECK(m0().isr == 0x1234'56ABu);
    CHECK(m0().isr_count == 32u);
    M0::exec_wait(pio_mov(PioMovTo::osr, PioMovFrom::y));
    M0::exec_wait(pio_in(PioIn::osr, 8));
    CHECK(m0().isr == 0xCD12'3456u);
    REQUIRE(M0::configure({.in_shift_right = false}));
    M0::restart();
    CHECK(m0().isr == 0u);                                   // "the contents of the input shift register"
    M0::exec_wait(pio_in(PioIn::x, 8));
    M0::exec_wait(pio_in(PioIn::y, 4));
    CHECK(m0().isr == 0x0000'0ABDu);
    clean();
}

TEST_CASE("the IN mapping: rotated by its base, masked above IN_COUNT (11.5.6.2)") {
    power();
    for (const uint8_t gpio : {2, 5, 31, 0}) {
        SimPioPads::function(gpio, 0);
        SimPads::drive(SimPio::pad(gpio), true);
    }
    SimPio::run(3);
    bare<M0>({.in_base = 2});
    M0::exec_wait(pio_mov(PioMovTo::x, PioMovFrom::pins));
    CHECK(m0().x == ((1u << 0) | (1u << 3) | (1u << 29) | (1u << 30)));
    REQUIRE(M0::configure({.in_count = 3, .in_base = 2}));
    M0::exec_wait(pio_mov(PioMovTo::x, PioMovFrom::pins));
    CHECK(m0().x == 1u);
    // The window moved to GPIO16..47: GPIO31 is its 15.
    REQUIRE(Block::gpio_base(16));
    CHECK(Block::pin_index(31) == 15);
    CHECK(!Block::pin_index(5));
    REQUIRE(M0::configure({}));
    M0::exec_wait(pio_mov(PioMovTo::x, PioMovFrom::pins));
    CHECK(m0().x == 1u << 15);
    clean();
}

TEST_CASE("OUT: each destination, both directions; OUT ISR sets the count (11.4.5)") {
    power();
    bare<M0>({.out_shift_right = false});
    M0::push(0xABCD'EF12u);
    M0::exec_wait(pio_pull());
    M0::exec_wait(pio_out(PioOut::x, 8));
    M0::exec_wait(pio_out(PioOut::y, 4));
    CHECK(m0().x == 0xABu);
    CHECK(m0().y == 0xCu);
    M0::exec_wait(pio_out(PioOut::isr, 12));
    CHECK(m0().isr == 0xDEFu);
    CHECK(m0().isr_count == 12u);
    CHECK(m0().osr_count == 24u);
    M0::exec_wait(pio_out(PioOut::pc, 8));
    CHECK(m0().pc == 0x12u);
    REQUIRE(M0::configure({.out_shift_right = true}));
    M0::push(0xABCD'EF12u);
    M0::exec_wait(pio_pull());
    M0::exec_wait(pio_out(PioOut::null, 4));
    M0::exec_wait(pio_out(PioOut::x, 12));
    CHECK(m0().x == 0xEF1u);
    clean();
}

TEST_CASE("OUT, SET and MOV on pins and directions; the enable bit in the data (11.4.5, 11.4.10, 11.4.12)") {
    power();
    PioSmConfig c{};
    c.out_base = 30;
    c.out_count = 4;                                         // 30, 31, 0, 1
    c.set_base = 8;
    c.set_count = 3;
    bare<M0>(c);
    set32<M0>(PioOut::pins, 0xFFFF'FFF5u);
    CHECK(Block::pad_out() == ((1u << 30) | (1u << 0)));
    M0::exec_wait(pio_mov(PioMovTo::pindirs, PioMovFrom::null, PioMovOp::invert));
    CHECK(Block::pad_oe() == 0xC000'0003u);
    M0::exec_wait(pio_set(PioSetTo::pins, 0b11110));
    CHECK((Block::pad_out() & 0xFF00u) == 0x0600u);
    M0::exec_wait(pio_set(PioSetTo::pindirs, 0b101));
    CHECK((Block::pad_oe() & 0xFF00u) == 0x0500u);
    M0::exec_wait(pio_mov(PioMovTo::pins, PioMovFrom::null));
    CHECK(Block::pad_out() == 0x0600u);
    c.inline_out_enable = true;
    c.out_enable_bit = 7;
    REQUIRE(M0::configure(c));
    set32<M0>(PioOut::pins, 0x0Fu);
    CHECK(Block::pad_out() == 0x0600u);                      // the enable bit is low: nothing written
    set32<M0>(PioOut::pins, 0x8Fu);
    CHECK(Block::pad_out() == (0xC000'0003u | 0x0600u));
    clean();
}

TEST_CASE("OUT_STICKY: the last write held against another machine until it is let go (11.7)") {
    power();
    PioSmConfig c{};
    c.set_base = 8;
    c.set_count = 1;
    bare<M0>(c);
    c.out_sticky = true;
    bare<M1>(c);
    M1::exec_wait(pio_set(PioSetTo::pins, 1));
    M0::exec_wait(pio_set(PioSetTo::pins, 0));
    SimPio::run(2);
    CHECK(Block::pad_out() == 1u << 8);                      // machine 1 writes it again every cycle
    M1::restart();
    M0::exec_wait(pio_set(PioSetTo::pins, 0));
    SimPio::run(2);
    CHECK(Block::pad_out() == 0u);
    clean();
}

TEST_CASE("MOV: invert and reverse; ISR reads empty and OSR full after it; EXEC and PC (11.4.10)") {
    power();
    bare<M0>();
    set32<M0>(PioOut::x, 0x8000'0F01u);
    M0::exec_wait(pio_mov(PioMovTo::y, PioMovFrom::x, PioMovOp::invert));
    CHECK(m0().y == 0x7FFF'F0FEu);
    M0::exec_wait(pio_mov(PioMovTo::y, PioMovFrom::x, PioMovOp::reverse));
    CHECK(m0().y == 0x80F0'0001u);
    M0::exec_wait(pio_in(PioIn::x, 5));
    M0::exec_wait(pio_mov(PioMovTo::isr, PioMovFrom::x));
    CHECK(m0().isr_count == 0u);
    M0::exec_wait(pio_out(PioOut::null, 5));
    M0::exec_wait(pio_mov(PioMovTo::osr, PioMovFrom::isr));
    CHECK(m0().osr == 0x8000'0F01u);
    CHECK(m0().osr_count == 0u);
    set32<M0>(PioOut::x, 13);
    M0::exec_wait(pio_mov(PioMovTo::pc, PioMovFrom::x));
    CHECK(m0().pc == 13u);
    clean();
}

TEST_CASE("OUT EXEC: the executee on the next cycle, its delay kept, the OUT's own ignored (11.4.5)") {
    power();
    SimPioPads::function(tx_pad, 0);
    PioSmConfig c{};
    c.set_base = tx_pad;
    c.set_count = 1;
    PioProgram<3> p{};
    p.code = {pio_delay(pio_out(PioOut::exec, 16), 9), pio_set(PioSetTo::pins, 0), pio_jmp(PioJmp::always, 2)};
    const auto at = Block::add(p);
    REQUIRE(at);
    M0::pin_directions(tx_pad, 1, true);
    REQUIRE(M0::init(p, *at, c));
    M0::push(pio_delay(pio_set(PioSetTo::pins, 1), 4));
    M0::exec_wait(pio_pull());
    M0::enable(true);
    const uint64_t from = SimPio::edges();
    REQUIRE(until(tx_pad, true));
    CHECK(SimPio::edges() - from <= 2u);                     // not the nine cycles of the OUT's delay
    CHECK(levels(tx_pad, 10) == "1111100000");               // the SET and its four
    clean();
}

TEST_CASE("PUSH and PULL: IFFULL, IFEMPTY, blocking or not (11.4.6, 11.4.7)") {
    power();
    bare<M0>({.pull_threshold = 8, .push_threshold = 8});
    set32<M0>(PioOut::x, 0xCAFEu);
    M0::exec_wait(pio_in(PioIn::x, 7));
    M0::exec_wait(pio_push(true, true));
    CHECK(M0::rx_empty());                                   // seven bits: not full
    M0::exec_wait(pio_in(PioIn::x, 1));
    M0::exec_wait(pio_push(true, true));
    CHECK(M0::rx_level() == 1u);
    CHECK(m0().isr_count == 0u);
    for (uint32_t i = 0; i < 3; ++i) {
        M0::exec_wait(pio_push());
    }
    CHECK(M0::rx_full());
    CHECK(!M0::rx_stalled());
    M0::exec_wait(pio_in(PioIn::x, 8));
    M0::exec_wait(pio_push(false, false));
    CHECK(m0().isr == 0u);                                   // "still cleared to all-zeroes"
    CHECK(M0::rx_level() == 4u);
    CHECK(M0::rx_stalled());                                 // "to indicate data was lost"
    M0::clear_fifo_debug();
    CHECK(!M0::rx_stalled());
    M0::exec(pio_push());
    SimPio::run(5);
    CHECK(M0::exec_stalled());
    (void)M0::pop();
    CHECK(!M0::exec_stalled());

    M0::exec_wait(pio_pull(false, false));
    CHECK(m0().osr == 0xCAFEu);                              // "has the same effect as MOV OSR, X"
    CHECK(!M0::tx_stalled());
    M0::push(0x1111u);
    M0::exec_wait(pio_out(PioOut::null, 7));
    M0::exec_wait(pio_pull(true, true));
    CHECK(M0::tx_level() == 1u);                             // seven bits out: not empty
    M0::exec_wait(pio_out(PioOut::null, 1));
    M0::exec_wait(pio_pull(true, true));
    CHECK(m0().osr == 0x1111u);
    M0::exec(pio_pull());
    SimPio::run(5);
    CHECK(M0::exec_stalled());
    CHECK(M0::tx_stalled());
    M0::push(0x2222u);
    SimPio::run(1);
    CHECK(!M0::exec_stalled());
    CHECK(m0().osr == 0x2222u);
    clean();
}

TEST_CASE("PULL under autopull: nothing when the OSR is full, a fence when it is not (11.5.4.2)") {
    power();
    bare<M0>({.autopull = true});
    M0::push(0xAAAAu);
    M0::push(0xBBBBu);
    M0::exec_wait(pio_nop());                                // any cycle that is no OUT's fills the OSR
    CHECK(m0().osr == 0xAAAAu);
    M0::exec_wait(pio_pull());
    CHECK(m0().osr == 0xAAAAu);
    CHECK(M0::tx_level() == 1u);
    clean();
}

TEST_CASE("autopush: at the threshold, the shift done once however long it stalls (11.5.4.1)") {
    power();
    bare<M0>({.push_threshold = 16, .in_shift_right = false, .autopush = true});
    set32<M0>(PioOut::x, 0x5Au);
    for (uint32_t i = 0; i < 4; ++i) {
        M0::exec_wait(pio_in(PioIn::x, 8));
        CHECK(M0::rx_level() == i);
        M0::exec_wait(pio_in(PioIn::x, 8));
        CHECK(M0::rx_level() == i + 1u);
    }
    M0::exec_wait(pio_in(PioIn::x, 8));
    M0::exec(pio_in(PioIn::x, 8));
    SimPio::run(7);
    CHECK(M0::exec_stalled());
    CHECK(M0::rx_stalled());
    for (uint32_t i = 0; i < 5; ++i) {
        CHECK(M0::pop_wait() == 0x5A5Au);
    }
    CHECK(M0::rx_empty());
    clean();
}

TEST_CASE("PUT and GET: the receive FIFO as four registers (11.4.8, 11.4.9)") {
    power();
    bare<M0>({.fifo_join = PioFifoJoin::rx_put});
    set32<M0>(PioOut::x, 77);
    M0::exec_wait(pio_mov(PioMovTo::isr, PioMovFrom::x));
    M0::exec_wait(pio_put(2));
    CHECK(m0().isr == 0u);
    CHECK(M0::cell(2) == 77u);
    M0::exec_wait(pio_set(PioSetTo::y, 7));
    M0::exec_wait(pio_mov(PioMovTo::isr, PioMovFrom::x));
    M0::exec_wait(pio_put_y());
    CHECK(M0::cell(3) == 77u);                               // the two low bits of Y
    bare<M1>({.fifo_join = PioFifoJoin::rx_get});
    M1::cell(1, 0x1234u);
    M1::exec_wait(pio_get(1));
    CHECK(SimPio::machine(0, 1).osr == 0x1234u);
    CHECK(SimPio::machine(0, 1).osr_count == 0u);
    clean();
    M1::exec_wait(pio_put(1));
    CHECK(SimBus::take_breaches().size() == 1u);
}

TEST_CASE("IRQ: raised, waited for, cleared; whose flag the scope names (11.4.11)") {
    power();
    bare<SimPioSm<0, 2>>();
    using M2 = SimPioSm<0, 2>;
    const auto flags = [] {
        const std::array<uint8_t, 3> all{SimPioBlock<0>::flags(), SimPioBlock<1>::flags(), SimPioBlock<2>::flags()};
        SimPioBlock<0>::clear_flags(0xFF);
        SimPioBlock<1>::clear_flags(0xFF);
        SimPioBlock<2>::clear_flags(0xFF);
        return all;
    };
    using Three = std::array<uint8_t, 3>;
    M2::exec_wait(pio_irq(5));
    CHECK(flags() == Three{0x20, 0, 0});
    M2::exec_wait(pio_irq(3, false, false, PioIrqScope::relative));
    CHECK(flags() == Three{0x02, 0, 0});                     // 3 + 2, modulo four
    M2::exec_wait(pio_irq(6, false, false, PioIrqScope::relative));
    CHECK(flags() == Three{0x10, 0, 0});                     // "Bit 2 is unaffected"
    M2::exec_wait(pio_irq(1, false, false, PioIrqScope::next));
    CHECK(flags() == Three{0, 0x02, 0});
    M2::exec_wait(pio_irq(1, false, false, PioIrqScope::prev));
    CHECK(flags() == Three{0, 0, 0x02});                     // PIO0's previous is PIO2

    Block::raise_flags(0x0F);
    M2::exec_wait(pio_irq(2, true));
    CHECK(Block::flags() == 0x0Bu);
    M2::exec_wait(pio_wait_irq(true, 0));
    CHECK(Block::flags() == 0x0Au);                          // a WAIT 1 clears what it waited for
    M2::exec_wait(pio_wait_irq(false, 0));
    CHECK(Block::flags() == 0x0Au);
    (void)flags();

    M2::exec(pio_irq(4, false, true));                       // set, and wait for the fall
    SimPio::run(5);
    CHECK(M2::exec_stalled());
    CHECK(Block::flag(4));
    Block::clear_flags(0x10);
    CHECK(!M2::exec_stalled());
    CHECK(!Block::flag(4));
    clean();
}

TEST_CASE("one machine's flag is seen by another, in its block or the next, on the following cycle (11.4.11)") {
    power();
    SimPioPads::function(tx_pad, 0);
    PioSmConfig c{};
    c.set_base = tx_pad;
    c.set_count = 1;
    PioProgram<3> caller{};
    caller.code = {pio_set(PioSetTo::pins, 1), pio_irq(3), pio_jmp(PioJmp::always, 2)};
    PioProgram<3> answer{};
    answer.code = {pio_wait_irq(true, 3), pio_set(PioSetTo::pins, 0), pio_jmp(PioJmp::always, 2)};
    go<M1>(answer, c);
    go<M0>(caller, c, 1);
    // SET, IRQ, then the WAIT one cycle after the IRQ, the answer's SET: the
    // pin is high three cycles.
    REQUIRE(until(tx_pad, true));
    CHECK(levels(tx_pad, 6) == "111000");
    clean();
}

TEST_CASE("MOV x, STATUS: a FIFO's level under N, or a flag (11.4.10, 11.7)") {
    power();
    const auto status = [] {
        M0::exec_wait(pio_mov(PioMovTo::x, PioMovFrom::status));
        return m0().x;
    };
    bare<M0>({.status_select = PioStatus::tx_level, .status_n = 2});
    M0::push(1);
    CHECK(status() == 0xFFFF'FFFFu);
    M0::push(1);
    CHECK(status() == 0u);
    bare<M0>({.status_select = PioStatus::rx_level, .status_n = 1});
    CHECK(status() == 0xFFFF'FFFFu);
    M0::exec_wait(pio_push());
    CHECK(status() == 0u);
    bare<M0>({.status_select = PioStatus::irq_flag, .status_n = pio_status_irq(6, PioStatusIrq::next)});
    CHECK(status() == 0u);
    SimPioBlock<1>::raise_flags(0x40);
    CHECK(status() == 0xFFFF'FFFFu);
    clean();
}

// =============================================================================
// The FIFOs, the pins' order, the synchronizer, the clocks, the DMA
// =============================================================================

TEST_CASE("the joins: eight one way, the other full and empty at once; a change of join empties both (11.5.3)") {
    power();
    bare<M0>({.fifo_join = PioFifoJoin::tx});
    for (uint32_t i = 0; i < 8; ++i) {
        CHECK(!M0::tx_full());
        M0::push(i);
    }
    CHECK(M0::tx_full());
    CHECK((M0::rx_full() && M0::rx_empty()));
    REQUIRE(M0::configure({.fifo_join = PioFifoJoin::rx}));
    CHECK((M0::tx_full() && M0::tx_empty()));
    for (uint32_t i = 0; i < 8; ++i) {
        CHECK(!M0::rx_full());
        M0::exec_wait(pio_push());
    }
    CHECK(M0::rx_full());
    REQUIRE(M0::configure({}));
    CHECK(M0::rx_empty());
    CHECK(M0::tx_empty());
    clean();
}

TEST_CASE("the highest machine wins a pin; a side-set beats the same machine's SET (11.5.6.1)") {
    power();
    PioSmConfig c{};
    c.set_base = c.sideset_base = tx_pad;
    c.set_count = 1;
    SimPioPads::function(tx_pad, 0);
    SUBCASE("two machines in step") {
        PioProgram<1> low{};
        low.code = {pio_set(PioSetTo::pins, 0)};
        PioProgram<1> high{};
        high.code = {pio_set(PioSetTo::pins, 1)};
        go<M0>(high, c, 1);
        go<M1>(low, c);
        SimPio::run(4);
        CHECK(levels(tx_pad, 8) == times(8, "0"));
        M1::enable(false);
        SimPio::run(1);
        CHECK(levels(tx_pad, 8) == times(8, "1"));
    }
    SUBCASE("one instruction, both mappings") {
        constexpr PioSideSet s{.count = 1};
        PioProgram<1> p{};
        p.side = s;
        p.code = {pio_side_delay(pio_set(PioSetTo::pins, 0), s, 1)};
        go<M0>(p, c, 1);
        SimPio::run(4);
        CHECK(levels(tx_pad, 8) == times(8, "1"));
    }
    SUBCASE("a side-set of directions") {
        constexpr PioSideSet s{.count = 1, .pindirs = true};
        PioProgram<2> p{};
        p.side = s;
        p.code = {pio_side_delay(pio_nop(), s, 1), pio_side_delay(pio_nop(), s, 0)};
        SimPads::configure(SimPio::pad(tx_pad), SimPadMode::function, SimPull::up, false, 6);
        go<M0>(p, c);                                        // the level low, the pull high: an open drain
        REQUIRE(until(tx_pad, true));
        CHECK(levels(tx_pad, 8) == times(4, "10"));
    }
    clean();
}

TEST_CASE("side-set takes place on a stalled instruction's first cycle, its delay after the stall (11.2.5)") {
    power();
    SimPioPads::function(tx_pad, 0);
    constexpr PioSideSet s{.count = 1};
    PioProgram<2> p{};
    p.side = s;
    p.code = {pio_side_delay(pio_nop(), s, 0), pio_side_delay(pio_pull(), s, 1, 3)};
    PioSmConfig c{};
    c.sideset_base = tx_pad;
    go<M0>(p, c, 1);
    REQUIRE(until(tx_pad, true));
    SimPio::run(50);
    CHECK(levels(tx_pad, 4) == "1111");
    M0::push(1);
    REQUIRE(until(tx_pad, false));
    M0::push(2);                                             // it waits in the FIFO: no stall now
    M0::push(3);
    REQUIRE(until(tx_pad, true));
    CHECK(levels(tx_pad, 13) == "1111011110111");             // one cycle and three of delay, then the NOP
    clean();
}

TEST_CASE("a machine sent out of a stall is on the first cycle of its next instruction, side-set and all (11.2.5)") {
    power();
    SimPioPads::function(tx_pad, 0);
    constexpr PioSideSet s{.count = 1};
    PioProgram<2> p{};
    p.side = s;
    p.code = {pio_side_delay(pio_wait(true, PioWaitOn::gpio, 20), s, 0), pio_side_delay(pio_wait(true, PioWaitOn::gpio, 20), s, 1)};
    PioSmConfig c{};
    c.sideset_base = tx_pad;
    const uint8_t at = go<M0>(p, c, 1);
    SimPio::run(10);
    CHECK(levels(tx_pad, 4) == "0000");
    REQUIRE(M0::exec_wait(pio_jmp(PioJmp::always, static_cast<uint8_t>(at + 1u))));
    SimPio::run(1);
    CHECK(levels(tx_pad, 4) == "1111");
    REQUIRE(M0::exec_wait(pio_jmp(PioJmp::always, at)));                  // and back, from the second's stall
    SimPio::run(1);
    CHECK(levels(tx_pad, 4) == "0000");
    // An instruction forced in that does not jump leaves the stall as it was.
    REQUIRE(M0::exec_wait(pio_side_delay(pio_set(PioSetTo::x, 5), s, 1)));
    CHECK(levels(tx_pad, 4) == "1111");
    CHECK(m0().pc == at);
    REQUIRE(M0::exec_wait(pio_jmp(PioJmp::always, at)));
    SimPio::run(1);
    CHECK(levels(tx_pad, 2) == "00");
    // One that hands over another instruction starts that one, side-set too.
    set32<M0>(PioOut::x, pio_side_delay(pio_wait(true, PioWaitOn::gpio, 20), s, 1));
    REQUIRE(M0::exec_wait(pio_mov(PioMovTo::exec, PioMovFrom::x)));
    SimPio::run(1);
    CHECK(levels(tx_pad, 4) == "1111");
    clean();
}

TEST_CASE("a block's reset lets go of its wires, in whichever window of pads it stood (9.4, 11.5.6)") {
    for (const uint8_t base : {uint8_t{0}, uint8_t{16}}) {
        for (const uint32_t pads : {0u, 14'000u}) {
            power({.pads_ps = pads});
            REQUIRE(Block::gpio_base(base));
            const uint8_t pin = base == 0u ? uint8_t{5} : uint8_t{40};
            SimPioPads::function(pin, 0, SimPull::down);
            M0::pin_levels(static_cast<uint8_t>(pin - base), 1, true);
            M0::pin_directions(static_cast<uint8_t>(pin - base), 1, true);
            SimPio::run(5);
            CHECK(SimPads::level(SimPio::pad(pin)));
            REQUIRE(Block::reset());
            SimPio::run(5);
            CHECK(!SimPads::level(SimPio::pad(pin)));                     // the pull has it
            CHECK(!SimPioPads::read(pin));
            clean();
        }
    }
    // The window moved under an output: pin 5 is GPIO5 and then GPIO21.
    power();
    SimPioPads::function(5, 0, SimPull::down);
    SimPioPads::function(21, 0, SimPull::down);
    M0::pin_levels(5, 1, true);
    M0::pin_directions(5, 1, true);
    SimPio::run(5);
    CHECK(SimPads::level(SimPio::pad(5)));
    REQUIRE(Block::gpio_base(16));
    SimPio::run(5);
    CHECK(!SimPads::level(SimPio::pad(5)));
    CHECK(SimPads::level(SimPio::pad(21)));
    CHECK(SimPioPads::read(21));
    clean();
}

TEST_CASE("an input is two cycles old; bypassed, it is not (11.5.6.3)") {
    power();
    SimPioPads::function(tx_pad, 0);
    SimPioPads::function(rx_pad, 0);
    PioProgram<2> p{};
    p.code = {pio_wait(true, PioWaitOn::pin, 0), pio_set(PioSetTo::pins, 1)};
    p.wrap_bottom = 1;
    PioSmConfig c{};
    c.in_base = rx_pad;
    c.set_base = tx_pad;
    c.set_count = 1;
    go<M0>(p, c, 1);
    SimPio::run(10);
    // The wire moves after an edge. The next edge takes it into the first
    // flip-flop, the second into the second, the third edge's WAIT sees it,
    // the fourth writes the pin.
    SUBCASE("through the flip-flops") {
        SimPads::drive(SimPio::pad(rx_pad), true);
        CHECK(levels(tx_pad, 6) == "000011");
    }
    SUBCASE("bypassed") {
        Block::sync_bypass(1u << rx_pad);
        SimPads::drive(SimPio::pad(rx_pad), true);
        CHECK(levels(tx_pad, 6) == "001111");
    }
    clean();
}

TEST_CASE("two clocks: the same wave seen on buses of 64, 170 and 250 MHz, and off by 0.3 %") {
    for (const uint32_t bus : {64'000'000u, 170'000'000u, 250'000'000u}) {
        for (const int32_t ppm : {0, 3000, -3000}) {
            power({.sys_hz = 150'000'000, .bus_hz = bus, .off_ppm = ppm, .phase = 77});
            SimPioPads::function(tx_pad, 0);
            PioSmConfig c{};
            c.set_base = tx_pad;
            c.set_count = 1;
            c.clock = {10, 0};
            go<M0>(pio_square_wave_program, c, 1);           // 150 MHz / 40 = 3.75 MHz
            const auto fall = [](uint32_t which) {           // the bus cycle of the pad's fall number `which`
                while (SimPads::falls(SimPio::pad(tx_pad)) < which) {
                    SimBus::advance(1);
                }
                return SimBus::now();
            };
            const uint64_t from = fall(1);
            (void)fall(1001);
            const double want = 1000.0 * 40.0 * bus / 150e6 / (1.0 + ppm * 1e-6);
            CHECK(std::abs(static_cast<double>(SimBus::now() - from) - want) <= 1.0);   // the bus's own grain
            clean();
        }
    }
}

TEST_CASE("the DMA: a word every cycle through a joined FIFO, none lost, the channel's count (12.6.4)") {
    power();
    std::vector<uint32_t> out(500);
    std::vector<uint32_t> in(500);
    for (uint32_t i = 0; i < out.size(); ++i) {
        out[i] = i * 0x0101'0101u + 1u;
    }
    SUBCASE("through one machine, two cycles a word, both directions") {
        PioProgram<2> p{};
        p.code = {pio_out(PioOut::x, 32), pio_in(PioIn::x, 32)};
        PioSmConfig c{};
        c.autopull = c.autopush = true;
        go<M0>(p, c);
        const uint64_t from = SimPio::edges();
        SimPioDma<1>::collect<M0>(in.data(), 500);
        SimPioDma<0>::feed<M0>(out.data(), 500);
        while (SimPioDma<1>::left() != 0u) {
        }
        CHECK(in == out);
        // The two channels share one transfer a cycle and the machine wants
        // one a cycle of each kind every two: nothing to spare, and none
        // needed. The rest is the start and the end.
        CHECK(SimPio::edges() - from <= 1000u + 30u);
        CHECK(SimPioDma<0>::left() == 0u);
        SimPioDma<0>::stop();
        SimPioDma<1>::stop();
    }
    SUBCASE("a sampler at one word a cycle") {
        PioProgram<1> p{};
        p.code = {pio_in(PioIn::y, 32)};
        PioSmConfig c{};
        c.autopush = true;
        c.fifo_join = PioFifoJoin::rx;
        SimPioDma<3>::collect<M0>(in.data(), 500);
        go<M0>(p, c);
        const uint64_t from = SimPio::edges();
        SimPio::run(500 + SimPio::dma_latency);
        CHECK(SimPioDma<3>::left() <= 2u);
        CHECK(SimPio::edges() - from <= 510u);
        SimPio::run(5);
        CHECK(SimPioDma<3>::left() == 0u);
        M0::enable(false);
        SimPioDma<3>::stop();
    }
    clean();
}

TEST_CASE("what the model calls a breach") {
    power();
    PioProgram<2> p{};
    p.code = {pio_nop(), pio_jmp(PioJmp::always, 0)};
    SUBCASE("a machine enabled with its program not loaded") {
        REQUIRE(M0::init(p, 4, {}));
        M0::enable(true);
        SimPio::run(3);
        CHECK(!SimBus::take_breaches().empty());
    }
    SUBCASE("a program that runs off its end") {
        p.code[1] = pio_jmp(PioJmp::always, 9);
        go<M0>(p, {});
        SimPio::run(10);
        REQUIRE(SimBus::breaches().size() == 1u);
        CHECK(SimBus::take_breaches()[0].find("address 9") != std::string::npos);
    }
    SUBCASE("a FIFO written when full, read when empty") {
        bare<M0>();
        for (uint32_t i = 0; i < 5; ++i) {
            M0::push(i);
        }
        CHECK(M0::tx_overflowed());
        CHECK(SimBus::take_breaches().size() == 1u);
        (void)M0::pop();
        CHECK(M0::rx_underflowed());
        CHECK(SimBus::take_breaches().size() == 1u);
        M0::exec_wait(pio_pull());
        CHECK(m0().osr == 0u);                               // the overflow lost the new word, not the old
    }
    SUBCASE("a pad driven from two sides") {
        SimPioPads::function(tx_pad, 0);
        SimPads::drive(SimPio::pad(tx_pad), true);
        M0::pin_directions(tx_pad, 1, true);
        SimPio::run(1);
        CHECK(SimBus::take_breaches().size() == 1u);
    }
    SUBCASE("the processor at a FIFO a channel serves") {
        std::array<uint32_t, 1> word{};
        SimPioDma<0>::collect<M0>(word.data(), 1);
        bare<M0>();
        M0::exec_wait(pio_push());
        (void)M0::pop();
        CHECK(!SimBus::take_breaches().empty());
        SimPioDma<0>::stop();
    }
}

TEST_CASE("the instruction memory: placed first fit, JMPs moved, refused over a used slot") {
    power();
    PioProgram<20> big{};
    big.code.fill(pio_nop());
    PioProgram<3> small{};
    small.code = {pio_nop(), pio_nop(), pio_jmp(PioJmp::always, 1)};
    CHECK(Block::add(big) == 0);
    CHECK(Block::add(small) == 20);
    CHECK(!Block::add(big));
    CHECK(!Block::load(small, 22));
    REQUIRE(M0::init(small, 20, {}));
    M0::enable(true);
    for (uint32_t i = 0; i < 10; ++i) {
        SimPio::run(1);
        CHECK(m0().pc >= 20u);
    }
    M0::enable(false);
    Block::unload(0, 20);
    CHECK(Block::add(small) == 0);
    clean();
}

// =============================================================================
// What silicon measured: how fast a PIO SPI client is read
// =============================================================================

namespace {

/// A host that makes sixteen-bit frames in mode 0, by the test's own hand:
/// SCK low, MISO sampled at the rising edge's instant. The half period is in
/// picoseconds and the bus counts them in 1/16 ns.
constexpr uint32_t bus_hz = 2'000'000'000;   // half a nanosecond a cycle

/// The bits read wrong of `frames` frames.
uint32_t read_client(uint32_t sys_hz, uint32_t half_ps, uint32_t phase, uint32_t frames) {
    constexpr uint8_t sck = 2;
    constexpr uint8_t miso = 3;
    constexpr uint8_t mosi = 4;
    constexpr uint8_t cs = 5;
    power({.sys_hz = sys_hz, .bus_hz = bus_hz, .phase = phase, .pads_ps = sim_pio_measured_pads_ps});
    for (const uint8_t gpio : {sck, miso, mosi, cs}) {
        SimPioPads::function(gpio, 0);
    }
    SimPads::drive(SimPio::pad(cs), true);
    SimPads::drive(SimPio::pad(sck), false);
    SimPads::drive(SimPio::pad(mosi), false);
    // The client of the RP2040's bench, mode 0: the first bit before the
    // select, then a bit out after each falling edge.
    PioProgram<6> p{};
    p.code = {pio_out(PioOut::pins, 1), pio_wait(false, PioWaitOn::gpio, cs), pio_wait(true, PioWaitOn::gpio, sck),
              pio_in(PioIn::pins, 1), pio_wait(false, PioWaitOn::gpio, sck), pio_out(PioOut::pins, 1)};
    p.wrap_bottom = 2;
    PioSmConfig c{};
    c.autopull = c.autopush = true;
    c.pull_threshold = c.push_threshold = 16;
    c.out_shift_right = c.in_shift_right = false;
    c.out_base = miso;
    c.out_count = 1;
    c.in_base = mosi;
    go<M0>(p, c, 1, miso);
    const auto word = [](uint32_t i) { return (i * 0x9E37u + 0x1234u) & 0xFFFFu; };
    double at = 0;
    const auto until_ps = [&](double ps) {
        const uint64_t cycle = static_cast<uint64_t>(ps * (bus_hz / 1e12)) + 1'000'000u;
        if (cycle > SimBus::now()) {
            SimBus::advance(cycle - SimBus::now());
        }
    };
    M0::push(word(0) << 16);
    M0::push(word(1) << 16);
    until_ps(0);
    SimPads::drive(SimPio::pad(cs), false);
    at += 1'000'000;
    until_ps(at);
    uint32_t wrong = 0;
    for (uint32_t f = 0; f < frames; ++f) {
        uint32_t got = 0;
        for (uint32_t b = 0; b < 16; ++b) {
            SimPads::drive(SimPio::pad(mosi), ((word(f + 7) >> (15 - b)) & 1u) != 0u);
            at += half_ps;
            until_ps(at);
            got = (got << 1) | (SimPads::level(SimPio::pad(miso)) ? 1u : 0u);   // the host's sample, then its edge
            SimPads::drive(SimPio::pad(sck), true);
            at += half_ps;
            until_ps(at);
            SimPads::drive(SimPio::pad(sck), false);
        }
        wrong += static_cast<uint32_t>(__builtin_popcount(got ^ word(f)));
        M0::push(word(f + 2) << 16);
        CHECK(M0::pop_wait(1000) == word(f + 7));            // the client hears the host at all these rates
        at = std::max(at, static_cast<double>(SimBus::now() - 1'000'000u) / (bus_hz / 1e12)) + 5000;
    }
    return wrong;
}
/// Of 32 places of the client's clock against the host's, those with every
/// bit exact.
uint32_t exact_phases(uint32_t sys_hz, uint32_t half_ps) {
    uint32_t exact = 0;
    // clk_sys against half a nanosecond: the phase steps through one cycle
    // of clk_sys, in 1/256 of half a nanosecond.
    const double cycle = 1e12 / sys_hz / 500.0 * 256.0;
    for (uint32_t k = 0; k < 32; ++k) {
        exact += read_client(sys_hz, half_ps, static_cast<uint32_t>(cycle * k / 32.0), 3) == 0u ? 1u : 0u;
    }
    return exact;
}

} // namespace

TEST_CASE("the SPI client's ceiling is the one measured on silicon (docs/rp2040/spi.md, docs/rp2350/spi.md)") {
    // The one place where a verdict turns on the pads' figure, because here the
    // figure is what is judged, against those four measurements.
    // clk_sys at 125 MHz: exact at 10.7 MHz of SCK, wrong in most runs at 12.5.
    CHECK(exact_phases(125'000'000, 46'667) == 32u);
    const uint32_t at_12_5 = exact_phases(125'000'000, 40'000);
    CHECK(at_12_5 < 16u);
    // clk_sys at 150 MHz: exact at 10.4 MHz, some runs lost at 12.5, all at 15.6.
    CHECK(exact_phases(150'000'000, 48'000) == 32u);
    const uint32_t faster = exact_phases(150'000'000, 40'000);
    CHECK(faster > at_12_5);
    CHECK(faster < 32u);
    CHECK(exact_phases(150'000'000, 32'000) == 0u);
    MESSAGE("exact at 12.5 MHz: " << at_12_5 << " places of 32 at 125 MHz, " << faster << " at 150 MHz");
    clean();
}
