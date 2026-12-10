// Host tests for the Synopsys DesignWare I2C driver
// (brio/dw_apb_i2c/i2c.hpp) over a chip that is not a chip: two register
// blocks in RAM with a modelled wire under their pads
// (brio/host/sim_dw_apb_i2c.hpp). What is judged here is what a bench
// cannot see cheaply - the exact WORDS a bring-up leaves in the block,
// the ORDER of the acts that make it, the entry a tenure ends with - and
// what a bench cannot stage at all: a block that will not disable, an
// abort of every reason, and a client that releases SDA on the n-th
// hand-driven pulse.
// Run with: ctest --preset host (or ctest --preset host -R test_dw_apb_i2c)

#define DOCTEST_CONFIG_IMPLEMENT_WITH_MAIN
#include <doctest.h>

#include <stdint.h>

#include "dw_apb_i2c/i2c.hpp"
#include "host/sim_dw_apb_i2c.hpp"

using namespace brio;

namespace {

using Clock = SimDwApbI2cClock<125'000'000>;

constexpr SimDwApbI2cPins pins{.scl = 1, .sda = 0};
constexpr SimDwApbI2cPins peer_pins{.scl = 3, .sda = 2};

using Host = DwApbI2cHost<SimDwApbI2c, 0, pins, SimI2cNoEngine, SimI2cNoEngine>;
using Client = DwApbI2cClient<SimDwApbI2c, 1, peer_pins>;
using Block = DwApbI2cBlock<SimDwApbI2c, 0>;

using TxEngine = SimDwApbI2cEngine<0, uint16_t>;
using RxEngine = SimDwApbI2cEngine<1, uint8_t>;
using Streamed = DwApbI2cHost<SimDwApbI2c, 1, peer_pins, TxEngine, RxEngine>;

using WriteTxEngine = SimDwApbI2cEngine<2, uint16_t>;
using WriteRxEngine = SimDwApbI2cEngine<3, uint8_t>;
using WriteHost = DwApbI2cHost<SimDwApbI2cZeroFill, 1, peer_pins, WriteTxEngine, WriteRxEngine>;
static_assert(WriteHost::dma_carries_writes && !Streamed::dma_carries_writes && !Host::dma_carries_writes);

SimDwApbI2cRegs& regs() { return SimDwApbI2c::regs<0>(); }
SimDwApbI2cRegs& peer_regs() { return SimDwApbI2c::regs<1>(); }

void fresh() { SimDwApbI2c::reset_all(); }

/// What a finished tenure left standing in the block.
uint32_t last_entry() { return regs().IC_DATA_CMD; }

}   // namespace

TEST_CASE("the counts are the wire's period less what the block adds") {
    // At 125 MHz the spike filter is 50 ns rounded up - seven cycles -
    // and each speed's period is split with the low taking the larger
    // share; the programmed counts are that split LESS the cycles the
    // block adds (SPKLEN + 7 high, 1 low), so the wire runs at the rate
    // that was asked for.
    const auto std_100k = i2c_timing_for(125'000'000, I2cSpeed::standard_100k);
    REQUIRE(std_100k.has_value());
    CHECK(std_100k->spklen == 7);
    CHECK(std_100k->hcnt == 486);
    CHECK(std_100k->lcnt == 749);
    CHECK((std_100k->hcnt + std_100k->spklen + 7u) + (std_100k->lcnt + 1u) == 1250u);
    CHECK(i2c_scl_hz(125'000'000, *std_100k) == 100'000u);

    const auto fast = i2c_timing_for(125'000'000, I2cSpeed::fast_400k);
    const auto plus = i2c_timing_for(125'000'000, I2cSpeed::fast_plus_1m);
    REQUIRE(fast.has_value());
    REQUIRE(plus.has_value());
    CHECK(i2c_scl_hz(125'000'000, *fast) == 399'361u);
    CHECK(i2c_scl_hz(125'000'000, *plus) == 1'000'000u);
    // The same split programmed WHOLE - the added cycles not taken off -
    // runs slow, which is what subtracting them is for.
    CHECK(i2c_scl_hz(125'000'000, {.hcnt = 500, .lcnt = 750, .spklen = 7}) == 98'814u);

    // The hold is the specification's 300 ns (120 in fast-mode-plus),
    // one cycle over, and the setup its tSU;DAT (250 ns here) the same
    // way.
    CHECK(std_100k->sda_tx_hold == 39);
    CHECK(plus->sda_tx_hold == 16);
    CHECK(std_100k->sda_setup == 33);
    CHECK(plus->sda_setup == 8);
}

TEST_CASE("a clock too slow for a speed makes it unreachable, not slow") {
    // The block's own floors at each speed's minimum clock: HCNT =
    // SPKLEN + 5, LCNT = SPKLEN + 7, with SPKLEN 1 there.
    CHECK(i2c_timing_for(12'000'000, I2cSpeed::fast_400k)->spklen == 1);
    CHECK(i2c_timing_for(12'000'000, I2cSpeed::fast_400k)->hcnt == 6);
    CHECK(i2c_timing_for(12'000'000, I2cSpeed::fast_400k)->lcnt == 15);
    CHECK(i2c_timing_for(2'700'000, I2cSpeed::standard_100k)->hcnt == 6);
    CHECK(i2c_timing_for(2'700'000, I2cSpeed::standard_100k)->lcnt == 12);

    CHECK_FALSE(i2c_timing_for(2'699'999, I2cSpeed::standard_100k).has_value());
    CHECK_FALSE(i2c_timing_for(11'999'999, I2cSpeed::fast_400k).has_value());
    CHECK_FALSE(i2c_timing_for(31'999'999, I2cSpeed::fast_plus_1m).has_value());
    CHECK(i2c_timing_for(32'000'000, I2cSpeed::fast_plus_1m).has_value());
    CHECK(i2c_min_clk_hz(I2cSpeed::fast_plus_1m) == 32'000'000u);

    // An empty timing produces nothing at all, rather than dividing by
    // zero.
    CHECK(i2c_scl_hz(125'000'000, {.hcnt = 0, .lcnt = 0, .spklen = 0}) == 15'625'000u);
    CHECK(i2c_scl_hz(0, {.hcnt = 1, .lcnt = 1}) == 0u);
}

TEST_CASE("the control word, the entries and the abort's own reason") {
    // A host disables its client half; every behaviour bit of the
    // default configuration is in the word, and the speed code sits in
    // bits 2:1 (standard is 1, both fast modes 2).
    CHECK(i2c_con_of({}) == (I2cControl::host_mode | I2cControl::client_disable |
                             I2cControl::restart_enable | I2cControl::stop_det_if_addressed |
                             I2cControl::tx_empty_late | I2cControl::hold_when_rx_full |
                             (I2cControl::speed_standard << I2cControl::speed_lsb)));
    CHECK(i2c_con_of({}) == 0x3E3u);
    CHECK(i2c_con_of({.speed = I2cSpeed::fast_400k}) == 0x3E5u);
    CHECK(i2c_con_of({.speed = I2cSpeed::fast_plus_1m}) == 0x3E5u);
    CHECK((i2c_con_of({.role = I2cRole::client}) & I2cControl::host_mode) == 0u);
    CHECK((i2c_con_of({.role = I2cRole::client}) & I2cControl::client_disable) == 0u);
    CHECK((i2c_con_of({.ten_bit_host = true}) & I2cControl::ten_bit_host) != 0u);
    CHECK((i2c_con_of({.restart_enabled = false}) & I2cControl::restart_enable) == 0u);

    // An entry is a byte or a read command, with its two flags above it.
    CHECK(i2c_write_entry(0xA5) == 0x00A5u);
    CHECK(i2c_write_entry(0xA5, {.stop = true}) == 0x02A5u);
    CHECK(i2c_read_entry() == 0x0100u);
    CHECK(i2c_read_entry({.restart = true}) == 0x0500u);
    CHECK(i2c_read_entry({.restart = true, .stop = true}) == 0x0700u);

    // One interrupt carries every failure; the source says which, and
    // a lost arbitration outranks the NACK it also raises.
    CHECK(i2c_status_of_abort(I2cAbort::addr_noack) == i2c_nack_addr);
    CHECK(i2c_status_of_abort(I2cAbort::data_noack) == i2c_nack_data);
    CHECK(i2c_status_of_abort(I2cAbort::arb_lost) == i2c_arb_lost);
    CHECK(i2c_status_of_abort(I2cAbort::arb_lost | I2cAbort::addr_noack) == i2c_arb_lost);
    CHECK(i2c_status_of_abort(I2cAbort::user_abort) == i2c_bus_error);
    CHECK(i2c_status_of_abort(0) == i2c_bus_error);
}

TEST_CASE("a bring-up leaves the block set up, the pads last and the line after them") {
    fresh();
    // What the block comes up as, and what init() starts from: a host at
    // the fast speed code with restarts enabled, both transmit-FIFO
    // flags set and the receive FIFO empty.
    CHECK(regs().IC_CON == 0x65u);
    CHECK(regs().IC_STATUS == (I2cFlag::tx_not_full | I2cFlag::tx_empty));
    CHECK(regs().IC_FS_SPKLEN == 7u);

    constexpr Clock clock;
    REQUIRE(Host::init(clock));

    // The block was cycled through its reset, configured as a host at
    // the standard speed, and given that speed's counts - in the
    // STANDARD pair, the fast one left at its reset value.
    CHECK(SimDwApbI2cBench::resets == 1u);
    CHECK(regs().IC_CON == i2c_con_of({.role = I2cRole::host}));
    CHECK(regs().IC_SS_SCL_HCNT == 486u);
    CHECK(regs().IC_SS_SCL_LCNT == 749u);
    CHECK(regs().IC_FS_SCL_HCNT == 0x06u);
    CHECK(regs().IC_FS_SPKLEN == 7u);
    CHECK(regs().IC_SDA_HOLD == 39u);
    CHECK(regs().IC_SDA_SETUP == 33u);

    // The thresholds: half a FIFO each way - RX_FULL at eight bytes
    // (RX_TL is the level less one), TX_EMPTY at eight entries or fewer.
    CHECK(regs().IC_RX_TL == Block::fifo_depth / 2u - 1u);
    CHECK(regs().IC_TX_TL == Block::fifo_depth / 2u);
    CHECK(Host::rx_level == 8u);
    CHECK(Host::tx_level == 8u);

    // Nothing armed until a tenure, the block enabled, the line on.
    CHECK(regs().IC_INTR_MASK == 0u);
    CHECK((regs().IC_ENABLE & I2cEnable::enable) != 0u);
    CHECK(SimDwApbI2cInterrupts::line_enabled[0]);
    CHECK(Host::idle());
    CHECK(Host::reference_hz() == Clock::hz);
    CHECK(Host::speed_ok(I2cSpeed::fast_plus_1m));

    // THE ORDER init() promises: both pads go to the peripheral with
    // the block still DISABLED, so nothing of theirs is driven before
    // the pull-ups own the wire.
    CHECK(SimDwApbI2cBench::pad_function[pins.scl] == SimDwApbI2c::pad_function);
    CHECK(SimDwApbI2cBench::pad_function[pins.sda] == SimDwApbI2c::pad_function);
    CHECK(SimDwApbI2cBench::pad_pulled_up[pins.scl]);
    CHECK(SimDwApbI2cBench::pad_claimed_at[pins.scl] < SimDwApbI2cBench::enabled_at);
    CHECK(SimDwApbI2cBench::pad_claimed_at[pins.sda] < SimDwApbI2cBench::enabled_at);
}

TEST_CASE("a clock that cannot carry a speed marks it unreachable and nothing else") {
    fresh();
    // Eight megahertz: standard mode is legal, both fast ones are not.
    REQUIRE(Host::init(SimDwApbI2cClock<8'000'000>{}));
    CHECK(Host::speed_ok(I2cSpeed::standard_100k));
    CHECK_FALSE(Host::speed_ok(I2cSpeed::fast_400k));
    CHECK_FALSE(Host::speed_ok(I2cSpeed::fast_plus_1m));

    Host::Request r{};
    r.addr = 0x42;
    r.speed = I2cSpeed::fast_400k;
    const uint32_t entry_before = last_entry();
    // TRUE is "nothing moved": the arbiter answers with status() alone.
    CHECK(Host::start(r));
    CHECK(Host::status() == i2c_rejected);
    CHECK(Host::idle());
    CHECK(last_entry() == entry_before);
    CHECK(regs().IC_TAR != 0x42u);

    // And a clock under the slowest speed's floor refuses the bring-up
    // outright.
    fresh();
    CHECK_FALSE(Host::init(SimDwApbI2cClock<2'000'000>{}));
}

TEST_CASE("the addresses a Request may name are 0x08 to 0x77, and no other") {
    // The range itself (util/i2c_bus.hpp), at both edges and across the
    // byte: the general call and the seven codes below 0x08, the 10-bit
    // prefix 0x78..0x7B, the four above it, and a value that is not a
    // 7-bit address at all.
    static_assert(i2c_address_first == 0x08u && i2c_address_last == 0x77u);
    for (uint16_t a = 0; a <= 0xFFu; ++a) {
        CHECK(i2c_address_in_range(static_cast<uint8_t>(a)) == (a >= 0x08u && a <= 0x77u));
    }
}

TEST_CASE("an address outside the range is refused at once, nothing on the wire") {
    constexpr Clock clock;
    const uint8_t out[2] = {0x5A, 0xA5};
    // Every reserved class once, a write each (the shape that would put
    // the address on the wire first), then the probe shape on the 10-bit
    // prefix the STM32F1's machine sends as a header.
    const uint8_t refused[] = {0x00, 0x01, 0x07, 0x78, 0x7A, 0x7B, 0x7C, 0x7F, 0x80, 0xFF};
    for (const uint8_t a : refused) {
        CAPTURE(a);
        fresh();
        REQUIRE(Host::init(clock));
        const uint32_t tar_before = regs().IC_TAR;
        const uint32_t entry_before = last_entry();
        Host::Request r{};
        r.addr = a;
        r.tx = lend<Lease::reply>(static_cast<const uint8_t*>(out));
        r.tx_len = 2;
        // TRUE is "nothing moved": the arbiter answers with status() alone.
        CHECK(Host::start(r));
        CHECK(Host::status() == i2c_rejected);
        CHECK(Host::idle());
        // Nothing reached the block: no target, no entry, no source armed.
        CHECK(regs().IC_TAR == tar_before);
        CHECK(last_entry() == entry_before);
        CHECK(regs().IC_INTR_MASK == 0u);
    }
    fresh();
    REQUIRE(Host::init(clock));
    Host::Request probe{};
    probe.addr = 0x7A;
    CHECK(Host::start(probe));
    CHECK(Host::status() == i2c_rejected);

    // The two edges of the range are addresses: each tenure starts.
    for (const uint8_t a : {uint8_t{0x08}, uint8_t{0x77}}) {
        CAPTURE(a);
        fresh();
        REQUIRE(Host::init(clock));
        Host::Request r{};
        r.addr = a;
        r.tx = lend<Lease::reply>(static_cast<const uint8_t*>(out));
        r.tx_len = 2;
        CHECK_FALSE(Host::start(r));
        CHECK(regs().IC_TAR == a);
        CHECK(last_entry() == i2c_write_entry(0xA5, {.stop = true}));
    }
}

TEST_CASE("a block that will not disable is answered, not waited on for ever") {
    fresh();
    constexpr Clock clock;
    REQUIRE(Host::init(clock));
    // The one refusal a bench cannot stage: the hardware keeps saying it
    // is running, which is what a command with no STOP in sight does.
    SimDwApbI2c::stuck_enabled = true;

    Host::Request r{};
    r.addr = 0x42;
    r.rx_len = 1;
    CHECK(Host::start(r));
    CHECK(Host::status() == i2c_bus_error);
    CHECK(Host::idle());
    SimDwApbI2c::stuck_enabled = false;
}

TEST_CASE("a held line is answered i2c_line_held at start(), nothing on the wire, and the next request goes") {
    // THE WIRE BEFORE THE START (util/i2c_bus.hpp, i2c_line_held): both pads
    // are read before the first command, which is what would put the START on
    // the wire; a line low answers the request at once.
    constexpr Clock clock;
    const uint8_t out[2] = {0x5A, 0xA5};
    for (const bool hold_scl : {false, true}) {
        CAPTURE(hold_scl);
        fresh();
        REQUIRE(Host::init(clock));
        SimDwApbI2cBench::scl_pad = pins.scl;
        SimDwApbI2cBench::sda_pad = pins.sda;
        if (hold_scl) {
            SimDwApbI2cBench::scl_held = true;   // a clock held across a recover()
        } else {
            SimDwApbI2cBench::release_after = 1;   // a client holding SDA
        }
        const uint32_t entry_before = last_entry();
        Host::Request r{};
        r.addr = 0x42;
        r.tx = lend<Lease::reply>(static_cast<const uint8_t*>(out));
        r.tx_len = 2;
        // TRUE is "nothing moved": the arbiter answers with status() alone.
        CHECK(Host::start(r));
        CHECK(Host::status() == i2c_line_held);
        CHECK(Host::idle());
        // No command reached the FIFO and no source is armed: nothing on the
        // wire, no vector to follow.
        CHECK(last_entry() == entry_before);
        CHECK(regs().IC_INTR_MASK == 0u);
        CHECK(SimDwApbI2cBench::pulses == 0u);   // and nothing clocked by hand

        // That first answer came after the disable cycle (init() leaves no
        // tenure ended on its own STOP); the block now holds the target, so
        // the same request reads the pads BEFORE any disable - none is made.
        const uint32_t disables = SimDwApbI2cBench::disable_edges;
        CHECK(Host::start(r));
        CHECK(Host::status() == i2c_line_held);
        CHECK(SimDwApbI2cBench::disable_edges == disables);
        CHECK(last_entry() == entry_before);

        // The line freed (the application's unstick(), or the client letting
        // go), the same request starts with no recover() between.
        SimDwApbI2cBench::scl_held = false;
        SimDwApbI2cBench::release_after = 0;
        CHECK_FALSE(Host::start(r));
        CHECK(regs().IC_TAR == 0x42u);
        CHECK(last_entry() == i2c_write_entry(0xA5, {.stop = true}));
        CHECK_FALSE(Host::idle());
    }
}

TEST_CASE("every tenure's last entry carries STOP, and the address is the target's") {
    fresh();
    constexpr Clock clock;
    REQUIRE(Host::init(clock));
    const uint8_t out[3] = {0x11, 0x22, 0x33};

    SUBCASE("a write ends on the last byte") {
        Host::Request r{};
        r.addr = 0x42;
        r.tx = lend<Lease::reply>(static_cast<const uint8_t*>(out));
        r.tx_len = 3;
        CHECK_FALSE(Host::start(r));
        CHECK(regs().IC_TAR == 0x42u);
        CHECK(last_entry() == i2c_write_entry(0x33, {.stop = true}));
        // A write ends on its STOP: the sources armed are the abort and
        // the stop - no receive level, nothing is read, and no TX_EMPTY,
        // every entry fit.
        CHECK(regs().IC_INTR_MASK == (I2cInterrupt::tx_abrt | I2cInterrupt::stop_det));
        CHECK_FALSE(Host::idle());
    }

    SUBCASE("a read ends on the last read command") {
        Host::Request r{};
        r.addr = 0x48;
        r.rx_len = 4;
        CHECK_FALSE(Host::start(r));
        CHECK(last_entry() == i2c_read_entry({.stop = true}));
    }

    SUBCASE("a write-then-read turns direction with a repeated START") {
        Host::Request r{};
        r.addr = 0x48;
        r.tx = lend<Lease::reply>(static_cast<const uint8_t*>(out));
        r.tx_len = 1;
        r.rx_len = 1;
        CHECK_FALSE(Host::start(r));
        // Two entries: the byte (no stop, the read follows) and the one
        // read command, which carries BOTH the repeated START and the
        // STOP.
        CHECK(last_entry() == i2c_read_entry({.restart = true, .stop = true}));
    }

    SUBCASE("the probe is a one-byte read, since no entry stands for an address alone") {
        Host::Request r{};
        r.addr = 0x50;
        CHECK_FALSE(Host::start(r));
        CHECK(regs().IC_TAR == 0x50u);
        CHECK(last_entry() == i2c_read_entry({.stop = true}));
    }
}

TEST_CASE("a STOP another host made does not end a tenure still queued") {
    // A tenure written while another host holds the bus waits for that
    // host's STOP, and the STOP is detected with this tenure's entries
    // still in the transmit FIFO: STOP_DET then is not this tenure's end.
    fresh();
    constexpr Clock clock;
    REQUIRE(Host::init(clock));
    const uint8_t out[2] = {0x11, 0x22};
    Host::Request r{};
    r.addr = 0x42;
    r.tx = lend<Lease::reply>(static_cast<const uint8_t*>(out));
    r.tx_len = 2;
    CHECK_FALSE(Host::start(r));
    regs().IC_STATUS = I2cFlag::tx_not_full;   // two entries queued
    regs().IC_INTR_STAT = I2cInterrupt::stop_det;
    CHECK_FALSE(Host::isr());
    CHECK_FALSE(Host::idle());
    // The tenure's own STOP follows its last entry: the FIFO is empty.
    regs().IC_STATUS = I2cFlag::tx_not_full | I2cFlag::tx_empty;
    regs().IC_INTR_STAT = I2cInterrupt::stop_det;
    CHECK(Host::isr());
    CHECK(Host::status() == i2c_ok);
    CHECK(Host::idle());
}

TEST_CASE("the speed of a tenure is written into the block, once") {
    fresh();
    constexpr Clock clock;
    REQUIRE(Host::init(clock));
    CHECK(regs().IC_CON == i2c_con_of({}));

    Host::Request r{};
    r.addr = 0x42;
    r.rx_len = 1;
    r.speed = I2cSpeed::fast_plus_1m;
    CHECK_FALSE(Host::start(r));
    // The fast pair now holds fast-mode-plus's counts and IC_CON its
    // code; the standard pair is left as it was.
    CHECK(regs().IC_CON == i2c_con_of({.speed = I2cSpeed::fast_plus_1m}));
    CHECK(regs().IC_FS_SCL_HCNT == 36u);
    CHECK(regs().IC_FS_SCL_LCNT == 74u);
    CHECK(regs().IC_SS_SCL_HCNT == 486u);
    CHECK(Host::scl_hz(I2cSpeed::fast_plus_1m) == 1'000'000u);
}

TEST_CASE("an abort ends the tenure with the wire's own reason") {
    fresh();
    constexpr Clock clock;
    REQUIRE(Host::init(clock));

    Host::Request r{};
    r.addr = 0x42;
    r.rx_len = 2;
    REQUIRE_FALSE(Host::start(r));

    regs().IC_INTR_STAT = I2cInterrupt::tx_abrt;
    regs().IC_TX_ABRT_SOURCE = I2cAbort::addr_noack;
    CHECK(Host::isr());                     // the tenure completed
    CHECK(Host::status() == i2c_nack_addr);
    CHECK(Host::idle());
    CHECK(regs().IC_INTR_MASK == 0u);       // and disarmed itself

    // A stale source on an idle engine is swept away and reported to
    // nobody.
    regs().IC_INTR_STAT = I2cInterrupt::stop_det;
    CHECK_FALSE(Host::isr());
    CHECK(regs().IC_INTR_MASK == 0u);

    // Every other reason, through the same one interrupt.
    REQUIRE_FALSE(Host::start(r));
    regs().IC_INTR_STAT = I2cInterrupt::tx_abrt;
    regs().IC_TX_ABRT_SOURCE = I2cAbort::data_noack;
    CHECK(Host::isr());
    CHECK(Host::status() == i2c_nack_data);

    REQUIRE_FALSE(Host::start(r));
    regs().IC_INTR_STAT = I2cInterrupt::tx_abrt;
    regs().IC_TX_ABRT_SOURCE = I2cAbort::arb_lost | I2cAbort::data_noack;
    CHECK(Host::isr());
    CHECK(Host::status() == i2c_arb_lost);
}

TEST_CASE("the unstick owns the wire, counts the pulses and hands the pads back") {
    fresh();
    constexpr Clock clock;
    REQUIRE(Host::init(clock));
    SimDwApbI2cBench::scl_pad = pins.scl;
    SimDwApbI2cBench::sda_pad = pins.sda;

    // Every answer starts with one half-bit for the released pads'
    // pull-ups before SCL is read (util/i2c_bus.hpp, i2c_unstick_clock_held).
    SUBCASE("a healthy wire is left alone") {
        SimDwApbI2cBench::release_after = 0;   // SDA reads high at once
        CHECK(Host::unstick() == 0u);
        CHECK(SimDwApbI2cBench::pulses == 0u);
        CHECK(SimDwApbI2cBench::spins == 1u);   // the settle alone: no pulse
    }

    SUBCASE("a held clock is no pulse's to move: it says so and drives nothing") {
        SimDwApbI2cBench::scl_held = true;
        SimDwApbI2cBench::release_after = 3;   // SDA held too: still not pulsed
        CHECK(Host::unstick() == i2c_unstick_clock_held);
        CHECK(SimDwApbI2cBench::pulses == 0u);
        CHECK(SimDwApbI2cBench::spins == 1u);
        SimDwApbI2cBench::scl_held = false;
        SimDwApbI2cBench::release_after = 0;
    }

    SUBCASE("a clock held during the pulses stops them: no STOP, the held answer") {
        SimDwApbI2cBench::release_after = 5;
        SimDwApbI2cBench::scl_held_from = 2;   // the second pulse's release finds SCL low
        CHECK(Host::unstick() == i2c_unstick_clock_held);
        CHECK(SimDwApbI2cBench::pulses == 2u);
        // The settle and two pulses' four half-bits: no STOP's two.
        CHECK(SimDwApbI2cBench::spins == 5u);
        SimDwApbI2cBench::scl_held_from = 0;
        SimDwApbI2cBench::release_after = 0;
    }

    SUBCASE("a client holding SDA is clocked out, and the pulses are the answer") {
        SimDwApbI2cBench::release_after = 3;
        CHECK(Host::unstick() == 3u);
        CHECK(SimDwApbI2cBench::pulses == 3u);
        // The settle, two half-bits a pulse and two for the STOP, five
        // microseconds each: half a bit of standard mode.
        CHECK(SimDwApbI2cBench::spins == 9u);
        CHECK(SimDwApbI2cBench::micros == 45u);
    }

    SUBCASE("a line nine pulses and a STOP cannot free is a short, and says so") {
        SimDwApbI2cBench::release_after = 20;
        CHECK(Host::unstick() == i2c_unstick_short);
        CHECK(SimDwApbI2cBench::pulses == 9u);
        CHECK(SimDwApbI2cBench::spins == 21u);
    }

    // Whatever the wire answered, the pads go back to the peripheral and
    // the line comes back on.
    CHECK(SimDwApbI2cBench::pad_function[pins.scl] == SimDwApbI2c::pad_function);
    CHECK(SimDwApbI2cBench::pad_function[pins.sda] == SimDwApbI2c::pad_function);
    CHECK_FALSE(SimDwApbI2cBench::pad_driven[pins.scl]);
    CHECK_FALSE(SimDwApbI2cBench::pad_driven[pins.sda]);
    CHECK(SimDwApbI2cInterrupts::line_enabled[0]);
}

TEST_CASE("recover puts the engine back where a start is legal; release puts it away") {
    fresh();
    constexpr Clock clock;
    REQUIRE(Host::init(clock));
    Host::Request r{};
    r.addr = 0x42;
    r.rx_len = 2;
    REQUIRE_FALSE(Host::start(r));
    CHECK_FALSE(Host::idle());

    CHECK(Host::recover());
    CHECK(SimDwApbI2cBench::resets == 2u);
    CHECK(Host::idle());
    CHECK(regs().IC_CON == i2c_con_of({}));
    CHECK(regs().IC_SS_SCL_HCNT == 486u);
    CHECK(regs().IC_TX_TL == Block::fifo_depth / 2u);
    CHECK(regs().IC_INTR_MASK == 0u);
    CHECK((regs().IC_ENABLE & I2cEnable::enable) != 0u);
    CHECK(SimDwApbI2cInterrupts::line_enabled[0]);

    Host::release();
    CHECK_FALSE(SimDwApbI2cInterrupts::line_enabled[0]);
    CHECK(regs().IC_INTR_MASK == 0u);
    CHECK((regs().IC_ENABLE & I2cEnable::enable) == 0u);
    CHECK(SimDwApbI2cBench::pad_function[pins.scl] == 0u);
    CHECK(SimDwApbI2cBench::pad_released_at[pins.sda] != 0u);
    CHECK_FALSE(Block::released());
}

TEST_CASE("a transmit block that ends inside start() keeps the arm its end made for the last entry") {
    fresh();
    TxEngine::reset();
    RxEngine::reset();
    constexpr Clock clock;
    REQUIRE(Streamed::init(clock));

    uint8_t in[17]{};
    Streamed::Request r{};
    r.addr = 0x48;
    r.rx = lend<Lease::reply>(static_cast<uint8_t*>(in));
    r.rx_len = 17;
    r.engine = I2cEngine::dma;
    // The block's end on the DMA line, with the FIFO full, in the middle of the fill.
    TxEngine::on_begin = [] {
        peer_regs().IC_TXFLR = 16;
        TxEngine::next_flags = TxEngine::flag_complete;
        (void)Streamed::dma_isr();
    };
    REQUIRE_FALSE(Streamed::start(r));
    TxEngine::on_begin = nullptr;
    CHECK((peer_regs().IC_INTR_MASK & I2cInterrupt::tx_empty) != 0u);
    CHECK((peer_regs().IC_INTR_MASK & I2cInterrupt::stop_det) != 0u);

    // TX_EMPTY brings the last entry.
    peer_regs().IC_TXFLR = 0;
    peer_regs().IC_INTR_STAT = I2cInterrupt::tx_empty;
    CHECK_FALSE(Streamed::isr());
    CHECK(peer_regs().IC_DATA_CMD == i2c_read_entry({.stop = true}));
    CHECK((peer_regs().IC_INTR_MASK & I2cInterrupt::tx_empty) == 0u);
    peer_regs().IC_INTR_STAT = I2cInterrupt::stop_det;
    CHECK(Streamed::isr());
    Streamed::release();
}

TEST_CASE("a receive channel still counting at the STOP: settled, the FIFO taken by hand, or a status") {
    // The channel's own states and the bytes are the bench's to judge
    // (test_rp2350_i2c, test_rp2040_i2c letters u and s); here the engine's two
    // answers stage them, and what is judged is what the entry does with them.
    fresh();
    TxEngine::reset();
    RxEngine::reset();
    constexpr Clock clock;
    REQUIRE(Streamed::init(clock));

    uint8_t in[8]{};
    const auto late_read = [&in] {
        Streamed::Request r{};
        r.addr = 0x48;
        r.rx = lend<Lease::reply>(static_cast<uint8_t*>(in));
        r.rx_len = 8;
        r.engine = I2cEngine::dma;
        REQUIRE_FALSE(Streamed::start(r));
        TxEngine::next_flags = TxEngine::flag_complete;
        CHECK_FALSE(Streamed::dma_isr());
    };
    const auto stop = [] {
        peer_regs().IC_INTR_STAT = I2cInterrupt::stop_det;
        return Streamed::isr();
    };

    // On time: the one load says idle, nothing is settled, and the FIFO is not read.
    late_read();
    peer_regs().IC_RXFLR = 3;
    CHECK(stop());
    CHECK(Streamed::status() == i2c_ok);
    CHECK(RxEngine::settled == 0u);
    CHECK(peer_regs().IC_RXFLR == 3u);
    peer_regs().IC_RXFLR = 0;

    // Late, five landed and three standing: the requests down, the channel settled,
    // i2c_ok; the block's next tenure needs no disable, its FIFOs are empty.
    late_read();
    peer_regs().IC_DATA_CMD = 0xA5u;
    peer_regs().IC_RXFLR = 3;
    RxEngine::late = true;
    RxEngine::late_landed = 5;
    CHECK(stop());
    CHECK(Streamed::status() == i2c_ok);
    CHECK(RxEngine::settled == 1u);
    CHECK(peer_regs().IC_DMA_CR == 0u);
    CHECK(Streamed::idle());
    CHECK(in[5] == 0xA5u);
    CHECK(in[6] == 0xA5u);
    CHECK(in[7] == 0xA5u);
    CHECK(in[4] == 0u);

    // Late and a byte short: i2c_dma_fault, never i2c_ok.
    late_read();
    peer_regs().IC_RXFLR = 2;
    RxEngine::late = true;
    RxEngine::late_landed = 5;
    CHECK(stop());
    CHECK(Streamed::status() == i2c_dma_fault);
    CHECK(RxEngine::settled == 2u);

    // A channel that would not stop says so too.
    late_read();
    peer_regs().IC_RXFLR = 0;
    RxEngine::late = true;
    RxEngine::late_stuck = true;
    CHECK(stop());
    CHECK(Streamed::status() == i2c_dma_fault);
    RxEngine::late_stuck = false;

    Streamed::release();
}

TEST_CASE("under dma the engines take the middle of a read phase, the pump its two ends") {
    fresh();
    TxEngine::reset();
    RxEngine::reset();
    constexpr Clock clock;
    REQUIRE(Streamed::init(clock));
    CHECK(TxEngine::armed == 1u);
    CHECK(RxEngine::armed == 1u);
    CHECK(TxEngine::blocks == 0u);   // armed is not started

    uint8_t in[8]{};
    Streamed::Request r{};
    r.addr = 0x48;
    r.rx = lend<Lease::reply>(static_cast<uint8_t*>(in));
    r.rx_len = 8;
    r.engine = I2cEngine::dma;
    REQUIRE_FALSE(Streamed::start(r));

    // The pump wrote the FIRST read command; then the engines took over:
    // every byte of the phase on the receive channel, the plain command
    // poured from ONE cell for the entries between the first and the
    // last, and both requests enabled.
    CHECK(RxEngine::length == 8u);
    CHECK_FALSE(RxEngine::discarded);
    CHECK(TxEngine::length == 6u);
    CHECK(TxEngine::fixed);
    CHECK(peer_regs().IC_DMA_CR == (I2cDmaControl::tx | I2cDmaControl::rx));
    CHECK((peer_regs().IC_INTR_MASK & (I2cInterrupt::tx_empty | I2cInterrupt::rx_full)) == 0u);

    // The receive engine was armed quiet: a bus error reaches the line,
    // its block's end does not. Under the engines only the abort and the
    // STOP are armed on the block.
    CHECK(RxEngine::errors_only);
    CHECK_FALSE(TxEngine::errors_only);
    // Both at the normal level (docs/design/dma.md): the block holds SCL
    // behind a starved channel in either direction, and the FIFO never overruns.
    CHECK_FALSE(RxEngine::high);
    CHECK_FALSE(TxEngine::high);
    CHECK(peer_regs().IC_INTR_MASK == (I2cInterrupt::tx_abrt | I2cInterrupt::stop_det));

    // The block of commands is in: the transmit request goes off and the
    // LAST entry - the one that carries STOP - goes through the pump.
    TxEngine::next_flags = TxEngine::flag_complete;
    CHECK_FALSE(Streamed::dma_isr());
    CHECK(peer_regs().IC_DMA_CR == I2cDmaControl::rx);
    CHECK(peer_regs().IC_DATA_CMD == i2c_read_entry({.stop = true}));
    CHECK_FALSE(TxEngine::busy());

    // The STOP is the tenure's end, as on the pump: the requests off.
    peer_regs().IC_INTR_STAT = I2cInterrupt::stop_det;
    CHECK(Streamed::isr());
    CHECK(Streamed::status() == i2c_ok);
    CHECK(Streamed::idle());
    CHECK(peer_regs().IC_DMA_CR == 0u);

    Streamed::release();
}

TEST_CASE("under dma a read of one or two bytes rides the receive engine alone") {
    fresh();
    TxEngine::reset();
    RxEngine::reset();
    constexpr Clock clock;
    REQUIRE(Streamed::init(clock));

    // One byte: the one entry carries STOP, the receive engine takes the
    // byte, the transmit engine is not claimed (nothing between the first
    // command and the last).
    for (const uint8_t n : {uint8_t{1}, uint8_t{2}}) {
        uint8_t in[2]{};
        Streamed::Request r{};
        r.addr = 0x48;
        r.rx = lend<Lease::reply>(static_cast<uint8_t*>(in));
        r.rx_len = n;
        r.engine = I2cEngine::dma;
        const uint32_t rx_blocks = RxEngine::blocks;
        REQUIRE_FALSE(Streamed::start(r));
        CHECK(RxEngine::blocks == rx_blocks + 1u);
        CHECK(RxEngine::length == n);
        CHECK(TxEngine::blocks == 0u);
        CHECK_FALSE(TxEngine::busy());
        CHECK(peer_regs().IC_DATA_CMD == i2c_read_entry({.stop = true}));
        CHECK(peer_regs().IC_DMA_CR == I2cDmaControl::rx);
        CHECK(peer_regs().IC_INTR_MASK == (I2cInterrupt::tx_abrt | I2cInterrupt::stop_det));
        // The STOP ends it, every byte the engine's.
        peer_regs().IC_INTR_STAT = I2cInterrupt::stop_det;
        CHECK(Streamed::isr());
        CHECK(Streamed::status() == i2c_ok);
        CHECK(peer_regs().IC_DMA_CR == 0u);
    }
    Streamed::release();
}

TEST_CASE("interrupt, the default, touches no channel at any length; its abort neither") {
    fresh();
    TxEngine::reset();
    RxEngine::reset();
    constexpr Clock clock;
    REQUIRE(Streamed::init(clock));
    uint8_t in[200]{};
    Streamed::Request r{};
    r.addr = 0x48;
    r.rx = lend<Lease::reply>(static_cast<uint8_t*>(in));
    r.rx_len = 200;
    REQUIRE_FALSE(Streamed::start(r));
    CHECK(TxEngine::blocks == 0u);
    CHECK(RxEngine::blocks == 0u);
    CHECK(peer_regs().IC_DMA_CR == 0u);
    CHECK(peer_regs().IC_INTR_MASK == (I2cInterrupt::tx_abrt | I2cInterrupt::stop_det | I2cInterrupt::rx_full));
    // A NACK on the address: the abort puts away no channel.
    peer_regs().IC_TX_ABRT_SOURCE = 1u;   // ABRT_7B_ADDR_NOACK
    peer_regs().IC_INTR_STAT = I2cInterrupt::tx_abrt;
    CHECK(Streamed::isr());
    CHECK(Streamed::status() == i2c_nack_addr);
    CHECK(TxEngine::faults == 0u);
    CHECK(RxEngine::armed == 1u);   // not bound again
    Streamed::release();
}

TEST_CASE("a write half under dma stays on the pump and completes; so does the probe") {
    fresh();
    TxEngine::reset();
    RxEngine::reset();
    constexpr Clock clock;
    REQUIRE(Streamed::init(clock));
    uint8_t out[20]{};
    for (uint8_t i = 0; i < 20u; ++i) {
        out[i] = static_cast<uint8_t>(0x30u + i);
    }
    Streamed::Request w{};
    w.addr = 0x48;
    w.tx = lend<Lease::reply>(static_cast<const uint8_t*>(out));
    w.tx_len = 20;
    w.engine = I2cEngine::dma;
    REQUIRE_FALSE(Streamed::start(w));
    CHECK(TxEngine::blocks == 0u);
    CHECK(RxEngine::blocks == 0u);
    CHECK(peer_regs().IC_DMA_CR == 0u);
    CHECK(peer_regs().IC_INTR_MASK == (I2cInterrupt::tx_abrt | I2cInterrupt::stop_det | I2cInterrupt::tx_empty));
    peer_regs().IC_TXFLR = 8;
    peer_regs().IC_INTR_STAT = I2cInterrupt::tx_empty;
    CHECK_FALSE(Streamed::isr());
    CHECK(peer_regs().IC_DATA_CMD == i2c_write_entry(0x43, {.stop = true}));
    peer_regs().IC_TXFLR = 0;
    peer_regs().IC_INTR_STAT = I2cInterrupt::stop_det;
    CHECK(Streamed::isr());
    CHECK(Streamed::status() == i2c_ok);

    Streamed::Request probe{};
    probe.addr = 0x48;
    probe.engine = I2cEngine::dma;
    REQUIRE_FALSE(Streamed::start(probe));
    CHECK(RxEngine::blocks == 0u);
    CHECK(peer_regs().IC_DMA_CR == 0u);
    CHECK(peer_regs().IC_DATA_CMD == i2c_read_entry({.stop = true}));
    peer_regs().IC_RXFLR = 1;
    peer_regs().IC_INTR_STAT = I2cInterrupt::stop_det;
    CHECK(Streamed::isr());
    CHECK(Streamed::status() == i2c_ok);
    Streamed::release();
}

TEST_CASE("a long write then a read under dma: the read launched from the vector, RX_FULL never armed") {
    fresh();
    TxEngine::reset();
    RxEngine::reset();
    constexpr Clock clock;
    REQUIRE(Streamed::init(clock));
    uint8_t out[20]{};
    uint8_t in[12]{};
    Streamed::Request r{};
    r.addr = 0x48;
    r.tx = lend<Lease::reply>(static_cast<const uint8_t*>(out));
    r.tx_len = 20;
    r.rx = lend<Lease::reply>(static_cast<uint8_t*>(in));
    r.rx_len = 12;
    r.engine = I2cEngine::dma;
    REQUIRE_FALSE(Streamed::start(r));
    // Sixteen written bytes fill the FIFO: no read entry yet, no engine,
    // and RX_FULL is not armed for a read the receive engine will collect.
    CHECK(RxEngine::blocks == 0u);
    CHECK(peer_regs().IC_INTR_MASK == (I2cInterrupt::tx_abrt | I2cInterrupt::stop_det | I2cInterrupt::tx_empty));
    // Room for eight: the four written bytes left and the first read
    // command go in, the engines take the rest, TX_EMPTY stands down.
    peer_regs().IC_TXFLR = 8;
    peer_regs().IC_INTR_STAT = I2cInterrupt::tx_empty;
    CHECK_FALSE(Streamed::isr());
    CHECK(RxEngine::length == 12u);
    CHECK(TxEngine::length == 10u);
    CHECK(peer_regs().IC_DATA_CMD == i2c_read_entry({.restart = true}));
    CHECK(peer_regs().IC_DMA_CR == (I2cDmaControl::tx | I2cDmaControl::rx));
    CHECK(peer_regs().IC_INTR_MASK == (I2cInterrupt::tx_abrt | I2cInterrupt::stop_det));
    TxEngine::next_flags = TxEngine::flag_complete;
    CHECK_FALSE(Streamed::dma_isr());
    CHECK(peer_regs().IC_DATA_CMD == i2c_read_entry({.stop = true}));
    peer_regs().IC_TXFLR = 0;
    peer_regs().IC_INTR_STAT = I2cInterrupt::stop_det;
    CHECK(Streamed::isr());
    CHECK(Streamed::status() == i2c_ok);
    Streamed::release();
}

TEST_CASE("a chip with no alias binds the transmit engine at the register itself") {
    fresh();
    TxEngine::reset();
    RxEngine::reset();
    constexpr Clock clock;
    REQUIRE(Streamed::init(clock));
    CHECK(TxEngine::bound_at == reinterpret_cast<uintptr_t>(&peer_regs().IC_DATA_CMD));
    CHECK(RxEngine::bound_at == reinterpret_cast<uintptr_t>(&peer_regs().IC_DATA_CMD));
    Streamed::release();
}

namespace {

/// A pure write of `n` bytes under `dma` on the host whose chip has the alias.
void start_write(const uint8_t* out, uint8_t n) {
    WriteHost::Request w{};
    w.addr = 0x48;
    w.tx = lend<Lease::reply>(out);
    w.tx_len = n;
    w.engine = I2cEngine::dma;
    REQUIRE_FALSE(WriteHost::start(w));
}

void fresh_write_host() {
    fresh();
    WriteTxEngine::reset();
    WriteRxEngine::reset();
    constexpr Clock clock;
    REQUIRE(WriteHost::init(clock));
}

const uint8_t write_bytes[8] = {0x31, 0x32, 0x33, 0x34, 0x35, 0x36, 0x37, 0x38};

}   // namespace

TEST_CASE("the alias: the transmit engine is bound there, the receive engine at the register") {
    fresh_write_host();
    CHECK(WriteTxEngine::bound_at == reinterpret_cast<uintptr_t>(&peer_regs().IC_DATA_CMD) + 0x4000u);
    CHECK(WriteRxEngine::bound_at == reinterpret_cast<uintptr_t>(&peer_regs().IC_DATA_CMD));
    WriteHost::release();
}

TEST_CASE("the alias: a pure write under dma rides the transmit engine, its two ends the pump's") {
    fresh_write_host();
    start_write(write_bytes, 8);
    // The first entry by hand, the six between from the request's own
    // buffer in byte beats; only the two sources that end a tenure.
    CHECK(peer_regs().IC_DATA_CMD == i2c_write_entry(0x31));
    CHECK(WriteTxEngine::blocks == 1u);
    CHECK(WriteTxEngine::length == 6u);
    CHECK(WriteTxEngine::beat == 1u);
    CHECK_FALSE(WriteTxEngine::fixed);
    CHECK(WriteTxEngine::run_at == reinterpret_cast<uintptr_t>(write_bytes + 1));
    CHECK(WriteRxEngine::blocks == 0u);
    CHECK(peer_regs().IC_DMA_CR == I2cDmaControl::tx);
    CHECK(peer_regs().IC_INTR_MASK == (I2cInterrupt::tx_abrt | I2cInterrupt::stop_det));
    // A STOP before the last entry is another node's: the tenure goes on.
    peer_regs().IC_INTR_STAT = I2cInterrupt::stop_det;
    CHECK_FALSE(WriteHost::isr());
    // The block's end: the last entry with its STOP, the room being there.
    WriteTxEngine::next_flags = WriteTxEngine::flag_complete;
    peer_regs().IC_TXFLR = 4;
    CHECK_FALSE(WriteHost::dma_isr());
    CHECK(peer_regs().IC_DATA_CMD == i2c_write_entry(0x38, {.stop = true}));
    CHECK((peer_regs().IC_DMA_CR & I2cDmaControl::tx) == 0u);
    CHECK((peer_regs().IC_INTR_MASK & I2cInterrupt::tx_empty) == 0u);
    CHECK_FALSE(WriteTxEngine::busy());
    // The STOP ends it.
    peer_regs().IC_TXFLR = 0;
    peer_regs().IC_INTR_STAT = I2cInterrupt::stop_det;
    CHECK(WriteHost::isr());
    CHECK(WriteHost::status() == i2c_ok);
    CHECK(peer_regs().IC_DMA_CR == 0u);
    WriteHost::release();
}

TEST_CASE("the alias: a full FIFO at the block's end, the last entry waits for TX_EMPTY") {
    fresh_write_host();
    start_write(write_bytes, 8);
    WriteTxEngine::next_flags = WriteTxEngine::flag_complete;
    peer_regs().IC_TXFLR = SimDwApbI2c::fifo_depth;
    const uint32_t before = peer_regs().IC_DATA_CMD;
    CHECK_FALSE(WriteHost::dma_isr());
    CHECK(peer_regs().IC_DATA_CMD == before);
    CHECK((peer_regs().IC_INTR_MASK & I2cInterrupt::tx_empty) != 0u);
    peer_regs().IC_TXFLR = 8;
    peer_regs().IC_INTR_STAT = I2cInterrupt::tx_empty;
    CHECK_FALSE(WriteHost::isr());
    CHECK(peer_regs().IC_DATA_CMD == i2c_write_entry(0x38, {.stop = true}));
    CHECK((peer_regs().IC_INTR_MASK & I2cInterrupt::tx_empty) == 0u);
    peer_regs().IC_TXFLR = 0;
    peer_regs().IC_INTR_STAT = I2cInterrupt::stop_det;
    CHECK(WriteHost::isr());
    CHECK(WriteHost::status() == i2c_ok);
    WriteHost::release();
}

TEST_CASE("the alias: the three bytes the path starts at, and what stays on the pump") {
    fresh_write_host();
    start_write(write_bytes, 3);
    CHECK(WriteTxEngine::blocks == 1u);
    CHECK(WriteTxEngine::length == 1u);
    WriteTxEngine::next_flags = WriteTxEngine::flag_complete;
    peer_regs().IC_TXFLR = 0;
    CHECK_FALSE(WriteHost::dma_isr());
    CHECK(peer_regs().IC_DATA_CMD == i2c_write_entry(0x33, {.stop = true}));
    peer_regs().IC_INTR_STAT = I2cInterrupt::stop_det;
    CHECK(WriteHost::isr());

    // Two bytes have none between: both written by start().
    WriteTxEngine::reset();
    start_write(write_bytes, 2);
    CHECK(WriteTxEngine::blocks == 0u);
    CHECK(peer_regs().IC_DMA_CR == 0u);
    CHECK(peer_regs().IC_DATA_CMD == i2c_write_entry(0x32, {.stop = true}));
    peer_regs().IC_INTR_STAT = I2cInterrupt::stop_det;
    CHECK(WriteHost::isr());

    // `interrupt` touches no channel.
    WriteHost::Request p{};
    p.addr = 0x48;
    p.tx = lend<Lease::reply>(static_cast<const uint8_t*>(write_bytes));
    p.tx_len = 8;
    REQUIRE_FALSE(WriteHost::start(p));
    CHECK(WriteTxEngine::blocks == 0u);
    CHECK(peer_regs().IC_DMA_CR == 0u);
    peer_regs().IC_INTR_STAT = I2cInterrupt::stop_det;
    CHECK(WriteHost::isr());

    // A write before a read stays on the pump: its entries are written by
    // start(), and the channel's block is the read's commands.
    uint8_t in[8]{};
    WriteHost::Request wr{};
    wr.addr = 0x48;
    wr.tx = lend<Lease::reply>(static_cast<const uint8_t*>(write_bytes));
    wr.tx_len = 4;
    wr.rx = lend<Lease::reply>(static_cast<uint8_t*>(in));
    wr.rx_len = 8;
    wr.engine = I2cEngine::dma;
    REQUIRE_FALSE(WriteHost::start(wr));
    CHECK(WriteTxEngine::fixed);
    CHECK(WriteTxEngine::beat == 2u);
    CHECK(WriteTxEngine::length == 6u);
    CHECK(WriteRxEngine::length == 8u);
    WriteHost::release();
}

TEST_CASE("the alias: an abort in mid-write stops the channel before the abort is read away") {
    fresh_write_host();
    start_write(write_bytes, 8);
    CHECK(WriteTxEngine::busy());
    peer_regs().IC_TX_ABRT_SOURCE = I2cAbort::data_noack;
    peer_regs().IC_INTR_STAT = I2cInterrupt::tx_abrt;
    CHECK(WriteHost::isr());
    CHECK(WriteHost::status() == i2c_nack_data);
    CHECK(WriteTxEngine::faults == 1u);
    CHECK_FALSE(WriteTxEngine::busy());
    CHECK(peer_regs().IC_DMA_CR == 0u);
    // The next write starts from the top, under a disable: the abort left
    // the block not addressed.
    const uint32_t resets = WriteTxEngine::blocks;
    start_write(write_bytes, 8);
    CHECK(WriteTxEngine::blocks == resets + 1u);
    peer_regs().IC_TX_ABRT_SOURCE = I2cAbort::arb_lost;
    peer_regs().IC_INTR_STAT = I2cInterrupt::tx_abrt;
    CHECK(WriteHost::isr());
    CHECK(WriteHost::status() == i2c_arb_lost);
    WriteHost::release();
}

TEST_CASE("the alias: a bus error on the channel ends the tenure i2c_dma_fault, the block aborted") {
    fresh_write_host();
    start_write(write_bytes, 8);
    WriteTxEngine::next_flags = WriteTxEngine::flag_error;
    CHECK(WriteHost::dma_isr());
    CHECK(WriteHost::status() == i2c_dma_fault);
    CHECK(WriteTxEngine::faults == 1u);
    CHECK((peer_regs().IC_ENABLE & I2cEnable::abort) != 0u);
    CHECK(peer_regs().IC_DMA_CR == 0u);
    WriteHost::release();
}

TEST_CASE("dma on a host with no engines is refused at start(), nothing written") {
    fresh();
    constexpr Clock clock;
    REQUIRE(Host::init(clock));
    const uint32_t before = regs().IC_DATA_CMD;
    uint8_t in[4]{};
    Host::Request r{};
    r.addr = 0x42;
    r.rx = lend<Lease::reply>(static_cast<uint8_t*>(in));
    r.rx_len = 4;
    r.engine = I2cEngine::dma;
    CHECK(Host::start(r));
    CHECK(Host::status() == i2c_rejected);
    CHECK(Host::idle());
    CHECK(regs().IC_DATA_CMD == before);
    CHECK(regs().IC_INTR_MASK == 0u);
    // And a value outside the enumeration on the engined host.
    Streamed::Request bad{};
    bad.addr = 0x42;
    bad.engine = static_cast<I2cEngine>(2);
    REQUIRE(Streamed::init(clock));
    CHECK(Streamed::start(bad));
    CHECK(Streamed::status() == i2c_rejected);
    // The next request on the engineless host is served.
    r.engine = I2cEngine::interrupt;
    CHECK_FALSE(Host::start(r));
    CHECK(regs().IC_DATA_CMD == i2c_read_entry({.stop = true}));
    Streamed::release();
}

TEST_CASE("a bus error on the transmit channel ends an engined read with the engine's code") {
    fresh();
    TxEngine::reset();
    RxEngine::reset();
    constexpr Clock clock;
    REQUIRE(Streamed::init(clock));
    Streamed::Request big{};
    big.addr = 0x48;
    big.rx_len = 8;   // no buffer: the bytes are read and thrown away
    big.engine = I2cEngine::dma;
    REQUIRE_FALSE(Streamed::start(big));
    CHECK(RxEngine::discarded);
    TxEngine::next_flags = TxEngine::flag_error;
    CHECK(Streamed::dma_isr());
    CHECK(Streamed::status() == i2c_dma_fault);
    CHECK(Streamed::idle());
    CHECK(TxEngine::faults == 1u);
    CHECK((peer_regs().IC_ENABLE & I2cEnable::abort) != 0u);
    CHECK(peer_regs().IC_DMA_CR == 0u);

    Streamed::release();
}

TEST_CASE("a long read is taken half a FIFO an interrupt, its tail at the STOP") {
    fresh();
    constexpr Clock clock;
    REQUIRE(Host::init(clock));
    uint8_t in[20]{};
    Host::Request r{};
    r.addr = 0x42;
    r.rx = lend<Lease::reply>(static_cast<uint8_t*>(in));
    r.rx_len = 20;
    REQUIRE_FALSE(Host::start(r));
    // Sixteen read commands fit; four remain, and with sixteen out the
    // bytes coming back pace the refill: RX_FULL armed, TX_EMPTY not.
    CHECK(regs().IC_INTR_MASK == (I2cInterrupt::tx_abrt | I2cInterrupt::stop_det | I2cInterrupt::rx_full));
    CHECK(last_entry() == i2c_read_entry());

    // Eight bytes in: one entry takes them all (one level read) and pours
    // the four commands left, the last with STOP; twelve are owed, still
    // more than half a FIFO.
    regs().IC_DATA_CMD = 0x5A;
    regs().IC_RXFLR = 8;
    regs().IC_INTR_STAT = I2cInterrupt::rx_full;
    CHECK_FALSE(Host::isr());
    CHECK(in[0] == 0x5A);
    CHECK(in[7] == 0x5A);
    CHECK(in[8] == 0x00);
    CHECK(last_entry() == i2c_read_entry({.stop = true}));
    CHECK((regs().IC_INTR_MASK & I2cInterrupt::rx_full) != 0u);

    // Eight more: four owed, half a FIFO or less - RX_FULL stands down,
    // the STOP takes the tail.
    regs().IC_DATA_CMD = 0x6B;
    regs().IC_INTR_STAT = I2cInterrupt::rx_full;
    CHECK_FALSE(Host::isr());
    CHECK(in[15] == 0x6B);
    CHECK((regs().IC_INTR_MASK & I2cInterrupt::rx_full) == 0u);

    regs().IC_DATA_CMD = 0x7C;
    regs().IC_RXFLR = 4;
    regs().IC_INTR_STAT = I2cInterrupt::stop_det;
    CHECK(Host::isr());
    CHECK(Host::status() == i2c_ok);
    CHECK(in[16] == 0x7C);
    CHECK(in[19] == 0x7C);
    CHECK(regs().IC_INTR_MASK == 0u);
}

TEST_CASE("a read of half a FIFO or less is one interrupt: the STOP") {
    fresh();
    constexpr Clock clock;
    REQUIRE(Host::init(clock));
    uint8_t in[8]{};
    Host::Request r{};
    r.addr = 0x42;
    r.rx = lend<Lease::reply>(static_cast<uint8_t*>(in));
    r.rx_len = 8;
    REQUIRE_FALSE(Host::start(r));
    CHECK(regs().IC_INTR_MASK == (I2cInterrupt::tx_abrt | I2cInterrupt::stop_det));

    // A STOP with fewer bytes than were asked for is no success.
    regs().IC_DATA_CMD = 0x11;
    regs().IC_RXFLR = 7;
    regs().IC_INTR_STAT = I2cInterrupt::stop_det;
    CHECK(Host::isr());
    CHECK(Host::status() == i2c_bus_error);

    // The whole run at the STOP is.
    REQUIRE_FALSE(Host::start(r));
    regs().IC_DATA_CMD = 0x11;   // the start's own entry overwrote what the fake reads back
    regs().IC_RXFLR = 8;
    regs().IC_INTR_STAT = I2cInterrupt::stop_det;
    CHECK(Host::isr());
    CHECK(Host::status() == i2c_ok);
    CHECK(in[7] == 0x11);
}

TEST_CASE("a long write refills on TX_EMPTY until its last entry is in") {
    fresh();
    constexpr Clock clock;
    REQUIRE(Host::init(clock));
    uint8_t out[20]{};
    for (uint8_t i = 0; i < 20u; ++i) {
        out[i] = static_cast<uint8_t>(0x30u + i);
    }
    Host::Request r{};
    r.addr = 0x42;
    r.tx = lend<Lease::reply>(static_cast<const uint8_t*>(out));
    r.tx_len = 20;
    REQUIRE_FALSE(Host::start(r));
    CHECK(regs().IC_INTR_MASK == (I2cInterrupt::tx_abrt | I2cInterrupt::stop_det | I2cInterrupt::tx_empty));
    CHECK(last_entry() == i2c_write_entry(0x3F));

    // Half the FIFO drained: one level read, the four left, the last with
    // STOP, and TX_EMPTY stands down.
    regs().IC_TXFLR = 8;
    regs().IC_INTR_STAT = I2cInterrupt::tx_empty;
    CHECK_FALSE(Host::isr());
    CHECK(last_entry() == i2c_write_entry(0x43, {.stop = true}));
    CHECK((regs().IC_INTR_MASK & I2cInterrupt::tx_empty) == 0u);

    regs().IC_INTR_STAT = I2cInterrupt::stop_det;
    CHECK(Host::isr());
    CHECK(Host::status() == i2c_ok);
}

TEST_CASE("the address and the speed are written into the block only when they move") {
    fresh();
    constexpr Clock clock;
    REQUIRE(Host::init(clock));
    const uint8_t out[1] = {0x55};
    Host::Request r{};
    r.addr = 0x42;
    r.tx = lend<Lease::reply>(static_cast<const uint8_t*>(out));
    r.tx_len = 1;
    r.speed = I2cSpeed::fast_400k;
    const auto one = [&r] {
        REQUIRE_FALSE(Host::start(r));
        regs().IC_INTR_STAT = I2cInterrupt::stop_det;
        REQUIRE(Host::isr());
        CHECK(Host::status() == i2c_ok);
    };

    // The first tenure cycles the block: a disable, IC_TAR, an enable.
    const uint32_t down0 = SimDwApbI2cBench::disable_edges;
    one();
    CHECK(regs().IC_TAR == 0x42u);
    CHECK(SimDwApbI2cBench::disable_edges == down0 + 1u);

    // The same address at the same speed after a tenure that ended on its
    // STOP: the block is left enabled, its entries go straight in.
    one();
    one();
    CHECK(SimDwApbI2cBench::disable_edges == down0 + 1u);

    // Another speed: cycled, and the next one not.
    r.speed = I2cSpeed::fast_plus_1m;
    one();
    CHECK(SimDwApbI2cBench::disable_edges == down0 + 2u);
    one();
    CHECK(SimDwApbI2cBench::disable_edges == down0 + 2u);

    // Another address: cycled.
    r.addr = 0x43;
    one();
    CHECK(regs().IC_TAR == 0x43u);
    CHECK(SimDwApbI2cBench::disable_edges == down0 + 3u);

    // A tenure that ended on an abort leaves the block cycled at the next
    // start, the address unchanged: its STOP may still be on the wire, and
    // a STOP_DET left standing would end the next tenure for it.
    REQUIRE_FALSE(Host::start(r));
    regs().IC_INTR_STAT = I2cInterrupt::tx_abrt;
    regs().IC_TX_ABRT_SOURCE = I2cAbort::data_noack;
    REQUIRE(Host::isr());
    CHECK(Host::status() == i2c_nack_data);
    one();
    CHECK(SimDwApbI2cBench::disable_edges == down0 + 4u);

    // So does a recover(): the block comes back from its reset enabled,
    // and the next start cycles it once.
    const uint32_t down1 = SimDwApbI2cBench::disable_edges;
    CHECK(Host::recover());
    one();
    CHECK(SimDwApbI2cBench::disable_edges == down1 + 1u);
}

TEST_CASE("a client answers its own address and reports one event per call") {
    fresh();
    constexpr Clock clock;
    REQUIRE(Client::init(clock, {.address = 0x42, .ten_bit = true, .general_call = true,
                                 .speed = I2cSpeed::fast_400k}));
    CHECK(peer_regs().IC_SAR == 0x42u);
    CHECK(peer_regs().IC_ACK_GENERAL_CALL == 1u);
    CHECK((peer_regs().IC_CON & I2cControl::host_mode) == 0u);
    CHECK((peer_regs().IC_CON & I2cControl::ten_bit_client) != 0u);
    CHECK(peer_regs().IC_FS_SCL_HCNT == 111u);
    CHECK(peer_regs().IC_RX_TL == 0u);
    CHECK(SimDwApbI2cInterrupts::line_enabled[1]);

    Client::interrupts(Client::events, true);
    CHECK(peer_regs().IC_INTR_MASK == Client::events);

    // Nothing raised is no event.
    peer_regs().IC_INTR_STAT = 0;
    CHECK(Client::service() == I2cClientEvent::none);

    // THE LADDER, in the order the body reads it: an abort first,
    // whatever else stands with it.
    peer_regs().IC_INTR_STAT = I2cInterrupt::tx_abrt | I2cInterrupt::rd_req;
    peer_regs().IC_TX_ABRT_SOURCE = I2cAbort::client_flush;
    CHECK(Client::service() == I2cClientEvent::flushed);
    peer_regs().IC_INTR_STAT = I2cInterrupt::tx_abrt;
    peer_regs().IC_TX_ABRT_SOURCE = I2cAbort::client_arb_lost;
    CHECK(Client::service() == I2cClientEvent::error);

    peer_regs().IC_INTR_STAT = I2cInterrupt::rx_over | I2cInterrupt::rd_req;
    CHECK(Client::service() == I2cClientEvent::overrun);
    peer_regs().IC_INTR_STAT = I2cInterrupt::gen_call | I2cInterrupt::rd_req;
    CHECK(Client::service() == I2cClientEvent::general_call);
    // GEN_CALL stands through the address's acknowledge, so the call masks
    // it until the call's first data byte: one event, however many entries
    // that bit would have made.
    CHECK((peer_regs().IC_INTR_MASK & I2cInterrupt::gen_call) == 0u);

    // A read request outranks a byte received, and each says which way
    // the tenure is going.
    peer_regs().IC_INTR_STAT = I2cInterrupt::rd_req | I2cInterrupt::rx_full;
    CHECK(Client::service() == I2cClientEvent::byte_wanted);
    CHECK(Client::host_reads());
    peer_regs().IC_INTR_STAT = I2cInterrupt::rx_full;
    CHECK(Client::service() == I2cClientEvent::byte_received);
    CHECK_FALSE(Client::host_reads());
    // ... and the first byte received gives GEN_CALL back.
    CHECK(peer_regs().IC_INTR_MASK == Client::events);

    peer_regs().IC_INTR_STAT = I2cInterrupt::rx_done;
    CHECK(Client::service() == I2cClientEvent::nacked);
    peer_regs().IC_INTR_STAT = I2cInterrupt::restart_det | I2cInterrupt::stop_det;
    CHECK(Client::service() == I2cClientEvent::restart);
    peer_regs().IC_INTR_STAT = I2cInterrupt::stop_det;
    CHECK(Client::service() == I2cClientEvent::stop);

    // The one verb that cycles the block: refusing every data byte is a
    // disable, a store and an enable.
    CHECK(Client::acknowledge(false));
    CHECK(peer_regs().IC_SLV_DATA_NACK_ONLY == 1u);
    CHECK((peer_regs().IC_ENABLE & I2cEnable::enable) != 0u);
    CHECK(Client::acknowledge(true));
    CHECK(peer_regs().IC_SLV_DATA_NACK_ONLY == 0u);

    Client::release();
    CHECK_FALSE(SimDwApbI2cInterrupts::line_enabled[1]);
    CHECK(SimDwApbI2cBench::pad_function[peer_pins.sda] == 0u);
}

TEST_CASE("a rate change re-solves the table and rewrites the applied row") {
    fresh();
    constexpr Clock clock;
    REQUIRE(Host::init(clock));
    CHECK(Host::speed_ok(I2cSpeed::fast_plus_1m));

    // Down to a clock fast-mode-plus cannot reach: the row goes
    // unreachable and the applied one is rewritten for the new rate.
    CHECK(Host::prepare(12'000'000) == ClockReady::ready);
    Host::commit(12'000'000);
    CHECK(Host::reference_hz() == 12'000'000u);
    CHECK_FALSE(Host::speed_ok(I2cSpeed::fast_plus_1m));
    CHECK(Host::speed_ok(I2cSpeed::fast_400k));
    CHECK(regs().IC_SS_SCL_HCNT == Host::timing_of(I2cSpeed::standard_100k).hcnt);
    CHECK(regs().IC_SS_SCL_LCNT == Host::timing_of(I2cSpeed::standard_100k).lcnt);
    CHECK((regs().IC_ENABLE & I2cEnable::enable) != 0u);
    CHECK(Host::scl_hz(I2cSpeed::standard_100k) == 100'000u);
}
