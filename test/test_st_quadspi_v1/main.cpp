// The suite of ST's Quad-SPI interface, version 1 (test/st/quadspi_v1_suite.hpp),
// on the block's model (brio/host/sim_quadspi_v1.hpp): the letters a board
// runs, with the FIFO of 32 bytes and with that of 16, on bare pads and with a
// serial flash behind them (brio/host/sim_serial_nor.hpp), under cores from
// one that reads a register in a cycle to one that takes two hundred. A letter
// must pass on all of them, and the driver must break no rule of the manual
// on the way: the model lists each one broken (SimBus::breaches()).
//
// After the suite, what no board can stage, and the model's own rules broken
// one at a time to see that it notices.

#define DOCTEST_CONFIG_IMPLEMENT_WITH_MAIN
#include <doctest.h>

#include <stdint.h>

#include <algorithm>
#include <array>
#include <string>
#include <vector>

#include "host/sim_quadspi_v1.hpp"
#include "host/sim_serial_nor.hpp"
#include "../st/quadspi_v1_suite.hpp"
#include "../st/quadspi_v1_verbs.hpp"
#include "../st/sim_bench.hpp"

using namespace brio;

namespace {

template <typename Regs, bool flash_fitted>
struct SimDesk {
    using Chip = SimQuadspi<Regs>;
    using Clock = SimClock<64'000'000>;
    static constexpr SimPinSel clk{'A', 0, SimPinFunction::af1}, ncs{'A', 1, SimPinFunction::af1};
    static constexpr SimPinSel io0{'A', 2, SimPinFunction::af1}, io1{'A', 3, SimPinFunction::af1},
        io2{'A', 4, SimPinFunction::af1}, io3{'A', 5, SimPinFunction::af1};
    static constexpr SimPull pull_up = SimPull::up, pull_down = SimPull::down;
    static constexpr SimPinSpeed speed = SimPinSpeed::very_high;

    static constexpr bool has_flash = flash_fitted;
    static constexpr uint32_t flash_bytes = 1u << 20;
    static constexpr uint32_t flash_region = flash_bytes - 4096u;
    static constexpr uint32_t flash_hz = 32'000'000, flash_read_hz = 16'000'000;
    static constexpr uint32_t flash_deselect_ns = 50;
    static constexpr uint32_t flash_erase_us = 2'000, flash_page_us = 400;
    static constexpr bool flash_ddr_known = true;

    static uint8_t load8(const volatile uint8_t* at) { return static_cast<uint8_t>(SimBus::read(at, 1)); }
    static uint16_t load16(const volatile uint8_t* at) { return static_cast<uint16_t>(SimBus::read(at, 2)); }
    static uint32_t load32(const volatile uint8_t* at) { return SimBus::read(at, 4); }

    static uint32_t cycles() { return static_cast<uint32_t>(SimBus::now()); }
    static void idle() { SimBus::idle(); }
    static bool pending(uint8_t line) { return SimBus::pending(line); }
    static void clear_pending(uint8_t line) { SimBus::clear_pending(line); }

    using Console = SimConsole;
    static inline SimBench bench{};
    static inline SimSerialNor flash{flash_bytes};

    /// The machine at time zero; the flash's six pads on port P, a jumper each.
    static void power(const SimPace& pace, const SimSerialNorPace& nor = {});
};

template <typename Desk>
void bind() {
    SimBus::handler(Desk::Chip::line, [] { QuadspiV1Suite<Desk>::isr(); });
}

/// A pull-up of 55 kOhm against some 40 pF raises a wire to seven tenths of the
/// supply, where an input is sure to read it high, in 1.2 RC: 2.6 us. The falls
/// under a pull-down the pads' model does not slow.
constexpr uint32_t rise = 64u * 26u / 10u;   // cycles, at SimDesk's 64 MHz

template <typename Regs, bool flash_fitted>
void SimDesk<Regs, flash_fitted>::power(const SimPace& pace, const SimSerialNorPace& nor) {
    Chip::reset_machine(pace);
    for (uint8_t i = 2; i < 6u; ++i) {
        SimPads::slow({'A', i}, rise);
    }
    if constexpr (flash_fitted) {
        flash.power(nor);
        SimBus::attach(flash);
        SimSignal* const ends[]{&flash.clk, &flash.ncs, &flash.io[0], &flash.io[1], &flash.io[2], &flash.io[3]};
        for (uint8_t i = 0; i < 6u; ++i) {
            const SimPadName pad{'P', i};
            SimPads::route(pad, 1, *ends[i]);
            // The board's own pull on the select.
            SimPads::configure(pad, SimPadMode::function, i == 1u ? SimPull::up : SimPull::none, false, 1);
            SimPads::join({'A', i}, pad);
        }
    }
    bind<SimDesk>();
    QuadspiV1Suite<SimDesk>::note_reset();
}

using Bare32 = SimDesk<QuadspiV1Regs, false>;
using Bare16 = SimDesk<QuadspiV1G4Regs, false>;
using Flash32 = SimDesk<QuadspiV1Regs, true>;
using Flash16 = SimDesk<QuadspiV1G4Regs, true>;

struct Core {
    const char* name;
    SimPace pace;
};
constexpr Core cores[] = {
    {"a register a cycle", {.access = 1}},
    {"a Cortex-M's pace", {.access = 8, .jitter = 3, .latency = 6, .seed = 11}},
    {"slow", {.access = 24, .jitter = 12, .latency = 40, .seed = 5}},
    {"slower than most rates", {.access = 200, .jitter = 50, .seed = 3}},
};

std::string joined(const std::vector<std::string>& lines) {
    std::string all;
    for (const std::string& l : lines) {
        all += "  " + l + "\n";
    }
    return all;
}

template <typename Desk>
void one_letter(const SimLetter& l) {
    const SimScore s = Desk::bench.run(l);
    INFO(s.text);
    CHECK(s.fail == 0u);
    CHECK((s.pass + s.skipped > 0u || l.key == 'p'));
    const auto broken = SimBus::take_breaches();
    INFO("breaches:\n" << joined(broken));
    CHECK(broken.empty());
}

} // namespace

TEST_CASE_TEMPLATE("the suite of the Quad-SPI, version 1, on the model", Desk, Bare32, Bare16, Flash32, Flash16) {
    if (Desk::bench.letters().empty()) {
        QuadspiV1Suite<Desk>::letters();
    }
    for (const Core& core : cores) {
        INFO("on a core: " << std::string(core.name));
        for (const SimLetter& l : Desk::bench.letters()) {
            INFO("letter " << l.key);
            Desk::power(core.pace);
            one_letter<Desk>(l);
            one_letter<Desk>(l);   // and once more on the machine it left
        }
    }
}

TEST_CASE_TEMPLATE("the letters in both orders, nothing reset between them", Desk, Bare32, Bare16, Flash32, Flash16) {
    if (Desk::bench.letters().empty()) {
        QuadspiV1Suite<Desk>::letters();
    }
    std::vector<SimLetter> order = Desk::bench.letters();
    Desk::power(cores[1].pace);
    for (const bool reversed : {false, true}) {
        if (reversed) {
            std::reverse(order.begin(), order.end());
        }
        for (const SimLetter& l : order) {
            INFO("letter " << l.key << (reversed ? ", in reverse" : ""));
            one_letter<Desk>(l);
        }
    }
}

// =============================================================================
// What only a simulator can stage
// =============================================================================

namespace {

namespace v = quadspi_v1_verbs;

/// The driver over a machine with a flash, configured as a program would.
template <typename Desk>
struct Rig {
    using Q = QuadspiV1<typename Desk::Chip>;
    using M = typename Desk::Chip::Model;
    static constexpr QspiConfig cfg{.prescaler = 1, .fifo_threshold = 4, .address_bits = 20, .cs_high_cycles = 2};
    static constexpr QspiCommand quad_ddr{.instruction = 0xED, .address_lines = QspiLines::four, .dummy_cycles = 8,
                                          .data_lines = QspiLines::four, .ddr = true};

    static M& model() { return Desk::Chip::model; }
    static void pads() {
        const auto take = []<SimPinSel sel>() { SimPin<sel>::function(sel.function, {.speed = Desk::speed}); };
        take.template operator()<Desk::clk>();
        take.template operator()<Desk::ncs>();
        take.template operator()<Desk::io0>();
        take.template operator()<Desk::io1>();
        take.template operator()<Desk::io2>();
        take.template operator()<Desk::io3>();
    }
    static void up(const SimPace& pace, const SimSerialNorPace& nor = {}, const QspiConfig& c = cfg) {
        Desk::power(pace, nor);
        pads();
        CHECK(Q::init(c));
        for (uint32_t i = 0; i < 2048u; ++i) {
            Desk::flash.memory[i] = byte(i);
        }
    }
    static uint8_t byte(uint32_t i) { return static_cast<uint8_t>((i * 0x9E37u) >> 7); }
    static bool same(const uint8_t* got, uint32_t at, uint32_t n) {
        for (uint32_t i = 0; i < n; ++i) {
            if (got[i] != byte(at + i)) {
                return false;
            }
        }
        return true;
    }
    static bool clean() {
        const auto broken = SimBus::take_breaches();
        INFO("breaches:\n" << joined(broken));
        CHECK(broken.empty());
        return broken.empty();
    }
};

} // namespace

TEST_CASE_TEMPLATE("the byte too many of ES0321 2.4.1 is taken out, and the next read is right", Desk, Flash32, Flash16) {
    using R = Rig<Desk>;
    for (const Core& core : cores) {
        R::up(core.pace);
        R::model().extra_byte = true;
        for (const uint32_t len : {1u, 5u, 16u, 32u, 70u}) {
            uint8_t b[72] = {};
            CHECK(R::Q::read(R::quad_ddr, 3, b, len) == QspiStatus::ok);
            CHECK(R::same(b, 3, len));
            CHECK(b[len] == 0u);
            CHECK(!R::Q::busy());
            CHECK(R::Q::fifo_level() == 0u);
        }
        R::clean();
    }
}

TEST_CASE("a transfer error with BUSY down behind it is told as well") {
    if (Bare32::bench.letters().empty()) {
        QuadspiV1Suite<Bare32>::letters();
    }
    for (const Core& core : cores) {
        for (const SimLetter& l : Bare32::bench.letters()) {
            if (l.key == 'k' || l.key == 'n') {
                Bare32::power(core.pace);
                Bare32::Chip::model.error_idles = true;
                one_letter<Bare32>(l);
            }
        }
    }
}

TEST_CASE_TEMPLATE("data later than half a cycle: wrong as it is, right with the sample shifted", Desk, Flash32) {
    using R = Rig<Desk>;
    // CLK at an eighth: half a cycle is 4 of the core's, the data comes after 5.
    QspiConfig cfg = R::cfg;
    cfg.prescaler = 7;
    uint8_t b[40] = {};
    R::up(cores[0].pace, {.valid = 5}, cfg);
    CHECK(R::Q::read(v::fast_read, 0, b, 40) == QspiStatus::ok);
    CHECK(!R::same(b, 0, 40));
    cfg.sample_shift = true;
    R::up(cores[0].pace, {.valid = 5}, cfg);
    CHECK(R::Q::read(v::fast_read, 0, b, 40) == QspiStatus::ok);
    CHECK(R::same(b, 0, 40));
    R::clean();
}

TEST_CASE_TEMPLATE("the verbs never hold the bus, never mask an interrupt, at any speed of the wire", Desk, Flash32, Flash16) {
    using R = Rig<Desk>;
    for (const Core& core : cores) {
        for (const uint8_t prescaler : {uint8_t{0}, uint8_t{1}, uint8_t{6}, uint8_t{40}}) {
            QspiConfig cfg = R::cfg;
            cfg.prescaler = prescaler;
            R::up(core.pace, {}, cfg);
            uint8_t b[300] = {};
            for (const uint32_t len : {1u, 4u, 15u, 16u, 17u, 31u, 33u, 256u, 300u}) {
                CHECK(R::Q::read(v::quad_read, 7, b, len) == QspiStatus::ok);
                CHECK(R::same(b, 7, len));
            }
            CHECK(R::Q::command(v::write_enable) == QspiStatus::ok);
            CHECK(R::Q::write(v::page_program, 0x1000, b, 256) == QspiStatus::ok);
            CHECK(Desk::flash.last_command() == v::page_program.instruction);
            CHECK(Desk::flash.last_address() == 0x1000u);
            CHECK(std::equal(b, b + 256, Desk::flash.memory.begin() + 0x1000));
            CHECK(R::model().stalls() == 0u);
            CHECK(SimBus::masked_most() == 0u);
            R::clean();
        }
    }
}

TEST_CASE_TEMPLATE("the window opened behind an erase sends nothing that the flash carries out", Desk, Flash32) {
    using R = Rig<Desk>;
    constexpr QspiCommand erase{.instruction = 0x20, .address_lines = QspiLines::one};
    for (const Core& core : cores) {
        R::up(core.pace);
        CHECK(R::Q::command(v::write_enable) == QspiStatus::ok);
        CHECK(R::Q::command(erase, 0x3003) == QspiStatus::ok);
        CHECK(Desk::flash.last_address() == 0x3003u);
        SimBus::advance(30'000);
        CHECK(R::Q::map(v::quad_read));
        CHECK(Desk::load8(R::Q::window() + 5) == R::byte(5));
        CHECK(Desk::load32(R::Q::window() + 0x3000) == 0xFFFF'FFFFu);
        CHECK(R::Q::unmap());
        R::clean();
    }
}

TEST_CASE_TEMPLATE("the window opened behind an erase that did not go out does not send it", Desk, Flash32, Flash16) {
    using R = Rig<Desk>;
    constexpr QspiCommand erase{.instruction = 0x20, .address_lines = QspiLines::one};
    for (const Core& core : cores) {
        INFO("on a core: " << std::string(core.name));
        for (const bool past_the_size : {true, false}) {
            INFO("the erase ended in " << std::string(past_the_size ? "error" : "timeout"));
            // At the slowest CLK a bound of two looks runs out in the instruction.
            QspiConfig cfg = R::cfg;
            cfg.prescaler = past_the_size ? cfg.prescaler : 255;
            R::up(core.pace, {}, cfg);
            Desk::flash.memory[0x3001] = 0x5A;
            CHECK(R::Q::command(v::write_enable) == QspiStatus::ok);
            CHECK(R::Q::command(erase, past_the_size ? Desk::flash_bytes : 0x3000u, past_the_size ? 40'000'000u : 2u) ==
                  (past_the_size ? QspiStatus::error : QspiStatus::timeout));
            CHECK(R::Q::map(v::quad_read));
            SimBus::advance(60'000);
            CHECK(Desk::flash.last_command() != erase.instruction);
            CHECK(Desk::flash.memory[1] == R::byte(1));
            CHECK(Desk::flash.memory[0x3001] == 0x5A);
            CHECK(Desk::load8(R::Q::window() + 1) == R::byte(1));
            CHECK(R::Q::unmap());
            R::clean();
        }
    }
}

/// A part whose manual does not give the window's place.
struct Unknown : SimQuadspi<QuadspiV1Regs> {
    static constexpr SimQuadspiWindowFacts window_facts{.known = false, .bytes = 0};
    static const volatile uint8_t* window() { return nullptr; }
};

TEST_CASE("map() refuses, and window() is null, where the table does not know the place") {
    Bare32::power({});
    using Q = QuadspiV1<Unknown>;
    CHECK(Q::init(Rig<Bare32>::cfg));
    const uint64_t before = SimBus::accesses();
    CHECK(!Q::map(v::fast_read));
    CHECK(SimBus::accesses() == before);
    CHECK((Q::window() == nullptr));
    CHECK(!Q::mapped());
}

TEST_CASE("every verb compiles, and runs, over both descriptions") {
    uint8_t b[16] = {};
    uint32_t st = 0;
    Bare32::power({});
    v::every_verb<QuadspiV1<Bare32::Chip>>(b, st);
    Bare16::power({});
    v::every_verb<QuadspiV1<Bare16::Chip>>(b, st);
    (void)SimBus::take_breaches();   // the address read there is past the pads' settling: nothing is judged
}

TEST_CASE("the poll's time-out hands back what was read last, a poll that finds nothing at all ends too") {
    using R = Rig<Flash32>;
    R::up(cores[1].pace);
    uint32_t st = 0x77;
    CHECK(R::Q::poll(v::read_status, 0, 1, 0x02, 0x02, 4, false, st, 3'000) == QspiStatus::timeout);
    CHECK(st == 0u);
    CHECK(!R::Q::busy());
    CHECK(R::Q::command(v::write_enable) == QspiStatus::ok);
    CHECK(R::Q::poll(v::read_status, 0, 1, 0x02, 0x02, 4, false, st, 3'000) == QspiStatus::ok);
    CHECK(st == 2u);
    R::clean();
}

// =============================================================================
// The model's own rules, broken
// =============================================================================

namespace {

using Rules = Rig<Flash32>;
using RQ = Rules::Q;
using Rg = QuadspiV1Regs;

/// What the model says of `offence`, the machine up and at rest before it.
template <typename Offence>
std::string told(Offence offence) {
    Rules::up({});
    (void)SimBus::take_breaches();
    offence(RQ::regs());
    SimBus::advance(5'000);
    return joined(SimBus::take_breaches());
}
bool has(const std::string& all, const char* one) { return all.find(one) != std::string::npos; }

} // namespace

TEST_CASE("the model notices each rule broken") {
    using Ccr = Rg::Ccr;
    const auto word = [](const QspiCommand& c, uint32_t mode) { return RQ::ccr_word(c, mode); };
    CHECK(has(told([](auto& r) { RQ::clock(false); r.CR = 1u; }), "clock gate closed"));
    CHECK(has(told([&](auto& r) { r.CR = 0u; r.CCR = word(v::write_enable, 0); }), "disabled block"));
    CHECK(has(told([&](auto& r) {
        r.DLR = 63u;
        r.CCR = word(v::read_status, 1);
        r.AR = 4u;
    }), "AR written while BUSY"));
    CHECK(has(told([&](auto& r) { r.DLR = 63u; r.CCR = word(v::read_status, 1); r.DLR = 1u; }), "DLR.DL changed with BUSY"));
    CHECK(has(told([&](auto& r) { r.DLR = 63u; r.CCR = word(v::read_status, 1); RQ::clock(false); }), "gate closed under"));
    CHECK(has(told([&](auto& r) { r.CCR = word(v::read_status, 1); store8(r.DR, 1); }), "DR written while no command"));
    CHECK(has(told([](auto& r) { (void)load8(r.DR); }), "indirect-write mode"));
    CHECK(has(told([&](auto& r) {
        r.DLR = 0u;
        r.CCR = word(v::read_status, 1);
        SimBus::advance(1'000);
        (void)static_cast<uint32_t>(r.DR);
    }), "more bytes than the FIFO holds"));
    CHECK(has(told([&](auto& r) { r.CCR = word(v::fast_read, 0); r.AR = 0u; store8(r.DR, 1); }), "2.4.2"));
    CHECK(has(told([&](auto& r) {
        r.CCR = word({.instruction = 0x6B, .address_lines = QspiLines::one, .data_lines = QspiLines::four}, 1);
        r.AR = 0u;
    }), "no dummy cycle"));
    CHECK(has(told([&](auto& r) { r.CR = r.CR | Rg::Cr::sshift; r.CCR = word(Rules::quad_ddr, 1); r.AR = 0u; }), "SSHIFT"));
    CHECK(has(told([&](auto& r) {
        r.CR = r.CR & ~Rg::Cr::prescaler.mask;
        r.CCR = word(Rules::quad_ddr, 1);
        r.AR = 0u;
    }), "prescaler at 0"));
    CHECK(has(told([&](auto& r) { r.DLR = 4u; r.CCR = word(v::read_status, 2); }), "more than four bytes"));
    CHECK(has(told([](auto& r) { r.CCR = 0x06u; }), "no phase"));
    CHECK(has(told([](auto& r) { r.CR = r.CR | Rg::Cr::tcen; }), "2.4.4"));
    CHECK(has(told([](auto& r) { r.CR = r.CR | Rg::Cr::dmaen; }), "DMA"));
    CHECK(has(told([](auto& r) { r.CR = r.CR | (1u << 5); }), "reserved bit"));
    CHECK(has(told([](auto&) { (void)Flash32::load8(RQ::window()); }), "outside memory-mapped mode"));
    CHECK(has(told([](auto&) { (void)RQ::map(v::quad_read); (void)Flash32::load8(RQ::window() + (1u << 20)); }), "past the flash's size"));
    CHECK(has(told([&](auto& r) {
        r.CCR = word(v::read_status, 1);
        SimBus::advance(1'000);
        (void)load8(r.DR);
        r.CCR = word({.instruction = 0x0B, .address_lines = QspiLines::none, .data_lines = QspiLines::one}, 0);
        r.AR = 3u;
        r.CCR = word(v::fast_read, Ccr::memory_mapped);
        (void)Flash32::load8(RQ::window());
    }), "2.4.3"));
    // The flash's own: selected again too soon.
    Rules::up({}, {.deselect = 100});
    (void)RQ::command(v::write_enable);
    (void)RQ::command(v::write_enable);
    CHECK(has(joined(SimBus::take_breaches()), "selected again"));
}

TEST_CASE("the model's stall: a DR read before its bytes waits for them, and a store into a full FIFO for room") {
    Rules::up({});
    auto& r = RQ::regs();
    r.DLR = 3u;
    r.CCR = RQ::ccr_word(v::fast_read, 1);
    r.AR = 0u;
    const uint32_t w = r.DR;
    CHECK(w == (uint32_t{Rules::byte(0)} | uint32_t{Rules::byte(1)} << 8 | uint32_t{Rules::byte(2)} << 16 |
                uint32_t{Rules::byte(3)} << 24));
    CHECK(Rules::model().stalls() == 1u);
    SimBus::advance(100);
    CHECK(!RQ::busy());
    r.DLR = 99u;
    r.CCR = RQ::ccr_word(v::page_program, 0);
    r.AR = 0u;
    for (uint32_t i = 0; i < 40u; ++i) {
        store8(r.DR, 1);
    }
    CHECK(Rules::model().stalls() > 1u);
    CHECK(RQ::abort());
    Rules::clean();
}
