// The audio face of WCH's SPI (test/wch/i2s_v1_suite.hpp) on the model
// (brio/host/sim_wch_spi_v1.hpp, whose I2S is sim_i2s_v2.hpp's), with each
// question the manual leaves open answered both ways; then what a board
// cannot put to it.

#define DOCTEST_CONFIG_IMPLEMENT_WITH_MAIN
#include <doctest.h>

#include "../wch/sim_spi_desk.hpp"

using namespace brio;

namespace {

using Desk = SimWchI2sDesk;
using Suite = WchI2sV1Suite<Desk>;

const std::vector<SimLetter>& letters() {
    if (Desk::bench.letters().empty()) {
        Suite::letters();
    }
    return Desk::bench.letters();
}

} // namespace

TEST_CASE("the audio suite, whichever way the open questions are answered") {
    struct World {
        const char* name;
        bool on_level;
        bool lost;
        uint32_t kernel_cycles;
        uint8_t core;
    };
    static constexpr World worlds[] = {
        {"a client starts on WS's level, words are lost until OVR is cleared", true, true, 1, 0},
        {"on WS's edge, the next word is taken", false, false, 1, 1},
        {"on its level, the clock at half the core's", true, false, 2, 2},
        {"on its edge, a slow core", false, true, 1, 3},
    };
    for (const World& w : worlds) {
        for (const SimLetter& l : letters()) {
            const std::string name = std::string("[") + l.key + "] " + l.title + ": " + w.name;
            SUBCASE(name.c_str()) {
                Desk::power<Suite>(sim_cores[w.core].pace, sim_cores[w.core].dma);
                SimI2sV2::starts_on_level = w.on_level;
                SimI2sV2::lost_until_cleared = w.lost;
                SimI2sV2::kernel_cycles = w.kernel_cycles;
                (void)sim_exact<Desk>(l);
            }
        }
    }
}

TEST_CASE("the audio letters behind one another, no reset between") {
    (void)letters();
    const std::string wrong =
        letter_orders(Desk::bench, [] { Desk::power<Suite>(sim_cores[0].pace, sim_cores[0].dma); }, "cde");
    CHECK_MESSAGE(wrong.empty(), wrong);
}

TEST_CASE("the verbs of the register that holds the enables, against a vector that drops its own") {
    using I2s = WchI2sV1<Desk::Chip, Desk::client>;
    static constexpr uint8_t line = 20;
    struct Vector {
        static void host_isr() {}
        static void client_isr() {}
        static void dma_isr() {}
        static void hand() {
            I2s::rxne_interrupt(false);
            SimBus::disable(line);
        }
    };
    static SimMetronome timer;
    struct Verb {
        const char* name;
        void (*run)();
        uint32_t bits;
    };
    static constexpr Verb verbs[] = {
        {"configure", [] { (void)I2s::configure({.dma_receive = true}); }, WchSpiV1Regs::Ctlr2::rxdmaen},
        {"error_interrupt", [] { I2s::error_interrupt(true); }, WchSpiV1Regs::Ctlr2::errie},
    };
    for (const Verb& v : verbs) {
        for (uint32_t lead = 0; lead < 80u; ++lead) {
            CAPTURE(v.name);
            CAPTURE(lead);
            Desk::power<Vector>({.access = 5, .entry = 4});
            SimBus::wire(line, [](const void*) { return false; }, nullptr);
            timer.power_on(500, line);
            SimBus::handler(line, &Vector::hand);
            I2s::bus_clock(true);
            I2s::rxne_interrupt(true);
            SimBus::advance(500u - lead - SimBus::now());
            v.run();
            SimBus::advance(200);
            CHECK((static_cast<uint32_t>(I2s::regs().CTLR2)) == v.bits);
            const auto broken = SimBus::take_breaches();
            CHECK_MESSAGE(broken.empty(), sim_lines(broken));
        }
    }
}

TEST_CASE("claim_pads(): the pads each role drives, the master clock's too, and release_pads()") {
    using I2s = WchI2sV1<Desk::Chip, Desk::client>;
    static constexpr SimWchI2sPins pins = Desk::Chip::i2s_pins(Desk::client);
    using Ws = Desk::Chip::Pad<pins.ws>;
    using Ck = Desk::Chip::Pad<pins.ck>;
    using Sd = Desk::Chip::Pad<pins.sd>;
    using Mck = Desk::Chip::Pad<pins.mck>;
    Desk::power<Suite>({.access = 1});
    I2s::bus_clock(true);
    for (const WchI2sV1Mode m : {WchI2sV1Mode::host_transmit, WchI2sV1Mode::client_receive,
                                 WchI2sV1Mode::host_receive, WchI2sV1Mode::client_transmit}) {
        CAPTURE(static_cast<int>(m));
        CHECK(I2s::claim_pads<pins>(m));
        CHECK(Ws::by_block() == wch_i2s_v1_mode_is_host(m));
        CHECK(Ck::by_block() == wch_i2s_v1_mode_is_host(m));
        CHECK(Mck::by_block() == wch_i2s_v1_mode_is_host(m));
        CHECK(Sd::by_block() == wch_i2s_v1_mode_is_transmit(m));
        I2s::release_pads<pins>();
        CHECK(!(Ws::by_block() || Ck::by_block() || Mck::by_block() || Sd::by_block()));
    }
}

TEST_CASE("claim_pads() brings the instance back to its column") {
    using I2s = WchI2sV1<Desk::Chip, Desk::host>;
    Desk::power<Suite>({.access = 1});
    I2s::bus_clock(true);
    REQUIRE(I2s::remap(1));
    for (const SimLetter& l : letters()) {
        if (l.key == 'c') {
            (void)sim_exact<Desk>(l);
        }
    }
}
