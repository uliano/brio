// What only the simulator can judge of the I2S of ST's SPI driver, version
// 2 (brio/st/spi_v2.hpp), beside the letters that a board and the model run
// alike (test/st/spi_v2_i2s_suite.hpp, run by test/test_st_spi_v2): the
// waveforms, the master clock and the clocks a shutdown lets out, seen by a
// logic analyzer of its own (Wire below), and what the model chose where the
// manual is silent (brio/host/sim_i2s_v2.hpp). Two instances are joined by
// jumpers, instance 1 the master of the wire and instance 2 its slave. The
// analyzer knows nothing of the driver nor of the model and is compared with
// the waveforms of RM0090 Rev 22 28.4.3. Section and figure numbers are that
// manual's.
// Run with: ctest --preset host (or ctest --preset host -R test_st_spi_v2_i2s)

#define DOCTEST_CONFIG_IMPLEMENT_WITH_MAIN
#include <doctest.h>

#include <stdint.h>

#include <algorithm>
#include <initializer_list>
#include <span>
#include <string>
#include <vector>

#include "host/sim_spi_v2.hpp"

using namespace brio;

namespace {

using S1 = I2sV2<SimSpiV2Chip, 1>;   // the master
using S2 = I2sV2<SimSpiV2Chip, 2>;   // the slave

using Half = std::vector<uint16_t>;

constexpr uint32_t ker_hz = 64'000'000;

// =============================================================================
// The desk: pads, jumpers, the analyzer
// =============================================================================

constexpr SimPadName ck1{'A', 5}, ws1{'A', 4}, sd1{'A', 7}, mck1{'A', 3};
constexpr SimPadName ck2{'B', 13}, ws2{'B', 12}, sd2{'B', 15};

/// The analyzer: every move of CK, WS and MCK with its instant, and what WS
/// and SD were at each edge of CK.
struct Wire {
    struct Edge {
        uint64_t at;
        bool ck, ws, sd;
    };
    struct Move {
        uint64_t at;
        bool level;
    };
    static inline SimSignal ck, ws, sd, mck;
    static inline std::vector<Edge> edges;
    static inline std::vector<Move> ws_moves, sd_moves, mck_moves;

    static void attach() {
        edges.clear();
        ws_moves.clear();
        sd_moves.clear();
        mck_moves.clear();
        ck.moved = [](void*) { edges.push_back({SimBus::now(), ck.seen, ws.seen, sd.seen}); };
        ws.moved = [](void*) { ws_moves.push_back({SimBus::now(), ws.seen}); };
        sd.moved = [](void*) { sd_moves.push_back({SimBus::now(), sd.seen}); };
        mck.moved = [](void*) { mck_moves.push_back({SimBus::now(), mck.seen}); };
        clip({'D', 0}, ck, ck1);
        clip({'D', 1}, ws, ws1);
        clip({'D', 2}, sd, sd1);
        clip({'D', 3}, mck, mck1);
    }
    /// The edges that read the data: the falling ones in PCM, the rising
    /// ones elsewhere (28.4.3).
    static std::vector<Edge> reading(bool pcm) {
        std::vector<Edge> out;
        for (const Edge& e : edges) {
            if (e.ck != pcm) {
                out.push_back(e);
            }
        }
        return out;
    }

private:
    static void clip(SimPadName at, SimSignal& s, SimPadName wire) {
        SimPads::route(at, 1, s);
        SimPads::join(wire, at);
        SimPads::configure(at, SimPadMode::function, SimPull::none, false, 1);
    }
};

/// The machine at time zero, both instances clocked and wired, no line
/// enabled.
void desk(const SimPace& pace) {
    SimSpiV2Chip::reset(pace);
    SimPads::join(ck1, ck2);
    SimPads::join(ws1, ws2);
    SimPads::join(sd1, sd2);
    Wire::attach();
    S1::bus_clock(true);
    S2::bus_clock(true);
    for (const SimPadName p : {ck1, ws1, sd1, mck1, ck2, ws2, sd2}) {
        SimPads::configure(p, SimPadMode::function, SimPull::none, false, 5);
    }
}

void no_breach() {
    for (const std::string& b : SimBus::breaches()) {
        FAIL_CHECK(b);
    }
}

// =============================================================================
// The formats, and what 28.4.3 puts on the wire for each
// =============================================================================

struct Format {
    I2sV2Standard standard;
    bool long_sync;
    I2sV2DataLength data;
    I2sV2ChannelLength channel;

    bool pcm() const { return standard == I2sV2Standard::pcm; }
    bool lsb() const { return standard == I2sV2Standard::lsb_justified; }
    int data_bits() const { return data == I2sV2DataLength::bits16 ? 16 : data == I2sV2DataLength::bits24 ? 24 : 32; }
    int channel_bits() const { return data != I2sV2DataLength::bits16 || channel == I2sV2ChannelLength::bits32 ? 32 : 16; }
    /// Accesses to DR a channel takes.
    size_t halves() const { return data == I2sV2DataLength::bits16 ? 1 : 2; }

    I2sV2Config config(I2sV2Mode mode, uint32_t divider, bool idle_high) const {
        return {.mode = mode,
                .standard = standard,
                .pcm_long_frame = long_sync,
                .data = data,
                .channel = channel,
                .clock_idle_high = idle_high,
                .div = static_cast<uint8_t>(divider / 2u),
                .odd = divider % 2u != 0u};
    }
    /// The channel as the wire carries it, first bit highest, from the
    /// half-words written for it (figures 264 to 278).
    uint32_t image(const uint16_t* h) const {
        const uint32_t a = h[0];
        switch (data) {
            case I2sV2DataLength::bits16: return channel_bits() == 32 && !lsb() ? a << 16 : a;
            case I2sV2DataLength::bits24: return lsb() ? (a & 0xFFu) << 16 | h[1] : a << 16 | (h[1] & 0xFF00u);
            default: return a << 16 | h[1];
        }
    }
    /// What the receiver reads for half-word `i` of those written.
    uint16_t received(const Half& sent, size_t i) const {
        if (data != I2sV2DataLength::bits24) {
            return sent[i];
        }
        const bool first = i % 2u == 0u;
        return lsb() ? (first ? sent[i] & 0x00FFu : sent[i]) : (first ? sent[i] : sent[i] & 0xFF00u);
    }
    /// CHSIDE of half-word `i`: the left channel first.
    bool right(size_t i) const { return (i / halves()) % 2u != 0u; }
    /// WS at bit `b` of a channel (figures 264, 270, 273, 279).
    bool ws(bool right, int b) const {
        const bool last = b == channel_bits() - 1;
        switch (standard) {
            case I2sV2Standard::philips: return last ? !right : right;
            case I2sV2Standard::pcm: return long_sync ? b < 13 : last;
            default: return !right;
        }
    }
    /// WS at the reading edges before the first bit, which the manual does not
    /// draw: the model's choice. With CK high at rest its rise at the enable is
    /// one of them, but for PCM.
    std::vector<bool> lead(bool idle_high) const {
        if (standard == I2sV2Standard::philips) {
            return {true, false};
        }
        if (!pcm()) {
            return idle_high ? std::vector<bool>{false} : std::vector<bool>{false, false};
        }
        std::vector<bool> l;
        if (idle_high) {
            l.push_back(false);
        }
        if (!long_sync) {
            l.push_back(true);
        }
        return l;
    }
};

std::vector<Format> formats() {
    std::vector<Format> out;
    struct Std {
        I2sV2Standard s;
        bool l;
    };
    for (const Std s : {Std{I2sV2Standard::philips, false}, Std{I2sV2Standard::msb_justified, false},
                        Std{I2sV2Standard::lsb_justified, false}, Std{I2sV2Standard::pcm, false},
                        Std{I2sV2Standard::pcm, true}}) {
        out.push_back({s.s, s.l, I2sV2DataLength::bits16, I2sV2ChannelLength::bits16});
        out.push_back({s.s, s.l, I2sV2DataLength::bits16, I2sV2ChannelLength::bits32});
        // The channel is 32 bits whatever CHLEN says (28.5.8): it says 16.
        out.push_back({s.s, s.l, I2sV2DataLength::bits24, I2sV2ChannelLength::bits16});
        out.push_back({s.s, s.l, I2sV2DataLength::bits32, I2sV2ChannelLength::bits32});
    }
    return out;
}

#define NAME_FORMAT(f)                                       \
    CAPTURE(static_cast<int>((f).standard));                 \
    CAPTURE((f).long_sync);                                  \
    CAPTURE((f).data_bits());                                \
    CAPTURE((f).channel_bits())

/// Half-words with both bytes telling, no two alike.
Half pattern(size_t n) {
    Half out(n);
    for (size_t i = 0; i < n; ++i) {
        out[i] = static_cast<uint16_t>(0x8EA1u + i * 0x1357u);
    }
    return out;
}

// =============================================================================
// Two ends polled by one core
// =============================================================================

struct Heard {
    Half value{};
    std::vector<bool> right{};
    std::vector<bool> asked{};    ///< CHSIDE at each write of the transmitter
    uint32_t flags = 0;           ///< every SR either end showed
};

/// `Tx` fed from `out` and `Rx` emptied until `want` half-words are in. A
/// turn is four accesses at most: two of SR, two of DR.
template <typename Tx, typename Rx>
void pump(Heard& h, const Half& out, size_t want) {
    const uint64_t limit = SimBus::now() + 4'000'000u;   // a time-out only
    while (h.value.size() < want && SimBus::now() < limit) {
        const uint32_t t = Tx::status();
        h.flags |= t;
        if ((t & SpiV2Flag::txe) != 0u && h.asked.size() < out.size()) {
            h.asked.push_back((t & SpiV2Regs::Sr::chside) != 0u);
            Tx::data(out[h.asked.size() - 1u]);
        }
        const uint32_t r = Rx::status();
        h.flags |= r;
        if ((r & SpiV2Flag::rxne) != 0u) {
            h.right.push_back((r & SpiV2Regs::Sr::chside) != 0u);
            h.value.push_back(Rx::data());
        }
    }
}

void judge(const Format& f, const Heard& h, const Half& sent, size_t want) {
    REQUIRE(h.value.size() == want);
    for (size_t i = 0; i < want; ++i) {
        CAPTURE(i);
        CHECK(h.value[i] == f.received(sent, i));
        if (!f.pcm()) {
            CHECK(h.right[i] == f.right(i));
        }
    }
    if (!f.pcm()) {
        for (size_t i = 0; i < h.asked.size(); ++i) {
            CAPTURE(i);
            CHECK(h.asked[i] == f.right(i));
        }
    }
    CHECK((h.flags & (SpiV2Flag::errors)) == 0u);
}

I2sV2Config slave_config(const Format& f, I2sV2Mode mode, bool idle_high) {
    return f.config(mode, 4, idle_high);
}

constexpr uint32_t paces[] = {1, 2, 7};

// =============================================================================
// Interrupts
// =============================================================================

/// What the handlers of the two lines do in the cases that use them.
struct Service {
    static inline const Half* out = nullptr;
    static inline size_t sent = 0;
    static inline Half in{};
    static inline std::vector<bool> right{};

    static void reset(const Half& half) {
        out = &half;
        sent = 0;
        in.clear();
        right.clear();
    }
    /// Three accesses, or four at the end of the run.
    template <typename S>
    static void feed() {
        if ((S::isr() & SpiV2Flag::txe) == 0u) {
            return;
        }
        if (sent < out->size()) {
            S::data((*out)[sent++]);
        } else {
            S::txe_interrupt(false);
        }
    }
    /// Four accesses.
    template <typename S>
    static void take() {
        if ((S::isr() & SpiV2Flag::rxne) != 0u) {
            right.push_back(S::right_channel());
            in.push_back(S::data());
        }
    }
};

/// No handler above is longer: 16 cycles of entry (SimPace) and four
/// accesses, with one to spare.
constexpr uint32_t handler_cycles(uint32_t access) { return 16u + 5u * access; }

}   // namespace

// =============================================================================
// A rule of the manual broken by force
// =============================================================================

TEST_CASE("the divider the driver refuses is a breach when it is forced") {
    desk({});
    S1::regs().I2SPR = 1u;
    REQUIRE((static_cast<uint32_t>(S1::regs().I2SPR) & 0xFFu) == 1u);
    S1::regs().I2SCFGR = SpiV2Regs::I2scfgr::i2smod | SpiV2Regs::I2scfgr::i2scfg.of(2);
    S1::enable();
    CHECK(SimBus::take_breaches().size() == 1u);
}

// =============================================================================
// The wire
// =============================================================================

TEST_CASE("the wire carries 28.4.3's waveforms, clock for clock") {
    constexpr uint32_t period = 9;
    const Half sent = pattern(8);
    for (const Format& f : formats()) {
        NAME_FORMAT(f);
        for (const bool idle_high : {false, true}) {
            CAPTURE(idle_high);
            desk({});
            REQUIRE(S1::configure(f.config(I2sV2Mode::host_transmit, period, idle_high)));
            REQUIRE(S2::configure(slave_config(f, I2sV2Mode::client_receive, idle_high)));
            S2::enable();
            S1::enable();
            Heard h;
            pump<S1, S2>(h, sent, sent.size());
            CHECK(S1::disable());
            CHECK(SimPads::level(ck1) == idle_high);

            std::vector<bool> ws = f.lead(idle_high);
            const size_t before = ws.size();
            std::vector<bool> sd;
            const size_t channels = sent.size() / f.halves();
            for (size_t c = 0; c < channels; ++c) {
                const uint32_t image = f.image(&sent[c * f.halves()]);
                for (int b = 0; b < f.channel_bits(); ++b) {
                    ws.push_back(f.ws(c % 2u != 0u, b));
                    sd.push_back(((image >> (f.channel_bits() - 1 - b)) & 1u) != 0u);
                }
            }
            const std::vector<Wire::Edge> read = Wire::reading(f.pcm());
            REQUIRE(read.size() == ws.size());
            size_t ws_wrong = 0, sd_wrong = 0, pace_wrong = 0;
            for (size_t i = 0; i < read.size(); ++i) {
                ws_wrong += read[i].ws != ws[i] ? 1u : 0u;
                sd_wrong += i >= before && read[i].sd != sd[i - before] ? 1u : 0u;
                pace_wrong += i > before && read[i].at - read[i - 1u].at != period ? 1u : 0u;
            }
            CHECK(ws_wrong == 0u);
            CHECK(sd_wrong == 0u);
            CHECK(pace_wrong == 0u);

            // WS and SD move on the edge that is not read, and on no other:
            // from the first bit on, whatever CKPOL.
            const uint64_t first = read[before].at - period / 2u;
            for (const std::vector<Wire::Move>* moves : {&Wire::ws_moves, &Wire::sd_moves}) {
                for (const Wire::Move& m : *moves) {
                    if (m.at > first) {
                        CHECK((m.at - first) % period == 0u);
                    }
                }
            }
            (void)S2::disable();
            no_breach();
        }
    }
}

TEST_CASE("a slave starts on the level of WS or on its transition: 28.4.6 leaves it open, and the model does either") {
    // A slave that waits for the transition loses the first sample where the
    // sync of a PCM master comes with the first clock.
    const Half sent = pattern(6);
    for (const bool on_level : {false, true}) {
        CAPTURE(on_level);
        for (const bool idle_high : {false, true}) {
            CAPTURE(idle_high);
            for (const Format& f : {Format{I2sV2Standard::pcm, false, I2sV2DataLength::bits16, I2sV2ChannelLength::bits16},
                                    Format{I2sV2Standard::pcm, true, I2sV2DataLength::bits16, I2sV2ChannelLength::bits16},
                                    Format{I2sV2Standard::philips, false, I2sV2DataLength::bits16, I2sV2ChannelLength::bits16}}) {
                NAME_FORMAT(f);
                desk({});
                SimI2sV2::starts_on_level = on_level;
                REQUIRE(S1::configure(f.config(I2sV2Mode::host_transmit, 8, idle_high)));
                REQUIRE(S2::configure(f.config(I2sV2Mode::client_receive, 4, idle_high)));
                S2::enable();
                S1::enable();
                const bool loses = f.pcm() && !idle_high && !on_level;
                Heard h;
                pump<S1, S2>(h, sent, sent.size() - (loses ? 1u : 0u));
                CHECK(S1::disable());
                CHECK(h.value == Half(sent.begin() + (loses ? 1 : 0), sent.end()));
                CHECK_FALSE(S2::rx_ready());
                CHECK(S2::disable());
                no_breach();
            }
        }
    }
}

// =============================================================================
// The rates
// =============================================================================

TEST_CASE("the sampling rate and the master clock are 28.4.4's, to the cycle") {
    // A master receiver needs nobody to feed it: it runs by itself, and its
    // overrun is nobody's concern here.
    for (const Format& f : formats()) {
        NAME_FORMAT(f);
        for (const uint32_t divider : {4u, 5u, 21u, 42u, 511u}) {
            CAPTURE(divider);
            for (const bool mck : {false, true}) {
                CAPTURE(mck);
                desk({});
                I2sV2Config c = f.config(I2sV2Mode::host_receive, divider, false);
                c.master_clock_out = mck;
                REQUIRE(S1::configure(c));
                S1::enable();
                // One audio sample: both channels of a stereo frame, the one
                // of PCM; with the master clock 256 or 128 of its periods.
                const uint32_t channels = f.pcm() ? 1u : 2u;
                const uint32_t frame =
                    divider * (mck ? 128u * channels : static_cast<uint32_t>(f.channel_bits()) * channels);
                SimBus::advance(5u * uint64_t{frame});
                (void)S1::disable();

                // The WS edge that begins a sample: down in Philips, up elsewhere.
                std::vector<uint64_t> begins;
                for (const Wire::Move& m : Wire::ws_moves) {
                    if (m.level != (f.standard == I2sV2Standard::philips)) {
                        begins.push_back(m.at);
                    }
                }
                // Five periods less the clocks before the first sample, two
                // at most of the 16 or more in one: four beginnings.
                REQUIRE(begins.size() >= 4u);
                for (size_t i = 1; i < begins.size(); ++i) {
                    CHECK(begins[i] - begins[i - 1u] == frame);
                }
                // The same quotient on both sides, rounded down once.
                if (!f.pcm()) {   // 28.4.4 has no formula for PCM
                    CHECK(i2s_v2_fs_hz(ker_hz, c.div, c.odd, i2s_v2_channel_is_32(c), mck) ==
                          ker_hz / static_cast<uint32_t>(begins[1] - begins[0]));
                }

                std::vector<uint64_t> rises;
                for (const Wire::Move& m : Wire::mck_moves) {
                    if (m.level) {
                        rises.push_back(m.at);
                    }
                }
                if (!mck) {
                    CHECK(rises.empty());
                    CHECK(SimPads::rises(mck1) == 0u);
                } else {
                    size_t wrong = 0;
                    for (size_t i = 1; i < rises.size(); ++i) {
                        wrong += rises[i] - rises[i - 1u] != divider ? 1u : 0u;
                    }
                    CHECK(wrong == 0u);
                    const auto in_frame = std::count_if(rises.begin(), rises.end(), [&](uint64_t t) {
                        return t >= begins[1] && t < begins[2];
                    });
                    CHECK(in_frame == 128 * static_cast<int>(channels));
                    CHECK(SimPads::rises(mck1) == rises.size());
                }
                no_breach();
            }
        }
    }
}

TEST_CASE("the prescaler the driver picks for a rate gives that rate on the wire") {
    for (const uint32_t fs : {48'000u, 44'100u, 8'000u}) {
        CAPTURE(fs);
        const auto pair = i2s_v2_prescaler_for(ker_hz, fs, false, false);
        REQUIRE(pair.has_value());
        desk({});
        REQUIRE(S1::configure({.mode = I2sV2Mode::host_receive, .div = pair->div, .odd = pair->odd}));
        S1::enable();
        SimBus::advance(4u * uint64_t{ker_hz / fs});
        (void)S1::disable();
        std::vector<uint64_t> falls;
        for (const Wire::Move& m : Wire::ws_moves) {
            if (!m.level) {
                falls.push_back(m.at);
            }
        }
        REQUIRE(falls.size() >= 2u);
        const uint32_t measured = ker_hz / static_cast<uint32_t>(falls[1] - falls[0]);
        // The divisor is an integer near ker / (32 x fs), 42 at the least of
        // these rates: rounding moves the rate by half a step, 1 / 83 of it.
        CHECK(measured > fs - fs / 83u);
        CHECK(measured < fs + fs / 83u);
        no_breach();
    }
}

// =============================================================================
// The flags
// =============================================================================

TEST_CASE("FRE: the two ends disagree on the length of a channel") {
    for (const bool wide_master : {false, true}) {
        CAPTURE(wide_master);
        for (const I2sV2Standard standard :
             {I2sV2Standard::philips, I2sV2Standard::msb_justified, I2sV2Standard::lsb_justified, I2sV2Standard::pcm}) {
            CAPTURE(static_cast<int>(standard));
            desk({});
            const auto length = [](bool wide) { return wide ? I2sV2ChannelLength::bits32 : I2sV2ChannelLength::bits16; };
            REQUIRE(S1::configure(
                {.mode = I2sV2Mode::host_receive, .standard = standard, .channel = length(wide_master)}));
            REQUIRE(S2::configure({.mode = I2sV2Mode::client_receive,
                                       .standard = standard,
                                       .channel = length(!wide_master)}));
            S2::enable();
            S1::enable();
            // Two frames of the master, 2 x 2 x 32 clocks of 4 cycles at most.
            SimBus::advance(2u * 2u * 32u * 4u + 16u);
            // 28.4.8 names a change that was not expected. A PCM slave of 16
            // bits expects the sync at every place a 32-bit master puts it.
            CHECK(S2::frame_error() == !(standard == I2sV2Standard::pcm && wide_master));
            (void)S1::disable();
            (void)S2::disable();
            no_breach();
        }
    }
}

// =============================================================================
// The shutdowns
// =============================================================================

TEST_CASE("an I2S verb of CR2 while the vector drops its own enable: the register keeps both, at every instant") {
    using Cr2 = SpiV2Regs::Cr2;
    // The second half-word waits in DR for the first to end, 16 clocks of 8
    // cycles; the store of the verb takes two accesses of 4. A hundred and
    // sixty instants cover the edge of TXE wherever it falls.
    const Format philips = formats().front();
    for (const bool requests : {false, true}) {
        CAPTURE(requests);
        unsigned met = 0;
        for (uint32_t k = 0; k < 160u; ++k) {
            CAPTURE(k);
            desk({.access = 4});
            REQUIRE(S1::configure(philips.config(I2sV2Mode::host_transmit, 8, false)));
            SimBus::handler(S1::irq, [] { S1::txe_interrupt(false); });
            S1::enable();
            S1::data(0x5A5A);
            while (!S1::tx_empty()) {}
            S1::data(0xA5A5);
            S1::txe_interrupt(true);
            SimBus::enable(S1::irq);
            SimBus::advance(k);
            met += SimBus::entries(S1::irq) == 0u ? 1u : 0u;
            if (requests) {
                S1::dma_requests(false, true);
            } else {
                S1::error_interrupt(true);
            }
            SimBus::advance(400);
            CHECK(SimBus::entries(S1::irq) == 1u);
            CHECK((S1::regs().CR2 & Cr2::reg.defined()) == (requests ? Cr2::rxdmaen.mask : Cr2::errie.mask));
            SimBus::disable(S1::irq);
            (void)S1::disable();
            no_breach();
        }
        CHECK(met > 0u);     // some of the stores were made before the vector,
        CHECK(met < 160u);   // and some behind it
    }
}

TEST_CASE("a master transmitter stops after its last sample, whole") {
    const Half sent = pattern(8);
    for (const Format& f : formats()) {
        NAME_FORMAT(f);
        for (const uint32_t access : paces) {
            CAPTURE(access);
            desk({.access = access});
            // The slave's handler ends within a half-word: 51 cycles of 128.
            constexpr uint32_t period = 8;
            static_assert(handler_cycles(7) < 16u * period);
            REQUIRE(S1::configure(f.config(I2sV2Mode::host_transmit, period, false)));
            REQUIRE(S2::configure(slave_config(f, I2sV2Mode::client_receive, false)));
            Service::reset(sent);
            SimBus::handler(S2::irq, &Service::take<S2>);
            S2::rxne_interrupt(true);
            SimBus::enable(S2::irq);
            S2::enable();
            S1::enable();
            for (const uint16_t v : sent) {
                while (!S1::tx_empty()) {}
                S1::data(v);
            }
            CHECK(S1::disable());
            CHECK_FALSE(S1::enabled());
            const size_t clocks = Wire::reading(f.pcm()).size();
            CHECK(clocks == f.lead(false).size() + sent.size() / f.halves() * static_cast<size_t>(f.channel_bits()));
            SimBus::advance(3u * 32u * period);
            CHECK(Wire::reading(f.pcm()).size() == clocks);
            REQUIRE(Service::in.size() == sent.size());
            for (size_t i = 0; i < sent.size(); ++i) {
                CHECK(Service::in[i] == f.received(sent, i));
            }
            (void)S2::disable();
            no_breach();
        }
    }
}

TEST_CASE("a master transmitter given half a frame sends a whole one before it stops") {
    desk({.access = 2});
    REQUIRE(S1::configure({.mode = I2sV2Mode::host_transmit, .div = 4}));
    REQUIRE(S2::configure({.mode = I2sV2Mode::client_receive}));
    S2::enable();
    S1::enable();
    CHECK(S1::tx_empty());
    S1::data(0x1357);
    CHECK(S1::disable());
    // The two clocks ahead and the 32 of a frame (28.4.5: "It is not
    // possible to have a partial frame").
    CHECK(Wire::reading(false).size() == 2u + 32u);
    CHECK(S2::data() == 0x1357);
    S2::clear_overrun();
    (void)S2::disable();
    no_breach();
}

TEST_CASE("a transmitter that was never given a sample stops at once, in either role") {
    for (const I2sV2Mode mode : {I2sV2Mode::host_transmit, I2sV2Mode::client_transmit}) {
        desk({});
        REQUIRE(S1::configure({.mode = mode}));
        S1::enable();
        const uint64_t from = SimBus::now();
        CHECK(S1::disable());
        CHECK(SimBus::now() - from == 6u);   // I2SCFGR and SR twice each, I2SCFGR read and written
        CHECK_FALSE(S1::enabled());
        no_breach();
    }
}

TEST_CASE("a slave transmitter whose master is silent gives up, and says so") {
    desk({});
    REQUIRE(S2::configure({.mode = I2sV2Mode::client_transmit}));
    S2::enable();
    S2::data(0x1234);
    const uint64_t from = SimBus::now();
    CHECK_FALSE(S2::disable());
    // I2SCFGR twice, TXE waited for through the whole budget, a turn an access
    // of one cycle, and two accesses to clear I2SE.
    CHECK(SimBus::now() - from >= S2::slot_spins + 4u);
    CHECK(SimBus::now() - from <= S2::slot_spins + 5u);
    CHECK_FALSE(S2::enabled());
    no_breach();
}

TEST_CASE("a slave transmitter stops after its last sample, whole") {
    const Half sent = pattern(6);
    for (const Format& f : formats()) {
        NAME_FORMAT(f);
        for (const uint32_t access : paces) {
            CAPTURE(access);
            desk({.access = access});
            // BSY falls for one CK period between two transfers (28.4.7),
            // from the edge that raises the master's RXNE, whose handler
            // runs first: 51 cycles, and then a turn of the driver's loop, 7.
            constexpr uint32_t period = 80;
            static_assert(period > handler_cycles(7) + 7u);
            REQUIRE(S1::configure(f.config(I2sV2Mode::host_receive, period, false)));
            REQUIRE(S2::configure(slave_config(f, I2sV2Mode::client_transmit, false)));
            Service::reset(sent);
            SimBus::handler(S1::irq, &Service::take<S1>);
            S1::rxne_interrupt(true);
            SimBus::enable(S1::irq);
            S2::enable();
            S2::data(sent[0]);
            S1::enable();
            for (size_t i = 1; i < sent.size(); ++i) {
                while (!S2::tx_empty()) {}
                S2::data(sent[i]);
            }
            CHECK(S2::disable());
            CHECK_FALSE(S2::enabled());
            REQUIRE(Service::in.size() == sent.size());
            for (size_t i = 0; i < sent.size(); ++i) {
                CHECK(Service::in[i] == f.received(sent, i));
            }
            (void)S1::disable();
            no_breach();
        }
    }
}

TEST_CASE("a master receiver stopped by 28.4.5's sequences ends with the sample it was asked for") {
    const Half sent = pattern(12);   // the slave always has one more
    constexpr size_t n = 6;
    for (const Format& f : formats()) {
        NAME_FORMAT(f);
        for (const uint32_t access : paces) {
            CAPTURE(access);
            desk({.access = access});
            // From an RXNE to the store that clears I2SE pass one look at SR
            // and a read of DR, the store's two accesses and at most two of
            // the slave's handlers, 4 x 7 + 2 x 51 = 130 cycles, two CK
            // periods and a little, beside the wait the sequence asks for. The
            // store has to land in the sixteen clocks of the last half-word.
            constexpr uint32_t period = 64;
            static_assert(4u * 7u + 2u * handler_cycles(7) < 3u * period);
            REQUIRE(S1::configure(f.config(I2sV2Mode::host_receive, period, false)));
            REQUIRE(S2::configure(slave_config(f, I2sV2Mode::client_transmit, false)));
            Service::reset(sent);
            SimBus::handler(S2::irq, &Service::feed<S2>);
            S2::enable();
            S2::data(sent[Service::sent++]);
            S2::txe_interrupt(true);
            SimBus::enable(S2::irq);
            S1::enable();

            const bool extended = f.data_bits() == 16 && f.channel_bits() == 32;
            const size_t wait_for = extended && !f.lsb() ? n : n - 1u;
            Half in;
            while (in.size() < wait_for) {
                while (!S1::rx_ready()) {}
                in.push_back(S1::data());
            }
            SimBus::advance((extended && f.lsb() ? 17u : 1u) * period);
            (void)S1::disable();
            CHECK_FALSE(S1::busy());
            SimBus::advance(3u * 32u * period);
            if (in.size() < n) {
                CHECK(S1::rx_ready());
                in.push_back(S1::data());
            }
            CHECK_FALSE(S1::rx_ready());
            CHECK_FALSE(S1::overrun());
            for (size_t i = 0; i < n; ++i) {
                CHECK(in[i] == f.received(sent, i));
            }
            CHECK(Wire::reading(f.pcm()).size() ==
                  f.lead(false).size() + n / f.halves() * static_cast<size_t>(f.channel_bits()));
            CHECK_FALSE(SimPads::level(ck1));
            SimBus::disable(S2::irq);
            (void)S2::disable();
            no_breach();
        }
    }
}

TEST_CASE("a slave receiver disabled at its last RXNE hears nothing of what follows") {
    const Half sent = pattern(8);
    constexpr size_t n = 4;
    for (const Format& f : formats()) {
        NAME_FORMAT(f);
        for (const uint32_t access : paces) {
            CAPTURE(access);
            desk({.access = access});
            REQUIRE(S1::configure(f.config(I2sV2Mode::host_transmit, 8, false)));
            REQUIRE(S2::configure(slave_config(f, I2sV2Mode::client_receive, false)));
            S2::enable();
            S1::enable();
            Heard h;
            pump<S1, S2>(h, sent, n);
            (void)S2::disable();
            judge(f, h, sent, n);
            const uint32_t heard = Wire::reading(f.pcm()).size();
            while (h.asked.size() < sent.size()) {
                while (!S1::tx_empty()) {}
                S1::data(sent[h.asked.size()]);
                h.asked.push_back(false);
            }
            CHECK(S1::disable());
            CHECK(Wire::reading(f.pcm()).size() > heard);
            CHECK_FALSE(S2::rx_ready());
            CHECK_FALSE(S2::busy());
            CHECK_FALSE(S2::overrun());
            no_breach();
        }
    }
}

// =============================================================================
// DMA
// =============================================================================

TEST_CASE("the two DMA requests serve an I2S as they serve an SPI") {
    // 28.4.10. A beat takes 4 cycles from its request, a half-word 16 x 4.
    using Tx = SimDmaTx<1, uint16_t>;
    using Rx = SimDmaRx<2, uint16_t>;
    const Half sent = pattern(32);
    Half in(sent.size());
    desk({.access = 2});
    SimDma::wire(1, 9);
    SimDma::wire(2, 10);
    SimBus::handler(9, [] { (void)Tx::service(); });
    SimBus::handler(10, [] { (void)Rx::service(); });
    REQUIRE(S1::configure({.mode = I2sV2Mode::host_transmit}));
    REQUIRE(S2::configure({.mode = I2sV2Mode::client_receive}));
    S1::dma_requests(true, false);
    S2::dma_requests(false, true);
    Tx::arm(S1::data_address(), SpiV2<SimSpiV2Chip, 1>::dma_tx_request());
    Rx::arm(S2::data_address(), SpiV2<SimSpiV2Chip, 2>::dma_rx_request());
    REQUIRE(Rx::start(std::span<uint16_t>(in)));
    REQUIRE(Tx::start(std::span<const uint16_t>(sent)));
    S2::enable();
    S1::enable();
    // Two clocks before the first bit and 32 half-words, then half as many
    // again of margin.
    SimBus::advance((2u + 32u * 16u) * 4u * 3u / 2u);
    CHECK(SimDma::beats(1) == sent.size());
    CHECK(SimDma::beats(2) == sent.size());
    CHECK(in == sent);
    CHECK(S1::disable());
    CHECK((S2::status() & SpiV2Flag::errors) == 0u);
    (void)S2::disable();
    no_breach();
}
