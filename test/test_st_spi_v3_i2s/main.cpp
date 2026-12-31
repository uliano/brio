// What only the simulator can judge of the I2S of ST's SPI driver, version
// 3 (brio/st/spi_v3.hpp), beside the letters that a board and the model run
// alike (test/st/spi_v3_i2s_suite.hpp, run by test/test_st_spi_v3): the
// waveforms, the master clock and the clocks a shutdown lets out, seen by a
// logic analyzer of its own (Wire below), and what the model chose where the
// manual is silent (brio/host/sim_i2s_v3.hpp). Two instances are joined by
// jumpers, instance 1 the master of the wire and instance 2 its slave. The
// analyzer knows nothing of the driver nor of the model and is compared with
// the waveforms of RM0444 35.7.2. Section numbers are RM0444's.
// Run with: ctest --preset host (or ctest --preset host -R test_st_spi_v3_i2s)

#define DOCTEST_CONFIG_IMPLEMENT_WITH_MAIN
#include <doctest.h>

#include <stdint.h>

#include <algorithm>
#include <initializer_list>
#include <span>
#include <string>
#include <vector>

#include "host/sim_spi_v3.hpp"

using namespace brio;

namespace {

using S1 = SpiV3<SimSpi, 1>;   // the master
using S2 = SpiV3<SimSpi, 2>;   // the slave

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
    /// ones elsewhere (35.7.2).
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
    SimSpi::reset(pace);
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
// The formats, and what 35.7.2 puts on the wire for each
// =============================================================================

struct Format {
    I2sStandard standard;
    bool long_sync;
    I2sDataLength data;
    I2sChannelLength channel;

    bool pcm() const { return standard == I2sStandard::pcm; }
    bool lsb() const { return standard == I2sStandard::lsb_justified; }
    int data_bits() const { return data == I2sDataLength::bits16 ? 16 : data == I2sDataLength::bits24 ? 24 : 32; }
    int channel_bits() const { return data != I2sDataLength::bits16 || channel == I2sChannelLength::bits32 ? 32 : 16; }
    /// Accesses to DR a channel takes.
    size_t halves() const { return data == I2sDataLength::bits16 ? 1 : 2; }

    I2sConfig config(I2sMode mode, uint32_t divider, bool idle_high) const {
        return {.mode = mode,
                .standard = standard,
                .data_length = data,
                .channel_length = channel,
                .pcm_long_frame = long_sync,
                .clock_idle_high = idle_high,
                .divider = static_cast<uint8_t>(divider / 2u),
                .divider_odd = divider % 2u != 0u};
    }
    /// The channel as the wire carries it, first bit highest, from the
    /// half-words written for it (figures 374, 377, 383, 386).
    uint32_t image(const uint16_t* h) const {
        const uint32_t a = h[0];
        switch (data) {
            case I2sDataLength::bits16: return channel_bits() == 32 && !lsb() ? a << 16 : a;
            case I2sDataLength::bits24: return lsb() ? (a & 0xFFu) << 16 | h[1] : a << 16 | (h[1] & 0xFF00u);
            default: return a << 16 | h[1];
        }
    }
    /// What the receiver reads for half-word `i` of those written.
    uint16_t received(const Half& sent, size_t i) const {
        if (data != I2sDataLength::bits24) {
            return sent[i];
        }
        const bool first = i % 2u == 0u;
        return lsb() ? (first ? sent[i] & 0x00FFu : sent[i]) : (first ? sent[i] : sent[i] & 0xFF00u);
    }
    /// CHSIDE of half-word `i`: the left channel first.
    bool right(size_t i) const { return (i / halves()) % 2u != 0u; }
    /// WS at bit `b` of a channel (figures 372, 378, 381, 387).
    bool ws(bool right, int b) const {
        const bool last = b == channel_bits() - 1;
        switch (standard) {
            case I2sStandard::philips: return last ? !right : right;
            case I2sStandard::pcm: return long_sync ? b < 13 : last;
            default: return !right;
        }
    }
    /// WS at the reading edges before the first bit (figure 389). With CK
    /// high at rest its rise at the enable is one of them, but for PCM.
    std::vector<bool> lead(bool idle_high) const {
        if (standard == I2sStandard::philips) {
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
        I2sStandard s;
        bool l;
    };
    for (const Std s : {Std{I2sStandard::philips, false}, Std{I2sStandard::msb_justified, false},
                        Std{I2sStandard::lsb_justified, false}, Std{I2sStandard::pcm, false},
                        Std{I2sStandard::pcm, true}}) {
        out.push_back({s.s, s.l, I2sDataLength::bits16, I2sChannelLength::bits16});
        out.push_back({s.s, s.l, I2sDataLength::bits16, I2sChannelLength::bits32});
        // The channel is 32 bits whatever CHLEN says (35.9.8): it says 16.
        out.push_back({s.s, s.l, I2sDataLength::bits24, I2sChannelLength::bits16});
        out.push_back({s.s, s.l, I2sDataLength::bits32, I2sChannelLength::bits32});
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
        if ((t & SpiFlag::txe) != 0u && h.asked.size() < out.size()) {
            h.asked.push_back((t & SpiFlag::chside) != 0u);
            Tx::data_halfword(out[h.asked.size() - 1u]);
        }
        const uint32_t r = Rx::status();
        h.flags |= r;
        if ((r & SpiFlag::rxne) != 0u) {
            h.right.push_back((r & SpiFlag::chside) != 0u);
            h.value.push_back(Rx::data_halfword());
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
    CHECK((h.flags & (SpiFlag::errors)) == 0u);
}

/// A PCM slave of a master whose CK rests low needs the asynchronous start
/// to catch the first sample (its own case below).
I2sConfig slave_config(const Format& f, I2sMode mode, bool idle_high) {
    I2sConfig c = f.config(mode, 4, idle_high);
    c.asynchronous_start = f.pcm();
    return c;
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
        if ((S::isr() & SpiFlag::txe) == 0u) {
            return;
        }
        if (sent < out->size()) {
            S::data_halfword((*out)[sent++]);
        } else {
            S::txe_interrupt(false);
        }
    }
    /// Four accesses.
    template <typename S>
    static void take() {
        if ((S::isr() & SpiFlag::rxne) != 0u) {
            right.push_back(S::channel_right());
            in.push_back(S::data_halfword());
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
    S1::regs().I2SCFGR = SpiV3Regs::I2scfgr::i2smod | SpiV3Regs::I2scfgr::i2scfg.of(2);
    CHECK(S1::i2s_enable());
    CHECK(SimBus::take_breaches().size() == 1u);
}

// =============================================================================
// The wire
// =============================================================================

TEST_CASE("the wire carries 35.7.2's waveforms, clock for clock") {
    constexpr uint32_t period = 9;
    const Half sent = pattern(8);
    for (const Format& f : formats()) {
        NAME_FORMAT(f);
        for (const bool idle_high : {false, true}) {
            CAPTURE(idle_high);
            desk({});
            REQUIRE(S1::i2s_configure(f.config(I2sMode::master_transmit, period, idle_high)));
            REQUIRE(S2::i2s_configure(slave_config(f, I2sMode::slave_receive, idle_high)));
            REQUIRE(S2::i2s_enable());
            REQUIRE(S1::i2s_enable());
            Heard h;
            pump<S1, S2>(h, sent, sent.size());
            CHECK(S1::i2s_stop_transmit());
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
            S2::i2s_disable();
            no_breach();
        }
    }
}

TEST_CASE("a slave starts on the WS transition, or with ASTRTEN on its level") {
    const Half sent = pattern(6);
    SUBCASE("a PCM slave loses the first sample when the sync comes with the first clock") {
        for (const bool long_sync : {false, true}) {
            for (const bool idle_high : {false, true}) {
                for (const bool on_level : {false, true}) {
                    CAPTURE(long_sync);
                    CAPTURE(idle_high);
                    CAPTURE(on_level);
                    const Format f{I2sStandard::pcm, long_sync, I2sDataLength::bits16, I2sChannelLength::bits16};
                    desk({});
                    REQUIRE(S1::i2s_configure(f.config(I2sMode::master_transmit, 8, idle_high)));
                    I2sConfig c = f.config(I2sMode::slave_receive, 4, idle_high);
                    c.asynchronous_start = on_level;
                    REQUIRE(S2::i2s_configure(c));
                    REQUIRE(S2::i2s_enable());
                    REQUIRE(S1::i2s_enable());
                    const bool loses = !idle_high && !on_level;
                    Heard h;
                    pump<S1, S2>(h, sent, sent.size() - (loses ? 1u : 0u));
                    CHECK(S1::i2s_stop_transmit());
                    CHECK(h.value == Half(sent.begin() + (loses ? 1 : 0), sent.end()));
                    CHECK_FALSE(S2::rxne());
                    S2::i2s_disable();
                    no_breach();
                }
            }
        }
    }
    SUBCASE("a stereo slave takes the first sample either way") {
        for (const bool on_level : {false, true}) {
            CAPTURE(on_level);
            const Format f{I2sStandard::philips, false, I2sDataLength::bits16, I2sChannelLength::bits16};
            desk({});
            REQUIRE(S1::i2s_configure(f.config(I2sMode::master_transmit, 8, false)));
            I2sConfig c = f.config(I2sMode::slave_receive, 4, false);
            c.asynchronous_start = on_level;
            REQUIRE(S2::i2s_configure(c));
            REQUIRE(S2::i2s_enable());
            REQUIRE(S1::i2s_enable());
            Heard h;
            pump<S1, S2>(h, sent, sent.size());
            judge(f, h, sent, sent.size());
            CHECK(S1::i2s_stop_transmit());
            S2::i2s_disable();
            no_breach();
        }
    }
}

// =============================================================================
// The rates
// =============================================================================

TEST_CASE("the sampling rate and the master clock are 35.7.4's, to the cycle") {
    // A master receiver needs nobody to feed it: it runs by itself, and its
    // overrun is nobody's concern here.
    for (const Format& f : formats()) {
        NAME_FORMAT(f);
        for (const uint32_t divider : {4u, 5u, 21u, 42u, 511u}) {
            CAPTURE(divider);
            for (const bool mck : {false, true}) {
                CAPTURE(mck);
                desk({});
                I2sConfig c = f.config(I2sMode::master_receive, divider, false);
                c.master_clock_out = mck;
                REQUIRE(S1::i2s_configure(c));
                REQUIRE(S1::i2s_enable());
                // One audio sample: both channels of a stereo frame, the one
                // of PCM; with the master clock 256 or 128 of its periods.
                const uint32_t channels = f.pcm() ? 1u : 2u;
                const uint32_t frame =
                    divider * (mck ? 128u * channels : static_cast<uint32_t>(f.channel_bits()) * channels);
                SimBus::advance(5u * uint64_t{frame});
                S1::i2s_disable();

                // The WS edge that begins a sample: down in Philips, up elsewhere.
                std::vector<uint64_t> begins;
                for (const Wire::Move& m : Wire::ws_moves) {
                    if (m.level != (f.standard == I2sStandard::philips)) {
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
                CHECK(i2s_sampling_hz(ker_hz, c) == ker_hz / static_cast<uint32_t>(begins[1] - begins[0]));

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
        const auto c = i2s_prescaler_for(ker_hz, fs, {.mode = I2sMode::master_receive});
        REQUIRE(c.has_value());
        desk({});
        REQUIRE(S1::i2s_configure(*c));
        REQUIRE(S1::i2s_enable());
        SimBus::advance(4u * uint64_t{ker_hz / fs});
        S1::i2s_disable();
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
        for (const I2sStandard standard :
             {I2sStandard::philips, I2sStandard::msb_justified, I2sStandard::lsb_justified, I2sStandard::pcm}) {
            CAPTURE(static_cast<int>(standard));
            desk({});
            const auto length = [](bool wide) { return wide ? I2sChannelLength::bits32 : I2sChannelLength::bits16; };
            REQUIRE(S1::i2s_configure(
                {.mode = I2sMode::master_receive, .standard = standard, .channel_length = length(wide_master)}));
            REQUIRE(S2::i2s_configure({.mode = I2sMode::slave_receive,
                                       .standard = standard,
                                       .channel_length = length(!wide_master),
                                       .asynchronous_start = true}));
            REQUIRE(S2::i2s_enable());
            REQUIRE(S1::i2s_enable());
            // Two frames of the master, 2 x 2 x 32 clocks of 4 cycles at most.
            SimBus::advance(2u * 2u * 32u * 4u + 16u);
            // 35.7.8 names a change that was not expected. A PCM slave of 16
            // bits expects the sync at every place a 32-bit master puts it.
            CHECK(S2::frame_error() == !(standard == I2sStandard::pcm && wide_master));
            S1::i2s_disable();
            S2::i2s_disable();
            no_breach();
        }
    }
}

// =============================================================================
// The shutdowns
// =============================================================================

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
            REQUIRE(S1::i2s_configure(f.config(I2sMode::master_transmit, period, false)));
            REQUIRE(S2::i2s_configure(slave_config(f, I2sMode::slave_receive, false)));
            Service::reset(sent);
            SimBus::handler(S2::irq(), &Service::take<S2>);
            S2::rxne_interrupt(true);
            SimBus::enable(S2::irq());
            REQUIRE(S2::i2s_enable());
            REQUIRE(S1::i2s_enable());
            for (const uint16_t v : sent) {
                while (!S1::txe()) {}
                S1::data_halfword(v);
            }
            CHECK(S1::i2s_stop_transmit());
            CHECK_FALSE(S1::i2s_enabled());
            const size_t clocks = Wire::reading(f.pcm()).size();
            CHECK(clocks == f.lead(false).size() + sent.size() / f.halves() * static_cast<size_t>(f.channel_bits()));
            SimBus::advance(3u * 32u * period);
            CHECK(Wire::reading(f.pcm()).size() == clocks);
            REQUIRE(Service::in.size() == sent.size());
            for (size_t i = 0; i < sent.size(); ++i) {
                CHECK(Service::in[i] == f.received(sent, i));
            }
            S2::i2s_disable();
            no_breach();
        }
    }
}

TEST_CASE("a master transmitter given half a frame sends a whole one before it stops") {
    desk({.access = 2});
    REQUIRE(S1::i2s_configure({.mode = I2sMode::master_transmit, .divider = 4}));
    REQUIRE(S2::i2s_configure({.mode = I2sMode::slave_receive}));
    REQUIRE(S2::i2s_enable());
    REQUIRE(S1::i2s_enable());
    CHECK(S1::txe());
    S1::data_halfword(0x1357);
    CHECK(S1::i2s_stop_transmit());
    // Figure 389's two clocks and the 32 of a frame (35.7.5: "It is not
    // possible to have a partial frame").
    CHECK(Wire::reading(false).size() == 2u + 32u);
    CHECK(S2::data_halfword() == 0x1357);
    S2::clear_overrun();
    S2::i2s_disable();
    no_breach();
}

TEST_CASE("a transmitter that was never given a sample stops at once, in either role") {
    for (const I2sMode mode : {I2sMode::master_transmit, I2sMode::slave_transmit}) {
        desk({});
        REQUIRE(S1::i2s_configure({.mode = mode}));
        REQUIRE(S1::i2s_enable());
        const uint64_t from = SimBus::now();
        CHECK(S1::i2s_stop_transmit());
        CHECK(SimBus::now() - from == 4u);   // SR twice, I2SCFGR read and written
        CHECK_FALSE(S1::i2s_enabled());
        no_breach();
    }
}

TEST_CASE("a slave transmitter whose master is silent gives up, and says so") {
    desk({});
    REQUIRE(S2::i2s_configure({.mode = I2sMode::slave_transmit}));
    REQUIRE(S2::i2s_enable());
    S2::data_halfword(0x1234);
    const uint64_t from = SimBus::now();
    CHECK_FALSE(S2::i2s_stop_transmit());
    // TXE is waited for through the whole budget, a turn an access of one
    // cycle and the last look on top; BSY is low at its first; two accesses
    // clear I2SE.
    CHECK(SimBus::now() - from == S2::i2s_slot_spins + 1u + 1u + 2u);
    CHECK_FALSE(S2::i2s_enabled());
    no_breach();
}

TEST_CASE("a slave transmitter stops after its last sample, whole") {
    const Half sent = pattern(6);
    for (const Format& f : formats()) {
        NAME_FORMAT(f);
        for (const uint32_t access : paces) {
            CAPTURE(access);
            desk({.access = access});
            // BSY falls for one CK period between two transfers (35.7.7),
            // from the edge that raises the master's RXNE, whose handler
            // runs first: 51 cycles, and then a turn of the driver's loop, 7.
            constexpr uint32_t period = 80;
            static_assert(period > handler_cycles(7) + 7u);
            REQUIRE(S1::i2s_configure(f.config(I2sMode::master_receive, period, false)));
            REQUIRE(S2::i2s_configure(slave_config(f, I2sMode::slave_transmit, false)));
            Service::reset(sent);
            SimBus::handler(S1::irq(), &Service::take<S1>);
            S1::rxne_interrupt(true);
            SimBus::enable(S1::irq());
            REQUIRE(S2::i2s_enable());
            S2::data_halfword(sent[0]);
            REQUIRE(S1::i2s_enable());
            for (size_t i = 1; i < sent.size(); ++i) {
                while (!S2::txe()) {}
                S2::data_halfword(sent[i]);
            }
            CHECK(S2::i2s_stop_transmit());
            CHECK_FALSE(S2::i2s_enabled());
            REQUIRE(Service::in.size() == sent.size());
            for (size_t i = 0; i < sent.size(); ++i) {
                CHECK(Service::in[i] == f.received(sent, i));
            }
            S1::i2s_disable();
            no_breach();
        }
    }
}

TEST_CASE("a master receiver stopped by 35.7.5's sequences ends with the sample it was asked for") {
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
            REQUIRE(S1::i2s_configure(f.config(I2sMode::master_receive, period, false)));
            REQUIRE(S2::i2s_configure(slave_config(f, I2sMode::slave_transmit, false)));
            Service::reset(sent);
            SimBus::handler(S2::irq(), &Service::feed<S2>);
            REQUIRE(S2::i2s_enable());
            S2::data_halfword(sent[Service::sent++]);
            S2::txe_interrupt(true);
            SimBus::enable(S2::irq());
            REQUIRE(S1::i2s_enable());

            const bool extended = f.data_bits() == 16 && f.channel_bits() == 32;
            const size_t wait_for = extended && !f.lsb() ? n : n - 1u;
            Half in;
            while (in.size() < wait_for) {
                while (!S1::rxne()) {}
                in.push_back(S1::data_halfword());
            }
            SimBus::advance((extended && f.lsb() ? 17u : 1u) * period);
            S1::i2s_disable();
            CHECK_FALSE(S1::busy());
            SimBus::advance(3u * 32u * period);
            if (in.size() < n) {
                CHECK(S1::rxne());
                in.push_back(S1::data_halfword());
            }
            CHECK_FALSE(S1::rxne());
            CHECK_FALSE(S1::overrun());
            for (size_t i = 0; i < n; ++i) {
                CHECK(in[i] == f.received(sent, i));
            }
            CHECK(Wire::reading(f.pcm()).size() ==
                  f.lead(false).size() + n / f.halves() * static_cast<size_t>(f.channel_bits()));
            CHECK_FALSE(SimPads::level(ck1));
            SimBus::disable(S2::irq());
            S2::i2s_disable();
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
            REQUIRE(S1::i2s_configure(f.config(I2sMode::master_transmit, 8, false)));
            REQUIRE(S2::i2s_configure(slave_config(f, I2sMode::slave_receive, false)));
            REQUIRE(S2::i2s_enable());
            REQUIRE(S1::i2s_enable());
            Heard h;
            pump<S1, S2>(h, sent, n);
            S2::i2s_disable();
            judge(f, h, sent, n);
            const uint32_t heard = Wire::reading(f.pcm()).size();
            while (h.asked.size() < sent.size()) {
                while (!S1::txe()) {}
                S1::data_halfword(sent[h.asked.size()]);
                h.asked.push_back(false);
            }
            CHECK(S1::i2s_stop_transmit());
            CHECK(Wire::reading(f.pcm()).size() > heard);
            CHECK_FALSE(S2::rxne());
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
    // 35.7.9. A beat takes 4 cycles from its request, a half-word 16 x 4.
    using Tx = SimDmaTx<1, uint16_t>;
    using Rx = SimDmaRx<2, uint16_t>;
    const Half sent = pattern(32);
    Half in(sent.size());
    desk({.access = 2});
    SimDma::wire(1, 9);
    SimDma::wire(2, 10);
    SimBus::handler(9, [] { (void)Tx::service(); });
    SimBus::handler(10, [] { (void)Rx::service(); });
    REQUIRE(S1::i2s_configure({.mode = I2sMode::master_transmit}));
    REQUIRE(S2::i2s_configure({.mode = I2sMode::slave_receive}));
    REQUIRE(S1::dma_transmit(true));
    REQUIRE(S2::dma_receive(true));
    Tx::arm(&S1::regs().DR, S1::dma_tx_request());
    Rx::arm(&S2::regs().DR, S2::dma_rx_request());
    REQUIRE(Rx::start(std::span<uint16_t>(in)));
    REQUIRE(Tx::start(std::span<const uint16_t>(sent)));
    REQUIRE(S2::i2s_enable());
    REQUIRE(S1::i2s_enable());
    // Two clocks before the first bit and 32 half-words, then half as many
    // again of margin.
    SimBus::advance((2u + 32u * 16u) * 4u * 3u / 2u);
    CHECK(SimDma::beats(1) == sent.size());
    CHECK(SimDma::beats(2) == sent.size());
    CHECK(in == sent);
    CHECK(S1::i2s_stop_transmit());
    CHECK((S2::status() & SpiFlag::errors) == 0u);
    S2::i2s_disable();
    no_breach();
}
