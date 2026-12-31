// Host tests for the I2S verbs of ST's SPI driver, version 3
// (brio/st/spi_v3.hpp), on two simulated instances joined by jumpers
// (brio/host/sim_spi_v3.hpp and sim_i2s_v3.hpp): instance 1 is the master
// of the wire and instance 2 its slave, in both directions. A third party
// listens on the same wires, a logic analyzer of three signals (Wire below)
// that knows nothing of the driver nor of the model and is compared with
// the waveforms of RM0444 35.7.2: two ends configured wrong in the same way
// would agree with each other, and not with it. Section numbers are
// RM0444's.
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
using S3 = SpiV3<SimSpi, 3>;   // no I2S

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

// The CK periods of the exchanges, in cycles: one odd, one even. A
// half-word lasts 16 of them, 80 cycles at the least, and must be read, and
// the next one written, within that time: at the slowest pace a turn of
// pump() is 4 x 7 = 28 cycles, and a flag that rises just after it was
// looked at is served within two turns, 56.
constexpr uint32_t periods[] = {5, 8};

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
// The words in the registers
// =============================================================================

TEST_CASE("a configuration reaches the registers as 35.9.8 and 35.9.9 code it") {
    desk({});
    struct Row {
        I2sConfig c;
        uint32_t cfgr, pr;
    };
    // I2SCFGR: ASTRTEN 12, I2SMOD 11, I2SE 10, I2SCFG 9:8, PCMSYNC 7,
    // I2SSTD 5:4, CKPOL 3, DATLEN 2:1, CHLEN 0. I2SPR: MCKOE 9, ODD 8,
    // I2SDIV 7:0.
    const Row rows[] = {
        {{.mode = I2sMode::master_transmit, .divider = 21}, 0x0A00, 0x0015},
        {{.mode = I2sMode::master_receive, .standard = I2sStandard::msb_justified, .divider = 2, .divider_odd = true},
         0x0B10, 0x0102},
        {{.mode = I2sMode::slave_transmit, .standard = I2sStandard::lsb_justified,
          .data_length = I2sDataLength::bits24, .clock_idle_high = true},
         0x082A, 0x0002},
        {{.mode = I2sMode::slave_receive, .standard = I2sStandard::pcm, .data_length = I2sDataLength::bits32,
          .channel_length = I2sChannelLength::bits32, .pcm_long_frame = true, .asynchronous_start = true},
         0x19B5, 0x0002},
        {{.mode = I2sMode::master_transmit, .divider = 255, .divider_odd = true, .master_clock_out = true}, 0x0A00,
         0x03FF},
    };
    for (const Row& r : rows) {
        CAPTURE(r.cfgr);
        REQUIRE(S1::i2s_configure(r.c));
        CHECK(static_cast<uint32_t>(S1::regs().I2SCFGR) == r.cfgr);
        CHECK(static_cast<uint32_t>(S1::regs().I2SPR) == r.pr);
        CHECK(S1::i2s_mode());
        CHECK_FALSE(S1::i2s_enabled());
        CHECK(S1::i2s_configuration() == r.c.mode);
        CHECK(S1::i2s_standard() == r.c.standard);
        CHECK(S1::i2s_data_length() == r.c.data_length);
        CHECK(S1::i2s_channel_length() == r.c.channel_length);
        CHECK(S1::i2s_divider() == r.c.divider);
        CHECK(S1::i2s_divider_odd() == r.c.divider_odd);
        CHECK(S1::i2s_master_clock_out() == r.c.master_clock_out);
    }
    no_breach();
}

TEST_CASE("the driver refuses what the block has no answer for, and writes nothing") {
    desk({});
    SUBCASE("an instance without an I2S") {
        S3::bus_clock(true);
        CHECK_FALSE(S3::has_i2s_mode);
        CHECK_FALSE(S3::i2s_kernel_clock(SimI2sClock::core));
        CHECK_FALSE(S3::i2s_configure({}));
        CHECK_FALSE(S3::i2s_enable());
        CHECK_FALSE(S3::i2s_mode());
        CHECK(static_cast<uint32_t>(S3::regs().I2SPR) == 2u);
    }
    SUBCASE("a master's divider below 2") {
        for (const uint8_t d : {0, 1}) {
            CHECK_FALSE(S1::i2s_configure({.mode = I2sMode::master_transmit, .divider = d}));
            CHECK_FALSE(S1::i2s_configure({.mode = I2sMode::master_receive, .divider = d, .divider_odd = true}));
            CHECK(i2s_sampling_hz(ker_hz, {.divider = d}) == 0u);
        }
        CHECK_FALSE(S1::i2s_mode());
        CHECK(static_cast<uint32_t>(S1::regs().I2SPR) == 2u);
    }
    SUBCASE("an enable with no I2S configured") {
        CHECK_FALSE(S1::i2s_enable());
        CHECK_FALSE(S1::i2s_enabled());
    }
    SUBCASE("a configuration under either enable") {
        S1::enable();
        CHECK_FALSE(S1::i2s_configure({.divider = 9}));
        CHECK_FALSE(S1::i2s_mode());
        CHECK(S1::disable());
        REQUIRE(S1::i2s_configure({.divider = 9}));
        REQUIRE(S1::i2s_enable());
        CHECK_FALSE(S1::i2s_configure({.divider = 30}));
        CHECK(S1::i2s_divider() == 9u);
        CHECK_FALSE(S1::spi_mode());
        CHECK(S1::i2s_mode());
        CHECK(S1::i2s_stop_transmit());
        CHECK(S1::spi_mode());
        CHECK_FALSE(S1::i2s_mode());
    }
    no_breach();
}

TEST_CASE("the divider the driver refuses is a breach when it is forced") {
    desk({});
    S1::regs().I2SPR = 1u;
    REQUIRE((static_cast<uint32_t>(S1::regs().I2SPR) & 0xFFu) == 1u);
    S1::regs().I2SCFGR = SpiV3Regs::I2scfgr::i2smod | SpiV3Regs::I2scfgr::i2scfg.of(2);
    CHECK(S1::i2s_enable());
    CHECK(SimBus::take_breaches().size() == 1u);
}

// =============================================================================
// The samples and the wire
// =============================================================================

TEST_CASE("a master transmitter reaches a slave receiver in every format") {
    const Half sent = pattern(16);
    for (const Format& f : formats()) {
        NAME_FORMAT(f);
        for (const uint32_t access : paces) {
            CAPTURE(access);
            for (const uint32_t period : periods) {
                CAPTURE(period);
                for (const bool idle_high : {false, true}) {
                    CAPTURE(idle_high);
                    desk({.access = access});
                    REQUIRE(S1::i2s_configure(f.config(I2sMode::master_transmit, period, idle_high)));
                    REQUIRE(S2::i2s_configure(slave_config(f, I2sMode::slave_receive, idle_high)));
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
    }
}

TEST_CASE("a slave transmitter reaches a master receiver in every format") {
    const Half sent = pattern(20);   // more than is read, so that none is missing at the end
    constexpr size_t want = 16;
    for (const Format& f : formats()) {
        NAME_FORMAT(f);
        for (const uint32_t access : paces) {
            CAPTURE(access);
            for (const uint32_t period : periods) {
                CAPTURE(period);
                for (const bool idle_high : {false, true}) {
                    CAPTURE(idle_high);
                    desk({.access = access});
                    REQUIRE(S1::i2s_configure(f.config(I2sMode::master_receive, period, idle_high)));
                    REQUIRE(S2::i2s_configure(slave_config(f, I2sMode::slave_transmit, idle_high)));
                    REQUIRE(S2::i2s_enable());
                    // "The I2S data register has to be loaded before the
                    // master initiates the communication" (35.7.6).
                    REQUIRE(S2::txe());
                    Heard h;
                    h.asked.push_back(S2::channel_right());
                    S2::data_halfword(sent[0]);
                    REQUIRE(S1::i2s_enable());
                    pump<S2, S1>(h, sent, want);
                    judge(f, h, sent, want);
                    S1::i2s_disable();
                    SimBus::advance(2u * 16u * period);   // the slot in progress ends
                    S2::i2s_disable();
                    no_breach();
                }
            }
        }
    }
}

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

TEST_CASE("UDR: a slave transmitter with nothing written when the clock asks") {
    for (const uint32_t access : paces) {
        CAPTURE(access);
        desk({.access = access});
        // A half-word lasts 16 x 40 = 640 cycles; what is read between two
        // underruns below is six accesses, 42 cycles at the most.
        constexpr uint32_t period = 40;
        REQUIRE(S1::i2s_configure({.mode = I2sMode::master_receive, .divider = period / 2u}));
        REQUIRE(S2::i2s_configure({.mode = I2sMode::slave_transmit}));
        S2::error_interrupt(true);
        REQUIRE(S2::i2s_enable());
        CHECK_FALSE(S2::underrun());
        REQUIRE(S1::i2s_enable());
        // Figure 389: two clocks before the first bit. The interrupt line,
        // never enabled here, tells the flag without the read that clears it.
        SimBus::advance(1u * period);
        CHECK_FALSE(SimBus::raised(S2::irq()));
        SimBus::advance(2u * period);
        CHECK(SimBus::raised(S2::irq()));
        CHECK(S2::underrun());
        CHECK_FALSE(S2::underrun());          // the read above cleared it (35.7.8)
        SimBus::advance(16u * period);
        CHECK(SimBus::raised(S2::irq()));     // the next half-word is missing too
        CHECK((S2::isr() & SpiFlag::errors) == SpiFlag::underrun);
        SimBus::advance(16u * period);
        CHECK(SimBus::raised(S2::irq()));
        S2::clear_underrun();
        CHECK_FALSE(SimBus::raised(S2::irq()));
        CHECK_FALSE(S2::underrun());

        // 35.7.6: switched off, and started again from the left channel.
        S1::i2s_disable();
        SimBus::advance(2u * 16u * period);
        S2::i2s_disable();
        (void)S1::data_halfword();
        S1::clear_overrun();
        S2::clear_underrun();
        REQUIRE(S2::i2s_enable());
        CHECK_FALSE(S2::channel_right());
        const Half sent = pattern(4);
        Heard h;
        h.asked.push_back(false);
        S2::data_halfword(sent[0]);
        REQUIRE(S1::i2s_enable());
        pump<S2, S1>(h, sent, 3);
        CHECK(h.value == Half(sent.begin(), sent.begin() + 3));
        CHECK(h.right == std::vector<bool>{false, true, false});
        CHECK((h.flags & SpiFlag::errors) == 0u);
        S1::i2s_disable();
        SimBus::advance(2u * 16u * period);
        S2::i2s_disable();
        no_breach();
    }
}

TEST_CASE("OVR: half-words not read in time are lost until the sequence clears it") {
    for (const uint32_t access : paces) {
        CAPTURE(access);
        desk({.access = access});
        constexpr uint32_t period = 40;
        REQUIRE(S1::i2s_configure({.mode = I2sMode::master_transmit, .divider = period / 2u}));
        REQUIRE(S2::i2s_configure({.mode = I2sMode::slave_receive}));
        REQUIRE(S2::i2s_enable());
        REQUIRE(S1::i2s_enable());
        // The clock stops after each frame of two half-words, all read: two
        // clocks of figure 389, 32 of data and one for the generator's phase.
        const auto frame = [](uint16_t left, uint16_t right) {
            CHECK(S1::txe());
            S1::data_halfword(left);
            while (!S1::txe()) {}
            S1::data_halfword(right);
            SimBus::advance(35u * period);
            CHECK_FALSE(S1::busy());
        };
        frame(0x1111, 0x2222);
        CHECK(S2::rxne());
        CHECK(S2::overrun());
        CHECK(S2::overrun());                      // SR alone does not clear it
        CHECK(S2::data_halfword() == 0x1111);      // the one before is kept
        frame(0x3333, 0x4444);
        CHECK(S2::data_halfword() == 0x1111);      // lost, though the buffer was free
        CHECK(S2::overrun());                      // DR and then SR: the sequence, by hand
        CHECK_FALSE(S2::overrun());
        frame(0x7777, 0x8888);
        S2::clear_overrun();
        CHECK_FALSE(S2::overrun());
        CHECK_FALSE(S2::rxne());
        S1::data_halfword(0x5555);
        Heard h;
        h.asked.push_back(false);
        pump<S1, S2>(h, {0x5555, 0x6666}, 2);
        CHECK(h.value == Half{0x5555, 0x6666});
        CHECK((h.flags & SpiFlag::errors) == 0u);
        CHECK(S1::i2s_stop_transmit());
        S2::i2s_disable();
        no_breach();
    }
}

namespace {

/// A master played by the test on the slave's own wires, one CK period of
/// 16 cycles with the data moving on the falling edge.
void clock_bit(bool ws, bool sd) {
    SimPads::drive(ck2, false);
    SimPads::drive(ws2, ws);
    SimPads::drive(sd2, sd);
    SimBus::advance(8);
    SimPads::drive(ck2, true);
    SimBus::advance(8);
}
/// A Philips channel of 16 bits: WS moves one clock early.
void clock_channel(bool right, uint16_t v) {
    for (int b = 0; b < 16; ++b) {
        clock_bit(b == 15 ? !right : right, ((v >> (15 - b)) & 1u) != 0u);
    }
}

}   // namespace

TEST_CASE("FRE: a slave sees WS move where it should not") {
    desk({});
    REQUIRE(S2::i2s_configure({.mode = I2sMode::slave_receive}));
    REQUIRE(S2::i2s_enable());
    SUBCASE("inside a channel, and the way back 35.7.8 gives") {
        clock_bit(true, false);
        clock_bit(false, false);
        clock_channel(false, 0xA5C3);
        CHECK_FALSE(S2::channel_right());
        CHECK(S2::data_halfword() == 0xA5C3);
        clock_channel(true, 0x3C5A);
        CHECK(S2::channel_right());
        CHECK(S2::data_halfword() == 0x3C5A);
        CHECK_FALSE(S2::frame_error());
        for (int b = 0; b < 5; ++b) {
            clock_bit(false, true);
        }
        CHECK_FALSE(S2::frame_error());
        clock_bit(true, true);
        CHECK(S2::frame_error());
        CHECK_FALSE(S2::frame_error());   // the read above cleared it
        clock_bit(false, true);
        S2::clear_frame_error();
        CHECK_FALSE(S2::frame_error());
        // Off, and on again with WS high.
        S2::i2s_disable();
        clock_bit(true, false);
        REQUIRE(S2::i2s_enable());
        clock_bit(true, false);
        clock_bit(false, false);
        clock_channel(false, 0x1234);
        CHECK_FALSE(S2::channel_right());
        CHECK(S2::data_halfword() == 0x1234);
        CHECK_FALSE(S2::frame_error());
    }
    SUBCASE("a stream already running is joined at the next left channel, or in the middle with ASTRTEN") {
        for (const bool on_level : {false, true}) {
            CAPTURE(on_level);
            S2::i2s_disable();
            REQUIRE(S2::i2s_configure({.mode = I2sMode::slave_receive, .asynchronous_start = on_level}));
            clock_bit(false, false);
            REQUIRE(S2::i2s_enable());
            clock_bit(false, false);                 // WS low, and no transition seen
            clock_channel(false, 0xBEEF);
            CHECK(S2::rxne() == on_level);
            if (on_level) {
                CHECK(S2::data_halfword() == 0xBEEF);
            }
            clock_channel(true, 0xCAFE);
            if (on_level) {
                CHECK(S2::data_halfword() == 0xCAFE);
            }
            clock_channel(false, 0x0F1E);
            CHECK_FALSE(S2::channel_right());
            CHECK(S2::data_halfword() == 0x0F1E);
            CHECK_FALSE(S2::frame_error());
        }
    }
    no_breach();
}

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
// Interrupts and DMA
// =============================================================================

TEST_CASE("both ends on their interrupts, in both directions") {
    const Half sent = pattern(64);
    const Format rows[] = {
        {I2sStandard::philips, false, I2sDataLength::bits16, I2sChannelLength::bits16},
        {I2sStandard::lsb_justified, false, I2sDataLength::bits24, I2sChannelLength::bits32},
        {I2sStandard::pcm, false, I2sDataLength::bits32, I2sChannelLength::bits32},
    };
    for (const Format& f : rows) {
        NAME_FORMAT(f);
        for (const uint32_t access : paces) {
            CAPTURE(access);
            for (const bool master_sends : {true, false}) {
                CAPTURE(master_sends);
                // An access costs up to 3 cycles more and a line up to 10 to
                // be taken. A flag may wait for the other end's handler, so
                // both have to end within a half-word: 2 x (10 + 16 + 5 x 10)
                // = 152 cycles of 16 x 10 = 160.
                constexpr uint32_t period = 10;
                static_assert(2u * (10u + handler_cycles(7u + 3u)) < 16u * period);
                desk({.access = access, .jitter = 3, .latency = 10, .seed = 11});
                REQUIRE(S1::i2s_configure(f.config(
                    master_sends ? I2sMode::master_transmit : I2sMode::master_receive, period, false)));
                REQUIRE(S2::i2s_configure(
                    slave_config(f, master_sends ? I2sMode::slave_receive : I2sMode::slave_transmit, false)));
                Service::reset(sent);
                const auto tx = master_sends ? &Service::feed<S1> : &Service::feed<S2>;
                const auto rx = master_sends ? &Service::take<S2> : &Service::take<S1>;
                SimBus::handler(master_sends ? S1::irq() : S2::irq(), tx);
                SimBus::handler(master_sends ? S2::irq() : S1::irq(), rx);
                (master_sends ? S1::txe_interrupt : S2::txe_interrupt)(true);
                (master_sends ? S2::rxne_interrupt : S1::rxne_interrupt)(true);
                SimBus::enable(S1::irq());
                SimBus::enable(S2::irq());
                REQUIRE(S2::i2s_enable());     // its first TXE is served here
                SimBus::idle();
                if (!master_sends) {
                    while (Service::sent == 0u) {
                        SimBus::idle();
                    }
                }
                REQUIRE(S1::i2s_enable());
                // 64 half-words of 160 cycles, 32 more of zeros or of start-up
                // at the most.
                const uint64_t limit = SimBus::now() + (64u + 32u) * 16u * period;
                while (Service::in.size() < sent.size() && SimBus::now() < limit) {
                    SimBus::idle();
                }
                REQUIRE(Service::in.size() >= sent.size());
                for (size_t i = 0; i < sent.size(); ++i) {
                    CAPTURE(i);
                    CHECK(Service::in[i] == f.received(sent, i));
                    if (!f.pcm()) {
                        CHECK(Service::right[i] == f.right(i));
                    }
                }
                SimBus::disable(S1::irq());
                SimBus::disable(S2::irq());
                if (master_sends) {
                    CHECK(S1::i2s_stop_transmit());
                    S2::i2s_disable();
                } else {
                    S1::i2s_disable();
                    SimBus::advance(2u * 16u * period);
                    S2::i2s_disable();
                }
                no_breach();
            }
        }
    }
}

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
