// Host tests for the 24Cxx EEPROM driver (brio/devices/eeprom24.hpp), the
// request-level I2C host it is driven over (brio/host/sim_i2c_host.hpp) and
// the simulated part (brio/host/sim_eeprom24.hpp).
//
// THE SIM FIRST, then the driver over it: the host's tenure shapes and
// refusals and the part's page wrap, busy NACK, write protect and power
// cut, judged by raw requests; then the driver through the real arbiter
// (util/bus_master.hpp) in the real kernel's step loop, with time advanced
// tick by tick only when every queue is empty - every alignment of a run
// against the pages, one write cycle per page touched, every poll index and
// the bound's run-out, a busy part at the first tenure, a run past the end,
// a held line, a tenure cut at each step with what it moved, a stalled
// tenure ended by the arbiter's timeout, the pending FIFO and its order,
// write protect both ways and the verify option, a part whose upper address
// rides in its device address, and the votes, plain and as a commitment.
//
// Run with: ctest --preset host (or ctest --preset host -R test_eeprom24)

#define DOCTEST_CONFIG_IMPLEMENT_WITH_MAIN
#include <doctest.h>

#include <stdint.h>

#include <vector>

#include "devices/eeprom24.hpp"
#include "devices/eeprom24_parts.hpp"
#include "host/platform.hpp"
#include "host/sim_eeprom24.hpp"
#include "host/sim_i2c_host.hpp"
#include "kernel/tenuto.hpp"
#include "util/i2c_bus.hpp"
#include "util/power.hpp"

using namespace brio;

namespace {

using HP = HostPlatform;
using MP = Managed<HostPlatform>;

/// The parts as the SIMULATOR knows them, typed here from the data sheets and
/// not taken from devices/eeprom24_parts.hpp, so the driver's traits and the
/// model do not share one reading. CAT24C256/D Rev. 16: 512 pages of 64
/// (Page Write), a two-byte address word, tWR 5 ms (Table 6), WP high refuses
/// the first data byte (Hardware Write Protection).
struct CatSheet {
    static constexpr uint32_t bytes = 512u * 64u;
    static constexpr uint16_t page = 64;
    static constexpr uint8_t address_bytes = 2;
    static constexpr uint8_t write_cycle_ms = 5;
    static constexpr bool wp_nacks_data = true;
};
/// DS20001203W: 32K x 8, 64-byte page (6.2), high and low address bytes
/// (Figure 5-2), TWC 5 ms (Table 1-2), WP high acknowledged and nothing
/// written (6.1).
struct Lc256Sheet {
    static constexpr uint32_t bytes = 32u * 1024u;
    static constexpr uint16_t page = 64;
    static constexpr uint8_t address_bytes = 2;
    static constexpr uint8_t write_cycle_ms = 5;
    static constexpr bool wp_nacks_data = false;
};

/// A part made up for this suite, NOT a real sheet's: one address byte, so
/// three memory address bits ride in the device address, as a 24C16's do.
/// The driver and the model share it: what it judges is the derivation of
/// the device address, not a sheet.
struct Model24c16 {
    static constexpr uint32_t bytes = 2048;
    static constexpr uint16_t page = 16;
    static constexpr uint8_t address_bytes = 1;
    static constexpr uint8_t write_cycle_ms = 5;
    static constexpr uint32_t max_hz = 400'000;
    static constexpr uint16_t cycle_rewrites = 16;
    static constexpr bool wp_nacks_data = false;
};

/// A deliberately WRONG traits type: a CAT24C256 claimed to have 128-byte
/// pages. The model, from the sheet, wraps at 64: the suite must see it.
struct WrongCat : Cat24c256 {
    static constexpr uint16_t page = 128;
};

/// The devices as a board file states them: the part and the address.
template <typename P, uint8_t a>
struct Dev {
    using Part = P;
    static constexpr uint8_t address = a;
};

/// The requester: every EepromDone and every vote it is sent.
template <int Tag, typename Plat = HP>
struct Client : Fsm<Client<Tag, Plat>, EepromDone, SleepVote> {
    using Base = Fsm<Client<Tag, Plat>, EepromDone, SleepVote>;
    using Event = typename Base::Event;
    using Status = typename Base::Status;
    static inline EventQueue<Event, 16, Plat> queue;
    static inline std::vector<EepromDone> done;
    static inline std::vector<bool> votes;
    static void init() { Base::start(&only); }
    static void dispatch(const Event& e) { Base::dispatch(e); }
    static Status only(const Event& e) {
        return match(e,
            [](EepromDone d) { done.push_back(d); return Base::handled(); },
            [](SleepVote v) { votes.push_back(v.ok); return Base::handled(); },
            [](auto) { return Base::handled(); });
    }
};

/// A client of a bus itself, with no driver: every I2cDone it is sent.
template <int Tag>
struct RawClient : Fsm<RawClient<Tag>, I2cDone> {
    using Base = Fsm<RawClient<Tag>, I2cDone>;
    using Event = typename Base::Event;
    using Status = typename Base::Status;
    static inline EventQueue<Event, 4, HP> queue;
    static inline std::vector<uint8_t> done;
    static void init() { Base::start(&only); }
    static void dispatch(const Event& e) { Base::dispatch(e); }
    static Status only(const Event& e) {
        return match(e,
            [](I2cDone d) { done.push_back(d.status); return Base::handled(); },
            [](auto) { return Base::handled(); });
    }
};

/// A device whose address acknowledges follow a script, then acknowledge:
/// a part that answers a poll and refuses the tenure sent again.
struct ScriptedDevice {
    std::vector<bool> acks;
    size_t next = 0;
    void start() {}
    bool address(uint8_t, bool) { return next < acks.size() ? acks[next++] : true; }
    bool write(uint8_t) { return true; }
    uint8_t read(bool) { return 0xFF; }
    void stop() {}
    void abort() {}
};

// ---- the systems under test --------------------------------------------------

// The CAT24C256 on an untimed bus, the host answering inside start().
using Host0 = SimI2cHost<0>;
using Bus0 = I2cBus<Host0, HP, 4>;
using Ee0 = Eeprom24<Dev<Cat24c256, 0x50>, Bus0>;
using C0 = Client<0>;
using Sys0 = Tenuto<HP, C0, Ee0, Bus0>;

// A 24LC256 with the verify option, at 100 kHz on a deferred host that
// spends each tenure's wire time, behind a TIMED bus whose 10-tick timeout
// bounds the tenures; a raw client beside it.
using Host1 = SimI2cHost<1>;
constexpr uint32_t timeout1 = 10;
using Bus1 = I2cBus<Host1, HP, 4, BusPassThrough, timeout1>;
using Ee1 = Eeprom24<Dev<Mchp24lc256, 0x51>, Bus1, {.verify = true}>;
using C1 = Client<1>;
using Raw1 = RawClient<1>;
using Sys1 = Tenuto<HP, C1, Raw1, Ee1, Bus1>;

// The made-up 24C16 model: its upper address in the device address.
using Host2 = SimI2cHost<2>;
using Bus2 = I2cBus<Host2, HP, 4>;
using Ee2 = Eeprom24<Dev<Model24c16, 0x50>, Bus2>;
using C2 = Client<2>;
using Sys2 = Tenuto<HP, C2, Ee2, Bus2>;

// The CAT24C256 on a managed platform: every vote a commitment.
using Host3 = SimI2cHost<3, true, uint8_t, MP>;
using Bus3 = I2cBus<Host3, MP, 4>;
using Ee3 = Eeprom24<Dev<Cat24c256, 0x50>, Bus3>;
using C3 = Client<3, MP>;
using Sys3 = Tenuto<MP, C3, Ee3, Bus3>;

// A Request with sixteen-bit lengths, at 400 kHz: the wide arithmetic.
using Host4 = SimI2cHost<4, true, uint16_t>;
using Bus4 = I2cBus<Host4, HP, 4>;
using Ee4 = Eeprom24<Dev<Cat24c256, 0x50>, Bus4, {.speed = SimI2cSpeed::fast_400k}>;
using C4 = Client<4>;
using Sys4 = Tenuto<HP, C4, Ee4, Bus4>;

// The wrong traits over the sheet's model.
using Host5 = SimI2cHost<5>;
using Bus5 = I2cBus<Host5, HP, 4>;
using Ee5 = Eeprom24<Dev<WrongCat, 0x50>, Bus5>;
using C5 = Client<5>;
using Sys5 = Tenuto<HP, C5, Ee5, Bus5>;

// The bus listed ABOVE the object, on a deferred host: its answer may meet
// the object's queue full.
using Host6 = SimI2cHost<6>;
using Bus6 = I2cBus<Host6, HP, 4>;
using Ee6 = Eeprom24<Dev<Cat24c256, 0x50>, Bus6>;
using C6 = Client<6>;
using Sys6 = Tenuto<HP, C6, Bus6, Ee6>;

SimEeprom24<CatSheet>& cat() {
    static SimEeprom24<CatSheet> p;
    return p;
}
SimEeprom24<Lc256Sheet>& lc() {
    static SimEeprom24<Lc256Sheet> p;
    return p;
}
SimEeprom24<Model24c16>& m16() {
    static SimEeprom24<Model24c16> p;
    return p;
}
SimEeprom24<CatSheet, MP>& mcat() {
    static SimEeprom24<CatSheet, MP> p;
    return p;
}

// The arithmetic the driver states, re-derived here from its file header at
// the host's 1000 Hz: tWR = 5 ticks, period max(1, 5 / 8) = 1, bound
// ticks(10) / 1 + 1 = 11 polls.
static_assert(Ee0::poll_period_ticks == 1);
static_assert(Ee0::max_polls == 11);
// An untimed bus: the Request's 255 for a read, a page for a write.
static_assert(Ee0::read_chunk == 255);
static_assert(Ee0::write_chunk == 64);
// The timed bus: 10 ticks x 100 kHz / (1000 Hz x 9 bits x 2) = 55 wire
// bytes; a read less 4 of overhead, 51; a write less 3, 52 - under a page.
static_assert(Ee1::read_chunk == 51);
static_assert(Ee1::write_chunk == 52);
// Sixteen-bit lengths, untimed: a read as long as the Request takes.
static_assert(Ee4::read_chunk == 65535);
static_assert(Ee4::write_chunk == 64);
static_assert(Ee0::fits(Cat24c256::bytes - 1, 1) && !Ee0::fits(Cat24c256::bytes - 1, 2));
static_assert(!Ee0::fits(Cat24c256::bytes, 0));
static_assert(i2c_spelled_hz(SimI2cSpeed::fast_plus_1m) == 1'000'000);
// The sheets' model and the driver's traits agree where they must.
static_assert(CatSheet::bytes == Cat24c256::bytes && CatSheet::page == Cat24c256::page);

/// The kernel loop of one system, with time: matured time events fire, the
/// queues drain, and only when every queue is empty does the clock advance
/// a tick - until the client holds `want` answers or `ticks` ran out. A
/// deferred host's held tenure is finished as its interrupt would be, one
/// per turn, once the queues are empty.
template <typename Sys, typename C, typename Host, typename Bus, typename Plat = HP>
bool run(size_t want, uint32_t ticks = 2000) {
    for (uint32_t spent = 0; spent <= ticks;) {
        TimeEvents<Plat>::process();
        if (Sys::step()) {
            continue;
        }
        if (Host::ready()) {
            (void)post<Bus>(TransferDone{Host::finish()});
            continue;
        }
        if (C::done.size() >= want) {
            return true;
        }
        ++Plat::ticks;
        ++spent;
    }
    return C::done.size() >= want;
}

bool run0(size_t want, uint32_t ticks = 2000) { return run<Sys0, C0, Host0, Bus0>(want, ticks); }
bool run1(size_t want, uint32_t ticks = 2000) { return run<Sys1, C1, Host1, Bus1>(want, ticks); }
bool run2(size_t want, uint32_t ticks = 2000) { return run<Sys2, C2, Host2, Bus2>(want, ticks); }
bool run3(size_t want, uint32_t ticks = 2000) { return run<Sys3, C3, Host3, Bus3, MP>(want, ticks); }
bool run4(size_t want, uint32_t ticks = 2000) { return run<Sys4, C4, Host4, Bus4>(want, ticks); }
bool run5(size_t want, uint32_t ticks = 2000) { return run<Sys5, C5, Host5, Bus5>(want, ticks); }
bool run6(size_t want, uint32_t ticks = 2000) { return run<Sys6, C6, Host6, Bus6>(want, ticks); }

template <typename Ao>
void drain() {
    while (Ao::queue.pop().has_value()) {
    }
}

void reset0() {
    HP::reset();
    TimeEvents<HP>::clear_all();
    drain<C0>();
    drain<Ee0>();
    drain<Bus0>();
    Host0::reset();
    cat().erase();
    cat().wp(false);
    cat().cycle_ticks(ticks_from_ms<HP>(CatSheet::write_cycle_ms));
    Host0::attach(0x50, cat());
    C0::done.clear();
    C0::votes.clear();
    Sys0::init_all();
}

void reset1() {
    HP::reset();
    TimeEvents<HP>::clear_all();
    drain<C1>();
    drain<Ee1>();
    drain<Bus1>();
    Host1::reset();
    Host1::completion(SimI2cCompletion::deferred);
    lc().erase();
    lc().wp(false);
    Host1::attach(0x51, lc());
    drain<Raw1>();
    C1::done.clear();
    Raw1::done.clear();
    Sys1::init_all();
}

void reset2() {
    HP::reset();
    TimeEvents<HP>::clear_all();
    drain<C2>();
    drain<Ee2>();
    drain<Bus2>();
    Host2::reset();
    m16().erase();
    Host2::attach(0x50, m16(), 0x78);   // answers 0x50..0x57
    C2::done.clear();
    Sys2::init_all();
}

void reset3() {
    MP::reset();
    TimeEvents<MP>::clear_all();
    drain<C3>();
    drain<Ee3>();
    drain<Bus3>();
    Host3::reset();
    mcat().erase();
    Host3::attach(0x50, mcat());
    C3::done.clear();
    C3::votes.clear();
    Sys3::init_all();
}

template <typename Sys, typename C, typename Ee, typename Bus, typename Host>
void reset_cat(uint8_t mask = 0x7F) {
    HP::reset();
    TimeEvents<HP>::clear_all();
    drain<C>();
    drain<Ee>();
    drain<Bus>();
    Host::reset();
    cat().erase();
    cat().wp(false);
    cat().cycle_ticks(ticks_from_ms<HP>(CatSheet::write_cycle_ms));
    Host::attach(0x50, cat(), mask);
    C::done.clear();
    Sys::init_all();
}

/// A pattern numbered by address and salted, so no two runs agree by chance.
uint8_t pattern(uint32_t a, uint8_t salt) {
    return static_cast<uint8_t>((a * 7u) ^ (a >> 8) ^ salt);
}

uint8_t src[600];
uint8_t dst[600];

void fill_src(uint32_t at, uint16_t len, uint8_t salt) {
    for (uint16_t i = 0; i < len; ++i) {
        src[i] = pattern(at + i, salt);
    }
}

template <typename Ee, typename C>
void write(uint32_t at, uint16_t len) {
    post<Ee>(EepromWrite{.at = at, .from = lend<Lease::reply>(static_cast<const uint8_t*>(src)),
                         .len = len, .reply = reply_to<C, EepromDone>()});
}

template <typename Ee, typename C>
void read(uint32_t at, uint16_t len) {
    for (uint16_t i = 0; i < len; ++i) {
        dst[i] = 0;
    }
    post<Ee>(EepromRead{.at = at, .into = lend<Lease::reply>(dst), .len = len,
                        .reply = reply_to<C, EepromDone>()});
}

/// A raw request on host 0: the immediate style answers inside start().
uint8_t raw0(uint8_t addr, const uint8_t* tx, uint8_t tx_len, uint8_t* rx, uint8_t rx_len) {
    Host0::Request r{};
    r.addr = addr;
    r.tx = lend<Lease::reply>(tx);
    r.tx_len = tx_len;
    r.rx = lend<Lease::reply>(rx);
    r.rx_len = rx_len;
    REQUIRE(Host0::start(r));
    return Host0::status();
}

}  // namespace

// ---- the simulated host and part, by raw requests ------------------------------

TEST_CASE("sim host: the tenure shapes, the refusals, an empty address") {
    reset0();
    uint8_t buf[4] = {};
    CHECK(raw0(0x50, nullptr, 0, nullptr, 0) == i2c_ok);              // a probe
    CHECK(raw0(0x52, nullptr, 0, nullptr, 0) == i2c_nack_addr);       // nothing there
    CHECK(raw0(0x07, nullptr, 0, nullptr, 0) == i2c_rejected);        // reserved address
    const uint32_t before = Host0::tenures();
    Host0::hold_line(true);
    CHECK(raw0(0x50, nullptr, 0, nullptr, 0) == i2c_line_held);
    Host0::hold_line(false);
    CHECK(Host0::tenures() == before);                                // refusals begin none
    const uint8_t at[2] = {0x01, 0x00};
    CHECK(raw0(0x50, at, 2, buf, 4) == i2c_ok);                       // write then read
    CHECK(buf[0] == 0xFF);                                            // erased
    CHECK(Host0::probes() == 2);
}

TEST_CASE("sim part: the page buffer wraps inside its page, the cycle refuses the address") {
    reset0();
    uint8_t tx[2 + 4] = {0x00, 0x3E, 1, 2, 3, 4};                     // 0x003E: two bytes before the page end
    CHECK(raw0(0x50, tx, 6, nullptr, 0) == i2c_ok);
    CHECK(cat().busy());
    CHECK(raw0(0x50, nullptr, 0, nullptr, 0) == i2c_nack_addr);        // a poll: still busy
    HP::ticks += cat().cycle_ticks();
    CHECK_FALSE(cat().busy());
    CHECK(cat().at(0x3E) == 1);
    CHECK(cat().at(0x3F) == 2);
    CHECK(cat().at(0x00) == 3);                                         // wrapped to the page's start
    CHECK(cat().at(0x01) == 4);
    CHECK(cat().at(0x40) == 0xFF);                                      // the next page untouched
    CHECK(cat().cycles() == 1);
    CHECK(cat().page_cycles(0) == 1);
}

TEST_CASE("sim part: write protect both ways, a cut tenure and a power cut") {
    reset0();
    uint8_t tx[2 + 2] = {0x00, 0x10, 0xAA, 0xBB};
    cat().wp(true);                                                     // CAT24C256: the first data byte refused
    CHECK(raw0(0x50, tx, 4, nullptr, 0) == i2c_nack_data);
    CHECK_FALSE(cat().busy());
    CHECK(cat().at(0x10) == 0xFF);
    cat().wp(false);

    Host0::cut(i2c_bus_error, 0, 3);                                    // cut before the STOP
    CHECK(raw0(0x50, tx, 4, nullptr, 0) == i2c_bus_error);
    CHECK(cat().at(0x10) == 0xFF);                                      // no STOP: nothing written
    CHECK(cat().cycles() == 0);

    CHECK(raw0(0x50, tx, 4, nullptr, 0) == i2c_ok);                    // a cycle starts
    cat().power_cut();                                                  // inside it
    CHECK_FALSE(cat().busy());
    for (uint32_t a = 0; a < 64; ++a) {                                 // the whole page neither old nor new
        CHECK(cat().at(a) != 0xFF);
    }
    CHECK(cat().at(0x10) != 0xAA);
    CHECK(cat().at(0x11) != 0xBB);

    lc().erase();
    lc().wp(true);                                                      // 24LC256: acknowledged, nothing written
    SimEeprom24<Lc256Sheet>& m = lc();
    m.start();
    CHECK(m.address(0x50, false));
    CHECK(m.write(0x00));
    CHECK(m.write(0x10));
    CHECK(m.write(0xAA));
    m.stop();
    CHECK_FALSE(m.busy());
    CHECK(m.at(0x10) == 0xFF);
    lc().wp(false);
}

// ---- the driver ----------------------------------------------------------------

TEST_CASE("a run inside one page, written and read back, one cycle") {
    reset0();
    fill_src(0x0100, 16, 0x11);
    write<Ee0, C0>(0x0100, 16);
    REQUIRE(run0(1));
    CHECK(C0::done[0].status == EepromStatus::ok);
    CHECK(C0::done[0].moved == 16);
    CHECK(cat().cycles() == 1);
    read<Ee0, C0>(0x0100, 16);
    REQUIRE(run0(2));
    CHECK(C0::done[1].status == EepromStatus::ok);
    CHECK(C0::done[1].moved == 16);
    for (uint16_t i = 0; i < 16; ++i) {
        CHECK(dst[i] == src[i]);
    }
    CHECK(Host0::last_speed() == SimI2cSpeed::standard_100k);           // the Request's default
}

TEST_CASE("every alignment against the pages: the bytes, the neighbours, one cycle per page touched") {
    const uint16_t lens[] = {1, 2, 3, 63, 64, 65, 127, 128, 129, 200, 300};
    uint8_t salt = 1;
    for (uint32_t at = 0x0400; at < 0x0400 + 2u * 64u; at += 5) {
        for (uint16_t len : lens) {
            reset0();
            fill_src(at, len, salt);
            write<Ee0, C0>(at, len);
            REQUIRE(run0(1));
            CHECK(C0::done[0].status == EepromStatus::ok);
            CHECK(C0::done[0].moved == len);
            const uint32_t first = at / 64, last = (at + len - 1u) / 64;
            CHECK(cat().cycles() == last - first + 1u);
            for (uint32_t p = first; p <= last; ++p) {
                CHECK(cat().page_cycles(p) == 1);
            }
            CHECK(cat().at(at - 1u) == 0xFF);                           // the neighbours
            CHECK(cat().at(at + len) == 0xFF);
            read<Ee0, C0>(at, len);
            REQUIRE(run0(2));
            CHECK(C0::done[1].status == EepromStatus::ok);
            bool same = true;
            for (uint16_t i = 0; i < len; ++i) {
                same = same && dst[i] == src[i] && cat().at(at + i) == src[i];
            }
            CHECK(same);
            salt = static_cast<uint8_t>(salt + 1u);
        }
    }
}

TEST_CASE("a read longer than the Request's length goes in chunks, straight into the buffer") {
    reset0();
    for (uint32_t a = 0; a < 600; ++a) {
        cat().at(0x1000 + a) = pattern(a, 0x33);
    }
    const uint32_t tenures = Host0::tenures();
    read<Ee0, C0>(0x1000, 600);
    REQUIRE(run0(1));
    CHECK(C0::done[0].status == EepromStatus::ok);
    CHECK(C0::done[0].moved == 600);
    CHECK(Host0::tenures() - tenures == 3);                              // 255 + 255 + 90
    bool same = true;
    for (uint32_t a = 0; a < 600; ++a) {
        same = same && dst[a] == pattern(a, 0x33);
    }
    CHECK(same);
}

TEST_CASE("the part's last byte, and one byte past it refused with the wire still") {
    reset0();
    fill_src(Cat24c256::bytes - 1u, 1, 0x44);
    write<Ee0, C0>(Cat24c256::bytes - 1u, 1);
    REQUIRE(run0(1));
    CHECK(C0::done[0].status == EepromStatus::ok);
    CHECK(cat().at(Cat24c256::bytes - 1u) == src[0]);
    const uint32_t tenures = Host0::tenures();
    write<Ee0, C0>(Cat24c256::bytes - 1u, 2);
    read<Ee0, C0>(Cat24c256::bytes, 0);
    REQUIRE(run0(3));
    CHECK(C0::done[1].status == EepromStatus::out_of_range);
    CHECK(C0::done[1].moved == 0);
    CHECK(C0::done[2].status == EepromStatus::out_of_range);
    CHECK(Host0::tenures() == tenures);
}

TEST_CASE("every poll index: a cycle of c ticks is seen over at poll c, and the bound's run-out") {
    for (uint32_t c = 1; c <= Ee0::max_polls; ++c) {
        reset0();
        cat().cycle_ticks(c);
        fill_src(0x0200, 8, static_cast<uint8_t>(c));
        write<Ee0, C0>(0x0200, 8);
        REQUIRE(run0(1));
        CHECK(C0::done[0].status == EepromStatus::ok);
        CHECK(Ee0::last_polls() == c);
        CHECK(Ee0::last_cycle_ticks() == c);
    }
    reset0();
    cat().cycle_ticks(Ee0::max_polls + 1u);                             // one tick past the bound
    fill_src(0x0200, 8, 0x55);
    write<Ee0, C0>(0x0200, 8);
    REQUIRE(run0(1));
    CHECK(C0::done[0].status == EepromStatus::write_timeout);
    CHECK(C0::done[0].bus == i2c_nack_addr);
    CHECK(C0::done[0].moved == 0);
    CHECK(Host0::probes() == Ee0::max_polls);
}

TEST_CASE("a write's moved counts the pages whose cycle ended, the run-out mid-run") {
    reset0();
    cat().cycle_ticks(3);
    fill_src(0x0000, 192, 0x66);
    write<Ee0, C0>(0x0000, 192);
    // The third page's cycle never ends inside the bound: step the run to
    // its second write and slow the part for the next.
    for (int i = 0; i < 4000 && cat().cycles() < 2; ++i) {
        TimeEvents<HP>::process();
        if (!Sys0::step()) {
            ++HP::ticks;
        }
    }
    REQUIRE(cat().cycles() == 2);
    cat().cycle_ticks(1000);   // the third page's cycle; the second's end is already set
    REQUIRE(run0(1, 5000));
    CHECK(C0::done[0].status == EepromStatus::write_timeout);
    CHECK(C0::done[0].moved == 128);
}

TEST_CASE("a busy part at the first tenure: waited out, then the run") {
    reset0();
    uint8_t tx[2 + 1] = {0x00, 0x00, 0x5A};
    CHECK(raw0(0x50, tx, 3, nullptr, 0) == i2c_ok);                     // a cycle runs (our reset fell in it)
    REQUIRE(cat().busy());
    read<Ee0, C0>(0x0000, 4);
    REQUIRE(run0(1));
    CHECK(C0::done[0].status == EepromStatus::ok);
    CHECK(dst[0] == 0x5A);
    CHECK(Host0::probes() >= 1);
    CHECK(Ee0::busy_waits() == 1);
}

TEST_CASE("a probe: ok on a part, no_device on an empty address after the bound") {
    reset0();
    read<Ee0, C0>(0x0000, 0);
    REQUIRE(run0(1));
    CHECK(C0::done[0].status == EepromStatus::ok);
    Host0::detach_all();
    const uint32_t probes = Host0::probes();
    read<Ee0, C0>(0x0000, 0);
    REQUIRE(run0(2));
    CHECK(C0::done[1].status == EepromStatus::no_device);
    CHECK(C0::done[1].bus == i2c_nack_addr);
    CHECK(Host0::probes() - probes == 1u + Ee0::max_polls);              // the tenure, then the bound
}

TEST_CASE("a held line ends the run at once, the code beside it") {
    reset0();
    Host0::hold_line(true);
    read<Ee0, C0>(0x0000, 8);
    REQUIRE(run0(1));
    CHECK(C0::done[0].status == EepromStatus::bus);
    CHECK(C0::done[0].bus == i2c_line_held);
    CHECK(C0::done[0].moved == 0);
    Host0::hold_line(false);
    read<Ee0, C0>(0x0000, 8);                                           // the next run goes as any
    REQUIRE(run0(2));
    CHECK(C0::done[1].status == EepromStatus::ok);
}

TEST_CASE("a write cut at each of its tenures: the pages before stand, the cut page old") {
    for (uint16_t k = 0; k < 3; ++k) {
        for (uint8_t code : {i2c_bus_error, i2c_arb_lost}) {
            reset0();
            fill_src(0x0800, 192, static_cast<uint8_t>(0x70 + k));
            Host0::cut_write(code, k, 10);
            write<Ee0, C0>(0x0800, 192);
            REQUIRE(run0(1));
            CHECK(C0::done[0].status == EepromStatus::bus);
            CHECK(C0::done[0].bus == code);
            CHECK(C0::done[0].moved == 64u * k);
            CHECK(cat().cycles() == k);
            for (uint32_t i = 0; i < 192; ++i) {
                const uint8_t want = i < 64u * k ? src[i] : 0xFF;
                if (cat().at(0x0800 + i) != want) {
                    FAIL("byte ", i, " of the cut write");
                    break;
                }
            }
        }
    }
}

TEST_CASE("a read cut mid-run: moved counts the chunks that came whole") {
    reset0();
    Host0::cut(i2c_bus_error, 1, 2);                                    // the second tenure
    read<Ee0, C0>(0x0000, 300);
    REQUIRE(run0(1));
    CHECK(C0::done[0].status == EepromStatus::bus);
    CHECK(C0::done[0].moved == 255);
}

TEST_CASE("write protect on the CAT24C256: nack, nothing written") {
    reset0();
    cat().wp(true);
    fill_src(0x0300, 4, 0x12);
    write<Ee0, C0>(0x0300, 4);
    REQUIRE(run0(1));
    CHECK(C0::done[0].status == EepromStatus::nack);
    CHECK(C0::done[0].bus == i2c_nack_data);
    CHECK(C0::done[0].moved == 0);
    CHECK(cat().at(0x0300) == 0xFF);
}

TEST_CASE("the pending FIFO: runs wait in order, the one past it rejected") {
    reset0();
    fill_src(0x0000, 8, 0x21);
    write<Ee0, C0>(0x0000, 8);    // in progress
    read<Ee0, C0>(0x0000, 8);     // held 1
    read<Ee0, C0>(0x0004, 0);     // held 2
    read<Ee0, C0>(0x0000, 1);     // rejected: pending_depth 2
    REQUIRE(run0(4));
    CHECK(C0::done[0].status == EepromStatus::rejected);   // answered at receipt, first
    CHECK(C0::done[1].status == EepromStatus::ok);
    CHECK(C0::done[1].moved == 8);                          // the write
    CHECK(C0::done[2].status == EepromStatus::ok);
    CHECK(C0::done[2].moved == 8);                          // the read, after it: the new bytes
    CHECK(dst[0] == src[0]);
    CHECK(C0::done[3].status == EepromStatus::ok);
    CHECK(C0::done[3].moved == 0);                          // the probe
    CHECK(Ee0::rejected_count() == 1);
}

TEST_CASE("re-init gives the held slots back") {
    reset0();
    fill_src(0x0000, 8, 0x31);
    write<Ee0, C0>(0x0000, 8);
    read<Ee0, C0>(0x0000, 8);
    read<Ee0, C0>(0x0000, 8);
    for (int i = 0; i < 10; ++i) {
        (void)Sys0::step();
    }
    drain<Bus0>();
    drain<C0>();
    Sys0::init_all();
    // Every slot free again: a burst the depth allows is all taken.
    uint16_t taken = 0;
    for (;;) {
        const uint16_t before = Ee0::queue.overflows();
        (void)post<Ee0>(EepromPoll{});
        if (Ee0::queue.overflows() != before) {
            break;
        }
        ++taken;
    }
    CHECK(taken == 2 * 2 + 3 + 1);   // 2 x pending_depth + 3, and the spare slot
}

TEST_CASE("the votes: idle says yes, a run in progress says no") {
    reset0();
    post<Ee0>(PrepareSleep{SleepDepth::standby, reply_to<C0, SleepVote>()});
    REQUIRE(run0(0));
    fill_src(0x0000, 8, 0x41);
    write<Ee0, C0>(0x0000, 8);
    for (int i = 0; i < 6; ++i) {
        (void)Sys0::step();
    }
    post<Ee0>(PrepareSleep{SleepDepth::standby, reply_to<C0, SleepVote>()});
    REQUIRE(run0(1));
    CHECK(C0::votes == std::vector<bool>{true, false});
}

TEST_CASE("the commitment: a yes holds new runs until the Resume, and says that work came") {
    reset3();
    post<Ee3>(PrepareSleep{SleepDepth::standby, reply_to<C3, SleepVote>()});
    REQUIRE(run3(0));
    const uint32_t tenures = Host3::tenures();
    post<Ee3>(EepromRead{.at = 0, .into = lend<Lease::reply>(dst), .len = 4,
                         .reply = reply_to<C3, EepromDone>()});
    for (int i = 0; i < 20; ++i) {
        (void)Sys3::step();
    }
    CHECK(C3::done.empty());                       // held
    CHECK(Host3::tenures() == tenures);            // nothing on the wire
    CHECK(C3::votes == std::vector<bool>{true, false});   // the yes, then "work came"
    post<Ee3>(Resume{SleepDepth::none});
    post<Bus3>(Resume{SleepDepth::none});          // the bus was not asked here: harmless
    REQUIRE(run3(1));
    CHECK(C3::done[0].status == EepromStatus::ok);
}

TEST_CASE("a timed bus: a tenure over its timeout fails, the driver's tenures fit it") {
    reset1();
    // The simulator spends wire time: a raw read of 255 bytes at 100 kHz is
    // 260 x 9 + 2 bit times, 23 ms, past the 10-tick timeout - recovered.
    Host1::Request big{};
    big.addr = 0x51;
    big.rx = lend<Lease::reply>(dst);
    big.rx_len = 255;
    big.reply = reply_to<Raw1, I2cDone>();
    post<Bus1>(big);
    for (int i = 0; i < 100 && Raw1::done.empty(); ++i) {
        TimeEvents<HP>::process();
        if (!Sys1::step()) {
            if (Host1::ready()) {
                (void)post<Bus1>(TransferDone{Host1::finish()});
            } else {
                ++HP::ticks;
            }
        }
    }
    REQUIRE(Raw1::done.size() == 1);
    CHECK(Raw1::done[0] == i2c_timeout);
    CHECK(Host1::recovered() == 1);

    // The driver's pieces of 52 and reads of 51 take 5 ticks each: none is.
    fill_src(0x0000, 100, 0x51);
    write<Ee1, C1>(0x0000, 100);
    REQUIRE(run1(1));
    CHECK(C1::done[0].status == EepromStatus::ok);
    CHECK(C1::done[0].moved == 100);
    CHECK(Host1::last_speed() == SimI2cSpeed::standard_100k);
    for (uint32_t i = 0; i < 100; ++i) {
        CHECK(lc().at(i) == src[i]);
    }
    const uint32_t tenures = Host1::tenures();
    read<Ee1, C1>(0x0000, 300);                    // five of 51 and one of 45
    REQUIRE(run1(2));
    CHECK(C1::done[1].status == EepromStatus::ok);
    CHECK(Host1::tenures() - tenures == 6);
    CHECK(Host1::recovered() == 1);                // no driver tenure timed out

    Host1::stall();
    read<Ee1, C1>(0x0000, 8);
    REQUIRE(run1(3));
    CHECK(C1::done[2].status == EepromStatus::bus);
    CHECK(C1::done[2].bus == i2c_timeout);
    CHECK(Host1::recovered() == 2);
}

TEST_CASE("verify: a silent write protect is caught, a healthy page passes") {
    reset1();
    fill_src(0x0040, 64, 0x61);
    write<Ee1, C1>(0x0040, 64);
    REQUIRE(run1(1));
    CHECK(C1::done[0].status == EepromStatus::ok);
    CHECK(C1::done[0].moved == 64);
    lc().wp(true);                                  // 24LC256: every byte acknowledged, none written
    fill_src(0x0080, 70, 0x62);
    write<Ee1, C1>(0x0080, 70);
    REQUIRE(run1(2));
    CHECK(C1::done[1].status == EepromStatus::verify);
    CHECK(C1::done[1].moved == 0);
    CHECK(lc().at(0x0080) == 0xFF);
}

TEST_CASE("a part whose upper address rides in the device address") {
    reset2();
    for (uint32_t a = 0; a < 64; ++a) {
        src[a] = pattern(0xF0 + a, 0x71);
    }
    write<Ee2, C2>(0x00F0, 64);                    // four pages, across the 256-byte block at 0x100
    REQUIRE(run2(1));
    CHECK(C2::done[0].status == EepromStatus::ok);
    for (uint32_t a = 0; a < 64; ++a) {
        CHECK(m16().at(0xF0 + a) == src[a]);
    }
    CHECK(m16().cycles() == 4);
    const uint32_t tenures = Host2::tenures();
    read<Ee2, C2>(0x00F0, 64);                     // split at the block's end: two tenures
    REQUIRE(run2(2));
    CHECK(C2::done[1].status == EepromStatus::ok);
    CHECK(Host2::tenures() - tenures == 2);
    for (uint32_t a = 0; a < 64; ++a) {
        CHECK(dst[a] == src[a]);
    }
    write<Ee2, C2>(Model24c16::bytes - 2u, 2);     // the last block's end: device 0x57
    REQUIRE(run2(3));
    CHECK(C2::done[2].status == EepromStatus::ok);
    CHECK(m16().at(Model24c16::bytes - 1u) == src[1]);
}

TEST_CASE("a poll still on the bus when the timer fires is not doubled") {
    reset_cat<Sys6, C6, Ee6, Bus6, Host6>();
    Host6::completion(SimI2cCompletion::deferred);
    cat().cycle_ticks(3);
    fill_src(0x0000, 8, 0x81);
    write<Ee6, C6>(0x0000, 8);
    // Run until the first poll is held on the bus.
    for (int i = 0; i < 200 && !(cat().cycles() == 1 && Host6::pending()); ++i) {
        TimeEvents<HP>::process();
        if (!Sys6::step()) {
            if (Host6::ready() && cat().cycles() == 0) {
                (void)post<Bus6>(TransferDone{Host6::finish()});
            } else {
                ++HP::ticks;
            }
        }
    }
    REQUIRE(Host6::pending());
    const uint32_t tenures = Host6::tenures();
    // Five firings pass with the poll held: none sends another.
    for (int t = 0; t < 5; ++t) {
        ++HP::ticks;
        TimeEvents<HP>::process();
        while (Sys6::step()) {
        }
    }
    CHECK(Host6::tenures() == tenures);
    REQUIRE(run6(1));
    CHECK(C6::done[0].status == EepromStatus::ok);
    CHECK(cat().at(0) == src[0]);
}

TEST_CASE("a poll the bus fails: after a piece, unconfirmed; before one, bus") {
    reset0();
    fill_src(0x0100, 8, 0x82);
    write<Ee0, C0>(0x0100, 8);
    for (int i = 0; i < 100 && cat().cycles() == 0; ++i) {
        (void)Sys0::step();
    }
    REQUIRE(cat().cycles() == 1);
    Host0::cut(i2c_bus_error);                     // the next tenure: the first poll
    REQUIRE(run0(1));
    CHECK(C0::done[0].status == EepromStatus::unconfirmed);
    CHECK(C0::done[0].bus == i2c_bus_error);
    CHECK(C0::done[0].moved == 0);

    HP::ticks += cat().cycle_ticks();              // the first cycle over
    uint8_t tx[3] = {0x00, 0x00, 0x5A};
    CHECK(raw0(0x50, tx, 3, nullptr, 0) == i2c_ok);   // the part busy at the next run's start
    Host0::cut(i2c_arb_lost, 1);                   // the tenure, then the poll cut
    read<Ee0, C0>(0x0000, 4);
    REQUIRE(run0(2));
    CHECK(C0::done[1].status == EepromStatus::bus);
    CHECK(C0::done[1].bus == i2c_arb_lost);
}

TEST_CASE("the bus refuses the post: the run ends bus, bus_rejected, at once") {
    reset0();
    for (;;) {                                     // the bus's queue filled
        const uint16_t before = Bus0::queue.overflows();
        (void)post<Bus0>(TransferDone{i2c_ok});
        if (Bus0::queue.overflows() != before) {
            break;
        }
    }
    read<Ee0, C0>(0x0000, 4);
    REQUIRE(Sys0::step());                         // the object first: its post finds no room
    REQUIRE(C0::done.empty());
    REQUIRE(run0(1));
    CHECK(C0::done[0].status == EepromStatus::bus);
    CHECK(C0::done[0].bus == bus_rejected);
    read<Ee0, C0>(0x0000, 4);                      // and the next goes as any
    REQUIRE(run0(2));
    CHECK(C0::done[1].status == EepromStatus::ok);
}

TEST_CASE("a tenure refused again after the poll answered: no_device") {
    reset0();
    Host0::detach_all();
    static ScriptedDevice dev;
    dev.acks = {false, true, false};               // the tenure, the poll, the tenure again
    dev.next = 0;
    Host0::attach(0x50, dev);
    read<Ee0, C0>(0x0000, 4);
    REQUIRE(run0(1));
    CHECK(C0::done[0].status == EepromStatus::no_device);
    CHECK(C0::done[0].bus == i2c_nack_addr);
    CHECK(Ee0::busy_waits() == 1);
    CHECK(dev.next == 3);
}

TEST_CASE("sixteen-bit lengths: a 600-byte read in one tenure") {
    reset_cat<Sys4, C4, Ee4, Bus4, Host4>();
    for (uint32_t a = 0; a < 600; ++a) {
        cat().at(0x2000 + a) = pattern(a, 0x91);
    }
    read<Ee4, C4>(0x2000, 600);
    REQUIRE(run4(1));
    CHECK(C4::done[0].status == EepromStatus::ok);
    CHECK(C4::done[0].moved == 600);
    CHECK(Host4::tenures() == 1);
    bool same = true;
    for (uint32_t a = 0; a < 600; ++a) {
        same = same && dst[a] == pattern(a, 0x91);
    }
    CHECK(same);
    fill_src(0x3000, 130, 0x92);
    write<Ee4, C4>(0x3000, 130);
    REQUIRE(run4(2));
    CHECK(C4::done[1].status == EepromStatus::ok);
    CHECK(cat().cycles() == 3);
    CHECK(Host4::last_speed() == SimI2cSpeed::fast_400k);
}

TEST_CASE("wrong traits are seen: a page claimed twice its size wraps in the sheet's model") {
    reset_cat<Sys5, C5, Ee5, Bus5, Host5>();
    fill_src(0x0000, 128, 0xA1);
    write<Ee5, C5>(0x0000, 128);
    REQUIRE(run5(1));
    CHECK(C5::done[0].status == EepromStatus::ok);  // the driver cannot know
    uint16_t wrong = 0;
    for (uint32_t i = 0; i < 128; ++i) {
        wrong = static_cast<uint16_t>(wrong + (cat().at(i) != src[i] ? 1u : 0u));
    }
    CHECK(wrong == 128);                           // the first half overwritten, the second never written
    CHECK(cat().cycles() == 1);
}

TEST_CASE("whatever the pack order, the bus's answer meets no full queue: every run answered") {
    reset_cat<Sys6, C6, Ee6, Bus6, Host6>();
    Host6::completion(SimI2cCompletion::deferred);
    fill_src(0x0000, 64, 0xB1);
    write<Ee6, C6>(0x0000, 64);
    for (int i = 0; i < 50 && !Host6::pending(); ++i) {
        (void)Sys6::step();
    }
    REQUIRE(Host6::pending());                     // the page's tenure on the bus
    size_t accepted = 0;
    for (int k = 0; k < 8; ++k) {                  // eight runs in one dispatch's worth
        accepted += post<Ee6>(EepromRead{.at = 0, .into = lend<Lease::reply>(dst), .len = 4,
                                         .reply = reply_to<C6, EepromDone>()}) ? 1u : 0u;
    }
    const uint16_t overflows = Ee6::queue.overflows();
    (void)post<Ee6>(EepromPoll{});                 // the object's queue is full: refused
    CHECK(Ee6::queue.overflows() == overflows + 1);
    HP::ticks += 10;
    REQUIRE(Host6::ready());
    (void)post<Bus6>(TransferDone{Host6::finish()});
    REQUIRE(run6(1 + accepted));
    CHECK(C6::done.size() == 1 + accepted);
    size_t ok = 0, rejected = 0;
    for (const EepromDone& d : C6::done) {
        ok += d.status == EepromStatus::ok ? 1u : 0u;
        rejected += d.status == EepromStatus::rejected ? 1u : 0u;
    }
    CHECK(ok == 1 + 2);                            // the write and the two runs held
    CHECK(rejected == accepted - 2);
    CHECK(cat().at(0) == src[0]);
}
