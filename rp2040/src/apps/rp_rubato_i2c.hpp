// rp_rubato_i2c.hpp - THE I2C SUITE UNDER RUBATO OF THE TWO RASPBERRY PI
// CHIPS, written once over the Synopsys DW_apb_i2c (brio/dw_apb_i2c/i2c.hpp)
// and bound by test_rp2040_rubato_i2c and test_rp2350_rubato_i2c: this
// chip's I2C host and its DMA engines under util/i2c_bus.hpp's arbiter, run
// inside Rubato, the preemptive kernel, against the desk partner's unchanged
// `twi_peer` (rp_twi_peer.hpp), while the pack's highest object preempts it
// at prime periods. Every verdict is the traffic judged byte-exact and every
// status the one the wire produced.
//
// TWO SHARED BODIES, ONE ABOVE THE OTHER. What names no register - the pack
// of five objects, the command channel through the arbiter, the passes,
// the letters n o p q w h i x - is every family's
// (avrxt/src/apps/rubato_i2c.hpp, whose header describes each object and
// each letter). What the two chips share because they carry the same IP
// block and the same peer - the host's paths and the shapes, this peer's
// arithmetic (the I2cTraits below), the in-tenure stretch and its
// instrument, letter s - is this file's, as rp_i2c_pair.hpp is for the
// Tenuto suites: one register description, so one body, not a copy.
//
// What the binding states before it includes this file, inside its own
// anonymous namespace with `using namespace brio` in force, having included
// at file scope what rubato_i2c.hpp asks and twi_link_client.hpp:
//
//   SysClock, clock, P, core_hz, cycles_per_us, Ruler
//   Serial, serial, bench    the console (UART0 on GP0/GP1) and its TestBench
//   LinkHost, TxEngine, RxEngine
//                            the link's I2cHost with its two engines (the
//                            transmit engine of uint16_t command words, the
//                            receive engine of bytes, both on DMA_IRQ_0);
//                            this file names it `Host` with the engine
//                            rule below
//   SdaPin, SclPin           the link's two pads as Pin types
//   peer_kind, pressure_name, peer_name   (rubato_i2c.hpp's)
//   core1_pass               whether letters c and e (o and x with every
//                            pressure pass fed by core 1) exist: the RP2040's
//   pressure_core1           the flag its pressure verbs read
//   host_kept                true when the host is brought up once at boot
//                            and kept (the RP2040); false when it is brought
//                            up by rp_bring_up() at every pass and given
//                            back by rp_letter_end() (the RP2350, whose rule
//                            is that no link pad is driven before the
//                            partner's rail is read)
//   rp_bring_up()            the family's bring-up before the wire
//                            (I2cTraits::bring_up below)
//   rp_letter_end()          what follows every letter
//
// and defines after it the pressure verbs, console_banner() and
// binding_dark() (declared below). Its glue calls rp_landing_stamp() before
// the shared body's pressure_landed() in the pressure's vector (and
// i2c_note_landing() below where the doorbell's drain posts), binds the
// I2C vector (Host::isr(), a TransferDone to the arbiter on true,
// done_from_dma false) and isr_dma_0 (Host::dma_isr(), the same, done_from_dma
// true), and registers every letter through rp_letter<>.
//
// THE HOST. The DW block's command FIFO, sixteen entries, written in runs:
// start() pushes every entry the FIFO has room for and only then unmasks the
// sources; the pump refills at half the transmit FIFO (TX_EMPTY) and takes
// the bytes at half the receive one (RX_FULL); every tenure ends on its own
// STOP_DET. A Request names its engine (Request::engine), and the shared
// body builds every Request naming none, so this file names it in start()
// (EngineByLength below): `dma` when either half carries two bytes or more,
// `interrupt` otherwise. Under `dma` a read phase rides the engines - every
// byte collected by the receive engine, and from three bytes the middle
// block of commands poured by the transmit engine, the first command and
// the last the pump's. A write phase stays on the pump on the RP2040 (its
// bytes land replicated across the command register on a byte beat); on the
// RP2350 (pure_write_on_engine, which its suite states and holds against the
// host's dma_carries_writes) a pure write of three bytes or more rides the
// transmit engine the same way, but for one of exactly one fill of the
// FIFO, which stays on the pump: letters s and x measure that fill.
// The probe is a ONE-BYTE READ: the block has no address-only frame
// (dw_apb_i2c/i2c.hpp's header), so the peer gives it a byte and counts it.
// The address and the speed go into the block under a disable/enable cycle,
// only when they move.
//
// WHERE PREEMPTION REACHES A TENURE HERE, AND HOW FAR. start()'s first push
// starts the tenure: the block takes the entry, puts out the START and the
// address, and while start() goes on pushing the rest the wire is already
// moving. A preemption landing in start() after its k-th push leaves the
// block k entries to clock - the address and k bytes, (1 + k) byte times -
// before it needs entry k + 1; a preemption longer than that empties the
// FIFO with no STOP in it, and the block holds SCL low, mid-tenure, until
// start() resumes and pushes again (docs/dw_apb_i2c/README.md: "an empty
// command FIFO with no STOP holds it too"). So the stretch is not every
// landing with the master active: it needs a preemption longer than two
// byte times at the least (k = 1). One Pressure dispatch with its 3000
// cycles and the road into it is some 28 us on the RP2040 and 23 on the
// RP2350, against two byte times of 45 us at 400 kHz - so at 400 kHz no
// landing stretches - and of 18 us at 1 MHz, where a landing after the
// first push, or the second on the RP2040, does. Letter s measures
// start()'s fill, states the landings expected and judges the 400 kHz case;
// the stretch instrument (stretch_check(), at the end of Pressure's spin:
// I2cTraits::tick_spin_end()) counts the stretches wherever they happen,
// and every pass prints them.
//
// THE PEER (rp_twi_peer.hpp), and what it changes in the letters:
//
//  - THE PROBE COUNTS: it is a one-byte read, so `probe_bytes` is 1 - letter
//    o's tallies and its pattern index count the probe's byte, letter w's
//    tallies count Pressure's eight, and letter q's last case finds the
//    probe after the refused write served one byte, not none.
//  - A TENURE IS COUNTED AT ITS STOP, and a repeated START is one more
//    address match: the block has no address-match event (rp_twi_peer.hpp's
//    header). So the peer judges a counted serve's count at a STOP and only
//    there, after the flush of the read the STOP closes - a read is served a
//    FIFO ahead, up to seventeen bytes given at its read request and those
//    the host does not take given back at its closing NACK - and the serve
//    ends at the end of the tenure that reached its count, that tenure
//    counted, as twi_link.hpp defines it. Letter w's close is the shared
//    body's single byte.
//  - THE STRETCH IS A READ'S: `hold_us` holds before every byte the client
//    GIVES (its read request holds SCL) and never on a write (a byte written
//    lands in the sixteen-deep receive FIFO), so letter p's stretched read
//    of 8 carries eight holds and its write none.

#pragma once

// =============================================================================
// The names the shared body asks, the two chips alike
// =============================================================================

/// THE ENGINE, NAMED BY THE SUITE. The host carries a half on the engine
/// its Request names (Request::engine, util/i2c_bus.hpp) and the shared
/// body builds every Request naming none, so this wrapper names it in
/// start(): `dma` when either half carries two bytes or more, `interrupt`
/// otherwise - the suite's own `if`, one copy of the Request and one or two
/// compares (up to four on the RP2350) added to start()'s cycles, which put
/// letter o's shapes on every path the host has. Every other verb is the host's own.
template <typename Base>
struct EngineByLength : Base {
    static bool start(const typename Base::Request& r) {
        typename Base::Request q = r;
        q.engine = (r.tx_len >= 2u || r.rx_len >= 2u) ? I2cEngine::dma : I2cEngine::interrupt;
        if constexpr (pure_write_on_engine) {
            if (r.rx_len == 0u && r.tx_len == Base::Resource::fifo_depth) {
                q.engine = I2cEngine::interrupt;
            }
        }
        return Base::start(q);
    }
};
using Host = EngineByLength<LinkHost>;

/// The stretch instrument, defined below: called at the end of Pressure's
/// spin (I2cTraits::tick_spin_end()).
void stretch_check();

/// A busy wait of at least `cycles`.
[[gnu::always_inline]] inline void spin(uint32_t cycles) {
    const uint32_t t0 = Ruler::now();
    while (Ruler::now() - t0 < cycles) {
    }
}

/// The three speeds both chips' DW block solves at its clk_sys, which the
/// Tenuto suites' letter f judges both ways against this peer.
constexpr I2cSpeed speeds[] = {I2cSpeed::standard_100k, I2cSpeed::fast_400k, I2cSpeed::fast_plus_1m};
constexpr uint32_t speed_hz(I2cSpeed s) { return i2c_speed_hz(s); }

/// What the shared body changes for this host and this peer (the file
/// header).
struct Shape {
    uint8_t tx_len;
    uint8_t rx_len;
    const char* path;
};
/// What a pure write of three or more bytes takes under `dma`: the two chips'
/// words, only the chip's own instantiated.
template <bool on_engine>
struct WritePaths {
    static constexpr const char* of_3 = "pump under dma";
    static constexpr const char* of_8 = "pump under dma: one fill";
    static constexpr const char* of_32 = "pump under dma: a fill of sixteen, then refills at TX_EMPTY, half the FIFO";
};
template <>
struct WritePaths<true> {
    static constexpr const char* of_3 = "transmit engine: the pump's first and last entries, one byte poured";
    static constexpr const char* of_8 = "transmit engine";
    static constexpr const char* of_32 = "transmit engine: its block through the 16-deep FIFO on its level request";
};
struct I2cTraits {
    /// Letter o's table, each shape with the path this host takes under
    /// EngineByLength: a read half of two bytes or more names `dma` and
    /// rides the receive engine, from three with the transmit engine
    /// pouring the middle commands; a write half stays on the pump under
    /// either value (`dma` named from two bytes, the half the engines
    /// cannot carry), but on the RP2350 for a pure write of three or more,
    /// on the transmit engine; the probe a one-byte read the peer serves
    /// (probe_bytes). The plain writes last, as the shared body asks.
    static constexpr Shape shapes[] = {
        {0, 0, "pump: the probe, one read entry carrying STOP, its byte served and dropped"},
        {0, 1, "pump: one read entry carrying STOP, the byte taken at STOP_DET"},
        {0, 2, "receive engine: the pump's two entries, both bytes collected"},
        {0, 3, "engines: the pump's first and last entries, the middle one poured, every byte collected"},
        {0, 8, "engines"},
        {0, 32, "engines: the commands poured through the 16-deep FIFO on its level request"},
        {1, 1, "pump both halves: the write entry, the read entry with RESTART and STOP"},
        {1, 2, "pump write, receive engine read"},
        {2, 8, "pump write, engine read (its first entry with RESTART)"},
        {1, 0, "pump: one entry carrying STOP"},
        {2, 0, "pump under dma: a half the engines cannot carry"},
        {3, 0, WritePaths<pure_write_on_engine>::of_3},
        {8, 0, WritePaths<pure_write_on_engine>::of_8},
        {32, 0, WritePaths<pure_write_on_engine>::of_32},
    };
    static_assert(Host::has_engines, "the table names engine paths");
    /// The probe is a one-byte read the peer counts (the file header).
    static constexpr uint8_t probe_bytes = 1;
    /// The peer holds before every byte it gives and never on a write: a
    /// read of 8 carries eight holds, each overlapping the host's own SCL
    /// low phase (LCNT + 1 cycles, 6 us at 100 kHz), so the read lasts at
    /// least 8 x (1000 - 6) us plus its nine byte times on the wire (810 us)
    /// - 8762 us - against the bound's 8 x 1000; the write of 8 none.
    static constexpr uint8_t stretch_write_holds = 0;
    static constexpr uint8_t stretch_read_holds = 8;
    /// Letter x's write: sixteen entries, one fill of the command FIFO.
    static constexpr uint8_t fill_tx = 16;
    static_assert(fill_tx == Host::Resource::fifo_depth, "letter x's write is exactly one fill");
    static bool bring_up() { return rp_bring_up(); }
    /// The stretch instrument at the end of Pressure's spin.
    static void tick_spin_end() { stretch_check(); }
};

// THE TARGET-FREE HALF IS SHARED, NOT COPIED: every family's I2C suite
// compiles the same body around its own host.
#include "../../../avrxt/src/apps/rubato_i2c.hpp"

// =============================================================================
// The stretch instrument and the landing stamp
// =============================================================================

/// The binding's half of letter i (its pressure source, and where the host
/// is given back between letters its pads and its lines): null when dark.
const char* binding_dark();

/// Stretches found since the last pass's print: a Pressure spin that ended
/// inside start(), before its mask store (IC_INTR_MASK is zero from the last
/// tenure's finish() to start()'s last store), with the master active, its
/// command FIFO empty - and SCL held low on the pad. The first two alone do
/// not make a stall: the block takes an entry out of the FIFO to clock it,
/// so after start()'s first push the FIFO reads empty while the address and
/// that byte are still going out, and the block holds SCL only once they
/// are. So the instrument then reads SCL until it is seen high (the clock
/// running: no stall) or has stayed low for scl_held_us - longer than any
/// low half this host clocks, the longest being 100 kHz's (LCNT 749 at
/// 125 MHz, 899 at 150 MHz: 6 us, as letter a of test_rp2040_i2c and of
/// test_rp2350_i2c prints them),
/// and on a write nothing else holds SCL that long (the peer holds it as a
/// receiver only with its sixteen-deep receive FIFO full, and its polled
/// loop takes each byte well inside a byte time). A stall found at the end
/// of the spin lasts until start() resumes, so the read finds it whole; the
/// read adds at most scl_held_us to that one Pressure dispatch (1250 cycles
/// at 125 MHz, 1500 at 150), which the shortest period still covers with
/// the spin and its road (3000 + 465 + 1250 < 12125 on the RP2040, 3000 +
/// 323 + 1500 < 14550 on the RP2350).
volatile uint32_t stretches = 0;
/// The read's window: one 100 kHz period, above the 6 us low half.
constexpr uint32_t scl_held_us = 10;
/// The ruler at the pressure's last landing, and the longest a preemption
/// of start() lasted, from the landing to the end of Pressure's spin (the
/// road back into start() not counted).
volatile uint32_t t_land = 0;
volatile uint32_t held_off_max = 0;

void stretch_check() {
    if (!in_start) {
        return;
    }
    using S = Host::Resource;
    const uint32_t held = Ruler::now() - t_land;
    if (held > held_off_max) {
        held_off_max = held;
    }
    if (S::interrupts() != 0u || !S::host_active() || !S::tx_empty()) {
        return;
    }
    const uint32_t t0 = Ruler::now();
    while (!SclPin::read()) {
        if (Ruler::now() - t0 >= scl_held_us * cycles_per_us) {
            stretches = stretches + 1u;
            return;
        }
    }
}

/// The pressure's vector, before pressure_landed(): when it landed.
[[gnu::always_inline]] inline void rp_landing_stamp() { t_land = Ruler::now(); }

/// The landing record without its post, for a pressure whose post another
/// hand made (the RP2040's doorbell, whose inbox drain posts the Tick): the
/// stamp and the shared body's note_landing().
[[gnu::always_inline]] inline void i2c_note_landing() {
    rp_landing_stamp();
    note_landing();
}

// =============================================================================
// What the shared body asks of this family
// =============================================================================

/// IC_STATUS.MST_ACTIVITY: the host's state machine is not idle - from the
/// first entry's START to its STOP.
bool host_on_wire() { return Host::Resource::host_active(); }

const char* host_dark() {
    if (const char* why = binding_dark()) {
        return why;
    }
    if (!Host::idle()) {
        return "the host's engine is not between tenures";
    }
    if constexpr (host_kept) {
        using S = Host::Resource;
        // finish() leaves the mask at zero and the engines' finish takes
        // both DMA request enables down (dw_apb_i2c/i2c.hpp); IC_DMA_CR has
        // no getter in the IP header, so it is read here (a getter is
        // proposed in the lane's report).
        if (S::interrupts() != 0u) {
            return "the host's interrupt mask is not at rest (zero between tenures)";
        }
        if (S::regs().IC_DMA_CR != 0u) {
            return "a DMA request enable of the host stands";
        }
        if (TxEngine::busy() || !RxEngine::idle()) {
            return "an engine's channel holds a block";
        }
        if (S::activity() || !S::tx_empty()) {
            return "the block reports activity or a command waiting";
        }
        if (!SdaPin::read() || !SclPin::read()) {
            return "a line reads low on its pad";
        }
    }
    return nullptr;
}

void print_host() {
    // The hits first, so the reads' own fetches land on the accesses' side
    // as hits; cleared after (the counters saturate at 32 bits).
    const uint32_t hits = Xip::hits();
    const uint32_t misses = Xip::accesses() - hits;
    Xip::reset_counters();
    print(serial, "; XIP misses ", misses, "; stretches inside start() ", stretches, " (start() held off ",
          held_off_max, " cycles at most); DMA faults ", TxEngine::faults(), "/", RxEngine::faults(), " (since boot)");
    stretches = 0;
    held_off_max = 0;
}

/// Every letter is registered through this: the XIP cache's two counters
/// cleared as the letter starts (they saturate, rp2040/flash.hpp's Xip), so
/// that a letter added later cannot forget, and the binding's letter end.
template <void (*letter)()>
void rp_letter() {
    Xip::reset_counters();
    letter();
    rp_letter_end();
}

/// The second set's peer proof: the shared body's (rubato_i2c.hpp's
/// peer_answers(), through the binding's bring-up - on the RP2350 the
/// partner's rail first), then the binding's letter end, so that a letter
/// the proof lets run finds the link as every letter does.
bool rp_peer() {
    const bool answered = peer_answers();
    rp_letter_end();
    return answered;
}

// =============================================================================
// s - (OUTSIDE z) start()'s fill measured, and the stretch by its arithmetic
// =============================================================================

/// Two byte times on the wire at `hz`, in core cycles: the address and the
/// first byte, what the block clocks after start()'s first push before it
/// needs the second entry - the shortest preemption that stretches.
constexpr uint32_t two_bytes(uint32_t hz) { return static_cast<uint32_t>(18ull * core_hz / hz); }

/// THE LONG SPIN of letter s's last run: a Pressure dispatch longer than a
/// whole write of sixteen at 1 MHz on the wire (the address and sixteen
/// bytes, 17 x 9 us = 153 us), so that every landing in start() after its
/// first push empties the FIFO before start() resumes: 160 us of cycles, at
/// the longest period (389 us), where the dispatch and its road still fit
/// a period.
constexpr uint16_t long_spin = static_cast<uint16_t>(160u * cycles_per_us);
static_assert(160u * cycles_per_us > 17u * 9u * cycles_per_us && 160u * cycles_per_us <= 0xFFFFu,
              "the long spin outlasts a 16-byte write at 1 MHz and fits a PassSpec");
static_assert(160u * cycles_per_us + 2000u < 389u * cycles_per_us, "the long spin and its road fit the period");
constexpr PassSpec long_spec{389, long_spin, nullptr};

struct FillOutcome {
    bool acted = false;
    bool exact = false;
    uint16_t bad = 0;
    uint32_t in_start = 0;
    uint32_t marked = 0;
    uint32_t stretched = 0;
    uint32_t held_max = 0;
    uint32_t worst = 0;
};

/// 400 writes of sixteen at `speed` under the pass `s`, against a serve
/// counted on them: the landings inside start(), those with the master
/// active, the stretches, the longest hold-off, every write's status and
/// the peer's tallies.
FillOutcome fill_run(const PassSpec& s, Speed speed) {
    constexpr uint16_t tenures = 400;
    FillOutcome o{};
    twilink::Params a{};
    a.count = static_cast<uint16_t>(tenures * fill_tx);
    a.ms = 6000;
    a.addr = twilink::dut_addr;
    o.acted = serve(a);
    uint16_t sum = 0;
    landed_in_start = 0;
    stretches = 0;
    held_off_max = 0;
    begin(s);
    for (uint16_t k = 0; o.acted && k < tenures; ++k) {
        for (uint8_t i = 0; i < fill_tx; ++i) {
            tx_buf[i] = static_cast<uint8_t>(k * 5u + i * 11u);
            sum = static_cast<uint16_t>(sum + tx_buf[i]);
        }
        if (arb_tenure(twilink::dut_addr, tx_buf, fill_tx, nullptr, 0, speed) != i2c_ok) {
            ++o.bad;
        }
        o.worst = Client::cycles > o.worst ? Client::cycles : o.worst;
    }
    o.in_start = landed_in_start;
    o.stretched = stretches;
    o.held_max = held_off_max;
    const PassStats st = pass_end(s);
    o.marked = st.marked;
    twilink::Report r{};
    const bool rep = o.acted && report(r);
    print_pass(s, st);
    print(serial, "  [", pass_label(s), "] at ", speed_hz(speed) / 1000u, " kHz: landed in start() ", o.in_start,
          ", with the master active ", o.marked, ", stretches ", o.stretched, "; start() held off ", o.held_max,
          " cycles at most (two byte times are ", two_bytes(speed_hz(speed)), "); the worst post to reply ",
          us_of(o.worst), " us; ", o.bad, " not i2c_ok", crlf);
    if (rep) {
        print_report(r);
    }
    o.exact = o.acted && o.bad == 0u && rep && r.count == a.count && r.sum == sum && r.addr_hits == tenures &&
              ran_to_count(r);
    judge_pressure(s, st);
    return o;
}

void ts_fill() {
    if (!need_peer()) {
        return;
    }
    // 1. start()'s own cycles, silent, for five shapes against a fixed
    // pattern served to a deadline.
    struct Cal {
        uint8_t tx;
        uint8_t rx;
        const char* what;
    };
    constexpr Cal cal[] = {
        {1, 0, "a write of 1: one entry"},
        {16, 0, "a write of 16: one fill"},
        {0, 0, "the probe: one read entry"},
        {0, 3, "a read of 3: one entry, then the engines launched inside start()"},
        {0, 16, "a read of 16: the same"},
    };
    constexpr uint8_t cal_n = static_cast<uint8_t>(std::size(cal));
    constexpr uint8_t reps = 32;
    twilink::Params a{};
    a.ms = 600;
    a.addr = twilink::dut_addr;
    a.seed = 0x5C;
    a.pattern = twilink::pattern_fixed;
    const bool acted = serve(a);
    const uint32_t t0 = Ruler::now();
    uint32_t avg[cal_n] = {};
    uint16_t bad = 0, mism = 0, sum = 0, given = 0, written = 0;
    for (uint8_t c = 0; acted && c < cal_n; ++c) {
        uint32_t total = 0;
        for (uint8_t k = 0; k < reps; ++k) {
            for (uint8_t i = 0; i < cal[c].tx; ++i) {
                tx_buf[i] = static_cast<uint8_t>(0x30u + i + k);
                sum = static_cast<uint16_t>(sum + tx_buf[i]);
            }
            for (uint8_t i = 0; i < cal[c].rx; ++i) {
                rx_buf[i] = 0xEE;
            }
            if (arb_tenure(twilink::dut_addr, tx_buf, cal[c].tx, rx_buf, cal[c].rx, speeds[1]) != i2c_ok) {
                ++bad;
            }
            for (uint8_t i = 0; i < cal[c].rx; ++i) {
                mism = static_cast<uint16_t>(mism + (rx_buf[i] != a.seed));
            }
            total += start_cycles;
            written = static_cast<uint16_t>(written + cal[c].tx);
            given = static_cast<uint16_t>(given + (cal[c].tx == 0u && cal[c].rx == 0u ? probe_bytes : cal[c].rx));
        }
        avg[c] = total / reps;
    }
    wait_past(t0, a.ms);
    twilink::Report r{};
    const bool rep = acted && report(r);
    print(serial, "  start()'s own cycles, silent, at ", speed_hz(speeds[1]) / 1000u, " kHz, ", reps, " each:", crlf);
    for (uint8_t c = 0; c < cal_n; ++c) {
        print(serial, "    ", cal[c].what, ": ", avg[c], crlf);
    }
    if (rep) {
        print_report(r);
    }
    bench.verdict("the calibration's tenures i2c_ok and byte-exact, the peer counting every byte written and given",
                  acted && bad == 0u && mism == 0u && rep && r.count == static_cast<uint16_t>(written + given) &&
                      r.sum == sum);
    // 2. The arithmetic. The fifteen pushes after the first are the part of
    // start() with the block already on the wire: the write of 16 less the
    // write of 1. Independent ticks would land there 400 x that / period
    // times in 400 writes.
    const uint32_t window = avg[1] > avg[0] ? avg[1] - avg[0] : 0u;
    const uint32_t period97 = 97u * cycles_per_us;
    print(serial, "  the fill after the first push: ", window, " cycles (", window / 15u,
          " a push); 400 writes at 97 us would land there about ", 400u * window / period97,
          " times with independent ticks; two byte times (the shortest preemption that stretches): ",
          two_bytes(400'000u), " cycles at 400 kHz, ", two_bytes(1'000'000u), " at 1 MHz", crlf);
    // 3. The three runs.
    const FillOutcome f400 = fill_run(passes[4], speeds[1]);
    bench.verdict(pass_label(passes[4]), "400 writes of 16 at 400 kHz: every one i2c_ok, the peer's tallies exact",
                  f400.exact);
    bench.verdict(pass_label(passes[4]), "at 400 kHz no landing stretched the tenure: every preemption of start() "
                                         "shorter than the two byte times the block clocks after its first entry",
                  f400.stretched == 0u && f400.held_max < two_bytes(400'000u));
    const FillOutcome f1m = fill_run(passes[4], speeds[2]);
    bench.verdict(pass_label(passes[4]), "400 writes of 16 at 1 MHz: every one i2c_ok, the peer's tallies exact, "
                                         "stretched or not",
                  f1m.exact);
    const FillOutcome flong = fill_run(long_spec, speeds[2]);
    bench.verdict(pass_label(long_spec), "400 writes of 16 at 1 MHz under a 160 us preemption: every one i2c_ok, "
                                         "the peer's tallies exact, stretched or not",
                  flong.exact);
    bench.verdict(pass_label(long_spec), "a stretch found only where a landing found the master active",
                  flong.stretched <= flong.marked && f1m.stretched <= f1m.marked);
}

// =============================================================================
// c, e - (the RP2040's) letters o and x with every pressure pass fed by core 1
// =============================================================================

/// The source the two letters' passes are labelled with.
constexpr const char* core1_source = "core 1's doorbell";

/// The shared letter o with Pressure fed through core 1's doorbell in every
/// pressure pass (the binding's pressure verbs read the flag): core 1
/// fetching its program from the flash shares the XIP cache start() runs
/// from. Every pressure pass's label names the source. Uncalled where the
/// binding has no core-1 pass.
[[maybe_unused]] void tc_core1_shapes() {
    pressure_core1 = true;
    pass_source = core1_source;
    to_shapes();
    pass_source = nullptr;
    pressure_core1 = false;
}

/// The shared letter x the same way.
[[maybe_unused]] void te_core1_fill() {
    pressure_core1 = true;
    pass_source = core1_source;
    tx_fill();
    pass_source = nullptr;
    pressure_core1 = false;
}
