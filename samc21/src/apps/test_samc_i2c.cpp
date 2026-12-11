// THE TWO KEYS (util/testbench.hpp, "A second set"): `z` runs letter a, the
// block alone, whatever image the far board runs; `y` runs the two-board
// letters, b to r with that board on `twi_peer`. Each letter of `y` proves
// its peer first - a ping on the command address, which twi_peer alone
// acknowledges with an ack frame (ensure_link()) - and fails on "no peer
// answered" without it.
//
// build: boards = c21j
// build: monitor_speed = 115200
//
// test_samc_i2c - the SERCOM in I2C mode (DS60001479M ch. 33) and, over
// it, util's bus vocabulary on the wire: util/i2c_bus.hpp is
// util/bus_master.hpp plus the four wire-level status codes, and it
// drives samc21/i2c.hpp's I2cHost with no knowledge of this silicon -
// including the codes themselves, which letters d and g produce ON THE
// WIRE (a real address NACK, a real data NACK, a real loss of the bus).
//
// THE BENCH: this board is the DUT on SERCOM3 - PA22 = PAD[0] = SDA,
// PA23 = PAD[1] = SCL, function C, both on table 6-7's I2C-capable
// list - against a second board running a `twi_peer` on the same
// open-drain node, with 1.5k pull-ups to +5 V and a dedicated GND. The
// wire format is twi_link.hpp, included BY RELATIVE PATH: one file is
// the single source of truth for every board that speaks it, whatever
// its architecture.
//
// I2C NEEDS NO DARK-LISTENER GYMNASTICS (the protocol header's own
// argument): the command channel is a CLIENT ADDRESS (0x6B), and a
// command is two tenures - a write carrying the frame, a read
// collecting the answer. Every letter below therefore drives the very
// engine under test to command its own instrument.
//
// A RATE IS TIMED ON THE PAD, NOT TRUSTED: letter f samples SCL itself
// through a tenure at each of the three speeds and judges the host's
// clock against the rate asked - never more than 2 % above it, within a
// quarter below (the pull-ups' rise) - since the peer's stretching hides
// a clock that runs fast. Every other letter runs at the standard rate f
// times.
//
// THE ENGINED HOST (letters p, q, r, s and w): the same SERCOM with a
// DmaTxEngine on channel 1, the two host types taking SERCOM3 in turn
// (switch_to(), the vectors following `mode`). p proves the engine named
// by the Request - a write from one byte on the engine, what it cannot
// carry on the pump, the refusal on the host with no engine, the NACKs, a
// transfer error; q re-runs c, d and o with every tenure naming
// I2cEngine::dma; r puts a timed I2cBus over the engined host and wedges a
// write in flight (the peer stretching 60 ms a byte): i2c_timeout, recover()
// abandoning the block once, the next engined write exact at the peer; s,
// not in `z`, writes for ten minutes beside the
// console moved onto its own transmit engine (channel 0), every console
// line numbered and carrying its CRC for the host to judge; w stages the
// release contract's worst case - the engined host gated with ENABLE set
// after a write, beside I2cHost::release() - and judges the same host's
// next init() and first engined write at the peer.
//
// Letters that need the peer say so and FAIL LOUDLY rather than
// hanging. Nothing here wears flash.

#include <stdint.h>

#include "samc21/clock.hpp"
#include "samc21/dmac.hpp"
#include "samc21/freqm.hpp"
#include "samc21/i2c.hpp"
#include "samc21/nvic.hpp"
#include "samc21/osc32kctrl.hpp"
#include "samc21/pin.hpp"
#include "samc21/platform.hpp"
#include "samc21/sercom.hpp"
#include "samc21/ticker.hpp"
#include "kernel/event_queue.hpp"
#include "kernel/fsm.hpp"
#include "kernel/tenuto.hpp"
#include "kernel/post.hpp"
#include "kernel/time.hpp"
#include "util/i2c_bus.hpp"
#include "util/power.hpp"
#include "util/crc.hpp"
#include "util/print.hpp"
#include "util/test_wait.hpp"
#include "util/testbench.hpp"

// THE PROTOCOL HEADER IS SHARED, NOT COPIED: pure encoding, not one
// register, and every architecture on this link compiles the same
// file.
#include "../../../avrxt/src/apps/twi_link.hpp"
#include "bench_sleep.hpp"

using SysClock = brio::Clock<brio::ClockSource::internal, 48'000'000>;
constexpr SysClock clock{};

namespace {

using namespace brio;
using twilink::Op;

using P = SamPlatform;
using Ticker = BasicTicker<1000>;

constexpr UartPads console_pads{
    .tx = SercomPad::pad0,
    .rx = SercomPad::pad1,
    .tx_pin = {'B', 30, PinFunction::d},
    .rx_pin = {'B', 31, PinFunction::d},
};
using Serial = Uart<5, console_pads>;
constexpr Serial serial;
TwoKeyTestBench<Serial, 'y'> bench;
/// Letter s's console: the same SERCOM and pads with its transmitter on
/// channel 0, so that the I2C write's channel runs beside a console's.
using SerialDma = Uart<5, console_pads, 64, 256, DmaTxEngine<0>>;
constexpr SerialDma serial_dma;

/// The SysTick ticker read as CPU cycles: the ruler of this suite's
/// waits and spans (util/test_wait.hpp).
struct Ruler {
    static uint32_t now() { return Ticker::cycles(); }
    static constexpr uint32_t hz() { return SysClock::hz; }
};

/// Every queued console byte off the wire, bounded (util/test_wait.hpp):
/// false on a wedged console.
bool console_drain() { return brio::console_drain<Ruler, Serial>(); }

/// The console drained before a timed window opens (its transmit
/// interrupt would land inside the span), or a failed verdict saying so
/// and false: the letter then skips the window.
bool drained_for_window() {
    if (console_drain()) {
        return true;
    }
    bench.verdict("the console drained before the timed window", false);
    return false;
}

/// A span of the ruler in microseconds, for the prints and the bounds
/// written in microseconds.
constexpr uint32_t us_of(uint32_t cycles) { return cycles / (SysClock::hz / 1'000'000u); }

// ---------------------------------------------------------------------------
// The bus: SERCOM3 on the desk's I2C node
// ---------------------------------------------------------------------------

constexpr I2cPads bus_pads{
    .sda_pin = {'A', 22, PinFunction::c},
    .scl_pin = {'A', 23, PinFunction::c},
};

/// THE CORE RUNS AT FULL SPEED, AND THAT IS A MEASURED DECISION.
/// The C21's I2C machinery samples the wire on GCLK_SERCOMx_CORE with
/// NO input filter, so the wire has to earn a fast core: in a bundled
/// cable the neighbours' ~100 ns crosstalk reads as false Start/Stop
/// at any core above 6 MHz (the SWD-driven ladder in samc21/i2c.md).
/// On a short, separate, pulled-up pair that wall is gone - a 48 MHz
/// core serves the whole suite clean at both ends, which pins the
/// limit as a WIRE fact and puts Fm+ within reach (letter f runs it on
/// the wire).
constexpr uint8_t core_gen = 0;
constexpr uint32_t core_hz = 0;   // generator 0 = the CPU clock, the default claim

using I2cHw = I2cHost<3, bus_pads, core_gen>;
using Raw = I2cm<3>;
using Client = I2cClient<3, bus_pads, core_gen>;

/// THE ENGINED HOST on the same SERCOM: the write half rides the DMA on
/// channel 1 when a Request names I2cEngine::dma (letters p, q and s). The
/// two host types take SERCOM3 in turn - `mode` says which one the vector
/// serves, and switching releases the other (the engined one gives its
/// channel back).
using I2cDma = I2cHost<3, bus_pads, core_gen, DmaTxEngine<1>>;
using DmaCh = DmaChannel<1>;

/// The bus's rise time: 1.5k to 5 V on a breadboard node, whose rise the
/// AVR128DA48's TCB meters measure at 166 ns (test_avr_twi letter b). It
/// is the wire's figure and not a margin: 33.6.2.4.1's formula SUBTRACTS
/// the rise from the period the divisor makes, so a budget longer than
/// the wire's rise runs SCL faster than asked - at 300 ns on this node,
/// 400 kHz ran at 1070 thousandths of its rate (letter f's pad reading,
/// docs/samc21/i2c.md).
constexpr uint32_t bus_rise_ns = 166;

// ---------------------------------------------------------------------------
// Engine completion glue - one vector, two consumers
// ---------------------------------------------------------------------------
// The bare letters spin on a volatile completion; the kernel letter's
// arbiter gets TransferDone instead. One handler serves both, switched
// by bus_ao_live.

volatile bool xfer_done = false;
volatile uint8_t xfer_status = i2c_ok;
volatile uint32_t isr_completions = 0;
// The three consumer switches below are written by main around the work
// and read in SERCOM3_Handler and DMAC_Handler: volatile, so the compiler
// cannot fold the `= true ... = false` pair across the work between them
// and send a completion to the wrong consumer.
volatile bool bus_ao_live = false;
volatile bool timed_ao_live = false;   ///< letter l's TIMED arbiter takes the completions
volatile bool timed_dma_live = false;  ///< letter r's TIMED arbiter over the engined host takes them

/// Which host owns SERCOM3: the pump-only I2cHw, or I2cDma - every helper
/// below (tenure(), engine_up(), host_start()) and the two vectors follow
/// it. Under `engined`, every tenure the helpers start names `link_engine`.
enum class Mode : uint8_t { pump, engined };
volatile Mode mode = Mode::pump;
I2cEngine link_engine = I2cEngine::interrupt;
/// The vectors' entries, for the letters that count them (p): SERCOM3's
/// and the DMAC's.
volatile uint32_t sercom3_entries = 0;
volatile uint32_t dmac_entries = 0;
/// Letter s's console on its transmit engine owns SERCOM5 and channel 0.
volatile bool soak_console = false;

// ---------------------------------------------------------------------------
// Synchronous tenures for the bare letters
// ---------------------------------------------------------------------------

/// One bus tenure, driven synchronously: start the engine, spin on the
/// ISR's completion under a deadline of our own. The ENGINE is always
/// asynchronous (design/i2c-bus.md) - this wrapper is the suite's.
bool engine_up();   // fwd: tenure()'s deadline path re-inits the engine

/// The live host's start(), status() and release(): one Request shape
/// (I2cHw's), carried over field by field to the engined host with the
/// engine `link_engine` names.
bool host_start(const I2cHw::Request& r) {
    if (mode == Mode::engined) {
        return I2cDma::start({.addr = r.addr,
                              .tx = r.tx,
                              .tx_len = r.tx_len,
                              .rx = r.rx,
                              .rx_len = r.rx_len,
                              .reply = r.reply,
                              .speed = r.speed,
                              .engine = link_engine});
    }
    return I2cHw::start(r);
}
uint8_t host_status() { return mode == Mode::engined ? I2cDma::status() : I2cHw::status(); }
void host_release() {
    if (mode == Mode::engined) {
        I2cDma::release();
    } else {
        I2cHw::release();
    }
}

/// The first failing tenure since diag_arm(), as it stood: the bus state and
/// the pads (and whether they were muxed) before the start, the start's own
/// answer, and - for one that never finished - STATUS and INTFLAG at the
/// deadline and whether the re-init after it came up. ensure_link() prints
/// it when no peer answered.
struct TenureDiag {
    bool armed = false;
    bool taken = false;
    uint8_t mode = 0;
    uint8_t busstate = 0xFF;
    uint8_t sda = 0xFF, scl = 0xFF;   ///< 2 = the pad not muxed to the SERCOM
    bool ended_in_start = false;
    uint8_t status = 0xFF;
    uint16_t st_reg = 0;
    uint8_t intflag = 0;
    bool reinit = false;
};
TenureDiag diag{};
void diag_arm() { diag = TenureDiag{.armed = true}; }

uint8_t pad_state(bool muxed, bool level) { return muxed ? (level ? 1u : 0u) : 2u; }

uint8_t tenure(const I2cHw::Request& r, uint16_t deadline_ms = 300) {
    xfer_done = false;
    TenureDiag d{};
    d.mode = static_cast<uint8_t>(mode);
    d.busstate = static_cast<uint8_t>(Raw::bus_state());
    d.sda = pad_state(Pin<bus_pads.sda_pin.port, bus_pads.sda_pin.pin>::has_function(),
                      Pin<bus_pads.sda_pin.port, bus_pads.sda_pin.pin>::read());
    d.scl = pad_state(Pin<bus_pads.scl_pin.port, bus_pads.scl_pin.pin>::has_function(),
                      Pin<bus_pads.scl_pin.port, bus_pads.scl_pin.pin>::read());
    if (host_start(r)) {
        d.ended_in_start = true;
        d.status = host_status();
        if (diag.armed && !diag.taken && d.status != i2c_ok) {
            diag = d;
            diag.armed = true;
            diag.taken = true;
        }
        return host_status();   // the degenerate synchronous failure
    }
    if (!brio::wait_until<Ruler>([] { return xfer_done; }, deadline_ms * 1000u)) {
        d.st_reg = Raw::status();
        d.intflag = Raw::flags();
        d.status = 0xEE;
        // The engine is MID-TENURE (a parked START against a busy
        // bus, usually): abandoning it without recovery would hand
        // every later letter a wedged engine. Release and re-init -
        // the deadline is the suite's own, so the cleanup is too.
        host_release();
        d.reinit = engine_up();
        if (diag.armed && !diag.taken) {
            diag = d;
            diag.armed = true;
            diag.taken = true;
        }
        return 0xEE;   // the suite's own "it did not finish" marker
    }
    if (diag.armed && !diag.taken && xfer_status != i2c_ok) {
        d.status = xfer_status;
        diag = d;
        diag.armed = true;
        diag.taken = true;
    }
    return xfer_status;
}

uint8_t txbuf[40];
uint8_t rxbuf[40];

uint8_t write_tenure(uint8_t addr, const uint8_t* p, uint8_t n,
                     I2cSpeed s = I2cSpeed::standard_100k, uint16_t ms = 300) {
    for (uint8_t i = 0; i < n; ++i) txbuf[i] = p[i];
    return tenure({.addr = addr,
                   .tx = lend<Lease::reply>(static_cast<const uint8_t*>(txbuf)),
                   .tx_len = n,
                   .rx = {},
                   .rx_len = 0,
                   .reply = {},
                   .speed = s},
                  ms);
}

uint8_t read_tenure(uint8_t addr, uint8_t n, I2cSpeed s = I2cSpeed::standard_100k,
                    uint16_t ms = 300) {
    for (uint8_t i = 0; i < n; ++i) rxbuf[i] = 0xEE;
    return tenure({.addr = addr,
                   .tx = {},
                   .tx_len = 0,
                   .rx = lend<Lease::reply>(static_cast<uint8_t*>(rxbuf)),
                   .rx_len = n,
                   .reply = {},
                   .speed = s},
                  ms);
}

// ---------------------------------------------------------------------------
// The command channel (twi_link over the engine under test)
// ---------------------------------------------------------------------------

uint8_t frame_buf[twilink::max_payload + 4];
twilink::Decoder dec;
bool link_quiet = false;


/// The command channel's last two tenures, as the host answered them: what a
/// peer that does not answer is read by (ensure_link()'s message). 0xEE is
/// tenure()'s own "did not finish".
uint8_t link_write_st = 0xFF;
uint8_t link_read_st = 0xFF;

bool send_frame(Op op, const uint8_t* p, uint8_t len) {
    uint8_t n = 0;
    twilink::write_frame(
        [&](uint8_t b) {
            if (n < sizeof frame_buf) frame_buf[n++] = b;
        },
        op, p, len);
    link_write_st = write_tenure(twilink::command_addr, frame_buf, n);
    return link_write_st == i2c_ok;
}

bool recv_frame(twilink::Frame& out) {
    dec.reset();
    link_read_st = read_tenure(twilink::command_addr, twilink::response_bytes);
    if (link_read_st != i2c_ok) {
        return false;
    }
    for (uint8_t i = 0; i < twilink::response_bytes; ++i) {
        if (dec.feed(rxbuf[i]) == twilink::Decoder::Result::frame) {
            out = dec.frame();
            return true;
        }
    }
    return false;
}

bool command_once(Op op, const uint8_t* p, uint8_t len) {
    if (!send_frame(op, p, len)) return false;
    brio::spin_us<Ruler>(2'000u);
    twilink::Frame f;
    if (!recv_frame(f)) return false;
    return f.op == Op::ack && f.len == 2 && f.data[0] == twilink::byte_of(op);
}

const uint8_t no_payload[1] = {0};

/// Three attempts with the peer's own recovery bound between them.
bool command(Op op, const uint8_t* p = no_payload, uint8_t len = 0) {
    for (uint8_t k = 0; k < 3; ++k) {
        if (command_once(op, p, len)) {
            brio::spin_us<Ruler>(twilink::arm_ms * 1000u);
            return true;
        }
        brio::spin_us<Ruler>(400'000u);
    }
    if (!link_quiet) {
        print(serial, "    LINK FAILURE op ", hex(twilink::byte_of(op)),
              ": the peer board must be running `twi_peer` (samc21's or "
              "avrxt's); check the two I2C wires and the pull-ups.",
              crlf);
    }
    return false;
}

bool peer_act(Op op, const twilink::Params& a) {
    uint8_t p[twilink::params_size];
    twilink::put_params(p, a);
    return command(op, p, twilink::params_size);
}

bool query(Op op, twilink::Frame& data) {
    if (!command(op)) return false;
    brio::spin_us<Ruler>(2'000u);
    return recv_frame(data);
}

bool peer_report(twilink::Report& r) {
    for (uint8_t k = 0; k < 4; ++k) {
        twilink::Frame f;
        if (query(Op::report, f) && f.op == Op::report_data &&
            f.len == twilink::report_size) {
            r = twilink::get_report(f.data);
            return true;
        }
        brio::spin_us<Ruler>(60'000u);
    }
    return false;
}

/// Every letter but `a` runs over the engine; bringing it up is cheap
/// (a reset and a configure), so each letter starts from a known state.
/// Generator 0 = the CPU clock, so the default core claim serves.
bool engine_up() {
    return mode == Mode::engined ? I2cDma::init(clock, bus_rise_ns) : I2cHw::init(clock, bus_rise_ns);
}

/// Hand SERCOM3 to the other host: the live one released (the engined one
/// gives channel 1 back), the vector switched, the new one brought up.
bool switch_to(Mode m) {
    host_release();
    mode = m;
    return engine_up();
}

/// The peer proof, which the bench runs before a two-board letter's body as
/// well as the letter's need_peer() inside it - so on a letter run by name
/// after a boot it is the first code to touch SERCOM3, and it brings the
/// host of the current `mode` up itself (engine_up(): a reset and a
/// configure, cheap, the same call every letter opens with), as the AVR
/// suite's link_up() does. A ping through a host nobody brought up meets a
/// disabled SERCOM and an empty speed table: start() refuses it.
bool ensure_link() {
    diag_arm();
    if (!engine_up()) {
        print(serial, "  the I2C host did not come up for the peer proof (SERCOM3)", crlf);
        return false;
    }
    link_quiet = true;
    for (uint8_t k = 0; k < 3; ++k) {
        if (command(Op::ping)) {
            link_quiet = false;
            return true;
        }
    }
    link_quiet = false;
    print(serial,
          "  THE PEER DID NOT ANSWER. The peer board must be running `twi_peer` "
          "(samc21's or avrxt's). Check the two I2C wires from PA22 (SDA) and "
          "PA23 (SCL) to its bus, the pull-ups and the GND.",
          crlf);
    // What the last attempt met, for the reader to tell a deaf peer (the
    // address NACKed, i2c_nack_addr) from a wire that breaks the host's tenure
    // (i2c_bus_error or i2c_arb_lost: a glitch or a second driver) or a bus
    // that never comes back (0xEE): the two tenures' answers, then the bus
    // state and the two pads as they stand.
    print(serial, "  the last ping: write ", hex(link_write_st), ", read ", hex(link_read_st),
          " (nack_addr ", hex(i2c_nack_addr), ", bus_error ", hex(i2c_bus_error), ", arb_lost ",
          hex(i2c_arb_lost), "); BUSSTATE ", static_cast<uint8_t>(Raw::bus_state()), ", SDA ",
          Pin<bus_pads.sda_pin.port, bus_pads.sda_pin.pin>::read() ? 1 : 0, ", SCL ",
          Pin<bus_pads.scl_pin.port, bus_pads.scl_pin.pin>::read() ? 1 : 0, crlf);
    if (diag.taken) {
        print(serial, "  its first failing tenure: mode ", diag.mode, ", BUSSTATE before ",
              diag.busstate, " (0 unknown, 1 idle, 2 owner, 3 busy), SDA ", diag.sda, " SCL ",
              diag.scl, " (2 = pad not muxed); ", diag.ended_in_start ? "ended in start(), " : "",
              "status ", hex(diag.status), ", STATUS ", hex(diag.st_reg), " INTFLAG ",
              hex(diag.intflag),
              diag.status == 0xEEu ? (diag.reinit ? ", re-init after it up" : ", re-init after it FAILED")
                                   : "", crlf);
    }
    return false;
}

/// The wire the peer proof names.
constexpr char peer_wire[] = "the I2C link (twi_peer's ping on the command address)";

/// Every two-board letter asks first, wherever it runs (by name, or under
/// the second key after the bench's own proof): the peer proof again, and
/// a peer that does not answer is a failing verdict - "no peer answered on
/// <wire>" (util/testbench.hpp's peer()) - never a skip.
bool need_peer() { return bench.peer(ensure_link, peer_wire, false); }

// ===========================================================================
// a - the block and its registers (WIRELESS)
// ===========================================================================

void ta_block() {
    Raw::bus_clock(true);
    bench.verdict("the core clock routes and the block resets",
                  Raw::core_clock(0) && Raw::reset());
    print(serial, "  after reset: CTRLA=", hex(Raw::ctrla()), " CTRLB=", hex(Raw::ctrlb()),
          " BAUD=", hex(Raw::baud_reg()), " BUSSTATE=",
          static_cast<uint8_t>(Raw::bus_state()), crlf);
    bench.verdict("a reset instance is disabled with the bus state UNKNOWN",
                  !Raw::enabled() && Raw::bus_state() == I2cBusState::unknown);

    constexpr I2cmConfig cfg = [] {
        I2cmConfig c{};
        c.pads = bus_pads;
        c.baud = *i2c_baud_for(48'000'000UL, 100'000UL, bus_rise_ns, false);
        c.sda_hold = I2cSdaHold::ns450;
        c.inactive_timeout = I2cInactiveTimeout::us205;
        return c;
    }();

    // ERRATUM 1.17.16, THE I2C-MODE LEG. In SPI mode SWRST works from
    // the disabled state where the sheet's matrix says it does nothing
    // (measured); this asks the same question of THIS mode.
    bench.verdict("configure() programs a host while the block is disabled",
                  Raw::configure(cfg));
    const uint32_t before = Raw::ctrla();
    Raw::regs().SERCOM_CTRLA = SERCOM_I2CM_CTRLA_SWRST_Msk;
    const bool sync_d = Raw::wait_sync(SERCOM_I2CM_SYNCBUSY_SWRST_Msk, 200000u);
    const uint32_t after_disabled = Raw::ctrla();
    print(serial, "  SWRST from DISABLED (I2C mode): ", hex(before), " -> ",
          hex(after_disabled), " (sync cleared=", sync_d, ")", crlf);
    // Printed, not judged: an erratum need not reproduce on a die, and the
    // enable-first discipline holds whichever way it goes.
    print(serial, "  erratum 1.17.16 in I2C mode: ",
          sync_d && after_disabled == 0u ? "not reproduced here" : "reproduced here", crlf);

    // The configuration in the silicon, and the enable protection.
    (void)Raw::configure(cfg);
    const uint32_t ca = Raw::ctrla();
    print(serial, "  host CTRLA=", hex(ca), " SDAHOLD=",
          (ca & SERCOM_I2CM_CTRLA_SDAHOLD_Msk) >> SERCOM_I2CM_CTRLA_SDAHOLD_Pos,
          " INACTOUT=",
          (ca & SERCOM_I2CM_CTRLA_INACTOUT_Msk) >> SERCOM_I2CM_CTRLA_INACTOUT_Pos,
          " BAUD reg=", hex(Raw::baud_reg()), crlf);
    bench.verdict("CTRLA carries the host mode, the SDA hold and the inactive "
                  "time-out asked for",
                  ((ca & SERCOM_I2CM_CTRLA_MODE_Msk) >> SERCOM_I2CM_CTRLA_MODE_Pos) ==
                          SERCOM_I2CM_CTRLA_MODE_I2C_MASTER_Val &&
                      ((ca & SERCOM_I2CM_CTRLA_SDAHOLD_Msk) >>
                       SERCOM_I2CM_CTRLA_SDAHOLD_Pos) ==
                          static_cast<uint32_t>(I2cSdaHold::ns450));

    (void)Raw::enable(true);
    const uint32_t live = Raw::ctrla();
    Raw::regs().SERCOM_CTRLA = live ^ SERCOM_I2CM_CTRLA_SDAHOLD_Msk;   // try to flip
    const bool protected_ok = (Raw::ctrla() & SERCOM_I2CM_CTRLA_SDAHOLD_Msk) ==
                              (live & SERCOM_I2CM_CTRLA_SDAHOLD_Msk);
    bench.verdict("CTRLA is ENABLE-PROTECTED: the store is discarded in silence "
                  "while the instance runs",
                  protected_ok);

    // The bus state machine. FIRST WITHOUT the inactive time-out: a
    // freshly enabled host must sit in UNKNOWN until software forces
    // IDLE (33.6.2.3's no-timeout case).
    I2cmConfig no_tout = cfg;
    no_tout.inactive_timeout = I2cInactiveTimeout::disabled;
    (void)Raw::configure(no_tout);
    (void)Raw::enable(true);
    const bool was_unknown = Raw::bus_state() == I2cBusState::unknown;
    const bool forced = Raw::force_idle();
    print(serial, "  no INACTOUT: BUSSTATE after enable=", was_unknown ? 0u : 9u,
          " then forced=", static_cast<uint8_t>(Raw::bus_state()), crlf);
    bench.verdict("with NO time-out a freshly enabled host is in UNKNOWN and "
                  "software forces IDLE (33.6.2.3)",
                  was_unknown && forced && Raw::bus_state() == I2cBusState::idle);
    // ... AND WITH IT: the state machine leaves UNKNOWN by itself -
    // measured as already-IDLE at the first read after enable, the
    // print above the fold having given the 205 us their time.
    // INACTOUT is the third exit of 33.6.2.3, and it makes
    // force_idle() a convenience rather than a necessity.
    (void)Raw::configure(cfg);
    (void)Raw::enable(true);
    brio::spin_us<Ruler>(2'000u);
    print(serial, "  with INACTOUT us205: BUSSTATE 2 ms after enable=",
          static_cast<uint8_t>(Raw::bus_state()), crlf);
    // OBSERVED, NOT JUDGED: whether the INACTOUT walks UNKNOWN -> IDLE
    // by itself came out BOTH WAYS on this bench (IDLE on one run,
    // still UNKNOWN on the next, same code) - the timer plainly needs
    // something the quiet bus does not always give it. The print above
    // is the record; force_idle() is the dependable exit and the one
    // the engine uses.
    (void)Raw::force_idle();

    // The refusals, at run time (their compile-time twins are the
    // negative TUs).
    I2cmConfig bad = cfg;
    bad.quick_command = true;
    bad.scl_stretch_after_ack = true;
    bench.verdict("quick command with SCLSM = 1 is refused (erratum 1.17.13)",
                  !Raw::configure(bad));
    I2cmConfig zero = cfg;
    zero.baud = I2cBaud{};
    bench.verdict("an all-zero BAUD is refused (the chapter's own note)",
                  !Raw::configure(zero));
    I2csConfig wide{};
    wide.pads = bus_pads;
    wide.address = 0x93;
    bench.verdict("an 8-bit client address is refused", !i2cs_config_valid(wide));

    Raw::release();
    bench.verdict("release() hands the block back", !Raw::enabled());
}

// ===========================================================================
// b - the command channel
// ===========================================================================

void tb_channel() {
    if (!engine_up()) {
        bench.verdict("the engine comes up", false);
        return;
    }
    const bool up = ensure_link();
    bench.verdict("the peer answers a ping over the two wires (each command is "
                  "TWO tenures of the engine under test)",
                  up);
    if (!up) return;

    twilink::Frame f;
    const bool got = query(Op::ident, f) && f.op == Op::ident_data &&
                     f.len == twilink::ident_size;
    if (got) {
        const auto id = twilink::get_ident(f.data);
        char label[9] = {};
        for (uint8_t i = 0; i < 8; ++i) label[i] = id.label[i];
        print(serial, "  peer: label '", label, "' xtal=", id.xtal,
              " sanity=", hex(id.sanity), " fw=", hex(id.version), crlf);
        bench.verdict("ident comes back and it IS twi_peer (the sanity byte)",
                      id.sanity == twilink::ident_sanity);
    } else {
        bench.verdict("ident comes back", false);
    }

    uint8_t good = 0;
    for (uint8_t i = 0; i < 10; ++i) {
        if (command(Op::ping)) ++good;
    }
    print(serial, "  ", good, " of 10 pings answered", crlf);
    bench.verdict("the channel is steady over ten command round trips", good == 10);
}

// ===========================================================================
// c - the tenure shapes
// ===========================================================================

void tc_shapes() {
    if (!engine_up()) {
        bench.verdict("the engine comes up", false);
        return;
    }
    if (!need_peer()) return;

    // THE SERVE ENDS BY COUNT, exactly: 8 written + 8 served + 4 + 4 of
    // the combined tenure. A count the letter does not reach leaves the
    // peer INSIDE its action - deaf to the report query - until the
    // deadline, which shows up as a chain of link failures.
    twilink::Params a{};
    a.count = 64;    // NEVER reached: ending BY COUNT would cut the
                     // combined tenure in half (measured - the serve
                     // died at its 24th byte WITH the read half still
                     // owed, and the repeated start met a command-mode
                     // client). The DEADLINE is the clean exit.
    a.ms = 250;
    a.addr = twilink::dut_addr;
    a.seed = 0x30;
    a.pattern = twilink::pattern_counting;
    if (!peer_act(Op::serve, a)) {
        bench.verdict("the peer accepted the serve command", false);
        return;
    }

    // A pure write; a pure read; then WRITE-THEN-READ in ONE tenure -
    // the repeated start, the register-access idiom the Request encodes.
    uint8_t w[8];
    for (uint8_t i = 0; i < 8; ++i) w[i] = static_cast<uint8_t>(0x11u * (i + 1u));
    const uint8_t ws = write_tenure(twilink::dut_addr, w, 8);
    const uint8_t rs = read_tenure(twilink::dut_addr, 8);
    uint8_t rmism = 0;
    for (uint8_t i = 0; i < 8; ++i) {
        if (rxbuf[i] != twilink::pattern_value(a.pattern, a.seed, i)) ++rmism;
    }
    for (uint8_t i = 0; i < 4; ++i) {
        txbuf[i] = static_cast<uint8_t>(0xA0u + i);
        rxbuf[i] = 0xEE;
    }
    const uint8_t cs = tenure({.addr = twilink::dut_addr,
                               .tx = lend<Lease::reply>(static_cast<const uint8_t*>(txbuf)),
                               .tx_len = 4,
                               .rx = lend<Lease::reply>(static_cast<uint8_t*>(rxbuf)),
                               .rx_len = 4,
                               .reply = {},
                               .speed = I2cSpeed::standard_100k});
    brio::spin_us<Ruler>(300'000u);   // past the serve's own deadline: the peer is back
    twilink::Report r{};
    const bool rep = peer_report(r);
    print(serial, "  write=", hex(ws), " read=", hex(rs), " mism=", rmism,
          " combined=", hex(cs), "; peer: count=", r.count,
          " addr_hits=", r.addr_hits, " first=", hex(r.first), " sum=", hex(r.sum),
          crlf);
    bench.verdict("a write tenure, a read tenure and the combined write-then-read "
                  "all complete i2c_ok",
                  ws == i2c_ok && rs == i2c_ok && cs == i2c_ok);
    bench.verdict("the read bytes are the peer's pattern, byte-exact", rmism == 0);
    bench.verdict("the peer accounts every byte of the three tenures (8 + 8 + 4 + "
                  "4 received plus served)",
                  rep && r.count == 24u);
    bench.verdict("and the COMBINED tenure hit its address machinery TWICE - the "
                  "repeated start, seen from the client side",
                  rep && r.addr_hits == 4u);
}

// ===========================================================================
// d - the vocabulary: NACKs as statuses
// ===========================================================================

void td_nacks() {
    if (!engine_up()) {
        bench.verdict("the engine comes up", false);
        return;
    }
    if (!need_peer()) return;

    // A DEAF peer: its client parked where nobody calls - the address
    // NACK, the probe result an address scanner reads.
    twilink::Params a{};
    a.count = 8;
    a.ms = 600;
    a.addr = twilink::dut_addr;
    a.flags = twilink::flag_deaf;
    if (!peer_act(Op::serve, a)) {
        bench.verdict("the peer accepted the deaf serve", false);
        return;
    }
    uint8_t w[4] = {1, 2, 3, 4};
    const uint8_t deaf = write_tenure(twilink::dut_addr, w, 4);
    // The EMPTY request is the address PROBE, and it meets the same
    // nobody-home.
    const uint8_t probe = tenure({.addr = twilink::dut_addr,
                                  .tx = {},
                                  .tx_len = 0,
                                  .rx = {},
                                  .rx_len = 0,
                                  .reply = {},
                                  .speed = I2cSpeed::standard_100k});
    brio::spin_us<Ruler>(700'000u);   // let the deaf action expire

    // A data NACK at a commanded byte: the peer ACKs its address, takes
    // nack_at - 1 bytes, and refuses the next.
    twilink::Params n{};
    n.count = 16;
    n.ms = 600;
    n.addr = twilink::dut_addr;
    n.nack_at = 3;
    if (!peer_act(Op::serve, n)) {
        bench.verdict("the peer accepted the nack-at serve", false);
        return;
    }
    uint8_t w6[6] = {0x10, 0x20, 0x30, 0x40, 0x50, 0x60};
    const uint8_t nack = write_tenure(twilink::dut_addr, w6, 6);
    brio::spin_us<Ruler>(30'000u);
    twilink::Report r{};
    const bool rep = peer_report(r);
    print(serial, "  deaf=", hex(deaf), " probe=", hex(probe),
          " data-nack=", hex(nack), " peer flags=", hex(r.flags),
          " count=", r.count, crlf);
    bench.verdict("an address nobody answers reports i2c_nack_addr - the "
                  "scanner's probe result, on a board that is otherwise alive",
                  deaf == i2c_nack_addr && probe == i2c_nack_addr);
    bench.verdict("a commanded NACK on the 3rd data byte reports i2c_nack_data - "
                  "the wire-level codes are REAL statuses on this architecture too",
                  nack == i2c_nack_data && rep &&
                      (r.flags & twilink::report_nacked) != 0u);

    // THE ADDRESSES NO REQUEST MAY NAME (util/i2c_bus.hpp): 0x7A, a 10-bit
    // prefix, and 0x00, the general call, each refused by start() itself -
    // true from start(), i2c_rejected, nothing armed. The peer sits at
    // dut_addr ANSWERING THE GENERAL CALL, so a byte of either on the wire
    // would be an address match on its count; the write to dut_addr after
    // them is its one match and its two bytes.
    twilink::Params g{};
    g.count = 64;
    g.ms = 250;
    g.addr = twilink::dut_addr;
    g.flags = twilink::flag_general_call;
    if (!peer_act(Op::serve, g)) {
        bench.verdict("the peer accepted the general-call serve", false);
        return;
    }
    for (uint8_t i = 0; i < 2u; ++i) txbuf[i] = static_cast<uint8_t>(0x5A + i);
    I2cHw::Request bad{.addr = 0x7A,
                       .tx = lend<Lease::reply>(static_cast<const uint8_t*>(txbuf)),
                       .tx_len = 2,
                       .rx = {},
                       .rx_len = 0,
                       .reply = {},
                       .speed = I2cSpeed::standard_100k};
    const bool sync_prefix = host_start(bad);
    const uint8_t st_prefix = host_status();
    bad.addr = 0x00;
    const bool sync_call = host_start(bad);
    const uint8_t st_call = host_status();
    const uint8_t own = write_tenure(twilink::dut_addr, txbuf, 2);
    brio::spin_us<Ruler>(300'000u);
    twilink::Report gr{};
    const bool grep = peer_report(gr);
    print(serial, "  0x7A: ", sync_prefix ? "refused at start()" : "STARTED", " ", hex(st_prefix),
          "; 0x00: ", sync_call ? "refused at start()" : "STARTED", " ", hex(st_call),
          "; then dut_addr ", hex(own), "; peer: addr_hits=", gr.addr_hits, " count=", gr.count,
          " last_addr=", hex(gr.last_addr), crlf);
    bench.verdict("0x7A and the general call answered i2c_rejected inside start(), nothing "
                  "on the wire: the peer, answering the general call, matched only the "
                  "write to its own address",
                  sync_prefix && st_prefix == i2c_rejected && sync_call &&
                      st_call == i2c_rejected && own == i2c_ok && grep &&
                      gr.addr_hits == 1u && gr.count == 2u &&
                      gr.last_addr == twilink::dut_addr);
}

// ===========================================================================
// e - commanded clock stretching
// ===========================================================================

void te_stretch() {
    if (!engine_up()) {
        bench.verdict("the engine comes up", false);
        return;
    }
    if (!need_peer()) return;

    twilink::Params a{};
    a.count = 128;   // never reached; the deadline ends the serve
    a.ms = 700;
    a.addr = twilink::dut_addr;
    if (!peer_act(Op::serve, a)) {
        bench.verdict("the peer accepted the baseline serve", false);
        return;
    }
    uint8_t w[8] = {1, 2, 3, 4, 5, 6, 7, 8};
    uint32_t t0 = Ticker::millis();
    bool base_ok = true;
    for (uint8_t k = 0; k < 8; ++k) {
        if (write_tenure(twilink::dut_addr, w, 8) != i2c_ok) base_ok = false;
    }
    const uint32_t base_ms = Ticker::millis() - t0;
    brio::spin_us<Ruler>(750'000u);

    // Stretched: 2 ms PER DATA BYTE, commanded.
    twilink::Params st{};
    st.count = 64;
    st.ms = 150;
    st.addr = twilink::dut_addr;
    st.hold_us = 2000;
    if (!peer_act(Op::serve, st)) {
        bench.verdict("the peer accepted the stretched serve", false);
        return;
    }
    t0 = Ticker::millis();
    const uint8_t s2 =
        write_tenure(twilink::dut_addr, w, 8, I2cSpeed::standard_100k, 900);
    const uint32_t stretched_ms = Ticker::millis() - t0;
    brio::spin_us<Ruler>(200'000u);
    twilink::Report r{};
    const bool rep = peer_report(r);
    print(serial, "  8 x 8 bytes unstretched: ", base_ms,
          " ms; ONE 8-byte tenure at 2 ms per byte: ", stretched_ms,
          " ms; peer count=", r.count, crlf);
    bench.verdict("the baseline tenures complete i2c_ok", base_ok);
    bench.verdict("a client stretching every data byte by 2 ms stretches the WALL "
                  "TIME the model predicts (>= 16 ms for 8 bytes) and the tenure "
                  "still completes i2c_ok - stretching is flow control, not noise",
                  s2 == i2c_ok && stretched_ms >= 16u && rep && r.count >= 8u);
}

// ===========================================================================
// f - the three speeds
// ===========================================================================

// THE SCL RATE ON THE WIRE. A tenure's wall cannot time the host's clock
// here: the peer is a POLLED client and stretches every byte by its own
// turnaround (docs/samc21/i2c.md, the cost table), which hides a clock
// that runs FAST under one that waits - and PA23 cannot be SERCOM3's pad
// and an EIC line at once, so no timer captures it. But the pad's input
// buffer stays on under the SERCOM function (I2cHost's pins are claimed
// with INEN), so PORT reads the line: a loop in SRAM samples SCL through
// one tenure and takes the SysTick count at every RISING edge, and the
// interval between two rises is one SCL period wherever neither end held
// the clock low. The host's own hold (its MB/SB, the pump's entry) and the
// client's stretch fall between bytes and before an acknowledge, and a
// rise the sampler misses joins two periods into one interval - every
// disturbance LENGTHENS an interval, none shortens one. So the shortest
// common interval is the host's unhindered period: the LOWER QUARTILE is
// one (at Fm+ the sampler catches only some of the rises and the doubled
// intervals can be the majority - the median then fell on them, in 4 of
// 15 runs), and the mean of the intervals within a quarter of it - the
// sampler's grain of some eight cycles averaged out over fifty and more -
// is the period, against 1 / the rate ASKED. An interrupt landing on the
// sampler stretches an interval out of the band and is dropped.

using SclPad = Pin<'A', 23>;
constexpr uint16_t scl_cap = 320;
/// SysTick's count at each rising edge of SCL (it counts DOWN, and a
/// tenure's interval between two rises is far under its 1 ms period).
uint16_t scl_at[scl_cap];

/// The sampler's bound in time: 300 ms, the bare letters' tenure deadline
/// (tenure()), checked only on the turns that saw no edge for 4096 counts.
constexpr uint32_t sample_ms = 300;

/// SysTick's count at every rising edge of SCL until the tenure's
/// completion edge, the cap or sample_ms. The edge's own path is one load
/// of the count and one store - the interval arithmetic waits for the end
/// - because at Fm+ a path longer than a period missed every other rise.
[[gnu::section(".fast_text"), gnu::noinline]] uint16_t sample_scl() {
    // PORT through the IOBUS, the core's single-cycle port (28.6.5): over
    // the APB bridge a read waits for the bridge and two PORT clocks of
    // on-demand synchronization (28.6.2.2). The IOBUS cannot wait for the
    // synchronizer, so the caller holds the pin's group in continuous
    // sampling (CTRL.SAMPLING, 28.8.10) around the tenure.
    volatile const uint32_t& in = PORT_IOBUS_REGS->GROUP[SclPad::port_letter - 'A'].PORT_IN;
    volatile const uint32_t& count = SysTick->VAL;
    const uint32_t mask = SclPad::mask;
    uint16_t n = 0;
    uint32_t prev = in & mask;
    const uint32_t t0 = Ticker::millis();
    for (;;) {
        uint32_t now = prev;
        uint32_t spin = 4096u;
        // Written out, four samples a count, four instructions a sample:
        // gcc rematerialized the mask inside the C loop on this core's
        // eight low registers.
        asm volatile(
            ".syntax unified\n"
            "1: ldr %[now], [%[in]]\n"
            "   ands %[now], %[mask]\n"
            "   cmp %[now], %[prev]\n"
            "   bne 2f\n"
            "   ldr %[now], [%[in]]\n"
            "   ands %[now], %[mask]\n"
            "   cmp %[now], %[prev]\n"
            "   bne 2f\n"
            "   ldr %[now], [%[in]]\n"
            "   ands %[now], %[mask]\n"
            "   cmp %[now], %[prev]\n"
            "   bne 2f\n"
            "   ldr %[now], [%[in]]\n"
            "   ands %[now], %[mask]\n"
            "   cmp %[now], %[prev]\n"
            "   bne 2f\n"
            "   subs %[spin], #1\n"
            "   bne 1b\n"
            "2:\n"
            : [now] "=&l"(now), [spin] "+l"(spin)
            : [in] "l"(&in), [mask] "l"(mask), [prev] "l"(prev)
            : "cc", "memory");
        if (spin == 0u) {
            if (xfer_done || Ticker::millis() - t0 >= sample_ms) {
                break;
            }
            continue;
        }
        prev = now;
        if (now != 0u) {
            scl_at[n] = static_cast<uint16_t>(count);
            if (++n == scl_cap) {
                break;
            }
        }
    }
    return n;
}

uint16_t scl_iv[scl_cap];

struct SclReading {
    uint8_t status;
    uint16_t edges;       ///< intervals recorded
    uint16_t used;        ///< within a quarter of the lower quartile
    uint32_t period_x16;  ///< their mean, in sixteenths of a core cycle
    uint32_t permille;    ///< the SCL rate in thousandths of the rate asked
};

/// One write tenure of `n` bytes at `speed`, SCL sampled through it.
SclReading sampled_write(const uint8_t* p, uint8_t n, I2cSpeed speed, uint32_t asked_hz) {
    SclReading r{};
    for (uint8_t i = 0; i < n; ++i) txbuf[i] = p[i];
    const I2cHw::Request q{.addr = twilink::dut_addr,
                           .tx = lend<Lease::reply>(static_cast<const uint8_t*>(txbuf)),
                           .tx_len = n,
                           .rx = {},
                           .rx_len = 0,
                           .reply = {},
                           .speed = speed};
    volatile uint32_t& sampling = SclPad::port().PORT_CTRL;
    const uint32_t was = sampling;
    sampling = was | SclPad::mask;   // continuous: the IOBUS reads IN unsynchronized
    xfer_done = false;
    if (I2cHw::start(q)) {
        sampling = was;
        r.status = I2cHw::status();
        return r;
    }
    const uint16_t rises = sample_scl();
    sampling = was;
    // The intervals, from the counts: SysTick counts down and wraps at
    // its reload, and every interval is under one period.
    const uint32_t period = SysTick->LOAD + 1u;
    r.edges = rises > 0u ? static_cast<uint16_t>(rises - 1u) : 0u;
    for (uint16_t i = 0; i < r.edges; ++i) {
        const uint32_t a = scl_at[i];
        const uint32_t b = scl_at[i + 1u];
        const uint32_t d = a >= b ? a - b : a + period - b;
        scl_iv[i] = static_cast<uint16_t>(d < 0xFFFFu ? d : 0xFFFFu);
    }
    r.status = brio::wait_until<Ruler>([] { return xfer_done; }, 300'000u) ? xfer_status : 0xEEu;
    if (r.edges == 0u) {
        return r;
    }
    // The lower quartile from a sorted copy (insertion sort: a few
    // hundred entries, once).
    static uint16_t sorted[scl_cap];
    for (uint16_t i = 0; i < r.edges; ++i) {
        uint16_t v = scl_iv[i];
        uint16_t j = i;
        while (j > 0u && sorted[j - 1u] > v) {
            sorted[j] = sorted[j - 1u];
            --j;
        }
        sorted[j] = v;
    }
    const uint32_t quartile = sorted[r.edges / 4u];
    uint32_t sum = 0;
    for (uint16_t i = 0; i < r.edges; ++i) {
        const uint32_t v = scl_iv[i];
        if (4u * v >= 3u * quartile && 4u * v <= 5u * quartile) {
            sum += v;
            ++r.used;
        }
    }
    if (r.used == 0u) {
        return r;
    }
    r.period_x16 = 16u * sum / r.used;
    // rate / asked = (hz / period) / asked
    r.permille = static_cast<uint32_t>(16'000ull * SysClock::hz / r.period_x16 / asked_hz);
    return r;
}

/// The bracket: never above the rate asked by more than 2 %, within a
/// quarter below it (the pull-ups' rise, which the divisor only budgets).
bool scl_ok(uint32_t permille) { return permille >= 750u && permille <= 1020u; }

void tf_speeds() {
    if (!engine_up()) {
        bench.verdict("the engine comes up", false);
        return;
    }
    if (!need_peer()) return;

    // ALL THREE SPEEDS NOW, Fm+ included: the clean pair gave the core
    // its 48 MHz back, and with it the megahertz divisor the bundle
    // had put out of reach. The Fm+ tenures below are this stratum's
    // first fast-mode-plus ON THE WIRE.
    static const I2cSpeed speeds[] = {I2cSpeed::standard_100k, I2cSpeed::fast_400k,
                                      I2cSpeed::fast_plus_1m};
    static const char* const names[] = {"100k", "400k", "1M"};
    static const uint32_t asked[] = {100'000UL, 400'000UL, 1'000'000UL};
    uint32_t took[3] = {};
    SclReading scl[3] = {};
    bool all_ok = true;
    for (uint8_t s = 0; s < 3; ++s) {
        twilink::Params a{};
        a.count = 900;   // never reached; the deadline ends the serve
        a.ms = 600;
        a.addr = twilink::dut_addr;
        if (!peer_act(Op::serve, a)) {
            all_ok = false;
            break;
        }
        uint8_t w[16];
        for (uint8_t i = 0; i < 16; ++i) w[i] = static_cast<uint8_t>(i * 7u);
        // The last speed's line off the wire before the wall time starts:
        // its transmit interrupts would land inside the timed tenures. A
        // drain that ran out fails its own verdict, and the ordering
        // verdict below does not rest on a few lost microseconds.
        (void)drained_for_window();
        const uint32_t t0 = Ticker::millis();
        for (uint8_t k = 0; k < 25; ++k) {
            if (write_tenure(twilink::dut_addr, w, 16, speeds[s], 400) != i2c_ok) {
                all_ok = false;
            }
        }
        took[s] = Ticker::millis() - t0;
        if (drained_for_window()) {
            scl[s] = sampled_write(w, 16, speeds[s], asked[s]);
        } else {
            scl[s].status = 0xEEu;   // not sampled: the verdict below fails on it
        }
        brio::spin_us<Ruler>(650'000u);
        print(serial, "  ", names[s], ": 25 tenures x 16 bytes in ", took[s],
              " ms (the divisor says SCL = ", I2cHw::scl_hz(speeds[s]) / 1000u,
              " kHz); on the pad: status ", scl[s].status, ", ", scl[s].used, " of ",
              scl[s].edges, " rise-to-rise intervals, the period ", scl[s].period_x16 / 16u, ".",
              (scl[s].period_x16 % 16u) * 10u / 16u, " cycles, SCL at ", scl[s].permille,
              " thousandths of the rate asked (BAUD ", I2cHw::baud_of(speeds[s]).baud,
              ", BAUDLOW ", I2cHw::baud_of(speeds[s]).baudlow, ")", crlf);
    }
    bench.verdict("all 75 tenures across the THREE speeds - fast-mode-plus "
                  "included, this stratum's first on the wire - complete i2c_ok: "
                  "the peer's polled client paces the bus by STRETCHING, never by "
                  "corruption",
                  all_ok);
    bench.verdict("and the wall time falls as the divisor shrinks: 100k > 400k > 1M",
                  took[0] > took[1] && took[1] > took[2]);
    bench.verdict("THE THREE SPEEDS RUN AT THE RATES ASKED: SCL on the pad, sampled through a "
                  "tenure, never above 100 kHz, 400 kHz and 1 MHz by more than 2 % and within "
                  "a quarter below each",
                  scl[0].status == i2c_ok && scl[1].status == i2c_ok &&
                      scl[2].status == i2c_ok && scl_ok(scl[0].permille) &&
                      scl_ok(scl[1].permille) && scl_ok(scl[2].permille));
    // THE REFUSED-NEVER-SLOWED RULE still has its proof: a core CLAIMED
    // at 6 MHz (a throwaway re-init - the claim drives the baud table,
    // and no tenure at another speed follows it) cannot make the
    // megahertz, so speed_ok says no and the request is rejected
    // WITHOUT TOUCHING THE WIRE - which is what makes the mismatched
    // claim safe to state at all.
    const bool low_up = I2cHw::init(clock, bus_rise_ns, 6'000'000UL);
    const bool low_refuses = !I2cHw::speed_ok(I2cSpeed::fast_plus_1m) &&
                             write_tenure(twilink::dut_addr, txbuf, 2,
                                          I2cSpeed::fast_plus_1m) == i2c_rejected;
    (void)engine_up();
    bench.verdict("on a core that CANNOT make the megahertz (a claimed 6 MHz) the "
                  "speed is UNREACHABLE and a request naming it is i2c_rejected "
                  "without moving a byte - refused, never run slow in silence",
                  low_up && low_refuses);
}

// ===========================================================================
// g - the held wire: a real loss, reported as a status
// ===========================================================================

void tg_arbitration() {
    if (!engine_up()) {
        bench.verdict("the engine comes up", false);
        return;
    }
    if (!need_peer()) return;

    // The peer pins SDA low for its action's deadline, 100 ms (no
    // twi_peer reads hold_sda's aux16 bound). A falling SDA under a high
    // SCL IS a Start, so the bus reads BUSY - and an ADDR written into it
    // would PARK IN HARDWARE until the wire frees, the held START, which is
    // why start() reads BUSSTATE first and answers the request i2c_bus_busy
    // inside the call (util/i2c_bus.hpp). THE WITNESS IS THE CLOCK: the bus
    // monitor must not leave BUSY while the hold stands, and no completion
    // may come. The hold starts once the peer has served the ack and
    // lasts at least 100 ms of its clock (a peer looks at its deadline
    // coarsely, which only lengthens it); the window below opens some
    // 8 ms after the ack reached this end (command()'s arm_ms and the 5 ms
    // below), so the hold stands for its first 92 ms less OSC48M's 0.6 %
    // against the peer's clock: the park is judged over the first
    // park_ms. The 300 ms window runs on past the release, and what the
    // parked START does then is printed, not judged.
    constexpr uint32_t park_ms = 85;
    twilink::Params h{};
    h.ms = 100;
    h.aux16 = 0;
    h.aux8 = 0;        // released by the hold's own clock, not by SCL edges
    if (!peer_act(Op::hold_sda, h)) {
        bench.verdict("the peer accepted the hold_sda command", false);
        return;
    }
    brio::spin_us<Ruler>((twilink::arm_ms + 2u) * 1000u);   // the hold is on
    // The tenure is driven RAW here so the window can be WATCHED: the
    // bus state and the flags sampled the whole way, one record per
    // distinct state.
    uint8_t w[2] = {0xFF, 0xFF};
    for (uint8_t i = 0; i < 2; ++i) txbuf[i] = w[i];
    xfer_done = false;
    const bool refused = I2cHw::start({.addr = twilink::dut_addr,
                        .tx = lend<Lease::reply>(static_cast<const uint8_t*>(txbuf)),
                        .tx_len = 2,
                        .rx = {},
                        .rx_len = 0,
                        .reply = {},
                        .speed = I2cSpeed::standard_100k});
    const uint32_t t0 = Ticker::millis();
    uint8_t states[6];
    uint32_t stamps[6];
    uint8_t sn = 0;
    uint8_t last_state = 0xFF;
    uint32_t done_at = 0;
    while (Ticker::millis() - t0 < 300u) {
        const uint8_t bs = static_cast<uint8_t>(Raw::bus_state());
        if (bs != last_state && sn < 6) {
            states[sn] = bs;
            stamps[sn] = Ticker::millis() - t0;
            ++sn;
            last_state = bs;
        }
        if (xfer_done && done_at == 0u) {
            done_at = Ticker::millis() - t0;
        }
    }
    const uint8_t st = refused ? I2cHw::status() : (xfer_done ? xfer_status : 0xEE);
    print(serial, "  tenure into the held wire (hold 100 ms): ", refused ? "answered in start() " : "on the wire ",
          "status=", hex(st), " done at ", done_at, " ms; BUSSTATE timeline:");
    for (uint8_t i = 0; i < sn; ++i) {
        print(serial, " ", states[i], "@", stamps[i]);
    }
    print(serial, crlf);
    if (!refused && !xfer_done) {
        I2cHw::release();
        (void)engine_up();
    }
    // THE CLAIM: the request is answered i2c_bus_busy inside start(), and
    // while the wire is held the bus reads BUSY and not one byte moves - BUSY
    // from the first sample, no other state and no completion before park_ms.
    // What the monitor does at the release is the timeline's, printed.
    const bool moved_early = sn >= 2u && stamps[1] < park_ms;
    const bool ended_early = xfer_done && done_at < park_ms;
    bench.verdict("a tenure into a held-low wire is answered i2c_bus_busy inside start(): the bus reads BUSY "
                  "and nothing completes while the hold stands (the timeline above is the record)",
                  refused && st == i2c_bus_busy && sn >= 1u && states[0] == 3u && !moved_early && !xfer_done &&
                      !ended_early);
    brio::spin_us<Ruler>(420'000u);   // the peer's own deadline restores its command client
    bench.verdict("and the bus recovers: the next command round trip is clean",
                  command(Op::ping));
}

// ===========================================================================
// h - THE CLIENT ROLE: the peer's host writes to this board
// ===========================================================================

void th_client() {
    if (!engine_up()) {
        bench.verdict("the engine comes up", false);
        return;
    }
    if (!need_peer()) return;

    // The peer's arb action, spent for its HOST half alone: it waits
    // for the bus to go Busy, then a LEAD-IN (aux16), then writes
    // `count` pattern bytes to `target`. The lead-in is this board's
    // window to flip from host to client - 20 ms against a re-init
    // that costs microseconds.
    twilink::Params a{};
    a.count = 10;
    a.ms = 2000;
    a.addr = twilink::low_addr;     // its client parks out of the way
    a.target = twilink::dut_addr;   // its HOST writes to US
    a.seed = 0x60;
    a.pattern = twilink::pattern_counting;
    a.aux16 = 20000;                // 20 ms of lead after the bus goes Busy
    a.flags = twilink::flag_host;
    if (!peer_act(Op::arb, a)) {
        bench.verdict("the peer accepted the arb (host half) command", false);
        return;
    }

    // Make the bus Busy so the peer arms: one tiny tenure to an address
    // NOBODY holds (an address NACK - content-free traffic). Not the
    // peer's own low_addr: a peer whose client stays live through `arb`
    // (the avrxt peer, a combined TWI) matches it and STRETCHES the
    // dummy through its whole lead-in, its held START then firing on the
    // dummy's own STOP - before this board has become a client.
    uint8_t dummy[1] = {0};
    const uint8_t dummy_st = write_tenure(twilink::deaf_addr, dummy, 1);

    // NOW FLIP, inside the 20 ms lead: engine down, client up.
    I2cHw::release();
    const bool client_up = Client::init(clock, {.address_mode = I2cAddressMode::mask,
                                                .address = twilink::dut_addr});
    // Serve the burst by POLLING - no interrupt: the vector's glue
    // belongs to the host engine, and a client's protocol is the
    // application's (this loop is that application).
    uint16_t got = 0;
    uint8_t first = 0xEE;
    uint8_t mism = 0;
    bool amatch_seen = false;
    bool was_write = false;
    bool stop_seen = false;
    uint8_t flags_seen = 0;     // every INTFLAG bit that EVER rose in the window
    uint16_t status_seen = 0;   // and every STATUS bit
    const uint32_t t0 = Ticker::millis();
    while (Ticker::millis() - t0 < 1500u && !stop_seen) {
        flags_seen |= Client::flags();
        status_seen |= Client::raw_status();
        if (Client::addressed()) {
            amatch_seen = true;
            was_write = !Client::host_reads();
            Client::answer_address(true);   // 1.17.11's sweep lives in here
        } else if (Client::data_ready()) {
            const uint8_t v = Client::take(true);
            if (got == 0u) first = v;
            if (v != twilink::pattern_value(a.pattern, a.seed, got)) ++mism;
            ++got;
        } else if (Client::stop_seen()) {
            Client::clear_stop();
            if (got != 0u) stop_seen = true;
        }
    }
    const uint32_t client_ctrla = I2cs<3>::ctrla();
    const uint32_t client_addr = I2cs<3>::addr_reg();
    const bool sda_muxed = Pin<'A', 22>::has_function();
    const bool scl_muxed = Pin<'A', 23>::has_function();
    Client::release();

    brio::spin_us<Ruler>(50'000u);
    const bool engine_back = engine_up();
    twilink::Report r{};
    const bool rep = peer_report(r);
    print(serial, "  client: amatch=", amatch_seen, " write=", was_write,
          " got=", got, " first=", hex(first), " mism=", mism, " stop=", stop_seen,
          "; peer flags=", hex(r.flags), crlf);
    print(serial, "  client forensics: INTFLAG bits seen=", hex(flags_seen),
          " STATUS bits seen=", hex(status_seen), " CTRLA=", hex(client_ctrla),
          " ADDR=", hex(client_addr), crlf);
    print(serial, "  choreography: dummy=", hex(dummy_st), "; peer action took ",
          r.ms, " ms, its MSTATUS=", hex(r.mstatus), " its client's addr_hits=",
          r.addr_hits, "; pads muxed sda=", sda_muxed, " scl=", scl_muxed, crlf);
    bench.verdict("this board came up as an I2C CLIENT and back",
                  client_up && engine_back);
    bench.verdict("the dummy that arms the peer is an address NACK (nobody holds "
                  "deaf_addr), so nothing stretched it",
                  dummy_st == i2c_nack_addr);
    bench.verdict("the foreign host's burst arrived byte-exact through the client "
                  "(AMATCH, direction, data, Stop) and the peer's host saw it "
                  "acknowledged",
                  amatch_seen && was_write && stop_seen && got == a.count && mism == 0u &&
                      rep && (r.flags & twilink::report_host_ok) != 0u);
}

// ===========================================================================
// i - the stuck bus and unstick()
// ===========================================================================

void ti_unstick() {
    if (!engine_up()) {
        bench.verdict("the engine comes up", false);
        return;
    }
    if (!need_peer()) return;

    // A healthy wire first: unstick() must report "never stuck".
    const uint8_t clean = I2cHw::unstick();
    bench.verdict("unstick() on a healthy wire reports 0 pulses (nothing was "
                  "stuck)",
                  clean == 0u);

    // The peer holds SDA low and releases it AT THE 4TH SCL FALLING
    // EDGE - edges only unstick()'s own pulses can produce.
    twilink::Params h{};
    h.ms = 900;        // the deadline, should no edge come (no twi_peer reads aux16)
    h.aux8 = 4;        // released by the 4th falling edge
    if (!peer_act(Op::hold_sda, h)) {
        bench.verdict("the peer accepted the hold_sda command", false);
        return;
    }
    brio::spin_us<Ruler>((twilink::arm_ms + 2u) * 1000u);
    // THE WIRE BEFORE THE START (util/i2c_bus.hpp): the peer's SDA fall under a
    // high SCL is a START to the bus monitor, BUSSTATE BUSY, and a request into
    // it is answered i2c_bus_busy inside start() - or, where the inactive-bus
    // time-out the host arms (205 us) has already put the state back to IDLE
    // under the hold, i2c_line_held; which state stood is printed and the answer
    // judged against it. After recover()'s forced IDLE
    // over the line still held, the next is answered i2c_line_held inside
    // start(). Neither writes ADDR, so no SCL fall of theirs reaches the peer:
    // the falls it releases on stay unstick()'s alone, the verdict below.
    static const uint8_t one[1] = {0x55};
    const I2cHw::Request into{.addr = twilink::command_addr,
                              .tx = lend<Lease::reply>(one),
                              .tx_len = 1,
                              .rx = {},
                              .rx_len = 0,
                              .reply = {}};
    const bool held_low = !Pin<'A', 22>::read();
    const I2cBusState held_state = I2cm<3>::bus_state();
    const bool busy_sync = I2cHw::start(into);
    const uint8_t busy_st = I2cHw::status();
    const bool rec = I2cHw::recover();
    const I2cBusState rec_state = I2cm<3>::bus_state();
    const bool held_sync = I2cHw::start(into);
    const uint8_t held_st = I2cHw::status();
    print(serial, "  a request into the held SDA (BUSSTATE ", static_cast<uint8_t>(held_state), "): ",
          busy_sync ? "answered in start() " : "ON THE WIRE ", busy_st, " (i2c_bus_busy ", i2c_bus_busy,
          "); after recover() (BUSSTATE ", static_cast<uint8_t>(rec_state), ") another: ",
          held_sync ? "answered in start() " : "ON THE WIRE ", held_st, " (i2c_line_held ", i2c_line_held, ")",
          crlf);
    bench.verdict("a request into the held SDA is answered inside start(): i2c_bus_busy with BUSSTATE BUSY, "
                  "i2c_line_held with it IDLE",
                  held_low && busy_sync &&
                      (held_state == I2cBusState::busy ? busy_st == i2c_bus_busy
                                                       : held_state == I2cBusState::idle && busy_st == i2c_line_held));
    bench.verdict("after recover()'s forced IDLE over the line still held, the next is answered i2c_line_held "
                  "inside start()",
                  rec && rec_state == I2cBusState::idle && held_sync && held_st == i2c_line_held);
    const uint8_t pulses = I2cHw::unstick();
    brio::spin_us<Ruler>(80'000u);
    print(serial, "  unstick against a client releasing on the 4th falling edge: ",
          pulses, " pulses", crlf);
    bench.verdict("unstick() clocks the stuck client free and counts the edge it "
                  "released on - the WIRE fix, beside the peripheral's own "
                  "recovery",
                  pulses >= 4u && pulses <= 5u);
    bench.verdict("and the bus is whole again: a command round trip is clean",
                  command(Op::ping));

    // A HELD CLOCK: the peer serves a write stretching SCL 40 ms after each
    // data byte, and unstick() is asked inside the first stretch, 10 ms in -
    // SCL held low by the peer, SDA wherever the byte left it. unstick()
    // reads the clock first, and a held one is no pulse's to move: it must
    // answer i2c_unstick_clock_held. The tenure is put away after it (recover())
    // and the peer's two stretches, 80 ms, waited out with 70 ms more.
    twilink::Params st{};
    st.count = 64;
    st.ms = 400;
    st.addr = twilink::dut_addr;
    st.hold_us = 40000;
    if (!peer_act(Op::serve, st)) {
        bench.verdict("the peer accepted the stretched serve", false);
        return;
    }
    for (uint8_t i = 0; i < 2u; ++i) txbuf[i] = static_cast<uint8_t>(0x21u + i);
    xfer_done = false;
    const bool engaged = !I2cHw::start({.addr = twilink::dut_addr,
                                        .tx = lend<Lease::reply>(static_cast<const uint8_t*>(txbuf)),
                                        .tx_len = 2,
                                        .rx = {},
                                        .rx_len = 0,
                                        .reply = {},
                                        .speed = I2cSpeed::standard_100k});
    brio::spin_us<Ruler>(10'000u);
    const bool scl_held = !SclPad::read();
    const uint8_t answer = I2cHw::unstick();
    (void)I2cHw::recover();
    brio::spin_us<Ruler>(150'000u);
    print(serial, "  unstick() inside the peer's 40 ms stretch: SCL read ", scl_held ? 0 : 1,
          ", the answer ", answer, crlf);
    bench.verdict("the stage: the write on the wire and SCL held low by the peer's stretch",
                  engaged && scl_held);
    bench.verdict("UNSTICK() DOES NOT CALL A HELD CLOCK HEALTHY: it answers i2c_unstick_clock_held",
                  answer == i2c_unstick_clock_held);
    bench.verdict("and once the stretch is over the bus is whole: a command round trip is clean",
                  command(Op::ping));
}


// ===========================================================================
// j - THE SMBUS TIME-OUTS: a hung bus becomes a STATUS, on a real meter
// ===========================================================================

/// The generator the SLOW channel borrows for this letter.
constexpr uint8_t slow_gen = 4;

/// Move the shared SLOW channel to a generator, WITH the wait the
/// fire-and-forget disconnect() does not give: PCHCTRL.CHEN is
/// write-synchronized (16.6.3.3), and a connect() issued while the
/// clear is still crossing is discarded (measured), which leaves the
/// channel DISCONNECTED and no time-out counting at any meter rate.
bool move_slow(uint8_t generator) {
    GclkChannel::disconnect(Sercom<3>::gclk_slow_id());
    // The clear crosses into the generator the channel was on - a few of
    // its cycles, 92 us at most for four cycles of a 32 kHz one: 1 ms.
    const bool clear = brio::wait_until<Ruler>(
        [] { return !GclkChannel::connected(Sercom<3>::gclk_slow_id()); }, 1'000u);
    return clear && GclkChannel::connect(Sercom<3>::gclk_slow_id(), generator);
}

/// The engine's own configuration plus the time-out enables, written
/// through the proper configure() while disabled. The SPEED stays the
/// engine's cached standard_100k, so its apply() will not rewrite
/// CTRLA underneath these bits on same-speed tenures.
bool timeouts_on(bool low, bool sext, bool mext = false) {
    // The engine's own configuration, the enables added: the engine
    // keeps relying on what it set (smart mode, the INACTOUT escape).
    I2cmConfig c = I2cHw::configuration(I2cSpeed::standard_100k);
    c.scl_low_timeout = low;
    c.client_extend_timeout = sext;
    c.host_extend_timeout = mext;
    if (!Raw::configure(c) || !Raw::enable(true)) return false;
    return Raw::force_idle();
}

/// One tenure with the STATUS register sampled LIVE while it runs: the
/// engine's finish() sweeps the W1C bits, so which time-out fired can
/// only be seen before the completion - a live sample of the flags
/// rather than of the bus state.
struct TimedTenure {
    uint8_t status = 0xEE;
    uint32_t ms = 0;
    uint16_t status_seen = 0;   ///< every STATUS bit that rose in the window
};

TimedTenure timed_write(uint8_t addr, uint8_t n, uint16_t deadline_ms) {
    TimedTenure t{};
    for (uint8_t i = 0; i < n; ++i) txbuf[i] = static_cast<uint8_t>(0x21u + i);
    xfer_done = false;
    const uint32_t t0 = Ticker::millis();
    if (I2cHw::start({.addr = addr,
                      .tx = lend<Lease::reply>(static_cast<const uint8_t*>(txbuf)),
                      .tx_len = n,
                      .rx = {},
                      .rx_len = 0,
                      .reply = {},
                      .speed = I2cSpeed::standard_100k})) {
        t.status = I2cHw::status();
        return t;
    }
    while (!xfer_done && Ticker::millis() - t0 < deadline_ms) {
        t.status_seen = static_cast<uint16_t>(t.status_seen | Raw::status());
    }
    t.ms = Ticker::millis() - t0;
    if (xfer_done) {
        t.status = xfer_status;
    } else {
        I2cHw::release();
        (void)engine_up();
    }
    return t;
}

void tj_timeouts() {
    if (!engine_up()) {
        bench.verdict("the engine comes up", false);
        return;
    }
    if (!need_peer()) return;

    // THE METER: OSC32K with its factory trim (the 21.5.9 coupling -
    // untrimmed this RC is 44% fast) on a generator of its own, and
    // the SHARED SLOW channel moved onto it. An internal root is
    // enough: the spec windows are watchdog-coarse (25..35 ms) and
    // +6 per mille of trimmed RC is noise against them.
    const uint8_t trim = Osc32k::factory_calib();
    const bool meter_up =
        Osc32k::init({.calib = trim}) &&
        Gclk<slow_gen>::configure(GclkConfig{.source = GclkSource::osc32k}) &&
        Gclk<slow_gen>::enable(true);
    const bool routed = move_slow(slow_gen);
    // THE METER WEIGHED, not assumed: FREQM with generator 0 as the
    // measurand and the new 32 kHz generator as the REFERENCE - 32
    // reference periods of a dead reference never complete, and a live
    // one prices itself through the known 48 MHz.
    uint32_t slow_hz = 0;
    {
        const bool fq = Freqm::init({.measured_generator = 0,
                                     .reference_generator = slow_gen,
                                     .refnum = 32});
        if (fq) {
            const auto v = Freqm::measure();
            if (v && *v != 0u) {
                slow_hz = static_cast<uint32_t>(
                    (32ULL * 48'000'000ULL) / *v);
            }
        }
        Freqm::release();
    }
    print(serial, "  OSC32K up with factory trim ", trim,
          ", GCLK_SERCOM_SLOW moved to generator ", slow_gen,
          "; the meter weighs ", slow_hz, " Hz on FREQM", crlf);
    bench.verdict("the 32.768 kHz meter comes up (OSC32K, factory-trimmed) and "
                  "the shared SLOW channel routes to it",
                  meter_up && routed);

    // CONTROL: the same 40 ms stretch with the time-outs OFF completes
    // i2c_ok at the stretch's own pace - patience is the default.
    twilink::Params a{};
    a.count = 64;
    a.ms = 700;
    a.addr = twilink::dut_addr;
    a.hold_us = 40000;
    if (!peer_act(Op::serve, a)) {
        bench.verdict("the peer accepted the stretched serve", false);
        return;
    }
    const TimedTenure base = timed_write(twilink::dut_addr, 2, 900);
    brio::spin_us<Ruler>(750'000u);
    print(serial, "  time-outs OFF: 2 bytes at 40 ms/byte -> status=", hex(base.status),
          " in ", base.ms, " ms", crlf);
    bench.verdict("with the time-outs off a 40 ms-per-byte client is TOLERATED: "
                  "the tenure completes i2c_ok at the stretch's own pace",
                  base.status == i2c_ok && base.ms >= 40u);

    // THE CHAPTER'S READING, MEASURED. 33.6.3.1: enable LOWTOUT and
    // SEXTTOUT and a client that holds the bus becomes a status. Both
    // enables go in - on the ENGINE'S OWN configuration
    // (I2cHw::configuration()), which keeps smart mode, and configure()
    // disarms every interrupt, which the engine arms again with each
    // phase - and the same 40 ms-per-byte client serves again: the
    // tenure ends inside the 25..35 ms window with i2c_bus_error, the
    // client still holding SCL. THE TIME-OUTS SEE A CLIENT'S HOLD of
    // SCL; the engine's finish() sweeps the W1C bits, so which of the
    // two fired is not in the live sample (an earlier version of this
    // letter reconfigured the resource behind an engine that kept none
    // of its interrupts, timed out, re-initialized it WITHOUT the
    // time-outs and then measured a client's hold on a host that had
    // none armed).
    bench.verdict("LOWTOUTEN and SEXTTOEN both go in through configure()",
                  timeouts_on(true, true));
    if (!peer_act(Op::serve, a)) {
        bench.verdict("the peer accepted the second stretched serve", false);
        return;
    }
    const TimedTenure held = timed_write(twilink::dut_addr, 2, 900);
    brio::spin_us<Ruler>(750'000u);
    print(serial, "  both time-outs armed, client stretching 40 ms/byte: status=",
          hex(held.status), " in ", held.ms, " ms, STATUS bits seen live=",
          hex(held.status_seen), crlf);
    bench.verdict("A CLIENT HOLDING SCL TRIPS THEM: under both enables a 40 ms "
                  "client stretch ends the tenure inside the 25..35 ms window as "
                  "i2c_bus_error - the SMBus time-outs bound a client's hold of the "
                  "clock, as 33.6.3.1 reads",
                  held.status == i2c_bus_error && held.ms >= 25u && held.ms <= 36u);

    // WHAT THEY DO POLICE, measured: the host's OWN hold. MB left
    // unserviced (the NVIC line down) is the host stretching for
    // software that never comes - the watchdog case - and LOWTOUT
    // fires inside its 25..35 ms window, with the chapter's exact
    // signature: STATUS.LOWTOUT + BUSERR, INTFLAG.ERROR beside the
    // still-standing MB. THE COUNTER ARMS AT configure(): a fresh
    // timeouts_on() (disable, write CTRLA, enable, force_idle) is what
    // starts it - leaning on the enables a completed tenure left in
    // CTRLA does NOT (measured: the counter never fires without the
    // re-arm, the letter's own first failure).
    (void)timeouts_on(true, false);
    Nvic::disable(I2cHw::Resource::irq());
    uint16_t seen = 0;
    (void)I2cm<3>::start_address(twilink::command_addr, false);
    brio::Stopwatch<Ruler> hold;
    hold.start();
    uint32_t fired_us = 0;
    while (hold.elapsed() < brio::us_cycles<Ruler>(60'000u)) {
        const uint16_t st = I2cm<3>::status();
        seen = static_cast<uint16_t>(seen | st);
        if ((st & I2cmStatus::low_timeout) != 0u && fired_us == 0u) {
            fired_us = us_of(hold.elapsed());
        }
    }
    const uint32_t fired_at = fired_us / 1000u;
    const uint8_t flags_after = I2cm<3>::flags();
    print(serial, "  the host's OWN unserviced hold: STATUS bits over 60 ms=",
          hex(seen), " INTFLAG=", hex(flags_after), " LOWTOUT at ", fired_us,
          " us = ", static_cast<uint32_t>(static_cast<uint64_t>(fired_us) * slow_hz / 1'000'000u),
          " cycles of the meter", crlf);
    bench.verdict("the host's own unserviced clock hold IS bounded: LOWTOUT "
                  "fires inside the 25..35 ms window on the 32 kHz meter, with "
                  "STATUS.LOWTOUT + BUSERR and INTFLAG.ERROR - the watchdog on "
                  "this host's software, exactly as the CTRLA description's "
                  "remedy implies",
                  fired_at >= 25u && fired_at <= 35u &&
                      (seen & I2cmStatus::low_timeout) != 0u &&
                      (seen & I2cmStatus::bus_error) != 0u &&
                      (flags_after & I2cmFlag::error) != 0u);
    Nvic::enable(I2cHw::Resource::irq());
    (void)engine_up();

    // MEXTTOEN, THE HOST'S OWN EXTEND (33.6.3.1: T_LOW:MEXT, the
    // cumulative SCL low extend by the HOST within one byte, START-to-ACK,
    // ACK-to-ACK or ACK-to-STOP, 10 ms). The same unserviced MB as above,
    // MEXTTOEN alone armed, SIXTEEN shots (each re-armed: the counter arms
    // at configure()), timed in microseconds from the ADDR store. The
    // chapter's floor, derived: the count is 10 ms of a 32768 Hz clock,
    // run here at slow_hz, so no shot may end before 10 * 32768 / slow_hz
    // ms after the extend begins - which is the address's ACK, ten SCL
    // periods (0.1 ms) after the store. The chapter states no ceiling;
    // the shots' spread is the measurement, judged against the other
    // counter's floor: MEXT must end every shot below LOWTOUT's 25 ms, or
    // it adds nothing to it.
    const uint32_t mext_floor_us = slow_hz != 0u ? 10'000ull * 32768u / slow_hz + 100u : 0u;
    uint32_t mext_min = 0xFFFFFFFFu, mext_max = 0;
    uint8_t mext_shots = 0;
    bool mext_sig = true;
    for (uint8_t shot = 0; shot < 16u; ++shot) {
        if (!timeouts_on(false, false, true)) {
            mext_sig = false;
            break;
        }
        Nvic::disable(I2cHw::Resource::irq());
        uint16_t mseen = 0;
        (void)I2cm<3>::start_address(twilink::command_addr, false);
        brio::Stopwatch<Ruler> shot_sw;
        shot_sw.start();
        uint32_t at = 0;
        while (shot_sw.elapsed() < brio::us_cycles<Ruler>(40'000u)) {
            const uint16_t st = I2cm<3>::status();
            mseen = static_cast<uint16_t>(mseen | st);
            if ((st & I2cmStatus::mext_timeout) != 0u) {
                at = us_of(shot_sw.elapsed());
                break;
            }
        }
        const uint8_t mflags = I2cm<3>::flags();
        // The automatic STOP the chapter promises, and the ERROR flag.
        brio::spin_us<Ruler>(1'000u);
        mseen = static_cast<uint16_t>(mseen | I2cm<3>::status());
        if (at == 0u || (mseen & I2cmStatus::bus_error) == 0u ||
            (mseen & I2cmStatus::low_timeout) != 0u || (mflags & I2cmFlag::error) == 0u) {
            mext_sig = false;
            print(serial, "  MEXT shot ", shot, ": at ", at, " us, STATUS bits ", hex(mseen),
                  " INTFLAG ", hex(mflags), crlf);
        }
        if (at != 0u) {
            ++mext_shots;
            if (at < mext_min) mext_min = at;
            if (at > mext_max) mext_max = at;
        }
        Raw::clear_flags(I2cmFlag::all);
        Nvic::enable(I2cHw::Resource::irq());
    }
    (void)engine_up();
    brio::spin_us<Ruler>(5'000u);
    print(serial, "  MEXTTOEN alone, the host's own unserviced hold, 16 shots: MEXTTOUT at ",
          mext_min, " .. ", mext_max, " us = ",
          static_cast<uint32_t>(static_cast<uint64_t>(mext_min) * slow_hz / 1'000'000u), " .. ",
          static_cast<uint32_t>(static_cast<uint64_t>(mext_max) * slow_hz / 1'000'000u),
          " cycles of the meter (", mext_shots, " fired; the chapter's 10 ms on this "
          "meter from the store: ", mext_floor_us, " us)", crlf);
    bench.verdict("THE HOST'S EXTEND IS BOUNDED: MEXTTOEN alone ends every one of 16 unserviced "
                  "holds with STATUS.MEXTTOUT + BUSERR and INTFLAG.ERROR, never before the "
                  "chapter's 10 ms on the weighed meter and always below LOWTOUT's 25 ms floor",
                  mext_sig && mext_shots == 16u && mext_floor_us != 0u &&
                      mext_min >= mext_floor_us && mext_max < 25'000u);

    // And what it does NOT police: a CLIENT's stretch. 15 ms a byte - past
    // MEXT's 10, under LOWTOUT's window and with no SEXT armed - and the
    // tenure must complete i2c_ok: the extend MEXT counts is the host's
    // own, the client's being SEXT's (33.6.3.1).
    twilink::Params ms15{};
    ms15.count = 64;
    ms15.ms = 400;
    ms15.addr = twilink::dut_addr;
    ms15.hold_us = 15000;
    bool mext_client_ok = false;
    TimedTenure mc{};
    if (peer_act(Op::serve, ms15) && timeouts_on(false, false, true)) {
        mc = timed_write(twilink::dut_addr, 2, 300);
        mext_client_ok = true;
    }
    brio::spin_us<Ruler>(450'000u);
    print(serial, "  MEXTTOEN alone, the client stretching 15 ms/byte: status=", hex(mc.status),
          " in ", mc.ms, " ms, STATUS bits seen live=", hex(mc.status_seen), crlf);
    bench.verdict("MEXT does not see a CLIENT's stretch: 2 bytes at 15 ms each complete "
                  "i2c_ok in at least 30 ms with MEXTTOEN armed - the host's extend is the "
                  "host's, the client's is SEXT's",
                  mext_client_ok && mc.status == i2c_ok && mc.ms >= 30u &&
                      (mc.status_seen & I2cmStatus::mext_timeout) == 0u);
    (void)engine_up();

    // SEXTTOEN ALONE, timed: the client's cumulative extend from START to
    // STOP (T_LOW:SEXT, 25 ms). The client stretches its first data byte
    // 40 ms - one stretch, so the cumulative is the single one - which
    // begins after the address and eight bits, 0.17 ms into the tenure.
    // THE BOUND, derived: no earlier than the chapter's 25 ms on the
    // weighed meter plus those 0.17 ms, and before the 40 ms stretch
    // itself ends (a counter that had not fired by then saw nothing).
    const uint32_t sext_floor_us = slow_hz != 0u ? 25'000ull * 32768u / slow_hz + 170u : 0u;
    twilink::Params s40{};
    s40.count = 64;
    s40.ms = 400;
    s40.addr = twilink::dut_addr;
    s40.hold_us = 40000;
    uint32_t sext_us = 0;
    uint16_t sseen = 0;
    uint8_t sstatus_end = 0xEE;
    if (peer_act(Op::serve, s40) && timeouts_on(false, true)) {
        for (uint8_t i = 0; i < 2; ++i) txbuf[i] = static_cast<uint8_t>(0x31u + i);
        xfer_done = false;
        brio::Stopwatch<Ruler> sext_sw;
        sext_sw.start();
        if (!I2cHw::start({.addr = twilink::dut_addr,
                           .tx = lend<Lease::reply>(static_cast<const uint8_t*>(txbuf)),
                           .tx_len = 2,
                           .rx = {},
                           .rx_len = 0,
                           .reply = {},
                           .speed = I2cSpeed::standard_100k})) {
            // The time-out's ERROR completes the tenure inside the vector,
            // whose finish() sweeps the W1C statuses before this loop can
            // see them: the completion's instant is the trip's.
            while (!xfer_done && sext_sw.elapsed() < brio::us_cycles<Ruler>(120'000u)) {
                sseen = static_cast<uint16_t>(sseen | I2cm<3>::status());
            }
            if (xfer_done) sext_us = us_of(sext_sw.elapsed());
            sstatus_end = xfer_done ? xfer_status : 0xEE;
            if (!xfer_done) {
                I2cHw::release();
            }
        }
    }
    brio::spin_us<Ruler>(450'000u);
    (void)engine_up();
    print(serial, "  SEXTTOEN alone, the client stretching 40 ms: status=", hex(sstatus_end),
          ", SEXTTOUT at ", sext_us, " us = ",
          static_cast<uint32_t>(static_cast<uint64_t>(sext_us) * slow_hz / 1'000'000u),
          " cycles of the meter (the completion's instant), STATUS bits seen live=", hex(sseen),
          " (the chapter's 25 ms "
          "on this meter, plus the address and a byte: ", sext_floor_us, " us)", crlf);
    bench.verdict("THE CLIENT'S EXTEND IS BOUNDED: SEXTTOEN alone ends a 40 ms client stretch "
                  "as i2c_bus_error, never before the chapter's 25 ms on the weighed meter and "
                  "before the stretch itself ends",
                  sstatus_end == i2c_bus_error && sext_floor_us != 0u &&
                      sext_us >= sext_floor_us && sext_us < 40'000u &&
                      (sseen & I2cmStatus::low_timeout) == 0u);

    // THE WRONG METER, on the case that counts - and the answer is
    // WORSE than scaling: with the SLOW channel on generator 0 the
    // same unserviced hold never trips the time-out AT ALL. A 48 MHz
    // "slow" clock does not shrink the window to microseconds, it
    // SILENTLY DISABLES the counter (a clock-domain limit the chapter
    // never states), which is precisely why this letter WEIGHS its
    // meter on FREQM before trusting it. "Never" is judged over the same
    // 60 ms the weighed meter's leg watches, 25 ms past LOWTOUT's ceiling
    // on that meter: a counter that ran at all - and on a faster clock it
    // could only fire sooner - would be seen firing inside it.
    bench.verdict("the SLOW channel moves to generator 0 (48 MHz) with the "
                  "synchronization waited out",
                  move_slow(0) && timeouts_on(true, false));
    Nvic::disable(I2cHw::Resource::irq());
    uint16_t fast_seen = 0;
    (void)I2cm<3>::start_address(twilink::command_addr, false);
    brio::Stopwatch<Ruler> fast_sw;
    fast_sw.start();
    uint32_t fast_fired = 0xFFFFFFFFu;
    while (fast_sw.elapsed() < brio::us_cycles<Ruler>(60'000u)) {
        const uint16_t st = I2cm<3>::status();
        fast_seen = static_cast<uint16_t>(fast_seen | st);
        if ((st & I2cmStatus::low_timeout) != 0u && fast_fired == 0xFFFFFFFFu) {
            fast_fired = us_of(fast_sw.elapsed());
        }
    }
    if (fast_fired == 0xFFFFFFFFu) {
        print(serial, "  the 48 MHz meter: LOWTOUT never in 60 ms, STATUS bits=", hex(fast_seen), crlf);
    } else {
        print(serial, "  the 48 MHz meter: LOWTOUT at ", fast_fired, " us, STATUS bits=",
              hex(fast_seen), crlf);
    }
    bench.verdict("with the meter at 48 MHz the same hold NEVER TRIPS: the wrong "
                  "rate does not scale the window, it silently DISABLES the "
                  "counter - worse than wrong, MUTE - so a design that enables "
                  "these time-outs must WEIGH its slow clock, not assume it",
                  fast_fired == 0xFFFFFFFFu &&
                      (fast_seen & I2cmStatus::low_timeout) == 0u);
    Nvic::enable(I2cHw::Resource::irq());
    (void)engine_up();

    // The meter given back: the channel already left generator 4 (a
    // generator cannot be moved off a stopped source - route first,
    // then stop), so the RC and the generator go down and the engine's
    // own configuration is restored.
    Osc32k::stop();
    (void)Gclk<slow_gen>::enable(false);
    const bool engine_back = engine_up();
    bench.verdict("the meter is handed back and the engine restored: a command "
                  "round trip is clean",
                  engine_back && command(Op::ping));
}

// ===========================================================================
// k - THE KERNEL LETTER: util/i2c_bus.hpp over this engine
// ===========================================================================

namespace kl {

constexpr uint8_t queued = 4;
uint8_t tx[queued][4];

struct Kick {};
struct Fill {};
struct Ask {};

class Driver;
using I2cArb = I2cBus<I2cHw, P, 3>;   ///< pending depth 3: one fewer than we queue

class Driver : public Fsm<Driver, I2cDone, Kick, Fill, Ask, SleepVote> {
public:
    static inline EventQueue<Event, 12, P> queue;
    static inline uint8_t replies = 0;
    static inline uint8_t rejected = 0;
    static inline uint8_t ok_replies = 0;
    static inline uint8_t nack_replies = 0;
    static inline uint8_t votes = 0;
    static inline bool last_vote = false;
    static inline uint8_t order[8];
    static inline uint8_t order_n = 0;

    static void init() {
        replies = rejected = ok_replies = nack_replies = votes = 0;
        order_n = 0;
        last_vote = false;
        start(&running);
    }
    static void dispatch(const Event& e) { Fsm::dispatch(e); }

    static I2cHw::Request request(uint8_t i, bool nobody) {
        for (uint8_t k = 0; k < 4; ++k) {
            tx[i][k] = static_cast<uint8_t>(0x40u + i * 4u + k);
        }
        return I2cHw::Request{
            .addr = nobody ? twilink::deaf_addr : twilink::dut_addr,
            .tx = lend<Lease::reply>(static_cast<const uint8_t*>(tx[i])),
            .tx_len = 4,
            .rx = {},
            .rx_len = 0,
            .reply = reply_to<Driver, I2cDone>(),
            .speed = I2cSpeed::fast_400k,
        };
    }

private:
    static Status running(const Event& e) {
        return brio::match(
            e,
            [](const Kick&) {
                // Four REAL tenures queued from one dispatch: three to
                // the serving peer, and the THIRD in line to an address
                // nobody answers - its reply must be i2c_nack_addr, in
                // its place, a status and never an exception.
                for (uint8_t i = 0; i < queued; ++i) {
                    post<I2cArb>(request(i, i == 2));
                }
                return handled();
            },
            [](const Fill&) {
                for (uint8_t i = 0; i < queued + 2; ++i) {
                    post<I2cArb>(request(0, false));
                }
                return handled();
            },
            [](const Ask&) {
                post<I2cArb>(PrepareSleep{
                    .depth = SleepDepth::standby,
                    .reply = reply_to<Driver, SleepVote>(),
                });
                return handled();
            },
            [](const I2cDone& d) {
                ++replies;
                if (order_n < sizeof order) order[order_n++] = d.status;
                if (d.status == i2c_ok) ++ok_replies;
                if (d.status == i2c_nack_addr) ++nack_replies;
                if (d.status == i2c_rejected) ++rejected;
                return handled();
            },
            [](const SleepVote& v) {
                ++votes;
                last_vote = v.ok;
                return handled();
            },
            [](auto) { return unhandled(); });
    }
};

using BusKernel = Tenuto<P, Driver, I2cArb>;

/// Every queue drained, then again until `done` or `budget_us`: whether
/// `done` came true.
template <typename Done>
bool run_until(Done done, uint32_t budget_us) {
    return brio::wait_until<Ruler>(
        [&] {
            while (BusKernel::step()) {
            }
            return done();
        },
        budget_us);
}

} // namespace kl

void tk_kernel() {
    if (!engine_up()) {
        bench.verdict("the engine comes up", false);
        return;
    }
    if (!need_peer()) return;

    // The peer serves for the whole letter.
    // One serve per phase, each ENDING BY EXACT COUNT so the peer is
    // back on the command address before the next peer_act.
    twilink::Params a{};
    a.count = 128;   // never reached: ONE serve carries the whole letter
    a.ms = 900;
    a.addr = twilink::dut_addr;
    if (!peer_act(Op::serve, a)) {
        bench.verdict("the peer accepted the serve for the kernel letter", false);
        return;
    }

    kl::BusKernel::init_all();
    bus_ao_live = true;

    post<kl::Driver>(kl::Kick{});
    // The verdicts below count the replies; a reply missing at 1.5 s fails
    // them.
    (void)kl::run_until([] { return kl::Driver::replies >= kl::queued; }, 1'500'000u);
    print(serial, "  4 tenures queued in ONE dispatch: ", kl::Driver::replies,
          " replies (", kl::Driver::ok_replies, " ok, ", kl::Driver::nack_replies,
          " nack_addr), order:");
    for (uint8_t i = 0; i < kl::Driver::order_n; ++i) {
        print(serial, " ", hex(kl::Driver::order[i]));
    }
    print(serial, crlf);
    bench.verdict("every queued tenure came back through its own ReplyTo, in "
                  "order, over the REAL wire",
                  kl::Driver::replies == kl::queued && kl::Driver::ok_replies == 3u);
    bench.verdict("and the tenure aimed at an empty address came back "
                  "i2c_nack_addr IN ITS PLACE - a wire fact delivered as a reply, "
                  "not an exception",
                  kl::Driver::nack_replies == 1u && kl::Driver::order_n == 4u &&
                      kl::Driver::order[2] == i2c_nack_addr);

    // Reject-when-full: never silent, never blocking. STILL INSIDE the
    // letter-top serve's window - the whole letter runs on ONE serve,
    // because a suite that re-commands its instrument mid-letter has to
    // juggle the handler between its two consumers (measured: the
    // mid-letter peer_act was this letter's own flaky verdict).
    kl::Driver::init();
    post<kl::Driver>(kl::Fill{});
    (void)kl::run_until([] { return kl::Driver::replies >= kl::queued + 2; }, 1'500'000u);
    print(serial, "  ", kl::queued + 2, " tenures into a bus holding one in "
          "flight plus a 3-deep FIFO: ", kl::Driver::replies, " replies, ",
          kl::Driver::rejected, " rejected (arbiter tally ",
          kl::I2cArb::rejected_count(), ")", crlf);
    bench.verdict("an over-full arbiter answers i2c_rejected IMMEDIATELY and "
                  "every request still gets exactly one reply",
                  kl::Driver::replies == kl::queued + 2 &&
                      kl::Driver::rejected >= 1 && kl::I2cArb::rejected_count() >= 1);

    // The sleep vote: idle ok...
    kl::Driver::init();
    post<kl::Driver>(kl::Ask{});
    // The vote is two dispatches away, microseconds: 10 ms, and the
    // verdict counts it.
    (void)kl::run_until([] { return kl::Driver::votes != 0; }, 10'000u);
    const bool idle_vote = kl::Driver::last_vote;
    const uint8_t idle_votes = kl::Driver::votes;

    // ... and busy NOT ok: a tenure to the STRETCHED peer makes the
    // in-flight window milliseconds wide, and the vote is dispatched
    // inside it.
    kl::Driver::init();
    kl::I2cArb::init();
    // The in-flight window for the busy vote is a plain 4-byte tenure
    // (about half a millisecond at 100 kHz): the Ask posted in the same
    // breath is dispatched microseconds later, well inside it.
    post<kl::I2cArb>(kl::Driver::request(0, false));
    post<kl::Driver>(kl::Ask{});
    (void)kl::run_until([] { return kl::Driver::votes != 0; }, 10'000u);
    const bool busy_vote = kl::Driver::last_vote;
    const uint8_t busy_votes = kl::Driver::votes;
    // The tenure's reply, before the letter moves on: nothing judges it.
    (void)kl::run_until([] { return kl::Driver::replies >= 1; }, 500'000u);

    print(serial, "  PrepareSleep(standby): idle votes=", idle_votes,
          " ok=", idle_vote, ", busy votes=", busy_votes, " ok=", busy_vote, crlf);
    bench.verdict("an IDLE bus votes ok on a PrepareSleep",
                  idle_votes == 1 && idle_vote);
    bench.verdict("a bus with a tenure IN FLIGHT votes NOT ok - the completion "
                  "interrupt is exactly what a gated clock domain would swallow",
                  busy_votes == 1 && !busy_vote);

    bus_ao_live = false;
}

// ===========================================================================
// l - THE TIMED BUS: a wedged tenure as a reply, on the arbiter's clock
// ===========================================================================
//
// Letter j measured that the silicon's SMBus time-outs bound a client's
// hold of SCL - when they are armed, on a slow clock weighed to 32 kHz;
// a wire wedged by SDA (the START parked, no clock moving) and a bus
// that runs without them are the arbiter's to answer. This letter runs
// that answer - util/bus_master.hpp's per-bus timeout - against two
// stagings: legal stretching (must pass untouched) and an SDA held low
// (must come back i2c_timeout on the arbiter's clock, the engine
// recover()ed in the same dispatch).

namespace tl {

/// 35 ms: comfortably above a whole stretched tenure (~10 ms at 1 ms
/// per byte, leg 1's own measurement) and far below the peer's 400 ms
/// hold, so the reply provably lands while the wire is STILL HELD.
constexpr uint32_t timeout_ms = 35;
using TimedBus = I2cBus<I2cHw, P, 3, BusPassThrough, ticks_from_ms<P>(timeout_ms)>;

struct Send {};

class Driver : public Fsm<Driver, I2cDone, Send> {
public:
    static inline EventQueue<Event, 8, P> queue;
    static inline uint8_t replies = 0;
    static inline uint8_t last_status = 0xEE;
    static inline uint32_t last_at = 0;
    static inline uint8_t tx_len = 8;

    static void init() {
        replies = 0;
        last_status = 0xEE;
        last_at = 0;
        start(&running);
    }
    static void dispatch(const Event& e) { Fsm::dispatch(e); }

private:
    static Status running(const Event& e) {
        return brio::match(
            e,
            [](const Send&) {
                post<TimedBus>(I2cHw::Request{
                    .addr = twilink::dut_addr,
                    .tx = lend<Lease::reply>(static_cast<const uint8_t*>(txbuf)),
                    .tx_len = tx_len,
                    .rx = {},
                    .rx_len = 0,
                    .reply = reply_to<Driver, I2cDone>(),
                    .speed = I2cSpeed::standard_100k,
                });
                return handled();
            },
            [](const I2cDone& d) {
                ++replies;
                last_status = d.status;
                last_at = Ticker::millis();
                return handled();
            },
            [](auto) { return unhandled(); });
    }
};

using TimedKernel = Tenuto<P, Driver, TimedBus>;

/// The kernel loop's turn, faithfully: the timeout matures in
/// TimeEvents<P>::process(), exactly where Tenuto::run() has it.
void pump_until(uint8_t replies, uint32_t deadline_ms) {
    const uint32_t t0 = Ticker::millis();
    while (Ticker::millis() - t0 < deadline_ms) {
        TimeEvents<P>::process();
        while (TimedKernel::step()) {
        }
        if (Driver::replies >= replies) {
            break;
        }
    }
}

} // namespace tl

void tl_timed() {
    if (!engine_up()) {
        bench.verdict("the engine comes up", false);
        return;
    }
    if (!need_peer()) return;

    // Leg 1: LEGAL STRETCHING UNDER A TIMED ARBITER. The peer stretches
    // every data byte by 1 ms - ten times a byte's own time - and the
    // tenure must still complete i2c_ok: stretching is flow control,
    // and the per-bus limit is sized ABOVE a whole worst-case tenure
    // precisely so this leg cannot trip it.
    twilink::Params st{};
    st.count = 64;
    st.ms = 400;
    st.addr = twilink::dut_addr;
    st.hold_us = 1000;
    if (!peer_act(Op::serve, st)) {
        bench.verdict("the peer accepted the stretched serve", false);
        return;
    }
    for (uint8_t i = 0; i < 8; ++i) txbuf[i] = static_cast<uint8_t>(0x11u * (i + 1u));
    tl::TimedKernel::init_all();
    // The flag is raised ONLY around the kernel pumps: the peer_act
    // round trips ride the BARE engine path (xfer_done), and the first
    // version of this letter left it up across one - every command
    // completion went to the arbiter and the link "failed".
    timed_ao_live = true;
    post<tl::Driver>(tl::Send{});
    uint32_t t0 = Ticker::millis();
    tl::pump_until(1, 400);
    timed_ao_live = false;
    const uint32_t stretched_ms = tl::Driver::last_at - t0;
    const bool stretch_ok = tl::Driver::replies == 1 && tl::Driver::last_status == i2c_ok;
    brio::spin_us<Ruler>(450'000u);   // the serve's own deadline restores the peer
    print(serial, "  stretched tenure (1 ms/byte, 8 bytes) under a ", tl::timeout_ms,
          " ms arbiter: status=", hex(tl::Driver::last_status), " in ", stretched_ms,
          " ms", crlf);
    bench.verdict("a client stretching every byte completes i2c_ok UNDER the timed "
                  "arbiter - stretching is flow control and the per-bus limit sits "
                  "above the whole tenure",
                  stretch_ok && stretched_ms >= 8u && stretched_ms < tl::timeout_ms);

    // Leg 2: THE WEDGE. The peer pins SDA low for its action's deadline,
    // 400 ms (no twi_peer reads hold_sda's aux16 bound); an ADDR written into
    // it would PARK IN HARDWARE (letter g's finding) with no completion
    // interrupt, and letter j proved the silicon's time-outs cannot see that.
    // So start() reads the wire first (util/i2c_bus.hpp) and answers the
    // request itself - i2c_bus_busy with BUSSTATE BUSY, i2c_line_held where
    // the inactive-bus time-out has put it back to IDLE - and the arbiter
    // replies in the same dispatch, arming no timeout.
    twilink::Params h{};
    h.ms = 400;
    h.aux16 = 0;
    h.aux8 = 0;
    if (!peer_act(Op::hold_sda, h)) {
        bench.verdict("the peer accepted the hold_sda command", false);
        return;
    }
    brio::spin_us<Ruler>((twilink::arm_ms + 2u) * 1000u);   // the hold is on
    tl::Driver::init();
    timed_ao_live = true;
    post<tl::Driver>(tl::Send{});
    t0 = Ticker::millis();
    tl::pump_until(1, 200);
    timed_ao_live = false;
    const uint32_t reply_ms = tl::Driver::last_at - t0;
    const uint8_t wedge_status = tl::Driver::last_status;
    // Sampled right at the reply's pump exit: the hold has some 350 ms
    // left, and the witness is the SDA PAD ITSELF (input_enable is on
    // under the mux) - recover()'s force_idle has just rewritten the
    // monitor's BUSSTATE, so the monitor is no witness here.
    const bool still_held =
        !Pin<bus_pads.sda_pin.port, bus_pads.sda_pin.pin>::read();
    print(serial, "  tenure into the held wire: status=", hex(wedge_status), " at ",
          reply_ms, " ms (limit ", tl::timeout_ms, ", hold 400), SDA low at reply=",
          still_held, ", stale=", tl::TimedBus::stale_events(), crlf);
    // THE BOUND: start() answers inside the arbiter's dispatch and the reply is
    // dispatched in the same pump, so the stopwatch's millisecond ticks see at
    // most one boundary between t0 and the reply: 1 ms.
    bench.verdict("the wedged tenure is answered BY start() ITSELF, i2c_bus_busy or i2c_line_held, within a "
                  "millisecond - a reply in its place, never a hang and never the arbiter's timeout",
                  tl::Driver::replies == 1 && (wedge_status == i2c_bus_busy || wedge_status == i2c_line_held) &&
                      reply_ms <= 1u);
    bench.verdict("and it lands while the wire is STILL HELD - the diagnosis is the host's, from the wire, "
                  "not the release's",
                  still_held);

    // Leg 3: THE GIVE-BACK. Nothing was recover()ed and nothing needed to
    // be; once the wire frees, the SAME bus AO must carry a clean tenure
    // with no hand on the engine.
    brio::spin_us<Ruler>(500'000u);   // hold over, the peer's command client restored
    twilink::Params a{};
    a.count = 16;
    a.ms = 400;
    a.addr = twilink::dut_addr;
    if (!peer_act(Op::serve, a)) {
        bench.verdict("the peer accepted the give-back serve", false);
        return;
    }
    tl::Driver::init();
    timed_ao_live = true;
    post<tl::Driver>(tl::Send{});
    tl::pump_until(1, 400);
    timed_ao_live = false;
    brio::spin_us<Ruler>(450'000u);
    print(serial, "  after the release: status=", hex(tl::Driver::last_status),
          ", stale=", tl::TimedBus::stale_events(), crlf);
    bench.verdict("the bus SURVIVED the wedge: the same engine carries the next tenure "
                  "i2c_ok through the same arbiter",
                  tl::Driver::replies == 1 && tl::Driver::last_status == i2c_ok);
    bench.verdict("no stale event on this wedge - the refused tenure never went asynchronous, "
                  "so there was no straggler to drain (the race legs are the host "
                  "suite's, deterministic on the virtual clock)",
                  tl::TimedBus::stale_events() == 0);
}

// ===========================================================================
// m - THE QUICK COMMAND: the R/W bit as the whole message (CTRLB.QCEN)
// ===========================================================================
//
// 33.6.3.4: with QCEN the host raises SB or MB "immediately after the
// client acknowledges the address". For a WRITE that is where MB rises
// anyway (the host waits for DATA); for a READ it is the difference - the
// plain host clocks the first data byte in before SB, the quick one stops
// at the acknowledge. THE WITNESS IS SCL ITSELF: the pad's input buffer
// stays on under the SERCOM function, so PORT counts the rising edges up
// to the flag and on through the STOP. A START followed by the address
// and its acknowledge is NINE rises; a byte read is eight more before SB
// (the host holds the clock ahead of its own ACK bit); the STOP is one
// rise, and a NACK the host still owes the byte read is one more. So:
// quick read 9 then 10, plain read 17 then 19, a write 9 then 10 either
// way. Exact counts - no timing is judged.
//
// The peer serves at dut_addr with the Stop counted; its answer byte has
// its top bit SET (0xC5): a client transmitter holding a 0 on SDA would
// keep the host's STOP from being one.

struct QuickRun {
    uint16_t to_flag = 0;     ///< SCL rises up to the MB/SB/ERROR flag
    uint16_t total = 0;       ///< and to the bus going IDLE after the STOP
    uint8_t flags = 0;        ///< INTFLAG at the flag
    uint16_t status = 0;      ///< STATUS at the flag
    bool idle = false;        ///< the bus went IDLE after the STOP
    bool flagged = false;
};

QuickRun quick_tenure(bool qcen, bool read) {
    QuickRun q{};
    I2cmConfig c = I2cHw::configuration(I2cSpeed::standard_100k);
    c.quick_command = qcen;
    Nvic::disable(I2cHw::Resource::irq());
    if (!Raw::configure(c) || !Raw::enable(true) || !Raw::force_idle()) {
        Nvic::enable(I2cHw::Resource::irq());
        return q;
    }
    // The loops' bound, in time: 10 ms each against a tenure of under
    // 0.3 ms at 100 kHz, on the tick's millisecond count - one load a
    // pass, so a pass stays two PORT reads over the APB and one INTFLAG
    // read, some forty cycles, against SCL's high phase of about 200
    // (the ruler's cycles() would double the pass). The millisecond count
    // makes it at least 9 ms.
    bool prev = SclPad::read();
    (void)Raw::start_address(twilink::dut_addr, read);
    const uint32_t t_flag = Ticker::millis();
    while (Ticker::millis() - t_flag < 10u) {
        const bool now = SclPad::read();
        if (now && !prev) ++q.to_flag;
        prev = now;
        const uint8_t f = Raw::flags();
        if ((f & I2cmFlag::all) != 0u) {
            q.flags = f;
            q.status = Raw::status();
            q.flagged = true;
            break;
        }
    }
    q.total = q.to_flag;
    (void)Raw::stop(true);
    const uint32_t t_idle = Ticker::millis();
    while (Ticker::millis() - t_idle < 10u) {
        const bool now = SclPad::read();
        if (now && !prev) ++q.total;
        prev = now;
        if (Raw::bus_state() == I2cBusState::idle) {
            q.idle = true;
            break;
        }
    }
    Raw::clear_flags(I2cmFlag::all);
    Nvic::enable(I2cHw::Resource::irq());
    return q;
}

void tm_quick() {
    if (!engine_up()) {
        bench.verdict("the engine comes up", false);
        return;
    }
    if (!need_peer()) return;

    twilink::Params a{};
    a.count = 100;   // never reached; the deadline ends the serve
    a.ms = 300;
    a.addr = twilink::dut_addr;
    a.seed = 0xC5;
    a.pattern = twilink::pattern_fixed;
    a.flags = twilink::flag_stop_interrupt;
    if (!peer_act(Op::serve, a)) {
        bench.verdict("the peer accepted the serve", false);
        return;
    }
    const QuickRun qr = quick_tenure(true, true);
    const QuickRun pr = quick_tenure(false, true);
    const QuickRun qw = quick_tenure(true, false);
    const QuickRun pw = quick_tenure(false, false);
    brio::spin_us<Ruler>(320'000u);
    (void)engine_up();
    twilink::Report r{};
    const bool rep = peer_report(r);
    const QuickRun* runs[] = {&qr, &pr, &qw, &pw};
    const char* const names[] = {"quick read", "plain read", "quick write", "plain write"};
    for (uint8_t i = 0; i < 4; ++i) {
        print(serial, "  ", names[i], ": ", runs[i]->to_flag, " SCL rises to the flag (INTFLAG=",
              hex(runs[i]->flags), " STATUS=", hex(runs[i]->status), "), ", runs[i]->total,
              " to IDLE", runs[i]->idle ? "" : " (NEVER IDLE)", crlf);
    }
    print(serial, "  the peer: ", r.addr_hits, " address matches, ", r.stops, " Stops, rx ", r.aux0,
          " tx ", r.aux1, ", flags ", hex(r.flags), ", SSTATUS ", hex(r.sstatus), crlf);
    const auto acked = [](const QuickRun& q) {
        return q.flagged && q.idle && (q.status & SERCOM_I2CM_STATUS_RXNACK_Msk) == 0u &&
               (q.status & (I2cmStatus::bus_error | I2cmStatus::arb_lost)) == 0u &&
               (q.flags & I2cmFlag::error) == 0u;
    };
    bench.verdict("every tenure was acknowledged by the peer and ended IDLE, no bus error",
                  acked(qr) && acked(pr) && acked(qw) && acked(pw));
    bench.verdict("A QUICK READ STOPS AT THE ACKNOWLEDGE: SB after nine SCL rises (the "
                  "address and its ACK), the STOP one more - no data byte clocked",
                  qr.to_flag == 9u && qr.total == 10u && (qr.flags & I2cmFlag::sb) != 0u);
    bench.verdict("the plain read clocks the byte in first: SB after seventeen rises, the "
                  "owed NACK and the STOP two more",
                  pr.to_flag == 17u && pr.total == 19u && (pr.flags & I2cmFlag::sb) != 0u);
    bench.verdict("a write raises MB at the acknowledge with or without QCEN: nine rises, "
                  "the STOP one more",
                  qw.to_flag == 9u && qw.total == 10u && pw.to_flag == 9u && pw.total == 10u &&
                      (qw.flags & I2cmFlag::mb) != 0u && (pw.flags & I2cmFlag::mb) != 0u);
    bench.verdict("the client end saw four address matches and four Stops",
                  rep && r.addr_hits == 4u && r.stops == 4u);
    bench.verdict("and the engine carries a command round trip after the raw tenures",
                  command(Op::ping));
}

// ===========================================================================
// n - THE ADDRESS-MATCH WAKE: this board's client asleep, the peer's host
// ===========================================================================
//
// 33.6.5: a client with CTRLA.RUNSTDBY = 1 lets the address match wake
// the device from STANDBY; with RUNSTDBY = 0 "all receptions will be
// dropped". Letter h's choreography (the peer's `arb` spent for its HOST
// half, a lead-in after this board's dummy makes the bus Busy) with the
// client ASLEEP through the lead: the AMATCH interrupt is the wake-up, its
// vector branch masks it and returns, and the polled loop of letter h
// answers the match and takes the burst - the client holds SCL from the
// match until the answer, so the host waits out the wake-up. IDLE first,
// STANDBY only once IDLE has proven the source; then STANDBY without
// RUNSTDBY as the control. The backstop is the RTC on OSCULP32K, 300 ms.

volatile bool client_live = false;      ///< SERCOM3 wears its CLIENT face (letters n, o)
volatile uint8_t client_wakes = 0;      ///< AMATCH entries of the vector in that face

struct WakeRun {
    bool commanded = false;
    bool client_up = false;
    uint8_t wfis = 0;
    bool backstop = false;
    uint32_t pending = 0;
    uint8_t wakes = 0;
    bool amatch = false;
    bool write = false;
    bool stop = false;
    uint16_t got = 0;
    uint8_t mism = 0;
    uint8_t dummy = 0xEE;
    bool rep = false;
    twilink::Report r{};
};

WakeRun wake_burst(SleepMode mode, bool run_standby, uint8_t seed) {
    WakeRun w{};
    twilink::Params a{};
    a.count = 10;
    a.ms = 2000;
    a.addr = twilink::low_addr;     // its client parks out of the way
    a.target = twilink::dut_addr;   // its HOST writes to us
    a.seed = seed;
    a.pattern = twilink::pattern_counting;
    a.aux16 = 30000;                // 30 ms after the bus goes Busy: this board is asleep by then
    a.flags = twilink::flag_host;
    w.commanded = peer_act(Op::arb, a);
    if (!w.commanded) return w;
    uint8_t dummy[1] = {0};
    w.dummy = write_tenure(twilink::deaf_addr, dummy, 1);

    I2cHw::release();
    client_wakes = 0;
    w.client_up = Client::init(clock, {.address_mode = I2cAddressMode::mask,
                                       .address = twilink::dut_addr,
                                       .run_standby = run_standby});
    client_live = true;
    Client::enable_amatch_interrupt(true);
    w.backstop = !benchsleep::backstop_arm(9830);   // 300 ms of 32768 Hz
    w.wfis = benchsleep::sleep_until<Serial>(mode, [] { return client_wakes != 0u; });
    w.backstop = w.backstop || benchsleep::rtc_fired;
    w.pending = benchsleep::first_pending;
    w.wakes = client_wakes;
    Client::enable_amatch_interrupt(false);
    client_live = false;

    // Letter h's application: answer the match, take the burst.
    const uint32_t t0 = Ticker::millis();
    while (Ticker::millis() - t0 < 400u && !w.stop) {
        if (Client::addressed()) {
            w.amatch = true;
            w.write = !Client::host_reads();
            Client::answer_address(true);
        } else if (Client::data_ready()) {
            const uint8_t v = Client::take(true);
            if (v != twilink::pattern_value(a.pattern, a.seed, w.got)) ++w.mism;
            ++w.got;
        } else if (Client::stop_seen()) {
            Client::clear_stop();
            if (w.got != 0u) w.stop = true;
        }
    }
    Client::release();
    brio::spin_us<Ruler>(50'000u);
    (void)engine_up();
    w.rep = peer_report(w.r);
    return w;
}

void print_wake(const char* name, const WakeRun& w) {
    print(serial, "  ", name, ": dummy ", hex(w.dummy), ", ", w.wfis, " WFI, AMATCH wakes ", w.wakes,
          ", the backstop ", w.backstop ? "FIRED" : "silent", ", lines pending at the first wake-up ",
          hex(w.pending), "; the burst: amatch=", w.amatch, " write=", w.write, " got=", w.got,
          " mism=", w.mism, " stop=", w.stop, "; the peer's host: flags ", hex(w.r.flags),
          " MSTATUS ", hex(w.r.mstatus), " in ", w.r.ms, " ms", crlf);
}

constexpr uint32_t sercom3_line = 1u << static_cast<uint32_t>(SERCOM3_IRQn);

bool woke_and_landed(const WakeRun& w) {
    return w.commanded && w.client_up && w.dummy == i2c_nack_addr && w.wfis == 1u &&
           w.wakes == 1u && !w.backstop && (w.pending & sercom3_line) != 0u && w.amatch &&
           w.write && w.stop && w.got == 10u && w.mism == 0u && w.rep &&
           (w.r.flags & twilink::report_host_ok) != 0u;
}

void tn_wake() {
    if (!engine_up()) {
        bench.verdict("the engine comes up", false);
        return;
    }
    if (!need_peer()) return;
    if (!benchsleep::backstop_up()) {
        bench.verdict("the RTC backstop comes up", false);
        return;
    }
    const WakeRun idle = wake_burst(SleepMode::idle0, false, 0x30);
    print_wake("IDLE0", idle);
    const bool idle_ok = woke_and_landed(idle);
    bench.verdict("the address match wakes the core from IDLE, the one wake-up, and the "
                  "burst lands whole after it",
                  idle_ok);
    if (idle_ok) {
        const WakeRun stby = wake_burst(SleepMode::standby, true, 0x50);
        print_wake("STANDBY, RUNSTDBY", stby);
        bench.verdict("with CTRLA.RUNSTDBY the address match wakes the core from STANDBY, the "
                      "one wake-up, and the burst lands whole - the client held SCL through "
                      "the wake-up",
                      woke_and_landed(stby));
        const WakeRun dark = wake_burst(SleepMode::standby, false, 0x70);
        print_wake("STANDBY, no RUNSTDBY", dark);
        bench.verdict("without RUNSTDBY the client is DEAF in STANDBY: no match, the "
                      "backstop ends the sleep, and the peer's host reads an address NACK "
                      "(33.6.5: all receptions dropped)",
                      dark.commanded && dark.wakes == 0u && dark.backstop && !dark.amatch &&
                          dark.got == 0u && dark.rep &&
                          (dark.r.flags & twilink::report_host_ran) != 0u &&
                          (dark.r.flags & twilink::report_host_ok) == 0u);
    } else {
        print(serial, "  STANDBY not entered: IDLE did not prove the address match as a "
                      "wake-up", crlf);
    }
    benchsleep::backstop_down();
    bench.verdict("the command channel survives the sleeping legs", command(Op::ping));
}

// ===========================================================================
// o - TWO LIVE HOSTS: a request into a real tenure, and the race
// ===========================================================================
//
// Letter g parks a START behind a PHANTOM (an SDA held low from a pin,
// released with no tenure around it) and prints what it does at the
// release. A real second host answers the two questions left.
//
// FIRST: a request into a REAL foreign tenure. The peer's `arb` (its host
// writing 16 bytes to its own client - a combined TWI addresses itself -
// 2 ms after this board's dummy makes the bus Busy) is the foreign tenure;
// this board's engine starts a tenure to deaf_addr 1 ms into it. BUSSTATE
// BUSY, start() answers it i2c_bus_busy inside the call and writes no ADDR
// (util/i2c_bus.hpp): no START is parked behind another host's tenure.
//
// SECOND: THE RACE, both STARTs queued behind ONE STOP: this board's
// tenure T1 to the peer's client - which the peer leaves unanswered,
// stretching it, until its own START is armed behind it, 0.2 ms after T1
// made the bus Busy - and, a LAG after T1's completion, T2. The peer's
// START fires when its bus monitor has seen T1's STOP; this board's T2
// START when its own STOP has left and the lag has passed. Below some lag
// T2 goes first and the peer's START waits behind it; above it the peer
// goes first and T2, finding the bus BUSY, is answered i2c_bus_busy by
// start() (the FIRST leg's answer) - or i2c_line_held when its read meets the
// peer's SDA fall before the bus monitor has registered it; AT it the two STARTs fall inside each
// other's detection and the wired AND arbitrates: the host whose address
// has the first 1 where the other has a 0 loses. That lag is the two
// chips' latencies and nothing the letter assumes: TWICE, a coarse pass
// (every 32 core cycles from 0 to 2048) finds the first lag at which T2 no
// longer goes first alone and the first at which the peer goes first, and a
// fine pass sweeps from 192 cycles below the one to 32 above the other in
// steps of 2 (to_two_hosts() has the arithmetic): this board aiming deaf_addr
// (above the peer's 0x11: a collision is this board's i2c_arb_lost, the
// peer's tenure complete) and aiming 0x08 (below it: the peer's
// report_arblost, this board's T2 complete - an address NACK, nobody
// holds 0x08). Every attempt is classified by its statuses and T2's
// duration: alone, T2 is START, nine bits and STOP, some 115 us at
// 100 kHz, and refused it is answered inside start().

struct RaceRun {
    uint8_t t1 = 0xEE;
    uint8_t t2 = 0xEE;
    uint32_t t2_us = 0;   ///< T2 from its start() to its completion
    bool rep = false;
    twilink::Report r{};
};

/// Spin `cycles` core cycles on SysTick's count (a poll some ten cycles
/// long: the grain of the wait). Not the ruler's spin: the race's fine
/// pass steps the lag by two cycles, and a turn of the ruler's cycles()
/// is some forty. Every lag is under SysTick's period (48000 cycles).
void wait_cycles(uint32_t cycles) {
    const uint32_t per = SysTick->LOAD + 1u;
    const uint32_t v0 = SysTick->VAL;
    for (;;) {
        const uint32_t v = SysTick->VAL;
        const uint32_t d = v0 >= v ? v0 - v : v0 + per - v;
        if (d >= cycles) break;
    }
}

/// The peer's `arb` deadline in the race: armed at once (T1 follows the
/// ack), 0.2 ms of lead, its four bytes and its 3 ms drain - 60 ms is an
/// order of magnitude over it.
constexpr uint16_t race_peer_ms = 60;

RaceRun race_once(uint8_t t2_addr, uint32_t lag_cycles) {
    RaceRun x{};
    twilink::Params a{};
    a.count = 4;
    a.ms = race_peer_ms;
    a.addr = twilink::low_addr;
    a.target = twilink::low_addr;   // the peer's host writes its own client
    a.seed = 0x40;
    a.pattern = twilink::pattern_counting;
    a.aux16 = 200;                  // armed 0.2 ms after T1 made the bus Busy
    a.flags = twilink::flag_host;
    if (!peer_act(Op::arb, a)) return x;
    uint8_t w[2] = {0xA1, 0xA2};
    for (uint8_t i = 0; i < 2; ++i) txbuf[i] = w[i];
    // T2 is built here, before T1, and started on the live host's own
    // type: between T1's end and T2's START stand the lag and start()
    // alone, the same in either mode. (Built after T1, or carried over
    // from one Request type to the other, it put some hundred cycles of
    // flash fetches into lag 0 and the collision window below it.)
    txbuf[2] = w[0];
    const I2cHw::Request t2 = {.addr = t2_addr,
                               .tx = lend<Lease::reply>(static_cast<const uint8_t*>(txbuf + 2)),
                               .tx_len = 1,
                               .rx = {},
                               .rx_len = 0,
                               .reply = {},
                               .speed = I2cSpeed::standard_100k,
                               .engine = I2cEngine::interrupt};
    const I2cDma::Request t2_dma = {.addr = t2_addr,
                                    .tx = lend<Lease::reply>(static_cast<const uint8_t*>(txbuf + 2)),
                                    .tx_len = 1,
                                    .rx = {},
                                    .rx_len = 0,
                                    .reply = {},
                                    .speed = I2cSpeed::standard_100k,
                                    .engine = link_engine};
    const bool engined_now = mode == Mode::engined;
    xfer_done = false;
    if (host_start({.addr = twilink::low_addr,
                    .tx = lend<Lease::reply>(static_cast<const uint8_t*>(txbuf)),
                    .tx_len = 2,
                    .rx = {},
                    .rx_len = 0,
                    .reply = {},
                    .speed = I2cSpeed::standard_100k})) {
        x.t1 = host_status();
        return x;
    }
    if (!brio::wait_until<Ruler>([] { return xfer_done; }, 100'000u)) {
        host_release();
        (void)engine_up();
        return x;
    }
    x.t1 = xfer_status;
    if (lag_cycles != 0u) wait_cycles(lag_cycles);
    brio::Stopwatch<Ruler> t2_sw;
    t2_sw.start();
    xfer_done = false;
    const bool sync = engined_now ? I2cDma::start(t2_dma) : I2cHw::start(t2);
    if (sync) {
        x.t2 = host_status();
    } else {
        if (brio::wait_until<Ruler>([] { return xfer_done; }, 100'000u)) {
            x.t2 = xfer_status;
        } else {
            host_release();
            (void)engine_up();
            x.t2 = 0xEE;
        }
    }
    x.t2_us = us_of(t2_sw.elapsed());
    brio::spin_us<Ruler>((race_peer_ms + 10u) * 1000u);   // the peer's action over, its command client back
    x.rep = peer_report(x.r);
    return x;
}

enum class Race : uint8_t { here_first, there_first, lost_here, lost_there, broken };

Race classify(const RaceRun& x) {
    if (x.t1 != i2c_ok || !x.rep) return Race::broken;
    const bool peer_ok = (x.r.flags & twilink::report_host_ok) != 0u;
    const bool peer_lost = (x.r.flags & twilink::report_arblost) != 0u;
    if (x.t2 == i2c_arb_lost && peer_ok && !peer_lost) return Race::lost_here;
    // Refused by start(): BUSY on the bus monitor, or - in the first instants of
    // the peer's START, its SDA fall on the pad before the monitor has
    // registered a START - IDLE over a low line, i2c_line_held. Either way the
    // peer's START came first and nothing raced.
    if ((x.t2 == i2c_bus_busy || x.t2 == i2c_line_held) && peer_ok && !peer_lost) return Race::there_first;
    if (x.t2 != i2c_nack_addr) return Race::broken;
    if (peer_lost && !peer_ok) return Race::lost_there;
    if (!peer_ok || peer_lost) return Race::broken;
    return Race::here_first;
}

void to_two_hosts() {
    if (!engine_up()) {
        bench.verdict("the engine comes up", false);
        return;
    }
    if (!need_peer()) return;

    // FIRST: a START parked behind a real foreign tenure.
    twilink::Params a{};
    a.count = 16;
    a.ms = 400;
    a.addr = twilink::low_addr;
    a.target = twilink::low_addr;
    a.seed = 0x20;
    a.pattern = twilink::pattern_counting;
    a.aux16 = 2000;
    a.flags = twilink::flag_host;
    uint8_t parked = 0xEE;
    uint32_t parked_us = 0;
    uint8_t dummy_st = 0xEE;
    uint8_t bus_then = 0;
    if (peer_act(Op::arb, a)) {
        uint8_t dummy[1] = {0};
        dummy_st = write_tenure(twilink::deaf_addr, dummy, 1);
        brio::spin_us<Ruler>(3'000u);   // 2 ms of the peer's lead, then its 16 bytes: about 1 ms in
        bus_then = static_cast<uint8_t>(Raw::bus_state());
        brio::Stopwatch<Ruler> parked_sw;
        parked_sw.start();
        parked = write_tenure(twilink::deaf_addr, dummy, 1, I2cSpeed::standard_100k, 100);
        parked_us = us_of(parked_sw.elapsed());
    }
    brio::spin_us<Ruler>(420'000u);
    twilink::Report pr{};
    const bool prep = peer_report(pr);
    print(serial, "  behind the peer's real tenure (BUSSTATE ", bus_then, " at the start): status ",
          hex(parked), " after ", parked_us, " us; the peer's tenure: flags ", hex(pr.flags),
          ", its client took ", pr.count, " bytes", crlf);
    // THE BOUND on "inside start()": write_tenure() returns start()'s own answer
    // when start() answers true, a path of some hundred cycles at 48 MHz; 100 us
    // leaves room for a tick and a console interrupt and is a third of the
    // shortest tenure the wire could have run (START, nine bits, STOP).
    bench.verdict("A REQUEST INTO A REAL TENURE IS REFUSED: started into the peer's tenure (the bus BUSY), "
                  "this board's start() answers i2c_bus_busy inside the call, under 100 us, and the peer's "
                  "tenure completes whole",
                  dummy_st == i2c_nack_addr && bus_then == static_cast<uint8_t>(I2cBusState::busy) &&
                      parked == i2c_bus_busy && parked_us < 100u && prep &&
                      (pr.flags & twilink::report_host_ok) != 0u && pr.count == 16u);

    // SECOND: the race, once aiming each address. Each pass measures its own
    // crossing first, coarse: `edge`, the first lag at which T2 no longer
    // goes first alone (a collision or the peer first), and `cross`, the
    // first at which the peer goes first. A collision needs the two STARTs
    // inside each other's detection, so a coarse step of 32 cycles mostly
    // steps over it, and the band where collisions land is measured wider
    // than that step and below the crossing: 576..684 under a crossing at
    // 704 (128 below it), and the crossing itself wandered by 64 between two
    // passes of one y run (704, 768). So the fine sweep runs from 192 cycles
    // below `edge` (the band's 128 and that wander's 64, two coarse steps) to
    // one coarse step above `cross` (a crossing seen a step early): every 2
    // cycles, about 112 attempts of some 70 ms, measured again in each pass
    // and never carried over from the other's.
    uint8_t count[2][5] = {};
    uint32_t first_hit[2] = {0, 0}, last_hit[2] = {0, 0};
    uint32_t cross_of[2] = {0, 0}, edge_of[2] = {0, 0};
    uint8_t coarse_broken = 0;
    for (uint8_t dir = 0; dir < 2; ++dir) {
        const uint8_t t2_addr = dir == 0 ? twilink::deaf_addr : 0x08u;
        uint32_t cross = 0;
        uint32_t edge = 0;
        bool edge_seen = false;
        for (uint32_t lag = 0; lag <= 2048u && cross == 0u; lag += 32u) {
            const Race k = classify(race_once(t2_addr, lag));
            if (k == Race::broken) {
                ++coarse_broken;
                continue;
            }
            if (k != Race::here_first && !edge_seen) {
                edge = lag;
                edge_seen = true;
            }
            if (k == Race::there_first) cross = lag;
        }
        cross_of[dir] = cross;
        edge_of[dir] = edge;
        print(serial, "  aiming ", hex(t2_addr), ", the coarse pass: T2 no longer first alone from a lag of ",
              edge, " cycles, the peer first from ", cross, crlf);
        if (cross == 0u) continue;
        const uint32_t from = edge > 192u ? edge - 192u : 0u;
        {
            for (uint32_t lag = from; lag <= cross + 32u; lag += 2u) {
                const RaceRun x = race_once(t2_addr, lag);
                const Race k = classify(x);
                ++count[dir][static_cast<uint8_t>(k)];
                const bool hit = k == (dir == 0 ? Race::lost_here : Race::lost_there);
                if (hit) {
                    if (first_hit[dir] == 0u) first_hit[dir] = lag;
                    last_hit[dir] = lag;
                }
                if (k == Race::broken) {
                    print(serial, "    broken at lag ", lag, ": T1 ", hex(x.t1), " T2 ", hex(x.t2),
                          " in ", x.t2_us, " us, the peer's flags ", hex(x.r.flags), " MSTATUS ",
                          hex(x.r.mstatus), crlf);
                }
            }
        }
    }
    for (uint8_t dir = 0; dir < 2; ++dir) {
        print(serial, "  aiming ", hex(dir == 0 ? twilink::deaf_addr : uint8_t{0x08}), ", lags ",
              edge_of[dir] > 192u ? edge_of[dir] - 192u : 0u, "..", cross_of[dir] + 32u, ": this board first ",
              count[dir][0], ", the peer first ", count[dir][1], ", COLLISIONS lost here ",
              count[dir][2], ", lost there ", count[dir][3], " (lags ", first_hit[dir], "..",
              last_hit[dir], "), broken ", count[dir][4], crlf);
    }
    bench.verdict("the two hosts' latencies cross in both passes: below some lag this board's T2 goes "
                  "first, above it the peer's START, and T2 is refused by start()",
                  cross_of[0] != 0u && cross_of[1] != 0u && coarse_broken == 0u);
    bench.verdict("A LIVE COLLISION, LOST HERE: aiming above the peer's address, attempts "
                  "inside the window come back i2c_arb_lost while the peer's tenure completes",
                  count[0][2] != 0u && count[0][3] == 0u && count[0][4] == 0u);
    bench.verdict("A LIVE COLLISION, LOST THERE: aiming below it, the peer reports ARBLOST "
                  "while this board's tenure completes - the wired AND decides by the address",
                  count[1][3] != 0u && count[1][2] == 0u && count[1][4] == 0u);
    bench.verdict("and the bus is whole after the races: a command round trip is clean",
                  command(Op::ping));
}

// ===========================================================================
// p - THE ENGINE NAMED: a write on the transmit engine, from one byte
// ===========================================================================
//
// The engined host (I2cDma, channel 1) against the peer's counted serve at
// dut_addr: the serve ends on the STOP of the tenure that reaches its
// count, and its report holds the bytes received, their 16-bit sum, the
// first one and the address hits - so every write is judged byte for byte
// at the far end. WHAT RAN is read three ways beside it: channel 1's slot,
// marked before the tenure (a block the engine starts overwrites its count
// and source; a pumped tenure leaves the mark), the SERCOM3 and DMAC
// vectors' entries (an engined write is two SERCOM entries and one DMAC
// entry whatever its length, a pumped one an entry a byte and one more,
// samc21/i2c.hpp's class comment), and the engine's abandonments. The
// console runs on its interrupt here, so every DMAC entry is channel 1's.

uint8_t bigbuf[256];

/// One tenure's record: its status and what the vectors and the channel
/// saw of it.
struct EngineRun {
    uint8_t st = 0xEE;
    uint32_t sercom = 0;   ///< SERCOM3 entries during the tenure
    uint32_t dmac = 0;     ///< DMAC entries during it
    uint16_t btcnt = 0;    ///< channel 1's slot after it: the block's count
    uint32_t src = 0;      ///< and the block's source end
    uint32_t faults = 0;   ///< the engine's abandonments during it
};

constexpr uint16_t slot_mark = 0xBEEF;

/// The tenure, with the slot marked first (the channel is idle between
/// tenures: its slot is read again only at the next enable).
EngineRun engine_run(const I2cHw::Request& r, uint16_t ms = 300) {
    EngineRun x{};
    DmaCh::slot().DMAC_BTCNT = slot_mark;
    DmaCh::slot().DMAC_SRCADDR = 0u;
    const uint32_t f0 = DmaTxEngine<1>::faults();
    sercom3_entries = 0;
    dmac_entries = 0;
    x.st = tenure(r, ms);
    x.sercom = sercom3_entries;
    x.dmac = dmac_entries;
    x.btcnt = DmaCh::slot().DMAC_BTCNT;
    x.src = DmaCh::slot().DMAC_SRCADDR;
    x.faults = DmaTxEngine<1>::faults() - f0;
    return x;
}

I2cHw::Request wreq(uint8_t addr, const uint8_t* p, uint8_t n, I2cSpeed s = I2cSpeed::standard_100k) {
    return {.addr = addr,
            .tx = lend<Lease::reply>(p),
            .tx_len = n,
            .rx = {},
            .rx_len = 0,
            .reply = {},
            .speed = s};
}

/// The peer's client at dut_addr until `count` data bytes have moved (its
/// counting stream from 0 for a read), or `ms`, NACKing from `nack_at` on.
bool serve_count(uint16_t count, uint16_t ms = 600, uint8_t nack_at = 0) {
    twilink::Params a{};
    a.count = count;
    a.ms = ms;
    a.addr = twilink::dut_addr;
    a.nack_at = nack_at;
    a.pattern = twilink::pattern_counting;
    return peer_act(Op::serve, a);
}

uint16_t sum16(const uint8_t* p, uint16_t n) {
    uint16_t s = 0;
    for (uint16_t i = 0; i < n; ++i) s = static_cast<uint16_t>(s + p[i]);
    return s;
}

/// The peer received exactly these bytes in one address match (count,
/// sum, first) - read after the serve ended on its count.
bool peer_took(const uint8_t* p, uint16_t n, uint16_t hits = 1) {
    brio::spin_us<Ruler>(5'000u);
    twilink::Report r{};
    if (!peer_report(r)) return false;
    return r.count == n && r.sum == sum16(p, n) && r.first == p[0] && r.addr_hits == hits;
}

void fill(uint8_t* p, uint16_t n, uint8_t seed) {
    for (uint16_t i = 0; i < n; ++i) p[i] = static_cast<uint8_t>(seed + i * 13u);
}

void print_run(const char* what, const EngineRun& x) {
    print(serial, "  ", what, ": status ", hex(x.st), ", SERCOM3 entries ", x.sercom,
          ", DMAC entries ", x.dmac, ", slot count ", x.btcnt, ", abandoned ", x.faults, crlf);
}

/// An engined write of n bytes is two SERCOM3 entries and one DMAC entry,
/// the block's count n from bigbuf, nothing abandoned.
bool engined(const EngineRun& x, uint16_t n, const uint8_t* src) {
    return x.st == i2c_ok && x.sercom == 2u && x.dmac == 1u && x.btcnt == n &&
           x.src == reinterpret_cast<uint32_t>(src) + n && x.faults == 0u;
}
/// A pumped tenure of e SERCOM3 entries touched no channel.
bool pumped(const EngineRun& x, uint32_t e) {
    return x.st == i2c_ok && x.sercom == e && x.dmac == 0u && x.btcnt == slot_mark &&
           x.faults == 0u;
}

// ---- w - a released requester: what reaches the same host's next init() --------

/**
 * THE RELEASE CONTRACT'S WORST CASE ON THE ENGINED HOST (docs/samc21/dmac.md;
 * test_samc_uart's letter w measures it on the Uart). Each round: an engined
 * write of 32 to the peer, exact, the channel's block over; then a release -
 * I2cHost::release(), and one that skips the disable, channel 1 put away and
 * both clocks gated with ENABLE still set, the pins handed back - what the
 * gated instance holds read through its bus clock (printed: the I2C host's
 * transmit request is not DRE, and which flag stands behind the gate is the
 * finding); then the same host's init() and a first engined write of 254,
 * judged at the peer and by the entries and the slot (letter p's shape: two
 * SERCOM entries, one DMAC entry, the block's count and source end).
 */
void tw_released() {
    if (!switch_to(Mode::engined)) {
        bench.verdict("the engined host comes up (channel 1 armed)", false);
        (void)switch_to(Mode::pump);
        return;
    }
    link_engine = I2cEngine::interrupt;   // the command channel on the pump
    if (!need_peer()) {
        (void)switch_to(Mode::pump);
        return;
    }
    static const char* const names[] = {"I2cHost::release()", "gated with ENABLE set"};
    bool staged[2] = {};
    uint8_t held_flags[2] = {};
    bool held_enabled[2] = {};
    bool next_ok[2] = {};
    for (uint8_t k = 0; k < 2u; ++k) {
        (void)engine_up();
        fill(bigbuf, 32, static_cast<uint8_t>(0x21u + k));
        if (serve_count(32)) {
            link_engine = I2cEngine::dma;
            const EngineRun x = engine_run(wreq(twilink::dut_addr, bigbuf, 32));
            link_engine = I2cEngine::interrupt;
            staged[k] = peer_took(bigbuf, 32) && engined(x, 32, bigbuf);
        }
        if (k == 0u) {
            I2cDma::release();
        } else {
            DmaTxEngine<1>::release();
            Nvic::disable(Raw::irq());
            Raw::regs().SERCOM_INTENCLR = I2cmFlag::all;
            GclkChannel::disconnect(Raw::gclk_core_id());
            Raw::bus_clock(false);
            Pin<'A', 22>::release();
            Pin<'A', 23>::release();
        }
        Raw::bus_clock(true);
        held_flags[k] = static_cast<uint8_t>(Raw::regs().SERCOM_INTFLAG);
        held_enabled[k] = Raw::enabled();
        Raw::bus_clock(false);
        const bool up = engine_up();
        fill(bigbuf, 254, static_cast<uint8_t>(0x61u + k));
        if (up && serve_count(254)) {
            link_engine = I2cEngine::dma;
            const EngineRun x = engine_run(wreq(twilink::dut_addr, bigbuf, 254));
            link_engine = I2cEngine::interrupt;
            const bool took = peer_took(bigbuf, 254);
            print_run("the next init()'s first engined write of 254", x);
            next_ok[k] = engined(x, 254, bigbuf) && took;
        }
        print(serial, "  released by ", names[k], ": the gated SERCOM3 reads INTFLAG ", hex(held_flags[k]),
              ", ENABLE ", held_enabled[k] ? 1u : 0u, "; the next write ", next_ok[k] ? "whole" : "NOT WHOLE",
              crlf);
    }
    (void)switch_to(Mode::pump);
    bench.verdict("the stage: an engined write of 32 exact at the peer before each release",
                  staged[0] && staged[1]);
    bench.verdict("I2cHost::release() disables: the gated instance reads ENABLE clear", !held_enabled[0]);
    bench.verdict("the worst case staged: gated with ENABLE still set", held_enabled[1]);
    bench.verdict("THE SAME HOST'S NEXT init() after either: its first engined write of 254 exact at the "
                  "peer, two SERCOM entries, one DMAC entry, the block whole, nothing abandoned",
                  next_ok[0] && next_ok[1]);
}

void tp_engine() {
    if (!switch_to(Mode::engined)) {
        bench.verdict("the engined host comes up (channel 1 armed)", false);
        (void)switch_to(Mode::pump);
        return;
    }
    link_engine = I2cEngine::interrupt;   // the command channel on the pump
    if (!need_peer()) {
        (void)switch_to(Mode::pump);
        return;
    }
    print(serial, "  channel 1 armed for SERCOM3's transmit request, the DMAC's line ",
          Nvic::enabled(Dmac::irq()) ? "open" : "CLOSED", crlf);

    // 1. dma at ONE byte, then 2, 16 and the longest, 254, at 100 kHz, and
    // 254 at 400 kHz and 1 MHz.
    struct Len {
        uint8_t n;
        I2cSpeed s;
    };
    constexpr Len lens[] = {{1, I2cSpeed::standard_100k}, {2, I2cSpeed::standard_100k},
                            {16, I2cSpeed::standard_100k}, {254, I2cSpeed::standard_100k},
                            {254, I2cSpeed::fast_400k}, {254, I2cSpeed::fast_plus_1m}};
    bool one_ok = false, all_ok = true;
    for (const Len& l : lens) {
        fill(bigbuf, l.n, static_cast<uint8_t>(0xA5 + l.n));
        if (!serve_count(l.n)) {
            all_ok = false;
            continue;
        }
        link_engine = I2cEngine::dma;
        const EngineRun x = engine_run(wreq(twilink::dut_addr, bigbuf, l.n, l.s));
        link_engine = I2cEngine::interrupt;
        const bool took = peer_took(bigbuf, l.n);
        print_run("dma write", x);
        print(serial, "    n=", l.n, " at ", i2c_speed_hz(l.s) / 1000u, " kHz, the peer took them: ",
              took ? "yes" : "NO", crlf);
        const bool ok = engined(x, l.n, bigbuf) && took;
        if (l.n == 1u) one_ok = ok;
        all_ok = all_ok && ok;
    }
    bench.verdict("I2cEngine::dma at ONE byte: the write rides the transmit engine (the "
                  "block's count 1, one DMAC entry, two SERCOM entries) and the peer took it exact",
                  one_ok);
    bench.verdict("and at 2, 16 and 254 bytes, 254 at 400 kHz and 1 MHz too: three entries "
                  "whatever the length, every byte exact at the peer",
                  all_ok);

    // 2. I2cEngine::interrupt at a long length on the engined host touches
    // no channel.
    fill(bigbuf, 200, 0x31);
    bool irq_ok = false;
    if (serve_count(200)) {
        const EngineRun x = engine_run(wreq(twilink::dut_addr, bigbuf, 200));
        const bool took = peer_took(bigbuf, 200);
        print_run("interrupt write of 200", x);
        irq_ok = pumped(x, 201u) && took;
    }
    bench.verdict("I2cEngine::interrupt at 200 bytes on the engined host touches no channel: "
                  "the slot keeps its mark, no DMAC entry, an entry a byte and one more, exact",
                  irq_ok);

    // 3. What the engine cannot carry, under dma, completes on the pump: a
    // write of 255 (LEN is eight bits), a read, and a write-then-read whose
    // write half rides the engine and whose read half is the pump's.
    link_engine = I2cEngine::dma;
    fill(bigbuf, 255, 0x77);
    bool w255 = false;
    if (serve_count(255)) {
        link_engine = I2cEngine::dma;
        const EngineRun x = engine_run(wreq(twilink::dut_addr, bigbuf, 255));
        link_engine = I2cEngine::interrupt;
        const bool took = peer_took(bigbuf, 255);
        print_run("dma write of 255", x);
        w255 = pumped(x, 256u) && took;
    }
    link_engine = I2cEngine::interrupt;
    bool rd = false;
    if (serve_count(16)) {
        for (uint8_t i = 0; i < 16u; ++i) rxbuf[i] = 0xEE;
        link_engine = I2cEngine::dma;
        const EngineRun x = engine_run({.addr = twilink::dut_addr,
                                        .tx = {},
                                        .tx_len = 0,
                                        .rx = lend<Lease::reply>(static_cast<uint8_t*>(rxbuf)),
                                        .rx_len = 16,
                                        .reply = {},
                                        .speed = I2cSpeed::standard_100k});
        link_engine = I2cEngine::interrupt;
        bool exact = true;
        for (uint8_t i = 0; i < 16u; ++i) exact = exact && rxbuf[i] == i;
        print_run("dma read of 16", x);
        rd = x.st == i2c_ok && x.dmac == 0u && x.btcnt == slot_mark && exact;
    }
    bool wr = false;
    if (serve_count(10)) {
        fill(bigbuf, 2, 0x5C);
        for (uint8_t i = 0; i < 8u; ++i) rxbuf[i] = 0xEE;
        link_engine = I2cEngine::dma;
        const EngineRun x = engine_run({.addr = twilink::dut_addr,
                                        .tx = lend<Lease::reply>(static_cast<const uint8_t*>(bigbuf)),
                                        .tx_len = 2,
                                        .rx = lend<Lease::reply>(static_cast<uint8_t*>(rxbuf)),
                                        .rx_len = 8,
                                        .reply = {},
                                        .speed = I2cSpeed::standard_100k});
        link_engine = I2cEngine::interrupt;
        bool exact = true;
        for (uint8_t i = 0; i < 8u; ++i) exact = exact && rxbuf[i] == i;
        brio::spin_us<Ruler>(5'000u);
        twilink::Report r{};
        const bool rep = peer_report(r);
        print_run("dma write of 2, repeated START, read of 8", x);
        // Two hits (the write's address, the repeated START's), ten bytes
        // moved, the sum the two written ones'.
        wr = x.st == i2c_ok && x.btcnt == 2u && x.dmac == 1u && x.faults == 0u && exact && rep &&
             r.count == 10u && r.sum == sum16(bigbuf, 2) && r.addr_hits == 2u;
    }
    bench.verdict("a write of 255 under I2cEngine::dma completes on the pump, exact - LEN is "
                  "eight bits and the engined write needs w + 1 (33.10.9)",
                  w255);
    bench.verdict("a read under I2cEngine::dma completes on the pump, exact, no channel touched",
                  rd);
    bench.verdict("a write-then-read under I2cEngine::dma: the write half on the engine, the "
                  "repeated START and the read on the pump, both exact",
                  wr);

    // 4. dma on a host with NO engine: i2c_rejected inside start(), nothing
    // on the wire - the peer, serving at dut_addr, matches only the write
    // that follows - and that next request exact.
    bool refused = false;
    if (switch_to(Mode::pump) && serve_count(2)) {
        fill(bigbuf, 2, 0x42);
        I2cHw::Request r = wreq(twilink::dut_addr, bigbuf, 2);
        r.engine = I2cEngine::dma;
        const bool sync = I2cHw::start(r);
        const uint8_t st = I2cHw::status();
        const uint8_t next = tenure(wreq(twilink::dut_addr, bigbuf, 2));
        const bool took = peer_took(bigbuf, 2);
        print(serial, "  the engineless host asked for dma: ", sync ? "refused at start()" : "STARTED",
              " ", hex(st), "; the next write ", hex(next), crlf);
        refused = !I2cHw::has_dma && sync && st == i2c_rejected && next == i2c_ok && took;
    }
    bench.verdict("I2cEngine::dma on the host with no engine: i2c_rejected inside start(), "
                  "nothing on the wire (the peer matched only the next write), the next exact",
                  refused);
    if (!switch_to(Mode::engined)) {
        bench.verdict("the engined host comes back", false);
        (void)switch_to(Mode::pump);
        return;
    }

    // 5. The NACKs under dma. The address: LEN's LENERR before the block
    // starts. A data byte mid-block: the block abandoned (counted), the
    // channel reset for the next one. The LAST byte: the block over, the
    // final MB's LENERR - nothing abandoned. A one-byte write's only byte.
    twilink::Params d{};
    d.count = 8;
    d.ms = 400;
    d.addr = twilink::dut_addr;
    d.flags = twilink::flag_deaf;
    EngineRun na{};
    if (peer_act(Op::serve, d)) {
        fill(bigbuf, 4, 1);
        link_engine = I2cEngine::dma;
        na = engine_run(wreq(twilink::dut_addr, bigbuf, 4));
        link_engine = I2cEngine::interrupt;
        brio::spin_us<Ruler>(450'000u);
    }
    print_run("dma write to a deaf address", na);
    bench.verdict("an address NACK under dma is i2c_nack_addr, the block never started (the "
                  "slot keeps its mark), nothing abandoned",
                  na.st == i2c_nack_addr && na.btcnt == slot_mark && na.faults == 0u &&
                      na.dmac == 0u);

    struct NackCase {
        uint8_t len;
        uint8_t at;
        uint32_t abandoned;
        const char* name;
    };
    constexpr NackCase cases[] = {{16, 3, 1, "the 3rd of 16 (mid-block)"},
                                  {6, 6, 0, "the last of 6"},
                                  {1, 1, 0, "the only one"}};
    bool nacks_ok = true;
    for (const NackCase& c : cases) {
        fill(bigbuf, c.len, static_cast<uint8_t>(0x10 + c.len));
        if (!serve_count(c.at, 600, c.at)) {
            nacks_ok = false;
            continue;
        }
        link_engine = I2cEngine::dma;
        const EngineRun x = engine_run(wreq(twilink::dut_addr, bigbuf, c.len));
        link_engine = I2cEngine::interrupt;
        brio::spin_us<Ruler>(5'000u);
        twilink::Report r{};
        const bool rep = peer_report(r);
        print_run(c.name, x);
        // An abandoned block's channel is reset, its slot cleared with it
        // (dmac.hpp's take()): the count reads 0 there and the write's
        // length where the block completed.
        const bool ok = x.st == i2c_nack_data && x.btcnt == (c.abandoned != 0u ? 0u : c.len) &&
                        x.faults == c.abandoned &&
                        rep && (r.flags & twilink::report_nacked) != 0u && r.count == c.at &&
                        r.sum == sum16(bigbuf, c.at);
        nacks_ok = nacks_ok && ok;
    }
    fill(bigbuf, 4, 0x61);
    bool after = false;
    if (serve_count(4)) {
        link_engine = I2cEngine::dma;
        const EngineRun x = engine_run(wreq(twilink::dut_addr, bigbuf, 4));
        link_engine = I2cEngine::interrupt;
        after = engined(x, 4, bigbuf) && peer_took(bigbuf, 4);
    }
    bench.verdict("a data NACK under dma is i2c_nack_data: mid-block the block is abandoned "
                  "(counted once), on the last byte and on a one-byte write nothing is; the "
                  "peer received exactly up to its NACK",
                  nacks_ok);
    bench.verdict("and the next engined write after them is exact on the engine", after);

    // 6. A bus error on the DMA's own source: a run crossing the end of
    // SRAM (32 KB from 0x20000000 on this part) - eight readable bytes, then
    // the fault. TERR ends the tenure i2c_dma_fault with the STOP sent, the
    // block abandoned; the next write is exact on the engine.
    const auto* edge = reinterpret_cast<const uint8_t*>(0x20008000u - 8u);
    EngineRun tf{};
    twilink::Report fr{};
    bool frep = false;
    if (serve_count(8, 400)) {
        link_engine = I2cEngine::dma;
        tf = engine_run(wreq(twilink::dut_addr, edge, 16));
        link_engine = I2cEngine::interrupt;
        brio::spin_us<Ruler>(450'000u);
        frep = peer_report(fr);
    }
    print_run("dma write across the end of SRAM", tf);
    print(serial, "    the peer took ", fr.count, " bytes, flags ", hex(fr.flags), crlf);
    fill(bigbuf, 6, 0x23);
    bool after_fault = false;
    if (serve_count(6)) {
        link_engine = I2cEngine::dma;
        const EngineRun x = engine_run(wreq(twilink::dut_addr, bigbuf, 6));
        link_engine = I2cEngine::interrupt;
        after_fault = engined(x, 6, bigbuf) && peer_took(bigbuf, 6);
    }
    bench.verdict("a transfer error on the engine's source ends the write i2c_dma_fault, the "
                  "block abandoned and the STOP sent after the readable bytes",
                  tf.st == i2c_dma_fault && tf.faults == 1u && frep && fr.count == 8u);
    bench.verdict("and the next engined write is exact on the engine", after_fault);

    (void)switch_to(Mode::pump);
    bench.verdict("the channel is put away with the engined host: no block in flight and the "
                  "DMAC's line closed after release()",
                  !DmaTxEngine<1>::busy() && !Nvic::enabled(Dmac::irq()));
}

// ===========================================================================
// q - THE PROTOCOL UNDER I2cEngine::dma: letters c, d and o again
// ===========================================================================
//
// The same three letters, their verdicts unchanged, on the engined host
// with every tenure naming I2cEngine::dma - the command channel's writes
// included: every write of 1 to 254 bytes rides the engine, the reads, the
// probes and the repeated STARTs' read halves the pump. c's shapes, d's
// address and data NACKs and reserved addresses, and o's parked START and
// live collisions (its T2 a one-byte engined write, lost in its address).

void tq_under_dma() {
    if (!switch_to(Mode::engined)) {
        bench.verdict("the engined host comes up (channel 1 armed)", false);
        (void)switch_to(Mode::pump);
        return;
    }
    link_engine = I2cEngine::dma;
    const uint32_t f0 = DmaTxEngine<1>::faults();
    print(serial, "  -- c under dma", crlf);
    tc_shapes();
    print(serial, "  -- d under dma", crlf);
    td_nacks();
    print(serial, "  -- o under dma", crlf);
    to_two_hosts();
    const uint32_t abandoned = DmaTxEngine<1>::faults() - f0;
    link_engine = I2cEngine::interrupt;
    print(serial, "  blocks abandoned across the three: ", abandoned,
          " (d's data NACK at the 3rd of 6 is one)", crlf);
    (void)switch_to(Mode::pump);
    bench.verdict("one block abandoned in all three letters, d's mid-block data NACK",
                  abandoned == 1u);
}

// ===========================================================================
// r - THE TIMED BUS OVER AN ENGINED WRITE: recover() with a block in flight
// ===========================================================================
//
// Letter l times the engineless host; this one puts util/bus_master.hpp's
// per-bus timeout over I2cDma, whose write rides the transmit engine
// (channel 1), and wedges it while the block is in flight: the peer serves
// stretching SCL 60 ms after each data byte, past the 35 ms limit. The
// arbiter's clock answers i2c_timeout and calls recover(), which abandons
// the block in flight first (samc21/i2c.hpp: TxEngine::abandon(), counted in
// DmaTxEngine::faults()) - a channel disabled mid-block, the rule's case
// with no other channel running here. Then the peer's own deadline (400 ms)
// restores it, and the next engined write through the same arbiter is judged
// at the peer: its report's count, sum and first byte, one address match.
//
// THE BOUND on the reply is letter l's: 35 ticks of the 1000 Hz tick, the
// event maturing on the 35th tick boundary after the post, read by the pump
// within its turn - [35, 55) ms. The stretch ends no earlier than 60 ms.

namespace tr {

constexpr uint32_t timeout_ms = 35;
using TimedDmaBus = I2cBus<I2cDma, P, 3, BusPassThrough, ticks_from_ms<P>(timeout_ms)>;

struct Send {
    uint8_t len;
};

class Driver : public Fsm<Driver, I2cDone, Send> {
public:
    static inline EventQueue<Event, 8, P> queue;
    static inline uint8_t replies = 0;
    static inline uint8_t last_status = 0xEE;
    static inline uint32_t last_at = 0;

    static void init() {
        replies = 0;
        last_status = 0xEE;
        last_at = 0;
        start(&running);
    }
    static void dispatch(const Event& e) { Fsm::dispatch(e); }

private:
    static Status running(const Event& e) {
        return brio::match(
            e,
            [](const Send& s) {
                post<TimedDmaBus>(I2cDma::Request{
                    .addr = twilink::dut_addr,
                    .tx = lend<Lease::reply>(static_cast<const uint8_t*>(bigbuf)),
                    .tx_len = s.len,
                    .rx = {},
                    .rx_len = 0,
                    .reply = reply_to<Driver, I2cDone>(),
                    .speed = I2cSpeed::standard_100k,
                    .engine = I2cEngine::dma,
                });
                return handled();
            },
            [](const I2cDone& d) {
                ++replies;
                last_status = d.status;
                last_at = Ticker::millis();
                return handled();
            },
            [](auto) { return unhandled(); });
    }
};

using Kernel = Tenuto<P, Driver, TimedDmaBus>;

/// The kernel loop's turn, as letter l's: the timeout matures in
/// TimeEvents<P>::process(), where Tenuto::run() has it.
void pump_until(uint8_t replies, uint32_t deadline_ms) {
    const uint32_t t0 = Ticker::millis();
    while (Ticker::millis() - t0 < deadline_ms) {
        TimeEvents<P>::process();
        while (Kernel::step()) {
        }
        if (Driver::replies >= replies) {
            break;
        }
    }
}

/// One engined write of `len` bytes of bigbuf through the timed arbiter: its
/// status and the milliseconds to its reply.
uint8_t send(uint8_t len, uint32_t deadline_ms, uint32_t& ms) {
    Driver::init();
    timed_dma_live = true;
    post<Driver>(Send{len});
    const uint32_t t0 = Ticker::millis();
    pump_until(1, deadline_ms);
    timed_dma_live = false;
    ms = Driver::last_at - t0;
    return Driver::replies == 1u ? Driver::last_status : 0xEEu;
}

}  // namespace tr

void tr_timed_engine() {
    if (!switch_to(Mode::engined)) {
        bench.verdict("the engined host comes up (channel 1 armed)", false);
        (void)switch_to(Mode::pump);
        return;
    }
    link_engine = I2cEngine::interrupt;   // the command channel on the pump
    if (!need_peer()) {
        (void)switch_to(Mode::pump);
        return;
    }
    tr::Kernel::init_all();

    // The cut: eight bytes on the engine, the peer stretching 60 ms a byte.
    twilink::Params st{};
    st.count = 64;
    st.ms = 400;
    st.addr = twilink::dut_addr;
    st.hold_us = 60000;
    st.pattern = twilink::pattern_counting;
    if (!peer_act(Op::serve, st)) {
        bench.verdict("the peer accepted the 60 ms stretched serve", false);
        (void)switch_to(Mode::pump);
        return;
    }
    fill(bigbuf, 8, 0x31);
    const uint32_t f0 = DmaTxEngine<1>::faults();
    uint32_t cut_ms = 0;
    const uint8_t cut = tr::send(8, 200, cut_ms);
    const uint32_t abandoned = DmaTxEngine<1>::faults() - f0;
    brio::spin_us<Ruler>(450'000u);   // the peer's own deadline restores it
    twilink::Report rep{};
    const bool got = peer_report(rep);
    print(serial, "  an engined write of 8 under a ", tr::timeout_ms, " ms arbiter, the peer "
          "stretching 60 ms a byte: status=", hex(cut), " at ", cut_ms, " ms, blocks abandoned ",
          abandoned, ", the peer took ", got ? rep.count : 0xFFFFu, " bytes, stale ",
          tr::TimedDmaBus::stale_events(), crlf);
    bench.verdict("the engined write in flight comes back i2c_timeout ON THE ARBITER'S CLOCK, "
                  "inside [35, 55) ms",
                  cut == i2c_timeout && cut_ms >= tr::timeout_ms && cut_ms < 55u);
    bench.verdict("recover() abandoned its block, once", abandoned == 1u);
    bench.verdict("and the peer took fewer than the eight bytes: the write was cut, not finished",
                  got && rep.count < 8u);

    // The next engined write, through the same arbiter, judged at the peer.
    fill(bigbuf, 16, 0x52);
    if (!serve_count(16)) {
        bench.verdict("the peer accepted the give-back serve", false);
        (void)switch_to(Mode::pump);
        return;
    }
    const uint32_t f1 = DmaTxEngine<1>::faults();
    uint32_t next_ms = 0;
    const uint8_t next = tr::send(16, 400, next_ms);
    const bool took = peer_took(bigbuf, 16);
    print(serial, "  the next engined write of 16: status=", hex(next), " at ", next_ms,
          " ms, the peer took them ", took ? "exact" : "NOT EXACT", ", abandoned ",
          DmaTxEngine<1>::faults() - f1, ", stale ", tr::TimedDmaBus::stale_events(), crlf);
    bench.verdict("THE NEXT ENGINED WRITE AFTER recover() OVER A BLOCK IN FLIGHT IS EXACT AT THE "
                  "PEER: i2c_ok, sixteen bytes, their sum and first byte, one address match, "
                  "nothing abandoned",
                  next == i2c_ok && took && DmaTxEngine<1>::faults() == f1);
    bench.verdict("no stale event: the cut write left no straggler completion",
                  tr::TimedDmaBus::stale_events() == 0u);
    (void)switch_to(Mode::pump);
}

// ===========================================================================
// s - THE SOAK: engined writes beside the console on its own engine, ten
//     minutes (not in z)
// ===========================================================================
//
// The image's two channels both running: the console's transmitter on
// channel 0 (SerialDma) printing one numbered line per write, and the I2C
// write on channel 1, at 400 kHz and 1 MHz in turn. A batch is one counted
// serve, 16 writes of pseudo-random length 1..254 named I2cEngine::dma, and
// the peer's report; every eighth batch is instead a NACKing serve and one
// write the peer refuses mid-block - a channel abandoned beside the
// console's running one (docs/samc21/dmac.md, "The rule's two
// exceptions"). Every class of fault is counted: a status other than the
// expected one, a tenure that never completed, a report that does not
// match (count, sum, first, hits), a block abandoned other than the NACK's,
// the console's blocks abandoned, the channel left enabled after a tenure.
// THE HOST JUDGES THE CONSOLE: every line is "S <seq> <batch> <len> <st>
// *<crc>", seq counting from 0 with no gap and crc the CRC-16 of the line
// before the '*' - a line lost, duplicated or broken shows there.

uint32_t soak_rng = 0x1234567u;
uint32_t soak_next() {
    soak_rng ^= soak_rng << 13;
    soak_rng ^= soak_rng >> 17;
    soak_rng ^= soak_rng << 5;
    return soak_rng;
}

struct SoakTally {
    uint32_t writes = 0, bytes = 0, batches = 0, nack_batches = 0;
    uint32_t bad_status = 0, hangs = 0, bad_report = 0, link_fail = 0;
    uint32_t left_enabled = 0, lines = 0;
    uint32_t overlap = 0;   ///< writes started with the console's channel enabled
};

uint32_t soak_seq = 0;

/// One numbered line on the engined console, its CRC beside it.
void soak_line(uint32_t batch, uint8_t len, uint8_t st) {
    char buf[64];
    uint8_t n = 0;
    auto put = [&](char c) {
        if (n < sizeof buf) buf[n++] = c;
    };
    auto num = [&](uint32_t v) {
        char d[10];
        uint8_t k = 0;
        do {
            d[k++] = static_cast<char>('0' + v % 10u);
            v /= 10u;
        } while (v != 0u);
        while (k != 0u) put(d[--k]);
    };
    put('S');
    put(' ');
    num(soak_seq);
    put(' ');
    num(batch);
    put(' ');
    num(len);
    put(' ');
    num(st);
    const uint16_t crc = crc16(reinterpret_cast<const uint8_t*>(buf), n);
    buf[n] = 0;
    print(serial_dma, buf, " *", hex(crc), crlf);
    soak_seq = soak_seq + 1u;
}

void ts_soak() {
    if (!switch_to(Mode::engined)) {
        bench.verdict("the engined host comes up (channel 1 armed)", false);
        (void)switch_to(Mode::pump);
        return;
    }
    if (!need_peer()) {
        (void)switch_to(Mode::pump);
        return;
    }
    print(serial, "  the console moves to its transmit engine for ten minutes: S lines follow", crlf);
    // A wedged console costs this line's tail alone: the soak is judged on
    // its counters and, by the host, on the S lines the engined console
    // carries.
    (void)console_drain();
    Serial::release();
    soak_console = true;
    const bool console_up = SerialDma::init(clock, 115200);
    link_engine = I2cEngine::dma;
    const uint32_t f1 = DmaTxEngine<1>::faults();
    const uint32_t f0 = DmaTxEngine<0>::faults();
    soak_seq = 0;
    SoakTally t{};
    uint32_t expected_abandons = 0;
    const uint32_t t0 = Ticker::millis();
    while (console_up && Ticker::millis() - t0 < 600'000u) {
        const bool nack_batch = (t.batches % 8u) == 7u;
        const I2cSpeed sp = (t.batches & 1u) != 0u ? I2cSpeed::fast_plus_1m : I2cSpeed::fast_400k;
        uint8_t lens[16];
        uint16_t total = 0;
        const uint8_t writes = nack_batch ? 1u : 16u;
        for (uint8_t i = 0; i < writes; ++i) {
            lens[i] = static_cast<uint8_t>(1u + soak_next() % 254u);
            if (nack_batch && lens[i] < 8u) lens[i] = 8u;
            total = static_cast<uint16_t>(total + lens[i]);
        }
        const uint8_t nack_at =
            nack_batch ? static_cast<uint8_t>(2u + soak_next() % (lens[0] - 3u)) : 0u;
        twilink::Params a{};
        a.count = nack_batch ? nack_at : total;
        a.ms = 1500;
        a.addr = twilink::dut_addr;
        a.nack_at = nack_at;
        a.flags = twilink::flag_stop_interrupt;
        if (!peer_act(Op::serve, a)) {
            t.link_fail = t.link_fail + 1u;
            brio::spin_us<Ruler>(1'600'000u);
            continue;
        }
        uint16_t sum = 0;
        uint8_t first = 0;
        uint16_t sent = 0;
        for (uint8_t i = 0; i < writes; ++i) {
            for (uint16_t b = 0; b < lens[i]; ++b) {
                bigbuf[b] = static_cast<uint8_t>(soak_next());
            }
            if (i == 0u) first = bigbuf[0];
            const uint16_t counted = nack_batch ? nack_at : lens[i];
            for (uint16_t b = 0; b < counted; ++b) sum = static_cast<uint16_t>(sum + bigbuf[b]);
            sent = static_cast<uint16_t>(sent + counted);
            if (DmaTxEngine<0>::running()) t.overlap = t.overlap + 1u;
            const uint8_t st = tenure(wreq(twilink::dut_addr, bigbuf, lens[i], sp), 100);
            soak_line(t.batches, lens[i], st);
            t.lines = t.lines + 1u;
            if (st == 0xEE) t.hangs = t.hangs + 1u;
            if (st != (nack_batch ? i2c_nack_data : i2c_ok)) t.bad_status = t.bad_status + 1u;
            if (DmaTxEngine<1>::running()) t.left_enabled = t.left_enabled + 1u;
            t.writes = t.writes + 1u;
            t.bytes = t.bytes + lens[i];
        }
        if (nack_batch) {
            expected_abandons = expected_abandons + 1u;
            t.nack_batches = t.nack_batches + 1u;
        }
        brio::spin_us<Ruler>(3'000u);
        twilink::Report r{};
        if (!peer_report(r)) {
            t.link_fail = t.link_fail + 1u;
        } else if (r.count != sent || r.sum != sum || r.first != first ||
                   r.addr_hits != writes || r.stops != writes ||
                   ((r.flags & twilink::report_nacked) != 0u) != nack_batch) {
            t.bad_report = t.bad_report + 1u;
        }
        t.batches = t.batches + 1u;
    }
    const uint32_t i2c_abandons = DmaTxEngine<1>::faults() - f1;
    const uint32_t console_abandons = DmaTxEngine<0>::faults() - f0;
    print(serial_dma, "S END ", soak_seq, crlf);
    const bool console_drained = brio::console_drain<Ruler, SerialDma>();
    SerialDma::release();
    soak_console = false;
    (void)Serial::init(clock, 115200);
    link_engine = I2cEngine::interrupt;
    (void)switch_to(Mode::pump);
    print(serial, crlf, "  soak: ", t.batches, " batches (", t.nack_batches, " NACKing), ", t.writes,
          " engined writes, ", t.bytes, " bytes, ", t.lines, " console lines; the console's channel "
          "enabled at ", t.overlap, " of the writes' start()", crlf);
    print(serial, "  faults: status ", t.bad_status, ", hangs ", t.hangs, ", reports ", t.bad_report,
          ", link ", t.link_fail, ", left enabled ", t.left_enabled, "; I2C blocks abandoned ",
          i2c_abandons, " (NACKs ", expected_abandons, "), console blocks abandoned ",
          console_abandons, "; the engined console drained at the end ", console_drained, crlf);
    bench.verdict("the console came up on its transmit engine, and drained at the end",
                  console_up && console_drained);
    bench.verdict("ten minutes of engined writes beside the console's engine: every status the "
                  "expected one, no hang, every report exact, no link failure, no channel left "
                  "enabled",
                  t.writes != 0u && t.bad_status == 0u && t.hangs == 0u && t.bad_report == 0u &&
                      t.link_fail == 0u && t.left_enabled == 0u);
    bench.verdict("only the NACKs' blocks abandoned, and none of the console's (its lines are "
                  "the host's to judge)",
                  i2c_abandons == expected_abandons && console_abandons == 0u);
}

} // namespace

// ---------------------------------------------------------------------------
// The vectors
// ---------------------------------------------------------------------------

extern "C" void SysTick_Handler() { brio::Ticker::tick(); }

extern "C" void SERCOM3_Handler() {
    if (client_live) {
        // The client's AMATCH as the wake-up (letter n): masked and left
        // standing for the polled loop that answers it.
        Client::enable_amatch_interrupt(false);
        client_wakes = static_cast<uint8_t>(client_wakes + 1u);
        return;
    }
    sercom3_entries = sercom3_entries + 1u;
    if (mode == Mode::engined) {
        if (I2cDma::isr()) {
            if (timed_dma_live) {
                brio::post<tr::TimedDmaBus>(brio::TransferDone{I2cDma::status()});
            } else {
                xfer_status = I2cDma::status();
                xfer_done = true;
            }
        }
        return;
    }
    if (I2cHw::isr()) {
        if (timed_ao_live) {
            brio::post<tl::TimedBus>(brio::TransferDone{I2cHw::status()});
        } else if (bus_ao_live) {
            isr_completions = isr_completions + 1;
            brio::post<kl::I2cArb>(brio::TransferDone{I2cHw::status()});
        } else {
            xfer_status = I2cHw::status();
            xfer_done = true;
        }
    }
}

/// Every owner of a channel in the one vector: the engined I2C host's
/// write (channel 1) and, in letter s, the console's (channel 0).
extern "C" void DMAC_Handler() {
    dmac_entries = dmac_entries + 1u;
    if (soak_console) {
        (void)SerialDma::dma_isr();
    }
    if (I2cDma::dma_isr()) {
        if (timed_dma_live) {
            brio::post<tr::TimedDmaBus>(brio::TransferDone{I2cDma::status()});
        } else {
            xfer_status = I2cDma::status();
            xfer_done = true;
        }
    }
}

extern "C" void SERCOM5_Handler() {
    if (soak_console) {
        (void)SerialDma::isr();
    } else {
        (void)Serial::isr();
    }
}

extern "C" void RTC_Handler() { benchsleep::backstop_isr(); }

int main() {
    SysClock::init();
    Serial::init(clock, 115200);
    Ticker::init(clock);
    brio::enable_interrupts();

    // GCLK_SERCOM_SLOW (channel shared by SERCOM0..4): 33.5.3 says
    // "these two clocks must be configured and enabled before using
    // the I2C" and only hedges the slow one to "certain functions" -
    // routed to generator 0 while nothing here uses the SMBus
    // time-outs it would pace.
    (void)GclkChannel::connect(Sercom<3>::gclk_slow_id(), 0);

    print(serial, crlf, crlf,
          "test_samc_i2c - SERCOM I2C (ch. 33) and util's bus vocabulary on its "
          "SECOND architecture",
          crlf);
    print(serial, "  SERCOM3 function C: PA22 PAD0 (SDA), PA23 PAD1 (SCL); the "
                  "desk's 1.5k node, both boards at 5 V",
          crlf);
    print(serial, "  peer: the other board running twi_peer, commanded in band "
                  "over the same two wires; BOTH "
                  "cores at 48 MHz - the clean pair took the glitch wall away "
                  "with the bundle (the comment at core_gen)",
          crlf);

    bench.peer_proof(ensure_link, peer_wire);

    bench.letter('a', "the block, its registers and the bus state machine", ta_block);
    bench.second_letter('b', "the command channel comes up (needs the peer)", tb_channel);
    bench.second_letter('c', "write, read and write-then-read (peer)",
                 tc_shapes);
    bench.second_letter('d', "THE VOCABULARY: NACKs as statuses, the reserved addresses refused (peer)",
                 td_nacks);
    bench.second_letter('e', "commanded clock stretching (peer)", te_stretch);
    bench.second_letter('f', "the three speeds, timed (peer)", tf_speeds);
    bench.second_letter('g', "the held wire: a busy bus refused at start() (peer)", tg_arbitration);
    bench.second_letter('h', "THE CLIENT ROLE: the peer's host writes here (peer)", th_client);
    bench.second_letter('i', "the stuck bus and unstick() (peer)", ti_unstick);
    bench.second_letter('j', "the SMBus time-outs: a hung bus as a STATUS (peer)",
                 tj_timeouts);
    bench.second_letter('k', "THE KERNEL: I2cBus over I2cHost, util unchanged (peer)",
                 tk_kernel);
    bench.second_letter('l', "THE TIMED BUS: a wedged tenure as a reply (peer)", tl_timed);
    bench.second_letter('m', "THE QUICK COMMAND: the R/W bit as the message, counted on SCL (peer)",
                 tm_quick);
    bench.second_letter('n', "THE ADDRESS-MATCH WAKE: IDLE, STANDBY with and without RUNSTDBY (peer)",
                 tn_wake);
    bench.second_letter('o', "TWO LIVE HOSTS: a START parked behind a real tenure, the race (peer)",
                 to_two_hosts);
    bench.second_letter('p', "THE ENGINE NAMED: writes on the transmit engine from one byte, what it "
                      "cannot carry, the refusal, the NACKs, a transfer error (peer)",
                 tp_engine);
    bench.second_letter('q', "THE PROTOCOL UNDER I2cEngine::dma: letters c, d and o again (peer)",
                 tq_under_dma);
    bench.second_letter('r', "THE TIMED BUS OVER AN ENGINED WRITE: recover() with a block in flight "
                             "(peer)",
                        tr_timed_engine);
    bench.letter('s', "THE SOAK: engined writes beside the console's engine, ten minutes (peer)",
                 ts_soak, false);
    bench.second_letter('w', "A RELEASED REQUESTER: the engined host gated with ENABLE set, its next "
                             "init() and first write (peer)",
                        tw_released);

    bench.menu();
    bench.prompt();
    for (;;) {
        uint8_t c;
        if (!Serial::read_byte(c)) continue;
        if (c == '\r' || c == '\n') continue;
        print(serial, static_cast<char>(c), crlf);
        if (c == '?') {
            bench.menu();
        } else {
            bench.handle(static_cast<char>(c));   // a key it does not hold answered by the bench
        }
        bench.prompt();
    }
}
