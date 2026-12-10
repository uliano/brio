// test_stm32f4_usb - the reference bench suite for the STM32F4's USB OTG
// controller in device mode (stm32f4/usb.hpp over RM0383 ch. 22) under
// the device stack (util/usb/device.hpp) and the CDC ACM class
// (util/usb/cdc.hpp): the core's own bring-up, the FIFO map, the
// enumeration a real host drives, the port as a byte transport.
//
// A test_<target>_<subject> suite is a menu of single-letter tests over
// the console, judged by brio's "ALL: N pass, M fail" grammar
// (util/testbench.hpp). It is a REFERENCE test.
//
// THE CONSOLE IS THE PROBE'S UART BRIDGE on USART1 (the black pill) or
// the ST-LINK's virtual COM port on USART3 (the 32F469IDISCOVERY); the
// board's own USB connector - the black pill's USB-C, the Discovery's
// micro-AB CN13 - goes to the host, which is the other end of every
// measure: Linux enumerates the device (the pid.codes test identity
// 1209:0001), binds cdc-acm, and the host letters talk to /dev/ttyACM*
// with pyserial.
//
// THE CLOCK IS NOT THE PART'S CEILING: the controller wants 48 MHz
// exactly on its own domain, which is the main PLL's Q output, and only
// some rates of a ladder divide to it - 96 MHz and not 100 from the
// black pill's 25 MHz crystal, 168 MHz and not 180 from the Discovery's
// 8 MHz one.
//
// What is exercised, letter by letter:
//   a  the controller and the enumeration, no host action needed: the
//      core out of reset and identified, the FIFO map, the pull-up down,
//      then the host does what a host does - the reset, the descriptors,
//      the address, the configuration - and the suite watches the state
//      reach CONFIGURED, with the setups and stalls counted
//   b  the FIFO budget and the claims that are refused: endpoint zero,
//      a control or isochronous type, a packet past 64, and the budget
//      spent - each answered false with nothing written
//   c  the core's state registers: the mode, the enumerated speed, the
//      session, the address the driver keeps because the field does not
//      read back (ES0287 2.12.6)
//   d  the control endpoint's tally: the descriptors' own sizes, the
//      setups the enumeration took, the stalls the rules ask for
//   e  the start-of-frame counter: a frame a millisecond, within the
//      host's and the crystal's tolerance and a frame of quantization
//   f  a reconnect through the soft disconnect: the pull-up dropped and
//      raised, the host's reset counted, the port configured again; the
//      release of the endpoints timed, and the driver's bulk OUT transfer
//      programmed again, not only the class's credit
//   g  suspend and resume: with the pull-up down there is no activity on
//      the lines, which is the suspend condition the chapter names
//   h  the clock gating of 22.8: the PHY clock stopped while suspended
//      and the port alive afterwards
//   i  the stall bits: endpoint zero's, a bulk endpoint's, and the
//      clear that puts the data toggle back
//
//   y  (HOST-ASSISTED, outside the all-key) ECHO: for ten seconds every
//      byte the host sends comes back; the host end judges it byte-exact
//   j  (host-assisted) HALTS AND CLEARS: for twelve seconds every byte the
//      host sends comes back while the host halts and clears the bulk IN
//      and OUT by control requests, with a packet in flight and a queue
//      behind it, the device writing into one halt and reading into
//      another; the host judges the bytes (none lost, repeated or out of
//      order), the device counts them and the halts it saw
//   w  (host-assisted) THE LINE CODING AND DTR: the values as they
//      stand, ten seconds for the host to change them, the values again
//   v  (host-assisted) THROUGHPUT, once the host has opened the port (DTR
//      up): the program side's masked window (util/usb/cdc_meter.hpp), three
//      seconds of the device pouring into the port, then two seconds
//      counting what the host pours in, its counting pattern judged in
//      order, the vector's entries and cycles of
//      each phase beside the rates, and the entries of each phase judged
//      against its packets: one a packet at least, a bounded number more
//      at most (the bounds are derived beside the verdicts)
//   x  (host-assisted) NAK FLOW CONTROL: the device stops reading for
//      two seconds while the host writes a counting pattern, then drains
//      it and checks every byte followed the last - what the host saw as
//      NAKs cost no byte
//   t  (host-assisted) THE ZERO-LENGTH PACKET: exactly 1024 bytes - a
//      whole number of full packets - poured out; the device judges its
//      side (the run handed over, the transmitter idle after the
//      zero-length packet), the host's script the run arriving whole and in
//      order inside its time-out
//   r  (host-assisted) THE BUS EVENTS UNDER A RUNNING ECHO: the device leaves
//      the bus and rejoins it, then the host resets the bus, sets the
//      configuration again and suspends and resumes the device, each with the
//      bulk pair armed and bytes in flight; the host judges the echo after
//      each event byte for byte, the device the time its release took, the
//      vector's longest entry and its bulk OUT transfer programmed whenever
//      the class holds receptions armed
//   k  (host-assisted) A CONTROL ANSWER THE HOST STOPPED WAITING FOR: the
//      controller's line masked 10 ms in every 20 while the host sends
//      requests with a 2 ms time-out; every answer after a time-out compared
//      byte for byte with the device's answer before it, the device counting
//      the late answers it withdrew at the next SETUP
//
// build: boards = f411ce,f469ni
// build: monitor_speed = 115200

#include <stdint.h>
#include <span>

#include "stm32f4/clock.hpp"
#include "stm32f4/delay.hpp"
#include "stm32f4/dwt.hpp"
#include "stm32f4/nvic.hpp"
#include "stm32f4/pin.hpp"
#include "stm32f4/platform.hpp"
#include "stm32f4/ticker.hpp"
#include "stm32f4/usart.hpp"
#include "stm32f4/usb.hpp"
#include "util/bench.hpp"
#include "util/print.hpp"
#include "util/test_wait.hpp"
#include "util/testbench.hpp"
#include "util/usb/cdc.hpp"
#include "util/usb/cdc_meter.hpp"
#include "util/usb/device.hpp"

namespace {

using namespace brio;

using P = Stm32f4Platform<>;
#if defined(STM32F469xx)
// 168 MHz from the 8 MHz crystal: the one rate of the F469's ladder whose
// VCO (336 MHz) divides to 48 MHz exactly (Q = 7); 180 MHz would leave the
// controller 45 MHz, and the reserve refuses it.
using SysClock = Clock<ClockSource::pll_hse, 168'000'000, 8'000'000>;
#else
using SysClock = Clock<ClockSource::pll_hse, 96'000'000, 25'000'000>;
#endif
constexpr SysClock clock;
static_assert(SysClock::usb_hz == otg_clock_hz, "this rate must give the controller 48 MHz");

#if defined(STM32F469xx)
constexpr UartPins console_pins{
    .tx = {'B', 10, PinFunction::af7},   // USART3 on the ST-LINK's VCP (UM1932 4.11)
    .rx = {'B', 11, PinFunction::af7},
};
constexpr uint8_t console_instance = 3;
#else
constexpr UartPins console_pins{
    .tx = {'A', 9, PinFunction::af7},
    .rx = {'A', 10, PinFunction::af7},
};
constexpr uint8_t console_instance = 1;
#endif
using Serial = Uart<console_instance, console_pins>;
constexpr Serial serial;
using Usb = UsbFs;

TestBench<Serial, 20> bench;

constexpr uint32_t cycles_per_us = SysClock::hz / 1'000'000u;

/// The DWT's cycle counter, started in main(). Every span here is a
/// difference of two cycle readings, converted to microseconds after the
/// subtraction: a microsecond count made by dividing a wrapping cycle
/// count would itself wrap at 2^32 / 96 or / 168, every 45 or 26 s, and a
/// span across that point would read four billion. The longest window,
/// 11 s, is under half the counter's wrap at either rate (22 s at
/// 96 MHz, 12.8 s at 168 MHz).
struct Ruler {
    static uint32_t now() { return CycleCounter::now(); }
    static constexpr uint32_t hz() { return SysClock::hz; }
};
static_assert(CycleRuler<Ruler>);

/// The class's platform, its guard timed while letter v measures the
/// program side's masked window (util/usb/cdc_meter.hpp): a load and a
/// branch at each end of a guard otherwise, and nothing in the vector.
using CdcPlatform = MeteredGuard<P, Ruler>;
/// The vector's cost, letter v's: one meter around the stack's body.
IsrMeter<Ruler> usb_meter;
/// The vector's longest entry in ruler cycles, letter r's: what a bus reset
/// or a SET_CONFIGURATION holds every other interrupt off for. Two ruler
/// reads and a compare in the vector, outside the meter's stamps.
volatile uint32_t usb_longest = 0;

using Port = UsbCdcAcm<Usb, CdcPlatform, 0, 1, 2, 2048, 512>;

struct Descriptors {
    static constexpr auto device =
        usb_device_descriptor({.vendor_id = 0x1209, .product_id = 0x0001, .device_class = 2});
    static constexpr auto configuration =
        usb_concat(usb_configuration_head(9 + Port::descriptor_bytes, Port::interface_count),
                   Port::descriptors);
    static constexpr auto language = usb_language_descriptor();
    static constexpr auto manufacturer = usb_string_descriptor("brio");
    static constexpr auto product = usb_string_descriptor("test_stm32f4_usb");
    static constexpr auto serial_number = usb_string_descriptor("bench");
    static std::span<const uint8_t> string(uint8_t index) {
        switch (index) {
        case 0: return language;
        case 1: return manufacturer;
        case 2: return product;
        case 3: return serial_number;
        default: return {};
        }
    }
};
using Device = UsbDevice<Usb, Descriptors, Port>;

// ---- the ruler ----------------------------------------------------------------
const char* state_name(UsbDeviceState s) {
    switch (s) {
    case UsbDeviceState::detached: return "detached";
    case UsbDeviceState::defaulted: return "default";
    case UsbDeviceState::addressed: return "addressed";
    case UsbDeviceState::configured: return "configured";
    }
    return "?";
}

/// Wait for the device to reach CONFIGURED; the microseconds it took, or
/// 0 on a timeout.
uint32_t wait_configured(uint32_t budget_us) {
    const std::optional<uint32_t> took =
        brio::cycles_until<Ruler>([] { return Device::configured(); }, budget_us);
    return took ? *took / cycles_per_us : 0u;
}

/// The host's port opened: DTR raised by the open (pyserial raises it),
/// waited up to ten seconds, then 100 ms for the host's own start. A letter
/// that pours before the open counts the host's start in its window and
/// understates the device.
bool wait_host_open() {
    if (!wait_until<Ruler>([] { return Port::dtr(); }, 10'000'000u)) {
        return false;
    }
    spin_us<Ruler>(100'000u);
    return true;
}

/// Give the host a second after it has configured the device, before a letter
/// drops the pull-up for a fraction of one. A host still busy with the
/// device it has just enumerated can miss so short a detach: on a root port
/// of an AMD 500-series controller 200 ms begun some 40 ms after the
/// configuration left no trace in the kernel's log and no bus reset followed,
/// on most runs; a second later each of ten was seen.
void settle_host() { spin_us<Ruler>(1'000'000u); }

/// A host letter's clean start: whatever a previous letter left in the
/// rings is dropped, so the counts are this letter's own.
void settle_port() {
    // A second at most; a host that keeps sending past it shows in the
    // letter's own byte counts, so the answer is dropped.
    (void)brio::wait_until<Ruler>(
        [] {
            uint8_t b = 0;
            return !Port::read_byte(b) && Port::tx_idle();
        },
        1'000'000);
}

/// The controller and the stack from nothing: what letter a does and what
/// every letter that detaches the device does to put it back.
uint32_t bring_up(uint32_t budget_us) {
    Device::stop();
    Usb::release();
    if (!Usb::init(clock)) {
        return 0;
    }
    Device::start();
    return wait_configured(budget_us);
}

bool usb_up = false;

/// The core's state at the last run-out of a disabling sequence, printed by
/// letters f and r when one happened: which wait, the endpoint, GINTSTS, the
/// endpoint's control and flag words, DSTS and the receive FIFO's top status
/// word (Usb::last_runout()).
void print_runouts(const char* which, std::span<const OtgRunOut> list) {
    constexpr const char* waits[] = {"none", "IN NAK (INEPNE)", "IN disable (EPDISD)",
                                     "global OUT NAK (GONAKEFF)", "OUT disable (EPDISD)",
                                     "receive FIFO flush (RXFFLSH)"};
    print(serial, "  ", which, " run-outs, in order: ", static_cast<uint32_t>(list.size()), crlf);
    for (const OtgRunOut& r : list) {
        const uint8_t w = static_cast<uint8_t>(r.wait);
        print(serial, "    ", w < 6u ? waits[w] : "?", " on endpoint ", r.endpoint, ", GINTSTS ",
              hex(r.gintsts), ", control ", hex(r.ctl), ", flags ", hex(r.flags), ", DSTS ", hex(r.dsts),
              ", receive FIFO top ", hex(r.rx_top), crlf);
    }
}
void print_runout() { print_runouts("the last release's", Usb::release_runouts()); }

// =============================================================================
// a - the controller, and the host enumerating the device
// =============================================================================
void ta_enumerate() {
    Device::stop();
    Usb::release();
    const uint32_t t0 = Ruler::now();
    usb_up = Usb::init(clock);
    const uint32_t init_us = (Ruler::now() - t0) / cycles_per_us;
    print(serial, "  init: ", usb_up ? "ok" : "FAILED", " in ", init_us, " us; core id ",
          hex(Usb::core_id()), ", device mode=", Usb::in_device_mode(), ", session valid=",
          Usb::session_valid(), ", pulled up=", Usb::pulled_up(), crlf);
    bench.verdict("the core comes up in device mode with its identifier readable and the pull-up "
                  "still down (the stack raises it)",
                  usb_up && Usb::in_device_mode() && Usb::core_id() != 0u && !Usb::pulled_up());
    print(serial, "  FIFO RAM: ", Usb::fifo_words, " words, receive ", Usb::rx_words,
          ", endpoint zero's transmit ", Usb::ep0_tx_words, ", spoken for ", Usb::fifo_words_used(),
          ", endpoints ", Usb::endpoint_count, ", OUT slots ", Usb::out_slots, crlf);
    bench.verdict("the FIFO map fits the core's dedicated RAM with room left for the class's "
                  "transmit FIFOs",
                  Usb::fifo_words_used() == Usb::rx_words + Usb::ep0_tx_words &&
                      Usb::fifo_words_used() < Usb::fifo_words);
    bench.verdict("the descriptors: the device's 18 bytes, the configuration's 67 (two interfaces, "
                  "three endpoints), four strings",
                  Descriptors::device.size() == 18u && Descriptors::configuration.size() == 67u &&
                      Descriptors::configuration[4] == 2u && Descriptors::string(3).size() == 12u &&
                      Descriptors::string(4).empty());

    const uint32_t stalls_before = Device::stalls();
    const uint32_t setups_before = Device::setups();
    Device::start();
    const uint32_t took = wait_configured(3'000'000u);
    print(serial, "  start(): pull-up=", Usb::pulled_up(), "; the host took ", took,
          " us to configure: state=", state_name(Device::state()), " address=", Device::address(),
          " resets=", Device::resets(), " enumerations=", Usb::enumerations(),
          " setups=", Device::setups(), " stalls=", Device::stalls(),
          " last request=", Device::last_request(), " frame=", Usb::frame(), crlf);
    bench.verdict("start() raises the pull-up and the host enumerates the device to CONFIGURED "
                  "within three seconds",
                  Usb::pulled_up() && took != 0u && Device::configured());
    bench.verdict("the host reset the bus at least once, the core saw the reset end, and a "
                  "non-zero address was assigned",
                  Device::resets() >= 1u && Usb::enumerations() >= 1u && Device::address() != 0u);
    bench.verdict("enumeration took at least the four requests a host must make, and the stall "
                  "counter is small (a device qualifier or a string the device has not are stalled "
                  "by the rules)",
                  Device::setups() - setups_before >= 4u && Device::stalls() - stalls_before <= 8u);
    bench.verdict("the port is configured with its bulk OUT armed and nothing in flight",
                  Port::configured() && Port::out_armed() && !Port::in_armed() && Port::tx_idle());
    print(serial, "  after the class: spoken for ", Usb::fifo_words_used(), " of ", Usb::fifo_words,
          " words; the bulk OUT holds ", Usb::out_armed(2), " packets armed; receive entries ",
          Usb::rx_entries(), ", FIFO waits ", Usb::fifo_waits(), ", timeouts ", Usb::timeouts(),
          ", mode mismatches ", Usb::mode_mismatches(), crlf);
    bench.verdict("the class's three endpoints took their transmit FIFOs out of the budget",
                  Usb::fifo_words_used() > Usb::rx_words + Usb::ep0_tx_words &&
                      Usb::fifo_words_used() <= Usb::fifo_words);
    bench.verdict("no mode mismatch and no control-IN timeout during the enumeration",
                  Usb::mode_mismatches() == 0u && Usb::timeouts() == 0u);
}

// =============================================================================
// b - the FIFO budget, and the claims that are refused
// =============================================================================
void tb_budget() {
    Device::stop();
    Usb::release();
    const bool up = Usb::init(clock);
    const uint16_t at_rest = Usb::fifo_words_used();

    const bool zero_refused = !Usb::configure_endpoint(usb_ep_in(0), UsbEndpointType::bulk, 64);
    const bool control_refused = !Usb::configure_endpoint(usb_ep_in(1), UsbEndpointType::control, 64);
    const bool iso_refused =
        !Usb::configure_endpoint(usb_ep_in(1), UsbEndpointType::isochronous, 64);
    const bool wide_refused = !Usb::configure_endpoint(usb_ep_in(1), UsbEndpointType::bulk, 65);
    const bool past_last_refused =
        !Usb::configure_endpoint(usb_ep_in(Usb::endpoint_count), UsbEndpointType::bulk, 64);
    print(serial, "  at rest ", at_rest, " words; refusals: endpoint zero=", zero_refused,
          " control=", control_refused, " isochronous=", iso_refused, " 65 bytes=", wide_refused,
          " past the last endpoint=", past_last_refused, crlf);
    bench.verdict("a claim on endpoint zero, of a control or isochronous type, of a packet past "
                  "64 bytes, or on an endpoint number this core has not, is refused",
                  zero_refused && control_refused && iso_refused && wide_refused &&
                      past_last_refused);
    bench.verdict("a refused claim spends none of the budget", Usb::fifo_words_used() == at_rest);

    // Every IN endpoint this core has, claimed in turn: each takes its
    // own slice, and the sum is what the readback says.
    uint8_t taken = 0;
    for (uint8_t n = 1; n < Usb::endpoint_count; ++n) {
        if (Usb::configure_endpoint(usb_ep_in(n), UsbEndpointType::bulk, 64)) {
            ++taken;
        }
    }
    print(serial, "  ", taken, " IN endpoints claimed: ", Usb::fifo_words_used(), " words of ",
          Usb::fifo_words, crlf);
    bench.verdict("each IN endpoint takes one packet's worth of words - the register's minimum of "
                  "16 - out of the budget",
                  taken == Usb::endpoint_count - 1u &&
                      Usb::fifo_words_used() == at_rest + 16u * taken);
    Usb::deconfigure_endpoints();
    bench.verdict("deconfigure_endpoints gives every slice back", Usb::fifo_words_used() == at_rest);

    const uint32_t took = bring_up(3'000'000u);
    print(serial, "  brought up again in ", took, " us, state=", state_name(Device::state()), crlf);
    bench.verdict("the controller and the port come back after the poking (a first)",
                  up && took != 0u && Port::configured());
}

// =============================================================================
// c - the core's state registers
// =============================================================================
void tc_state() {
    if (!Device::configured()) {
        bench.verdict("the device is configured (run a first)", false);
        return;
    }
    print(serial, "  mode=", Usb::in_device_mode() ? "device" : "host",
          " enumerated speed=", Usb::enumerated_speed(), " suspended=", Usb::suspended(),
          " erratic=", Usb::erratic_error(), " session valid=", Usb::session_valid(),
          " address=", Usb::address(), " (stack ", Device::address(), ")", crlf);
    bench.verdict("the core is a full-speed device, awake, with no erratic error",
                  Usb::in_device_mode() && Usb::enumerated_speed() == 3u && !Usb::suspended() &&
                      !Usb::erratic_error());
    bench.verdict("the VBUS pad is given away, so the core takes a session as valid at all times",
                  Usb::session_valid());
    bench.verdict("the address the driver keeps agrees with the stack's - the register's own field "
                  "is never read, because ES0287 2.12.6 says it does not read back",
                  Usb::address() == Device::address() && Usb::address() != 0u);
    print(serial, "  counters: receive entries ", Usb::rx_entries(), ", FIFO waits ",
          Usb::fifo_waits(), ", stalls ", Usb::stalls(), ", timeouts ", Usb::timeouts(),
          ", setup overruns ", Usb::setup_overruns(), ", early suspends ", Usb::early_suspends(),
          ", sessions ", Usb::sessions(), ", OTG events ", Usb::otg_events(), crlf);
    bench.verdict("the receive FIFO carried at least one entry per setup packet plus its stage-done "
                  "word",
                  Usb::rx_entries() >= 2u * Device::setups());
}

// =============================================================================
// d - the control endpoint's tally
// =============================================================================
void td_control() {
    if (!Device::configured()) {
        bench.verdict("the device is configured (run a first)", false);
        return;
    }
    const UsbSetup s = Usb::setup();
    print(serial, "  the last setup packet: type ", hex(s.request_type), " request ", s.request,
          " value ", hex(s.value), " index ", s.index, " length ", s.length, crlf);
    bench.verdict("the last setup packet the core delivered is a whole one (the eight bytes came "
                  "out of the receive FIFO as one entry)",
                  Device::setups() > 0u && s.request == Device::last_request());
    print(serial, "  the stack: resets ", Device::resets(), " setups ", Device::setups(),
          " stalls ", Device::stalls(), " suspends ", Device::suspends(), " resumes ",
          Device::resumes(), crlf);
    bench.verdict("the configuration the host chose is the one and only one this device offers",
                  Device::state() == UsbDeviceState::configured &&
                      Descriptors::configuration[5] == 1u);
    bench.verdict("the device descriptor states one configuration and a 64-byte control endpoint",
                  Descriptors::device[7] == 64u && Descriptors::device[17] == 1u);
}

// =============================================================================
// e - the start-of-frame counter
// =============================================================================
void te_frames() {
    if (!Device::configured()) {
        bench.verdict("the device is configured (run a first)", false);
        return;
    }
    const uint16_t f0 = Usb::frame();
    const uint32_t t0 = Ruler::now();
    brio::spin_us<Ruler>(100'000);
    const uint32_t span = (Ruler::now() - t0) / cycles_per_us;
    // Eleven bits at full speed: the count passes from 2047 to 0.
    const uint16_t frames = static_cast<uint16_t>((Usb::frame() - f0) & 0x7FFu);
    // THE BOUND, DERIVED. The host starts a frame every 1 ms within 500 ppm
    // (USB 2.0 7.1.12); the ruler counts this chip's crystal, which the
    // device's own 12 Mb/s holds within 2500 ppm (7.1.11). So over the
    // measured span the frames are span / 1000 within 0.3 %, and the two
    // reads of the counter, each anywhere inside its frame, add one frame
    // either way: 98 to 102 over 100 000 us.
    const uint32_t lo = static_cast<uint32_t>((static_cast<uint64_t>(span) * 997u) / 1'000'000u) - 1u;
    const uint32_t hi =
        static_cast<uint32_t>((static_cast<uint64_t>(span) * 1003u + 999'999u) / 1'000'000u) + 1u;
    print(serial, "  ", frames, " frames in ", span, " us (", f0, " -> ", Usb::frame(), "), ", lo,
          " to ", hi, " allowed", crlf);
    bench.verdict("the host's start-of-frame counter advances a frame a millisecond, within the "
                  "two clocks' tolerance and a frame of quantization",
                  frames >= lo && frames <= hi);
}

// =============================================================================
// f - a reconnect through the soft disconnect
// =============================================================================
void tf_reconnect() {
    if (!Device::configured()) {
        bench.verdict("the device is configured (run a first)", false);
        return;
    }
    const uint32_t resets = Device::resets();
    const uint8_t address = Device::address();
    const uint8_t armed_before = Usb::out_armed(2);
    const uint32_t runouts_before = Usb::disable_runouts();
    // stop() from main context, timed: it drops the pull-up and releases
    // every endpoint, the bulk OUT among them armed (a configured port
    // always holds receptions armed).
    const uint32_t t_stop = Ruler::now();
    Device::stop();
    const uint32_t stop_us = (Ruler::now() - t_stop) / cycles_per_us;
    brio::spin_us<Ruler>(500'000);
    print(serial, "  the pull-up down for 500 ms: state=", state_name(Device::state()),
          " suspended=", Usb::suspended(), "; stop() took ", stop_us, " us with ", armed_before,
          " OUT packets armed; start() again...", crlf);
    Device::start();
    const uint32_t took = wait_configured(3'000'000u);
    print(serial, "  resets ", resets, " -> ", Device::resets(), ", address ", address, " -> ",
          Device::address(), ", configured in ", took, " us, state=", state_name(Device::state()),
          "; the bulk OUT: the class's armed=", Port::out_armed(), ", the driver's transfer holds ",
          Usb::out_armed(2), " packets", crlf);
    bench.verdict("dropping the pull-up detaches the device; raising it brings the host's bus reset "
                  "(counted) and a fresh enumeration",
                  Device::resets() > resets && took != 0u);
    // THE BOUND, DERIVED. stop() drops the pull-up first, so no
    // transaction is on the wire while deconfigure_endpoints() disables the
    // three IN and three OUT endpoints and flushes the transmit FIFOs: each
    // wait is the core's own reaction, and even one transaction in flight
    // would end within a 64-byte packet and its handshake, about 50 us at
    // 12 Mbit/s - six of them 0.3 ms. A disable that runs its bound out
    // spins flag_spins = 200 000 turns, each at least one AHB2 register
    // load, a test and a branch (4 cycles at the least; the release
    // listing's loop is five instructions, the peripheral load and a taken
    // branch among them): 800 000 cycles, 8.3 ms at 96 MHz. 1 ms lies
    // between the two.
    print(serial, "  disable run-outs ", runouts_before, " -> ", Usb::disable_runouts(),
          ", released packets dropped ", Usb::released_packets(), crlf);
    if (Usb::disable_runouts() != runouts_before) {
        print_runout();
    }
    bench.verdict("stop() released the endpoints in under 1 ms and no wait of RM0383 22.17.6's "
                  "disabling sequences ran its bound out (Usb::disable_runouts())",
                  stop_us < 1'000u && Usb::disable_runouts() == runouts_before);
    // The class's out_armed() is the credit it handed the driver;
    // Usb::out_armed(2) is the transfer the driver actually programmed. An
    // OUT endpoint whose enable never fell takes the credit and programs
    // nothing (rearm_out() refuses while EPENA stands), so the host is
    // NAKed for ever while the class believes it is armed.
    bench.verdict("the port is configured again, the class holding receptions armed AND the "
                  "driver's bulk OUT transfer programmed for them (Usb::out_armed(2))",
                  Port::configured() && Port::out_armed() && Usb::out_armed(2) != 0u);
}

// =============================================================================
// g - suspend and resume
// =============================================================================
void tg_suspend() {
    if (!Device::configured()) {
        bench.verdict("the device is configured (run a first)", false);
        return;
    }
    settle_host();
    const uint32_t suspends = Device::suspends();
    const uint32_t early = Usb::early_suspends();
    // DETACHED IS NOT SUSPENDED. With the pull-up down the core is off
    // the bus and its suspend detector with it; the suspend condition
    // 22.16.4 names is an idle bus the device is still ATTACHED to.
    Device::stop();
    Stopwatch<Ruler> sw;
    sw.start();
    uint32_t detached_us = 0;
    while (sw.elapsed() < brio::us_cycles<Ruler>(200'000)) {
        if (Usb::suspended() && detached_us == 0u) {
            detached_us = sw.elapsed() / cycles_per_us;
        }
    }
    print(serial, "  the pull-up down for 200 ms: SUSPSTS after ", detached_us,
          " us (0 = never), early suspends ", early, " -> ", Usb::early_suspends(), crlf);
    bench.verdict("a detached core reports no suspend: the condition is an idle bus the device is "
                  "still attached to",
                  detached_us == 0u && Usb::early_suspends() == early);

    // ATTACHED AND IGNORED IS SUSPENDED, and that is the window this
    // letter measures: the host takes some hundreds of milliseconds to
    // notice the pull-up and reset the bus, and until it does the lines
    // are idle with the device on them. Three milliseconds of that is
    // the early suspend, three more the suspend itself.
    sw.start();
    Device::start();
    uint32_t suspended_us = 0;
    uint32_t left_us = 0;
    while (sw.elapsed() < brio::us_cycles<Ruler>(3'000'000)) {
        if (suspended_us == 0u && Usb::suspended()) {
            suspended_us = sw.elapsed() / cycles_per_us;
        } else if (suspended_us != 0u && left_us == 0u && !Usb::suspended()) {
            left_us = sw.elapsed() / cycles_per_us;
        }
        if (Device::configured()) {
            break;
        }
    }
    const uint32_t took = sw.elapsed() / cycles_per_us;
    print(serial, "  the pull-up up: SUSPSTS at ", suspended_us, " us, gone at ", left_us,
          " us, configured at ", took, " us; early suspends ", early, " -> ",
          Usb::early_suspends(), ", stack suspends ", suspends, " -> ", Device::suspends(), crlf);
    bench.verdict("attached to a bus that is not talking to it yet, the core counts the idleness "
                  "and enters the suspended state, reporting the early suspend and the suspend",
                  suspended_us != 0u && Usb::early_suspends() > early &&
                      Device::suspends() > suspends);
    bench.verdict("the host's bus reset takes the core out of the suspended state and the port is "
                  "configured again",
                  left_us != 0u && !Usb::suspended() && Device::configured() && Port::configured());
}

// =============================================================================
// h - the clock gating of 22.8
// =============================================================================
void th_gating() {
    if (!Device::configured()) {
        bench.verdict("the device is configured (run a first)", false);
        return;
    }
    // 22.8 allows the gating while the bus is SUSPENDED, and letter g
    // shows where that state can be had with no host to ask for it: in
    // the window between the pull-up going up and the host noticing it,
    // the device is on an idle bus and the core suspends after six
    // milliseconds. The gate goes on there.
    settle_host();
    Device::stop();
    brio::spin_us<Ruler>(100'000);
    Device::start();
    // Six milliseconds of idle bus suspend the core; 100 ms is the
    // time-out, and the verdict below judges the state read after it.
    (void)brio::wait_until<Ruler>([] { return Usb::suspended(); }, 100'000);
    const bool suspended = Usb::suspended();
    const bool phy_awake_before = !Usb::phy_suspended();
    Usb::gate_clocks(true);
    const std::optional<uint32_t> asleep =
        brio::cycles_until<Ruler>([] { return Usb::phy_suspended(); }, 10'000);
    // 0 = never; a PHY that reports at once still reads a microsecond.
    const uint32_t asleep_us = asleep ? *asleep / cycles_per_us + 1u : 0u;
    Usb::gate_clocks(false);
    print(serial, "  suspended=", suspended, ", PHY awake before the gate=", phy_awake_before,
          ", PHY suspended ", asleep_us, " us after it (0 = never)", crlf);
    bench.verdict("the PHY clock stopped while the bus is suspended, and the core reports the PHY "
                  "suspended",
                  suspended && phy_awake_before && asleep_us != 0u);
    brio::spin_us<Ruler>(1'000);
    const bool awake = !Usb::phy_suspended();
    const uint32_t took = wait_configured(3'000'000u);
    print(serial, "  ungated: PHY awake=", awake, ", configured in ", took, " us", crlf);
    bench.verdict("the clocks back on and the host enumerates the device through the same window",
                  awake && took != 0u && Port::configured());
}

// =============================================================================
// i - the stall bits
// =============================================================================
void ti_stall() {
    if (!Device::configured()) {
        bench.verdict("the device is configured (run a first)", false);
        return;
    }
    const uint32_t before = Usb::stalls();
    Usb::stall(usb_ep_in(2), true);
    const bool in_stalled = Usb::stalled(usb_ep_in(2));
    Usb::stall(usb_ep_out(2), true);
    const bool out_stalled = Usb::stalled(usb_ep_out(2));
    print(serial, "  the bulk pair stalled: IN=", in_stalled, " OUT=", out_stalled, ", counter ",
          before, " -> ", Usb::stalls(), crlf);
    bench.verdict("a stall stands on both directions of a bulk endpoint and is readable back",
                  in_stalled && out_stalled && Usb::stalls() == before + 2u);
    Usb::stall(usb_ep_in(2), false);
    Usb::stall(usb_ep_out(2), false);
    const bool cleared = !Usb::stalled(usb_ep_in(2)) && !Usb::stalled(usb_ep_out(2));
    bench.verdict("clearing it puts both directions back", cleared);

    // Endpoint zero's stall is the one the silicon clears itself, on the
    // next setup token; a host that keeps talking to this port will send
    // one within milliseconds.
    Usb::stall(usb_ep_in(0), true);
    Usb::stall(usb_ep_out(0), true);
    const bool ep0_stalled = Usb::stalled(usb_ep_in(0));
    print(serial, "  endpoint zero stalled: ", ep0_stalled, crlf);
    bench.verdict("endpoint zero takes a stall on both directions", ep0_stalled);
    Usb::stall(usb_ep_in(0), false);
    Usb::stall(usb_ep_out(0), false);

    const uint32_t took = bring_up(3'000'000u);
    print(serial, "  brought up again in ", took, " us", crlf);
    bench.verdict("the port comes back after the poking", took != 0u && Port::configured());
}

// =============================================================================
// y - echo (host-assisted)
// =============================================================================
void ty_echo() {
    if (!Device::configured()) {
        bench.verdict("the device is configured (run a first)", false);
        return;
    }
    settle_port();
    print(serial, "  echoing every byte for 10 s: send a stream on the port now", crlf);
    const uint32_t rx0 = Port::rx_bytes();
    const uint32_t tx0 = Port::tx_bytes();
    Stopwatch<Ruler> sw;
    sw.start();
    uint32_t echoed = 0;
    uint8_t buf[64];
    // The write loop ends with the window too: a host that stops reading
    // leaves write_bulk() with no room, and the bytes it did not take are
    // the shortfall the verdict counts.
    const uint32_t window = brio::us_cycles<Ruler>(10'000'000);
    while (sw.elapsed() < window) {
        uint32_t n = 0;
        while (n < sizeof buf && Port::read_byte(buf[n])) {
            ++n;
        }
        uint32_t written = 0;
        while (written < n && sw.elapsed() < window) {
            written += Port::write_bulk(std::span<const uint8_t>(buf + written, n - written));
        }
        echoed += n;
    }
    // The last packets out, a second more at most; the counts judge it.
    (void)brio::wait_until<Ruler>([] { return Port::tx_idle(); }, 1'000'000);
    print(serial, "  echoed ", echoed, " bytes (received ", Port::rx_bytes() - rx0, ", sent ",
          Port::tx_bytes() - tx0, "), overruns ", Port::rx_overruns(), ", FIFO waits ",
          Usb::fifo_waits(), crlf);
    bench.verdict("every byte received went back, no overrun (the host end judges the bytes)",
                  echoed > 0u && Port::rx_bytes() - rx0 == echoed &&
                      Port::tx_bytes() - tx0 == echoed && Port::rx_overruns() == 0u);
}

// =============================================================================
// j - halts and clears over a running echo (host-assisted)
// =============================================================================
void tj_halts() {
    if (!Device::configured()) {
        bench.verdict("the device is configured (run a first)", false);
        return;
    }
    settle_port();
    print(serial, "  echoing for 12 s while the host halts and clears the bulk pair: start the halt script now", crlf);
    const CdcHaltEcho seen = cdc_halt_echo<Port, Usb, Device, 2, 2, Ruler>(12);
    print_halt_echo(serial, seen);
    bench.verdict("every byte received went back through the halts, both directions were seen halted, and the stack "
                  "stalled no request (the host end judges the bytes)",
                  seen.whole() && Port::rx_overruns() == 0u);
}

// =============================================================================
// w - the line coding and DTR (host-assisted)
// =============================================================================
void tw_line() {
    if (!Device::configured()) {
        bench.verdict("the device is configured (run a first)", false);
        return;
    }
    const UsbLineCoding before = Port::line_coding();
    const uint32_t changes = Port::coding_changes();
    const uint32_t states = Port::line_state_changes();
    print(serial, "  now: ", before.baud, "/", before.data_bits, "/", before.parity, "/",
          before.stop_bits, " dtr=", Port::dtr(),
          "; 10 s for the host to open the port at another rate and raise DTR", crlf);
    brio::spin_us<Ruler>(10'000'000);
    const UsbLineCoding after = Port::line_coding();
    print(serial, "  then: ", after.baud, "/", after.data_bits, "/", after.parity, "/",
          after.stop_bits, " dtr=", Port::dtr(), " rts=", Port::rts(), " coding changes ", changes,
          " -> ", Port::coding_changes(), ", line state changes ", states, " -> ",
          Port::line_state_changes(), crlf);
    bench.verdict("the host's SET_LINE_CODING landed through the control data stage and reads back",
                  Port::coding_changes() > changes);
    bench.verdict("the host's SET_CONTROL_LINE_STATE landed: DTR raised",
                  Port::line_state_changes() > states && Port::dtr());
}

// =============================================================================
// v - throughput (host-assisted)
// =============================================================================
void tv_throughput() {
    if (!Device::configured()) {
        bench.verdict("the device is configured (run a first)", false);
        return;
    }
    settle_port();
    print(serial, "  device -> host for 3 s, from the port's open: read it now", crlf);
    if (!wait_host_open()) {
        bench.verdict("the host opens the port (DTR) within ten seconds", false);
        return;
    }
    uint8_t pattern[64];
    uint8_t next = 0;
    const CdcLaunchCosts launch = cdc_launch_costs<Port, CdcPlatform, Ruler>(next);
    print_launch_costs(serial, launch);
    bench.verdict("every launching write was taken whole; a packet that lies in one run of the ring took one guard, a "
                  "wrapped one two, each as the ring's byte position foretold, and both were met",
                  launch.all_taken && launch.as_placed && launch.in_run.writes != 0u && launch.wrapped.writes == launch.must_wrap &&
                      launch.wrapped.writes != 0u && launch.in_run.writes + launch.wrapped.writes == 32u);
    const uint32_t tx0 = Port::tx_bytes();
    const uint32_t waits0 = Usb::fifo_waits();
    const uint32_t empty0 = Usb::in_empty_tokens();
    const uint32_t in_entries0 = usb_meter.count();
    const uint32_t in_cycles0 = usb_meter.cycles();
    Stopwatch<Ruler> sw;
    sw.start();
    const uint32_t pour = brio::us_cycles<Ruler>(3'000'000);
    while (sw.elapsed() < pour) {
        for (uint8_t i = 0; i < 64u; ++i) {
            pattern[i] = next++;
        }
        uint32_t written = 0;
        while (written < 64u && sw.elapsed() < pour) {
            written += Port::write_bulk(std::span<const uint8_t>(pattern + written, 64u - written));
        }
    }
    // The last packets out, a second more at most; the count judges it.
    const bool flushed = brio::wait_until<Ruler>([] { return Port::tx_idle(); }, 1'000'000);
    const uint32_t sent = Port::tx_bytes() - tx0;
    const uint32_t in_entries = usb_meter.count() - in_entries0;
    const uint32_t in_cycles = usb_meter.cycles() - in_cycles0;
    const uint32_t waits = Usb::fifo_waits() - waits0;
    print(serial, "  sent ", sent, " bytes in 3 s: ", sent / 3000u, " KB/s",
          flushed ? "" : "; the host left the last packet untaken", "; completions finding an IN token "
          "met an empty FIFO (ITTXFE) ", Usb::in_empty_tokens() - empty0, " of ", (sent + 63u) / 64u,
          " packets", crlf);
    print_vector_cost(serial, sent, in_entries, in_cycles);
    bench.verdict("the device pours more than 100 KB/s into the port", sent > 300'000u);
    // THE VECTOR'S COUNT OVER THE POUR, against `in_packets`, the
    // (sent + 63) / 64 the line above prints: no packet carries more than
    // 64 bytes, so the pour took that many packets at the least.
    //
    // At least one entry a packet - the bound that matters, which a meter
    // counting nothing fails. submit_in() programs the bulk IN for one
    // packet a transfer, so each packet ends in its own XFRC, and the class
    // hands the endpoint its next packet only once take_events() has read
    // and cleared the last XFRC (stm32f4/usb.hpp) - in the entry that
    // served it, or from the program once the port is idle: no entry can
    // see two completions of it. A 64-byte packet also holds
    // the wire 45.5 us at the least (546 bit times at 12 Mbit/s: sync, PID,
    // 512 data bits, CRC16, end of packet) against the body's 8.4 us (806
    // cycles at 96 MHz on the STM32F411CE, the highest mean of a run
    // measured), so in practice no completion even waits behind another.
    // The window opens on an idle port (cdc_launch_costs() waits for it)
    // and is judged only when it closed on tx_idle(), the last completion
    // inside it.
    //
    // At most 6 more, and one for each packet held for FIFO room. The pour
    // is exactly `in_packets` while the ring holds a packet at every
    // completion but the last, which it does: the program refills it 64
    // bytes at a time, a write_bulk() whose least is 7.6 us or less (the
    // launch line's 673 to 730 cycles on the STM32F411CE), and that with
    // the body's 8.4 us fits inside a packet's 45.5 us. Then the
    // zero-length packet that closes a pour ending on a full packet (1), a
    // launch packet and its zero-length one still in flight at the start
    // if the host took longer than cdc_launch_costs()'s last wait (2), and
    // one control transfer a host may send unasked: setup, data and status
    // (3). A packet submit_in() found no FIFO room for waits for the
    // FIFO-empty interrupt, one entry more, which fifo_waits() counts; the
    // endpoint's FIFO is 16 words, a whole packet, and every packet is
    // submitted after the last one left it, so none is expected.
    const uint32_t in_packets = (sent + 63u) / 64u;
    bench.verdict("the vector entered once for each packet poured, and at most 6 times more besides the "
                  "packets held for FIFO room",
                  flushed && in_packets != 0u && in_entries >= in_packets && in_entries <= in_packets + 6u + waits);

    print(serial, "  host -> device: write the port now, the two seconds count from the first byte",
          crlf);
    uint8_t b = 0;
    // Five seconds for the host's first byte; a host that never writes
    // leaves the count the verdict judges at zero.
    (void)brio::wait_until<Ruler>([&b] { return Port::read_byte(b); }, 5'000'000);
    // The meter read before the byte count: an entry between the two is
    // counted with no bytes, never bytes with no entry.
    const uint32_t out_entries0 = usb_meter.count();
    const uint32_t out_cycles0 = usb_meter.cycles();
    const uint32_t rx0 = Port::rx_bytes();
    uint32_t drained = 0;
    // THE ORDER, AS LETTER x JUDGES IT. The host pours a counting pattern
    // modulo 256 (4096-byte blocks, a whole number of laps, so the stream
    // runs on across blocks; a write it cuts short or the output it
    // discards at its end cuts only the stream's tail), so every byte is
    // one above the last: a packet lost, repeated or moved breaks the
    // count - one of 64 bytes always, a run of a whole number of 256-byte
    // laps alone would alias, which this pattern cannot tell.
    uint8_t expected = static_cast<uint8_t>(b + 1u);
    uint32_t breaks = 0;
    uint32_t first_break = 0;   // the byte at which the first break fell, 0 = none
    sw.start();
    while (sw.elapsed() < brio::us_cycles<Ruler>(2'000'000)) {
        if (Port::read_byte(b)) {
            ++drained;
            if (b != expected) {
                if (breaks == 0u) {
                    first_break = drained;
                }
                ++breaks;
            }
            expected = static_cast<uint8_t>(b + 1u);
        }
    }
    const uint32_t got = Port::rx_bytes() - rx0;
    const uint32_t out_entries = usb_meter.count() - out_entries0;
    const uint32_t out_cycles = usb_meter.cycles() - out_cycles0;
    print(serial, "  received ", got, " bytes in 2 s: ", got / 2000u, " KB/s, drained ", drained,
          ", ", breaks, " breaks in the counting pattern (the first at byte ", first_break,
          ", 0 = none), overruns ", Port::rx_overruns(), crlf);
    print_vector_cost(serial, got, out_entries, out_cycles);
    bench.verdict("the device takes more than 100 KB/s from the port with no overrun",
                  got > 200'000u && Port::rx_overruns() == 0u);
    bench.verdict("every byte drained followed the last in the host's counting pattern, modulo 256: no "
                  "packet lost, repeated or out of order, but for a loss of a whole number of 256-byte "
                  "laps, which this pattern cannot show",
                  drained > 0u && breaks == 0u);
    // THE VECTOR'S COUNT OVER THE DRAIN, against `out_packets`,
    // (got + 63) / 64, the fewest packets that carry `got`.
    //
    // At least one entry a packet. Several packets may stand in the
    // receive FIFO at once (a transfer is programmed for as many packets as
    // the class has armed, up to the ring's room), but drain_receive_fifo()
    // pops one data packet a pass and returns, and RXFLVL, standing while
    // an entry is left, brings the next one in an entry of its own
    // (stm32f4/usb.hpp); the body's 7.5 us
    // (724 cycles at 96 MHz on the STM32F411CE) against a packet's 45.5 us
    // leaves no packet waiting in practice. The meter is read before
    // rx_bytes() at the start and after it at the end, so no packet in
    // `got` lacks its entry.
    //
    // At most three times the packets, and 9 more. Each transfer of k
    // packets (one or more) ends in its completion word in the FIFO and
    // the endpoint's XFRC, each of which may take an entry of its own:
    // k + 2 entries, 3 a packet when every transfer is one packet long
    // (docs/stm32f4/usb.md gives the 1.25 to 1.27 measured). Then the
    // entries in the gap between the two reads at each end, a packet, its
    // completion word and its XFRC at each (6), and one control transfer a
    // host may send unasked (3). This upper bound takes the host's packets
    // as whole: the host writes 4096-byte blocks, and every received count
    // of the runs measured is a multiple of 64.
    const uint32_t out_packets = (got + 63u) / 64u;
    bench.verdict("the vector entered once for each packet drained, and at most three times as often and 9 "
                  "times more",
                  out_packets != 0u && out_entries >= out_packets && out_entries <= 3u * out_packets + 9u);
}

// =============================================================================
// x - NAK flow control (host-assisted)
// =============================================================================
void tx_nak() {
    if (!Device::configured()) {
        bench.verdict("the device is configured (run a first)", false);
        return;
    }
    settle_port();
    print(serial, "  send a counting pattern (0,1,2,... modulo 256) now: the device reads nothing "
                  "for 2 s, then drains for 8 s",
          crlf);
    // Nothing is read for two seconds: the receive ring fills, the class
    // stops re-arming the endpoint, and the host is NAKed - USB's own
    // flow control, which costs no byte.
    const uint32_t rx0 = Port::rx_bytes();
    brio::spin_us<Ruler>(2'000'000);
    const bool armed_none = Usb::out_armed(2) == 0u;
    const uint32_t held = Port::rx_bytes() - rx0;
    print(serial, "  after the 2 s pause: ", held, " bytes taken in of a ", Port::rx_capacity(),
          "-byte ring, the endpoint holds ", Usb::out_armed(2), " packets armed, overruns ",
          Port::rx_overruns(), crlf);

    uint8_t b = 0;
    bool first = true;
    uint8_t expected = 0;
    uint32_t got = 0;
    uint32_t breaks = 0;
    const uint32_t t0 = Ruler::now();
    uint32_t last_byte = t0;
    while (Ruler::now() - t0 < brio::us_cycles<Ruler>(8'000'000)) {
        if (!Port::read_byte(b)) {
            if (Ruler::now() - last_byte > brio::us_cycles<Ruler>(1'000'000) && got != 0u) {
                break;   // the host has stopped and the ring is empty
            }
            continue;
        }
        last_byte = Ruler::now();
        if (first) {
            first = false;
        } else if (b != expected) {
            ++breaks;
        }
        expected = static_cast<uint8_t>(b + 1u);
        ++got;
    }
    print(serial, "  drained ", got, " bytes, ", breaks, " breaks in the counting pattern, "
          "overruns ", Port::rx_overruns(), ", receive entries ", Usb::rx_entries(), crlf);
    bench.verdict("with nobody reading, the receive ring took one ringful and no more and the "
                  "endpoint ran out of armed packets - the host saw NAKs from there on",
                  armed_none && held >= Port::rx_capacity() - 8u * 64u &&
                      held <= Port::rx_capacity());
    bench.verdict("every byte followed the last through the NAK window: a NAK costs no byte",
                  got > 0u && breaks == 0u && Port::rx_overruns() == 0u);
}

// =============================================================================
// t - the zero-length packet that closes a run of full ones (host-assisted)
// =============================================================================
void tt_zlp() {
    if (!Device::configured()) {
        bench.verdict("the device is configured (run a first)", false);
        return;
    }
    settle_port();
    constexpr uint32_t run = 1024;   // sixteen whole packets and not a byte more
    static_assert(run % 64u == 0u, "the point of this letter is a whole number of full packets");
    print(serial, "  open the port: ", run, " bytes - a whole number of full packets - go once it is open", crlf);
    const bool open = wait_host_open();
    const uint32_t tx0 = Port::tx_bytes();
    uint8_t buf[64];
    uint8_t next = 0;
    Stopwatch<Ruler> sw;
    sw.start();
    const uint32_t pour = brio::us_cycles<Ruler>(3'000'000);
    uint32_t sent = 0;
    while (sent < run && sw.elapsed() < pour) {
        const uint32_t want = run - sent < sizeof buf ? run - sent : sizeof buf;
        for (uint32_t i = 0; i < want; ++i) {
            buf[i] = next++;
        }
        uint32_t written = 0;
        while (written < want && sw.elapsed() < pour) {
            written += Port::write_bulk(std::span<const uint8_t>(buf + written, want - written));
        }
        sent += written;
    }
    // The last packet out, the zero-length one included, a second more at
    // most; the verdict reads tx_idle() itself.
    (void)brio::wait_until<Ruler>([] { return Port::tx_idle(); }, 1'000'000);
    const uint32_t took = sw.elapsed() / cycles_per_us;
    print(serial, "  sent ", Port::tx_bytes() - tx0, " bytes in ", took,
          " us, transmitter idle=", Port::tx_idle(), crlf);
    // What the device can see is its own side: the bytes handed over and
    // the transmitter idle. Whether the host's read returned with the run
    // whole is the host end's verdict ("zlp verdict:" in its log), which the
    // turn counts beside this one.
    bench.verdict("the whole run went out and the transmitter went idle",
                  open && Port::tx_bytes() - tx0 == run && Port::tx_idle());
}

// =============================================================================
// r - the bus events under a running echo (host-assisted)
// =============================================================================
//
// What the host can do to a configured device while bytes are moving, each
// staged once a run with the bulk pair armed and an echo in flight: the
// device leaves the bus and rejoins it (stop() and start() from main, the
// endpoints released with receptions armed), the host resets the bus
// (USBDEVFS_RESET: a bus reset, the descriptors, the address and the same
// configuration again, the endpoints released inside the vector), the host
// sets the configuration again (a SET_CONFIGURATION of the configuration in
// force, the endpoints released and claimed again inside the vector), and
// the host suspends the device and resumes it. The host's script
// (private/tools/usb_traffic_events_host.py, mode r) judges the echo after
// each event byte for byte; the device judges what only it can see: the
// time its own release took, the longest entry of the vector, and whether
// the driver's bulk OUT transfer is programmed whenever the class holds
// receptions armed.

/// When letter r's device leaves the bus, from the host's first byte, and
/// how long it waits at most for the host's script to end. THE END IS THE
/// HOST'S SIGNAL, not a time: after the resume of its last event the script
/// reopens the port (DTR up), echoes and closes it (DTR down), and that
/// last fall of DTR ends the window, however long the script's steps took.
/// The cap is a time-out for a script that never ends, sized for the
/// turn's 60 s on the letter: a second of settle_port(), ten for the first
/// byte, 40 s here and three for bring_up(), 54 s. Counted on the kernel
/// tick's milliseconds, not the ruler: 40 s is past half the cycle
/// counter's wrap at either rate, and so may be a stretch the letter times.
constexpr uint32_t events_cap_ms = 40'000u;
constexpr uint32_t events_detach_at_ms = 2'000u;

void tr_events() {
    if (!Device::configured()) {
        bench.verdict("the device is configured (run a first)", false);
        return;
    }
    settle_port();
    print(serial, "  echoing from the host's first byte until its script ends (40 s at most): the "
                  "device leaves the bus at 2 s, then the host resets it, sets its configuration again "
                  "and suspends it: start the events script now",
          crlf);
    uint8_t buf[64];
    uint32_t have = 0;   // bytes read and not yet written back: buf[done, have)
    uint32_t done = 0;
    // Ten seconds for the host's first byte; a host that never writes fails
    // the verdict below and the letter ends.
    const bool started = brio::wait_until<Ruler>([&buf] { return Port::read_byte(buf[0]); },
                                                 10'000'000u);
    if (!started) {
        bench.verdict("the host's first byte within ten seconds", false);
        return;
    }
    have = 1;
    const uint32_t resets0 = Device::resets();
    const uint32_t suspends0 = Device::suspends();
    const uint32_t resumes0 = Device::resumes();
    const uint32_t setups0 = Device::setups();
    const uint8_t overruns0 = Port::rx_overruns();
    const uint32_t rx0 = Port::rx_bytes();
    const uint32_t runouts0 = Usb::disable_runouts();
    usb_longest = 0;

    // The events the device can count (a bus reset, a resume) and the bytes
    // received since the last of them.
    uint32_t events = 0;
    uint32_t seen_resets = resets0;
    uint32_t seen_resumes = resumes0;
    uint32_t rx_at_last_event = rx0;

    // The class's reception armed while the driver's transfer is not:
    // the longest such stretch, in microseconds.
    bool unprogrammed = false;
    uint32_t unprogrammed_since = 0;
    uint32_t unprogrammed_longest_ms = 0;

    bool detached = false;
    OtgRunOut stop_runouts[8]{};
    uint8_t stop_runout_n = 0;
    // The script's last event told from the device's side: a suspend counted
    // while the port is configured (the attach window's suspend, at the
    // rejoin, comes before the host has configured it), then a resume.
    uint32_t seen_suspends = suspends0;
    bool suspended_configured = false;
    bool resumed = false;
    uint32_t resumes_at_suspend = resumes0;
    bool reopened = false;    // DTR seen up after that resume
    bool host_done = false;   // ... and down again: the script's end
    uint32_t stop_us = 0;
    uint8_t armed_at_stop = 0;
    uint32_t echoed = 0;
    const uint32_t ms0 = Ticker::millis();
    while (!host_done && Ticker::millis() - ms0 < events_cap_ms) {
        if (done == have) {
            done = 0;
            have = 0;
            while (have < sizeof buf && Port::read_byte(buf[have])) {
                ++have;
            }
        }
        if (done < have) {
            const uint32_t w = Port::write_bulk(std::span<const uint8_t>(buf + done, have - done));
            done += w;
            echoed += w;
        }
        if (!detached && Ticker::millis() - ms0 >= events_detach_at_ms) {
            armed_at_stop = Usb::out_armed(2);
            const uint32_t t_stop = Ruler::now();
            Device::stop();
            stop_us = (Ruler::now() - t_stop) / cycles_per_us;
            // stop()'s own run-outs, kept before a later release starts a
            // fresh list.
            for (const OtgRunOut& r : Usb::release_runouts()) {
                stop_runouts[stop_runout_n] = r;
                stop_runout_n = static_cast<uint8_t>(stop_runout_n + 1u);
            }
            brio::spin_us<Ruler>(500'000u);
            Device::start();
            detached = true;
        }
        const uint32_t resets = Device::resets();
        const uint32_t resumes = Device::resumes();
        const uint32_t suspends = Device::suspends();
        if (suspends != seen_suspends) {
            seen_suspends = suspends;
            if (Device::configured() && !suspended_configured) {
                suspended_configured = true;
                resumes_at_suspend = resumes;
            }
        }
        resumed = resumed || (suspended_configured && resumes != resumes_at_suspend);
        if (resumed) {
            const bool dtr = Port::dtr();
            reopened = reopened || dtr;
            host_done = reopened && !dtr;
        }
        if (resets != seen_resets || resumes != seen_resumes) {
            events += (resets - seen_resets) + (resumes - seen_resumes);
            seen_resets = resets;
            seen_resumes = resumes;
            rx_at_last_event = Port::rx_bytes();
        }
        const uint32_t now = Ticker::millis();
        const bool gap = Port::configured() && Port::out_armed() && Usb::out_armed(2) == 0u;
        if (gap && !unprogrammed) {
            unprogrammed = true;
            unprogrammed_since = now;
        }
        if (unprogrammed) {
            const uint32_t span_ms = now - unprogrammed_since;
            if (span_ms > unprogrammed_longest_ms) {
                unprogrammed_longest_ms = span_ms;
            }
            unprogrammed = gap;
        }
    }
    const uint32_t after_last = Port::rx_bytes() - rx_at_last_event;
    const uint32_t longest_us = usb_longest / cycles_per_us;
    print(serial, "  echoed ", echoed, " of ", Port::rx_bytes() - rx0, " bytes received; stop() took ",
          stop_us, " us with ", armed_at_stop, " OUT packets armed; resets ", resets0, " -> ",
          Device::resets(), ", suspends ", suspends0, " -> ", Device::suspends(), ", resumes ",
          resumes0, " -> ", Device::resumes(), ", setups ", Device::setups() - setups0,
          "; events counted ", events, ", bytes after the last ", after_last, crlf);
    print(serial, "  the vector's longest entry ", usb_longest, " cycles (", longest_us,
          " us); the longest stretch with the class's reception armed and the driver's transfer "
          "unprogrammed ",
          unprogrammed_longest_ms, " ms; now: the class armed=", Port::out_armed(),
          ", the driver's transfer holds ", Usb::out_armed(2), " packets; overruns ", overruns0,
          " -> ", Port::rx_overruns(), "; disable run-outs ", runouts0, " -> ", Usb::disable_runouts(),
          ", released packets dropped ", Usb::released_packets(), crlf);
    if (Usb::disable_runouts() != runouts0) {
        print_runouts("stop()'s", std::span<const OtgRunOut>(stop_runouts, stop_runout_n));
        print_runout();
    }
    bench.verdict("the host's script came to its end inside the 40 s cap: the port reopened after the "
                  "resume and closed",
                  host_done);
    bench.verdict("the host's events reached the device: at least two bus resets (the device's own "
                  "rejoin and the host's reset), a suspend and a resume",
                  Device::resets() - resets0 >= 2u && Device::suspends() != suspends0 &&
                      Device::resumes() != resumes0);
    // The bound of letter f, derived there: six disables with no
    // transaction on the wire, 0.3 ms at the most; one run out, 8.3 ms.
    bench.verdict("stop() under the echo released the endpoints in under 1 ms, and no wait of the "
                  "disabling sequences ran its bound out in the window (the bus reset's and the "
                  "SET_CONFIGURATION's releases among them)",
                  detached && stop_us < 1'000u && Usb::disable_runouts() == runouts0);
    // THE BOUND, DERIVED. The class's credit is taken and the driver's
    // transfer is unprogrammed, legitimately, only between the pop of the
    // transfer's last packet and the service of its XFRC, which programs the
    // next transfer from the credits - the two are one packet's entries of
    // the vector, microseconds apart (a packet holds the wire 45.5 us). 10 ms
    // is two hundred packet times; an endpoint whose enable never fell stays
    // unprogrammed for the rest of the window. The stretch is read on the
    // millisecond tick, so a reading may be a millisecond long or short:
    // a legitimate stretch reads 0 or 1, a stuck one seconds.
    bench.verdict("whenever the class held receptions armed, the driver's bulk OUT transfer was "
                  "programmed within 10 ms (Usb::out_armed(2))",
                  unprogrammed_longest_ms < 10u);
    bench.verdict("the device took bytes after the last event it counted",
                  events >= 3u && after_last != 0u);
    // THE BOUND, DERIVED. The slowest thing the vector legitimately waits
    // for at a bus reset or a SET_CONFIGURATION is the release of the
    // endpoints: a transmit FIFO flush (eight PHY clocks, microseconds) and
    // six endpoint disables, each at most the end of a transaction on the
    // wire, about 50 us for a 64-byte packet and its handshake - 0.3 ms in
    // all, and no transaction is on the wire during a bus reset at all. The
    // body otherwise takes some 800 cycles, 8.4 us (letter v). A disable that
    // runs its bound out holds the vector 8.3 ms at the least (letter f). 1 ms
    // - a frame - lies between.
    bench.verdict("no entry of the vector held the core for 1 ms or more (a bus reset and a "
                  "SET_CONFIGURATION among them)",
                  longest_us < 1'000u);
    bench.verdict("no byte overran the receive ring", Port::rx_overruns() == overruns0);
    const uint32_t took = bring_up(3'000'000u);
    bench.verdict("the port comes back after the events", took != 0u && Port::configured());
}

// =============================================================================
// k - a control answer the host stopped waiting for (host-assisted)
// =============================================================================
//
// The host gives up on a control transfer when its time-out passes: it sends
// nothing more for it, and its next request begins with a new SETUP. A device
// that answers late - its vector held off past the host's time-out - has
// pushed the answer into endpoint zero's transmit FIFO and enabled the
// endpoint, and no IN token will ever take it. The next request's answer
// must still be its own. This letter masks the controller's line at the NVIC
// 10 ms in every 20 for twelve seconds; the host's script
// (private/tools/usb_traffic_events_host.py, mode k) sends GET_DESCRIPTOR with
// a 2 ms time-out until one times out, then reads three descriptors with a
// long time-out and compares each, byte for byte, with what the device gave
// before the first time-out. The device's side is that the requests reached
// it.

void tk_late_control() {
    if (!Device::configured()) {
        bench.verdict("the device is configured (run a first)", false);
        return;
    }
    print(serial, "  the controller's line masked 10 ms in every 20 for 12 s: start the late-control "
                  "script now",
          crlf);
    const uint32_t setups0 = Device::setups();
    const uint32_t toc0 = Usb::timeouts();
    const uint32_t stale0 = Usb::stale_answers();
    uint32_t windows = 0;
    Stopwatch<Ruler> sw;
    sw.start();
    while (sw.elapsed() < brio::us_cycles<Ruler>(12'000'000u)) {
        Nvic::disable(Usb::irq_line);
        brio::spin_us<Ruler>(10'000u);
        Nvic::enable(Usb::irq_line);
        brio::spin_us<Ruler>(10'000u);
        ++windows;
    }
    const uint32_t setups = Device::setups() - setups0;
    print(serial, "  ", windows, " masked windows; setups ", setups, ", control-IN time-outs (TOC) ",
          Usb::timeouts() - toc0, ", answers withdrawn at the next SETUP ", Usb::stale_answers() - stale0,
          ", FIFO waits ", Usb::fifo_waits(), ", stalls ", Device::stalls(), crlf);
    // The host's script sends at least ten rounds of one short request and
    // three long ones: 40 setup packets; 20 is half of that.
    bench.verdict("the host's requests reached the device through the masked windows: at least 20 "
                  "setup packets (the host's script judges the answers)",
                  setups >= 20u);
    // The host's script fails unless three of its requests timed out, and
    // each leaves the device's late answer in FIFO 0 for the next SETUP to
    // find: at least one withdrawn is the least a passing run shows.
    bench.verdict("the answers the host stopped waiting for were found at the next SETUP and "
                  "withdrawn (Usb::stale_answers())",
                  Usb::stale_answers() - stale0 >= 1u);
    const uint32_t took = bring_up(3'000'000u);
    bench.verdict("the port comes back after the late answers", took != 0u && Port::configured());
}

void banner() {
    print(serial, crlf,
          "test_stm32f4_usb - the STM32F4 OTG FS device controller under the CDC ACM stack; the "
          "port on the host is the other end; clk=",
          SysClock::hz, " Hz, usb=", SysClock::usb_hz, " Hz", crlf);
    bench.menu();
}

}  // namespace

// ---- target glue ------------------------------------------------------------
#if defined(STM32F469xx)
extern "C" void USART3_IRQHandler() { (void)Serial::isr(); }
#else
extern "C" void USART1_IRQHandler() { (void)Serial::isr(); }
#endif
extern "C" void SysTick_Handler() { brio::Ticker::tick(); }
extern "C" void OTG_FS_IRQHandler() {
    const uint32_t t0 = Ruler::now();
    usb_meter.enter();
    Device::isr();
    usb_meter.leave();
    const uint32_t d = Ruler::now() - t0;
    if (d > usb_longest) {
        usb_longest = d;
    }
}

int main() {
    const bool clock_ok = SysClock::init();
    (void)brio::CycleCounter::init();   // every Cortex-M4F here implements CYCCNT (DWT_CTRL.NOCYCCNT reads 0)
    const bool serial_ok = Serial::init(clock, 115200);
    const bool tick_ok = brio::Ticker::init(clock);
    brio::enable_interrupts();

    // The port is brought up at boot so the host has something to open
    // before any letter runs; letter a takes the controller down and
    // brings it back, so it measures the same bring-up from nothing.
    usb_up = Usb::init(clock);
    if (usb_up) {
        Device::start();
    }

    bench.letter('a', "the controller, and the host enumerating the device", ta_enumerate);
    bench.letter('b', "the FIFO budget and the claims that are refused", tb_budget);
    bench.letter('c', "the core's state registers", tc_state);
    bench.letter('d', "the control endpoint's tally", td_control);
    bench.letter('e', "the start-of-frame counter", te_frames);
    bench.letter('f', "a reconnect through the soft disconnect", tf_reconnect);
    bench.letter('g', "suspend and resume", tg_suspend);
    bench.letter('h', "the PHY clock gated while suspended", th_gating);
    bench.letter('i', "the stall bits", ti_stall);
    bench.letter('y', "echo for 10 s (host-assisted)", ty_echo, false);
    bench.letter('j', "halts and clears over a running echo (host-assisted)", tj_halts, false);
    bench.letter('w', "the line coding and DTR from the host (host-assisted)", tw_line, false);
    bench.letter('v', "throughput both ways (host-assisted)", tv_throughput, false);
    bench.letter('x', "NAK flow control (host-assisted)", tx_nak, false);
    bench.letter('t', "the zero-length packet closing a full run (host-assisted)", tt_zlp, false);
    bench.letter('r', "the bus events under a running echo (host-assisted)", tr_events, false);
    bench.letter('k', "a control answer the host stopped waiting for (host-assisted)",
                 tk_late_control, false);

    if (serial_ok) {
        brio::print(serial, brio::crlf, "boot: clk=", clock_ok ? "PLL96" : "FAILED",
                    " tick=", tick_ok ? "SysTick" : "FAILED", " usb=", usb_up ? "up" : "FAILED",
                    brio::crlf);
        banner();
        bench.prompt();
    }

    for (;;) {
        uint8_t c = 0;
        if (!Serial::read_byte(c)) {
            continue;
        }
        if (c == '\r' || c == '\n') {
            continue;
        }
        brio::print(serial, static_cast<char>(c), brio::crlf);
        if (c == '?') {
            banner();
        } else {
            bench.handle(static_cast<char>(c));   // a key it does not hold answered by the bench
        }
        bench.prompt();
    }
}
