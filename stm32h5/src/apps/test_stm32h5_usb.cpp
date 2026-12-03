// test_stm32h5_usb - the reference bench suite for the STM32H5's USB
// full-speed block in device mode (stm32h5/usb.hpp over RM0481 ch. 61)
// with the CRS trimming its HSI48 (stm32h5/crs.hpp, ch. 12), under the
// device stack (util/usb/device.hpp) and the CDC ACM class
// (util/usb/cdc.hpp): the block's bring-up, the endpoint registers, the
// enumeration a real host drives, the port as a byte transport.
//
// A test_<target>_<subject> suite is a menu of single-letter tests over
// the console, judged by brio's "ALL: N pass, M fail" grammar
// (util/testbench.hpp). It is a REFERENCE test.
//
// THE CONSOLE IS USART1 on PA9/PA10, the WeAct MiniDebug's virtual COM
// port; the board's own USB-C connector (PA11/PA12) goes to the host,
// which is the other end of every measure: Linux enumerates the device
// (the pid.codes test identity 1209:0001, the strings "brio" /
// "test_stm32h5_usb" / the chip's unique ID in hex, so two boards
// enumerated at once are told apart by /dev/serial/by-id), binds
// cdc-acm, and the host letters talk to the port with pyserial as the
// host end. Nothing else is driven: no pad of the pair's wires (PA2..PA8,
// PB6/PB7) is touched.
//
// The CDC port's bulk OUT is endpoint 2 and its bulk IN endpoint 3 (the
// class's `ep_data_in`): distinct numbers are what let the controller
// double-buffer the OUT (a double-buffered register is one-way, and two
// registers must not carry one number, RM0481 61.5.3 and 61.6.7).
//
// THE CLOCK: the board's, 250 MHz from the 8 MHz crystal. The block's
// 48 MHz is the HSI48, trimmed to the host's start-of-frame by the CRS;
// SYSCLK owes it nothing. The ruler is the DWT's cycle counter at 250 MHz
// (the crystal's +-10 ppm). The same suite is built twice more with the
// 48 MHz from a PLL on the crystal and the CRS left off:
// test_stm32h5_usb_pll3 (PLL3's Q, the system clock at 250 MHz) and
// test_stm32h5_usb_pll1 (PLL1's Q beside a system clock of 240 MHz, the
// rate nearest 250 that shares a VCO with 48 MHz: 480 MHz, P / 2, Q / 10).
// Each of them defines USB_SUITE_KERNEL before including this file; on
// them letter d judges the CRS off instead of trimming.
//
// What is exercised, letter by letter:
//   a  the block and the enumeration: init() with the supply, the HSI48 and
//      the CRS up, the pull-up down; then the host's reset, descriptors,
//      address and configuration, the state reaching CONFIGURED with the
//      setups and stalls counted, the bulk OUT double-buffered and armed
//   b  the registers and the claims that are refused: endpoint zero, a
//      control or isochronous type, a packet past 64, a direction claimed
//      twice, the two directions of a number with two types, a claim past
//      the seven registers after endpoint zero's; a bulk OUT alone
//      double-buffered, its IN twin folding it
//   c  the frame counter (a frame a millisecond), FNR's lock, the address
//      and the pull-up read back, the packet-memory overrun counter at zero
//      (the bus errors, ISTR.ERR, printed and not judged: the host retries
//      them)
//   d  THE CRS: every SYNC of a hundred within its tolerance, the trim held
//      four steps off by hand and the error measured there (the trimming
//      step, against DS14258's), then given back to the hardware and the
//      frames it takes to come back
//   e  a reconnect through DPPU: the pull-up dropped and raised, the
//      host's reset counted, the port configured again
//   f  suspend: the bus idle with the device attached (the window between
//      the pull-up rising and the host noticing it) raises SUSP, the
//      driver sets SUSPEN, and the host's reset wakes it
//   g  the stall bits and the data toggle: both directions of the bulk
//      pair stalled and read back, cleared with the toggles at DATA0 and
//      the double buffer's grant restored; endpoint zero's stall
//   h  the cost of the block's accesses: a CHEP read, a packet-memory word
//      read and write, the driver's own 64-byte copy each way, submit_in()
//      whole on a spare endpoint, and the class's ring (a packet copied into
//      its free run, published and consumed again, a packet's run looked up
//      and consumed), fewest cycles of 64 runs; the port brought up again
//
//   r  release() and the CRS: the driver's own stopped, one the program
//      started (against the LSE) left running - by a release() with nothing
//      to give back, and, on a PLL kernel, by one after a whole bring-up
//
//   p  (outside the all-key, the host attached) A STOP WITH THE DEVICE
//      CONFIGURED: 5 ms, then what the block hears after resume_clock()
//      alone, what it hears with the HSI48 started again, and the device set
//      up from nothing
//   y  (HOST-ASSISTED, outside the all-key) ECHO: for ten seconds every
//      byte the host sends comes back; the host end judges it byte-exact
//   j  (host-assisted) HALTS AND CLEARS: for twelve seconds every byte the
//      host sends comes back while the host halts and clears the bulk IN
//      and OUT by control requests, with a packet in flight and a queue
//      behind it, the device writing into one halt and reading into
//      another; the host judges the bytes (none lost, repeated or out of
//      order), the device counts them and the halts it saw
//   w  (host-assisted) THE LINE CODING AND DTR from the host
//   v  (host-assisted) THROUGHPUT both ways, with the interrupt's cost
//      per packet (entries and cycles, the vector timed by the DWT) and the
//      program side's masked window (the class's own guard timed while 64-byte
//      writes from idle launch their packet, util/usb/cdc_meter.hpp: the
//      packets that lie in one run of the ring and the ones that wrap)
//   x  (host-assisted) NAK FLOW CONTROL: the device stops reading while
//      the host writes a counting pattern; no byte lost
//   t  (host-assisted) THE ZERO-LENGTH PACKET after a whole number of
//      full packets, judged on the device: seventeen IN completions for
//      sixteen full packets (the host's read is no evidence: it returns at
//      its 1024th byte with or without the empty packet)
//   s  (host-assisted) THE HOST'S SUSPEND AND THE DEVICE'S REMOTE WAKE-UP:
//      the host suspends the idle port (runtime autosuspend), the device
//      sees SUSP, then drives resume signalling (L2RES, 5 ms) and the host
//      resumes the port
//   u  (host-assisted) WHAT THE DOUBLE BUFFER IS WORTH: the port
//      re-enumerated with its bulk pair on one number (the class's
//      default), so the OUT shares the IN's register single-buffered, the
//      host's writes counted for two seconds, two more with the vector
//      held 20 us before the stack runs, two more with the class held
//      20 us at each packet; then back on two numbers, double-buffered,
//      counted again unheld (the letter's own reference) and with the two
//      holds
//   o  (host-assisted) THE SINGLE-BUFFERED OUT'S BYTES: the port
//      re-enumerated with its bulk pair on one number, a counting pattern
//      from the host compared byte by byte for ten seconds, and every 2 ms
//      a read made inside a masked window in which a packet completes, so
//      the class's re-arm meets a completion standing unserved (VTRX) and
//      must be refused - the bytes would break if it were granted
//   k  (host-assisted) ECHO UNDER THE CHIP'S HEAVIEST DMA LOAD: letter y
//      with sixteen copy engines (every channel of both GPDMAs, at the
//      highest priority) running back to back
//   l  (host-assisted) THROUGHPUT UNDER THE SAME LOAD: letter v's two
//      phases with the sixteen copies running
//
// build: boards = h562rg,h562vg
// build: monitor_speed = 115200

#include <stdint.h>
#include <string.h>

#include <span>
#include <type_traits>

#include "board.hpp"
#include "stm32h5/clock.hpp"
#include "stm32h5/crs.hpp"
#include "stm32h5/dma.hpp"
#include "stm32h5/dwt.hpp"
#include "stm32h5/lptim.hpp"
#include "stm32h5/nvic.hpp"
#include "stm32h5/pin.hpp"
#include "stm32h5/platform.hpp"
#include "stm32h5/sleep.hpp"
#include "stm32h5/ticker.hpp"
#include "stm32h5/usart.hpp"
#include "stm32h5/usb.hpp"
#include "util/print.hpp"
#include "util/test_wait.hpp"
#include "util/testbench.hpp"
#include "util/usb/cdc.hpp"
#include "util/usb/cdc_meter.hpp"
#include "util/usb/device.hpp"

namespace {

using namespace brio;

using P = Stm32h5Platform<>;

#ifndef USB_SUITE_KERNEL
#define USB_SUITE_KERNEL brio::UsbKernel::hsi48
#endif
/// The block's 48 MHz (the file header).
constexpr UsbKernel usb_kernel = USB_SUITE_KERNEL;
using Pll3Clock = Clock<ClockSource::pll_hse, 250'000'000, board::hse_hz, HseMode::crystal,
                        PllOutputs{.pll3_q = 48'000'000}>;
using Pll1Clock = Clock<ClockSource::pll_hse, 240'000'000, board::hse_hz, HseMode::crystal,
                        PllOutputs{.pll1_q = 48'000'000}>;
using SysClock = std::conditional_t<usb_kernel == UsbKernel::pll3_q, Pll3Clock,
                                    std::conditional_t<usb_kernel == UsbKernel::pll1_q, Pll1Clock, board::Clock>>;
constexpr SysClock clock;
constexpr const char* kernel_name = usb_kernel == UsbKernel::pll3_q   ? "PLL3 Q from the crystal, the CRS off"
                                    : usb_kernel == UsbKernel::pll1_q ? "PLL1 Q from the crystal, the CRS off"
                                                                      : "HSI48 + CRS";

constexpr UartPins console_pins{.tx = board::console_tx, .rx = board::console_rx};
using Serial = Uart<board::console_usart, console_pins>;
constexpr Serial serial;

TestBench<Serial, 21> bench;

// ---- the ruler ----------------------------------------------------------------
constexpr uint32_t cycles_per_us = SysClock::hz / 1'000'000u;

/// The DWT's cycle counter. Spans are differences of two readings
/// converted after the subtraction, exact up to the counter's wrap, 2^32
/// cycles = 17.2 s at 250 MHz; the shared waits (util/test_wait.hpp) take
/// budgets of half that at most, 2^31 cycles = 8.59 s, so the windows
/// of 8 s and more - letters y, k and o (10 s), x (8 s) and s (20 s) -
/// are counted in pieces of a second (spin_long(), LongWindow).
struct Ruler {
    static uint32_t now() { return CycleCounter::now(); }
    static constexpr uint32_t hz() { return SysClock::hz; }
};
static_assert(CycleRuler<Ruler>);

/// The class's platform, its guard timed while letters v and l ask
/// (util/usb/cdc_meter.hpp): a load and a branch at each end of a guard
/// otherwise, and nothing in the vector.
using CdcPlatform = MeteredGuard<P, Ruler>;

// interface 0, notification IN 1, bulk OUT 2, bulk IN 3; rings of 2048 and 512
using CdcPort = UsbCdcAcm<Usb, CdcPlatform, 0, 1, 2, 2048, 512, 3>;
constexpr uint8_t ep_out = 2;
constexpr uint8_t ep_in = 3;

/// The serial-number string, the chip's 96-bit unique ID (RM0481 66.2) in
/// hex, built once at boot: two boards on one host get two by-id names.
uint8_t serial_string[2 + 2 * 24];

struct Descriptors {
    static constexpr auto device =
        usb_device_descriptor({.vendor_id = 0x1209, .product_id = 0x0001, .device_class = 2});
    // Remote wake-up declared, so the host may arm it before a suspend
    // (letter s).
    static constexpr auto configuration = usb_concat(
        usb_configuration_head(9 + CdcPort::descriptor_bytes, CdcPort::interface_count, false, true),
        CdcPort::descriptors);
    static constexpr auto language = usb_language_descriptor();
    static constexpr auto manufacturer = usb_string_descriptor("brio");
    static constexpr auto product = usb_string_descriptor("test_stm32h5_usb");
    static std::span<const uint8_t> string(uint8_t index) {
        switch (index) {
        case 0: return language;
        case 1: return manufacturer;
        case 2: return product;
        case 3: return serial_string;
        default: return {};
        }
    }
};
/// The suite's wrapper of the class. At each OUT packet it holds the class
/// `spin` cycles before the class takes it - the stand-in, in letter u, for
/// a class slower to empty a packet than this one; with `spin` zero that
/// is two cycle-counter reads, a load, a subtract, a compare and a branch,
/// some ten cycles a packet in the release listing. At each IN completion
/// it counts (a load, an add and a store), which is how letter t sees the
/// zero-length packet go.
template <typename K>
struct Delayed : K {
    static inline volatile uint32_t spin = 0;
    static inline volatile uint32_t in_completions = 0;
    static void out_done(uint8_t number, std::span<const uint8_t> data) {
        const uint32_t t0 = CycleCounter::now();
        while (CycleCounter::now() - t0 < spin) {
        }
        K::out_done(number, data);
    }
    static void in_done(uint8_t number) {
        in_completions = in_completions + 1u;
        K::in_done(number);
    }
};
using Device = UsbDevice<Usb, Descriptors, Delayed<CdcPort>>;

// The same port with its bulk pair on ONE number, the class's default: the
// controller folds the OUT into a register it shares with the IN,
// single-buffered (letter u measures what the double buffer is worth).
using SharedPort = UsbCdcAcm<Usb, P, 0, 1, 2, 2048, 512>;
struct SharedDescriptors {
    static constexpr auto device = Descriptors::device;
    static constexpr auto configuration = usb_concat(
        usb_configuration_head(9 + SharedPort::descriptor_bytes, SharedPort::interface_count), SharedPort::descriptors);
    static std::span<const uint8_t> string(uint8_t index) { return Descriptors::string(index); }
};
using SharedDevice = UsbDevice<Usb, SharedDescriptors, Delayed<SharedPort>>;
volatile bool shared_mode = false;
volatile uint32_t vector_spin = 0;   // cycles the vector waits before the stack runs (letter u)

void build_serial_string() {
    constexpr char digits[] = "0123456789ABCDEF";
    serial_string[0] = sizeof serial_string;
    serial_string[1] = UsbDescriptorType::string;
    for (uint8_t w = 0; w < 3u; ++w) {
        const uint32_t word = reinterpret_cast<const volatile uint32_t*>(UID_BASE)[w];
        for (uint8_t i = 0; i < 8u; ++i) {
            const uint8_t at = static_cast<uint8_t>(2u + 2u * (8u * w + i));
            serial_string[at] = static_cast<uint8_t>(digits[(word >> (28u - 4u * i)) & 0xFu]);
            serial_string[at + 1u] = 0;
        }
    }
}

/// A wait longer than half the counter's wrap (2^31 / 250 MHz = 8.59 s),
/// in seconds' pieces.
void spin_long(uint32_t us) {
    while (us > 1'000'000u) {
        spin_us<Ruler>(1'000'000u);
        us -= 1'000'000u;
    }
    spin_us<Ruler>(us);
}

/// A window longer than the wrap, measured: the microseconds since t0,
/// advanced by whole seconds as they pass.
struct LongWindow {
    uint32_t t0 = Ruler::now();
    uint32_t seconds = 0;
    uint32_t elapsed_us() {
        const uint32_t d = Ruler::now() - t0;
        if (d >= SysClock::hz) {
            t0 += SysClock::hz;
            ++seconds;
            return seconds * 1'000'000u + (Ruler::now() - t0) / cycles_per_us;
        }
        return seconds * 1'000'000u + d / cycles_per_us;
    }
};

// ---- the vector, timed --------------------------------------------------------
struct Tally {
    volatile uint32_t entries;
    volatile uint32_t cycles;
    volatile uint32_t worst;
    void reset() {
        entries = 0;
        cycles = 0;
        worst = 0;
    }
};
Tally usb_tally{};

const char* state_name(UsbDeviceState s) {
    switch (s) {
    case UsbDeviceState::detached: return "detached";
    case UsbDeviceState::defaulted: return "default";
    case UsbDeviceState::addressed: return "addressed";
    case UsbDeviceState::configured: return "configured";
    }
    return "?";
}

/// How long the host is given to configure the device: a budget, not a
/// verdict on speed - the pace is the host's (its debounce, its hubs'
/// polling, its retries). The longest seen on the bench is 2.7 s, behind
/// one of its two hub models (docs/stm32h5/usb.md); five seconds keeps
/// that inside with room.
constexpr uint32_t configure_budget_us = 5'000'000u;

uint32_t wait_configured(uint32_t budget_us) {
    const std::optional<uint32_t> took = cycles_until<Ruler>([] { return Device::configured(); }, budget_us);
    return took ? *took / cycles_per_us : 0u;
}

/// A host letter's clean start: whatever a previous letter left in the
/// rings is dropped, so the counts are this letter's own.
void settle_port() {
    // A second at most; a host that keeps sending past it shows in the
    // letter's own byte counts, so the answer is dropped.
    (void)wait_until<Ruler>(
        [] {
            uint8_t b = 0;
            return !CdcPort::read_byte(b) && CdcPort::tx_idle();
        },
        1'000'000);
}

bool usb_up = false;

/// The host's port opened: DTR raised by the open (pyserial raises it),
/// waited up to five seconds, then 100 ms for the host's own start; a
/// letter that pours before the host reads loses its first packets to the
/// open's buffer flush.
bool wait_host_open() {
    const bool open = wait_until<Ruler>([] { return CdcPort::dtr(); }, 5'000'000);
    spin_us<Ruler>(100'000);
    return open;
}

/// The device off the bus long enough for the host to see it go: a
/// detach of a few microseconds - stop(), release() and init() back to
/// back take about 15 us - is not always noticed through the bench's hubs
/// (measured: the host kept the old configuration and never reset the
/// bus), so the pull-up stays down 100 ms, letter e's 500 ms being the
/// reconnect that letter measures.
///
/// And the rings emptied: they survive a bus reset, stop() and start() by
/// design (util/usb/cdc.hpp), so a host letter that left bytes behind -
/// letter u's host keeps writing after the counts, letter x stops reading
/// - would leave the class no room to arm a packet when the host
/// configures the port again. discard() is legal here, the device stopped.
void detach() {
    Device::stop();
    SharedDevice::stop();
    CdcPort::discard();
    SharedPort::discard();
    spin_us<Ruler>(100'000);
}

uint32_t bring_up(uint32_t budget_us) {
    detach();
    Usb::release();
    if (!Usb::init<Descriptors, usb_kernel>(clock)) {
        return 0;
    }
    Device::start();
    return wait_configured(budget_us);
}

bool require_configured() {
    if (!Device::configured()) {
        bench.verdict("the device is configured (run a first)", false);
        return false;
    }
    return true;
}

// ---- the DMA load: the chip's heaviest -------------------------------------------
constexpr uint32_t load_words = 512;   // 2 Kbytes a block

template <uint8_t n, uint8_t ch>
struct Load {
    using Engine = DmaCopyEngine<n, ch>;
    alignas(16) static inline uint32_t src[load_words];
    alignas(16) static inline uint32_t dst[load_words];
    static inline uint32_t blocks = 0;
    static inline uint32_t faults0 = 0;

    static void prime(uint32_t seed) {
        faults0 = Engine::faults();
        uint32_t x = seed;
        for (uint32_t& w : src) {
            x ^= x << 13;
            x ^= x >> 17;
            x ^= x << 5;
            w = x;
        }
        blocks = 0;
    }
    static void pump() {
        if (!Engine::busy() && Engine::copy(dst, src, load_words)) {
            blocks = blocks + 1u;
        }
    }
    static bool settle_and_check() {
        while (Engine::busy()) {
        }
        for (uint32_t i = 0; i < load_words; ++i) {
            if (dst[i] != src[i]) {
                return false;
            }
        }
        return Engine::faults() == faults0;
    }
};

template <typename... L>
struct LoadSet {
    static void arm(DmaPriority p) { (L::Engine::arm(p), ...); }
    static void prime() {
        uint32_t seed = 0x1234'5678u;
        ((L::prime(seed), seed += 0x9E37'79B9u), ...);
    }
    static void pump() { (L::pump(), ...); }
    static bool settle_and_check() { return (L::settle_and_check() && ...); }
    static uint32_t blocks() { return (L::blocks + ...); }
    static constexpr uint32_t count = sizeof...(L);
};

// Every channel of both controllers: nothing else in this image uses the
// GPDMA, so the load is all sixteen, at the arbiter's highest level.
using Copies = LoadSet<Load<1, 0>, Load<1, 1>, Load<1, 2>, Load<1, 3>, Load<1, 4>, Load<1, 5>, Load<1, 6>,
                       Load<1, 7>, Load<2, 0>, Load<2, 1>, Load<2, 2>, Load<2, 3>, Load<2, 4>, Load<2, 5>,
                       Load<2, 6>, Load<2, 7>>;
static_assert(Copies::count == 16u);
bool load_on = false;

void pump_load() {
    if (load_on) {
        Copies::pump();
    }
}

// =============================================================================
// a - the block, and the host enumerating the device
// =============================================================================
void ta_enumerate() {
    detach();
    Usb::release();
    const uint32_t t0 = Ruler::now();
    usb_up = Usb::init<Descriptors, usb_kernel>(clock);
    const uint32_t init_us = (Ruler::now() - t0) / cycles_per_us;
    print(serial, "  init: ", usb_up ? "ok" : "FAILED", " in ", init_us, " us; VDDUSB valid=", Pwr::usb_supply_valid(),
          ", HSI48 ready=", Rcc::hsi48_ready(), ", CRS running=", Crs::running(), " trim ", Crs::trim(),
          ", USBSEL=", Rcc::kernel_clock(4, usb_select_pos, 2), ", pulled up=", Usb::pulled_up(),
          ", erratum wait ", Usb::erratum_cycles(), " cycles", crlf);
    if constexpr (usb_kernel == UsbKernel::hsi48) {
        bench.verdict("init() lifts the VDDUSB isolation, starts the HSI48 and the CRS on it, selects it as the "
                      "kernel clock, and leaves the pull-up down (the stack raises it)",
                      usb_up && Pwr::usb_supply_valid() && Rcc::hsi48_ready() && Crs::running() &&
                          Rcc::kernel_clock(4, usb_select_pos, 2) == 3u && !Usb::pulled_up());
    } else {
        bench.verdict("init() lifts the VDDUSB isolation, selects the PLL output as the kernel clock (USBSEL 01 or "
                      "10), leaves the CRS and the HSI48 off, and leaves the pull-up down",
                      usb_up && Pwr::usb_supply_valid() && !Rcc::hsi48_ready() && !Crs::running() &&
                          Rcc::kernel_clock(4, usb_select_pos, 2) == static_cast<uint32_t>(usb_kernel) &&
                          SysClock::kernel_plls_running() && !Usb::pulled_up());
    }
    // 800 ns at 250 MHz is 200 cycles exactly, at 240 MHz 192 (ES0565 2.20.1).
    constexpr uint32_t erratum_want = SysClock::hz / 1'250'000u;
    bench.verdict("the erratum's wait is 800 ns of the clock: 200 cycles at 250 MHz, 192 at 240",
                  Usb::erratum_cycles() == erratum_want);
    bench.verdict("endpoint zero alone holds a register; the descriptors are the device's 18 bytes and the "
                  "configuration's 67, remote wake-up declared",
                  Usb::registers_used() == 1u && Descriptors::device.size() == 18u &&
                      Descriptors::configuration.size() == 67u && (Descriptors::configuration[7] & 0x20u) != 0u &&
                      Descriptors::string(3).size() == 50u && Descriptors::string(4).empty());

    const uint32_t stalls_before = Device::stalls();
    const uint32_t setups_before = Device::setups();
    const uint32_t resets_before = Device::resets();
    usb_tally.reset();
    Device::start();
    const uint32_t took = wait_configured(configure_budget_us);
    print(serial, "  start(): pull-up=", Usb::pulled_up(), "; the host took ", took,
          " us to configure: state=", state_name(Device::state()), " address=", Device::address(),
          " resets=", Device::resets() - resets_before, " setups=", Device::setups() - setups_before,
          " stalls=", Device::stalls() - stalls_before, " last request=", Device::last_request(),
          " frame=", Usb::frame(), " interrupts=", usb_tally.entries, crlf);
    bench.verdict("start() raises the pull-up and the host enumerates the device to CONFIGURED within the "
                  "budget (five seconds)",
                  Usb::pulled_up() && took != 0u && Device::configured());
    bench.verdict("the host reset the bus at least once and assigned a non-zero address, which the block reads "
                  "back",
                  Device::resets() > resets_before && Device::address() != 0u &&
                      Usb::address() == Device::address());
    // The stalls are the host's choice of requests (a device qualifier and
    // a string the device has not are stalled by the rules): 3 measured on
    // both boards; the ceiling of 8 is chosen by eye, not derived, to catch
    // a stack that stalls what it should answer.
    bench.verdict("enumeration took at least the four requests a host must make, and few stalls (a device "
                  "qualifier and a string the device has not are stalled by the rules; 8 at most, a ceiling "
                  "chosen by eye)",
                  Device::setups() - setups_before >= 4u && Device::stalls() - stalls_before <= 8u);
    print(serial, "  registers used ", Usb::registers_used(), "; bulk OUT 2 double-buffered=",
          Usb::double_buffered(usb_ep_out(ep_out)), " in register ", Usb::register_of(usb_ep_out(ep_out)),
          ", armed ", Usb::out_armed(ep_out), "; bulk IN 3 in register ", Usb::register_of(usb_ep_in(ep_in)),
          "; notification IN 1 in register ", Usb::register_of(usb_ep_in(1)), crlf);
    bench.verdict("the class's three endpoints took three registers, the bulk OUT double-buffered with its two "
                  "credits armed, nothing in flight",
                  Usb::registers_used() == 4u && Usb::double_buffered(usb_ep_out(ep_out)) &&
                      !Usb::double_buffered(usb_ep_in(ep_in)) && Usb::out_armed(ep_out) == 2u &&
                      CdcPort::configured() && !CdcPort::in_armed() && CdcPort::tx_idle());
    // PMAOVR "must never occur during normal operations" (61.6.2): judged.
    // ERR is a CRC, bit-stuffing or framing error the host retries, which
    // the chapter offers "to monitor the quality of transmission": printed
    // (errors above), its rate stated in docs/stm32h5/usb.md, not judged.
    print(serial, "  bus errors since init ", Usb::errors(), ", packet-memory overruns ", Usb::overruns(), crlf);
    bench.verdict("no packet-memory overrun during the enumeration", Usb::overruns() == 0u);
}

// =============================================================================
// b - the registers, and the claims that are refused
// =============================================================================
void tb_claims() {
    detach();
    Usb::release();
    const bool up = Usb::init<Descriptors, usb_kernel>(clock);
    const uint8_t at_rest = Usb::registers_used();

    const bool zero = !Usb::configure_endpoint(usb_ep_in(0), UsbEndpointType::bulk, 64);
    const bool control = !Usb::configure_endpoint(usb_ep_in(1), UsbEndpointType::control, 64);
    const bool iso = !Usb::configure_endpoint(usb_ep_in(1), UsbEndpointType::isochronous, 64);
    const bool wide = !Usb::configure_endpoint(usb_ep_in(1), UsbEndpointType::bulk, 65);
    const bool empty = !Usb::configure_endpoint(usb_ep_in(1), UsbEndpointType::bulk, 0);
    print(serial, "  refusals: endpoint zero=", zero, " control=", control, " isochronous=", iso,
          " 65 bytes=", wide, " 0 bytes=", empty, "; registers used ", Usb::registers_used(), crlf);
    bench.verdict("a claim on endpoint zero, of a control or isochronous type, or of a packet of 0 or past 64 "
                  "bytes is refused, and takes no register",
                  zero && control && iso && wide && empty && Usb::registers_used() == at_rest);

    // A bulk OUT alone: double-buffered. Its IN twin: folded into one.
    const bool out5 = Usb::configure_endpoint(usb_ep_out(5), UsbEndpointType::bulk, 64);
    const bool db5 = Usb::double_buffered(usb_ep_out(5));
    const uint32_t chep_db = Usb::chep(Usb::register_of(usb_ep_out(5)));
    const bool again = !Usb::configure_endpoint(usb_ep_out(5), UsbEndpointType::bulk, 64);
    const bool mixed = !Usb::configure_endpoint(usb_ep_in(5), UsbEndpointType::interrupt, 8);
    const bool in5 = Usb::configure_endpoint(usb_ep_in(5), UsbEndpointType::bulk, 64);
    const bool folded = !Usb::double_buffered(usb_ep_out(5)) &&
                        Usb::register_of(usb_ep_in(5)) == Usb::register_of(usb_ep_out(5));
    const uint32_t chep_fold = Usb::chep(Usb::register_of(usb_ep_out(5)));
    print(serial, "  OUT 5 alone: double-buffered=", db5, " CHEP ", hex(chep_db), "; claimed again refused=", again,
          "; IN 5 as interrupt refused=", mixed, "; IN 5 bulk taken=", in5, " folded=", folded, " CHEP ",
          hex(chep_fold), crlf);
    // CHEP: EA 5, UTYPE bulk (00), EPKIND set, STATRX NAK (10), STATTX
    // disabled - 0x2105; after the fold EPKIND clear and STATTX NAK too:
    // 0x2025.
    bench.verdict("a bulk OUT with its number to itself is double-buffered (EPKIND set, receive NAK until "
                  "armed); a second claim of it and a twin of another type are refused",
                  out5 && db5 && (chep_db & 0xFFFFu) == 0x2105u && again && mixed);
    bench.verdict("its IN twin folds the two into one single-buffered register, both directions at NAK",
                  in5 && folded && (chep_fold & 0xFFFFu) == 0x2025u);

    // Every register: six more numbers.
    uint8_t taken = 0;
    for (uint8_t n = 6; n < 12u; ++n) {
        if (Usb::configure_endpoint(usb_ep_in(n), UsbEndpointType::interrupt, 8)) {
            ++taken;
        }
    }
    const bool past = !Usb::configure_endpoint(usb_ep_in(12), UsbEndpointType::bulk, 64);
    print(serial, "  ", taken, " more numbers claimed, registers used ", Usb::registers_used(),
          ", a claim past the seven registers refused=", past, crlf);
    bench.verdict("the eight registers are the budget: endpoint zero and seven numbers, a claim past them refused",
                  taken == 6u && Usb::registers_used() == 8u && past);
    Usb::deconfigure_endpoints();
    bool all_zero = true;
    for (uint8_t r = 1; r < usb_registers; ++r) {
        all_zero = all_zero && Usb::chep(r) == 0u;
    }
    bench.verdict("deconfigure_endpoints gives every register back, registers 1 to 7 read zero (fields, "
                  "status and toggles)",
                  Usb::registers_used() == at_rest && all_zero);

    const uint32_t took = bring_up(configure_budget_us);
    print(serial, "  brought up again in ", took, " us, state=", state_name(Device::state()), crlf);
    bench.verdict("the block and the port come back after the poking", up && took != 0u && CdcPort::configured());
}

// =============================================================================
// c - the frame counter and the block's state
// =============================================================================
void tc_frames() {
    if (!require_configured()) {
        return;
    }
    const uint16_t f0 = Usb::frame();
    const uint32_t t0 = Ruler::now();
    spin_us<Ruler>(100'000);
    const uint32_t span = (Ruler::now() - t0) / cycles_per_us;
    const uint16_t f1 = Usb::frame();
    const uint16_t frames = static_cast<uint16_t>((f1 - f0) & 0x7FFu);
    print(serial, "  ", frames, " frames in ", span, " us (", f0, " -> ", f1, "), locked=", Usb::locked(),
          ", lines [D+,D-]=", Usb::line_state(), crlf);
    // The window is 100 ms of the crystal (+-10 ppm) plus the spin's last
    // poll; the host's frame is 1 ms +-500 ppm (USB 2.0 7.1.12); a count of
    // frame numbers read at two instants is the frames between them, give
    // or take the one the window cuts: 100 x (1 +- 0.0005) +- 1 -> 99..101.
    bench.verdict("the host's start-of-frame number advances a frame a millisecond (99..101 in 100 ms)",
                  frames >= 99u && frames <= 101u);
    bench.verdict("the frame timer is locked (two consecutive SOFs seen)", Usb::locked());
    print(serial, "  address ", Usb::address(), " (stack ", Device::address(), "), pulled up=", Usb::pulled_up(),
          ", suspended=", Usb::suspended(), ", errors ", Usb::errors(), ", overruns ", Usb::overruns(), crlf);
    bench.verdict("the address reads back as the stack set it, the pull-up up, the block awake",
                  Usb::address() == Device::address() && Usb::pulled_up() && !Usb::suspended());
    bench.verdict("no packet-memory overrun since init (bus errors printed: the host retries them)",
                  Usb::overruns() == 0u);
}

// =============================================================================
// d - the CRS trimming the HSI48 to the host's frames
// =============================================================================
struct SyncSample {
    int32_t ticks;   // signed: negative when the oscillator ran slow
    bool ok;
    bool warn;
    bool err;
};

/// The next SYNC's verdict: the flags cleared, then waited for (a frame is
/// 1 ms; 5 ms is the time-out).
std::optional<SyncSample> next_sync() {
    Crs::clear();
    const bool came = wait_until<Ruler>(
        [] {
            const CrsStatus s = Crs::status();
            return s.sync_ok || s.sync_warn || s.error;
        },
        5'000);
    if (!came) {
        return std::nullopt;
    }
    const CrsStatus s = Crs::status();
    return SyncSample{s.below ? -static_cast<int32_t>(s.fecap) : static_cast<int32_t>(s.fecap), s.sync_ok,
                      s.sync_warn, s.error};
}

void td_crs() {
    if (!require_configured()) {
        return;
    }
    if constexpr (usb_kernel != UsbKernel::hsi48) {
        print(serial, "  the 48 MHz is ", kernel_name, ": CRS running ", Crs::running(), ", HSI48 ready ",
              Rcc::hsi48_ready(), crlf);
        bench.verdict("on a PLL kernel the CRS is not started and the HSI48 not touched, the port configured",
                      !Crs::running() && !Rcc::hsi48_ready() && Device::configured());
        return;
    }
    constexpr int32_t limit = crs_usb_limit_ticks;   // full speed's 0.25 % in ticks, 120
    // A hundred SYNCs under the hardware's trimming.
    uint32_t ok = 0;
    uint32_t warn = 0;
    uint32_t err = 0;
    uint32_t missed = 0;
    int32_t lo = 100000;
    int32_t hi = -100000;
    for (uint32_t i = 0; i < 100u; ++i) {
        const std::optional<SyncSample> s = next_sync();
        if (!s) {
            ++missed;
            continue;
        }
        ok += s->ok ? 1u : 0u;
        warn += s->warn ? 1u : 0u;
        err += s->err ? 1u : 0u;
        lo = s->ticks < lo ? s->ticks : lo;
        hi = s->ticks > hi ? s->ticks : hi;
    }
    const uint8_t home = Crs::trim();
    print(serial, "  100 SYNCs: ok ", ok, " warn ", warn, " error ", err, " missed ", missed, "; error ", lo, "..",
          hi, " ticks of 48000 (", lo * 1'000'000 / 48'000, "..", hi * 1'000'000 / 48'000, " ppm); trim ", home,
          crlf);
    // The loop's limit is 90 ticks (crs_usb_felim) and it steps on a SYNC
    // at or past it, so the error the next SYNCs measure stays under the
    // 120 ticks that are 2500 ppm, full speed's own: 30 ticks of room for
    // the one sample taken before the step, the swing of a SYNC.
    bench.verdict("every one of a hundred SYNCs is SYNCOK and the error is under full speed's 2500 ppm (120 "
                  "ticks), none missed",
                  ok == 100u && warn == 0u && err == 0u && missed == 0u && lo > -limit && hi < limit);

    // The step, measured: the trim held by hand four steps above and
    // below where the loop put it, the error averaged over sixteen SYNCs at
    // each (the first two after the change let settle), and the difference
    // over eight steps - the host's own offset cancels in it.
    Crs::autotrim(false);
    int32_t err_up = 0;
    int32_t err_down = 0;
    bool reads = true;
    for (int8_t side : {int8_t{4}, int8_t{-4}}) {
        (void)Crs::set_trim(static_cast<uint8_t>(home + side));
        (void)next_sync();
        (void)next_sync();
        int32_t sum = 0;
        for (uint8_t k = 0; k < 16u; ++k) {
            const std::optional<SyncSample> s = next_sync();
            reads = reads && s.has_value();
            sum += s ? s->ticks : 0;
        }
        (side > 0 ? err_up : err_down) = sum / 16;
    }
    (void)Crs::set_trim(static_cast<uint8_t>(home + 4));
    (void)next_sync();
    // Back to the hardware, four steps high: twelve SYNCs, the first whose
    // error is under the loop's limit counted, and the trim after them.
    Crs::autotrim(true);
    uint32_t under_at = 0;
    for (uint32_t k = 1; k <= 12u; ++k) {
        const std::optional<SyncSample> s = next_sync();
        if (under_at == 0u && s && s->ticks > -static_cast<int32_t>(crs_usb_felim) &&
            s->ticks < static_cast<int32_t>(crs_usb_felim)) {
            under_at = k;
        }
    }
    const uint8_t trim_back = Crs::trim();
    const int32_t step_ppm = (err_up - err_down) * 1'000'000 / 48'000 / 8;
    print(serial, "  trim ", home, "+4: ", err_up, " ticks, ", home, "-4: ", err_down, " ticks: a step of ", step_ppm,
          " ppm; given back four steps high, under 90 ticks first at SYNC ", under_at, " and the trim stands at ",
          trim_back, crlf);
    // DS14258 table 44: the step is 0.250 % at most, and 32 steps cover 4.70 %
    // at least, so the mean step is 0.147 % at least: 1469..2500 ppm, widened
    // by the swing of a SYNC: a mean is off by 28 ticks at most (half of the
    // 55 peak to peak of crs.md, taken whole although sixteen are averaged),
    // so the step is off by 2 x 28 / 8 = 7 ticks, 146 ppm -> 1323..2646.
    bench.verdict("the trimming step measured over eight steps is within DS14258's: 1323..2646 ppm",
                  reads && step_ppm >= 1323 && step_ppm <= 2646);
    // Four steps high is at most 4 x 120 = 480 ticks (0.250 %) over where the
    // loop had put the trim, itself within 90 + 28: 598. A SYNC moves one
    // step, 70 ticks at least (0.147 %), or two from 3 x FELIM = 270 on:
    // 598, 458, 318, 178, 108, 38 - under 90 at the sixth, and one more for a
    // swing at the limit: within seven. Both resting places are within 118
    // of zero, so they are 236 / 70 = 3.4 steps apart at most: three.
    bench.verdict("given back to the hardware four steps off, the error is under the limit within seven SYNCs, the trim "
                  "within three steps of where it had been",
                  under_at != 0u && under_at <= 7u && trim_back + 3u >= home && trim_back <= home + 3u);
    bench.verdict("the port is still configured after the excursion", CdcPort::configured() && Device::configured());
}

// =============================================================================
// e - a reconnect through DPPU
// =============================================================================
void te_reconnect() {
    if (!require_configured()) {
        return;
    }
    const uint32_t resets = Device::resets();
    const uint8_t address = Device::address();
    Device::stop();
    CdcPort::discard();   // the rings emptied, the device stopped (detach())
    spin_us<Ruler>(500'000);
    print(serial, "  the pull-up down for 500 ms: state=", state_name(Device::state()), ", pulled up=",
          Usb::pulled_up(), "; start() again...", crlf);
    Device::start();
    const uint32_t took = wait_configured(configure_budget_us);
    print(serial, "  resets ", resets, " -> ", Device::resets(), ", address ", address, " -> ", Device::address(),
          ", configured in ", took, " us, state=", state_name(Device::state()), crlf);
    bench.verdict("dropping the pull-up detaches the device; raising it brings the host's bus reset (counted) "
                  "and a fresh enumeration",
                  Device::resets() > resets && took != 0u);
    bench.verdict("the port is configured again with its bulk OUT's two credits armed",
                  CdcPort::configured() && Usb::out_armed(ep_out) == 2u);
}

// =============================================================================
// f - suspend in the window before the host notices the device
// =============================================================================
void tf_suspend() {
    if (!require_configured()) {
        return;
    }
    const uint32_t suspends = Usb::suspends();
    const uint32_t wakeups = Usb::wakeups();
    const uint32_t resets = Device::resets();
    Device::stop();
    CdcPort::discard();   // the rings emptied, the device stopped (detach())
    spin_us<Ruler>(200'000);
    const uint32_t detached_suspends = Usb::suspends() - suspends;
    const uint32_t detached_resets = Device::resets() - resets;
    // ATTACHED AND IGNORED: the host takes some hundred milliseconds (its
    // debounce, USB 2.0 7.1.7.3) to notice the pull-up and reset the bus;
    // until it does the lines idle with the device on them, and three
    // milliseconds of that is the suspend condition (61.5.7).
    const uint32_t t0 = Ruler::now();
    Device::start();
    uint32_t suspended_us = 0;
    uint32_t woke_us = 0;
    uint32_t configured_us = 0;
    while (Ruler::now() - t0 < us_cycles<Ruler>(configure_budget_us)) {
        const uint32_t at = (Ruler::now() - t0) / cycles_per_us;
        if (suspended_us == 0u && Usb::suspends() != suspends) {
            suspended_us = at;
        }
        if (suspended_us != 0u && woke_us == 0u && Usb::wakeups() != wakeups) {
            woke_us = at;
        }
        if (Device::configured()) {
            configured_us = at;
            break;
        }
    }
    print(serial, "  detached 200 ms: suspends ", detached_suspends, ", resets ", detached_resets,
          "; attached: SUSP at ", suspended_us, " us, wake-up at ", woke_us, " us, configured at ", configured_us,
          " us; suspends ", Usb::suspends() - suspends, ", wake-ups ", Usb::wakeups() - wakeups, ", stack ",
          Device::suspends(), "/", Device::resumes(), crlf);
    // The suspend timer counts 3 ms on the 48 MHz kernel clock, the HSI48
    // untrimmed between frames (+-1 % at 30 C, -4.5..+4 % over temperature,
    // DS14258 table 44): 3 x (1 -0.045 .. +0.04) = 2.87..3.13 ms after the
    // last activity. The lines' last activity is the pull-up's rise, a few
    // microseconds before the counter's start; the poll is under a
    // microsecond. So 2850..3200 us.
    bench.verdict("attached to a bus that is not talking to it, the block raises SUSP three milliseconds on "
                  "(2850..3200 us) and the driver suspends it",
                  suspended_us >= 2'850u && suspended_us <= 3'200u);
    bench.verdict("the host's reset wakes it (WKUP) before the enumeration, and the port is configured again",
                  woke_us != 0u && woke_us < configured_us && configured_us != 0u && !Usb::suspended() &&
                      CdcPort::configured());
}

// =============================================================================
// g - the stall bits and the data toggle
// =============================================================================
void tg_stall() {
    if (!require_configured()) {
        return;
    }
    const uint8_t r_in = Usb::register_of(usb_ep_in(ep_in));
    const uint8_t r_out = Usb::register_of(usb_ep_out(ep_out));
    const uint32_t before_in = Usb::chep(r_in);
    const uint32_t before_out = Usb::chep(r_out);
    Usb::stall(usb_ep_in(ep_in), true);
    Usb::stall(usb_ep_out(ep_out), true);
    const bool both = Usb::stalled(usb_ep_in(ep_in)) && Usb::stalled(usb_ep_out(ep_out));
    const uint32_t st_in = Usb::chep(r_in);
    const uint32_t st_out = Usb::chep(r_out);
    print(serial, "  before: IN ", hex(before_in), " OUT ", hex(before_out), "; stalled: IN ", hex(st_in), " OUT ",
          hex(st_out), crlf);
    bench.verdict("a stall stands on both directions of the bulk pair and reads back (STATTX/STATRX = 01)",
                  both && ((st_in >> 4) & 3u) == 1u && ((st_out >> 12) & 3u) == 1u);
    Usb::stall(usb_ep_in(ep_in), false);
    Usb::stall(usb_ep_out(ep_out), false);
    const uint32_t cl_in = Usb::chep(r_in);
    const uint32_t cl_out = Usb::chep(r_out);
    print(serial, "  cleared: IN ", hex(cl_in), " OUT ", hex(cl_out), "; OUT credits ", Usb::out_armed(ep_out), crlf);
    // The IN back to NAK (nothing armed) with DTOGTX at DATA0; the OUT
    // back to VALID (its credits stand) with DTOGRX at DATA0 and SW_BUF
    // opposite it - the grant.
    bench.verdict("clearing puts the IN back to NAK at DATA0 and the double-buffered OUT to VALID at DATA0 with "
                  "its grant (SW_BUF = 1)",
                  !Usb::stalled(usb_ep_in(ep_in)) && !Usb::stalled(usb_ep_out(ep_out)) && ((cl_in >> 4) & 3u) == 2u &&
                      (cl_in & usb_chep_dtogtx) == 0u && ((cl_out >> 12) & 3u) == 3u &&
                      (cl_out & usb_chep_dtogrx) == 0u && (cl_out & usb_chep_dtogtx) != 0u &&
                      Usb::out_armed(ep_out) == 2u);

    // Endpoint zero's stall: the next SETUP clears it in hardware; a host
    // that keeps talking to this port sends one within milliseconds, and
    // the stall below is released by hand in any case.
    Usb::stall(usb_ep_in(0), true);
    Usb::stall(usb_ep_out(0), true);
    const bool ep0 = Usb::stalled(usb_ep_in(0)) && Usb::stalled(usb_ep_out(0));
    Usb::stall(usb_ep_in(0), false);
    Usb::stall(usb_ep_out(0), false);
    print(serial, "  endpoint zero stalled: ", ep0, crlf);
    bench.verdict("endpoint zero takes a stall on both directions", ep0);

    const uint32_t took = bring_up(configure_budget_us);
    print(serial, "  brought up again in ", took, " us", crlf);
    bench.verdict("the port comes back after the poking", took != 0u && CdcPort::configured());
}

// =============================================================================
// h - the cost of the block's accesses
// =============================================================================
/// The fewest cycles of 64 runs of `f` (a run timed alone, the cycle
/// counter's two reads included and subtracted with an empty run's).
template <typename F>
uint32_t fewest_cycles(F&& f) {
    uint32_t best = 0xFFFF'FFFFu;
    for (uint8_t i = 0; i < 64u; ++i) {
        InterruptGuard guard;   // a run is tens of cycles; the tick and the USB kept out of it
        const uint32_t t0 = CycleCounter::now();
        f();
        const uint32_t d = CycleCounter::now() - t0;
        best = d < best ? d : best;
    }
    return best;
}

void th_cost() {
    if (!require_configured()) {
        return;
    }
    // Register 7's buffer B: free while the class holds registers 0..3.
    volatile uint32_t* const pma = reinterpret_cast<volatile uint32_t*>(usb_pma_base + usb_buffer_b(7));
    alignas(4) static uint8_t bytes[64];
    static uint32_t words[16];
    const uint32_t empty = fewest_cycles([] {});
    const uint32_t chep = fewest_cycles([] { (void)Usb::chep(1); }) - empty;
    const uint32_t pma_rd = fewest_cycles([pma] { (void)pma[0]; }) - empty;
    const uint32_t pma_wr = fewest_cycles([pma] { pma[0] = 0x5555'AAAAu; }) - empty;
    // The driver's own copies, on that buffer.
    const uint32_t pma_wr16 = fewest_cycles([] { Usb::pma_write(usb_buffer_b(7), bytes, 64); }) - empty;
    const uint32_t pma_rd16 = fewest_cycles([] { Usb::pma_read(usb_buffer_b(7), words, 64); }) - empty;
    // submit_in() whole, on an endpoint the host does not know (IN 5 is in no
    // descriptor, so nothing asks it for the packet): 64 bytes from a
    // word-aligned source and from one a byte past, and the empty packet,
    // which is the verb without its copy. The port is brought up again at
    // the letter's end.
    const bool claimed = Usb::configure_endpoint(usb_ep_in(5), UsbEndpointType::bulk, 64);
    static uint8_t odd[65];
    const uint32_t submit64 = fewest_cycles([] { (void)Usb::submit_in(5, std::span<const uint8_t>(bytes, 64)); }) - empty;
    const uint32_t submit64_odd =
        fewest_cycles([] { (void)Usb::submit_in(5, std::span<const uint8_t>(odd + 1, 64)); }) - empty;
    const uint32_t submit0 = fewest_cycles([] { (void)Usb::submit_in(5, {}); }) - empty;
    const uint32_t sram_rd = fewest_cycles([] { (void)*static_cast<volatile uint32_t*>(&words[0]); }) - empty;
    // The class's side of a packet, for the attribution in the document, on
    // a ring of the CDC's own type (util/ring.hpp) and the verbs
    // util/usb/cdc.hpp moves a packet with: a received one's 64 bytes
    // copied into the free run and published, a sent one's run looked up
    // (the count and the span) and consumed, its bytes left to the
    // controller's copy; and that copy's other case, a packet that wraps,
    // gathered in two pieces of 32.
    static Ring<uint8_t, 2048, P> ring;
    static uint8_t gathered[64];
    const uint32_t run_in = fewest_cycles([] {
                                const std::span<uint8_t> run = ring.write_span();
                                if (run.size() >= 64u) {
                                    memcpy(run.data(), bytes, 64);
                                    ring.publish(64);
                                }
                                ring.consume(64);
                            }) - empty;
    for (uint32_t i = 0; i < 64u; ++i) {
        (void)ring.push(0);
    }
    const uint32_t run_out = fewest_cycles([] {
                                 const uint32_t queued = ring.count();
                                 const std::span<const uint8_t> run = ring.read_span();
                                 ring.consume(static_cast<uint16_t>(queued < run.size() ? 0u : run.size() - queued));
                             }) - empty;
    const uint32_t gather = fewest_cycles([] {
                                memcpy(gathered, words, 32);
                                asm volatile("" ::: "memory");
                                memcpy(gathered + 32, words + 8, 32);
                                asm volatile("" ::: "memory");
                            }) - empty;
    print(serial, "  cycles at 250 MHz (fewest of 64, the counter's own two reads taken off): CHEP read ", chep,
          ", PMA word read ", pma_rd, ", PMA word write ", pma_wr, ", the driver's 64 bytes into the PMA ", pma_wr16,
          ", out of it ", pma_rd16, ", an SRAM word read ", sram_rd, "; the erratum's wait ",
          Usb::erratum_cycles(), crlf);
    print(serial, "  the class's rings: a 64-byte packet into the free run and published ", run_in,
          ", a packet's run looked up and consumed ", run_out, ", a packet gathered in two pieces ", gather, crlf);
    print(serial, "  submit_in(): 64 bytes from an aligned source ", submit64, ", from one a byte past ", submit64_odd,
          ", the empty packet ", submit0, claimed ? "" : " - ENDPOINT NOT CLAIMED", crlf);
    // Printed, and judged against a ceiling chosen by eye, not derived: a
    // 64-byte copy is sixteen word accesses, 96 cycles at the 6 a read
    // measured above, and 400 cycles (1.6 us at 250 MHz) is four times
    // that - a verdict that catches an access path gone several times
    // slower (a wait state, a contended bus; the APB2 arbiter gives the CPU
    // half the packet memory's bandwidth, 61.4.5) and nothing finer.
    bench.verdict("a 64-byte copy into or out of the packet memory takes under 400 cycles (a ceiling chosen "
                  "by eye)",
                  claimed && pma_wr16 < 400u && pma_rd16 < 400u);
    const uint32_t took = bring_up(configure_budget_us);
    print(serial, "  brought up again in ", took, " us", crlf);
    bench.verdict("the port comes back after the spare endpoint", took != 0u && CdcPort::configured());
}

// =============================================================================
// y and k - echo (host-assisted)
// =============================================================================
void echo(bool load) {
    if (!require_configured()) {
        return;
    }
    settle_port();
    if (load) {
        Copies::arm(DmaPriority::high);
        Copies::prime();
    }
    load_on = load;
    print(serial, "  echoing every byte for 10 s", load ? " under sixteen copies" : "", ": send a stream on the port now",
          crlf);
    const uint32_t rx0 = CdcPort::rx_bytes();
    const uint32_t tx0 = CdcPort::tx_bytes();
    const uint16_t over0 = Usb::overruns();
    const uint16_t err0 = Usb::errors();
    usb_tally.reset();
    LongWindow w;
    uint32_t echoed = 0;
    uint8_t buf[64];
    while (w.elapsed_us() < 10'000'000u) {
        pump_load();
        uint32_t n = 0;
        while (n < sizeof buf && CdcPort::read_byte(buf[n])) {
            ++n;
        }
        uint32_t written = 0;
        while (written < n && w.elapsed_us() < 10'000'000u) {
            pump_load();
            written += CdcPort::write_bulk(std::span<const uint8_t>(buf + written, n - written));
        }
        echoed += n;
    }
    // The last packets out, a second more at most; the counts judge it.
    (void)wait_until<Ruler>([] { return CdcPort::tx_idle(); }, 1'000'000);
    load_on = false;
    const uint32_t blocks = load ? Copies::blocks() : 0u;
    const bool copies_ok = !load || Copies::settle_and_check();
    print(serial, "  echoed ", echoed, " bytes (received ", CdcPort::rx_bytes() - rx0, ", sent ",
          CdcPort::tx_bytes() - tx0, "), ring overruns ", CdcPort::rx_overruns(), ", packet-memory overruns ",
          Usb::overruns() - over0, ", bus errors ", Usb::errors() - err0, "; interrupts ", usb_tally.entries,
          ", worst ", usb_tally.worst, " cycles", crlf);
    bench.verdict("every byte received went back, no overrun (the host end judges the bytes)",
                  echoed > 0u && CdcPort::rx_bytes() - rx0 == echoed && CdcPort::tx_bytes() - tx0 == echoed &&
                      CdcPort::rx_overruns() == 0u && Usb::overruns() == over0);
    if (load) {
        print(serial, "  copies: ", blocks, " blocks of 2 Kbytes while the port echoed", crlf);
        // Sixteen channels start a block whenever the loop finds them idle;
        // a 2-Kbyte block takes a few microseconds alone, so ten seconds
        // give the sixteen together far more than ten thousand blocks.
        bench.verdict("the copies ran throughout (more than 10000 blocks) and every last block is exact",
                      blocks > 10'000u && copies_ok);
    }
}
void ty_echo() { echo(false); }
void tk_echo_loaded() { echo(true); }

// =============================================================================
// j - halts and clears over a running echo (host-assisted)
// =============================================================================
void tj_halts() {
    if (!require_configured()) {
        return;
    }
    settle_port();
    print(serial, "  echoing for 12 s while the host halts and clears the bulk pair: start the halt script now", crlf);
    const CdcHaltEcho seen = cdc_halt_echo<CdcPort, Usb, Device, ep_out, ep_in, Ruler>(12);
    print_halt_echo(serial, seen);
    bench.verdict("every byte received went back through the halts, both directions were seen halted, and the stack "
                  "stalled no request (the host end judges the bytes)",
                  seen.whole() && CdcPort::rx_overruns() == 0u);
}

// =============================================================================
// w - the line coding and DTR (host-assisted)
// =============================================================================
void tw_line() {
    if (!require_configured()) {
        return;
    }
    const UsbLineCoding before = CdcPort::line_coding();
    const uint32_t changes = CdcPort::coding_changes();
    const uint32_t states = CdcPort::line_state_changes();
    print(serial, "  now: ", before.baud, "/", before.data_bits, "/", before.parity, "/", before.stop_bits,
          " dtr=", CdcPort::dtr(), "; 10 s for the host to open the port at another rate and raise DTR", crlf);
    spin_long(10'000'000u);
    const UsbLineCoding after = CdcPort::line_coding();
    print(serial, "  then: ", after.baud, "/", after.data_bits, "/", after.parity, "/", after.stop_bits,
          " dtr=", CdcPort::dtr(), " rts=", CdcPort::rts(), " coding changes ", changes, " -> ",
          CdcPort::coding_changes(), ", line state changes ", states, " -> ", CdcPort::line_state_changes(), crlf);
    bench.verdict("the host's SET_LINE_CODING landed through the control data stage: 19200 7E2 reads back",
                  CdcPort::coding_changes() > changes && after.baud == 19200u && after.data_bits == 7u &&
                      after.parity == 2u && after.stop_bits == 2u);
    bench.verdict("the host's SET_CONTROL_LINE_STATE landed: DTR raised",
                  CdcPort::line_state_changes() > states && CdcPort::dtr());
}

// =============================================================================
// v and l - throughput (host-assisted)
// =============================================================================
void throughput(bool load) {
    if (!require_configured()) {
        return;
    }
    settle_port();
    if (load) {
        Copies::arm(DmaPriority::high);
        Copies::prime();
    }
    load_on = load;
    print(serial, "  device -> host for 3 s", load ? " under sixteen copies" : "", ", from the port's open: read it now",
          crlf);
    (void)wait_host_open();   // a host that never opens leaves the count the verdict judges short
    uint8_t pattern[64];
    uint8_t next = 0;

    // THE PROGRAM SIDE'S MASKED WINDOW: the class's guard timed while
    // 64-byte writes launch their packet from idle; the bytes are the
    // counting pattern the host checks. The figures are printed; what is
    // judged is the shape: both kinds of packet met (util/usb/cdc_meter.hpp
    // derives why they must be), a packet in one run handed over under one
    // guard, a wrapped one under two with its gather between them.
    const CdcLaunchCosts launch = cdc_launch_costs<CdcPort, CdcPlatform, Ruler>(next);
    print_launch_costs(serial, launch);
    bench.verdict("every launching write was taken whole; a packet that lies in one run of the ring took one guard, a "
                  "wrapped one two, each as the ring's byte position foretold, and both were met",
                  launch.all_taken && launch.as_placed && launch.in_run.writes != 0u && launch.wrapped.writes == launch.must_wrap &&
                      launch.wrapped.writes != 0u && launch.in_run.writes + launch.wrapped.writes == 32u);

    const uint32_t tx0 = CdcPort::tx_bytes();
    usb_tally.reset();
    Stopwatch<Ruler> sw;
    sw.start();
    const uint32_t pour = us_cycles<Ruler>(3'000'000);
    while (sw.elapsed() < pour) {
        for (uint8_t i = 0; i < 64u; ++i) {
            pattern[i] = next++;
        }
        uint32_t written = 0;
        while (written < 64u && sw.elapsed() < pour) {
            pump_load();
            written += CdcPort::write_bulk(std::span<const uint8_t>(pattern + written, 64u - written));
        }
    }
    (void)wait_until<Ruler>([] { return CdcPort::tx_idle(); }, 1'000'000);
    const uint32_t sent = CdcPort::tx_bytes() - tx0;
    const uint32_t in_entries = usb_tally.entries;
    const uint32_t in_cycles = usb_tally.cycles;
    const uint32_t in_worst = usb_tally.worst;
    const uint32_t in_packets = (sent + 63u) / 64u;
    print(serial, "  sent ", sent, " bytes in 3 s: ", sent / 3000u, " KB/s; ", in_packets, " packets, ", in_entries,
          " interrupts, ", in_entries != 0u ? in_cycles / in_entries : 0u, " cycles each (worst ", in_worst, ")", crlf);
    // A floor at a quarter of the full-speed bus's bulk figure (19 packets
    // of 64 bytes a frame, 1216 KB/s): a liveness floor, the rate itself
    // is printed and compared in docs/stm32h5/usb.md.
    bench.verdict("the device pours more than a quarter of the bus's figure (304 KB/s) into the port, one "
                  "interrupt a packet at most",
                  sent > 912'000u && in_entries <= in_packets + 8u);

    print(serial, "  host -> device: write the port now, the two seconds count from the first byte", crlf);
    uint8_t b = 0;
    // Five seconds for the host's first byte; a host that never writes
    // leaves the count the verdict judges at zero.
    (void)wait_until<Ruler>(
        [&b] {
            pump_load();
            return CdcPort::read_byte(b);
        },
        5'000'000);
    const uint32_t rx0 = CdcPort::rx_bytes();
    const uint16_t over0 = Usb::overruns();
    usb_tally.reset();
    sw.start();
    while (sw.elapsed() < us_cycles<Ruler>(2'000'000)) {
        pump_load();
        while (CdcPort::read_byte(b)) {
        }
    }
    const uint32_t got = CdcPort::rx_bytes() - rx0;
    const uint32_t out_entries = usb_tally.entries;
    const uint32_t out_cycles = usb_tally.cycles;
    const uint32_t out_packets = (got + 63u) / 64u;
    load_on = false;
    const uint32_t blocks = load ? Copies::blocks() : 0u;
    const bool copies_ok = !load || Copies::settle_and_check();
    print(serial, "  received ", got, " bytes in 2 s: ", got / 2000u, " KB/s; ", out_packets, " packets, ",
          out_entries, " interrupts, ", out_entries != 0u ? out_cycles / out_entries : 0u, " cycles each (worst ",
          usb_tally.worst, "), ring overruns ", CdcPort::rx_overruns(), ", packet-memory overruns ",
          Usb::overruns() - over0, crlf);
    bench.verdict("the device takes more than a quarter of the bus's figure (304 KB/s) with no overrun, one "
                  "interrupt a packet at most",
                  got > 608'000u && CdcPort::rx_overruns() == 0u && Usb::overruns() == over0 &&
                      out_entries <= out_packets + 8u);
    if (load) {
        print(serial, "  copies: ", blocks, " blocks of 2 Kbytes during the two phases", crlf);
        bench.verdict("the copies ran throughout (more than 5000 blocks) and every last block is exact",
                      blocks > 5'000u && copies_ok);
    }
}
void tv_throughput() { throughput(false); }
void tl_throughput_loaded() { throughput(true); }

// =============================================================================
// x - NAK flow control (host-assisted)
// =============================================================================
void tx_nak() {
    if (!require_configured()) {
        return;
    }
    settle_port();
    print(serial, "  send a counting pattern (0,1,2,... modulo 256) now: the device reads nothing for 2 s, then "
                  "drains for 8 s",
          crlf);
    // Nothing is read for two seconds: the receive ring fills, the class
    // stops arming the endpoint, the double buffer's grant is withheld
    // and the host is NAKed - USB's own flow control, which costs no byte.
    const uint32_t rx0 = CdcPort::rx_bytes();
    spin_us<Ruler>(2'000'000);
    const uint8_t armed = Usb::out_armed(ep_out);
    const uint32_t held = CdcPort::rx_bytes() - rx0;
    print(serial, "  after the 2 s pause: ", held, " bytes taken in of a ", CdcPort::rx_capacity(),
          "-byte ring, the endpoint holds ", armed, " credits, overruns ", CdcPort::rx_overruns(), crlf);
    uint8_t b = 0;
    bool first = true;
    uint8_t expected = 0;
    uint32_t got = 0;
    uint32_t breaks = 0;
    LongWindow w;
    uint32_t last_byte = 0;
    while (w.elapsed_us() < 8'000'000u) {
        if (!CdcPort::read_byte(b)) {
            if (got != 0u && w.elapsed_us() - last_byte > 1'000'000u) {
                break;   // the host has stopped and the ring is empty
            }
            continue;
        }
        last_byte = w.elapsed_us();
        if (first) {
            first = false;
        } else if (b != expected) {
            ++breaks;
        }
        expected = static_cast<uint8_t>(b + 1u);
        ++got;
    }
    print(serial, "  drained ", got, " bytes, ", breaks, " breaks in the counting pattern, overruns ",
          CdcPort::rx_overruns(), crlf);
    // The class arms a packet only while a whole packet's room stands
    // behind each armed one, two at most (util/usb/cdc.hpp): the ring stops
    // taking between capacity - 2 x 64 and capacity.
    bench.verdict("with nobody reading, the ring took one ringful (capacity - 128 .. capacity) and the endpoint "
                  "ran out of credits - the host saw NAKs from there on",
                  armed == 0u && held >= CdcPort::rx_capacity() - 128u && held <= CdcPort::rx_capacity());
    bench.verdict("every byte followed the last through the NAK window: a NAK costs no byte",
                  got > 0u && breaks == 0u && CdcPort::rx_overruns() == 0u);
}

// =============================================================================
// t - the zero-length packet that closes a run of full ones (host-assisted)
// =============================================================================
void tt_zlp() {
    if (!require_configured()) {
        return;
    }
    settle_port();
    constexpr uint32_t run = 1024;   // sixteen whole packets and not a byte more
    static_assert(run % 64u == 0u, "the point of this letter is a whole number of full packets");
    print(serial, "  open the port: ", run, " bytes - a whole number of full packets - go once it is open", crlf);
    const bool open = wait_host_open();
    const uint32_t tx0 = CdcPort::tx_bytes();
    const uint32_t ins0 = Delayed<CdcPort>::in_completions;
    uint8_t buf[64];
    uint8_t next = 0;
    Stopwatch<Ruler> sw;
    sw.start();
    const uint32_t pour = us_cycles<Ruler>(3'000'000);
    uint32_t sent = 0;
    while (sent < run && sw.elapsed() < pour) {
        const uint32_t want = run - sent < sizeof buf ? run - sent : sizeof buf;
        for (uint32_t i = 0; i < want; ++i) {
            buf[i] = next++;
        }
        uint32_t written = 0;
        while (written < want && sw.elapsed() < pour) {
            written += CdcPort::write_bulk(std::span<const uint8_t>(buf + written, want - written));
        }
        sent += written;
    }
    (void)wait_until<Ruler>([] { return CdcPort::tx_idle(); }, 1'000'000);
    const uint32_t took = sw.elapsed() / cycles_per_us;
    const uint32_t ins = Delayed<CdcPort>::in_completions - ins0;
    print(serial, "  sent ", CdcPort::tx_bytes() - tx0, " bytes in ", took, " us, ", ins,
          " IN completions, transmitter idle=", CdcPort::tx_idle(), crlf);
    // What discriminates the empty packet is on this side: the class arms
    // it when the sixteenth full packet completes with nothing queued, and
    // its own completion is the seventeenth; without it there would be
    // sixteen. The host's read of 1024 bytes returns at its 1024th byte
    // whether or not an empty packet follows, so the host end only reports.
    bench.verdict("the whole run went out as sixteen full packets and the zero-length packet after them: "
                  "seventeen IN completions, then the transmitter idle",
                  open && CdcPort::tx_bytes() - tx0 == run && ins == run / 64u + 1u && CdcPort::tx_idle());
}

// =============================================================================
// u - what the double buffer is worth (host-assisted)
// =============================================================================
/// Two seconds of the host's writes counted from its first byte, the
/// vector held `spin_us` before the stack runs: bytes received, and the
/// overruns judged.
template <typename Port>
uint32_t count_writes(uint32_t vector_us, uint32_t class_us) {
    vector_spin = vector_us * cycles_per_us;
    Delayed<Port>::spin = class_us * cycles_per_us;
    uint8_t b = 0;
    (void)wait_until<Ruler>([&b] { return Port::read_byte(b); }, 8'000'000);
    const uint32_t rx0 = Port::rx_bytes();
    Stopwatch<Ruler> sw;
    sw.start();
    while (sw.elapsed() < us_cycles<Ruler>(2'000'000)) {
        while (Port::read_byte(b)) {
        }
    }
    vector_spin = 0;
    Delayed<Port>::spin = 0;
    return Port::rx_bytes() - rx0;
}

void tu_shared() {
    detach();
    Usb::release();
    shared_mode = true;
    const bool up = Usb::init<SharedDescriptors, usb_kernel>(clock);
    if (up) {
        SharedDevice::start();
    }
    const bool configured = up && wait_until<Ruler>([] { return SharedDevice::configured(); }, configure_budget_us);
    const bool folded = !Usb::double_buffered(usb_ep_out(2)) &&
                        Usb::register_of(usb_ep_out(2)) == Usb::register_of(usb_ep_in(2));
    print(serial, "  the bulk pair on one number: configured=", configured, ", OUT 2 double-buffered=",
          Usb::double_buffered(usb_ep_out(2)), ", OUT and IN in register ", Usb::register_of(usb_ep_out(2)), "/",
          Usb::register_of(usb_ep_in(2)), "; write the port for the whole letter", crlf);
    const uint16_t over0 = Usb::overruns();
    const uint32_t single = count_writes<SharedPort>(0, 0);
    const uint32_t single_vector = count_writes<SharedPort>(20, 0);
    const uint32_t single_class = count_writes<SharedPort>(0, 20);
    const bool shared_clean = SharedPort::rx_overruns() == 0u;
    detach();
    Usb::release();
    shared_mode = false;
    const uint32_t took = bring_up(configure_budget_us);
    const uint32_t dbl = count_writes<CdcPort>(0, 0);
    const uint32_t dbl_vector = count_writes<CdcPort>(20, 0);
    const uint32_t dbl_class = count_writes<CdcPort>(0, 20);
    print(serial, "  host -> device, KB/s over 2 s each: single-buffered ", single / 2000u, ", the vector held 20 us ",
          single_vector / 2000u, ", the class held 20 us ", single_class / 2000u, "; double-buffered ", dbl / 2000u,
          ", the vector held 20 us ", dbl_vector / 2000u, ", the class held 20 us ", dbl_class / 2000u,
          "; overruns ", Usb::overruns() - over0, crlf);
    bench.verdict("the class's default numbers fold the OUT into the IN's register, single-buffered, and the port "
                  "carries bytes with no overrun",
                  configured && folded && single > 0u && shared_clean && Usb::overruns() == over0);
    print(serial, "  back to the two numbers in ", took, " us", crlf);
    bench.verdict("the double-buffered port is configured again and carries bytes, unheld and with the vector "
                  "held 20 us",
                  took != 0u && CdcPort::configured() && dbl > 0u && dbl_vector > 0u && CdcPort::rx_overruns() == 0u);
    // The mechanism, judged: the double buffer re-grants at the service's
    // first store, before the class runs, so a class held 20 us costs it
    // nothing the single buffer (re-armed by the class, after the hold) does
    // not lose more of. A packet is some 45 us on the wire and the host
    // offers one every 67 us here (954 KB/s): 20 us more of NAK window per
    // packet must cost the single buffer at least a tenth. The reference is
    // this letter's own unheld count (dbl), never zero once the host writes:
    // a host that wrote nothing fails the verdict above.
    bench.verdict("held 20 us in the class, the double buffer keeps nine tenths of its own unheld rate and beats "
                  "the single buffer's by a tenth or more",
                  dbl > 0u && dbl_class * 10u >= dbl * 9u && dbl_class * 10u >= single_class * 11u);
}

// =============================================================================
// o - the single-buffered OUT's bytes (host-assisted)
// =============================================================================
void to_single_bytes() {
    detach();
    Usb::release();
    shared_mode = true;
    const bool up = Usb::init<SharedDescriptors, usb_kernel>(clock);
    if (up) {
        SharedDevice::start();
    }
    const bool configured = up && wait_until<Ruler>([] { return SharedDevice::configured(); }, configure_budget_us);
    const uint8_t r = Usb::register_of(usb_ep_out(2));
    const bool single = configured && !Usb::double_buffered(usb_ep_out(2)) && r == Usb::register_of(usb_ep_in(2));
    print(serial, "  the bulk pair on one number: configured=", configured, ", single-buffered=", single,
          "; write a counting pattern (0,1,2,... modulo 256) on the port now: every byte compared for 10 s", crlf);
    const uint16_t over0 = Usb::overruns();
    uint8_t b = 0;
    // Eight seconds for the host's open and first byte; a host that never
    // writes leaves the count the verdict judges at zero.
    const bool came = wait_until<Ruler>([&b] { return SharedPort::read_byte(b); }, 8'000'000);
    uint8_t expected = static_cast<uint8_t>(b + 1u);
    uint32_t got = came ? 1u : 0u;
    uint32_t breaks = 0;
    uint32_t windows = 0;
    uint32_t stood = 0;
    uint32_t granted_over = 0;
    LongWindow w;
    uint32_t next_window = 2'000;
    while (came && w.elapsed_us() < 10'000'000u) {
        const uint32_t now = w.elapsed_us();
        bool have = false;
        if (now >= next_window) {
            // A packet in the ring first (read nothing until one lands), so
            // the read below has a byte to pop and re-arms the endpoint.
            if (SharedPort::read_span().empty()) {
                continue;
            }
            next_window = now + 2'000;
            ++windows;
            // THE WINDOW. Interrupts masked 150 us: the endpoint stands
            // VALID (the class re-armed it at the last packet) and the host
            // writes a packet every 67 us or so, so one completes and its
            // VTRX stands unserved. The read pops a byte and re-arms -
            // read_byte() takes the class's guard and calls submit_out(),
            // which must refuse while VTRX stands. Then 150 us more masked:
            // a re-arm granted over the unserved packet would let the next
            // one land in the same buffer, and the pattern would break.
            InterruptGuard guard;
            spin_us<Ruler>(150);
            const bool vtrx = (Usb::chep(r) & usb_chep_vtrx) != 0u;
            have = SharedPort::read_byte(b);
            const uint32_t after = Usb::chep(r);
            if (vtrx) {
                ++stood;
                if (((after & usb_chep_statrx) >> 12) == usb_stat_valid) {
                    ++granted_over;
                }
            }
            spin_us<Ruler>(150);
        } else {
            have = SharedPort::read_byte(b);
        }
        if (!have) {
            continue;
        }
        if (b != expected) {
            ++breaks;
        }
        expected = static_cast<uint8_t>(b + 1u);
        ++got;
    }
    const bool clean = SharedPort::rx_overruns() == 0u && Usb::overruns() == over0;
    detach();
    Usb::release();
    shared_mode = false;
    const uint32_t took = bring_up(configure_budget_us);
    print(serial, "  compared ", got, " bytes (", got / 10'000u, " KB/s), ", breaks, " breaks in the counting pattern; ",
          windows, " masked windows, a completion standing at the re-arm in ", stood, ", the re-arm granted over it in ",
          granted_over, "; overruns ring ", SharedPort::rx_overruns(), " packet memory ", Usb::overruns() - over0,
          "; back to the two numbers in ", took, " us", crlf);
    bench.verdict("the class's default numbers give a single-buffered OUT sharing the IN's register",
                  single);
    // A liveness floor: a quarter of the bus's bulk figure (1216 KB/s) over
    // the ten seconds; the masked windows take some 15 % of the time.
    bench.verdict("every byte of more than 3 MB followed the last: no break, no overrun",
                  got > 3'040'000u && breaks == 0u && clean);
    bench.verdict("a completion stood unserved at the class's re-arm (the window did its work) and the re-arm was "
                  "never granted over it (STATRX VALID with VTRX up)",
                  stood > 0u && granted_over == 0u);
    bench.verdict("the double-buffered port is configured again", took != 0u && CdcPort::configured());
}

// =============================================================================
// s - the host's suspend, and the device's remote wake-up (host-assisted)
// =============================================================================
void ts_suspend() {
    if (!require_configured()) {
        return;
    }
    const uint32_t suspends = Usb::suspends();
    const uint32_t wakeups = Usb::wakeups();
    print(serial, "  20 s for the host to let the port suspend (runtime autosuspend, the port closed)", crlf);
    LongWindow w;
    uint32_t suspended_at = 0;
    while (w.elapsed_us() < 20'000'000u) {
        if (Usb::suspends() != suspends && Usb::suspended()) {
            suspended_at = w.elapsed_us();
            break;
        }
    }
    const bool rdy = Usb::suspend_effective();
    const uint16_t frame_frozen = Usb::frame();
    spin_us<Ruler>(500'000);
    const bool frozen = Usb::frame() == frame_frozen && Usb::suspended();
    print(serial, "  suspended at ", suspended_at / 1000u, " ms (0 = never), SUSPRDY ", rdy, ", the frame number held ",
          frozen, crlf);
    bench.verdict("the host's suspend reaches the device: SUSP, SUSPEN set, SUSPRDY confirmed, no frames for "
                  "500 ms",
                  suspended_at != 0u && rdy && frozen);
    if (suspended_at == 0u) {
        return;
    }
    // Remote wake-up: L2RES for 5 ms, inside 61.6.1's 1..15 ms.
    Usb::remote_wakeup(true);
    spin_us<Ruler>(5'000);
    Usb::remote_wakeup(false);
    const uint32_t t0 = Ruler::now();
    const bool resumed = wait_until<Ruler>([] { return !Usb::suspended() && Usb::locked(); }, 1'000'000);
    const uint32_t took = (Ruler::now() - t0) / cycles_per_us;
    print(serial, "  resume signalled 5 ms: awake=", !Usb::suspended(), " locked=", Usb::locked(), " after ", took,
          " us; wake-ups ", Usb::wakeups() - wakeups, ", still configured=", Device::configured(), crlf);
    bench.verdict("the device's resume signalling wakes the host, which resumes the bus: WKUP, frames again, the "
                  "configuration kept",
                  resumed && Usb::wakeups() != wakeups && Device::configured() && CdcPort::configured());
}

// =============================================================================
// r - release() and a CRS the program started
// =============================================================================
/// The CRS running against the LSE (stm32h5/crs.hpp), as a program does for
/// another user of the HSI48: the oscillator started, then the loop.
bool crs_on_the_lse() {
    Rcc::hsi48_enable(true);
    return Rcc::hsi48_wait_ready() &&
           Crs::start({.sync = CrsSync::lse,
                       .reload = crs_reload_for(board::lse_hz),
                       .felim = crs_felim_for(crs_reload_for(board::lse_hz) + 1u, hsi48_trim_step_ppm)});
}

void tr_release() {
    if (!wait_until<Ruler>([] { return Rcc::lse_ready(); }, 3'000'000)) {
        bench.verdict("the LSE runs (the CRS's reference here)", false);
        return;
    }
    detach();
    Usb::release();
    const uint32_t sel_released = Rcc::kernel_clock(4, usb_select_pos, 2);
    const bool crs_after_ours = Crs::running();
    // The program's own CRS, then a release() with nothing to give back.
    const bool mine = crs_on_the_lse();
    Usb::release();
    const bool kept_over_a_second = mine && Crs::running();
    print(serial, "  after release(): USBSEL ", sel_released, ", the CRS ", crs_after_ours ? "running" : "stopped",
          "; a CRS started on the LSE by the program, release() called again: ",
          kept_over_a_second ? "still running" : "STOPPED", crlf);
    bench.verdict("release() leaves USBSEL at no clock and the CRS the driver started stopped, and called again it "
                  "leaves alone a CRS the program started since",
                  sel_released == 0u && !crs_after_ours && kept_over_a_second);
    if constexpr (usb_kernel != UsbKernel::hsi48) {
        // The CRS is the program's, the USB on a PLL: up, then released.
        const bool up = Usb::init<Descriptors, usb_kernel>(clock);
        const bool beside = Crs::running();
        Usb::release();
        const CrsStatus s0 = Crs::status();
        Crs::clear();
        spin_us<Ruler>(1'000);
        const CrsStatus s = Crs::status();
        print(serial, "  the USB brought up on a PLL beside it ", up ? "ok" : "FAILED", ", the CRS ",
              beside ? "running" : "STOPPED", "; after its release() ", Crs::running() ? "running" : "STOPPED",
              ", SYNC seen before ", s0.sync_ok || s0.sync_warn, " and after ", s.sync_ok || s.sync_warn, crlf);
        bench.verdict("the USB on a PLL brought up and released leaves the program's CRS running, its SYNCs coming",
                      up && beside && Crs::running() && (s.sync_ok || s.sync_warn));
    }
    Crs::stop();
    Rcc::hsi48_enable(false);
    const uint32_t took = bring_up(configure_budget_us);
    bench.verdict("the port is configured again", took != 0u && CdcPort::configured());
}

// =============================================================================
// p - a Stop with the device configured
// =============================================================================
void tp_stop() {
    if (!require_configured()) {
        return;
    }
    using Site = Stm32h5SleepSite<SysClock>;
    using Wake = Lptim<2>;
    const uint32_t resets0 = Device::resets();
    const uint32_t setups0 = Device::setups();
    const uint32_t errors0 = Usb::errors();
    const uint32_t wake0 = Usb::wakeups();
    bool stopped = false;
    bool restored = false;
    bool crs_kept = false;
    uint32_t cr_woke = 0;
    uint8_t tries = 0;
    // A 5 ms Stop at SVOS3, ended by LPTIM2 on the LSE; a USB event pending
    // at the WFI lets it fall through, so it is tried again until STOPF says
    // the chip stopped.
    Ticker::pause();
    while (!stopped && tries < 20u) {
        ++tries;
        Wake::init();
        Wake::kernel_clock(LptimClock::lse);
        const bool armed = lptim_bring_up<Wake>({.prescaler = LptimPrescaler::div1}, LptimFlag::arrm, 164u) &&
                           Wake::wake_line(true) && Wake::start_continuous();
        (void)console_drain<Ruler, Serial>();
        Nvic::clear_pending(Wake::irq());
        Nvic::enable(Wake::irq());
        SCB->ICSR = SCB_ICSR_PENDSTCLR_Msk;
        Pwr::clear_mode_flags();
        __disable_irq();
        (void)Pwr::arm(PwrMode::stop, StopConfig{});
        __DSB();
        __WFI();
        cr_woke = RCC->CR;
        (void)Pwr::arm(PwrMode::sleep);
        restored = Site::resume_clock();
        __enable_irq();
        stopped = armed && Pwr::stop_flag();
        Nvic::disable(Wake::irq());
        Wake::release();
    }
    crs_kept = Crs::running();
    const bool hsi48_off = !Rcc::hsi48_ready();
    const bool still = Device::configured();
    // FNR stands through the Stop and takes the host's number at the next
    // SOF: two milliseconds put the window after that jump.
    spin_us<Ruler>(2'000);
    const uint16_t f0 = Usb::frame();
    spin_us<Ruler>(20'000);
    const uint16_t frames_off = static_cast<uint16_t>((Usb::frame() - f0) & 0x7FFu);
    if constexpr (usb_kernel == UsbKernel::hsi48) {
        Rcc::hsi48_enable(true);
        (void)Rcc::hsi48_wait_ready();
    }
    spin_us<Ruler>(2'000);
    const uint16_t f1 = Usb::frame();
    spin_us<Ruler>(20'000);
    const uint16_t frames_on = static_cast<uint16_t>((Usb::frame() - f1) & 0x7FFu);
    Ticker::resume();
    Ticker::advance(5u);
    print(serial, "  a 5 ms Stop (", tries, " tries): RCC_CR at the wake ", hex(cr_woke), ", resume_clock() ",
          restored, "; the HSI48 ", hsi48_off ? "off" : "on", ", the CRS ", crs_kept ? "running" : "stopped",
          ", the device ", still ? "still configured" : "no longer configured", "; frames in 20 ms ", frames_off,
          usb_kernel == UsbKernel::hsi48 ? ", and with the HSI48 started again " : ", and in the next ones ", frames_on,
          crlf);
    print(serial, "  since: resets ", Device::resets() - resets0, ", setups ", Device::setups() - setups0, ", wake-ups ",
          Usb::wakeups() - wake0, ", bus errors ", Usb::errors() - errors0, ", state ", state_name(Device::state()),
          ", suspended ", Usb::suspended(), crlf);
    bench.verdict("the chip stopped and resume_clock() put the tree back", stopped && restored);
    if constexpr (usb_kernel == UsbKernel::hsi48) {
        bench.verdict("the Stop left the HSI48 off and the block deaf (no frame counted) until the HSI48 is started "
                      "again; the CRS's own bits are kept",
                      hsi48_off && frames_off == 0u && crs_kept && frames_on >= 19u && frames_on <= 21u);
    } else {
        bench.verdict("on a PLL output the block hears the frames again with resume_clock() alone",
                      frames_off >= 19u && frames_off <= 21u && frames_on >= 19u && frames_on <= 21u);
    }
    const uint32_t took = bring_up(configure_budget_us);
    print(serial, "  stop(), release(), init() and start(): configured in ", took, " us", crlf);
    bench.verdict("the way back that always works: the device taken off the bus, the block set up again, the host "
                  "configures it",
                  took != 0u && CdcPort::configured());
}

void banner() {
    print(serial, crlf,
          "test_stm32h5_usb - the STM32H5 USB device under the CDC ACM stack; the port on the host is the other "
          "end; clk=",
          SysClock::hz, " Hz, usb=", kernel_name, crlf);
    bench.menu();
}

}  // namespace

// ---- target glue ------------------------------------------------------------
extern "C" void USART1_IRQHandler() { (void)Serial::isr(); }
extern "C" void SysTick_Handler() { brio::Ticker::tick(); }
extern "C" void LPTIM2_IRQHandler() { (void)brio::Lptim<2>::isr(); }
extern "C" void USB_DRD_FS_IRQHandler() {
    const uint32_t t0 = brio::CycleCounter::now();
    while (brio::CycleCounter::now() - t0 < vector_spin) {
    }
    if (shared_mode) {
        SharedDevice::isr();
    } else {
        Device::isr();
    }
    const uint32_t d = brio::CycleCounter::now() - t0;
    usb_tally.entries = usb_tally.entries + 1u;
    usb_tally.cycles = usb_tally.cycles + d;
    if (d > usb_tally.worst) {
        usb_tally.worst = d;
    }
}

int main() {
    const bool clock_ok = SysClock::init();
    (void)brio::CycleCounter::init();   // the M33 here implements CYCCNT (DWT_CTRL.NOCYCCNT reads 0)
    const bool serial_ok = Serial::init(clock, 115200);
    const bool tick_ok = brio::Ticker::init(clock);
    build_serial_string();
    (void)brio::Rcc::lse_enable(brio::LseDrive::medium_high);   // letters r and p wait for it
    brio::enable_interrupts();

    // The port is brought up at boot so the host has something to open
    // before any letter runs; letter a takes the block down and brings it
    // back, so it measures the same bring-up from nothing.
    usb_up = Usb::init<Descriptors, usb_kernel>(clock);
    if (usb_up) {
        Device::start();
    }

    bench.letter('a', "the block, and the host enumerating the device", ta_enumerate);
    bench.letter('b', "the registers and the claims that are refused", tb_claims);
    bench.letter('c', "the frame counter and the block's state", tc_frames);
    bench.letter('d', "the CRS trimming the HSI48 to the frames", td_crs);
    bench.letter('e', "a reconnect through DPPU", te_reconnect);
    bench.letter('f', "suspend before the host notices the device", tf_suspend);
    bench.letter('g', "the stall bits and the data toggle", tg_stall);
    bench.letter('h', "the cost of the block's accesses", th_cost);
    bench.letter('r', "release() and a CRS the program started", tr_release);
    bench.letter('p', "a Stop with the device configured (the host attached, outside the all-key)", tp_stop, false);
    bench.letter('y', "echo for 10 s (host-assisted)", ty_echo, false);
    bench.letter('j', "halts and clears over a running echo (host-assisted)", tj_halts, false);
    bench.letter('w', "the line coding and DTR from the host (host-assisted)", tw_line, false);
    bench.letter('v', "throughput both ways (host-assisted)", tv_throughput, false);
    bench.letter('x', "NAK flow control (host-assisted)", tx_nak, false);
    bench.letter('t', "the zero-length packet closing a full run (host-assisted)", tt_zlp, false);
    bench.letter('s', "the host's suspend and the remote wake-up (host-assisted)", ts_suspend, false);
    bench.letter('u', "the double buffer's worth: one number for the pair (host-assisted)", tu_shared, false);
    bench.letter('o', "the single-buffered OUT's bytes compared (host-assisted)", to_single_bytes, false);
    bench.letter('k', "echo under sixteen copies (host-assisted)", tk_echo_loaded, false);
    bench.letter('l', "throughput under sixteen copies (host-assisted)", tl_throughput_loaded, false);

    if (serial_ok) {
        brio::print(serial, brio::crlf, "boot: clk=", clock_ok ? (SysClock::hz == 250'000'000u ? "PLL250" : "PLL240") : "FAILED", " tick=",
                    tick_ok ? "SysTick" : "FAILED", " usb=", usb_up ? "up" : "FAILED", brio::crlf);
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
        } else if (!bench.handle(static_cast<char>(c))) {
            brio::print(serial, "unknown letter (? for the menu)", brio::crlf);
        }
        bench.prompt();
    }
}
