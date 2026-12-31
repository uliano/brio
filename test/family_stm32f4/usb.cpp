// USB OTG device-mode family smoke TU (RM0383 ch. 22, RM0390 ch. 31,
// RM0090 ch. 34 and 35): the OTG core as the endpoint controller of the
// active-object device (util/usb/usb_device.hpp) and its CDC port
// (util/usb/cdc_port.hpp), and the reset cause it reads. What varies
// across the pack is not the
// programmer's model - it is one Synopsys core at one or two base
// addresses - but WHICH CORES a part carries and which of the three
// GCCFG generations it has, so that is what this TU pins down, twice
// over where two independent header symbols can be made to agree.
//
// A family fixture is the one place that may ask the header a question
// TWICE, by two independent symbols, and assert the two answers agree.
#include <span>

#include "kernel/event_queue.hpp"
#include "kernel/tenuto.hpp"
#include "stm32f4/device_tables.hpp"
#include "stm32f4/platform.hpp"
#include "stm32f4/reset.hpp"
#include "stm32f4/usb.hpp"
#include "util/reset_cause.hpp"
#include "util/usb/cdc_port.hpp"
#include "util/usb/usb_device.hpp"

using namespace brio;

// ---- the reserve's own answers, on every part ---------------------------------

// A core is present exactly when it has a vector, and the vector is a
// different symbol in the pack from the base address.
static_assert(otg_present(OtgCore::fs) == (otg_irq(OtgCore::fs) != NonMaskableInt_IRQn),
              "the OTG_FS core and its global interrupt come and go together");
static_assert(otg_present(OtgCore::hs) == (otg_irq(OtgCore::hs) != NonMaskableInt_IRQn),
              "the OTG_HS core and its global interrupt come and go together");
static_assert(otg_present(OtgCore::fs) == (otg_wakeup_irq(OtgCore::fs) != NonMaskableInt_IRQn));
static_assert(otg_present(OtgCore::hs) == (otg_wakeup_irq(OtgCore::hs) != NonMaskableInt_IRQn));

// ... and exactly when exti.hpp's reserve derives its wake-up line, which
// is a third derivation of the same fact.
static_assert(otg_present(OtgCore::fs) == exti_line_implemented(otg_wakeup_exti_line(OtgCore::fs)));
static_assert(otg_present(OtgCore::hs) == exti_line_implemented(otg_wakeup_exti_line(OtgCore::hs)));

// A part with any core has a GCCFG generation, and a part with none has
// none: the VBUS style is derived from bit names, the presence from base
// addresses, and the two must agree.
static_assert((otg_vbus_style() != OtgVbusStyle::none) ==
                  (otg_present(OtgCore::fs) || otg_present(OtgCore::hs)),
              "GCCFG's bits exist exactly where an OTG core does");

// The gates: the FS core's on AHB2, the HS core's on AHB1, on every part
// that has them.
static_assert(!otg_facts(OtgCore::fs).gate_on_ahb1);
static_assert(otg_facts(OtgCore::hs).gate_on_ahb1 == otg_present(OtgCore::hs));
static_assert((otg_facts(OtgCore::fs).clock_mask != 0u) == otg_present(OtgCore::fs));
static_assert((otg_facts(OtgCore::hs).ulpi_clock_mask != 0u) == otg_present(OtgCore::hs));

// The manuals' constants: the FIFO RAM per core, the endpoint numbers per
// core and revision (RM0383 22.2.3, RM0090 35.2.3; RM0390 table 221, RM0386
// table 255). The later revision has a second mark in the header, the
// B-session override of GOTGCTL.
#if defined(USB_OTG_GOTGCTL_BVALOEN)
constexpr bool newer_core = true;
#else
constexpr bool newer_core = false;
#endif
static_assert(newer_core == (otg_vbus_style() == OtgVbusStyle::vbus_detect));
#if defined(USB_OTG_FS_PERIPH_BASE)
static_assert(USB_OTG_FS_MAX_OUT_ENDPOINTS == USB_OTG_FS_MAX_IN_ENDPOINTS, "the core has as many OUT endpoints as IN");
#endif
#if defined(USB_OTG_HS_PERIPH_BASE)
static_assert(USB_OTG_HS_MAX_OUT_ENDPOINTS == USB_OTG_HS_MAX_IN_ENDPOINTS, "the core has as many OUT endpoints as IN");
// The ULPI clock's two enables are AHB1ENR's and AHB1LPENR's bit 30 (RM0090
// 6.3.10 and 6.3.15, RM0390 and RM0386 the same).
static_assert(otg_facts(OtgCore::hs).ulpi_clock_mask == 1UL << 30 && otg_facts(OtgCore::hs).ulpi_sleep_mask == 1UL << 30);
#endif
static_assert(otg_facts(OtgCore::fs).ulpi_clock_mask == 0u && otg_facts(OtgCore::fs).ulpi_sleep_mask == 0u,
              "the OTG_FS has no ULPI clock");
static_assert(!otg_present(OtgCore::fs) ||
              (otg_facts(OtgCore::fs).fifo_words == 320u && otg_facts(OtgCore::fs).endpoints == (newer_core ? 6u : 4u)));
static_assert(!otg_present(OtgCore::hs) ||
              (otg_facts(OtgCore::hs).fifo_words == 1024u &&
               otg_facts(OtgCore::hs).endpoints == (newer_core ? 9u : 6u)));

// The pads the datasheets bond, and the PHY select only the HS core needs.
static_assert(!otg_present(OtgCore::fs) ||
              (otg_facts(OtgCore::fs).dm_port == 'A' && otg_facts(OtgCore::fs).dm_pin == 11u &&
               otg_facts(OtgCore::fs).dp_port == 'A' && otg_facts(OtgCore::fs).dp_pin == 12u &&
               otg_facts(OtgCore::fs).pad_function == 10u &&
               !otg_facts(OtgCore::fs).phy_select_writable));
static_assert(!otg_present(OtgCore::hs) ||
              (otg_facts(OtgCore::hs).dm_port == 'B' && otg_facts(OtgCore::hs).dm_pin == 14u &&
               otg_facts(OtgCore::hs).dp_port == 'B' && otg_facts(OtgCore::hs).dp_pin == 15u &&
               otg_facts(OtgCore::hs).pad_function == 12u &&
               otg_facts(OtgCore::hs).phy_select_writable));
static_assert(!otg_present(OtgCore::fs) || gpio_port_present(otg_facts(OtgCore::fs).dm_port));
static_assert(!otg_present(OtgCore::hs) || gpio_port_present(otg_facts(OtgCore::hs).dm_port));

// ---- the driver, where the part has a core -------------------------------------

static_assert(BootCauseSource<Reset>);

#if defined(USB_OTG_FS_PERIPH_BASE) || defined(USB_OTG_HS_PERIPH_BASE)

// Table 132, end to end: the fastest band, every boundary, and the floor
// RM0383 22.3.3's caution states - below which no value serves.
static_assert(otg_turnaround_for(180'000'000) == 0x6);
static_assert(otg_turnaround_for(32'000'000) == 0x6);
static_assert(otg_turnaround_for(31'999'999) == 0x7);
static_assert(otg_turnaround_for(27'500'000) == 0x7);
static_assert(otg_turnaround_for(24'000'000) == 0x8);
static_assert(otg_turnaround_for(21'800'000) == 0x9);
static_assert(otg_turnaround_for(20'000'000) == 0xA);
static_assert(otg_turnaround_for(18'500'000) == 0xB);
static_assert(otg_turnaround_for(17'200'000) == 0xC);
static_assert(otg_turnaround_for(16'000'000) == 0xD);
static_assert(otg_turnaround_for(15'000'000) == 0xE);
static_assert(otg_turnaround_for(14'200'000) == 0xF);
static_assert(otg_turnaround_for(14'199'999) == 0);
static_assert(otg_turnaround_for(0) == 0);
// The OTG_HS, whose own table has one row (RM0090 table 213): 0x9 from 30 MHz.
static_assert(otg_turnaround_for(180'000'000, true) == 0x9);
static_assert(otg_turnaround_for(30'000'000, true) == 0x9);
static_assert(otg_turnaround_for(20'000'000, true) == 0xA);
static_assert(otg_turnaround_for(14'199'999, true) == 0);

// THE CLOCK THIS FIXTURE PICKS, and why it is picked from the reserve
// and not from a device name. 96 MHz from an 8 MHz root gives the PLL's
// Q output 48 MHz exactly and sits under every ladder the reserve knows
// (100 MHz on the F411 class, 168 and 180 on the others) - but a part
// whose reference manual was not read has NO ladder, and stm32f4/clock.hpp
// refuses every rate above the 16 MHz reset one there. So the fixture
// takes the PLL clock where the ladder is known and the reset clock where
// it is not, and the init() calls below are compiled only in the first
// case: a part with no ladder is a part this driver cannot be clocked on,
// which is a property of the stratum and not a hole in this TU.
template <bool ladder_known>
struct UsbFixtureClock {
    using type = Clock<ClockSource::pll_hse, 96'000'000, 8'000'000>;
};
template <>
struct UsbFixtureClock<false> {
    using type = Clock<ClockSource::hsi, hsi_hz>;
};
using SysClock = UsbFixtureClock<sysclk_ladder().known>::type;
static_assert(sysclk_ladder().known == (SysClock::usb_hz == otg_clock_hz),
              "a known ladder is exactly what lets this family reach an exact 48 MHz");

using P = Stm32f4Platform<>;

// The fit verdict on configurations the cores cannot carry, and on one they
// can: the FS core's three numbers past endpoint zero, one direction once.
namespace fit_check {
constexpr auto cdc_like = usb_concat(usb_configuration_head(9 + 3 * 7, 2),
                                     usb_endpoint_descriptor(usb_ep_in(1), UsbEndpointType::interrupt, 8),
                                     usb_endpoint_descriptor(usb_ep_out(2), UsbEndpointType::bulk, 64),
                                     usb_endpoint_descriptor(usb_ep_in(2), UsbEndpointType::bulk, 64));
constexpr auto number_four = usb_concat(usb_configuration_head(9 + 7, 1),
                                        usb_endpoint_descriptor(usb_ep_in(4), UsbEndpointType::bulk, 64));
constexpr auto iso = usb_concat(usb_configuration_head(9 + 7, 1),
                                usb_endpoint_descriptor(usb_ep_in(1), UsbEndpointType::isochronous, 64));
constexpr auto twice = usb_concat(usb_configuration_head(9 + 14, 1),
                                  usb_endpoint_descriptor(usb_ep_out(1), UsbEndpointType::bulk, 64),
                                  usb_endpoint_descriptor(usb_ep_out(1), UsbEndpointType::bulk, 64));
constexpr auto wide = usb_concat(usb_configuration_head(9 + 7, 1),
                                 usb_endpoint_descriptor(usb_ep_out(1), UsbEndpointType::bulk, 65));
static_assert(otg_fit(cdc_like, 4, 320) == OtgFit::ok);
static_assert(otg_fit(number_four, 4, 320) == OtgFit::number);
static_assert(otg_fit(number_four, 6, 1024) == OtgFit::ok, "the HS core has numbers 1..5");
static_assert(otg_fit(iso, 4, 320) == OtgFit::isochronous);
static_assert(otg_fit(twice, 4, 320) == OtgFit::twice);
static_assert(otg_fit(wide, 4, 320) == OtgFit::packet);
// The FS core's RAM on its first revision: 151 words of receive FIFO and 16 of endpoint zero's
// leave 153, nine IN slices of 16; three numbers can claim three.
static_assert(otg_rx_words(4) == 151u && otg_rx_words(4) + otg_ep0_tx_words + 9u * 16u <= 320u);
static_assert(otg_rx_words(6) == 153u && 153u + otg_ep0_tx_words + 5u * 16u <= 320u, "and on the newer, five IN slices");
static_assert(otg_fit(cdc_like, 4, 151 + 16 + 16) == OtgFit::fifo, "two IN slices past a RAM that holds one");
static_assert(otg_fit(cdc_like, 4, 151 + 16 + 2 * 16) == OtgFit::ok, "two IN slices in a RAM that holds two");
}  // namespace fit_check

template <typename Usb>
void exercise() {
    static_assert(UsbEndpointController<Usb>);
    if constexpr (SysClock::usb_hz == otg_clock_hz) {
        constexpr SysClock clock;
        (void)Usb::template init<P>(clock);
    }
    (void)Usb::template line_down<P>(SysClock{});
    {
        typename Usb::LineGuard line;
        Usb::template connect<P>(true);
        Usb::template connect<P>(false);
    }
    Usb::template release<P>();
    (void)Usb::dropped_at();
    (void)Usb::raised_at();
    (void)Usb::cold_line();
    (void)Usb::boot_cause();
    Usb::pend();

    // the vector's verbs, every one
    Usb::withdraw_control();
    (void)Usb::withdraw_if_overtaken();
    (void)Usb::stall_control();
    Usb::set_address(37);
    (void)Usb::configure_endpoint(usb_ep_in(1), UsbEndpointType::interrupt, 8);
    (void)Usb::configure_endpoint(usb_ep_out(2), UsbEndpointType::bulk, 64);
    (void)Usb::configure_endpoint(usb_ep_in(2), UsbEndpointType::bulk, 64);
    Usb::stall(usb_ep_in(2), true);
    Usb::stall(usb_ep_out(2), false);
    (void)Usb::stalled(usb_ep_in(0));
    const uint8_t bytes[4] = {1, 2, 3, 4};
    (void)Usb::submit_in(0, std::span<const uint8_t>(bytes, 4));
    (void)Usb::submit_in(2, {});
    (void)Usb::submit_out(0, 64);
    (void)Usb::submit_out(2, 64);
    (void)Usb::out_data(2);
    (void)Usb::setup();
    (void)Usb::take_events();
    Usb::deconfigure_endpoints();
    Usb::quiet();

    // the readbacks
    (void)Usb::address();
    (void)Usb::pulled_up();
    (void)Usb::clocked();
    (void)Usb::suspended();
    (void)Usb::erratic_error();
    (void)Usb::enumerated_speed();
    (void)Usb::frame();
    (void)Usb::session_valid();
    (void)Usb::in_device_mode();
    (void)Usb::core_id();
    (void)Usb::setup_count();
    (void)Usb::fifo_words_used();
    (void)Usb::rx_entries();
    (void)Usb::fifo_waits();
    (void)Usb::stalls();
    (void)Usb::timeouts();
    (void)Usb::setup_overruns();
    (void)Usb::early_suspends();
    (void)Usb::mode_mismatches();
    (void)Usb::sessions();
    (void)Usb::otg_events();
    (void)Usb::enumerations();
    (void)Usb::disable_runouts();
    (void)Usb::released_packets();
    (void)Usb::stale_answers();
    (void)Usb::in_empty_tokens();
    (void)Usb::out_armed(2);
    (void)Usb::out_credits(2);

    // the bench verbs of 22.8 and 22.16.4
    Usb::gate_clocks(true);
    (void)Usb::phy_suspended();
    Usb::gate_clocks(false);
    Usb::remote_wakeup(true);
    Usb::remote_wakeup(false);

    // the budget, stated and checked at compile time
    static_assert(Usb::rx_words + Usb::ep0_tx_words <= Usb::fifo_words);
    static_assert(Usb::tx_words_for(8) == 16, "the register's minimum is 16 words");
    static_assert(Usb::tx_words_for(64) == 16);
    static_assert(Usb::max_packet == usb_full_speed_packet);
    static_assert(Usb::out_slots == 8u && Usb::out_slots_shared == 8u && Usb::in_slots == 1u);
    static_assert(Usb::address_before_status, "RM0383 22.17.5: DCFG before the status IN");
}

void f() {
#if defined(USB_OTG_FS_PERIPH_BASE)
    exercise<UsbFs>();
    static_assert(UsbFs::endpoint_count == (newer_core ? 6 : 4) && UsbFs::newer_revision == newer_core);
    static_assert(UsbFs::fifo_words == 320);
#endif
#if defined(USB_OTG_HS_PERIPH_BASE)
    exercise<UsbHs>();
    static_assert(UsbHs::endpoint_count == (newer_core ? 9 : 6) && UsbHs::newer_revision == newer_core);
    static_assert(UsbHs::fifo_words == 1024);
#endif
}

// The device and its CDC port over this controller, instantiated so the
// family check covers them too, the way the other families' fixtures do;
// the port with its bulk pair on one number (the default) and on two.
#if defined(USB_OTG_FS_PERIPH_BASE)
using CdcPort = UsbCdcPort<UsbFs, P, 0, 1, 2>;
struct Descriptors {
    static constexpr auto device =
        usb_device_descriptor({.vendor_id = 0x1209, .product_id = 0x0001, .device_class = 2});
    static constexpr auto configuration =
        usb_concat(usb_configuration_head(9 + CdcPort::descriptor_bytes, CdcPort::interface_count), CdcPort::descriptors);
    static constexpr auto language = usb_language_descriptor();
    static std::span<const uint8_t> string(uint8_t index) {
        return index == 0u ? std::span<const uint8_t>(language) : std::span<const uint8_t>{};
    }
};
using Split = UsbCdcPort<UsbFs, P, 0, 1, 2, 256, 256, 3>;
static_assert(CdcPort::credits == 3u, "a 256-byte ring holds three packets' room: three of the eight credits");
static_assert(Split::credits == 3u);

struct Probe : Fsm<Probe, UsbAttachReply> {
    static inline EventQueue<Event, 2, P> queue;
    static void init() { start(&running); }
    static Status running(const Event& e) {
        return brio::match(e, [](const UsbAttachReply&) { return handled(); }, [](auto) { return unhandled(); });
    }
};

// The device is named over the fixture's clock only where that clock gives
// the core its 48 MHz (a part with no ladder cannot clock it): a partial
// specialization, so nothing of the device is instantiated elsewhere.
template <typename C, bool clocked = C::usb_hz == otg_clock_hz>
struct DeviceFixture {
    static void run() {}
};
template <typename C>
struct DeviceFixture<C, true> {
    using Device = UsbControlPlane<UsbFs, P, C, Descriptors, CdcPort>;
    static void run() {
        if (Device::isr().template of<CdcPort>().rx) {
            Device::isr_without_edges();
        }
        (void)Device::state();
        (void)Device::tallies();
        (void)Device::sleep_ceiling();
        (void)CdcPort::write_byte('x');
        (void)CdcPort::read_byte();
        (void)CdcPort::tx_idle();
        (void)post<Device>(UsbAttach{reply_to<Probe, UsbAttachReply>()});
        Tenuto<P, Device, Probe>::run();
    }
};
void g() { DeviceFixture<SysClock>::run(); }
#endif

#endif   // the part has an OTG core at all
