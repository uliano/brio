// mcu: ch32v203f8 ch32v203g8 ch32v203c6 ch32v203c8 ch32v203rb ch32v303cb ch32v303rb ch32v303rc ch32v303vc
// USBFS family smoke TU: the host/device controller of RM ch. 23 in device
// mode as the endpoint controller of the active-object device
// (util/usb/usb_device.hpp), the device and a CDC port composed over it,
// every verb of the driver, the wake-up line's body and the vector
// bindings a program writes.
//
// Nine parts of the thirteen: the CH32V203 carries this block where its
// datasheet's table 2-1 counts a USBHD (the F8, the G8, the C6, the C8 and
// the RB, on PB6/PB7) and every CH32V303 carries it on PA11/PA12; the F6,
// the G6, the K6 and the K8 have none, and a neg TU proves the refusal
// there.
#include <span>

#include "ch32vx03/clock.hpp"
#include "ch32vx03/platform.hpp"
#include "ch32vx03/usbfs.hpp"
#include "kernel/tenuto.hpp"
#include "util/stream.hpp"
#include "util/usb/cdc_port.hpp"
#include "util/usb/usb_device.hpp"

using namespace brio;

static_assert(device::has_usbfs);
static_assert(pad_bonded(Pad{device::usbfs_dm_port, device::usbfs_dm_pin}) &&
              pad_bonded(Pad{device::usbfs_dp_port, device::usbfs_dp_pin}));
// The two pads are one port's neighbours on every part that has them.
static_assert(device::usbfs_dm_port == device::usbfs_dp_port && device::usbfs_dp_pin == device::usbfs_dm_pin + 1u);

using P = Ch32vx03Platform<>;
using SysClock = Clock<ClockSource::pll, 48'000'000>;   // the HSI's PLL: every part compiles it
using Usb = Usbfs<>;
using Three = Usbfs<3>;   // what a CDC port with its bulk IN on a number of its own needs

static_assert(UsbEndpointController<Usb> && UsbEndpointController<Three>);
// The pool laid out once: endpoint zero's 64 bytes and a 128-byte slot a number.
static_assert(Usb::pool_bytes == 960u && Three::pool_bytes == 448u);
static_assert(usbfs_slot(1) == 64u && usbfs_slot(3) == 320u);
static_assert(Usb::out_slots == 2 && Usb::in_slots == 1 && !Usb::address_before_status);
static_assert(Usb::attached_ceiling == SleepDepth::none && Usb::suspended_ceiling == SleepDepth::none);
// The wake-up line: table 9-3's 20 on the CH32V203, and 18 on the
// CH32V30x_D8, where a host's resume was measured raising 18 alone.
static_assert(Usb::wakeup_line ==
                  (device::device_class == DeviceClass::v30x_d8 ? Exti::line_usbd_wakeup : Exti::line_usbfs_wakeup) &&
              Exti::implemented(Usb::wakeup_line));
static_assert(irq_exists(Usb::wakeup_irq) && Exti::irq(Usb::wakeup_line) == Usb::wakeup_irq);
static_assert(usbfs_min_hclk_hz == 12'000'000UL && SysClock::hz >= usbfs_hclk_floor_hz);
// Endpoint zero's look sets the driver's floor above the bus's: the neg/
// test one MHz under it is refused by the look's assert alone.
static_assert(usbfs_look_floor_hz() == 37'000'000u && usbfs_hclk_floor_hz == usbfs_look_floor_hz());

// A number whose two directions two interfaces declare is refused, one
// interface's both directions accepted (usbfs_fit()).
namespace split_check {
constexpr auto split = usb_concat(usb_configuration_head(9 + 9 + 7 + 9 + 7, 2), usb_interface_descriptor(0, 1, 0xFF, 0, 0),
                                  usb_endpoint_descriptor(usb_ep_out(2), UsbEndpointType::bulk, 64),
                                  usb_interface_descriptor(1, 1, 0xFF, 0, 0),
                                  usb_endpoint_descriptor(usb_ep_in(2), UsbEndpointType::bulk, 64));
constexpr auto joined = usb_concat(usb_configuration_head(9 + 9 + 7 + 7, 1), usb_interface_descriptor(0, 2, 0xFF, 0, 0),
                                   usb_endpoint_descriptor(usb_ep_out(2), UsbEndpointType::bulk, 64),
                                   usb_endpoint_descriptor(usb_ep_in(2), UsbEndpointType::bulk, 64));
static_assert(usbfs_fit(split, 3) == UsbfsFit::split);
static_assert(usbfs_fit(joined, 3) == UsbfsFit::ok);
}  // namespace split_check
// The mode nibbles of the four mode bytes, in the chapter's order.
static_assert(usbfs_mod_slot(1).reg == 0 && usbfs_mod_slot(1).shift == 4);
static_assert(usbfs_mod_slot(4).reg == 0 && usbfs_mod_slot(4).shift == 0);
static_assert(usbfs_mod_slot(2).reg == 1 && usbfs_mod_slot(2).shift == 0);
static_assert(usbfs_mod_slot(3).reg == 1 && usbfs_mod_slot(3).shift == 4);
static_assert(usbfs_mod_slot(5).reg == 2 && usbfs_mod_slot(6).reg == 2 && usbfs_mod_slot(6).shift == 4);
static_assert(usbfs_mod_slot(7).reg == 3 && usbfs_mod_slot(0).reg == 0xFF && usbfs_mod_slot(8).reg == 0xFF);

// Under a dynamic clock the same two questions are asked of the rate in
// force, at run time: a pack that includes a rate with no 48 MHz compiles,
// and init() answers false there.
using Low = Clock<ClockSource::internal, 8'000'000>;
using Paced = DynamicClock<Rates<SysClock, Low>>;
static_assert(!Paced::is_static && Paced::rate_usb_hz(0) == usb_required_hz && Paced::rate_usb_hz(1) == 0u);

// usbfs_fit() over configurations it must take and must refuse.
using CdcPort = UsbCdcPort<Three, P, 0, 1, 2, 256, 256, 3>;
using SharedPort = UsbCdcPort<Usb, P>;
static_assert(usbfs_fit(usb_concat(usb_configuration_head(9 + CdcPort::descriptor_bytes, 2), CdcPort::descriptors), 3) ==
              UsbfsFit::ok);
static_assert(usbfs_fit(usb_concat(usb_configuration_head(9 + CdcPort::descriptor_bytes, 2), CdcPort::descriptors), 2) ==
              UsbfsFit::number);
static_assert(usbfs_fit(usb_endpoint_descriptor(usb_ep_in(1), UsbEndpointType::isochronous, 64), 7) ==
              UsbfsFit::isochronous);
static_assert(usbfs_fit(usb_endpoint_descriptor(usb_ep_out(1), UsbEndpointType::bulk, 65), 7) == UsbfsFit::packet);
static_assert(usbfs_fit(usb_endpoint_descriptor(usb_ep_out(8), UsbEndpointType::bulk, 64), 7) == UsbfsFit::number);

struct Descriptors {
    static constexpr auto device = usb_device_descriptor({.vendor_id = 0x1209, .product_id = 0x0001, .device_class = 2});
    static constexpr auto configuration =
        usb_concat(usb_configuration_head(9 + CdcPort::descriptor_bytes, CdcPort::interface_count), CdcPort::descriptors);
    static constexpr auto language = usb_language_descriptor();
    static std::span<const uint8_t> string(uint8_t index) {
        return index == 0u ? std::span<const uint8_t>(language) : std::span<const uint8_t>{};
    }
};
struct SharedDescriptors {
    static constexpr auto device = Descriptors::device;
    static constexpr auto configuration = usb_concat(
        usb_configuration_head(9 + SharedPort::descriptor_bytes, SharedPort::interface_count), SharedPort::descriptors);
    static std::span<const uint8_t> string(uint8_t index) { return Descriptors::string(index); }
};
using Device = UsbControlPlane<Three, P, SysClock, Descriptors, CdcPort>;
using SharedDevice = UsbControlPlane<Usb, P, Paced, SharedDescriptors, SharedPort>;
using Kernel = Tenuto<P, Device, SharedDevice>;

void verbs() {
    Kernel::init_all();
    (void)post<Device>(UsbAttach{});
    (void)post<Device>(UsbDetach{});
    (void)Device::state();
    (void)Device::tallies();
    (void)SharedDevice::sleep_ceiling();
    static const uint8_t bytes[3] = {1, 2, 3};
    (void)CdcPort::write_bulk(bytes);
    (void)CdcPort::read_byte();
    // The vector's verbs, called here only to compile them.
    (void)Usb::configure_endpoint(usb_ep_out(5), UsbEndpointType::bulk, 64);
    (void)Usb::configure_endpoint(usb_ep_in(5), UsbEndpointType::bulk, 64);
    Usb::stall(usb_ep_out(5), true);
    Usb::stall(usb_ep_out(5), false);
    (void)Usb::stalled(usb_ep_in(5));
    (void)Usb::submit_out(5, 64);
    (void)Usb::submit_in(5, bytes);
    (void)Usb::submit_in(0, bytes);
    (void)Usb::submit_out(0, 64);
    (void)Usb::stall_control();
    (void)Usb::out_data(5);
    Usb::deconfigure_endpoints();
    (void)Usb::arm_wakeup(true);
    (void)Usb::wakeup_armed();
    (void)Usb::wakeups();
    (void)Usb::arm_wakeup(false);
    Usb::count_frames(true);
    (void)Usb::frames();
    (void)Usb::frame();
    Usb::count_frames(false);
    Usb::auto_pause(true);
    (void)Usb::auto_pause();
    (void)Usb::set_out_toggle(2, true);
    (void)Usb::address();
    (void)Usb::pulled_up();
    (void)Usb::clocked();
    (void)Usb::suspended();
    (void)Usb::sie_free();
    (void)Usb::dp_high();
    (void)Usb::dm_high();
    (void)Usb::flags();
    (void)Usb::status();
    (void)Usb::setup_status();
    (void)Usb::setup_length();
    (void)Usb::received(2);
    (void)Usb::in_toggle(2);
    (void)Usb::out_toggle(2);
    (void)Usb::out_armed(2);
    (void)Usb::two_halves(2);
    (void)Usb::tallies();
    (void)Usb::cold_line();
    {
        Usb::LineGuard line;
        Usb::template connect<P>(false);
    }
    (void)Usb::template init<P>(Paced{});
    (void)Usb::template line_down<P>(SysClock{});
    Usb::template release<P>();
}

// The vectors a program binds: the controller's, whose body is the
// device's, and the wake-up line's - vector 58 on the CH32V303, 60 on the
// CH32V203 (Usb::wakeup_irq).
BRIO_CH32_VECTOR(usbfs_handler) { Device::isr_without_edges(); }
BRIO_CH32_VECTOR(usb_wakeup_handler) {
    if constexpr (Usb::wakes_on_line18) {
        (void)Usb::wakeup_isr();
    }
}
BRIO_CH32_VECTOR(usbfs_wakeup_handler) {
    if constexpr (!Usb::wakes_on_line18) {
        (void)Usb::wakeup_isr();
    }
}
