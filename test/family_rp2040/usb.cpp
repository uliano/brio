// USB family smoke TU: the controller's verbs, the active-object device
// and the CDC port over it, clk_usb's generator.
#include "kernel/tenuto.hpp"
#include "rp2040/clock.hpp"
#include "rp2040/platform.hpp"
#include "rp2040/usb.hpp"
#include "util/print.hpp"
#include "util/usb/cdc_port.hpp"
#include "util/usb/usb_device.hpp"

using namespace brio;

using SysClock = Clock<ClockSource::pll, 125'000'000>;
using P = Rp2040Platform<>;
using Port = UsbCdcPort<Usb, P>;

struct Descriptors {
    static constexpr auto device = usb_device_descriptor({.vendor_id = 0x1209, .product_id = 0x0001, .device_class = 2});
    static constexpr auto configuration =
        usb_concat(usb_configuration_head(9 + Port::descriptor_bytes, Port::interface_count), Port::descriptors);
    static constexpr auto language = usb_language_descriptor();
    static constexpr auto product = usb_string_descriptor("family");
    static std::span<const uint8_t> string(uint8_t index) {
        return index == 0u ? std::span<const uint8_t>(language) : index == 2u ? std::span<const uint8_t>(product) : std::span<const uint8_t>{};
    }
};
using Device = UsbControlPlane<Usb, P, SysClock, Descriptors, Port>;

static_assert(UsbEndpointController<Usb> && UsbDeviceClass<Port> && UsbDeviceDescriptors<Descriptors>);
static_assert(ActiveObject<Device>);
static_assert(PortSink<Port> && SpanSource<Port> && SkippingSource<Port> && RoomSink<Port>);
static_assert(Descriptors::configuration.size() == 67u);
static_assert(Usb::fits(std::span<const uint8_t>(Descriptors::configuration)));
static_assert(Port::credits == 2u);   // the bulk OUT's two halves, which a 256-byte ring holds
static_assert(usb_string_descriptor("ab").size() == 6u);
static_assert(usb_ep_in(2) == 0x82u && usb_ep_number(0x82) == 2u && usb_ep_is_in(0x82));
// The DPRAM budget: 3712 bytes from 0x180 hold 58 single buffers; a bulk OUT takes two.
static_assert(Usb::dpram_bytes - Usb::buffers_start == 3712u);

void usb_verbs() {
    constexpr SysClock clock;
    (void)Usb::init<P>(clock);
    {
        Usb::LineGuard line;
        Usb::connect<P>(true);
        Usb::connect<P>(false);
    }
    Usb::pend();
    (void)Usb::line_down<P>(clock);
    Usb::withdraw_control();
    (void)Usb::dropped_at();
    (void)Usb::raised_at();
    (void)Usb::boot_cause();
    const UsbEdges<Port> e = Device::isr();
    (void)e.of<Port>();
    Device::init();
    Device::dispatch(UsbAttach{});
    Device::dispatch(UsbDetach{});
    (void)Device::state();
    (void)Device::address();
    (void)Device::tallies();
    (void)Device::sleep_ceiling();
    (void)Device::boot_cause();
    (void)Device::dropped_at();
    (void)Device::halted(usb_ep_in(2));
    (void)Device::raised_at();
    (void)Port::tx_room();
    (void)Port::tx_state();
    (void)Port::drain_bound();
    (void)Port::write_byte('a');
    (void)Port::read_byte();
    uint8_t b = 0;
    (void)Port::write_bulk(std::span<const uint8_t>(&b, 1));
    const RxRun run = Port::read_span();
    (void)Port::consume(static_cast<uint32_t>(run.bytes.size()));
    (void)Port::rx_pending();
    (void)Port::rx_skips();
    (void)Port::tx_idle();
    (void)Port::poll_tx();
    (void)Port::line_state();
    (void)Port::line_coding();
    (void)Port::tallies();
    (void)Port::in_flight();
    (void)Port::armed();
    Port::discard();
    const PrintOutcome out = print(Port{}, "family ", 42u, crlf);
    (void)out;
    (void)Usb::connected();
    (void)Usb::suspended();
    (void)Usb::vbus_detected();
    (void)Usb::pulled_up();
    (void)Usb::address();
    (void)Usb::frame();
    (void)Usb::sie_status();
    (void)Usb::sie_errors();
    (void)Usb::buffers_used();
    Usb::release<P>();
    Clocks::usb_select(UsbAux::pll_usb);
    (void)Clocks::usb_enabled();
    (void)Clocks::usb_source();
    Clocks::usb_stop();
    (void)Reset::boot_cause();
}

// The device first in the pack, as docs/design/usb.md asks.
[[noreturn]] void usb_kernel() { Tenuto<P, Device>::run(); }
