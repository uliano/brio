// USB family smoke TU: stm32g0/usb.hpp over every header of the pack. The
// contract's claim and the table's constants are checked on all of them; the
// verbs compile on the G0B1 and the G0C1, the parts that have the block and
// its 48 MHz (neg/usb_absent.cpp has the others).
#include <stdint.h>

#include <span>

#include "kernel/tenuto.hpp"
#include "stm32g0/clock.hpp"
#include "stm32g0/platform.hpp"
#include "stm32g0/usb.hpp"
#include "util/usb/cdc_port.hpp"
#include "util/usb/usb_device.hpp"

using namespace brio;

static_assert(UsbEndpointController<Usb>);
static_assert(UsbV4Chip<Stm32g0Usb<>> && UsbV4Chip<Stm32g0Usb<false>>);

#if defined(USB_DRD_BASE)
static_assert(usb_present && usb_base == USB_DRD_BASE && usb_pma_base == USB_DRD_PMAADDR);
static_assert(static_cast<int>(usb_irq) == 8);   // RM0444 table 61
static_assert(sizeof(UsbV4Regs::Block<MmioWord>) == sizeof(USB_DRD_TypeDef));
#else
static_assert(!usb_present && !usb_known);
#endif

#if defined(STM32G0B1xx) || defined(STM32G0C1xx)
static_assert(usb_known);
static_assert(UsbKernel::hsi48 == UsbKernel{0});

using P = Stm32g0Platform<>;
using CdcPort = UsbCdcPort<Usb, P, 0, 1, 2, 256, 256, 3>;
struct Descriptors {
    static constexpr auto device = usb_device_descriptor({.vendor_id = 0x1209, .product_id = 0x0001, .device_class = 2});
    static constexpr auto configuration =
        usb_concat(usb_configuration_head(9 + CdcPort::descriptor_bytes, CdcPort::interface_count), CdcPort::descriptors);
    static constexpr auto language = usb_language_descriptor();
    static std::span<const uint8_t> string(uint8_t index) {
        return index == 0u ? std::span<const uint8_t>(language) : std::span<const uint8_t>{};
    }
};
using SysClock = Clock<ClockSource::pll, 64'000'000>;
using Device = UsbControlPlane<Usb, P, SysClock, Descriptors, CdcPort>;
using Kernel = Tenuto<P, Device>;

void verbs() {
    Kernel::init_all();
    (void)post<Device>(UsbAttach{});
    (void)post<Device>(UsbDetach{});
    Device::isr_without_edges();
    (void)Device::state();
    static const uint8_t bytes[3] = {1, 2, 3};
    (void)CdcPort::write_bulk(bytes);
    (void)Usb::configure_endpoint(usb_ep_out(5), UsbEndpointType::bulk, 64);
    Usb::stall(usb_ep_out(5), true);
    Usb::stall(usb_ep_out(5), false);
    (void)Usb::submit_out(5, 64);
    (void)Usb::submit_in(5, bytes);
    (void)Usb::submit_in(0, bytes);
    (void)Usb::stall_control();
    Usb::deconfigure_endpoints();
    Usb::remote_wakeup(false);
    (void)Usb::frame();
    (void)Usb::tallies();
    (void)Usb::cold_line();
}
#elif defined(STM32G0B0xx)
static_assert(usb_present && !usb_known);
#endif
