// USB family smoke TU: the Usb device controller under the active-object
// device (util/usb/usb_device.hpp) and its CDC port (util/usb/cdc_port.hpp),
// the reset cause it reads, the CRS, and the transceivers' supply. The
// block is absent on the H5Ex/H5Fx and its chapter unread for the H503,
// and the CRS's tolerance limit is a data-sheet figure read for the
// H562/H563 alone, so the verbs are compiled where the reserve knows both
// (neg/usb_manual_unread.cpp, neg/usb_crs_unread.cpp,
// neg/crs_trim_step_unread.cpp); the contract claim and the layout
// compile everywhere.
#include <stddef.h>

#include <span>

#include "kernel/event_queue.hpp"
#include "kernel/tenuto.hpp"
#include "stm32h5/clock.hpp"
#include "stm32h5/crs.hpp"
#include "stm32h5/platform.hpp"
#include "stm32h5/pwr.hpp"
#include "stm32h5/reset.hpp"
#include "stm32h5/usb.hpp"
#include "util/reset_cause.hpp"
#include "util/usb/cdc_port.hpp"
#include "util/usb/usb_device.hpp"

using namespace brio;

static_assert(UsbEndpointController<Usb>);
static_assert(UsbEndpointController<UsbOn<UsbKernel::pll3_q>>);
static_assert(BootCauseSource<Reset>);
static_assert(!crs_config_ok(CrsConfig{.felim = 0}) && !crs_config_ok(CrsConfig{.reload = 5000, .felim = 42}));

#if defined(USB_DRD_BASE)
// The table's constants against the vendor's names (the registers themselves
// are held against the headers by test/st_registers).
static_assert(usb_present && usb_irq == USB_DRD_FS_IRQn && usb_pma_base == USB_DRD_PMAADDR &&
              usb_base == USB_DRD_BASE);
static_assert(sizeof(UsbV4Regs::Block<MmioWord>) == sizeof(USB_DRD_TypeDef));
static_assert(UsbV4Regs::Chepr::utype.of(UsbV4Regs::Type::bulk) == USB_EP_BULK &&
              UsbV4Regs::Chepr::utype.of(UsbV4Regs::Type::control) == USB_EP_CONTROL &&
              UsbV4Regs::Chepr::utype.of(UsbV4Regs::Type::interrupt) == USB_EP_INTERRUPT);
#else
static_assert(!usb_present && !usb_known);
#endif
static_assert(UsbV4Chip<Stm32h5Usb<>> && UsbV4Chip<Stm32h5Usb<false>>);

// usb_fit() over configurations it must take and must refuse.
using P = Stm32h5Platform<>;
using CdcPort = UsbCdcPort<Usb, P, 0, 1, 2, 256, 256, 3>;
using Shared = UsbCdcPort<Usb, P>;
static_assert(usb_fit(usb_concat(usb_configuration_head(9 + CdcPort::descriptor_bytes, 2), CdcPort::descriptors)) ==
              UsbFit::ok);
static_assert(usb_fit(usb_concat(usb_configuration_head(9 + Shared::descriptor_bytes, 2), Shared::descriptors)) ==
              UsbFit::ok);
static_assert(usb_fit(usb_endpoint_descriptor(usb_ep_in(1), UsbEndpointType::isochronous, 64)) ==
              UsbFit::isochronous);
static_assert(usb_fit(usb_endpoint_descriptor(usb_ep_out(1), UsbEndpointType::bulk, 65)) == UsbFit::packet);
static_assert(usb_fit(usb_concat(usb_endpoint_descriptor(usb_ep_out(1), UsbEndpointType::bulk, 64),
                                 usb_endpoint_descriptor(usb_ep_in(1), UsbEndpointType::interrupt, 8))) ==
              UsbFit::mixed_types);
static_assert(usb_fit(usb_concat(usb_endpoint_descriptor(usb_ep_out(1), UsbEndpointType::bulk, 64),
                                 usb_endpoint_descriptor(usb_ep_out(2), UsbEndpointType::bulk, 64),
                                 usb_endpoint_descriptor(usb_ep_out(3), UsbEndpointType::bulk, 64),
                                 usb_endpoint_descriptor(usb_ep_out(4), UsbEndpointType::bulk, 64),
                                 usb_endpoint_descriptor(usb_ep_out(5), UsbEndpointType::bulk, 64),
                                 usb_endpoint_descriptor(usb_ep_out(6), UsbEndpointType::bulk, 64),
                                 usb_endpoint_descriptor(usb_ep_in(7), UsbEndpointType::bulk, 64),
                                 usb_endpoint_descriptor(usb_ep_out(7), UsbEndpointType::bulk, 64))) == UsbFit::ok);
static_assert(usb_fit(usb_concat(usb_endpoint_descriptor(usb_ep_out(1), UsbEndpointType::bulk, 64),
                                 usb_endpoint_descriptor(usb_ep_out(2), UsbEndpointType::bulk, 64),
                                 usb_endpoint_descriptor(usb_ep_out(3), UsbEndpointType::bulk, 64),
                                 usb_endpoint_descriptor(usb_ep_out(4), UsbEndpointType::bulk, 64),
                                 usb_endpoint_descriptor(usb_ep_out(5), UsbEndpointType::bulk, 64),
                                 usb_endpoint_descriptor(usb_ep_out(6), UsbEndpointType::bulk, 64),
                                 usb_endpoint_descriptor(usb_ep_out(7), UsbEndpointType::bulk, 64),
                                 usb_endpoint_descriptor(usb_ep_out(8), UsbEndpointType::bulk, 64))) ==
              UsbFit::registers);

#if defined(STM32H562xx) || defined(STM32H563xx)
static_assert(crs_config_ok(CrsConfig{}) && CrsConfig{}.felim == 90u);

struct Descriptors {
    static constexpr auto device = usb_device_descriptor({.vendor_id = 0x1209, .product_id = 0x0001, .device_class = 2});
    static constexpr auto configuration =
        usb_concat(usb_configuration_head(9 + CdcPort::descriptor_bytes, CdcPort::interface_count), CdcPort::descriptors);
    static constexpr auto language = usb_language_descriptor();
    static std::span<const uint8_t> string(uint8_t index) {
        return index == 0u ? std::span<const uint8_t>(language) : std::span<const uint8_t>{};
    }
};
using SysClock = Clock<ClockSource::pll_hse, 250'000'000, 8'000'000>;
using Device = UsbControlPlane<Usb, P, SysClock, Descriptors, CdcPort>;
static_assert(Usb::fits(std::span<const uint8_t>(Descriptors::configuration)));

using UsbPllClock = Clock<ClockSource::pll_hse, 250'000'000, 8'000'000, HseMode::crystal,
                          (pll3_present ? PllOutputs{.pll3_q = 48'000'000} : PllOutputs{.pll2_q = 48'000'000})>;
static_assert(usb_kernel_pll(UsbKernel::pll3_q) == (pll3_present ? PllOutput::pll3_q : PllOutput::pll2_q));
#if defined(STM32H543xx) || defined(STM32H553xx)
static_assert(usb_pll2_q<> == UsbKernel::pll3_q);   // elsewhere: neg/usb_pll2_q_absent.cpp
#endif
// The PLL path: PLL3's Q output (PLL2's on the H543/H553, USBSEL 10) at
// 48 MHz from the crystal, the controller's own type with ports of its own.
using UsbPll = UsbOn<UsbKernel::pll3_q>;
using PllPort = UsbCdcPort<UsbPll, P, 0, 1, 2, 256, 256, 3>;
using PllDevice = UsbControlPlane<UsbPll, P, UsbPllClock, Descriptors, PllPort>;

using Kernel = Tenuto<P, Device, PllDevice>;

void verbs() {
    Kernel::init_all();
    (void)post<Device>(UsbAttach{});
    (void)post<Device>(UsbDetach{});
    Device::isr_without_edges();
    (void)PllDevice::isr();
    (void)Device::state();
    (void)Device::tallies();
    (void)Device::sleep_ceiling();
    (void)Device::boot_cause();
    static const uint8_t bytes[3] = {1, 2, 3};
    (void)CdcPort::write_bulk(bytes);
    (void)CdcPort::read_byte();
    (void)CdcPort::read_span();
    (void)CdcPort::tx_state();
    (void)CdcPort::line_state();
    (void)CdcPort::tallies();
    // The vector's verbs, called here only to compile them: a program calls
    // none (the device's vector does).
    (void)Usb::configure_endpoint(usb_ep_out(5), UsbEndpointType::bulk, 64);
    (void)Usb::configure_endpoint(usb_ep_in(5), UsbEndpointType::bulk, 64);
    Usb::stall(usb_ep_out(5), true);
    Usb::stall(usb_ep_out(5), false);
    (void)Usb::stalled(usb_ep_in(5));
    (void)Usb::submit_out(5, 64);
    (void)Usb::submit_in(5, bytes);
    (void)Usb::submit_in(0, bytes);
    (void)Usb::stall_control();
    (void)Usb::out_data(5);
    static uint32_t words[16];
    Usb::pma_write(1024, bytes, 3);
    Usb::pma_read(1024, words, 3);
    Usb::deconfigure_endpoints();
    Usb::remote_wakeup(false);
    (void)Usb::frame();
    (void)Usb::locked();
    (void)Usb::line_state();
    (void)Usb::address();
    (void)Usb::pulled_up();
    (void)Usb::clocked();
    (void)Usb::suspended();
    (void)Usb::suspend_effective();
    (void)Usb::double_buffered(usb_ep_out(2));
    (void)Usb::registers_used();
    (void)Usb::out_armed(2);
    (void)Usb::tallies();
    (void)Usb::settle_cycles();
    (void)Usb::cold_line();
    (void)Usb::dropped_at();
    (void)Reset::boot_cause();

    (void)Crs::start({.sync = CrsSync::lse, .reload = crs_reload_for(32768u),
                      .felim = crs_felim_for(1465u, hsi48_trim_step_ppm)});
    (void)Crs::trim();
    (void)Crs::status();
    (void)Crs::error_ppm();
    Crs::clear();
    Crs::software_sync();
    (void)Crs::set_trim(32);
    Crs::stop();
    (void)Pwr::usb_supply(true);
    (void)Pwr::usb_supply_ready();
    (void)Pwr::usb_supply_valid();
}
#endif
