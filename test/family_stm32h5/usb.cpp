// USB family smoke TU: the Usb device controller under util/usb's stack
// and the CDC ACM class, the CRS, and the transceivers' supply. The block
// is absent on the H5Ex/H5Fx and its chapter unread for the H503, and the
// CRS's tolerance limit is a data-sheet figure read for the H562/H563
// alone, so the verbs are compiled where the reserve knows both
// (neg/usb_manual_unread.cpp, neg/usb_crs_unread.cpp,
// neg/crs_trim_step_unread.cpp); the contract
// claim and the layout compile everywhere.
#include <stddef.h>

#include <span>

#include "kernel/event_queue.hpp"
#include "kernel/tenuto.hpp"
#include "stm32h5/clock.hpp"
#include "stm32h5/crs.hpp"
#include "stm32h5/platform.hpp"
#include "stm32h5/pwr.hpp"
#include "stm32h5/usb.hpp"
#include "util/usb/cdc.hpp"
#include "util/usb/device.hpp"

using namespace brio;

static_assert(UsbController<Usb>);
static_assert(!crs_config_ok(CrsConfig{.felim = 0}) && !crs_config_ok(CrsConfig{.reload = 5000, .felim = 42}));

#if defined(USB_DRD_BASE)
// The register file written from RM0481 61.6.8 against the vendor's type,
// and the bit positions against the vendor's names.
static_assert(offsetof(UsbRegs, CNTR) == offsetof(USB_DRD_TypeDef, CNTR));
static_assert(offsetof(UsbRegs, ISTR) == offsetof(USB_DRD_TypeDef, ISTR));
static_assert(offsetof(UsbRegs, FNR) == offsetof(USB_DRD_TypeDef, FNR));
static_assert(offsetof(UsbRegs, DADDR) == offsetof(USB_DRD_TypeDef, DADDR));
static_assert(offsetof(UsbRegs, LPMCSR) == offsetof(USB_DRD_TypeDef, LPMCSR));
static_assert(offsetof(UsbRegs, BCDR) == offsetof(USB_DRD_TypeDef, BCDR));
static_assert(offsetof(UsbRegs, CHEP) + 7u * 4u == offsetof(USB_DRD_TypeDef, CHEP7R));
static_assert(sizeof(UsbRegs) == sizeof(USB_DRD_TypeDef));
static_assert(usb_cntr_usbrst == USB_CNTR_USBRST && usb_cntr_pdwn == USB_CNTR_PDWN &&
              usb_cntr_suspen == USB_CNTR_SUSPEN && usb_cntr_susprdy == USB_CNTR_SUSPRDY &&
              usb_cntr_l2res == USB_CNTR_L2RES && usb_cntr_ctrm == USB_CNTR_CTRM &&
              usb_cntr_rst_dconm == USB_CNTR_RESETM && usb_cntr_suspm == USB_CNTR_SUSPM &&
              usb_cntr_wkupm == USB_CNTR_WKUPM && usb_cntr_errm == USB_CNTR_ERRM &&
              usb_cntr_pmaovrm == USB_CNTR_PMAOVRM && usb_cntr_sofm == USB_CNTR_SOFM &&
              usb_cntr_esofm == USB_CNTR_ESOFM && usb_cntr_host == USB_CNTR_HOST);
static_assert(usb_istr_ctr == USB_ISTR_CTR && usb_istr_rst_dcon == USB_ISTR_RESET &&
              usb_istr_susp == USB_ISTR_SUSP && usb_istr_wkup == USB_ISTR_WKUP && usb_istr_err == USB_ISTR_ERR &&
              usb_istr_pmaovr == USB_ISTR_PMAOVR && usb_istr_sof == USB_ISTR_SOF &&
              usb_istr_esof == USB_ISTR_ESOF && usb_istr_dir == USB_ISTR_DIR && usb_istr_idn == USB_ISTR_IDN);
static_assert(usb_fnr_fn == USB_FNR_FN && usb_fnr_lck == USB_FNR_LCK && usb_fnr_rxdp == USB_FNR_RXDP &&
              usb_fnr_rxdm == USB_FNR_RXDM && usb_daddr_ef == USB_DADDR_EF && usb_bcdr_dppu == USB_BCDR_DPPU);
static_assert(usb_chep_vtrx == USB_CHEP_VTRX && usb_chep_dtogrx == USB_CHEP_DTOG_RX &&
              usb_chep_statrx == USB_CHEP_RX_STRX && usb_chep_setup == USB_CHEP_SETUP &&
              usb_chep_utype == USB_CHEP_UTYPE && usb_chep_kind == USB_CHEP_KIND && usb_chep_vttx == USB_CHEP_VTTX &&
              usb_chep_dtogtx == USB_CHEP_DTOG_TX && usb_chep_stattx == USB_CHEP_TX_STTX &&
              usb_chep_ea == USB_CHEP_ADDR);
static_assert(usb_utype_bulk == USB_EP_BULK && usb_utype_control == USB_EP_CONTROL &&
              usb_utype_interrupt == USB_EP_INTERRUPT);
static_assert(usb_chep_host_flags ==
              (USB_CHEP_ERRRX | USB_CHEP_ERRTX | USB_CHEP_NAK | (3u << 29) | (3u << 27)));
static_assert(usb_present && usb_irq == USB_DRD_FS_IRQn && usb_pma_base == USB_DRD_PMAADDR);
#else
static_assert(!usb_present && !usb_known);
#endif

// usb_fit() over configurations it must take and must refuse.
using P = Stm32h5Platform<>;
using CdcPort = UsbCdcAcm<Usb, P, 0, 1, 2, 256, 256, 3>;
using Shared = UsbCdcAcm<Usb, P>;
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
static_assert(crs_config_ok(CrsConfig{}) && CrsConfig{}.felim == 42u);

struct Descriptors {
    static constexpr auto device = usb_device_descriptor({.vendor_id = 0x1209, .product_id = 0x0001, .device_class = 2});
    static constexpr auto configuration =
        usb_concat(usb_configuration_head(9 + CdcPort::descriptor_bytes, CdcPort::interface_count), CdcPort::descriptors);
    static constexpr auto language = usb_language_descriptor();
    static std::span<const uint8_t> string(uint8_t index) {
        return index == 0u ? std::span<const uint8_t>(language) : std::span<const uint8_t>{};
    }
};
using Device = UsbDevice<Usb, Descriptors, CdcPort>;

using SysClock = Clock<ClockSource::pll_hse, 250'000'000, 8'000'000>;
constexpr SysClock clock{};
using UsbPllClock = Clock<ClockSource::pll_hse, 250'000'000, 8'000'000, HseMode::crystal,
                          (pll3_present ? PllOutputs{.pll3_q = 48'000'000} : PllOutputs{.pll2_q = 48'000'000})>;
static_assert(usb_kernel_pll(UsbKernel::pll3_q) == (pll3_present ? PllOutput::pll3_q : PllOutput::pll2_q));
#if defined(STM32H543xx) || defined(STM32H553xx)
static_assert(usb_pll2_q<> == UsbKernel::pll3_q);   // elsewhere: neg/usb_pll2_q_absent.cpp
#endif

// The default source: the Clock type's. With the HSE, the PLL output it
// runs at 48 MHz; without, the HSI48 (neg/usb_crystal_without_48mhz.cpp).
static_assert(usb_default_kernel<UsbPllClock>() == UsbKernel::pll3_q);
static_assert(usb_default_kernel<Clock<ClockSource::hsi, 64'000'000>>() == UsbKernel::hsi48);
static_assert(usb_default_kernel<Clock<ClockSource::pll_hse, 240'000'000, 8'000'000, HseMode::crystal,
                                       PllOutputs{.pll1_q = 48'000'000}>>() == UsbKernel::pll1_q);

void verbs() {
    if (Usb::init<Descriptors, UsbKernel::hsi48>(clock)) {
        Device::start();
    }
    if (Usb::init<Descriptors>(UsbPllClock{})) {
        Device::start();
    }
    if (Usb::init<Descriptors>(Clock<ClockSource::hsi, 64'000'000>{})) {
        Device::start();
    }
    // The PLL path: PLL3's Q output (PLL2's on the H543/H553, USBSEL 10)
    // at 48 MHz from the crystal.
    if (Usb::init<Descriptors, UsbKernel::pll3_q>(UsbPllClock{})) {
        Device::start();
    }
    Device::isr();
    static const uint8_t bytes[3] = {1, 2, 3};
    (void)CdcPort::write_bulk(bytes);
    uint8_t b = 0;
    (void)CdcPort::read_byte(b);
    (void)Usb::configure_endpoint(usb_ep_out(5), UsbEndpointType::bulk, 64);
    (void)Usb::configure_endpoint(usb_ep_in(5), UsbEndpointType::bulk, 64);
    Usb::stall(usb_ep_out(5), true);
    Usb::stall(usb_ep_out(5), false);
    (void)Usb::stalled(usb_ep_in(5));
    (void)Usb::submit_out(5, 64);
    (void)Usb::submit_in(5, bytes);
    (void)Usb::out_data(5);
    static uint32_t words[16];
    Usb::pma_write(usb_buffer_b(7), bytes, 3);
    Usb::pma_read(usb_buffer_b(7), words, 3);
    Usb::deconfigure_endpoints();
    Usb::remote_wakeup(false);
    (void)Usb::frame();
    (void)Usb::locked();
    (void)Usb::line_state();
    (void)Usb::address();
    (void)Usb::pulled_up();
    (void)Usb::suspended();
    (void)Usb::suspend_effective();
    (void)Usb::double_buffered(usb_ep_out(2));
    (void)Usb::registers_used();
    (void)Usb::out_armed(2);
    (void)Usb::errors();
    (void)Usb::overruns();
    (void)Usb::erratum_cycles();
    Device::stop();
    Usb::release();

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
