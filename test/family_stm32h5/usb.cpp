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

// ---- the halt's release against the register's own rule (stm32h5/usb.hpp) ----
// Each release store is computed from one read; usb_chep_stored() applies it
// to the register as it reads at the store, either the read itself or what a
// transaction ending in between made of it (61.5.2: a single buffer's VALID
// turned to NAK, its toggle flipped, its completion flag set). Every status,
// toggle and flag combination of the direction released, the other
// direction's fields and a register's plain fields beside them.
namespace release_check {

constexpr uint32_t plain = 5u | usb_utype_bulk;   // EA 5, bulk
constexpr uint32_t field(uint32_t chep, uint32_t mask) { return chep & mask; }
constexpr uint32_t tx_stat(uint32_t chep) { return (chep & usb_chep_stattx) >> 4; }
constexpr uint32_t rx_stat(uint32_t chep) { return (chep & usb_chep_statrx) >> 12; }
/// A transmit transaction's end on a register read VALID: NAK, DTOGTX flipped, VTTX.
constexpr uint32_t tx_done(uint32_t chep) {
    return ((chep & ~usb_chep_stattx) | (usb_stat_nak << 4) | usb_chep_vttx) ^ usb_chep_dtogtx;
}
constexpr uint32_t rx_done(uint32_t chep) {
    return ((chep & ~usb_chep_statrx) | (usb_stat_nak << 12) | usb_chep_vtrx) ^ usb_chep_dtogrx;
}
/// What the release leaves of the other direction and the plain fields.
constexpr bool rest_kept(uint32_t before, uint32_t after, uint32_t mine) {
    const uint32_t other = ~(mine | usb_chep_setup);
    return (before & other) == (after & other);
}

constexpr bool tx_release_exact() {
    const uint32_t mine = usb_chep_stattx | usb_chep_dtogtx | usb_chep_vttx;
    for (uint32_t stat = 1; stat <= 3u; ++stat) {
        for (uint32_t bits = 0; bits < 8u; ++bits) {
            const uint32_t chep = plain | (stat << 4) | ((bits & 1u) != 0u ? usb_chep_dtogtx : 0u) |
                                  ((bits & 2u) != 0u ? usb_chep_vttx : 0u) |
                                  ((bits & 4u) != 0u ? (usb_stat_valid << 12) | usb_chep_dtogrx : 0u);
            for (uint32_t back = 2; back <= 3u; ++back) {
                const uint32_t store = usb_release_tx(chep, back);
                const uint32_t after = usb_chep_stored(chep, store);
                const uint32_t want = stat == usb_stat_stall ? back : stat;
                if (tx_stat(after) != want || field(after, usb_chep_dtogtx) != 0u ||
                    field(after, usb_chep_vttx) != field(chep, usb_chep_vttx) || !rest_kept(chep, after, mine)) {
                    return false;
                }
                if (stat == usb_stat_valid) {
                    // the IN ends between the read and the store: NAK stays,
                    // the taken packet is not offered again
                    const uint32_t raced = usb_chep_stored(tx_done(chep), store);
                    if (tx_stat(raced) != usb_stat_nak || field(raced, usb_chep_vttx) == 0u ||
                        !rest_kept(chep, raced, mine)) {
                        return false;
                    }
                }
            }
        }
    }
    return true;
}

constexpr bool rx_release_exact() {
    const uint32_t mine = usb_chep_statrx | usb_chep_dtogrx | usb_chep_vtrx;
    for (uint32_t stat = 1; stat <= 3u; ++stat) {
        for (uint32_t bits = 0; bits < 8u; ++bits) {
            const uint32_t chep = plain | (stat << 12) | ((bits & 1u) != 0u ? usb_chep_dtogrx : 0u) |
                                  ((bits & 2u) != 0u ? usb_chep_vtrx : 0u) |
                                  ((bits & 4u) != 0u ? (usb_stat_valid << 4) | usb_chep_dtogtx : 0u);
            for (uint32_t credit = 0; credit < 2u; ++credit) {
                const uint32_t store = usb_release_rx(chep, credit != 0u);
                const uint32_t after = usb_chep_stored(chep, store);
                const bool vtrx = field(chep, usb_chep_vtrx) != 0u;
                const uint32_t want =
                    stat == usb_stat_stall ? (credit != 0u && !vtrx ? usb_stat_valid : usb_stat_nak) : stat;
                if (rx_stat(after) != want || field(after, usb_chep_dtogrx) != 0u ||
                    field(after, usb_chep_vtrx) != field(chep, usb_chep_vtrx) || !rest_kept(chep, after, mine)) {
                    return false;
                }
                if (stat == usb_stat_valid) {
                    // the OUT ends between the read and the store: NAK stays,
                    // no VALID over the completion standing unserved
                    const uint32_t raced = usb_chep_stored(rx_done(chep), store);
                    if (rx_stat(raced) != usb_stat_nak || field(raced, usb_chep_vtrx) == 0u ||
                        !rest_kept(chep, raced, mine)) {
                        return false;
                    }
                }
            }
        }
    }
    return true;
}

/// A double-buffered OUT (61.5.3): DTOGRX the hardware's buffer, DTOGTX the
/// driver's SW_BUF, a grant when they differ. Not halted, a read with no
/// completion standing in a grant keeps the grant; any other read is a
/// conflict, which no transaction moves, and stays one. From STALL, the
/// grant is a credit with no completion standing.
constexpr bool double_release_exact() {
    const uint32_t mine = usb_chep_statrx | usb_chep_dtogrx | usb_chep_dtogtx | usb_chep_vtrx;
    for (uint32_t stat = 1; stat <= 3u; ++stat) {
        for (uint32_t bits = 0; bits < 8u; ++bits) {
            const bool d = (bits & 1u) != 0u;
            const bool sw = (bits & 2u) != 0u;
            const bool vtrx = (bits & 4u) != 0u;
            if (stat != usb_stat_stall && vtrx && d != sw) {
                continue;   // a completion always leaves the conflict
            }
            const uint32_t chep = plain | usb_chep_kind | (stat << 12) | (d ? usb_chep_dtogrx : 0u) |
                                  (sw ? usb_chep_dtogtx : 0u) | (vtrx ? usb_chep_vtrx : 0u);
            for (uint32_t credit = 0; credit < 2u; ++credit) {
                const uint32_t after = usb_chep_stored(chep, usb_release_double(chep, credit != 0u));
                const bool grant = stat == usb_stat_stall ? (credit != 0u && !vtrx) : d != sw;
                const uint32_t want = stat == usb_stat_stall ? (grant ? usb_stat_valid : usb_stat_nak) : stat;
                if (rx_stat(after) != want || field(after, usb_chep_dtogrx) != 0u ||
                    (field(after, usb_chep_dtogtx) != 0u) != grant ||
                    field(after, usb_chep_vtrx) != field(chep, usb_chep_vtrx) || !rest_kept(chep, after, mine)) {
                    return false;
                }
            }
        }
    }
    return true;
}

static_assert(tx_release_exact(), "the IN release: status from STALL alone, DTOGTX at DATA0, a race keeps NAK");
static_assert(rx_release_exact(), "the OUT release: status from STALL alone, DTOGRX at DATA0, a race keeps NAK");
static_assert(double_release_exact(), "the double buffer's release: DTOGRX at DATA0, the grant kept or given");
// The release as it stood before: the status to restore taken from a first
// read (VALID, not halted), the store computed from a second read made after
// the IN ended - the NAK inverted back into VALID, the taken packet offered
// again. The check above is what refuses that shape.
constexpr uint32_t old_first = plain | (usb_stat_valid << 4);
constexpr uint32_t old_second = tx_done(old_first);
static_assert(tx_stat(usb_chep_stored(old_second, usb_chep_base(old_second) |
                                                      ((old_second & usb_chep_stattx) ^ (usb_stat_valid << 4)) |
                                                      (old_second & usb_chep_dtogtx))) == usb_stat_valid);

}   // namespace release_check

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
    Usb::pma_write(usb_buffer_b(7), bytes, 3);
    Usb::pma_read(usb_buffer_b(7), words, 3);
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
    (void)Usb::erratum_cycles();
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
