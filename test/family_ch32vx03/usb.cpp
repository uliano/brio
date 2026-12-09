// mcu: ch32v203f6 ch32v203g6 ch32v203g8 ch32v203k6 ch32v203k8 ch32v203c6 ch32v203c8 ch32v203rb
// USBD family smoke TU: the device controller of RM ch. 21 as the endpoint
// controller of the active-object device (util/usb/usb_device.hpp), the
// device and a CDC port (util/usb/cdc_port.hpp) composed over it, the boot
// cause it reads, every verb of the driver, the halt's release against the
// register's own rule, and the vector binding a program writes.
//
// Eight CH32V203 of the nine: the CH32V203F8's package bonds neither PA11
// nor PA12, so the datasheet gives it no USB device controller at all, and
// the CH32V303 has none either (its one full-speed controller is RM ch.
// 23's USBFS) - a neg TU proves the refusal on both.
#include <span>

#include "ch32vx03/clock.hpp"
#include "ch32vx03/platform.hpp"
#include "ch32vx03/reset.hpp"
#include "ch32vx03/usb.hpp"
#include "kernel/tenuto.hpp"
#include "util/reset_cause.hpp"
#include "util/stream.hpp"
#include "util/usb/cdc_port.hpp"
#include "util/usb/usb_device.hpp"

using namespace brio;

static_assert(device::has_usbd);
static_assert(UsbEndpointController<Usbd<>> && UsbEndpointController<Usbd<512>>);
static_assert(BootCauseSource<Reset>);

using P = Ch32vx03Platform<>;
using SysClock = Clock<ClockSource::pll, 48'000'000>;   // the HSI's PLL: every part compiles it
using Usb = Usbd<>;

// The block's shape: 64-byte packets, the table and endpoint zero's two
// buffers fixed at the bottom of the packet memory, no sleep while attached.
static_assert(Usb::max_packet == 64 && usbd_fixed_bytes == 192);
static_assert(Usb::out_slots == 2 && Usb::in_slots == 1 && !Usb::address_before_status);
static_assert(Usb::attached_ceiling == SleepDepth::none && Usb::suspended_ceiling == SleepDepth::none);
static_assert(SysClock::hz >= usbd_hclk_floor_hz && usbd_hclk_floor_hz >= usbd_min_hclk_hz);
static_assert(Usb::handover_closed<SysClock>(),
              "the hand-over's window at 48 MHz is under the host's 2.410 us (usbd_path_ns())");
// The floor the listing's count gives: the window's, 30 MHz, above the
// bus's 24 - so the neg/ test one MHz under it is refused by the window's
// assert alone.
static_assert(usbd_window_floor_hz() == 30'000'000u && usbd_hclk_floor_hz == 30'000'000u);
// The floor is the least whole MHz that closes the window, every rate above
// it closing it too (usbd_window_floor_hz()).
static_assert(usbd_window_closed(usbd_window_floor_hz()) &&
              !usbd_window_closed(usbd_window_floor_hz() - 1'000'000u));

// ---- the halt's release against the register's own rule (ch32vx03/usb.hpp) ----
// Each release store is computed from one read; usbd_ep_stored() applies it to
// the register as it reads at the store - the read itself, or what a
// transaction ending in between made of it (21.2.2: VALID turned to NAK, the
// toggle flipped, the completion flag set).
namespace release_check {

constexpr uint16_t plain = 5u | ep_type_bulk;   // EA 5, bulk
constexpr uint16_t tx_stat(uint16_t e) { return static_cast<uint16_t>((e & ep_stat_tx) >> 4); }
constexpr uint16_t rx_stat(uint16_t e) { return static_cast<uint16_t>((e & ep_stat_rx) >> 12); }
constexpr uint16_t tx_done(uint16_t e) {
    return static_cast<uint16_t>(((e & ~ep_stat_tx) | (ep_stat_nak << 4) | ep_ctr_tx) ^ ep_dtog_tx);
}
constexpr uint16_t rx_done(uint16_t e) {
    return static_cast<uint16_t>(((e & ~ep_stat_rx) | (ep_stat_nak << 12) | ep_ctr_rx) ^ ep_dtog_rx);
}
constexpr bool rest_kept(uint16_t before, uint16_t after, uint16_t mine) {
    const uint16_t other = static_cast<uint16_t>(~(mine | ep_setup));
    return (before & other) == (after & other);
}

constexpr bool tx_release_exact() {
    const uint16_t mine = ep_stat_tx | ep_dtog_tx | ep_ctr_tx;
    for (uint16_t stat = 1; stat <= 3u; ++stat) {
        for (uint16_t bits = 0; bits < 8u; ++bits) {
            const uint16_t e = static_cast<uint16_t>(plain | (stat << 4) | ((bits & 1u) != 0u ? ep_dtog_tx : 0u) |
                                                     ((bits & 2u) != 0u ? ep_ctr_tx : 0u) |
                                                     ((bits & 4u) != 0u ? (ep_stat_valid << 12) | ep_dtog_rx : 0u));
            for (uint16_t back = 2; back <= 3u; ++back) {
                const uint16_t store = usbd_release_tx(e, back);
                const uint16_t after = usbd_ep_stored(e, store);
                const uint16_t want = stat == ep_stat_stall ? back : stat;
                if (tx_stat(after) != want || (after & ep_dtog_tx) != 0u || (after & ep_ctr_tx) != (e & ep_ctr_tx) ||
                    !rest_kept(e, after, mine)) {
                    return false;
                }
                if (stat == ep_stat_valid) {
                    const uint16_t raced = usbd_ep_stored(tx_done(e), store);
                    if (tx_stat(raced) != ep_stat_nak || (raced & ep_ctr_tx) == 0u || !rest_kept(e, raced, mine)) {
                        return false;
                    }
                }
            }
        }
    }
    return true;
}

constexpr bool rx_release_exact() {
    const uint16_t mine = ep_stat_rx | ep_dtog_rx | ep_ctr_rx;
    for (uint16_t stat = 1; stat <= 3u; ++stat) {
        for (uint16_t bits = 0; bits < 8u; ++bits) {
            const uint16_t e = static_cast<uint16_t>(plain | (stat << 12) | ((bits & 1u) != 0u ? ep_dtog_rx : 0u) |
                                                     ((bits & 2u) != 0u ? ep_ctr_rx : 0u) |
                                                     ((bits & 4u) != 0u ? (ep_stat_valid << 4) | ep_dtog_tx : 0u));
            for (uint16_t credit = 0; credit < 2u; ++credit) {
                const uint16_t store = usbd_release_rx(e, credit != 0u);
                const uint16_t after = usbd_ep_stored(e, store);
                const bool ctr = (e & ep_ctr_rx) != 0u;
                const uint16_t want =
                    stat == ep_stat_stall ? (credit != 0u && !ctr ? ep_stat_valid : ep_stat_nak) : stat;
                if (rx_stat(after) != want || (after & ep_dtog_rx) != 0u || (after & ep_ctr_rx) != (e & ep_ctr_rx) ||
                    !rest_kept(e, after, mine)) {
                    return false;
                }
                if (stat == ep_stat_valid) {
                    const uint16_t raced = usbd_ep_stored(rx_done(e), store);
                    if (rx_stat(raced) != ep_stat_nak || (raced & ep_ctr_rx) == 0u || !rest_kept(e, raced, mine)) {
                        return false;
                    }
                }
            }
        }
    }
    return true;
}

static_assert(tx_release_exact(), "the IN release: status from STALL alone, DTOG_TX at DATA0, a race keeps NAK");
static_assert(rx_release_exact(), "the OUT release: status from STALL alone, DTOG_RX at DATA0, a race keeps NAK");
// The store that changes nothing changes nothing, flags and toggles alike.
static_assert(usbd_ep_stored(plain | ep_ctr_rx | ep_ctr_tx | (ep_stat_valid << 12) | ep_dtog_tx,
                             usbd_ep_base(plain | ep_ctr_rx | ep_ctr_tx | (ep_stat_valid << 12) | ep_dtog_tx)) ==
              (plain | ep_ctr_rx | ep_ctr_tx | (ep_stat_valid << 12) | ep_dtog_tx));

}   // namespace release_check

// usbd_fit() over configurations it must take and must refuse, the budget
// counted as configure_endpoint() spends it.
using CdcPort = UsbCdcPort<Usb, P>;   // notification IN 1 (8 bytes), bulk pair on 2
static_assert(usbd_fit(usb_concat(usb_configuration_head(9 + CdcPort::descriptor_bytes, 2), CdcPort::descriptors), 384) ==
              UsbdFit::ok);
// 192 + 8 + 64 + 64 = 328 of the 384: a second port's 136 does not fit, and does in 512.
using PortB = UsbCdcPort<Usbd<512>, P, 2, 3, 4>;
using PortA = UsbCdcPort<Usbd<512>, P>;
static_assert(usbd_fit(usb_concat(usb_configuration_head(9 + 2 * CdcPort::descriptor_bytes, 4), PortA::descriptors,
                                  PortB::descriptors),
                       384) == UsbdFit::memory);
static_assert(usbd_fit(usb_concat(usb_configuration_head(9 + 2 * CdcPort::descriptor_bytes, 4), PortA::descriptors,
                                  PortB::descriptors),
                       512) == UsbdFit::ok);
static_assert(usbd_fit(usb_endpoint_descriptor(usb_ep_in(8), UsbEndpointType::bulk, 64), 512) == UsbdFit::number);
static_assert(usbd_fit(usb_endpoint_descriptor(usb_ep_in(1), UsbEndpointType::isochronous, 64), 512) ==
              UsbdFit::isochronous);
static_assert(usbd_fit(usb_endpoint_descriptor(usb_ep_out(1), UsbEndpointType::bulk, 65), 512) == UsbdFit::packet);
static_assert(usbd_fit(usb_concat(usb_endpoint_descriptor(usb_ep_out(1), UsbEndpointType::bulk, 64),
                                  usb_endpoint_descriptor(usb_ep_in(1), UsbEndpointType::interrupt, 8)),
                       512) == UsbdFit::mixed_types);
static_assert(usbd_count_rx_for(64) == 0x8400u && usbd_count_rx_for(8) == 0x1000u);

struct Descriptors {
    static constexpr auto device = usb_device_descriptor({.vendor_id = 0x1209, .product_id = 0x0001, .device_class = 2});
    static constexpr auto configuration =
        usb_concat(usb_configuration_head(9 + CdcPort::descriptor_bytes, CdcPort::interface_count), CdcPort::descriptors);
    static constexpr auto language = usb_language_descriptor();
    static std::span<const uint8_t> string(uint8_t index) {
        return index == 0u ? std::span<const uint8_t>(language) : std::span<const uint8_t>{};
    }
};
using Device = UsbControlPlane<Usb, P, SysClock, Descriptors, CdcPort>;
using Kernel = Tenuto<P, Device>;

void verbs() {
    Kernel::init_all();
    (void)post<Device>(UsbAttach{});
    (void)post<Device>(UsbDetach{});
    (void)Device::state();
    (void)Device::tallies();
    (void)Device::sleep_ceiling();
    (void)Device::boot_cause();
    static const uint8_t bytes[3] = {1, 2, 3};
    (void)CdcPort::write_bulk(bytes);
    (void)CdcPort::read_byte();
    (void)CdcPort::tx_state();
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
    Usb::pma_write(256, bytes, 3);
    Usb::pma_read(256, words, 3);
    Usb::deconfigure_endpoints();
    (void)Usb::frame();
    (void)Usb::address();
    (void)Usb::pulled_up();
    (void)Usb::clocked();
    (void)Usb::suspended();
    (void)Usb::buffer_used();
    (void)Usb::buffer_free();
    (void)Usb::out_armed(2);
    (void)Usb::epr(2);
    (void)Usb::count_rx(2);
    (void)Usb::table_intact();
    (void)Usb::inject_table_fault(4, 0);
    (void)Usb::control_held();
    (void)Usb::drop_marks();
    (void)Usb::tallies();
    (void)Usb::cold_line();
    (void)Usb::dropped_at();
    (void)Usb::raised_at();
    (void)Reset::boot_cause();
    {
        Usb::LineGuard line;
        Usb::template connect<P>(false);
    }
    (void)Usb::template line_down<P>(SysClock{});
    Usb::template release<P>();
}

// The vector a program binds (interrupt 36, which CAN1's receive FIFO 0
// shares): the device's body.
BRIO_CH32_VECTOR(usb_lp_can1_rx0_handler) { Device::isr_without_edges(); }
