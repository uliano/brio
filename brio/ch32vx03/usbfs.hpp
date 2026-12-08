/*
 * usbfs.hpp
 *
 * The USB full-speed host/device controller of RM ch. 23 - USBFS, which
 * WCH's datasheets also call OTG_FS - in device mode, as the endpoint
 * controller the active-object device of util/usb/usb_device.hpp runs on:
 * `Usbfs<numbers>` realizes the `UsbEndpointController` contract at the
 * packet, so the device (`UsbControlPlane`) answers a host's enumeration
 * over it and util/usb/cdc_port.hpp's `UsbCdcPort` makes the chip a serial
 * port on its own connector. It is the CH32V303's one full-speed
 * controller, and the CH32V203's second one beside the device controller
 * of usb.hpp. `Usbfs` is a monostate (a type with only static members,
 * used without an object) whose endpoint buffers are a pool in the
 * program's RAM; nothing above the packet is this file's.
 *
 * The smallest use, a CDC ACM port with its bulk IN on a number of its own
 * (docs/ch32vx03/usbfs.md writes out the descriptors and the program):
 *
 *     using Usb = brio::Usbfs<3>;                                  // endpoints 1..3: 448 bytes of pool
 *     using Port = brio::UsbCdcPort<Usb, P, 0, 1, 2, 256, 256, 3>; // bulk OUT 2, bulk IN 3
 *     using Device = brio::UsbControlPlane<Usb, P, SysClock, Descriptors, Port>;
 *     BRIO_CH32_VECTOR(usbfs_handler) { Device::isr_without_edges(); }
 *     brio::post<Device>(brio::UsbAttach{brio::reply_to<Console, brio::UsbAttachReply>()});
 *
 * Who calls what, and from where. The device's dispatch calls init<P>(),
 * release<P>() and connect<P>(); its init() calls line_down<P>() after a
 * warm boot, before the kernel dispatches anything. init() disables the
 * line first, writes the vector's own words with it disabled and enables
 * it at the PFIC last; release() disables it first; connect() runs inside
 * a LineGuard (every interrupt masked for a few register accesses, the
 * scope's end exact: qingke/pfic.hpp's ExactInterruptGuard). The RCC gates'
 * read-modify-writes are made by those verbs alone, in main context; the
 * vector never writes R8_USB_CTRL, the register connect() changes. init()
 * waits once, for the engine's reset, at least ten microseconds by a loop
 * of register reads sized for the HCLK it is given (settle()). pend()
 * raises the line at the PFIC and touches nothing of the block. Every other
 * verb of the contract is the vector's, called from inside
 * UsbControlPlane::isr() in the handler the program binds as
 * `usbfs_handler` (interrupt 83 on the CH32V303, 59 on the CH32V203) - on
 * the CH32V303's images, built with the F extension and the hardware
 * prologue, BRIO_CH32_VECTOR makes that binding a naked trampoline whose
 * body does no floating-point work, which `brio check ch32vx03`'s vector
 * guard holds it to (ch32vx03/pfic.hpp). None takes a guard; the vector
 * waits ten microseconds at least at a suspend or resume flag before it
 * reads the state register (the vendor's figure; settle(), on the STK in
 * every program with a kernel tick), and at most a full-speed
 * transaction's 62 us for the engine to fall idle when a configuration is
 * replaced (deconfigure_endpoints()); endpoint zero's look never waits - a
 * busy engine leaves the packet held for the vector's next entry
 * (finish_control()). arm_wakeup(), count_frames(),
 * auto_pause() and set_out_toggle() are the suites' verbs (each says its
 * context). Storage: the pool is this driver's static array; submit_in()
 * copies the caller's span before it returns; out_data() hands out the
 * pool's own bytes on endpoints 1 to 7, valid until the next take_events()
 * that reports a packet on that endpoint, and the driver's copy on
 * endpoint zero.
 *
 * What this block is. WCH's own design and nothing of ST's: a register
 * file of bytes at 0x50000000, eight endpoint numbers with a mode nibble
 * each (packed two to a byte, usbfs_mod_slot), a DMA address, a transmit
 * length and two response bytes per number (one for IN, one for OUT), and
 * the endpoint buffers in the program's own SRAM, which the block reaches
 * by DMA. One flag byte, and beside it one status byte naming the token
 * and the endpoint of the transfer that completed, and one receive-length
 * register for every endpoint. It shares nothing with the device
 * controller of ch. 21 - other registers, other buffers, another vector -
 * and a part may carry both on different pads (the CH32V203C8 does);
 * which parts carry this one, and on which pads, is the part table's
 * (`device::has_usbfs`, `device::usbfs_dm_port` and its three siblings).
 *
 * WHAT THE SILICON OFFERS THAT BEARS ON COST, and what is taken
 * (docs/ch32vx03/usbfs.md has the inventory as a table):
 *
 *  - THE BUFFERS ARE THE PROGRAM'S RAM, reached by the block's DMA: taken,
 *    and laid out once. Endpoint zero's 64 bytes, which both its directions
 *    share (23.2.2), then a 128-byte slot per number 1..`numbers`, at
 *    64 + 128 (n - 1): an OUT alone gets both halves of its slot, an IN
 *    alone the first, a number with both directions its OUT at the first
 *    half and its IN at the second (table 23-4's single-buffered row with
 *    both enables, and the vendor's own sequence). `numbers` is the
 *    template parameter, the highest endpoint number the program uses, so
 *    the pool is 64 + 128 x numbers bytes, four-byte aligned (23.2.2.6);
 *    nothing is allocated at run time and fits() refuses a number above it
 *    at compile time.
 *  - THE BUFFER ADDRESS IS A REGISTER (R32_UEPn_DMA, 23.2.2.6): taken for
 *    the second reception. An OUT with its number to itself is armed for
 *    two packets (`out_slots` 2): the service of a completion, while the
 *    automatic pause below holds the block, points the register at the
 *    other half and leaves the endpoint answering ACK when the class holds
 *    a credit beyond the packet received - the vendor's own way of taking
 *    a bulk stream - so the class reads one half while the next packet
 *    lands in the other, and no byte is copied. On a number with both
 *    directions the register also places the IN buffer (the IN at the
 *    address plus 64), so it cannot move while an IN may stand offered:
 *    such a number takes one reception (`out_slots_shared` 1), and a class
 *    arms no more - a second credit recorded there would leave the host
 *    held at NAK while the class counted a reception armed.
 *  - THE DOUBLE BUFFER (RB_UEPn_BUF_MOD, table 23-4): DECLINED - the
 *    address register gives the OUT side the same thing on the vendor's
 *    proven path, and V2.3 carried notes on BUF_MOD that contradicted the
 *    table (removed in V2.5); no measurement of it exists here.
 *  - THE AUTOMATIC TOGGLE (RB_UEP_T/R_AUTO_TOG): DECLINED. Endpoint zero
 *    has none, the driver flips the toggle in the same store that answers
 *    a completion (no instruction added), and the halt's release writes
 *    DATA0 in the register either way.
 *  - THE AUTOMATIC PAUSE (RB_UC_INT_BUSY, 23.2.1.1): taken, and every line
 *    below rests on it: with it set the block answers NAK to every
 *    transaction while UIF_TRANSFER stands, so the status and the length,
 *    single registers, describe exactly one transfer until the handler
 *    clears the flag (measured: with the vector held off for 20 ms under a
 *    host's pour the status byte changed once; with the bit clear 248 to
 *    297 times).
 *  - THE INTERRUPT SOURCES: a bus reset, a completed transfer, suspend and
 *    resume (one flag), a FIFO overflow. The NAK interrupt is left off (it
 *    fires at every NAK this device answers - every poll of an idle IN);
 *    the device's frame interrupt (INT_EN bit 7, reserved in the manual and
 *    named in the vendor's header) is off unless a suite counts frames.
 *
 * ENDPOINT ZERO AT A SETUP PACKET, and what remains. The silicon never
 * changes a response: after a completion the endpoint still answers ACK,
 * and a SETUP is taken whatever endpoint zero's response says (measured).
 * So the block does not withdraw endpoint zero's offers itself - the
 * driver does, in the service of the SETUP, while the automatic pause holds
 * the block: both responses to NAK with DATA1 before the flag is cleared.
 * No IN token can take an abandoned offer between the SETUP and that store,
 * the pause answering every transaction NAK meanwhile, and a hand-over
 * whose store lands after a SETUP is overtaken by the same service before
 * the flag falls: withdraw_control() has nothing to do and
 * withdraw_if_overtaken() answers false. What does remain is the buffer
 * the two directions share: the SETUP's eight bytes are written by the
 * block's DMA into the first eight of the same 64 bytes an IN offer is
 * copied into, as they arrive, before UIF_TRANSFER rises at the
 * transaction's end - and two more after them, if the two bytes 23.2.2.6's
 * note 1 adds to a receive buffer's length (the packet and two bytes) are
 * the packet's CRC: the note gives the length alone, and the CRC's
 * position is a reading the bench judges. The eight bytes the service parses must
 * be the setup packet's (offer_control(), finish_control(),
 * service_setup()):
 *  - an empty packet - every status stage, SET_CONFIGURATION's and
 *    SET_ADDRESS's among them - writes no byte and needs no look;
 *  - a packet with bytes copies those past the twelfth and holds the
 *    first twelve, the CRC's two among them, for one read of
 *    R8_USB_INT_FG. A transfer of another endpoint standing: the
 *    automatic pause answers every transaction NAK until its flag is
 *    cleared, and the words are stored under it - safe by construction.
 *    The engine idle (SIE_FREE): stored at once, a setup packet that
 *    begins after the read writing its first data byte at least its data
 *    packet's SYNC end, PID and byte later (16 bit times) at the clock
 *    floor init() holds (usbfs_look_floor_hz()). The engine busy: the
 *    packet is held and the start-of-frame interrupt enabled, so the
 *    vector's next entry - the next frame, a millisecond at most - finds
 *    the frame's own flag standing and stores under the pause. Nothing
 *    waits with interrupts held, and the main context runs between;
 *  - THE CHECK closes what the readings of SIE_FREE leave: once a setup
 *    packet has matched the CRC the block writes after it, a setup packet
 *    after a hand-over stored over the first twelve bytes that does not
 *    match its CRC was torn by those stores - refused by a STALL, counted
 *    `torn`, never parsed. A block that keeps no CRC there never turns the
 *    check on (crc_known()).
 * A setup packet standing at the read or after the response is served as
 * every setup packet is, its service withdrawing the offer under the
 * pause.
 *
 * THE DROP INSTANT: the pull-up is this block's and it is also the device
 * enable - MASK_UC_SYS_CTRL (table 23-2), 00 the device function off and no
 * pull-up, 1x the function on with the internal 1.5 kOhm on D+. A system
 * reset puts R8_USB_CTRL at its reset value (0x06: SYS_CTRL 00, 3.2.2), so
 * every reset drops the line; after a warm boot the device's init() calls
 * line_down(), which writes that reset value and stamps the instant.
 * connect(false) and release() stamp where they clear the field; init()
 * stamps when it writes it over a line nothing vouched for. THE COLD LINE:
 * a cold boot by Reset::boot_cause() AND the block's HB gate found closed
 * (its reset value) - an image a debugger loaded and started without a
 * reset finds the previous program's block running, and reads warm.
 *
 * THE SUPPLY: no VBUS input on these parts - R32_USB_OTG_SR's VBUS_VLD is
 * the CH32V305's and CH32V307's alone (23.2.1.9) - so the report never
 * carries the cable's supply.
 *
 * A DETACHED BLOCK REPORTS NOTHING. With the pull-up down the bus is SE0 -
 * the host's two pull-downs and nobody's pull-up - and the transceiver,
 * still on, calls that a bus reset (measured: one within 100 ms of every
 * detach). take_events() acknowledges and drops every flag while the
 * pull-up is down.
 *
 * SLEEP: none, attached or suspended. In a sleep of any depth on this
 * family no bus master but the core gets a cycle (ch32vx03/bus_activity.hpp),
 * and with the core in a bare wfi between packets this block's IN packets
 * carried zeros where the program's bytes should have been and an
 * enumeration stopped at the descriptors it had to read out of RAM
 * (measured, docs/ch32vx03/usbfs.md). Both ceilings are `none`; connect()
 * holds the bus-master count from the pull-up's rise to its drop.
 *
 * One clock rate, and a floor under the bus. The controller wants 48 MHz
 * and the tree's USBPRE makes it (clock.hpp): refused at compile time under
 * a static Clock that cannot, and answered false by init() under a dynamic
 * one whose rate in force cannot. HCLK carried an enumeration and a whole
 * pour at 12 MHz and lost bytes at 6 (measured on the CH32V303VC):
 * `usbfs_min_hclk_hz` is 12 MHz. Endpoint zero's look adds its own floor,
 * the rate from which its path is inside a setup packet's first byte
 * (usbfs_look_floor_hz()); `usbfs_hclk_floor_hz`, the higher, is refused
 * below the same two ways.
 *
 * The wake-up line. Table 9-3 gives this controller's wake-up event to EXTI
 * line 20 on every class here, and on the CH32V30x_D8 names line 18 as
 * well; measured on the CH32V303VC a host's resume raises line 18 alone -
 * so `wakeup_line` and `wakeup_irq` are 18 and vector 58 on that class and
 * table 9-3's 20 (vector 60) on the CH32V203's. `arm_wakeup()` arms the line
 * and `wakeup_isr()` is its body; the device uses neither.
 *
 * Not covered yet, each with its reason: the host half of the chapter
 * (23.2.3) and OTG's SRP and HNP (brio has no host side; the OTG registers
 * are, besides, the CH32V305's and CH32V307's alone); the double buffer and
 * the automatic toggle (above); isochronous endpoints (no class streams);
 * endpoints 8..15, which 23.2.2 maps onto the registers of 1..7; low speed
 * and the 1-wire mode (a full-speed device on two wires); the suspend's
 * low-power half (the bus-master count is the attachment's: a meter would
 * say what a suspended controller lets the core sleep through).
 */

#pragma once

#include <stddef.h>
#include <stdint.h>
#include <string.h>

#include <atomic>
#include <span>

#include "ch32vx03/bus_activity.hpp"
#include "ch32vx03/clock.hpp"
#include "ch32vx03/delay.hpp"
#include "ch32vx03/device.hpp"
#include "ch32vx03/exti.hpp"
#include "ch32vx03/pfic.hpp"
#include "ch32vx03/pin.hpp"
#include "ch32vx03/reset.hpp"
#include "kernel/platform.hpp"
#include "kernel/shared.hpp"
#include "util/usb/usb_device.hpp"

namespace brio {

// ---- the registers (RM 23.2.1, 23.2.2) --------------------------------------
/// The device-mode view of the block: bytes and halfwords at their own
/// offsets, which is how the chapter's table 23-1 and 23-3 lay them out.
/// In host mode some of the same addresses mean other things (23.2.3);
/// this driver never selects host mode.
struct UsbfsRegs {
    volatile uint8_t CTRL;          ///< 0x00 R8_USB_CTRL
    volatile uint8_t UDEV_CTRL;     ///< 0x01 R8_UDEV_CTRL
    volatile uint8_t INT_EN;        ///< 0x02 R8_USB_INT_EN
    volatile uint8_t DEV_AD;        ///< 0x03 R8_USB_DEV_AD
    uint8_t RESERVED0;              ///< 0x04
    volatile uint8_t MIS_ST;        ///< 0x05 R8_USB_MIS_ST
    volatile uint8_t INT_FG;        ///< 0x06 R8_USB_INT_FG
    volatile uint8_t INT_ST;        ///< 0x07 R8_USB_INT_ST
    volatile uint16_t RX_LEN;       ///< 0x08 R16_USB_RX_LEN
    uint16_t RESERVED1;             ///< 0x0a
    /// 0x0c..0x0f: R8_UEP4_1_MOD, R8_UEP2_3_MOD, R8_UEP5_6_MOD and
    /// R8_UEP7_MOD, in that order (usbfs_mod_slot says which nibble is
    /// whose).
    volatile uint8_t UEP_MOD[4];
    volatile uint32_t UEP_DMA[8];   ///< 0x10..0x2c R32_UEPn_DMA
    struct Endpoint {
        volatile uint16_t T_LEN;    ///< R16_UEPn_T_LEN
        volatile uint8_t TX_CTRL;   ///< R8_UEPn_TX_CTRL: the answer to IN
        volatile uint8_t RX_CTRL;   ///< R8_UEPn_RX_CTRL: the answer to OUT
    } UEP[8];                       ///< 0x30..0x4c
    uint32_t RESERVED2;             ///< 0x50
    /// 0x54, 0x58: R32_USB_OTG_CR and R32_USB_OTG_SR, which 23.2.1.8 gives
    /// to the CH32V305 and CH32V307 alone - named so the layout is whole,
    /// and never touched here.
    uint32_t OTG_CR;
    uint32_t OTG_SR;
};

static_assert(offsetof(UsbfsRegs, RX_LEN) == 0x08 && offsetof(UsbfsRegs, UEP_MOD) == 0x0c &&
                  offsetof(UsbfsRegs, UEP_DMA) == 0x10 && offsetof(UsbfsRegs, UEP) == 0x30 &&
                  offsetof(UsbfsRegs, OTG_CR) == 0x54,
              "brio Usbfs: the register view must lie where tables 23-1 and 23-3 put it");

inline UsbfsRegs* usbfs() { return reinterpret_cast<UsbfsRegs*>(usbfs_base); }

/// R8_USB_CTRL (23.2.1.1). The system-control field and the host bit
/// together are table 23-2's combinations.
inline constexpr uint8_t usbfs_uc_dma_en         = 1U << 0;   ///< the DMA and its interrupt
inline constexpr uint8_t usbfs_uc_clr_all        = 1U << 1;   ///< the FIFO and the flags held clear
inline constexpr uint8_t usbfs_uc_reset_sie      = 1U << 2;   ///< the protocol engine held in reset
inline constexpr uint8_t usbfs_uc_int_busy       = 1U << 3;   ///< NAK everything while UIF_TRANSFER stands
inline constexpr uint8_t usbfs_uc_sys_ctrl_mask  = 0x3U << 4;
inline constexpr uint8_t usbfs_uc_dev_en_no_pu   = 1U << 4;   ///< 01: the device function, an external pull-up
inline constexpr uint8_t usbfs_uc_dev_pu_en      = 1U << 5;   ///< 1x: the device function and the internal 1.5k
inline constexpr uint8_t usbfs_uc_low_speed      = 1U << 6;
inline constexpr uint8_t usbfs_uc_host_mode      = 1U << 7;

/// R8_UDEV_CTRL (23.2.2.1)
inline constexpr uint8_t usbfs_ud_port_en        = 1U << 0;   ///< the transceiver
inline constexpr uint8_t usbfs_ud_gp_bit         = 1U << 1;
inline constexpr uint8_t usbfs_ud_low_speed      = 1U << 2;
inline constexpr uint8_t usbfs_ud_dm_pin         = 1U << 4;   ///< read-only: the level on D-
inline constexpr uint8_t usbfs_ud_dp_pin         = 1U << 5;   ///< read-only: the level on D+
inline constexpr uint8_t usbfs_ud_pd_dis         = 1U << 7;   ///< 1: the 15k pull-downs OFF (reset value)

/// R8_USB_INT_EN (23.2.1.2). Bit 7 is reserved in the manual and named
/// "device SOF" in the vendor's own header (the file's frame counter).
inline constexpr uint8_t usbfs_uie_bus_rst       = 1U << 0;
inline constexpr uint8_t usbfs_uie_transfer      = 1U << 1;
inline constexpr uint8_t usbfs_uie_suspend       = 1U << 2;
inline constexpr uint8_t usbfs_uie_hst_sof       = 1U << 3;   ///< host mode
inline constexpr uint8_t usbfs_uie_fifo_ov       = 1U << 4;
inline constexpr uint8_t usbfs_u_1wire_mode      = 1U << 5;
inline constexpr uint8_t usbfs_uie_dev_nak       = 1U << 6;
inline constexpr uint8_t usbfs_uie_dev_sof       = 1U << 7;

/// R8_USB_DEV_AD (23.2.1.3)
inline constexpr uint8_t usbfs_uda_addr_mask     = 0x7FU;
inline constexpr uint8_t usbfs_uda_gp_bit        = 1U << 7;

/// R8_USB_MIS_ST (23.2.1.4), device-mode bits.
inline constexpr uint8_t usbfs_ums_suspend       = 1U << 2;
inline constexpr uint8_t usbfs_ums_bus_reset     = 1U << 3;
inline constexpr uint8_t usbfs_ums_r_fifo_rdy    = 1U << 4;
inline constexpr uint8_t usbfs_ums_sie_free      = 1U << 5;

/// R8_USB_INT_FG (23.2.1.5): the five flags are write-one-to-clear, the
/// three above them read-only mirrors of the status.
inline constexpr uint8_t usbfs_uif_bus_rst       = 1U << 0;
inline constexpr uint8_t usbfs_uif_transfer      = 1U << 1;
inline constexpr uint8_t usbfs_uif_suspend       = 1U << 2;
inline constexpr uint8_t usbfs_uif_hst_sof       = 1U << 3;
inline constexpr uint8_t usbfs_uif_fifo_ov       = 1U << 4;
inline constexpr uint8_t usbfs_uif_all           = 0x1FU;
inline constexpr uint8_t usbfs_u_sie_free        = 1U << 5;
inline constexpr uint8_t usbfs_u_tog_ok          = 1U << 6;
inline constexpr uint8_t usbfs_u_is_nak          = 1U << 7;

/// R8_USB_INT_ST (23.2.1.6). Token 01 is "reserved" in the manual and the
/// start of a frame in the vendor's header.
inline constexpr uint8_t usbfs_uis_endp_mask     = 0x0FU;
inline constexpr uint8_t usbfs_uis_token_mask    = 0x30U;
inline constexpr uint8_t usbfs_uis_token_out     = 0x00U;
inline constexpr uint8_t usbfs_uis_token_sof     = 0x10U;
inline constexpr uint8_t usbfs_uis_token_in      = 0x20U;
inline constexpr uint8_t usbfs_uis_token_setup   = 0x30U;
inline constexpr uint8_t usbfs_uis_tog_ok        = 1U << 6;
inline constexpr uint8_t usbfs_uis_is_nak        = 1U << 7;

/// One endpoint's MODE NIBBLE (23.2.2.2..5), the receive and transmit
/// enables and the double-buffer bit this driver never sets.
inline constexpr uint8_t usbfs_mod_rx_en         = 0x8U;
inline constexpr uint8_t usbfs_mod_tx_en         = 0x4U;
inline constexpr uint8_t usbfs_mod_buf_mod       = 0x1U;

/// R8_UEPn_TX_CTRL and R8_UEPn_RX_CTRL (23.2.2.8, 23.2.2.9): the same
/// layout both ways - the response in the low two bits, the toggle above
/// it, the automatic toggle above that (reserved on endpoint zero).
inline constexpr uint8_t usbfs_uep_res_mask      = 0x03U;
inline constexpr uint8_t usbfs_uep_res_ack       = 0x00U;
inline constexpr uint8_t usbfs_uep_res_none      = 0x01U;   ///< isochronous: no handshake
inline constexpr uint8_t usbfs_uep_res_nak       = 0x02U;
inline constexpr uint8_t usbfs_uep_res_stall     = 0x03U;
inline constexpr uint8_t usbfs_uep_tog           = 1U << 2;  ///< 1: DATA1
inline constexpr uint8_t usbfs_uep_auto_tog      = 1U << 3;

/// Where endpoint n's mode nibble lives: which of the four mode bytes and
/// which half of it. 1 and 4 share the first byte (1 in the high half), 2
/// and 3 the second (3 high), 5 and 6 the third (6 high), 7 has the
/// fourth to itself. `reg` 0xFF for a number with no nibble (0, and 8 up).
struct UsbfsModSlot {
    uint8_t reg;
    uint8_t shift;
};

constexpr UsbfsModSlot usbfs_mod_slot(uint8_t n) {
    switch (n) {
        case 1: return {0, 4};
        case 4: return {0, 0};
        case 2: return {1, 0};
        case 3: return {1, 4};
        case 5: return {2, 0};
        case 6: return {2, 4};
        case 7: return {3, 0};
        default: return {0xFF, 0};
    }
}

/// Endpoint zero's one buffer, shared by both directions (23.2.2), and a
/// number's slot: two 64-byte halves (the file header). 64 also satisfies
/// 23.2.2.6's note that a receive buffer be at least min(the largest packet
/// + 2, 64) bytes long.
inline constexpr uint16_t usbfs_ep0_bytes = 64;
inline constexpr uint16_t usbfs_half_bytes = 64;
inline constexpr uint16_t usbfs_slot_bytes = 2u * usbfs_half_bytes;
/// The pool for endpoints 1..`numbers`.
constexpr uint16_t usbfs_pool_bytes(uint8_t numbers) {
    return static_cast<uint16_t>(usbfs_ep0_bytes + usbfs_slot_bytes * numbers);
}
/// Where number n's slot begins in the pool.
constexpr uint16_t usbfs_slot(uint8_t n) { return static_cast<uint16_t>(usbfs_ep0_bytes + usbfs_slot_bytes * (n - 1u)); }
/// What a buffer register can reach, read the way the vendor reads it: an
/// offset into SRAM. R32_UEPn_DMA is written with the whole address and
/// reads back its low bits alone (0x5E0 for a buffer at 0x2000_05E0,
/// measured on the CH32V303VC), which is also how WCH's copy path reads it,
/// so a buffer must lie in the first 64 KB of SRAM; this driver never reads
/// the register back.
inline constexpr uint32_t usbfs_dma_reach_bytes = 64UL * 1024UL;

/// THE BUS FLOOR (the file header): the lowest HCLK this block was measured
/// carrying both an enumeration and a whole pour at - 12 MHz on the
/// CH32V303VC; at 6 MHz it enumerated and lost bytes of a pour, at 1.5 MHz
/// it did neither.
inline constexpr uint32_t usbfs_min_hclk_hz = 12'000'000UL;

/// The longest transaction full speed carries, 733 bit times with its worst
/// bit stuffing, 61.2 us at the slowest rate full speed allows (USB 2.0
/// 7.1.11, 7.1.18), used as 62 us: what deconfigure_endpoints() waits at
/// most for the engine to fall idle.
inline constexpr uint32_t usbfs_transaction_max_us = 62u;

/// THE LOOK'S MARGIN: the least time from the end of a data packet's SYNC
/// to its first data byte complete in the block - its PID and the byte,
/// 16 bit times, 1330 ns at the fastest rate full speed allows (USB 2.0
/// 7.1.11, 8.3, 8.4.4). The weakest reading of 23.2.1.5 ("0: busy, USB
/// transfer in progress"): SIE_FREE reads busy once a data packet's SYNC
/// has been taken - from its token on, as the sentence reads, the margin is
/// longer. The look does not rest on it for correctness - a setup packet
/// torn by the stores is refused by its CRC (service_setup()) - but for how
/// often a request is so refused: the floor keeps the look's stores ahead
/// of a setup packet's bytes under that reading.
inline constexpr uint32_t usbfs_first_byte_ns = 1'330u;
static_assert(16ull * 1'000'000'000ull / 12'030'000ull == usbfs_first_byte_ns);

/// A path through finish_control() as test_vx03_usbfs's release listing on
/// the ch32v303vc-release preset counts it (docs/ch32vx03/usbfs.md,
/// "Endpoint zero's shared buffer"): instructions, taken branches, and
/// accesses to the block.
struct UsbfsPath {
    uint16_t instructions;
    uint16_t taken_branches;
    uint16_t accesses;
};
/// From the look's read of R8_USB_INT_FG to the store of the packet's
/// third word, both included, the longer of its two ways - through
/// R8_USB_INT_ST's read when a transfer of another endpoint stands: 15
/// instructions, 1 taken branch and 2 accesses as the listing counts it
/// (the idle way: 13, 2 and 1) - with four instructions more: what a
/// recompile of the same source can add on this path, the two loads of a
/// byte register each zero-extended by a pair of shifts where WCH's gcc
/// does not prove the load already clears the high bits (it emits such
/// pairs elsewhere in the same image). 48 cycles in the model below:
/// 1298 ns at 37 MHz, 1334 at 36 - the floor is 37 MHz.
inline constexpr UsbfsPath usbfs_look_path{19u, 1u, 2u};
/// The same cost model as the device controller's (ch32vx03/usb.hpp's
/// usbd_path_cycles(), two HCLK cycles an instruction, two more a taken
/// branch), with an access to the block counted at four: it hangs on the
/// HB bus itself, not behind a bridge (figure 1-6, the system
/// architecture).
constexpr uint32_t usbfs_path_ns(UsbfsPath p, uint32_t hclk_hz) {
    const uint32_t cycles = 2u * p.instructions + 2u * p.taken_branches + 4u * p.accesses;
    return static_cast<uint32_t>((uint64_t{cycles} * 1'000'000'000ull + hclk_hz - 1u) / hclk_hz);
}
/// The least whole MHz from which the look's path is inside its margin,
/// every rate above it too.
constexpr uint32_t usbfs_look_floor_hz() {
    uint32_t floor = 144'000'000u;
    for (uint32_t mhz = 144u; mhz >= 1u && usbfs_path_ns(usbfs_look_path, mhz * 1'000'000u) < usbfs_first_byte_ns;
         --mhz) {
        floor = mhz * 1'000'000u;
    }
    return floor;
}
/// THE CLOCK FLOOR init() holds a clock to: the bus's measured floor and
/// the look's.
inline constexpr uint32_t usbfs_hclk_floor_hz =
    usbfs_look_floor_hz() > usbfs_min_hclk_hz ? usbfs_look_floor_hz() : usbfs_min_hclk_hz;

/// The verdict of usbfs_fit() on a configuration descriptor.
enum class UsbfsFit : uint8_t {
    ok,
    endpoint_zero,   ///< an endpoint descriptor names endpoint 0
    number,          ///< a number past the pool's `numbers` (or past 7, which 23.2.2 maps onto 1..7)
    isochronous,     ///< an isochronous endpoint (not built)
    control,         ///< a control endpoint other than zero
    packet,          ///< a maximum packet of 0 or past 64
    twice,           ///< one direction of a number declared twice
    split,           ///< a number's IN and OUT in two interfaces: the OUT's class would count two receptions
    malformed,       ///< a descriptor whose length runs past the end
};

/// Walk the configuration's endpoint descriptors and say whether the block,
/// with a pool for endpoints 1..`numbers`, can carry them: every number in
/// 1..numbers, bulk or interrupt, packets of 64 bytes at most, a number's
/// two directions in one interface - one class's, whose count of receptions
/// on that number is out_slots_shared (a second class's IN on a number whose
/// OUT another class arms for two would park a credit at NAK). Each number
/// has its slot, so no claim runs the pool out.
constexpr UsbfsFit usbfs_fit(std::span<const uint8_t> config, uint8_t numbers) {
    const size_t N = config.size();
    uint8_t seen[16]{};
    uint8_t owner[16][2]{};   // the interface that declared each direction
    uint8_t interface = 0;
    size_t at = 0;
    while (at < N) {
        const uint8_t len = config[at];
        if (len < 2u || at + len > N) {
            return UsbfsFit::malformed;
        }
        if (config[at + 1] == UsbDescriptorType::interface && len >= 3u) {
            interface = config[at + 2];
        }
        if (config[at + 1] == UsbDescriptorType::endpoint && len >= 7u) {
            const uint8_t address = config[at + 2];
            const uint8_t n = static_cast<uint8_t>(address & 0x0Fu);
            const uint8_t type = static_cast<uint8_t>(config[at + 3] & 0x03u);
            const uint16_t max = static_cast<uint16_t>(config[at + 4] | (config[at + 5] << 8));
            const uint8_t dir = (address & 0x80u) != 0u ? 2u : 1u;
            if (n == 0u) {
                return UsbfsFit::endpoint_zero;
            }
            if (n > numbers || n > 7u) {
                return UsbfsFit::number;
            }
            if (type == static_cast<uint8_t>(UsbEndpointType::isochronous)) {
                return UsbfsFit::isochronous;
            }
            if (type == static_cast<uint8_t>(UsbEndpointType::control)) {
                return UsbfsFit::control;
            }
            if (max == 0u || max > usbfs_half_bytes) {
                return UsbfsFit::packet;
            }
            if ((seen[n] & dir) != 0u) {
                return UsbfsFit::twice;
            }
            const uint8_t other = dir == 1u ? 2u : 1u;
            if ((seen[n] & other) != 0u && owner[n][other - 1u] != interface) {
                return UsbfsFit::split;
            }
            seen[n] = static_cast<uint8_t>(seen[n] | dir);
            owner[n][dir - 1u] = interface;
        }
        at += len;
    }
    return UsbfsFit::ok;
}

/// The block's counters (Tally: 16 bits, one writer, the vector, wrapping,
/// never cleared): `errors` an IN or OUT completion on a number nothing has
/// claimed; `overruns` the FIFO overflow flag (RB_UIF_FIFO_OV); `toggle_errors`
/// OUT packets dropped because their PID was not the one expected (a repeat
/// the host sent because it missed the acknowledgement: the silicon
/// acknowledges it, the driver drops it); `holds` endpoint zero packets
/// held for an idle engine; `torn` setup packets refused by a STALL
/// because their bytes did not match their CRC after a hand-over stored
/// over them (service_setup()); and `longest_hold`, not a counter, the
/// most vector entries one hold waited (one while the start-of-frame
/// interrupt wakes it, the file header).
struct UsbfsTallies {
    Tally errors, overruns, toggle_errors, holds, torn;
    uint16_t longest_hold;
};

/**
 * The host/device controller in device mode (the file header). `numbers`
 * is the highest endpoint number the program's configuration uses, 1 to 7:
 * the pool is endpoint zero's 64 bytes and a 128-byte slot per number.
 */
template <uint8_t numbers = 7>
struct Usbfs {
    static_assert(numbers >= 1u && numbers <= 7u,
                  "brio Usbfs: endpoints 1..7 (zero is the control endpoint's, and 23.2.2 maps 8..15 onto the "
                  "registers of 1..7, which this driver does not)");
    static_assert(device::sram_bytes <= usbfs_dma_reach_bytes,
                  "brio Usbfs: the vendor reads a buffer register back as a 16-bit offset into SRAM, so the pool "
                  "must lie in its first 64 KB - which a part linking more SRAM than that could not promise without "
                  "measuring the register first");

    Usbfs() = delete;

    static constexpr uint16_t pool_bytes = usbfs_pool_bytes(numbers);
    static constexpr uint16_t max_packet = usb_full_speed_packet;
    /// Two receptions armed on an OUT with its number to itself, the second
    /// granted at the completion; one on a number that carries an IN too
    /// (the file header); one packet to send at a time; the address written
    /// after its status stage; 100 ms of pull-up down between two attaches;
    /// no sleep of any depth, attached or suspended.
    static constexpr uint8_t out_slots = 2;
    static constexpr uint8_t out_slots_shared = 1;
    static constexpr uint8_t in_slots = 1;
    static constexpr bool address_before_status = false;
    static constexpr uint16_t min_detach_ms = 100;
    static constexpr SleepDepth attached_ceiling = SleepDepth::none;
    static constexpr SleepDepth suspended_ceiling = SleepDepth::none;
    static constexpr Irq irq_line = Irq::usbfs;
    /// The EXTI line this controller's wake-up event arrives on, and its
    /// vector (the file header): 18 and 58 on the CH32V303's class,
    /// table 9-3's 20 and 60 on the CH32V203's.
    static constexpr bool wakes_on_line18 = device::device_class == DeviceClass::v30x_d8;
    static constexpr uint8_t wakeup_line = wakes_on_line18 ? Exti::line_usbd_wakeup : Exti::line_usbfs_wakeup;
    static constexpr Irq wakeup_irq = wakes_on_line18 ? Irq::usb_wakeup : Irq::usbfs_wakeup;

    static UsbfsRegs& regs() { return *usbfs(); }

    /// Whether a configuration descriptor's endpoints fit the block and
    /// this pool (usbfs_fit()). A compile-time verdict UsbControlPlane
    /// asserts.
    static constexpr bool fits(std::span<const uint8_t> configuration) {
        return usbfs_fit(configuration, numbers) == UsbfsFit::ok;
    }

    // ---- the dispatch's verbs ---------------------------------------------
    /**
     * Bring the block up: the pads left floating inputs (their reset state,
     * so no GPIO configuration a program left behind stands between the
     * transceiver and the wire; the block needs no port clock, measured),
     * the HB gate, the protocol engine held in reset with the FIFO and the
     * flags cleared - R8_USB_CTRL's reset value, the pull-up down, the
     * instant stamped unless the line was vouched for - for at least ten
     * microseconds (the vendor's figure; the chapter gives none), then
     * released; every endpoint parked at NAK, endpoint zero laid out over
     * its buffer, the interrupts of a device, the automatic pause, the DMA
     * and the transceiver on, and last the line at the PFIC. The device
     * function and its pull-up stay off: the device raises them when it is
     * ready to answer.
     *
     * The device's dispatch calls it, the line disabled. The clock is
     * checked where it can be (the file header): at compile time under a
     * static Clock, at run time - false, nothing touched - under a dynamic
     * one. Always true under a static Clock.
     */
    template <Platform P, typename C>
    static bool init(C) {
        static_assert(device::has_usbfs, "brio Usbfs: this part has no USB host/device controller (parts/<part>.hpp)");
        static_assert(!device::has_usbfs || (pad_bonded(Pad{device::usbfs_dm_port, device::usbfs_dm_pin}) &&
                                             pad_bonded(Pad{device::usbfs_dp_port, device::usbfs_dp_pin})),
                      "brio Usbfs: a part with this controller brings out its two pads (parts/<part>.hpp)");
        uint32_t hz = 0;
        if constexpr (C::is_static) {
            static_assert(C::usb_hz == usb_required_hz,
                          "brio Usbfs: this controller must be fed 48 MHz, and only a PLL rate of 48, 96 or 144 MHz "
                          "divides to it (clock.hpp's USBPRE)");
            static_assert(C::hz >= usbfs_min_hclk_hz,
                          "brio Usbfs: HCLK below the bus floor this block was measured at (usbfs_min_hclk_hz: 12 MHz "
                          "carried an enumeration and a whole pour, 6 MHz lost bytes of the pour, 1.5 MHz carried "
                          "neither)");
            static_assert(C::hz >= usbfs_look_floor_hz(),
                          "brio Usbfs: at this HCLK endpoint zero's look is slower than a setup packet's first byte "
                          "(usbfs_look_path, usbfs_first_byte_ns, usbfs_hclk_floor_hz)");
            hz = C::hz;
        } else {
            if (C::usb_hz() != usb_required_hz || C::hz() < usbfs_hclk_floor_hz) {
                return false;
            }
            hz = C::hz();
        }
        Pfic::disable(irq_line);
        rate_ = delay_rate(hz);
        uncount();
        float_pad<device::usbfs_dm_port>(device::usbfs_dm_pin);
        float_pad<device::usbfs_dp_port>(device::usbfs_dp_pin);
        Rcc::enable(Bus::hb, rcc_hb_usbfs);

        regs().CTRL = static_cast<uint8_t>(usbfs_uc_reset_sie | usbfs_uc_clr_all);   // the pull-up down
        stamp_drop_unless_safe<P>();
        attached_.store(0u);
        settle(10);
        regs().CTRL = 0;
        regs().INT_FG = usbfs_uif_all;
        regs().UDEV_CTRL = usbfs_ud_pd_dis;
        regs().DEV_AD = 0;

        // The vector's words, the line disabled (the one hand-over).
        release_numbers();
        lay_out_control();
        held_ = false;
        waiting_ = false;
        stored_ = false;
        crc_known_ = false;
        write_interrupts();
        regs().CTRL = static_cast<uint8_t>(usbfs_uc_int_busy | usbfs_uc_dma_en);
        regs().UDEV_CTRL = static_cast<uint8_t>(usbfs_ud_pd_dis | usbfs_ud_port_en);
        Pfic::enable(irq_line);
        return true;
    }

    /// Give the block back: the line disabled first, the device function
    /// and its pull-up off (the instant stamped unless it was down, the
    /// bus-master count given back), the transceiver off, the engine held
    /// in reset - the register's reset value - and the HB gate shut. The
    /// device's dispatch, for a block init() brought up. The wake-up line,
    /// a suite's, is left as it is.
    template <Platform P>
    static void release() {
        static_assert(device::has_usbfs, "brio Usbfs: this part has no USB host/device controller (init())");
        Pfic::disable(irq_line);
        regs().CTRL = static_cast<uint8_t>(regs().CTRL & ~usbfs_uc_sys_ctrl_mask);
        stamp_drop_unless_safe<P>();
        attached_.store(0u);
        uncount();
        regs().INT_EN = 0;
        regs().UDEV_CTRL = usbfs_ud_pd_dis;
        regs().CTRL = static_cast<uint8_t>(usbfs_uc_reset_sie | usbfs_uc_clr_all);
        Rcc::disable(Bus::hb, rcc_hb_usbfs);
    }

    /// The line taken down at once, from whatever state the boot found the
    /// block in: the line disabled at the PFIC, the HB gate opened,
    /// R8_USB_CTRL and R8_UDEV_CTRL written their reset values (the device
    /// function and the pull-up off, the engine in reset, the transceiver
    /// off), the gate closed again, the instant stamped. The device's
    /// init(), main context, before the kernel dispatches. Nothing waits;
    /// always true.
    template <Platform P, typename C>
    static bool line_down(C) {
        static_assert(device::has_usbfs, "brio Usbfs: this part has no USB host/device controller (init())");
        Pfic::disable(irq_line);
        Rcc::enable(Bus::hb, rcc_hb_usbfs);
        regs().CTRL = static_cast<uint8_t>(usbfs_uc_reset_sie | usbfs_uc_clr_all);
        regs().UDEV_CTRL = usbfs_ud_pd_dis;
        Rcc::disable(Bus::hb, rcc_hb_usbfs);
        attached_.store(0u);
        stamp_drop<P>();
        return true;
    }

    /// The device function and the internal pull-up on D+, one field here
    /// (table 23-2), written and nothing else of R8_USB_CTRL; the instant
    /// stamped; the bus-master count taken at the rise and given back at
    /// the drop. The device's dispatch, inside a LineGuard.
    template <Platform P>
    static void connect(bool on) {
        static_assert(device::has_usbfs, "brio Usbfs: this part has no USB host/device controller (init())");
        const uint8_t ctrl = static_cast<uint8_t>(regs().CTRL & ~usbfs_uc_sys_ctrl_mask);
        if (on) {
            (void)cold_line();   // read before it ends: the first call's reading is the boot's
            regs().CTRL = static_cast<uint8_t>(ctrl | usbfs_uc_dev_pu_en);
            attached_.store(1u);
            raised_at_.store(P::now());
            line_safe_ = false;
            boot_line_ = BootLine::raised;
            if (!counted_) {
                counted_ = true;
                BusActivity::entered();
            }
        } else {
            regs().CTRL = ctrl;
            attached_.store(0u);
            stamp_drop<P>();
            uncount();
        }
    }

    static uint32_t dropped_at() { return dropped_at_.load(); }
    static uint32_t raised_at() { return raised_at_.load(); }

    /// The scope inside which the vector cannot run, and at whose end a
    /// vector left pending runs before the next instruction: every interrupt
    /// masked (qingke/pfic.hpp's ExactInterruptGuard says why not the
    /// line's own disable).
    using LineGuard = ExactInterruptGuard;

    /// The vector raised in software: the PFIC's pending-set register, one
    /// store (posted: the vector runs up to three instructions later, which
    /// nothing of the contract waits for). Any main context.
    static void pend() { Pfic::set_pending(irq_line); }

    /// The vector's own line off, from inside it (a fault; no verb here can
    /// run out, so the report never carries one).
    static void quiet() { Pfic::disable(irq_line); }

    static BootCause boot_cause() { return Reset::boot_cause(); }

    /// The cold line (the file header): true while the pull-up has not risen
    /// since a cold boot that found the block's HB gate closed. Read at the
    /// first call, ended by connect(true). Main context.
    static bool cold_line() {
        if (boot_line_ == BootLine::unread) {
            boot_line_ = cold(Reset::boot_cause()) && !Rcc::enabled(Bus::hb, rcc_hb_usbfs) ? BootLine::cold
                                                                                           : BootLine::raised;
        }
        return boot_line_ == BootLine::cold;
    }

    // ---- the vector's verbs ------------------------------------------------
    /// Nothing to withdraw: the service of a setup packet withdrew both of
    /// endpoint zero's responses under the automatic pause (the file
    /// header), and a bus reset's lays endpoint zero out again.
    static void withdraw_control() { end_hold(); }
    static bool withdraw_if_overtaken() { return false; }

    /// Both directions of endpoint zero stalled: `overtaken` when a setup
    /// packet stands unserved before the stores or after them (its service
    /// then withdraws the stall under the pause), `offered` otherwise.
    static UsbSubmit stall_control() {
        end_hold();
        if (setup_standing()) {
            return UsbSubmit::overtaken;
        }
        regs().UEP[0].TX_CTRL = static_cast<uint8_t>((regs().UEP[0].TX_CTRL & usbfs_uep_tog) | usbfs_uep_res_stall);
        regs().UEP[0].RX_CTRL = static_cast<uint8_t>((regs().UEP[0].RX_CTRL & usbfs_uep_tog) | usbfs_uep_res_stall);
        return setup_standing() ? UsbSubmit::overtaken : UsbSubmit::offered;
    }

    /// The device address, the general-purpose bit beside it kept.
    static void set_address(uint8_t address) {
        regs().DEV_AD = static_cast<uint8_t>((regs().DEV_AD & usbfs_uda_gp_bit) | (address & usbfs_uda_addr_mask));
    }

    /**
     * Claim one direction of one endpoint: its mode nibble's enable, its
     * buffer register at the number's slot, its response parked at NAK with
     * DATA0 - armed by submit_in or submit_out and not before.
     *
     * False for endpoint zero, a number past `numbers`, a packet of 0 or
     * past 64, a type other than bulk and interrupt, and a direction
     * already claimed; the device validates every configuration with fits()
     * first, so it never meets one. A number whose other direction is
     * claimed after it becomes a two-way slot (OUT at the first half, IN at
     * the second): refused when its OUT already holds a credit - an IN
     * claimed over a running OUT would move the buffer the reception lands
     * in, and the OUT's class counted the two receptions a number to
     * itself takes - and when its IN stands offered: an OUT claimed over it
     * would move the IN's buffer from the slot's first half to its second,
     * under a packet the host has not taken (fits() refuses the
     * configuration that would ask either, a number's two directions in two
     * interfaces).
     */
    static bool configure_endpoint(uint8_t address, UsbEndpointType type, uint16_t max) {
        const uint8_t n = usb_ep_number(address);
        const bool in = usb_ep_is_in(address);
        if (n == 0u || n > numbers || max == 0u || max > max_packet ||
            (type != UsbEndpointType::bulk && type != UsbEndpointType::interrupt)) {
            return false;
        }
        const uint8_t mine = in ? claim_in : claim_out;
        if ((claims_[n] & mine) != 0u || (in && (claims_[n] & claim_out) != 0u && out_credits_[n] != 0u) ||
            (!in && (claims_[n] & claim_in) != 0u &&
             (regs().UEP[n].TX_CTRL & usbfs_uep_res_mask) != usbfs_uep_res_nak)) {
            return false;
        }
        claims_[n] = static_cast<uint8_t>(claims_[n] | mine);
        half_[n] = 0;
        filled_[n] = 0;
        regs().UEP_DMA[n] = pool_address(usbfs_slot(n));
        write_mode(n);
        if (in) {
            regs().UEP[n].T_LEN = 0;
            regs().UEP[n].TX_CTRL = usbfs_uep_res_nak;
        } else {
            out_credits_[n] = 0;
            out_len_[n] = 0;
            regs().UEP[n].RX_CTRL = usbfs_uep_res_nak;
        }
        return true;
    }

    /**
     * Every endpoint but zero released - responses at NAK, claims and mode
     * nibbles cleared - the device's answer to a bus reset and to a
     * configuration the host takes away or repeats.
     *
     * A TRANSFER IN FLIGHT. One the engine took before the NAK stores ends
     * after them and raises UIF_TRANSFER for a number this release forgot -
     * and, laid out again by the configuration in the same vector entry,
     * the next pass would report it for the fresh endpoint. So when the
     * engine is busy (R8_USB_MIS_ST's SIE_FREE clear, 23.2.1.4) the release
     * waits for it to fall free, at most the longest full-speed transaction
     * (usbfs_transaction_max_us), and then acknowledges a data endpoint's
     * transfer flag standing; a SETUP's is left alone, told by its token
     * (a SETUP's endpoint field is not endpoint zero's: the file header of
     * the old driver's measurement, docs/ch32vx03/usbfs.md). A bus reset
     * ends every transaction: the wait finds the engine free.
     */
    static void deconfigure_endpoints() {
        for (uint8_t n = 1; n <= numbers; ++n) {
            regs().UEP[n].TX_CTRL = usbfs_uep_res_nak;
            regs().UEP[n].RX_CTRL = usbfs_uep_res_nak;
        }
        for (uint8_t us = 0; us < usbfs_transaction_max_us && (regs().MIS_ST & usbfs_ums_sie_free) == 0u; ++us) {
            (void)delay_us(rate_, 1u);
        }
        if ((regs().INT_FG & usbfs_uif_transfer) != 0u) {
            const uint8_t status = regs().INT_ST;
            const uint8_t token = static_cast<uint8_t>(status & usbfs_uis_token_mask);
            if ((token == usbfs_uis_token_in || token == usbfs_uis_token_out) &&
                (status & usbfs_uis_endp_mask) != 0u) {
                regs().INT_FG = usbfs_uif_transfer;
            }
        }
        release_numbers();
    }

    /**
     * The halt of one direction of a data endpoint (the device takes
     * endpoint zero's halt and does not act on it). The silicon never moves
     * a response (the file header), so every store here is exact. The halt
     * keeps what it replaced; the release - the host's
     * CLEAR_FEATURE(ENDPOINT_HALT), halted or not - writes it back with the
     * toggle at DATA0 (USB 2.0 9.4.5): an IN its armed packet, or NAK; an
     * OUT ACK when the class holds a credit, NAK otherwise. A transfer that
     * completed as the halt or its release came and stands unserved is
     * accounted for: under a halt, an IN that went leaves NAK to come back;
     * under a release, its service writes DATA0 instead of flipping the
     * toggle the release just reset (the host reset its own with the same
     * request, and the packet that stood was sent before it).
     */
    static void stall(uint8_t address, bool on) {
        const uint8_t n = usb_ep_number(address);
        const bool in = usb_ep_is_in(address);
        if (n == 0u || n > numbers || (claims_[n] & (in ? claim_in : claim_out)) == 0u) {
            return;
        }
        const bool standing = completion_standing(n, in);
        if (in) {
            volatile uint8_t& ctrl = regs().UEP[n].TX_CTRL;
            const uint8_t now = static_cast<uint8_t>(ctrl & usbfs_uep_res_mask);
            if (on) {
                if (now != usbfs_uep_res_stall) {
                    halted_in_[n] = standing ? usbfs_uep_res_nak : now;
                }
                ctrl = static_cast<uint8_t>((ctrl & usbfs_uep_tog) | usbfs_uep_res_stall);
                return;
            }
            ctrl = now == usbfs_uep_res_stall ? halted_in_[n] : now;   // the toggle at DATA0
            halted_in_[n] = usbfs_uep_res_nak;
            if (standing) {
                release_tog_ = static_cast<uint16_t>(release_tog_ | (1u << n));
            }
            return;
        }
        volatile uint8_t& ctrl = regs().UEP[n].RX_CTRL;
        const uint8_t now = static_cast<uint8_t>(ctrl & usbfs_uep_res_mask);
        if (on) {
            ctrl = static_cast<uint8_t>((ctrl & usbfs_uep_tog) | usbfs_uep_res_stall);
            return;
        }
        if (now == usbfs_uep_res_stall) {
            if (out_credits_[n] != 0u) {
                point_out(n);
                ctrl = usbfs_uep_res_ack;
            } else {
                ctrl = usbfs_uep_res_nak;
            }
        } else {
            ctrl = now;
        }
        if (standing) {
            release_tog_ = static_cast<uint16_t>(release_tog_ | (1u << (8u + n)));
        }
    }

    static bool stalled(uint8_t address) {
        const uint8_t n = usb_ep_number(address);
        if (n > numbers) {
            return false;
        }
        const uint8_t ctrl = usb_ep_is_in(address) ? regs().UEP[n].TX_CTRL : regs().UEP[n].RX_CTRL;
        return (ctrl & usbfs_uep_res_mask) == usbfs_uep_res_stall;
    }

    /// One packet copied into the endpoint's buffer, its length written and
    /// the endpoint answering the next IN with it, the PID the register
    /// holds: offered. An empty span is the zero-length packet. On a halted
    /// data endpoint the packet is laid down and the halt left standing,
    /// the release arming it: held. Refused for an endpoint not claimed or
    /// a packet past 64 bytes. On endpoint zero, the hand-over of the file
    /// header (offer_control()): `overtaken` when a setup packet stands
    /// before the packet's first twelve bytes are written or after the
    /// response; `offered` too while the packet is held for the next start
    /// of frame.
    static UsbSubmit submit_in(uint8_t number, std::span<const uint8_t> data) {
        if (number > numbers || data.size() > max_packet ||
            (number != 0u && (claims_[number] & claim_in) == 0u)) {
            return UsbSubmit::refused;
        }
        if (number == 0u) {
            return offer_control(data);
        }
        // The packet copied as memory; the block reads nothing of it until
        // the length and the response below, and a compiler barrier keeps
        // the copy before them.
        copy_in(tx_offset(number), data.data(), static_cast<uint32_t>(data.size()));
        std::atomic_signal_fence(std::memory_order_seq_cst);
        regs().UEP[number].T_LEN = static_cast<uint16_t>(data.size());
        volatile uint8_t& ctrl = regs().UEP[number].TX_CTRL;
        const uint8_t now = ctrl;
        if ((now & usbfs_uep_res_mask) == usbfs_uep_res_stall) {
            halted_in_[number] = usbfs_uep_res_ack;
            return UsbSubmit::held;
        }
        ctrl = static_cast<uint8_t>((now & usbfs_uep_tog) | usbfs_uep_res_ack);
        return UsbSubmit::offered;
    }

    /**
     * One reception armed: a credit, two at most on an OUT with its number
     * to itself and one on a number with an IN too (the file header). The
     * first is granted at once - the buffer register on the free half, the
     * response to ACK; a second finds one granted and is recorded, for the
     * service to grant at the completion. On a halted endpoint the credit
     * is recorded, the release granting it: held. Refused past the
     * number's credits and for an endpoint not claimed. Endpoint zero takes no credit: its response
     * to ACK, `overtaken` when a setup packet stands before or after (its
     * service withdraws it).
     */
    static UsbSubmit submit_out(uint8_t number, uint16_t max) {
        if (number > numbers || max > max_packet || (number != 0u && (claims_[number] & claim_out) == 0u)) {
            return UsbSubmit::refused;
        }
        if (number == 0u) {
            if (setup_standing()) {
                return UsbSubmit::overtaken;
            }
            regs().UEP[0].RX_CTRL = static_cast<uint8_t>((regs().UEP[0].RX_CTRL & usbfs_uep_tog) | usbfs_uep_res_ack);
            return setup_standing() ? UsbSubmit::overtaken : UsbSubmit::offered;
        }
        if (out_credits_[number] >= (claims_[number] == claim_out ? out_slots : out_slots_shared)) {
            return UsbSubmit::refused;
        }
        out_credits_[number] = static_cast<uint8_t>(out_credits_[number] + 1u);
        volatile uint8_t& ctrl = regs().UEP[number].RX_CTRL;
        const uint8_t now = ctrl;
        if ((now & usbfs_uep_res_mask) == usbfs_uep_res_stall) {
            return UsbSubmit::held;
        }
        if ((now & usbfs_uep_res_mask) != usbfs_uep_res_ack) {
            point_out(number);
            ctrl = static_cast<uint8_t>((now & usbfs_uep_tog) | usbfs_uep_res_ack);
        }
        return UsbSubmit::offered;
    }

    /// What the last OUT packet on that endpoint carried: the pool's half
    /// the block wrote it into, with the length the block reported for THAT
    /// transfer, valid until the next take_events() that reports a packet
    /// there; on endpoint zero the driver's copy, taken under the pause.
    static std::span<const uint8_t> out_data(uint8_t number) {
        if (number > numbers) {
            return {};
        }
        if (number == 0u) {
            return {reinterpret_cast<const uint8_t*>(ep0_copy_), out_len_[0]};
        }
        return {const_cast<const uint8_t*>(&pool_[usbfs_slot(number) + usbfs_half_bytes * filled_[number]]),
                out_len_[number]};
    }

    /// Bytes of a received packet copied on: out_data() lies in SRAM, which
    /// memcpy reads at any alignment.
    static void copy_out_data(uint8_t* to, const uint8_t* from, size_t n) { memcpy(to, from, n); }

    static UsbSetup setup() { return setup_; }

    /**
     * What happened since the last call, acknowledged: a bus reset first,
     * then a completed transfer, then suspend or resume, then a FIFO
     * overflow, in a loop of at most 16 turns that masks nothing. A
     * transfer is read (the status, the length, endpoint zero's bytes) and
     * answered (the response, the toggle, the buffer register) BEFORE its
     * flag is cleared, which is what the automatic pause is for. ONE
     * SERVICE PER ENDPOINT AND DIRECTION A CALL: a second transfer on one
     * already served - an OUT re-armed by its service completes again a
     * packet's time later - is left standing with its flag (the pause holds
     * the block meanwhile) and the call ends with `more`, so the device reads
     * the first before the second overwrites what out_data() hands out.
     * With the pull-up down every flag is acknowledged and dropped (the file
     * header). Inlined into the device's pass, its one caller.
     */
    [[gnu::always_inline]] static UsbReport take_events() {
        UsbReport ev{};
        if (attached_.load() == 0u) {
            regs().INT_FG = usbfs_uif_all;
            return ev;
        }
        if (held_) {
            (void)finish_control();   // a packet endpoint zero holds: the look again
        }
        uint32_t added = 0u;    // in_done low, out_done high
        uint32_t served = 0u;   // the same bits, since the last bus reset of this call
        for (uint8_t turn = 0; turn < 16u; ++turn) {
            const uint8_t flags = regs().INT_FG;
            if ((flags & usbfs_uif_bus_rst) != 0u) {
                regs().INT_FG = usbfs_uif_bus_rst;
                on_bus_reset();
                served = 0u;
                ev.raise(UsbEvent::reset);
                continue;
            }
            if ((flags & usbfs_uif_transfer) != 0u) {
                const uint8_t status = regs().INT_ST;
                const uint8_t token = static_cast<uint8_t>(status & usbfs_uis_token_mask);
                if (token == usbfs_uis_token_setup) {
                    if (ev.has(UsbEvent::setup)) {
                        ev.raise(UsbEvent::more);
                        break;
                    }
                    if (service_setup()) {
                        ev.raise(UsbEvent::setup);
                    }
                } else if (token == usbfs_uis_token_in || token == usbfs_uis_token_out) {
                    const uint8_t n = static_cast<uint8_t>(status & usbfs_uis_endp_mask);
                    const uint32_t bit = uint32_t{1} << (n + (token == usbfs_uis_token_out ? 16u : 0u));
                    if ((served & bit) != 0u) {
                        ev.raise(UsbEvent::more);
                        break;
                    }
                    served |= bit;
                    added |= token == usbfs_uis_token_in ? service_in(n) : service_out(n, status);
                } else {
                    frames_.store(frames_.load() + 1u);   // token 01: a frame (count_frames())
                }
                regs().INT_FG = usbfs_uif_transfer;
                continue;
            }
            if ((flags & usbfs_uif_suspend) != 0u) {
                // ONE FLAG FOR TWO EVENTS (23.2.1.5): the bus went idle, or
                // it woke. The state register says which, read after the
                // vendor's ten microseconds.
                regs().INT_FG = usbfs_uif_suspend;
                settle(10);
                ev.raise((regs().MIS_ST & usbfs_ums_suspend) != 0u ? UsbEvent::suspend : UsbEvent::resume);
                continue;
            }
            if ((flags & usbfs_uif_fifo_ov) != 0u) {
                regs().INT_FG = usbfs_uif_fifo_ov;
                overruns_.store(static_cast<uint16_t>(overruns_.load() + 1u));
                continue;
            }
            break;
        }
        ev.in_done = static_cast<uint16_t>(added);
        ev.out_done = static_cast<uint16_t>(added >> 16);
        return ev;
    }

    // ---- the suites' verbs --------------------------------------------------
    /**
     * Arm (or give back) the EXTI line of this controller's wake-up event
     * (`wakeup_line`): a rising edge, the interrupt enabled, the vector
     * opened; the program binds that line's vector to wakeup_isr(). False
     * where the part has no such line. Main context, after init(); waits
     * for nothing.
     */
    static bool arm_wakeup(bool on) {
        if (!on) {
            Pfic::disable(wakeup_irq);
            return Exti::release(wakeup_line);
        }
        (void)Exti::clear(wakeup_line);
        (void)Exti::sense(wakeup_line, ExtiSense::rising);
        const bool ok = Exti::interrupt(wakeup_line, true);
        Pfic::enable(wakeup_irq);
        return ok;
    }
    static bool wakeup_armed() { return Exti::interrupt(wakeup_line); }
    /// The wake-up line's ISR body: its flag read and cleared, and counted.
    [[gnu::always_inline]] static bool wakeup_isr() {
        const uint32_t fired = Exti::isr(Exti::vector_lines(wakeup_irq));
        if (fired != 0u) {
            wakeups_ = wakeups_ + 1u;
        }
        return fired != 0u;
    }
    static uint32_t wakeups() { return wakeups_; }

    /// Count the host's start-of-frame packets: INT_EN bit 7, reserved in
    /// 23.2.1.2 and named the device SOF interrupt in the vendor's header,
    /// reported as a transfer with token 01. Off at init(): a thousand
    /// interrupts a second, each pausing the bus until it is served. The
    /// wish recorded, then INT_EN written whole inside the LineGuard - the
    /// vector writes it too, for a held packet (write_interrupts()). Main
    /// context, the block up.
    static void count_frames(bool on) {
        frames_wanted_.store(on ? 1u : 0u);
        LineGuard line;
        write_interrupts();
    }
    /// Whether endpoint zero holds a packet for an idle engine now.
    static bool holding() { return shared(held_); }
    /// Whether a setup packet has been seen matching the CRC the block
    /// writes after it, which turns service_setup()'s check on.
    static bool crc_known() { return shared(crc_known_); }
    static uint32_t frames() { return frames_.load(); }
    /// The count modulo 2048, the width of a frame number: this block keeps
    /// no frame number of its own.
    static uint16_t frame() { return static_cast<uint16_t>(frames_.load() & 0x07FFu); }

    /// RB_UC_INT_BUSY, the pause every other verb here relies on (the file
    /// header); off only to stage what it prevents. A read-modify-write of
    /// R8_USB_CTRL, which connect() writes too: main context, inside the
    /// controller's LineGuard or with the device detached.
    static void auto_pause(bool on) {
        regs().CTRL = on ? static_cast<uint8_t>(regs().CTRL | usbfs_uc_int_busy)
                         : static_cast<uint8_t>(regs().CTRL & ~usbfs_uc_int_busy);
    }
    static bool auto_pause() { return (regs().CTRL & usbfs_uc_int_busy) != 0u; }

    /// The PID the next OUT packet on n must carry. A program never needs
    /// it - the driver keeps the toggle - and a suite stages the lost
    /// acknowledgement the toggle exists for with it. A read-modify-write
    /// of a register the vector writes, made with every interrupt masked;
    /// false for a number nothing has claimed.
    static bool set_out_toggle(uint8_t n, bool data1) {
        if (n > numbers || (n != 0u && (claims_[n] & claim_out) == 0u)) {
            return false;
        }
        InterruptGuard guard;
        const uint8_t ctrl = regs().UEP[n].RX_CTRL;
        regs().UEP[n].RX_CTRL = static_cast<uint8_t>((ctrl & ~usbfs_uep_tog) | (data1 ? usbfs_uep_tog : 0u));
        return true;
    }

    // ---- readbacks, main context --------------------------------------------
    static uint8_t address() { return static_cast<uint8_t>(regs().DEV_AD & usbfs_uda_addr_mask); }
    /// The field that is the device function and the pull-up at once.
    static bool pulled_up() {
        return Rcc::enabled(Bus::hb, rcc_hb_usbfs) && (regs().CTRL & usbfs_uc_dev_pu_en) != 0u;
    }
    static bool clocked() { return Rcc::enabled(Bus::hb, rcc_hb_usbfs); }
    static bool suspended() { return (regs().MIS_ST & usbfs_ums_suspend) != 0u; }
    static bool sie_free() { return (regs().MIS_ST & usbfs_ums_sie_free) != 0u; }
    /// The levels the block sees on its two pads (RB_UD_DP_PIN, RB_UD_DM_PIN).
    static bool dp_high() { return (regs().UDEV_CTRL & usbfs_ud_dp_pin) != 0u; }
    static bool dm_high() { return (regs().UDEV_CTRL & usbfs_ud_dm_pin) != 0u; }
    /// R8_USB_INT_FG and R8_USB_INT_ST as they stand.
    static uint8_t flags() { return regs().INT_FG; }
    static uint8_t status() { return regs().INT_ST; }
    /// What R8_USB_INT_ST and RX_LEN said at the last SETUP, whole: the
    /// endpoint field is not endpoint zero's and RX_LEN is not eight
    /// (measured, docs/ch32vx03/usbfs.md); the driver reads neither.
    static uint8_t setup_status() { return setup_status_.load(); }
    static uint16_t setup_length() { return setup_length_.load(); }
    /// The bytes accepted on endpoint n since the image started, from the
    /// length the block reported for each packet (RX_LEN is one register
    /// for every endpoint; this is what it said about THIS one).
    static uint32_t received(uint8_t n) { return n <= numbers ? received_[n].load() : 0u; }
    /// The PID each direction will send or expect next.
    static bool in_toggle(uint8_t n) { return n <= numbers && (regs().UEP[n].TX_CTRL & usbfs_uep_tog) != 0u; }
    static bool out_toggle(uint8_t n) { return n <= numbers && (regs().UEP[n].RX_CTRL & usbfs_uep_tog) != 0u; }
    /// The credits a class holds on an OUT endpoint, granted or recorded;
    /// endpoint zero's reception armed (1) or not.
    static uint8_t out_armed(uint8_t number) {
        if (number > numbers) {
            return 0;
        }
        if (number == 0u) {
            return (regs().UEP[0].RX_CTRL & usbfs_uep_res_mask) == usbfs_uep_res_ack ? 1u : 0u;
        }
        return shared(out_credits_[number]);
    }
    /// Whether the OUT has its number to itself: its two halves in use.
    static bool two_halves(uint8_t number) {
        return number >= 1u && number <= numbers && shared(claims_[number]) == claim_out;
    }
    /// The block's four counters, one load each (UsbfsTallies).
    static UsbfsTallies tallies() {
        return UsbfsTallies{Tally{errors_.load()}, Tally{overruns_.load()}, Tally{toggle_errors_.load()},
                            Tally{holds_.load()}, Tally{torn_count_.load()}, longest_hold_.load()};
    }

private:
    static constexpr uint8_t claim_out = 0x1u;
    static constexpr uint8_t claim_in = 0x2u;

    /// A setup packet stands unserved: UIF_TRANSFER with the SETUP token. One
    /// transfer is described at a time and the pause holds the next, so a
    /// flag standing for another endpoint means no setup packet can have
    /// landed (the file header).
    static bool setup_standing() {
        return (regs().INT_FG & usbfs_uif_transfer) != 0u &&
               (regs().INT_ST & usbfs_uis_token_mask) == usbfs_uis_token_setup;
    }

    /**
     * Endpoint zero's IN hand-over (the file header, "the buffer both
     * directions share"). An empty packet writes nothing into the buffer:
     * its length and its response, then the last look. A packet with bytes
     * has those past the twelfth copied first - neither a setup packet nor
     * its CRC writes there - and the first twelve held aside in head_ (the
     * CRC's bytes 8 and 9 among them, so the device writes them only where
     * the check in service_setup() can see it), its length written; then
     * finish_control().
     */
    [[gnu::noinline]] static UsbSubmit offer_control(std::span<const uint8_t> data) {
        const size_t length = data.size();
        end_hold();
        regs().UEP[0].T_LEN = static_cast<uint16_t>(length);
        if (length == 0u) {
            volatile uint8_t& ctrl = regs().UEP[0].TX_CTRL;
            ctrl = static_cast<uint8_t>((ctrl & usbfs_uep_tog) | usbfs_uep_res_ack);
            return setup_standing() ? UsbSubmit::overtaken : UsbSubmit::offered;
        }
        if (length > 12u) {
            memcpy(const_cast<uint8_t*>(&pool_[12]), data.data() + 12, length - 12u);
        }
        head_[0] = 0u;
        head_[1] = 0u;
        head_[2] = 0u;
        memcpy(head_, data.data(), length < 12u ? length : 12u);
        held_ = true;
        return finish_control();
    }

    /**
     * The held packet's first twelve bytes and its response, when it is
     * safe to write them over where a setup packet lands. ONE READ of
     * R8_USB_INT_FG (23.2.1.5):
     *  - a SETUP standing: `overtaken`, nothing of it written over;
     *  - a transfer of another endpoint standing - a completion, or the
     *    start-of-frame that woke a held packet: the automatic pause holds
     *    the block, answering every transaction NAK until the flag is
     *    cleared, so no setup packet lands while the words are stored - the
     *    construction a held packet always ends on;
     *  - neither, the engine idle (SIE_FREE): the words are stored at once.
     *    A transaction that begins after the read writes its first data
     *    byte a data packet's SYNC end, PID and byte later at the least
     *    (usbfs_look_floor_hz()); a setup packet the read did not see that
     *    lands over the words anyway is refused by service_setup()'s CRC
     *    check, never parsed;
     *  - neither, the engine busy: the packet stays held and the start-of-
     *    frame interrupt is enabled, so the vector's next entry - the next
     *    frame, a millisecond at the most, or any event of the block before
     *    it - comes here again with a flag standing. Nothing waits; the
     *    main context runs between. Counted: `holds`, and the entries the
     *    longest one waited.
     * Then the response, and the last look: a setup packet standing now is
     * served as any, its service withdrawing the offer under the pause.
     * The vector's, from offer_control() and from take_events().
     */
    static UsbSubmit finish_control() {
        const uint8_t look = regs().INT_FG;
        if ((look & usbfs_uif_transfer) != 0u) {
            if ((regs().INT_ST & usbfs_uis_token_mask) == usbfs_uis_token_setup) {
                end_hold();
                return UsbSubmit::overtaken;
            }
        } else if ((look & usbfs_u_sie_free) == 0u) {
            if (!waiting_) {
                waiting_ = true;
                hold_entries_ = 0;
                holds_.store(static_cast<uint16_t>(holds_.load() + 1u));
                write_interrupts();
            }
            hold_entries_ = static_cast<uint16_t>(hold_entries_ + 1u);
            return UsbSubmit::offered;
        }
        volatile uint32_t* const words = reinterpret_cast<volatile uint32_t*>(&pool_[0]);
        words[0] = head_[0];
        words[1] = head_[1];
        words[2] = head_[2];
        std::atomic_signal_fence(std::memory_order_seq_cst);
        stored_ = true;
        own_89_ = static_cast<uint16_t>(head_[2]);
        end_hold();
        volatile uint8_t& ctrl = regs().UEP[0].TX_CTRL;
        ctrl = static_cast<uint8_t>((ctrl & usbfs_uep_tog) | usbfs_uep_res_ack);
        return setup_standing() ? UsbSubmit::overtaken : UsbSubmit::offered;
    }

    /// A hold's end: the packet no longer held, the longest hold kept, the
    /// start-of-frame interrupt back off unless the suite counts frames.
    static void end_hold() {
        held_ = false;
        if (waiting_) {
            waiting_ = false;
            if (hold_entries_ > longest_hold_.load()) {
                longest_hold_.store(hold_entries_);
            }
            write_interrupts();
        }
    }
    /// R8_USB_INT_EN, written whole by the vector alone once init() has run:
    /// a device's interrupts, and the start-of-frame one (INT_EN bit 7,
    /// reserved in 23.2.1.2, the vendor header's USBFS_UIE_DEV_SOF) while a
    /// packet is held or the suite counts frames.
    static void write_interrupts() {
        const bool sof = waiting_ || frames_wanted_.load() != 0u;
        regs().INT_EN = static_cast<uint8_t>(usbfs_uie_bus_rst | usbfs_uie_transfer | usbfs_uie_suspend |
                                             usbfs_uie_fifo_ov | (sof ? usbfs_uie_dev_sof : 0u));
    }
    /// A completion of number n's direction stands unserved.
    static bool completion_standing(uint8_t n, bool in) {
        if ((regs().INT_FG & usbfs_uif_transfer) == 0u) {
            return false;
        }
        const uint8_t status = regs().INT_ST;
        return (status & usbfs_uis_endp_mask) == n &&
               (status & usbfs_uis_token_mask) == (in ? usbfs_uis_token_in : usbfs_uis_token_out);
    }

    /// An IN packet's copy into the pool at `offset` (a word boundary): the
    /// source read one aligned word a load whatever its alignment - the
    /// QingKe V4 traps a misaligned load (its manual's table 2-1, code 4) -
    /// each word stored whole from a word boundary, otherwise joined from
    /// two consecutive source words by two shifts in registers (a read of an
    /// aligned word that holds one of the packet's bytes at least, so never
    /// past the source's memory); the last one to three bytes a byte a load.
    /// Every loop walks to an end pointer with its test at the bottom.
    static void copy_in(uint16_t offset, const uint8_t* src, uint32_t n) {
        using Word = uint32_t __attribute__((__may_alias__));   // the source's bytes read as words
        volatile uint32_t* to = reinterpret_cast<volatile uint32_t*>(&pool_[offset]);
        const uint32_t words = n / 4u;
        const uintptr_t at = reinterpret_cast<uintptr_t>(src);
        const uint32_t shift = static_cast<uint32_t>(at & 3u) * 8u;
        if (words != 0u) {
            const Word* from =
                static_cast<const Word*>(__builtin_assume_aligned(reinterpret_cast<const void*>(at & ~uintptr_t{3}), 4));
            const Word* const pairs = from + (words & ~1u);
            if (shift == 0u) {
                if (words >= 2u) {   // the turn test on the count, the loop's at its foot
                    do {   // two words a turn
                        const uint32_t a = from[0];
                        const uint32_t b = from[1];
                        to[0] = a;
                        to[1] = b;
                        to += 2;
                        from += 2;
                    } while (from != pairs);
                }
                if ((words & 1u) != 0u) {
                    *to++ = *from;
                }
            } else {
                const uint32_t back = 32u - shift;
                uint32_t cur = *from;
                if (words >= 2u) {   // the turn test on the count, the loop's at its foot
                    do {   // two words a turn, each joined by two shifts
                        const uint32_t b = from[1];
                        const uint32_t c = from[2];
                        to[0] = (cur >> shift) | (b << back);
                        to[1] = (b >> shift) | (c << back);
                        to += 2;
                        from += 2;
                        cur = c;
                    } while (from != pairs);
                }
                if ((words & 1u) != 0u) {
                    *to++ = (cur >> shift) | (from[1] << back);
                }
            }
            src += 4u * words;
        }
        volatile uint8_t* tail = reinterpret_cast<volatile uint8_t*>(to);
        for (uint32_t i = 0; i < (n & 3u); ++i) {
            tail[i] = src[i];
        }
    }
    static uint16_t tx_offset(uint8_t n) {
        if (n == 0u) {
            return 0u;
        }
        return (claims_[n] & claim_out) != 0u ? static_cast<uint16_t>(usbfs_slot(n) + usbfs_half_bytes)
                                              : usbfs_slot(n);
    }
    static uint32_t pool_address(uint16_t offset) {
        return static_cast<uint32_t>(reinterpret_cast<uintptr_t>(&pool_[offset]));
    }
    /// An OUT with its number to itself: the buffer register on the half the
    /// next packet lands in. A two-way number keeps its register.
    static void point_out(uint8_t n) {
        if (claims_[n] == claim_out) {
            regs().UEP_DMA[n] = pool_address(static_cast<uint16_t>(usbfs_slot(n) + usbfs_half_bytes * half_[n]));
        }
    }

    /// Number n's nibble from its claims, its neighbour's left as it is.
    static void write_mode(uint8_t n) {
        const UsbfsModSlot slot = usbfs_mod_slot(n);
        if (slot.reg == 0xFFu) {
            return;
        }
        const uint8_t nibble = static_cast<uint8_t>(((claims_[n] & claim_out) != 0u ? usbfs_mod_rx_en : 0u) |
                                                    ((claims_[n] & claim_in) != 0u ? usbfs_mod_tx_en : 0u));
        const uint8_t keep = static_cast<uint8_t>(~(0xFu << slot.shift));
        regs().UEP_MOD[slot.reg] = static_cast<uint8_t>((regs().UEP_MOD[slot.reg] & keep) | (nibble << slot.shift));
    }

    /// Every number 1..7 answered NAK both ways and forgotten, the mode
    /// nibbles cleared.
    static void release_numbers() {
        for (uint8_t n = 1; n < 8u; ++n) {
            regs().UEP[n].TX_CTRL = usbfs_uep_res_nak;
            regs().UEP[n].RX_CTRL = usbfs_uep_res_nak;
            regs().UEP[n].T_LEN = 0;
        }
        for (uint8_t r = 0; r < 4u; ++r) {
            regs().UEP_MOD[r] = 0;
        }
        for (uint8_t n = 0; n <= numbers; ++n) {
            claims_[n] = 0;
            out_credits_[n] = 0;
            out_len_[n] = 0;
            half_[n] = 0;
            filled_[n] = 0;
            halted_in_[n] = usbfs_uep_res_nak;
        }
        release_tog_ = 0;
    }

    /// Endpoint zero over its buffer: nothing to send, ready for a SETUP.
    static void lay_out_control() {
        regs().UEP_DMA[0] = pool_address(0);
        regs().UEP[0].T_LEN = 0;
        regs().UEP[0].TX_CTRL = usbfs_uep_res_nak;
        regs().UEP[0].RX_CTRL = usbfs_uep_res_ack;
        out_len_[0] = 0;
    }

    /// A pad left a floating input with its port's clock open - through the
    /// port the part table names, spelled so that a part with no such pad (a
    /// port of 0) forms no Port at all.
    template <char port>
    static void float_pad(uint8_t pin) {
        constexpr uint32_t floating = pin_nibble(PinMode::input, PinDrive::push_pull, PinSpeed::fast);
        if constexpr (port == 'A') {
            Port<'A'>::configure(pin, floating);
        } else if constexpr (port == 'B') {
            Port<'B'>::configure(pin, floating);
        }
    }

    /// At least `us` microseconds at the HCLK init() was given (rate_). On
    /// the STK when it runs (delay_us(): at least the time asked plus its
    /// polling granularity, qingke/delay.hpp) - the case of the vector's
    /// wait at a suspend flag in every program with a kernel tick; when it
    /// does not, a loop of register reads, each turn three instructions and
    /// so at least three cycles, a third as many turns as HCLK has cycles in
    /// that time: at least `us`, and some four times that by the cost model
    /// (an access to the block four cycles, a taken branch two more). The
    /// two waits this block's own sequence asks for: the engine's reset
    /// (init(), before a timer can be assumed to run) and a suspend flag's
    /// state.
    static void settle(uint32_t us) {
        if (delay_us(rate_, us)) {
            return;
        }
        const uint32_t turns = us * rate_.cycles_per_us / 3u;
        for (uint32_t i = 0; i < turns; ++i) {
            (void)regs().MIS_ST;
        }
    }

    static void uncount() {
        if (counted_) {
            counted_ = false;
            BusActivity::left();
        }
    }

    /// A BUS RESET: the address back to zero, every number released, and
    /// endpoint zero laid out again for the SETUP that follows within
    /// microseconds. Only registers are written: a SETUP that has already
    /// landed in the buffer is not touched, and a transfer flag standing
    /// beside the reset is served on the loop's next turn.
    static void on_bus_reset() {
        end_hold();
        stored_ = false;
        regs().DEV_AD = static_cast<uint8_t>(regs().DEV_AD & usbfs_uda_gp_bit);
        release_numbers();
        lay_out_control();
    }

    /**
     * A SETUP, its flag standing: any held packet dropped, both of endpoint
     * zero's responses to NAK with DATA1 (the withdraw, under the pause) and
     * the eight bytes parsed before anything else lands there. THE CHECK
     * reads bytes 8 and 9 as the CRC16 the eight bytes were sent with - the
     * reading of the two bytes 23.2.2.6's note 1 adds to a receive buffer's
     * length (it gives the length alone), which the bench judges. It turns
     * on only when a setup packet matches its CRC in bytes the driver did
     * not store there itself (`own_89_`, the last value a hand-over wrote at
     * 8 and 9: on a block that keeps no CRC there those bytes stay the
     * driver's own, and a chance match on them turns nothing on). Once on
     * (`crc_known_`), a setup packet after a hand-over wrote
     * the first twelve bytes (`stored_`) whose bytes do not match was torn by
     * those stores, whatever SIE_FREE said: refused by a STALL, counted
     * `torn`, never reported. Until a match is seen nothing is refused - a
     * block that keeps no CRC there turns the check off, and says so in
     * crc_known(). 168 instructions a setup packet checked, counted on
     * the release image (two steps of a sixteen-entry table a byte,
     * util/usb/device.hpp's usb_crc16()) - a setup packet's pass 400
     * instead of 232: a 512-byte table would halve it, flash this driver
     * does not take for a cost paid once a control request.
     * False when refused.
     */
    static bool service_setup() {
        setup_status_.store(regs().INT_ST);
        setup_length_.store(static_cast<uint16_t>(regs().RX_LEN & 0x03FFu));
        end_hold();
        const volatile uint8_t* const crc_at = &pool_[0];
        if (stored_ || !crc_known_) {
            const uint16_t sent = static_cast<uint16_t>(crc_at[8] | (static_cast<uint16_t>(crc_at[9]) << 8));
            if (usb_crc16(crc_at, 8u) == sent) {
                if (sent != own_89_) {
                    crc_known_ = true;   // a CRC the block wrote, not bytes the driver left
                }
            } else if (stored_ && crc_known_) {
                stored_ = false;
                regs().UEP[0].TX_CTRL = static_cast<uint8_t>(usbfs_uep_tog | usbfs_uep_res_stall);
                regs().UEP[0].RX_CTRL = static_cast<uint8_t>(usbfs_uep_tog | usbfs_uep_res_stall);
                torn_count_.store(static_cast<uint16_t>(torn_count_.load() + 1u));
                return false;
            }
        }
        stored_ = false;
        regs().UEP[0].TX_CTRL = static_cast<uint8_t>(usbfs_uep_tog | usbfs_uep_res_nak);
        regs().UEP[0].RX_CTRL = static_cast<uint8_t>(usbfs_uep_tog | usbfs_uep_res_nak);
        const volatile uint8_t* b = &pool_[0];
        setup_ = UsbSetup{b[0], b[1], static_cast<uint16_t>(b[2] | (static_cast<uint16_t>(b[3]) << 8)),
                          static_cast<uint16_t>(b[4] | (static_cast<uint16_t>(b[5]) << 8)),
                          static_cast<uint16_t>(b[6] | (static_cast<uint16_t>(b[7]) << 8))};
        return true;
    }

    /// An IN that went: NAK, and the toggle flipped - or DATA0 after a
    /// release that found it standing; under a halt the STALL stays and the
    /// halt's release will come back to NAK. The completion's bit.
    static uint32_t service_in(uint8_t n) {
        if (n > numbers || (n != 0u && (claims_[n] & claim_in) == 0u)) {
            errors_.store(static_cast<uint16_t>(errors_.load() + 1u));
            return 0u;
        }
        volatile uint8_t& ctrl = regs().UEP[n].TX_CTRL;
        const uint8_t now = ctrl;
        if (n != 0u && (now & usbfs_uep_res_mask) == usbfs_uep_res_stall) {
            halted_in_[n] = usbfs_uep_res_nak;
        } else {
            ctrl = static_cast<uint8_t>(next_tog(now, n) | usbfs_uep_res_nak);
        }
        return uint32_t{1} << n;
    }

    /// An OUT that came. A repeat (TOG_OK clear) is dropped and the endpoint
    /// left as it stands: the silicon acknowledged it, and it landed in the
    /// buffer the next packet takes, never in the one the class holds.
    /// Otherwise: a credit consumed, endpoint zero's bytes copied, the
    /// toggle flipped, and - an OUT with its number to itself holding a
    /// credit beyond this packet - the buffer register moved to the other
    /// half with the response left at ACK; NAK otherwise, or the halt left
    /// standing. The completion's bit.
    static uint32_t service_out(uint8_t n, uint8_t status) {
        if (n > numbers || (n != 0u && (claims_[n] & claim_out) == 0u)) {
            errors_.store(static_cast<uint16_t>(errors_.load() + 1u));
            return 0u;
        }
        if ((status & usbfs_uis_tog_ok) == 0u) {
            toggle_errors_.store(static_cast<uint16_t>(toggle_errors_.load() + 1u));
            return 0u;
        }
        uint16_t length = static_cast<uint16_t>(regs().RX_LEN & 0x03FFu);
        if (length > max_packet) {
            length = max_packet;
        }
        out_len_[n] = static_cast<uint8_t>(length);
        received_[n].store(received_[n].load() + length);
        volatile uint8_t& ctrl = regs().UEP[n].RX_CTRL;
        const uint8_t now = ctrl;
        if (n == 0u) {
            memcpy(ep0_copy_, const_cast<const uint8_t*>(&pool_[0]), length);
            ctrl = static_cast<uint8_t>(next_tog(now, 0) | usbfs_uep_res_nak);
            return uint32_t{1} << 16;
        }
        if (out_credits_[n] != 0u) {
            out_credits_[n] = static_cast<uint8_t>(out_credits_[n] - 1u);
        }
        const bool two = claims_[n] == claim_out;
        filled_[n] = two ? half_[n] : 0u;
        if (two) {
            half_[n] = static_cast<uint8_t>(half_[n] ^ 1u);
        }
        const uint8_t tog = next_tog(now, static_cast<uint8_t>(8u + n));
        if ((now & usbfs_uep_res_mask) == usbfs_uep_res_stall) {
            ctrl = static_cast<uint8_t>(tog | usbfs_uep_res_stall);
        } else if (two && out_credits_[n] != 0u) {
            point_out(n);
            ctrl = static_cast<uint8_t>(tog | usbfs_uep_res_ack);
        } else {
            ctrl = static_cast<uint8_t>(tog | usbfs_uep_res_nak);
        }
        return uint32_t{1} << (16u + n);
    }

    /// The toggle a completed transfer leaves: flipped, or DATA0 when a
    /// halt's release found it standing (release_tog_'s bit `which`: IN n
    /// at n, OUT n at 8 + n).
    static uint8_t next_tog(uint8_t now, uint8_t which) {
        const uint16_t bit = static_cast<uint16_t>(1u << which);
        if ((release_tog_ & bit) != 0u) {
            release_tog_ = static_cast<uint16_t>(release_tog_ & ~bit);
            return 0u;
        }
        return static_cast<uint8_t>((now ^ usbfs_uep_tog) & usbfs_uep_tog);
    }

    template <typename T>
    static T shared(const T& entry) {
        return *static_cast<const volatile T*>(&entry);
    }

    template <Platform P>
    static void stamp_drop() {
        dropped_at_.store(P::now());
        line_safe_ = true;
    }
    template <Platform P>
    static void stamp_drop_unless_safe() {
        if (!line_safe_) {
            stamp_drop<P>();
        }
    }

    alignas(4) static inline volatile uint8_t pool_[pool_bytes]{};
    static inline uint32_t ep0_copy_[usbfs_ep0_bytes / 4u]{};
    // the vector's tables (a configuration, a bus reset; init() with the
    // line disabled), read plain by the vector and through shared() by the
    // readbacks
    static inline uint8_t claims_[numbers + 1u]{};
    static inline uint8_t out_credits_[numbers + 1u]{};
    static inline uint8_t out_len_[numbers + 1u]{};
    static inline uint8_t half_[numbers + 1u]{};
    static inline uint8_t filled_[numbers + 1u]{};
    static_assert(usbfs_uep_res_nak == 2u);
    static inline uint8_t halted_in_[numbers + 1u]{};
    static inline uint16_t release_tog_ = 0;
    static inline bool held_ = false;      // endpoint zero holds a packet (finish_control())
    static inline bool waiting_ = false;   // held for an idle engine, the start of frame enabled
    static inline bool stored_ = false;    // a hand-over wrote the first twelve bytes since the last setup
    static inline bool crc_known_ = false; // a setup packet matched its CRC: the check is on
    static inline uint16_t own_89_ = 0;    // the last bytes 8 and 9 a hand-over stored (the pool starts at zero)
    static inline uint16_t hold_entries_ = 0;
    static inline uint32_t head_[3]{};
    static inline UsbSetup setup_{};
    static inline DelayRate rate_{};
    template <typename T, By by>
    using Word = SharedWord<T, by, 4>;
    // the pull-up's state as the vector reads it: the dispatch's
    static inline Word<uint8_t, By::main> attached_{0};
    // the vector's counters and instruments
    static inline Word<uint16_t, By::isr> errors_{0};
    static inline Word<uint16_t, By::isr> overruns_{0};
    static inline Word<uint16_t, By::isr> toggle_errors_{0};
    static inline Word<uint16_t, By::isr> holds_{0};
    static inline Word<uint16_t, By::isr> longest_hold_{0};
    static inline Word<uint16_t, By::isr> torn_count_{0};
    static inline Word<uint8_t, By::main> frames_wanted_{0};
    static inline Word<uint32_t, By::isr> frames_{0};
    static inline Word<uint8_t, By::isr> setup_status_{0};
    static inline Word<uint16_t, By::isr> setup_length_{0};
    static inline Word<uint32_t, By::isr> received_[numbers + 1u]{};
    static inline volatile uint32_t wakeups_ = 0;
    static inline Word<uint32_t, By::main> dropped_at_{0};
    static inline Word<uint32_t, By::main> raised_at_{0};
    static inline bool line_safe_ = false;
    static inline bool counted_ = false;
    enum class BootLine : uint8_t { unread, cold, raised };
    static inline BootLine boot_line_ = BootLine::unread;
};

/// The claim this driver makes - the device's controller contract - checked
/// on the declarations alone, which compile on every part of the stratum
/// (the verbs that need the block refuse a part without it where used).
static_assert(UsbEndpointController<Usbfs<>>, "brio Usbfs: this driver no longer realizes UsbEndpointController");

} // namespace brio
