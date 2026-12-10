/*
 * usb/cdc_port.hpp
 *
 * CDC ACM (the communications device class's abstract control model,
 * the class a host's serial-port driver binds to with no driver to
 * install) as a byte PORT of the USB device of util/usb/usb_device.hpp:
 * two interfaces (the communications interface with its notification
 * endpoint, the data interface with a bulk pair), the three requests
 * every host driver sends (the line coding both ways, the control line
 * state, a break), and a transport over the bulk pair with the surface
 * of util/stream.hpp's PortSink - write verbs that answer the port's
 * state, received runs that carry their gap, a drain bound that says the
 * host decides - so print, LineReader and a console run over the chip's
 * own connector. docs/design/usb.md ("CDC ACM") is the design.
 *
 * The smallest use is util/usb/usb_device.hpp's: the port named over the
 * family's controller, listed in the device, its edges posted from the
 * controller's vector:
 *
 *     using Port = brio::UsbCdcPort<brio::Usb, P>;   // interface 0, endpoints 1 and 2
 *     constexpr Port port;                            // the tag object print() takes
 *     const brio::PrintOutcome out = brio::print(port, "hello", brio::crlf);   // never waits
 *
 * THE PORT IS CLOSED unless the host has configured it and the bus is
 * not suspended: before the first configuration, after a bus reset or a
 * deconfiguration until the next one, while the bus is suspended, and
 * while the device is detached, attaching or dead. A write on a closed
 * port takes nothing and answers `closed`; on an open port with a full
 * ring it takes what fits and answers `full`. The drain is the host's
 * (drain_bound() answers none), so print() over the port never waits: it
 * writes what fits, drops and counts the rest, stops at once on closed.
 * What was queued when the port closed stays in the transmit ring and
 * leaves when the host configures it again; discard() empties both rings.
 * An open port is not necessarily read: a host configures the port when
 * the cable goes in and its program reads only while it holds the port
 * open, which most hosts signal with DTR (line_state()).
 *
 * Who calls what, and from where:
 *  - the transport is the program's, from main context (a dispatch, the
 *    kernel loop, setup): one producer of the transmit ring (write_byte,
 *    write_bulk, print over them) and one consumer of the receive ring
 *    (read_byte, read_span with consume, or a LineReader), as
 *    util/ring.hpp's rule asks. None of these verbs waits or masks
 *    interrupts, and none calls the controller but pend(): a write that
 *    queued bytes looks, after publishing them, whether a packet is in
 *    flight and pends the vector when none is; a read that freed room for
 *    a reception the class would arm pends it once; each pend follows a
 *    step of the port's epoch, the one word that tells the vector's
 *    serve() the program asked (serve()). tx_state(),
 *    rx_pending() and tx_idle() are looks from any context;
 *  - the control half (control, control_data, control_reset, close) is
 *    the device's dispatch's; the data half (configure, reset, suspend,
 *    the completions, serve, edges) is the controller's vector's, called
 *    by UsbControlPlane alone - but for reset() at a detach, which the
 *    device's dispatch runs with the controller's line disabled and its
 *    block in reset, so a detached port has nothing in flight and nothing
 *    armed;
 *  - poll_tx() runs the device's vector body by hand, with interrupts
 *    masked only: the panic drain (it answers false inside the vector);
 *  - line_state() is one load; line_coding() and tallies() copy with
 *    interrupts masked for the copy.
 *
 * Gaps in the received stream. The run a reader is handed carries
 * `after_gap` when bytes before it were lost, at three things: a session
 * boundary (a bus reset, a deconfiguration, a configuration repeated, a
 * detach - when bytes had come in the session that ended: what the old
 * session left unread is discarded at the reader's next look), a packet the
 * controller reports lost, an overrun (a packet longer than the room it
 * was armed for, which the credit rule makes impossible; counted all the
 * same). The port arms no reception while a gap stands that the reader
 * has not seen, so nothing received after the reader's look is ever
 * discarded by it; the look pends the vector to arm again. rx_skips() is
 * the same gaps as util/stream.hpp's epoch, which LineReader compares.
 *
 * Receive credits that fit the ring: `credits`, a compile-time constant,
 * is min(the controller's out_slots - its out_slots_shared when the bulk
 * pair shares one number - and the receive ring's capacity / 64),
 * and a reception is armed only while a whole packet fits behind those
 * already armed, so USB's own flow control (the host answered NAK) loses
 * no byte. The transmit side hands a packet to submit_in() where it lies
 * in the ring (the controller copies it before returning); the one
 * packet that wraps around the ring's end each time round is gathered
 * into `packet_` first, two copies, since two short packets in its place
 * would end the host's transfer in the middle of the stream.
 *
 * Endpoints and interfaces are template parameters so that two ports can
 * share a device: `interface` is the communications interface (the data
 * interface is the next), `ep_notify` the notification endpoint (IN,
 * declared and never written), `ep_data` the bulk pair (and the bulk IN
 * unless `ep_data_in` names another). The rings are rx_size and tx_size
 * bytes of storage, holding one byte less each (util/ring.hpp).
 */

#pragma once

#include <stdint.h>
#include <string.h>

#include <array>
#include <optional>
#include <span>

#include "kernel/platform.hpp"
#include "kernel/shared.hpp"
#include "util/ring.hpp"
#include "util/stream.hpp"
#include "util/usb/device.hpp"
#include "util/usb/usb_device.hpp"

namespace brio {

/// What SET_LINE_CODING carries: the host's idea of the serial line.
struct UsbLineCoding {
    uint32_t baud = 115200;
    uint8_t stop_bits = 0;   ///< 0 = 1, 1 = 1.5, 2 = 2
    uint8_t parity = 0;      ///< 0 none, 1 odd, 2 even, 3 mark, 4 space
    uint8_t data_bits = 8;
};

/// The class-specific requests of the ACM subclass.
struct UsbCdcRequest {
    static constexpr uint8_t set_line_coding = 0x20;
    static constexpr uint8_t get_line_coding = 0x21;
    static constexpr uint8_t set_control_line_state = 0x22;
    static constexpr uint8_t send_break = 0x23;
};

/// DTR and RTS as the host last set them, read together.
struct UsbLineState {
    bool dtr = false;
    bool rts = false;
};

/// One port's counters, one snapshot (kernel/shared.hpp's Tally: 16 bits,
/// one writer each, wrapping, never cleared): the control line state's
/// and the coding's changes and the breaks (the dispatch), the overruns
/// and the packets the controller lost (the vector), the prints that
/// dropped bytes (main context, through print), the writes and the reads
/// that pended the vector (the program); the byte totals each way are 32
/// bits (the vector).
struct UsbCdcTallies {
    Tally line_state_changes, coding_changes, breaks, overruns, lost, print_drops, write_pends, read_pends;
    uint32_t rx_bytes, tx_bytes;
};

template <UsbEndpointController Controller, Platform P, uint8_t interface = 0, uint8_t ep_notify = 1,
          uint8_t ep_data = 2, uint32_t rx_size = 256, uint32_t tx_size = 256, uint8_t ep_data_in = ep_data>
class UsbCdcPort {
    static_assert(ep_notify != 0u && ep_data != 0u && ep_notify != ep_data && ep_notify < 16u && ep_data < 16u,
                  "brio UsbCdcPort: two endpoint numbers of 1..15, the notification's and the bulk pair's, distinct");
    static_assert(ep_data_in != 0u && ep_data_in < 16u && ep_data_in != ep_notify,
                  "brio UsbCdcPort: the bulk IN's number is 1..15 and not the notification's (both are IN)");
    static_assert(rx_size >= 2u * usb_full_speed_packet && tx_size >= usb_full_speed_packet,
                  "brio UsbCdcPort: rx_size is two packets of storage at least and tx_size one, each ring holding "
                  "a byte less");
    static_assert(tx_size <= 65536u, "brio UsbCdcPort: a write's answer counts in 16 bits (Taken)");

    using RxRing = SkipRing<uint8_t, rx_size, P>;
    using TxRing = Ring<uint8_t, tx_size, P>;

public:
    using Platform = P;

    constexpr UsbCdcPort() = default;   // a tag for print()

    static constexpr uint8_t comm_interface = interface;
    static constexpr uint8_t data_interface = interface + 1;
    static constexpr uint8_t interface_count = 2;
    static constexpr uint16_t packet = usb_full_speed_packet;

    /// The bytes the application glues after usb_configuration_head(): the
    /// communications interface (class 2, subclass 2 ACM, protocol 1, as
    /// every host driver expects) with its four functional descriptors and
    /// the notification endpoint, then the data interface (class 10) with
    /// the bulk pair.
    static constexpr auto descriptors = usb_concat(
        usb_interface_descriptor(comm_interface, 1, 0x02, 0x02, 0x01),
        std::array<uint8_t, 5>{5, UsbDescriptorType::cs_interface, 0x00, 0x10, 0x01},              // header, CDC 1.10
        std::array<uint8_t, 5>{5, UsbDescriptorType::cs_interface, 0x01, 0x00, data_interface},    // call management
        std::array<uint8_t, 4>{4, UsbDescriptorType::cs_interface, 0x02, 0x02},                    // ACM: coding, break
        std::array<uint8_t, 5>{5, UsbDescriptorType::cs_interface, 0x06, comm_interface, data_interface},   // union
        usb_endpoint_descriptor(usb_ep_in(ep_notify), UsbEndpointType::interrupt, 8, 16),
        usb_interface_descriptor(data_interface, 2, 0x0A, 0x00, 0x00),
        usb_endpoint_descriptor(usb_ep_out(ep_data), UsbEndpointType::bulk, packet),
        usb_endpoint_descriptor(usb_ep_in(ep_data_in), UsbEndpointType::bulk, packet));
    static constexpr uint16_t descriptor_bytes = static_cast<uint16_t>(descriptors.size());

    static constexpr uint32_t rx_capacity() { return RxRing::capacity(); }
    static constexpr uint32_t tx_capacity() { return TxRing::capacity(); }

    /// The receptions the controller holds on the bulk OUT: out_slots, or
    /// out_slots_shared when the bulk IN has the same number.
    static constexpr uint8_t out_slots = ep_data_in == ep_data ? Controller::out_slots_shared : Controller::out_slots;
    /// Receptions armed at most (the header): the controller's credits the
    /// receive ring can hold, one at least.
    static constexpr uint8_t credits =
        static_cast<uint8_t>(out_slots < rx_capacity() / packet ? out_slots : rx_capacity() / packet);
    static_assert(credits >= 1u, "brio UsbCdcPort: the receive ring holds one packet at least");

    // ---- the transport (the program's side) ---------------------------------------
    /// One byte: `open` taken, `full` no room, `closed` the port takes
    /// nothing (the header). Main context, the transmit ring's producer;
    /// never waits.
    static PortState write_byte(uint8_t b) {
        check_one_writer<UsbCdcPort>();   // debug builds: a claimed transport's one writer
        if (!open()) {
            return PortState::closed;
        }
        if (!tx_.push(b)) {
            return PortState::full;
        }
        nudge();
        return PortState::open;
    }

    /// A run: as much as the ring has room for, copied with interrupts
    /// open (memcpy from 16 bytes up, a byte loop below:
    /// copy_crossover says how the figure was counted), then one look at
    /// the packet in flight. Main context; never waits; `src` is free when
    /// it returns.
    static Taken write_bulk(std::span<const uint8_t> src) {
        check_one_writer<UsbCdcPort>();
        if (!open()) {
            return Taken{0, PortState::closed};
        }
        uint32_t queued = 0;
        while (queued < src.size()) {
            const std::span<uint8_t> room = tx_.write_span();
            if (room.empty()) {
                break;
            }
            const uint32_t want = static_cast<uint32_t>(src.size()) - queued;
            const uint32_t take = want < room.size() ? want : static_cast<uint32_t>(room.size());
            const uint8_t* from = src.data() + queued;
            uint8_t* to = room.data();
            if (take >= copy_crossover) {
                memcpy(to, from, take);
            } else {
                uint8_t* const end = to + take;
                do {
                    *to++ = *from++;
                } while (to != end);
            }
            tx_.publish(static_cast<typename TxRing::index_t>(take));
            queued += take;
        }
        if (queued != 0u) {
            nudge();
        }
        return Taken{static_cast<uint16_t>(queued), queued == src.size() ? PortState::open : PortState::full};
    }

    /// The bytes write_bulk() would take now: zero when full or closed.
    static uint32_t tx_room() { return open() ? static_cast<uint32_t>(tx_.room()) : 0u; }
    /// The port's state without writing; any context, two loads.
    static PortState tx_state() {
        if (!open()) {
            return PortState::closed;
        }
        return tx_.room() == 0u ? PortState::full : PortState::open;
    }
    /// The host decides the drain: no bound, so print() never waits.
    static constexpr std::optional<uint32_t> drain_bound() { return std::nullopt; }
    /// A print() that dropped bytes: counted once (print.hpp calls it).
    static void note_drop() { bump(print_drops_); }
    /// Nothing queued and no packet in flight. Any context. A session's
    /// end (a bus reset, a detach) drops the packet in flight, so on a
    /// detached port this answers whether bytes wait in the ring for the
    /// next session (the header: they leave when a host configures it).
    static bool tx_idle() { return tx_.empty() && in_flight_.load() == 0u; }
    /// The contiguous part of the transmit room (a packet written now that
    /// finds less than 64 wraps). Main context, the producer.
    static uint32_t tx_contiguous() { return static_cast<uint32_t>(tx_.write_span().size()); }

    /// The oldest received byte, or nothing. Main context, the consumer.
    static std::optional<uint8_t> read_byte() {
        const std::optional<uint8_t> v = rx_.pop();
        looked();
        return v;
    }
    /// The received run in place, with the gap before it (the header).
    /// Main context, the consumer; valid until the next read_byte() or
    /// consume().
    static RxRun read_span() {
        const std::span<const uint8_t> run = rx_.read_span();
        const uint32_t skips = rx_.skips();
        const bool gap = skips != reported_skips_;
        if (gap) {
            reported_skips_ = skips;
            looked();   // the skip made: a reception the gap held back may be armed now
        }
        return RxRun{run, gap};
    }
    /// Release the first `n` bytes of the run (clamped); true: the run was
    /// whole, always here (the ring's producer is the vector, which never
    /// writes over a run held). Main context, the consumer.
    [[nodiscard]] static bool consume(uint32_t n) {
        constexpr uint32_t most = RxRing::capacity();
        rx_.consume(static_cast<typename RxRing::index_t>(n < most ? n : most));
        looked();
        return true;
    }
    /// Bytes waiting, a quiet look that moves nothing. Any context.
    static uint32_t rx_pending() { return static_cast<uint32_t>(rx_.count()); }
    /// The gaps as an epoch (util/stream.hpp's SkippingSource). Main context.
    static uint32_t rx_skips() { return rx_.skips(); }

    /// Both rings emptied, whatever the port's state (the header): the
    /// receive ring by the program, its consumer, the transmit ring by the
    /// vector, its consumer, which this asks for. Main context, the ring's
    /// consumer and producer. Its use is with the device stopped
    /// (docs/design/usb.md, "What a reset may drop"): nothing is then in
    /// flight, and the ask is honoured when the host next configures the
    /// port (configure()). On a running device the packet already handed
    /// to the controller still goes, and so may one packet more, up to 64
    /// bytes from the ring's head: in_done() relaunches from the ring
    /// before serve() honours the discard, so a completion reported in the
    /// pass that honours it - landing between this call and the pass its
    /// pend raises, or anywhere while the vector is held off across it -
    /// takes that packet out first. Nothing past it leaves. Honouring the
    /// discard in in_done() too would cost every bulk IN packet nine
    /// instructions as the compiler builds it (a call into
    /// honour_discard(), two loads of the epochs, a compare: the STM32H5's
    /// and the RP2040's release listings), for a call the contract places
    /// with the device stopped.
    static void discard() {
        rx_.consume(static_cast<typename RxRing::index_t>(RxRing::capacity()));
        discard_.store(static_cast<uint8_t>(discard_.load() + 1u));
        ask();
    }

    /// The panic drain: the device's vector body by hand. Interrupts masked
    /// only; false when it would re-enter the vector a panic interrupted,
    /// or before the device bound it. True when a packet completed.
    static bool poll_tx() { return poll_ != nullptr && poll_(); }

    // ---- readbacks ---------------------------------------------------------------
    /// DTR and RTS from one load of the byte the dispatch writes.
    static UsbLineState line_state() {
        const uint8_t s = line_.load();
        return UsbLineState{(s & 0x01u) != 0u, (s & 0x02u) != 0u};
    }
    /// The host's last SET_LINE_CODING, 115200 8N1 until it sends one,
    /// copied with interrupts masked for the copy.
    static UsbLineCoding line_coding() {
        typename P::CriticalSection cs;
        return coding_;
    }
    static UsbCdcTallies tallies() {
        typename P::CriticalSection cs;
        return UsbCdcTallies{
            .line_state_changes = Tally{line_state_changes_.load()},
            .coding_changes = Tally{coding_changes_.load()},
            .breaks = Tally{breaks_.load()},
            .overruns = Tally{overruns_.load()},
            .lost = Tally{lost_.load()},
            .print_drops = Tally{print_drops_.load()},
            .write_pends = Tally{write_pends_.load()},
            .read_pends = Tally{read_pends_.load()},
            .rx_bytes = rx_bytes_.load(),
            .tx_bytes = tx_bytes_.load(),
        };
    }
    /// Packets in flight and receptions armed, the vector's words. Any context.
    static uint8_t in_flight() { return in_flight_.load(); }
    static uint8_t armed() { return armed_.load(); }

    // ---- the UsbDeviceClass contract: the control half (the dispatch) ----------------
    static bool owns_interface(uint8_t i) { return i == comm_interface || i == data_interface; }
    /// Inline: the vector asks it at every completion it delivers.
    [[gnu::always_inline]] static bool owns_endpoint(uint8_t address) {
        return address == usb_ep_in(ep_notify) || address == usb_ep_in(ep_data_in) || address == usb_ep_out(ep_data);
    }

    static UsbControlAnswer control(const UsbSetup& s) {
        if (s.type() != UsbSetup::type_class) {
            return UsbControlAnswer::stall();
        }
        switch (s.request) {
        case UsbCdcRequest::set_line_coding:
            return UsbControlAnswer::receive(7);
        case UsbCdcRequest::get_line_coding:
            // The dispatch writes coding_ and reads it here; the bytes are
            // lent to the vector until the transfer closes.
            coding_bytes_[0] = static_cast<uint8_t>(coding_.baud);
            coding_bytes_[1] = static_cast<uint8_t>(coding_.baud >> 8);
            coding_bytes_[2] = static_cast<uint8_t>(coding_.baud >> 16);
            coding_bytes_[3] = static_cast<uint8_t>(coding_.baud >> 24);
            coding_bytes_[4] = coding_.stop_bits;
            coding_bytes_[5] = coding_.parity;
            coding_bytes_[6] = coding_.data_bits;
            return UsbControlAnswer::send(std::span<const uint8_t>(coding_bytes_, 7));
        case UsbCdcRequest::set_control_line_state:
            line_.store(static_cast<uint8_t>(s.value & 0x03u));
            bump(line_state_changes_);
            return UsbControlAnswer::ack();
        case UsbCdcRequest::send_break:
            bump(breaks_);
            return UsbControlAnswer::ack();
        default:
            return UsbControlAnswer::stall();
        }
    }

    static UsbControlAnswer control_data(const UsbSetup& s, std::span<const uint8_t> data) {
        if (s.request != UsbCdcRequest::set_line_coding || data.size() < 7u) {
            return UsbControlAnswer::stall();
        }
        UsbLineCoding c;
        c.baud = static_cast<uint32_t>(data[0]) | (static_cast<uint32_t>(data[1]) << 8) |
                 (static_cast<uint32_t>(data[2]) << 16) | (static_cast<uint32_t>(data[3]) << 24);
        c.stop_bits = data[4];
        c.parity = data[5];
        c.data_bits = data[6];
        {
            typename P::CriticalSection cs;   // one coding never read half over the next
            coding_ = c;
        }
        bump(coding_changes_);
        return UsbControlAnswer::ack();
    }

    static void control_reset() { line_.store(0u); }

    /// Every write closed at once: a detach, a fault. The open bits are the
    /// one word two contexts write (the vector opens, this closes), so the
    /// store takes the guard.
    static void close() {
        typename P::CriticalSection cs;
        port_.store(0u, cs);
    }

    template <typename Fn>
    static void bind_poll(Fn fn) {
        poll_ = fn;
    }

    // ---- the data half (the vector) -----------------------------------------------
    static bool configure() {
        if (!Controller::configure_endpoint(usb_ep_in(ep_notify), UsbEndpointType::interrupt, 8) ||
            !Controller::configure_endpoint(usb_ep_out(ep_data), UsbEndpointType::bulk, packet) ||
            !Controller::configure_endpoint(usb_ep_in(ep_data_in), UsbEndpointType::bulk, packet)) {
            return false;
        }
        port_.store(configured_bit);
        in_flight_.store(0u);
        armed_.store(0u);
        last_full_ = false;
        honour_discard();   // a discard asked while closed comes before what it would have sent
        arm_out();
        // What a session boundary left queued leaves from here; with nothing
        // queued, the room has gone from none to the whole ring.
        if (!tx_.empty()) {
            send_packet();
        } else {
            tx_edge_ = true;
        }
        return true;
    }

    /// The data side dropped, its endpoints gone, the port closed, every
    /// word of the data half at rest (nothing in flight, nothing armed, no
    /// zero-length packet owed); a gap when bytes came in the session that
    /// ended (the header). The vector's at a bus reset, a deconfiguration
    /// and a supply's end; the device's dispatch's at a detach and at a
    /// fault's end, with the controller's line disabled and its block in
    /// reset, so the vector cannot run meanwhile (util/usb/usb_device.hpp,
    /// the class contract's hand-over). The edges it raises are told at
    /// the next session's first pass.
    static void reset() {
        port_.store(0u);
        in_flight_.store(0u);
        armed_.store(0u);
        last_full_ = false;
        if (got_since_boundary_) {
            got_since_boundary_ = false;
            rx_.lost();
            rx_edge_ = true;
        }
    }

    /// A suspend closes the port; a resume opens it again and launches
    /// what the ring held meanwhile: the program's writes were refused
    /// while the port was closed, so no ask of the program's is left to
    /// do it (serve()).
    static void suspend(bool on) {
        const uint8_t now = port_.load();
        port_.store(on ? static_cast<uint8_t>(now | suspended_bit) : static_cast<uint8_t>(now & ~suspended_bit));
        if (!on && open() && in_flight_.load() == 0u && !tx_.empty()) {
            send_packet();
        }
    }

    /// An IN packet went: the next one, the zero-length packet that closes
    /// a run of full ones, or the transmit edge.
    static void in_done(uint8_t number) {
        if (number != ep_data_in || in_flight_.load() == 0u) {
            return;   // the notification endpoint, never written; or one the reset in this pass dropped
        }
        in_flight_.store(0u);
        if (!tx_.empty() && (port_.load() & configured_bit) != 0u) {
            send_packet();
            return;
        }
        tx_edge_ = true;
        if (last_full_) {
            last_full_ = false;
            if (Controller::submit_in(ep_data_in, {}) != UsbSubmit::refused) {
                in_flight_.store(1u);
            }
        }
    }

    /// An OUT packet came: into the ring's free run (two copies at the end
    /// of the storage), published once, and the endpoint armed again if a
    /// whole packet fits behind those armed.
    static void out_done(uint8_t number, std::span<const uint8_t> data) {
        if (number != ep_data) {
            return;
        }
        const uint8_t armed = armed_.load();
        if (armed != 0u) {
            armed_.store(static_cast<uint8_t>(armed - 1u));
        }
        const bool was_empty = rx_.empty();
        const uint32_t came = static_cast<uint32_t>(data.size());
        const uint32_t room = static_cast<uint32_t>(rx_.room());
        const uint32_t take = came < room ? came : room;
        if (take != came) {
            bump(overruns_);   // the credit rule keeps a packet's room: cannot happen
            rx_.lost();
            rx_edge_ = true;
        }
        if (take != 0u) {
            const std::span<uint8_t> run = rx_.write_span();
            const uint32_t first = take < run.size() ? take : static_cast<uint32_t>(run.size());
            Controller::copy_out_data(run.data(), data.data(), first);
            if (first != take) {
                Controller::copy_out_data(run.data() + run.size() - rx_size, data.data() + first, take - first);
            }
            rx_.publish(static_cast<typename RxRing::index_t>(take));
            got_since_boundary_ = true;
            if (was_empty) {
                rx_edge_ = true;
            }
        }
        rx_bytes_.store(rx_bytes_.load() + came);
        arm_out();
    }

    /// A packet the controller lost after acknowledging it: a gap.
    static void out_lost(uint8_t number) {
        if (number != ep_data) {
            return;
        }
        const uint8_t armed = armed_.load();
        if (armed != 0u) {
            armed_.store(static_cast<uint8_t>(armed - 1u));
        }
        bump(lost_);
        rx_.lost();
        rx_edge_ = true;
    }

    /// What the program asked for since the last pass: a discard honoured,
    /// a packet launched, receptions armed - only when the program's epoch
    /// (`asked_`) moved since the pass before, so a pass the program did
    /// not ask for pays one load and a compare here. No ask is lost: the
    /// program moves the epoch AFTER publishing what it asks about and
    /// BEFORE pending the vector (ask()), and a pass runs whole between two
    /// of the program's instructions or not at all; a pass that reads the
    /// old epoch is followed by the pass the pend raises, which reads the
    /// new one, and a pass that reads the new epoch finds published
    /// everything the ask was about. The epoch is a 32-bit word because
    /// the comparison cannot tell an epoch from one 2^32 steps later: a
    /// byte would hide the 256th ask the program makes while the vector is
    /// held off (writes of one byte each into a ring of 512, interrupts
    /// masked), and 2^32 asks take minutes with the vector held off all
    /// that time.
    [[gnu::always_inline]] static void serve() {
        const uint32_t asked = asked_.load();
        if (asked != asked_seen_) {
            asked_seen_ = asked;
            serve_asked();
        }
    }

    /// This pass's edges, told once.
    static PortEdges edges() {
        const PortEdges e{rx_edge_, tx_edge_, false};
        rx_edge_ = false;
        tx_edge_ = false;
        return e;
    }

private:
    /// The run from which write_bulk() copies with memcpy and not with its
    /// byte loop: one figure for every family, this class knowing none of
    /// them. Counted, memcpy's copy against the loop's in instructions,
    /// over the sixteen pairs of alignments of the two ends (worst pair /
    /// mean of the sixteen):
    ///
    ///      bytes   Cortex-M33   Cortex-M4F   Cortex-M0+   Hazard3     QingKe V4
    ///         12   -12 / -15    -13 / -16    +17 / +11    +17 / +12   +16 / +11
    ///         16   -26 / -30    -27 / -31    +10 /  -7     +7 /  -4    +6 /  -5
    ///         24   -48 / -51    -49 / -51    -24 / -44    -19 / -32   -20 / -33
    ///         32   -74 / -79    -75 / -80    -58 / -81    -43 / -60   -44 / -61
    ///
    /// 16 is the smallest at which the mean gains everywhere and the worst
    /// pair of alignments loses ten instructions at most; 24 would lose
    /// nowhere and give up the some 30 to 50 the M4 and the M33 gain from 16
    /// on. Instructions and not cycles, the copy made with interrupts open.
    static constexpr uint32_t copy_crossover = 16;
    static constexpr uint8_t configured_bit = 0x01;
    static constexpr uint8_t suspended_bit = 0x02;

    /// Open: configured and not suspended. One load; any context.
    [[gnu::always_inline]] static bool open() { return port_.load() == configured_bit; }

    template <typename W>
    static void bump(W& w) {
        w.store(static_cast<uint16_t>(w.load() + 1u));
    }

    /// The program's ask: its epoch moved, then the vector pended (serve()).
    /// Main context, after the program has published what it asks about.
    [[gnu::always_inline]] static void ask() {
        asked_.store(asked_.load() + 1u);
        Controller::pend();
    }

    /// After publishing: the vector asked when no packet is in flight. The
    /// look follows the publish, so a completion between the two either saw
    /// the bytes and launched them or left nothing in flight to find.
    [[gnu::always_inline]] static void nudge() {
        if (in_flight_.load() < Controller::in_slots) {
            bump(write_pends_);
            ask();
        }
    }

    /// After a read: one comparison decides whether the room freed takes a
    /// reception the vector would arm (a credit free, a packet's room behind
    /// those armed, no gap unseen, the port configured), and only then the
    /// vector is pended.
    [[gnu::always_inline]] static void looked() {
        const uint8_t armed = armed_.load();
        if (armed >= credits) {
            return;
        }
        const uint32_t free = static_cast<uint32_t>(RxRing::capacity() - rx_.count());
        if (free >= static_cast<uint32_t>(packet) * (armed + 1u) && !rx_.gap_pending() &&
            (port_.load() & configured_bit) != 0u) {
            bump(read_pends_);
            ask();
        }
    }

    /// The vector's, serve()'s work once the program asked.
    static void serve_asked() {
        honour_discard();
        if (open() && in_flight_.load() == 0u && !tx_.empty()) {
            send_packet();
        }
        arm_out();
    }

    /// The vector's: receptions armed while a credit is free, a whole
    /// packet fits behind those armed, and no gap stands unseen. The common
    /// case, every credit armed, is one load and a compare in line, the
    /// arming out of line behind it (no frame saved for nothing).
    [[gnu::always_inline]] static void arm_out() {
        if (armed_.load() < credits) {
            arm_more();
        }
    }
    [[gnu::noinline]] static void arm_more() {
        uint8_t armed = armed_.load();
        if ((port_.load() & configured_bit) == 0u) {
            return;
        }
        while (armed < credits && static_cast<uint32_t>(rx_.room()) >= static_cast<uint32_t>(packet) * (armed + 1u) &&
               !rx_.gap_pending()) {
            if (Controller::submit_out(ep_data, packet) == UsbSubmit::refused) {
                break;
            }
            ++armed;
            armed_.store(armed);
        }
    }

    /// The vector's: a discard the program asked for since the last look,
    /// the transmit ring emptied as its consumer.
    static void honour_discard() {
        const uint8_t discard = discard_.load();
        if (discard != discard_seen_) {
            discard_seen_ = discard;
            tx_.consume(static_cast<typename TxRing::index_t>(TxRing::capacity()));
        }
    }

    /// The vector's: one packet out of the ring, where it lies or gathered.
    static void send_packet() {
        const uint32_t queued = static_cast<uint32_t>(tx_.count());
        const uint32_t n = queued < packet ? queued : packet;
        std::span<const uint8_t> run = tx_.read_span();
        if (run.size() >= n) {
            run = run.first(n);
        } else {
            const uint32_t first = static_cast<uint32_t>(run.size());
            memcpy(packet_, run.data(), first);
            memcpy(packet_ + first, run.data() + run.size() - tx_size, n - first);
            run = std::span<const uint8_t>(packet_, n);
        }
        hand_over(run);
    }

    /// The vector's: a packet to the controller, its bytes out of the ring
    /// once the controller has them. In line in its one caller: no frame of
    /// its own on the pass's path.
    [[gnu::always_inline]] static void hand_over(std::span<const uint8_t> bytes) {
        if (Controller::submit_in(ep_data_in, bytes) == UsbSubmit::refused) {
            return;   // a controller's defect: the bytes stay queued
        }
        in_flight_.store(1u);
        last_full_ = bytes.size() == packet;
        tx_bytes_.store(tx_bytes_.load() + static_cast<uint32_t>(bytes.size()));
        tx_.consume(static_cast<typename TxRing::index_t>(bytes.size()));
    }

    // The rings on a word boundary, their slots at the object's head: a
    // full packet's run then starts at a multiple of 64 bytes from a word,
    // and a controller's copy of it - memcpy into or out of the ring, the
    // RP pair's copy into its buffer RAM - goes a word a load. On a
    // halfword boundary (what the indices alone ask) the same run is
    // copied by bytes assembled into words on the Cortex-M0+, three times
    // the instructions a packet (the RP2040's listing).
    alignas(4) static inline RxRing rx_{};
    alignas(4) static inline TxRing tx_{};
    template <typename T, By by>
    using Word = SharedOf<P, T, by>;
    // the open bits: the vector stores bare, the dispatch's close() under the guard
    static inline Word<uint8_t, By::both> port_{0};
    static inline Word<uint8_t, By::isr> in_flight_{0};
    static inline Word<uint8_t, By::isr> armed_{0};
    static inline Word<uint8_t, By::main> line_{0};
    static inline Word<uint8_t, By::main> discard_{0};
    static inline Word<uint32_t, By::main> asked_{0};   // the program's epoch: moved at every ask (serve())
    static inline Word<uint16_t, By::main> line_state_changes_{0};
    static inline Word<uint16_t, By::main> coding_changes_{0};
    static inline Word<uint16_t, By::main> breaks_{0};
    static inline Word<uint16_t, By::main> print_drops_{0};
    static inline Word<uint16_t, By::main> write_pends_{0};
    static inline Word<uint16_t, By::main> read_pends_{0};
    static inline Word<uint16_t, By::isr> overruns_{0};
    static inline Word<uint16_t, By::isr> lost_{0};
    static inline Word<uint32_t, By::isr> rx_bytes_{0};
    static inline Word<uint32_t, By::isr> tx_bytes_{0};
    // the dispatch's, stored and loaded under the guard (line_coding())
    static inline UsbLineCoding coding_{};
    static inline uint8_t coding_bytes_[7]{};   // the dispatch's answer, lent to the vector
    // written once by the device's init(), read by poll_tx() alone
    static inline bool (*poll_)() = nullptr;
    // the consumer's alone
    static inline uint32_t reported_skips_ = 0;
    // the vector's alone
    static inline uint8_t discard_seen_ = 0;
    static inline uint32_t asked_seen_ = 0;
    static inline bool last_full_ = false;
    static inline bool rx_edge_ = false;
    static inline bool tx_edge_ = false;
    static inline bool got_since_boundary_ = false;
    alignas(4) static inline uint8_t packet_[usb_full_speed_packet]{};   // a wrapped packet gathered, copied by words
};

} // namespace brio
