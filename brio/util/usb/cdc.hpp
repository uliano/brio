/*
 * usb/cdc.hpp
 *
 * CDC ACM (the communications device class's abstract control model:
 * the class a host's serial-port driver binds to), the communications
 * class as a serial port: two interfaces (the communications interface
 * with its notification endpoint, the data interface with a bulk pair),
 * the three requests every host driver sends (the line coding both ways,
 * the control line state), and - the point of it - a byte transport
 * over the bulk pair with the same surface as a UART's (`write_byte`,
 * `write_bulk`, `read_byte`, `read_span`/`consume`, `tx_idle`), so a
 * console or a LineReader runs over the chip's own connector with
 * nothing above it changed.
 *
 * The smallest use, a serial port over the STM32H5's own controller
 * (the RP2040's and the RP2350's run util/usb/cdc_port.hpp's port
 * instead): the class over the controller, a LineReader over the class, and the
 * receive edge posted from the controller's vector after the stack has
 * run (usb/device.hpp shows the descriptors and the device around it;
 * a tag object is an empty value that stands for its type in a call,
 * so print(serial, ...) knows where to write):
 *
 *     using Serial = brio::UsbCdcAcm<brio::Usb, P>;   // interface 0, endpoints 1 and 2
 *     constexpr Serial serial;                         // the tag object print() takes
 *     using SerialLines = brio::LineReader<Serial, P, Console, 80>;
 *
 *     extern "C" void USB_DRD_FS_IRQHandler() {
 *         Device::isr();
 *         if (Serial::take_rx_edge()) { brio::post<SerialLines>(brio::RxActivity{}); }
 *     }
 *
 * Who calls what, and from where:
 *  - the contract verbs (owns_*, configure, reset, control,
 *    control_data, in_done, out_done) are UsbDevice's, called inside its
 *    isr(); reset() is also called from main context, by start() before
 *    the pull-up rises and by stop() after it drops. reset() drops the
 *    stack's side of the port - the configured flag, the packets armed,
 *    the control lines - and TOUCHES NEITHER RING: the rings are the
 *    program's, each index written by one party only (util/ring.hpp's
 *    rule), and a clear from the handler would write the program's index
 *    under a write_bulk() or a consume() in progress. So a bus reset, a
 *    deconfiguration, a SET_CONFIGURATION repeated, stop() and start()
 *    lose no byte of either ring: what was queued leaves when the host
 *    configures the port again (configure() hands the first packet over
 *    itself), to whichever program opens the port then, and what was
 *    received stays readable; a program that wants them emptied calls
 *    discard(), main context, with the device stopped. What they lose is
 *    the controller's. To send: the one packet handed over and not known
 *    to be taken, 64 bytes at most (bytes leave the ring once the
 *    controller has them and not before). Received: the packets the host
 *    was told had arrived and the vector had not served yet, one packet
 *    (64 bytes) on the STM32H5 and the CH32s, the oldest one on the
 *    STM32F4, whose later ones
 *    may still come out of its FIFO, a hole in the middle
 *    (docs/design/usb.md, "What a reset may drop"). Nothing counts them;
 *    a host discards what it sent before a reset anyway. take_rx_edge()
 *    and tx_drained(), the receive and the transmit edge, belong in the
 *    controller's vector, after Device::isr();
 *  - the byte transport is the program's, from main context: one
 *    producer of the transmit ring (write_byte, write_bulk, and print
 *    over them, tx_room the room they would find) and one consumer of
 *    the receive ring (read_byte,
 *    read_span/consume, or a LineReader draining it), as util/ring.hpp's
 *    rule asks. None of these verbs waits (a print over them does,
 *    below), and none may be called from an interrupt handler: the handler
 *    is the other side of both rings. Every write_byte or write_bulk that
 *    queued bytes takes the
 *    platform's critical section (interrupts masked) and, when no packet
 *    is in flight, hands the first one to the controller inside it: the
 *    controller's own copy of up to 64 bytes and its few registers ("What
 *    is masked" below; a packet that wraps around the ring's end takes the
 *    section twice, its gather between the two); read_byte and consume
 *    take it whenever fewer receptions stand armed than the controller
 *    takes at once (out_slots()), and inside it arm receptions up to
 *    that number while the ring has a whole packet's room behind each -
 *    possibly none, the section taken all the same. Under a preemptive
 *    kernel the transmit ring's producer verbs take the section too, one
 *    short section a verb (util/ring.hpp, "Under a preemptive kernel"), on
 *    top of these;
 *  - write_byte and write_bulk refuse everything while the host has not
 *    configured the port, so a print over it (util/print.hpp waits until
 *    every byte is taken) waits until the host configures it, in main
 *    context with the other active objects held, and for ever if no
 *    host does. Configured is not opened: a host configures the port when
 *    the cable goes in, and reads it only while a program has it open
 *    (dtr()). Once the ring is full a print waits again, for ever if
 *    nothing ever reads the port, or if the cable is pulled where the
 *    controller cannot tell; the USB handler keeps running meanwhile;
 *  - the readbacks are snapshots of what the handler wrote, from main
 *    context.
 *
 * The two sides. The program's side fills a transmit ring and empties
 * a receive ring; the stack's side, in the controller's ISR body, moves
 * packets: a completed IN hands the next packet of the transmit ring to
 * the controller (a zero-length packet after a full one when the ring ran
 * dry, so the host's reader is not left waiting for a short packet),
 * a completed OUT lands in the receive ring and the endpoint is re-armed
 * only when the ring has a packet's room - the host sees NAKs (the
 * device's "not now", after which the host retries) meanwhile, which is
 * USB's own flow control and costs no byte. `read_byte` and `consume`
 * re-arm the endpoint when they free the room.
 *
 * Runs, not bytes. Between the rings and the controller the class copies
 * nothing a byte at a time (the program's short runs enter the transmit
 * ring through write_bulk()'s byte loop, interrupts open, longer ones
 * through memcpy: copy_crossover). A received packet is copied into the
 * ring's free run and published once, in two copies when the free run
 * stops at the end of the ring's storage and goes on at its start, each
 * by the controller's copy_out_data() (the contract says why not memcpy). A
 * packet to send is handed
 * to the controller where it lies in the ring, because submit_in() copies
 * the bytes into the controller's own storage before it returns (the
 * contract, util/usb/device.hpp, which every controller meets with the
 * CPU: a packet memory, a FIFO or the driver's own buffer), and consumed
 * once the controller has taken it. The packet whose bytes wrap around
 * the end of the storage is the exception: submit_in() takes one span,
 * and two packets in its place would put a short one in the middle of the
 * stream, which ends the host's transfer - so that one is gathered into
 * `packet_` first, in two copies.
 *
 * What is masked. The program's side decides under the platform's guard
 * whether it sends the next packet (nothing in flight, the port
 * configured), and submit_in() runs inside the same guard, its copy
 * included: the contract asks it, since a bus reset or a
 * SET_CONFIGURATION taken between the copy and the arming would give the
 * endpoint's buffer and its registers to somebody else under the verb's
 * hands. The gather of a packet that wraps is the class's own work and
 * runs with interrupts open, behind a claim (`claimed_`) taken under the
 * guard: kick() has the argument.
 *
 * The line coding is received and reported, not obeyed: a virtual
 * port has no baud rate. The program reads what the host set
 * (`line_coding()`, `dtr()`, `rts()`) and does with it what it likes -
 * a bridge to a real UART would apply it, a console ignores it. The
 * notification endpoint is declared because the class demands one and
 * never written: no serial state is signalled.
 *
 * Endpoints and interfaces are template parameters so two ports can
 * share a device: `interface` is the communications interface's
 * number (the data interface is the next), `ep_notify` the
 * notification endpoint's number (IN), `ep_data` the bulk pair's
 * number (OUT, and IN too unless `ep_data_in`, the last parameter, names
 * another). Distinct bulk numbers are for a controller that can give a
 * one-way endpoint something a shared one cannot: the STM32H5's
 * double-buffers a bulk OUT only when its number has no IN twin
 * (stm32h5/usb.hpp). The descriptor bytes the application glues
 * into its configuration are `descriptors`. The rings are rx_size and
 * tx_size bytes of storage (256 each by default) and hold one byte less
 * each (util/ring.hpp: capacity is size - 1). The assertion asks for at
 * least 128 and 64 bytes of storage, so the smallest receive ring holds
 * 127 bytes, one full packet and 63 of a second (a reception is armed
 * only while a whole packet's room is free), and the smallest transmit
 * ring 63, one packet less a byte.
 */

#pragma once

#include <stdint.h>
#include <string.h>

#include <array>
#include <atomic>
#include <span>

#include "kernel/platform.hpp"
#include "util/ring.hpp"
#include "util/stream.hpp"
#include "util/usb/device.hpp"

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

template <UsbController Controller, Platform P, uint8_t interface = 0, uint8_t ep_notify = 1, uint8_t ep_data = 2,
          uint32_t rx_size = 256, uint32_t tx_size = 256, uint8_t ep_data_in = ep_data>
class UsbCdcAcm {
    static_assert(ep_notify != 0u && ep_data != 0u && ep_notify != ep_data && ep_notify < 16u && ep_data < 16u,
                  "brio UsbCdcAcm: two endpoint numbers of 1..15, the notification's and the bulk pair's, distinct");
    static_assert(ep_data_in != 0u && ep_data_in < 16u && ep_data_in != ep_notify,
                  "brio UsbCdcAcm: the bulk IN's number is 1..15 and not the notification's (both are IN)");
    static_assert(rx_size >= 2u * usb_full_speed_packet && tx_size >= usb_full_speed_packet,
                  "brio UsbCdcAcm: rx_size is two packets of storage at least and tx_size one, each ring holding a byte less");

public:
    constexpr UsbCdcAcm() = default;   // a tag for print(), like a Uart

    static constexpr uint8_t comm_interface = interface;
    static constexpr uint8_t data_interface = interface + 1;
    static constexpr uint8_t interface_count = 2;
    static constexpr uint16_t packet = usb_full_speed_packet;

    /// The bytes the application glues after usb_configuration_head():
    /// the communications interface (class 2, subclass 2 ACM, protocol
    /// 1 AT-commands as every host driver expects) with its four
    /// functional descriptors and the notification endpoint, then the
    /// data interface (class 10) with the bulk pair.
    static constexpr auto descriptors = usb_concat(
        usb_interface_descriptor(comm_interface, 1, 0x02, 0x02, 0x01),
        std::array<uint8_t, 5>{5, UsbDescriptorType::cs_interface, 0x00, 0x10, 0x01},          // header, CDC 1.10
        std::array<uint8_t, 5>{5, UsbDescriptorType::cs_interface, 0x01, 0x00, data_interface},   // call management: none, over the data interface
        std::array<uint8_t, 4>{4, UsbDescriptorType::cs_interface, 0x02, 0x02},                // ACM: line coding and state, break
        std::array<uint8_t, 5>{5, UsbDescriptorType::cs_interface, 0x06, comm_interface, data_interface},   // union
        usb_endpoint_descriptor(usb_ep_in(ep_notify), UsbEndpointType::interrupt, 8, 16),
        usb_interface_descriptor(data_interface, 2, 0x0A, 0x00, 0x00),
        usb_endpoint_descriptor(usb_ep_out(ep_data), UsbEndpointType::bulk, packet),
        usb_endpoint_descriptor(usb_ep_in(ep_data_in), UsbEndpointType::bulk, packet));
    static constexpr uint16_t descriptor_bytes = static_cast<uint16_t>(descriptors.size());

    // ---- the UsbClass contract --------------------------------------------------------
    static bool owns_interface(uint8_t i) { return i == comm_interface || i == data_interface; }
    static bool owns_endpoint(uint8_t address) {
        return address == usb_ep_in(ep_notify) || address == usb_ep_in(ep_data_in) || address == usb_ep_out(ep_data);
    }

    static bool configure() {
        if (!Controller::configure_endpoint(usb_ep_in(ep_notify), UsbEndpointType::interrupt, 8) ||
            !Controller::configure_endpoint(usb_ep_out(ep_data), UsbEndpointType::bulk, packet) ||
            !Controller::configure_endpoint(usb_ep_in(ep_data_in), UsbEndpointType::bulk, packet)) {
            return false;
        }
        configured_ = true;
        in_armed_ = false;
        out_armed_ = false;
        outs_armed_ = 0;
        last_full_ = false;
        arm_out();
        // Bytes a reset left queued (behind the packet it took, or pushed
        // in the moment between write_byte's check of configured_ and its
        // push) leave from here: the ISR side owns the transmit ring's
        // consumer index and nothing is in flight. Unless the program's
        // side was interrupted with the next packet claimed (kick()): it
        // hands that packet over itself when it resumes, the port being
        // configured. With nothing queued the room has just gone from none
        // to the whole ring - the transmit edge, as an IN completion that
        // empties it is.
        if (claimed_) {
            // the ring holds the claimed packet: no edge either
        } else if (!m_tx.empty()) {
            send_packet();
        } else {
            tx_drained_ = true;
        }
        return true;
    }

    /// The stack's side dropped, the rings untouched (the file header):
    /// from isr() at a bus reset or a deconfiguration, from start() and
    /// stop() in main context. A claim of the program's side (kick()) is
    /// the program's and stays.
    static void reset() {
        configured_ = false;
        in_armed_ = false;
        out_armed_ = false;
        outs_armed_ = 0;
        last_full_ = false;
        dtr_ = false;
        rts_ = false;
    }

    static UsbControlAnswer control(const UsbSetup& s) {
        if (s.type() != UsbSetup::type_class) {
            return UsbControlAnswer::stall();
        }
        switch (s.request) {
        case UsbCdcRequest::set_line_coding:
            return UsbControlAnswer::receive(7);
        case UsbCdcRequest::get_line_coding:
            coding_bytes_[0] = static_cast<uint8_t>(coding_.baud);
            coding_bytes_[1] = static_cast<uint8_t>(coding_.baud >> 8);
            coding_bytes_[2] = static_cast<uint8_t>(coding_.baud >> 16);
            coding_bytes_[3] = static_cast<uint8_t>(coding_.baud >> 24);
            coding_bytes_[4] = coding_.stop_bits;
            coding_bytes_[5] = coding_.parity;
            coding_bytes_[6] = coding_.data_bits;
            return UsbControlAnswer::send(std::span<const uint8_t>(coding_bytes_, 7));
        case UsbCdcRequest::set_control_line_state:
            dtr_ = (s.value & 0x01u) != 0u;
            rts_ = (s.value & 0x02u) != 0u;
            line_state_changes_ = line_state_changes_ + 1u;
            return UsbControlAnswer::ack();
        case UsbCdcRequest::send_break:
            breaks_ = breaks_ + 1u;
            return UsbControlAnswer::ack();
        default:
            return UsbControlAnswer::stall();
        }
    }

    static void control_data(const UsbSetup& s, std::span<const uint8_t> data) {
        if (s.request == UsbCdcRequest::set_line_coding && data.size() >= 7u) {
            coding_.baud = static_cast<uint32_t>(data[0]) | (static_cast<uint32_t>(data[1]) << 8) |
                           (static_cast<uint32_t>(data[2]) << 16) | (static_cast<uint32_t>(data[3]) << 24);
            coding_.stop_bits = data[4];
            coding_.parity = data[5];
            coding_.data_bits = data[6];
            // The fields before the count line_coding() reads around them.
            std::atomic_signal_fence(std::memory_order_seq_cst);
            coding_changes_ = coding_changes_ + 1u;
        }
    }

    /// An IN packet went: the next one from the ring, or the zero-length
    /// packet that closes a run of full ones, or nothing.
    static void in_done(uint8_t number) {
        if (number != ep_data_in) {
            return;   // the notification endpoint: never written
        }
        if (!configured_) {
            return;   // reported together with the bus reset that dropped the endpoint: the queue waits for configure()
        }
        in_armed_ = false;
        if (!m_tx.empty()) {
            send_packet();
            return;
        }
        tx_drained_ = true;   // the transmit edge: nothing left to send
        if (last_full_) {
            last_full_ = false;
            in_armed_ = Controller::submit_in(ep_data_in, {});
        }
    }

    /// An OUT packet came: into the ring's free run, published once, and
    /// the endpoint re-armed if a whole packet fits behind it. Two copies
    /// when the run stops at the end of the ring's storage with room at its
    /// start; the bytes are the controller's until the endpoint is armed
    /// again, below.
    static void out_done(uint8_t number, std::span<const uint8_t> data) {
        if (number != ep_data) {
            return;
        }
        if (outs_armed_ != 0u) {
            outs_armed_ = outs_armed_ - 1u;
        }
        out_armed_ = outs_armed_ != 0u;
        if (m_rx.empty() && !data.empty()) {
            rx_edge_ = true;   // the ring's empty -> non-empty edge: what a LineReader wants posted
        }
        const uint32_t came = static_cast<uint32_t>(data.size());
        const uint32_t room = m_rx.room();
        const uint32_t take = came < room ? came : room;
        if (take != came) {
            m_rx_overruns = static_cast<uint8_t>(m_rx_overruns + (came - take));   // cannot happen while arm_out() keeps a packet's room
        }
        if (take != 0u) {
            const std::span<uint8_t> run = m_rx.write_span();
            const uint32_t first = take < run.size() ? take : static_cast<uint32_t>(run.size());
            Controller::copy_out_data(run.data(), data.data(), first);
            if (first != take) {
                Controller::copy_out_data(wrapped(run, rx_size), data.data() + first, take - first);
            }
            m_rx.publish(static_cast<typename decltype(m_rx)::index_t>(take));
        }
        m_rx_bytes += static_cast<uint32_t>(data.size());
        arm_out();
    }

    // ---- the byte transport (the program's side) --------------------------------------
    /// Try semantics like a UART's (the call answers at once, never
    /// waits): false when the ring is full or the host has not configured
    /// the port. A queued byte is handed to the controller at once when no
    /// packet is in flight; otherwise each completed IN takes the oldest
    /// 64 bytes of the ring as the next packet, so the byte goes with the
    /// packet after the one in flight when fewer than 64 bytes are queued
    /// ahead of it, and with a later one otherwise. It travels when the
    /// host next asks the endpoint for data (an IN token, the host's
    /// poll). Main context, the transmit ring's one producer.
    static bool write_byte(uint8_t b) {
        check_one_writer<UsbCdcAcm>();   // debug builds: the claimed transport's one writer
        if (!configured_ || !m_tx.push(b)) {
            return false;
        }
        kick();
        return true;
    }

    /// The oldest received byte into `b`; false when none is queued. Main
    /// context, the receive ring's one consumer. Takes the guard whenever
    /// fewer receptions stand armed than out_slots(), and re-arms the OUT
    /// endpoint inside it when the room freed takes a packet.
    static bool read_byte(uint8_t& b) {
        const std::optional<uint8_t> v = m_rx.pop();
        if (!v) {
            return false;
        }
        b = *v;
        if (outs_armed_ < out_slots()) {
            typename P::CriticalSection cs;
            arm_out();
        }
        return true;
    }

    /// A run (util/stream.hpp's BulkSink): as many of the bytes as the
    /// ring has room for, copied into its free run, then kicked once, so
    /// the first packet carries as many of them as fit - write_byte alone
    /// would send the first byte on its own and batch the rest behind it.
    /// Never blocks; returns how many were queued, none while the host has
    /// not configured the port. The bytes are copied: `src` is free when
    /// this returns.
    static uint32_t write_bulk(std::span<const uint8_t> src) {
        check_one_writer<UsbCdcAcm>();   // debug builds: the claimed transport's one writer
        if (!configured_) {
            return 0;
        }
        uint32_t queued = 0;
        while (queued < src.size()) {
            const auto room = m_tx.write_span();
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
                // Two pointers and no index, and the test at the bottom: a
                // load, a store, two steps and one branch a byte, where an
                // index re-adds both bases every byte. `take` is at least
                // one here - the room is not empty and the run is not done.
                uint8_t* const end = to + take;
                do {
                    *to++ = *from++;
                } while (to != end);
            }
            m_tx.publish(static_cast<typename decltype(m_tx)::index_t>(take));
            queued += take;
        }
        if (queued != 0u) {
            kick();
        }
        return queued;
    }

    /// The received bytes in place: the contiguous run ready to be read,
    /// never wrapping - the receive ring's consumer half under the ring's
    /// own names. With consume() it is util/stream.hpp's SpanSource,
    /// which LineReader drains a run at a time. The span stays valid until
    /// the next consume() or read_byte(): nothing on the stack's side
    /// moves the receive ring's consumer index, a bus reset included.
    static std::span<const uint8_t> read_span() { return m_rx.read_span(); }

    /// Release the first `count` bytes of read_span(), oldest first, clamped
    /// to what is queued - and, as read_byte() does, take the guard while
    /// fewer receptions stand armed than out_slots() and re-arm the OUT
    /// endpoint when the room freed takes a packet.
    static void consume(uint32_t count) {
        constexpr uint32_t most = decltype(m_rx)::capacity();
        m_rx.consume(static_cast<typename decltype(m_rx)::index_t>(count < most ? count : most));
        if (outs_armed_ < out_slots()) {
            typename P::CriticalSection cs;
            arm_out();
        }
    }

    /// Both rings emptied, the program's choice and the one write of both
    /// indices of a ring (util/ring.hpp's clear() is not concurrent): main
    /// context, with the controller's handler kept out - the device
    /// stopped (UsbDevice::stop(), the pull-up down, so no configuration
    /// can arrive and kick the queue) or its line masked, and with no
    /// writer inside a write and no reader inside a read - under a kernel
    /// that preempts, an object that preempts the port's writer does not
    /// call this. The caller's duty, nothing checks it. Nothing else ever
    /// empties them: not a bus reset, not stop() or start().
    static void discard() {
        m_rx.clear();
        m_tx.clear();
    }

    static constexpr uint32_t rx_capacity() { return Ring<uint8_t, rx_size, P>::capacity(); }
    static constexpr uint32_t tx_capacity() { return Ring<uint8_t, tx_size, P>::capacity(); }

    /// Nothing queued and nothing in flight: the last packet handed to the
    /// controller has been taken by the host.
    static bool tx_idle() { return m_tx.empty() && !in_armed_; }

    /// ISR glue: did a packet just fill an empty receive ring? Consumed
    /// by the read; the app posts a LineReader's RxActivity on it, the
    /// way a UART's isr() returns the edge. Call it in the controller's
    /// vector, after Device::isr().
    static bool take_rx_edge() {
        if (!rx_edge_) {
            return false;
        }
        rx_edge_ = false;
        return true;
    }

    /// The bytes write_bulk() would take now (util/stream.hpp's
    /// RoomSink): the transmit ring's free count while the host has the
    /// port configured, none while it has not (write_bulk() refuses
    /// everything then). Main context, the ring's producer; one read of
    /// the consumer's index, never waits. The ring's consumer is the
    /// packet the controller takes, up to 64 bytes at once, so the
    /// room grows a packet at a time: at the write that starts a run
    /// with nothing in flight, and at each IN completion after it.
    static uint32_t tx_room() { return configured_ ? static_cast<uint32_t>(m_tx.room()) : 0u; }

    /// The contiguous part of that room: the bytes a run queued now takes
    /// before the end of the ring's storage. A shorter answer than a packet
    /// with nothing queued means that a packet written now wraps, which is
    /// what usb/cdc_meter.hpp asks it for. Main context, the ring's producer.
    static uint32_t tx_contiguous() { return static_cast<uint32_t>(m_tx.write_span().size()); }

    /// The transmit edge, told once (util/stream.hpp's EdgeSink): true
    /// when the room has become the whole ring since the last true, the
    /// read clearing it - an IN completion that finds nothing left to
    /// send (the zero-length packet that may follow it then is not
    /// waited for, and its own completion raises a spare edge), or a
    /// configuration by the host with the ring empty. ISR glue, like
    /// take_rx_edge(): the controller's vector, after Device::isr().
    static bool tx_drained() {
        if (!tx_drained_) {
            return false;
        }
        tx_drained_ = false;
        return true;
    }

    /// How many OUT packets the controller takes at once (its double
    /// buffering, if it has any); one otherwise.
    static constexpr uint8_t out_slots() {
        if constexpr (requires { Controller::out_slots; }) {
            return Controller::out_slots;
        } else {
            return 1;
        }
    }

    // ---- readbacks ---------------------------------------------------------------------
    // configured() is true from the host's SET_CONFIGURATION to the next
    // bus reset, deconfiguration or UsbDevice::stop(), and across a
    // SET_CONFIGURATION repeated while configured (the stack resets the
    // class and configures it again); an endpoint's halt and a host's
    // suspend leave it true, a write then filling the ring and waiting
    // there. What a reset, a deconfiguration or a configuration repeated
    // may lose is the controller's packets and no byte of either ring (the
    // file header): tx_idle() stays false over the queued bytes until a host takes
    // them; dtr() and rts() are the control line state the host last set,
    // false again after each.
    static bool configured() { return configured_; }
    static bool dtr() { return dtr_; }
    static bool rts() { return rts_; }
    /// The line coding the host last set, 115200 8N1 until it sets one.
    /// Seven bytes the controller's vector writes (SET_LINE_CODING), so
    /// the copy is taken between two reads of the change count and taken
    /// again when a change landed between them: never half the old coding
    /// and half the new, and read afresh at every call. Nothing masked;
    /// it repeats only while changes keep landing under it. From the
    /// program or the vector of the core that takes the controller's
    /// vector.
    static UsbLineCoding line_coding() {
        for (;;) {
            const uint32_t before = coding_changes_;
            std::atomic_signal_fence(std::memory_order_seq_cst);
            const UsbLineCoding coding = coding_;
            std::atomic_signal_fence(std::memory_order_seq_cst);
            if (coding_changes_ == before) {
                return coding;
            }
        }
    }
    static uint32_t coding_changes() { return coding_changes_; }
    static uint32_t line_state_changes() { return line_state_changes_; }
    static uint32_t breaks() { return breaks_; }
    static uint32_t rx_bytes() { return m_rx_bytes; }
    static uint32_t tx_bytes() { return m_tx_bytes; }
    static uint8_t rx_overruns() { return m_rx_overruns; }
    static bool in_armed() { return in_armed_; }
    static bool out_armed() { return out_armed_; }

private:
    /// The run from which write_bulk() copies with memcpy and not with its
    /// byte loop: one figure for every family, this class knowing none of
    /// them. Counted, memcpy's whole write_bulk() against the loop's in
    /// instructions, over the sixteen pairs of alignments of the two ends
    /// (worst pair / mean of the sixteen):
    ///
    ///      bytes   Cortex-M33   Cortex-M4F   Cortex-M0+   Hazard3     QingKe V4
    ///         12   -12 / -15    -13 / -16    +17 / +11    +17 / +12   +16 / +11
    ///         16   -26 / -30    -27 / -31    +10 /  -7     +7 /  -4    +6 /  -5
    ///         24   -48 / -51    -49 / -51    -24 / -44    -19 / -32   -20 / -33
    ///         32   -74 / -79    -75 / -80    -58 / -81    -43 / -60   -44 / -61
    ///
    /// 16 is the smallest at which the mean gains everywhere and the worst
    /// pair of alignments loses ten instructions at most, of the some 170 of
    /// the call; 24 would lose nowhere and give up the some 30 to 50 the M4
    /// and the M33 gain from 16 on. Instructions and not cycles, the copy
    /// made with interrupts open.
    static constexpr uint32_t copy_crossover = 16;

    using TxIndex = typename Ring<uint8_t, tx_size, P>::index_t;

    /// Where a run that stopped at the end of a ring's storage goes on: the
    /// storage's first slot, `size` before the run's end. A run of a Ring
    /// never wraps, it stops there (util/ring.hpp), so a run shorter than
    /// what is queued (or than the room) ends at the storage's end.
    template <typename T>
    static T* wrapped(std::span<T> run, uint32_t size) {
        return run.data() + run.size() - size;
    }

    /// The program's side, after it queued bytes: the first packet of a
    /// run, when nothing is in flight. The ISR side takes over from the
    /// completion on.
    ///
    /// A packet that lies in one run of the ring goes to the controller
    /// inside the guard. One that wraps is gathered outside it: the guard
    /// then covers the decision alone, a claim, and a second guard covers
    /// the hand-over. The claim is sound because the ISR side consumes the
    /// transmit ring in two places and neither can run over it: in_done(),
    /// which needs a packet in flight, and the claim is taken with none - a
    /// completion of endpoints that a reset or a SET_CONFIGURATION has
    /// released is not routed here (UsbDevice::isr()) - and configure(),
    /// which leaves the ring to a standing claim. The gather only
    /// reads the ring: the bytes are consumed under the second guard, with
    /// the hand-over, so whatever the interrupt did in between is judged
    /// there: a bus reset or a deconfiguration leaves the port
    /// unconfigured, the packet stays queued and configure() sends it when
    /// the host comes back; a reset and a configuration both leave a fresh
    /// endpoint with nothing in flight, which takes the packet now. Under a
    /// preemptive kernel a second writer of the port (which the class does
    /// not admit: one producer) would find the claim and return, its bytes
    /// behind the claimed ones.
    static void kick() {
        {
            typename P::CriticalSection cs;
            if (in_armed_ || claimed_ || !configured_ || send_in_place()) {
                return;
            }
            claimed_ = true;
        }
        const std::span<const uint8_t> gathered = gather();
        typename P::CriticalSection cs;
        claimed_ = false;
        if (configured_) {
            hand_over(gathered);
        }
    }

    /// ISR side, nothing claimed: one packet out of the ring.
    static void send_packet() {
        if (!send_in_place()) {
            hand_over(gather());
        }
    }

    /// What the next packet carries: the queue's oldest bytes, 64 at most.
    static uint32_t next_packet() {
        const uint32_t queued = m_tx.count();
        return queued < packet ? queued : packet;
    }

    /// ISR side or under the guard: the next packet handed over where it
    /// lies in the ring. False, nothing done, when it wraps around the end
    /// of the ring's storage; true with nothing done when the ring is empty.
    static bool send_in_place() {
        const uint32_t n = next_packet();
        const std::span<const uint8_t> run = m_tx.read_span();
        if (run.size() < n) {
            return false;
        }
        if (n != 0u) {
            hand_over(run.first(n));
        }
        return true;
    }

    /// ISR side, or the program's under its claim: a next packet that wraps,
    /// copied into packet_ in its two pieces. Reads the ring, consumes nothing.
    static std::span<const uint8_t> gather() {
        const uint32_t n = next_packet();
        const std::span<const uint8_t> run = m_tx.read_span();
        const uint32_t first = n < run.size() ? n : static_cast<uint32_t>(run.size());
        memcpy(packet_, run.data(), first);
        memcpy(packet_ + first, wrapped(run, tx_size), n - first);
        return {packet_, n};
    }

    /// ISR side or under the guard: a packet, the ring's oldest bytes, to
    /// the controller, and those bytes out of the ring once it has them.
    /// Every caller has found the port configured, and no controller refuses
    /// a packet of at most 64 bytes on an endpoint it has claimed, halted or
    /// not; a refusal all the same would leave the bytes queued for the next
    /// write or the next configuration.
    static void hand_over(std::span<const uint8_t> bytes) {
        if (!Controller::submit_in(ep_data_in, bytes)) {
            return;
        }
        in_armed_ = true;
        last_full_ = bytes.size() == packet;
        m_tx_bytes += static_cast<uint32_t>(bytes.size());
        m_tx.consume(static_cast<TxIndex>(bytes.size()));
    }

    /// ISR side or under the guard: the OUT endpoint armed, as many
    /// packets as the controller takes at once, while each fits in the
    /// ring behind the ones already armed.
    static void arm_out() {
        if (!configured_) {
            return;
        }
        while (outs_armed_ < out_slots() &&
               static_cast<uint32_t>(m_rx.capacity() - m_rx.count()) >= static_cast<uint32_t>(packet) * (outs_armed_ + 1u)) {
            if (!Controller::submit_out(ep_data, packet)) {
                break;
            }
            outs_armed_ = outs_armed_ + 1u;
        }
        out_armed_ = outs_armed_ != 0u;
    }

    static inline Ring<uint8_t, rx_size, P> m_rx{};
    static inline Ring<uint8_t, tx_size, P> m_tx{};
    static inline uint8_t packet_[usb_full_speed_packet]{};
    static inline uint8_t coding_bytes_[7]{};
    // Written by the vector (control_data()), read by line_coding() between
    // two reads of coding_changes_ and behind compiler barriers, which is
    // what keeps it from being read once and kept.
    static inline UsbLineCoding coding_{};
    static inline volatile bool configured_ = false;
    static inline volatile bool in_armed_ = false;
    static inline volatile bool claimed_ = false;   // the program's side alone writes it (kick())
    static inline volatile bool out_armed_ = false;
    static inline volatile uint8_t outs_armed_ = 0;
    // last_full_ is written by reset() from the program too (start()); the
    // two edges are taken in the vector, and volatile like the UARTs' so
    // that a take from the program is a load and not a kept value.
    static inline volatile bool last_full_ = false;
    static inline volatile bool rx_edge_ = false;
    static inline volatile bool tx_drained_ = false;
    static inline volatile bool dtr_ = false;
    static inline volatile bool rts_ = false;
    static inline volatile uint32_t coding_changes_ = 0;
    static inline volatile uint32_t line_state_changes_ = 0;
    static inline volatile uint32_t breaks_ = 0;
    static inline volatile uint32_t m_rx_bytes = 0;
    static inline volatile uint32_t m_tx_bytes = 0;
    static inline volatile uint8_t m_rx_overruns = 0;
};

} // namespace brio
