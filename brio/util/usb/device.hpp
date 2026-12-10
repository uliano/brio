/*
 * usb/device.hpp
 *
 * The USB device stack, target-independent: what makes a chip with a
 * USB device controller enumerate on a host and carry a class, a serial
 * port for instance (usb/cdc.hpp). It holds the vocabulary of the
 * specification's chapter 9 (the setup packet, the descriptors as
 * constexpr bytes), the contract a target's endpoint controller
 * realizes (`UsbController`), the contract a class realizes
 * (`UsbClass`), and `UsbDevice`, the control-endpoint machine that
 * enumerates the device and routes everything else to its classes. The
 * design is docs/design/usb.md, whose "Realizations" table names the
 * controllers: the STM32F4's OTG core realizes this contract (with the
 * host's simulated controller, host/sim_usb.hpp); the STM32H5's, the two
 * WCH controllers, the RP2040's and the RP2350's run the active-object
 * device of util/usb/usb_device.hpp, which shares this file's chapter 9
 * vocabulary and descriptor builders.
 *
 * The smallest use, a serial port over the STM32F4's full-speed core
 * (docs/stm32f4/usb.md writes out the program): the program states its
 * descriptors, names the device over the controller and its classes,
 * binds the controller's vector to the stack's interrupt handler body
 * and raises the pull-up once the controller is up.
 *
 *     using Serial = brio::UsbCdcAcm<brio::UsbFs, P>;
 *     struct Descriptors {
 *         static constexpr auto device = brio::usb_device_descriptor(
 *             {.vendor_id = 0x1209, .product_id = 0x0001, .device_class = 2});
 *         static constexpr auto configuration = brio::usb_concat(
 *             brio::usb_configuration_head(9 + Serial::descriptor_bytes, Serial::interface_count),
 *             Serial::descriptors);
 *         static std::span<const uint8_t> string(uint8_t index);   // 0: the language list
 *     };
 *     using Device = brio::UsbDevice<brio::UsbFs, Descriptors, Serial>;
 *
 *     extern "C" void OTG_FS_IRQHandler() { Device::isr(); }
 *     ...
 *     if (brio::UsbFs::init(clock)) {   // in main(), after the clock task's init()
 *         brio::enable_interrupts();  // a kernel's run() does it
 *         Device::start();
 *     }
 *
 * Who calls what, and from where:
 *  - the program brings the controller up (its clock, its block: the
 *    target's init()), then calls start() from main context; from there
 *    the host enumerates the device at its own pace, and nothing in
 *    main context takes part in it;
 *  - isr() is the interrupt handler body the program's controller
 *    vector calls, and nowhere else: the whole stack and every class's
 *    contract verbs (configure, control, control_data, in_done,
 *    out_done, and reset, which start() and stop() also call from main
 *    context) run inside it, to completion. The stack itself never
 *    waits; a controller's verbs may, for a bounded number of polls of
 *    the silicon (the STM32F4's OTG core spins on a FIFO flush and on
 *    its endpoints' disabling sequences, the contract below);
 *  - the readbacks (state(), configured(), the counters) are plain reads
 *    of what the handler wrote, legal from main context as snapshots: a
 *    loop waiting for configured() sees the state arrive. configured()
 *    turns true once the host has taken SET_CONFIGURATION's status stage,
 *    or once the next setup packet is a request other than
 *    SET_CONFIGURATION or SET_ADDRESS (the host moved on: its handshake of
 *    the status stage was lost on the way), and a repeated
 *    SET_CONFIGURATION, a SET_ADDRESS or a bus reset drops it. The
 *    classes are configured (their endpoints armed) before the status
 *    stage, since
 *    the host may use them the moment it ends, but a program that acts on
 *    configured() - a stop(), a suite's next step - acts on a request the
 *    host has finished, as an address takes effect at its status stage
 *    (USB 2.0 9.4.6, 9.4.7);
 *  - the descriptors are the program's constexpr bytes, sent from where
 *    they are; a class's answer to a request is a span of its own
 *    storage, which the stack reads from until the data stage ends (a
 *    new setup packet ends it at the latest), so it stays unchanged
 *    until then.
 *
 * Why a stack in util. Every controller brio meets - ST's device block,
 * a Synopsys OTG, ST's device block under WCH's names, WCH's own -
 * differs in how a packet is handed over (a packet memory, a FIFO, a
 * table of buffers in main memory) and agrees on everything the host
 * can see: endpoint zero takes eight-byte setup packets and answers them
 * in stages, the other endpoints move packets of at most their maximum
 * size, a bus reset puts the device back at address zero. So the
 * contract below is drawn at the packet (docs/design/usb.md, "Why the
 * cut is at the packet"): a controller accepts one packet to send on an
 * endpoint and reports when it went, arms one packet's reception and
 * reports when it came with its bytes, delivers the setup packet,
 * reports the reset. Everything above the packet - the control
 * transfer's data and status stages, the descriptors, the address that
 * takes effect only after its status stage, the configuration, the
 * classes - is written once, here, and tested on the host against a
 * scripted controller (host/sim_usb.hpp, test/test_usb) before any
 * silicon.
 *
 * Where it runs (docs/design/usb.md, "Where it runs"). The whole stack
 * is an ISR body: `UsbDevice::isr()` is what the app's controller vector
 * calls. Enumeration is a dialogue the host paces in milliseconds and
 * every answer here is a copy of constexpr bytes or a one-line state
 * change, so nothing is deferred to an active object (a component of
 * the program with its own event queue, served by the kernel one event
 * at a time): a class that has more to do than moving bytes (a byte
 * transport's rings, as usb/cdc.hpp) does it in the same body and hands
 * the rest to the program through its own surface. The program's side
 * of a class (write_byte, read_byte) runs in the main loop under the
 * platform's guard, the ISR side in this body: the two contexts brio
 * has, and one boundary.
 *
 * The control transfer, in the stack's words (docs/design/usb.md, "The
 * control transfer"). A setup packet opens a transfer and closes any
 * pending one. A request answered with data (send) sends it in packets
 * of the control endpoint's size and, when the data is shorter than the
 * host asked and ends on a packet boundary, a zero-length packet (ZLP)
 * after it; the host then sends an empty OUT as the status stage. A
 * request answered with receive arms the control endpoint for the
 * host's data (at most one packet here: the class requests brio carries
 * fit in one), hands it to the class, and answers an empty IN as the
 * status. A request answered with ack answers the empty IN at once. A
 * request answered with stall stalls both directions of the control
 * endpoint until the next setup. A new address is written to the
 * controller only when its status stage has gone, because the status
 * itself travels at the old one.
 *
 * What a class is (docs/design/usb.md, "A class"). A type with static
 * verbs (the file header of usb/cdc.hpp is the model): the interfaces it
 * owns, the descriptor bytes the app appends to the configuration,
 * `configure()` (the host chose the configuration: claim the endpoints
 * and arm them), `reset()` (the stack's side of the class dropped - its
 * endpoints are gone -, called inside isr() at a bus reset and a
 * deconfiguration and from main context by start() and stop(), so it
 * writes nothing the program's verbs may be writing), `control(setup)`
 * for the class requests
 * aimed at its interfaces, `control_data` for the bytes a receive
 * brought, and `in_done` / `out_done` for its own endpoints' packets.
 * `UsbDevice` asks each class whether an interface or an endpoint is
 * its.
 */

#pragma once

#include <stdint.h>
#include <string.h>

#include <algorithm>
#include <array>
#include <concepts>
#include <span>

namespace brio {

// ---- the setup packet and its fields ------------------------------------------

/// The eight bytes of a setup packet, as the controller delivers them:
/// bmRequestType, bRequest, wValue, wIndex, wLength.
struct UsbSetup {
    uint8_t request_type;
    uint8_t request;
    uint16_t value;
    uint16_t index;
    uint16_t length;

    static constexpr uint8_t type_standard = 0;
    static constexpr uint8_t type_class = 1;
    static constexpr uint8_t type_vendor = 2;
    static constexpr uint8_t to_device = 0;
    static constexpr uint8_t to_interface = 1;
    static constexpr uint8_t to_endpoint = 2;

    constexpr bool device_to_host() const { return (request_type & 0x80u) != 0u; }
    constexpr uint8_t type() const { return static_cast<uint8_t>((request_type >> 5) & 0x03u); }
    constexpr uint8_t recipient() const { return static_cast<uint8_t>(request_type & 0x1Fu); }
};

/// Chapter 9's standard request codes.
struct UsbRequest {
    static constexpr uint8_t get_status = 0;
    static constexpr uint8_t clear_feature = 1;
    static constexpr uint8_t set_feature = 3;
    static constexpr uint8_t set_address = 5;
    static constexpr uint8_t get_descriptor = 6;
    static constexpr uint8_t set_descriptor = 7;
    static constexpr uint8_t get_configuration = 8;
    static constexpr uint8_t set_configuration = 9;
    static constexpr uint8_t get_interface = 10;
    static constexpr uint8_t set_interface = 11;
    static constexpr uint8_t synch_frame = 12;
};

/// A request that replaces a configuration still waiting for its status
/// stage (SET_CONFIGURATION, SET_ADDRESS), rather than one that shows the
/// host has moved on past it.
constexpr bool usb_replaces_configuration(const UsbSetup& s) {
    return s.type() == UsbSetup::type_standard &&
           (s.request == UsbRequest::set_configuration || s.request == UsbRequest::set_address);
}

/// Descriptor types (wValue's high byte of GET_DESCRIPTOR).
struct UsbDescriptorType {
    static constexpr uint8_t device = 1;
    static constexpr uint8_t configuration = 2;
    static constexpr uint8_t string = 3;
    static constexpr uint8_t interface = 4;
    static constexpr uint8_t endpoint = 5;
    static constexpr uint8_t device_qualifier = 6;
    static constexpr uint8_t cs_interface = 0x24;   ///< a class-specific interface descriptor
};

enum class UsbEndpointType : uint8_t { control = 0, isochronous = 1, bulk = 2, interrupt = 3 };

/// Endpoint addresses as the descriptors spell them: bit 7 the direction.
constexpr uint8_t usb_ep_in(uint8_t number) { return static_cast<uint8_t>(0x80u | number); }
constexpr uint8_t usb_ep_out(uint8_t number) { return number; }
constexpr uint8_t usb_ep_number(uint8_t address) { return static_cast<uint8_t>(address & 0x0Fu); }
constexpr bool usb_ep_is_in(uint8_t address) { return (address & 0x80u) != 0u; }

/// Full speed's control and bulk packet ceiling.
inline constexpr uint16_t usb_full_speed_packet = 64;

/// THE HOST'S LEAST GAP after a handshake before a block can act on its
/// next token: the inter-packet delay of 2 bit times, measured from the
/// SE0-to-J edge of the handshake's end-of-packet (USB 2.0 7.1.18.1), then
/// the token's SYNC, PID, address and endpoint - 8 + 8 + 7 + 4 bits - the
/// earliest a block can know the token is endpoint zero's: 29 bit times,
/// 2410 ns at the fastest rate full speed allows (7.1.11, 8.4.1), every bit
/// unstuffed. The most conservative of the readings the specification
/// allows, taken once here for every controller: a block that waits for the
/// token's CRC5 has 34 bit times, for its end-of-packet 36. An endpoint
/// zero hand-over whose stale status a host's token could meet closes its
/// race when its window is shorter than this (the controllers'
/// handover_closed()).
inline constexpr uint32_t usb_host_gap_ns = 2'410u;
static_assert(29ull * 1'000'000'000ull / 12'030'000ull == usb_host_gap_ns);


// ---- descriptors as constexpr bytes ----------------------------------------------

/// Two or more byte arrays glued into one, at compile time.
template <size_t... Ns>
constexpr std::array<uint8_t, (Ns + ...)> usb_concat(const std::array<uint8_t, Ns>&... parts) {
    std::array<uint8_t, (Ns + ...)> out{};
    size_t at = 0;
    ((std::copy(parts.begin(), parts.end(), out.begin() + at), at += Ns), ...);
    return out;
}

/// What the device descriptor says about the device: the identity the
/// application states.
struct UsbDeviceIdentity {
    uint16_t vendor_id;
    uint16_t product_id;
    uint16_t device_version = 0x0100;   ///< BCD, 1.00
    uint8_t device_class = 0;           ///< 0: the interfaces say (the CDC wants 2, the communications class, when its two interfaces are alone)
    uint8_t device_subclass = 0;
    uint8_t device_protocol = 0;
    uint8_t manufacturer_string = 1;    ///< string descriptor indices, 0 for none
    uint8_t product_string = 2;
    uint8_t serial_string = 3;
};

/// The 18 bytes of the device descriptor (USB 2.0, full speed).
constexpr std::array<uint8_t, 18> usb_device_descriptor(const UsbDeviceIdentity& id) {
    return {18, UsbDescriptorType::device, 0x00, 0x02,   // bcdUSB 2.00
            id.device_class, id.device_subclass, id.device_protocol, static_cast<uint8_t>(usb_full_speed_packet),
            static_cast<uint8_t>(id.vendor_id), static_cast<uint8_t>(id.vendor_id >> 8),
            static_cast<uint8_t>(id.product_id), static_cast<uint8_t>(id.product_id >> 8),
            static_cast<uint8_t>(id.device_version), static_cast<uint8_t>(id.device_version >> 8),
            id.manufacturer_string, id.product_string, id.serial_string, 1};   // one configuration
}

/// The 9-byte head of the configuration descriptor; `total` is the
/// whole configuration's length, interfaces and endpoints included.
constexpr std::array<uint8_t, 9> usb_configuration_head(uint16_t total, uint8_t interfaces, bool self_powered = false,
                                                       bool remote_wakeup = false, uint16_t max_power_ma = 100) {
    const uint8_t attributes = static_cast<uint8_t>(0x80u | (self_powered ? 0x40u : 0u) | (remote_wakeup ? 0x20u : 0u));
    return {9, UsbDescriptorType::configuration, static_cast<uint8_t>(total), static_cast<uint8_t>(total >> 8),
            interfaces, 1, 0, attributes, static_cast<uint8_t>(max_power_ma / 2u)};
}

constexpr std::array<uint8_t, 9> usb_interface_descriptor(uint8_t number, uint8_t endpoints, uint8_t cls, uint8_t subclass,
                                                          uint8_t protocol, uint8_t string_index = 0, uint8_t alternate = 0) {
    return {9, UsbDescriptorType::interface, number, alternate, endpoints, cls, subclass, protocol, string_index};
}

constexpr std::array<uint8_t, 7> usb_endpoint_descriptor(uint8_t address, UsbEndpointType type, uint16_t max_packet,
                                                         uint8_t interval = 0) {
    return {7, UsbDescriptorType::endpoint, address, static_cast<uint8_t>(type), static_cast<uint8_t>(max_packet),
            static_cast<uint8_t>(max_packet >> 8), interval};
}

/// String descriptor zero: the one language, US English.
constexpr std::array<uint8_t, 4> usb_language_descriptor(uint16_t language = 0x0409) {
    return {4, UsbDescriptorType::string, static_cast<uint8_t>(language), static_cast<uint8_t>(language >> 8)};
}

/// A string descriptor from an ASCII literal: UTF-16LE, the length
/// byte first, the terminator not carried.
template <size_t N>
constexpr std::array<uint8_t, 2 + 2 * (N - 1)> usb_string_descriptor(const char (&text)[N]) {
    std::array<uint8_t, 2 + 2 * (N - 1)> out{};
    out[0] = static_cast<uint8_t>(out.size());
    out[1] = UsbDescriptorType::string;
    for (size_t i = 0; i + 1 < N; ++i) {
        out[2 + 2 * i] = static_cast<uint8_t>(text[i]);
        out[3 + 2 * i] = 0;
    }
    return out;
}

// ---- the contracts ------------------------------------------------------------------

/// What a controller reports when asked: the bus events and the
/// packets that completed since the last time, endpoint numbers as
/// bit positions.
struct UsbEvents {
    bool reset = false;
    bool setup = false;
    bool suspend = false;
    bool resume = false;
    uint16_t in_done = 0;    ///< bit n: endpoint n's IN packet was taken by the host
    uint16_t out_done = 0;   ///< bit n: endpoint n's OUT packet arrived (Controller::out_data(n))
};

/**
 * The endpoint controller a target realizes. Endpoints are named by
 * number and direction here (the number, 0..15; IN or OUT), the
 * descriptor address only where the host speaks. The packet verbs are
 * called from inside UsbDevice::isr(), or from main context under the
 * platform's critical section (a class's program side, usb/cdc.hpp);
 * connect() and deconfigure_endpoints() also from start() and stop() in
 * main context. The stack never waits on a verb; a realization's verb
 * may poll the silicon, bounded: the STM32F4's configure_endpoint() and
 * deconfigure_endpoints() spin on a FIFO flush and on each endpoint's
 * disabling sequence (the global OUT NAK, the IN NAK, each disable's
 * confirmation), the second inside isr() too, at a bus reset and a
 * SET_CONFIGURATION (stm32f4/usb.hpp gives the bound, flag_spins, and
 * counts a wait that runs it out), and its stall() waits for a transaction
 * under way on the endpoint to end.
 *
 *  - configure_endpoint(address, type, max_packet): claim one
 *    direction of one endpoint (control endpoint zero is claimed by
 *    init()). False when the controller cannot (its memory, its
 *    count). deconfigure_endpoints(): every one but zero released, and
 *    a completion standing on one of them dropped.
 *  - submit_in(number, data): one packet, data.size() <= its maximum
 *    (zero for a zero-length packet), copied into the controller's
 *    own storage before this returns; the controller answers the next
 *    IN token with it and reports it in UsbEvents::in_done.
 *  - submit_out(number, max): arm the reception of one packet of at
 *    most `max`; reported in out_done, its bytes in out_data(number)
 *    until the next submit_out on that endpoint or the controller's next
 *    report of a packet on it, whichever comes first (Usbfs's endpoint
 *    zero, whose buffer the two directions share, also until its next
 *    submit_in).
 *  - copy_out_data(to, from, n): n bytes lying within out_data()'s span
 *    copied to `to`, ordinary memory at any alignment - how the stack and
 *    a class copy a received packet's bytes, never with memcpy of their
 *    own, because out_data() may hand back the controller's RAM and not
 *    every copy may read that: it lies among the peripherals, Device
 *    memory to a Cortex-M33, where an unaligned load faults (the RP2350
 *    datasheet 3.7.4.3.2), and rt's copy on that core reads its source
 *    at any offset (rt/rt.cpp). A controller whose out_data() lies in
 *    SRAM names memcpy.
 *  - setup(): the last setup packet.
 *  - stall(address, on): the halt of one direction; a setup packet
 *    clears the control endpoint's by the specification, the
 *    controller sees to it. On a data endpoint neither the halt nor its
 *    release loses a packet: what was armed, or is submitted while the
 *    halt stands (submit_in() and submit_out() take it and leave the halt
 *    standing), is offered when the host clears the halt, at DATA0, which
 *    USB 2.0 9.4.5 asks of every such clear, one with no halt before it
 *    included. The class is told of neither.
 *  - set_address(a): the device address, effective at once.
 *  - connect(on): the pull-up that tells the host a device is there.
 *  - take_events(): what happened since the last call, acknowledged: the
 *    flags of what it reports are cleared, what it leaves out still raises
 *    the interrupt. Of endpoint zero's completions reported together with a
 *    setup packet, an IN must be the previous request's, and so must an
 *    empty OUT; an OUT with bytes is taken for the new request's data. A
 *    controller whose endpoint zero receives again by itself after the
 *    setup packet ends the call at endpoint zero, so that the next packet
 *    comes in the next call (ch32vx03/usb.hpp).
 */
template <typename C>
concept UsbController = requires(uint8_t address, uint8_t number, UsbEndpointType type, uint16_t max,
                                 std::span<const uint8_t> data, bool on, uint8_t* to, const uint8_t* from,
                                 size_t n) {
    { C::connect(on) } -> std::same_as<void>;
    { C::set_address(address) } -> std::same_as<void>;
    { C::configure_endpoint(address, type, max) } -> std::same_as<bool>;
    { C::deconfigure_endpoints() } -> std::same_as<void>;
    { C::stall(address, on) } -> std::same_as<void>;
    { C::stalled(address) } -> std::same_as<bool>;
    { C::submit_in(number, data) } -> std::same_as<bool>;
    { C::submit_out(number, max) } -> std::same_as<bool>;
    { C::out_data(number) } -> std::same_as<std::span<const uint8_t>>;
    { C::copy_out_data(to, from, n) } -> std::same_as<void>;
    { C::setup() } -> std::same_as<UsbSetup>;
    { C::take_events() } -> std::same_as<UsbEvents>;
};

/// A class's answer to a control request aimed at it.
struct UsbControlAnswer {
    enum class Kind : uint8_t { stall, ack, send, receive };
    Kind kind = Kind::stall;
    std::span<const uint8_t> data{};   ///< send: the bytes (the stack truncates to wLength)
    uint16_t receive_length = 0;       ///< receive: how many bytes the host will send (one packet at most)

    static constexpr UsbControlAnswer stall() { return {}; }
    static constexpr UsbControlAnswer ack() { return {Kind::ack, {}, 0}; }
    static constexpr UsbControlAnswer send(std::span<const uint8_t> d) { return {Kind::send, d, 0}; }
    static constexpr UsbControlAnswer receive(uint16_t n) { return {Kind::receive, {}, n}; }
};

/// What a class must provide (the file header).
template <typename K>
concept UsbClass = requires(const UsbSetup& s, uint8_t interface, uint8_t address, uint8_t number,
                            std::span<const uint8_t> data) {
    { K::owns_interface(interface) } -> std::same_as<bool>;
    { K::owns_endpoint(address) } -> std::same_as<bool>;
    { K::configure() } -> std::same_as<bool>;
    { K::reset() } -> std::same_as<void>;
    { K::control(s) } -> std::same_as<UsbControlAnswer>;
    { K::control_data(s, data) } -> std::same_as<void>;
    { K::in_done(number) } -> std::same_as<void>;
    { K::out_done(number, data) } -> std::same_as<void>;
};

/// The device's state as chapter 9 names it.
enum class UsbDeviceState : uint8_t { detached, defaulted, addressed, configured };

/**
 * What an application states about its device: the three descriptors
 * the standard requests answer with. `device` and `configuration` are
 * constexpr byte arrays (usb_device_descriptor, usb_configuration_head
 * glued to the classes' descriptors); `string(index)` answers the
 * string descriptors, index 0 the language list, an empty span for an
 * index it does not have.
 */
template <typename D>
concept UsbDeviceDescriptors = requires(uint8_t index) {
    { std::span<const uint8_t>(D::device) };
    { std::span<const uint8_t>(D::configuration) };
    { D::string(index) } -> std::same_as<std::span<const uint8_t>>;
};

/**
 * The device: the control endpoint's machine over a controller, the
 * classes behind it. Everything static, one device per program (a
 * chip has one controller).
 */
template <UsbController Controller, UsbDeviceDescriptors Descriptors, UsbClass... Classes>
class UsbDevice {
    static_assert(sizeof...(Classes) >= 1, "brio UsbDevice: a device with no class answers enumeration and nothing else");

public:
    UsbDevice() = delete;

    /// The controller brought up by the application (its clock, its
    /// block), then this, from main context: the state cleared, the
    /// classes reset, the pull-up raised. From here on isr() does the
    /// rest; the host enumerates at its own pace.
    static void start() {
        state_ = UsbDeviceState::defaulted;
        stage_ = Stage::idle;
        pending_address_ = 0xFF;
        pending_configured_ = false;
        (Classes::reset(), ...);
        Controller::connect(true);
    }

    /// The device off the bus, from main context: the pull-up dropped,
    /// every endpoint but zero released, the classes reset, the state
    /// detached.
    static void stop() {
        Controller::connect(false);
        Controller::deconfigure_endpoints();
        (Classes::reset(), ...);
        claimed_ = false;
        state_ = UsbDeviceState::detached;
    }

    /// The ISR body the controller's vector calls, and nothing else: the
    /// events taken from the controller, a reset and a setup packet
    /// handled first, then every completed packet routed to endpoint
    /// zero's machine or to the class that owns the endpoint. Runs to
    /// completion; the stack waits for nothing, the controller's verbs it
    /// calls for as long as their own bound (the contract above).
    ///
    /// When the reset or the setup packet released the endpoints (a bus
    /// reset, every SET_CONFIGURATION), the completions of endpoints 1 to
    /// 15 taken with it belong to the endpoints that are gone and are not
    /// routed: a SET_CONFIGURATION repeated has armed fresh ones by now, and
    /// a class told that an old packet went would hand the next one over the
    /// packet it has just armed. Endpoint zero's completions taken with a
    /// setup packet are settled, dropped or kept by close_control(), before
    /// the request is answered.
    ///
    /// Every other completion taken is served before the body returns: the
    /// controller has cleared their flags, so one left out would be lost,
    /// its endpoint waiting for ever. The walk stops at the last endpoint
    /// that reported.
    [[gnu::always_inline]] static void isr() {
        UsbEvents ev = Controller::take_events();
        if (ev.reset || ev.setup) {
            released_ = false;
            if (ev.reset) {
                on_reset();
            }
            if (ev.setup) {
                close_control(ev);
                on_setup(Controller::setup());
            }
            if (released_) {
                ev.in_done = static_cast<uint16_t>(ev.in_done & 1u);
                ev.out_done = static_cast<uint16_t>(ev.out_done & 1u);
            }
        }
        if (ev.suspend) {
            suspends_ = suspends_ + 1u;
        }
        if (ev.resume) {
            resumes_ = resumes_ + 1u;
        }
        uint16_t left = static_cast<uint16_t>(ev.in_done | ev.out_done);
        for (uint8_t n = 0; left != 0u; ++n, left = static_cast<uint16_t>(left >> 1)) {
            if ((ev.in_done & (1u << n)) != 0u) {
                if (n == 0u) {
                    ep0_in_done();
                } else {
                    (dispatch_in<Classes>(n) || ...);
                }
            }
            if ((ev.out_done & (1u << n)) != 0u) {
                const std::span<const uint8_t> data = Controller::out_data(n);
                if (n == 0u) {
                    ep0_out_done(data);
                } else {
                    (dispatch_out<Classes>(n, data) || ...);
                }
            }
        }
    }

    // ---- readbacks ---------------------------------------------------------------
    // Written by the ISR body, read anywhere as a snapshot. The counters
    // count since the program started and wrap at 2^32.
    static UsbDeviceState state() { return state_; }
    static bool configured() { return state_ == UsbDeviceState::configured; }
    static uint8_t address() { return address_; }
    static uint32_t resets() { return resets_; }
    static uint32_t setups() { return setups_; }
    static uint32_t stalls() { return stalls_; }
    static uint32_t suspends() { return suspends_; }
    static uint32_t resumes() { return resumes_; }
    static uint8_t last_request() { return last_request_; }

private:
    enum class Stage : uint8_t { idle, in_data, in_zlp, status_out, out_data, status_in };

    /// Inside isr(): every endpoint but zero gone, the classes told, and
    /// the pass's completions on them with it (isr() above).
    static void release_endpoints() {
        Controller::deconfigure_endpoints();
        (Classes::reset(), ...);
        released_ = true;
        claimed_ = false;
    }

    static void on_reset() {
        resets_ = resets_ + 1u;
        release_endpoints();
        Controller::set_address(0);
        address_ = 0;
        pending_address_ = 0xFF;
        pending_configured_ = false;
        state_ = UsbDeviceState::defaulted;
        stage_ = Stage::idle;
    }

    /// Inside isr(), a setup packet taken, before it is answered: what
    /// endpoint zero completed in the same pass. An IN is the request's
    /// before it, since nothing answers the new one until on_setup() runs:
    /// the status of an address or a data request is settled, which sends
    /// nothing, and any other is dropped, or the new answer's second packet
    /// would go out over the first. An empty OUT is the old request's status
    /// and is dropped, or it would pass for the new one's data. An OUT with
    /// bytes is kept for the new request: a controller may have taken its
    /// data into the buffer an abandoned request left offered (the contract
    /// above).
    static void close_control(UsbEvents& ev) {
        if (stage_ == Stage::status_in && (ev.in_done & 1u) != 0u) {
            ep0_in_done();
        }
        ev.in_done = static_cast<uint16_t>(ev.in_done & ~1u);
        if ((ev.out_done & 1u) != 0u && Controller::out_data(0).empty()) {
            ev.out_done = static_cast<uint16_t>(ev.out_done & ~1u);
        }
    }

    static void on_setup(const UsbSetup& s) {
        setups_ = setups_ + 1u;
        last_request_ = s.request;
        stage_ = Stage::idle;
        // A configuration whose status stage this setup packet followed
        // (close_control() settled one that went): a request that replaces
        // it drops it; any other shows the host moved on past it - the
        // status stage's handshake lost on the way - and makes it the
        // host's.
        if (pending_configured_ && !usb_replaces_configuration(s)) {
            state_ = UsbDeviceState::configured;
        }
        pending_configured_ = false;
        setup_ = s;
        UsbControlAnswer answer = UsbControlAnswer::stall();
        if (s.type() == UsbSetup::type_standard) {
            answer = standard(s);
        } else if (s.recipient() == UsbSetup::to_interface) {
            const uint8_t interface = static_cast<uint8_t>(s.index);
            (route_control<Classes>(interface, s, answer) || ...);
        } else if (s.recipient() == UsbSetup::to_endpoint) {
            const uint8_t address = static_cast<uint8_t>(s.index);
            (route_control_endpoint<Classes>(address, s, answer) || ...);
        }
        apply(answer, s);
    }

    static void apply(const UsbControlAnswer& a, const UsbSetup& s) {
        switch (a.kind) {
        case UsbControlAnswer::Kind::stall:
            stalls_ = stalls_ + 1u;
            Controller::stall(usb_ep_in(0), true);
            Controller::stall(usb_ep_out(0), true);
            stage_ = Stage::idle;
            return;
        case UsbControlAnswer::Kind::ack:
            stage_ = Stage::status_in;
            (void)Controller::submit_in(0, {});
            return;
        case UsbControlAnswer::Kind::send: {
            const size_t n = a.data.size() < s.length ? a.data.size() : s.length;
            tx_ = a.data.first(n);
            tx_sent_ = 0;
            // A zero-length packet closes a data stage shorter than asked
            // that ends on a packet boundary (chapter 8's rule).
            tx_zlp_ = n < s.length && (n % usb_full_speed_packet) == 0u;
            stage_ = Stage::in_data;
            send_chunk();
            return;
        }
        case UsbControlAnswer::Kind::receive:
            if (!s.device_to_host() && a.receive_length <= sizeof rx_ && a.receive_length <= s.length) {
                rx_expected_ = a.receive_length;
                rx_got_ = 0;
                stage_ = Stage::out_data;
                (void)Controller::submit_out(0, usb_full_speed_packet);
            } else {
                apply(UsbControlAnswer::stall(), s);
            }
            return;
        }
    }

    static void send_chunk() {
        const size_t left = tx_.size() - tx_sent_;
        const size_t n = left < usb_full_speed_packet ? left : usb_full_speed_packet;
        (void)Controller::submit_in(0, tx_.subspan(tx_sent_, n));
        tx_sent_ += n;
    }

    static void ep0_in_done() {
        switch (stage_) {
        case Stage::in_data:
            if (tx_sent_ < tx_.size()) {
                send_chunk();
            } else if (tx_zlp_) {
                tx_zlp_ = false;
                stage_ = Stage::in_zlp;
                (void)Controller::submit_in(0, {});
            } else {
                stage_ = Stage::status_out;
                (void)Controller::submit_out(0, usb_full_speed_packet);
            }
            return;
        case Stage::in_zlp:
            stage_ = Stage::status_out;
            (void)Controller::submit_out(0, usb_full_speed_packet);
            return;
        case Stage::status_in:
            // The status stage of an OUT request went: an address takes
            // effect now, at the old one the status travelled at.
            if (pending_address_ != 0xFFu) {
                address_ = pending_address_;
                pending_address_ = 0xFF;
                Controller::set_address(address_);
                state_ = address_ != 0u ? UsbDeviceState::addressed : UsbDeviceState::defaulted;
            }
            // and a configuration waiting for it is the host's now.
            if (pending_configured_) {
                pending_configured_ = false;
                state_ = UsbDeviceState::configured;
            }
            stage_ = Stage::idle;
            return;
        default:
            return;
        }
    }

    static void ep0_out_done(std::span<const uint8_t> data) {
        switch (stage_) {
        case Stage::out_data: {
            const size_t room = sizeof rx_ - rx_got_;
            const size_t n = data.size() < room ? data.size() : room;
            Controller::copy_out_data(rx_ + rx_got_, data.data(), n);
            rx_got_ += n;
            if (rx_got_ >= rx_expected_ || data.size() < usb_full_speed_packet) {
                const uint8_t interface = static_cast<uint8_t>(setup_.index);
                const std::span<const uint8_t> got(rx_, rx_got_);
                (route_control_data<Classes>(interface, setup_, got) || ...);
                stage_ = Stage::status_in;
                (void)Controller::submit_in(0, {});
            } else {
                (void)Controller::submit_out(0, usb_full_speed_packet);
            }
            return;
        }
        case Stage::status_out:
            stage_ = Stage::idle;
            return;
        default:
            return;
        }
    }

    // ---- the standard requests -----------------------------------------------------
    static UsbControlAnswer standard(const UsbSetup& s) {
        switch (s.request) {
        case UsbRequest::get_descriptor:
            return descriptor(static_cast<uint8_t>(s.value >> 8), static_cast<uint8_t>(s.value));
        case UsbRequest::set_address:
            if (s.value > 127u || state_ == UsbDeviceState::configured) {
                return UsbControlAnswer::stall();
            }
            pending_address_ = static_cast<uint8_t>(s.value);
            return UsbControlAnswer::ack();
        case UsbRequest::set_configuration:
            if (s.value == 0u) {
                release_endpoints();
                state_ = address_ != 0u ? UsbDeviceState::addressed : UsbDeviceState::defaulted;
                return UsbControlAnswer::ack();
            }
            if (s.value != 1u || state_ == UsbDeviceState::defaulted) {
                return UsbControlAnswer::stall();
            }
            // What the classes hold is released whatever the state reads: a
            // configuration answered and not yet CONFIGURED (its status stage
            // owed, or overtaken) holds its endpoints too, and a controller
            // that allocates per claim (the STM32F4's FIFO slices) would run
            // out under a second claim.
            if (claimed_) {
                release_endpoints();
            }
            released_ = true;   // nothing taken in this pass is the fresh endpoints'
            if (!(Classes::configure() && ...)) {
                // Refused - a class or the controller could not claim its
                // endpoints: everything released, and the device back to
                // addressed, so configured() never answers true over a
                // closed port (a SET_CONFIGURATION repeated over a
                // configured device included).
                release_endpoints();
                state_ = UsbDeviceState::addressed;
                return UsbControlAnswer::stall();
            }
            claimed_ = true;
            // Configured at the status stage (ep0_in_done()): until then
            // the device stays ADDRESSED.
            state_ = UsbDeviceState::addressed;
            pending_configured_ = true;
            return UsbControlAnswer::ack();
        case UsbRequest::get_configuration:
            scratch_[0] = state_ == UsbDeviceState::configured ? 1u : 0u;
            return UsbControlAnswer::send(std::span<const uint8_t>(scratch_, 1));
        case UsbRequest::get_status:
            scratch_[0] = 0;
            scratch_[1] = 0;
            if (s.recipient() == UsbSetup::to_endpoint) {
                scratch_[0] = Controller::stalled(static_cast<uint8_t>(s.index)) ? 1u : 0u;
            } else if (s.recipient() == UsbSetup::to_device) {
                scratch_[0] = (Descriptors::configuration[7] & 0x40u) != 0u ? 1u : 0u;   // self powered
            }
            return UsbControlAnswer::send(std::span<const uint8_t>(scratch_, 2));
        case UsbRequest::clear_feature:
        case UsbRequest::set_feature:
            if (s.recipient() == UsbSetup::to_endpoint && s.value == 0u) {   // ENDPOINT_HALT
                Controller::stall(static_cast<uint8_t>(s.index), s.request == UsbRequest::set_feature);
                return UsbControlAnswer::ack();
            }
            if (s.recipient() == UsbSetup::to_device && s.value == 1u) {   // DEVICE_REMOTE_WAKEUP: taken, not acted on
                return UsbControlAnswer::ack();
            }
            return UsbControlAnswer::stall();
        case UsbRequest::get_interface:
            scratch_[0] = 0;
            return UsbControlAnswer::send(std::span<const uint8_t>(scratch_, 1));
        case UsbRequest::set_interface:
            return s.value == 0u ? UsbControlAnswer::ack() : UsbControlAnswer::stall();
        default:
            return UsbControlAnswer::stall();
        }
    }

    static UsbControlAnswer descriptor(uint8_t type, uint8_t index) {
        switch (type) {
        case UsbDescriptorType::device:
            return UsbControlAnswer::send(std::span<const uint8_t>(Descriptors::device));
        case UsbDescriptorType::configuration:
            return index == 0u ? UsbControlAnswer::send(std::span<const uint8_t>(Descriptors::configuration))
                               : UsbControlAnswer::stall();
        case UsbDescriptorType::string: {
            const std::span<const uint8_t> s = Descriptors::string(index);
            return s.empty() ? UsbControlAnswer::stall() : UsbControlAnswer::send(s);
        }
        default:   // a device qualifier: a full-speed-only device stalls it, as chapter 9 says
            return UsbControlAnswer::stall();
        }
    }

    // ---- routing to the classes -------------------------------------------------------
    template <typename K>
    static bool route_control(uint8_t interface, const UsbSetup& s, UsbControlAnswer& out) {
        if (!K::owns_interface(interface)) {
            return false;
        }
        out = K::control(s);
        return true;
    }
    template <typename K>
    static bool route_control_endpoint(uint8_t address, const UsbSetup& s, UsbControlAnswer& out) {
        if (!K::owns_endpoint(address)) {
            return false;
        }
        out = K::control(s);
        return true;
    }
    template <typename K>
    static bool route_control_data(uint8_t interface, const UsbSetup& s, std::span<const uint8_t> data) {
        if (!K::owns_interface(interface)) {
            return false;
        }
        K::control_data(s, data);
        return true;
    }
    template <typename K>
    static bool dispatch_in(uint8_t number) {
        if (!K::owns_endpoint(usb_ep_in(number))) {
            return false;
        }
        K::in_done(number);
        return true;
    }
    template <typename K>
    static bool dispatch_out(uint8_t number, std::span<const uint8_t> data) {
        if (!K::owns_endpoint(usb_ep_out(number))) {
            return false;
        }
        K::out_done(number, data);
        return true;
    }

    // Read by the program, written by the ISR body: volatile, so a loop
    // waiting for the configured state sees it arrive.
    static inline volatile UsbDeviceState state_ = UsbDeviceState::detached;
    // stage_ and pending_address_ are the vector's, but start() writes
    // them from the program: volatile, so those stores are made.
    static inline volatile Stage stage_ = Stage::idle;
    static inline bool released_ = false;   // isr() and what it calls alone: this pass released the endpoints
    // The classes' endpoints are claimed (a configuration applied, not yet
    // released); the vector's, written by stop() from the program.
    static inline volatile bool claimed_ = false;
    static inline UsbSetup setup_{};
    static inline std::span<const uint8_t> tx_{};
    static inline size_t tx_sent_ = 0;
    static inline bool tx_zlp_ = false;
    static inline uint8_t rx_[usb_full_speed_packet]{};
    static inline size_t rx_expected_ = 0;
    static inline size_t rx_got_ = 0;
    static inline uint8_t scratch_[2]{};
    static inline volatile uint8_t address_ = 0;
    static inline volatile uint8_t pending_address_ = 0xFF;
    // SET_CONFIGURATION(1) answered, its status stage not yet taken; the
    // vector's, written by start() from the program as pending_address_ is.
    static inline volatile bool pending_configured_ = false;
    static inline volatile uint8_t last_request_ = 0;
    static inline volatile uint32_t resets_ = 0;
    static inline volatile uint32_t setups_ = 0;
    static inline volatile uint32_t stalls_ = 0;
    static inline volatile uint32_t suspends_ = 0;
    static inline volatile uint32_t resumes_ = 0;
};

} // namespace brio
