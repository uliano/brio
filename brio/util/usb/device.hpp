/*
 * usb/device.hpp
 *
 * The vocabulary of the USB device, target-independent: what the
 * specification's chapter 9 names (the setup packet and its fields, the
 * standard requests, the descriptor types, the endpoint addresses), the
 * descriptors as constexpr bytes a program glues together, a class's
 * answer to a control request (`UsbControlAnswer`), the concept a
 * program's descriptors meet (`UsbDeviceDescriptors`), and the host's
 * least gap before its next token (`usb_host_gap_ns`). The device itself
 * - an active object of the program's kernel over a family's endpoint
 * controller - is util/usb/usb_device.hpp's, and the serial port class
 * util/usb/cdc_port.hpp's; both read this file. docs/design/usb.md is the
 * design.
 *
 * The descriptors a program states, as the CDC port's programs write
 * them (docs/rp2040/usb.md and the other families' pages carry the
 * complete program):
 *
 *     using Port = brio::UsbCdcPort<brio::Usb, P>;
 *     struct Descriptors {
 *         static constexpr auto device = brio::usb_device_descriptor(
 *             {.vendor_id = 0x1209, .product_id = 0x0001, .device_class = 2});
 *         static constexpr auto configuration = brio::usb_concat(
 *             brio::usb_configuration_head(9 + Port::descriptor_bytes, Port::interface_count),
 *             Port::descriptors);
 *         static std::span<const uint8_t> string(uint8_t index);   // 0: the language list
 *     };
 *
 * Everything here is constexpr or a plain type: no context, no storage
 * of its own, nothing that waits or masks.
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
/// race when its window is shorter than this (ch32vx03/usb.hpp's
/// handover_closed(), and the pages of the STM32H5 and the STM32G0).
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

// ---- what a class answers, and what a program states ------------------------------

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

} // namespace brio
