// Host tests for the USB device stack (util/usb/device.hpp) and the CDC
// ACM class (util/usb/cdc.hpp) over the scripted controller
// (host/sim_usb.hpp): the test plays the host, one packet at a time.
// Run with: ctest --preset host

#define DOCTEST_CONFIG_IMPLEMENT_WITH_MAIN
#include <doctest.h>

#include <stdint.h>

#include <algorithm>
#include <vector>

#include "host/platform.hpp"
#include "host/sim_usb.hpp"
#include "util/usb/cdc.hpp"
#include "util/usb/device.hpp"

using namespace brio;

namespace {

using P = HostPlatform;
using Cdc = UsbCdcAcm<SimUsb, P, 0, 1, 2, 256, 256>;

struct Descriptors {
    static constexpr auto device = usb_device_descriptor({.vendor_id = 0x1209, .product_id = 0x0001, .device_class = 2});
    static constexpr auto configuration =
        usb_concat(usb_configuration_head(9 + Cdc::descriptor_bytes, Cdc::interface_count), Cdc::descriptors);
    static constexpr auto language = usb_language_descriptor();
    static constexpr auto manufacturer = usb_string_descriptor("brio");
    static constexpr auto product = usb_string_descriptor("host test");
    static std::span<const uint8_t> string(uint8_t index) {
        switch (index) {
        case 0: return language;
        case 1: return manufacturer;
        case 2: return product;
        default: return {};
        }
    }
};

using Device = UsbDevice<SimUsb, Descriptors, Cdc>;

struct Long {
    static constexpr auto device = Descriptors::device;
    static constexpr auto configuration = Descriptors::configuration;
    static constexpr auto s = usb_string_descriptor("0123456789012345678901234567890");
    static std::span<const uint8_t> string(uint8_t index) { return index == 1u ? std::span<const uint8_t>(s) : std::span<const uint8_t>{}; }
};
static_assert(Long::s.size() == 64u);

constexpr UsbSetup get_descriptor(uint8_t type, uint8_t index, uint16_t length) {
    return {0x80, UsbRequest::get_descriptor, static_cast<uint16_t>((type << 8) | index), 0, length};
}

/// A control read as the host does it: the setup, IN tokens until a
/// short packet, the OUT status stage. The bytes, and how many IN
/// tokens it took.
std::vector<uint8_t> control_read(const UsbSetup& s, uint32_t* tokens = nullptr) {
    SimUsb::host_setup(s);
    Device::isr();
    std::vector<uint8_t> got;
    uint32_t n = 0;
    for (;;) {
        const auto packet = SimUsb::host_in(0);
        ++n;
        if (!packet) {
            break;   // a stall or a NAK: the caller looks at the counters
        }
        Device::isr();
        got.insert(got.end(), packet->begin(), packet->end());
        if (packet->size() < 64u) {
            break;
        }
        if (got.size() >= s.length) {
            break;
        }
    }
    (void)SimUsb::host_out(0, {});   // the status stage
    Device::isr();
    if (tokens) {
        *tokens = n;
    }
    return got;
}

/// A control write (no data, or `data`): the setup, the OUT data stage
/// if any, the IN status stage. True when the status came.
bool control_write(const UsbSetup& s, std::span<const uint8_t> data = {}) {
    SimUsb::host_setup(s);
    Device::isr();
    if (!data.empty()) {
        if (!SimUsb::host_out(0, data)) {
            return false;
        }
        Device::isr();
    }
    const auto status = SimUsb::host_in(0);
    Device::isr();
    return status.has_value() && status->empty();
}

void fresh() {
    SimUsb::clear();
    Device::stop();
    Cdc::discard();   // the rings outlive a stop (the class's rule): a case starts them empty by hand
    Device::start();
    SimUsb::host_reset();
    Device::isr();
}

/// The whole enumeration as Linux does it, up to configured.
void enumerate() {
    fresh();
    (void)control_read(get_descriptor(UsbDescriptorType::device, 0, 64));
    REQUIRE(control_write({0x00, UsbRequest::set_address, 7, 0, 0}));
    (void)control_read(get_descriptor(UsbDescriptorType::configuration, 0, 255));
    REQUIRE(control_write({0x00, UsbRequest::set_configuration, 1, 0, 0}));
}

} // namespace

TEST_CASE("the device descriptor is read in one packet and the address takes effect after its status") {
    fresh();
    CHECK(Device::state() == UsbDeviceState::defaulted);
    CHECK(SimUsb::pulled_up);
    uint32_t tokens = 0;
    const auto d = control_read(get_descriptor(UsbDescriptorType::device, 0, 64), &tokens);
    CHECK(d.size() == 18u);
    CHECK(d[0] == 18u);
    CHECK(d[1] == UsbDescriptorType::device);
    CHECK(d[8] == 0x09);   // vendor id low byte
    CHECK(d[9] == 0x12);
    CHECK(d[4] == 2u);     // the communications class at the device level
    CHECK(tokens == 1u);

    SimUsb::host_setup({0x00, UsbRequest::set_address, 7, 0, 0});
    Device::isr();
    CHECK(SimUsb::address == 0u);   // not yet: the status has not gone
    const auto status = SimUsb::host_in(0);
    REQUIRE(status.has_value());
    CHECK(status->empty());
    Device::isr();
    CHECK(SimUsb::address == 7u);
    CHECK(Device::address() == 7u);
    CHECK(Device::state() == UsbDeviceState::addressed);
}

TEST_CASE("the configuration descriptor spans two packets and a full-length read ends without a zero-length packet") {
    fresh();
    const uint16_t total = static_cast<uint16_t>(Descriptors::configuration.size());
    CHECK(total == 9u + Cdc::descriptor_bytes);
    CHECK(total == 67u);
    // The head alone, as the host asks first.
    uint32_t tokens = 0;
    const auto head = control_read(get_descriptor(UsbDescriptorType::configuration, 0, 9), &tokens);
    CHECK(head.size() == 9u);
    CHECK((head[2] | (head[3] << 8)) == total);
    CHECK(head[4] == 2u);   // two interfaces
    CHECK(tokens == 1u);
    // Then the whole thing.
    const auto whole = control_read(get_descriptor(UsbDescriptorType::configuration, 0, 255), &tokens);
    CHECK(whole.size() == total);
    CHECK(tokens == 2u);   // 64 + 3
    CHECK(whole[9] == 9u);
    CHECK(whole[10] == UsbDescriptorType::interface);
    CHECK(whole[14] == 0x02);   // the communications class
    CHECK(whole[total - 7] == 7u);
    CHECK(whole[total - 5] == usb_ep_in(2));   // the last endpoint: the bulk IN
}

TEST_CASE("a data stage that ends on a packet boundary short of the request gets its zero-length packet") {
    fresh();
    // A string of 31 characters is a 64-byte descriptor: asked with
    // wLength 255, it is a full packet followed by an empty one.
    using Dev = UsbDevice<SimUsb, Long, Cdc>;
    SimUsb::clear();
    Dev::start();
    SimUsb::host_setup(get_descriptor(UsbDescriptorType::string, 1, 255));
    Dev::isr();
    const auto first = SimUsb::host_in(0);
    REQUIRE(first.has_value());
    CHECK(first->size() == 64u);
    Dev::isr();
    const auto second = SimUsb::host_in(0);
    REQUIRE(second.has_value());
    CHECK(second->empty());
    Dev::isr();
    CHECK(SimUsb::out_armed(0));   // the status stage awaited
    CHECK(SimUsb::host_out(0, {}));
    Dev::isr();
    // The same string asked with wLength 64 exactly: no zero-length packet.
    SimUsb::host_setup(get_descriptor(UsbDescriptorType::string, 1, 64));
    Dev::isr();
    (void)SimUsb::host_in(0);
    Dev::isr();
    CHECK(!SimUsb::in_offered(0));
    CHECK(SimUsb::out_armed(0));
    Dev::stop();
}

TEST_CASE("strings: the language list, the two strings, and an index the device has not stalls") {
    fresh();
    const auto lang = control_read(get_descriptor(UsbDescriptorType::string, 0, 255));
    CHECK(lang.size() == 4u);
    CHECK(lang[2] == 0x09);
    CHECK(lang[3] == 0x04);
    const auto product = control_read(get_descriptor(UsbDescriptorType::string, 2, 255));
    CHECK(product.size() == 2u + 2u * 9u);
    CHECK(product[2] == 'h');
    CHECK(product[3] == 0u);
    const uint32_t stalls_before = Device::stalls();
    SimUsb::host_setup(get_descriptor(UsbDescriptorType::string, 9, 255));
    Device::isr();
    CHECK(Device::stalls() == stalls_before + 1u);
    CHECK(!SimUsb::host_in(0).has_value());
    CHECK(SimUsb::host_saw_stalls == 1u);
    // A device qualifier: a full-speed device stalls it.
    SimUsb::host_setup(get_descriptor(UsbDescriptorType::device_qualifier, 0, 10));
    Device::isr();
    CHECK(Device::stalls() == stalls_before + 2u);
    // The next setup clears the stall.
    const auto d = control_read(get_descriptor(UsbDescriptorType::device, 0, 18));
    CHECK(d.size() == 18u);
}

TEST_CASE("set configuration claims the class's three endpoints and arms the bulk OUT; configuration 2 stalls; 0 unconfigures") {
    enumerate();
    CHECK(Device::configured());
    CHECK(Cdc::configured());
    CHECK(SimUsb::configured_count == 3u);
    CHECK(SimUsb::in_[1].type == UsbEndpointType::interrupt);
    CHECK(SimUsb::out_[2].type == UsbEndpointType::bulk);
    CHECK(SimUsb::in_[2].type == UsbEndpointType::bulk);
    CHECK(SimUsb::out_armed(2));
    CHECK(!SimUsb::in_offered(2));

    const auto conf = control_read({0x80, UsbRequest::get_configuration, 0, 0, 1});
    CHECK(conf.size() == 1u);
    CHECK(conf[0] == 1u);

    const uint32_t stalls_before = Device::stalls();
    SimUsb::host_setup({0x00, UsbRequest::set_configuration, 2, 0, 0});
    Device::isr();
    CHECK(Device::stalls() == stalls_before + 1u);
    CHECK(Device::configured());   // untouched by a refused request

    REQUIRE(control_write({0x00, UsbRequest::set_configuration, 0, 0, 0}));
    CHECK(!Device::configured());
    CHECK(Device::state() == UsbDeviceState::addressed);
    CHECK(!Cdc::configured());
    CHECK(SimUsb::deconfigures >= 1u);
}

TEST_CASE("configured() turns true once the host has taken SET_CONFIGURATION's status stage") {
    fresh();
    (void)control_read(get_descriptor(UsbDescriptorType::device, 0, 64));
    REQUIRE(control_write({0x00, UsbRequest::set_address, 7, 0, 0}));
    (void)control_read(get_descriptor(UsbDescriptorType::configuration, 0, 255));
    // Answered: the class configured, its endpoints armed, the device still
    // ADDRESSED until the status stage goes.
    SimUsb::host_setup({0x00, UsbRequest::set_configuration, 1, 0, 0});
    Device::isr();
    CHECK(Cdc::configured());
    CHECK(SimUsb::out_armed(2));
    CHECK(!Device::configured());
    CHECK(Device::state() == UsbDeviceState::addressed);
    const auto status = SimUsb::host_in(0);
    REQUIRE(status.has_value());
    CHECK(status->empty());
    Device::isr();
    CHECK(Device::configured());
    // The status stage's handshake lost: the device never sees its IN taken,
    // the host moves on to another request - which makes the configuration
    // the host's.
    SimUsb::host_setup({0x00, UsbRequest::set_configuration, 1, 0, 0});
    Device::isr();
    CHECK(!Device::configured());
    (void)control_read(get_descriptor(UsbDescriptorType::device, 0, 18));
    CHECK(Device::configured());
    // A configuration followed by a request that replaces it is dropped: a
    // repeated SET_CONFIGURATION, then a SET_ADDRESS.
    SimUsb::host_setup({0x00, UsbRequest::set_configuration, 1, 0, 0});
    Device::isr();
    SimUsb::host_setup({0x00, UsbRequest::set_configuration, 1, 0, 0});
    Device::isr();
    CHECK(!Device::configured());
    SimUsb::host_setup({0x00, UsbRequest::set_address, 9, 0, 0});
    Device::isr();
    CHECK(!Device::configured());
    CHECK(Device::state() == UsbDeviceState::addressed);
    // The status taken in one pass with the next request: it went first.
    SimUsb::host_setup({0x00, UsbRequest::set_configuration, 1, 0, 0});
    Device::isr();
    REQUIRE(SimUsb::host_in(0).has_value());
    SimUsb::host_setup(get_descriptor(UsbDescriptorType::device, 0, 18));
    Device::isr();
    CHECK(Device::configured());
    // A bus reset between the answer and the status stage leaves it DEFAULT.
    enumerate();
    SimUsb::host_setup({0x00, UsbRequest::set_configuration, 1, 0, 0});
    Device::isr();
    SimUsb::host_reset();
    Device::isr();
    CHECK(Device::state() == UsbDeviceState::defaulted);
}

TEST_CASE("a configuration answered and not yet the host's is released before the next one claims") {
    // The controller allocates an IN FIFO slice per claim (SimUsb, as the
    // STM32F4's): a configuration whose endpoints were not released first
    // runs out of slices and the request stalls.
    fresh();
    (void)control_read(get_descriptor(UsbDescriptorType::device, 0, 64));
    REQUIRE(control_write({0x00, UsbRequest::set_address, 7, 0, 0}));
    // Three SET_CONFIGURATION(1) in a row, each overtaken before its status
    // stage by the next: the device reads ADDRESSED throughout, its classes'
    // endpoints claimed.
    const uint32_t stalls0 = Device::stalls();
    for (int i = 0; i < 3; ++i) {
        SimUsb::host_setup({0x00, UsbRequest::set_configuration, 1, 0, 0});
        Device::isr();
        CHECK(Device::state() == UsbDeviceState::addressed);
    }
    REQUIRE(control_write({0x00, UsbRequest::set_configuration, 1, 0, 0}));
    CHECK(Device::configured());
    CHECK(Device::stalls() == stalls0);
    CHECK(SimUsb::claims_over_live == 0u);
    CHECK(SimUsb::in_slices == 2u);
    // And a configuration repeated once configured, the same way.
    REQUIRE(control_write({0x00, UsbRequest::set_configuration, 1, 0, 0}));
    REQUIRE(control_write({0x00, UsbRequest::set_configuration, 1, 0, 0}));
    CHECK(Device::configured());
    CHECK(SimUsb::claims_over_live == 0u);
    CHECK(Device::stalls() == stalls0);
}

TEST_CASE("a class that cannot claim its endpoints makes SET_CONFIGURATION stall") {
    fresh();
    (void)control_read(get_descriptor(UsbDescriptorType::device, 0, 64));
    REQUIRE(control_write({0x00, UsbRequest::set_address, 3, 0, 0}));
    SimUsb::refuse_configure = true;
    const uint32_t stalls_before = Device::stalls();
    SimUsb::host_setup({0x00, UsbRequest::set_configuration, 1, 0, 0});
    Device::isr();
    CHECK(Device::stalls() == stalls_before + 1u);
    CHECK(!Device::configured());
    SimUsb::refuse_configure = false;
}

TEST_CASE("a SET_CONFIGURATION repeated over a configured device that cannot claim its endpoints leaves it addressed, not configured over a closed port") {
    enumerate();
    REQUIRE(Device::configured());
    SimUsb::refuse_configure = true;
    const uint32_t stalls_before = Device::stalls();
    SimUsb::host_setup({0x00, UsbRequest::set_configuration, 1, 0, 0});
    Device::isr();
    CHECK(Device::stalls() == stalls_before + 1u);
    CHECK(!Cdc::configured());
    CHECK(!Device::configured());
    CHECK(Device::state() == UsbDeviceState::addressed);
    SimUsb::refuse_configure = false;
}

TEST_CASE("the CDC requests: the line coding both ways through a data stage, the control line state, a break") {
    enumerate();
    const uint8_t coding[7] = {0x00, 0xC2, 0x01, 0x00, 0, 0, 8};   // 115200 8N1
    REQUIRE(control_write({0x21, UsbCdcRequest::set_line_coding, 0, 0, 7}, coding));
    CHECK(Cdc::line_coding().baud == 115200u);
    CHECK(Cdc::line_coding().data_bits == 8u);
    CHECK(Cdc::coding_changes() == 1u);
    const uint8_t other[7] = {0x80, 0x25, 0x00, 0x00, 2, 2, 7};   // 9600 7E2
    REQUIRE(control_write({0x21, UsbCdcRequest::set_line_coding, 0, 0, 7}, other));
    CHECK(Cdc::line_coding().baud == 9600u);
    CHECK(Cdc::line_coding().stop_bits == 2u);
    CHECK(Cdc::line_coding().parity == 2u);
    CHECK(Cdc::line_coding().data_bits == 7u);

    const auto back = control_read({0xA1, UsbCdcRequest::get_line_coding, 0, 0, 7});
    REQUIRE(back.size() == 7u);
    CHECK(back[0] == 0x80);
    CHECK(back[1] == 0x25);
    CHECK(back[6] == 7u);

    CHECK(!Cdc::dtr());
    REQUIRE(control_write({0x21, UsbCdcRequest::set_control_line_state, 0x0003, 0, 0}));
    CHECK(Cdc::dtr());
    CHECK(Cdc::rts());
    REQUIRE(control_write({0x21, UsbCdcRequest::set_control_line_state, 0x0000, 0, 0}));
    CHECK(!Cdc::dtr());
    CHECK(Cdc::line_state_changes() == 2u);
    REQUIRE(control_write({0x21, UsbCdcRequest::send_break, 0xFFFF, 0, 0}));
    CHECK(Cdc::breaks() == 1u);

    // A class request to an interface nobody owns stalls.
    const uint32_t stalls_before = Device::stalls();
    SimUsb::host_setup({0x21, UsbCdcRequest::set_control_line_state, 0, 5, 0});
    Device::isr();
    CHECK(Device::stalls() == stalls_before + 1u);
}

TEST_CASE("bytes from the host land in the receive ring, and the endpoint is re-armed only while a packet fits") {
    enumerate();
    std::vector<uint8_t> packet(64);
    for (uint32_t i = 0; i < 64u; ++i) {
        packet[i] = static_cast<uint8_t>(i);
    }
    REQUIRE(SimUsb::host_out(2, packet));
    Device::isr();
    CHECK(Cdc::rx_bytes() == 64u);
    CHECK(SimUsb::out_armed(2));   // room for more
    // The ring holds one byte short of its size: two more packets leave
    // 63 bytes of room, less than a packet, and the endpoint stays
    // unarmed - the fourth packet is NAKed.
    static_assert(Cdc::rx_capacity() == 255u);
    REQUIRE(SimUsb::host_out(2, packet));
    Device::isr();
    REQUIRE(SimUsb::host_out(2, packet));
    Device::isr();
    CHECK(Cdc::rx_bytes() == 192u);
    CHECK(!SimUsb::out_armed(2));
    CHECK(!SimUsb::host_out(2, packet));
    CHECK(Cdc::rx_overruns() == 0u);
    // Reading frees the room: one byte makes a packet fit and the
    // endpoint is armed again.
    uint8_t b = 0;
    REQUIRE(Cdc::read_byte(b));
    CHECK(b == 0u);
    CHECK(SimUsb::out_armed(2));
    REQUIRE(SimUsb::host_out(2, packet));
    Device::isr();
    CHECK(Cdc::rx_bytes() == 256u);
    CHECK(!SimUsb::out_armed(2));
    for (uint32_t i = 1; i < 64u; ++i) {
        REQUIRE(Cdc::read_byte(b));
        CHECK(b == static_cast<uint8_t>(i));
    }
    CHECK(!SimUsb::out_armed(2));   // 64 read of 255 held: 63 bytes of room
    REQUIRE(Cdc::read_byte(b));
    CHECK(b == 0u);   // the second packet's first byte
    CHECK(SimUsb::out_armed(2));
    REQUIRE(SimUsb::host_out(2, std::span<const uint8_t>(packet.data(), 5)));
    Device::isr();
    CHECK(Cdc::rx_bytes() == 261u);
}

TEST_CASE("the receive ring lent in place: consume() frees the room and re-arms the endpoint as read_byte() does") {
    static_assert(SpanSource<Cdc> && BulkSink<Cdc>);
    enumerate();
    std::vector<uint8_t> packet(64);
    for (uint32_t i = 0; i < 64u; ++i) {
        packet[i] = static_cast<uint8_t>(0x40u + i);
    }
    for (int k = 0; k < 3; ++k) {
        REQUIRE(SimUsb::host_out(2, packet));
        Device::isr();
    }
    CHECK(!SimUsb::out_armed(2));   // 192 held of 255: no packet's room
    std::span<const uint8_t> run = Cdc::read_span();
    REQUIRE(run.size() == 192u);
    CHECK(run[0] == 0x40u);
    CHECK(run[191] == 0x7Fu);
    Cdc::consume(0);   // nothing released, nothing armed
    CHECK(!SimUsb::out_armed(2));
    Cdc::consume(1);   // one byte makes a packet fit again
    CHECK(SimUsb::out_armed(2));
    run = Cdc::read_span();
    REQUIRE(run.size() == 191u);
    CHECK(run[0] == 0x41u);
    Cdc::consume(1000);   // clamped to what is queued
    CHECK(Cdc::read_span().empty());
    uint8_t b = 0;
    CHECK(!Cdc::read_byte(b));
}

TEST_CASE("bytes written go out as packets: the first kicks the endpoint, completions drain the ring, a full run ends with a zero-length packet") {
    enumerate();
    CHECK(Cdc::tx_idle());
    REQUIRE(Cdc::write_byte('A'));
    CHECK(!Cdc::tx_idle());
    CHECK(SimUsb::in_offered(2));
    REQUIRE(Cdc::write_byte('B'));   // queued behind the packet in flight
    auto p = SimUsb::host_in(2);
    REQUIRE(p.has_value());
    CHECK(p->size() == 1u);
    CHECK((*p)[0] == 'A');
    Device::isr();   // the completion sends the next packet
    p = SimUsb::host_in(2);
    REQUIRE(p.has_value());
    CHECK(p->size() == 1u);
    CHECK((*p)[0] == 'B');
    Device::isr();
    CHECK(!SimUsb::in_offered(2));
    CHECK(Cdc::tx_idle());

    // Exactly 64 bytes as one write: one full packet, then an empty one.
    std::vector<uint8_t> run(100);
    for (uint32_t i = 0; i < 100u; ++i) {
        run[i] = static_cast<uint8_t>(i);
    }
    CHECK(Cdc::write_bulk(std::span<const uint8_t>(run.data(), 64)) == 64u);
    p = SimUsb::host_in(2);
    REQUIRE(p.has_value());
    CHECK(p->size() == 64u);
    Device::isr();
    p = SimUsb::host_in(2);
    REQUIRE(p.has_value());
    CHECK(p->empty());
    Device::isr();
    CHECK(!SimUsb::in_offered(2));
    CHECK(Cdc::tx_bytes() == 66u);

    // 100 bytes: 64 + 36, no empty packet.
    CHECK(Cdc::write_bulk(std::span<const uint8_t>(run.data(), 100)) == 100u);
    p = SimUsb::host_in(2);
    REQUIRE(p.has_value());
    CHECK(p->size() == 64u);
    Device::isr();
    p = SimUsb::host_in(2);
    REQUIRE(p.has_value());
    CHECK(p->size() == 36u);
    Device::isr();
    CHECK(!SimUsb::in_offered(2));
    CHECK(Cdc::tx_idle());

    // A full ring refuses the byte that does not fit, like a UART's: the
    // first byte left at the kick as a packet of its own, the ring
    // holds the rest.
    uint32_t accepted = 0;
    while (Cdc::write_byte(0x55)) {
        ++accepted;
    }
    CHECK(accepted == 1u + Cdc::tx_capacity());
    CHECK(SimUsb::double_submits == 0u);
    // A run into the full ring takes nothing and kicks nothing.
    CHECK(Cdc::write_bulk(std::span<const uint8_t>(run.data(), 10)) == 0u);
    CHECK(SimUsb::double_submits == 0u);
}

TEST_CASE("the transmit room: none unconfigured, the ring's less what it holds, a packet back at each completion; the edge told once") {
    fresh();
    (void)Cdc::tx_drained();   // whatever an earlier case left standing
    CHECK(Cdc::tx_room() == 0u);   // write_bulk() refuses everything before the host configures
    CHECK_FALSE(Cdc::tx_drained());

    // The configuration finds the ring empty: the room goes from none to
    // the whole ring, and that is the edge.
    enumerate();
    CHECK(Cdc::tx_room() == Cdc::tx_capacity());
    CHECK(Cdc::tx_drained());
    CHECK_FALSE(Cdc::tx_drained());

    // 100 bytes: the kick gathers the first packet out of the ring at
    // once, so the room falls by what is left in it.
    std::vector<uint8_t> run(100);
    for (uint32_t i = 0; i < 100u; ++i) {
        run[i] = static_cast<uint8_t>(i);
    }
    REQUIRE(Cdc::write_bulk(std::span<const uint8_t>(run.data(), 100)) == 100u);
    CHECK(Cdc::tx_room() == Cdc::tx_capacity() - 36u);
    CHECK_FALSE(Cdc::tx_drained());

    // The first completion gathers the rest: the room is whole again,
    // but a packet is still to go - no edge until it has.
    auto p = SimUsb::host_in(2);
    REQUIRE(p.has_value());
    CHECK(p->size() == 64u);
    Device::isr();
    CHECK(Cdc::tx_room() == Cdc::tx_capacity());
    CHECK_FALSE(Cdc::tx_drained());
    p = SimUsb::host_in(2);
    REQUIRE(p.has_value());
    CHECK(p->size() == 36u);
    Device::isr();
    CHECK(Cdc::tx_drained());   // the IN completion with nothing left to send
    CHECK_FALSE(Cdc::tx_drained());

    // A run that ends on a full packet: the edge comes with that packet's
    // completion, and the zero-length packet behind it raises a spare one.
    REQUIRE(Cdc::write_bulk(std::span<const uint8_t>(run.data(), 64)) == 64u);
    p = SimUsb::host_in(2);
    REQUIRE(p.has_value());
    CHECK(p->size() == 64u);
    Device::isr();
    CHECK(Cdc::tx_drained());
    p = SimUsb::host_in(2);
    REQUIRE(p.has_value());
    CHECK(p->empty());
    Device::isr();
    CHECK(Cdc::tx_drained());   // the spare edge
    CHECK_FALSE(Cdc::tx_drained());

    // A bus reset unconfigures: no room until the host configures again.
    SimUsb::host_reset();
    Device::isr();
    CHECK(Cdc::tx_room() == 0u);
}

TEST_CASE("unconfigured, the transport refuses bytes; a bus reset unconfigures and the stack recovers") {
    fresh();
    CHECK(!Cdc::write_byte('x'));
    enumerate();
    REQUIRE(Cdc::write_byte('x'));
    SimUsb::host_reset();
    Device::isr();
    CHECK(Device::resets() >= 1u);
    CHECK(Device::state() == UsbDeviceState::defaulted);
    CHECK(Device::address() == 0u);
    CHECK(SimUsb::address == 0u);
    CHECK(!Cdc::configured());
    CHECK(Cdc::tx_idle());   // 'x' had been popped for the packet the reset took: nothing is queued
    (void)control_read(get_descriptor(UsbDescriptorType::device, 0, 64));
    REQUIRE(control_write({0x00, UsbRequest::set_address, 9, 0, 0}));
    REQUIRE(control_write({0x00, UsbRequest::set_configuration, 1, 0, 0}));
    CHECK(Device::configured());
    CHECK(Device::address() == 9u);
}

TEST_CASE("a bus reset loses the packet in flight and no byte of either ring: the queue leaves at the next configuration, the received bytes stay readable") {
    enumerate();
    // 'x' goes into the packet in flight; 70 more queue behind it.
    REQUIRE(Cdc::write_byte('x'));
    std::vector<uint8_t> run(70);
    for (uint32_t i = 0; i < 70u; ++i) {
        run[i] = static_cast<uint8_t>(0x30u + i);
    }
    REQUIRE(Cdc::write_bulk(run) == 70u);
    CHECK(!Cdc::tx_idle());
    // 64 bytes from the host, 10 of them read.
    std::vector<uint8_t> packet(64);
    for (uint32_t i = 0; i < 64u; ++i) {
        packet[i] = static_cast<uint8_t>(0x80u + i);
    }
    REQUIRE(SimUsb::host_out(2, packet));
    Device::isr();
    uint8_t b = 0;
    for (uint32_t i = 0; i < 10u; ++i) {
        REQUIRE(Cdc::read_byte(b));
        CHECK(b == static_cast<uint8_t>(0x80u + i));
    }
    const std::span<const uint8_t> lent = Cdc::read_span();
    REQUIRE(lent.size() == 54u);

    SimUsb::host_reset();
    Device::isr();
    CHECK(!Cdc::configured());
    CHECK(!SimUsb::in_offered(2));   // the controller's packet ('x') is gone with the endpoint
    CHECK(!Cdc::tx_idle());          // the 70 queued behind it are still queued
    CHECK(Cdc::read_span().size() == 54u);   // the span lent before the reset still stands
    CHECK(Cdc::read_span().data() == lent.data());
    CHECK(!Cdc::dtr());

    // The host enumerates again: the queue is offered as soon as the port
    // is configured, 64 bytes and then 6, no write needed.
    (void)control_read(get_descriptor(UsbDescriptorType::device, 0, 64));
    REQUIRE(control_write({0x00, UsbRequest::set_address, 9, 0, 0}));
    REQUIRE(control_write({0x00, UsbRequest::set_configuration, 1, 0, 0}));
    CHECK(Cdc::configured());
    CHECK(SimUsb::in_offered(2));
    auto p = SimUsb::host_in(2);
    REQUIRE(p.has_value());
    REQUIRE(p->size() == 64u);
    CHECK((*p)[0] == 0x30u);
    CHECK((*p)[63] == 0x30u + 63u);
    Device::isr();
    p = SimUsb::host_in(2);
    REQUIRE(p.has_value());
    REQUIRE(p->size() == 6u);
    CHECK((*p)[5] == 0x30u + 69u);
    Device::isr();
    CHECK(Cdc::tx_idle());
    // The received bytes read on, in order, across the reset.
    for (uint32_t i = 10; i < 64u; ++i) {
        REQUIRE(Cdc::read_byte(b));
        CHECK(b == static_cast<uint8_t>(0x80u + i));
    }
    CHECK(!Cdc::read_byte(b));
    // stop() then start() keep the queue too: 'y' in the controller's
    // packet is lost with the endpoint, 'z' queued behind it is offered
    // alone at the next configuration.
    REQUIRE(Cdc::write_byte('y'));
    REQUIRE(Cdc::write_byte('z'));
    CHECK(SimUsb::in_offered(2));
    Device::stop();
    CHECK(!SimUsb::pulled_up);
    CHECK(!Cdc::configured());
    CHECK(!Cdc::tx_idle());
    Device::start();
    SimUsb::host_reset();
    Device::isr();
    (void)control_read(get_descriptor(UsbDescriptorType::device, 0, 64));
    REQUIRE(control_write({0x00, UsbRequest::set_address, 3, 0, 0}));
    REQUIRE(control_write({0x00, UsbRequest::set_configuration, 1, 0, 0}));
    p = SimUsb::host_in(2);
    REQUIRE(p.has_value());
    REQUIRE(p->size() == 1u);
    CHECK((*p)[0] == 'z');
    Device::isr();
    CHECK(Cdc::tx_idle());
}

TEST_CASE("the standard odds and ends: status, endpoint halt through the feature requests, interface, unknown request") {
    enumerate();
    auto st = control_read({0x80, UsbRequest::get_status, 0, 0, 2});
    REQUIRE(st.size() == 2u);
    CHECK(st[0] == 0u);   // bus powered, no remote wakeup
    st = control_read({0x82, UsbRequest::get_status, 0, usb_ep_in(2), 2});
    REQUIRE(st.size() == 2u);
    CHECK(st[0] == 0u);
    REQUIRE(control_write({0x02, UsbRequest::set_feature, 0, usb_ep_in(2), 0}));   // ENDPOINT_HALT
    CHECK(SimUsb::stalled(usb_ep_in(2)));
    st = control_read({0x82, UsbRequest::get_status, 0, usb_ep_in(2), 2});
    CHECK(st[0] == 1u);
    REQUIRE(control_write({0x02, UsbRequest::clear_feature, 0, usb_ep_in(2), 0}));
    CHECK(!SimUsb::stalled(usb_ep_in(2)));
    const auto alt = control_read({0x81, UsbRequest::get_interface, 0, 1, 1});
    REQUIRE(alt.size() == 1u);
    CHECK(alt[0] == 0u);
    REQUIRE(control_write({0x01, UsbRequest::set_interface, 0, 1, 0}));
    const uint32_t stalls_before = Device::stalls();
    SimUsb::host_setup({0x01, UsbRequest::set_interface, 1, 1, 0});
    Device::isr();
    CHECK(Device::stalls() == stalls_before + 1u);
    SimUsb::host_setup({0x00, 0x42, 0, 0, 0});   // no such standard request
    Device::isr();
    CHECK(Device::stalls() == stalls_before + 2u);
    SimUsb::host_suspend();
    SimUsb::host_resume();
    Device::isr();
    CHECK(Device::suspends() == 1u);
    CHECK(Device::resumes() == 1u);
}

namespace {

// The bulk pair on two numbers (the class's `ep_data_in`): OUT 2, IN 3.
using SplitCdc = UsbCdcAcm<SimUsb, P, 0, 1, 2, 256, 256, 3>;
struct SplitDescriptors {
    static constexpr auto device = Descriptors::device;
    static constexpr auto configuration = usb_concat(
        usb_configuration_head(9 + SplitCdc::descriptor_bytes, SplitCdc::interface_count), SplitCdc::descriptors);
    static std::span<const uint8_t> string(uint8_t index) { return Descriptors::string(index); }
};
using SplitDevice = UsbDevice<SimUsb, SplitDescriptors, SplitCdc>;

}  // namespace

TEST_CASE("the bulk IN on its own number: declared, claimed, and the bytes written go out on it") {
    SimUsb::clear();
    Device::stop();
    SplitDevice::stop();
    SplitCdc::discard();
    SplitDevice::start();
    SimUsb::host_reset();
    SplitDevice::isr();
    SimUsb::host_setup({0x00, UsbRequest::set_address, 9, 0, 0});
    SplitDevice::isr();
    REQUIRE(SimUsb::host_in(0).has_value());
    SplitDevice::isr();
    SimUsb::host_setup({0x00, UsbRequest::set_configuration, 1, 0, 0});
    SplitDevice::isr();
    REQUIRE(SimUsb::host_in(0).has_value());
    SplitDevice::isr();
    REQUIRE(SplitCdc::configured());
    // The data interface's two endpoint descriptors: OUT 2 and IN 3, both bulk.
    const auto& c = SplitDescriptors::configuration;
    CHECK(c[c.size() - 14 + 2] == 0x02u);
    CHECK(c[c.size() - 7 + 2] == 0x83u);
    CHECK(SplitCdc::owns_endpoint(usb_ep_in(3)));
    CHECK(!SplitCdc::owns_endpoint(usb_ep_in(2)));
    CHECK(SplitCdc::owns_endpoint(usb_ep_out(2)));
    // Written bytes leave on IN 3; IN 2 has nothing.
    const uint8_t hello[5] = {'h', 'e', 'l', 'l', 'o'};
    CHECK(SplitCdc::write_bulk(hello) == 5u);
    CHECK(!SimUsb::host_in(2).has_value());
    const auto packet = SimUsb::host_in(3);
    REQUIRE(packet.has_value());
    CHECK(packet->size() == 5u);
    SplitDevice::isr();
    CHECK(SplitCdc::tx_idle());
    // Bytes from the host arrive on OUT 2 as before.
    REQUIRE(SimUsb::host_out(2, hello));
    SplitDevice::isr();
    CHECK(SplitCdc::rx_bytes() == 5u);
    SplitDevice::stop();
}

// ---- the rings' wrap, and the program side's claim --------------------------------

namespace {

/// The host platform with an interrupt that can land where a guard opens
/// the door to one: `pending` runs as the outermost guard of the
/// `after`-th drop from its arming closes, once.
struct InterruptedPlatform : HostPlatform {
    static inline void (*pending)() = nullptr;
    static inline uint32_t after = 0;
    class CriticalSection : public HostPlatform::CriticalSection {
    public:
        ~CriticalSection() {
            if (depth == 1u && pending != nullptr && --after == 0u) {
                void (*const isr)() = pending;
                pending = nullptr;
                isr();
            }
        }
    };
    static void arm(uint32_t drops, void (*isr)()) {
        after = drops;
        pending = isr;
    }
};

// Rings of 128 and 64 storage slots: every size the wrap takes is reached
// in a few packets.
using WrapCdc = UsbCdcAcm<SimUsb, InterruptedPlatform, 0, 1, 2, 128, 64>;
struct WrapDescriptors {
    static constexpr auto device = Descriptors::device;
    static constexpr auto configuration = usb_concat(
        usb_configuration_head(9 + WrapCdc::descriptor_bytes, WrapCdc::interface_count), WrapCdc::descriptors);
    static std::span<const uint8_t> string(uint8_t index) { return Descriptors::string(index); }
};
using WrapDevice = UsbDevice<SimUsb, WrapDescriptors, WrapCdc>;

void wrap_request(uint8_t request, uint16_t value) {
    SimUsb::host_setup({0x00, request, value, 0, 0});
    WrapDevice::isr();
    (void)SimUsb::host_in(0);
    WrapDevice::isr();
}

/// What a host does after a bus reset, up to CONFIGURED.
void wrap_configure() {
    wrap_request(UsbRequest::set_address, 5);
    wrap_request(UsbRequest::set_configuration, 1);
}

void wrap_enumerate() {
    InterruptedPlatform::pending = nullptr;
    SimUsb::clear();
    WrapDevice::stop();
    WrapCdc::discard();
    WrapDevice::start();
    SimUsb::host_reset();
    WrapDevice::isr();
    wrap_configure();
    REQUIRE(WrapCdc::configured());
    (void)WrapCdc::tx_drained();
}

std::vector<uint8_t> counting(uint32_t n, uint8_t& next) {
    std::vector<uint8_t> v(n);
    for (uint8_t& b : v) {
        b = next++;
    }
    return v;
}

/// The transmit ring's indices at `at` with nothing queued and nothing in
/// flight, the port configured.
void wrap_tx_at(uint32_t at) {
    wrap_enumerate();
    if (at == 0u) {
        return;
    }
    uint8_t zero = 0;
    REQUIRE(WrapCdc::write_bulk(counting(at, zero)) == at);
    REQUIRE(SimUsb::host_in(2).has_value());
    WrapDevice::isr();
    REQUIRE(WrapCdc::tx_idle());
    (void)WrapCdc::tx_drained();   // that run's own edge
}

}  // namespace

TEST_CASE("packets across the end of the rings' storage: every byte in order, both ways, at every alignment") {
    // OUT: packets of every size from 1 to 64, read back whole. The 64 sizes
    // move the receive ring's head through 2080 slots, sixteen laps and more.
    wrap_enumerate();
    uint8_t next = 0;
    uint8_t expected = 0;
    for (uint32_t size = 1; size <= 64u; ++size) {
        const std::vector<uint8_t> packet = counting(size, next);
        REQUIRE(SimUsb::host_out(2, packet));
        WrapDevice::isr();
        uint8_t b = 0;
        for (uint32_t i = 0; i < size; ++i) {
            REQUIRE(WrapCdc::read_byte(b));
            REQUIRE(b == expected);
            ++expected;
        }
        REQUIRE(!WrapCdc::read_byte(b));
    }
    CHECK(WrapCdc::rx_overruns() == 0u);

    // IN: from every start of the transmit ring, a run of 63 (the ring's
    // whole capacity) leaves as one packet whose bytes are in order, wrapped
    // or not; the next run leaves from the interrupt side the same way.
    for (uint32_t at = 0; at < 64u; ++at) {
        wrap_tx_at(at);
        uint8_t out = 0;
        REQUIRE(WrapCdc::write_bulk(counting(63, out)) == 63u);
        REQUIRE(WrapCdc::tx_room() == WrapCdc::tx_capacity());   // the controller has them, the ring is empty
        REQUIRE(WrapCdc::write_bulk(counting(63, out)) == 63u);  // queued behind the packet in flight
        uint8_t want = 0;
        for (int k = 0; k < 2; ++k) {
            const auto p = SimUsb::host_in(2);
            REQUIRE(p.has_value());
            REQUIRE(p->size() == 63u);
            for (const uint8_t b : *p) {
                REQUIRE(b == want);
                ++want;
            }
            WrapDevice::isr();
        }
        REQUIRE(WrapCdc::tx_idle());
        REQUIRE(InterruptedPlatform::CriticalSection::depth == 0u);
    }
    CHECK(SimUsb::double_submits == 0u);
}

TEST_CASE("the program's side gathers a wrapped packet outside its guard: an interrupt in between loses no byte and sends none twice") {
    uint8_t next = 0;
    const auto check_packet = [](uint32_t size) {
        const auto p = SimUsb::host_in(2);
        REQUIRE(p.has_value());
        REQUIRE(p->size() == size);
        for (uint32_t i = 0; i < size; ++i) {
            REQUIRE((*p)[i] == static_cast<uint8_t>(i));
        }
        WrapDevice::isr();
    };
    InterruptedPlatform::reset();

    // In one run: one guard, the hand-over inside it.
    wrap_tx_at(0);
    uint32_t entries = InterruptedPlatform::CriticalSection::entries;
    next = 0;
    REQUIRE(WrapCdc::write_bulk(counting(40, next)) == 40u);
    CHECK(InterruptedPlatform::CriticalSection::entries == entries + 1u);
    check_packet(40);

    // Wrapped: two guards, the claim and the hand-over, the gather between
    // them, with nothing consumed and the transmitter not idle in between.
    wrap_tx_at(50);
    entries = InterruptedPlatform::CriticalSection::entries;
    static bool seen_idle = true;
    static uint32_t seen_room = 0;
    InterruptedPlatform::arm(1, [] {
        seen_idle = WrapCdc::tx_idle();
        seen_room = WrapCdc::tx_room();
    });
    next = 0;
    REQUIRE(WrapCdc::write_bulk(counting(40, next)) == 40u);
    CHECK(InterruptedPlatform::CriticalSection::entries == entries + 2u);
    CHECK(InterruptedPlatform::pending == nullptr);
    CHECK(!seen_idle);
    CHECK(seen_room == WrapCdc::tx_capacity() - 40u);
    check_packet(40);
    CHECK(WrapCdc::tx_idle());

    // A bus reset during the gather: the packet is not handed over and stays
    // queued; the next configuration sends it, once.
    wrap_tx_at(50);
    InterruptedPlatform::arm(1, [] {
        SimUsb::host_reset();
        WrapDevice::isr();
    });
    next = 0;
    REQUIRE(WrapCdc::write_bulk(counting(40, next)) == 40u);
    CHECK(!WrapCdc::configured());
    CHECK(!SimUsb::in_offered(2));
    CHECK(!WrapCdc::tx_idle());
    (void)WrapCdc::tx_drained();
    wrap_configure();
    CHECK(!WrapCdc::tx_drained());   // the ring was not empty
    check_packet(40);
    CHECK(!SimUsb::in_offered(2));
    CHECK(WrapCdc::tx_idle());

    // A SET_CONFIGURATION of 0 during the gather: deconfigured, the same.
    wrap_tx_at(50);
    InterruptedPlatform::arm(1, [] { wrap_request(UsbRequest::set_configuration, 0); });
    next = 0;
    REQUIRE(WrapCdc::write_bulk(counting(40, next)) == 40u);
    CHECK(!WrapCdc::configured());
    CHECK(!SimUsb::in_offered(2));
    CHECK(!WrapCdc::tx_idle());
    wrap_request(UsbRequest::set_configuration, 1);
    check_packet(40);
    CHECK(WrapCdc::tx_idle());

    // A SET_CONFIGURATION repeated during the gather: a fresh endpoint with
    // nothing in flight, which takes the packet when the gather is done.
    wrap_tx_at(50);
    InterruptedPlatform::arm(1, [] { wrap_request(UsbRequest::set_configuration, 1); });
    next = 0;
    REQUIRE(WrapCdc::write_bulk(counting(40, next)) == 40u);
    CHECK(WrapCdc::configured());
    check_packet(40);
    CHECK(!SimUsb::in_offered(2));
    CHECK(WrapCdc::tx_idle());

    // A bus reset AND a configuration during the gather: configure() leaves
    // the claimed packet to the program's side, which hands it over on the
    // fresh endpoint.
    wrap_tx_at(50);
    const uint32_t sent = WrapCdc::tx_bytes();
    InterruptedPlatform::arm(1, [] {
        SimUsb::host_reset();
        WrapDevice::isr();
        wrap_configure();
    });
    next = 0;
    REQUIRE(WrapCdc::write_bulk(counting(40, next)) == 40u);
    CHECK(WrapCdc::configured());
    CHECK(!WrapCdc::tx_drained());
    CHECK(WrapCdc::tx_bytes() == sent + 40u);
    check_packet(40);
    CHECK(!SimUsb::in_offered(2));
    CHECK(WrapCdc::tx_idle());
    CHECK(SimUsb::double_submits == 0u);
    WrapDevice::stop();
}

TEST_CASE("an IN completion reported together with a bus reset takes nothing out of the ring") {
    enumerate();
    REQUIRE(Cdc::write_byte('x'));
    const uint8_t queued[3] = {'a', 'b', 'c'};
    REQUIRE(Cdc::write_bulk(queued) == 3u);
    REQUIRE(SimUsb::host_in(2).has_value());   // 'x' taken, its completion not served yet
    SimUsb::host_reset();
    Device::isr();   // both in one pass: the reset first, then the stale completion
    CHECK(!Cdc::configured());
    CHECK(!Cdc::tx_idle());
    REQUIRE(control_write({0x00, UsbRequest::set_address, 5, 0, 0}));
    REQUIRE(control_write({0x00, UsbRequest::set_configuration, 1, 0, 0}));
    const auto p = SimUsb::host_in(2);
    REQUIRE(p.has_value());
    REQUIRE(p->size() == 3u);
    CHECK((*p)[0] == 'a');
    Device::isr();
    CHECK(Cdc::tx_idle());
}

// ---- endpoint zero's completions taken with the next setup packet ------------------

TEST_CASE("an old status taken in one pass with the next request sends nothing over its answer") {
    // SimUsb overwrites an armed IN, as the silicon's controllers do.
    enumerate();
    SimUsb::overwrites = true;
    SimUsb::host_setup({0x21, UsbCdcRequest::set_control_line_state, 3, 0, 0});
    Device::isr();
    REQUIRE(SimUsb::host_in(0).has_value());   // the status went, its completion not served yet
    SimUsb::host_setup(get_descriptor(UsbDescriptorType::configuration, 0, 255));
    Device::isr();   // both in one pass
    const auto& c = Descriptors::configuration;
    REQUIRE(c.size() > 64u);
    const auto first = SimUsb::host_in(0);
    REQUIRE(first.has_value());
    CHECK(std::equal(first->begin(), first->end(), c.begin(), c.begin() + 64));
    Device::isr();
    const auto second = SimUsb::host_in(0);
    REQUIRE(second.has_value());
    CHECK(std::equal(second->begin(), second->end(), c.begin() + 64, c.end()));
    CHECK(SimUsb::double_submits == 0u);
}

TEST_CASE("the address takes effect although its status is served in one pass with the next request") {
    fresh();
    SimUsb::overwrites = true;
    SimUsb::host_setup({0x00, UsbRequest::set_address, 7, 0, 0});
    Device::isr();
    REQUIRE(SimUsb::host_in(0).has_value());
    SimUsb::host_setup(get_descriptor(UsbDescriptorType::device, 0, 18));
    Device::isr();
    CHECK(SimUsb::address == 7u);
    CHECK(Device::address() == 7u);
    CHECK(Device::state() == UsbDeviceState::addressed);
    const auto d = SimUsb::host_in(0);
    REQUIRE(d.has_value());
    CHECK(d->size() == 18u);
    CHECK(SimUsb::double_submits == 0u);
}

TEST_CASE("an old status packet from the host is not taken for the next request's data") {
    enumerate();
    SimUsb::host_setup(get_descriptor(UsbDescriptorType::device, 0, 18));
    Device::isr();
    REQUIRE(SimUsb::host_in(0).has_value());
    Device::isr();
    REQUIRE(SimUsb::host_out(0, {}));   // the status stage, its completion not served yet
    const uint32_t changes = Cdc::coding_changes();
    const uint8_t coding[7] = {0x00, 0xE1, 0x00, 0x00, 0, 0, 8};   // 57600 8N1
    SimUsb::host_setup({0x21, UsbCdcRequest::set_line_coding, 0, 0, 7});
    Device::isr();   // both in one pass
    REQUIRE(SimUsb::host_out(0, coding));
    Device::isr();
    CHECK(Cdc::coding_changes() == changes + 1u);
    CHECK(Cdc::line_coding().baud == 57600u);
    const auto status = SimUsb::host_in(0);
    REQUIRE(status.has_value());
    CHECK(status->empty());
}

TEST_CASE("the data of a request, taken with its setup packet into an offer left by an abandoned one, is served") {
    // The RP2040 and the RP2350: the host leaves a control read before its
    // status, the offer for that status stands, and the next request's data
    // lands in it before the handler has run.
    enumerate();
    SimUsb::keeps_offers = true;
    SimUsb::host_setup(get_descriptor(UsbDescriptorType::device, 0, 18));
    Device::isr();
    REQUIRE(SimUsb::host_in(0).has_value());
    Device::isr();
    REQUIRE(SimUsb::out_armed(0));   // the status is waited for, and never comes
    const uint32_t changes = Cdc::coding_changes();
    const uint8_t coding[7] = {0x00, 0xE1, 0x00, 0x00, 0, 0, 8};
    SimUsb::host_setup({0x21, UsbCdcRequest::set_line_coding, 0, 0, 7});
    REQUIRE(SimUsb::host_out(0, coding));
    Device::isr();   // the setup packet and the data in one pass
    const auto status = SimUsb::host_in(0);
    REQUIRE(status.has_value());
    CHECK(status->empty());
    CHECK(Cdc::coding_changes() == changes + 1u);
    CHECK(Cdc::line_coding().baud == 57600u);
}

TEST_CASE("the walk serves what completed beside endpoint zero, and across the gaps between the numbers") {
    // Endpoint zero's data stage beside a bulk packet, no setup packet in the
    // pass: a walk that stops at endpoint zero loses the bulk one.
    enumerate();
    uint8_t next = 0;
    const std::vector<uint8_t> bytes = counting(150, next);
    REQUIRE(Cdc::write_bulk(bytes) == 150u);
    SimUsb::host_setup(get_descriptor(UsbDescriptorType::configuration, 0, 255));
    Device::isr();
    REQUIRE(SimUsb::host_in(0).has_value());
    REQUIRE(SimUsb::host_in(2).has_value());
    Device::isr();
    CHECK(SimUsb::in_offered(0));   // the descriptor's second packet
    CHECK(SimUsb::in_offered(2));   // the bulk's next
}

TEST_CASE("the old answer is not continued over the new request, nor the request dropped by a reset in its pass") {
    enumerate();
    SimUsb::overwrites = true;
    SimUsb::host_setup(get_descriptor(UsbDescriptorType::configuration, 0, 255));
    Device::isr();
    REQUIRE(SimUsb::host_in(0).has_value());   // the data stage under way, its completion standing
    SimUsb::host_setup(get_descriptor(UsbDescriptorType::device, 0, 18));
    Device::isr();
    const auto d = SimUsb::host_in(0);
    REQUIRE(d.has_value());
    CHECK(d->size() == 18u);
    CHECK((*d)[1] == UsbDescriptorType::device);
    CHECK(SimUsb::double_submits == 0u);
    SimUsb::host_reset();
    SimUsb::host_setup(get_descriptor(UsbDescriptorType::configuration, 0, 255));
    Device::isr();   // the reset, then the request
    CHECK(Device::state() == UsbDeviceState::defaulted);
    REQUIRE(SimUsb::host_in(0).has_value());
    Device::isr();
    const auto rest = SimUsb::host_in(0);
    REQUIRE(rest.has_value());
    CHECK(rest->size() == Descriptors::configuration.size() - 64u);
}

// ---- the walk over the endpoints that reported --------------------------------------

namespace {
// The bulk OUT on the lowest data number, 1, and the bulk IN on the highest
// there is, 15, the notifications between them.
using HighCdc = UsbCdcAcm<SimUsb, P, 0, 3, 1, 256, 256, 15>;
struct HighDescriptors {
    static constexpr auto device = Descriptors::device;
    static constexpr auto configuration = usb_concat(
        usb_configuration_head(9 + HighCdc::descriptor_bytes, HighCdc::interface_count), HighCdc::descriptors);
    static std::span<const uint8_t> string(uint8_t index) { return Descriptors::string(index); }
};
using HighDevice = UsbDevice<SimUsb, HighDescriptors, HighCdc>;
}  // namespace

TEST_CASE("every endpoint that completed in one pass is served, the lowest number and the highest") {
    SimUsb::clear();
    HighDevice::stop();
    HighCdc::discard();
    HighDevice::start();
    SimUsb::host_reset();
    HighDevice::isr();
    for (const uint8_t request : {UsbRequest::set_address, UsbRequest::set_configuration}) {
        SimUsb::host_setup({0x00, request, static_cast<uint16_t>(request == UsbRequest::set_address ? 9 : 1), 0, 0});
        HighDevice::isr();
        REQUIRE(SimUsb::host_in(0).has_value());
        HighDevice::isr();
    }
    REQUIRE(HighCdc::configured());
    uint8_t next = 0;
    const std::vector<uint8_t> bytes = counting(150, next);
    REQUIRE(HighCdc::write_bulk(bytes) == 150u);
    REQUIRE(SimUsb::host_in(15).has_value());   // 0..63 taken
    const uint8_t hello[3] = {1, 2, 3};
    REQUIRE(SimUsb::host_out(1, hello));       // and a packet in: both stand, one pass serves them
    HighDevice::isr();
    CHECK(HighCdc::read_span().size() == 3u);
    CHECK(SimUsb::out_armed(1));               // armed again
    CHECK(SimUsb::in_offered(15));              // the next 64 handed over
    HighDevice::stop();
}

// ---- a completion that belongs to endpoints released in the same pass ------------

namespace {

/// The host takes what is offered on the bulk IN until nothing is.
std::vector<uint8_t> wrap_drain() {
    std::vector<uint8_t> got;
    while (const auto p = SimUsb::host_in(2)) {
        got.insert(got.end(), p->begin(), p->end());
        WrapDevice::isr();
    }
    return got;
}

std::vector<uint8_t> drain(uint32_t* packets = nullptr) {
    std::vector<uint8_t> got;
    uint32_t n = 0;
    while (const auto p = SimUsb::host_in(2)) {
        got.insert(got.end(), p->begin(), p->end());
        Device::isr();
        ++n;
    }
    if (packets != nullptr) {
        *packets = n;
    }
    return got;
}

}  // namespace

TEST_CASE("an IN completion taken in one pass with a SET_CONFIGURATION repeated sends nothing over the fresh packet") {
    // SimUsb overwrites an armed IN, as the silicon's controllers do, so a
    // second hand-over would cost the packet.
    enumerate();
    SimUsb::overwrites = true;
    uint8_t next = 0;
    const std::vector<uint8_t> bytes = counting(200, next);

    // A queue behind the packet the host has taken: everything after it
    // leaves the fresh endpoint, once and in order.
    REQUIRE(Cdc::write_bulk(bytes) == 200u);
    auto first = SimUsb::host_in(2);   // 0..63, its completion not served yet
    REQUIRE(first.has_value());
    REQUIRE(control_write({0x00, UsbRequest::set_configuration, 1, 0, 0}));
    std::vector<uint8_t> got = drain();
    CHECK(got == std::vector<uint8_t>(bytes.begin() + 64, bytes.end()));
    CHECK(Cdc::tx_idle());

    // Less than a packet behind it: the fresh packet stays the class's, and
    // a write that follows queues behind it.
    REQUIRE(Cdc::write_bulk(std::span<const uint8_t>(bytes).first(74)) == 74u);
    REQUIRE(SimUsb::host_in(2).has_value());
    REQUIRE(control_write({0x00, UsbRequest::set_configuration, 1, 0, 0}));
    CHECK(SimUsb::in_offered(2));
    CHECK(Cdc::in_armed());
    REQUIRE(Cdc::write_bulk(std::span<const uint8_t>(bytes).subspan(74, 20)) == 20u);
    got = drain();
    CHECK(got == std::vector<uint8_t>(bytes.begin() + 64, bytes.begin() + 94));

    // A SET_CONFIGURATION of 0, and a bus reset, the same way: nothing
    // leaves the ring in the pass, the queue goes at the next configuration.
    for (int how = 0; how < 2; ++how) {
        REQUIRE(Cdc::write_bulk(bytes) == 200u);
        REQUIRE(SimUsb::host_in(2).has_value());
        if (how == 0) {
            REQUIRE(control_write({0x00, UsbRequest::set_configuration, 0, 0, 0}));
        } else {
            SimUsb::host_reset();
            Device::isr();
            REQUIRE(control_write({0x00, UsbRequest::set_address, 5, 0, 0}));
        }
        CHECK(!Cdc::configured());
        CHECK(!SimUsb::in_offered(2));
        REQUIRE(control_write({0x00, UsbRequest::set_configuration, 1, 0, 0}));
        got = drain();
        CHECK(got == std::vector<uint8_t>(bytes.begin() + 64, bytes.end()));
    }
    CHECK(SimUsb::double_submits == 0u);

    // A request that releases nothing leaves the pass's completions alone.
    REQUIRE(Cdc::write_bulk(bytes) == 200u);
    REQUIRE(SimUsb::host_in(2).has_value());
    const uint8_t hello[3] = {1, 2, 3};
    REQUIRE(SimUsb::host_out(2, hello));
    SimUsb::host_setup({0x80, UsbRequest::get_status, 0, 0, 2});
    Device::isr();
    CHECK(Cdc::read_span().size() == 3u);
    CHECK(SimUsb::in_offered(2));
    CHECK(drain() == std::vector<uint8_t>(bytes.begin() + 64, bytes.end()));
    Cdc::consume(3);

    // Received: the packet whose completion came with the reset is dropped.
    REQUIRE(SimUsb::host_out(2, hello));
    SimUsb::host_reset();
    Device::isr();
    CHECK(Cdc::read_span().empty());
    CHECK(SimUsb::double_submits == 0u);
}

TEST_CASE("no completion lands while the program's side gathers a claimed packet, a stale one included") {
    wrap_enumerate();
    SimUsb::overwrites = true;
    uint8_t next = 0;
    const std::vector<uint8_t> bytes = counting(90, next);
    REQUIRE(WrapCdc::write_bulk(std::span<const uint8_t>(bytes).first(40)) == 40u);          // in flight
    REQUIRE(WrapCdc::write_bulk(std::span<const uint8_t>(bytes).subspan(40, 10)) == 10u);    // queued
    REQUIRE(SimUsb::host_in(2).has_value());                      // taken, its completion not served
    wrap_request(UsbRequest::set_configuration, 1);               // repeated, in the same pass
    CHECK(SimUsb::in_offered(2));
    CHECK(WrapCdc::in_armed());   // the fresh packet, 40..49, is known to be in flight
    // So a write whose packet would wrap claims nothing; the host taking
    // 40..49 at the end of its guard is an ordinary completion.
    InterruptedPlatform::arm(1, [] {
        REQUIRE(SimUsb::host_in(2).has_value());
        WrapDevice::isr();
    });
    REQUIRE(WrapCdc::write_bulk(std::span<const uint8_t>(bytes).subspan(50, 30)) == 30u);
    CHECK(InterruptedPlatform::pending == nullptr);
    CHECK(wrap_drain() == std::vector<uint8_t>(bytes.begin() + 50, bytes.begin() + 80));
    CHECK(WrapCdc::tx_idle());
    CHECK(SimUsb::double_submits == 0u);
    WrapDevice::stop();
}

TEST_CASE("a halt and a clear of the bulk pair lose nothing in flight, queued or written meanwhile") {
    enumerate();
    SimUsb::overwrites = true;
    uint8_t next = 0;
    const std::vector<uint8_t> bytes = counting(200, next);
    const auto feature = [](uint8_t request, uint8_t address) { return control_write({0x02, request, 0, address, 0}); };
    REQUIRE(Cdc::write_bulk(std::span<const uint8_t>(bytes).first(100)) == 100u);   // 64 in flight, 36 queued
    REQUIRE(feature(UsbRequest::set_feature, usb_ep_in(2)));
    CHECK(!SimUsb::host_in(2).has_value());
    REQUIRE(Cdc::write_bulk(std::span<const uint8_t>(bytes).subspan(100)) == 100u);
    CHECK(SimUsb::stalled(usb_ep_in(2)));   // the write left the halt standing
    REQUIRE(feature(UsbRequest::clear_feature, usb_ep_in(2)));
    CHECK(drain() == bytes);
    // Written into a halt with nothing in flight.
    REQUIRE(feature(UsbRequest::set_feature, usb_ep_in(2)));
    REQUIRE(Cdc::write_bulk(bytes) == 200u);
    CHECK(SimUsb::stalled(usb_ep_in(2)));
    CHECK(!SimUsb::host_in(2).has_value());
    REQUIRE(feature(UsbRequest::clear_feature, usb_ep_in(2)));
    CHECK(drain() == bytes);
    // The OUT: refused while halted, armed as before after it.
    REQUIRE(feature(UsbRequest::set_feature, usb_ep_out(2)));
    CHECK(!SimUsb::host_out(2, std::span<const uint8_t>(bytes).first(5)));
    REQUIRE(feature(UsbRequest::clear_feature, usb_ep_out(2)));
    REQUIRE(SimUsb::host_out(2, std::span<const uint8_t>(bytes).first(5)));
    Device::isr();
    CHECK(Cdc::read_span().size() == 5u);
    Cdc::consume(5);
    CHECK(SimUsb::double_submits == 0u);
}

// ---- the same, at random ---------------------------------------------------------

namespace {

/// SimUsb with an eye on what the class submits on the bulk IN: each packet
/// is the stream's next bytes, whatever the bus did before it.
struct SpyUsb : SimUsb {
    static inline std::vector<uint8_t> stream{};   // every byte the ring took, in order
    static inline uint32_t sent = 0;
    static inline uint32_t wrong = 0;
    static bool submit_in(uint8_t n, std::span<const uint8_t> data) {
        if (!SimUsb::submit_in(n, data)) {
            return false;
        }
        if (n == 2u) {
            if (sent + data.size() > stream.size() || !std::equal(data.begin(), data.end(), stream.begin() + sent)) {
                ++wrong;
            }
            sent += static_cast<uint32_t>(data.size());
        }
        return true;
    }
};

/// A platform whose interrupt may land at the end of any outermost guard.
struct FuzzPlatform : HostPlatform {
    static inline void (*interrupt)() = nullptr;
    static inline uint32_t state = 1;
    static uint32_t random(uint32_t n) {   // xorshift: the same run on every host
        state ^= state << 13;
        state ^= state >> 17;
        state ^= state << 5;
        return state % n;
    }
    class CriticalSection : public HostPlatform::CriticalSection {
    public:
        ~CriticalSection() {
            if (depth == 1u && interrupt != nullptr && random(3) == 0u) {
                void (*const f)() = interrupt;
                interrupt = nullptr;
                f();
                interrupt = f;
            }
        }
    };
};

using FuzzCdc = UsbCdcAcm<SpyUsb, FuzzPlatform, 0, 1, 2, 128, 128>;
struct FuzzDescriptors {
    static constexpr auto device = Descriptors::device;
    static constexpr auto configuration = usb_concat(
        usb_configuration_head(9 + FuzzCdc::descriptor_bytes, FuzzCdc::interface_count), FuzzCdc::descriptors);
    static std::span<const uint8_t> string(uint8_t index) { return Descriptors::string(index); }
};
using FuzzDevice = UsbDevice<SpyUsb, FuzzDescriptors, FuzzCdc>;

void fuzz_request(uint8_t type, uint8_t request, uint16_t value, uint16_t index = 0) {
    SimUsb::host_setup({type, request, value, index, 0});
    FuzzDevice::isr();
    (void)SimUsb::host_in(0);
    FuzzDevice::isr();
}
void fuzz_configure() {
    fuzz_request(0x00, UsbRequest::set_address, 5);
    fuzz_request(0x00, UsbRequest::set_configuration, 1);
}

/// One event of the bus: the host takes a packet, resets, configures again,
/// deconfigures, halts or clears, suspends - half the time with the last
/// packet's completion standing unserved in the same pass.
void fuzz_event() {
    const auto r = &FuzzPlatform::random;
    const bool stale = r(2) == 0u;
    const auto take = [] { (void)SimUsb::host_in(2); };
    switch (r(10)) {
    case 0:
        if (stale) {
            take();
        }
        SimUsb::host_reset();
        FuzzDevice::isr();
        if (r(2) != 0u) {
            fuzz_configure();
        }
        break;
    case 1:
        if (FuzzCdc::configured()) {
            if (stale) {
                take();
            }
            fuzz_request(0x00, UsbRequest::set_configuration, 1);
        }
        break;
    case 2:
        if (FuzzCdc::configured() && r(2) != 0u) {
            if (stale) {
                take();
            }
            fuzz_request(0x00, UsbRequest::set_configuration, 0);
            if (r(2) != 0u) {
                fuzz_request(0x00, UsbRequest::set_configuration, 1);
            }
        }
        break;
    case 3:
        SimUsb::host_suspend();
        if (r(2) != 0u) {
            SimUsb::host_resume();
        }
        FuzzDevice::isr();
        break;
    case 4:
        if (stale) {
            take();
        }
        fuzz_request(0x02, r(2) != 0u ? UsbRequest::set_feature : UsbRequest::clear_feature, 0, usb_ep_in(2));
        break;
    default:
        take();
        FuzzDevice::isr();
    }
}

}  // namespace

TEST_CASE("the transmit queue at random: resets, configurations, halts and completions wherever a guard ends") {
    uint64_t bytes = 0;
    uint32_t stuck = 0;
    uint32_t seed = 1;
    for (; seed <= 5000u; ++seed) {
        FuzzPlatform::interrupt = nullptr;
        FuzzPlatform::state = seed * 2654435761u | 1u;
        SimUsb::clear();
        FuzzDevice::stop();
        FuzzCdc::discard();
        FuzzDevice::start();
        SimUsb::overwrites = true;
        SpyUsb::stream.clear();
        SpyUsb::sent = 0;
        SimUsb::host_reset();
        FuzzDevice::isr();
        fuzz_configure();
        FuzzPlatform::interrupt = fuzz_event;
        for (int k = 0; k < 200; ++k) {
            if (FuzzPlatform::random(2) != 0u) {
                const uint32_t n = 1u + FuzzPlatform::random(100);
                const size_t had = SpyUsb::stream.size();
                std::vector<uint8_t> run(n);
                for (uint8_t& b : run) {
                    b = static_cast<uint8_t>(FuzzPlatform::random(256));
                }
                SpyUsb::stream.insert(SpyUsb::stream.end(), run.begin(), run.end());
                const uint32_t took = FuzzCdc::write_bulk(run);
                SpyUsb::stream.resize(had + took);   // a short take: the tail never entered the ring
            } else {
                fuzz_event();
            }
        }
        FuzzPlatform::interrupt = nullptr;
        if (!FuzzCdc::configured()) {
            SimUsb::host_reset();
            FuzzDevice::isr();
            fuzz_configure();
        }
        fuzz_request(0x02, UsbRequest::clear_feature, 0, usb_ep_in(2));
        for (int k = 0; k < 8; ++k) {
            (void)SimUsb::host_in(2);
            FuzzDevice::isr();
        }
        if (!FuzzCdc::tx_idle() || SpyUsb::sent != SpyUsb::stream.size()) {
            ++stuck;
        }
        bytes += SpyUsb::stream.size();
        REQUIRE(SimUsb::double_submits == 0u);
    }
    CHECK(SpyUsb::wrong == 0u);
    CHECK(stuck == 0u);
    CHECK(bytes > 1'000'000u);
    FuzzDevice::stop();
}
