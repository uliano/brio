// Host tests for the USB device as an active object (util/usb/usb_device.hpp)
// and its CDC port (util/usb/cdc_port.hpp) over the scripted controller
// (host/sim_usb_controller.hpp): the test plays the host one packet at a
// time, runs the controller's vector when the simulated line is pending
// and enabled, and turns the kernel (Tenuto's step() and the time events)
// until everything is quiet - in TWO OPPOSITE CONTROLLER SHAPES, the
// one-deep one and the deep one (the gate of docs/design/usb.md), and
// endpoint zero's cases in a third, the STM32H5's, whose block withdraws
// endpoint zero itself at a setup packet. Last, an
// INTERLEAVING EXPLORER (test/test_shared's) runs the vector, or another
// object's dispatch, at every access of a shared word inside a
// program-side operation, a dispatch or a vector pass, and at the
// controller's pend: the doorbell, the answer against a new setup packet
// (at the simulated controller's own steps around an endpoint-zero
// hand-over too), the stall against a new setup packet, the transmit
// wake-up, the program's ask against a pass it did not raise, the receive
// credits, the gap at a session boundary, a detach against a writer, a
// discard against the vector's serve, the line coding and state() read by
// an object that preempts the device. The cases of the port's data path
// run twice, the vector bound as isr() and as isr_without_edges()
// (both_vectors()).
// Run with: ctest --preset host (or ctest --preset host -R test_usb_device)

#define DOCTEST_CONFIG_IMPLEMENT_WITH_MAIN
#include <doctest.h>

#include <stdint.h>

#include <algorithm>
#include <vector>

#include "host/platform.hpp"
#include "host/sim_usb_controller.hpp"
#include "kernel/tenuto.hpp"
#include "kernel/time_event.hpp"
#include "util/line_reader.hpp"
#include "util/print.hpp"
#include "util/usb/cdc_port.hpp"
#include "util/usb/usb_device.hpp"

using namespace brio;

namespace {

// ---- the explorer: the vector at the k-th shared-word access ---------------------

struct Explorer {
    static inline uint32_t point = 0;
    static inline std::vector<uint32_t> inject;
    static inline void (*handler)() = nullptr;
    static inline bool in_handler = false;
    static inline uint32_t ran = 0;

    static void at() {
        const uint32_t here = point++;
        if (in_handler || handler == nullptr || HostPlatform::CriticalSection::depth != 0) {
            return;
        }
        for (uint32_t k : inject) {
            if (k == here) {
                in_handler = true;
                handler();
                ++ran;
                in_handler = false;
                return;
            }
        }
    }
    static void reset(std::vector<uint32_t> at_points = {}, void (*h)() = nullptr) {
        point = 0;
        inject = std::move(at_points);
        handler = h;
        in_handler = false;
        ran = 0;
    }
};

struct XP : HostPlatform {
    static void interleave_point() { Explorer::at(); }
};
static_assert(Platform<XP>);

struct TestClock {
    static constexpr uint32_t hz = 48'000'000;
};

constexpr SimUsbShape one_deep{.out_slots = 1, .address_before_status = false, .keeps_offers = false,
                               .queues = false, .memory = 1024};
constexpr SimUsbShape deep{.out_slots = 8, .address_before_status = true, .keeps_offers = true, .queues = true,
                           .memory = 1024};
/// The STM32H5's block (host/sim_usb_controller.hpp's third shape): two
/// receptions an endpoint, the address after the status stage, a second
/// completion of a register reported with `more`, and endpoint zero's
/// offers withdrawn by the block itself at a setup packet and a bus reset,
/// the controller's withdraw verbs doing nothing.
constexpr SimUsbShape h5_like{.out_slots = 2, .address_before_status = false, .keeps_offers = false,
                              .withdraws_itself = true, .queues = true, .memory = 1024};

/// The CH32's USBFS (ch32vx03/usbfs.hpp): two receptions on an OUT with its
/// number to itself, one on a number that carries an IN too, endpoint
/// zero withdrawn by the driver's own verbs.
constexpr SimUsbShape fs_like{.out_slots = 2, .out_slots_shared = 1, .address_before_status = false,
                              .keeps_offers = false, .withdraws_itself = false, .queues = false, .memory = 1024,
                              .parks_shared = true};

constexpr UsbSetup get_descriptor(uint8_t type, uint8_t index, uint16_t length) {
    return {0x80, UsbRequest::get_descriptor, static_cast<uint16_t>((type << 8) | index), 0, length};
}

/// One rig: a controller shape, a port and a device over it, the test's
/// own active object for the replies, the kernel over the two.
template <SimUsbShape shape, uint32_t rx_size = 256, uint32_t tx_size = 256>
struct Rig {
    using Sim = SimUsbController<XP, shape>;
    using Port = UsbCdcPort<Sim, XP, 0, 1, 2, rx_size, tx_size>;

    struct Descriptors {
        static constexpr auto device =
            usb_device_descriptor({.vendor_id = 0x1209, .product_id = 0x0001, .device_class = 2});
        static constexpr auto configuration =
            usb_concat(usb_configuration_head(9 + Port::descriptor_bytes, Port::interface_count), Port::descriptors);
        static constexpr auto language = usb_language_descriptor();
        static constexpr auto product = usb_string_descriptor("host test");
        static std::span<const uint8_t> string(uint8_t index) {
            switch (index) {
            case 0: return language;
            case 2: return product;
            default: return {};
            }
        }
    };
    using Device = UsbControlPlane<Sim, XP, TestClock, Descriptors, Port>;

    struct App : Fsm<App, UsbAttachReply, UsbDetached> {
        using Base = Fsm<App, UsbAttachReply, UsbDetached>;
        static inline EventQueue<typename Base::Event, 8, XP> queue;
        static inline std::vector<UsbAttachResult> replies;
        static inline uint32_t detached = 0;
        static void init() {
            replies.clear();
            detached = 0;
            Base::start(&running);
        }
        static typename Base::Status running(const typename Base::Event& e) {
            return brio::match(
                e,
                [](const UsbAttachReply& r) {
                    replies.push_back(r.result);
                    return Base::handled();
                },
                [](const UsbDetached&) {
                    ++detached;
                    return Base::handled();
                },
                [](auto) { return Base::unhandled(); });
        }
    };
    using Kernel = Tenuto<XP, Device, App>;

    static inline UsbEdges<Port> edges{};
    static inline uint32_t vector_runs = 0;
    /// The vector bound as isr_without_edges(), the body all three bench
    /// suites bind, in place of isr() (both_vectors()).
    static inline bool without_edges = false;

    /// The controller's vector, as the core would run it.
    static void vector() {
        Sim::pended = false;
        Sim::in_vector = true;
        XP::in_isr = true;
        if (without_edges) {
            Device::isr_without_edges();
            XP::in_isr = false;
            Sim::in_vector = false;
            ++vector_runs;
            return;
        }
        const UsbEdges<Port> e = Device::isr();
        XP::in_isr = false;
        Sim::in_vector = false;
        edges.rx = static_cast<uint8_t>(edges.rx | e.rx);
        edges.tx_drained = static_cast<uint8_t>(edges.tx_drained | e.tx_drained);
        edges.fault = static_cast<uint8_t>(edges.fault | e.fault);
        ++vector_runs;
    }
    /// The explorer's handler: the vector, where the core would take it.
    static void vector_if_due() {
        if (Sim::would_run() && !Sim::in_vector) {
            vector();
        }
    }

    /// The vector when due, the time events, one dispatch - until nothing
    /// moves.
    static void settle() {
        for (int i = 0; i < 500; ++i) {
            bool any = false;
            if (Sim::would_run()) {
                vector();
                any = true;
            }
            (void)TimeEvents<XP>::process();
            any = Kernel::step() || any;
            if (!any) {
                return;
            }
        }
        FAIL("the rig did not settle");
    }

    static void fresh(BootCause boot = BootCause::power_on) {
        Explorer::reset();
        TimeEvents<XP>::clear_all();
        while (Device::queue.pop()) {
        }
        while (App::queue.pop()) {
        }
        Port::discard();   // taken at the next configuration (the class's rule)
        Sim::clear();
        XP::reset();
        Sim::boot = boot;
        edges = {};
        vector_runs = 0;
        Kernel::init_all();
        settle();
    }

    static void attach() {
        REQUIRE(post<Device>(UsbAttach{reply_to<App, UsbAttachReply>()}));
        settle();
    }
    static void detach() {
        REQUIRE(post<Device>(UsbDetach{reply_to<App, UsbDetached>()}));
        settle();
    }

    static std::vector<uint8_t> control_read(const UsbSetup& s, uint32_t* tokens = nullptr) {
        Sim::host_setup(s);
        settle();
        std::vector<uint8_t> got;
        uint32_t n = 0;
        for (;;) {
            const auto p = Sim::host_in(0);
            ++n;
            if (!p) {
                break;
            }
            settle();
            got.insert(got.end(), p->begin(), p->end());
            if (p->size() < 64u || got.size() >= s.length) {
                break;
            }
        }
        (void)Sim::host_out(0, {});
        settle();
        if (tokens != nullptr) {
            *tokens = n;
        }
        return got;
    }
    static bool control_write(const UsbSetup& s, std::span<const uint8_t> data = {}) {
        Sim::host_setup(s);
        settle();
        if (!data.empty()) {
            if (!Sim::host_out(0, data)) {
                return false;
            }
            settle();
        }
        const auto status = Sim::host_in(0);
        settle();
        return status.has_value() && status->empty();
    }

    /// Attach (a cold boot raises at once), the host's reset and the whole
    /// enumeration as Linux makes it, up to configured; then any gap a
    /// previous case left is looked at, so the port starts clean.
    static void enumerate() {
        fresh();
        attach();
        Sim::host_reset();
        settle();
        (void)control_read(get_descriptor(UsbDescriptorType::device, 0, 64));
        REQUIRE(control_write({0x00, UsbRequest::set_address, 7, 0, 0}));
        (void)control_read(get_descriptor(UsbDescriptorType::configuration, 0, 255));
        REQUIRE(control_write({0x00, UsbRequest::set_configuration, 1, 0, 0}));
        (void)Port::read_span();
        settle();
    }

    /// Everything the host is offered on the bulk IN, the device served
    /// between packets.
    static std::vector<uint8_t> host_drain_in() {
        std::vector<uint8_t> got;
        for (int i = 0; i < 1000; ++i) {
            const auto p = Sim::host_in(2);
            if (!p) {
                break;
            }
            got.insert(got.end(), p->begin(), p->end());
            settle();
        }
        return got;
    }
};

using One = Rig<one_deep>;
using Deep = Rig<deep>;
using H5 = Rig<h5_like>;

/// A case run twice over one rig: the vector bound as isr(), which reads
/// the classes' edges after the pass, then as isr_without_edges(), which
/// reads none and which the bench suites bind - the two bodies share the
/// pass, and a case that holds for one must hold for the other.
template <typename R, typename F>
void both_vectors(F&& body) {
    for (const bool quiet : {false, true}) {
        CAPTURE(quiet);
        R::without_edges = quiet;
        body();
    }
    R::without_edges = false;
}

}  // namespace

// =============================================================================
// the lifecycle: attach, the minimum detach, detach
// =============================================================================

TEST_CASE_TEMPLATE("a cold boot's first attach raises the pull-up at once", R, One, Deep) {
    R::fresh(BootCause::power_on);
    CHECK(R::Device::state().state == UsbBusState::detached);
    CHECK(R::Device::boot_cause() == BootCause::power_on);
    R::attach();
    CHECK(R::Sim::pulled_up);
    CHECK(R::Sim::inits == 1u);
    CHECK(R::Device::state().state == UsbBusState::powered);
    REQUIRE(R::App::replies.size() == 1u);
    CHECK(R::App::replies[0] == UsbAttachResult::attached);
    CHECK(R::Sim::violations == 0u);
    R::detach();
}

TEST_CASE_TEMPLATE("a warm boot's first attach waits the minimum detach, plus one tick, from the device's init", R, One,
                   Deep) {
    R::fresh(BootCause::watchdog);
    XP::ticks = 30;   // the kernel ran 30 ticks before the program asked
    R::attach();
    CHECK_FALSE(R::Sim::pulled_up);
    CHECK(R::Device::state().state == UsbBusState::attaching);
    CHECK(R::App::replies.empty());
    // init() kept tick 0 as the drop: the raise is due at 0 + 100 + 1.
    XP::ticks = 100;
    R::settle();
    CHECK_FALSE(R::Sim::pulled_up);
    XP::ticks = 101;
    R::settle();
    CHECK(R::Sim::pulled_up);
    CHECK(R::Device::raised_at() - R::Device::dropped_at() >= 101u);
    REQUIRE(R::App::replies.size() == 1u);
    CHECK(R::App::replies[0] == UsbAttachResult::attached);
    CHECK(R::Sim::violations == 0u);
    R::detach();
}

TEST_CASE_TEMPLATE("a re-attach waits the minimum after the last drop; attach while attaching or attached answers at once",
                   R, One, Deep) {
    R::fresh();
    R::attach();
    REQUIRE(R::Sim::pulled_up);
    XP::ticks = 500;
    R::detach();
    CHECK_FALSE(R::Sim::pulled_up);
    CHECK(R::Device::dropped_at() == 500u);
    CHECK(R::Sim::releases == 1u);
    R::attach();
    R::attach();   // a second attach while the first waits
    CHECK_FALSE(R::Sim::pulled_up);
    REQUIRE(R::App::replies.size() == 2u);
    CHECK(R::App::replies[1] == UsbAttachResult::attaching);
    XP::ticks = 600;   // 100 ticks after the drop: one short
    R::settle();
    CHECK_FALSE(R::Sim::pulled_up);
    XP::ticks = 601;
    R::settle();
    CHECK(R::Sim::pulled_up);
    REQUIRE(R::App::replies.size() == 3u);
    CHECK(R::App::replies[2] == UsbAttachResult::attached);
    R::attach();   // attached: answered at once, nothing done
    REQUIRE(R::App::replies.size() == 4u);
    CHECK(R::App::replies[3] == UsbAttachResult::attached);
    CHECK(R::Sim::inits == 2u);
    CHECK(R::Sim::violations == 0u);
    R::detach();
}

TEST_CASE_TEMPLATE("a detach before the raise answers the attach detached, and a late firing is dropped by its stamp", R,
                   One, Deep) {
    R::fresh(BootCause::software);
    R::attach();
    CHECK(R::Device::state().state == UsbBusState::attaching);
    // The detach is queued, then the raise matures behind it: the detach's
    // disarm comes too late to take the event back, and its stamp tells it.
    REQUIRE(post<typename R::Device>(UsbDetach{reply_to<typename R::App, UsbDetached>()}));
    XP::ticks = 101;
    (void)TimeEvents<XP>::process();   // UsbRaise queued behind the detach
    CHECK(R::Device::queue.size() == 2u);
    R::settle();
    CHECK_FALSE(R::Sim::pulled_up);
    CHECK(R::Sim::connects == 0u);   // the pull-up never rose
    REQUIRE(R::App::replies.size() == 1u);
    CHECK(R::App::replies[0] == UsbAttachResult::detached);
    CHECK(R::Device::state().state == UsbBusState::detached);
    CHECK(R::App::detached == 1u);
    CHECK(R::Sim::violations == 0u);
}

TEST_CASE_TEMPLATE("a detach while attaching, with the event not yet due, answers detached and leaves nothing on", R, One,
                   Deep) {
    R::fresh(BootCause::pin);
    R::attach();
    R::detach();
    REQUIRE(R::App::replies.size() == 1u);
    CHECK(R::App::replies[0] == UsbAttachResult::detached);
    CHECK(R::App::detached == 1u);
    CHECK_FALSE(R::Sim::block_up);
    XP::ticks = 1000;
    R::settle();
    CHECK_FALSE(R::Sim::pulled_up);
    R::detach();   // detached: answered at once, nothing touched
    CHECK(R::App::detached == 2u);
    CHECK(R::Sim::releases == 1u);
}

TEST_CASE_TEMPLATE("a block that does not come up is refused and leaves nothing on", R, One, Deep) {
    R::fresh();
    R::Sim::refuse_init = true;
    R::attach();
    REQUIRE(R::App::replies.size() == 1u);
    CHECK(R::App::replies[0] == UsbAttachResult::refused);
    CHECK(R::Device::state().state == UsbBusState::detached);
    CHECK_FALSE(R::Sim::pulled_up);
}

// =============================================================================
// enumeration, the control transfer, the two address timings
// =============================================================================

TEST_CASE_TEMPLATE("the device enumerates to configured, the address written at the controller's moment", R, One, Deep) {
    R::fresh();
    R::attach();
    R::Sim::host_reset();
    R::settle();
    CHECK(R::Device::state().state == UsbBusState::defaulted);
    uint32_t tokens = 0;
    const auto d = R::control_read(get_descriptor(UsbDescriptorType::device, 0, 64), &tokens);
    CHECK(d.size() == 18u);
    CHECK(d[4] == 2u);
    CHECK(tokens == 1u);
    R::Sim::host_setup({0x00, UsbRequest::set_address, 7, 0, 0});
    R::settle();
    if constexpr (R::Sim::address_before_status) {
        CHECK(R::Sim::address == 7u);   // the Synopsys way: before the status stage
    } else {
        CHECK(R::Sim::address == 0u);   // not yet: the status travels at the old address
    }
    const auto status = R::Sim::host_in(0);
    REQUIRE(status.has_value());
    CHECK(status->empty());
    R::settle();
    CHECK(R::Sim::address == 7u);
    CHECK(R::Device::address() == 7u);
    CHECK(R::Device::state().state == UsbBusState::addressed);
    const auto c = R::control_read(get_descriptor(UsbDescriptorType::configuration, 0, 255), &tokens);
    CHECK(c.size() == 67u);
    CHECK(tokens == 2u);
    CHECK(R::Port::tx_state() == PortState::closed);
    REQUIRE(R::control_write({0x00, UsbRequest::set_configuration, 1, 0, 0}));
    CHECK(R::Device::state().state == UsbBusState::configured);
    CHECK(R::Port::tx_state() == PortState::open);
    CHECK(R::Port::armed() == R::Port::credits);
    CHECK(R::Sim::violations == 0u);
    CHECK(R::Device::tallies().worst_answer_ticks == 0u);
    R::detach();
}

TEST_CASE_TEMPLATE("CONFIGURED is read once the host has taken SET_CONFIGURATION's status stage", R, One, Deep, H5) {
    R::fresh();
    R::attach();
    R::Sim::host_reset();
    R::settle();
    (void)R::control_read(get_descriptor(UsbDescriptorType::device, 0, 64));
    REQUIRE(R::control_write({0x00, UsbRequest::set_address, 7, 0, 0}));
    (void)R::control_read(get_descriptor(UsbDescriptorType::configuration, 0, 255));
    // The request answered and carried out: the configuration applied before
    // its status stage (the port open, its receptions armed), the device
    // still ADDRESSED - a program acting on CONFIGURED here would act on a
    // request the host has not finished.
    R::Sim::host_setup({0x00, UsbRequest::set_configuration, 1, 0, 0});
    R::settle();
    CHECK(R::Port::tx_state() == PortState::open);
    CHECK(R::Device::state().state == UsbBusState::addressed);
    // A request read back in that window answers the configuration not yet
    // the host's either: nothing else changes until the status stage.
    const auto status = R::Sim::host_in(0);
    REQUIRE(status.has_value());
    CHECK(status->empty());
    R::settle();
    CHECK(R::Device::state().state == UsbBusState::configured);
    // The status stage's handshake lost: the device never sees its IN taken,
    // the host moves on to another request - which makes the configuration
    // the host's.
    R::Sim::host_setup({0x00, UsbRequest::set_configuration, 1, 0, 0});
    R::settle();
    CHECK(R::Device::state().state == UsbBusState::addressed);
    (void)R::control_read(get_descriptor(UsbDescriptorType::device, 0, 18));
    CHECK(R::Device::state().state == UsbBusState::configured);
    // A configuration followed by a request that replaces it is dropped:
    // a repeated SET_CONFIGURATION, then a SET_ADDRESS.
    R::Sim::host_setup({0x00, UsbRequest::set_configuration, 1, 0, 0});
    R::settle();
    R::Sim::host_setup({0x00, UsbRequest::set_configuration, 1, 0, 0});
    R::settle();
    CHECK(R::Device::state().state == UsbBusState::addressed);
    R::Sim::host_setup({0x00, UsbRequest::set_address, 9, 0, 0});
    R::settle();
    CHECK(R::Device::state().state == UsbBusState::addressed);
    REQUIRE(R::control_write({0x00, UsbRequest::set_configuration, 1, 0, 0}));
    CHECK(R::Device::state().state == UsbBusState::configured);
    // A bus reset between the answer and the status stage leaves it DEFAULT.
    R::Sim::host_setup({0x00, UsbRequest::set_configuration, 1, 0, 0});
    R::settle();
    R::Sim::host_reset();
    R::settle();
    CHECK(R::Device::state().state == UsbBusState::defaulted);
    CHECK(R::Sim::violations == 0u);
    R::detach();
}

TEST_CASE("a data stage ending on a packet boundary short of the request gets its zero-length packet") {
    One::fresh();
    One::attach();
    One::Sim::host_reset();
    One::settle();
    // The configuration (67 bytes) asked with 64: one full packet, no ZLP.
    One::Sim::host_setup(get_descriptor(UsbDescriptorType::configuration, 0, 64));
    One::settle();
    auto p = One::Sim::host_in(0);
    REQUIRE(p.has_value());
    CHECK(p->size() == 64u);
    One::settle();
    CHECK_FALSE(One::Sim::in_offered(0));
    CHECK(One::Sim::out_armed(0) == 1u);   // the status stage awaited
    CHECK(One::Sim::host_out(0, {}));
    One::settle();
    One::detach();
}

TEST_CASE_TEMPLATE("an endpoint the host names that no class claimed is stalled and reaches no controller verb", R, One,
                   Deep) {
    R::enumerate();
    R::Sim::stall_calls.clear();
    const uint32_t stalls = R::Device::tallies().stalls.n;
    // GET_STATUS, SET_FEATURE and CLEAR_FEATURE(ENDPOINT_HALT) on endpoint 5.
    R::Sim::host_setup({0x82, UsbRequest::get_status, 0, 0x85, 2});
    R::settle();
    CHECK_FALSE(R::Sim::host_in(0).has_value());
    CHECK(R::Sim::host_saw_stalls >= 1u);
    CHECK_FALSE(R::control_write({0x02, UsbRequest::set_feature, 0, 0x05, 0}));
    CHECK_FALSE(R::control_write({0x02, UsbRequest::clear_feature, 0, 0x85, 0}));
    for (const uint8_t a : R::Sim::stall_calls) {
        CHECK(usb_ep_number(a) == 0u);   // only endpoint zero's protocol stall
    }
    CHECK(R::Device::tallies().stalls.n == stalls + 3u);
    // SET_ADDRESS above 127, and while configured: stalled.
    CHECK_FALSE(R::control_write({0x00, UsbRequest::set_address, 130, 0, 0}));
    CHECK_FALSE(R::control_write({0x00, UsbRequest::set_address, 9, 0, 0}));
    CHECK(R::Device::address() == 7u);
    R::detach();
}

TEST_CASE_TEMPLATE("a claimed endpoint's halt holds what was submitted, and the clear offers it at DATA0", R, One, Deep) {
    R::enumerate();
    REQUIRE(R::control_write({0x02, UsbRequest::set_feature, 0, 0x82, 0}));   // halt the bulk IN
    CHECK(R::Device::halted(0x82));    // the device's readback of what the vector applied
    CHECK_FALSE(R::Device::halted(0x02));
    R::Sim::host_setup({0x82, UsbRequest::get_status, 0, 0x82, 2});
    R::settle();
    const auto st = R::Sim::host_in(0);
    REQUIRE(st.has_value());
    CHECK((*st)[0] == 1u);
    (void)R::Sim::host_out(0, {});
    R::settle();
    const uint8_t text[] = {'h', 'i'};
    CHECK(R::Port::write_bulk(text).n == 2u);
    R::settle();
    CHECK(R::Sim::in_held(2));
    CHECK_FALSE(R::Sim::host_in(2).has_value());   // the host sees STALL
    const uint32_t data0 = R::Sim::cleared_to_data0;
    REQUIRE(R::control_write({0x02, UsbRequest::clear_feature, 0, 0x82, 0}));
    CHECK(R::Sim::cleared_to_data0 == data0 + 1u);
    CHECK_FALSE(R::Device::halted(0x82));
    const auto got = R::host_drain_in();
    CHECK(got == std::vector<uint8_t>{'h', 'i'});
    R::detach();
}

TEST_CASE_TEMPLATE("the line coding and the control lines are received through the control plane", R, One, Deep) {
    R::enumerate();
    const uint8_t coding[7] = {0x00, 0xC2, 0x01, 0x00, 0, 0, 8};   // 115200 -> 0x1C200
    const uint8_t fast[7] = {0x40, 0x42, 0x0F, 0x00, 0, 2, 7};     // 1000000 even 7
    REQUIRE(R::control_write({0x21, UsbCdcRequest::set_line_coding, 0, 0, 7}, fast));
    CHECK(R::Port::line_coding().baud == 1'000'000u);
    CHECK(R::Port::line_coding().parity == 2u);
    CHECK(R::Port::line_coding().data_bits == 7u);
    const auto back = R::control_read({0xA1, UsbCdcRequest::get_line_coding, 0, 0, 7});
    CHECK(back == std::vector<uint8_t>(fast, fast + 7));
    REQUIRE(R::control_write({0x21, UsbCdcRequest::set_control_line_state, 3, 0, 0}));
    CHECK(R::Port::line_state().dtr);
    CHECK(R::Port::line_state().rts);
    const UsbCdcTallies t = R::Port::tallies();
    CHECK(t.line_state_changes.n >= 1u);
    CHECK(t.coding_changes.n >= 1u);
    (void)coding;
    // A bus reset drops the control lines.
    R::Sim::host_reset();
    R::settle();
    CHECK_FALSE(R::Port::line_state().dtr);
    R::detach();
}

namespace {

/// Writes a line coding through its data stage, as a host does; false
/// when any stage of the request is not carried out.
template <typename R>
bool write_line_coding(const uint8_t (&coding)[7]) {
    return R::control_write({0x21, UsbCdcRequest::set_line_coding, 0, 0, 7}, coding);
}

/// Requests with no data stage, as many as asked (SET_CONTROL_LINE_STATE,
/// what a terminal sends at every open and close); the number the device
/// did not carry out.
template <typename R>
uint32_t no_data_requests(uint32_t n) {
    uint32_t refused = 0;
    for (uint32_t i = 0; i < n; ++i) {
        if (!R::control_write({0x21, UsbCdcRequest::set_control_line_state, static_cast<uint16_t>(i & 3u), 0, 0})) {
            ++refused;
        }
    }
    return refused;
}

/// Rig types of their own, used by one case alone: the device's words start
/// at their values from boot, so the setup packets' count is known.
using BootOne = Rig<one_deep, 512, 128>;
using BootDeep = Rig<deep, 512, 128>;
using BootH5 = Rig<h5_like, 512, 128>;

}  // namespace

// The vector numbers each setup packet, and numbers a control write's data
// with the number of the setup packet it belongs to; the dispatch takes the
// data whose number is the request's. Both numbers are eight bits: the
// numbering comes round every 256 setup packets, and the data number of a
// control write long finished must never be taken for the data of a new
// one.
TEST_CASE_TEMPLATE("a control write 256 setup packets after the last one is answered with its own data", R, One, Deep,
                   H5) {
    R::enumerate();
    const uint8_t first[7] = {0x00, 0x96, 0x00, 0x00, 0, 0, 8};    // 38400, 8N1
    const uint8_t second[7] = {0x00, 0xE1, 0x00, 0x00, 0, 2, 7};   // 57600, even, 7 bits
    REQUIRE(write_line_coding<R>(first));
    REQUIRE(R::Port::line_coding().baud == 38400u);
    const uint16_t before = R::Device::tallies().setups.n;
    // 255 setup packets with no data stage: the 256th after the first write
    // carries that write's number again.
    REQUIRE(no_data_requests<R>(255) == 0u);
    REQUIRE(static_cast<uint16_t>(R::Device::tallies().setups.n - before) == 255u);
    CHECK(write_line_coding<R>(second));   // its status stage answered, not left at NAK
    CHECK(R::Port::line_coding().baud == 57600u);
    CHECK(R::Port::line_coding().parity == 2u);
    CHECK(R::Port::line_coding().data_bits == 7u);
    const auto back = R::control_read({0xA1, UsbCdcRequest::get_line_coding, 0, 0, 7});
    CHECK(back == std::vector<uint8_t>(second, second + 7));
    R::detach();
}

TEST_CASE_TEMPLATE("the 256th setup packet from boot, a control write, is answered with its own data", R, BootOne,
                   BootDeep, BootH5) {
    R::enumerate();
    const uint16_t so_far = R::Device::tallies().setups.n;
    REQUIRE(so_far < 255u);
    // No control write since boot: the setup packets up to the 255th have no
    // data stage, and the 256th's number is the one the data carries before
    // any data has come.
    REQUIRE(no_data_requests<R>(255u - so_far) == 0u);
    REQUIRE(R::Device::tallies().setups.n == 255u);
    const uint8_t coding[7] = {0x00, 0xE1, 0x00, 0x00, 0, 2, 7};   // 57600, even, 7 bits
    CHECK(write_line_coding<R>(coding));
    CHECK(R::Port::line_coding().baud == 57600u);
    CHECK(R::Port::line_coding().parity == 2u);
    CHECK(R::Port::line_coding().data_bits == 7u);
    const auto back = R::control_read({0xA1, UsbCdcRequest::get_line_coding, 0, 0, 7});
    CHECK(back == std::vector<uint8_t>(coding, coding + 7));
    R::detach();
}

// The answer's tag names its setup packet's eight-bit number and the phase;
// the vector carries out a tag that differs from the last one it took. When
// 255 setup packets in a row go unanswered (each abandoned by a bus reset
// before the dispatch reads it), the next one carries the number of the last
// answer taken, and its answer, of the same phase, must still be new.
TEST_CASE_TEMPLATE("an answer 256 setup packets after the last one carried out, none answered between, is carried out",
                   R, One, Deep, H5) {
    R::enumerate();
    REQUIRE(R::control_read(get_descriptor(UsbDescriptorType::device, 0, 18)).size() == 18u);
    const uint16_t before = R::Device::tallies().setups.n;
    for (int i = 0; i < 255; ++i) {
        R::Sim::host_setup(get_descriptor(UsbDescriptorType::device, 0, 18));
        R::vector();   // recorded under the current reset count
        R::Sim::host_reset();
        R::settle();   // the reset read first: the setup packet is not answered
    }
    REQUIRE(static_cast<uint16_t>(R::Device::tallies().setups.n - before) == 255u);
    CHECK(R::control_read(get_descriptor(UsbDescriptorType::device, 0, 18)).size() == 18u);
    R::detach();
}

// =============================================================================
// the control plane's timing
// =============================================================================

TEST_CASE_TEMPLATE("the longest wait from a setup packet to its answer is kept in kernel ticks", R, One, Deep) {
    R::enumerate();
    // The vector records the setup packet; the dispatch comes 7 ticks later
    // (another object's long dispatch, played by the clock).
    R::Sim::host_setup(get_descriptor(UsbDescriptorType::device, 0, 18));
    R::vector();
    XP::ticks += 7;
    R::settle();
    CHECK(R::Device::tallies().worst_answer_ticks == 7u);
    const auto p = R::Sim::host_in(0);
    REQUIRE(p.has_value());
    CHECK(p->size() == 18u);
    R::settle();
    (void)R::Sim::host_out(0, {});
    R::settle();
    // A later prompt answer does not lower the mark.
    (void)R::control_read(get_descriptor(UsbDescriptorType::device, 0, 18));
    CHECK(R::Device::tallies().worst_answer_ticks == 7u);
    // USB 2.0 9.2.6.3/9.2.6.4: 50 ms. The rig answers far inside it.
    CHECK(R::Device::tallies().worst_answer_ticks < 50u);
    R::detach();
}

TEST_CASE_TEMPLATE("a bus reset over a request pending in the device's queue: zero at once, the answer dropped and counted",
                   R, One, Deep) {
    R::enumerate();
    REQUIRE(R::Sim::address == 7u);
    R::Sim::host_setup({0x00, UsbRequest::set_address, 9, 0, 0});
    R::vector();   // recorded, news posted, not dispatched
    R::Sim::host_reset();
    R::vector();   // the reset in the vector at once
    CHECK(R::Sim::address == 0u);
    CHECK(R::Port::tx_state() == PortState::closed);
    R::settle();
    // The dispatch sees the reset after the setup packet: the request is
    // closed, and nothing answers it.
    CHECK(R::Sim::address == 0u);
    CHECK(R::Device::state().state == UsbBusState::defaulted);
    CHECK(R::Device::address() == 0u);
    // The other order: the answer published, the reset before the vector
    // carried it out - dropped there, and counted.
    REQUIRE(R::control_write({0x00, UsbRequest::set_address, 5, 0, 0}));
    R::Sim::host_setup({0x00, UsbRequest::set_configuration, 1, 0, 0});
    R::vector();
    (void)R::Kernel::step();   // the dispatch answers ACK with the configuration and pends
    R::Sim::host_reset();
    const uint16_t stale = R::Device::tallies().stale_answers.n;
    R::vector();   // the reset first, then the answer: overtaken
    CHECK(R::Device::tallies().stale_answers.n == stale + 1u);
    CHECK(R::Port::tx_state() == PortState::closed);
    R::settle();
    CHECK(R::Device::state().state == UsbBusState::defaulted);
    const auto d = R::control_read(get_descriptor(UsbDescriptorType::device, 0, 18));
    CHECK(d.size() == 18u);
    R::detach();
}

TEST_CASE_TEMPLATE("the doorbell: a device queue full of requests loses no news, and holds one news event at most", R, One,
                   Deep) {
    R::enumerate();
    // Fill the device's queue with program requests (attach while attached:
    // each answered at once).
    uint32_t queued = 0;
    while (post<typename R::Device>(UsbAttach{})) {
        ++queued;
    }
    CHECK(queued >= 1u);
    R::Sim::host_setup(get_descriptor(UsbDescriptorType::device, 0, 18));
    R::vector();   // the news post is refused: the queue is full
    R::Sim::host_suspend();
    R::vector();
    R::settle();
    CHECK(R::Device::state().suspended);
    const auto p = R::Sim::host_in(0);
    REQUIRE(p.has_value());
    CHECK(p->size() == 18u);
    R::settle();
    (void)R::Sim::host_out(0, {});
    R::Sim::host_resume();
    R::settle();
    CHECK_FALSE(R::Device::state().suspended);
    // At most one news event in the queue at any time: three events moved
    // the words with no dispatch between them.
    R::Sim::host_suspend();
    R::vector();
    R::Sim::host_resume();
    R::vector();
    R::Sim::host_setup(get_descriptor(UsbDescriptorType::device, 0, 18));
    R::vector();
    CHECK(R::Device::queue.size() == 1u);
    R::settle();
    (void)R::Sim::host_in(0);
    R::settle();
    (void)R::Sim::host_out(0, {});
    R::settle();
    R::detach();
}

// =============================================================================
// the port: closed, open, print never waits
// =============================================================================

TEST_CASE_TEMPLATE("the port is closed until configured, after a bus reset, while suspended and detached", R, One, Deep) {
    R::fresh();
    CHECK(R::Port::tx_state() == PortState::closed);
    CHECK(R::Port::write_byte('x') == PortState::closed);
    PrintOutcome out = print(typename R::Port{}, "hello", crlf);
    CHECK(out.state == PortState::closed);
    CHECK(out.written == 0u);
    CHECK(out.dropped == 7u);
    R::enumerate();
    CHECK(R::Port::tx_state() == PortState::open);
    R::Sim::host_suspend();
    R::settle();
    CHECK(R::Port::tx_state() == PortState::closed);
    CHECK(R::Port::write_bulk(std::span<const uint8_t>(reinterpret_cast<const uint8_t*>("ab"), 2)).state ==
          PortState::closed);
    R::Sim::host_resume();
    R::settle();
    CHECK(R::Port::tx_state() == PortState::open);
    R::Sim::host_reset();
    R::settle();
    CHECK(R::Port::tx_state() == PortState::closed);
    REQUIRE(R::control_write({0x00, UsbRequest::set_address, 3, 0, 0}));
    REQUIRE(R::control_write({0x00, UsbRequest::set_configuration, 1, 0, 0}));
    CHECK(R::Port::tx_state() == PortState::open);
    REQUIRE(R::control_write({0x00, UsbRequest::set_configuration, 0, 0, 0}));
    CHECK(R::Port::tx_state() == PortState::closed);
    REQUIRE(R::control_write({0x00, UsbRequest::set_configuration, 1, 0, 0}));
    CHECK(R::Port::tx_state() == PortState::open);
    R::detach();
    CHECK(R::Port::tx_state() == PortState::closed);
    CHECK(R::Device::state().state == UsbBusState::detached);
}

TEST_CASE_TEMPLATE("print on an open port the host does not read writes what fits, drops the rest and returns", R, One,
                   Deep) {
    R::enumerate();
    const uint16_t drops = R::Port::tallies().print_drops.n;
    std::vector<char> text(600, 'a');
    text.back() = '\0';
    const PrintOutcome out = print(typename R::Port{}, text.data());
    CHECK(out.state == PortState::full);
    // The ring's 255 bytes, plus the 64 the first packet took out of it
    // when the write pended the vector... which runs only at the next
    // settle: the ring alone here.
    CHECK(out.written == R::Port::tx_capacity());
    CHECK(out.written + out.dropped == 599u);
    CHECK(R::Port::tallies().print_drops.n == drops + 1u);
    // Nothing more of a call is written once it was cut.
    R::settle();
    const PrintOutcome two = print(typename R::Port{}, "x", 12345u, "y");
    CHECK(two.written + two.dropped == 7u);
    R::detach();
}

TEST_CASE_TEMPLATE("bytes written go out in packets and a run of full ones ends with a zero-length packet", R, One,
                   Deep) {
    R::enumerate();
    std::vector<uint8_t> bytes(128);
    for (size_t i = 0; i < bytes.size(); ++i) {
        bytes[i] = static_cast<uint8_t>(i);
    }
    CHECK(R::Port::write_bulk(bytes).n == 128u);
    R::settle();
    std::vector<uint8_t> got;
    uint32_t packets = 0;
    uint32_t zlps = 0;
    for (int i = 0; i < 10; ++i) {
        const auto p = R::Sim::host_in(2);
        if (!p) {
            break;
        }
        ++packets;
        zlps += p->empty() ? 1u : 0u;
        got.insert(got.end(), p->begin(), p->end());
        R::settle();
    }
    CHECK(got == bytes);
    CHECK(packets == 3u);
    CHECK(zlps == 1u);
    CHECK(R::Port::tx_idle());
    CHECK((R::edges.tx_drained & 1u) != 0u);
    R::detach();
}

// =============================================================================
// the received stream: credits, gaps
// =============================================================================

TEST_CASE("the receive credits fit the ring: eight offered, a 256-byte ring arms three, a 1024-byte ring eight") {
    using Small = Rig<deep, 256, 256>;
    using Large = Rig<deep, 1024, 256>;
    static_assert(Small::Port::credits == 3u);
    static_assert(Large::Port::credits == 8u);
    static_assert(One::Port::credits == 1u);
    Small::enumerate();
    CHECK(Small::Port::armed() == 3u);
    CHECK(Small::Sim::out_armed(2) == 3u);
    Small::detach();
}

TEST_CASE_TEMPLATE("reads take no guard, and pend the vector only for a credit they free", R, One, Deep) {
    R::enumerate();
    const uint8_t chunk[64] = {};
    REQUIRE(R::Sim::host_out(2, chunk));
    R::settle();
    REQUIRE(R::Port::rx_pending() == 64u);
    const uint16_t pends = R::Port::tallies().read_pends.n;
    const uint32_t guards = HostPlatform::CriticalSection::entries;
    for (int i = 0; i < 64; ++i) {
        REQUIRE(R::Port::read_byte().has_value());
        R::vector_if_due();   // a pend is taken at once, as on a core
    }
    CHECK(HostPlatform::CriticalSection::entries == guards);
    // One credit stood unarmed behind the packet (the deep controller's
    // third, whose packet of room the 64 bytes held): the read that freed
    // that room pended once, the vector armed it, and no read pended again.
    // The one-deep controller's single credit stood armed throughout.
    const uint16_t pended = static_cast<uint16_t>(R::Port::tallies().read_pends.n - pends);
    CHECK(pended == (R::Port::credits > 2u ? 1u : 0u));
    CHECK(R::Port::armed() == R::Port::credits);
    R::detach();
}

TEST_CASE_TEMPLATE("a session boundary is a gap: the old session's bytes go, the first run says so, nothing new is lost", R,
                   One, Deep) {
    R::enumerate();
    const uint8_t old_bytes[3] = {'o', 'l', 'd'};
    REQUIRE(R::Sim::host_out(2, old_bytes));
    R::settle();
    REQUIRE(R::Port::rx_pending() == 3u);
    R::Sim::host_reset();
    R::settle();
    CHECK((R::edges.rx & 1u) != 0u);
    REQUIRE(R::control_write({0x00, UsbRequest::set_address, 3, 0, 0}));
    REQUIRE(R::control_write({0x00, UsbRequest::set_configuration, 1, 0, 0}));
    // No reception is armed while the gap stands unseen.
    CHECK(R::Port::armed() == 0u);
    const uint8_t new_bytes[3] = {'n', 'e', 'w'};
    CHECK_FALSE(R::Sim::host_out(2, new_bytes));   // NAK
    const RxRun gap = R::Port::read_span();
    CHECK(gap.after_gap);
    CHECK(gap.bytes.empty());
    R::settle();   // the look pended the vector: armed now
    CHECK(R::Port::armed() == R::Port::credits);
    REQUIRE(R::Sim::host_out(2, new_bytes));
    R::settle();
    const RxRun run = R::Port::read_span();
    CHECK_FALSE(run.after_gap);
    REQUIRE(run.bytes.size() == 3u);
    CHECK(run.bytes[0] == 'n');
    CHECK(R::Port::consume(3));
    R::detach();
}

TEST_CASE("a packet the controller reports lost is a gap, and a LineReader never splices across it") {
    Deep::enumerate();
    const uint8_t first[] = {'h', 'e', 'l'};
    REQUIRE(Deep::Sim::host_out(2, first));
    Deep::settle();
    Deep::Sim::lose_next_out[2] = true;
    const uint8_t lost[] = {'X', 'X'};
    REQUIRE(Deep::Sim::host_out(2, lost));
    Deep::settle();
    CHECK(Deep::Port::tallies().lost.n == 1u);
    const RxRun r = Deep::Port::read_span();
    CHECK(r.after_gap);
    CHECK(r.bytes.empty());
    Deep::settle();
    const uint8_t next[] = {'o', 'k', '\n'};
    REQUIRE(Deep::Sim::host_out(2, next));
    Deep::settle();
    const RxRun r2 = Deep::Port::read_span();
    CHECK_FALSE(r2.after_gap);
    CHECK(r2.bytes.size() == 3u);
    CHECK(Deep::Port::consume(3));
    Deep::detach();
}

TEST_CASE("the deep controller's queued completions are taken in one interrupt, up to out_slots reports") {
    Deep::enumerate();
    const uint8_t a[64] = {1};
    const uint8_t b[64] = {2};
    REQUIRE(Deep::Sim::host_out(2, a));
    REQUIRE(Deep::Sim::host_out(2, b));
    const uint32_t runs = Deep::vector_runs;
    Deep::vector();
    CHECK(Deep::vector_runs == runs + 1u);
    CHECK(Deep::Port::rx_pending() == 128u);
    Deep::settle();
    Deep::detach();
}

TEST_CASE_TEMPLATE("a bulk OUT packet in the report of a bus reset reaches no reader: its endpoint is gone", R, One,
                   Deep) {
    R::enumerate();
    const uint8_t a[64] = {7};
    REQUIRE(R::Sim::host_out(2, a));
    R::Sim::host_reset();
    R::vector();   // one report: the reset and the old endpoint's packet
    CHECK(R::Port::rx_pending() == 0u);
    R::settle();   // the dispatch reads the reset
    CHECK(R::Device::state().state == UsbBusState::defaulted);
    CHECK(R::Port::rx_pending() == 0u);
    R::detach();
}

TEST_CASE_TEMPLATE("an IN and an OUT completion in one report are both served before the vector returns", R, One,
                   Deep) {
    R::enumerate();
    const uint8_t text[10] = {1, 2, 3, 4, 5, 6, 7, 8, 9, 10};
    REQUIRE(R::Port::write_bulk(std::span<const uint8_t>(text, sizeof text)).n == sizeof text);
    R::settle();   // the write's pend: the packet offered on the bulk IN
    REQUIRE(R::Sim::host_in(2).has_value());
    const uint8_t b[64] = {9};
    REQUIRE(R::Sim::host_out(2, b));
    const uint32_t runs = R::vector_runs;
    R::vector();   // one report: the IN taken and the OUT arrived
    CHECK(R::vector_runs == runs + 1u);
    CHECK(R::Port::tx_idle());
    CHECK(R::Port::rx_pending() == 64u);
    R::settle();
    R::detach();
}

// =============================================================================
// sleep, the panic drain, the fault, the supply
// =============================================================================

TEST_CASE_TEMPLATE("the holder's look: no restriction detached or dead, the attached and suspended ceilings between", R,
                   One, Deep) {
    R::fresh();
    CHECK(R::Device::sleep_ceiling() == SleepDepth::deep);
    R::enumerate();
    CHECK(R::Device::sleep_ceiling() == SleepDepth::light);
    R::Sim::host_suspend();
    R::settle();
    CHECK(R::Device::sleep_ceiling() == SleepDepth::standby);
    R::Sim::host_resume();
    R::settle();
    CHECK(R::Device::sleep_ceiling() == SleepDepth::light);
    R::detach();
    CHECK(R::Device::sleep_ceiling() == SleepDepth::deep);
}

TEST_CASE("the panic drain runs the vector by hand, and answers false inside the vector") {
    One::enumerate();
    const uint8_t bytes[10] = {1, 2, 3, 4, 5, 6, 7, 8, 9, 10};
    // The write pends; nothing runs the vector (interrupts masked by a panic).
    CHECK(One::Port::write_bulk(bytes).n == 10u);
    One::Sim::in_vector = true;   // the polled body is the vector's context
    CHECK_FALSE(One::Port::poll_tx());   // the packet goes out on this pass: no completion yet
    One::Sim::in_vector = false;
    const auto p = One::Sim::host_in(2);
    REQUIRE(p.has_value());
    CHECK(p->size() == 10u);
    One::Sim::in_vector = true;
    CHECK(One::Port::poll_tx());   // the completion taken by hand
    One::Sim::in_vector = false;
    One::settle();
    CHECK(One::Port::tx_idle());
    One::detach();
}

TEST_CASE("the panic drain called from inside the vector answers false: the vector is not re-entered") {
    One::enumerate();
    const uint8_t bytes[4] = {1, 2, 3, 4};
    CHECK(One::Port::write_bulk(bytes).n == 4u);
    // A panic raised inside the vector: poll_tx() at every shared-word
    // access of the pass.
    static uint32_t asked;
    static uint32_t answered_true;
    asked = 0;
    answered_true = 0;
    Explorer::reset({0, 1, 2, 3, 4, 5, 6, 7, 8, 9, 10, 11, 12, 13, 14, 15}, [] {
        if (One::Sim::in_vector) {
            ++asked;
            answered_true += One::Port::poll_tx() ? 1u : 0u;
        }
    });
    One::vector();
    Explorer::reset();
    CHECK(asked != 0u);
    CHECK(answered_true == 0u);
    One::settle();
    CHECK(One::host_drain_in().size() == 4u);
    One::detach();
}

TEST_CASE_TEMPLATE("a fault ends the session: dead, the ports closed, the requester told once, an attach revives", R, One,
                   Deep) {
    R::enumerate();
    R::Sim::fault();
    R::settle();
    CHECK(R::Device::state().state == UsbBusState::dead);
    CHECK(R::Port::tx_state() == PortState::closed);
    CHECK((R::edges.fault & 1u) != 0u);
    CHECK_FALSE(R::Sim::pulled_up);
    CHECK_FALSE(R::Sim::block_up);
    REQUIRE(R::App::replies.size() == 2u);
    CHECK(R::App::replies[1] == UsbAttachResult::dead);
    CHECK(R::Device::tallies().faults.n >= 1u);
    CHECK(R::Device::sleep_ceiling() == SleepDepth::deep);
    XP::ticks += 200;
    R::attach();
    CHECK(R::Sim::pulled_up);
    CHECK(R::Device::state().state == UsbBusState::powered);
    CHECK(R::Sim::violations == 0u);
    R::detach();
}

TEST_CASE_TEMPLATE("the cable's supply gone drops the pull-up; its return raises it again after the minimum", R, One,
                   Deep) {
    R::enumerate();
    XP::ticks = 1000;
    R::Sim::supply_lost();
    R::settle();
    CHECK_FALSE(R::Sim::pulled_up);
    CHECK(R::Device::state().state == UsbBusState::attaching);
    CHECK(R::Port::tx_state() == PortState::closed);
    CHECK(R::Device::tallies().supply_losses.n == 1u);
    XP::ticks = 1050;
    R::Sim::supply_back();
    R::settle();
    CHECK_FALSE(R::Sim::pulled_up);   // 50 ticks after the drop: the minimum not yet
    XP::ticks = 1101;
    R::settle();
    CHECK(R::Sim::pulled_up);
    CHECK(R::Device::state().state == UsbBusState::powered);
    R::detach();
}

namespace {
using TwoSim = SimUsbController<XP, one_deep>;
using PortA = UsbCdcPort<TwoSim, XP, 0, 1, 2, 256, 256>;
using PortB = UsbCdcPort<TwoSim, XP, 2, 3, 4, 256, 256>;
struct D2 {
    static constexpr auto device = usb_device_descriptor({.vendor_id = 1, .product_id = 2, .device_class = 0xEF});
    static constexpr auto configuration =
        usb_concat(usb_configuration_head(9 + PortA::descriptor_bytes + PortB::descriptor_bytes, 4),
                   PortA::descriptors, PortB::descriptors);
    static std::span<const uint8_t> string(uint8_t) { return {}; }
};
}  // namespace

TEST_CASE("two ports in one device: each its own endpoints and its own edges") {
    using Dev = UsbControlPlane<TwoSim, XP, TestClock, D2, PortA, PortB>;
    static_assert(UsbEdges<PortA, PortB>::index<PortB>() == 1u);
    UsbEdges<PortA, PortB> e{};
    e.rx = 0x02;
    CHECK_FALSE(e.of<PortA>().rx);
    CHECK(e.of<PortB>().rx);
    static_assert(D2::configuration.size() == 125u);
    (void)sizeof(Dev);
}

// =============================================================================
// the interleavings at the shared words
// =============================================================================

namespace {

/// Points a program-side operation passes, nothing injected.
template <typename F>
uint32_t points_of(F&& op) {
    Explorer::reset();
    op();
    return Explorer::point;
}

}  // namespace

TEST_CASE_TEMPLATE("a write's publish, its look and its pend against a completion: no burst left with nothing in flight",
                   R, One, Deep) {
    both_vectors<R>([&] {
        std::vector<uint8_t> second(40);
        for (size_t i = 0; i < second.size(); ++i) {
            second[i] = static_cast<uint8_t>(100 + i);
        }
        const auto setup = [] {
            R::enumerate();
            const uint8_t first[64] = {7};
            REQUIRE(R::Port::write_bulk(first).n == 64u);
            R::settle();   // the first packet in flight, offered to the host
            REQUIRE(R::Port::in_flight() == 1u);
        };
        setup();
        const uint32_t points = points_of([&] { (void)R::Port::write_bulk(second); });
        R::detach();
        for (uint32_t k = 0; k <= points; ++k) {
            setup();
            // At point k the host takes the packet in flight and the vector runs.
            static std::vector<uint8_t> taken;
            taken.clear();
            Explorer::reset({k}, [] {
                if (const auto p = R::Sim::host_in(2)) {
                    taken.insert(taken.end(), p->begin(), p->end());
                }
                R::vector_if_due();
            });
            CHECK(R::Port::write_bulk(second).n == 40u);
            Explorer::reset();
            R::settle();
            std::vector<uint8_t> rest = R::host_drain_in();
            taken.insert(taken.end(), rest.begin(), rest.end());
            INFO("point " << k);
            REQUIRE(taken.size() == 104u);
            CHECK(std::equal(second.begin(), second.end(), taken.begin() + 64));
            CHECK(R::Port::tx_idle());
            R::detach();
        }
    });
}

// The port's serve() works only when the program's epoch moved (cdc_port.hpp's
// ask(): the epoch's step after the publish, the pend after the step). A
// vector pass the program did not raise - another endpoint's completion, a
// bus event - runs at every shared-word access of a write, a read and a
// discard, the epoch's load and store among them: whichever side of the step
// it falls, what the program asked for is served, by that pass or by the one
// the pend raises after it.
TEST_CASE_TEMPLATE("the program's ask against a pass it did not raise: a write, a read and a discard each served", R,
                   One, Deep, H5) {
    both_vectors<R>([&] {
        std::vector<uint8_t> run(40);
        for (size_t i = 0; i < run.size(); ++i) {
            run[i] = static_cast<uint8_t>(40 + i);
        }
        // A write from idle: nothing in flight, so only serve() can launch it.
        {
            const auto setup = [] {
                R::enumerate();
                REQUIRE(R::Port::tx_idle());
            };
            setup();
            const uint32_t points = points_of([&] { (void)R::Port::write_bulk(run); });
            R::detach();
            for (uint32_t k = 0; k <= points; ++k) {
                setup();
                Explorer::reset({k}, [] { R::vector(); });
                CHECK(R::Port::write_bulk(run).n == 40u);
                Explorer::reset();
                R::settle();
                const std::vector<uint8_t> got = R::host_drain_in();
                INFO("write, point " << k);
                CHECK(got == run);
                CHECK(R::Port::tx_idle());
                R::detach();
            }
        }
        // A read that frees a credit's room: only serve() can arm it.
        {
            const auto setup = [] {
                R::enumerate();
                const uint8_t chunk[64] = {};
                for (int i = 0; i < 8 && R::Sim::host_out(2, chunk); ++i) {
                    R::settle();
                }
                REQUIRE(R::Port::rx_pending() >= 64u);
            };
            const auto read = [] {
                const RxRun r = R::Port::read_span();
                (void)R::Port::consume(static_cast<uint32_t>(r.bytes.size()));
            };
            setup();
            const uint32_t points = points_of(read);
            R::detach();
            for (uint32_t k = 0; k <= points; ++k) {
                setup();
                Explorer::reset({k}, [] { R::vector(); });
                read();
                Explorer::reset();
                R::settle();
                const uint32_t free = R::Port::rx_capacity() - R::Port::rx_pending();
                INFO("read, point " << k);
                CHECK(R::Port::armed() >= std::min<uint32_t>(R::Port::credits, free / 64u));
                R::detach();
            }
        }
        // A discard behind a packet in flight the host holds: only serve()
        // empties the ring, and with no completion in the pass that honours
        // the discard, nothing the ring held follows the packet out.
        {
            const auto setup = [&run] {
                R::enumerate();
                const uint8_t first[64] = {9};
                REQUIRE(R::Port::write_bulk(first).n == 64u);
                R::settle();
                REQUIRE(R::Port::in_flight() == 1u);
                REQUIRE(R::Port::write_bulk(run).n == 40u);
            };
            setup();
            const uint32_t points = points_of([] { R::Port::discard(); });
            R::detach();
            for (uint32_t k = 0; k <= points; ++k) {
                setup();
                Explorer::reset({k}, [] { R::vector(); });
                R::Port::discard();
                Explorer::reset();
                R::settle();
                const std::vector<uint8_t> got = R::host_drain_in();
                INFO("discard, point " << k);
                CHECK(got.size() == 64u);
                CHECK(R::Port::tx_idle());
                R::detach();
            }
        }
        // The same discard with the host taking the packet in flight at
        // each point, the vector running at once - and, past the last
        // point, after discard() returned and before its pass ran, so the
        // completion is reported in the pass that honours the discard.
        // in_done() relaunches from the ring before serve() empties it
        // (util/usb/cdc_port.hpp's discard(): the window a running device
        // leaves), so one packet of what the ring held, from its head, may
        // follow the packet out; never a second, and never a byte past it.
        {
            static std::vector<uint8_t> long_run;
            long_run.resize(150);
            for (size_t i = 0; i < long_run.size(); ++i) {
                long_run[i] = static_cast<uint8_t>(200 + i);
            }
            const auto setup = [] {
                R::enumerate();
                const uint8_t first[64] = {9};
                REQUIRE(R::Port::write_bulk(first).n == 64u);
                R::settle();
                REQUIRE(R::Port::in_flight() == 1u);
                REQUIRE(R::Port::write_bulk(long_run).n == 150u);
            };
            setup();
            const uint32_t points = points_of([] { R::Port::discard(); });
            R::detach();
            for (uint32_t k = 0; k <= points; ++k) {
                setup();
                static std::vector<uint8_t> taken;
                taken.clear();
                const auto take = [] {
                    if (const auto p = R::Sim::host_in(2)) {
                        taken.insert(taken.end(), p->begin(), p->end());
                    }
                };
                Explorer::reset({k}, [] {
                    if (const auto p = R::Sim::host_in(2)) {
                        taken.insert(taken.end(), p->begin(), p->end());
                    }
                    R::vector_if_due();
                });
                R::Port::discard();
                const uint32_t ran = Explorer::ran;
                Explorer::reset();
                if (ran == 0u) {
                    take();   // past the last point: the completion shares the discard's pass
                }
                R::settle();
                const std::vector<uint8_t> rest = R::host_drain_in();
                taken.insert(taken.end(), rest.begin(), rest.end());
                INFO("discard with the packet taken, point " << k);
                REQUIRE((taken.size() == 64u || taken.size() == 128u));
                CHECK(taken[0] == 9u);
                if (taken.size() == 128u) {
                    CHECK(std::equal(long_run.begin(), long_run.begin() + 64, taken.begin() + 64));
                }
                CHECK(R::Port::tx_idle());
                R::detach();
            }
        }
    });
}

// What the vector's own events make due is done at that event, never left
// for serve() (util/usb/usb_device.hpp, the class contract): a suspend that
// lands at any shared-word access of a write, its pass serving the write's
// ask while the port is closed, leaves the bytes the write took in the ring,
// and the resume launches them - no ask of the program's is left to do it.
TEST_CASE_TEMPLATE("a write against a suspend: what the write took leaves at the resume", R, One, Deep, H5) {
    both_vectors<R>([&] {
        std::vector<uint8_t> run(40);
        for (size_t i = 0; i < run.size(); ++i) {
            run[i] = static_cast<uint8_t>(90 + i);
        }
        const auto setup = [] {
            R::enumerate();
            REQUIRE(R::Port::tx_idle());
        };
        setup();
        const uint32_t points = points_of([&] { (void)R::Port::write_bulk(run); });
        R::detach();
        for (uint32_t k = 0; k <= points; ++k) {
            setup();
            Explorer::reset({k}, [] {
                R::Sim::host_suspend();
                R::vector();
            });
            const uint16_t took = R::Port::write_bulk(run).n;
            const uint32_t ran = Explorer::ran;
            Explorer::reset();
            if (ran == 0u) {
                R::Sim::host_suspend();   // past the last point: the suspend after the write
            }
            R::settle();
            REQUIRE(R::Device::state().suspended);
            R::Sim::host_resume();
            R::settle();
            const std::vector<uint8_t> got = R::host_drain_in();
            INFO("point " << k << ", the write took " << took);
            CHECK(got == std::vector<uint8_t>(run.begin(), run.begin() + took));
            CHECK(R::Port::tx_idle());
            R::detach();
        }
    });
}

TEST_CASE_TEMPLATE("a read's look against a reception: never a reception left unarmed with room and a credit free", R,
                   One, Deep) {
    both_vectors<R>([&] {
        using P8 = Rig<R::Sim::out_slots == 1u ? one_deep : deep, 256, 256>;
        const auto setup = [] {
            P8::enumerate();
            // Fill the ring until the credits stop: the ring's room short of a
            // packet behind those armed.
            const uint8_t chunk[64] = {};
            for (int i = 0; i < 8 && P8::Sim::host_out(2, chunk); ++i) {
                P8::settle();
            }
            REQUIRE(P8::Port::rx_pending() >= 64u);
        };
        setup();
        const uint32_t points = points_of([] {
            const RxRun r = P8::Port::read_span();
            (void)P8::Port::consume(static_cast<uint32_t>(r.bytes.size()));
        });
        P8::detach();
        for (uint32_t k = 0; k <= points; ++k) {
            setup();
            Explorer::reset({k}, [] {
                const uint8_t more[64] = {};
                (void)P8::Sim::host_out(2, more);
                P8::vector_if_due();
            });
            const RxRun r = P8::Port::read_span();
            (void)P8::Port::consume(static_cast<uint32_t>(r.bytes.size()));
            Explorer::reset();
            P8::settle();
            const uint32_t free = P8::Port::rx_capacity() - P8::Port::rx_pending();
            const uint32_t can = std::min<uint32_t>(P8::Port::credits, free / 64u);
            INFO("point " << k);
            CHECK(P8::Port::armed() >= std::min<uint32_t>(can, P8::Port::credits));
            P8::detach();
        }
    });
}

TEST_CASE_TEMPLATE("the doorbell and the answer against a new setup: no news left unread, no stale answer carried out", R,
                   One, Deep) {
    const auto setup = [] {
        R::enumerate();
        R::Sim::host_setup(get_descriptor(UsbDescriptorType::device, 0, 18));
        R::vector();   // recorded and rung; the dispatch not yet run
    };
    setup();
    const uint32_t points = points_of([] { R::settle(); });
    R::detach();
    for (uint32_t k = 0; k <= points; ++k) {
        setup();
        // At point k of the dispatch, or of a vector pass the dispatch's
        // pend brought, the host abandons the request and asks for the
        // configuration's head instead. A setup packet landing inside a
        // pass - after its report, before the late answer's offer - is the
        // window the controller's refusal closes (UsbSubmit::overtaken on
        // the deep shape, the RP pair's); the vector runs again after the
        // pass, as the line the setup packet raised would run it.
        static bool asked;
        asked = false;
        Explorer::reset({k}, [] {
            if (!asked) {
                asked = true;
                R::Sim::host_setup(get_descriptor(UsbDescriptorType::configuration, 0, 9));
            }
            if (!R::Sim::in_vector) {
                R::vector_if_due();
            }
        });
        R::settle();
        Explorer::reset();
        R::settle();
        const auto p = R::Sim::host_in(0);
        INFO("point " << k);
        REQUIRE(p.has_value());
        CHECK(p->size() == (asked ? 9u : 18u));   // never the abandoned request's answer
        R::settle();
        (void)R::Sim::host_out(0, {});
        R::settle();
        CHECK(R::Sim::violations == 0u);
        R::detach();
    }
}

TEST_CASE_TEMPLATE("the reader's look against a session boundary: nothing after the look discarded, no old byte after the gap",
                   R, One, Deep) {
    both_vectors<R>([&] {
        const auto setup = [] {
            R::enumerate();
            const uint8_t old_bytes[4] = {'o', 'o', 'o', 'o'};
            REQUIRE(R::Sim::host_out(2, old_bytes));
            R::settle();
        };
        setup();
        const uint32_t points = points_of([] {
            const RxRun r = R::Port::read_span();
            (void)R::Port::consume(static_cast<uint32_t>(r.bytes.size()));
        });
        R::detach();
        // k past the last point: the reset after the whole look.
        for (uint32_t k = 0; k <= points + 1u; ++k) {
            setup();
            Explorer::reset({k}, [] {
                if (R::Sim::in_vector) {
                    return;
                }
                R::Sim::host_reset();
                R::vector_if_due();
            });
            const RxRun first = R::Port::read_span();
            // Either the old run before the gap, whole, or the gap with nothing.
            INFO("point " << k);
            CHECK(((!first.after_gap && first.bytes.size() == 4u) || (first.after_gap && first.bytes.empty())));
            CHECK(R::Port::consume(static_cast<uint32_t>(first.bytes.size())));
            const bool reset_ran = Explorer::ran != 0u;
            Explorer::reset();
            if (!reset_ran) {
                R::Sim::host_reset();
            }
            R::settle();
            REQUIRE(R::control_write({0x00, UsbRequest::set_address, 3, 0, 0}));
            REQUIRE(R::control_write({0x00, UsbRequest::set_configuration, 1, 0, 0}));
            RxRun look = R::Port::read_span();   // the gap, if not seen yet
            R::settle();
            const uint8_t fresh_bytes[3] = {'n', 'e', 'w'};
            REQUIRE(R::Sim::host_out(2, fresh_bytes));
            R::settle();
            look = R::Port::read_span();
            CHECK_FALSE(look.after_gap);
            REQUIRE(look.bytes.size() == 3u);
            CHECK(look.bytes[0] == 'n');
            CHECK(R::Port::consume(3));
            R::detach();
        }
    });
}

TEST_CASE("a LineReader over the port drops the line a session boundary cut") {
    // The port meets the stream concepts LineReader asks.
    static_assert(SpanSource<One::Port> && SkippingSource<One::Port> && ByteSink<One::Port> && PortSink<One::Port>);
    static_assert(!EdgeSink<One::Port>);
    One::enumerate();
    const uint8_t half[] = {'a', 'b'};
    REQUIRE(One::Sim::host_out(2, half));
    One::settle();
    const uint32_t skips = One::Port::rx_skips();
    One::Sim::host_reset();
    One::settle();
    (void)One::Port::read_span();
    CHECK(One::Port::rx_skips() != skips);
    One::detach();
}

// =============================================================================
// endpoint zero between a setup packet and its answer
// =============================================================================

TEST_CASE_TEMPLATE("a late answer's packet left offered never reaches the host after a new setup packet or a bus reset",
                   R, One, Deep, H5) {
    R::enumerate();
    // The device's answer is offered; the host, having given up on it,
    // sends a new setup packet instead of the IN token. On the deep shape
    // (the RP silicon) the offer still stands when the vector takes the
    // setup packet: withdrawn in that entry, the host NAKed until the
    // dispatch answers the new request.
    R::Sim::host_setup(get_descriptor(UsbDescriptorType::device, 0, 18));
    R::settle();
    REQUIRE(R::Sim::in_offered(0));
    R::Sim::host_setup(get_descriptor(UsbDescriptorType::configuration, 0, 9));
    R::vector();
    CHECK_FALSE(R::Sim::in_offered(0));
    CHECK_FALSE(R::Sim::host_in(0).has_value());   // NAK: the dispatch has not answered yet
    R::settle();
    auto p = R::Sim::host_in(0);
    REQUIRE(p.has_value());
    CHECK(p->size() == 9u);
    R::settle();
    (void)R::Sim::host_out(0, {});
    R::settle();

    // The same over a bus reset.
    R::Sim::host_setup(get_descriptor(UsbDescriptorType::device, 0, 18));
    R::settle();
    REQUIRE(R::Sim::in_offered(0));
    R::Sim::host_reset();
    R::vector();
    CHECK_FALSE(R::Sim::in_offered(0));
    CHECK_FALSE(R::Sim::host_in(0).has_value());
    R::settle();
    CHECK(R::Device::state().state == UsbBusState::defaulted);
    CHECK(R::control_read(get_descriptor(UsbDescriptorType::device, 0, 18)).size() == 18u);

    // An OUT: the status stage's buffer armed, and a new request with a data
    // stage in its place: the host's data NAKed until the RECEIVE, then taken.
    R::Sim::host_setup(get_descriptor(UsbDescriptorType::device, 0, 18));
    R::settle();
    p = R::Sim::host_in(0);
    REQUIRE(p.has_value());
    R::settle();
    REQUIRE(R::Sim::out_armed(0) == 1u);   // the status stage awaited
    const uint8_t coding[7] = {0x80, 0x25, 0x00, 0x00, 0, 0, 8};   // 9600 8N1
    R::Sim::host_setup({0x21, UsbCdcRequest::set_line_coding, 0, 0, 7});
    R::vector();
    CHECK(R::Sim::out_armed(0) == 0u);
    CHECK_FALSE(R::Sim::host_out(0, coding));   // NAK
    R::settle();
    REQUIRE(R::Sim::host_out(0, coding));
    R::settle();
    const auto status = R::Sim::host_in(0);
    REQUIRE(status.has_value());
    CHECK(status->empty());
    R::settle();
    CHECK(R::Port::line_coding().baud == 9600u);
    CHECK(R::Sim::violations == 0u);
    R::detach();
}

TEST_CASE_TEMPLATE("a setup packet that lands anywhere in the pass carrying a late answer out leaves no offer standing",
                   R, One, Deep, H5) {
    // The window between a new setup packet's arrival and its report: at
    // the controller's two reads around the offer (UsbSubmit::overtaken)
    // and, after the second, the pass's last look (withdraw_if_overtaken()).
    // The new setup packet is injected at every interleave point of the
    // pass that carries the late answer out - the device's shared words and
    // the controller's own steps around its hand-over.
    R::enumerate();
    R::Sim::host_setup(get_descriptor(UsbDescriptorType::device, 0, 18));
    R::vector();                 // recorded, news rung
    (void)R::Kernel::step();     // the dispatch answers and pends
    const uint32_t points = points_of([] { R::vector(); });
    R::detach();
    for (uint32_t k = 0; k <= points; ++k) {
        R::enumerate();
        R::Sim::host_setup(get_descriptor(UsbDescriptorType::device, 0, 18));
        R::vector();
        (void)R::Kernel::step();
        static bool landed;
        landed = false;
        Explorer::reset({k}, [] {
            if (!landed) {
                landed = true;
                R::Sim::host_setup(get_descriptor(UsbDescriptorType::configuration, 0, 9));
            }
        });
        R::vector();
        Explorer::reset();
        INFO("point " << k);
        // Wherever it landed, no offer stands at the end of the pass while
        // the setup packet waits for its report: the host's IN token, which
        // can follow the setup packet within microseconds, finds NAK.
        if (landed) {
            CHECK_FALSE(R::Sim::in_offered(0));
        } else {
            R::Sim::host_setup(get_descriptor(UsbDescriptorType::configuration, 0, 9));
        }
        R::settle();
        const auto p = R::Sim::host_in(0);
        REQUIRE(p.has_value());
        CHECK(p->size() == 9u);   // never the abandoned request's 18
        R::settle();
        (void)R::Sim::host_out(0, {});
        R::settle();
        CHECK(R::Sim::violations == 0u);
        R::detach();
    }
}

TEST_CASE_TEMPLATE("a setup packet that lands during the late answer's copy is seen before the offer, not after it", R,
                   One, Deep, H5) {
    // The controller copies the packet first and reads the setup flag after
    // the copy: a copy from flash may outlast the host's 3 us between a
    // setup packet and its next token, so a setup packet landing inside it
    // must be caught before anything is offered. Played on the simulated
    // controller's steps: the setup packet lands inside the copy, and the
    // host's IN token is tried between the offer and the second read.
    R::enumerate();
    R::Sim::host_setup(get_descriptor(UsbDescriptorType::device, 0, 18));
    R::vector();
    (void)R::Kernel::step();
    static bool landed;
    static bool stale;
    landed = false;
    stale = false;
    std::vector<uint32_t> every(2000);
    for (uint32_t i = 0; i < every.size(); ++i) {
        every[i] = i;
    }
    Explorer::reset(every, [] {
        if (R::Sim::step == R::Sim::SimStep::copying && !landed) {
            landed = true;
            R::Sim::host_setup(get_descriptor(UsbDescriptorType::configuration, 0, 9));
        } else if (R::Sim::step == R::Sim::SimStep::handed_over && landed && R::Sim::host_in(0).has_value()) {
            stale = true;
        }
    });
    R::vector();
    Explorer::reset();
    CHECK(landed);
    CHECK_FALSE(stale);
    CHECK_FALSE(R::Sim::in_offered(0));
    R::settle();
    const auto p = R::Sim::host_in(0);
    REQUIRE(p.has_value());
    CHECK(p->size() == 9u);
    R::settle();
    (void)R::Sim::host_out(0, {});
    R::settle();
    CHECK(R::Sim::violations == 0u);
    R::detach();
}

namespace {
/// Run the pass that carries out an answer already published, a new setup
/// packet landing at point k (the explorer); then the controller must
/// leave endpoint zero unstalled while that setup packet waits for its
/// report, and the new request is answered.
template <typename R>
void stall_against_setup_at(uint32_t k) {
    static bool landed;
    landed = false;
    Explorer::reset({k}, [] {
        if (!landed) {
            landed = true;
            R::Sim::host_setup(get_descriptor(UsbDescriptorType::device, 0, 18));
        }
    });
    R::vector();
    Explorer::reset();
    INFO("point " << k);
    if (landed) {
        CHECK_FALSE(R::Sim::ep0_stalled());
    } else {
        R::Sim::host_setup(get_descriptor(UsbDescriptorType::device, 0, 18));
    }
    R::settle();
    const auto p = R::Sim::host_in(0);
    REQUIRE(p.has_value());
    CHECK(p->size() == 18u);
    R::settle();
    (void)R::Sim::host_out(0, {});
    R::settle();
    CHECK(R::Sim::violations == 0u);
}
}  // namespace

TEST_CASE_TEMPLATE("a stall the device answers never stalls a newer setup packet's request", R, One, Deep, H5) {
    // A device qualifier, which a full-speed device stalls (9.4.3): the
    // stall, carried out in the vector, goes through the controller's
    // overtaken check like an offer.
    const auto setup = [] {
        R::enumerate();
        R::Sim::host_setup(get_descriptor(6, 0, 10));
        R::vector();
        (void)R::Kernel::step();   // STALL published, the vector pended
    };
    setup();
    const uint32_t points = points_of([] { R::vector(); });
    R::detach();
    for (uint32_t k = 0; k <= points; ++k) {
        setup();
        stall_against_setup_at<R>(k);
        R::detach();
    }
}

TEST_CASE_TEMPLATE("the configuration a class refuses stalls endpoint zero, never a newer setup packet's request", R,
                   One, Deep, H5) {
    const auto setup = [] {
        R::fresh();
        R::attach();
        R::Sim::host_reset();
        R::settle();
        REQUIRE(R::control_write({0x00, UsbRequest::set_address, 7, 0, 0}));
        R::Sim::refuse_configure = true;
        R::Sim::host_setup({0x00, UsbRequest::set_configuration, 1, 0, 0});
        R::vector();
        (void)R::Kernel::step();   // ACK(configure) published; the vector's configure fails and stalls
    };
    setup();
    const uint32_t points = points_of([] { R::vector(); });
    R::detach();
    for (uint32_t k = 0; k <= points; ++k) {
        setup();
        stall_against_setup_at<R>(k);
        CHECK(R::Device::tallies().refusals.n >= 1u);
        R::detach();
    }
}

namespace {
/// A setup packet landing at the simulated controller's `reading` step -
/// after a hand-over's first read of the setup flag and before its store,
/// the STM32H5's toggle race (stm32h5/usb.hpp, "Endpoint zero at a setup
/// packet") - with the controller's second read on or, to show the case
/// sees its absence, off. True when the abandoned request's answer or
/// stall still stood when the pass ended.
template <typename R>
bool stale_after_reading_race(bool second_read, bool stall) {
    R::enumerate();
    R::Sim::host_setup(stall ? get_descriptor(6, 0, 10) : get_descriptor(UsbDescriptorType::device, 0, 18));
    R::vector();
    (void)R::Kernel::step();   // the answer published, the vector pended
    R::Sim::skip_second_read = !second_read;
    static bool landed;
    landed = false;
    std::vector<uint32_t> every(2000);
    for (uint32_t i = 0; i < every.size(); ++i) {
        every[i] = i;
    }
    Explorer::reset(every, [] {
        if (R::Sim::step == R::Sim::SimStep::reading && !landed) {
            landed = true;
            R::Sim::host_setup(get_descriptor(UsbDescriptorType::configuration, 0, 9));
        }
    });
    R::vector();
    Explorer::reset();
    REQUIRE(landed);
    const bool stale = stall ? R::Sim::ep0_stalled() : R::Sim::in_offered(0);
    R::Sim::skip_second_read = false;
    return stale;
}
}  // namespace

TEST_CASE_TEMPLATE("a setup packet between a hand-over's read and its store leaves no stale offer: the second read",
                   R, One, Deep, H5) {
    // The store computed from a read made before the setup packet landed
    // offers the abandoned request's packet over the block's own withdraw;
    // the controller's second read takes it back before the host's next
    // token. Without that read the stale packet goes - the case sees it.
    CHECK_FALSE(stale_after_reading_race<R>(true, false));
    R::settle();
    auto p = R::Sim::host_in(0);
    REQUIRE(p.has_value());
    CHECK(p->size() == 9u);   // the new request's answer, never the abandoned 18 bytes
    R::settle();
    (void)R::Sim::host_out(0, {});
    R::settle();
    CHECK(R::Sim::violations == 0u);
    R::detach();

    // Without the second read: on the STM32H5's shape nothing else takes
    // the stale offer back, and the abandoned answer reaches the host; on
    // the others the device's last look of the pass (withdraw_if_overtaken())
    // withdraws it too, a second line the H5's block does not need at the
    // setup packet itself.
    const bool stale = stale_after_reading_race<R>(false, false);
    if constexpr (R::Sim::withdraws_itself) {
        CHECK(stale);
        p = R::Sim::host_in(0);
        REQUIRE(p.has_value());
        CHECK(p->size() == 18u);
    } else {
        CHECK_FALSE(stale);
    }
    R::detach();
}

TEST_CASE_TEMPLATE("a setup packet that overtakes SET_ADDRESS's status leaves the device at the address the host uses",
                   R, One, Deep) {
    // The deep shape takes the address before the status stage (as the
    // STM32F4's core does): the early write is put back when a setup packet,
    // sent at the old address, overtakes the status hand-over.
    R::fresh();
    R::attach();
    R::Sim::host_reset();
    R::settle();
    R::Sim::host_setup({0x00, UsbRequest::set_address, 9, 0, 0});
    R::vector();
    (void)R::Kernel::step();   // the answer published, the vector pended
    static bool landed;
    landed = false;
    std::vector<uint32_t> every(2000);
    for (uint32_t i = 0; i < every.size(); ++i) {
        every[i] = i;
    }
    Explorer::reset(every, [] {
        if (R::Sim::step == R::Sim::SimStep::reading && !landed) {
            landed = true;
            R::Sim::host_setup(get_descriptor(UsbDescriptorType::device, 0, 18));
        }
    });
    R::vector();
    Explorer::reset();
    REQUIRE(landed);
    CHECK(R::Sim::address == 0u);
    R::settle();
    const auto p = R::Sim::host_in(0);   // the newer request answered, at address zero
    REQUIRE(p.has_value());
    CHECK(p->size() == 18u);
    CHECK(R::Sim::address == 0u);
    R::settle();
    R::detach();
}

TEST_CASE_TEMPLATE("a setup packet between a stall's read and its store leaves endpoint zero unstalled", R, One, Deep,
                   H5) {
    CHECK_FALSE(stale_after_reading_race<R>(true, true));
    R::settle();
    const auto p = R::Sim::host_in(0);
    REQUIRE(p.has_value());
    CHECK(p->size() == 9u);
    R::settle();
    (void)R::Sim::host_out(0, {});
    R::settle();
    CHECK(R::Sim::violations == 0u);
    R::detach();

    CHECK(stale_after_reading_race<R>(false, true));   // without the second read the newer request is stalled
    R::detach();
}

namespace {
/// A controller whose withdraw verbs do nothing but whose block keeps
/// endpoint zero's offers over a setup packet: no silicon in view, the
/// control that shows the next case depends on the block's own withdraw.
constexpr SimUsbShape keeps_and_withdraws_nothing{.out_slots = 2, .address_before_status = false, .keeps_offers = true,
                                                  .withdraws_itself = true, .queues = true, .memory = 1024};
using Broken = Rig<keeps_and_withdraws_nothing>;

/// A late answer offered, a new setup packet, the vector: what the host's
/// next IN token on endpoint zero takes before the dispatch answers.
template <typename R>
std::optional<std::vector<uint8_t>> taken_after_new_setup() {
    R::enumerate();
    R::Sim::host_setup(get_descriptor(UsbDescriptorType::device, 0, 18));
    R::settle();
    REQUIRE(R::Sim::in_offered(0));
    R::Sim::host_setup(get_descriptor(UsbDescriptorType::configuration, 0, 9));
    R::vector();
    return R::Sim::host_in(0);
}
}  // namespace

TEST_CASE("a block that withdraws endpoint zero itself at a setup packet needs no withdraw from the controller") {
    // The STM32H5's: withdraw_control() does nothing, the block having NAKed
    // both directions as it took the setup packet - the stale offer never
    // reaches the host, and the new request is answered.
    CHECK_FALSE(taken_after_new_setup<H5>().has_value());
    CHECK(H5::Sim::withdraws >= 1u);
    H5::settle();
    auto p = H5::Sim::host_in(0);
    REQUIRE(p.has_value());
    CHECK(p->size() == 9u);
    H5::settle();
    (void)H5::Sim::host_out(0, {});
    H5::settle();
    CHECK(H5::Sim::violations == 0u);
    H5::detach();
    // The same controller over a block that kept its offers: the abandoned
    // answer goes. The property is the block's, and the controller's empty
    // withdraw is right only where the block has it.
    const auto stale = taken_after_new_setup<Broken>();
    REQUIRE(stale.has_value());
    CHECK(stale->size() == 18u);
    Broken::detach();
}

TEST_CASE_TEMPLATE("with no supply events, a cable pulled reads as a suspend: the port closed, print at once", R, One,
                   H5) {
    // The STM32H5's block has no VBUS input, so nothing reports the supply;
    // a board with its own supply sees the bus go idle, and the block
    // reports a suspend after 3 ms of it. The device stays attached and
    // configured, suspended; the port is closed, so a print returns at once
    // with nothing written; the plug back in is the host's bus reset, which
    // ends the suspend, and a fresh enumeration.
    R::enumerate();
    REQUIRE(R::Port::tx_state() == PortState::open);
    const UsbDeviceTallies t0 = R::Device::tallies();
    R::Sim::host_suspend();
    R::settle();
    CHECK(R::Device::state().state == UsbBusState::configured);
    CHECK(R::Device::state().suspended);
    CHECK(R::Device::sleep_ceiling() == SleepDepth{R::Sim::suspended_ceiling});
    CHECK(R::Port::tx_state() == PortState::closed);
    const PrintOutcome out = print(typename R::Port{}, "hello");
    CHECK(out.state == PortState::closed);
    CHECK(out.written == 0u);
    CHECK(since(R::Device::tallies().supply_losses, t0.supply_losses) == 0u);
    R::Sim::host_reset();
    R::settle();
    CHECK_FALSE(R::Device::state().suspended);
    CHECK(R::Device::state().state == UsbBusState::defaulted);
    REQUIRE(R::control_write({0x00, UsbRequest::set_address, 9, 0, 0}));
    REQUIRE(R::control_write({0x00, UsbRequest::set_configuration, 1, 0, 0}));
    CHECK(R::Port::tx_state() == PortState::open);
    CHECK(R::Sim::violations == 0u);
    R::detach();
}

// =============================================================================
// the doorbell, the worst wait, the detach's rest
// =============================================================================

TEST_CASE_TEMPLATE("a request dispatched ahead of a queued news event does not ring a second one", R, One, Deep) {
    R::enumerate();
    REQUIRE(post<typename R::Device>(UsbAttach{}));   // attached: answered at once when dispatched
    R::Sim::host_suspend();
    R::vector();   // the news rung behind the request
    REQUIRE(R::Device::queue.size() == 2u);
    (void)R::Kernel::step();   // the request: it reads the words, and leaves the doorbell shut
    CHECK(R::Device::state().suspended);
    R::Sim::host_resume();
    R::vector();   // a word moved while the news event is still queued: no second one
    CHECK(R::Device::queue.size() == 1u);
    R::settle();
    CHECK_FALSE(R::Device::state().suspended);
    // The news event dispatched opened the doorbell again: the next word rings.
    R::Sim::host_suspend();
    R::vector();
    CHECK(R::Device::queue.size() == 1u);
    R::settle();
    R::Sim::host_resume();
    R::settle();
    R::detach();
}

TEST_CASE_TEMPLATE("a request's dispatch against the vector at every point: one news event queued at most", R, One,
                   Deep) {
    const auto setup = [] {
        R::enumerate();
        REQUIRE(post<typename R::Device>(UsbAttach{}));
        R::Sim::host_suspend();
        R::vector();   // [request, news]
        REQUIRE(R::Device::queue.size() == 2u);
    };
    setup();
    const uint32_t points = points_of([] { (void)R::Kernel::step(); });
    R::settle();
    R::Sim::host_resume();
    R::settle();
    R::detach();
    for (uint32_t k = 0; k <= points; ++k) {
        setup();
        static bool toggled;
        toggled = false;
        Explorer::reset({k}, [] {
            if (R::Sim::in_vector) {
                return;
            }
            toggled = true;
            R::Sim::host_resume();
            R::vector_if_due();
        });
        (void)R::Kernel::step();   // the request's dispatch
        Explorer::reset();
        if (!toggled) {
            R::Sim::host_resume();
            R::vector();
        }
        INFO("point " << k);
        CHECK(R::Device::queue.size() == 1u);   // the first news event, and no second
        R::settle();
        CHECK_FALSE(R::Device::state().suspended);
        R::detach();
    }
}

TEST_CASE_TEMPLATE("the status stage and the next setup packet against the dispatch at every point: CONFIGURED kept",
                   R, One, Deep) {
    // SET_CONFIGURATION(1) answered, its status stage taken by the host,
    // the vector not yet run; then a dispatch (an attach while attached
    // reads the news first) with the vector run at each of its points,
    // carrying the status stage's completion and the next setup packet
    // together. However the two land against the dispatch's loads, the
    // configuration must be reported.
    const auto setup = [] {
        R::fresh();
        R::attach();
        R::Sim::host_reset();
        R::settle();
        (void)R::control_read(get_descriptor(UsbDescriptorType::device, 0, 64));
        REQUIRE(R::control_write({0x00, UsbRequest::set_address, 7, 0, 0}));
        (void)R::control_read(get_descriptor(UsbDescriptorType::configuration, 0, 255));
        R::Sim::host_setup({0x00, UsbRequest::set_configuration, 1, 0, 0});
        R::settle();
        REQUIRE(R::Device::state().state == UsbBusState::addressed);
        const auto status = R::Sim::host_in(0);
        REQUIRE(status.has_value());
        REQUIRE(post<typename R::Device>(UsbAttach{}));
    };
    const auto next_setup = [] { R::Sim::host_setup(get_descriptor(UsbDescriptorType::device, 0, 18)); };
    setup();
    const uint32_t points = points_of([] { (void)R::Kernel::step(); });
    R::settle();
    R::detach();
    for (uint32_t k = 0; k <= points; ++k) {
        setup();
        static bool toggled;
        toggled = false;
        Explorer::reset({k}, [] {
            if (R::Sim::in_vector) {
                return;
            }
            toggled = true;
            R::Sim::host_setup(get_descriptor(UsbDescriptorType::device, 0, 18));
            R::vector();
        });
        (void)R::Kernel::step();
        Explorer::reset();
        if (!toggled) {
            next_setup();
            R::vector();
        }
        R::settle();
        INFO("point " << k);
        CHECK(R::Device::state().state == UsbBusState::configured);
        R::detach();
    }
}

TEST_CASE_TEMPLATE("the worst wait is the session's: zero at a bus reset, and a control write's data phase counts", R, One,
                   Deep) {
    R::enumerate();
    R::Sim::host_setup(get_descriptor(UsbDescriptorType::device, 0, 18));
    R::vector();
    XP::ticks += 7;
    R::settle();
    CHECK(R::Device::tallies().worst_answer_ticks == 7u);
    (void)R::Sim::host_in(0);
    R::settle();
    (void)R::Sim::host_out(0, {});
    R::settle();
    R::Sim::host_reset();
    R::settle();
    CHECK(R::Device::tallies().worst_answer_ticks == 0u);   // a new session
    // The data phase: the setup answered at once, the data waits 5 ticks for
    // the dispatch that lets the status stage go.
    R::Sim::host_setup({0x21, UsbCdcRequest::set_line_coding, 0, 0, 7});
    R::settle();
    const uint8_t coding[7] = {0x00, 0x96, 0x00, 0x00, 0, 0, 8};   // 38400
    REQUIRE(R::Sim::host_out(0, coding));
    R::vector();
    XP::ticks += 5;
    R::settle();
    CHECK(R::Device::tallies().worst_answer_ticks == 5u);
    const auto status = R::Sim::host_in(0);
    REQUIRE(status.has_value());
    R::settle();
    CHECK(R::Port::line_coding().baud == 38400u);
    R::detach();
    R::attach();   // an attach starts the count over too
    CHECK(R::Device::tallies().worst_answer_ticks == 0u);
    R::detach();
}

TEST_CASE_TEMPLATE("a detach puts every class at rest: nothing in flight or armed, the gap marked, the port idle", R, One,
                   Deep) {
    R::enumerate();
    const uint8_t old_bytes[3] = {'o', 'l', 'd'};
    REQUIRE(R::Sim::host_out(2, old_bytes));
    R::settle();
    const uint8_t out_bytes[10] = {1, 2, 3, 4, 5, 6, 7, 8, 9, 10};
    REQUIRE(R::Port::write_bulk(out_bytes).n == 10u);
    R::settle();
    REQUIRE(R::Port::in_flight() == 1u);
    const uint32_t skips = R::Port::rx_skips();
    R::detach();
    CHECK(R::Port::in_flight() == 0u);
    CHECK(R::Port::armed() == 0u);
    CHECK(R::Port::tx_idle());   // the packet in flight dropped, nothing queued
    CHECK(R::Port::tx_state() == PortState::closed);
    // The gap is the detach's: the reader's next look sees it, whatever the
    // next session brings.
    const RxRun gap = R::Port::read_span();
    CHECK(gap.after_gap);
    CHECK(gap.bytes.empty());
    CHECK(R::Port::rx_skips() != skips);
    // The next session starts clean: configured with every credit armed.
    XP::ticks += 200;
    R::attach();
    R::Sim::host_reset();
    R::settle();
    REQUIRE(R::control_write({0x00, UsbRequest::set_address, 4, 0, 0}));
    REQUIRE(R::control_write({0x00, UsbRequest::set_configuration, 1, 0, 0}));
    CHECK(R::Port::armed() == R::Port::credits);
    CHECK(R::Sim::violations == 0u);
    R::detach();
}

// =============================================================================
// the drop instant is the controller's
// =============================================================================

TEST_CASE_TEMPLATE("a warm boot takes the line down at the device's init; two control planes read one drop instant", R,
                   One, Deep) {
    R::fresh(BootCause::software);
    CHECK(R::Sim::line_downs == 1u);   // the device's init(), before any event
    CHECK_FALSE(R::Sim::pulled_up);
    CHECK(R::Device::dropped_at() == R::Sim::dropped_at());
    XP::ticks = 500;   // the program asks long after: the minimum has passed since the drop
    R::attach();
    CHECK(R::Sim::pulled_up);   // at once
    CHECK(R::Device::raised_at() == 500u);
    // A drop stamped by the controller (another control plane's detach,
    // played by the verb) holds this device's next raise back too.
    R::detach();
    XP::ticks = 650;
    {
        R::Sim::in_vector = false;
        typename R::Sim::LineGuard line;
        const uint8_t saved = dispatching<XP>;
        dispatching<XP> = 0;   // the other device's dispatch
        R::Sim::template connect<XP>(false);
        dispatching<XP> = saved;
    }
    R::attach();
    CHECK_FALSE(R::Sim::pulled_up);
    XP::ticks = 650 + 101;
    R::settle();
    CHECK(R::Sim::pulled_up);
    CHECK(R::Sim::violations == 0u);
    R::detach();
}

namespace {
/// A second control plane over the one-deep rig's controller, with a port
/// type of its own (two control planes never share a class), and a kernel
/// over both devices: the controller's cold line and drop instant are the
/// controller's, shared by the two.
using Port2 = UsbCdcPort<One::Sim, XP, 0, 1, 2, 128, 128>;
struct Descriptors2 {
    static constexpr auto device =
        usb_device_descriptor({.vendor_id = 0x1209, .product_id = 0x0002, .device_class = 2});
    static constexpr auto configuration =
        usb_concat(usb_configuration_head(9 + Port2::descriptor_bytes, Port2::interface_count), Port2::descriptors);
    static std::span<const uint8_t> string(uint8_t) { return {}; }
};
using Device2 = UsbControlPlane<One::Sim, XP, TestClock, Descriptors2, Port2>;
using Kernel2 = Tenuto<XP, One::Device, Device2, One::App>;

void settle2() {
    for (int i = 0; i < 500; ++i) {
        bool any = false;
        if (One::Sim::would_run()) {
            One::Sim::pended = false;
            One::Sim::in_vector = true;
            XP::in_isr = true;
            (void)One::Device::isr();
            (void)Device2::isr();
            XP::in_isr = false;
            One::Sim::in_vector = false;
            any = true;
        }
        (void)TimeEvents<XP>::process();
        any = Kernel2::step() || any;
        if (!any) {
            return;
        }
    }
    FAIL("the two-plane rig did not settle");
}
}  // namespace

TEST_CASE("a cold boot's free raise is the controller's: the second control plane waits the minimum after the first's drop") {
    Explorer::reset();
    TimeEvents<XP>::clear_all();
    while (One::Device::queue.pop()) {
    }
    while (Device2::queue.pop()) {
    }
    while (One::App::queue.pop()) {
    }
    One::Sim::clear();
    XP::reset();
    One::Sim::boot = BootCause::power_on;
    Kernel2::init_all();
    settle2();
    CHECK(One::Sim::line_downs == 0u);   // a cold line: neither device's init() took it down
    REQUIRE(post<One::Device>(UsbAttach{reply_to<One::App, UsbAttachReply>()}));
    settle2();
    CHECK(One::Sim::pulled_up);   // the first raise since the cold boot: at once
    REQUIRE(post<One::Device>(UsbDetach{reply_to<One::App, UsbDetached>()}));
    settle2();
    CHECK_FALSE(One::Sim::pulled_up);
    const uint32_t drop = One::Sim::dropped_at();
    XP::ticks += 10;
    REQUIRE(post<Device2>(UsbAttach{reply_to<One::App, UsbAttachReply>()}));
    settle2();
    CHECK_FALSE(One::Sim::pulled_up);   // the line has risen since the boot: the minimum from the drop
    CHECK(Device2::state().state == UsbBusState::attaching);
    XP::ticks = drop + ticks_from_ms<XP>(One::Sim::min_detach_ms);
    settle2();
    CHECK_FALSE(One::Sim::pulled_up);   // one tick short (the minimum-wait rule)
    XP::ticks = drop + ticks_from_ms<XP>(One::Sim::min_detach_ms) + 1u;
    settle2();
    CHECK(One::Sim::pulled_up);
    CHECK(One::Sim::violations == 0u);
    REQUIRE(post<Device2>(UsbDetach{reply_to<One::App, UsbDetached>()}));
    settle2();
}

// =============================================================================
// a bus reset and a detach end a suspend
// =============================================================================

TEST_CASE_TEMPLATE("a bus reset, a detach and a supply's loss end a suspend: the device reads not suspended", R, One,
                   Deep) {
    R::fresh();
    R::attach();
    // The bus idle between the raise and the host's first reset is reported
    // as a suspend; the reset that follows ends it.
    R::Sim::host_suspend();
    R::settle();
    CHECK(R::Device::state().suspended);
    CHECK(R::Device::sleep_ceiling() == SleepDepth{R::Sim::suspended_ceiling});
    R::Sim::host_reset();
    R::settle();
    CHECK_FALSE(R::Device::state().suspended);
    CHECK(R::Device::sleep_ceiling() == SleepDepth{R::Sim::attached_ceiling});
    // The two in one report: the reset came after the suspend and ended it.
    R::Sim::host_suspend();
    R::Sim::host_reset();
    R::settle();
    CHECK_FALSE(R::Device::state().suspended);
    REQUIRE(R::control_write({0x00, UsbRequest::set_address, 7, 0, 0}));
    REQUIRE(R::control_write({0x00, UsbRequest::set_configuration, 1, 0, 0}));
    CHECK(R::Port::tx_state() == PortState::open);
    // A suspend while configured, then a detach: the next session starts
    // not suspended, its address zero until the host gives one.
    R::Sim::host_suspend();
    R::settle();
    CHECK(R::Device::state().suspended);
    CHECK(R::Port::tx_state() == PortState::closed);   // closed while suspended
    R::detach();
    CHECK_FALSE(R::Device::state().suspended);
    CHECK(R::Device::address() == 0u);
    XP::ticks += 200;
    R::attach();
    CHECK_FALSE(R::Device::state().suspended);
    CHECK(R::Device::sleep_ceiling() == SleepDepth{R::Sim::attached_ceiling});
    // A suspend, then the cable's supply gone: the session ends there too.
    R::Sim::host_suspend();
    R::settle();
    REQUIRE(R::Device::state().suspended);
    R::Sim::supply_lost();
    R::settle();
    CHECK_FALSE(R::Device::state().suspended);
    CHECK(R::Sim::violations == 0u);
    R::detach();
}

// =============================================================================
// the four interleavings the device's dispatch adds
// =============================================================================

namespace {
/// A re-attach and a fresh enumeration, without fresh()'s clear: what the
/// rings hold survives (the session boundary's rules).
template <typename R>
void reenumerate() {
    XP::ticks += 200;
    R::attach();
    R::Sim::host_reset();
    R::settle();
    REQUIRE(R::control_write({0x00, UsbRequest::set_address, 6, 0, 0}));
    REQUIRE(R::control_write({0x00, UsbRequest::set_configuration, 1, 0, 0}));
    const RxRun gap = R::Port::read_span();   // the reader's duty: a gap the detach left
    (void)gap;
    R::settle();
}
}  // namespace

TEST_CASE_TEMPLATE("a detach against a writer: the write answers closed or what it took, and what it took leaves whole",
                   R, One, Deep) {
    both_vectors<R>([&] {
        std::vector<uint8_t> second(40);
        for (size_t i = 0; i < second.size(); ++i) {
            second[i] = static_cast<uint8_t>(50 + i);
        }
        const auto setup = [] {
            R::enumerate();
            const uint8_t first[64] = {9};
            REQUIRE(R::Port::write_bulk(first).n == 64u);
            R::settle();   // the first packet in flight
            REQUIRE(R::Port::in_flight() == 1u);
        };
        setup();
        const uint32_t points = points_of([&] { (void)R::Port::write_bulk(second); });
        R::detach();
        for (uint32_t k = 0; k <= points; ++k) {
            setup();
            // At point k the device's dispatch of a UsbDetach preempts the
            // writer, as an object listed before the writer's would under Rubato.
            Explorer::reset({k}, [] {
                if (R::Sim::in_vector) {
                    return;
                }
                (void)post<typename R::Device>(UsbDetach{});
                while (R::Kernel::step()) {
                }
            });
            const Taken t = R::Port::write_bulk(second);
            const bool ran = Explorer::ran != 0u;
            Explorer::reset();
            if (!ran) {
                (void)post<typename R::Device>(UsbDetach{});
            }
            R::settle();
            INFO("point " << k);
            CHECK(R::Device::state().state == UsbBusState::detached);
            CHECK(R::Port::in_flight() == 0u);
            CHECK(((t.state == PortState::closed && t.n == 0u) || t.n == 40u));
            // What the write took leaves whole in the next session; the packet in
            // flight at the detach is the one a session boundary loses.
            reenumerate<R>();
            const std::vector<uint8_t> got = R::host_drain_in();
            CHECK(got.size() == t.n);
            CHECK(std::equal(got.begin(), got.end(), second.begin()));
            R::detach();
        }
    });
}

TEST_CASE_TEMPLATE("a discard against the vector's serve: the ring emptied, never a packet cut or sent twice", R, One,
                   Deep) {
    both_vectors<R>([&] {
        std::vector<uint8_t> second(40);
        for (size_t i = 0; i < second.size(); ++i) {
            second[i] = static_cast<uint8_t>(150 + i);
        }
        const auto setup = [&second] {
            R::enumerate();
            const uint8_t first[64] = {3};
            REQUIRE(R::Port::write_bulk(first).n == 64u);
            R::settle();
            REQUIRE(R::Port::in_flight() == 1u);
            REQUIRE(R::Port::write_bulk(second).n == 40u);   // queued behind the packet in flight
        };
        setup();
        const uint32_t points = points_of([] { R::Port::discard(); });
        R::detach();
        for (uint32_t k = 0; k <= points; ++k) {
            setup();
            static std::vector<uint8_t> taken;
            taken.clear();
            // At point k the host takes the packet in flight and the vector runs,
            // its serve() launching what the ring holds if the discard has not
            // been published yet.
            Explorer::reset({k}, [] {
                if (const auto p = R::Sim::host_in(2)) {
                    taken.insert(taken.end(), p->begin(), p->end());
                }
                R::vector_if_due();
            });
            R::Port::discard();
            Explorer::reset();
            R::settle();
            const std::vector<uint8_t> rest = R::host_drain_in();
            taken.insert(taken.end(), rest.begin(), rest.end());
            INFO("point " << k);
            // The first packet, then either the whole second run or nothing of it.
            REQUIRE(taken.size() >= 64u);
            CHECK(((taken.size() == 64u) ||
                   (taken.size() == 104u && std::equal(second.begin(), second.end(), taken.begin() + 64))));
            CHECK(R::Port::tx_idle());
            R::detach();
        }
    });
}

TEST_CASE_TEMPLATE("the line coding read by an object that preempts the dispatch writing it: one coding, never two halves",
                   R, One, Deep) {
    const uint8_t a[7] = {0x00, 0xC2, 0x01, 0x00, 0, 0, 8};   // 115200 none 8
    const uint8_t b[7] = {0x40, 0x42, 0x0F, 0x00, 2, 2, 7};   // 1000000 even 7, two stop bits
    const auto setup = [&] {
        R::enumerate();
        REQUIRE(R::control_write({0x21, UsbCdcRequest::set_line_coding, 0, 0, 7}, a));
        R::Sim::host_setup({0x21, UsbCdcRequest::set_line_coding, 0, 0, 7});
        R::settle();   // the RECEIVE armed
        REQUIRE(R::Sim::host_out(0, b));
        R::vector();   // the data handed over, news rung; the dispatch not yet run
    };
    setup();
    const uint32_t points = points_of([] { (void)R::Kernel::step(); });
    R::settle();
    R::detach();
    for (uint32_t k = 0; k <= points; ++k) {
        setup();
        static UsbLineCoding seen;
        static bool read;
        read = false;
        Explorer::reset({k}, [] {
            if (R::Sim::in_vector) {
                return;
            }
            seen = R::Port::line_coding();   // the reader, preempting the dispatch
            read = true;
        });
        (void)R::Kernel::step();   // the dispatch that writes the coding
        Explorer::reset();
        if (!read) {
            seen = R::Port::line_coding();
        }
        INFO("point " << k);
        const bool is_a = seen.baud == 115200u && seen.parity == 0u && seen.data_bits == 8u && seen.stop_bits == 0u;
        const bool is_b = seen.baud == 1'000'000u && seen.parity == 2u && seen.data_bits == 7u && seen.stop_bits == 2u;
        CHECK((is_a || is_b));
        R::settle();
        (void)R::Sim::host_in(0);
        R::settle();
        CHECK(R::Port::line_coding().baud == 1'000'000u);
        R::detach();
    }
}

TEST_CASE_TEMPLATE("state() read by an object that preempts the dispatch of a bus reset: one state, never a third", R,
                   One, Deep) {
    const auto setup = [] {
        R::enumerate();
        R::Sim::host_reset();
        R::vector();   // the reset in the vector; the dispatch not yet run
    };
    setup();
    const uint32_t points = points_of([] { (void)R::Kernel::step(); });
    R::settle();
    R::detach();
    for (uint32_t k = 0; k <= points; ++k) {
        setup();
        static UsbDeviceStatus seen;
        static bool read;
        read = false;
        Explorer::reset({k}, [] {
            if (R::Sim::in_vector) {
                return;
            }
            seen = R::Device::state();
            read = true;
        });
        (void)R::Kernel::step();
        Explorer::reset();
        if (!read) {
            seen = R::Device::state();
        }
        INFO("point " << k);
        CHECK((seen.state == UsbBusState::configured || seen.state == UsbBusState::defaulted));
        CHECK_FALSE(seen.suspended);
        R::settle();
        CHECK(R::Device::state().state == UsbBusState::defaulted);
        R::detach();
    }
}

TEST_CASE("a bulk pair on one number takes the controller's shared credits, a pair on two numbers its own") {
    // The port's default puts the bulk IN on the bulk OUT's number, as the
    // rig does: there the USBFS-like controller holds one reception, and
    // the port arms one; given its own number the IN leaves the OUT both.
    using Fs = Rig<fs_like, 256, 256>;
    using Split = UsbCdcPort<SimUsbController<XP, fs_like>, XP, 0, 1, 2, 256, 256, 3>;
    static_assert(Fs::Port::credits == 1u);
    static_assert(Split::credits == 2u);
    static_assert(One::Port::credits == 1u && Deep::Port::credits == 3u);
}

TEST_CASE("on a number with an IN too, every reception the port counts is one the host can fill") {
    // A credit the port counted while the controller held the host at NAK
    // would leave a reader waiting for more than the ring holds hung. On
    // the USBFS-like shape the port arms the one reception the shared
    // number takes; a reader that drains packet by packet, with the ring
    // between one and two packets of room, gets every byte the host sends.
    using Fs = Rig<fs_like, 256, 256>;
    Fs::enumerate();
    CHECK(Fs::Port::armed() == 1u);
    CHECK(Fs::Sim::out_armed(2) == 1u);
    uint8_t packet[64];
    uint32_t sent = 0;
    uint32_t got = 0;
    uint8_t next = 0;
    uint8_t expect = 0;
    bool in_order = true;
    for (int round = 0; round < 40; ++round) {
        for (uint8_t& b : packet) {
            b = next++;
        }
        if (Fs::Sim::host_out(2, packet)) {
            sent += sizeof packet;
        } else {
            next = static_cast<uint8_t>(next - sizeof packet);   // NAK: the host sends it again later
        }
        Fs::settle();
        // The port's count of armed receptions is the controller's.
        CHECK(Fs::Port::armed() == Fs::Sim::out_armed(2));
        // Read less than a packet each round, so the ring's room crosses
        // the one-to-two-packet band the finding lived in.
        for (int i = 0; i < 48; ++i) {
            const std::optional<uint8_t> b = Fs::Port::read_byte();
            if (!b) {
                break;
            }
            in_order = in_order && *b == expect;
            ++expect;
            ++got;
            Fs::vector_if_due();
        }
        Fs::settle();
    }
    for (;;) {
        const std::optional<uint8_t> b = Fs::Port::read_byte();
        if (!b) {
            break;
        }
        in_order = in_order && *b == expect;
        ++expect;
        ++got;
        Fs::vector_if_due();
    }
    CHECK(sent >= 40u * 32u);
    CHECK(got == sent);
    CHECK(in_order);
    CHECK(Fs::Port::armed() == 1u);
    CHECK(Fs::Sim::out_armed(2) == 1u);
    CHECK(Fs::Sim::refusals == 0u);
    CHECK(Fs::Sim::parked == 0u);   // a port that counted the controller's out_slots would park one
    CHECK(Fs::Sim::violations == 0u);
    Fs::detach();
}

TEST_CASE_TEMPLATE("an endpoint zero packet the controller holds goes at its next entry, and a setup packet first "
                   "withdraws it",
                   R, One, Deep, H5) {
    // The contract's `offered` for a controller that holds endpoint zero's
    // IN packet until it can hand it over safely (the CH32's USBFS with its
    // engine busy at the look): the host meets NAK until the controller's
    // next vector entry, then the packet; and a setup packet that comes
    // first withdraws it, the new request answered and nothing of the old.
    R::enumerate();
    R::Sim::hold_next = true;
    R::Sim::host_setup(get_descriptor(UsbDescriptorType::device, 0, 18));
    const uint32_t runs = R::vector_runs;
    R::settle();
    CHECK(R::Sim::holds == 1u);
    CHECK(R::vector_runs >= runs + 2u);   // the setup's entry, and the held packet's
    const auto d = R::Sim::host_in(0);
    REQUIRE(d.has_value());
    CHECK(d->size() == 18u);
    R::settle();
    (void)R::Sim::host_out(0, {});
    R::settle();

    // Held again, and a new setup packet before the controller's next
    // entry: the held packet never reaches the host.
    R::Sim::hold_next = true;
    R::Sim::host_setup(get_descriptor(UsbDescriptorType::device, 0, 18));
    R::vector();                       // the setup's entry: the answer is queued
    (void)R::Kernel::step();           // the dispatch answers it
    R::vector();                       // the pass carries it out: held
    CHECK(R::Sim::holds == 2u);
    R::Sim::host_setup(get_descriptor(UsbDescriptorType::configuration, 0, 9));
    R::settle();
    const auto c = R::Sim::host_in(0);
    REQUIRE(c.has_value());
    CHECK(c->size() == 9u);
    R::settle();
    (void)R::Sim::host_out(0, {});
    R::settle();
    CHECK(R::Sim::violations == 0u);
    R::detach();
}
