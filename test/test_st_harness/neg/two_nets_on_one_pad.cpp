// A table in which two nets share a pad and do not say so.
// refused: two wires share a pad and do not say so

#include "host/sim_gpio_v2.hpp"
#include "../../st/harness.hpp"

using namespace brio;

struct Table {
    static constexpr const char* board = "a board";
    static constexpr std::array<HarnessNet, partner::net_count> nets{{
        net_of(Net::sck, {'B', 3}, {'B', 13}), no_net(Net::miso, "none"), no_net(Net::mosi, "none"),
        no_net(Net::nss, "none"), no_net(Net::rdy, "none"), net_of(Net::scl, {'B', 6}, {'B', 13}),
        no_net(Net::sda, "none"), no_net(Net::tx_rx, "none"), no_net(Net::rx_tx, "none"),
        no_net(Net::cts_rts, "none")}};
    static constexpr std::array<HarnessWire, 0> own{};
    static constexpr std::array<HarnessBare, 1> bare{{{{'B', 0}, "the D/C line"}}};
    static constexpr std::array<HarnessFixed, 1> fixed{{{{'A', 9}, "the console"}}};
};
using Nets = Harness<Table, SimGpio<sim_gpio_analog>>;

constexpr auto pin = Nets::near(Net::scl);
