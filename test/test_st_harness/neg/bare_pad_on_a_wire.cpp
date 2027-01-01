// A program that takes for bare a pad the table puts on a wire.
// refused: the_boards_table_has_no_such_pad

#include "host/sim_gpio_v2.hpp"
#include "../../st/harness.hpp"

using namespace brio;

struct Table {
    static constexpr const char* board = "a board";
    static constexpr std::array<HarnessNet, partner::net_count> nets{{
        net_of(Net::sck, {'B', 3}, {'B', 13}), no_net(Net::miso, "none"), no_net(Net::mosi, "none"),
        no_net(Net::nss, "none"), no_net(Net::rdy, "none"), no_net(Net::scl, "none"),
        no_net(Net::sda, "none"), no_net(Net::tx_rx, "none"), no_net(Net::rx_tx, "none"),
        no_net(Net::cts_rts, "none")}};
    static constexpr std::array<HarnessWire, 0> own{};
    static constexpr std::array<HarnessBare, 1> bare{{{{'B', 0}, "the D/C line"}}};
    static constexpr std::array<HarnessFixed, 1> fixed{{{{'A', 9}, "the console"}}};
};
using Nets = Harness<Table, SimGpio<sim_gpio_analog>>;

constexpr auto pin = Nets::bare('B', 3);
