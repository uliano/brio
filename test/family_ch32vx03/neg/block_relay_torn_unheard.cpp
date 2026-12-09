// mcu: ch32v203c8 ch32v303vc
// A RELAY OVER A SOURCE THAT CAN TEAR, AND A SUBSCRIBER THAT CANNOT HEAR IT.
// The CH32V203's and CH32V303's DmaPingPongEngine rides one circular channel
// and can write a lent block under its holder (can_tear); the relay then
// publishes BlockTorn, and a subscriber whose Event list has no BlockTorn
// could never learn that the block it read was overwritten - refused at
// compile time (util/block_stream.hpp).
#include "ch32vx03/dma.hpp"
#include "ch32vx03/platform.hpp"
#include "kernel/fsm.hpp"
#include "util/block_stream.hpp"

using P = brio::Ch32vx03Platform<>;
using Row = brio::DmaRequestOf<brio::DmaRequest::adc1>;
using Source = brio::DmaPingPongEngine<Row::controller, Row::channel, uint16_t>;

struct Deaf : brio::Fsm<Deaf, brio::BlockReady<uint16_t>> {
    static inline brio::EventQueue<Event, 4, P> queue;
    static void init() { start(&only); }
    static void dispatch(const Event& e) { Fsm::dispatch(e); }
    static Status only(const Event&) { return handled(); }
};

using Relay = brio::BlockRelay<P, brio::Subscribers<Deaf>, Source>;
void f() { Relay::init(); }
