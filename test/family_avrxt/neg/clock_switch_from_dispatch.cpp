// mcu: avr128db48 avr128da48 avr64ea48
// The accident the rule is for: an active object's dispatch that switches
// the clock by hand. No key is in its reach and the unkeyed switch is the
// library's own, so the dispatch does not compile.
#include <stdint.h>

#include "avrxt/clock.hpp"
#include "kernel/fsm.hpp"
#include "kernel/event_queue.hpp"

struct User {
    static constexpr bool serves(uint32_t) { return true; }
    static brio::ClockReady prepare(uint32_t) { return brio::ClockReady::ready; }
    static void commit(uint32_t) {}
};
using SysClock = brio::DynamicClock<brio::Clock<brio::ClockSource::internal, brio::has_oschf_frqsel ? 24'000'000 : 20'000'000>, User>;

struct Go {};
struct Speedy : brio::Fsm<Speedy, Go> {
    static void init() { start(&only); }
    static Status only(const Event& e) {
        return brio::match(e,
            [](brio::Entry) { return handled(); },
            [](brio::Exit) { return handled(); },
            [](Go) {
                (void)SysClock::set(SysClock::rate_hz(1));
                return handled();
            });
    }
};
void f() { Speedy::init(); }
