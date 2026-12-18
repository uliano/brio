// mcu: stm32g474xx stm32g431xx
// expect: is private within this context
// The accident the rule is for: an active object's dispatch that switches
// the clock by hand. No key is in its reach and the unkeyed switch is the
// library's own, so the dispatch does not compile.
#include <stdint.h>

#include "stm32g4/clock.hpp"
#include "kernel/fsm.hpp"
#include "kernel/event_queue.hpp"

struct User {
    static constexpr bool serves(uint32_t) { return true; }
    static brio::ClockReady prepare(uint32_t) { return brio::ClockReady::ready; }
    static void commit(uint32_t) {}
};
using SysClock = brio::DynamicClock<brio::Rates<brio::Clock<brio::ClockSource::hsi, 16'000'000>>, User>;

struct Go {};
struct Speedy : brio::Fsm<Speedy, Go> {
    static void init() { start(&only); }
    static Status only(const Event& e) {
        return brio::match(e,
            [](brio::Entry) { return handled(); },
            [](brio::Exit) { return handled(); },
            [](Go) {
                (void)SysClock::set(16'000'000);
                return handled();
            });
    }
};
void f() { Speedy::init(); }
