// mcu: stm32f411xe
// A platform whose panic record is a plain object: panic() writes it on a
// path that never returns, where gcc may delete a store to a plain object
// as dead (the record has no reader the compiler can see; measured on a
// suite's token, kernel/platform.hpp, panic_record()). The Platform
// concept asks for a volatile reference, so a platform that hands out a
// plain one is refused where the kernel first names it. The concept
// checks the reference's qualifier only; that the storage survives a
// reset stays the platform's duty. The guard type is a non-trivial one so
// that the refusal can only be the concept's: with `volatile` on the two
// lines of panic_record() below, this file compiles.
// expect: 'P::panic_record()' does not satisfy return-type-requirement
#include <stdint.h>

#include "kernel/panic.hpp"

struct PlainRecordPlatform {
    struct CriticalSection {
        CriticalSection() {}
        ~CriticalSection() {}
    };
    static void idle() {}
    static void break_here() {}
    static uint32_t now() { return 0; }
    static brio::PanicRecord& panic_record() {
        static brio::PanicRecord r;
        return r;
    }
    static constexpr uint32_t ticks_per_second = 1000;
    static constexpr unsigned atomic_width = 4;
};

[[noreturn]] void f() { brio::panic<PlainRecordPlatform>(brio::PanicCode::assert_failed); }
