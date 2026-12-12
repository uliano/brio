// Host tests for kernel/panic.hpp: breadcrumb write ordering, the
// debugger hook, and the boot-side fetch-and-clear.
// Run with: ctest --preset host (or ctest --preset host -R <suite name>)
//
// panic() never returns; on the host we escape it with a reporter that
// throws (the native build keeps exceptions on). Everything panic() does
// BEFORE the reporter - breadcrumb, break_here - is therefore observable.

#define DOCTEST_CONFIG_IMPLEMENT_WITH_MAIN
#include <doctest.h>

#include <cstdint>

#include "host/platform.hpp"
#include "kernel/panic.hpp"

namespace {

using brio::HostPlatform;
using brio::PanicCode;

struct Escape {};

struct ThrowingReporter {
    static inline PanicCode seen_code = PanicCode::none;
    static inline uint8_t seen_context = 0;
    static inline bool record_was_written = false;
    static inline bool break_came_first = false;

    static void report(PanicCode code, uint8_t context) {
        seen_code = code;
        seen_context = context;
        // observable ordering: by the time the reporter runs, the
        // breadcrumb is already in storage and break_here() has fired
        record_was_written =
            HostPlatform::panic_record().magic == brio::panic_magic;
        break_came_first = HostPlatform::break_calls == 1;
        throw Escape{};
    }
};

} // namespace

TEST_CASE("panic writes the breadcrumb and hits the debugger hook before reporting") {
    HostPlatform::reset();

    bool escaped = false;
    try {
        brio::panic<HostPlatform, ThrowingReporter>(PanicCode::queue_overflow, 7);
    } catch (Escape&) {
        escaped = true;
    }

    CHECK(escaped);
    CHECK(ThrowingReporter::seen_code == PanicCode::queue_overflow);
    CHECK(ThrowingReporter::seen_context == 7);
    CHECK(ThrowingReporter::record_was_written);
    CHECK(ThrowingReporter::break_came_first);
}

TEST_CASE("take_panic_record returns a valid record exactly once") {
    HostPlatform::reset();

    CHECK_FALSE(brio::take_panic_record<HostPlatform>().has_value());  // cold boot

    try {
        brio::panic<HostPlatform, ThrowingReporter>(PanicCode::assert_failed, 42);
    } catch (Escape&) {
    }

    auto rec = brio::take_panic_record<HostPlatform>();
    CHECK(rec.has_value());
    if (rec.has_value()) {
        CHECK(rec->code == static_cast<uint8_t>(PanicCode::assert_failed));
        CHECK(rec->context == 42);
    }
    CHECK_FALSE(brio::take_panic_record<HostPlatform>().has_value());  // cleared
}

TEST_CASE("garbage in the record does not masquerade as a panic") {
    HostPlatform::reset();
    HostPlatform::panic_record().magic = 0xDEAD;
    HostPlatform::panic_record().code = 1;
    HostPlatform::panic_record().context = 1;

    CHECK_FALSE(brio::take_panic_record<HostPlatform>().has_value());
}

namespace {

struct PersistingReporter {
    static inline bool persisted_before_break = false;
    static inline bool persisted = false;
    static inline bool reported_after_break = false;

    static void persist(PanicCode, uint8_t) {
        persisted = true;
        persisted_before_break = HostPlatform::break_calls == 0u &&
                                 HostPlatform::panic_record().magic == brio::panic_magic;
    }
    static void report(PanicCode, uint8_t) {
        reported_after_break = HostPlatform::break_calls == 1u;
        throw Escape{};
    }
};

struct Chained {
    static void persist(PanicCode code, uint8_t context) { brio::panic_persist<PersistingReporter>(code, context); }
    static void report(PanicCode code, uint8_t context) { PersistingReporter::report(code, context); }
};

} // namespace

TEST_CASE("panic runs the reporter's persist() before the breakpoint, its report() after") {
    HostPlatform::reset();
    PersistingReporter::persisted = false;
    try {
        brio::panic<HostPlatform, PersistingReporter>(PanicCode::assert_failed, 3);
    } catch (Escape&) {
    }
    CHECK(PersistingReporter::persisted);
    CHECK(PersistingReporter::persisted_before_break);
    CHECK(PersistingReporter::reported_after_break);
}

TEST_CASE("a chaining reporter runs the next one's persisting half in its own") {
    HostPlatform::reset();
    PersistingReporter::persisted = false;
    try {
        brio::panic<HostPlatform, Chained>(PanicCode::kernel_fault, 9);
    } catch (Escape&) {
    }
    CHECK(PersistingReporter::persisted);
    CHECK(PersistingReporter::persisted_before_break);
}

TEST_CASE("a reporter without persist() is handed over to as before") {
    HostPlatform::reset();
    ThrowingReporter::break_came_first = false;
    try {
        brio::panic<HostPlatform, ThrowingReporter>(PanicCode::queue_overflow, 1);
    } catch (Escape&) {
    }
    CHECK(ThrowingReporter::break_came_first);
}
