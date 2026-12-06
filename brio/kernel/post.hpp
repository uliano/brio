/*
 * post.hpp
 *
 * Sending events: post() to one named active object, publish() to a
 * list of subscribers, ReplyTo to return a result to whoever asked.
 *
 *     brio::post<Blinker>(SetPeriod{250});
 *
 * post() may be called from an interrupt handler, from a handler of
 * another active object, or from a timer; it is the same function in
 * every context. It copies the event into the receiver's queue (built
 * in the queue slot, with interrupts masked for the few instructions of
 * the copy) and returns at once. It never waits: on a full queue the
 * event is dropped and the queue's saturating overflow counter counts
 * it. Under Tenuto nothing of the receiver runs inside post(); the
 * receiver handles the event in its own dispatch, on a later turn of the
 * kernel loop.
 *
 * Under Rubato, on a preemptive platform (kernel/platform.hpp), post()
 * does one thing more after the copy: when the receiver's priority is
 * above the platform's ceiling (the object being dispatched or just
 * served, none at the loop's base) it asks for the scheduler, P::pend_schedule(). Called
 * from a dispatch, the receiver's dispatch then runs inside post(), which
 * returns after it; called from an interrupt handler, it runs at the
 * handler's exit (kernel/rubato.hpp). A post to an object at or below the
 * ceiling, the poster itself included, waits as under Tenuto, and adds one
 * to the platform's count of quiet posts (quiet_posts<P>,
 * kernel/platform.hpp): the ceiling is 0 while the scheduler chooses, so a
 * post that lands during a choice asks for nothing, and the count moving
 * is how the choice learns it was posted behind its looks - a byte
 * loaded, incremented and stored, four or five instructions. On every
 * other platform neither the question nor the count is compiled.
 *
 * The compiler checks that the receiver accepts the event: an event type
 * that is not among the receiver's alternatives is an error at the call.
 * The reserved events Entry and Exit are refused too: the state machine
 * delivers them directly and they never travel through a queue.
 *
 * One copy per receiver, value semantics: no pools, no reference
 * counting. A payload that must not be copied travels as a pointer with
 * its lifetime rule in its type (kernel/borrowed.hpp).
 *
 * The three forms, in one line each: commands are addressed (post),
 * facts are published (publish), replies return to sender (ReplyTo).
 * What a receiver must look like is the ActiveObject contract
 * (kernel/active_object.hpp); post() itself requires only the two facts
 * it uses, that Ao::Event exists and that Ao::queue accepts the event.
 */

#pragma once

#include <stdint.h>
#include <concepts>
#include <type_traits>

#include "kernel/fsm.hpp"
#include "kernel/platform.hpp"

namespace brio {

/// Copy one event (any alternative of Ao::Event) into Ao's queue. Any
/// context; never waits; a full queue drops and counts. On a preemptive
/// platform, then ask for the scheduler when Ao is above the ceiling, and
/// count the post as quiet (quiet_posts, kernel/platform.hpp) when not.
/// True when the event was queued; a poster with nothing to do on a drop
/// ignores it (the drop is already counted by the queue).
template <typename Ao, typename Ev>
    requires std::constructible_from<typename Ao::Event, Ev>
bool post(const Ev& e) {
    static_assert(!std::same_as<Ev, Entry> && !std::same_as<Ev, Exit>,
                  "Entry/Exit are reserved for the transition machinery "
                  "and cannot be posted");
    const bool queued = Ao::queue.push(e);
    using Q = std::remove_cvref_t<decltype(Ao::queue)>;
    if constexpr (requires { requires Preemptive<typename Q::Platform>; }) {
        using Plat = typename Q::Platform;
        if (Ao::queue.priority() < Plat::ceiling) {
            Plat::pend_schedule();
        } else {
            ++quiet_posts<Plat>;   // what Rubato's choice and the platform's exit compare
        }
    }
    return queued;
}

/// A compile-time subscriber list for publish().
template <typename... Aos>
struct Subscribers {};

/// Post one notification to every listed subscriber: one copy per
/// subscriber, in list order, each a post() with post()'s rules. Each
/// subscriber's Event variant must accept the notification type; a
/// subscription that cannot be received does not compile. The answer is
/// how many subscribers queued it.
template <typename... Aos, typename Ev>
uint8_t publish(Subscribers<Aos...>, const Ev& e) {
    uint8_t queued = 0;
    // A comma fold: left to right, so the copies go in list order.
    ((queued = static_cast<uint8_t>(queued + (post<Aos>(e) ? 1u : 0u))), ...);
    return queued;
}

/**
 * ReplyTo<Payload>: the return channel of a request. A requester builds
 * it with reply_to<RequesterAo, Payload>() and puts it inside the
 * request event; the service that completes the request calls
 * `reply.send(result)`, which posts the result to the requester without
 * the service knowing who asked.
 *
 * Inside, a ReplyTo is one function pointer. The function it points at
 * is generated per requester and does one thing, post<Requester>(payload);
 * a function that exists only to forward a call to a destination fixed
 * when it was generated is called a thunk, and that is the word the code
 * below uses. So the capsule is one pointer wide and trivially copyable,
 * and travels inside the event like any other field. A default-
 * constructed capsule points at no thunk: send() does nothing, which is
 * how a fire-and-forget request is written.
 *
 *   struct SpiDone { SpiStatus status; };
 *   struct SpiRequest { ...; brio::ReplyTo<SpiDone> reply; };
 *   ...
 *   post<SpiBus>(SpiRequest{..., brio::reply_to<MyAo, SpiDone>()});
 *   ...                       // in SpiBus, transfer finished:
 *   req.reply.send(SpiDone{status});
 *
 * send() has post()'s rules: any context, never waits, a full queue
 * drops and counts; it answers false only when a reply was due and was
 * dropped (a fire-and-forget capsule answers true: nothing was due). A
 * requester whose Event variant cannot hold Payload
 * fails to compile at the reply_to<>() call. A static function generated
 * per requester is the same device TimeEvent and the state machine use
 * where another design would use a virtual call.
 */
template <typename Payload>
class ReplyTo {
    using Thunk = bool (*)(const Payload&);

public:
    constexpr ReplyTo() = default;                 // null: fire and forget

    bool send(const Payload& p) const {
        if (thunk_ != nullptr) {
            return thunk_(p);
        }
        return true;
    }

    constexpr explicit operator bool() const { return thunk_ != nullptr; }

    template <typename Ao>
    static constexpr ReplyTo to() {
        return ReplyTo{&thunk_for<Ao>};
    }

    /// A capsule around a forwarding function of the caller's own, for a
    /// reply that does not travel by post<Ao>(): util/inbox.hpp's
    /// send_reply_to builds the capsule that crosses to the requester's
    /// core. The function answers whether the reply was queued.
    template <bool (*fn)(const Payload&)>
    static constexpr ReplyTo through() {
        return ReplyTo{fn};
    }

private:
    constexpr explicit ReplyTo(Thunk t) : thunk_(t) {}

    template <typename Ao>
    static bool thunk_for(const Payload& p) {
        return post<Ao>(p);
    }

    Thunk thunk_ = nullptr;
};

/// Build the return channel: replies to Ao as a posted Payload event.
template <typename Ao, typename Payload>
constexpr ReplyTo<Payload> reply_to() {
    return ReplyTo<Payload>::template to<Ao>();
}

} // namespace brio
