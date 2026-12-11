/*
 * eeprom24.hpp (devices)
 *
 * A 24Cxx serial EEPROM on an I2C bus, as an active object (an object with
 * its own event queue, served one event at a time by the kernel) that reads
 * and writes runs of bytes for every other active object of the program. A
 * requester posts an EepromRead or an EepromWrite naming an address, a
 * buffer of its own and a length, and gets one EepromDone back when the run
 * is over; meanwhile the object splits the run at the part's page ends,
 * sends each page through the bus arbiter (util/bus_master.hpp, I2cBus),
 * waits out the part's self-timed write cycle by polling its address, and
 * answers. It knows no family: the bus is any family's I2cHost under its
 * arbiter, and the part is a traits type of devices/eeprom24_parts.hpp. The
 * document is docs/devices/eeprom24.md.
 *
 * The smallest use, the part and its address from the board file
 * (boards/<type>/board.hpp's `I2cEeprom`), `Bus` the program's I2cBus (whose
 * platform the object takes) and `App` an active object of its own that
 * takes EepromDone:
 *
 *     using Eeprom = brio::Eeprom24<board::I2cEeprom, Bus>;
 *     brio::Tenuto<P, App, Eeprom, Bus>::run();    // the object in the kernel's list
 *
 *     static uint8_t cfg[16];                       // the requester's, lent until the reply
 *     brio::post<Eeprom>(brio::EepromWrite{.at = 0x0100,
 *         .from = brio::lend<brio::Lease::reply>(cfg), .len = sizeof cfg,
 *         .reply = brio::reply_to<App, brio::EepromDone>()});
 *     // later, in App's dispatch: EepromDone d, d.status == EepromStatus::ok
 *
 * The options, each with its default, go in one struct after the bus:
 * `brio::Eeprom24<board::I2cEeprom, Bus, {.verify = true}>` reads every page
 * back and keeps the default speed and depth (Eeprom24Config below).
 *
 * Who calls what, and from where:
 *  - a requester posts EepromRead or EepromWrite from its own dispatch
 *    (post() itself is legal from any context, kernel/post.hpp); posting
 *    never waits, and every run the object's queue takes is answered once,
 *    always as a later event of the requester's own, even a refusal. A post
 *    the queue has no room for is refused by post() itself (false at the
 *    requester's call), which happens only past the budget: requesters that
 *    keep at most 2 x pending_depth + 1 runs posted and not yet answered
 *    never meet it (the queue's depth, below);
 *  - this object's dispatch, main context, answers a run outside the part
 *    (`out_of_range`) or one its pending FIFO has no room for (`rejected`)
 *    at once, and otherwise starts the run or holds it until the one in
 *    progress ends; it posts the bus's requests, arms its own time event for
 *    the polls, and sends every reply. Nothing here waits; the bus's answer
 *    is stored under the platform's critical section, a few stores masked;
 *  - the bus arbiter answers each request through a capsule of this
 *    object's (ReplyTo::through): the code is kept in a word and a doorbell
 *    event is posted, and every dispatch of the object takes a kept code
 *    first. So no answer of the bus is lost to a full queue, whatever the
 *    order of the kernel's list: a doorbell the queue refuses is replaced by
 *    the dispatch of whatever filled it;
 *  - the power manager (util/power.hpp), where the program lists this
 *    object among its voters, asks PrepareSleep and, on a managed platform,
 *    posts Resume (and PrepareRate where the clock is dynamic): below,
 *    "Votes".
 *
 * Who owns the buffers, until when: `into` and `from` are lent under
 * Lease::reply (kernel/borrowed.hpp) - the requester must not touch them
 * from the post until its EepromDone arrives, whatever the status. Since a
 * dispatch runs to completion and the reply is an event in the requester's
 * queue, the requester cannot run while the bus still uses them; nothing
 * checks it. A read lands in `into` straight from the bus, no copy; a write
 * is copied page by page, behind the address bytes, into the object's own
 * staging buffer, because the I2C Request carries one transmit span.
 *
 * Why an object and not a helper inside the requester. A helper would make
 * every program route I2cDone and the poll's time event to it, and would
 * order nothing between two requesters of the same part. The object costs a
 * queue and hides both: a run arriving while another is in progress waits
 * held in the object's queue slot (kernel/event_queue.hpp's hold()), its
 * slot number in a pending FIFO of `pending_depth` bytes, and starts when
 * its turn comes, in arrival order.
 *
 * A write. A run is cut at every page end, n = min(left, page - at % page),
 * and each piece is one bus tenure (one START to its STOP): the address
 * bytes and the piece from staging. The STOP starts the part's write cycle,
 * during which it acknowledges no address; the object then polls - an empty
 * request, the address alone (a host that has no address-only tenure, the
 * DesignWare one, sends it as a one-byte read, the acknowledge of the
 * address still the answer) - every `poll_period_ticks` until the part
 * answers, and the next piece goes. `moved` counts the bytes whose cycle was
 * seen to end, so after a failure the bytes before `at + moved` are written
 * and the page at `at + moved` is in doubt - and after `unconfirmed` (a poll
 * the bus failed, the piece already acknowledged by the part) that page was
 * sent whole and its cycle not seen to end. A poll the periodic timer would
 * send while one is still on the bus is skipped, never doubled.
 *
 * The poll's bound, and why it is right. The period is max(1 tick, tWR / 8)
 * and at most `max_polls` = ticks(2 x tWR) / period + 1 polls are sent; a
 * part still busy at the last is `write_timeout`. The k-th poll goes out
 * when the periodic timer armed at the write's I2cDone (after its STOP)
 * fires the k-th time, which is no earlier than k x period - 1 tick
 * intervals after the arming (kernel/time_event.hpp, "When a timer
 * matures"). Since max_polls x period > ticks(2 x tWR), the last poll leaves
 * at least ticks(2 x tWR) tick intervals, so 2 x tWR, after the STOP at the
 * nominal tick rate - and still tWR on a tick source running twice too fast.
 * A part inside its sheet has answered by then; the factor two costs a
 * healthy part nothing, since the poll that finds it ready ends the wait.
 * A skipped firing (a poll still on the bus) only makes the polls later, and
 * a poll the full queue refuses is posted again at the next period.
 *
 * A part busy at the start. An address not acknowledged at the start of any
 * tenure is a part still in a write cycle (a reset of ours fell inside one),
 * polled to the same bound and the tenure sent again; a part that never
 * answers, or that refuses the tenure sent again, is `no_device`.
 *
 * A read sends the address bytes and reads, after the repeated START,
 * straight into `into`, in tenures of at most `read_chunk` bytes: the
 * Request's length type bounds it (255 on every family today), and on a
 * timed bus (I2cBus's timeout_ticks) so does half the arbiter's timeout at
 * the configured speed, nine bit times a byte, decided at compile time - a
 * long read on a timed bus must not read as a dead one. A part whose upper
 * address bits ride in the device address is read in tenures that stay
 * inside one such block. `len == 0` is a probe: one empty tenure, the busy
 * rule above included.
 *
 * Votes. The object refuses a sleep while a run is in progress (a write
 * cycle is waited on a time event the deep modes may stop). Idle, it says
 * yes; on a managed platform (util/power.hpp's Managed, where a vote is a
 * commitment, docs/design/power.md) it then holds every new run in its FIFO
 * until the Resume, and the first one to arrive tells the manager through
 * the reply it kept that new work came, as the bus arbiter does. A clock
 * round's PrepareRate is answered yes at once in every state: the object
 * drives no peripheral and keeps nothing derived from the clock, and its
 * tenures go through the bus arbiter, which finishes its own tenure and
 * holds the rest until the round's Resume.
 *
 * What it checks at compile time: the address inside 0x08..0x77
 * (util/i2c_bus.hpp) with the bits the part's upper memory address rides on
 * clear; the speed, read by its spelling (util/i2c_bus.hpp's
 * i2c_spelled_hz()), at or under the part's `max_hz`; a page and a read chunk
 * that fit the Request's lengths and the arbiter's timeout. What it checks
 * at run time: a run inside the part. What stays the program's: the bus's
 * pads and pull-ups, the part's supply inside the range its `max_hz` was
 * stated for, the write-protect pin, and the wire after a held line (the
 * driver never calls a host's unstick(): the wire is the application's).
 */

#pragma once

#include <stdint.h>

#include <algorithm>
#include <bit>
#include <concepts>
#include <limits>
#include <type_traits>
#include <variant>

#include "devices/eeprom24_parts.hpp"
#include "kernel/borrowed.hpp"
#include "kernel/event_queue.hpp"
#include "kernel/fsm.hpp"
#include "kernel/platform.hpp"
#include "kernel/post.hpp"
#include "kernel/time.hpp"
#include "kernel/time_event.hpp"
#include "util/i2c_bus.hpp"
#include "util/power.hpp"

namespace brio {

/// How a run ended: the EepromDone's `status`.
enum class EepromStatus : uint8_t {
    ok,              ///< every byte read, or every byte's write cycle seen to end
    out_of_range,    ///< at + len past the part's end: answered at receipt, the wire untouched
    rejected,        ///< the object's pending FIFO was full: nothing done
    no_device,       ///< the address never acknowledged within the poll bound
    nack,            ///< a byte not acknowledged: on a part whose traits say so, its write protect
    write_timeout,   ///< a write cycle outlived the poll bound
    /// a piece was written (the part acknowledged it) and a poll for the end
    /// of its cycle failed on the bus: the page at `at + moved` sent whole,
    /// its cycle not seen to end; the poll's code in `bus`
    unconfirmed,
    bus,             ///< the bus failed the tenure: its I2cDone code is in `bus`
    verify,          ///< the page read back differs from what was written (the verify option)
};

/// The one answer to every EepromRead and EepromWrite, sent to its
/// `reply`. From then on the run's buffer is the requester's again.
struct EepromDone {
    EepromStatus status;
    /// The I2cDone code behind a failure (util/i2c_bus.hpp: i2c_nack_addr
    /// behind no_device and write_timeout, i2c_nack_data behind nack, the
    /// failing code behind bus); i2c_ok otherwise.
    uint8_t bus;
    /// Bytes read into `into`, or bytes whose write cycle was seen to end
    /// (and, with the verify option, read back equal), from `at` on.
    uint16_t moved;
};

/// Read `len` bytes from the part's address `at` into `into`. `len == 0`
/// is a probe: the part answers ok when it acknowledges its address.
struct EepromRead {
    uint32_t at;
    Borrowed<uint8_t, Lease::reply> into;
    uint16_t len;
    ReplyTo<EepromDone> reply;
};

/// Write `len` bytes from `from` to the part from its address `at` on.
struct EepromWrite {
    uint32_t at;
    Borrowed<const uint8_t, Lease::reply> from;
    uint16_t len;
    ReplyTo<EepromDone> reply;
};

/// The object's own poll tick, posted by its time event; the stamp drops one
/// left queued from an earlier arming (kernel/time_event.hpp).
struct EepromPoll {
    TimerStamp stamp{};
};

/// The doorbell the bus's answer rings: the code itself is kept in a word of
/// the object's (the file header's "Who calls what").
struct EepromAnswer {};

/**
 * The object's options, each with its default, given as the third template
 * argument by name: `{.verify = true}`, `{.speed = brio::I2cSpeed::fast_400k}`.
 * `Speed` is the bus Request's own speed enum (every family spells its
 * enumerators the same, util/i2c_bus.hpp's i2c_spelled_hz()).
 */
template <typename Speed>
struct Eeprom24Config {
    /// The SCL rate of every tenure, at or under the part's `max_hz`.
    Speed speed = Speed::standard_100k;
    /// Runs that may wait while one is in progress, 1 to 124; a further one
    /// is answered `rejected`.
    uint8_t pending_depth = 2;
    /// Read every page back after its cycle and compare it: twice the wire,
    /// no RAM (the page is read into the staging buffer); catches
    /// Microchip's silent write protect and a worn cell.
    bool verify = false;
};

namespace detail {
/// The object's Fsm base: Resume exists only where votes commit, and
/// PrepareRate only where the platform names a dynamic clock (which is
/// managed, so commits too).
/// I2cDone is the object's internal event: the kept code, dispatched before
/// the event that brought the turn; the queue carries the doorbell instead.
template <bool commits, bool rates, typename Self>
struct Eeprom24FsmOf {
    using type = Fsm<Self, EepromRead, EepromWrite, I2cDone, EepromAnswer, EepromPoll, PrepareSleep>;
};
template <typename Self>
struct Eeprom24FsmOf<true, false, Self> {
    using type =
        Fsm<Self, EepromRead, EepromWrite, I2cDone, EepromAnswer, EepromPoll, PrepareSleep, Resume>;
};
template <typename Self>
struct Eeprom24FsmOf<true, true, Self> {
    using type = Fsm<Self, EepromRead, EepromWrite, I2cDone, EepromAnswer, EepromPoll, PrepareSleep,
                     Resume, PrepareRate>;
};

/// The speed enum of a bus's Request.
template <typename Bus>
using I2cSpeedOf = decltype(typename Bus::Request{}.speed);
}  // namespace detail

/**
 * The object. `Device` is the board's description of the part: a struct with
 * `using Part = <a traits type of devices/eeprom24_parts.hpp>;` and
 * `static constexpr uint8_t address`, the 7-bit address its pins set (the
 * board file's `I2cEeprom`). `Bus` is the program's I2cBus over its family's
 * host; the object runs on the bus's platform. `config` holds the options
 * (Eeprom24Config): the speed, the pending depth, the verify option.
 */
template <typename Device, typename Bus, Eeprom24Config<detail::I2cSpeedOf<Bus>> config = {}>
class Eeprom24
    : public detail::Eeprom24FsmOf<votes_commit<typename Bus::Platform>(),
                                   declares_dynamic_clock<typename Bus::Platform>(),
                                   Eeprom24<Device, Bus, config>>::type {
    using Self = Eeprom24<Device, Bus, config>;
    using Part = typename Device::Part;
    using P = typename Bus::Platform;
    static constexpr uint8_t address = Device::address;
    static constexpr auto speed = config.speed;
    static constexpr uint8_t pending_depth = config.pending_depth;
    static constexpr bool verify = config.verify;
    static constexpr bool commits = votes_commit<P>();
    static constexpr bool rates = declares_dynamic_clock<P>();
    using Base = typename detail::Eeprom24FsmOf<commits, rates, Self>::type;

    using Request = typename Bus::Request;
    using Len = decltype(Request{}.tx_len);
    static_assert(std::is_same_v<Len, decltype(Request{}.rx_len)>,
                  "the bus Request's two lengths are of one type");

    // ---- the part ------------------------------------------------------------
    static_assert(std::has_single_bit(Part::bytes) && std::has_single_bit(Part::page) &&
                      Part::page <= Part::bytes,
                  "a 24Cxx part's size and page are powers of two, the page the smaller");
    static_assert(Part::address_bytes >= 1 && Part::address_bytes <= 2,
                  "one or two memory address bytes");
    static constexpr uint8_t low_bits = static_cast<uint8_t>(8u * Part::address_bytes);
    static constexpr uint8_t size_bits = static_cast<uint8_t>(std::bit_width(Part::bytes - 1u));
    /// The memory address bits that ride in the device address.
    static constexpr uint8_t high_bits = size_bits > low_bits ? size_bits - low_bits : 0;
    static_assert(high_bits <= 3, "at most three device address bits carry memory address bits");
    static constexpr uint8_t high_mask = static_cast<uint8_t>((1u << high_bits) - 1u);
    static_assert(i2c_address_in_range(address),
                  "the part's address must lie in 0x08..0x77 (util/i2c_bus.hpp)");
    static_assert((address & high_mask) == 0,
                  "the address's low bits carry this part's upper memory address: they must be clear");

    /// The memory address type: 16 bits where the part fits them.
    using Cursor = std::conditional_t<(Part::bytes <= 0x10000u), uint16_t, uint32_t>;

    // ---- the speed -----------------------------------------------------------
    static constexpr uint32_t hz = i2c_spelled_hz(speed);
    static_assert(hz != 0, "the speed's enumerator spells no rate i2c_spelled_hz() knows");
    static_assert(hz <= Part::max_hz, "the speed is above the part's ceiling (its traits' max_hz)");

    // ---- the tenures' sizes --------------------------------------------------
    static constexpr uint64_t len_max = std::numeric_limits<Len>::max();
    /// Wire bytes (nine bit times each) that fit in half the arbiter's
    /// timeout at `hz`; unbounded on an untimed bus.
    static constexpr uint64_t wire_fit =
        Bus::timeout == 0 ? UINT64_MAX
                          : static_cast<uint64_t>(Bus::timeout) * hz /
                                (static_cast<uint64_t>(P::ticks_per_second) * 9u * 2u);
    static constexpr uint64_t read_overhead = 2u + Part::address_bytes;    ///< two device addresses, the memory address
    static constexpr uint64_t write_overhead = 1u + Part::address_bytes;   ///< one device address, the memory address

public:
    using Event = typename Base::Event;
    using Status = typename Base::Status;

    static constexpr uint32_t bytes = Part::bytes;
    static constexpr uint16_t page = Part::page;

    /// The most data bytes one read tenure carries: the Request's length,
    /// and half the timeout less the two device addresses and the memory
    /// address on a timed bus.
    static constexpr uint16_t read_chunk =
        static_cast<uint16_t>(std::min<uint64_t>(len_max, wire_fit > read_overhead ? wire_fit - read_overhead : 0));
    /// The most data bytes one write tenure carries: a page, unless the
    /// Request's length or half the timeout is shorter.
    static constexpr uint16_t write_chunk = static_cast<uint16_t>(std::min<uint64_t>(
        {static_cast<uint64_t>(Part::page), len_max - Part::address_bytes,
         wire_fit > write_overhead ? wire_fit - write_overhead : 0}));
    static_assert(read_chunk >= 1 && write_chunk >= 1,
                  "the arbiter's timeout is too short for one byte's tenure at this speed");

    /// The poll's period and bound, in kernel ticks (the file header's "The
    /// poll's bound").
    static constexpr uint32_t poll_period_ticks =
        std::max<uint32_t>(1u, ticks_from_ms<P>(Part::write_cycle_ms) / 8u);
    static constexpr uint32_t max_polls_wide =
        ticks_from_ms<P>(2u * Part::write_cycle_ms) / poll_period_ticks + 1u;
    static_assert(max_polls_wide <= 255u, "the poll bound is counted in a byte");
    static constexpr uint8_t max_polls = static_cast<uint8_t>(max_polls_wide);

    static_assert(pending_depth >= 1 && pending_depth <= 124,
                  "pending_depth: 1 to 124 (the queue's slots are numbered in a byte)");

    /// The queue: pending_depth runs held waiting, pending_depth more
    /// posted beyond them on their way to `rejected`, the bus's doorbell, a
    /// poll and a PrepareSleep; a Resume and a PrepareRate where they exist.
    /// The run in progress holds no slot: its fields are copied. So
    /// requesters keeping at most 2 x pending_depth + 1 runs outstanding
    /// never see a post refused; past that, post() refuses (false at the
    /// requester's call), and the bus's answer is still never lost (its code
    /// is kept in a word, the doorbell only a nudge).
    static constexpr uint8_t commit_slots = commits ? (rates ? 2 : 1) : 0;
    static inline EventQueue<Event, 2 * pending_depth + 3 + commit_slots, P> queue;

    /// Whether a run of `len` bytes at `at` lies inside the part: what is
    /// answered `out_of_range` otherwise. Constant-evaluated where its
    /// arguments are constants.
    static constexpr bool fits(uint32_t at, uint16_t len) {
        return at < Part::bytes && len <= Part::bytes - at;
    }

    /// Called by the kernel before the first event. A full reset: held runs
    /// go back to the queue unanswered, the time event is disarmed, the
    /// state is power-on's.
    static void init() {
        while (pending_count_ > 0) {
            queue.release(pending_pop());
        }
        pending_head_ = 0;
        rejected_ = 0;
        timer_.disarm();
        phase_ = Phase::none;
        poll_out_ = false;
        last_polls_ = 0;
        last_cycle_ticks_ = 0;
        busy_waits_ = 0;
        {
            typename P::CriticalSection guard;
            answered_ = false;
        }
        if constexpr (commits) {
            kept_ = ReplyTo<SleepVote>{};
        }
        Base::start(&idle);
    }
    /// Every turn takes the bus's kept answer first, as the internal event
    /// I2cDone, then the event that brought it (the doorbell, or anything).
    static void dispatch(const Event& e) {
        bool kept;
        uint8_t code;
        {
            typename P::CriticalSection guard;
            kept = answered_;
            code = answer_;
            answered_ = false;
        }
        if (kept) {
            Base::dispatch(Event{std::in_place_type<I2cDone>, I2cDone{code}});
        }
        Base::dispatch(e);
    }

    /// Runs answered `rejected` (saturating). Main context.
    static uint8_t rejected_count() { return rejected_; }
    /// The polls the last write cycle took to be seen over (1 to
    /// max_polls), and the ticks from its arming to the poll that found the
    /// part ready: the cycle's length, to one poll period. Main context.
    static uint8_t last_polls() { return last_polls_; }
    static uint16_t last_cycle_ticks() { return last_cycle_ticks_; }
    /// Tenures whose address met a busy part and were waited out
    /// (saturating): a part still in a write cycle at the start of a run.
    /// Main context.
    static uint8_t busy_waits() { return busy_waits_; }

private:
    enum class Phase : uint8_t {
        none,       ///< no run in progress
        tenure,     ///< a data tenure (or a probe, or a read-back) on the bus
        cycle,      ///< polling for the end of a write cycle
        busy_wait,  ///< polling a part that refused a tenure's address
    };

    static Status idle(const Event& e) {
        return match(e,
            [](const EepromRead& r) { return take(r) ? Base::transition(&busy) : Base::handled(); },
            [](const EepromWrite& w) { return take(w) ? Base::transition(&busy) : Base::handled(); },
            [](const PrepareSleep& p) {
                if constexpr (commits) {
                    kept_ = p.reply;   // to say so if work arrives before the Resume
                    p.reply.send(SleepVote{true});
                    return Base::transition(&held);
                } else {
                    p.reply.send(SleepVote{true});
                    return Base::handled();
                }
            },
            [](const PrepareRate& p) {
                p.reply.send(SleepVote{true});
                return Base::handled();
            },
            [](auto) { return Base::unhandled(); });   // a doorbell, a stale I2cDone or poll, a Resume
    }

    static Status busy(const Event& e) {
        return match(e,
            [](const EepromRead& r) {
                wait_or_answer(r);
                return Base::handled();
            },
            [](const EepromWrite& w) {
                wait_or_answer(w);
                return Base::handled();
            },
            [](I2cDone d) { return on_done(d.status) ? Base::handled() : next(); },
            [](const EepromPoll& p) {
                if (timer_.current(p)) {
                    on_poll();
                }
                return phase_ == Phase::none ? next() : Base::handled();
            },
            [](const PrepareSleep& p) {
                p.reply.send(SleepVote{false});   // a write cycle is waited on a time event
                return Base::handled();
            },
            [](const PrepareRate& p) {
                p.reply.send(SleepVote{true});
                return Base::handled();
            },
            [](auto) { return Base::unhandled(); });   // a Resume of a round said no to
    }

    /// Holding after a yes (managed platforms only): runs wait for the
    /// Resume.
    static Status held(const Event& e) {
        if constexpr (commits) {
            return match(e,
                [](const EepromRead& r) {
                    hold_request(r);
                    return Base::handled();
                },
                [](const EepromWrite& w) {
                    hold_request(w);
                    return Base::handled();
                },
                [](const Resume&) {
                    kept_ = ReplyTo<SleepVote>{};
                    return next();
                },
                [](const PrepareSleep& p) {
                    p.reply.send(SleepVote{pending_count_ == 0});
                    return Base::handled();
                },
                [](const PrepareRate& p) {
                    p.reply.send(SleepVote{true});
                    return Base::handled();
                },
                [](auto) { return Base::unhandled(); });
        } else {
            (void)e;
            return Base::unhandled();
        }
    }

    // ---- receiving a run ---------------------------------------------------

    template <typename R>
    static bool out_of_range(const R& r) {
        if (fits(r.at, r.len)) {
            return false;
        }
        r.reply.send(EepromDone{EepromStatus::out_of_range, i2c_ok, 0});
        return true;
    }

    /// A run met idle: answered if outside the part, else started. True
    /// when it is in progress (a run whose first post the bus refused is
    /// answered already).
    template <typename R>
    static bool take(const R& r) {
        if (out_of_range(r)) {
            return false;
        }
        begin(r);
        return phase_ != Phase::none;
    }

    /// A run met busy: answered if outside the part, else held in the FIFO
    /// or, the FIFO full, answered `rejected`. True when it was held.
    template <typename R>
    static bool wait_or_answer(const R& r) {
        if (out_of_range(r)) {
            return false;
        }
        if (pending_count_ == pending_depth) {
            if (rejected_ != UINT8_MAX) {
                ++rejected_;
            }
            r.reply.send(EepromDone{EepromStatus::rejected, i2c_ok, 0});
            return false;
        }
        uint8_t slot = static_cast<uint8_t>(pending_head_ + pending_count_);
        if (slot >= pending_depth) {
            slot = static_cast<uint8_t>(slot - pending_depth);
        }
        pending_[slot] = queue.hold();
        ++pending_count_;
        return true;
    }

    /// A run met while holding for a sleep: held, and the manager told once
    /// that new work arrived.
    template <typename R>
    static void hold_request(const R& r)
        requires commits
    {
        if (wait_or_answer(r) && kept_) {
            kept_.send(SleepVote{false});
            kept_ = ReplyTo<SleepVote>{};
        }
    }

    static void begin(const EepromRead& r) {
        write_ = false;
        into_ = r.into.get();
        start_run(r.at, r.len, r.reply);
    }
    static void begin(const EepromWrite& w) {
        write_ = true;
        from_ = w.from.get();
        start_run(w.at, w.len, w.reply);
    }

    static void start_run(uint32_t at, uint16_t len, ReplyTo<EepromDone> reply) {
        at_ = static_cast<Cursor>(at);
        len_ = len;
        done_ = 0;
        reply_ = reply;
        verifying_ = false;
        issue(false);
    }

    /// The run in progress is over (answered): start the oldest held run
    /// from its slot - its fields copied, the slot given back - or go idle.
    /// Every held run lies inside the part (checked at receipt); one whose
    /// first post the bus refused is answered at once and the next tried.
    static Status next() {
        while (pending_count_ > 0) {
            const Held<Event> h = pending_pop();
            const Event& ev = queue.at(h);
            if (const EepromWrite* w = std::get_if<EepromWrite>(&ev)) {
                begin(*w);
            } else if (const EepromRead* r = std::get_if<EepromRead>(&ev)) {
                begin(*r);
            } else {
                __builtin_unreachable();   // every held slot holds a run
            }
            queue.release(h);
            if (phase_ != Phase::none) {
                return Base::transition(&busy);
            }
        }
        return Base::transition(&idle);
    }

    static Held<Event> pending_pop() {
        const Held<Event> h = pending_[pending_head_];
        if (++pending_head_ == pending_depth) {
            pending_head_ = 0;
        }
        --pending_count_;
        return h;
    }

    // ---- the tenures -------------------------------------------------------

    static Cursor cursor() { return static_cast<Cursor>(at_ + done_); }

    /// The device address that reaches memory address `a`: the part's
    /// address with the upper memory address bits in its low bits.
    static uint8_t device(Cursor a) {
        if constexpr (high_bits == 0) {
            (void)a;
            return address;
        } else {
            return static_cast<uint8_t>(address | (static_cast<uint32_t>(a) >> low_bits));
        }
    }

    /// The memory address's low bytes into staging, most significant first.
    static void stage_address(Cursor a) {
        if constexpr (Part::address_bytes == 2) {
            staging_[0] = static_cast<uint8_t>(a >> 8);
            staging_[1] = static_cast<uint8_t>(a & 0xFFu);
        } else {
            staging_[0] = static_cast<uint8_t>(a & 0xFFu);
        }
    }

    /// Post one tenure to the bus, the reply to this object. A request the
    /// bus's queue refuses would never be answered: the run ends `bus`
    /// with bus_rejected at once.
    static bool send(uint8_t dev, const uint8_t* tx, uint16_t tx_len, uint8_t* rx, uint16_t rx_len) {
        Request r{};
        r.addr = dev;
        r.tx = lend<Lease::reply>(tx);
        r.tx_len = static_cast<Len>(tx_len);
        r.rx = lend<Lease::reply>(rx);
        r.rx_len = static_cast<Len>(rx_len);
        r.reply = ReplyTo<I2cDone>::template through<&bus_answer>();
        r.speed = speed;
        return post<Bus>(r);
    }

    /// The run's next tenure from where it stands: a probe, a read chunk or
    /// a write piece. `retry` marks the same tenure sent again after a busy
    /// part answered; a second refusal of its address is then no_device.
    /// A post the bus refused answers the run (phase_ back to none).
    static void issue(bool retry) {
        phase_ = Phase::tenure;
        retried_ = retry;
        const Cursor at = cursor();
        bool posted;
        if (len_ == 0) {
            chunk_ = 0;
            posted = send(device(at), nullptr, 0, nullptr, 0);
        } else if (write_) {
            const uint16_t room = static_cast<uint16_t>(Part::page - (at & (Part::page - 1u)));
            uint16_t n = static_cast<uint16_t>(len_ - done_);
            if (n > room) {
                n = room;
            }
            if constexpr (write_chunk < Part::page) {
                if (n > write_chunk) {
                    n = write_chunk;
                }
            }
            chunk_ = n;
            stage_address(at);
            // The one copy of a write: the piece behind the address bytes,
            // through the platform's memcpy (the C library's on the AVR,
            // the runtime's word copies on the 32-bit cores, rt/rt.cpp).
            __builtin_memcpy(staging_ + Part::address_bytes, from_ + done_, n);
            posted = send(device(at), staging_, static_cast<uint16_t>(Part::address_bytes + n), nullptr, 0);
        } else {
            uint16_t n = static_cast<uint16_t>(len_ - done_);
            if (n > read_chunk) {
                n = read_chunk;
            }
            if constexpr (high_bits != 0) {
                const uint32_t block = 1ul << low_bits;
                const uint32_t left = block - (static_cast<uint32_t>(at) & (block - 1u));
                if (n > left) {
                    n = static_cast<uint16_t>(left);
                }
            }
            chunk_ = n;
            stage_address(at);
            posted = send(device(at), staging_, Part::address_bytes, into_ + done_, n);
        }
        if (!posted) {
            finish(EepromStatus::bus, bus_rejected);
        }
    }

    /// The page just written, read back into staging behind its address
    /// (still there from the write) for the verify option.
    static void issue_verify(bool retry) {
        phase_ = Phase::tenure;
        retried_ = retry;
        verifying_ = true;
        if (!send(device(cursor()), staging_, Part::address_bytes, staging_ + Part::address_bytes, chunk_)) {
            finish(EepromStatus::bus, bus_rejected);
        }
    }

    /// The part's write cycle (or its busy state) waited: polls from the
    /// next firing on.
    static void start_polls(Phase p) {
        phase_ = p;
        polls_ = 0;
        poll_out_ = false;
        armed_at_ = P::now();
        timer_.arm_every(poll_period_ticks);
    }

    /// The capsule the bus answers through, from its own dispatch (main
    /// context, or a preempting dispatch on a preemptive kernel): the code
    /// kept under the critical section, then the doorbell. One request is on
    /// the bus at a time, so one word holds every answer owed. True: the
    /// answer is kept whether or not the doorbell found room.
    static bool bus_answer(const I2cDone& d) {
        {
            typename P::CriticalSection guard;
            answer_ = d.status;
            answered_ = true;
        }
        (void)post<Self>(EepromAnswer{});   // refused only by a full queue, whose next dispatch takes the word
        return true;
    }

    static void on_poll() {
        if ((phase_ != Phase::cycle && phase_ != Phase::busy_wait) || poll_out_ || polls_ >= max_polls) {
            return;   // a poll still on the bus: this firing is skipped
        }
        ++polls_;
        poll_out_ = true;
        if (!send(device(cursor()), nullptr, 0, nullptr, 0)) {
            timer_.disarm();
            finish(phase_ == Phase::cycle ? EepromStatus::unconfirmed : EepromStatus::bus, bus_rejected);
        }
    }

    /// The bus answered the tenure or the poll in flight. True while the
    /// run goes on; false when it was answered (the caller moves on).
    static bool on_done(uint8_t code) {
        switch (phase_) {
        case Phase::tenure:
            return tenure_done(code);
        case Phase::cycle:
        case Phase::busy_wait:
            return poll_done(code);
        case Phase::none:
            break;
        }
        return phase_ != Phase::none;   // stale: nothing was asked
    }

    static bool tenure_done(uint8_t code) {
        if (code == i2c_ok) {
            if (len_ == 0) {
                return finish(EepromStatus::ok, i2c_ok);
            }
            if (write_ && !verifying_) {
                start_polls(Phase::cycle);
                return true;
            }
            if (verifying_) {
                const uint8_t* want = from_ + done_;
                const uint8_t* got = staging_ + Part::address_bytes;
                for (uint16_t i = 0; i < chunk_; ++i) {
                    if (got[i] != want[i]) {
                        return finish(EepromStatus::verify, i2c_ok);
                    }
                }
                verifying_ = false;
            }
            return advance();
        }
        if (code == i2c_nack_addr) {
            if (retried_) {
                return finish(EepromStatus::no_device, code);
            }
            start_polls(Phase::busy_wait);
            return true;
        }
        if (code == i2c_nack_data) {
            return finish(EepromStatus::nack, code);
        }
        return finish(EepromStatus::bus, code);
    }

    static bool poll_done(uint8_t code) {
        poll_out_ = false;
        if (code == i2c_ok) {
            timer_.disarm();
            if (phase_ == Phase::busy_wait) {
                if (busy_waits_ != UINT8_MAX) {
                    ++busy_waits_;
                }
                if (verifying_) {
                    issue_verify(true);
                } else {
                    issue(true);
                }
                return phase_ != Phase::none;
            }
            last_polls_ = polls_;
            last_cycle_ticks_ = static_cast<uint16_t>(P::now() - armed_at_);
            if constexpr (verify) {
                issue_verify(false);
                return phase_ != Phase::none;
            } else {
                return advance();
            }
        }
        if (code == i2c_nack_addr) {
            if (polls_ < max_polls) {
                return true;   // still busy: the next firing polls again
            }
            timer_.disarm();
            return finish(phase_ == Phase::cycle ? EepromStatus::write_timeout : EepromStatus::no_device,
                          code);
        }
        // A poll the bus failed: after a piece the part acknowledged, the
        // page was sent and its cycle not seen to end.
        timer_.disarm();
        return finish(phase_ == Phase::cycle ? EepromStatus::unconfirmed : EepromStatus::bus, code);
    }

    /// The tenure's bytes are in (read) or written and seen over (write):
    /// count them, then the next tenure or the answer.
    static bool advance() {
        done_ = static_cast<uint16_t>(done_ + chunk_);
        if (done_ == len_) {
            return finish(EepromStatus::ok, i2c_ok);
        }
        issue(false);
        return phase_ != Phase::none;
    }

    /// Answer the run in progress. Always false: the run is over.
    static bool finish(EepromStatus s, uint8_t code) {
        phase_ = Phase::none;
        reply_.send(EepromDone{s, code, done_});
        return false;
    }

    // ---- the state: main context only --------------------------------------

    static inline TimeEvent<P, Self, EepromPoll> timer_{EepromPoll{}};

    static inline Held<Event> pending_[pending_depth]{};
    static inline uint8_t pending_head_ = 0;
    static inline uint8_t pending_count_ = 0;
    static inline uint8_t rejected_ = 0;

    // The run in progress, copied from its request.
    static inline Cursor at_ = 0;
    static inline uint16_t len_ = 0;
    static inline uint16_t done_ = 0;     ///< bytes moved so far
    static inline uint16_t chunk_ = 0;    ///< the data bytes of the tenure in flight
    static inline const uint8_t* from_ = nullptr;
    static inline uint8_t* into_ = nullptr;
    static inline ReplyTo<EepromDone> reply_{};
    static inline bool write_ = false;
    static inline bool verifying_ = false;
    static inline bool retried_ = false;
    static inline Phase phase_ = Phase::none;

    static inline uint8_t polls_ = 0;
    static inline bool poll_out_ = false;
    static inline uint32_t armed_at_ = 0;
    static inline uint8_t last_polls_ = 0;
    static inline uint16_t last_cycle_ticks_ = 0;
    static inline uint8_t busy_waits_ = 0;
    static inline uint8_t answer_ = 0;       ///< the bus's kept code (under the critical section)
    static inline bool answered_ = false;    ///< a kept code not yet taken

    /// The memory address bytes and a page: a write piece's whole tenure,
    /// and a read-back's landing place.
    static inline uint8_t staging_[Part::address_bytes + Part::page]{};

    struct NoKept {};
    static inline std::conditional_t<commits, ReplyTo<SleepVote>, NoKept> kept_{};
};

}  // namespace brio
