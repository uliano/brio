/*
 * dma_engines.hpp
 *
 * The DMA engines of WCH's parts: the classes of st/bdma_v1.hpp with the
 * verbs the programs and the transports of these families call. The
 * controller is ST's basic one and its driver is that file; what is here is
 * what these parts add around it, and nothing here programs a register the
 * driver does not. A program never names these types: its family's dma.hpp
 * (ch32v00x/dma.hpp, ch32vx03/dma.hpp, ch32x035/dma.hpp) binds them to the
 * chip and calls them DmaChannel, DmaTxEngine, DmaRxEngine, DmaCopyEngine and
 * DmaLoopEngine. The block source of the CH32V203 and the CH32V303 is
 * wch/dma_circular_source.hpp.
 *
 * What is different from the driver's own classes, and why:
 *
 *  - NO REQUEST NUMBER. A channel is wired to its requests, so arm() takes the
 *    data register, the events and the level. Whether the channel is the one
 *    the request is wired to is asked where a transport names an engine, and
 *    of the program by DmaRequestOf where the family has it.
 *  - THE EVENTS ARE A MASK. arm(data, flags, level) interrupts on the events
 *    of `flags`, the names the engine publishes: a transport whose
 *    peripheral proves a block's end names flag_error alone, and a mask of
 *    none leaves the channel's line off.
 *  - THE CLAIM MAY BE MADE BY ARM(). `arm<Owner>()` claims the channel for
 *    Owner while the program compiles (util/dma_owner.hpp); the family says
 *    what stands there by default, and `void` claims nothing.
 *  - A VECTOR IS ASKED FOR. The forms of arm() that always interrupt write
 *    down that the program must bind the channel's vector
 *    (util/vector_need.hpp).
 *  - ARM() ANSWERS. False, the channel stopped and no ring left to start, for
 *    a data register out of step with the widest beat, or for a ring that
 *    cannot run: its storage out of step, or crossing a page on a controller
 *    whose addresses wrap (BdmaV1Book, st/bdma_v1.hpp).
 *  - A REFUSED launch() GIVES THE CLAIM BACK.
 *  - ONE LOAD FOR TWO ENGINES. service(word) answers from a flag register's
 *    word its caller has read with block_flags(): two engines of one
 *    transport on one controller, asked from one handler.
 *
 * Who calls what is the driver's: arm() from main() or the owner's init(), a
 * block from the engine's one owner, service() and what acts on its answer
 * from the channel's vector. Nothing here waits.
 */

#pragma once

#include <stddef.h>
#include <stdint.h>

#include <span>
#include <type_traits>

#include "st/bdma_v1.hpp"
#include "util/dma_owner.hpp"
#include "util/vector_need.hpp"

namespace brio {

/// The registers of a block's first `channels` channels back to what a
/// reset leaves in them, for a chip whose RCC has no reset bit for it: every
/// channel stopped, then every flag cleared. The global flags' clears are left
/// alone (st/bdma_v1.hpp says why); each falls with the other three.
/// `Block` is the controller's map, or that of channels it has elsewhere.
template <typename Block>
void dma_block_reset(Block& regs, uint8_t channels) {
    uint32_t flags = 0;
    for (uint8_t i = 0; i < channels; ++i) {
        auto& c = regs.channel[i];
        c.CCR = 0;
        c.CNDTR = 0;
        c.CPAR = 0;
        c.CMAR = 0;
        flags |= DmaFlag::all << (BdmaV1Regs::flags_each * i);
    }
    regs.IFCR = flags;
}

namespace wch_dma_detail {

/// The claim of channel ch for Owner, `void` for one somebody else makes.
template <uint8_t n, uint8_t ch, typename Owner>
consteval bool claimed() {
    if constexpr (std::is_void_v<Owner>) {
        return true;
    } else {
        return dma_claim<DmaSlotId<n, ch>, Owner>;
    }
}

/// The channel's line, on for a channel that interrupts and off for one that
/// does not.
template <typename C, typename Channel>
[[gnu::always_inline]] inline void line(uint32_t events) {
    if (events != 0u) {
        C::Interrupts::enable(Channel::irq());
    } else {
        C::Interrupts::disable(Channel::irq());
    }
}

inline constexpr uint32_t ends = DmaFlag::complete | DmaFlag::error;

} // namespace wch_dma_detail

/**
 * One channel by hand: the driver's BdmaV1Channel, whose verbs that program
 * it open the controller's gate first and, on a family that names an owner,
 * claim the channel for it. What only reads claims nothing, so a program may
 * look at a channel an engine owns. prepare() and load() ask one thing more
 * than the driver's: both ends aligned for their width, because the
 * controller ignores the low bits of an address and would move the wrong
 * bytes as a block like any other.
 */
template <typename C, uint8_t n, uint8_t ch, typename Owner = void>
class WchDmaChannel : public BdmaV1Channel<C, n, ch> {
    using Base = BdmaV1Channel<C, n, ch>;

    [[gnu::always_inline]] static void take() {
        static_assert(wch_dma_detail::claimed<n, ch, Owner>());
        C::template dma_clock<n>(true);
    }

public:
    using typename Base::Config;
    using typename Base::Transfer;

    static constexpr uint8_t controller = n;
    static constexpr uint8_t number = ch;
    /// Whether a block must stay inside 64 KB (BdmaV1Book's page).
    static constexpr bool bounded_to_64k = C::template dma_page_bytes<n>() != 0u;

    static bool enable(bool on) {
        take();
        return Base::enable(on);
    }
    static bool configure(const Config& c) {
        take();
        return Base::configure(c);
    }
    static bool set_count(uint16_t count) {
        take();
        return Base::set_count(count);
    }
    static void set_peripheral(volatile void* address) {
        take();
        Base::set_peripheral(address);
    }
    static void set_memory(volatile void* address) {
        take();
        Base::set_memory(address);
    }
    static bool prepare(const Transfer& t) {
        take();
        return C::beat_aligned(t.peripheral, dma_width_bytes(t.config.peripheral_width)) &&
               C::beat_aligned(t.memory, dma_width_bytes(t.config.memory_width)) && Base::prepare(t);
    }
    static bool load(const Transfer& t) { return prepare(t) && Base::enable(true); }

    /// The items still to move, by the engines' word for it: count().
    static uint16_t remaining() { return Base::count(); }
    /// The configuration word as it stands, in configure()'s terms.
    static Config configuration() {
        using Ccr = BdmaV1Regs::Ccr;
        const uint32_t v = Base::control();
        return {.direction = (v & Ccr::dir) != 0u ? DmaDirection::memory_to_peripheral : DmaDirection::peripheral_to_memory,
                .circular = (v & Ccr::circ) != 0u,
                .memory_to_memory = (v & Ccr::mem2mem) != 0u,
                .peripheral_increment = (v & Ccr::pinc) != 0u,
                .memory_increment = (v & Ccr::minc) != 0u,
                .peripheral_width = static_cast<DmaWidth>(Ccr::psize.in(v)),
                .memory_width = static_cast<DmaWidth>(Ccr::msize.in(v)),
                .priority = static_cast<typename C::DmaPriority>(Ccr::pl.in(v))};
    }
    static void arm(uint32_t mask, bool on) {
        take();
        Base::arm(mask, on);
    }
    static void stop() {
        take();
        Base::stop();
    }
};

/// Drain runs of memory into a peripheral's data register (BdmaV1TxEngine).
template <typename C, uint8_t n, uint8_t ch, typename Elem, typename DefaultOwner = void>
class WchDmaTxEngine : public BdmaV1TxEngine<C, n, ch, Elem> {
    using Base = BdmaV1TxEngine<C, n, ch, Elem>;
    using Channel = BdmaV1Channel<C, n, ch>;

public:
    static_assert(dma_width_bytes(dma_width_of<Elem>()) == sizeof(Elem));
    static constexpr typename C::Irq irq_line = Channel::irq();

    [[gnu::always_inline]] static uint32_t block_flags() { return Channel::flags_word(); }
    [[gnu::always_inline]] static uint8_t service() { return service(block_flags()); }
    [[gnu::always_inline]] static uint8_t service(uint32_t word) {
        return bdma_v1_detail::service<C, n, ch>(word, Base::armed_);
    }

    /// Bind the channel to the register `data`, interrupting on `events`.
    template <typename Owner = DefaultOwner>
    [[gnu::always_inline]] static bool arm(volatile void* data, uint32_t events,
                                           typename C::DmaPriority priority = C::dma_level_waits) {
        static_assert(wch_dma_detail::claimed<n, ch, Owner>());
        if (!C::beat_aligned(data, sizeof(Elem))) {
            Base::stop();
            return false;
        }
        Base::arm_events(data, dma_request_none, priority, static_cast<uint8_t>(events & DmaFlag::all));
        wch_dma_detail::line<C, Channel>(events);
        return true;
    }
    /// The same, on a block's end and on an error.
    template <typename Owner = DefaultOwner>
    [[gnu::always_inline]] static bool arm(volatile void* data,
                                           typename C::DmaPriority priority = C::dma_level_waits) {
        [[maybe_unused]] static constexpr NeedsVector<static_cast<uint32_t>(Channel::irq())> vector_need{};
        return arm<Owner>(data, wch_dma_detail::ends, priority);
    }

    using Base::start;
    template <typename T>
    static bool start(const T* run, uint16_t length) {
        return Base::start(std::span<const T>(run, length));
    }

    /// Program and enable a block, for an owner that knows none of its is in
    /// flight: it has the claim, or its own state says so. The engine is
    /// marked busy here, so that complete() and abandon() end the block
    /// whichever the owner was. False, and the engine free, for a run start()
    /// would refuse.
    static bool launch(std::span<const uint8_t> run) { return launched(run); }
    static bool launch(std::span<const uint16_t> run) { return launched(run); }
    static bool launch(std::span<const uint32_t> run) { return launched(run); }

private:
    template <typename T>
    [[gnu::always_inline]] static bool launched(std::span<const T> run) {
        Base::mark_busy();
        return Base::launch(run) || given_back();
    }
    static bool given_back() {
        Base::unclaim();
        return false;
    }
};

/// Fill memory from a peripheral's data register, a run at a time or round a
/// ring (BdmaV1RxEngine).
template <typename C, uint8_t n, uint8_t ch, typename Elem, typename DefaultOwner = void>
class WchDmaRxEngine : public BdmaV1RxEngine<C, n, ch, Elem> {
    using Base = BdmaV1RxEngine<C, n, ch, Elem>;
    using Channel = BdmaV1Channel<C, n, ch>;

public:
    static_assert(dma_width_bytes(dma_width_of<Elem>()) == sizeof(Elem));
    static constexpr typename C::Irq irq_line = Channel::irq();
    /// Whether a ring or a run must stay inside 64 KB (BdmaV1Book's page).
    static constexpr bool bounded_to_64k = C::template dma_page_bytes<n>() != 0u;

    [[gnu::always_inline]] static uint32_t block_flags() { return Channel::flags_word(); }
    [[gnu::always_inline]] static uint8_t service() { return service(block_flags()); }
    [[gnu::always_inline]] static uint8_t service(uint32_t word) {
        return bdma_v1_detail::service<C, n, ch>(word, Base::armed_);
    }

    /// Bind the channel to the register `data`, one run at a time.
    template <typename Owner = DefaultOwner>
    [[gnu::always_inline]] static bool arm(volatile void* data, uint32_t events,
                                           typename C::DmaPriority priority = C::dma_level_loses) {
        static_assert(wch_dma_detail::claimed<n, ch, Owner>());
        if (!C::beat_aligned(data, sizeof(Elem))) {
            Base::stop();
            Base::ring_ = nullptr;
            return false;
        }
        Base::arm_events(data, dma_request_none, priority, static_cast<uint8_t>(events & DmaFlag::all));
        wch_dma_detail::line<C, Channel>(events);
        return true;
    }
    template <typename Owner = DefaultOwner>
    [[gnu::always_inline]] static bool arm(volatile void* data,
                                           typename C::DmaPriority priority = C::dma_level_loses) {
        [[maybe_unused]] static constexpr NeedsVector<static_cast<uint32_t>(Channel::irq())> vector_need{};
        return arm<Owner>(data, wch_dma_detail::ends, priority);
    }

    /// Bind the channel to `data` and to the whole of `storage`, round which
    /// start() then runs it. False, the line off, for a storage the channel
    /// cannot run.
    template <typename Owner = DefaultOwner, typename T, size_t N>
    static bool arm(volatile void* data, T (&storage)[N], typename C::DmaPriority priority = C::dma_level_loses) {
        [[maybe_unused]] static constexpr NeedsVector<static_cast<uint32_t>(Channel::irq())> vector_need{};
        static_assert(sizeof(T) <= sizeof(Elem),
                      "brio DmaRxEngine: a ring wider than this binding's beat - name the engine with "
                      "the wider element if the register gives it");
        static_assert(!std::is_const_v<T> && !std::is_volatile_v<T>,
                      "brio DmaRxEngine: the ring is plain storage the channel writes");
        static_assert(N >= 2u && N <= 0xFFFFu,
                      "brio DmaRxEngine: a ring of 2..65535 elements - the count every lap reloads is "
                      "sixteen bits");
        if (!arm<Owner>(data, wch_dma_detail::ends, priority)) {
            return false;
        }
        if (!Base::bind_ring(&storage[0], static_cast<uint16_t>(N))) {
            C::Interrupts::disable(Channel::irq());
            return false;
        }
        return true;
    }
    /// The two at once: the ring bound and running.
    template <typename Owner = DefaultOwner, typename T, size_t N>
    static bool arm_ring(volatile void* data, T (&storage)[N],
                         typename C::DmaPriority priority = C::dma_level_loses) {
        return arm<Owner>(data, storage, priority) && Base::start();
    }

    using Base::start;
    template <typename T>
    static bool start(T* run, uint16_t length) {
        return Base::start(std::span<T>(run, length));
    }

    /// The one-shot run is over, its flag taken: the channel put down where a
    /// chip has to know which channels run, nothing anywhere else. A ring's
    /// laps are count_marks()'s.
    static void complete() { Channel::retire(Base::ccr_); }

    /// How much of the one-shot run has arrived, all of it and not since the
    /// last question: one load.
    static uint16_t harvest() {
        const uint16_t left = Channel::count();
        return left > Base::capacity_ ? Base::capacity_ : static_cast<uint16_t>(Base::capacity_ - left);
    }
};

/**
 * Memory to memory (BdmaV1CopyEngine). The engine is its channel's owner, by
 * DmaCopyOwner<n, ch>. A block's end is taken once, by whoever comes first:
 * service() in the vector - isr() is the same body - or a busy() that asks,
 * and either counts an error. So a poll of busy() always ends, armed with an
 * interrupt or without, with interrupts masked and in a handler too, and a
 * vector that comes behind it answers 0. A beat is as wide as the pointers'
 * type, and no wider than `Elem`.
 */
template <typename C, uint8_t n, uint8_t ch, typename Elem = uint32_t>
class WchDmaCopyEngine : public BdmaV1CopyEngine<C, n, ch> {
    using Base = BdmaV1CopyEngine<C, n, ch>;
    using Channel = BdmaV1Channel<C, n, ch>;

public:
    static_assert(dma_width_bytes(dma_width_of<Elem>()) == sizeof(Elem));
    static constexpr typename C::Irq irq_line = Channel::irq();
    static constexpr DmaWidth width = dma_width_of<Elem>();
    using element = Elem;

    template <typename T>
    static bool copy(T* dst, const T* src, uint32_t count) {
        static_assert(sizeof(T) <= sizeof(Elem), "brio DmaCopyEngine: a beat wider than the engine's element");
        return Base::copy(dst, src, count);
    }
    template <typename T>
    static bool fill(T* dst, const T* cell, uint32_t count) {
        static_assert(sizeof(T) <= sizeof(Elem), "brio DmaCopyEngine: a beat wider than the engine's element");
        return Base::fill(dst, cell, count);
    }

    static void arm(typename C::DmaPriority priority = C::dma_level_copy, bool interrupt = true) {
        const uint8_t events = interrupt ? static_cast<uint8_t>(wch_dma_detail::ends) : uint8_t{0};
        Base::arm_events(priority, events);
        wch_dma_detail::line<C, Channel>(events);
    }

    /// The channel's vector: what ended the block, 0 for another's interrupt.
    [[gnu::always_inline]] static uint8_t service() {
        const uint8_t up = Base::service();
        over(up);
        return up;
    }
    [[gnu::always_inline]] static uint8_t isr() { return service(); }

    /// A block started and not seen to end. While one runs it loads the flags
    /// and takes an end it finds, that decision alone with interrupts masked.
    static bool busy() {
        if (Base::busy_) {
            typename C::Guard guard;
            const uint8_t up = static_cast<uint8_t>(Channel::flags() & wch_dma_detail::ends);
            if (up != 0u) {
                Channel::clear(up);
                over(up);
            }
        }
        return Base::busy_;
    }

private:
    [[gnu::always_inline]] static void over(uint8_t up) {
        if ((up & DmaFlag::error) != 0u) {
            (void)Base::abandon();
        } else if (up != 0u) {
            (void)Base::complete();
        }
    }
};

/// One table played for ever (BdmaV1LoopEngine). start() is refused while a
/// table plays; stop() comes first.
template <typename C, uint8_t n, uint8_t ch, typename Elem>
class WchDmaLoopEngine : public BdmaV1LoopEngine<C, n, ch, Elem> {
    using Base = BdmaV1LoopEngine<C, n, ch, Elem>;
    using Channel = BdmaV1Channel<C, n, ch>;

public:
    static_assert(dma_width_bytes(dma_width_of<Elem>()) == sizeof(Elem));
    static constexpr typename C::Irq irq_line = Channel::irq();

    static bool arm(volatile void* data, typename C::DmaPriority priority = C::dma_level_waits) {
        [[maybe_unused]] static constexpr NeedsVector<static_cast<uint32_t>(Channel::irq())> vector_need{};
        Base::stop();
        if (!C::beat_aligned(data, sizeof(Elem))) {
            return false;
        }
        Base::arm(data, dma_request_none, priority);
        return true;
    }
    static bool start(const volatile Elem* table, uint16_t length) {
        return !Base::running() && C::beat_aligned(table, sizeof(Elem)) && Base::start(table, length);
    }
    /// The full mark's verb in the vector, by the name these families give it.
    static void lap() { (void)Base::complete(); }
};

} // namespace brio
