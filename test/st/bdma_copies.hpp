/*
 * bdma_copies.hpp
 *
 * Copies from memory to memory that never pause, on channels a suite leaves
 * free of ST's basic DMA (brio/st/bdma_v1.hpp): what a transport's engines
 * are run beside. Each engine copies one block of a Kbyte over and over; a
 * desk (test/st/desk.hpp) calls feed() from idle(), run() and right() from
 * what its suite asks:
 *
 *     using Copies = brio::BdmaCopies<DmaCopyEngine<1, 4>, DmaCopyEngine<1, 5>>;
 *     static void idle() { Copies::feed(); }
 *     static void others(bool on) { Copies::run(on, DmaPriority::very_high, DmaIrq::error_only); }
 *     static bool others_right() { return Copies::right(); }
 *
 * The end of a block is polled, so what each engine asks of a vector is its
 * transfer error alone: the program binds isr() there. Main context, but for
 * that.
 */

#pragma once

#include <stddef.h>
#include <stdint.h>

#include <array>
#include <utility>

namespace brio {

template <typename... Engine>
struct BdmaCopies {
    BdmaCopies() = delete;

    static constexpr uint32_t words = 256;

    template <typename Priority, typename Irq>
    static void run(bool on, Priority priority, Irq irq) {
        if (on) {
            for (uint32_t i = 0; i < words; ++i) {
                from_[i] = (i + 1u) * 0x9E37'79B9UL;
            }
            for (auto& block : to_) {
                block.fill(0);
            }
            blocks_ = 0;
            (Engine::clear_faults(), ...);
            (Engine::arm(priority, irq), ...);
        } else {
            // A block of 256 words is over in some thousands of cycles, whoever
            // shares the bus: a count of polls ends the wait of one that is not.
            for (uint32_t turns = 200'000; turns != 0u && !(static_cast<uint8_t>(Engine::poll()) & ...); --turns) {
            }
            (Engine::stop(), ...);
        }
        on_ = on;
    }
    /// The next block of each engine whose last one is over.
    static void feed() {
        if (on_) {
            each([]<typename E>(size_t i) {
                if (E::poll() && E::copy(to_[i].data(), static_cast<const uint32_t*>(from_.data()), words)) {
                    ++blocks_;
                }
            });
        }
    }
    /// After run(false): every engine made a block, none failed, and what each
    /// wrote is exact.
    static bool right() {
        bool ok = blocks_ >= sizeof...(Engine);
        each([&ok]<typename E>(size_t i) { ok = ok && E::faults() == 0u && to_[i] == from_; });
        return ok;
    }
    static void isr() {
        each([]<typename E>(size_t) {
            if ((E::service() & E::flag_error) != 0u) {
                (void)E::abandon();
            }
        });
    }

private:
    static void each(auto what) {
        [&]<size_t... i>(std::index_sequence<i...>) {
            (what.template operator()<Engine>(i), ...);
        }(std::index_sequence_for<Engine...>{});
    }

    static inline std::array<uint32_t, words> from_{};
    static inline std::array<std::array<uint32_t, words>, sizeof...(Engine)> to_{};
    static inline uint32_t blocks_ = 0;
    static inline bool on_ = false;
};

} // namespace brio
