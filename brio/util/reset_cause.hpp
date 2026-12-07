/*
 * reset_cause.hpp
 *
 * Why the chip last reset, in one vocabulary every family's reset driver
 * answers in: `BootCause`, `cold()`, and the `BootCauseSource` concept a
 * family's `Reset` meets with `boot_cause()`. A program, or a util
 * service that must behave differently after a power cycle than after a
 * restart, asks it once; the USB device asks it to decide whether its
 * first attach waits (docs/design/usb.md, "Attach, detach and the
 * session").
 *
 *     if (brio::cold(brio::Reset::boot_cause())) { ... }   // a power cycle, or a brown-out
 *
 * What the answer means. `cold()` is true when the chip's supply went
 * away (a power-on or a brown-out): every pad, and every pull-up a block
 * drove, was off for the whole outage. Any other cause is a restart of a
 * chip that kept its supply - a watchdog, a software reset, a debugger's
 * reset, the reset pin - after which something outside the chip (a USB
 * host, a peer on a bus) may still believe the previous run is alive.
 * Each family's reset driver says how it tells the two apart from its
 * silicon, and which of the warm causes it can name exactly: several
 * families keep the flags of earlier resets standing beside the last
 * one's, and there the warm cause is the driver's best reading of them,
 * stated in its header, while cold() is exact.
 *
 * Contexts: boot_cause() is main context and answers the same value for
 * the whole run: the driver reads its latches at the first call and
 * keeps the byte, so a program that clears or rewrites them later does
 * not change the answer.
 */

#pragma once

#include <stdint.h>

#include <concepts>

namespace brio {

/// Why the chip last reset. Where the record holds several causes, a
/// family answers the one its silicon proves was this boot's (its header
/// says how) and otherwise the first of this order that is not cold: cold
/// only where the record proves the supply went away and this boot
/// followed it.
enum class BootCause : uint8_t { power_on, brown_out, watchdog, software, debugger, pin, other };

/// A boot whose supply had gone away: every pad was off for the outage.
constexpr bool cold(BootCause c) { return c == BootCause::power_on || c == BootCause::brown_out; }

/// A family's reset driver: boot_cause(), main context, the same answer
/// for the whole run (the header).
template <typename R>
concept BootCauseSource = requires {
    { R::boot_cause() } -> std::same_as<BootCause>;
};

} // namespace brio
