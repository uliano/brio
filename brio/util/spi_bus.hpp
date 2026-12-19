/*
 * spi_bus.hpp
 *
 * The SPI names of the shared bus arbiter: what a program names when
 * several active objects share one SPI bus. SpiBus is util/
 * bus_master.hpp's BusMaster, the reply is a BusDone and spi_ok and
 * spi_rejected are the arbiter's codes, all zero-cost aliases, kept so
 * that a display client reads "SpiDone" and not "BusDone": the names
 * say which wire the bytes took. A program names one arbiter per bus
 * over the family's SpiHost and posts the host's Request to it with a
 * reply channel inside (kernel/post.hpp's reply_to):
 *
 *     using Host = brio::SpiHost<1, host_pins>;   // the family's engine (stm32g0/spi.hpp's spelling)
 *     using Bus = brio::SpiBus<Host, P>;
 *     brio::post<Bus>(Host::Request{..., .reply = brio::reply_to<MyAo, brio::SpiDone>()});
 *
 * (A designated initializer follows its own host's declaration: the
 * fields are the same on every stratum for an 8-bit request, their order
 * is not, so a program written for several strata assigns them by name.)
 *
 * Everything about arbitration, the pending FIFO, replies, who owns the
 * request's buffers until when and the engine contract is documented
 * once, in bus_master.hpp; the SPI engine descriptor and its two ways to
 * run a request live in each target's SpiHost and in
 * docs/design/spi-bus.md. Polled is an explicit loop at any length, in the
 * arbiter's dispatch: no DMA and no interrupt vector, start() returning when
 * it is done; the poster does not wait, and its buffers stay lent until the
 * reply. A program reads the outcome in the reply, `SpiDone::status`.
 * Asynchronous is DMA: the host's engines carry the request at any length
 * and their completion is the TransferDone; a host with no engines refuses
 * it (spi_rejected at once, nothing on the wire; the host type's `has_dma`
 * says so at compile time), and so does a host whose engines cannot carry
 * that request. The host never picks the engine for the program. On either
 * engine, when a request ends the wire has ended: the select rises, and
 * start() or the engines' completion answers, after the last SCK edge.
 *
 * SPI has no wire-level failure the engine can detect (no acknowledge,
 * no arbitration): what a host can report is its own (a wait it gave up
 * on, a DMA block it could not finish, a receive FIFO that overran), so
 * the codes past the arbiter's are the host's: spi_stalled and
 * spi_overrun are spelled here once, spi_dma_fault with each host that
 * defines it, and each host's header says which it answers.
 */

#pragma once

#include <stdint.h>

#include "kernel/platform.hpp"
#include "util/bus_master.hpp"

namespace brio {

using SpiDone = BusDone;

/// The way a request runs, the `engine` field of every host's Request, which
/// the program names. A request naming neither gets `polled`, which works on
/// every host and needs no vector.
///
///  - `polled`: an explicit loop inside start(), at any length, in the
///    arbiter's dispatch: no DMA channel moves a frame and no interrupt vector
///    is needed.
///  - `dma`: asynchronous, on the host's DMA engines at any length, whose
///    completion is the TransferDone; start() returns false only when the
///    engines have the request. A host with no engines refuses it, and so does
///    a host whose engines cannot carry it (spi_rejected at once, nothing on the
///    wire); a command phase before a data phase runs in the loop inside
///    start(), the data phase on the engines (docs/design/spi-bus.md, "Two ways
///    to run a request"). Which costs the core fewer cycles at a given length is
///    each family's SPI document's guidance; the host reads none of it.
enum class SpiEngine : uint8_t { dma = 0, polled = 1 };

inline constexpr uint8_t spi_ok = bus_ok;
/// The request clocked nothing: the arbiter's pending FIFO was full, or the
/// host refused it - an asynchronous request on a host with no DMA engines,
/// or one its engines cannot carry (docs/design/spi-bus.md, "Two ways to run
/// a request"), or a select setup (`cs_setup_us`) its wait cannot time on
/// the hosts that judge it (the core's counter stopped, a dynamic clock's
/// rate not settled, or a setup of a tick period or longer at the slowest
/// rates of the STM32G0 and the WCH families: refused before the select
/// moves;
/// docs/design/spi-bus.md, "Chip-select setup time is a device
/// parameter").
inline constexpr uint8_t spi_rejected = bus_rejected;
/// The transaction never answered inside the arbiter's per-bus timeout:
/// the arbiter itself has called the engine's recover() and the requester
/// is told here, with nothing to call. On SPI
/// the plausible wedge is not a wire (the host clocks itself) but a
/// dead engine - a host demoted mid-transfer, a DMA channel stopped by
/// a controller erratum - and the interrupt's completion that therefore
/// never posts.
inline constexpr uint8_t spi_timeout = bus_timeout;

// ---- the host's own codes, in the range bus_master.hpp leaves to engines ----
//
// bus_engine_status + 0 is `spi_dma_fault`, defined by every stratum whose
// host has DMA engine slots and by none that has not: the engines reported
// a block they could not finish. Only the engines answer it, so only an
// asynchronous request that rode them can carry it; a block that simply
// never completes is the arbiter's spi_timeout, on a bus with a timeout. The
// select is released in the interrupt and the next start() or prime() resets
// the block first, so the program calls nothing (docs/design/spi-bus.md, "What
// follows each code").
// The two codes below have one spelling and one value on every family,
// distinct from that one.

/// The receiver lost frames: a host whose receive FIFO overran while its
/// receive channel was starved (the transmit side kept the clock running)
/// reads the overrun flag when the receive block ends and answers this
/// instead of spi_ok, because the received bytes are not the wire's. The
/// select and the D/C are released in the interrupt and the reset is owed
/// to the next start() or prime(), as for spi_dma_fault; the program may
/// repeat the request. Answered where a host's engines can see the
/// overrun: the STM32H5's (docs/design/spi-bus.md, "What follows each
/// code").
inline constexpr uint8_t spi_overrun = bus_engine_status + 1u;

/// A polled wait ran out: a flag the loop waited for never rose within
/// the transaction's one spin budget - a block whose clock does not run
/// (a gate closed, the enable down, a mode fault that demoted it). Every
/// host whose loop has such a budget answers it, for a polled request and
/// for the command loop of a request on the engines; the AVR's has none,
/// a transfer written there always completing. The select is released,
/// then the block reset and reconfigured, so the next request starts on a
/// clean block and the program calls nothing; a reset cannot open a closed
/// clock gate, and behind one the next request stalls too. Where the
/// engines' completion waits for the wire's end (the STM32F4, the PL022), a
/// wait that runs out ends the request with this code too, in the
/// interrupt: the select released and the reset owed to the next start()
/// (docs/design/spi-bus.md, "What follows each code").
inline constexpr uint8_t spi_stalled = bus_engine_status + 2u;

/// What start() answers on every family's SpiHost that can hold DMA engines,
/// and on the host target's simulated SpiHost (the AVR's, which has none and so
/// nothing in flight to refuse over, keeps the plain bool). It converts to the
/// bool util/bus_master.hpp's engine contract reads - `ended` true when the
/// request ended inside the call, false when the engines have it and a
/// TransferDone follows - and carries, when `ended` is true, that end's
/// code in `status`. The reason is the one refusal a host answers while a
/// request of its own is still on the engines: status() is then the word
/// the running request's interrupt writes, and a refusal written there could
/// be overwritten by that interrupt between start() and the caller's read
/// and read as spi_ok. So the refusal lives in this value alone and status()
/// is left to the running request. Every caller reads the answer from the
/// value start() returned - util/bus_master.hpp's bus_start() reads it for
/// either shape of start(), and the arbiter and devices/dcs_link.hpp start
/// through it. status() after a start() that ended holds that start's code only
/// when no request of the host's own was in flight at the call; a suite that
/// drives an idle host by construction may read it so, nothing else. `status`
/// is not meaningful when `ended` is false.
struct SpiStart {
    bool ended;
    uint8_t status;
    constexpr operator bool() const { return ended; }
};

/// The budget a client's run starts from - `spins`, the budget argument of
/// every family's SpiClient::answer(), exchange() and receive(). Each run
/// counts its budget down as it waits (one count per idle look, or per
/// group of looks, as each family's header says) and ends `stalled` when a
/// decrement reaches zero, so a budget of zero would wrap to some four
/// billion counts and the run would wait for minutes on a host that never
/// selects. A zero budget is therefore taken as one, the smallest a run can
/// spend: the run ends `stalled` at its first idle count, which is what a
/// program whose computed budget rounds to zero means. One compare once a
/// run, outside every loop; pure, callable from any context.
[[gnu::always_inline]] constexpr uint32_t spi_run_budget(uint32_t spins) {
    return spins != 0u ? spins : 1u;
}
static_assert(spi_run_budget(0u) == 1u && spi_run_budget(1u) == 1u && spi_run_budget(7u) == 7u);

/// The arbiter under SPI's name. `pending_depth` is how many requests
/// may wait while one is in flight (a further one is answered
/// spi_rejected at once); `timeout_ticks` is per bus and in kernel
/// ticks: size it to the longest legal transaction (a request that
/// completes inside start() never arms it; only the asynchronous ones'
/// completions are on this clock), 0 for no timeout at all.
/// ticks_from_ms<P>() (kernel/time.hpp) converts.
template <typename Bus, Platform P, uint8_t pending_depth = 4,
          typename Policy = BusPassThrough, uint32_t timeout_ticks = 0>
using SpiBus = BusMaster<Bus, P, pending_depth, Policy, timeout_ticks>;

} // namespace brio
