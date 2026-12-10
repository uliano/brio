/*
 * test_spi_refusal.hpp
 *
 * One stage a bench suite runs against any family's SpiHost with DMA
 * engines: a request refused because one of the host's own is still on the
 * engines is never read as spi_ok. Every such host answers that refusal in
 * start()'s returned value alone (util/spi_bus.hpp's SpiStart), because the
 * status word status() reads is the one the running request's interrupt
 * writes; the stage puts that interrupt beside the refused call, round after
 * round, and counts what each answer said. Written once so that every
 * family's suite judges the same thing the same way (CLAUDE.md, the
 * definition of done for a test letter: shared, reviewed helpers).
 *
 * The smallest use, an excerpt from a letter whose suite has a host with
 * engines `DmaHost`, the flag its DMA vector's glue raises when dma_isr()
 * answers true (`transfer_done`), a receive buffer `over_rx` of two bytes and
 * a ruler `Ruler` (util/test_wait.hpp's shape):
 *
 *     const brio::SpiRefusalTally t =
 *         brio::spi_refusal_stage<DmaHost, Ruler>(lead, over, transfer_done, over_rx, 2, 64);
 *     bench.verdict("a refusal is never read as spi_ok",
 *                   t.lies == 0u && t.wrong == 0u && t.refusals != 0u && t.leads_ok == t.leads_seen);
 *
 * `lead` names the engines and lasts long enough for several calls to land
 * inside it (some thousands of core cycles); `over` is polled and receives
 * into `rx` (`n` bytes), so that once the lead has ended it runs inside
 * start() and ends there with bytes received. Each round: the flag lowered,
 * the lead started (it must go to the engines), then `over` started again and
 * again, `rx` filled with 0xEE before each call, until one call began after
 * the lead's end. Each answer is judged BY CONTENT, as a refusal read as
 * spi_ok would read: the wire is the witness, not the flags around it.
 *
 *   refused   ended inside start(), spi_rejected, `rx` untouched
 *   ran       ended inside start(), spi_ok, `rx` written: the request ran
 *   lie       ended inside start(), spi_ok, `rx` untouched: nothing ran and
 *             the answer says it did - a refusal read as spi_ok, the defect
 *             this stage exists to catch (an overwritten status word reads
 *             exactly so, whatever the flag did meanwhile)
 *   wrong     anything else: a polled request that went asynchronous, a
 *             refusal that wrote `rx`, a lead refused or never ending, another
 *             status
 *
 * A request that ran is told from one that did not by `rx` leaving its fill:
 * the received bytes are whatever the wire's MISO carried, so a wire that
 * returned 0xEE in every byte of `n` would read as a lie - a suite on a loop
 * back (MISO wired to MOSI) sends `over` a pattern that is not 0xEE, and one
 * on a floating or pulled MISO reads 0xFF or 0x00.
 *
 * THE STAGE is a refused call that began before the lead's end and whose
 * answer was read after it: the vector ran inside the call or between the
 * call and the read, where a refusal stored in the status word would have
 * been overwritten. That window is a few tens of cycles of a loop turn of a
 * hundred or two, so a lead whose end lands at one phase of the loop every
 * round would meet it never or always. THE PHASE IS SWEPT: before its calls
 * each round spins `round % phase_turns` turns of a loop whose counter is
 * volatile (a few cycles a turn), so over phase_turns rounds the lead's end
 * walks the loop turn's whole length in steps of one turn - finer than the
 * window - and lands in it at least once every phase_turns rounds; the count
 * (`staged`) is the rate a run prints.
 *
 * THE LEAD'S OWN STATUS is read from status() at the first call that finds
 * the flag raised before any request of the round ran: the lead's vector was
 * the last writer of that word, refusals storing nothing. A round whose end
 * fell inside a call that then ran has no such reading (`leads_seen` counts
 * those that have), since the request's own end wrote the word after it.
 *
 * Main context only; nothing here masks interrupts.
 */

#pragma once

#include <stdint.h>

#include "util/spi_bus.hpp"
#include "util/test_wait.hpp"

namespace brio {

/// The phase sweep's length in loop turns (the file header): 64 turns of some
/// six to eight cycles each span 380 to 510 cycles, past a call loop turn of a
/// hundred or two on every family that runs the stage.
inline constexpr uint16_t spi_refusal_phase_turns = 64;

/// What spi_refusal_stage() counted (the file header defines each).
struct SpiRefusalTally {
    uint16_t rounds = 0;
    uint16_t leads_seen = 0;  ///< rounds whose lead's own status could be read
    uint16_t leads_ok = 0;    ///< of those, the leads that ended spi_ok
    uint32_t refusals = 0;
    uint16_t ran = 0;
    uint16_t lies = 0;
    uint16_t wrong = 0;
    uint16_t staged = 0;
};

/// The stage, `rounds` times (the file header). `done` is the flag the DMA
/// vector's glue raises; `rx` and `n` the receive buffer `over` names. A round
/// allows 4096 calls, tens of times what a lead of a few thousand cycles takes
/// at tens of cycles a call, and the lead's end 20 ms on the ruler.
template <typename Host, CycleRuler Ruler>
SpiRefusalTally spi_refusal_stage(const typename Host::Request& lead, const typename Host::Request& over,
                                  volatile bool& done, uint8_t* rx, uint16_t n, uint16_t rounds) {
    SpiRefusalTally t{};
    const auto untouched = [rx, n] {
        for (uint16_t i = 0; i < n; ++i) {
            if (rx[i] != 0xEEu) {
                return false;
            }
        }
        return true;
    };
    for (uint16_t round = 0; round < rounds; ++round) {
        ++t.rounds;
        done = false;
        if (Host::start(lead)) {
            ++t.wrong;   // the lead never reached the engines
            continue;
        }
        for (volatile uint32_t i = 0; i < round % spi_refusal_phase_turns;) {
            i = i + 1u;
        }
        bool finished = false;
        bool lead_read = false;
        for (uint16_t call = 0; call < 4096u && !finished; ++call) {
            for (uint16_t i = 0; i < n; ++i) {
                rx[i] = 0xEE;
            }
            const bool ended_before = done;
            if (ended_before && !lead_read) {
                lead_read = true;   // nothing of this round has run: the lead's word
                ++t.leads_seen;
                if (Host::status() == spi_ok) {
                    ++t.leads_ok;
                }
            }
            const SpiStart a = Host::start(over);
            const bool ended_after = done;
            const bool clean = untouched();
            if (!a.ended) {
                ++t.wrong;   // a polled request never goes to the engines
                (void)wait_until<Ruler>([&done] { return done; }, 20'000u);
                break;
            }
            if (a.status == spi_rejected) {
                ++t.refusals;
                if (!clean) {
                    ++t.wrong;
                }
                if (!ended_before && ended_after) {
                    ++t.staged;
                }
                finished = ended_before;
            } else if (a.status == spi_ok) {
                if (clean) {
                    ++t.lies;
                } else {
                    ++t.ran;
                }
                finished = true;
            } else {
                ++t.wrong;
                finished = true;
            }
        }
        if (!finished || !wait_until<Ruler>([&done] { return done; }, 20'000u)) {
            ++t.wrong;
        }
    }
    return t;
}

} // namespace brio
