// rp_usb_stage.hpp - letters l, r and s of test_rp2040_usb and
// test_rp2350_usb, the two suites' one body: the device controller's
// recoveries STAGED by the host on every run, each judged by content on
// the host (private/tools/rp_usb_stage_host.py, the same letter's mode)
// and by the device's own counters here. All three are host-assisted and
// run by name, outside z.
//
//   l  LATE ANSWERS: sixteen rounds, each a numbered marker the device
//      writes on the port and then thirty milliseconds with the kernel
//      held - the device's dispatch, which answers every request, does not
//      run, while the controller's vector still takes every packet. The
//      host reads the marker and asks a request with a 5 ms time-out, which
//      runs out; then, in the odd rounds, it waits until the device has
//      answered the abandoned request late (the answer offered on endpoint
//      zero with nobody to take it) and asks another, whose answer must be
//      its own bytes and not the stale offer - the offer withdrawn
//      (withdraw_control()) as the new setup packet is reported; in the
//      even rounds it asks the other request at once, inside the hold, so
//      that the device answers late a request that followed an abandoned
//      one. The host judges every second answer byte for byte against the
//      same request asked before the rounds and sends each round's
//      verdict back on the port; the device counts its setup packets, two
//      a round, and its faults. The letter ends with a re-attach, so that
//      the session's worst wait (thirty milliseconds by design here) is
//      not the next letter's.
//   r  A BUS RESET UNDER TRAFFIC: twenty seconds of echo while the host
//      resets the device (USBDEVFS_RESET) three times, each after 7, 9 or
//      11 paced packets echoed and inside a pour of packets back to back -
//      the data toggles at the cut wherever the pour left them - reopening
//      the port after each; the device keeps echoing through the closed sessions,
//      holding what it could not write. The device groups its bus resets
//      by episode (a second's silence between groups) and judges three
//      groups of the same count: a USBDEVFS_RESET re-enumerates the device
//      in place, and an enumeration costs the host's own number of bus
//      resets - two on the bench's Linux host, an attach counting two on
//      the RP2040, the RP2350's halves and the STM32H5's controller alike
//      (Linux's hub driver resets the port again after its first 64-byte
//      read of the device descriptor: drivers/usb/core/hub.c,
//      hub_port_init(), not read here for the bench's kernel) - and an
//      attach after a flash may count one more, so no other letter's count
//      is used. The host judges the stream: a
//      numbered, self-synchronizing stream of four-byte words, every word
//      back in order, none twice, and a word missing only inside a cut's
//      range - from the first word of the traffic the cut lands under to
//      the first word of the next session - where it is excused and
//      counted (a write the hang-up kills, the host's tty drops, the
//      device's discarded unread bytes, the head of what its transmit ring
//      kept). So the new session's first OUT packet lost to a stale toggle
//      fails, and so does any loss between cuts; the new session's first
//      IN packet, whose words lie inside the range, is not judged: the host
//      cannot tell its loss from its own drops.
//   s  A SUSPEND UNDER TRAFFIC: the same echo while the host closes the
//      port in mid-stream, with the device's echo still queued and in
//      flight, lets the device autosuspend, resumes it, and reopens the
//      port - twice; the same judge of the stream on the host, the
//      suspends and resumes counted here.
//
// The suite including this defines, before it: `bench`, `console`, `Port`,
// `Device`, `Usb`, `Ruler`, `pump()`, `pump_us()`, `pump_until()`,
// `configured<>()`, `attach<>()`, `detach<>()`, `wait_host_open()` and
// `quiet_port()`.

namespace usb_stage {

// =============================================================================
// l - late answers
// =============================================================================

/// The rounds, the kernel held in each, and the host's bound per round.
constexpr uint8_t late_rounds = 16;
/// Thirty milliseconds: past the host's 5 ms time-out and the host's own
/// latency from the marker to its request (a tty read and a Python call,
/// a few milliseconds), and under USB 2.0's 50 ms for every request the
/// device answers here (9.2.6.3), the late one included.
constexpr uint32_t late_hold_us = 30'000u;

inline void tl_late_answers() {
    if (!configured<Device>()) {
        bench.verdict("the device is configured (run a first)", false);
        return;
    }
    if (!quiet_port("before the rounds")) {
        return;
    }
    print(console, "  sixteen late-answer rounds: start the host's mode l now", crlf);
    if (!wait_host_open()) {
        bench.verdict("the host opens the port (DTR) within ten seconds", false);
        return;
    }
    // The host reads every request's answer once before the rounds, while
    // the device answers in time; a second's quiet for it.
    pump_us(1'000'000u);
    const UsbDeviceTallies t0 = Device::tallies();
    uint8_t acked = 0;
    uint8_t passed = 0;
    uint8_t two_setups = 0;
    uint8_t first_bad = 0xFF;
    for (uint8_t k = 0; k < late_rounds; ++k) {
        const UsbDeviceTallies r0 = Device::tallies();
        const uint8_t marker[4] = {'L', k, static_cast<uint8_t>((k & 1u) != 0u ? 1u : 2u), '\n'};
        const uint32_t put = write_all<Port>(marker, 4, Ruler::now() + 100'000u);
        // The marker taken by the host before the hold: its packet completed.
        const bool taken = put == 4u && pump_until([] { return Port::tx_idle(); }, 100'000u).has_value();
        if (taken) {
            brio::spin_us<Ruler>(late_hold_us);   // THE HOLD: no dispatch, the vector alone
        }
        uint8_t ack[3] = {};
        uint8_t n = 0;
        const bool got = pump_until(
                             [&] {
                                 while (n < 3u) {
                                     const std::optional<uint8_t> b = Port::read_byte();
                                     if (!b) {
                                         break;
                                     }
                                     ack[n++] = *b;
                                 }
                                 return n == 3u;
                             },
                             1'000'000u)
                             .has_value();
        const UsbDeviceTallies r1 = Device::tallies();
        const bool mine = got && ack[0] == 'A' && ack[1] == k;
        acked = static_cast<uint8_t>(acked + (mine ? 1u : 0u));
        passed = static_cast<uint8_t>(passed + (mine && ack[2] == 'P' ? 1u : 0u));
        const bool two = since(r1.setups, r0.setups) == 2u;
        two_setups = static_cast<uint8_t>(two_setups + (two ? 1u : 0u));
        if ((!mine || ack[2] != 'P' || !two) && first_bad == 0xFF) {
            first_bad = k;
        }
        if (!mine) {
            break;   // the host is not in step: the rest would judge nothing
        }
    }
    const UsbDeviceTallies t1 = Device::tallies();
    const uint16_t worst = t1.worst_answer_ticks;
    print(console, "  rounds acknowledged ", acked, " of ", late_rounds, ", judged by the host whole ", passed,
          ", with exactly two setup packets ", two_setups, first_bad != 0xFF ? "; the first round amiss " : "",
          crlf);
    if (first_bad != 0xFF) {
        print(console, "    round ", first_bad, crlf);
    }
    print(console, "  setups +", since(t1.setups, t0.setups), ", stale answers +",
          since(t1.stale_answers, t0.stale_answers), ", faults +", since(t1.faults, t0.faults), ", resets +",
          since(t1.resets, t0.resets), ", the session's worst wait ", worst, " ticks, SIE errors ",
          hex(Usb::sie_errors()), crlf);
    bench.verdict("every round acknowledged in step by the host", acked == late_rounds);
    bench.verdict("EVERY SECOND ANSWER WAS ITS OWN: the host judged it byte for byte in each of the sixteen rounds, "
                  "the late answer to the abandoned request never taken in its place",
                  passed == late_rounds);
    bench.verdict("each round's two requests reached the device once each (two setup packets a round)",
                  two_setups == late_rounds);
    bench.verdict("no fault (no abort ran out), no bus reset, and the device still configured",
                  since(t1.faults, t0.faults) == 0u && since(t1.resets, t0.resets) == 0u && configured<Device>());
    // The host closes its port when its rounds are done; then a re-attach,
    // so the next letter's session starts with its own worst wait.
    (void)pump_until([] { return !Port::line_state().dtr; }, 3'000'000u);   // the re-attach below either way
    const bool down = detach<Device>();
    const bool up = attach<Device>();
    const bool again = pump_until([] { return configured<Device>(); }, 2'000'000u).has_value();
    bench.verdict("the device re-attached and configured afresh after the rounds", down && up && again);
    if (again) {
        (void)quiet_port("after the re-attach");
    }
}

// =============================================================================
// r, s - the echo through a bus reset and through a suspend
// =============================================================================

/// What one echo window saw.
struct EchoWindow {
    uint32_t received = 0;        ///< bytes read off the port
    uint32_t written = 0;         ///< bytes the port took back
    uint32_t received_last = 0;   ///< bytes read since the last bus reset or resume
    uint32_t written_last = 0;    ///< bytes taken back since then
    uint16_t resets = 0;
    uint16_t suspends = 0;
    uint16_t resumes = 0;
    uint16_t faults = 0;
    uint16_t overruns = 0;
    bool flushed = false;         ///< the transmit ring empty at the end, nothing in flight
    /// The bus resets grouped by episode: resets less than a second after
    /// the one before belong to the same host action (one enumeration's
    /// resets come tens of milliseconds apart; the host's episodes are
    /// over two seconds apart, its half-second sleep, the reopen and a
    /// second and a half of echo between them).
    uint8_t episodes = 0;
    uint16_t per_episode[4] = {};
};

/// An echo that never waits: a packet's worth read only when the last one
/// is written whole, and what a closed or full port does not take kept for
/// the next turn - so the bytes of a session the host ended leave, in
/// order, when the host configures the port again (util/usb/cdc_port.hpp:
/// the transmit ring keeps them). `window_us` long, the kernel turned
/// every pass; then a second for the transmit ring to empty.
inline EchoWindow echo_through(uint32_t window_us) {
    EchoWindow w{};
    const UsbDeviceTallies t0 = Device::tallies();
    const UsbCdcTallies p0 = Port::tallies();
    uint16_t resets_seen = 0;
    uint32_t last_reset_us = 0;
    uint16_t resumes_seen = 0;
    uint8_t held[64];
    uint32_t held_n = 0;
    uint32_t held_at = 0;
    (void)wait_until<Ruler>(   // the window's end is the time-out: the condition is never true
        [&] {
            pump();
            const UsbDeviceTallies t = Device::tallies();
            const uint16_t resets = since(t.resets, t0.resets);
            const uint16_t resumes = since(t.resumes, t0.resumes);
            if (resets != resets_seen) {
                const uint32_t now = Ruler::now();
                if (w.episodes == 0u || now - last_reset_us > 1'000'000u) {
                    w.episodes = static_cast<uint8_t>(w.episodes + 1u);
                }
                if (w.episodes <= 4u) {
                    w.per_episode[w.episodes - 1u] =
                        static_cast<uint16_t>(w.per_episode[w.episodes - 1u] + (resets - resets_seen));
                }
                last_reset_us = now;
            }
            if (resets != resets_seen || resumes != resumes_seen) {
                resets_seen = resets;
                resumes_seen = resumes;
                // What is held and not yet written belongs to the new
                // window's count: it goes back in the session that follows.
                w.received_last = held_n - held_at;
                w.written_last = 0;
            }
            if (held_at == held_n) {
                held_n = 0;
                held_at = 0;
                while (held_n < sizeof held) {
                    const std::optional<uint8_t> b = Port::read_byte();
                    if (!b) {
                        break;
                    }
                    held[held_n++] = *b;
                }
                w.received += held_n;
                w.received_last += held_n;
            }
            if (held_at < held_n) {
                const Taken t2 = Port::write_bulk(std::span<const uint8_t>(held + held_at, held_n - held_at));
                held_at += t2.n;
                w.written += t2.n;
                w.written_last += t2.n;
            }
            return false;
        },
        window_us);
    w.flushed = held_at == held_n && pump_until([] { return Port::tx_idle(); }, 1'000'000u).has_value();
    const UsbDeviceTallies t1 = Device::tallies();
    const UsbCdcTallies p1 = Port::tallies();
    w.resets = since(t1.resets, t0.resets);
    w.suspends = since(t1.suspends, t0.suspends);
    w.resumes = since(t1.resumes, t0.resumes);
    w.faults = since(t1.faults, t0.faults);
    w.overruns = since(p1.overruns, p0.overruns);
    return w;
}

inline void print_echo(const EchoWindow& w) {
    print(console, "  received ", w.received, ", taken back ", w.written, "; since the last reset or resume ",
          w.received_last, " and ", w.written_last, "; resets +", w.resets, ", suspends +", w.suspends,
          ", resumes +", w.resumes, ", faults +", w.faults, ", overruns +", w.overruns, ", SIE errors ",
          hex(Usb::sie_errors()), w.flushed ? "" : "; THE ECHO WAS NOT ALL TAKEN", crlf);
}

/// The host's episodes in each letter (rp_usb_stage_host.py's r and s).
constexpr uint16_t reset_episodes = 3;
constexpr uint16_t suspend_episodes = 2;

inline void tr_reset_traffic() {
    if (!configured<Device>()) {
        bench.verdict("the device is configured (run a first)", false);
        return;
    }
    if (!quiet_port("before the echo starts")) {
        return;
    }
    print(console, "  echoing for 20 s through three bus resets: start the host's mode r now", crlf);
    const EchoWindow w = echo_through(20'000'000u);
    print_echo(w);
    print(console, "  bus resets by episode (a second apart or more): ", w.episodes, " episodes - ",
          w.per_episode[0], ", ", w.per_episode[1], ", ", w.per_episode[2], crlf);
    // THE COUNT DERIVED HERE, from what this letter sees: one USBDEVFS_RESET
    // is one enumeration in place, whatever number of bus resets the host's
    // enumeration makes (the bench's Linux host makes two), so the host's
    // three resets are three groups of the same size, and nothing else.
    bench.verdict("the host's three resets reached the device as three episodes of bus resets, each of the same "
                  "count, one at least, and no reset outside them",
                  w.episodes == reset_episodes && w.per_episode[0] >= 1u && w.per_episode[1] == w.per_episode[0] &&
                      w.per_episode[2] == w.per_episode[0] &&
                      w.resets == static_cast<uint16_t>(reset_episodes * w.per_episode[0]));
    bench.verdict("THE ECHO CAME BACK AFTER THE LAST RESET: every byte received since then taken back and sent, "
                  "no overrun, no fault (the host judges the stream)",
                  w.received_last > 0u && w.written_last == w.received_last && w.flushed && w.overruns == 0u &&
                      w.faults == 0u);
    bench.verdict("and the device configured at the end", configured<Device>());
    (void)quiet_port("after the echo");
}

inline void ts_suspend_traffic() {
    if (!configured<Device>()) {
        bench.verdict("the device is configured (run a first)", false);
        return;
    }
    if (!quiet_port("before the echo starts")) {
        return;
    }
    print(console, "  echoing for 25 s through two suspends: start the host's mode s now", crlf);
    const EchoWindow w = echo_through(25'000'000u);
    print_echo(w);
    bench.verdict("the host's two suspends and their resumes reached the device, each counted once, and no bus reset",
                  w.suspends == suspend_episodes && w.resumes == suspend_episodes && w.resets == 0u);
    bench.verdict("THE ECHO CAME BACK AFTER THE LAST RESUME: every byte received since then taken back and sent, "
                  "no overrun, no fault (the host judges the stream)",
                  w.received_last > 0u && w.written_last == w.received_last && w.flushed && w.overruns == 0u &&
                      w.faults == 0u);
    bench.verdict("and the device configured, not suspended, at the end",
                  configured<Device>() && !Device::state().suspended);
    (void)quiet_port("after the echo");
}

} // namespace usb_stage
