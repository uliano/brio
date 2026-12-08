// The host/device controller's own letters of test_vx03_usbfs, included by
// test_vx03_usb.cpp inside its namespace when VX03_USB_SUITE_USBFS is
// defined (test_vx03_usbfs.cpp's file header lists them). Not an app of its
// own: the projects build src/apps/*.cpp alone.

/// The counting stream the host script pours (its modes d and y): each byte
/// one above the last, modulo 256, so a packet lost on the way in is a JUMP
/// in what arrives. `jumps` counts the breaks of what `take` saw.
struct Stream {
    bool started = false;
    uint8_t last = 0;
    uint32_t bytes = 0;
    uint32_t jumps = 0;
    void take(std::span<const uint8_t> run) {
        for (const uint8_t b : run) {
            if (started && b != static_cast<uint8_t>(last + 1u)) {
                ++jumps;
            }
            started = true;
            last = b;
        }
        bytes += static_cast<uint32_t>(run.size());
    }
    /// Every run the port holds read into the stream and released.
    void drain() {
        for (;;) {
            const RxRun run = CdcPort::read_span();
            if (run.bytes.empty()) {
                return;
            }
            take(run.bytes);
            (void)CdcPort::consume(static_cast<uint32_t>(run.bytes.size()));
        }
    }
};

// =============================================================================
// f - the frame counter
// =============================================================================
void tf_frames() {
    if (!require_configured()) {
        return;
    }
    // The device's frame interrupt (INT_EN bit 7, reserved in the manual and
    // named in the vendor's header) counted over 100 kernel ticks. The bound:
    // the host's frames are 1 ms within 500 ppm (USB 2.0 7.1.12), the ticks
    // the crystal's 1 ms each; a window of 100 ticks read from tick edge to
    // tick edge is 100 ms within a tick's read on each end, so it holds 99
    // to 101 frames.
    UsbBlock::count_frames(true);
    const uint32_t f0 = UsbBlock::frames();
    pump_window_ms(100u, [] {});
    const uint32_t frames = UsbBlock::frames() - f0;
    UsbBlock::count_frames(false);
    print(console, "  the host's frames over 100 ms: ", frames, crlf);
    bench.verdict("the device's frame interrupt counts the host's start-of-frame packets: 99 to 101 in 100 ms",
                  frames >= 99u && frames <= 101u);
}

// =============================================================================
// t - the toggle under a lost packet (host-assisted)
// =============================================================================
void tt_toggle() {
    if (!require_configured() || !quiet_port("before the pour")) {
        return;
    }
    cue("d", "the expected PID flipped under the host's counting pour");
    Stream s;
    const bool started = pump_until(
                             [&s] {
                                 s.drain();
                                 return s.bytes != 0u;
                             },
                             5'000'000u)
                             .has_value();
    if (!started) {   // no host poured: no 20 s spent waiting for one
        bench.verdict("the host poured (its first bytes within five seconds)", false);
        return;
    }
    pump_window_ms(500u, [&s] { s.drain(); });
    const UsbfsTallies b0 = UsbBlock::tallies();
    const uint32_t jumps0 = s.jumps;
    // The PID the bulk OUT expects next, flipped: the host's next packet
    // carries the other one and is taken as a repeat - acknowledged by the
    // silicon, dropped by the driver - and the one after it is in step.
    (void)UsbBlock::set_out_toggle(ep_out, !UsbBlock::out_toggle(ep_out));
    pump_window_ms(2'000u, [&s] { s.drain(); });
    const UsbfsTallies b1 = UsbBlock::tallies();
    print(console, "  ", s.bytes, " bytes of the pour; after the flip: toggle errors +",
          since(b1.toggle_errors, b0.toggle_errors), ", jumps in the stream +", s.jumps - jumps0, crlf);
    bench.verdict("one packet dropped by its PID and one jump in the stream - a lost acknowledgement costs exactly "
                  "the packet the host does not send again - and the two back in step",
                  since(b1.toggle_errors, b0.toggle_errors) == 1u && s.jumps - jumps0 == 1u);
    pump_window_ms(20'000u, [&s] {
        s.drain();
    });   // the rest of the host's twenty seconds, so the next letter starts quiet
    (void)port_quiet();
}

// =============================================================================
// l - the receive length per endpoint (host-assisted)
// =============================================================================
void tl_lengths() {
    if (!require_configured() || !quiet_port("before the echo")) {
        return;
    }
    // One RX_LEN register for every endpoint; the driver files what it said
    // under the endpoint the status byte named: the bulk OUT's bytes against
    // what the port took, endpoint zero's against the seven bytes of every
    // line coding the script's l sends: it opens at 9600 8N1 and then at
    // 115200 8N1, so at least one SET_LINE_CODING lands in the window
    // whatever coding the host's driver held (cdc-acm sends one only for a
    // coding unlike the one in force).
    const uint32_t bulk0 = UsbBlock::received(ep_out);
    const uint32_t ep00 = UsbBlock::received(0);
    const UsbCdcTallies p0 = CdcPort::tallies();
    cue("l", "two line codings in turn, then 10 s of echo with the lengths counted");
    uint8_t buf[64];
    pump_window_ms(10'000u, [&buf] {
        uint32_t n = 0;
        while (n < sizeof buf) {
            const std::optional<uint8_t> b = CdcPort::read_byte();
            if (!b) {
                break;
            }
            buf[n++] = *b;
        }
        (void)write_all(buf, n, 1'000'000u);
    });
    (void)pump_until([] { return CdcPort::tx_idle(); }, 1'000'000u);
    const uint32_t bulk = UsbBlock::received(ep_out) - bulk0;
    const uint32_t ep0 = UsbBlock::received(0) - ep00;
    const UsbCdcTallies p1 = CdcPort::tallies();
    print(console, "  RX_LEN filed under the bulk OUT ", bulk, " bytes (the port took ", p1.rx_bytes - p0.rx_bytes,
          "), under endpoint zero ", ep0, " bytes", crlf);
    bench.verdict("the lengths filed under the bulk OUT are the bytes the port took, and endpoint zero's are whole "
                  "line codings of seven bytes, one at least (the script's open sends one)",
                  bulk != 0u && bulk == p1.rx_bytes - p0.rx_bytes && ep0 != 0u && ep0 % 7u == 0u);
}

// =============================================================================
// d - the core asleep under the host's pour (host-assisted)
// =============================================================================
void td_asleep() {
    if (!require_configured() || !quiet_port("before the pour")) {
        return;
    }
    const Tally o0 = overruns();
    cue("d", "the core in a bare wfi under the host's counting pour");
    Stream s;
    const bool started = pump_until(
                             [&s] {
                                 s.drain();
                                 return s.bytes != 0u;
                             },
                             5'000'000u)
                             .has_value();
    if (!started) {   // no host poured: no 20 s spent waiting for one
        bench.verdict("the host poured (its first bytes within five seconds)", false);
        return;
    }
    // A bare wfi - what the platform's idle() does not take while the
    // controller holds its bus-master count - between the tick's wakes, the
    // ring drained at every wake: the block's DMA writes the host's packets
    // with the core asleep.
    const uint32_t jumps0 = s.jumps;
    const uint32_t bytes0 = s.bytes;
    (void)wait_ticks<P>(
        [&s] {
            __asm__ volatile("wfi");
            s.drain();
            pump();   // the kernel turned at every wake: the device's answers keep their bound
            return false;
        },
        2'000u);
    print(console, "  under wfi for 2 s: ", s.bytes - bytes0, " bytes, jumps +", s.jumps - jumps0,
          ", FIFO overflows +", since(overruns(), o0), crlf);
    bench.verdict("with the core asleep between ticks the host's OUT packets arrive whole: bytes, no jump, no "
                  "overflow",
                  s.bytes - bytes0 != 0u && s.jumps == jumps0 && since(overruns(), o0) == 0u);
    pump_window_ms(20'000u, [&s] { s.drain(); });
    (void)port_quiet();
}

// =============================================================================
// n - the core asleep the other way (host-assisted)
// =============================================================================
void tn_asleep_pour() {
    if (!require_configured() || !quiet_port("before the pour")) {
        return;
    }
    cue("r", "the device pouring a counting stream with the core in a bare wfi between its packets, once the host "
             "opens the port");
    if (!wait_host_open()) {
        bench.verdict("the host opens the port (DTR) within five seconds", false);
        return;
    }
    // The device's counting stream, a packet a tick, the core in a bare wfi
    // between them: the IN packets the block reads out of RAM with the core
    // asleep (measured: zeros where the program's bytes should be). The host
    // end counts what arrives against the stream and judges it.
    uint8_t packet[64];
    uint8_t next = 0;
    uint32_t written = 0;
    (void)wait_ticks<P>(
        [&packet, &next, &written] {
            for (uint8_t i = 0; i < 64u; ++i) {
                packet[i] = static_cast<uint8_t>(next + i);
            }
            const Taken took = CdcPort::write_bulk(std::span<const uint8_t>(packet, 64));
            next = static_cast<uint8_t>(next + took.n);
            written += took.n;
            pump();
            __asm__ volatile("wfi");
            return false;
        },
        3'000u);
    (void)pump_until([] { return CdcPort::tx_idle(); }, 1'000'000u);
    print(console, "  wrote ", written, " bytes of the stream with the core asleep between packets (the host end "
                   "judges them)",
          crlf);
    bench.verdict("the device poured with the core asleep between its packets", written != 0u);
}

// =============================================================================
// b - the automatic pause (host-assisted)
// =============================================================================
void tb_pause() {
    if (!require_configured() || !quiet_port("before the pour")) {
        return;
    }
    cue("d", "the vector held off under the host's pour, with the pause and without it");
    Stream s;
    const bool started = pump_until(
                             [&s] {
                                 s.drain();
                                 return s.bytes != 0u;
                             },
                             5'000'000u)
                             .has_value();
    if (!started) {   // no host poured: no 20 s spent waiting for one
        bench.verdict("the host poured (its first bytes within five seconds)", false);
        return;
    }
    // The vector held off at the PFIC for 20 ms (the line's own disable: a
    // shadow of three instructions changes nothing over 20 ms) while the
    // status byte is watched: with the pause it stands for the transfer that
    // raised the flag; without it the block takes packet over packet, each
    // overwriting the status of the one before, which nobody read.
    const auto watch = [] {
        uint32_t changes = 0;
        uint8_t last = UsbBlock::status();
        Pfic::disable(UsbBlock::irq_line);
        (void)wait_until<Ruler>(
            [&changes, &last] {
                const uint8_t st = UsbBlock::status();
                if (st != last) {
                    ++changes;
                    last = st;
                }
                return false;
            },
            20'000u);
        Pfic::enable(UsbBlock::irq_line);
        return changes;
    };
    pump_window_ms(200u, [&s] { s.drain(); });
    const uint32_t jumps0 = s.jumps;
    const uint32_t bytes0 = s.bytes;
    const uint32_t with = watch();
    pump_window_ms(200u, [&s] { s.drain(); });
    const uint32_t jumps_with = s.jumps - jumps0;
    const uint32_t bytes_with = s.bytes - bytes0;
    {
        UsbBlock::LineGuard line;   // CTRL is connect()'s register too
        UsbBlock::auto_pause(false);
    }
    const uint32_t without = watch();
    {
        UsbBlock::LineGuard line;
        UsbBlock::auto_pause(true);
    }
    pump_window_ms(200u, [&s] { s.drain(); });
    print(console, "  the status byte changed ", with, " times in 20 ms with the pause, ", without, " without it; ",
          bytes_with, " bytes and ", jumps_with, " jumps over the held vector with the pause and the 200 ms after",
          crlf);
    bench.verdict("with the pause the vector held 20 ms loses nothing: the stream goes on after it with no jump",
                  bytes_with != 0u && jumps_with == 0u);
    bench.verdict("with the pause the status byte stands for one transfer (one change at most); without it the block "
                  "takes packets over an unread status (more than one)",
                  with <= 1u && without > 1u);
    pump_window_ms(20'000u, [&s] { s.drain(); });
    (void)port_quiet();
}

// =============================================================================
// e - endpoint zero under a storm of abandoned requests (host-assisted)
// =============================================================================
/// The host's e: GET_DESCRIPTOR after GET_DESCRIPTOR on endpoint zero, each
/// with a time-out of one millisecond, so the kernel cancels many in their
/// data stage and the next setup packet follows at once, while another
/// thread echoes through the port - the bulk endpoints' transactions keeping
/// the engine busy, so endpoint zero's hand-overs are held, and setup
/// packets landing while the device prepares or holds an answer. The host
/// compares every answer it gets with the first of its kind, and its exit
/// code says whether they all matched. The device judges what only it sees:
/// the storm reached it, the held path ran and every hold ended, no answer
/// went stale, and the device's worst answer is inside USB 2.0's 50 ms with
/// the kernel turned every tick.
///
/// What the letter cannot promise: a setup packet landing inside the look's
/// own path. That path is some 40 cycles, under half a microsecond at
/// 96 MHz, and it runs some tens of microseconds after the setup packet it
/// answers, while the host's next setup packet follows a cancelled request
/// by a millisecond at least (the time-out's granularity) - so the phase is
/// not uniform and no count of abandoned requests gives that race a fair
/// chance from a Linux host. The block keeps no CRC after a setup packet's
/// bytes, so nothing after the stores could tell one torn: the reading of
/// SIE_FREE and the clock floor are the guard (ch32vx03/usbfs.hpp), and this
/// storm, with every answer whole at the host, is the evidence a board
/// gives.
void te_storm() {
    if (!require_configured() || !quiet_port("before the storm")) {
        return;
    }
    const UsbfsTallies b0 = UsbBlock::tallies();
    const UsbDeviceTallies d0 = Device::tallies();
    const UsbCdcTallies p0 = CdcPort::tallies();
    cue("e", "8 s of abandoned control requests over the host's pour and the device's echo");
    uint8_t buf[64];
    pump_window_ms(10'000u, [&buf] {
        uint32_t n = 0;
        while (n < sizeof buf) {
            const std::optional<uint8_t> b = CdcPort::read_byte();
            if (!b) {
                break;
            }
            buf[n++] = *b;
        }
        (void)write_all(buf, n, 1'000'000u);
    });
    (void)pump_until([] { return CdcPort::tx_idle(); }, 1'000'000u);
    const UsbfsTallies b1 = UsbBlock::tallies();
    const UsbDeviceTallies d1 = Device::tallies();
    const UsbCdcTallies p1 = CdcPort::tallies();
    const uint32_t setups = since(d1.setups, d0.setups);
    const uint32_t holds = since(b1.holds, b0.holds);
    print(console, "  setup packets +", setups, ", stale answers +", since(d1.stale_answers, d0.stale_answers),
          ", packets held +", holds, " (the longest held ", b1.longest_hold, " vector entries); the pour's bytes in ",
          p1.rx_bytes - p0.rx_bytes, crlf);
    // A hundred requests at least: the host asks one after another for eight
    // seconds, each a millisecond or a few.
    bench.verdict("the storm reached the device: a hundred setup packets at least, and the pour's bytes",
                  setups >= 100u && p1.rx_bytes != p0.rx_bytes);
    // The longest hold is printed, not judged: the program's own pends (the
    // echo's writes and reads) add entries with no flag standing, while the
    // next start of frame ends the hold, a millisecond at most.
    bench.verdict("the held path ran: an answer met the engine busy and was held, and every hold ended",
                  holds != 0u && !UsbBlock::holding());
    // An answer goes stale only when a newer setup packet overtakes it: the
    // device answers some tens of microseconds after a setup packet, and the
    // host's next one follows a cancelled request by a millisecond at least.
    bench.verdict("no answer went stale: every one met the setup packet it answers (the host judges every answer's "
                  "bytes, its exit code the run's)",
                  since(d1.stale_answers, d0.stale_answers) == 0u);
    judge_worst_answer();
}

void usbfs_letters() {
    bench.letter('e', "endpoint zero under a storm of abandoned requests over a pour (host: e)", te_storm, false);
    bench.letter('f', "the frame counter (the vendor's SOF interrupt)", tf_frames);
    bench.letter('t', "the toggle under a lost packet (host: d)", tt_toggle, false);
    bench.letter('l', "the receive length filed per endpoint (host: l)", tl_lengths, false);
    bench.letter('d', "the core asleep under the host's pour (host: d)", td_asleep, false);
    bench.letter('n', "the core asleep under the device's pour (host: r)", tn_asleep_pour, false);
    bench.letter('b', "the automatic pause, and the block without it (host: d)", tb_pause, false);
}
