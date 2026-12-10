// rp_pio_overrun.hpp - letter o of test_rp2040_pio and test_rp2350_pio,
// the two suites' one body: THE PIO RECEIVER'S FULL FIFO, wireless.
//
// The serial receiver of the chapter's own program (pio_uart_rx_program,
// rp2040/pio.hpp and rp2350/pio.hpp) ends each good frame on a BLOCKING
// push: with the receive FIFO full the machine stalls on that push, every
// frame that crosses the pad meanwhile is never sampled, and when a read
// frees an entry the push completes and the machine waits for a start bit
// wherever the line happens to be. The letter makes it on every run, one
// pad, no wire: the transmitter and the receiver share the pad (the
// suites' one-pad pair of machines, as their corners letter uses), 115200
// baud, a frame 86.806 us, a bit 8.681 us. Every time is counted from the
// first frame's start bit, seen falling on the pad itself.
//
//   episode 1, THE LINE IDLE WHEN THE PUSH COMPLETES: twenty numbered frames
//   sent with nobody reading, the reading started at 25 frames' time - the
//   twentieth frame's stop bit ended at 20 frames - so the stalled push
//   completes over an idle line;
//   episode 2, THE PUSH COMPLETES INSIDE A ZERO DATA BIT: forty numbered
//   frames, the reading started at 1704 us - 19 frames and 6.3 bits, in
//   frame 19's data bit 5, which its byte (0xD2, LSB first 0,1,0,0,1,0,1,1)
//   holds at zero (the ruler's 1 us and the edge's poll put the resume
//   between 6.1 and 6.5 bits). The program's `wait 0 pin` passes at once
//   there, `set x, 7 [10]` waits 11 cycles, and its eight samples fall 1.5
//   bits (12 machine cycles) later and a bit apart - in frame 19's bits 6
//   and 7 and stop bit, frame 20's start bit and its data bits 0 to 3 - and
//   its stop check one bit after the last, in frame 20's data bit 4, which
//   its byte (0xF7) holds at one: so the program pushes a byte nobody
//   sent - 0x77, or 0xBB when the push's and the wait's own machine cycles
//   put the first sample past the edge of frame 19's bit 7 - and frame 20
//   is lost into it. The line is high through
//   frame 20's bits 5 to 7 and stop bit, and frame 21's start bit is a true
//   one: the receiver is back in step from frame 21;
//   episode 3, THE CONTROL: eight frames, which the joined FIFO holds whole,
//   read once they have all landed - nothing lost, and nothing reported.
//
// JUDGED BY CONTENT: the frames are forty distinct bytes (0x13 + 0x25 i,
// distinct because 0x25 is odd and forty is under 256). In episode 1 every
// byte read must be one of them at a later position than the byte before
// it; in episode 2 the first nine bytes read must be frames 0 to 8 (the
// eight entries and the push that stalled) and the bytes read must end with
// frames k to 39 in order for a k of 21 at most (one more frame than the
// program's arithmetic, for the read's 1 us start against a bit of
// 8.681), what lies between being printed - a made-up byte there is what
// the program does, and what overrun()'s comment warns a reader of. A
// receiver that lost frames must say so through overrun() (RXSTALL, sticky
// until read), and one that lost nothing must not, which the control
// judges. The frame flag is printed beside it.
//
// The suite including this defines, before it: `bench`, `serial`, `clock`,
// `Ruler` and `pio_fresh()`; its letter calls run<Tx, Rx, pad>() with a
// one-pad pair (a PioUartTx and a PioUartRx on the same pad, `pad` its GPIO;
// run() initializes the receiver first, so that the pad is its input until
// the transmitter takes it).

namespace pio_overrun {

/// The forty frames' bytes, distinct.
constexpr uint8_t frame_byte(uint8_t i) { return static_cast<uint8_t>(0x13u + 0x25u * i); }

/// What one episode left.
struct Episode {
    uint8_t read = 0;        ///< entries read
    uint8_t matched = 0;     ///< of them, frames sent, in order
    uint8_t invented = 0;    ///< of them, bytes that are no frame sent at a later position
    uint8_t first_bad = 0;   ///< the first invented byte, when one came
    uint8_t lost = 0;        ///< frames sent that the receiver never delivered
    bool reported = false;   ///< the receiver's overrun() answered true
    bool framed = false;     ///< the frame flag was up (printed, not judged)
    bool sent = false;       ///< every frame went into the transmit FIFO
    bool anchored = false;   ///< the first start bit was seen on the pad
};

/// Judge what was read against the `n` frames sent (the file header).
inline void judge(Episode& e, const uint8_t* got, uint8_t n_got, uint8_t n_sent) {
    uint8_t at = 0;   // the next frame position a byte may match
    for (uint8_t k = 0; k < n_got; ++k) {
        uint8_t pos = at;
        while (pos < n_sent && frame_byte(pos) != got[k]) {
            ++pos;
        }
        if (pos == n_sent) {
            if (e.invented == 0u) {
                e.first_bad = got[k];
            }
            ++e.invented;
        } else {
            ++e.matched;
            at = static_cast<uint8_t>(pos + 1u);
        }
    }
    e.read = n_got;
    e.lost = static_cast<uint8_t>(n_sent - e.matched);
}

/// What episode 2 left beyond the judge: whether the first nine bytes
/// were frames 0 to 8, and the first frame of the in-order tail ending at
/// the last frame (n_sent when the tail is empty).
struct Resume {
    bool prefix = false;
    uint8_t tail_from = 0;
};

/// One episode: `n_sent` frames into the transmit FIFO as it takes them,
/// nothing read until `read_at_us` from the first frame's start bit (seen
/// on the pad), then every entry read until the line has been idle five
/// frames' time past the last frame's end. `got` keeps what was read.
template <typename Tx, typename Rx, uint8_t pad>
Episode episode(uint8_t n_sent, uint32_t read_at_us, uint8_t* got, uint8_t& n_got) {
    constexpr uint32_t frame_us = 87;   // 10 bits at 115200: 86.8 us, rounded up
    Episode e{};
    Rx::Sm::drain_rx();
    (void)Rx::frame_error();
    (void)Rx::overrun();   // a stall the last episode's reading left is not this one's
    n_got = 0;
    uint8_t queued = 0;
    Tx::write(frame_byte(queued++));
    // The first start bit on the pad: the transmitter pulls its first word
    // within a bit of the write; 100 us bounds the look.
    const uint32_t t_write = Ruler::now();
    while (Pin<pad>::read() && Ruler::now() - t_write < 100u) {
    }
    const uint32_t t0 = Ruler::now();
    e.anchored = !Pin<pad>::read();
    // The transmit FIFO is joined (eight entries): fed as it takes them
    // until the reading starts - the time, not the last frame queued, ends
    // this loop - and the rest goes in while reading.
    while (Ruler::now() - t0 < read_at_us) {
        if (queued < n_sent && Tx::writable()) {
            Tx::write(frame_byte(queued++));
        }
    }
    const uint32_t end_us = (n_sent + 5u) * frame_us + 500u;   // the last frame's end and five idle frames, with slack
    while (Ruler::now() - t0 < end_us) {
        if (queued < n_sent && Tx::writable()) {
            Tx::write(frame_byte(queued++));
        }
        if (Rx::readable() && n_got < 48u) {
            got[n_got++] = Rx::read();
        }
    }
    e.sent = queued == n_sent;
    e.reported = Rx::overrun();
    e.framed = Rx::frame_error();
    judge(e, got, n_got, n_sent);
    return e;
}

/// Episode 2's two judgements (the file header).
inline Resume resume_of(const uint8_t* got, uint8_t n_got, uint8_t n_sent) {
    Resume r{};
    r.prefix = n_got >= 9u;
    for (uint8_t i = 0; i < 9u && r.prefix; ++i) {
        r.prefix = got[i] == frame_byte(i);
    }
    uint8_t want = n_sent;
    uint8_t k = n_got;
    while (k > 0u && want > 0u && got[k - 1u] == frame_byte(static_cast<uint8_t>(want - 1u))) {
        --k;
        --want;
    }
    r.tail_from = want;
    return r;
}

inline void print_episode(const char* name, const Episode& e) {
    print(serial, "  ", name, ": ", e.read, " entries read, ", e.matched, " of them frames sent in order, ",
          e.invented, " made up", crlf);
    if (e.invented != 0u) {
        print(serial, "    the first made-up byte ", hex(e.first_bad), crlf);
    }
    print(serial, "    frames lost ", e.lost, ", overrun() ", e.reported ? "true" : "false", ", the frame flag ",
          e.framed ? "up" : "down", e.sent ? "" : ", NOT EVERY FRAME WAS SENT", crlf);
}

template <typename Tx, typename Rx, uint8_t pad>
void run() {
    pio_fresh();
    const bool up = Rx::init(clock, 115'200) && Tx::init(clock, 115'200);
    brio::spin_us<Ruler>(100);
    uint8_t got[48];
    uint8_t n = 0;
    // 25 frames of 86.806 us: 2170 us, the line idle since 1736.
    const Episode idle = episode<Tx, Rx, pad>(20, 2170u, got, n);
    print_episode("twenty frames unread, the line idle when the push completes", idle);
    // 19 frames and 6.3 bits: 1649.3 + 54.7 = 1704.0 us, inside frame
    // 19's data bit 5 (from 1701.4 to 1710.0 us).
    const Episode busy = episode<Tx, Rx, pad>(40, 1704u, got, n);
    const Resume resume = resume_of(got, n, 40);
    print_episode("forty frames, the push completing inside frame 19's data bit 5", busy);
    print(serial, "    the first nine bytes frames 0 to 8: ", resume.prefix ? "yes" : "NO",
          "; the bytes end in step from frame ", resume.tail_from, "; between, read:");
    for (uint8_t i = 9; i < n && i + (40u - resume.tail_from) < n; ++i) {
        print(serial, " ", hex(got[i]));
    }
    print(serial, crlf);
    // 13 frames: 1128 us, the eighth frame landed at 694.
    const Episode control = episode<Tx, Rx, pad>(8, 1128u, got, n);
    print_episode("the control: eight frames, the FIFO's depth", control);
    bench.verdict("the receiver came up on the shared pad, every frame went out, each episode timed from its first "
                  "start bit on the pad",
                  up && idle.sent && busy.sent && control.sent && idle.anchored && busy.anchored &&
                      control.anchored);
    bench.verdict("the full FIFO was staged: frames were lost in both episodes (the FIFO holds eight)",
                  idle.lost != 0u && busy.lost != 0u);
    bench.verdict("THE LINE IDLE AT THE RESUME: every byte read is a frame sent, in order", idle.invented == 0u);
    bench.verdict("THE RESUME INSIDE A FRAME: the nine bytes before it are frames 0 to 8, and the receiver is in "
                  "step again by frame 21, every frame from there read in order",
                  resume.prefix && resume.tail_from <= 21u);
    bench.verdict("A LOSS IS REPORTED: a receiver that lost frames says so through overrun(), in both episodes",
                  (idle.lost == 0u || idle.reported) && (busy.lost == 0u || busy.reported));
    bench.verdict("and only a loss: the control's eight frames all delivered in order, overrun() false",
                  control.lost == 0u && control.invented == 0u && control.read == 8u && !control.reported);
    Tx::release();
    Rx::release();
    pio_fresh();
}

} // namespace pio_overrun
